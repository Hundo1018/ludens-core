"""One step of `embed.undo.UndoLog` (ROADMAP 17.43): what it holds, how it is recorded, checked and applied.

`Level` is an open transaction. It holds what was named to it as it was before the edit, and a few columns of the whole
world from when the first thing was named. `close` compares that with the world and makes a `Step` of what differs:

  a body that is there before and after     the bytes of the fields that changed, so an undo leaves alone what the
                                            simulation did to the others since
  a body removed, made, or given a shape    its row before and / or after, and a copy of the shape's vertices, triangles,
  with other data                           heights or children, so the step does not depend on the scene's tables
  a joint                                   the fields that changed; removing one changes only its kind, the slot keeps
                                            the rest
  terrain                                   the blocks of 16 x 16 corners in which a height changed; only those corners
                                            are written back
  contact rules, surface materials          by entry
  drives                                    the whole list
  sleep                                     every body whose sleep state changed: an edit wakes a whole island
  the scene-wide switches                   both values

`check` raises when a step cannot be applied to the world as it is now; `apply` does it, and does not fail after `check`.
"""

from std.sys import size_of
from collision.collider_set import ColliderRow, ColliderSet, SHAPE_HEIGHTFIELD, SHAPE_TRIMESH, Surface
from collision.trimesh import BLOCK_CORNERS, BLOCK_SIDE
from ecs.field_diff import DiffSpan, FieldDiffs, RowFields
from ecs.schema import schema_of
from embed.world import EmbedWorld, pack_body, unpack_body
from geometry.quat import Quat
from geometry.vec import Real, Vec3
from physics.body_image import body_flags, BodyImage, FLAG_BREAK, read_flags, settle_flags, write_image
from physics.body_set import BodyRow
from physics.contact6 import ContactConstraint, ContactRule
from physics.islands import wake_islands
from physics.joint_ext import JointRow
from physics.joints6 import AngularDrive, JOINT_BROKEN
from physics.rigid6 import placed_vertices, Pose6, QuatBody6

comptime NOBODY: Int64 = -1  # no body, e.g. at the end of a joint that is not there
comptime LOST: Int64 = -2  # a body that was removed without being named to the log
comptime NO_SPAN = DiffSpan(0, 0, 0)
comptime O = Vec3(0, 0, 0, 0)

# what writing a field back takes
comptime W_BODY = 1  # the body's columns
comptime W_SHAPE = 2  # the collider's columns
comptime W_TIER = 4
comptime W_HOST = 8  # the host's own values, which the solver does not read
comptime W_COLD = 16  # the contacts of the last step do not fit any more
comptime W_WAKE = 32


@fieldwise_init
struct SlotRow(Copyable, Movable):
    """Everything the world keeps about the body in one slot, without the data its shape has in the scene's tables."""

    var body: BodyRow[QuatBody6]
    var shape: ColliderRow
    var tier: Int
    var user: UInt64
    var material: UInt32


def slot_row(world: EmbedWorld, i: Int) -> SlotRow:
    ref sc = world.scene
    var gen = sc.bset.generation[i]
    var user = world.user[i] if i < len(world.user) and world.user_gen[i] == gen else UInt64(0)
    var material = world.material[i] if i < len(world.material) and world.material_gen[i] == gen else UInt32(0)
    return SlotRow(sc.bset.row(i), sc.colliders.row(i), sc.body_tier(i), user, material)


def _wants(path: String) -> Int:
    if path == "user" or path == "material":
        return W_HOST
    if path == "tier":
        return W_TIER
    if path.startswith("shape."):
        return W_SHAPE | W_COLD | W_WAKE
    if path == "body.report":
        return W_BODY
    if path == "body.body.pos" or path.startswith("body.body.q."):
        return W_BODY | W_COLD | W_WAKE
    return W_BODY | W_WAKE


struct Fields(Copyable, Movable):
    """The fields a step compares, from the structs' schemas (17.11)."""

    var slot: RowFields
    var wants: List[Int]  # `W_*` of each field of `slot`
    var joint: RowFields

    def __init__(out self):
        self.slot = RowFields(schema_of[SlotRow]())
        self.joint = RowFields(schema_of[JointRow]())
        self.wants = List[Int]()
        for p in self.slot.path:
            self.wants.append(_wants(p))

    def wants_of(self, d: FieldDiffs, s: DiffSpan) -> Int:
        var out = 0
        for k in range(s.first, s.first + s.n):
            out |= self.wants[Int(d.field[k])]
        return out


# ------------------------------------------------------------------ parts of the world at one time


struct MeshPart(Copyable, Movable):
    """What an edit can change in place about a triangle mesh or heightfield, but for the heights (`Ground`). Empty for
    every other shape."""

    var v: List[Real]  # a mesh's vertices
    var kin: List[Real]  # a kinematic mesh's vertices in the body's frame
    var kin_at: Pose6  # the pose that put them at `v`
    var surface: Surface

    def __init__(out self, world: EmbedWorld, i: Int):
        ref sc = world.scene
        var r = sc.colliders.row(i)
        self.v = List[Real]()
        self.kin = List[Real]()
        self.kin_at = Pose6(O, Quat.identity())
        self.surface = sc.colliders.surface_of(r)
        if r.shape == SHAPE_TRIMESH:
            self.v = sc.colliders.meshes[r.mesh_id].v.copy()
            var k = sc._kin_index(i)
            if k >= 0:
                self.kin = sc.kin_local[k].copy()
                self.kin_at = sc.kin_at[k]


def _has_part(shape: Int) -> Bool:
    return shape == SHAPE_TRIMESH or shape == SHAPE_HEIGHTFIELD


def field_of(world: EmbedWorld, h: Int64) -> Int:
    """The row in `ColliderSet.fields` of live heightfield `h`."""
    return world.scene.colliders.mesh_id[unpack_body(h).index()]


struct Ground(Copyable, Movable):
    """The heights of some blocks of a heightfield, each as it was when it was named."""

    var handle: Int64
    var nx: Int
    var nz: Int
    var blocks: List[Int]
    var h: List[Real]  # `BLOCK_CORNERS` for each
    var kept: Dict[Int, Bool]  # what is in `blocks`

    def __init__(out self, handle: Int64, nx: Int, nz: Int):
        self.handle = handle
        self.nx = nx
        self.nz = nz
        self.blocks = List[Int]()
        self.h = List[Real]()
        self.kept = Dict[Int, Bool]()

    def take(mut self, b: Int) -> Bool:
        """Block `b` was not kept yet: it is from now on, and the caller appends its heights to `h`."""
        if b in self.kept:
            return False
        self.kept[b] = True
        self.blocks.append(b)
        return True

    def fits(self, world: EmbedWorld) -> Bool:
        return _is_field(world, self.handle, self.nx, self.nz)


def _is_field(world: EmbedWorld, h: Int64, nx: Int, nz: Int) -> Bool:
    """`h` is a live heightfield of this size."""
    if not world.is_alive(h) or world.scene.colliders.shape[unpack_body(h).index()] != SHAPE_HEIGHTFIELD:
        return False
    ref f = world.scene.colliders.fields[field_of(world, h)]
    return f.nx == nx and f.nz == nz


struct Rest(Movable):
    """The columns that say who sleeps."""

    var sleeping: List[Bool]
    var timer: List[Real]
    var island: List[Int]

    def __init__(out self):
        self.sleeping = List[Bool]()
        self.timer = List[Real]()
        self.island = List[Int]()

    def read(mut self, world: EmbedWorld):
        ref b = world.scene.bset
        self.sleeping = b.sleeping.copy()
        self.timer = b.sleep_timer.copy()
        self.island = b.island.copy()

    def at(self, i: Int) -> SleepState:
        if i >= len(self.sleeping):
            return SleepState(False, 0, -1)
        return SleepState(self.sleeping[i], self.timer[i], self.island[i])


@fieldwise_init
struct SleepState(Copyable, Equatable, ImplicitlyCopyable, Movable):
    var sleeping: Bool
    var timer: Real
    var island: Int

    def __eq__(self, o: Self) -> Bool:
        return self.sleeping == o.sleeping and self.timer == o.timer and self.island == o.island


def _sleep_of(world: EmbedWorld, i: Int) -> SleepState:
    ref b = world.scene.bset
    if i >= len(b):
        return SleepState(False, 0, -1)
    return SleepState(b.sleeping[i], b.sleep_timer[i], b.island[i])


@fieldwise_init
struct RuleRow(Copyable, ImplicitlyCopyable, Movable):
    """An entry of the contact rules with the handle of its body: the entry itself names only the slot."""

    var rule: ContactRule
    var body: Int64

    @staticmethod
    def free() -> Self:
        return Self(ContactRule(0, -1, O, 0), NOBODY)

    def same(self, o: Self) -> Bool:
        ref a = self.rule
        ref b = o.rule
        return self.body == o.body and a.kind == b.kind and a.body == b.body and a.dir == b.dir and a.value == b.value


def _rule(world: EmbedWorld, k: Int) -> RuleRow:
    ref sc = world.scene
    if k >= len(sc.rules) or sc.rules[k].body < 0:
        return RuleRow.free()
    return RuleRow(sc.rules[k], pack_body(sc.bset.id_of(sc.rules[k].body)))


@fieldwise_init
struct MaterialRow(Copyable, Equatable, ImplicitlyCopyable, Movable):
    """What the scene knows about one surface material; -1 for what was never set."""

    var mu: Real
    var hz: Real
    var zeta: Real

    @staticmethod
    def free() -> Self:
        return Self(-1, -1, 0)

    def __eq__(self, o: Self) -> Bool:
        return self.mu == o.mu and self.hz == o.hz and self.zeta == o.zeta


struct Tables(Movable):
    """The scene's lists that belong to no single body."""

    var rules: List[RuleRow]
    var materials: List[MaterialRow]
    var drives: List[DriveRow]

    def __init__(out self):
        self.rules = List[RuleRow]()
        self.materials = List[MaterialRow]()
        self.drives = List[DriveRow]()

    def __init__(out self, world: EmbedWorld):
        self = Self()
        ref sc = world.scene
        for k in range(len(sc.rules)):
            self.rules.append(_rule(world, k))
        for i in range(max(len(sc.material_mu), len(sc.material_hz))):
            var row = MaterialRow.free()
            if i < len(sc.material_mu):
                row.mu = sc.material_mu[i]
            if i < len(sc.material_hz):
                row.hz = sc.material_hz[i]
                row.zeta = sc.material_zeta[i]
            self.materials.append(row)
        self.drives = _drives(world)


@fieldwise_init
struct DriveRow(Copyable, ImplicitlyCopyable, Movable):
    """A drive without the impulse of the last step, and the handles of its bodies."""

    var drive: AngularDrive
    var a: Int64
    var b: Int64

    def same(self, o: Self) -> Bool:
        ref x = self.drive
        ref y = o.drive
        return (
            self.a == o.a and self.b == o.b and x.hertz == y.hertz and x.zeta == y.zeta and x.max_torque == y.max_torque
            and x.target.x == y.target.x and x.target.y == y.target.y and x.target.z == y.target.z
            and x.target.w == y.target.w
        )


def _drives(world: EmbedWorld) -> List[DriveRow]:
    ref sc = world.scene
    var out = List[DriveRow](capacity=len(sc.drives))
    for d in sc.drives:
        var row = DriveRow(d, pack_body(sc.bset.id_of(d.a)), pack_body(sc.bset.id_of(d.b)))
        row.drive.acc = O
        out.append(row)
    return out^


def _same_drives(a: List[DriveRow], b: List[DriveRow], values: Bool) -> Bool:
    """The same list; without `values` only whether the same bodies are driven."""
    if len(a) != len(b):
        return False
    for k in range(len(a)):
        if a[k].a != b[k].a or a[k].b != b[k].b or (values and not a[k].same(b[k])):
            return False
    return True


def joint_at_rest(world: EmbedWorld, c: Int) raises -> JointRow:
    """Joint slot `c` without the impulses of the last step."""
    var r = world.scene.joint_row(c)
    r.joint.acc = O
    r.joint.acc_ang = O
    r.ext = r.ext.at_rest()
    return r


# ------------------------------------------------------------------ an open transaction


@fieldwise_init
struct BodyBefore(Copyable, Movable):
    var handle: Int64
    var existed: Bool
    var row: SlotRow  # of a body that did not exist: as it was when it was named, never read
    var part: Int  # its place in `Level.parts`, -1 for none


@fieldwise_init
struct JointBefore(Copyable, Movable):
    var slot: Int
    var row: JointRow


struct Level(Movable):
    """What was named between a `begin` and its `commit` or `abort`, as it was."""

    var name: String
    var merge_key: Int
    var bodies: List[BodyBefore]
    var body_at: Dict[Int64, Int]  # handle -> index in `bodies`
    var slot_was: Dict[Int, Int64]  # slot -> the handle of the named body that was in it
    var parts: List[MeshPart]
    var grounds: List[Ground]
    var ground_at: Dict[Int64, Int]  # handle -> index in `grounds`
    var joints: List[JointBefore]
    var joint_at: Dict[Int, Int]
    # the world when the first thing was named
    var seen: Bool
    var late: Bool  # that was something just made, so it is in what follows
    var tick: Int
    var loads: Int
    var flags: Int
    var rest: Rest
    var kinds: List[Int]  # of every joint: finds the joints that went with a body and were not named
    var tables: Tables

    def __init__(out self, var name: String, merge_key: Int):
        self.name = name^
        self.merge_key = merge_key
        self.bodies = List[BodyBefore]()
        self.body_at = Dict[Int64, Int]()
        self.slot_was = Dict[Int, Int64]()
        self.parts = List[MeshPart]()
        self.grounds = List[Ground]()
        self.ground_at = Dict[Int64, Int]()
        self.joints = List[JointBefore]()
        self.joint_at = Dict[Int, Int]()
        self.seen = False
        self.late = False
        self.tick = 0
        self.loads = 0
        self.flags = 0
        self.rest = Rest()
        self.kinds = List[Int]()
        self.tables = Tables()

    def look(mut self, world: EmbedWorld, late: Bool = False):
        if self.seen:
            return
        self.seen = True
        self.late = late
        self.tick = world.tick
        self.loads = world.loads
        self.flags = read_flags(world.scene)
        self.rest.read(world)
        self.kinds = List[Int](capacity=len(world.scene.joints))
        for j in world.scene.joints:
            self.kinds.append(j.kind)
        self.tables = Tables(world)

    def add_body(mut self, world: EmbedWorld, h: Int64, existed: Bool):
        self.look(world, not existed)
        var i = unpack_body(h).index()
        var row = slot_row(world, i)
        var part = -1
        if existed and _has_part(row.shape.shape):
            part = len(self.parts)
            self.parts.append(MeshPart(world, i))
        self.body_at[h] = len(self.bodies)
        var dug = existed and row.shape.shape == SHAPE_HEIGHTFIELD
        self.bodies.append(BodyBefore(h, existed, row^, part))
        if existed:
            self.slot_was[i] = h
        if dug:
            ref f = world.scene.colliders.fields[field_of(world, h)]
            self.add_ground(world, h, List(range(f.nbx * f.nbz)))

    def _ground(mut self, h: Int64, nx: Int, nz: Int) -> Int:
        var k = self.ground_at.get(h, -1)
        if k < 0:
            k = len(self.grounds)
            self.ground_at[h] = k
            self.grounds.append(Ground(h, nx, nz))
        return k

    def add_ground(mut self, world: EmbedWorld, h: Int64, blocks: List[Int]):
        """Keep the heights of those `blocks` of heightfield `h` that are not kept yet."""
        if self.is_new(h):
            return  # it goes when the transaction is undone
        ref f = world.scene.colliders.fields[field_of(world, h)]
        var k = self._ground(h, f.nx, f.nz)
        for b in blocks:
            if self.grounds[k].take(b):
                f.read_block(b, self.grounds[k].h)

    def add_joint(mut self, world: EmbedWorld, slot: Int, existed: Bool) raises:
        var row = joint_at_rest(world, slot)
        self.look(world, not existed)
        if not existed:
            row.joint.kind = JOINT_BROKEN
        self.joint_at[slot] = len(self.joints)
        self.joints.append(JointBefore(slot, row^))

    def absorb(mut self, var inner: Level):
        """A transaction inside this one was committed: what it named belongs to this one now. For what both named, this
        one has the older state."""
        if not inner.seen:
            return
        if not self.seen:
            self.seen = True
            self.late = inner.late
            self.tick = inner.tick
            self.loads = inner.loads
            self.flags = inner.flags
            swap(self.rest, inner.rest)
            swap(self.kinds, inner.kinds)
            swap(self.tables, inner.tables)
        for b in inner.bodies:
            if b.handle in self.body_at:
                continue
            self.body_at[b.handle] = len(self.bodies)
            self.bodies.append(b.copy())
            if b.existed:
                self.slot_was[unpack_body(b.handle).index()] = b.handle
            if b.part >= 0:
                self.bodies[len(self.bodies) - 1].part = len(self.parts)
                self.parts.append(inner.parts[b.part].copy())
        for g in inner.grounds:
            if self.is_new(g.handle):
                continue
            var k = self._ground(g.handle, g.nx, g.nz)
            for i in range(len(g.blocks)):
                if self.grounds[k].take(g.blocks[i]):
                    for c in range(i * BLOCK_CORNERS, (i + 1) * BLOCK_CORNERS):
                        self.grounds[k].h.append(g.h[c])
        for j in inner.joints:
            if j.slot not in self.joint_at:
                self.joint_at[j.slot] = len(self.joints)
                self.joints.append(j.copy())

    def is_new(self, h: Int64) -> Bool:
        """Body `h` was made in this transaction."""
        var k = self.body_at.get(h, -1)
        return k >= 0 and not self.bodies[k].existed

    def then_in(self, world: EmbedWorld, slot: Int) -> Int64:
        """The body that was in `slot`."""
        var h = self.slot_was.get(slot, LOST)
        ref b = world.scene.bset
        if h == LOST and slot < len(b) and not b.is_removed(slot):
            var now = pack_body(b.id_of(slot))
            if not self.is_new(now):
                return now
        return h


# ------------------------------------------------------------------ a closed step


@fieldwise_init
struct BodyEdit(Copyable, ImplicitlyCopyable, Movable):
    """A body before and after. `before` and `after` are its rows in `Extra.images`; both -1: only the fields in `span`
    changed."""

    var handle: Int64
    var span: DiffSpan
    var before: Int
    var after: Int

    def in_place(self) -> Bool:
        return self.before < 0 and self.after < 0

    def only_named(self) -> Bool:
        """No field changed (kept so that a drag's next transaction finds the same bodies)."""
        return self.in_place() and self.span.n == 0

    def side(self, undo: Bool) -> Int:
        return self.before if undo else self.after


@fieldwise_init
struct JointEdit(Copyable, ImplicitlyCopyable, Movable):
    """The fields of joint slot `slot` that changed, and which bodies the joint held (`NOBODY` twice: it was not there)."""

    var slot: Int
    var span: DiffSpan
    var a_before: Int64
    var b_before: Int64
    var a_after: Int64
    var b_after: Int64

    def ends(self, undo: Bool) -> Tuple[Int64, Int64]:
        return (self.a_before, self.b_before) if undo else (self.a_after, self.b_after)


@fieldwise_init
struct SleepEdit(Copyable, ImplicitlyCopyable, Movable):
    var slot: Int
    var before: SleepState
    var after: SleepState


@fieldwise_init
struct Image(Copyable, Movable):
    """A whole body. `im.shape` names the shape's data by its row in the scene's tables when it was last there, `kept` by
    its row in `Extra.shelf`."""

    var im: BodyImage[QuatBody6]
    var kept: ColliderRow
    var user: UInt64
    var material: UInt32


@fieldwise_init
struct MeshEdit(Copyable, Movable):
    """An edit in place of the mesh or heightfield of `Step.bodies[body]`: its `parts` before and after, or only the part
    that has to be written because it does not follow from the body's pose."""

    var body: Int
    var before: List[MeshPart]  # none or one
    var after: List[MeshPart]
    var surfaces: List[Surface]  # none, or before and after


@fieldwise_init
struct GroundEdit(Copyable, Movable):
    """The blocks of heightfield `handle` in which a height changed, with `BLOCK_CORNERS` heights each before and after."""

    var handle: Int64
    var nx: Int
    var nz: Int
    var blocks: List[Int]
    var before: List[Real]
    var after: List[Real]

    def add(mut self, b: Int, before: List[Real], i: Int, after: List[Real], j: Int):
        """Take in block `b`, with its heights from `before[i]` and `after[j]` on, if they differ."""
        var same = True
        for c in range(BLOCK_CORNERS):
            same = same and before[i + c].to_bits() == after[j + c].to_bits()
        if same:
            return
        self.blocks.append(b)
        for c in range(BLOCK_CORNERS):
            self.before.append(before[i + c])
            self.after.append(after[j + c])


@fieldwise_init
struct RuleEdit(Copyable, ImplicitlyCopyable, Movable):
    var index: Int
    var before: RuleRow
    var after: RuleRow


@fieldwise_init
struct MaterialEdit(Copyable, ImplicitlyCopyable, Movable):
    var index: Int
    var before: MaterialRow
    var after: MaterialRow


struct Extra(Movable):
    """What only some steps have."""

    var images: List[Image]
    var shelf: ColliderSet  # the data of the images' shapes; no colliders
    var meshes: List[MeshEdit]
    var grounds: List[GroundEdit]
    var rules: List[RuleEdit]
    var materials: List[MaterialEdit]
    var drives: List[List[DriveRow]]  # none, or before and after

    def __init__(out self):
        self.images = List[Image]()
        self.shelf = ColliderSet()
        self.meshes = List[MeshEdit]()
        self.grounds = List[GroundEdit]()
        self.rules = List[RuleEdit]()
        self.materials = List[MaterialEdit]()
        self.drives = List[List[DriveRow]]()

    def add(mut self, world: EmbedWorld, row: SlotRow, part: List[MeshPart]) raises -> Int:
        """`row` is a body of `world`, now or earlier in the same transaction; `part` (none or one) is of the same time."""
        var kept = self.shelf.copy_geometry(world.scene.colliders, row.shape)
        var im = BodyImage[QuatBody6](
            row.body.copy(), row.shape, row.tier, List[Real](), Pose6(O, Quat.identity()), List[Real]()
        )
        if len(part) > 0:
            ref p = part[0]
            if kept.shape == SHAPE_TRIMESH and self.shelf.meshes[kept.mesh_id].v != p.v:
                _ = self.shelf.place_mesh(kept.mesh_id, p.v)
            self.shelf.set_surface_of(kept, p.surface)
            im.kin = p.kin.copy()
            im.kin_at = p.kin_at
        self.images.append(Image(im^, kept, row.user, row.material))
        return len(self.images) - 1

    def put_heights(mut self, k: Int, g: Ground):
        """Image `k` is of heightfield `g`, but with the heights it has now, and maybe the box: give it the ones of `g`."""
        ref row = self.images[k].kept
        ref f = self.shelf.fields[row.mesh_id]
        for i in range(len(g.blocks)):
            f.write_block(g.blocks[i], g.h, i * BLOCK_CORNERS)
        row.world_aabb = f.bounds_blocks()
        row.half = row.world_aabb.half_extents()

    def is_empty(self) -> Bool:
        return (
            len(self.images) + len(self.meshes) + len(self.grounds) + len(self.rules) + len(self.materials)
            + len(self.drives)
        ) == 0

    def bytes(self) -> Int:
        var n = size_of[Extra]() + self.shelf.geometry_bytes()
        for im in self.images:
            n += size_of[Image]() + size_of[Real]() * len(im.im.kin)
        for m in self.meshes:
            n += size_of[MeshEdit]()
            for p in m.before:
                n += _part_bytes(p)
            for p in m.after:
                n += _part_bytes(p)
            for s in m.surfaces:
                n += s.bytes()
        for g in self.grounds:
            n += size_of[GroundEdit]() + size_of[Int]() * len(g.blocks) + size_of[Real]() * (len(g.before) + len(g.after))
        n += len(self.rules) * size_of[RuleEdit]() + len(self.materials) * size_of[MaterialEdit]()
        for d in self.drives:
            n += len(d) * size_of[DriveRow]()
        return n


def _part_bytes(p: MeshPart) -> Int:
    return size_of[MeshPart]() + size_of[Real]() * (len(p.v) + len(p.kin)) + p.surface.bytes()


struct Step(Movable):
    var name: String
    var merge_key: Int
    var tick: Int  # the world's when the step was made; -1 when ticks ran inside it
    var flags_before: Int
    var flags_after: Int
    var bodies: List[BodyEdit]
    var joints: List[JointEdit]
    var diffs: FieldDiffs  # of the bodies and joints
    var rest: List[SleepEdit]  # ascending by slot
    var more: List[Extra]  # none or one
    var cost: Int  # what the log counts for it

    def __init__(out self, name: String, merge_key: Int):
        self.name = name
        self.merge_key = merge_key
        self.tick = -1
        self.flags_before = 0
        self.flags_after = 0
        self.bodies = List[BodyEdit]()
        self.joints = List[JointEdit]()
        self.diffs = FieldDiffs()
        self.rest = List[SleepEdit]()
        self.more = List[Extra]()
        self.cost = 0

    def is_empty(self) -> Bool:
        """Nothing was edited (who sleeps does not count)."""
        for e in self.bodies:
            if not e.only_named():
                return False
        for j in self.joints:
            if j.span.n > 0:
                return False
        return len(self.more) == 0

    def bytes(self) -> Int:
        var n = size_of[Step]() + self.name.byte_length() + self.diffs.bytes()
        n += len(self.bodies) * size_of[BodyEdit]() + len(self.joints) * size_of[JointEdit]()
        n += len(self.rest) * size_of[SleepEdit]()
        if len(self.more) > 0:
            n += self.more[0].bytes()
        return n

    def need_extra(mut self):
        if len(self.more) == 0:
            self.more.append(Extra())


# ------------------------------------------------------------------ recording


def close(level: Level, world: EmbedWorld, f: Fields) raises -> Step:
    """What changed since `level` was opened."""
    var st = Step(level.name, level.merge_key)
    if not level.seen:
        return st^
    if level.loads != world.loads:
        raise Error("UndoLog: the world was loaded or cleared inside the transaction, which is forgotten")
    st.tick = level.tick if world.tick == level.tick else -1
    st.flags_before = level.flags
    st.flags_after = read_flags(world.scene)
    for b in level.bodies:
        _close_body(st, level, b, world, f)
        if level.late and not b.existed and world.is_alive(b.handle):
            st.flags_before &= ~body_flags(world.scene, unpack_body(b.handle).index())
    _close_grounds(st, level, world)
    _close_joints(st, level, world, f)
    _close_tables(st, level, world)
    if not st.is_empty():
        _close_rest(st, level, world)
    return st^


def _close_body(mut st: Step, level: Level, b: BodyBefore, world: EmbedWorld, f: Fields) raises:
    var i = unpack_body(b.handle).index()
    var there = world.is_alive(b.handle)
    if not b.existed and not there:
        return
    var part = List[MeshPart]()
    if b.part >= 0:
        part.append(level.parts[b.part].copy())
    if b.existed and there:
        var now = slot_row(world, i)
        if b.row.shape.same_geometry(now.shape):
            var span = st.diffs.record(f.slot, b.row, now)
            var parts = len(part) > 0 and _close_part(st, b.row, part[0], world, i)
            if span.n > 0 or parts or st.merge_key != 0:
                st.bodies.append(BodyEdit(b.handle, span, -1, -1))
            return
    var e = BodyEdit(b.handle, NO_SPAN, -1, -1)
    if b.existed:
        st.need_extra()
        e.before = st.more[0].add(world, b.row, part)
        if b.handle in level.ground_at:
            st.more[0].put_heights(e.before, level.grounds[level.ground_at[b.handle]])
    if there:
        part.clear()
        if _has_part(world.scene.colliders.shape[i]):
            part.append(MeshPart(world, i))
        st.need_extra()
        e.after = st.more[0].add(world, slot_row(world, i), part)
    st.bodies.append(e)


def _close_part(mut st: Step, row: SlotRow, was: MeshPart, world: EmbedWorld, i: Int) -> Bool:
    """The part of an edit in place that is in the shape's data. A kinematic mesh that moved needs nothing: its vertices
    follow from the pose. They do not when it was never placed yet (its vertices are the ones it was made with)."""
    var now = MeshPart(world, i)
    var e = MeshEdit(len(st.bodies), List[MeshPart](), List[MeshPart](), List[Surface]())
    if was.surface != now.surface:
        e.surfaces.append(was.surface.copy())
        e.surfaces.append(now.surface.copy())
    var whole = was.kin != now.kin or (len(was.kin) == 0 and was.v != now.v)
    var old = whole
    if not whole and len(was.kin) > 0:
        var body = row.body.body.copy()
        body.set_pose(was.kin_at)
        old = placed_vertices(body, was.kin) != was.v
    if old:
        e.before.append(was.copy())
        e.before[0].surface = Surface()
    if whole:
        now.surface = Surface()
        e.after.append(now^)
    if not old and len(e.surfaces) == 0:
        return False
    st.need_extra()
    st.more[0].meshes.append(e^)
    return True


def _close_grounds(mut st: Step, level: Level, world: EmbedWorld):
    """Terrain edited in place. A heightfield that went or got other data has its heights in the images."""
    var now = List[Real](capacity=BLOCK_CORNERS)
    for g in level.grounds:
        var whole = not g.fits(world)
        for e in st.bodies:
            whole = whole or (e.handle == g.handle and not e.in_place())
        if whole:
            continue
        var out = GroundEdit(g.handle, g.nx, g.nz, List[Int](), List[Real](), List[Real]())
        ref f = world.scene.colliders.fields[field_of(world, g.handle)]
        for k in range(len(g.blocks)):
            now.clear()
            f.read_block(g.blocks[k], now)
            out.add(g.blocks[k], g.h, k * BLOCK_CORNERS, now, 0)
        if len(out.blocks) > 0:
            st.need_extra()
            st.more[0].grounds.append(out^)


def _close_joints(mut st: Step, level: Level, world: EmbedWorld, f: Fields) raises:
    ref sc = world.scene
    for j in level.joints:
        _close_joint(st, level, j.slot, j.row, world, f)
    if len(level.bodies) == 0:
        return
    var named = List[Bool](length=len(sc.bset), fill=False)
    var new = List[Bool](length=len(sc.bset), fill=False)
    for b in level.bodies:
        var i = unpack_body(b.handle).index()
        named[i] = True
        if not b.existed and world.is_alive(b.handle):
            new[i] = True
    for c in range(len(sc.joints)):
        ref j = sc.joints[c]
        var was = level.kinds[c] if c < len(level.kinds) else JOINT_BROKEN
        if level.late and j.kind != JOINT_BROKEN and (new[j.a] or new[j.b]):
            was = JOINT_BROKEN  # the body was not there, so neither was its joint
        if (was == JOINT_BROKEN) == (j.kind == JOINT_BROKEN) or c in level.joint_at or not (named[j.a] or named[j.b]):
            continue
        var old = joint_at_rest(world, c)
        old.joint.kind = was
        _close_joint(st, level, c, old, world, f)


def _close_joint(mut st: Step, level: Level, slot: Int, was: JointRow, world: EmbedWorld, f: Fields) raises:
    var now = joint_at_rest(world, slot)
    var e = JointEdit(slot, st.diffs.record(f.joint, was, now), NOBODY, NOBODY, NOBODY, NOBODY)
    if e.span.n == 0 and st.merge_key == 0:
        return
    if was.joint.kind != JOINT_BROKEN:
        e.a_before = level.then_in(world, was.joint.a)
        e.b_before = level.then_in(world, was.joint.b)
    if now.joint.kind != JOINT_BROKEN:
        e.a_after = pack_body(world.scene.bset.id_of(now.joint.a))
        e.b_after = pack_body(world.scene.bset.id_of(now.joint.b))
    if level.late and was.joint.kind == JOINT_BROKEN and (now.break_force < Real.MAX or now.break_torque < Real.MAX):
        st.flags_before &= ~FLAG_BREAK
    st.joints.append(e)


def _close_tables(mut st: Step, level: Level, world: EmbedWorld):
    var now = Tables(world)
    ref was = level.tables
    for k in range(max(len(was.rules), len(now.rules))):
        var a = was.rules[k] if k < len(was.rules) else RuleRow.free()
        var b = now.rules[k] if k < len(now.rules) else RuleRow.free()
        if level.late and level.is_new(a.body):
            a = RuleRow.free()
        if not a.same(b):
            st.need_extra()
            st.more[0].rules.append(RuleEdit(k, a, b))
    for k in range(max(len(was.materials), len(now.materials))):
        var a = was.materials[k] if k < len(was.materials) else MaterialRow.free()
        var b = now.materials[k] if k < len(now.materials) else MaterialRow.free()
        if a != b:
            st.need_extra()
            st.more[0].materials.append(MaterialEdit(k, a, b))
    var drives = List[DriveRow]()
    for d in was.drives:
        if not (level.late and (level.is_new(d.a) or level.is_new(d.b))):
            drives.append(d)
    if not _same_drives(drives, now.drives, True):
        st.need_extra()
        st.more[0].drives.append(drives^)
        st.more[0].drives.append(now.drives.copy())


def _close_rest(mut st: Step, level: Level, world: EmbedWorld):
    var n = len(world.scene.bset)
    var whole = List[Bool]()  # put in from an image, which starts it awake: the state is written even if it did not change
    for e in st.bodies:
        if not e.in_place():
            if len(whole) == 0:
                whole = List[Bool](length=n, fill=False)
            whole[unpack_body(e.handle).index()] = True
    for i in range(n):
        var a = level.rest.at(i)
        var b = _sleep_of(world, i)
        if a != b or (len(whole) > 0 and whole[i]):
            st.rest.append(SleepEdit(i, a, b))


def join(mut a: Step, b: Step, f: Fields) -> Bool:
    """Make `a` followed by `b` one step. False, with `a` as it was, when they are not two parts of one drag: the same merge
    key, the same bodies and joints, and nothing made, removed or given another shape."""
    if a.merge_key == 0 or a.merge_key != b.merge_key or not _is_drag(a) or not _is_drag(b):
        return False
    if len(a.bodies) != len(b.bodies) or len(a.joints) != len(b.joints):
        return False
    for i in range(len(a.bodies)):
        if a.bodies[i].handle != b.bodies[i].handle:
            return False
    for i in range(len(a.joints)):
        if a.joints[i].slot != b.joints[i].slot:
            return False
    if len(a.more) > 0 and len(b.more) > 0 and len(a.more[0].drives) > 0 and len(b.more[0].drives) > 0:
        if not _same_drives(a.more[0].drives[1], b.more[0].drives[0], False):
            return False
    var all = FieldDiffs()
    for i in range(len(a.bodies)):
        a.bodies[i].span = all.join(f.slot, a.diffs, a.bodies[i].span, b.diffs, b.bodies[i].span)
    for i in range(len(a.joints)):
        a.joints[i].span = all.join(f.joint, a.diffs, a.joints[i].span, b.diffs, b.joints[i].span)
    a.diffs = all^
    if len(b.more) > 0:
        a.need_extra()
        _join_extra(a.more[0], b.more[0])
        _join_grounds(a.more[0], b.more[0])
        if a.more[0].is_empty():
            a.more.clear()
    a.flags_after = b.flags_after
    _join_rest(a, b)
    return True


def _is_drag(st: Step) -> Bool:
    """Everything the step names is there before and after it, with the same shape."""
    for e in st.bodies:
        if not e.in_place():
            return False
    for j in st.joints:
        if j.a_before == NOBODY or j.a_after == NOBODY:
            return False
    if len(st.more) > 0:
        ref x = st.more[0]
        for r in x.rules:
            if r.before.body == NOBODY or r.before.body != r.after.body:
                return False
        if len(x.drives) > 0 and not _same_drives(x.drives[0], x.drives[1], False):
            return False
    return True


def _join_extra(mut a: Extra, b: Extra):
    """For each entry the state before from the first step that has it and the state after from the last; what ends as it
    began is dropped."""
    var meshes = List[MeshEdit]()
    for m in b.meshes:
        var k = 0
        while k < len(a.meshes) and a.meshes[k].body != m.body:
            k += 1
        if k == len(a.meshes):
            a.meshes.append(m.copy())
            continue
        ref e = a.meshes[k]
        if len(e.before) == 0:
            e.before = m.before.copy()
        if len(m.after) > 0:  # none: the vertices follow from the pose, with the frame `e.after` has
            e.after = m.after.copy()
        if len(e.surfaces) == 0:
            e.surfaces = m.surfaces.copy()
        elif len(m.surfaces) > 0:
            e.surfaces[1] = m.surfaces[1].copy()
    for m in a.meshes:
        var e = m.copy()
        if len(e.before) > 0 and len(e.after) > 0 and e.before[0].v == e.after[0].v and e.before[0].kin == e.after[0].kin:
            e.before.clear()
            e.after.clear()
        if len(e.surfaces) > 0 and e.surfaces[0] == e.surfaces[1]:
            e.surfaces.clear()
        if len(e.before) + len(e.after) + len(e.surfaces) > 0:
            meshes.append(e^)
    a.meshes = meshes^

    var rules = List[RuleEdit]()
    for r in b.rules:
        var k = 0
        while k < len(a.rules) and a.rules[k].index != r.index:
            k += 1
        if k == len(a.rules):
            a.rules.append(r)
        a.rules[k].after = r.after
    for r in a.rules:
        if not r.before.same(r.after):
            rules.append(r)
    a.rules = rules^

    var materials = List[MaterialEdit]()
    for m in b.materials:
        var k = 0
        while k < len(a.materials) and a.materials[k].index != m.index:
            k += 1
        if k == len(a.materials):
            a.materials.append(m)
        a.materials[k].after = m.after
    for m in a.materials:
        if m.before != m.after:
            materials.append(m)
    a.materials = materials^

    if len(b.drives) > 0:
        if len(a.drives) == 0:
            a.drives.append(b.drives[0].copy())
            a.drives.append(b.drives[1].copy())
        a.drives[1] = b.drives[1].copy()
        if _same_drives(a.drives[0], a.drives[1], True):
            a.drives.clear()


def _join_grounds(mut a: Extra, b: Extra):
    """By corner, so that what was dug between the two steps is part of neither."""
    for g in b.grounds:
        var k = 0
        while k < len(a.grounds) and a.grounds[k].handle != g.handle:
            k += 1
        if k == len(a.grounds):
            a.grounds.append(g.copy())
            continue
        ref e = a.grounds[k]
        var at = Dict[Int, Int]()
        for i in range(len(e.blocks)):
            at[e.blocks[i]] = i
        for i in range(len(g.blocks)):
            var j = at.get(g.blocks[i], -1)
            if j < 0:
                e.add(g.blocks[i], g.before, i * BLOCK_CORNERS, g.after, i * BLOCK_CORNERS)
                continue
            for c in range(BLOCK_CORNERS):
                var x = j * BLOCK_CORNERS + c
                var y = i * BLOCK_CORNERS + c
                if g.before[y].to_bits() == g.after[y].to_bits():
                    continue
                if e.before[x].to_bits() == e.after[x].to_bits():
                    e.before[x] = g.before[y]
                e.after[x] = g.after[y]
    var grounds = List[GroundEdit]()
    for g in a.grounds:
        var e = GroundEdit(g.handle, g.nx, g.nz, List[Int](), List[Real](), List[Real]())
        for i in range(len(g.blocks)):
            e.add(g.blocks[i], g.before, i * BLOCK_CORNERS, g.after, i * BLOCK_CORNERS)
        if len(e.blocks) > 0:
            grounds.append(e^)
    a.grounds = grounds^


def _join_rest(mut a: Step, b: Step):
    if a.tick < 0 or a.tick != b.tick:  # ticks ran in between, so the sleep state from before is not one to go back to
        a.tick = -1
        a.rest.clear()
        return
    var rest = List[SleepEdit]()
    var i = 0
    var j = 0
    while i < len(a.rest) or j < len(b.rest):
        var x = a.rest[i].slot if i < len(a.rest) else Int.MAX
        var y = b.rest[j].slot if j < len(b.rest) else Int.MAX
        var e = a.rest[i] if x <= y else b.rest[j]
        if x <= y:
            i += 1
        if y <= x:
            e.after = b.rest[j].after
            j += 1
        if e.before != e.after:
            rest.append(e)
    a.rest = rest^


# ------------------------------------------------------------------ applying


struct Bodies(Movable):
    """Which bodies are there once a step is applied."""

    var gone: List[Bool]  # by slot; empty for none
    var back: Dict[Int, Int64]

    def __init__(out self, st: Step, world: EmbedWorld, undo: Bool) raises:
        """Raises when they cannot be."""
        self.gone = List[Bool]()
        self.back = Dict[Int, Int64]()
        ref bs = world.scene.bset
        for e in st.bodies:
            if e.only_named():
                continue
            var i = unpack_body(e.handle).index()
            var here = e.in_place() or e.side(not undo) >= 0
            if here and not world.is_alive(e.handle):
                raise Error("UndoLog: a body of this step was removed since, outside the log")
            if here and not e.in_place() and e.side(undo) < 0:
                if len(self.gone) == 0:
                    self.gone = List[Bool](length=len(bs), fill=False)
                self.gone[i] = True
            if not here:
                self.back[i] = e.handle
        for x in self.back.items():
            if x.key >= len(bs):
                raise Error("UndoLog: the world does not have the slot of a body of this step")
            if not self.is_gone(x.key) and (not bs.is_removed(x.key) or unpack_body(x.value).gen >= bs.generation[x.key]):
                raise Error("UndoLog: another body is in the slot of a body of this step")

    def is_gone(self, i: Int) -> Bool:
        return len(self.gone) > 0 and self.gone[i]

    def has(self, world: EmbedWorld, h: Int64) raises -> Bool:
        if h < 0:
            return False
        var i = unpack_body(h).index()
        if i in self.back:
            return self.back[i] == h
        return world.is_alive(h) and not self.is_gone(i)


def check(st: Step, world: EmbedWorld, undo: Bool) raises:
    """Raise when something done outside the log is in the way of the step."""
    ref sc = world.scene
    var then = Bodies(st, world, undo)
    var off = Dict[Int, Bool]()  # joints the step takes away
    for j in st.joints:
        if j.span.n == 0:
            continue
        if j.slot >= len(sc.joints):
            raise Error("UndoLog: the world does not have a joint of this step")
        var ends = j.ends(undo)
        if ends[0] == NOBODY:
            off[j.slot] = True
        elif sc.joints[j.slot].kind == JOINT_BROKEN and not (then.has(world, ends[0]) and then.has(world, ends[1])):
            raise Error("UndoLog: a body that a joint of this step holds is not there any more")
    if len(then.gone) > 0:
        for c in range(len(sc.joints)):
            ref j = sc.joints[c]
            if j.kind != JOINT_BROKEN and (then.gone[j.a] or then.gone[j.b]) and c not in off:
                raise Error("UndoLog: a joint made outside the log holds a body of this step")
        if world.fracture_on:
            for k in range(len(world.fracture.bid)):
                if world.fracture.alive[k] and world.fracture.nbond[k] > 0 and then.gone[world.fracture.bid[k].index()]:
                    raise Error("UndoLog: a body of this step is a welded fragment of the fractured object")
    var driven = len(st.more) > 0 and len(st.more[0].drives) > 0
    if driven:
        if not _same_drives(_drives(world), st.more[0].drives[1 if undo else 0], False):
            raise Error("UndoLog: drives were added or removed since, outside the log")
        for d in st.more[0].drives[0 if undo else 1]:
            if not then.has(world, d.a) or not then.has(world, d.b):
                raise Error("UndoLog: a body of a drive of this step is not there any more")
    elif len(then.gone) > 0:
        for d in sc.drives:
            if then.gone[d.a] or then.gone[d.b]:
                raise Error("UndoLog: a drive made outside the log holds a body of this step")
    if len(st.more) == 0:
        return
    ref x = st.more[0]
    for r in x.rules:
        if _rule(world, r.index).body != (r.after if undo else r.before).body:
            raise Error("UndoLog: a contact rule of this step was replaced since, outside the log")
        var body = (r.before if undo else r.after).body
        if body != NOBODY and not then.has(world, body):
            raise Error("UndoLog: the body of a contact rule of this step is not there any more")
    for m in x.meshes:
        _check_mesh(m, st.bodies[m.body].handle, world)
    for g in x.grounds:
        if not _is_field(world, g.handle, g.nx, g.nz):
            raise Error("UndoLog: a heightfield of this step was removed or replaced since, outside the log")


def _check_mesh(m: MeshEdit, h: Int64, world: EmbedWorld) raises:
    if not world.is_alive(h):
        raise Error("UndoLog: a body of this step was removed since, outside the log")
    var now = MeshPart(world, unpack_body(h).index())
    var same = True
    for p in m.before:
        same = same and len(p.v) == len(now.v)
    for s in m.surfaces:
        same = same and len(s.active) == len(now.surface.active)
    if not same:
        raise Error("UndoLog: a mesh of this step was replaced since, outside the log")


def apply(mut st: Step, mut world: EmbedWorld, undo: Bool, f: Fields) raises:
    """Put the world on the side of the step from before it (`undo`) or after it."""
    var exact = st.tick >= 0 and st.tick == world.tick  # no tick since: who slept then sleeps again, exactly so
    for r in st.rest:
        exact = exact and _sleep_of(world, r.slot) == (r.after if undo else r.before)
    var cache = List[ContactConstraint]()  # aside, so it is searched once and not for every body
    swap(cache, world.scene.cache)
    var cold = List[Int]()  # slots whose contacts of the last step are forgotten
    var wake = List[Int]()

    var drives = List[AngularDrive]()
    if len(st.more) > 0 and len(st.more[0].drives) > 0:
        swap(drives, world.scene.drives)  # none while bodies go: a driven one cannot be removed
    _apply_joints(st, world, undo, f, False, wake)
    _apply_bodies(st, world, undo, exact, cold, wake)
    _apply_fields(st, world, undo, f, cold, wake)
    if len(st.more) > 0:
        _apply_extra(st.more[0], st.bodies, world, undo, wake)
        if len(st.more[0].drives) > 0:
            _apply_drives(st.more[0].drives[0 if undo else 1], st.more[0].drives[1 if undo else 0], drives, world)
    _apply_joints(st, world, undo, f, True, wake)
    settle_flags(world.scene, st.flags_before if undo else st.flags_after)

    if exact and len(st.rest) > 0:
        for r in st.rest:
            var x = r.before if undo else r.after
            world.scene.bset.sleeping[r.slot] = x.sleeping
            world.scene.bset.sleep_timer[r.slot] = x.timer
            world.scene.bset.island[r.slot] = x.island
        world.scene.bset.sleep_mixed = True  # #180: single bodies were put to sleep
    elif not exact and len(wake) > 0:
        wake_islands(world.scene.bset, wake)
    if len(cold) > 0 and len(cache) > 0:
        var forget = List[Bool](length=len(world.scene.bset), fill=False)
        for i in cold:
            forget[i] = True
        for c in cache:
            if not forget[c.a] and not forget[c.b]:
                world.scene.cache.append(c)
    else:
        swap(cache, world.scene.cache)
    world.scene._refresh_kinematic_meshes()
    world.ents.plan.ok = False


def _apply_joints(st: Step, mut world: EmbedWorld, undo: Bool, f: Fields, there: Bool, mut wake: List[Int]) raises:
    """The joints that are there afterwards, or those that are not: bodies come and go in between."""
    var slots = List[Int]()
    var rows = List[JointRow]()
    for j in st.joints:
        if j.span.n == 0 or (j.ends(undo)[0] != NOBODY) != there:
            continue
        var r = joint_at_rest(world, j.slot)
        st.diffs.write(f.joint, j.span, r, not undo)
        slots.append(j.slot)
        rows.append(r)
        for i in [r.joint.a, r.joint.b]:
            if not world.scene.bset.is_removed(i):
                wake.append(i)
    world.scene.set_joint_rows(slots, rows)


def _apply_bodies(
    mut st: Step, mut world: EmbedWorld, undo: Bool, exact: Bool, mut cold: List[Int], mut wake: List[Int]
) raises:
    """Bodies removed, made, or given another shape."""
    var gone = List[Int]()
    for e in st.bodies:
        if not e.in_place() and e.side(undo) < 0:
            gone.append(unpack_body(e.handle).index())
    if not exact and len(gone) > 0:
        wake_islands(world.scene.bset, gone)
    for e in st.bodies:
        if not e.in_place() and e.side(undo) < 0:
            world.remove(e.handle)
    cold.extend(gone^)
    for e in st.bodies:
        var k = e.side(undo)
        if k < 0:
            continue
        var i = unpack_body(e.handle).index()
        ref x = st.more[0]
        x.images[k].im.shape = _shape_data(world, x, k)
        write_image(world.scene, unpack_body(e.handle), x.images[k].im)
        _put_host(world, e.handle, x.images[k].user, x.images[k].material)
        cold.append(i)
        wake.append(i)


def _shape_data(mut world: EmbedWorld, x: Extra, k: Int) -> ColliderRow:
    """The shape of image `k` with the row of the scene's tables that has its data: the one it had last, if the data is
    still there, else of a new copy."""
    ref kept = x.images[k].kept
    var last = x.images[k].im.shape
    # the data of a mesh or heightfield can be edited in place, so two bodies must not share it
    if not world.scene.colliders.same_data(last, x.shelf, kept) or (_has_part(last.shape) and _in_use(world, last)):
        return world.scene.colliders.copy_geometry(x.shelf, kept)
    var out = kept
    out.hull_id = last.hull_id
    out.mesh_id = last.mesh_id
    return out


def _in_use(world: EmbedWorld, r: ColliderRow) -> Bool:
    ref sc = world.scene
    for j in range(len(sc.bset)):
        if sc.colliders.mesh_id[j] == r.mesh_id and sc.colliders.shape[j] == r.shape and not sc.bset.is_removed(j):
            return True
    return False


def _put_host(mut world: EmbedWorld, h: Int64, user: UInt64, material: UInt32) raises:
    if user != world.get_user(h):
        world.set_user(h, user)
    if material != world.get_material(h):
        world.set_material(h, material)


def _apply_fields(st: Step, mut world: EmbedWorld, undo: Bool, f: Fields, mut cold: List[Int], mut wake: List[Int]) raises:
    """Bodies changed in place."""
    for e in st.bodies:
        if e.span.n == 0:
            continue
        var i = unpack_body(e.handle).index()
        var wants = f.wants_of(st.diffs, e.span)
        var row = slot_row(world, i)
        st.diffs.write(f.slot, e.span, row, not undo)
        if (wants & W_BODY) != 0:
            world.scene.bset.set_row(i, row.body)
        if (wants & W_SHAPE) != 0:
            world.scene.colliders.set_row(i, row.shape)
        if (wants & W_TIER) != 0 and i < len(world.scene.tier_of) and row.tier < len(world.scene.tier_period):
            world.scene.tier_of[i] = row.tier
        if (wants & W_HOST) != 0:
            _put_host(world, e.handle, row.user, row.material)
        if (wants & W_COLD) != 0:
            cold.append(i)
        if (wants & W_WAKE) != 0:
            wake.append(i)


def _apply_extra(x: Extra, bodies: List[BodyEdit], mut world: EmbedWorld, undo: Bool, mut wake: List[Int]) raises:
    ref sc = world.scene
    for m in x.meshes:
        var i = unpack_body(bodies[m.body].handle).index()
        if undo:
            for p in m.before:
                _put_part(world, i, p)
        else:
            for p in m.after:
                _put_part(world, i, p)
        if len(m.surfaces) > 0:
            sc.colliders.set_surface(i, m.surfaces[0 if undo else 1])
    for g in x.grounds:
        if undo:
            sc.colliders.write_heights(unpack_body(g.handle).index(), g.blocks, g.after, g.before)
        else:
            sc.colliders.write_heights(unpack_body(g.handle).index(), g.blocks, g.before, g.after)
        _wake_over(world, g, wake)
    for r in x.rules:
        while len(sc.rules) <= r.index:
            sc.rules.append(RuleRow.free().rule)
        sc.rules[r.index] = (r.before if undo else r.after).rule
    sc._trim_rules()
    for m in x.materials:
        _put_material(world, m.index, m.before if undo else m.after)


def _put_part(mut world: EmbedWorld, i: Int, p: MeshPart) raises:
    ref sc = world.scene
    if len(p.kin) > 0:
        sc._put_kin(i, p.kin.copy(), p.kin_at)
    else:
        sc._drop_kin(i)
    if sc.colliders.meshes[sc.colliders.mesh_id[i]].v != p.v:
        sc.colliders.move_trimesh(i, p.v)


def _wake_over(world: EmbedWorld, g: GroundEdit, mut wake: List[Int]):
    """The sleeping bodies above the corners that changed, or less than a cell beside them."""
    ref sc = world.scene
    ref f = sc.colliders.fields[field_of(world, g.handle)]
    var lo = List[Vec3]()  # for each block the rectangle that changed, in x and z
    var hi = List[Vec3]()
    for k in range(len(g.blocks)):
        var ix0, _, iz0, _ = f.block_corners(g.blocks[k])
        lo.append(Vec3(Real.MAX, 0, Real.MAX, 0))
        hi.append(Vec3(-Real.MAX, 0, -Real.MAX, 0))
        for c in range(BLOCK_CORNERS):
            var i = k * BLOCK_CORNERS + c
            if g.before[i].to_bits() != g.after[i].to_bits():
                var x = f.ox + Real(ix0 + c % BLOCK_SIDE) * f.cell
                var z = f.oz + Real(iz0 + c // BLOCK_SIDE) * f.cell
                lo[k] = min(lo[k], Vec3(x - f.cell, 0, z - f.cell, 0))
                hi[k] = max(hi[k], Vec3(x + f.cell, 0, z + f.cell, 0))
    for i in range(len(sc.bset)):
        if not sc.bset.sleeping[i] or not sc.bset.is_dynamic(i):
            continue
        var bb = sc.colliders.fat_aabb(i, sc._pose(i), O, 0)
        for k in range(len(lo)):
            if bb.min[0] <= hi[k][0] and bb.max[0] >= lo[k][0] and bb.min[2] <= hi[k][2] and bb.max[2] >= lo[k][2]:
                wake.append(i)
                break


def _apply_drives(target: List[DriveRow], source: List[DriveRow], now: List[AngularDrive], mut world: EmbedWorld):
    """The drives of `target`. One the edit did not change keeps what the game set it to since."""
    for k in range(len(target)):
        var kept = k < len(source) and target[k].same(source[k])
        world.scene.drives.append(now[k] if kept else target[k].drive)


def _put_material(mut world: EmbedWorld, k: Int, row: MaterialRow):
    """Entry `k` of the surface materials; the lists end with the last one that was set."""
    ref sc = world.scene
    if k < len(sc.material_mu) or row.mu >= 0:
        while len(sc.material_mu) <= k:
            sc.material_mu.append(-1)
        sc.material_mu[k] = row.mu
        while len(sc.material_mu) > 0 and sc.material_mu[len(sc.material_mu) - 1] < 0:
            _ = sc.material_mu.pop()
    if k < len(sc.material_hz) or row.hz >= 0:
        while len(sc.material_hz) <= k:
            sc.material_hz.append(-1)
            sc.material_zeta.append(0)
        sc.material_hz[k] = row.hz
        sc.material_zeta[k] = row.zeta
        while len(sc.material_hz) > 0 and sc.material_hz[len(sc.material_hz) - 1] < 0:
            _ = sc.material_hz.pop()
            _ = sc.material_zeta.pop()
