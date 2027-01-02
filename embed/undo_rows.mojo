"""What `embed.undo.UndoLog` keeps of each kind of thing in the world, as it is at one time (ROADMAP 17.43): the row of a
body, of a joint, of a contact rule, the heights of a piece of terrain. `embed.undo_step` compares two of them."""

from diag.bytes import FNV_OFFSET, fold
from collision.collider_set import ColliderRow, Surface, ShapeKind
from collision.trimesh import BLOCK_CORNERS
from ecs.field_diff import DiffSpan, FieldDiffs, RowFields
from ecs.entity import Entity
from ecs.schema import schema_of
from ecs.transform import Transform
from embed.entities import BodyLocal, EntityDim, EntityPersistent, EntityPose, NOWHERE
from embed.world import EmbedWorld, pack_body, unpack_body
from geometry.quat import Quat
from geometry.vec import Real, Vec3
from physics.body_set import BodyId, BodyRow
from physics.contact6 import ContactRule
from physics.joint_ext import JointRow
from physics.joints6 import AngularDrive
from physics.rigid6 import Pose6, QuatBody6
from embed.world_error import WorldError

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
    var asset: UInt64


def slot_row(world: EmbedWorld, i: Int) -> SlotRow:
    ref sc = world.scene
    var gen = sc.bset.generation[i]
    var user = world.user[i] if i < len(world.user) and world.user_gen[i] == gen else UInt64(0)
    var material = world.material[i] if i < len(world.material) and world.material_gen[i] == gen else UInt32(0)
    return SlotRow(sc.bset.row(i), sc.colliders.row(i), sc.body_tier(i), user, material, world.asset_of(i))


@fieldwise_init
struct EntityRow(Copyable, ImplicitlyCopyable, Movable):
    """Everything the world keeps about an entity but its edges."""

    var dim: Int
    var plane: Int
    var tags: UInt64
    var persistent: Bool
    var slot: Int  # its body, -1 for none
    var gen: UInt32
    var carried: Bool  # the body follows the entity's parent
    var fixed: Bool
    var local: EntityPose  # in the parent's frame; of an entity whose body does not follow: nothing
    var at: EntityPose

    @staticmethod
    def fresh(id: BodyId) -> Self:
        """The entity the world makes for body `id` by itself."""
        return Self(3, -1, 0, False, id.slot, id.gen, False, False, EntityPose(O, Quat.identity()), NOWHERE)


def entity_row(world: EmbedWorld, e: Entity) -> EntityRow:
    ref ents = world.ents
    var out = EntityRow.fresh(ents.body(e))
    var d = ents.ecs.get[EntityDim](e)
    out.dim = d.dim
    out.plane = d.plane
    out.tags = ents.tags(e)
    out.persistent = ents.ecs.has[EntityPersistent](e)
    if out.slot < 0:
        var t = ents.ecs.get[Transform](e)
        out.local = EntityPose(t.translation, t.rotation)
    elif ents.follows(e, world.scene.bset):
        var b = ents.ecs.get[BodyLocal](e)
        out.carried = True
        out.fixed = b.fixed
        out.local = b.local
        out.at = b.at
    return out


def _wants(path: String) -> Int:
    if path == "user" or path == "material" or path == "asset":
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
    var driven: List[Bool]  # the fields of `slot` that following a parent changes, some of them only as time goes on
    var joint: RowFields
    var entity: RowFields
    var placed: List[Bool]  # the fields of `entity` that say where it is

    def __init__(out self):
        self.slot = RowFields(schema_of[SlotRow]())
        self.joint = RowFields(schema_of[JointRow]())
        self.entity = RowFields(schema_of[EntityRow]())
        self.wants = List[Int]()
        self.driven = List[Bool]()
        for p in self.slot.path:
            self.wants.append(_wants(p))
            self.driven.append(
                p == "body.motion"
                or p.startswith("body.body.pos")
                or p.startswith("body.body.q.")
                or p == "body.body.vel"
                or p == "body.body.omega"
            )
        self.placed = List[Bool]()
        for p in self.entity.path:
            self.placed.append(p == "carried" or p.startswith("local.") or p.startswith("at."))

    def wants_of(self, d: FieldDiffs, s: DiffSpan) -> Int:
        var out = 0
        for k in range(s.first, s.first + s.n):
            out |= self.wants[Int(d.field[k])]
        return out


# ------------------------------------------------------------------ parts of the world at one time


struct MeshPart(Copyable, Movable):
    """What an edit can change in place about a triangle mesh or heightfield, but for the heights (`Ground`). Empty for
    every other shape."""

    var v: List[Real]  # a mesh's vertices, a heightfield's origin (`ColliderSet.place_of`)
    var kin: List[Real]  # the same in the body's frame, of one that moves with its body
    var kin_at: Pose6  # the pose that put them at `v`
    var surface: Surface

    def __init__(out self, world: EmbedWorld, i: Int):
        ref sc = world.scene
        var r = sc.colliders.row(i)
        self.v = sc.colliders.place_of(r)
        self.kin = List[Real]()
        self.kin_at = Pose6(O, Quat.identity())
        self.surface = sc.colliders.surface_of(r)
        if has_part(r.shape):
            var k = sc._kin_index(i)
            if k >= 0:
                self.kin = sc.kin_local[k].copy()
                self.kin_at = sc.kin_at[k]


def has_part(shape: ShapeKind) -> Bool:
    return shape == ShapeKind.trimesh or shape == ShapeKind.heightfield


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
        return is_field(world, self.handle, self.nx, self.nz)


def is_field(world: EmbedWorld, h: Int64, nx: Int, nz: Int) -> Bool:
    """`h` is a live heightfield of this size."""
    if not world.is_alive(h) or world.scene.colliders.shape[unpack_body(h).index()] != ShapeKind.heightfield:
        return False
    ref f = world.scene.colliders.fields[field_of(world, h)]
    return f.nx == nx and f.nz == nz


struct Rest(Movable):
    """The columns that say who sleeps."""

    var sleeping: List[Bool]
    var timer: List[Real]
    var island: List[Int]

    def __init__(out self, world: EmbedWorld):
        ref b = world.scene.bset
        self.sleeping = b.sleeping.copy()
        self.timer = b.sleep_timer.copy()
        self.island = b.island.copy()

    def at(self, i: Int) -> SleepState:
        if i >= len(self.sleeping):
            return SleepState(False, 0, -1)
        return SleepState(self.sleeping[i], self.timer[i], self.island[i])

    def same(self, world: EmbedWorld, lo: Int, hi: Int) -> Bool:
        """Are the slots `lo` to `hi` - 1 still as they were? For a world with many bodies of which few woke: the loops
        have no early end, so the compiler compares several slots at once."""
        ref b = world.scene.bset
        if hi > len(self.sleeping) or hi > len(b):
            return False
        var other = False
        for i in range(lo, hi):
            other |= self.sleeping.unsafe_get(i) != b.sleeping.unsafe_get(i)
        for i in range(lo, hi):
            other |= self.timer.unsafe_get(i) != b.sleep_timer.unsafe_get(i)
        for i in range(lo, hi):
            other |= self.island.unsafe_get(i) != b.island.unsafe_get(i)
        return not other


@fieldwise_init
struct SleepState(Copyable, Equatable, ImplicitlyCopyable, Movable):
    var sleeping: Bool
    var timer: Real
    var island: Int

    def __eq__(self, o: Self) -> Bool:
        return self.sleeping == o.sleeping and self.timer == o.timer and self.island == o.island


def sleep_of(world: EmbedWorld, i: Int) -> SleepState:
    ref b = world.scene.bset
    if i >= len(b):
        return SleepState(False, 0, -1)
    return SleepState(b.sleeping[i], b.sleep_timer[i], b.island[i])


def _mix(var h: UInt64, v: Vec3, n: Int) -> UInt64:
    """FNV-1a, by number instead of by byte."""
    for k in range(n):
        h = fold(h, UInt64(v[k].to_bits()))
    return h


def _pose_bits(p: Vec3, q: Quat) -> UInt64:
    return _mix(_mix(FNV_OFFSET, p, 3), Vec3(q.x, q.y, q.z, q.w), 4)


def _stand(b: QuatBody6, force: Vec3, torque: Vec3, can_sleep: Bool) -> UInt64:
    var h = _mix(_mix(_pose_bits(b.pos, b.q), b.vel, 3), b.omega, 3)
    return _mix(_mix(h, force, 3), torque, 3) ^ UInt64(Int(can_sleep))


def stand(r: BodyRow[QuatBody6]) -> UInt64:
    """Where a body is, how it moves, what pushes it and whether it may sleep, as one number."""
    return _stand(r.body, r.force, r.torque, r.can_sleep)


def stand_of(world: EmbedWorld, i: Int) -> UInt64:
    """`stand` of the body in slot `i`; 0 when there is none."""
    ref b = world.scene.bset
    if i >= len(b) or b.is_removed(i):
        return 0
    return _stand(b.bodies[i], b.force[i], b.torque[i], b.can_sleep[i])


def due_of(world: EmbedWorld, e: Entity) -> UInt64:
    """Where the next tick takes the body of `e`, which follows its parent, as one number. 0 when it is there already, or
    follows nobody."""
    if not world.ents.follows(e, world.scene.bset):
        return 0
    var to = world.ents.world_pose(e, world.scene.bset)
    ref b = world.scene.bset.bodies[world.ents.body(e).index()]
    return UInt64(0) if to.same(EntityPose(b.position(), b.rotation())) else _pose_bits(to.pos, to.rot)


@fieldwise_init
struct RuleRow(Copyable, ImplicitlyCopyable, Movable):
    """An entry of the contact rules with the handle of its body: the entry itself names only the slot."""

    var rule: ContactRule
    var body: Int64

    @staticmethod
    def free() -> Self:
        return Self(ContactRule.free(), NOBODY)

    def same(self, o: Self) -> Bool:
        return self.body == o.body and self.rule == o.rule


def rule_row(world: EmbedWorld, k: Int) -> RuleRow:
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

    def __init__(out self, world: EmbedWorld):
        self.rules = List[RuleRow]()
        self.materials = List[MaterialRow]()
        ref sc = world.scene
        for k in range(len(sc.rules)):
            self.rules.append(rule_row(world, k))
        for i in range(max(len(sc.material_mu), len(sc.material_hz))):
            var row = MaterialRow.free()
            if i < len(sc.material_mu):
                row.mu = sc.material_mu[i]
            if i < len(sc.material_hz):
                row.hz = sc.material_hz[i]
                row.zeta = sc.material_zeta[i]
            self.materials.append(row)
        self.drives = drive_rows(world)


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


def drive_rows(world: EmbedWorld) -> List[DriveRow]:
    ref sc = world.scene
    var out = List[DriveRow](capacity=len(sc.drives))
    for d in sc.drives:
        var row = DriveRow(d, pack_body(sc.bset.id_of(d.a)), pack_body(sc.bset.id_of(d.b)))
        row.drive.acc = O
        out.append(row)
    return out^


def same_drives(a: List[DriveRow], b: List[DriveRow], values: Bool) -> Bool:
    """The same list; without `values` only whether the same bodies are driven."""
    if len(a) != len(b):
        return False
    for k in range(len(a)):
        if a[k].a != b[k].a or a[k].b != b[k].b or (values and not a[k].same(b[k])):
            return False
    return True


def joint_at_rest(world: EmbedWorld, c: Int) raises WorldError -> JointRow:
    """Joint slot `c` without the impulses of the last step."""
    var r = world.scene.joint_row(c)
    r.joint.acc = O
    r.joint.acc_ang = O
    r.ext = r.ext.at_rest()
    return r
