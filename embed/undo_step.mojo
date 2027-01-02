"""One step of `embed.undo.UndoLog` (ROADMAP 17.43): what it holds and how it is made.

`close` compares an open transaction (`embed.undo_level.Level`) with the world and makes a `Step` of what differs:

  a body that is there before and after     the bytes of the fields that changed, so an undo leaves alone what the
                                            simulation did to the others since
  a body removed, made, or given a shape    its row before and / or after, and a copy of the shape's vertices, triangles,
  with other data                           heights or children, so the step does not depend on the scene's tables
  entities and the edges between them       see `embed.undo_tree`
  a joint                                   the fields that changed; removing one changes only its kind, the slot keeps
                                            the rest
  terrain                                   the blocks of 16 x 16 corners in which a height changed; only those corners
                                            are written back
  contact rules, surface materials          by entry
  drives                                    the whole list
  a rope                                    the whole rope, when its ends, its cuts or the rope itself changed
  a character                               the whole character, when what an editor sets of it, or it itself, changed; its
                                            capsule is a body like the others
  a cloth                                   the whole cloth, when its pins, wind, tears or the cloth itself changed
  a water tank                              the tank with its water, when it was added or removed
  sleep                                     every body whose sleep state changed: an edit wakes a whole island
  the scene-wide switches                   both values

`join` makes one step of two that follow each other. `embed.undo_apply` puts the world on either side of a step.
"""

from std.sys import size_of
from collision.collider_set import ColliderRow, ColliderSet, Surface, ShapeKind
from collision.trimesh import BLOCK_CORNERS
from ecs.field_diff import DiffSpan, FieldDiffs
from embed.characters import WorldCharacter
from embed.cloths import WorldCloth
from embed.water_tanks import WorldTank
from embed.ropes import WorldRope
from embed.undo_level import BodyBefore, Level
from embed.undo_rows import (
    DriveRow, field_of, Fields, Ground, has_part, joint_at_rest, MaterialRow, MeshPart, NO_SPAN, NOBODY, O,
    RuleRow, same_drives, sleep_of, SleepState, slot_row, SlotRow, stand, stand_of, Tables,
)
from embed.undo_tree import bare_ones, close_tree, join_tree, TreeEdit
from embed.world import EmbedWorld, pack_body, unpack_body
from geometry.quat import Quat
from geometry.vec import Real
from physics.body_image import BodyImage, read_flags
from physics.joint_ext import JointRow
from physics.joints6 import JointKind
from physics.rigid6 import placed_shape, Pose6, QuatBody6
from embed.world_error import WorldError

comptime REST_BLOCK = 256  # bodies whose sleep state is compared at once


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
    var at_before: UInt64  # `stand_of` the body on that side (`mark_rest`)
    var at_after: UInt64


@fieldwise_init
struct Image(Copyable, Movable):
    """A whole body. `im.shape` names the shape's data by its row in the scene's tables when it was last there, `kept` by
    its row in `Extra.shelf`."""

    var im: BodyImage[QuatBody6]
    var kept: ColliderRow
    var user: UInt64
    var material: UInt32
    var asset: UInt64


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

    def add(mut self, world: EmbedWorld, row: SlotRow, part: List[MeshPart]) raises WorldError -> Int:
        """`row` is a body of `world`, now or earlier in the same transaction; `part` (none or one) is of the same time."""
        var kept = self.shelf.copy_geometry(world.scene.colliders, row.shape)
        var im = BodyImage[QuatBody6](
            row.body.copy(), row.shape, row.tier, List[Real](), Pose6(O, Quat.identity()), List[Real]()
        )
        if len(part) > 0:
            ref p = part[0]
            if self.shelf.place_of(kept) != p.v:
                if kept.shape == ShapeKind.trimesh:
                    _ = self.shelf.place_mesh(kept.mesh_id, p.v)
                else:
                    _ = self.shelf.place_heightfield(kept.mesh_id, p.v)
            self.shelf.set_surface_of(kept, p.surface)
            im.kin = p.kin.copy()
            im.kin_at = p.kin_at
        self.images.append(Image(im^, kept, row.user, row.material, row.asset))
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


@fieldwise_init
struct RopeEdit(Copyable, Movable):
    """A rope before and after, whole: one that is gone where it was made or removed. Its joint is a `JointEdit`."""

    var number: Int
    var before: WorldRope
    var after: WorldRope

    def side(self, undo: Bool) -> WorldRope:
        """A copy of the rope on the side to go to."""
        return self.before.copy() if undo else self.after.copy()


@fieldwise_init
struct ClothEdit(Copyable, Movable):
    """`RopeEdit` for a cloth."""

    var number: Int
    var before: WorldCloth
    var after: WorldCloth


@fieldwise_init
struct TankEdit(Copyable, Movable):
    """A tank that was added or removed, with its water."""

    var number: Int
    var before: WorldTank
    var after: WorldTank


@fieldwise_init
struct CharacterEdit(Copyable, Movable):
    """The character of body `handle`; nothing on a side where the body is not there."""

    var handle: Int64
    var before: Optional[WorldCharacter]
    var after: Optional[WorldCharacter]


struct SoftEdits(Copyable, Movable):
    """What the world has beside bodies and joints, of a step that changed any of it."""

    var ropes: List[RopeEdit]
    var cloths: List[ClothEdit]
    var tanks: List[TankEdit]
    var characters: List[CharacterEdit]

    def __init__(out self):
        self.ropes = List[RopeEdit]()
        self.cloths = List[ClothEdit]()
        self.tanks = List[TankEdit]()
        self.characters = List[CharacterEdit]()

    def bytes(self) -> Int:
        var n = size_of[SoftEdits]()
        for r in self.ropes:
            n += r.before.bytes() + r.after.bytes()
        for c in self.cloths:
            n += c.before.bytes() + c.after.bytes()
        for t in self.tanks:
            n += t.before.bytes() + t.after.bytes()
        for c in self.characters:
            n += size_of[CharacterEdit]()
            for x in [c.before.copy(), c.after.copy()]:
                if x:
                    n += x.value().bytes()
        return n


struct Step(Movable):
    var name: String
    var merge_key: Int
    var tick: Int  # the world's when the step was made; -1 when ticks ran inside it
    var flags_before: Int
    var flags_after: Int
    var bodies: List[BodyEdit]
    var joints: List[JointEdit]
    var soft: List[SoftEdits]  # none or one
    var diffs: FieldDiffs  # of the bodies, entities and joints
    var tree: List[TreeEdit]  # none or one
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
        self.soft = List[SoftEdits]()
        self.diffs = FieldDiffs()
        self.tree = List[TreeEdit]()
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
        return len(self.more) + len(self.soft) == 0 and (len(self.tree) == 0 or self.tree[0].is_empty())

    def bytes(self) -> Int:
        var n = size_of[Step]() + self.name.byte_length() + self.diffs.bytes()
        n += len(self.bodies) * size_of[BodyEdit]() + len(self.joints) * size_of[JointEdit]()
        n += len(self.rest) * size_of[SleepEdit]()
        if len(self.soft) > 0:
            n += self.soft[0].bytes()
        if len(self.tree) > 0:
            n += self.tree[0].bytes()
        if len(self.more) > 0:
            n += self.more[0].bytes()
        return n

    def need_soft(mut self):
        if len(self.soft) == 0:
            self.soft.append(SoftEdits())

    def need_extra(mut self):
        if len(self.more) == 0:
            self.more.append(Extra())

    def need_tree(mut self):
        if len(self.tree) == 0:
            self.tree.append(TreeEdit())

    def removed(self, undo: Bool) -> List[Int64]:
        """The bodies that are not there on the side to go to."""
        var out = List[Int64]()
        for e in self.bodies:
            if not e.in_place() and e.side(undo) < 0:
                out.append(e.handle)
        return out^


# ------------------------------------------------------------------ recording


def close(level: Level, world: EmbedWorld, f: Fields) raises WorldError -> Step:
    """What changed since `level` was opened."""
    var st = Step(level.name, level.merge_key)
    st.tick = level.tick if world.tick == level.tick else -1
    st.flags_before = level.flags
    st.flags_after = read_flags(world.scene)
    var turned = Dict[Int64, Bool]()
    var tree = close_tree(level, world, f, st.diffs, turned)
    if len(tree.ents) > 0 or tree.has_edges():
        st.tree.append(tree^)
    for b in level.bodies:
        _close_body(st, level, b, world, f, b.handle in turned)
    _close_grounds(st, level, world)
    _close_joints(st, level, world, f)
    for r in level.ropes:
        var now = world.ropes[r.number].copy()
        now.settle(world.scene)  # what the next tick would do to it
        if not now.same_edit(r.rope):
            st.need_soft()
            st.soft[0].ropes.append(RopeEdit(r.number, r.rope.copy(), now^))
    for c in level.cloths:
        var now = world.cloths[c.number].copy()
        now.settle(world.scene)
        if not now.same_edit(c.cloth):
            st.need_soft()
            st.soft[0].cloths.append(ClothEdit(c.number, c.cloth.copy(), now^))
    for t in level.tanks:
        ref now = world.tanks[t.number]
        if now.alive != t.tank.alive:
            st.need_soft()
            st.soft[0].tanks.append(TankEdit(t.number, t.tank.copy(), now.copy()))
    for b in level.bodies:
        var was = Optional[WorldCharacter](None)
        if b.handle in level.characters:
            was = level.characters[b.handle].copy()
        var k = world.find_character(b.handle)
        var now = Optional[WorldCharacter](None)
        if k >= 0:
            now = world.characters[k].copy()
        if (not was and not now) or (Bool(was) and Bool(now) and was.value().same_edit(now.value())):
            continue
        st.need_soft()
        st.soft[0].characters.append(CharacterEdit(b.handle, was^, now^))
    _close_tables(st, level, world)
    if not st.is_empty():
        _close_rest(st, level, world)
        mark_rest(st, world, f)
    return st^


def _close_body(mut st: Step, level: Level, b: BodyBefore, world: EmbedWorld, f: Fields, turned: Bool) raises WorldError:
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
            # following a parent changes where the body is and how it moves, but not before the next tick
            var span = st.diffs.record(f.slot, b.row, now, f.driven) if turned else st.diffs.record(f.slot, b.row, now)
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
        if has_part(world.scene.colliders.shape[i]):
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
        old = placed_shape(row.shape.shape == ShapeKind.heightfield, body, was.kin) != was.v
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


def _close_joints(mut st: Step, level: Level, world: EmbedWorld, f: Fields) raises WorldError:
    ref sc = world.scene
    for j in level.joints:
        _close_joint(st, level, j.slot, j.row, world, f)
    if len(level.bodies) == 0:
        return
    var named = List[Bool](length=len(sc.bset), fill=False)
    for b in level.bodies:
        named[unpack_body(b.handle).index()] = True
    for c in range(len(sc.joints)):
        ref j = sc.joints[c]
        var was = level.kinds[c] if c < len(level.kinds) else JointKind.broken
        if (was == JointKind.broken) == (j.kind == JointKind.broken) or c in level.joint_at or not (named[j.a] or named[j.b]):
            continue
        var old = joint_at_rest(world, c)
        old.joint.kind = was
        _close_joint(st, level, c, old, world, f)


def _close_joint(mut st: Step, level: Level, slot: Int, was: JointRow, world: EmbedWorld, f: Fields) raises WorldError:
    var now = joint_at_rest(world, slot)
    var e = JointEdit(slot, st.diffs.record(f.joint, was, now), NOBODY, NOBODY, NOBODY, NOBODY)
    if e.span.n == 0 and st.merge_key == 0:
        return
    if was.joint.kind != JointKind.broken:
        e.a_before = level.then_in(world, was.joint.a)
        e.b_before = level.then_in(world, was.joint.b)
    if now.joint.kind != JointKind.broken:
        e.a_after = pack_body(world.scene.bset.id_of(now.joint.a))
        e.b_after = pack_body(world.scene.bset.id_of(now.joint.b))
    st.joints.append(e)


def _close_tables(mut st: Step, level: Level, world: EmbedWorld):
    var now = Tables(world)
    ref was = level.tables
    for k in range(max(len(was.rules), len(now.rules))):
        var a = was.rules[k] if k < len(was.rules) else RuleRow.free()
        var b = now.rules[k] if k < len(now.rules) else RuleRow.free()
        if not a.same(b):
            st.need_extra()
            st.more[0].rules.append(RuleEdit(k, a, b))
    for k in range(max(len(was.materials), len(now.materials))):
        var a = was.materials[k] if k < len(was.materials) else MaterialRow.free()
        var b = now.materials[k] if k < len(now.materials) else MaterialRow.free()
        if a != b:
            st.need_extra()
            st.more[0].materials.append(MaterialEdit(k, a, b))
    if not same_drives(was.drives, now.drives, True):
        st.need_extra()
        st.more[0].drives.append(was.drives.copy())
        st.more[0].drives.append(now.drives.copy())


def _close_rest(mut st: Step, level: Level, world: EmbedWorld):
    """Which bodies fell asleep or woke, found a block of slots at a time: most blocks are as they were."""
    var n = len(world.scene.bset)
    for lo in range(0, n, REST_BLOCK):
        var hi = min(lo + REST_BLOCK, n)
        if level.rest.same(world, lo, hi):
            continue
        for i in range(lo, hi):
            var a = level.rest.at(i)
            var b = sleep_of(world, i)
            if a != b:
                st.rest.append(SleepEdit(i, a, b, 0, 0))


def mark_rest(mut st: Step, world: EmbedWorld, f: Fields) raises WorldError:
    """Keep how the bodies in `rest` stand before and after the step, which ends in the world as it is now. `apply` puts
    nobody to sleep who does not stand like that afterwards. What the first part of a drag has kept (`join`) stays: the
    game may have moved a body between the two parts."""
    var new = False
    for k in range(len(st.rest)):
        st.rest[k].at_after = stand_of(world, st.rest[k].slot)
        new = new or st.rest[k].at_before == 0
    if not new:
        return
    var at = Dict[Int, Int]()  # slot -> the edit that has the body from before
    for k in range(len(st.bodies)):
        ref e = st.bodies[k]
        var i = unpack_body(e.handle).index()
        if e.in_place() or e.before >= 0 or i not in at:
            at[i] = k
    for k in range(len(st.rest)):
        ref r = st.rest[k]
        if r.at_before != 0:
            continue
        var b = at.get(r.slot, -1)
        if b < 0:
            r.at_before = r.at_after  # the step leaves a body where it is that it does not name
            continue
        ref e = st.bodies[b]
        if e.in_place():
            var row = slot_row(world, r.slot)
            st.diffs.write(f.slot, e.span, row, False)
            r.at_before = stand(row.body)
        elif e.before >= 0:
            r.at_before = stand(st.more[0].images[e.before].im.row)


def join(mut a: Step, b: Step, f: Fields) raises WorldError -> Bool:
    """Make `a` followed by `b`, which ends in the world as it is now, one step (`mark_rest` is still to do). False, with `a`
    as it was, when they are not two parts of one drag: the same merge key, the same bodies and joints, and nothing made,
    removed or given another shape."""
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
    if bare_ones(a.tree) != bare_ones(b.tree):
        return False
    if len(a.more) > 0 and len(b.more) > 0 and len(a.more[0].drives) > 0 and len(b.more[0].drives) > 0:
        if not same_drives(a.more[0].drives[1], b.more[0].drives[0], False):
            return False
    var all = FieldDiffs()
    for i in range(len(a.bodies)):
        a.bodies[i].span = all.join(f.slot, a.diffs, a.bodies[i].span, b.diffs, b.bodies[i].span)
    for i in range(len(a.joints)):
        a.joints[i].span = all.join(f.joint, a.diffs, a.joints[i].span, b.diffs, b.joints[i].span)
    if len(a.tree) + len(b.tree) > 0:
        a.need_tree()
        if len(b.tree) > 0:
            join_tree(a.tree[0], a.diffs, b.tree[0], b.diffs, all, f)
        else:
            join_tree(a.tree[0], a.diffs, TreeEdit(), b.diffs, all, f)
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
    if len(st.soft) > 0 or (len(st.tree) > 0 and not st.tree[0].is_drag()):
        return False
    for j in st.joints:
        if j.a_before == NOBODY or j.a_after == NOBODY:
            return False
    if len(st.more) > 0:
        ref x = st.more[0]
        for r in x.rules:
            if r.before.body == NOBODY or r.after.body == NOBODY:
                return False
        if len(x.drives) > 0 and not same_drives(x.drives[0], x.drives[1], False):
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
        for k in range(len(b.drives[0])):  # the same bodies are driven throughout (`_is_drag`)
            if b.drives[0][k].same(b.drives[1][k]):
                continue  # what the game set it to between the two is part of neither
            if a.drives[0][k].same(a.drives[1][k]):
                a.drives[0][k] = b.drives[0][k]
            a.drives[1][k] = b.drives[1][k]
        if same_drives(a.drives[0], a.drives[1], True):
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
        var x = a.rest[i].slot if i < len(a.rest) else Int.max
        var y = b.rest[j].slot if j < len(b.rest) else Int.max
        var e = a.rest[i] if x <= y else b.rest[j]
        if x <= y:
            i += 1
        else:
            e.at_before = 0  # `mark_rest` finds how it stood before `a`
        if y <= x:
            e.after = b.rest[j].after
            j += 1
        if e.before != e.after:
            rest.append(e)
    a.rest = rest^
