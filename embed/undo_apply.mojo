"""Putting the world on one side of a step of `embed.undo.UndoLog` (ROADMAP 17.43). `check` raises when the step cannot be
applied to the world as it is now; `apply` does it, and does not fail after `check`. `look` comes before both."""

from collision.collider_set import ColliderRow
from collision.trimesh import BLOCK_CORNERS, BLOCK_SIDE
from ecs.relations import ListEntry
from embed.undo_rows import (
    DriveRow, drive_rows, field_of, Fields, has_part, is_field, joint_at_rest, MaterialRow, MeshPart, NOBODY, O,
    rule_row, RuleRow, same_drives, sleep_of, slot_row, stand_of, W_BODY, W_COLD, W_HOST, W_SHAPE, W_TIER, W_WAKE,
)
from embed.undo_step import BodyEdit, ClothEdit, Extra, GroundEdit, MeshEdit, RopeEdit, Step
from embed.undo_tree import check_tree, moved_by, on_the_way, put_entities, put_fields, take_entities, TreeEdit
from embed.ropes import RopeHold
from embed.world import EmbedWorld, pack_body, unpack_body
from geometry.vec import Real, Vec3
from physics.body_image import settle_flags, write_image
from physics.body_set import BodySet
from physics.contact6 import ContactConstraint
from physics.islands import wake_islands
from physics.joint_ext import JointRow
from physics.joints6 import AngularDrive, JointKind
from physics.rigid6 import QuatBody6
from embed.world_error import WorldError


struct Bodies(Movable):
    """Which bodies are there once a step is applied."""

    var gone: List[Bool]  # by slot; empty for none
    var back: Dict[Int, Int64]

    def __init__(out self, st: Step, world: EmbedWorld, undo: Bool) raises WorldError:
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

    def has(self, world: EmbedWorld, h: Int64) raises WorldError -> Bool:
        if h < 0:
            return False
        var i = unpack_body(h).index()
        if i in self.back:
            return self.back[i] == h
        return world.is_alive(h) and not self.is_gone(i)


def look(st: Step, mut world: EmbedWorld):
    """Let the world see which entities it has, if the step makes one come or go, or has edges: bodies can have been added
    and removed through the scene since it last did."""
    if len(st.tree) > 0 and not st.tree[0].is_drag():
        world._sync_entities()
        return
    if not world.ents.on:
        return
    for e in st.bodies:
        if not e.in_place() and (e.before < 0 or e.after < 0):
            world._sync_entities()
            return


def check(st: Step, world: EmbedWorld, undo: Bool, f: Fields) raises WorldError:
    """Raise when something done outside the log is in the way of the step."""
    ref sc = world.scene
    var then = Bodies(st, world, undo)
    if len(st.tree) > 0:
        check_tree(st.tree[0], st.diffs, st.removed(undo), world, undo, f)
    elif len(then.gone) > 0 and world.ents.on:
        check_tree(TreeEdit(), st.diffs, st.removed(undo), world, undo, f)
    var off = Dict[Int, Bool]()  # joints the step takes away
    for j in st.joints:
        if j.span.n == 0:
            continue
        if j.slot >= len(sc.joints):
            raise Error("UndoLog: the world does not have a joint of this step")
        var ends = j.ends(undo)
        if ends[0] == NOBODY:
            off[j.slot] = True
        elif sc.joints[j.slot].kind == JointKind.broken and not (then.has(world, ends[0]) and then.has(world, ends[1])):
            raise Error("UndoLog: a body that a joint of this step holds is not there any more")
    if len(then.gone) > 0:
        for c in range(len(sc.joints)):
            ref j = sc.joints[c]
            if j.kind != JointKind.broken and (then.gone[j.a] or then.gone[j.b]) and c not in off:
                raise Error("UndoLog: a joint made outside the log holds a body of this step")
        if world.fracture_on:
            for k in range(len(world.fracture.bid)):
                if world.fracture.alive[k] and world.fracture.nbond[k] > 0 and then.gone[world.fracture.bid[k].index()]:
                    raise Error("UndoLog: a body of this step is a welded fragment of the fractured object")
    var driven = len(st.more) > 0 and len(st.more[0].drives) > 0
    if driven:
        if not same_drives(drive_rows(world), st.more[0].drives[1 if undo else 0], False):
            raise Error("UndoLog: drives were added or removed since, outside the log")
        for d in st.more[0].drives[0 if undo else 1]:
            if not then.has(world, d.a) or not then.has(world, d.b):
                raise Error("UndoLog: a body of a drive of this step is not there any more")
    elif len(then.gone) > 0:
        for d in sc.drives:
            if then.gone[d.a] or then.gone[d.b]:
                raise Error("UndoLog: a drive made outside the log holds a body of this step")
    for s in st.soft:
        _check_ropes(s.ropes, then, world, undo)
        _check_cloths(s.cloths, then, world, undo)
        for t in s.tanks:
            if t.number >= len(world.tanks) or world.tanks[t.number].alive != (t.after.alive if undo else t.before.alive):
                raise Error("UndoLog: a water tank of this step was added or removed since, outside the log")
        for c in s.characters:
            if (Bool(c.before) if undo else Bool(c.after)) and not then.has(world, c.handle):
                raise Error("UndoLog: a character of this step is not there any more")
    if len(st.soft) == 0 and len(then.gone) > 0:
        _check_ropes(List[RopeEdit](), then, world, undo)
        _check_cloths(List[ClothEdit](), then, world, undo)
    if len(st.more) == 0:
        return
    ref x = st.more[0]
    for r in x.rules:
        if rule_row(world, r.index).body != (r.after if undo else r.before).body:
            raise Error("UndoLog: a contact rule of this step was replaced since, outside the log")
        var body = (r.before if undo else r.after).body
        if body != NOBODY and not then.has(world, body):
            raise Error("UndoLog: the body of a contact rule of this step is not there any more")
    for m in x.meshes:
        _check_mesh(m, st.bodies[m.body].handle, world)
    for g in x.grounds:
        if not is_field(world, g.handle, g.nx, g.nz):
            raise Error("UndoLog: a heightfield of this step was removed or replaced since, outside the log")


def _check_ropes(edits: List[RopeEdit], then: Bodies, world: EmbedWorld, undo: Bool) raises WorldError:
    var named = Dict[Int, Bool]()
    for r in edits:
        named[r.number] = True
        if r.number >= len(world.ropes):
            raise Error("UndoLog: the world does not have a rope of this step")
        if world.ropes[r.number].alive != r.side(not undo).alive:
            raise Error("UndoLog: a rope of this step was removed since, outside the log")
        var to = r.side(undo)
        for e in to.ends:
            if to.alive and e.hold == RopeHold.body and not then.has(world, pack_body(e.id)):
                raise Error("UndoLog: a body that a rope of this step hangs on is not there any more")
    if len(then.gone) == 0:
        return
    for k in range(len(world.ropes)):
        ref r = world.ropes[k]
        if not r.alive or k in named:
            continue
        for e in r.ends:
            if e.hold == RopeHold.body and world.scene.bset.is_valid(e.id) and then.gone[e.id.index()]:
                raise Error("UndoLog: a rope made outside the log hangs on a body of this step")


def _check_cloths(edits: List[ClothEdit], then: Bodies, world: EmbedWorld, undo: Bool) raises WorldError:
    var named = Dict[Int, Bool]()
    for c in edits:
        named[c.number] = True
        if c.number >= len(world.cloths):
            raise Error("UndoLog: the world does not have a cloth of this step")
        if world.cloths[c.number].alive != (c.after.alive if undo else c.before.alive):
            raise Error("UndoLog: a cloth of this step was removed since, outside the log")
        var to = c.before.copy() if undo else c.after.copy()
        for p in to.pins:
            if to.alive and p.on_body() and not then.has(world, pack_body(p.id)):
                raise Error("UndoLog: a body that holds a cloth of this step is not there any more")
    if len(then.gone) == 0:
        return
    for k in range(len(world.cloths)):
        ref c = world.cloths[k]
        if not c.alive or k in named:
            continue
        for p in c.pins:
            if p.on_body() and world.scene.bset.is_valid(p.id) and then.gone[p.id.index()]:
                raise Error("UndoLog: a cloth made outside the log is held by a body of this step")


def _check_mesh(m: MeshEdit, h: Int64, world: EmbedWorld) raises WorldError:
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


def apply(mut st: Step, mut world: EmbedWorld, undo: Bool, f: Fields) raises WorldError:
    """Put the world on the side of the step from before it (`undo`) or after it."""
    var now = st.tick >= 0 and st.tick == world.tick  # no tick since: who slept on that side sleeps again, exactly so,
    var exact = now
    for r in st.rest:  # unless somebody outside the log woke one of them since,
        exact = exact and sleep_of(world, r.slot) == (r.after if undo else r.before)
    var cache = List[ContactConstraint]()  # aside, so it is searched once and not for every body
    swap(cache, world.scene.cache)
    var cold = List[Int]()  # slots whose contacts of the last step are forgotten
    var wake = List[Int]()

    var drives = List[AngularDrive]()
    if len(st.more) > 0 and len(st.more[0].drives) > 0:
        swap(drives, world.scene.drives)  # none while bodies go: a driven one cannot be removed
    _apply_joints(st, world, undo, f, False, wake)
    var removed = st.removed(undo)
    if len(removed) > 0 and world.ents.on:
        st.need_tree()  # their entities go too
    var missing = List[ListEntry]()
    if len(st.tree) > 0:
        missing = take_entities(st.tree[0], removed, world, undo)
    _apply_bodies(st, world, undo, cold, wake)
    if len(st.tree) > 0:
        put_entities(st.tree[0], missing, world, undo)
    _apply_fields(st, world, undo, f, cold, wake)
    if len(st.tree) > 0:
        put_fields(st.tree[0], st.diffs, world, undo, f)
    if len(st.more) > 0:
        _apply_extra(st.more[0], st.bodies, world, undo, wake)
        if len(st.more[0].drives) > 0:
            _apply_drives(st.more[0].drives[0 if undo else 1], st.more[0].drives[1 if undo else 0], drives, world)
    _apply_joints(st, world, undo, f, True, wake)
    for s in st.soft:
        for r in s.ropes:
            world.ropes[r.number] = r.side(undo)
        for c in s.cloths:
            world.cloths[c.number] = c.before.copy() if undo else c.after.copy()
        for t in s.tanks:
            world._put_tank(t.number, t.before.copy() if undo else t.after.copy())
        for c in s.characters:
            if undo and c.before:
                world._put_character(c.before.value().copy())
            elif not undo and c.after:
                world._put_character(c.after.value().copy())
    settle_flags(world.scene, st.flags_before if undo else st.flags_after)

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
    if world.ents.on:
        _apply_places(st, world, undo, now, f, cold)

    for r in st.rest:  # or moved, pushed or replaced one, and the step did not put that right
        exact = exact and stand_of(world, r.slot) == (r.at_before if undo else r.at_after)
    if exact and len(st.rest) > 0:
        for r in st.rest:
            var x = r.before if undo else r.after
            world.scene.bset.sleeping[r.slot] = x.sleeping
            world.scene.bset.sleep_timer[r.slot] = x.timer
            world.scene.bset.island[r.slot] = x.island
        world.scene.bset.sleep_mixed = True  # #180: single bodies were put to sleep
    elif not exact and len(wake) > 0:
        wake_islands(world.scene.bset, wake)


def _apply_places(st: Step, mut world: EmbedWorld, undo: Bool, now: Bool, f: Fields, moved: List[Int]) raises WorldError:
    """What follows an entity or body (slots `moved`) that the step put somewhere goes along at once, wherever that is by
    now, and not with the speed that would take it there in the next tick. Only one that was on its way there on that
    side too, in this same tick, stays."""
    var ids = List[Int]()
    var stay = Dict[Int, Bool]()
    if len(st.tree) > 0:
        ids = moved_by(st.tree[0], st.diffs, f)
    for i in moved:
        var e = world.ents.entity_of(world.scene.bset.id_of(i))
        if e.id >= 0:
            ids.append(e.id)
    if now and len(ids) > 0 and len(st.tree) > 0:
        stay = on_the_way(st.tree[0], world, undo)
    world._put_carried(ids, stay)


def _apply_joints(st: Step, mut world: EmbedWorld, undo: Bool, f: Fields, there: Bool, mut wake: List[Int]) raises WorldError:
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


def _apply_bodies(mut st: Step, mut world: EmbedWorld, undo: Bool, mut cold: List[Int], mut wake: List[Int]) raises WorldError:
    """Bodies removed, made, or given another shape."""
    var gone = List[Int]()
    for e in st.bodies:
        if not e.in_place() and e.side(undo) < 0:
            gone.append(unpack_body(e.handle).index())
    if len(gone) > 0:
        _find_sleepers(world.scene.bset, gone, wake)  # their islands are not known any more when they are gone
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
        var shape = _shape_data(world, x, k)
        x.images[k].im.shape = shape
        write_image(world.scene, unpack_body(e.handle), x.images[k].im)
        _put_host(world, e.handle, x.images[k].user, x.images[k].material, x.images[k].asset)
        cold.append(i)
        wake.append(i)


def _find_sleepers(bset: BodySet[QuatBody6], gone: List[Int], mut out: List[Int]):
    """Add the sleeping bodies of the islands that the bodies in `gone` are in."""
    var islands = Dict[Int, Bool]()
    for i in gone:
        if bset.is_dynamic(i) and bset.island[i] >= 0:
            islands[Int(bset.island[i])] = True
    if len(islands) == 0:
        return
    for i in range(len(bset)):
        if bset.sleeping[i] and Int(bset.island[i]) in islands:
            out.append(i)


def _shape_data(mut world: EmbedWorld, x: Extra, k: Int) -> ColliderRow:
    """The shape of image `k` with the row of the scene's tables that has its data: the one it had last, if the data is
    still there, else of a new copy."""
    ref kept = x.images[k].kept
    var last = x.images[k].im.shape
    # the data of a mesh or heightfield can be edited in place, so two bodies must not share it
    if not world.scene.colliders.same_data(last, x.shelf, kept) or (has_part(last.shape) and _in_use(world, last)):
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


def _put_host(mut world: EmbedWorld, h: Int64, user: UInt64, material: UInt32, asset: UInt64) raises WorldError:
    if user != world.get_user(h):
        world.set_user(h, user)
    if material != world.get_material(h):
        world.set_material(h, material)
    if asset != world.get_asset(h):
        world.set_asset(h, asset)


def _apply_fields(st: Step, mut world: EmbedWorld, undo: Bool, f: Fields, mut cold: List[Int], mut wake: List[Int]) raises WorldError:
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
        if (wants & W_TIER) != 0 and row.tier < len(world.scene.tier_period):
            world.scene._set_tier(i, row.tier)
        if (wants & W_HOST) != 0:
            _put_host(world, e.handle, row.user, row.material, row.asset)
        if (wants & W_COLD) != 0:
            cold.append(i)
        if (wants & W_WAKE) != 0:
            wake.append(i)


def _apply_extra(x: Extra, bodies: List[BodyEdit], mut world: EmbedWorld, undo: Bool, mut wake: List[Int]) raises WorldError:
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


def _put_part(mut world: EmbedWorld, i: Int, p: MeshPart) raises WorldError:
    ref sc = world.scene
    if len(p.kin) > 0:
        sc._put_kin(i, p.kin.copy(), p.kin_at)
    else:
        sc._drop_kin(i)
    if sc.colliders.place_of(sc.colliders.row(i)) != p.v:
        sc.colliders.put(i, p.v)


def _wake_over(world: EmbedWorld, g: GroundEdit, mut wake: List[Int]):
    """The sleeping bodies above the corners that changed, or less than a cell beside them."""
    ref sc = world.scene
    ref f = sc.colliders.fields[field_of(world, g.handle)]
    var lo = List[Vec3]()  # for each block the rectangle that changed, in x and z
    var hi = List[Vec3]()
    for k in range(len(g.blocks)):
        var ix0, _, iz0, _ = f.block_corners(g.blocks[k])
        lo.append(Vec3(Real.max, 0, Real.max, 0))
        hi.append(Vec3(-Real.max, 0, -Real.max, 0))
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
