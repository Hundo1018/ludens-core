# tier: integration
"""Entities in EmbedWorld (ROADMAP 17.97, slice 2): a body is an entity, entities without a body, CHILD_OF between them,
poses, one removal path, save / load / hash, the dimension fields of 17.107.

The reference for the save checks is always a second world driven by the same calls, never a stored number."""

from std.math import nan
from harness.runner import Suite
from geometry.vec import Real, Vec3
from geometry.quat import Quat
from physics2d.dim_mixed import DimChange
from embed.entities import NO_ENTITY
from embed.world import EmbedWorld, unpack_body
from embed.scene_io import export_scene
from embed.undo import UndoLog


def _world() raises -> EmbedWorld:
    var w = EmbedWorld(1.0 / 60.0, Vec3(0, -9.81, 0, 0))
    _ = w.add_box(Vec3(0, -0.5, 0, 0), Vec3(20, 0.5, 20, 0), 0.0, True)
    return w^


def _run(mut w: EmbedWorld, n: Int) raises:
    for _ in range(n):
        _ = w.ticks_due(0.0)
        w.physics_tick()


def _near(a: Vec3, b: Vec3, tol: Real = 1e-5) -> Bool:
    return abs(a[0] - b[0]) < tol and abs(a[1] - b[1]) < tol and abs(a[2] - b[2]) < tol


def _same(a: Vec3, b: Vec3) -> Bool:
    return a[0] == b[0] and a[1] == b[1] and a[2] == b[2]


comptime ID = Quat(0, 0, 0, 1)


def _bodies_are_entities(mut s: Suite) raises:
    var w = _world()
    var a = w.add_box(Vec3(0, 3, 0, 0), Vec3(0.5, 0.5, 0.5, 0), 1.0, False)
    var ea = w.entity_of(a)
    s.check(w.entity_alive(ea) and w.body_of(ea) == a, "a body's entity names the body")
    s.check(w.entity_of(a) == ea, "asking twice gives the same entity")
    s.eqi(w.entity_count(), 2, "every body is an entity, also the ones not asked about")
    var b = w.add_sphere(Vec3(5, 3, 0, 0), 0.5, 1.0, False)
    s.check(w.body_of(w.entity_of(b)) == b, "a body added after the first entity call is an entity too")
    _run(w, 30)
    s.check(_same(w.entity_pose(ea).pos, w.state(a).pos), "the entity's pose is the body's after 30 ticks")
    w.remove(a)
    s.check(not w.entity_alive(ea), "removing the body ends its entity")
    var c = w.add_box(Vec3(0, 3, 0, 0), Vec3(0.5, 0.5, 0.5, 0), 1.0, False)
    s.check((c & 0xFFFFFFFF) == (a & 0xFFFFFFFF) and w.entity_of(c) != ea and not w.entity_alive(ea), "a reused body slot is a new entity")
    # a body removed behind EmbedWorld's back (fracture does this inside a tick)
    var eb = w.entity_of(b)
    w.scene.remove_body(w._id(b))
    s.check(not w.entity_alive(eb), "a body removed through the scene leaves a dead entity at once")
    _run(w, 1)
    s.eqi(w.entity_count(), 2, "and the next tick drops it")


def _plain_entities(mut s: Suite) raises:
    var w = _world()
    var root = w.spawn_entity(NO_ENTITY, Vec3(1, 2, 3, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), 1.5707963))
    var kid = w.spawn_entity(root, Vec3(1, 0, 0, 0), ID)
    s.check(w.body_of(root) == -1 and w.entity_parent(root) == NO_ENTITY and w.entity_parent(kid) == root, "a group root and its child have no body")
    s.check(_near(w.entity_pose(kid).pos, Vec3(1, 2, 2, 0)), "a child's world pose goes through a quarter turn of its parent")
    s.check(_same(w.entity_local_pose(kid).pos, Vec3(1, 0, 0, 0)), "its local pose is what was given, bit for bit")
    w.set_entity_local_pose(root, Vec3(0, 0, 0, 0), ID)
    s.check(_near(w.entity_pose(kid).pos, Vec3(1, 0, 0, 0)), "moving the root moves the child")
    # a mount point on a falling body
    var a = w.add_box(Vec3(5, 3, 0, 0), Vec3(0.5, 0.5, 0.5, 0), 1.0, False)
    w.set_velocity(a, Vec3(0, 0, 0, 0), Vec3(0, 0, 3, 0))
    var mount = w.spawn_entity(w.entity_of(a), Vec3(0, 0.5, 0, 0), ID)
    _run(w, 20)
    var st = w.state(a)
    s.check(_near(w.entity_pose(mount).pos, st.pos + st.rot.rotate(Vec3(0, 0.5, 0, 0))), "a mount follows a falling, spinning body")
    # a body below a plain parent: physics keeps its world pose, the local pose is derived
    var before = w.state(a).pos
    w.set_entity_parent(w.entity_of(a), root)
    w.set_entity_local_pose(root, Vec3(10, 0, 0, 0), ID)
    s.check(_same(w.state(a).pos, before), "a parent does not move a body (its world pose is the solver's)")
    s.check(_near(w.entity_local_pose(w.entity_of(a)).pos, before - Vec3(10, 0, 0, 0)), "the body's local pose is relative to the parent")
    s.eqi(len(w.entity_children(root)), 2, "children in order: kid, body")
    s.check(w.entity_children(root)[0] == kid, "the first child attached comes first")
    w.set_entity_parent(kid, NO_ENTITY)
    s.check(w.entity_parent(kid) == NO_ENTITY and len(w.entity_children(root)) == 1, "a child can become a root")


def _removal(mut s: Suite) raises:
    """A character root with a jointed two-body ragdoll and a mount; everything goes with the root."""
    var w = _world()
    var root = w.spawn_entity(NO_ENTITY, Vec3(0, 0, 0, 0), ID)
    var a = w.add_box(Vec3(0, 3, 0, 0), Vec3(0.2, 0.2, 0.2, 0), 1.0, False)
    var b = w.add_box(Vec3(0, 3.5, 0, 0), Vec3(0.2, 0.2, 0.2, 0), 1.0, False)
    var hook = w.add_box(Vec3(0, 6, 0, 0), Vec3(0.1, 0.1, 0.1, 0), 0.0, True)
    _ = w.add_ball_joint(a, b, Vec3(0, 0.25, 0, 0), Vec3(0, -0.25, 0, 0))
    _ = w.add_distance_joint(b, hook, Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0), 2.5)
    w.set_entity_parent(w.entity_of(a), root)
    w.set_entity_parent(w.entity_of(b), w.entity_of(a))
    var mount = w.spawn_entity(w.entity_of(b), Vec3(0, 1, 0, 0), ID)
    _run(w, 5)
    var refused = False
    try:
        w.remove(a)
    except:
        refused = True
    s.check(refused and w.is_alive(a) and w.is_alive(b) and w.entity_alive(mount), "remove(body) still refuses a jointed body, and changes nothing")
    w.despawn_entity(root)
    s.check(not w.is_alive(a) and not w.is_alive(b) and not w.entity_alive(mount) and not w.entity_alive(root), "the root takes bodies and mount with it")
    s.check(w.is_alive(hook), "a body that was only joined to them stays")
    s.eqi(w.entity_count(), 2, "ground and hook are left")
    _run(w, 60)
    s.check(w.is_alive(hook), "60 ticks with the joints of removed bodies gone")
    # remove(body) with children
    var c = w.add_box(Vec3(3, 3, 0, 0), Vec3(0.2, 0.2, 0.2, 0), 1.0, False)
    var d = w.add_box(Vec3(3, 4, 0, 0), Vec3(0.2, 0.2, 0.2, 0), 1.0, False)
    w.set_entity_parent(w.entity_of(d), w.entity_of(c))
    w.remove(c)
    s.check(not w.is_alive(d), "remove(body) takes the body's children, as despawn does")
    # a parent whose body goes inside the scene: the children go with it at the next tick
    var e = w.add_box(Vec3(3, 3, 0, 0), Vec3(0.2, 0.2, 0.2, 0), 1.0, False)
    var f = w.add_box(Vec3(3, 4, 0, 0), Vec3(0.2, 0.2, 0.2, 0), 1.0, False)
    w.set_entity_parent(w.entity_of(f), w.entity_of(e))
    w.scene.remove_body(w._id(e))
    _run(w, 1)
    s.check(not w.is_alive(f), "also when the parent's body was removed by the scene")
    # a body added in the slot of one the scene removed, before the world looked at its entities again
    var old = w.add_box(Vec3(6, 3, 0, 0), Vec3(0.2, 0.2, 0.2, 0), 1.0, False)
    _ = w.entity_of(old)
    w.scene.remove_body(w._id(old))
    var new = w.add_box(Vec3(6, 3, 0, 0), Vec3(0.2, 0.2, 0.2, 0), 1.0, False)
    w.remove(new)
    s.check(unpack_body(new).slot == unpack_body(old).slot and not w.is_alive(new), "remove(body) takes this body, not the entity of the last one in its slot")
    # 4000 levels deep: no recursion
    var top = w.spawn_entity(NO_ENTITY, Vec3(0, 0, 0, 0), ID)
    var at = top
    for _ in range(4000):
        at = w.spawn_entity(at, Vec3(0.001, 0, 0, 0), ID)
    s.check(_near(w.entity_pose(at).pos, Vec3(4, 0, 0, 0), 1e-3), "the pose at the end of a chain of 4000")
    w.despawn_entity(top)
    s.eqi(w.entity_count(), 2, "and the chain goes in one call")


def _fails(what: Int, mut w: EmbedWorld, e: Int64, kid: Int64, dead: Int64) raises -> Bool:
    try:
        if what == 0:
            w.set_entity_parent(e, kid)
        elif what == 1:
            w.set_entity_parent(e, e)
        elif what == 2:
            _ = w.entity_pose(dead)
        elif what == 3:
            w.despawn_entity(dead)
        elif what == 4:
            _ = w.spawn_entity(dead, Vec3(0, 0, 0, 0), ID)
        elif what == 5:
            _ = w.spawn_entity(NO_ENTITY, Vec3(nan[DType.float32](), 0, 0, 0), ID)
        elif what == 6:
            _ = w.spawn_entity(NO_ENTITY, Vec3(0, 0, 0, 0), Quat(0, 0, 0, 0))
        elif what == 7:
            w.set_entity_local_pose(w.entity_of(w.bodies()[0]), Vec3(0, 0, 0, 0), ID)
        elif what == 8:
            _ = w.entity_of(12345)
        elif what == 9:
            _ = w.spawn_entity(NO_ENTITY, Vec3(0, 0, 0, 0), ID, 2, 0)
        elif what == 10:
            _ = w.spawn_entity(NO_ENTITY, Vec3(0, 0, 0, 0), ID, 4)
        elif what == 11:
            _ = w.spawn_entity(NO_ENTITY, Vec3(0, 0, 0, 0), ID, 3, 0)
        elif what == 12:
            _ = w.entity_pose(NO_ENTITY)
        elif what == 13:
            _ = w.entity_children(Int64.max)
        else:
            _ = w.entity_dim(dead)
    except:
        return True
    return False


def _refusals(mut s: Suite) raises:
    var w = _world()
    var e = w.spawn_entity(NO_ENTITY, Vec3(0, 0, 0, 0), ID)
    var kid = w.spawn_entity(w.spawn_entity(e, Vec3(0, 0, 0, 0), ID), Vec3(0, 0, 0, 0), ID)
    var dead = w.spawn_entity(NO_ENTITY, Vec3(0, 0, 0, 0), ID)
    w.despawn_entity(dead)
    var h = w.hash()
    var names: List[String] = ["a cycle of three", "itself as parent", "pose of a dead entity", "despawn of a dead entity", "a dead parent",
                               "a NaN position", "a zero quaternion", "a local pose for a body", "an unknown body", "dim 2 (no 2D world behind it yet)",
                               "dim 4", "a plane for a 3D entity", "the pose of no entity", "a handle past the end", "dim of a dead entity"]
    for k in range(len(names)):
        s.check(_fails(k, w, e, kid, dead), "refused: " + names[k])
    s.check(w.hash() == h, "the refused calls left the world as it was")


def _dimension(mut s: Suite) raises:
    var w = _world()
    var a = w.entity_of(w.bodies()[0])
    var p = w.spawn_entity(NO_ENTITY, Vec3(0, 0, 0, 0), ID, 3, -1)
    s.check(w.entity_dim(a) == 3 and w.entity_plane(a) == -1 and w.entity_dim(p) == 3 and w.entity_plane(p) == -1, "entities are 3D, on no plane")
    var h = w.hash()
    s.check(w.request_lower(p) == DimChange.refused_invalid, "request_lower is refused until 17.107 step 5")
    s.check(w.request_lower(a, 0) == DimChange.refused_invalid, "also with a plane")
    s.check(w.request_raise(p) == DimChange.already, "request_raise on a 3D entity: already there")
    w.despawn_entity(p)
    s.check(w.request_raise(p) == DimChange.refused_invalid, "a dead entity: invalid")
    s.check(w.entity_dim(a) == 3 and h != w.hash(), "nothing was lowered")


def _build(mut w: EmbedWorld) raises -> List[Int64]:
    """Bodies, groups, a reused body slot, a reused entity id and a removed subtree."""
    var out = List[Int64]()
    var g = w.spawn_entity(NO_ENTITY, Vec3(0, 1, 0, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), 0.3))
    var gone = w.spawn_entity(g, Vec3(0, 0, 0, 0), ID)
    var a = w.add_box(Vec3(0, 3, 0, 0), Vec3(0.5, 0.5, 0.5, 0), 1.0, False)
    var b = w.add_sphere(Vec3(0.2, 5, 0, 0), 0.5, 1.0, False)
    w.set_entity_parent(w.entity_of(b), g)
    w.set_entity_parent(w.entity_of(a), g)
    var m = w.spawn_entity(w.entity_of(a), Vec3(0, 0.5, 0, 0), ID)
    w.despawn_entity(gone)
    var x = w.add_box(Vec3(4, 3, 0, 0), Vec3(0.5, 0.5, 0.5, 0), 1.0, False)
    _ = w.entity_of(x)
    w.remove(x)
    var y = w.add_box(Vec3(4, 3, 0, 0), Vec3(0.5, 0.5, 0.5, 0), 1.0, False)
    for e in [g, w.entity_of(a), w.entity_of(b), m, w.entity_of(y)]:
        out.append(e)
    return out^


def _saving(mut s: Suite) raises:
    # a world that uses no entity, or only asks for them, hashes as before
    var p = _world()
    var q = _world()
    _ = p.add_box(Vec3(0, 3, 0, 0), Vec3(0.5, 0.5, 0.5, 0), 1.0, False)
    _ = q.add_box(Vec3(0, 3, 0, 0), Vec3(0.5, 0.5, 0.5, 0), 1.0, False)
    var asked = q.entity_of(q.bodies()[1])
    s.check(p.hash() == q.hash(), "asking for a body's entity does not change the hash")
    var r = _world()
    r.load(q.save())
    s.check(r.entity_of(r.bodies()[1]) == asked and r.body_of(asked) == r.bodies()[1], "and the handle holds after a load")

    var w = _world()
    var es = _build(w)
    _run(w, 7)
    var v = EmbedWorld(1.0 / 60.0, Vec3(0, -9.81, 0, 0))
    v.load(w.save())
    var ok = True
    for e in es:
        ok = ok and v.entity_alive(e) and v.body_of(e) == w.body_of(e) and v.entity_parent(e) == w.entity_parent(e)
        ok = ok and _same(v.entity_pose(e).pos, w.entity_pose(e).pos) and v.entity_children(e) == w.entity_children(e)
        ok = ok and v.entity_dim(e) == w.entity_dim(e) and v.entity_plane(e) == w.entity_plane(e)
    s.check(ok, "a load brings back every handle, body, parent, child order, pose and dimension")
    s.check(v.hash() == w.hash() and v.entity_count() == w.entity_count(), "save -> load -> hash is the same number")
    # the same calls on both afterwards: handles and hashes stay equal, so the free lists came back too
    var same = True
    for k in range(60):
        if k % 10 == 0:
            var n1 = w.spawn_entity(es[0], Vec3(Real(k), 0, 0, 0), ID)
            var n2 = v.spawn_entity(es[0], Vec3(Real(k), 0, 0, 0), ID)
            same = same and n1 == n2
        if k == 25:
            var b1 = w.add_sphere(Vec3(-3, 4, 0, 0), 0.3, 1.0, False)
            var b2 = v.add_sphere(Vec3(-3, 4, 0, 0), 0.3, 1.0, False)
            same = same and w.entity_of(b1) == v.entity_of(b2)
        if k == 40:
            w.despawn_entity(es[1])
            v.despawn_entity(es[1])
        _run(w, 1)
        _run(v, 1)
        same = same and w.hash() == v.hash()
    s.check(same, "60 ticks of spawns and removals later both still agree every tick")

    # each piece of entity state is in the hash
    var base = _world()
    var bs = _build(base)
    var names: List[String] = ["a parent", "the order of children", "a local position", "a local rotation", "an entity more", "a retired id"]
    for k in range(len(names)):
        var c = _world()
        _ = _build(c)
        if k == 0:
            c.set_entity_parent(bs[3], bs[0])
        elif k == 1:
            c.set_entity_parent(bs[2], NO_ENTITY)
            c.set_entity_parent(bs[2], bs[0])
        elif k == 2:
            c.set_entity_local_pose(bs[3], Vec3(0, 0.50001, 0, 0), ID)
        elif k == 3:
            c.set_entity_local_pose(bs[3], Vec3(0, 0.5, 0, 0), Quat.from_axis_angle(Vec3(1, 0, 0, 0), 0.001))
        elif k == 4:
            _ = c.spawn_entity(NO_ENTITY, Vec3(0, 0, 0, 0), ID)
        else:
            c.despawn_entity(c.spawn_entity(NO_ENTITY, Vec3(0, 0, 0, 0), ID))
        s.check(c.hash() != base.hash(), "in the hash: " + names[k])

    # a load into a world with entities replaces them; a blob without entities leaves none behind
    v.load(p.save())
    s.check(v.hash() == p.hash() and not v.entity_alive(es[3]), "loading a world without groups drops the old ones")

    # a blob cut anywhere in the entity part is refused and leaves the world as it was
    var blob = w.save()
    var start = _entity_part(blob)
    var plain = _world()
    var h = plain.hash()
    var refused = 0
    for cut in range(start + 1, len(blob)):
        var part = List[UInt8](capacity=cut)
        for i in range(cut):
            part.append(blob[i])
        try:
            plain.load(part)
        except:
            refused += 1
    s.check(start > 0 and refused == len(blob) - start - 1 and plain.hash() == h, "a blob cut inside the entity part is refused, the world stays")


def _entity_part(blob: List[UInt8]) -> Int:
    """Where the entity part starts (its magic), or -1."""
    var start = -1
    for i in range(len(blob) - 4):
        if blob[i] == 0x4C and blob[i + 1] == 0x44 and blob[i + 2] == 0x45 and blob[i + 3] == 0x30:
            start = i
    return start


def _numbers(mut s: Suite, body: Bool) raises -> EmbedWorld:
    """`a` is deleted, `b` made on its number, both are undone: `a` is back, and nobody else may get the handle of `b`."""
    var what: String = "a body's entity" if body else "an entity"
    var w = _world()
    var h = w.add_box(Vec3(0, 3, 0, 0), Vec3(0.5, 0.5, 0.5, 0), 1.0, False) if body else Int64(-1)
    var a = w.entity_of(h) if body else w.spawn_entity(NO_ENTITY, Vec3(1, 2, 3, 0), ID)
    var log = UndoLog()
    log.begin(w, "delete")
    log.touch_entity(w, a)
    w.despawn_entity(a)
    log.commit(w)
    log.begin(w, "add")
    var g = w.add_box(Vec3(0, 3, 0, 0), Vec3(0.5, 0.5, 0.5, 0), 1.0, False) if body else Int64(-1)
    var b = w.entity_of(g) if body else w.spawn_entity(NO_ENTITY, Vec3(1, 2, 3, 0), ID)
    log.created_entity(w, b)
    log.commit(w)
    s.check((a & 0xFFFFFFFF) == (b & 0xFFFFFFFF) and log.undo(w) and log.undo(w) and w.entity_alive(a), what + " is back, another one had its number")
    var v = _world()
    v.load(w.save())
    s.check(v.entity_alive(a) and not v.entity_alive(b) and v.hash() == w.hash() and v.save() == w.save(), what + ": loaded, the same world")
    var next = v.clear_level()
    var c = v.spawn_entity(NO_ENTITY, Vec3(0, 0, 0, 0), ID)
    s.check(not v.entity_alive(a) and not v.entity_alive(b) and v.entity_alive(c) and len(next.entities) == 0, what + ": in a new level both handles are dead")
    v.load(w.save())
    var same = True
    for _ in range(3):
        w.despawn_entity(a)
        v.despawn_entity(a)
        a = w.spawn_entity(NO_ENTITY, Vec3(0, 0, 0, 0), ID)
        same = same and v.spawn_entity(NO_ENTITY, Vec3(0, 0, 0, 0), ID) == a and a != b
    s.check(same, what + ": the next ones get the same new handles in both")
    w.load(v.save())
    return w^


def _damage(mut s: Suite) raises:
    _damaged(s, _saved_level())
    # with a number that was given out later than the entity that has it
    var w = _numbers(s, False)
    _ = _numbers(s, True)
    var a = w.spawn_entity(NO_ENTITY, Vec3(0, 0, 0, 0), ID)
    var log = UndoLog()
    log.begin(w, "delete")
    log.touch_entity(w, a)
    w.despawn_entity(a)
    log.commit(w)
    w.despawn_entity(w.spawn_entity(NO_ENTITY, Vec3(0, 0, 0, 0), ID))
    s.check(log.undo(w), "undone, the number was used in between")
    _damaged(s, w.save())


def _saved_level() raises -> List[UInt8]:
    var w = _world()
    _ = _build(w)
    return w.save()


def _damaged(mut s: Suite, blob: List[UInt8]) raises:
    """Every byte of the entity part set to 0xFF in turn: load refuses it, or the world it gives steps and saves."""
    var start = _entity_part(blob)
    s.check(start > 0, "the entity part is found by its magic")
    var refused = 0
    var fine = 0
    for i in range(start, len(blob)):
        var bad = blob.copy()
        bad[i] = 0xFF if blob[i] != 0xFF else 0
        var v = EmbedWorld(1.0 / 60.0, Vec3(0, -9.81, 0, 0))
        try:
            v.load(bad)
        except:
            refused += 1
            continue
        _run(v, 1)
        for e in v.entities():
            _ = v.entity_pose(e)
        _ = v.hash()
        fine += 1
    s.check(refused > 0 and refused + fine == len(blob) - start, "no damaged byte crashes the load, a step or a walk over the entities")


def _others(mut s: Suite) raises:
    var w = _world()
    var a = w.add_box(Vec3(0, 3, 0, 0), Vec3(0.5, 0.5, 0.5, 0), 1.0, False)
    _ = w.entity_of(a)
    _ = export_scene(w)
    var m = w.spawn_entity(w.entity_of(a), Vec3(0, 0, 0, 0), ID)
    var doc = export_scene(w)
    s.check(len(doc.entities) == len(doc.bodies) + 1 and doc.entities[len(doc.bodies)].parent == len(doc.bodies) - 1, "an exported scene lists the entities, also the one without a body")
    var log = UndoLog()
    log.begin(w, "move")
    log.touch(w, a)
    w.teleport(a, Vec3(0, 7, 0, 0), ID)
    log.commit(w)
    s.check(log.undo(w) and w.state(a).pos[1] == 3 and w.entity_children(w.entity_of(a)) == [m], "an edit of a body with something below it is undone")


def main() raises:
    var s = Suite("embed_entities")
    _bodies_are_entities(s)
    _plain_entities(s)
    _removal(s)
    _refusals(s)
    _dimension(s)
    _saving(s)
    _damage(s)
    _others(s)
    s.finish()
