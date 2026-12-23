# tier: integration
"""Undo of bodies of every shape, and what else an edit of a body changes (ROADMAP 17.43).

  shapes    for each of nine kinds of shape: 30 ticks, delete the body with the hinge and the contact rule on it, undo,
            redo, undo. The save is each time the one recorded there, byte for byte, and 120 more ticks equal a world that
            was left alone. Then the same step again after the world was saved and loaded, and a step that made the body.
  fields    undo writes back what the edit changed and nothing else: ticks run since then stay, a property another body
            got meanwhile keeps working.
  sleep     undo right after the edit puts a sleeping stack back to sleep; after a tick it wakes what it touches.
  nested    an inner abort takes back the inner transaction only.
  refused   what is in the way (a body in the slot, a joint made outside the log) is found before anything changes.
  limits    steps past the byte limit are forgotten, the latest never.
"""

from collision.collider_set import CompoundSpec
from embed.scene_io import body_record, restore_body
from embed.undo import UndoLog
from embed.world import EmbedWorld, pack_body, unpack_body
from geometry.quat import Quat
from geometry.sdf_grid import SdfGrid
from geometry.vec import Real, Vec3
from harness.runner import Suite
from physics.contact6 import ContactRule, RULE_CONVEYOR
from physics.rigid6 import Inertia3, QuatBody6

comptime DT = 1.0 / 60.0
comptime O = Vec3(0, 0, 0, 0)
comptime KINDS = 9
comptime NAMES = "box sphere capsule hull trimesh heightfield sdf ellipsoid compound"


def at(p: Vec3, h: Vec3) -> QuatBody6:
    return QuatBody6.at_rest(p, Inertia3.box(1.5, h[0], h[1], h[2]))


def tetra(s: Real) -> List[Real]:
    return [s, s, s, -s, -s, s, -s, s, -s, s, -s, -s]


def add_kind(mut w: EmbedWorld, k: Int, x: Real = 0) raises -> Int64:
    var c = Vec3(x, 1, 0, 0)
    if k == 0:
        return pack_body(w.scene.add(at(c, Vec3(1, 0.5, 1, 0)), Vec3(1, 0.5, 1, 0), False))
    if k == 1:
        return pack_body(w.scene.add_sphere(at(c, Vec3(0.6, 0.6, 0.6, 0)), 0.6, False))
    if k == 2:
        return pack_body(w.scene.add_capsule(at(c, Vec3(0.4, 0.8, 0.4, 0)), 0.4, 0.5, False))
    if k == 3:
        return pack_body(w.scene.add_hull(at(c, Vec3(0.7, 0.7, 0.7, 0)), tetra(0.7), False))
    if k == 4:
        var v: List[Real] = [x - 2, 1, -2, x + 2, 1, -2, x + 2, 1, 2, x - 2, 1, 2]
        return pack_body(w.scene.add_trimesh(at(O, Vec3(1, 1, 1, 0)), v, [0, 2, 1, 0, 3, 2]))
    if k == 5:
        var h = List[Real]()
        for i in range(20 * 18):
            h.append(0.8 + 0.05 * Real(i % 4))
        return pack_body(w.scene.add_heightfield(at(O, Vec3(1, 1, 1, 0)), h, 20, 18, 0.25, x - 2.4, -2.1))
    if k == 6:
        var g = SdfGrid(8, Vec3(x - 2, -1, -2, 0), 0.5)
        for z in range(8):
            for y in range(8):
                for i in range(8):
                    g.values[(z * 8 + y) * 8 + i] = Real(y) * 0.5 - 2
        return pack_body(w.scene.add_sdf(at(O, Vec3(1, 1, 1, 0)), g^))
    if k == 7:
        return pack_body(w.scene.add_ellipsoid(at(c, Vec3(0.8, 0.5, 0.6, 0)), Vec3(0.8, 0.5, 0.6, 0), False))
    var spec = CompoundSpec()
    spec.box(Vec3(0.5, 0.2, 0.5, 0), Vec3(0.4, 0, 0, 0), Quat.from_axis_angle(Vec3(0, 0, 1, 0), 0.3))
    spec.hull(tetra(0.4), Vec3(-0.5, 0, 0, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), 0.5))
    spec.sphere(0.3, Vec3(0, 0.3, 0, 0))
    return pack_body(w.scene.add_compound(at(c, Vec3(1, 1, 1, 0)), spec, 2, False))


def stage(k: Int) raises -> EmbedWorld:
    """A floor (slot 0), the body under test (1) with every property set, a box on a hinge of it (2), two that fall."""
    var w = EmbedWorld(DT, Vec3(0, -9.81, 0, 0))
    _ = w.add_box(Vec3(0, -0.5, 0, 0), Vec3(20, 0.5, 20, 0), 0, True)
    var h = add_kind(w, k)
    var id = unpack_body(h)
    w.set_user(h, 0xABCDEF0123)
    w.set_material(h, 9)
    w.set_layer(h, 3, 0xFFFF)
    w.scene.bset.restitution[1] = 0.1
    w.scene.set_friction(1, 0.7)
    w.scene.set_damping(id, 0.05, 0.1)
    w.scene.set_gravity_scale(id, 0.9)
    w.scene.set_rolling_resistance(1, 0.01)
    w.scene.set_contact_reporting(id, True)
    var arm = w.add_box(Vec3(1.8, 2, 0, 0), Vec3(0.4, 0.1, 0.1, 0), 1, False)
    var j = w.add_hinge_joint(h, arm, Vec3(1.2, 1, 0, 0), Vec3(-0.6, 0, 0, 0), Vec3(0, 0, 1, 0))
    w.set_joint_limits(j, -0.6, 0.4)
    w.set_joint_motor(j, 1, 0.5, 20)
    w.set_joint_break(j, 1e6, 1e6)
    _ = w.scene.add_contact_rule(ContactRule(RULE_CONVEYOR, 1, Vec3(0.5, 0, 0, 0), 0))
    for n in range(2):
        _ = w.add_box(Vec3(Real(n) * 0.5 - 0.3, 2.5 + Real(n) * 0.6, 0.1, 0), Vec3(0.2, 0.2, 0.2, 0), 1, False)
    return w^


def run(mut w: EmbedWorld, n: Int):
    for _ in range(n):
        w.physics_tick()


def bytes_of(mut w: EmbedWorld) raises -> List[UInt8]:
    """The save without what an undo cannot give back: how often each slot was used, and the impulses of the last step."""
    ref sc = w.scene
    sc.bset.gen_hwm = sc.bset.generation.copy()
    sc.cache.clear()
    for c in range(len(sc.joints)):
        sc.joints[c].acc = O
        sc.joints[c].acc_ang = O
        sc.jext[c] = sc.jext[c].at_rest()
    return w.save()


def equal_ticks(mut a: EmbedWorld, mut b: EmbedWorld, n: Int) raises -> Int:
    var out = 0
    for _ in range(n):
        run(a, 1)
        run(b, 1)
        a.scene.bset.gen_hwm = a.scene.bset.generation.copy()
        b.scene.bset.gen_hwm = b.scene.bset.generation.copy()
        out += Int(a.save() == b.save())
    return out


def names(text: String) -> List[String]:
    var out = List[String]()
    for x in text.split(" "):
        out.append(String(x))
    return out^


def delete(mut log: UndoLog, mut w: EmbedWorld, h: Int64) raises:
    log.begin(w, "delete")
    log.touch(w, h)
    w.remove_joint(0)  # not named to the log: it finds the joints of what was deleted
    w.remove(h)
    log.commit(w)


def test_shapes(mut s: Suite) raises:
    var labels = names(NAMES)
    for k in range(KINDS):
        var a = stage(k)
        var twin = stage(k)
        run(a, 30)
        run(twin, 30)
        var before = bytes_of(a)
        _ = bytes_of(twin)
        var h = a.bodies()[1]
        var log = UndoLog()
        delete(log, a, h)
        var gone = bytes_of(a)
        var bad = 0
        for _ in range(3):
            bad += Int(not log.undo(a)) + Int(bytes_of(a) != before) + Int(not a.is_alive(h) or a.get_material(h) != 9)
            bad += Int(not log.redo(a)) + Int(bytes_of(a) != gone) + Int(a.is_alive(h))
        s.eqi(bad, 0, labels[k] + ": deleted and back three times, the save is the recorded one")
        _ = log.undo(a)
        s.eqi(equal_ticks(a, twin, 120), 120, labels[k] + ": ticks equal to a world that was left alone")

        # the log goes on after the world was saved and loaded (an editor's play and stop)
        var b = stage(k)
        run(b, 30)
        _ = bytes_of(b)
        delete(log, b, h)
        b.load(b.save())
        bad = Int(not log.undo(b)) + Int(bytes_of(b) != before)
        b.load(b.save())
        bad += Int(not log.redo(b)) + Int(bytes_of(b) != gone)
        bad += Int(not log.undo(b)) + Int(bytes_of(b) != before)
        s.eqi(bad, 0, labels[k] + ": also with the world loaded in between")

        log.begin(b, "make")
        var made = add_kind(b, k, 9)
        b.set_user(made, 5)
        log.created(b, made)
        log.commit(b)
        var full = bytes_of(b)
        _ = log.undo(b)
        bad = Int(b.is_alive(made)) + Int(len(b.bodies()) != 5)
        b.load(b.save())
        _ = log.redo(b)
        s.check(bad == 0 and b.is_alive(made) and bytes_of(b) == full, labels[k] + ": made, undone, loaded, made again")


def test_replaced(mut s: Suite) raises:
    """A new size or mass: the body goes and comes back under its handle within one transaction."""
    var a = stage(0)
    run(a, 5)
    a.remove_joint(0)
    var before = bytes_of(a)
    var h = a.bodies()[3]
    var log = UndoLog()
    log.begin(a, "resize")
    log.touch(a, h)
    var rec = body_record(a, h)
    rec.size = Vec3(0.3, 0.25, 0.2, 0)
    rec.mass = 4
    a.remove(h)
    restore_body(a, h, rec)
    log.commit(a)
    var after = bytes_of(a)
    s.check(after != before, "a box got another size and mass")
    s.check(log.undo(a) and bytes_of(a) == before, "undo gives both back")
    s.check(log.redo(a) and bytes_of(a) == after, "redo takes them")

    # a hull instead of the box: another shape with data of its own
    log.begin(a, "reshape")
    log.touch(a, h)
    a.remove(h)
    a.reserve_slot(h)
    var id = a.scene.add_hull(at(Vec3(0, 4, 0, 0), Vec3(0.3, 0.3, 0.3, 0)), tetra(0.3), False)
    log.commit(a)
    var hull = bytes_of(a)
    a.load(a.save())
    s.check(pack_body(id) == h and log.undo(a) and bytes_of(a) == after, "a hull in place of a box: undone after a load")
    s.check(log.redo(a) and bytes_of(a) == hull and log.undo(a) and bytes_of(a) == after, "...redone, undone")


def test_fields(mut s: Suite) raises:
    var a = stage(0)
    var h = a.bodies()[3]
    var id = unpack_body(h)
    var i = id.index()
    var plain = EmbedWorld(DT, Vec3(0, -9.81, 0, 0))
    var p = plain.add_box(Vec3(0, 5, 0, 0), Vec3(0.5, 0.5, 0.5, 0), 1, False)
    var q = plain.add_box(Vec3(3, 5, 0, 0), Vec3(0.5, 0.5, 0.5, 0), 1, False)
    var log = UndoLog()

    log.begin(a, "friction")
    log.touch(a, h)
    a.scene.set_friction(i, 0.33)
    a.set_material(h, 4)
    log.commit(a)
    var step = log.bytes()
    run(a, 30)
    var now = bytes_of(a)
    var row = a.scene.bset.row(i)
    _ = log.undo(a)
    row.friction = -1
    var after = a.scene.bset.row(i)
    s.check(after.friction == -1 and a.get_material(h) == 0, "30 ticks after the edit: undo gives the friction and the host's material back")
    s.check(after.body.pos == row.body.pos and after.body.vel == row.body.vel, "and leaves the body where it is")
    s.check(log.redo(a) and bytes_of(a) == now and a.get_material(h) == 4, "redo: the save is the one from before the undo")
    s.check(step < 1000, "the step of one field is small")

    # the first property anyone sets switches a solver pass on; undo switches it off when nobody needs it
    var before = bytes_of(plain)
    log.begin(plain, "damping")
    log.touch(plain, p)
    plain.scene.set_damping(unpack_body(p), 2, 2)
    plain.scene.set_rolling_resistance(0, 0.1)
    plain.scene.set_contact_reporting(unpack_body(p), True)
    log.commit(plain)
    _ = log.undo(plain)
    s.check(bytes_of(plain) == before, "the only property in the world is undone: the save is the one from before")
    _ = log.redo(plain)
    plain.scene.set_gravity_scale(unpack_body(q), 0)
    _ = log.undo(plain)
    run(plain, 30)
    s.check(plain.state(q).pos[1] == 5 and plain.state(p).pos[1] < 4, "another body's property set meanwhile still works")

    # a break threshold is a switch of the same kind
    var before_break = stage(0)
    var c = before_break.add_distance_joint(before_break.bodies()[3], before_break.bodies()[4], O, O, 1)
    before_break.set_joint_break(0, Real.max, Real.max)
    before_break.scene.any_break = False
    before = bytes_of(before_break)
    log.begin(before_break, "breakable")
    log.touch_joint(before_break, c)
    before_break.set_joint_break(c, 50, 60)
    log.commit(before_break)
    _ = log.undo(before_break)
    s.check(bytes_of(before_break) == before and not before_break.scene.any_break, "a break threshold undone")


def test_scene(mut s: Suite) raises:
    """Edits that belong to no body: rules, the table of surface materials."""
    var a = stage(4)
    var log = UndoLog()
    var before = bytes_of(a)
    log.begin(a, "belt")
    a.scene.set_contact_rule(0, ContactRule(RULE_CONVEYOR, 1, Vec3(0, 0, 2, 0), 0))
    _ = a.scene.add_contact_rule(ContactRule(RULE_CONVEYOR, 0, Vec3(1, 0, 0, 0), 0))
    a.set_material_friction(3, 0.2)
    a.set_material_softness(2, 30, 1)
    log.commit(a)
    var after = bytes_of(a)
    s.check(log.undo(a) and bytes_of(a) == before, "two rules and two surface materials undone")
    s.check(log.redo(a) and bytes_of(a) == after, "and redone")

    var h = a.bodies()[1]
    log.begin(a, "edges")
    log.touch(a, h)
    a.scene.set_mesh_active_angle(unpack_body(h), 1.0)
    a.scene.set_triangle_materials(unpack_body(h), [2, 3])
    log.commit(a)
    var painted = bytes_of(a)
    s.check(painted != after and log.undo(a) and bytes_of(a) == after, "edge flags and triangle materials of a mesh undone")
    s.check(log.redo(a) and bytes_of(a) == painted, "and redone")

    # a mesh that moves with its body
    a.set_kinematic(h)
    run(a, 3)
    var here = bytes_of(a)
    log.begin(a, "move")
    log.touch(a, h)
    a.teleport(h, Vec3(0.5, 0.25, 0, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), 0.5))
    log.commit(a)
    a.scene._refresh_kinematic_meshes()
    var there = bytes_of(a)
    s.check(log.undo(a) and bytes_of(a) == here, "a kinematic mesh goes back with its vertices")
    _ = log.redo(a)
    a.scene._refresh_kinematic_meshes()
    s.check(bytes_of(a) == there, "and there again")
    log.begin(a, "static")
    log.touch(a, h)
    a.scene.set_static(unpack_body(h))
    log.commit(a)
    s.check(log.undo(a) and bytes_of(a) == there, "made static and back")


def test_sleep(mut s: Suite) raises:
    var a = EmbedWorld(DT, Vec3(0, -9.81, 0, 0))
    _ = a.add_box(Vec3(0, -0.5, 0, 0), Vec3(20, 0.5, 20, 0), 0, True)
    var hs = List[Int64]()
    for i in range(6):
        hs.append(a.add_box(Vec3(Real(i // 3) * 5, 0.5 + Real(i % 3), 0, 0), Vec3(0.5, 0.5, 0.5, 0), 1, False))
    run(a, 200)
    var asleep = 0
    for h in hs:
        asleep += Int(a.is_sleeping(h))
    s.eqi(asleep, 6, "two stacks of three are asleep")
    var before = bytes_of(a)
    var log = UndoLog()
    log.begin(a, "push")
    log.touch(a, hs[1])
    a.set_velocity(hs[1], Vec3(0.5, 0, 0, 0), O)
    log.commit(a)
    var after = bytes_of(a)
    s.check(not a.is_sleeping(hs[0]) and a.is_sleeping(hs[3]), "a push wakes its stack")
    s.check(log.undo(a) and bytes_of(a) == before, "undo in the same tick: the whole stack sleeps as before")
    s.check(log.redo(a) and bytes_of(a) == after, "redo wakes it")
    run(a, 1)
    _ = log.undo(a)
    s.check(not a.is_sleeping(hs[1]) and not a.is_sleeping(hs[0]) and a.is_sleeping(hs[3]), "undo a tick later: what it touches is awake")

    # a tick inside the transaction, and a drag over ticks: the recorded sleep state is of another time
    run(a, 300)
    log.begin(a, "drag", 3)
    log.touch(a, hs[5])
    a.teleport(hs[5], Vec3(5, 2.6, 0, 0), Quat.identity())
    run(a, 1)
    log.commit(a)
    _ = log.undo(a)
    s.check(not a.is_sleeping(hs[5]) and not a.is_sleeping(hs[4]), "with a tick inside the transaction undo wakes too")


def test_many(mut s: Suite) raises:
    """300 sleeping stacks of two: who woke is found in the first slots, in the last, and beside a body that was deleted."""
    var a = EmbedWorld(DT, Vec3(0, -9.81, 0, 0))
    _ = a.add_box(Vec3(30, -0.5, 25, 0), Vec3(60, 0.5, 60, 0), 0, True)
    var hs = List[Int64]()
    for i in range(600):
        var p = Vec3(Real((i // 2) % 20) * 3, 0.5 + Real(i % 2), Real(i // 40) * 3, 0)
        hs.append(a.add_box(p, Vec3(0.5, 0.5, 0.5, 0), 1, False))
    run(a, 150)
    var asleep = 0
    for h in hs:
        asleep += Int(a.is_sleeping(h))
    s.eqi(asleep, 600, "all are asleep")
    var before = bytes_of(a)
    var log = UndoLog()
    for k in [0, 254, 256, 598]:
        log.begin(a, "push")
        log.touch(a, hs[k])
        a.set_velocity(hs[k], Vec3(0.5, 0, 0, 0), O)
        log.commit(a)
        s.check(not a.is_sleeping(hs[k]) and not a.is_sleeping(hs[k + 1]), "stack " + String(k // 2) + " is awake")
        s.check(log.undo(a) and bytes_of(a) == before, "undo: it sleeps as before")
    log.begin(a, "several")
    for k in [1, 300, 599]:
        log.touch(a, hs[k])
        a.remove(hs[k])
    log.touch(a, hs[301])
    a.set_velocity(hs[301], Vec3(0.5, 0, 0, 0), O)
    log.created(a, a.add_box(Vec3(0, 9, 0, 0), Vec3(0.5, 0.5, 0.5, 0), 1, False))
    log.commit(a)
    s.check(log.undo(a), "undo of three deleted, one pushed and one made")
    var again = 0
    for h in hs:
        again += Int(a.is_alive(h) and a.is_sleeping(h))
    s.eqi(again, 600, "all are asleep again")


def test_nested(mut s: Suite) raises:
    var a = stage(0)
    var hs = a.bodies()
    var start = bytes_of(a)
    var log = UndoLog()

    def move(mut w: EmbedWorld, h: Int64, x: Real) raises:
        w.teleport(h, Vec3(x, 7, 0, 0), Quat.identity())

    log.begin(a, "outer")
    log.touch(a, hs[3])
    move(a, hs[3], 4)
    var middle = bytes_of(a)
    log.begin(a, "inner")
    log.touch(a, hs[3])
    log.touch(a, hs[1])
    move(a, hs[3], 5)
    a.remove_joint(0)
    a.remove(hs[1])
    log.created(a, add_kind(a, 3))
    log.touch(a, hs[4])
    move(a, hs[4], 6)
    log.abort(a)
    s.eqi(log.depth, 1, "an inner abort leaves the outer transaction open")
    s.check(bytes_of(a) == middle, "and takes back what was done since the inner begin, no more")
    log.commit(a)
    s.eqi(log.steps(), 1, "the outer transaction is a step")
    s.check(log.undo(a) and bytes_of(a) == start, "whose undo takes the rest back")

    log.begin(a, "outer")
    log.begin(a, "inner")
    log.touch(a, hs[4])
    move(a, hs[4], 6)
    log.commit(a)
    move(a, hs[4], 8)  # named by the inner transaction, changed again by the outer one
    log.touch(a, hs[3])
    move(a, hs[3], 9)
    var end = bytes_of(a)
    log.begin(a, "nothing")
    log.abort(a)
    log.commit(a)
    s.check(log.undo(a) and bytes_of(a) == start and log.redo(a) and bytes_of(a) == end, "an inner commit is part of the outer step")
    _ = log.undo(a)
    log.begin(a, "outer")
    log.touch(a, hs[3])
    move(a, hs[3], 4)
    log.begin(a, "inner")
    log.touch(a, hs[1])
    move(a, hs[1], 5)
    log.commit(a)
    log.abort(a)
    s.check(log.depth == 0 and bytes_of(a) == start and log.steps() == 0, "an outer abort takes committed inner ones back too")
    s.check(log.can_redo(), "and leaves the redo chain")


def test_refused(mut s: Suite) raises:
    var a = stage(3)
    var log = UndoLog()
    var hs = a.bodies()
    var refused = 0
    var changed = 0
    delete(log, a, hs[1])
    var x = a.add_sphere(Vec3(0, 9, 0, 0), 0.2, 1, False)  # takes the slot, outside the log
    var before = bytes_of(a)
    try:
        _ = log.undo(a)
    except:
        refused += 1
    changed += Int(bytes_of(a) != before)
    s.eqi(log.steps(), 1, "a refused undo stays on the stack")
    a.remove(x)
    a.remove(hs[2])  # the other end of the joint
    before = bytes_of(a)
    try:
        _ = log.undo(a)
    except:
        refused += 1
    changed += Int(bytes_of(a) != before)

    log = UndoLog()
    log.begin(a, "make")
    var made = add_kind(a, 3)
    log.created(a, made)
    log.commit(a)
    _ = a.add_ball_joint(made, hs[3], O, O)
    before = bytes_of(a)
    try:
        _ = log.undo(a)
    except:
        refused += 1
    changed += Int(bytes_of(a) != before)
    log.begin(a, "two bodies")
    log.touch(a, hs[3])
    log.touch(a, hs[4])
    a.set_user(hs[3], 1)
    a.set_user(hs[4], 2)
    log.commit(a)
    a.remove(hs[4])
    before = bytes_of(a)
    try:
        _ = log.undo(a)
    except:
        refused += 1
    changed += Int(bytes_of(a) != before)
    s.eqi(refused, 4, "slot taken, the joint's other body gone, a joint from outside, an edited body gone: all refused")
    s.eqi(changed, 0, "with nothing changed")


def test_limits(mut s: Suite) raises:
    var a = stage(4)
    a.remove_joint(0)
    var h = a.bodies()[1]
    var log = UndoLog()
    var v = List[Vec3]()
    var tris = List[Int]()
    for i in range(1000):
        v.append(Vec3(Real(i % 50) + 30, 0, Real(i // 50), 0))
    for i in range(900):
        tris.append(i)
        tris.append(i + 1)
        tris.append(i + 50)
    for _ in range(5):
        var big = a.add_trimesh(O, v, tris)
        log.begin(a, "delete a mesh")
        log.touch(a, big)
        a.remove(big)
        log.commit(a)
    var each = log.bytes() // 5
    s.check(each > 1000 * 12 + 900 * 12, "a deleted mesh costs its vertices and triangles")
    s.eqi(log.steps(), 5, "no byte limit by default")
    log.max_bytes = each * 3 + each // 2
    log.begin(a, "small")
    log.touch(a, h)
    a.set_user(h, 1)
    log.commit(a)
    s.eqi(log.steps(), 4, "past max_bytes the oldest steps go")
    s.check(log.bytes() <= log.max_bytes, "until the rest fits")
    log.max_bytes = 10
    log.begin(a, "small")
    log.touch(a, h)
    a.set_user(h, 2)
    log.commit(a)
    s.check(log.steps() == 1 and log.undo(a) and a.get_user(h) == 1, "the latest step is kept whatever it costs")
    s.check(log.redo(a) and log.undo(a), "and stays usable")
    log.begin(a, "other")
    log.touch(a, h)
    a.set_user(h, 7)
    log.commit(a)
    _ = log.undo(a)
    var held = log.bytes()
    log.begin(a, "other")
    log.touch(a, h)
    a.set_user(h, 7)
    log.commit(a)
    s.eqi(log.bytes(), held, "a forgotten redo step is not counted any more")


def main() raises:
    var s = Suite("undo_shapes")
    test_shapes(s)
    test_replaced(s)
    test_fields(s)
    test_scene(s)
    test_sleep(s)
    test_many(s)
    test_nested(s)
    test_refused(s)
    test_limits(s)
    s.finish()
