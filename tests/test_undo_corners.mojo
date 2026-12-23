# tier: integration
"""Corner cases of the undo log (ROADMAP 17.43). Each was found by breaking one line of the log on purpose and seeing every
other test of it pass.

  contacts   the impulses of the last step are forgotten for a body that goes back to another pose or shape, for no other.
  host       the host's values of a body that was in the slot before are not taken for those of the one there now.
  mesh       moving a kinematic mesh stores none of its vertices, except when they are still the ones it was made with.
  inner      what a committed inner transaction kept (a joint, who was in a slot) is there for the outer one.
  joint      named, changed and then removed: one record, with the state from before both.
  terrain    a field replaced by another one of the same size: its heights are stored once.
  shape      another hull given to a body that is about to fall asleep.
  sleep      bodies moved, replaced, pushed or kept awake outside the log in the same tick stay awake; what rested on a body
             that goes falls.
  refused    a joint or a drive on the second of two bodies, a welded fragment, a mesh with other vertices or triangles, a
             world in which a body of the step has not been made yet, or one that a removed drive or rule acted on is gone:
             nothing changes.
  snapshot   `SnapshotUndo` gives back the host's material.
  impulses   those a joint and a drive had in the last step are never put back.
  nested     a mesh named outside and another one changed inside; a body moved in both.
  frozen     a kinematic mesh that was moved and then frozen, deleted.
  rest       who sleeps, and how long the others were still: set by hand, after five ticks, with a body added.
  material   a new surface material: all of its lists end where they did.
"""

from embed.scene_io import body_record, restore_body
from embed.undo import SnapshotUndo, UndoLog
from embed.world import EmbedWorld, pack_body, unpack_body
from geometry.quat import Quat
from geometry.vec import Real, Vec3
from harness.runner import Suite
from physics.contact6 import ContactRule
from physics.joints6 import AngularDrive, JointKind
from physics.rigid6 import Inertia3, QuatBody6

comptime DT = 1.0 / 60.0
comptime O = Vec3(0, 0, 0, 0)
comptime HALF = Vec3(0.5, 0.5, 0.5, 0)


def world() raises -> EmbedWorld:
    var w = EmbedWorld(DT, Vec3(0, -9.81, 0, 0))
    _ = w.add_box(Vec3(0, -0.5, 0, 0), Vec3(20, 0.5, 20, 0), 0, True)
    return w^


def turn(a: Real) -> Quat:
    return Quat.from_axis_angle(Vec3(0, 1, 0, 0), a)


def run(mut w: EmbedWorld, n: Int):
    for _ in range(n):
        w.physics_tick()


def bytes_of(mut w: EmbedWorld, lent: Int = -1) raises -> List[UInt8]:
    """The save without what an undo cannot give back: the impulses of the last step, and that another body had slot
    `lent` in between (its generation stays used)."""
    ref sc = w.scene
    var used = sc.bset.gen_hwm.copy()
    if lent >= 0:
        sc.bset.gen_hwm[lent] = sc.bset.generation[lent]
    sc.cache.clear()
    for c in range(len(sc.joints)):
        sc.joints[c].acc = O
        sc.joints[c].acc_ang = O
        sc.jext[c] = sc.jext[c].at_rest()
    var out = w.save()
    sc.bset.gen_hwm = used^
    return out^


def back_and_forth(mut log: UndoLog, mut w: EmbedWorld, before: List[UInt8], after: List[UInt8], lent: Int = -1) raises -> Bool:
    """Undo, redo and undo the latest step; the world is each time the one recorded there."""
    var good = log.undo(w) and bytes_of(w, lent) == before
    good = log.redo(w) and bytes_of(w, lent) == after and good
    return log.undo(w) and bytes_of(w, lent) == before and good


def refused(mut log: UndoLog, mut w: EmbedWorld) raises -> Bool:
    """The undo raises and the world is as it was."""
    var now = bytes_of(w)
    try:
        _ = log.undo(w)
    except:
        return log.can_undo() and bytes_of(w) == now
    return False


def pairs_of(w: EmbedWorld, slot: Int) -> Int:
    """The contacts of the last step that body `slot` has."""
    var n = 0
    for c in w.scene.cache:
        n += Int(c.a == slot or c.b == slot)
    return n


def test_contacts(mut s: Suite) raises:
    var names: List[String] = ["pose", "shape"]
    for k in range(2):
        var w = world()
        var low = w.add_box(Vec3(0, 0.5, 0, 0), HALF, 1, False)
        _ = w.add_box(Vec3(0, 1.5, 0, 0), HALF, 1, False)
        _ = w.add_box(Vec3(6, 0.5, 0, 0), HALF, 1, False)
        run(w, 10)
        var log = UndoLog()
        log.begin(w, names[k])
        log.touch(w, low)
        if k == 0:
            w.teleport(low, Vec3(0.1, 0.5, 0, 0), Quat.identity())
        else:
            var rec = body_record(w, low)
            rec.size = Vec3(0.6, 0.5, 0.6, 0)
            w.remove(low)
            restore_body(w, low, rec)
        log.commit(w)
        run(w, 2)
        var found = pairs_of(w, 1) >= 2 and pairs_of(w, 2) >= 1 and pairs_of(w, 3) == 1
        _ = log.undo(w)
        s.check(found and pairs_of(w, 1) == 0 and pairs_of(w, 2) == 0, names[k] + " undone: its contacts are forgotten, on both sides")
        s.eqi(pairs_of(w, 3), 1, "...and no others")

        log.begin(w, "friction")
        log.touch(w, low)
        w.scene.set_friction(1, 0.3)
        log.commit(w)
        run(w, 2)
        var n = pairs_of(w, 1)
        _ = log.undo(w)
        s.check(n >= 2 and pairs_of(w, 1) == n, "an edit that leaves them where they are keeps them")


def test_host(mut s: Suite) raises:
    var w = world()
    var old = w.add_box(Vec3(0, 2, 0, 0), HALF, 1, False)
    w.set_user(old, 7)
    w.set_material(old, 9)
    w.remove(old)
    var h = w.add_box(Vec3(0, 2, 0, 0), HALF, 1, False)
    var log = UndoLog()
    log.begin(w, "name it")
    log.touch(w, h)
    w.set_user(h, 5)
    w.set_material(h, 3)
    log.commit(w)
    _ = log.undo(w)
    s.check(unpack_body(h).slot == unpack_body(old).slot, "a body in the slot of an older one")
    s.check(w.get_user(h) == 0 and w.get_material(h) == 0, "undo gives it no host values, not those of the older one")

    var u = SnapshotUndo()
    u.begin(w, "edit")
    w.set_material(h, 4)
    u.commit(w)
    s.check(u.undo(w) and w.get_material(h) == 0 and u.redo(w) and w.get_material(h) == 4, "SnapshotUndo gives the host's material back")


def test_mesh(mut s: Suite) raises:
    var w = world()
    var v = List[Real]()
    var t = List[Int]()
    comptime N = 20
    for i in range(N):
        for j in range(N):
            v.extend([Real(i) * 0.37 + 3, Real(1) + 0.1 * Real((i * j) % 3), Real(j) * 0.41])
            if i > 0 and j > 0:
                t.extend([(i - 1) * N + j - 1, (i - 1) * N + j, i * N + j])
                t.extend([(i - 1) * N + j - 1, i * N + j, i * N + j - 1])
    var body = QuatBody6(Vec3(3.3, 0.7, 1.9, 0), turn(0.7), O, O, Inertia3.box(1, 1, 1, 1))
    var h = pack_body(w.scene.add_trimesh(body^, v, t))
    w.set_kinematic(h)
    var before = bytes_of(w)
    var log = UndoLog()
    for k in range(2):
        log.begin(w, "move")
        log.touch(w, h)
        w.teleport(h, Vec3(5 + Real(k), 1.1, 0.3, 0), turn(1.9))
        log.commit(w)
        w.scene._refresh_kinematic_meshes()
    s.check(log.past[1].bytes() * 4 < N * N * 3 * 4, "a kinematic mesh moved: its vertices are not in the step")
    _ = log.undo(w)
    s.check(log.undo(w) and bytes_of(w) == before, "all undone: the vertices are the ones it was made with, to the last bit")
    w.teleport(h, Vec3(5, 1.1, 0.3, 0), turn(1.9))
    w.scene._refresh_kinematic_meshes()
    w.teleport(h, Vec3(3.3, 0.7, 1.9, 0), turn(0.7))
    w.scene._refresh_kinematic_meshes()
    s.check(bytes_of(w) != before, "(moving it there and back does not give those)")


def test_inner(mut s: Suite) raises:
    var w = world()
    var a = w.add_box(Vec3(0, 3, 0, 0), HALF, 1, False)
    var c = w.add_box(Vec3(1.2, 3, 0, 0), HALF, 1, False)
    var j = w.add_hinge_joint(a, c, Vec3(0.6, 0, 0, 0), Vec3(-0.6, 0, 0, 0), Vec3(0, 0, 1, 0))
    var before = bytes_of(w)
    var log = UndoLog()
    log.begin(w, "outer")
    log.begin(w, "inner")
    log.touch(w, a)
    w.remove_joint(j)
    w.remove(a)
    var b = w.add_sphere(Vec3(0, 6, 0, 0), 0.4, 1, False)
    log.created(w, b)
    log.commit(w)
    log.commit(w)
    var after = bytes_of(w)
    var slot = unpack_body(a).slot
    s.check(unpack_body(b).slot == slot, "a jointed body is replaced by a new one in its slot")
    s.check(back_and_forth(log, w, before, after, lent=slot), "...in an inner transaction: undone, redone, undone")

    before = bytes_of(w)
    log.begin(w, "outer")
    log.begin(w, "inner")
    log.touch_joint(w, j)
    w.set_joint_limits(j, -0.2, 0.3)
    log.commit(w)
    log.commit(w)
    after = bytes_of(w)
    s.check(after != before and back_and_forth(log, w, before, after), "a joint named in an inner transaction")

    log.begin(w, "motor, then cut")
    log.touch(w, a)
    log.touch_joint(w, j)
    w.set_joint_motor(j, .velocity, 3, 10)
    w.remove_joint(j)
    log.commit(w)
    after = bytes_of(w)
    s.check(w.scene.joints[j].kind == JointKind.broken and back_and_forth(log, w, before, after), "a joint changed and then removed")


def field(mut w: EmbedWorld, cell: Real, bump: Real) raises -> Int64:
    var heights = List[Real](capacity=40 * 40)
    for i in range(40 * 40):
        heights.append(bump * Real(i % 7))
    return w.add_heightfield(heights, 40, 40, cell, 30, 0)


def test_terrain(mut s: Suite) raises:
    var w = world()
    var f = field(w, 0.5, 0.1)
    var before = bytes_of(w)
    var log = UndoLog()
    log.begin(w, "delete")
    log.touch(w, f)
    w.remove(f)
    log.commit(w)
    var once = log.bytes()
    _ = log.undo(w)
    log = UndoLog()
    log.begin(w, "replace")
    log.touch(w, f)
    w.remove(f)
    w.reserve_slot(f)
    s.check(field(w, 0.25, 0.2) == f, "a field takes the place of another one")
    log.commit(w)
    var after = bytes_of(w)
    s.check(log.bytes() < 2 * once + 300, "the step has each of the two once")
    s.check(back_and_forth(log, w, before, after), "...undone, redone, undone")


def test_shape(mut s: Suite) raises:
    """A tool that gives a body another hull through the scene, without waking it."""
    var w = world()
    var other = world()
    var big: List[Vec3] = [Vec3(1, 1, 1, 0), Vec3(-1, -1, 1, 0), Vec3(-1, 1, -1, 0), Vec3(1, -1, -1, 0)]
    var small = List[Vec3]()
    for p in big:
        small.append(p * Vec3(0.5, 0.6, 0.7, 0))
    var h = w.add_hull(Vec3(0, 2, 0, 0), small, 1, False)
    _ = other.add_hull(Vec3(0, 2, 0, 0), big, 1, False)
    w.scene.bset.sleep_timer[1] = 0.25
    var before = bytes_of(w)
    var log = UndoLog()
    log.begin(w, "reshape")
    log.touch(w, h)
    var row = w.scene.colliders.copy_geometry(other.scene.colliders, other.scene.colliders.row(1))
    w.scene.colliders.set_row(1, row)
    log.commit(w)
    var after = bytes_of(w)
    s.check(back_and_forth(log, w, before, after), "another hull for a body that is about to sleep: it still is after the undo")


def pile(mut w: EmbedWorld) raises -> List[Int64]:
    var out = List[Int64]()
    for i in range(3):
        out.append(w.add_box(Vec3(0, 0.5 + Real(i), 0, 0), HALF, 1, False))
    run(w, 200)
    return out^


def push(mut log: UndoLog, mut w: EmbedWorld, h: Int64) raises:
    log.begin(w, "push")
    log.touch(w, h)
    w.set_velocity(h, Vec3(0.5, 0, 0, 0), O)
    log.commit(w)


def test_sleep(mut s: Suite) raises:
    var labels: List[String] = [
        "the top box is lifted", "the top box is thrown", "the pushed box is lifted", "a new box in the top one's slot",
    ]
    for k in range(len(labels)):
        var w = world()
        var hs = pile(w)
        var asleep = w.is_sleeping(hs[0]) and w.is_sleeping(hs[2])
        var log = UndoLog()
        push(log, w, hs[1])
        var x = hs[2]
        if k == 0:
            w.teleport(x, Vec3(0, 6, 0, 0), Quat.identity())
        elif k == 1:
            w.set_velocity(x, Vec3(0, 5, 0, 0), O)
        elif k == 2:
            x = hs[1]
            w.teleport(x, Vec3(3, 6, 0, 0), Quat.identity())
        else:
            w.remove(x)
            x = w.add_box(Vec3(3, 6, 0, 0), HALF, 1, False)
        _ = log.undo(w)
        var from_y = w.state(x).pos[1]
        run(w, 20)
        s.check(asleep and abs(w.state(x).pos[1] - from_y) > 0.3, labels[k] + " outside the log, in the same tick: undo lets it move")

    var w = world()
    var hs = pile(w)
    var log = UndoLog()
    push(log, w, hs[1])
    _ = log.undo(w)
    s.check(w.is_sleeping(hs[0]) and w.is_sleeping(hs[1]) and w.is_sleeping(hs[2]), "with nothing done outside they sleep")
    s.check(w.scene.bset.sleep_mixed, "and the solver is told that single bodies were put to sleep")

    w = world()
    hs = pile(w)
    var before = bytes_of(w)
    log = UndoLog()
    push(log, w, hs[1])
    w.set_velocity(hs[1], Vec3(2, 0, 1, 0), O)
    s.check(log.undo(w) and bytes_of(w) == before, "the pushed box pushed again outside the log: undo stops it, and all sleep as before")

    w = world()
    log = UndoLog()
    log.begin(w, "add")
    var low = w.add_box(Vec3(0, 0.5, 0, 0), HALF, 1, False)
    log.created(w, low)
    log.commit(w)
    var top = w.add_box(Vec3(0, 1.5, 0, 0), HALF, 1, False)
    run(w, 200)
    var slept = w.is_sleeping(top)
    _ = log.undo(w)
    run(w, 60)
    s.check(slept and w.state(top).pos[1] < 0.6, "the box under a sleeping one was added and that is undone: it falls")


def add_two(mut log: UndoLog, mut w: EmbedWorld) raises -> List[Int64]:
    var out = List[Int64]()
    log.begin(w, "add two")
    for i in range(2):
        out.append(w.add_box(Vec3(Real(i) * 1.2 + 4, 3, 0, 0), HALF, 1, False))
        log.created(w, out[i])
    log.commit(w)
    return out^


def test_refused(mut s: Suite) raises:
    var w = world()
    var a = w.add_box(Vec3(0, 3, 0, 0), HALF, 1, False)
    var log = UndoLog()
    var two = add_two(log, w)
    var j = w.add_ball_joint(two[1], a, O, O)
    s.check(refused(log, w) and w.is_alive(two[0]), "two bodies added, a joint made on the second outside the log")
    w.remove_joint(j)
    _ = w.scene.add_drive(AngularDrive.make(unpack_body(a).index(), unpack_body(two[1]).index(), Quat.identity(), 4, 0.7, 50))
    s.check(refused(log, w) and w.is_alive(two[0]), "...or a drive")
    w.scene.drives.clear()
    s.check(log.undo(w) and not w.is_alive(two[0]) and not w.is_alive(two[1]), "without them it is undone")

    var b = EmbedWorld(DT, O)
    var blog = UndoLog()
    blog.begin(b, "statue")
    _ = b.add_fracture_box(Vec3(0, 2, 0, 0), HALF, 8, 3, 1e6, 1000)
    var parts = List[Int64]()
    for i in range(8):
        parts.append(b.fragment_handle(i))
        blog.created(b, parts[i])
    blog.commit(b)
    var raised = False
    try:
        _ = blog.undo(b)
    except:
        raised = True
    var there = 0
    for h in parts:
        there += Int(b.is_alive(h))
    var held = 0
    for x in b.scene.joints:
        held += Int(x.kind != JointKind.broken)
    s.check(raised and there == 8 and held > 6, "the fragments of a welded object cannot go one by one")

    for k in range(2):
        w = world()
        a = w.add_box(Vec3(0, 3, 0, 0), HALF, 1, False)
        var v: List[Real] = [4, 1, -2, 8, 1, -2, 8, 1, 2, 4, 1, 2]
        var still = QuatBody6.at_rest(O, Inertia3.box(1, 1, 1, 1))
        var m = pack_body(w.scene.add_trimesh(still.copy(), v, [0, 2, 1, 0, 3, 2]))
        log = UndoLog()
        log.begin(w, "edit")
        log.touch(w, a)
        log.touch(w, m)
        w.teleport(a, Vec3(0, 5, 0, 0), Quat.identity())
        if k == 0:
            w.scene.colliders.move_trimesh(2, [4, 2, -2, 8, 2, -2, 8, 2, 2, 4, 2, 2])
        else:
            w.scene.set_triangle_materials(unpack_body(m), [1, 2])
        log.commit(w)
        w.remove(m)
        w.reserve_slot(m)
        if k == 0:
            v.extend([6, 3, 0])
            _ = w.scene.add_trimesh(still^, v, [0, 2, 1, 0, 3, 2])
        else:
            _ = w.scene.add_trimesh(still^, v, [0, 2, 1])
        s.check(w.is_alive(m) and refused(log, w), "a mesh with other " + ("vertices" if k == 0 else "triangles") + " under the handle")

    # a save from before the second body was made, in which the first is gone too: its slot is free, but never gave it out
    w = world()
    var p = w.add_box(Vec3(0, 3, 0, 0), HALF, 1, False)
    w.remove(w.add_box(Vec3(3, 3, 0, 0), HALF, 1, False))
    var early = w.save()
    var q = w.add_box(Vec3(3, 3, 0, 0), HALF, 1, False)
    log = UndoLog()
    log.begin(w, "delete both")
    log.touch(w, p)
    log.touch(w, q)
    w.remove(p)
    w.remove(q)
    log.commit(w)
    w.load(early)
    w.remove(p)
    s.check(refused(log, w) and not w.is_alive(p), "a world in which the second body of the step has not been made yet")


def test_impulses(mut s: Suite) raises:
    """The impulses that a joint and a drive had in the last step are no part of an edit: they fit no other world."""
    var w = world()
    var a = w.add_box(Vec3(0, 4, 0, 0), HALF, 0, True)
    var b = w.add_box(Vec3(1.2, 4, 0, 0), HALF, 1, False)
    var c = w.add_box(Vec3(2.4, 4, 0, 0), HALF, 1, False)
    var j = w.add_hinge_joint(a, b, Vec3(0.6, 0, 0, 0), Vec3(-0.6, 0, 0, 0), Vec3(0, 0, 1, 0))
    _ = w.add_weld_joint(b, c, Vec3(0.6, 0, 0, 0), Vec3(-0.6, 0, 0, 0))
    w.set_joint_limits(j, -0.05, 0.05)
    _ = w.scene.add_drive(AngularDrive.make(1, 2, turn(0.3), 4, 0.7, 50))
    run(w, 30)
    ref joint = w.scene.joints[j]
    ref ext = w.scene.jext[j]
    var drive = w.scene.drives[0].acc
    s.check(
        dot3(joint.acc, joint.acc) > 0 and dot3(joint.acc_ang, joint.acc_ang) > 0 and ext.acc_lo + ext.acc_hi != 0
        and dot3(drive, drive) > 0,
        "a hinge at its limit and a drive under load",
    )
    var log = UndoLog()
    log.begin(w, "look")
    log.touch_joint(w, j)
    run(w, 1)
    log.commit(w)
    s.eqi(log.steps(), 0, "a joint is named and a tick runs: no step")
    log.begin(w, "limits")
    log.touch_joint(w, j)
    w.set_joint_limits(j, -0.04, 0.04)
    w.scene.drives[0].target = turn(0.2)
    log.commit(w)
    run(w, 1)
    for k in range(2):
        _ = log.undo(w) if k == 0 else log.redo(w)
        var none = dot3(w.scene.joints[j].acc, w.scene.joints[j].acc) == 0
        none = none and dot3(w.scene.joints[j].acc_ang, w.scene.joints[j].acc_ang) == 0
        none = none and w.scene.jext[j].acc_lo == 0 and w.scene.jext[j].acc_hi == 0
        none = none and dot3(w.scene.drives[0].acc, w.scene.drives[0].acc) == 0
        s.check(none, ("undone" if k == 0 else "redone") + ": the joint and the drive start without impulses")
        run(w, 1)


def dot3(a: Vec3, b: Vec3) -> Real:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def test_nested(mut s: Suite) raises:
    var w = world()
    var v: List[Real] = [4, 1, -2, 8, 1, -2, 8, 1, 2, 4, 1, 2]
    var hs = List[Int64]()
    for k in range(2):
        for i in range(4):
            v[3 * i] += 5 * Real(k)
        hs.append(pack_body(w.scene.add_trimesh(QuatBody6.at_rest(O, Inertia3.box(1, 1, 1, 1)), v, [0, 2, 1, 0, 3, 2])))
    var a = w.add_box(Vec3(0, 3, 0, 0), HALF, 1, False)
    var before = bytes_of(w)
    var log = UndoLog()
    log.begin(w, "outer")
    log.touch(w, hs[0])
    log.begin(w, "inner")
    log.touch(w, hs[1])
    v[1] = 3
    w.scene.colliders.move_trimesh(2, v)
    log.commit(w)
    log.commit(w)
    var after = bytes_of(w)
    s.check(after != before and back_and_forth(log, w, before, after), "one mesh named outside, another one changed inside")

    log.begin(w, "outer")
    log.touch(w, a)
    w.teleport(a, Vec3(1, 3, 0, 0), Quat.identity())
    log.begin(w, "inner")
    log.touch(w, a)
    w.teleport(a, Vec3(2, 3, 0, 0), Quat.identity())
    log.commit(w)
    log.commit(w)
    after = bytes_of(w)
    s.check(back_and_forth(log, w, before, after), "a body moved outside and again inside goes back to where it was at first")


def test_frozen(mut s: Suite) raises:
    var w = world()
    var v: List[Real] = [-2, 0, -2, 2, 0, -2, 2, 0, 2, -2, 0, 2]
    var body = QuatBody6(Vec3(6, 1, 0, 0), Quat.identity(), O, O, Inertia3.box(1, 1, 1, 1))
    var h = pack_body(w.scene.add_trimesh(body^, v, [0, 2, 1, 0, 3, 2]))
    w.set_kinematic(h)
    w.teleport(h, Vec3(5, 1.5, 0.5, 0), turn(0.4))
    run(w, 1)
    w.scene.freeze(unpack_body(h))
    var before = bytes_of(w)
    var log = UndoLog()
    log.begin(w, "delete")
    log.touch(w, h)
    w.remove(h)
    log.commit(w)
    var good = log.undo(w) and bytes_of(w) == before and log.redo(w) and not w.is_alive(h)
    s.check(good and log.undo(w) and bytes_of(w) == before, "a kinematic mesh that was moved and then frozen, deleted and back, twice")


def test_rest(mut s: Suite) raises:
    """Who sleeps, and for how long the others have been still, is compared a block of bodies at a time."""
    var w = world()
    var a = w.add_box(Vec3(0, 0.5, 0, 0), HALF, 1, False)
    run(w, 200)
    var log = UndoLog()
    w.scene.bset.sleep_timer[1] = 0
    push(log, w, a)
    s.check(not w.is_sleeping(a) and log.undo(w) and w.is_sleeping(a), "a body that was put to sleep by hand sleeps again")

    w.scene.wake(unpack_body(a))
    run(w, 5)
    var before = bytes_of(w)
    var still = w.scene.bset.sleep_timer[1]
    push(log, w, a)
    s.check(still > 0 and w.scene.bset.sleep_timer[1] == 0 and log.undo(w), "a body that lay still for five ticks is pushed")
    s.check(w.scene.bset.sleep_timer[1] == still and bytes_of(w) == before, "undone, it has been still for as long as before")

    run(w, 200)
    var asleep = w.is_sleeping(a)
    log.begin(w, "push and add")
    log.touch(w, a)
    w.set_velocity(a, Vec3(0.5, 0, 0, 0), O)
    log.created(w, w.add_box(Vec3(4, 0.5, 0, 0), HALF, 1, False))
    log.commit(w)
    s.check(asleep and log.undo(w) and w.is_sleeping(a), "a sleeping body pushed and another one added in one step")


def test_awake(mut s: Suite) raises:
    """What keeps a body awake besides its place and its speed."""
    var labels: List[String] = [
        "the top box is spun", "a force acts on the top box", "a torque acts on the top box",
        "the top box may not sleep any more", "the top box is made kinematic",
    ]
    for k in range(len(labels)):
        var w = world()
        var hs = pile(w)
        var top = unpack_body(hs[2])
        var asleep = w.is_sleeping(hs[2])
        var log = UndoLog()
        push(log, w, hs[1])
        if k == 0:
            w.set_velocity(hs[2], O, Vec3(0, 5, 0, 0))
        elif k == 1:
            w.scene.add_force(top, Vec3(0, 600, 0, 0))
        elif k == 2:
            w.scene.add_torque(top, Vec3(0, 200, 0, 0))
        elif k == 3:
            w.scene.set_can_sleep(top, False)
        else:
            w.set_kinematic(hs[2])
        _ = log.undo(w)
        var at = w.state(hs[2])
        s.check(asleep and not w.is_sleeping(hs[2]), labels[k] + " outside the log, in the same tick: undo leaves it awake")
        if k < 3:
            run(w, 20)
            var now = w.state(hs[2])
            s.check(now.pos[1] - at.pos[1] > 0.3 if k == 1 else abs(now.rot.y - at.rot.y) > 0.05, "...and it moves")


def test_refused_more(mut s: Suite) raises:
    for k in range(2):
        var w = world()
        var a = w.add_box(Vec3(0, 3, 0, 0), HALF, 1, False)
        var b = w.add_box(Vec3(3, 3, 0, 0), HALF, 1, False)
        _ = w.scene.add_drive(AngularDrive.make(1, 2, turn(0.1), 4, 0.7, 50))
        _ = w.scene.add_contact_rule(ContactRule(2, .conveyor(Vec3(1, 0, 0, 0))))
        var log = UndoLog()
        log.begin(w, "without")
        log.touch(w, a)
        if k == 0:
            w.scene.drives.clear()
        else:
            w.scene.remove_contact_rule(0)
        log.commit(w)
        if k == 1:
            w.scene.drives.clear()
        else:
            w.scene.remove_contact_rule(0)
        w.remove(b)
        s.check(refused(log, w), "the body of a " + ("drive" if k == 0 else "contact rule") + " that the step removed is gone")


def test_material(mut s: Suite) raises:
    var w = world()
    w.set_material_softness(1, 20, 1)
    var log = UndoLog()
    log.begin(w, "soften")
    w.set_material_softness(4, 30, 0.5)
    log.commit(w)
    for _ in range(2):
        _ = log.undo(w)
        s.check(len(w.scene.material_hz) == 2 and len(w.scene.material_zeta) == 2, "a new material undone: both of its lists end where they did")
        _ = log.redo(w)
        s.check(w.scene.material_hz[4] == 30 and w.scene.material_zeta[4] == 0.5, "redone")


def main() raises:
    var s = Suite("undo_corners")
    test_contacts(s)
    test_host(s)
    test_mesh(s)
    test_inner(s)
    test_terrain(s)
    test_shape(s)
    test_sleep(s)
    test_refused(s)
    test_impulses(s)
    test_nested(s)
    test_frozen(s)
    test_rest(s)
    test_awake(s)
    test_refused_more(s)
    test_material(s)
    s.finish()
