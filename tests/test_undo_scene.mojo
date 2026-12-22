# tier: integration
"""Undo of what an edit changes besides the columns of one body (ROADMAP 17.43).

  drives    a driven body is deleted and comes back with its drive; the targets a game sets meanwhile stay.
  rules     two contact rules and two surface materials; an entry another rule took meanwhile refuses the undo.
  mesh      edge flags, triangle materials, moved vertices, made kinematic and static, deleted after an edit in the same
            transaction; two equal meshes never share their data after an undo.
  late      a body, its joint and its rule made before the log heard of any of them.
  merge     drags that change more than a body's pose (a mesh, a joint, a rule, a surface material) are one step.
  loaded    a load inside a transaction ends it with an error, and the log goes on.
"""

from embed.undo import UndoLog
from embed.world import EmbedWorld, pack_body, unpack_body
from geometry.quat import Quat
from geometry.vec import Real, Vec3
from harness.runner import Suite
from physics.ccd6 import CCD_BULLET
from physics.contact6 import ContactRule, RULE_CONVEYOR
from physics.joints6 import AngularDrive, JOINT_BROKEN
from physics.rigid6 import Inertia3, QuatBody6

comptime DT = 1.0 / 60.0
comptime O = Vec3(0, 0, 0, 0)
comptime ONE = Vec3(0.5, 0.5, 0.5, 0)


def world() raises -> EmbedWorld:
    var w = EmbedWorld(DT, Vec3(0, -9.81, 0, 0))
    _ = w.add_box(Vec3(0, -0.5, 0, 0), Vec3(20, 0.5, 20, 0), 0, True)
    return w^


def turn(a: Real) -> Quat:
    return Quat.from_axis_angle(Vec3(0, 1, 0, 0), a)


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
    for d in range(len(sc.drives)):
        sc.drives[d].acc = O
    return w.save()


def quad(x: Real, y: Real) -> List[Real]:
    return [x - 2, y, -2, x + 2, y, -2, x + 2, y, 2, x - 2, y, 2]


def add_mesh(mut w: EmbedWorld, x: Real) raises -> Int64:
    var b = QuatBody6.at_rest(O, Inertia3.box(1, 1, 1, 1))
    return pack_body(w.scene.add_trimesh(b^, quad(x, 1), [0, 2, 1, 0, 3, 2]))


def back_and_forth(mut log: UndoLog, mut w: EmbedWorld, before: List[UInt8], after: List[UInt8]) raises -> Bool:
    """Undo, redo and undo the latest step; the world is each time the one recorded there."""
    var good = log.undo(w) and bytes_of(w) == before
    good = log.redo(w) and bytes_of(w) == after and good
    return log.undo(w) and bytes_of(w) == before and good


def test_drives(mut s: Suite) raises:
    var w = world()
    var hs = List[Int64]()
    for i in range(3):
        hs.append(w.add_box(Vec3(Real(i) * 1.1, 2, 0, 0), ONE, 1, False))
    var j0 = w.add_ball_joint(hs[0], hs[1], Vec3(0.55, 0, 0, 0), Vec3(-0.55, 0, 0, 0))
    var j1 = w.add_ball_joint(hs[1], hs[2], Vec3(0.55, 0, 0, 0), Vec3(-0.55, 0, 0, 0))
    _ = w.scene.add_drive(AngularDrive.make(1, 2, Quat.identity(), 4, 0.7, 50))
    _ = w.scene.add_drive(AngularDrive.make(2, 3, turn(0.1), 5, 0.8, 60))
    run(w, 5)
    var before = bytes_of(w)
    var log = UndoLog()
    log.begin("cut the arm")
    log.touch(w, hs[2])
    w.scene.drives.shrink(1)
    w.remove_joint(j1)
    w.remove(hs[2])
    log.commit(w)
    var after = bytes_of(w)
    s.check(back_and_forth(log, w, before, after), "a driven body deleted and back: the save is the recorded one")
    _ = log.redo(w)
    w.scene.drives[0].target = turn(0.6)  # the game poses what is left
    s.check(log.undo(w) and len(w.scene.drives) == 2, "the drive is back")
    s.check(w.scene.drives[0].target.y == turn(0.6).y and w.scene.drives[1].max_torque == 60, "the other one keeps its new target")
    _ = log.redo(w)

    log.begin("motor")
    log.touch_scene(w)
    _ = w.scene.add_drive(AngularDrive.make(1, 2, turn(0.3), 9, 1, 5))
    log.commit(w)
    before = bytes_of(w)
    _ = w.scene.add_drive(AngularDrive.make(0, 1, turn(0.3), 9, 1, 5))  # outside the log
    var refused = False
    try:
        _ = log.undo(w)
    except:
        refused = True
    w.scene.drives.shrink(2)
    s.check(refused and bytes_of(w) == before, "a drive added since, outside the log: refused, nothing changed")
    s.check(log.undo(w) and len(w.scene.drives) == 1, "without it the undo works")
    log.begin("watch")
    log.touch_scene(w)
    run(w, 3)
    var steps = log.steps()
    log.commit(w)
    s.eqi(log.steps(), steps, "impulses of a drive are not an edit")
    _ = j0


def test_rules(mut s: Suite) raises:
    var w = world()
    var a = w.add_box(Vec3(0, 1, 0, 0), ONE, 1, False)
    var b = w.add_box(Vec3(3, 1, 0, 0), ONE, 1, False)
    _ = w.scene.add_contact_rule(ContactRule(RULE_CONVEYOR, 1, Vec3(0.5, 0, 0, 0), 0))
    var log = UndoLog()
    var before = bytes_of(w)
    log.begin("belt")
    log.touch_scene(w)
    w.scene.set_contact_rule(0, ContactRule(RULE_CONVEYOR, 1, Vec3(0, 0, 2, 0), 0))
    _ = w.scene.add_contact_rule(ContactRule(RULE_CONVEYOR, 0, Vec3(1, 0, 0, 0), 0))
    w.set_material_friction(3, 0.2)
    w.set_material_softness(2, 30, 1)
    log.commit(w)
    var after = bytes_of(w)
    s.check(back_and_forth(log, w, before, after), "two rules and two surface materials undone, redone, undone")

    log.begin("delete")
    log.touch(w, a)
    w.remove(a)
    log.commit(w)
    var k = w.scene.add_contact_rule(ContactRule(RULE_CONVEYOR, 2, Vec3(1, 0, 0, 0), 0))  # takes the free entry
    before = bytes_of(w)
    var refused = False
    try:
        _ = log.undo(w)
    except:
        refused = True
    s.check(k == 0 and refused and bytes_of(w) == before, "a rule in the place of a deleted body's rule: refused, nothing changed")
    w.scene.remove_contact_rule(k)
    s.check(log.undo(w) and w.scene.rules[0].body == 1 and w.is_alive(a), "without it the body comes back with its rule")
    _ = b


def test_mesh(mut s: Suite) raises:
    var w = world()
    var h = add_mesh(w, 0)
    var id = unpack_body(h)
    var log = UndoLog()
    var before = bytes_of(w)
    log.begin("edges")
    log.touch(w, h)
    w.scene.set_mesh_active_angle(id, 1.0)
    w.scene.set_triangle_materials(id, [2, 3])
    log.commit(w)
    var painted = bytes_of(w)
    s.check(painted != before and back_and_forth(log, w, before, painted), "edge flags and triangle materials")
    _ = log.redo(w)

    log.begin("shift")
    log.touch(w, h)
    w.scene.colliders.move_trimesh(1, quad(0.5, 1.5))
    log.commit(w)
    var shifted = bytes_of(w)
    s.check(back_and_forth(log, w, painted, shifted), "the vertices of a fixed mesh")
    s.eqi(Int(w.scene.colliders.world_aabb[1].min[1] * 8), 8, "and its bounds")

    # all of it in one transaction that ends with the mesh deleted
    log.begin("shift, paint, delete")
    log.touch(w, h)
    w.scene.colliders.move_trimesh(1, quad(-3, 2))
    w.scene.set_triangle_materials(id, [7, 7])
    w.remove(h)
    log.commit(w)
    var gone = bytes_of(w)
    s.check(back_and_forth(log, w, painted, gone), "deleted after it was moved and painted: back as before the transaction")

    # a mesh that moves with its body
    log.begin("carry")
    log.touch(w, h)
    w.set_kinematic(h)
    log.commit(w)
    var kinematic = bytes_of(w)
    s.check(back_and_forth(log, w, painted, kinematic) and len(w.scene.kin_mesh) == 0, "made kinematic")
    _ = log.redo(w)
    log.begin("move")
    log.touch(w, h)
    w.teleport(h, Vec3(0.5, 0.25, 0, 0), turn(0.5))
    log.commit(w)
    w.scene._refresh_kinematic_meshes()
    var there = bytes_of(w)
    s.check(log.undo(w) and bytes_of(w) == kinematic, "moved: the vertices go back with the body")
    s.check(log.redo(w) and bytes_of(w) == there, "and there again")
    log.begin("static")
    log.touch(w, h)
    w.scene.set_static(id)
    log.commit(w)
    var fixed = bytes_of(w)
    s.check(back_and_forth(log, w, there, fixed), "made static and back")
    log.begin("delete")
    log.touch(w, h)
    w.remove(h)
    log.commit(w)
    gone = bytes_of(w)
    s.check(back_and_forth(log, w, there, gone), "a kinematic mesh deleted and back")
    w.teleport(h, Vec3(1, 0, 0, 0), Quat.identity())
    w.scene._refresh_kinematic_meshes()
    s.check(w.scene.colliders.meshes[w.scene.colliders.mesh_id[1]].v[0] == -1, "it still moves with its body")

    # a box becomes a mesh that is painted before the commit
    var c = w.add_box(Vec3(6, 1, 0, 0), ONE, 1, False)
    before = bytes_of(w)
    log.begin("box to mesh")
    log.touch(w, c)
    w.remove(c)
    w.reserve_slot(c)
    var m = add_mesh(w, 6)
    w.scene.set_triangle_materials(unpack_body(m), [4, 5])
    log.commit(w)
    var after = bytes_of(w)
    s.check(m == c and back_and_forth(log, w, before, after), "a box replaced by a mesh under its handle")

    # heightfield: the angle its edge flags are computed with, and materials
    var heights = List[Real](length=20 * 18, fill=0.5)
    for i in range(20 * 18):
        heights[i] += 0.04 * Real(i % 3)
    var f = w.add_heightfield(heights, 20, 18, 0.25, 10, 0)
    before = bytes_of(w)
    log.begin("ground")
    log.touch(w, f)
    w.scene.set_mesh_active_angle(unpack_body(f), 0.5)
    w.scene.set_triangle_materials(unpack_body(f), List[Int](length=2 * 19 * 17, fill=6))
    log.commit(w)
    after = bytes_of(w)
    s.check(after != before and back_and_forth(log, w, before, after), "edge angle and materials of a heightfield")


def test_equal_meshes(mut s: Suite) raises:
    """Tables are renumbered by a load: the row a deleted mesh had may now be the one of another mesh that is equal."""
    var w = world()
    var a = add_mesh(w, 0)
    var b = add_mesh(w, 0)
    var log = UndoLog()
    log.begin("delete")
    log.touch(w, a)
    w.remove(a)
    log.commit(w)
    var x = w.add_box(Vec3(9, 1, 0, 0), ONE, 1, False)  # the slot has no mesh any more
    w.load(w.save())
    w.remove(x)
    _ = log.undo(w)
    ref cs = w.scene.colliders
    s.check(w.is_alive(a) and cs.mesh_id[1] != cs.mesh_id[2], "two equal meshes, one deleted, saved, loaded, undone: each has its own data")
    w.scene.set_triangle_materials(unpack_body(a), [1, 1])
    s.eqi(len(cs.meshes[cs.mesh_id[2]].material), 0, "painting one leaves the other")
    _ = b


def test_late(mut s: Suite) raises:
    var w = world()
    var a = w.add_box(Vec3(0, 0.5, 0, 0), ONE, 1, False)
    run(w, 100)
    s.check(w.is_sleeping(a), "a box is asleep")
    var before = bytes_of(w)
    var log = UndoLog()
    log.begin("add an arm")
    var b = w.add_box(Vec3(0, 2, 0, 0), ONE, 1, False)
    var j = w.add_hinge_joint(a, b, Vec3(0, 0.75, 0, 0), Vec3(0, -0.75, 0, 0), Vec3(0, 0, 1, 0))
    w.set_joint_break(j, 500, 500)
    _ = w.scene.add_contact_rule(ContactRule(RULE_CONVEYOR, 2, Vec3(1, 0, 0, 0), 0))
    _ = w.scene.add_drive(AngularDrive.make(1, 2, Quat.identity(), 4, 0.7, 50))
    w.scene.set_ccd_mode(unpack_body(b), CCD_BULLET)
    w.scene.set_damping(unpack_body(b), 0.5, 0.5)
    w.scene.set_rolling_resistance(2, 0.1)
    w.scene.set_contact_reporting(unpack_body(b), True)
    log.created(w, b)  # the first thing the log hears
    log.commit(w)
    var after = bytes_of(w)
    _ = log.undo(w)
    s.check(not w.is_alive(b) and len(w.scene.rules) == 0 and len(w.scene.drives) == 0, "body, rule and drive are gone")
    s.eqi(w.scene.joints[j].kind, JOINT_BROKEN, "and the joint")
    ref bs = w.scene.bset
    s.check(not (bs.any_props or bs.any_contact_model or bs.any_report or bs.any_bullet or w.scene.any_break), "and the passes they switched on")
    s.check(log.redo(w) and bytes_of(w) == after, "redone: the save is the one after the edit")
    _ = log.undo(w)
    run(w, 60)
    s.check(w.is_sleeping(a) and w.state(a).pos[1] > 0.49, "what was there rests on")
    _ = before


def test_merge(mut s: Suite) raises:
    var w = world()
    var fixed = add_mesh(w, 0)
    var moving = add_mesh(w, 8)
    var a = w.add_box(Vec3(0, 3, 0, 0), ONE, 1, False)
    var b = w.add_box(Vec3(2, 3, 0, 0), ONE, 1, False)
    var j = w.add_hinge_joint(a, b, Vec3(1, 0, 0, 0), Vec3(-1, 0, 0, 0), Vec3(0, 0, 1, 0))
    _ = w.scene.add_contact_rule(ContactRule(RULE_CONVEYOR, 3, Vec3(0, 0, 0, 0), 0))
    w.set_kinematic(moving)
    w.teleport(moving, Vec3(0.5, 0, 0, 0), turn(0.2))
    w.scene._refresh_kinematic_meshes()
    var log = UndoLog()
    var before = bytes_of(w)

    for i in range(1, 6):
        log.begin("drag a fixed mesh", 1)
        log.touch(w, fixed)
        w.scene.colliders.move_trimesh(1, quad(Real(i), 1))
        if i == 3:
            w.scene.set_triangle_materials(unpack_body(fixed), [1, 2])
        log.commit(w)
    var after = bytes_of(w)
    s.eqi(log.steps(), 1, "five moves of a fixed mesh are one step")
    s.check(back_and_forth(log, w, before, after), "...undone, redone, undone")

    for i in range(1, 6):
        log.begin("drag a kinematic mesh", 2)
        log.touch(w, moving)
        w.teleport(moving, Vec3(Real(i), 0, 0, 0), turn(0.1 * Real(i)))
        log.commit(w)
        w.scene._refresh_kinematic_meshes()
    after = bytes_of(w)
    s.eqi(log.steps(), 1, "five moves of a kinematic mesh are one step")
    s.check(back_and_forth(log, w, before, after), "...undone, redone, undone")

    for i in range(1, 6):
        log.begin("slider", 3)
        log.touch_scene(w)
        log.touch_joint(w, j)
        w.scene.set_contact_rule(0, ContactRule(RULE_CONVEYOR, 3, Vec3(Real(i), 0, 0, 0), 0))
        w.set_joint_motor(j, 1, Real(i), 10)
        w.set_material_friction(i % 2, 0.1 * Real(i))
        log.commit(w)
    after = bytes_of(w)
    s.eqi(log.steps(), 1, "five values of a belt's speed, a motor and two surface materials are one step")
    s.check(back_and_forth(log, w, before, after), "...undone, redone, undone")

    log.begin("slider", 3)
    log.touch_scene(w)
    w.scene.set_contact_rule(0, ContactRule(RULE_CONVEYOR, 3, Vec3(1, 0, 0, 0), 0))
    log.commit(w)
    log.begin("slider", 3)
    log.touch_scene(w)
    w.scene.set_contact_rule(0, ContactRule(RULE_CONVEYOR, 3, Vec3(0, 0, 0, 0), 0))
    log.commit(w)
    s.eqi(log.steps(), 0, "back where it began: no step")

    # what is not a drag stays apart, with the same key too
    log.begin("add", 4)
    log.created(w, w.add_box(Vec3(0, 6, 0, 0), ONE, 1, False))
    log.commit(w)
    log.begin("add", 4)
    log.created(w, w.add_box(Vec3(0, 8, 0, 0), ONE, 1, False))
    log.commit(w)
    log.begin("joint", 5)
    log.created_joint(w, w.add_distance_joint(a, b, O, O, 2))
    log.commit(w)
    log.begin("joint", 5)
    log.touch_joint(w, 1)
    w.remove_joint(1)
    log.commit(w)
    log.begin("move", 6)
    log.touch(w, a)
    w.teleport(a, Vec3(0, 4, 0, 0), Quat.identity())
    log.commit(w)
    log.begin("move", 6)
    log.touch(w, b)
    w.teleport(b, Vec3(2, 4, 0, 0), Quat.identity())
    log.commit(w)
    s.eqi(log.steps(), 6, "two bodies added, a joint made and removed, two different bodies moved: six steps")
    var n = 0
    while log.undo(w):
        n += 1
    s.eqi(n, 6, "six undos")
    # what was added leaves the free slots a removal leaves
    var twin = world()
    twin.load(before)
    var first = twin.add_box(Vec3(5, 5, 5, 0), ONE, 2, False)
    var second = twin.add_box(Vec3(6, 6, 6, 0), ONE, 3, False)
    twin.remove_joint(twin.add_distance_joint(a, b, O, O, 2))
    twin.remove(first)
    twin.remove(second)
    s.check(bytes_of(w) == bytes_of(twin), "all undone: the save is that of a world whose additions were removed")


def test_tiers(mut s: Suite) raises:
    var w = world()
    var a = w.add_box(Vec3(0, 1, 0, 0), ONE, 1, False)
    w.scene.set_tier_table([4, 2], [4, 2], [1, 2])
    w.scene.set_body_tiers([0, 0])
    var log = UndoLog()
    log.begin("far away")
    log.touch(w, a)
    w.scene.set_body_tiers([0, 1])
    log.commit(w)
    s.check(log.undo(w) and w.scene.body_tier(1) == 0 and log.redo(w) and w.scene.body_tier(1) == 1, "the solver tier of a body")
    log.begin("delete")
    log.touch(w, a)
    w.remove(a)
    log.commit(w)
    s.check(log.undo(w) and w.scene.body_tier(1) == 1, "comes back with it")
    log.begin("kinematic")
    log.touch(w, a)
    w.set_kinematic(a)
    log.commit(w)
    s.check(log.undo(w) and w.scene.bset.is_dynamic(1) and log.redo(w) and w.scene.bset.is_kinematic(1), "dynamic to kinematic")


def test_loaded(mut s: Suite) raises:
    var w = world()
    var a = w.add_box(Vec3(0, 1, 0, 0), ONE, 1, False)
    var log = UndoLog()
    log.begin("move")
    log.touch(w, a)
    w.teleport(a, Vec3(1, 1, 0, 0), Quat.identity())
    log.commit(w)
    var raised = 0
    for k in range(2):
        log.begin("outer")
        log.touch(w, a)
        log.begin("inner")
        log.touch(w, a)
        w.load(w.save())
        for _ in range(2):
            try:
                if k == 0:
                    log.abort(w)
                else:
                    log.commit(w)
            except:
                raised += 1
    # the inner commit has nothing to compare yet: it hands over to the outer one, which raises
    s.eqi(raised, 3, "a load inside a transaction: abort and the outermost commit raise")
    s.check(log.depth == 0 and log.steps() == 1, "the transactions are closed, the steps before stay")
    s.check(log.undo(w) and w.state(a).pos[0] == 0, "and work")
    var early = 0
    for k in range(6):
        try:
            if k == 0:
                log.touch(w, a)
            elif k == 1:
                log.touch_scene(w)
            elif k == 2:
                log.touch_joint(w, 0)
            elif k == 3:
                log.abort(w)
            elif k == 4:
                log.commit(w)
            else:
                log.created(w, a)
        except:
            early += 1
    s.eqi(early, 6, "every call outside a transaction raises")


def main() raises:
    var s = Suite("undo_scene")
    test_drives(s)
    test_rules(s)
    test_mesh(s)
    test_equal_meshes(s)
    test_late(s)
    test_merge(s)
    test_tiers(s)
    test_loaded(s)
    s.finish()
