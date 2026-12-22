# tier: integration
"""A body slot that is used again starts clean (ROADMAP 17.0i, 17.43).

`ContactScene6.remove_body` frees a slot and the next body added takes it. What the scene keeps per body outside
`BodySet` and `ColliderSet` goes with the body that leaves:

  kinematic meshes  `set_kinematic` keeps a mesh's vertices in the body frame. A kinematic box in the slot steps, and a
                    second kinematic mesh in the slot moves its own vertices.
  contact rules     a belt or an ice patch does not act on the next body in the slot; the index of another body's rule
                    does not change, and a freed index is used again.
  tiers             the tier of the body that left (17.85) is not the next one's.
  free slots        the save does not carry what a removed body was: its shape, pose and properties are gone from it.
  extreme           200 add / remove cycles in one slot leave nothing behind; a rule on a removed body is refused.
"""

from harness.runner import Suite
from geometry.quat import Quat
from geometry.vec import Real, Vec3
from physics.rigid6 import QuatBody6, Inertia3, Pose6
from physics.solver6 import BodyId, ContactScene6
from physics.contact6 import ContactRule, RULE_CONVEYOR, RULE_FRICTION
from physics.serialize import scene_to_bytes

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)
comptime O = Vec3(0, 0, 0, 0)


def _box(mut sc: ContactScene6[QuatBody6], c: Vec3, h: Vec3, fixed: Bool) raises -> BodyId:
    var id = sc.add(QuatBody6.at_rest(c, Inertia3.box(1, h[0], h[1], h[2])), h, fixed)
    if not fixed:
        sc.set_can_sleep(id, False)
    return id


def _tri(mut sc: ContactScene6[QuatBody6], at: Vec3, size: Real) raises -> BodyId:
    """One triangle, `size` from its centre to each side, in the plane y = at.y."""
    var v: List[Real] = [at[0] - size, at[1], at[2] - size, at[0] + size, at[1], at[2] - size, at[0], at[1], at[2] + size]
    var t: List[Int] = [0, 2, 1]
    return sc.add_trimesh(QuatBody6.at_rest(at, Inertia3.box(1, 1, 1, 1)), v, t)


def _corner(sc: ContactScene6[QuatBody6], id: BodyId) -> Vec3:
    ref m = sc.colliders.meshes[sc.colliders.mesh_id[id.index()]]
    return Vec3(m.v[0], m.v[1], m.v[2], 0)


def main() raises:
    var s = Suite("slot_reuse")

    # ---- kinematic meshes --------------------------------------------------------
    var a = ContactScene6[QuatBody6]()
    _ = _box(a, Vec3(0, -5, 0, 0), Vec3(20, 0.5, 20, 0), True)
    var first = _tri(a, Vec3(0, 0, 0, 0), 1)
    a.set_kinematic(first)
    a.set_velocity(first, Vec3(1, 0, 0, 0), O)
    for _ in range(3):
        a.step_soft(DT, G)
    a.remove_body(first)
    s.eqi(len(a.kin_mesh), 0, "a removed kinematic mesh is off the list")
    var second = _tri(a, Vec3(0, 2, 0, 0), 3)
    s.eqi(second.index(), first.index(), "the next body takes the slot")
    a.set_kinematic(second)
    a.set_velocity(second, Vec3(1, 0, 0, 0), O)
    for _ in range(60):
        a.step_soft(DT, G)
    var c = _corner(a, second)
    print("  second mesh, first corner after 1 s at 1 m/s:", c[0], c[1], c[2])
    s.check(abs(c[0] - (-3 + 1)) < 1e-3 and abs(c[1] - 2) < 1e-3 and abs(c[2] + 3) < 1e-3, "a second kinematic mesh in the slot moves its own vertices")
    a.remove_body(second)
    var box = _box(a, Vec3(0, 3, 0, 0), Vec3(0.5, 0.5, 0.5, 0), False)
    s.eqi(box.index(), first.index(), "then a box takes it")
    a.set_kinematic(box)
    a.set_velocity(box, Vec3(0, 1, 0, 0), O)
    for _ in range(60):
        a.step_soft(DT, G)
    s.almost(Float64(a.bset.bodies[box.index()].position()[1]), 4, "a kinematic box in the slot steps", tol=1e-3)

    # ---- contact rules -----------------------------------------------------------
    var b = ContactScene6[QuatBody6]()
    var belt = _box(b, Vec3(0, -0.5, 0, 0), Vec3(20, 0.5, 5, 0), True)
    var ice = _box(b, Vec3(0, -0.5, 20, 0), Vec3(20, 0.5, 5, 0), True)
    var r_belt = b.add_contact_rule(ContactRule(RULE_CONVEYOR, belt.index(), Vec3(2, 0, 0, 0), 0))
    var r_ice = b.add_contact_rule(ContactRule(RULE_FRICTION, ice.index(), O, 0))
    var crate = _box(b, Vec3(0, 0.2, 0, 0), Vec3(0.2, 0.2, 0.2, 0), False)
    for _ in range(120):
        b.step_soft(DT, G)
    s.check(b.bset.bodies[crate.index()].linear_velocity()[0] > 1.9, "the belt moves the crate")
    b.remove_body(belt)
    var floor = _box(b, Vec3(0, -0.5, 0, 0), Vec3(20, 0.5, 5, 0), True)
    s.eqi(floor.index(), belt.index(), "a plain floor takes the belt's slot")
    for _ in range(120):
        b.step_soft(DT, G)
    var vx = b.bset.bodies[crate.index()].linear_velocity()[0]
    print("  crate on the plain floor after 2 s: vx", vx)
    s.check(abs(vx) < 1e-2, "the floor in the belt's slot is not a belt")
    s.check(b.rules[r_ice].body == ice.index() and b.rules[r_ice].kind == RULE_FRICTION, "the other rule keeps its index")
    s.eqi(b.add_contact_rule(ContactRule(RULE_CONVEYOR, floor.index(), Vec3(-1, 0, 0, 0), 0)), r_belt, "a new rule takes the freed index")

    b.set_contact_rule(r_belt, ContactRule(RULE_CONVEYOR, floor.index(), Vec3(1, 0, 0, 0), 0))
    for _ in range(120):
        b.step_soft(DT, G)
    s.check(abs(b.bset.bodies[crate.index()].linear_velocity()[0] - 1) < 0.1, "set_contact_rule turns the belt around")
    b.remove_contact_rule(r_belt)
    s.check(b.rules[r_ice].body == ice.index(), "removing the belt's rule leaves the other one where it is")
    var gone = 0
    for what in range(3):
        try:
            if what == 0:
                b.remove_contact_rule(r_belt)
            elif what == 1:
                b.set_contact_rule(r_belt, ContactRule(RULE_FRICTION, 0, O, 1))
            else:
                b.remove_contact_rule(2)
        except:
            gone += 1
    s.eqi(gone, 3, "a removed rule and an index past the end are refused")

    # ---- tiers -------------------------------------------------------------------
    var t = ContactScene6[QuatBody6]()
    var held = _box(t, Vec3(0, 5, 0, 0), Vec3(0.5, 0.5, 0.5, 0), False)
    var iters: List[Int] = [4, 4]
    var periods: List[Int] = [1, 0]
    t.set_tier_table(iters, iters, periods)
    var plan: List[Int] = [1]
    t.set_body_tiers(plan)
    t.remove_body(held)
    var next = _box(t, Vec3(0, 5, 0, 0), Vec3(0.5, 0.5, 0.5, 0), False)
    for _ in range(30):
        t.step_soft(DT, G)
    s.check(t.bset.bodies[next.index()].position()[1] < 4.5, "a body in the slot of one that was held still falls")

    # ---- free slots --------------------------------------------------------------
    var used = ContactScene6[QuatBody6]()
    var plain = ContactScene6[QuatBody6]()
    for k in range(2):
        ref sc = used if k == 0 else plain
        _ = _box(sc, O, Vec3(9, 0.5, 9, 0), True)
        sc.set_damping(sc.bset.id_of(0), 0.1, 0.1)  # one body keeps the property columns in the save
        var big = List[Real]()
        for i in range(300):
            big.append(Real(i % 7))
        var idx = List[Int]()
        for i in range(98):
            idx.extend([i, i + 1, i + 2])
        var mesh = sc.add_trimesh(QuatBody6.at_rest(O, Inertia3.box(1, 1, 1, 1)), big, idx)
        var hull = sc.add_hull(QuatBody6.at_rest(O, Inertia3.box(1, 1, 1, 1)), [1, 1, 1, -1, -1, 1, -1, 1, -1, 1, -1, -1], False)
        if k == 0:
            sc.set_kinematic(mesh)
            sc.teleport(hull, Pose6(Vec3(1, 2, 3, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), 1)))
            sc.set_velocity(hull, Vec3(1, 0, 0, 0), Vec3(0, 1, 0, 0))
            sc.set_mass(hull, 7)
            sc.set_damping(hull, 0.5, 0.5)
            sc.set_filter(hull.index(), 4, 4)
            sc.set_sensor(hull.index(), True)
            sc.set_friction(hull.index(), 0.9)
        sc.remove_body(mesh)
        sc.remove_body(hull)
    s.check(scene_to_bytes(used) == scene_to_bytes(plain), "the save is the same whatever the removed bodies were like")
    s.check(len(scene_to_bytes(plain)) < 1200, "and without the vertices of a removed mesh")

    # ---- extremes ----------------------------------------------------------------
    var refused = False
    b.remove_body(floor)
    try:
        _ = b.add_contact_rule(ContactRule(RULE_FRICTION, floor.index(), O, 1))
    except:
        refused = True
    s.check(refused, "a rule on a removed body is refused")
    for k in range(200):
        var m = _tri(b, Vec3(0, -0.5, 0, 0), 1 + Real(k) * 0.01)
        b.set_kinematic(m)
        _ = b.add_contact_rule(ContactRule(RULE_FRICTION, m.index(), O, 0.5))
        _ = b.add_contact_rule(ContactRule(RULE_CONVEYOR, m.index(), Vec3(1, 0, 0, 0), 0))
        if k % 50 == 0:
            b.step_soft(DT, G)
        b.remove_body(m)
    s.eqi(len(b.kin_mesh), 0, "200 cycles leave no kinematic mesh")
    s.check(len(b.rules) <= 3, "and no more rule slots than were ever in use at once")
    b.step_soft(DT, G)
    s.finish()
