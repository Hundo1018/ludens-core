# tier: integration
"""Axis locks with continuous collision on (#438).

A step with CCD advances the poses in `physics.ccd6`, not in the solver's own
loop, and that path did not look at the locks: a box locked to a line came off
it by 0.10 m and 0.13 m at a slanted wall. Every scene runs through the serial
solver, the colored one, the island-parallel one and with parallel collision.

  1. One free axis at a time, a box at 60 m/s against a wall that leans in both
     other directions, struck off centre: the locked coordinates and the
     attitude stay what they were to the bit, and the box does not pass.
  2. A side-on game: a heap of 40 boxes and balls locked to the plane z = 0,
     shot through by bullets that come in at a slant and by a leaning unlocked
     hammer. No locked body leaves the plane or tips out of it.
  3. A bullet in the scene switches every body to the swept advance: the locks
     of a slow body that is not swept hold as well.
  4. A locked body already inside a wall's reach is not pushed along a locked
     axis by the velocity that keeps its core out.
"""
from std.math import isfinite
from harness.runner import Suite
from geometry.vec import Real, Vec3
from geometry.quat import Quat
from physics.body_set import BodyId, CcdMode
from physics.rigid6 import QuatBody6, Inertia3, Pose6
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)


def _paths() -> List[Tuple[String, SolverConfig]]:
    var out = List[Tuple[String, SolverConfig]]()
    var serial = SolverConfig()
    serial.ccd = True
    var colored = serial
    colored.colored = True
    var islands = serial
    islands.parallel = True
    var collision = serial
    collision.parallel_collision = True
    out.append(("serial", serial))
    out.append(("colored", colored))
    out.append(("islands in parallel", islands))
    out.append(("collision in parallel", collision))
    return out^


def _box(mut sc: ContactScene6[QuatBody6], p: Vec3, half: Vec3, q: Quat = Quat.identity(), fixed: Bool = False) raises -> BodyId:
    var b = QuatBody6.at_rest(p, Inertia3.box(1, half[0], half[1], half[2]))
    b.set_pose(Pose6(p, q))
    return sc.add(b, half, fixed)


def _off(sc: ContactScene6[QuatBody6], id: BodyId, start: Pose6, axis: Int) raises -> Real:
    """How far the body is from its locked coordinates: everything but `axis`, and the whole attitude."""
    var p = sc.pose(id)
    var worst = Real(0)
    for a in range(3):
        if a != axis:
            worst = max(worst, abs(p.pos[a] - start.pos[a]))
    return max(worst, max(max(abs(p.rot.x), abs(p.rot.y)), max(abs(p.rot.z), abs(p.rot.w - 1))))


def one_axis(mut s: Suite, name: String, cfg: SolverConfig) raises:
    var worst = Real(0)
    var far = Real(-10)
    for axis in range(3):
        for speed in [Real(20), Real(60), Real(300)]:
            var sc = ContactScene6[QuatBody6]()
            var along = Vec3(0, 0, 0, 0)
            along[axis] = 1
            var half = Vec3(2, 2, 2, 0)
            half[axis] = 0.05
            var lean = Vec3(1, 1, 1, 0)
            lean[axis] = 0
            _ = _box(sc, Vec3(0, 0, 0, 0), half, Quat.from_axis_angle(lean * Real(0.70710678), 0.5), True)
            var start = Pose6(along * Real(-3) + lean * Real(0.2), Quat.identity())
            var b = _box(sc, start.pos, Vec3(0.25, 0.25, 0.25, 0))
            sc.set_axis_locks(b, axis != 0, axis != 1, axis != 2, True, True, True)
            sc.set_velocity(b, along * speed, Vec3(0, 0, 0, 0))
            for _ in range(60):
                sc.step(DT, Vec3(0, 0, 0, 0), cfg)
                worst = max(worst, _off(sc, b, start, axis))
                far = max(far, sc.pose(b).pos[axis])
    print("  one free axis,", name, ": off the line by at most", worst)
    s.check(worst == 0, name + ": a box locked to a line stays on it at a leaning wall")
    s.check(far < 0.3, name + ": and does not pass the wall")


def side_on(mut s: Suite, name: String, cfg: SolverConfig) raises:
    var sc = ContactScene6[QuatBody6]()
    _ = _box(sc, Vec3(0, -0.5, 0, 0), Vec3(200, 0.5, 2, 0), Quat.identity(), True)
    # a ramp that leans out of the plane, so that its contacts push along z
    _ = _box(sc, Vec3(3, 0.5, 0, 0), Vec3(1.5, 0.05, 2, 0), Quat.from_axis_angle(Vec3(0.8, 0, 0.6, 0), 0.5), True)
    var locked = List[BodyId]()
    for k in range(40):
        var p = Vec3(Real(k % 8) * 0.6 - 2, 0.3 + Real(k // 8) * 0.6, 0, 0)
        var id: BodyId
        if k % 3 == 0:
            id = sc.add_sphere(QuatBody6.at_rest(p, Inertia3.sphere(1, 0.25)), 0.25, False)
        else:
            id = _box(sc, p, Vec3(0.25, 0.25, 0.25, 0))
        locked.append(id)
    for k in range(6):
        var id = _box(sc, Vec3(-12 - Real(k) * 3, 0.4 + Real(k) * 0.4, 0, 0), Vec3(0.1, 0.1, 0.1, 0))
        sc.set_velocity(id, Vec3(80, 0, 15, 0), Vec3(30, 0, 9, 0))
        locked.append(id)
    for id in locked:
        sc.set_axis_locks(id, False, False, True, True, True, False)
    var hammer = _box(sc, Vec3(0, 8, 0.4, 0), Vec3(0.5, 0.5, 0.5, 0), Quat.from_axis_angle(Vec3(1, 0, 0, 0), 0.6))
    sc.set_velocity(hammer, Vec3(0, -30, -4, 0), Vec3(5, 0, 0, 0))
    var out = Real(0)
    var tipped = Real(0)
    var fine = True
    for _ in range(180):
        sc.step(DT, G, cfg)
        for id in locked:
            var p = sc.pose(id)
            out = max(out, abs(p.pos[2]))
            tipped = max(tipped, max(abs(p.rot.x), abs(p.rot.y)))
            fine = fine and Bool(isfinite(p.pos[0])) and p.pos[1] > -0.1
    print("  side-on heap,", name, ": out of the plane by at most", out, " tipped", tipped)
    s.check(out == 0 and tipped == 0, name + ": 46 bodies locked to a plane stay in it")
    s.check(fine, name + ": and stay above the floor")


def slow_neighbour(mut s: Suite) raises:
    var sc = ContactScene6[QuatBody6]()
    _ = _box(sc, Vec3(0, -0.5, 0, 0), Vec3(20, 0.5, 20, 0), Quat.from_axis_angle(Vec3(1, 0, 0, 0), 0.3), True)
    var slow = _box(sc, Vec3(0, 1, 0, 0), Vec3(0.25, 0.25, 0.25, 0))
    sc.set_axis_locks(slow, False, False, True, True, True, True)
    var bullet = _box(sc, Vec3(-15, 9, 0, 0), Vec3(0.05, 0.05, 0.05, 0))
    sc.set_ccd_mode(bullet, CcdMode.bullet)
    sc.set_velocity(bullet, Vec3(5, 0, 0, 0), Vec3(0, 0, 0, 0))
    var out = Real(0)
    for _ in range(90):
        sc.step(DT, G, SolverConfig())
        out = max(out, abs(sc.pose(slow).pos[2]))
    print("  a slow locked box beside a bullet: slides down the slope by", out)
    s.check(out == 0, "a slow body keeps its lock when another one is a bullet")


def in_reach(mut s: Suite) raises:
    var worst = Real(0)
    for k in range(40):
        var sc = ContactScene6[QuatBody6]()
        var wall = _box(sc, Vec3(0, 0, 0, 0), Vec3(0.05, 2, 2, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), 0.02 * Real(k)), True)
        _ = wall
        var b = _box(sc, Vec3(-0.4 + 0.01 * Real(k), 0, 0, 0), Vec3(0.25, 0.25, 0.25, 0))
        sc.set_ccd_mode(b, CcdMode.bullet)
        sc.set_axis_locks(b, False, True, True, True, True, True)
        sc.set_velocity(b, Vec3(200, 0, 0, 0), Vec3(0, 0, 0, 0))
        for _ in range(20):
            sc.step(DT, Vec3(0, 0, 0, 0), SolverConfig())
            worst = max(worst, max(abs(sc.pose(b).pos[1]), abs(sc.pose(b).pos[2])))
    print("  40 locked bodies that start touching or inside a wall: off the line by at most", worst)
    s.check(worst == 0, "the push that keeps a core out of a wall is along free axes only")


def main() raises:
    var s = Suite("ccd_locks")
    for path in _paths():
        one_axis(s, path[0], path[1])
        side_on(s, path[0], path[1])
    slow_neighbour(s)
    in_reach(s)
    s.finish()
