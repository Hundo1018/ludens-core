# tier: integration
"""A box that hits a wall flat, with no restitution, stops there (issue #358).

The points of one contact solved one after the other share the blow unevenly:
the cube turned at 1 rad/s and came back at up to 2 % of its speed. Cubes of
0.2 m fly at walls that are a box, a mesh or a hull, from 40 distances each
(a step takes them a fortieth further), half of them with CCD.

  1. what comes back: less than 0.1 % of the speed on average, and no spin;
  2. a heavy and a light body, two moving bodies, a wall that is turned;
  3. a turning plank, whose points do not close at one speed, does not get
     deeper into a box than before.
"""

from std.math import abs, isfinite, sqrt
from harness.runner import Suite
from geometry.quat import Quat
from geometry.vec import Real, Vec3, dot, length, normalize
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig

comptime DT: Real = 1.0 / 60
comptime Z = Vec3(0, 0, 0, 0)
comptime SHOTS = 40


def _corners(h: Vec3) -> List[Real]:
    var v = List[Real]()
    for i in range(8):
        v.append(h[0] if i & 1 != 0 else -h[0])
        v.append(h[1] if i & 2 != 0 else -h[1])
        v.append(h[2] if i & 4 != 0 else -h[2])
    return v^


def _wall(mut sc: ContactScene6[QuatBody6], wall: Int, q: Quat) raises:
    """Its surface is the plane x = 0, turned by `q` about the origin."""
    var h = Vec3(1, 2, 2, 0)
    var at = q.rotate(Vec3(1, 0, 0, 0))
    if wall == 1:
        var v = List[Real]()
        for c in [Vec3(0, -2, -2, 0), Vec3(0, 2, -2, 0), Vec3(0, 2, 2, 0), Vec3(0, -2, 2, 0)]:
            var p = q.rotate(c)
            for i in range(3):
                v.append(p[i])
        _ = sc.add_trimesh(QuatBody6.at_rest(Z, Inertia3.box(1, 1, 1, 1)), v, [0, 2, 1, 0, 3, 2])
        return
    var b = QuatBody6.at_rest(at, Inertia3.box(1, 1, 2, 2))
    b.q = q
    if wall == 0:
        _ = sc.add(b^, h, True)
    else:
        _ = sc.add_hull(b^, _corners(h), True)


def _cube(mut sc: ContactScene6[QuatBody6], hull: Bool, pos: Vec3, vel: Vec3, q: Quat, mass: Real) raises:
    var h = Vec3(0.1, 0.1, 0.1, 0)
    var b = QuatBody6.at_rest(pos, Inertia3.box(mass, 0.1, 0.1, 0.1))
    b.q = q
    b.vel = vel
    if hull:
        _ = sc.add_hull(b^, _corners(h), False)
    else:
        _ = sc.add(b^, h, False)


def _hits(hull: Bool, wall: Int, v: Real, q: Quat) raises -> Tuple[Real, Real, Real, Real]:
    """Speed back in % of `v`: mean, largest; largest spin times the half size
    in % of `v`; deepest (m)."""
    var mean = Real(0)
    var most = Real(0)
    var spin = Real(0)
    var deep = Real(0)
    var n = q.rotate(Vec3(1, 0, 0, 0))
    for k in range(SHOTS):
        var gap = 0.3 + v * DT * Real(k) / SHOTS
        var sc = ContactScene6[QuatBody6]()
        _wall(sc, wall, q)
        _cube(sc, hull, q.rotate(Vec3(-0.1 - gap, 0.013, 0.007, 0)), n * v, q, 1)
        var cfg = SolverConfig()
        cfg.ccd = k % 2 == 1
        for _ in range(Int(gap / (v * DT)) + 12):
            sc.step(DT, Z, cfg)
            for c in range(8):
                var h = Vec3(Real(0.1) if c & 1 != 0 else Real(-0.1), Real(0.1) if c & 2 != 0 else Real(-0.1), Real(0.1) if c & 4 != 0 else Real(-0.1), 0)
                ref b = sc.bset.bodies[len(sc.bset.bodies) - 1]
                deep = max(deep, dot(b.position() + b.q.rotate(h), n))
        ref b = sc.bset.bodies[len(sc.bset.bodies) - 1]
        var back = max(-dot(b.linear_velocity(), n), 0) / v * 100
        mean += back / SHOTS
        most = max(most, back)
        spin = max(spin, length(b.omega_world()) * 0.1 / v * 100)
    return (mean, most, spin, deep)


def main() raises:
    var s = Suite("flat_hits")
    var I = Quat.identity()

    # ---- 1. what comes back
    for hull in range(2):
        for wall in range(3):
            for v in [Real(1), 4, 60]:
                var r = _hits(hull == 1, wall, v, I)
                var name = String("hull" if hull == 1 else "box") + " on " + ["box", "mesh", "hull"][wall] + " at " + String(Int(v)) + " m/s"
                # the rest is rounding, another number on another processor
                print("  ", name, ": comes back under 0.001 %:", r[1] < 0.001, "| spin under 0.01 %:", r[2] < 0.01, "| deepest", round(r[3] * 1e5) / 100, "mm")
                s.check(r[0] < 0.1 and r[1] < 0.5, name + ": it stops")
                s.check(r[2] < 0.5, name + ": without turning")
                s.check(r[3] < 0.001, name + ": less than 1 mm deep")

    # ---- 2. other masses and directions
    var turned = _hits(False, 0, 10, Quat.from_axis_angle(normalize(Vec3(0.3, 1, -0.4, 0)), 0.9))
    s.check(turned[0] < 0.1 and turned[2] < 0.5, "a turned wall: comes back at " + String(turned[0]) + " %")
    for ratio in [Real(1), 8, 100]:
        # inelastic: both go on together with the momentum there is
        var worst = Real(0)
        for k in range(SHOTS):
            var sc = ContactScene6[QuatBody6]()
            _cube(sc, False, Vec3(-0.1 - 0.3 - 0.1 * Real(k) / SHOTS, 0, 0, 0), Vec3(6, 0, 0, 0), I, 1)
            _cube(sc, False, Vec3(0.1, 0, 0, 0), Z, I, ratio)
            for _ in range(20):
                sc.step(DT, Z, SolverConfig())
            var want = Real(6) / (1 + ratio)
            for b in range(2):
                worst = max(worst, abs(sc.bset.bodies[b].linear_velocity()[0] - want) / 6 * 100)
        s.check(worst < 0.1, "into a free cube of " + String(ratio) + " times the mass: off the common speed by " + String(worst) + " %")

    # ---- 3. a plank that turns into a box
    var mean = Real(0)
    var shots = 0
    for w in [Real(5), 10, 20, 40]:
        for k in range(200):
            var sc = ContactScene6[QuatBody6]()
            _ = sc.add(QuatBody6.at_rest(Vec3(1.5, 0.6, 0, 0), Inertia3.box(1, 0.5, 0.5, 0.5)), Vec3(0.5, 0.5, 0.5, 0), True)
            var b = QuatBody6.at_rest(Vec3(0, -0.3, 0, 0), Inertia3.box(4, 2, 0.05, 0.2))
            b.q = Quat.from_axis_angle(Vec3(0, 0, 1, 0), -0.3 - w * DT * Real(k) / 200)
            b.omega = Vec3(0, 0, w, 0)
            _ = sc.add(b^, Vec3(2, 0.05, 0.2, 0), False)
            var deep = Real(0)
            for _ in range(20):
                sc.step(DT, Z, SolverConfig())
                ref p = sc.bset.bodies[1]
                # the box's lower edge against the plank's upper face
                for x in [Real(1), 2]:
                    var l = p.q.conjugate().rotate(Vec3(x, 0.1, 0, 0) - p.position())
                    if abs(l[0]) < 2 and l[1] > -0.05:
                        deep = max(deep, 0.05 - l[1])
            mean += deep
            shots += 1
    mean /= Real(shots)
    print("   planks: mean depth", mean * 1000, "mm")
    s.check(mean < 0.0005, "turning planks: no deeper than before")
    s.finish()
