# tier: integration
"""ROADMAP 17.46: free rigid bodies spinning fast stay bounded.

The bodies' ω update used the explicit gyroscopic step
`w + h I^-1(-w x Iw)`, which gains energy every step: a fracture fragment
spun at 134 rad/s (h = 1/240, |w| h = 0.56) went NaN within 3 s and took the
fragments around it along. The update is now `rigid6.lgvci_rate` (the
Moser-Veselov step of `LgvciSpin`), which carries the body momentum by an
exact rotation.

  1. Twelve Voronoi fragments of a 0.4 m cube, each alone in a scene, spun
     at (0, 60, 120) rad/s for 4 s of `step_soft`: energy within 1 %, |L|
     within 1e-3, nothing quarantined.
  2. Both bodies (`QuatBody6`, `ScrewBody6`) with unequal moments at
     |w| h = 0.05, 0.5, 2 and 8 for 2000 steps: finite, |L| within 1e-3,
     energy at most |L|^2 / (2 I_min) (the largest the momentum allows).
  3. The explicit step, run on the same sliver as a control, does blow up
     (so 1 and 2 can fail).
  4. A torque still acts: a constant torque about a principal axis from rest
     gives w = tau t / I (1e-4).
  5. `lgvci_rate` alone for 10 s, a capsule 3 m long, a board and a block at
     2 to 150 rad/s: energy within 1 %, |L| within 0.1 % (#466: five passes did
     not converge, the energy went up 250 times).
  6. The differentiable solver's step (`DiffBody.gyrate`) gives the same rate.
"""

from std.math import sqrt
from harness.runner import Suite
from geometry.vec import Real, Vec3, length, dot, cross
from geometry.quat import Quat
from geometry.polytope import Polytope
from geometry.fracture_cut import FragmentSet, scatter_seeds, voronoi_fracture
from physics.rigid6 import QuatBody6, ScrewBody6, Inertia3, lgvci_rate
from physics.diffsolver import DiffWorld
from geometry.field import RealF
from geometry.field3 import V3
from physics.solver6 import ContactScene6
from physics.fracture import FractureSet
from diag.counters import NAN_QUARANTINED

comptime ZERO = Vec3(0, 0, 0, 0)


def _rot_energy(b: QuatBody6) -> Real:
    return dot(b.omega_world(), b.angular_momentum()) * 0.5


def _rot_energy_s(b: ScrewBody6) -> Real:
    return dot(b.omega_world(), b.angular_momentum()) * 0.5


def _fragments() raises -> FragmentSet:
    var cube = Polytope.box(0, 0, 0, 0.2, 0.2, 0.2)
    var seeds = scatter_seeds(cube.bounds(), 12, 7, 0.0, 0.0, 0.0, 0.0)
    var fs = FragmentSet(List[Polytope](), List[Int](), List[Int]())
    voronoi_fracture(cube, seeds, 0, 1e-6, fs)
    return fs^


def _bounded(var b: QuatBody6, w: Vec3, h: Real, steps: Int) -> Tuple[Bool, Real, Real]:
    """(finite, worst |L/L0 - 1|, worst E / (|L|^2 / 2 I_min))."""
    b.set_velocity(ZERO, w)
    var l0 = length(b.angular_momentum())
    var imin = min(b.inertia.ix, min(b.inertia.iy, b.inertia.iz))
    var dl = Real(0)
    var er = Real(0)
    for _ in range(steps):
        b.step(h, ZERO, ZERO)
        var l = length(b.angular_momentum())
        if not (l == l):
            return (False, dl, er)
        dl = max(dl, abs(l / l0 - 1))
        er = max(er, _rot_energy(b) / (l0 * l0 / (2 * imin)))
    return (True, dl, er)


def _bounded_s(var b: ScrewBody6, w: Vec3, h: Real, steps: Int) -> Tuple[Bool, Real, Real]:
    """(finite, worst |L/L0 - 1|, worst E / (|L|^2 / 2 I_min))."""
    b.set_velocity(ZERO, w)
    var l0 = length(b.angular_momentum())
    var imin = min(b.inertia.ix, min(b.inertia.iy, b.inertia.iz))
    var dl = Real(0)
    var er = Real(0)
    for _ in range(steps):
        b.step(h, ZERO, ZERO)
        var l = length(b.angular_momentum())
        if not (l == l):
            return (False, dl, er)
        dl = max(dl, abs(l / l0 - 1))
        er = max(er, _rot_energy_s(b) / (l0 * l0 / (2 * imin)))
    return (True, dl, er)


def _gyrated(wb: Vec3, i: Vec3, h: Real) -> Real:
    """How far `DiffBody.gyrate` is from `lgvci_rate`, over the rate."""
    var world = DiffWorld[RealF]()
    var none = V3[RealF].zero()
    var k = world.add_box(none, none, V3[RealF].const(Vec3(0.1, 0.2, 0.3, 0)), RealF.const(1))
    var b = world.bodies[k].copy()
    b.omega = V3[RealF].const(wb)
    b.gyrate(V3[RealF].const(i), V3[RealF].const(Vec3(1 / i[0], 1 / i[1], 1 / i[2], 0)), RealF.const(h))
    var want = lgvci_rate(wb, Inertia3(1, i[0], i[1], i[2]), h)[1]
    return length(b.omega.lane(0) - want) / length(want)


def main() raises:
    var s = Suite("spin_stability")

    # 1. fragments alone, 4 s
    var fs = _fragments()
    s.check(fs.count() >= 8, "the cube broke into fragments (" + String(fs.count()) + ")")
    var worst_e = Real(0)
    var worst_l = Real(0)
    var quarantined = 0
    for k in range(fs.count()):
        var one = FragmentSet(List[Polytope](), List[Int](), List[Int]())
        one.cells.append(fs.cells[k].copy())
        one.seed.append(0)
        one.part.append(0)
        var sc = ContactScene6[QuatBody6]()
        var set = FractureSet(2000, 0)
        _ = set.spawn(sc, one, ZERO, Quat.identity(), ZERO, Vec3(0, 60, 120, 0))
        var e0 = _rot_energy(sc.bset.bodies[0])
        var l0 = length(sc.bset.bodies[0].angular_momentum())
        for _ in range(240):
            sc.step_soft(1.0 / 60.0, ZERO)
            worst_e = max(worst_e, abs(_rot_energy(sc.bset.bodies[0]) / e0 - 1))
            worst_l = max(worst_l, abs(length(sc.bset.bodies[0].angular_momentum()) / l0 - 1))
        quarantined += Int(sc.counters.get(NAN_QUARANTINED))
    s.check(worst_e < 0.01, "12 spinning fragments, 4 s: energy within 1 %")
    s.check(worst_l < 1e-3, "12 spinning fragments, 4 s: |L| within 1e-3")
    s.eqi(quarantined, 0, "12 spinning fragments, 4 s: none quarantined")

    # 2. both bodies, |w| h from 0.05 to 8
    var sliver = Inertia3(1, 0.004, 0.02, 0.021)
    var dir = Vec3(0.3, 0.6, 1.15, 0) / length(Vec3(0.3, 0.6, 1.15, 0))
    var h = Real(1.0 / 240.0)
    for wh in [Real(0.05), Real(0.5), Real(2), Real(8)]:
        var w = dir * (wh / h)
        var q = _bounded(QuatBody6.at_rest(ZERO, sliver), w, h, 2000)
        var g = _bounded_s(ScrewBody6.at_rest(ZERO, sliver), w, h, 2000)
        var tag = " at |w| h = " + String(wh)
        s.check(q[0] and q[1] < 1e-3 and q[2] <= 1 + 1e-3, "QuatBody6 bounded" + tag)
        s.check(g[0] and g[1] < 1e-3 and g[2] <= 1 + 1e-3, "ScrewBody6 bounded" + tag)

    # 3. control: the explicit step on the same sliver
    var wc = dir * (0.5 / h)
    var iw = Vec3(sliver.ix * wc[0], sliver.iy * wc[1], sliver.iz * wc[2], 0)
    var e0 = dot(wc, iw) * 0.5
    var grew = False
    for _ in range(2000):
        iw = Vec3(sliver.ix * wc[0], sliver.iy * wc[1], sliver.iz * wc[2], 0)
        wc = wc + sliver.apply_inv(-cross(wc, iw)) * h
        var e = dot(wc, Vec3(sliver.ix * wc[0], sliver.iy * wc[1], sliver.iz * wc[2], 0)) * 0.5
        if not (e == e) or e > 2 * e0:
            grew = True
            break
    s.check(grew, "control: the explicit gyroscopic step doubles the energy or goes NaN")

    # 4. torque from rest
    var tb = QuatBody6.at_rest(ZERO, Inertia3(1, 0.5, 2, 3))
    for _ in range(100):
        tb.step(0.01, ZERO, Vec3(0, 4, 0, 0))
    s.almost(Float64(tb.omega_world()[1]), 2.0, "torque about y from rest: w = tau t / I", tol=1e-4)

    # 5. the rate alone
    var shapes: List[Vec3] = [Vec3(0.75, 0.00125, 0.75, 0), Vec3(0.0842, 0.4167, 0.3342, 0), Vec3(0.0433, 0.0967, 0.1133, 0)]
    var ways: List[Vec3] = [Vec3(0.02, 1, 0.02, 0), Vec3(1, 1, 0.02, 0), Vec3(0.3, 1, 0.3, 0)]
    var off_e = Real(0)
    var off_l = Real(0)
    var apart = Real(0)
    for i in shapes:
        for way in ways:
            for speed in [Real(2), Real(10), Real(20), Real(60), Real(150)]:
                for hz in [60, 240]:
                    var body = Inertia3(1, i[0], i[1], i[2])
                    var step = Real(1) / Real(hz)
                    var wb = way * (speed / length(way))
                    var energy = dot(wb, i * wb)
                    var momentum = length(i * wb)
                    for k in range(10 * hz):
                        if k < 3:
                            apart = max(apart, _gyrated(wb, i, step))
                        wb = lgvci_rate(wb, body, step)[1]
                        off_e = max(off_e, abs(dot(wb, i * wb) / energy - 1))
                        off_l = max(off_l, abs(length(i * wb) / momentum - 1))
    s.check(off_e < 0.01, "a capsule, a board and a block at 2 to 150 rad/s for 10 s: energy within 1 %")
    s.check(off_l < 1e-3, "a capsule, a board and a block at 2 to 150 rad/s for 10 s: |L| within 0.1 %")

    # 6. the differentiable solver
    s.check(apart < 1e-3, "the differentiable solver turns them the same way, within 0.1 % of the rate")

    s.finish()
