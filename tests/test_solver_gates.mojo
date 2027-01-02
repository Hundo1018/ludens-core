# tier: integration
"""The 2.1 and 2.2 acceptance gates as physical checks (ROADMAP audit
follow-up, 2026-12-14).

2.1: a tower of ten boxes with live rotation stands 1000 steps (eight
starting offsets, the scene is chaotic at the millimetre level), and a long
chain with a heavy end holds together through its swing.
2.2: the two normal modes of a double pendulum swing at their analytic
periods, and warm starting is what lets four iterations hold the tower
(without it the tower falls).

Scenes are built by functions so the same checks can later run on
`World[3]` (17.107). Numbers per scene are in `bench_solver_compare`.
"""

from std.math import sqrt, pi
from geometry.trig import sin, cos
from harness.runner import Suite
from geometry.vec import Real, Vec3
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6, Joint6
from physics.solver_config import SolverConfig

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)


def tower(n: Int, jitter: Real) raises -> ContactScene6[QuatBody6]:
    """`n` 0.5 m boxes of 2 kg stacked on a floor, box i shifted sideways by
    `jitter` times -1, 0 or +1 (a fixed pattern)."""
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 10, 1, 10)), Vec3(10, 1, 10, 0), True)
    var bi = Inertia3.box(2, 0.25, 0.25, 0.25)
    for i in range(n):
        var dx = jitter * Real((i * 7) % 3 - 1)
        _ = sc.add(QuatBody6.at_rest(Vec3(dx, 0.3 + 0.52 * Real(i), 0, 0), bi), Vec3(0.25, 0.25, 0.25, 0), False)
    return sc^


def chain(links: Int) raises -> ContactScene6[QuatBody6]:
    """`links` 1 kg links 0.5 m apart on ball joints, the last one 10 kg,
    hung from a static anchor and released horizontally."""
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, 20, 0, 0), Inertia3.box(1, 0.05, 0.05, 0.05)), Vec3(0.05, 0.05, 0.05, 0), True)
    for i in range(links):
        var m = Real(10) if i == links - 1 else Real(1)
        _ = sc.add(QuatBody6.at_rest(Vec3(0.25 + 0.5 * Real(i), 20, 0, 0), Inertia3.box(m, 0.22, 0.04, 0.04)), Vec3(0.22, 0.04, 0.04, 0), False)
        var la = Vec3(0, 0, 0, 0) if i == 0 else Vec3(0.25, 0, 0, 0)
        _ = sc.add_joint(Joint6.ball(i, i + 1, la, Vec3(-0.25, 0, 0, 0)))
    return sc^


def double_pendulum(mode: Int, amp: Float64) raises -> ContactScene6[QuatBody6]:
    """Two small 1 kg bobs on 1 m distance joints (centre to centre, so each
    bob is a point mass for the swing) started at rest in normal mode
    `mode`: theta2 = +-sqrt(2) theta1."""
    var sc = ContactScene6[QuatBody6]()
    var bi = Inertia3.box(1, 0.05, 0.05, 0.05)
    _ = sc.add(QuatBody6.at_rest(Vec3(0, 3, 0, 0), bi), Vec3(0.05, 0.05, 0.05, 0), True)
    var t1 = amp
    var t2 = sqrt(2.0) * t1 if mode == 1 else -sqrt(2.0) * t1
    var p1 = Vec3(Real(sin(t1)), Real(3 - cos(t1)), 0, 0)
    var p2 = p1 + Vec3(Real(sin(t1 + t2)), Real(-cos(t1 + t2)), 0, 0)
    _ = sc.add(QuatBody6.at_rest(p1, bi), Vec3(0.05, 0.05, 0.05, 0), False)
    _ = sc.add(QuatBody6.at_rest(p2, bi), Vec3(0.05, 0.05, 0.05, 0), False)
    _ = sc.add_joint(Joint6.distance(0, 1, Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0), 1))
    _ = sc.add_joint(Joint6.distance(1, 2, Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0), 1))
    return sc^


def joint_gap(sc: ContactScene6[QuatBody6]) -> Float64:
    var worst = Float64(0)
    for k in range(len(sc.joints)):
        ref j = sc.joints[k]
        var d = sc.bset.bodies[j.a].act(j.la) - sc.bset.bodies[j.b].act(j.lb)
        worst = max(worst, Float64(sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2])))
    return worst


def max_sag(sc: ContactScene6[QuatBody6], n: Int) -> Float64:
    var sag = Float64(0)
    for i in range(n):
        sag = max(sag, (0.25 + 0.5 * Float64(i)) - Float64(sc.bset.bodies[i + 1].position()[1]))
    return sag


def main() raises:
    var s = Suite("solver_gates")
    var cfg = SolverConfig()

    # 2.1: tower of 10, live rotation, 1000 steps, eight offsets. Measured
    # (x86-64 and skylake, 16 runs): height error 0.0289-0.0293 m (the soft
    # contacts' sag, ~3 mm per contact, the same for every solver variant in
    # bench_solver_compare); the top box ends 1.6-26.5 mm off the axis, a
    # different amount for every offset and target (millimetre-level chaos),
    # so the bound is about twice the largest.
    var all_standing = True
    var worst_h = Float64(0)
    var worst_top = Float64(0)
    for j in [Real(0), Real(0.0005), Real(0.001), Real(0.002), Real(0.003), Real(0.005), Real(0.008), Real(0.01)]:
        var tw = tower(10, j)
        for _ in range(1000):
            tw.step(DT, G, cfg)
        for i in range(10):
            var p = tw.bset.bodies[i + 1].position()
            worst_h = max(worst_h, abs(Float64(p[1]) - (0.25 + 0.5 * Float64(i))))
            if i > 0:
                var q = tw.bset.bodies[i].position()
                if abs(Float64(p[0] - q[0])) > 0.05 or abs(Float64(p[2] - q[2])) > 0.05:
                    all_standing = False
        var top = tw.bset.bodies[10].position()
        worst_top = max(worst_top, Float64(sqrt(top[0] * top[0] + top[2] * top[2])))
    s.check(all_standing, "tower of 10, 8 offsets, 1000 steps: every box within 5 cm of the one below")
    s.check(worst_h < 0.04, "tower of 10: height error under 4 cm (soft-contact sag)")
    s.check(worst_top < 0.05, "tower of 10: top box within 5 cm of the axis")

    # 2.1: long chain, 30 links, 10:1 end weight, 600 steps from horizontal.
    # Measured: largest gap 0.098 m in the swing, 0.032 m at the end.
    var ch = chain(30)
    var gap_max = Float64(0)
    for _ in range(600):
        ch.step(DT, G, cfg)
        gap_max = max(gap_max, joint_gap(ch))
    s.check(gap_max < 0.15, "chain of 30 with a 10 kg end: joint gap under 15 cm through the swing")
    s.check(joint_gap(ch) < 0.06, "chain of 30: joint gap under 6 cm after 10 s")

    # 2.2: double pendulum normal modes against omega^2 = (g/l)(2 -+ sqrt 2).
    # Period from interpolated zero crossings of the upper bob's x over
    # 25 s. Measured: +0.23 % and +0.35 %.
    for mode in [1, 2]:
        var dp = double_pendulum(mode, 0.05)
        var prev = Float64(0)
        var cross = List[Float64]()
        for t in range(1500):
            dp.step(DT, G, cfg)
            var x = Float64(dp.bset.bodies[1].position()[0])
            if t > 0 and x * prev < 0:
                cross.append(Float64(t) + prev / (prev - x))
            prev = x
        var period = 2.0 * (cross[len(cross) - 1] - cross[0]) / Float64(len(cross) - 1) * Float64(DT)
        var w2 = 9.8 * ((2.0 - sqrt(2.0)) if mode == 1 else (2.0 + sqrt(2.0)))
        var want = 2.0 * pi / sqrt(w2)
        s.check(len(cross) >= 15 and abs(period / want - 1.0) < 0.01, "double pendulum mode " + String(mode) + ": period within 1 % of analytic")

    # 2.2: warm starting. One substep, four iterations, eight offsets, 1000
    # steps: with the cross-frame impulse cache every tower stands at the
    # converged sag (2.8 cm), with the cache cleared every step every one falls
    # (4.5 m). Until 2026-12-24 this was two iterations, one tower and 300 steps, and
    # it passed by that tower's luck: of 48 offsets 11 to 16 fell within 300
    # steps and 47 or 48 within 600 (x86-64 and skylake, main 065d0b7).
    var c4 = SolverConfig()
    c4.substeps = 1
    c4.iters = 4
    # A cold start closes at g dt, which counts as a blow and would be solved
    # with its points together (#398): off, to compare the cache alone.
    c4.block_hit_speed = 0
    var warm_worst = Float64(0)
    var cold_best = Float64(1e30)
    for k in range(8):
        var warm = tower(10, Real(k) * 0.00125)
        var cold = tower(10, Real(k) * 0.00125)
        for f in range(1000):
            warm.step(DT, G, c4)
            if f < 300:
                cold.cache.clear()
                cold.step(DT, G, c4)
        warm_worst = max(warm_worst, max_sag(warm, 10))
        cold_best = min(cold_best, max_sag(cold, 10))
    s.check(warm_worst < 0.04, "4 iterations, warm start, 8 offsets: every tower stands 1000 steps (sag under 4 cm)")
    s.check(cold_best > 1.0, "4 iterations, cache cleared every step: every tower falls")

    s.finish()
