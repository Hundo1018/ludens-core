# tier: component
"""`procedural.spring` (ROADMAP 17.108, issue #171): exact damped springs, inertial blends with velocity, `Tween.retarget`.

Ordinary: a critical spring matches `camera_math.spring_damp` with the same half-life; two `step(dt)` equal one
`step(2 dt)` for every damping regime; an undamped spring follows cos(omega t); an underdamped step response peaks at
the textbook overshoot exp(-pi zeta / sqrt(1 - zeta^2)); `retarget` keeps x and v. Boundary: zeta 1 +- 1e-6 and
+- 1e-3 against zeta 1; one lane of a 2- or 4-wide spring equals the scalar spring. Extreme: dt 1e6 and 1e-9,
freq 1e4 Hz with dt 1/60, zeta 1e3, zero and negative dt, invalid arguments. `InertialBlend`: value and velocity
continuous at the switch, exactly 0 from `duration` on, v0 = 0 is `Inertializer`'s quintic, overshoot bounded.
`Tween.retarget` keeps the shown value; with a blend the velocity too."""

from std.math import exp, sqrt, isfinite
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3
from geometry.trig import cos
from procedural.spring import Spring, SpringStep, InertialBlend, TWO_PI
from procedural.camera_math import spring_damp
from procedural.tween import Tween, LerpVec3, EASE_CUBIC_OUT


def rel(a: Real, b: Real) -> Real:
    return abs(a - b) / max(Real(1), max(abs(a), abs(b)))


def spring_vs_spring_damp(mut s: Suite) raises:
    var worst: Real = 0
    for hl_i in range(4):
        var hl = Real(0.05) * Real(1 + 3 * hl_i)
        for dt_i in range(4):
            var dt = Real(1.0 / 240.0) * Real(1 << (2 * dt_i))
            var sp = Spring[4].from_half_life(hl, Vec3(1, -2, 0.5, 0), Vec3(3, 0, -1, 0))
            sp.retarget(Vec3(-1, 4, 2, 0))
            var x = Vec3(1, -2, 0.5, 0)
            var v = Vec3(3, 0, -1, 0)
            for _ in range(120):  # each step from the same state: the per-step difference, not drift
                sp.x = x
                sp.v = v
                sp.step(dt)
                var r = spring_damp(x, v, Vec3(-1, 4, 2, 0), hl, dt)
                x = r[0]
                v = r[1]
                for k in range(3):
                    worst = max(worst, rel(sp.x[k], x[k]))
                    worst = max(worst, rel(sp.v[k] * dt, v[k] * dt))
    s.check(worst <= 1e-6, "zeta 1 from_half_life equals spring_damp, 1920 steps from the same state (worst " + String(worst) + ")")


def split_steps(mut s: Suite) raises:
    var zetas = [Real(0), Real(0.05), Real(0.3), Real(0.999), Real(1), Real(1.001), Real(2), Real(50)]
    var worst: Real = 0
    for zi in range(len(zetas)):
        for dt_i in range(3):
            var dt = Real(0.004) * Real(1 + 5 * dt_i)
            var a = Spring[1](3, zetas[zi], 1, -4)
            var b = Spring[1](3, zetas[zi], 1, -4)
            a.retarget(0.25)
            b.retarget(0.25)
            for _ in range(30):
                a.step(dt)
                a.step(dt)
                b.step(2 * dt)
            worst = max(worst, rel(a.x[0], b.x[0]))
            worst = max(worst, rel(a.v[0], b.v[0]) / 20)
    s.check(worst <= 2e-5, "two step(dt) equal one step(2 dt) for 8 damping ratios (worst " + String(worst) + ")")


def analytic(mut s: Suite) raises:
    # undamped: x = cos(omega t) from x 1, v 0, target 0
    var u = Spring[1](2, 0, 1, 0)
    u.retarget(0)
    var worst: Real = 0
    for i in range(1, 200):
        u.step(Real(0.01))
        worst = max(worst, abs(u.x[0] - cos(Real(TWO_PI * 2) * Real(0.01) * Real(i))))
    s.check(worst <= 2e-4, "zeta 0 follows cos(omega t) for 2 s (worst " + String(worst) + ")")
    # underdamped step response from rest: peak overshoot exp(-pi zeta / sqrt(1 - zeta^2))
    var zeta = Real(0.2)
    var p = Spring[1](1, zeta)
    p.retarget(1)
    var peak: Real = 0
    for _ in range(4000):
        p.step(Real(0.0005))
        peak = max(peak, p.x[0])
    var want = 1 + exp(-Real(3.14159265) * zeta / sqrt(1 - zeta * zeta))
    s.check(abs(peak - want) <= 1e-4, "zeta 0.2 peak " + String(peak) + " against the textbook " + String(want))
    # overdamped and critical never cross the target from rest
    var crossed = False
    for zi in range(2):
        var o = Spring[1](1, Real(1 + zi))
        o.retarget(1)
        for _ in range(2000):
            o.step(Real(0.005))
            if o.x[0] > 1:
                crossed = True
    s.check(not crossed, "zeta 1 and 2 from rest stay below the target")
    # retarget keeps x and v
    var r = Spring[4](4, 0.4, Vec3(0, 1, 0, 0), Vec3(2, 0, 0, 0))
    r.retarget(Vec3(5, 0, 0, 0))
    r.step(Real(0.1))
    var x = r.x
    var v = r.v
    r.retarget(Vec3(-3, 2, 1, 0))
    s.check(r.x == x and r.v == v, "retarget leaves x and v as they were")


def boundaries(mut s: Suite) raises:
    var base = Spring[1](2, 1, 1, 3)
    base.retarget(0)
    for _ in range(50):
        base.step(Real(1.0 / 60.0))
    var ds = [Real(1e-6), Real(-1e-6), Real(1e-3), Real(-1e-3)]
    var limits = [Real(1e-5), Real(1e-5), Real(2e-3), Real(2e-3)]
    for i in range(4):
        var n = Spring[1](2, 1 + ds[i], 1, 3)
        n.retarget(0)
        for _ in range(50):
            n.step(Real(1.0 / 60.0))
        var d = max(abs(n.x[0] - base.x[0]), abs(n.v[0] - base.v[0]) / 10)
        s.check(d <= limits[i], "zeta 1 + " + String(ds[i]) + " is within " + String(limits[i]) + " of zeta 1 (" + String(d) + ")")
    # one program for every width: lane k of a wider spring equals the scalar spring
    var w2 = Spring[2](5, 0.3, Vec2(1, -2), Vec2(0, 4))
    var w4 = Spring[4](5, 0.3, Vec3(1, -2, 0, 0), Vec3(0, 4, 0, 0))
    var a = Spring[1](5, 0.3, 1, 0)
    var b = Spring[1](5, 0.3, -2, 4)
    w2.retarget(Vec2(3, 3))
    w4.retarget(Vec3(3, 3, 0, 0))
    a.retarget(3)
    b.retarget(3)
    for _ in range(90):
        w2.step(Real(1.0 / 60.0))
        w4.step(Real(1.0 / 60.0))
        a.step(Real(1.0 / 60.0))
        b.step(Real(1.0 / 60.0))
    var same = w2.x[0] == a.x[0] and w2.x[1] == b.x[0] and w4.x[0] == a.x[0] and w4.x[1] == b.x[0] and w4.x[3] == 0
    s.check(same, "lanes of Spring[2] and Spring[4] equal Spring[1] bit for bit, the padding lane stays 0")


def extremes(mut s: Suite) raises:
    var big = Spring[1](1, 0.5, 7, -3)
    big.retarget(2)
    big.step(Real(1e6))
    s.check(big.x[0] == 2 and big.v[0] == 0, "dt 1e6 lands on the target with v 0")
    var tiny = Spring[1](1, 0.5, 7, -3)
    tiny.retarget(2)
    tiny.step(Real(1e-9))
    s.check(abs(tiny.x[0] - 7) <= 1e-6 and abs(tiny.v[0] + 3) <= 1e-4, "dt 1e-9 barely moves")
    var stiff = Spring[1](1e4, 0.1, 1, 0)
    stiff.retarget(0)
    var finite = True
    for _ in range(600):
        stiff.step(Real(1.0 / 60.0))
        finite = finite and isfinite(stiff.x[0]) and isfinite(stiff.v[0])
    s.check(finite and abs(stiff.x[0]) <= 1, "freq 1e4 Hz at dt 1/60 stays finite and bounded")
    var over = Spring[1](1, 1e3, 1, 0)
    over.retarget(0)
    for _ in range(600):
        over.step(Real(1.0 / 60.0))
    s.check(isfinite(over.x[0]) and over.x[0] > 0 and over.x[0] < 1, "zeta 1e3 creeps toward the target, finite")
    var z = Spring[1](1, 0.5, 4, 1)
    z.step(0)
    z.step(-1)
    s.check(z.x[0] == 4 and z.v[0] == 1, "dt 0 and negative dt do nothing")
    var raised = 0
    try:
        _ = Spring[1](0, 1)
    except:
        raised += 1
    try:
        _ = Spring[1](1, -0.1)
    except:
        raised += 1
    try:
        _ = Spring[1](Real(0) / Real(0), 1)
    except:
        raised += 1
    s.eqi(raised, 3, "freq 0, negative zeta and NaN freq raise")


def blends(mut s: Suite) raises:
    var b = InertialBlend[4]()
    s.check(b.offset() == Vec3(0, 0, 0, 0) and not b.active(), "an unstarted blend adds 0")
    b.start(Vec3(1, 2, 3, 0), Vec3(4, -1, 0, 0), Vec3(0, 0, 0, 0), Vec3(1, 1, 1, 0), 0.5)
    s.check(b.offset() == Vec3(1, 2, 3, 0), "at the switch the offset is shown - new exactly")
    var ov = b.offset_velocity()
    s.check(ov == Vec3(3, -2, -1, 0), "at the switch the velocity offset is shown_v - new_v exactly")
    for _ in range(30):
        b.advance(Real(1.0 / 60.0))
    s.check(b.offset() == Vec3(0, 0, 0, 0) and not b.active(), "from duration on the offset is exactly 0")
    # v0 = 0 is the quintic Inertializer decays with
    var q = InertialBlend[1]()
    q.start(2, 0, 0, 0, 1)
    var worst: Real = 0
    for i in range(1, 20):
        q.advance(Real(0.05))
        var u = Real(i) * Real(0.05)
        var want = 2 * (1 - u * u * u * (10 - 15 * u + 6 * u * u))
        worst = max(worst, abs(q.offset()[0] - want))
    s.check(worst <= 1e-5, "v0 0 follows 1 - 10u^3 + 15u^4 - 6u^5 (worst " + String(worst) + ")")
    # velocity toward the new value: overshoot happens and is bounded (|offset| <= |x0| + |v0| duration)
    var o = InertialBlend[1]()
    o.start(1, -20, 0, 0, 0.5)
    var lo: Real = 0
    for _ in range(60):
        o.advance(Real(0.5 / 60.0))
        lo = min(lo, o.offset()[0])
    s.check(lo < 0 and lo > -(1 + 20 * Real(0.5)), "x0 1, v0 -20 over 0.5 s overshoots to " + String(lo) + ", bounded")


def tween_retarget(mut s: Suite) raises:
    var t = Tween[LerpVec3, EASE_CUBIC_OUT](Vec3(0, 0, 0, 0), Vec3(10, 0, 0, 0), 1.0, LerpVec3())
    var dt = Real(1.0 / 60.0)
    for _ in range(20):
        _ = t.advance(dt)
    var shown = t.value()
    var before = t.value()
    _ = t.advance(dt)
    var shown_v = (t.value() - before) / dt
    shown = t.value()
    t.retarget(Vec3(10, 6, 0, 0))
    s.check(t.value() == shown, "Tween.retarget keeps the shown value")
    # the eased restart has another velocity; a blend carries the old one
    var nb = t.value()
    _ = t.advance(dt)
    var new_v = (t.value() - nb) / dt
    t.elapsed = 0
    var bl = InertialBlend[4]()
    bl.start(shown, shown_v, t.value(), new_v, 0.3)
    var p0 = bl.value(t.value())
    _ = t.advance(dt)
    bl.advance(dt)
    var v_after = (bl.value(t.value()) - p0) / dt
    var jump_raw = sqrt(((new_v - shown_v) * (new_v - shown_v)).reduce_add())
    var jump = sqrt(((v_after - shown_v) * (v_after - shown_v)).reduce_add())
    s.check(jump < jump_raw / 10, "with a blend the velocity changes " + String(jump) + " m/s at the switch, without " + String(jump_raw))


def main() raises:
    var s = Suite("spring")
    spring_vs_spring_damp(s)
    split_steps(s)
    analytic(s)
    boundaries(s)
    extremes(s)
    blends(s)
    tween_retarget(s)
    s.finish()
