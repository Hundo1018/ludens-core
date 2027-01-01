# tier: integration
"""Joints do not inject energy (ROADMAP 9.1 / 17.47 acceptance, audit
follow-up 2026-12-14).

Each scene runs with no drive and no damping (or with the drive switched
off) and tracks the mechanical energy of the dynamic bodies,

    E = sum(1/2 m v^2 + 1/2 w.I.w + m g y) (+ 1/2 k x^2 for a spring),

every step. A joint solver that injects energy shows as E climbing above its
starting value; limit stops, a rope going taut and the soft constraints'
positional correction may only take energy out. The check is the largest
rise of E over its start, relative to the scene's energy scale (m g L or the
starting kinetic energy).

Scenes are built by functions so the same checks can run on `World[3]`
(17.107).
"""

from std.math import sqrt, pi, sin, cos
from harness.runner import Suite
from geometry.vec import Real, Vec3
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6
from physics.joints6 import Joint6
from physics.joint_ext import MotorMode

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)
comptime ZERO = Vec3(0, 0, 0, 0)


def energy(sc: ContactScene6[QuatBody6], g: Float64) -> Float64:
    var e = Float64(0)
    for i in range(len(sc.bset.bodies)):
        if not sc.bset.is_dynamic(i):
            continue
        ref b = sc.bset.bodies[i]
        var m = 1.0 / Float64(b.inv_mass())
        e += Float64(b.kinetic_energy()) + m * g * Float64(b.position()[1])
    return e


def _pivot(mut sc: ContactScene6[QuatBody6], p: Vec3) -> Int:
    var id = sc.add(QuatBody6.at_rest(p, Inertia3.box(1, 0.05, 0.05, 0.05)), Vec3(0.05, 0.05, 0.05, 0), True)
    return id.index()


def hinge_limits() raises -> ContactScene6[QuatBody6]:
    """1 m bar on a z hinge, limits +-0.5 rad, swung at 4 rad/s so it
    strikes both stops."""
    var sc = ContactScene6[QuatBody6]()
    var p = _pivot(sc, ZERO)
    var bar = QuatBody6.at_rest(Vec3(0.5, 0, 0, 0), Inertia3.box(1, 0.5, 0.05, 0.05))
    bar.omega = Vec3(0, 0, 4, 0)
    bar.vel = Vec3(0, 2, 0, 0)
    var id = sc.add(bar, Vec3(0.5, 0.05, 0.05, 0), False)
    sc.set_can_sleep(id, False)
    var j = sc.add_joint(Joint6.hinge(p, id.index(), ZERO, Vec3(-0.5, 0, 0, 0), Vec3(0, 0, 1, 0)))
    sc.set_collide_connected(j, False)
    sc.set_joint_limits(j, -0.5, 0.5)
    return sc^


def slider_limits() raises -> ContactScene6[QuatBody6]:
    """Bob on a slider tilted 30 degrees, limits +-0.4 m, released at the
    top stop: slides down, hits the lower stop, rebounds."""
    var sc = ContactScene6[QuatBody6]()
    var p = _pivot(sc, ZERO)
    var ax = Vec3(Real(cos(pi / 6)), Real(sin(pi / 6)), 0, 0)
    var id = sc.add(QuatBody6.at_rest(ax * 0.4, Inertia3.box(1, 0.1, 0.1, 0.1)), Vec3(0.1, 0.1, 0.1, 0), False)
    sc.set_can_sleep(id, False)
    var j = sc.add_joint(Joint6.slider(p, id.index(), ZERO, ZERO, ax))
    sc.set_collide_connected(j, False)
    sc.set_joint_limits(j, -0.4, 0.4)
    return sc^


def cone_twist() raises -> ContactScene6[QuatBody6]:
    """Bob 1 m below a cone-twist joint (swing cone 0.5 rad, twist +-0.3),
    kicked sideways at 3 m/s with a twist spin of 5 rad/s."""
    var sc = ContactScene6[QuatBody6]()
    var p = _pivot(sc, ZERO)
    var bob = QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 0.1, 0.1, 0.1))
    bob.vel = Vec3(3, 0, 1, 0)
    bob.omega = Vec3(0, 5, 0, 0)
    var id = sc.add(bob, Vec3(0.1, 0.1, 0.1, 0), False)
    sc.set_can_sleep(id, False)
    var j = sc.add_joint(Joint6.cone_twist(p, id.index(), ZERO, Vec3(0, 1, 0, 0), Vec3(0, -1, 0, 0), Vec3(0, -1, 0, 0)))
    sc.set_collide_connected(j, False)
    sc.set_cone_limit(j, 0.5)
    sc.set_joint_limits(j, -0.3, 0.3)
    return sc^


def rope() raises -> ContactScene6[QuatBody6]:
    """Bob on a 1 m rope released 0.3 m below the pivot with a sideways
    2 m/s: free fall, then the rope goes taut (inelastic)."""
    var sc = ContactScene6[QuatBody6]()
    var p = _pivot(sc, ZERO)
    var bob = QuatBody6.at_rest(Vec3(0, -0.3, 0, 0), Inertia3.box(1, 0.1, 0.1, 0.1))
    bob.vel = Vec3(2, 0, 0, 0)
    var id = sc.add(bob, Vec3(0.1, 0.1, 0.1, 0), False)
    sc.set_can_sleep(id, False)
    var j = sc.add_joint(Joint6.rope(p, id.index(), ZERO, ZERO, 1))
    sc.set_collide_connected(j, False)
    return sc^


def limb_chain() raises -> ContactScene6[QuatBody6]:
    """A limb: pivot -> cone-twist (0.6 rad cone) -> hinge (0..2 rad) ->
    hinge (-1..0) -> ball, four 0.4 m segments of 2 kg started horizontal
    with spin, tumbling under gravity."""
    var sc = ContactScene6[QuatBody6]()
    var prev = _pivot(sc, Vec3(0, 2, 0, 0))
    var ids = List[Int]()
    for k in range(4):
        var seg = QuatBody6.at_rest(Vec3(0.2 + 0.4 * Real(k), 2, 0, 0), Inertia3.box(2, 0.18, 0.05, 0.05))
        seg.omega = Vec3(0.5 * Real(k), 0, 1.0, 0)
        var id = sc.add(seg, Vec3(0.18, 0.05, 0.05, 0), False)
        sc.set_can_sleep(id, False)
        ids.append(id.index())
    var la = ZERO
    var j0 = sc.add_joint(Joint6.cone_twist(prev, ids[0], la, Vec3(-0.2, 0, 0, 0), Vec3(1, 0, 0, 0), Vec3(1, 0, 0, 0)))
    sc.set_cone_limit(j0, 0.6)
    var j1 = sc.add_joint(Joint6.hinge(ids[0], ids[1], Vec3(0.2, 0, 0, 0), Vec3(-0.2, 0, 0, 0), Vec3(0, 0, 1, 0)))
    sc.set_joint_limits(j1, 0, 2)
    var j2 = sc.add_joint(Joint6.hinge(ids[1], ids[2], Vec3(0.2, 0, 0, 0), Vec3(-0.2, 0, 0, 0), Vec3(0, 0, 1, 0)))
    sc.set_joint_limits(j2, -1, 0)
    var j3 = sc.add_joint(Joint6.ball(ids[2], ids[3], Vec3(0.2, 0, 0, 0), Vec3(-0.2, 0, 0, 0)))
    for j in [j0, j1, j2, j3]:
        sc.set_collide_connected(j, False)
    return sc^


def _energy_track(mut sc: ContactScene6[QuatBody6], steps: Int, g: Vec3, gm: Float64) -> List[Float64]:
    """Three numbers: the largest E - E0 over the run, the largest amount by
    which one 1 s window's peak exceeds the highest peak of the windows before
    it (a new high: what injected energy makes), and the largest rise of E
    over the lowest E seen so far."""
    var e0 = energy(sc, gm)
    var above = Float64(-1e30)
    var low = e0
    var dip = Float64(0)
    var prev_peak = Float64(-1e30)
    var peak = Float64(-1e30)
    var window_rise = Float64(-1e30)
    for t in range(steps):
        sc.step_soft(DT, g)
        var e = energy(sc, gm)
        above = max(above, e - e0)
        dip = max(dip, e - low)
        low = min(low, e)
        peak = max(peak, e)
        if (t + 1) % 60 == 0:
            if prev_peak > -1e29:
                window_rise = max(window_rise, peak - prev_peak)
            prev_peak = max(prev_peak, peak)
            peak = Float64(-1e30)
    return [above, window_rise, dip]


def main() raises:
    var s = Suite("joint_energy")

    # scale per scene: m g L of the swing. Numbers are not printed (the last
    # digits move with FMA); measured on x86-64 and skylake, relative to the
    # scale: max E - E0 = -4.5e-4 / -2.8e-4 / -3.8e-3 / -3.4e-4 / -5.5e-4
    # (hinge / slider / cone-twist / rope / limb); window peak rise 0 / 0 /
    # -4.0e-3 / -2.8e-4 / +6.1e-4 when each window was compared with the one
    # just before. Within one window E wobbles by up to 4.4 % (cone-twist) and
    # 2.6 % (limb) of the scale around a falling trend: the soft rows store and
    # return constraint error as they swing. For the chaotic limb that
    # window-to-window rise is noise, not injection (issue #263: it read
    # +1.0e-3 on aarch64 / darwin-arm64 and failed): with the start spin
    # perturbed by 0 .. 0.08 rad/s in 9 runs it ranges -1.6e-4 .. +1.1e-3
    # (x86-64) and -1.3e-4 .. +1.3e-3 (skylake), while no window after the
    # first ever peaks above the highest earlier one (-4.5 % of the scale in
    # every run, both builds) and the 50 s mean falls 0.24 %. So the check is
    # the new high, which is what injected energy produces. Making the limit
    # impulse overshoot 2.2x fails it.
    var names = ["hinge with limits +-0.5", "slider at 30 deg with limits +-0.4", "cone-twist, cone 0.5, twist +-0.3", "rope 1 m going taut", "limb chain: cone-twist, 2 limited hinges, ball"]
    var scales = [Float64(9.8 * 1.0), 9.8 * 0.4, 9.8 * 1.0, 9.8 * 1.0, 4 * 2 * 9.8 * 1.6]
    for k in range(5):
        var sc = hinge_limits() if k == 0 else (slider_limits() if k == 1 else (cone_twist() if k == 2 else (rope() if k == 3 else limb_chain())))
        var r = _energy_track(sc, 600, G, 9.8)
        s.check(r[0] < 0, names[k] + ": 600 steps, energy never above its start")
        s.check(r[1] < 1e-3 * scales[k], names[k] + ": no 1 s window peaks above every earlier window (0.1 % of the scale)")

    # spring 2 Hz, zeta 0, no gravity: E includes 1/2 k x^2, k = m (2 pi f)^2.
    # The stiffness is taken explicitly (core #251), so E wobbles within each
    # period by w h / 2 = 2.6 % around a mean that stays: over 60 s the mean of
    # 5 s windows went 1.00069 -> 1.00070 of the start and the peak stayed at
    # 1.0268 .. 1.0269. (Before, E halved every period.) So: the peak within
    # the wobble, and neither it nor the mean moves from the first 5 s to the next.
    var ss = ContactScene6[QuatBody6]()
    var p = _pivot(ss, ZERO)
    var bob = ss.add(QuatBody6.at_rest(Vec3(0.5, 0, 0, 0), Inertia3.box(1, 0.1, 0.1, 0.1)), Vec3(0.1, 0.1, 0.1, 0), False)
    ss.set_can_sleep(bob, False)
    var sj = ss.add_joint(Joint6.slider(p, bob.index(), ZERO, ZERO, Vec3(1, 0, 0, 0)))
    ss.set_collide_connected(sj, False)
    ss.set_joint_spring(sj, 2, 0, 0)
    var k_spring = Float64(1) * (2 * pi * 2) ** 2
    var x0 = Float64(ss.joint_coordinate(sj))
    var es0 = 0.5 * k_spring * x0 * x0
    var es_max = [Float64(0), 0]
    var es_mean = [Float64(0), 0]
    for i in range(600):
        ss.step_soft(DT, ZERO)
        var x = Float64(ss.joint_coordinate(sj))
        var e = (energy(ss, 0) + 0.5 * k_spring * x * x) / es0
        es_max[i // 300] = max(es_max[i // 300], e)
        es_mean[i // 300] += e / 300
    s.check(es_max[0] < 1.03 and es_max[1] < es_max[0] * 1.001, "zeta-0 spring on a slider: the energy peak stays within the wobble of 3 % and does not grow")
    s.check(abs(es_mean[1] / es_mean[0] - 1) < 1e-3, "and the mean energy of 5 s stays to 0.1 %")

    # motor switched off: a wheel spun to 3 rad/s, then MotorMode.off, no gravity
    var sm = ContactScene6[QuatBody6]()
    var p1 = _pivot(sm, ZERO)
    var wheel = sm.add(QuatBody6.at_rest(ZERO, Inertia3.box(2, 0.5, 0.5, 0.1)), Vec3(0.5, 0.5, 0.1, 0), False)
    sm.set_can_sleep(wheel, False)
    var mj = sm.add_joint(Joint6.hinge(p1, wheel.index(), ZERO, ZERO, Vec3(0, 0, 1, 0)))
    sm.set_collide_connected(mj, False)
    sm.set_joint_motor(mj, MotorMode.velocity, 3, 100)
    for _ in range(60):
        sm.step_soft(DT, ZERO)
    sm.set_joint_motor(mj, MotorMode.off, 0, 0)
    var em0 = energy(sm, 0)
    var em_max = em0
    for _ in range(600):
        sm.step_soft(DT, ZERO)
        em_max = max(em_max, energy(sm, 0))
    s.check(em0 > 0.5 and em_max < em0 * 1.001, "motor off: the free wheel never gains energy")

    s.finish()
