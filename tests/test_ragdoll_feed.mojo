# tier: integration
# ROADMAP 17.2: a ragdoll's drives alone against the same drives helped by inverse dynamics, on the same animation.
from std.math import sqrt, isfinite
from geometry.trig import acos, cos, sin
from harness.runner import Suite
from geometry.vec import Real, Vec3, dot, cross, length
from geometry.quat import Quat
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6
from procedural.anim_graph import Pose, to_world
from gameplay.ragdoll import Ragdoll, JointFeed, NoFeed, InverseDynamicsFeed

comptime DT: Real = 1.0 / 60.0
comptime TAU: Real = 6.283185307179586


def _qx(deg: Real) -> Quat:
    var h = deg * TAU / 720
    return Quat(sin(h), 0, 0, cos(h))


def _parents() -> List[Int]:
    return [-1, 0, 1]


def _pose(hip: Real, knee: Real, x: Real = 0) -> Pose:
    var l = Pose(3)
    l.set(0, Vec3(x, 2, 0, 0), Quat.identity())
    l.set(1, Vec3(0, -0.1, 0, 0), _qx(hip))
    l.set(2, Vec3(0, -0.45, 0, 0), _qx(knee))
    return to_world(l, _parents())


def _offsets() -> List[Vec3]:
    return [Vec3(0, 0, 0, 0), Vec3(0, -0.225, 0, 0), Vec3(0, -0.225, 0, 0)]


def _leg(
    mut sc: ContactScene6[QuatBody6], start: Pose, cap: Real = 400, hertz: Real = 8, held: Bool = True, shin: Real = 5
) raises -> Ragdoll:
    var half: List[Vec3] = [Vec3(0.15, 0.08, 0.1, 0), Vec3(0.06, 0.2, 0.06, 0), Vec3(0.05, 0.2, 0.05, 0)]
    var masses: List[Real] = [5, 5, shin]
    return Ragdoll(
        sc, start, _parents(), half, _offsets(), [not held, True, True], 5, hertz, 1, cap,
        collide_connected=False, masses=masses,
    )


def _swing(f: Int, freq: Real) -> Pose:
    """Hip and knee swing by 30 degrees while the pelvis moves 0.3 m to each side; one second to full size."""
    var ph = TAU * freq * Real(f + 1) * DT
    var size = min(Real(f) / 60, Real(1))
    return _pose(30 + 30 * size * sin(ph), -40 + 30 * size * sin(ph * 1.3), 0.3 * size * sin(ph))


def _err(rd: Ragdoll, sc: ContactScene6[QuatBody6], anim: Pose) -> Real:
    """Largest angle (degrees) between a bone and the animation; -1 when a pose is not finite."""
    var p = rd.physics_pose(sc)
    var worst = Real(0)
    for b in range(3):
        if not (isfinite(p.p(b)[0]) and isfinite(p.p(b)[1]) and isfinite(p.q(b).w)):
            return -1
        var d = p.q(b) * anim.q(b).conjugate()
        worst = max(worst, 2 * acos(min(abs(d.w), Real(1))) * 360 / TAU)
    return worst


def _track[F: JointFeed](var feed: F, freq: Real, hertz: Real, cap: Real = 400) raises -> Real:
    """RMS over four seconds of the error, after two seconds to settle."""
    var g = Vec3(0, -9.8, 0, 0)
    var sc = ContactScene6[QuatBody6]()
    var rd = _leg(sc, _pose(30, -40), cap, hertz)
    var sum = Real(0)
    for f in range(360):
        var a = _swing(f, freq)
        rd.follow_with(sc, a, DT, g, feed)
        sc.step_soft(DT, g)
        if f >= 120:
            var e = _err(rd, sc, a)
            sum += e * e if e >= 0 else Real(1e9)
    return sqrt(sum / 240)


def _same(a: ContactScene6[QuatBody6], b: ContactScene6[QuatBody6]) -> Bool:
    for i in range(3):
        var pa = a.bset.bodies[i].position()
        var pb = b.bset.bodies[i].position()
        var qa = a.bset.bodies[i].rotation()
        var qb = b.bset.bodies[i].rotation()
        if pa[0] != pb[0] or pa[1] != pb[1] or pa[2] != pb[2]:
            return False
        if qa.x != qb.x or qa.y != qb.y or qa.z != qb.z or qa.w != qb.w:
            return False
    return True


def main() raises:
    var s = Suite("ragdoll_feed")
    var g = Vec3(0, -9.8, 0, 0)

    # 1. The torques themselves, against the closed forms.
    var par = _parents()
    var sim: List[Bool] = [False, True, True]
    var box = Inertia3.box(5, 0.06, 0.2, 0.06)
    var inertia: List[Inertia3] = [box, box, box]
    var grav: List[Vec3] = [g, g, g]
    var id = InverseDynamicsFeed()
    var level = _pose(90, 0)
    var out = id.next(par, sim, _offsets(), inertia, level, level, DT, grav)
    # leg straight out: 5 kg at 0.225 m on the knee, and 5 kg at 0.225 m + 5 kg at 0.675 m on the hip
    s.almost(Float64(length(out.torque[2])), 5 * 9.8 * 0.225, "level leg: knee torque m g r (N m)", tol=1e-3)
    s.almost(Float64(length(out.torque[1])), 5 * 9.8 * 0.9, "level leg: hip torque (N m)", tol=1e-3)
    s.check(dot(out.torque[1], cross(level.p(2) - level.p(1), -g)) > 0, "level leg: the torque lifts the leg")
    var weightless: List[Vec3] = [Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0)]
    id.reset()
    for k in range(4):  # a straight leg turning at a constant 90 deg/s, then with 360 deg/s^2 added
        var a = _pose(90 * Real(k) * DT, 0)
        out = id.next(par, sim, _offsets(), inertia, a, a, DT, weightless)
    s.check(length(out.torque[1]) < 0.02, "constant turn of a straight leg needs no torque")
    var before = _pose(90 * 3 * DT, 0)
    var a4 = _pose(90 * 4 * DT + 360 * DT * DT, 0)
    out = id.next(par, sim, _offsets(), inertia, a4, before, DT, weightless)
    var alpha = TAU  # rad/s^2
    var about_hip = 2 * box.ix + 5 * (0.225 * 0.225 + 0.675 * 0.675)
    s.almost(Float64(length(out.torque[1]) / (about_hip * alpha)), 1, "angular acceleration: I alpha about the hip", tol=0.02)

    # 2. No feed is `follow`, bit for bit; with a zero cap the inverse dynamics add nothing either.
    var sa = ContactScene6[QuatBody6]()
    var sb = ContactScene6[QuatBody6]()
    var ra = _leg(sa, _pose(30, -40))
    var rb = _leg(sb, _pose(30, -40))
    var none = NoFeed()
    var limp_a = ContactScene6[QuatBody6]()
    var limp_b = ContactScene6[QuatBody6]()
    var la = _leg(limp_a, _pose(30, -40), 0)
    var lb = _leg(limp_b, _pose(30, -40), 0)
    var lf = InverseDynamicsFeed()
    for f in range(120):
        var a = _swing(f, 1)
        ra.follow(sa, a, DT)
        rb.follow_with(sb, a, DT, g, none)
        sa.step_soft(DT, g)
        sb.step_soft(DT, g)
        la.follow(limp_a, a, DT)
        lb.follow_with(limp_b, a, DT, g, lf)
        limp_a.step_soft(DT, g)
        limp_b.step_soft(DT, g)
    s.check(_same(sa, sb), "NoFeed: the same bits as follow after 120 steps")
    s.check(_same(limp_a, limp_b), "zero cap: the feed adds nothing, bit for bit")

    # 3. The same animation followed by both.
    s.check(_track(NoFeed(), 0, 8) > 3, "held pose, 8 Hz: drives alone sag more than 3 degrees")
    s.check(_track(InverseDynamicsFeed(), 0, 8) < 0.1, "held pose, 8 Hz: with the feed under 0.1 degrees")
    s.check(_track(InverseDynamicsFeed(), 0, 2) < 0.5, "held pose, 2 Hz drives: under 0.5 degrees")
    for freq in [Real(0.5), 1, 2]:
        for hertz in [Real(4), 8, 20]:
            var pd = _track(NoFeed(), freq, hertz)
            var fed = _track(InverseDynamicsFeed(), freq, hertz)
            var name = "swing " + String(freq) + " Hz, drives " + String(hertz) + " Hz: "
            s.check(fed < pd / 5, name + "error at least five times smaller")
            s.check(fed < 8, name + "under 8 degrees")

    # 4. Feed and drive together never exceed the cap.
    var sc = ContactScene6[QuatBody6]()
    var rd = _leg(sc, _pose(30, -40), 60)
    rd.set_strength(sc, 0.5)
    var feed = InverseDynamicsFeed()
    var over = Real(0)
    var fed_most = Real(0)
    for f in range(240):
        rd.follow_with(sc, _swing(f, 2), DT, g, feed)
        var shin = length(sc.bset.torque[2])
        fed_most = max(fed_most, shin)
        over = max(over, shin + sc.drives[rd.drive[2]].max_torque - 30)
        sc.step_soft(DT, g)
    s.check(fed_most > 1, "cap 30 N m: the feed is in use")
    s.check(over < 1e-3, "cap 30 N m: feed plus what the drive may add stays at the cap")

    # 5. Extremes: a target that jumps half a turn, stiff drives, a nearly massless shin, switching feeds each step.
    for hertz in [Real(8), 60, 240]:
        var sj = ContactScene6[QuatBody6]()
        var rj = _leg(sj, _pose(30, -40), 400, hertz)
        var fj = InverseDynamicsFeed()
        for f in range(420):
            var a = _pose(30, -40) if f < 60 else _pose(-60, 80)
            rj.follow_with(sj, a, DT, g, fj)
            sj.step_soft(DT, g)
        var e = _err(rj, sj, _pose(-60, 80))
        s.check(e >= 0 and e < 0.5, "target jump, drives " + String(hertz) + " Hz: settled on the new pose")
    var sl = ContactScene6[QuatBody6]()
    var rl = _leg(sl, _pose(30, -40), 400, 8, shin=1e-4)
    var fl = InverseDynamicsFeed()
    var light = Real(0)
    for f in range(360):
        rl.follow_with(sl, _swing(f, 1), DT, g, fl)
        sl.step_soft(DT, g)
        var e = _err(rl, sl, _swing(f, 1))
        light = max(light, e if e >= 0 else Real(1e9))
    s.check(light < 10, "0.1 g shin: under 10 degrees at every step")
    var sw = ContactScene6[QuatBody6]()
    var rw = _leg(sw, _pose(30, -40))
    var fw = InverseDynamicsFeed()
    for f in range(240):
        if f % 2 == 0:
            rw.follow_with(sw, _pose(30, -40), DT, g, fw)
        else:
            rw.follow_with(sw, _pose(30, -40), DT, g, none)
        sw.step_soft(DT, g)
    var ew = _err(rw, sw, _pose(30, -40))
    s.check(ew >= 0 and ew < 4, "feed on every other step: no worse than the drives alone")

    # 6. A cut to another animation: `reset` drops the velocity the cut would imply.
    var kept = InverseDynamicsFeed()
    var cut = InverseDynamicsFeed()
    for _ in range(5):
        _ = kept.next(par, sim, _offsets(), inertia, _pose(0, 0), _pose(0, 0), DT, weightless)
        _ = cut.next(par, sim, _offsets(), inertia, _pose(0, 0), _pose(0, 0), DT, weightless)
    cut.reset()
    var k_out = kept.next(par, sim, _offsets(), inertia, _pose(60, 0), _pose(0, 0), DT, weightless)
    var c_out = cut.next(par, sim, _offsets(), inertia, _pose(60, 0), _pose(0, 0), DT, weightless)
    s.check(length(k_out.torque[1]) > 1000, "a cut without reset asks for a huge torque")
    s.check(length(c_out.torque[1]) == 0, "a cut after reset asks for none")

    # 7. Nothing holds a floating ragdoll up: no torque for it.
    var sf = ContactScene6[QuatBody6]()
    var rf = _leg(sf, _pose(30, -40), held=False)
    var ff = InverseDynamicsFeed()
    var fed_any = False
    for f in range(120):
        rf.follow_with(sf, _swing(f, 1), DT, g, ff)
        for b in range(3):
            fed_any = fed_any or length(sf.bset.torque[b]) > 0
        sf.step_soft(DT, g)
    s.check(not fed_any, "simulated root: no torque is fed")

    # 8. Bad input.
    var refused = 0
    try:
        _ = id.next(par, sim, _offsets(), inertia, level, level, 0, grav)
    except:
        refused += 1
    try:
        _ = id.next([1, -1, 1], sim, _offsets(), inertia, level, level, DT, grav)
    except:
        refused += 1
    s.check(refused == 2, "a zero dt and a bone before its parent are refused")
    s.finish()
