# tier: system
"""ROADMAP 17.7 integration and extreme cases: interpolation as the runtime draws it.

1. Parent and child: a child rigidly attached to a fast screwing parent (20 rad/s, 3 m/s). Kinematic: the child's
   pose each tick is parent * L, both captured into one `PoseHistory`; drawing the child by its own history must
   equal drawing the parent and composing L. Dynamic: a weld joint in the `Runtime`; the joint gap at a drawn
   frame must not exceed the gap the two ticks already have by more than the interpolation adds.
2. CCD: a 0.05 m sphere at 400 m/s into a 0.1 m wall (one tick = 6.7 m, 67 wall widths). No frame drawn at
   144 Hz shows it past the wall face, with any interpolator.
3. Population change in a frame: a body spawned into the slot a removed body freed is drawn where it is, not on
   the path from the removed body's last pose (found here: it was drawn up to 100 m off for one tick). 300 frames
   with random spawns and removes each frame; every drawn pose lies between its own body's two tick poses.
4. dt jitter: random frame times 0 .. 1/20 s, zero-length frames, 0.5 s stalls (`max_steps` clamp). alpha stays
   in [0, 1), the drawn position never goes backwards, and equals the tick position plus alpha ticks of motion.
5. Teleport: no drawn frame lies between the old and the new place.
"""

from harness.runner import Suite
from geometry.vec import Real, Vec3, length, cross
from geometry.quat import Quat
from scheduler.rng import SplitMix64
from ecs.entity import Entity
from ecs.sparse_backend import SparseSetBackend
from ecs.transform import Transform
from physics.rigid6 import Inertia3, QuatBody6
from physics.joints6 import Joint6
from physics.body_set import CcdMode
from gameplay.runtime import Runtime, RigidBodyRef
from gameplay.interpolation import PoseQT, PoseHistory, PoseInterpolator, LerpNlerp, DqNlerp, MotorGeodesic

comptime Bk = SparseSetBackend[Transform, RigidBodyRef]
comptime Rt = Runtime[Bk, QuatBody6]
comptime ZERO = Vec3(0, 0, 0, 0)


def _compose(a: PoseQT, b: PoseQT) -> PoseQT:
    return PoseQT(a.p + a.q.rotate(b.p), a.q * b.q)


def _pose_gap(a: PoseQT, b: PoseQT) -> Real:
    """Largest distance between where the two poses put three probe points (1 m apart)."""
    var g = Real(0)
    g = max(g, length(a.apply(ZERO) - b.apply(ZERO)))
    g = max(g, length(a.apply(Vec3(1, 0, 0, 0)) - b.apply(Vec3(1, 0, 0, 0))))
    g = max(g, length(a.apply(Vec3(0, 1, 0, 0)) - b.apply(Vec3(0, 1, 0, 0))))
    return g


def _spinner(v: Vec3, w: Vec3) -> QuatBody6:
    var b = QuatBody6.at_rest(Vec3(0, 5, 0, 0), Inertia3.box(1, 0.3, 0.2, 0.1))
    b.set_velocity(v, w)
    return b^


def _kin_gap[I: PoseInterpolator](parent: List[PoseQT], l: PoseQT) -> Real:
    """Max over ticks and nine alphas of |child drawn from its own history - parent drawn, composed with l|."""
    var h = PoseHistory()
    var worst = Real(0)
    for k in range(len(parent)):
        var poses = List[PoseQT]()
        poses.append(parent[k])
        poses.append(_compose(parent[k], l))
        h.capture(poses)
        if k == 0:
            continue
        for j in range(1, 10):
            var a = Real(j) / 10
            worst = max(worst, _pose_gap(h.sample[I](1, a), _compose(h.sample[I](0, a), l)))
    return worst


def _section_hierarchy(mut s: Suite) raises:
    # parent: 20 rad/s about a tilted axis, 3 m/s sideways, no gravity; 60 Hz ticks from the real solver
    var rt = Rt(1.0 / 60.0, ZERO)
    var p = rt.spawn_body(_spinner(Vec3(3, 0, 0, 0), Vec3(4, 18, 7, 0)), Vec3(0.3, 0.2, 0.1, 0), False)
    var ticks = List[PoseQT]()
    for _ in range(60):
        _ = rt.advance(1.0 / 60.0)
        var i = rt.body_of(p).index()
        ticks.append(PoseQT(rt.scene.bset.bodies[i].position(), rt.scene.bset.bodies[i].rotation()))
    var l = PoseQT(Vec3(0.8, -0.3, 0.5, 0), Quat.from_axis_angle(Vec3(0, 0, 1, 0), 0.7))
    var g_geo = _kin_gap[MotorGeodesic](ticks, l)
    var g_dq = _kin_gap[DqNlerp](ticks, l)
    var g_lerp = _kin_gap[LerpNlerp](ticks, l)
    print("  child at 0.98 m on a 20 rad/s parent, own history vs parent * L: geodesic", g_geo, " dq-nlerp", g_dq, " lerp+nlerp", g_lerp)
    s.check(g_geo < 1e-4, "motor geodesic: a rigid child drawn from its own history stays on its parent")
    s.check(g_dq < 1e-4, "dual-quaternion nlerp: a rigid child stays on its parent")
    s.check(g_lerp > g_dq, "lerp + nlerp tears a rigid child off its parent (the case the seam exists for)")

    # dynamic: the same pair as two bodies welded in the runtime
    var rw = Rt(1.0 / 60.0, ZERO)
    var pa = rw.spawn_body(_spinner(Vec3(3, 0, 0, 0), Vec3(4, 18, 7, 0)), Vec3(0.3, 0.2, 0.1, 0), False)
    var pb0 = rw.scene.bset.bodies[rw.body_of(pa).index()].position()
    var cb = QuatBody6.at_rest(pb0 + Vec3(1.2, 0, 0, 0), Inertia3.box(0.5, 0.2, 0.2, 0.2))
    var w0 = Vec3(4, 18, 7, 0)
    cb.set_velocity(Vec3(3, 0, 0, 0) + cross(w0, Vec3(1.2, 0, 0, 0)), w0)
    var c = rw.spawn_body(cb^, Vec3(0.2, 0.2, 0.2, 0), False)
    var ia = rw.body_of(pa).index()
    var ic = rw.body_of(c).index()
    var jw = rw.scene.add_joint(Joint6.weld(ia, ic, Vec3(0.6, 0, 0, 0), Vec3(-0.6, 0, 0, 0), Quat.identity()))
    rw.scene.set_collide_connected(jw, False)
    var tick_gap = Real(0)
    var drawn_geo = Real(0)
    var drawn_dq = Real(0)
    var drawn_lerp = Real(0)
    for f in range(240):  # 4 s at 60 Hz ticks, drawn at 144 Hz
        _ = rw.advance(1.0 / 144.0)
        if f < 3:
            continue
        var ta = PoseQT(rw.scene.bset.bodies[ia].position(), rw.scene.bset.bodies[ia].rotation())
        var tc = PoseQT(rw.scene.bset.bodies[ic].position(), rw.scene.bset.bodies[ic].rotation())
        tick_gap = max(tick_gap, length(ta.apply(Vec3(0.6, 0, 0, 0)) - tc.apply(Vec3(-0.6, 0, 0, 0))))
        drawn_geo = max(drawn_geo, length(rw.render_pose[MotorGeodesic](pa).apply(Vec3(0.6, 0, 0, 0)) - rw.render_pose[MotorGeodesic](c).apply(Vec3(-0.6, 0, 0, 0))))
        drawn_dq = max(drawn_dq, length(rw.render_pose[DqNlerp](pa).apply(Vec3(0.6, 0, 0, 0)) - rw.render_pose[DqNlerp](c).apply(Vec3(-0.6, 0, 0, 0))))
        drawn_lerp = max(drawn_lerp, length(rw.render_pose[LerpNlerp](pa).apply(Vec3(0.6, 0, 0, 0)) - rw.render_pose[LerpNlerp](c).apply(Vec3(-0.6, 0, 0, 0))))
    print("  welded pair at 20 rad/s: joint gap at ticks", tick_gap, " drawn: geodesic", drawn_geo, " dq-nlerp", drawn_dq, " lerp+nlerp", drawn_lerp)
    s.check(drawn_geo <= tick_gap + 1e-3, "welded pair, motor geodesic: a drawn frame adds under 1 mm to the joint gap the ticks have")
    s.check(drawn_dq <= tick_gap + 1e-3, "welded pair, dual-quaternion nlerp: a drawn frame adds under 1 mm to the joint gap")


def _bullet_run[I: PoseInterpolator](mut s: Suite, name: String) raises -> Real:
    """Furthest the drawn sphere centre gets past x = 10 - 0.05 (the wall face minus the radius)."""
    var rt = Rt(1.0 / 60.0, ZERO)
    rt.cfg.ccd = True
    _ = rt.spawn_body(QuatBody6.at_rest(Vec3(10.05, 0, 0, 0), Inertia3.box(1, 0.1, 1, 1)), Vec3(0.05, 2, 2, 0), True)
    var b = QuatBody6.at_rest(Vec3(-20, 0, 0, 0), Inertia3.box(0.1, 0.05, 0.05, 0.05))
    b.set_velocity(Vec3(400, 0, 0, 0), ZERO)
    var e = rt.spawn_sphere(b^, 0.05, False)
    rt.scene.set_ccd_mode(rt.body_of(e), CcdMode.bullet)
    var worst = Real(-1e9)
    for _ in range(144):
        _ = rt.advance(1.0 / 144.0)
        worst = max(worst, rt.render_pose[I](e).p[0] - (10 - 0.05))
    var tick_x = rt.scene.bset.bodies[rt.body_of(e).index()].position()[0]
    s.check(tick_x < 10, name + ": the ticked sphere stops at the wall (x " + String(tick_x) + ")")
    return worst


def _section_ccd(mut s: Suite) raises:
    var a = _bullet_run[MotorGeodesic](s, "geodesic")
    var b = _bullet_run[DqNlerp](s, "dq-nlerp")
    var c = _bullet_run[LerpNlerp](s, "lerp+nlerp")
    print("  400 m/s bullet into a 0.1 m wall, furthest drawn past the face: geodesic", a, " dq-nlerp", b, " lerp+nlerp", c)
    s.check(a < 1e-3 and b < 1e-3 and c < 1e-3, "no frame draws the bullet through the wall CCD stopped it at")


def _section_population(mut s: Suite) raises:
    # the case found: remove a body, spawn another into its slot 100 m away, draw mid-tick
    var rt = Rt(1.0 / 60.0, ZERO)
    var a = rt.spawn_sphere(QuatBody6.at_rest(ZERO, Inertia3.box(1, 0.2, 0.2, 0.2)), 0.2, False)
    for _ in range(10):
        _ = rt.advance(1.0 / 60.0)
    var slot_a = rt.body_of(a).index()
    rt.despawn(a)
    var b = rt.spawn_sphere(QuatBody6.at_rest(Vec3(100, 0, 0, 0), Inertia3.box(1, 0.2, 0.2, 0.2)), 0.2, False)
    s.check(rt.body_of(b).index() == slot_a, "the new body takes the freed slot")
    var x_now = rt.render_pose[MotorGeodesic](b).p[0]
    _ = rt.advance(0.5 / 60.0)
    _ = rt.advance(0.5 / 60.0)
    var x_mid = rt.render_pose[MotorGeodesic](b).p[0]
    print("  spawn into a freed slot at x 100: drawn x", x_now, "before its first tick,", x_mid, "half a tick later")
    s.check(x_now == 100 and abs(x_mid - 100) < 1e-4, "a body spawned into a freed slot is drawn where it is")

    # random spawns and removes every frame: every body moves at a constant velocity on its own row
    var rp = Rt(1.0 / 60.0, ZERO)
    var rng = SplitMix64.seeded(7)
    var live = List[Entity]()
    var spawn_x = List[Real]()
    var vel = List[Real]()
    var row = 0
    var worst = Real(0)
    var spawns = 0
    var removes = 0
    for _ in range(300):
        var n_rm = Int(rng.next_u64() % 4)
        for _ in range(n_rm):
            if len(live) == 0:
                break
            var k = Int(rng.next_u64() % UInt64(len(live)))
            rp.despawn(live[k])
            live[k] = live[len(live) - 1]
            spawn_x[k] = spawn_x[len(live) - 1]
            vel[k] = vel[len(live) - 1]
            _ = live.pop()
            _ = spawn_x.pop()
            _ = vel.pop()
            removes += 1
        var n_add = Int(rng.next_u64() % 4)
        for _ in range(n_add):
            var x0 = Real(rng.next_f32()) * 200 - 100
            var v = Real(rng.next_f32()) * 40 - 20
            var bd = QuatBody6.at_rest(Vec3(x0, Real(row) * 3, 0, 0), Inertia3.box(1, 0.2, 0.2, 0.2))
            bd.set_velocity(Vec3(v, 0, 0, 0), ZERO)
            row += 1
            live.append(rp.spawn_sphere(bd^, 0.2, False))
            spawn_x.append(x0)
            vel.append(v)
            spawns += 1
        _ = rp.advance(Float64(rng.next_f32()) / 40.0)
        for k in range(len(live)):
            var i = rp.body_of(live[k]).index()
            var x_tick = rp.scene.bset.bodies[i].position()[0]
            var lo = min(spawn_x[k], x_tick)
            var hi = max(spawn_x[k], x_tick)
            var x = rp.render_pose[DqNlerp](live[k]).p[0]
            worst = max(worst, max(lo - x, x - hi))
    print("  300 frames,", spawns, "spawns,", removes, "removes: furthest drawn outside its own path", worst)
    s.check(spawns > 300 and removes > 200, "the churn run spawned and removed hundreds of bodies")
    s.check(worst < 1e-4, "with spawns and removes every frame, every body is drawn on its own path")


def _section_jitter(mut s: Suite) raises:
    var rt = Rt(1.0 / 60.0, ZERO, 4)
    var b = QuatBody6.at_rest(ZERO, Inertia3.box(1, 0.2, 0.2, 0.2))
    b.set_velocity(Vec3(3, 0, 0, 0), ZERO)
    var e = rt.spawn_sphere(b^, 0.2, False)
    var rng = SplitMix64.seeded(11)
    var alpha_ok = True
    var monotone = True
    var worst = Real(0)
    var last = Real(-1)
    var stalls = 0
    var zeros = 0
    for f in range(2000):
        var dt = Float64(rng.next_f32()) / 20
        if f % 97 == 5:
            dt = 0.5
            stalls += 1
        if f % 31 == 3:
            dt = 0
            zeros += 1
        var a = rt.advance(dt)
        alpha_ok = alpha_ok and a >= 0 and a < 1
        var x = rt.render_pose[DqNlerp](e).p[0]
        var i = rt.body_of(e).index()
        var x_tick = rt.scene.bset.bodies[i].position()[0]
        if rt.scene.step_index >= 2:  # the first tick has no previous one: prev == curr by design
            worst = max(worst, abs(x - (x_tick - 3 * Real(rt.loop.dt) * (1 - Real(a)))))
        if x < last - 1e-5:
            monotone = False
        last = x
    print("  2000 jittered frames (", stalls, "0.5 s stalls,", zeros, "zero-length): drawn vs tick-minus-(1-alpha) error", worst)
    s.check(alpha_ok, "dt jitter, stalls and zero frames: alpha stays in [0, 1)")
    s.check(monotone, "a body at constant velocity is never drawn going backwards")
    s.check(worst < 1e-4, "the drawn position is the previous tick plus alpha of one tick's motion")


def _section_teleport(mut s: Suite) raises:
    var rt = Rt(1.0 / 60.0, ZERO)
    var b = QuatBody6.at_rest(ZERO, Inertia3.box(1, 0.2, 0.2, 0.2))
    b.set_velocity(Vec3(3, 0, 0, 0), ZERO)
    var e = rt.spawn_sphere(b^, 0.2, False)
    for _ in range(30):
        _ = rt.advance(1.0 / 144.0)
    var before = rt.render_pose[DqNlerp](e).p[0]
    rt.teleport(e, Vec3(500, 0, 0, 0))
    var between = 0
    for _ in range(12):
        _ = rt.advance(1.0 / 144.0)
        var x = rt.render_pose[DqNlerp](e).p[0]
        if x > before + 1 and x < 499:
            between += 1
    s.check(between == 0, "teleport: no drawn frame between the old place and the new")


def main() raises:
    var s = Suite("interp_runtime")
    _section_hierarchy(s)
    _section_ccd(s)
    _section_population(s)
    _section_jitter(s)
    _section_teleport(s)
    s.finish()
