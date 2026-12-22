# tier: integration
"""Foot locking (ROADMAP 17.3): a character walks faster than its clip, turns, climbs a slope and rides a platform,
and the feet on the ground do not slide. The same walk without the lock is measured beside it."""

from std.math import isfinite
from harness.runner import Suite
from geometry.vec import Real, Vec3, length
from geometry.quat import Quat
from geometry.trig import sin, cos
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6
from collision.world_query import QueryFilter
from gameplay.character import CharacterController
from procedural.anim_graph import Pose, to_world
from procedural.ik import foot_plant
from procedural.ik_pose import two_bone_pose
from procedural.foot_lock import FootLock

comptime DT: Real = 1.0 / 60.0
comptime STRIDE: Real = 0.5  # ground one foot covers in one stance, as the clip was made
comptime CYCLE: Real = 0.8  # seconds; half of it stance


@fieldwise_init
struct Walked(Copyable, Movable):
    var slide: Real  # farthest a foot went from where it came down, while in contact
    var jump: Real  # largest step of a foot from frame to frame
    var miss: Real  # largest distance of the shown ankle from its target
    var stances: Int
    var travelled: Real


def _foot_local(phase: Real) -> Tuple[Real, Real, Bool]:
    """(forward, up, in contact) of an ankle relative to the body: back at a constant speed on the ground for the first
    half of the cycle, forward through the air for the second."""
    if phase < 0.5:
        return (STRIDE * (0.5 - 2 * phase), 0, True)
    var t = 2 * phase - 1
    return (STRIDE * (3 * t * t - 2 * t * t * t - 0.5), 0.12 * sin(3.14159265 * t), False)


def _walk(speed: Real, turn: Real, slope: Real, lock: Bool, frames: Int = 480) raises -> Walked:
    """Walk at `speed` times the clip's own, turning by `turn` rad/s, on a box tilted by `slope`."""
    var sc = ContactScene6[QuatBody6]()
    var ground = QuatBody6.at_rest(Vec3(0, -1 / cos(slope), 0, 0), Inertia3.box(1, 1, 1, 1))
    ground.q = Quat(-sin(slope / 2), 0, 0, cos(slope / 2))
    _ = sc.add(ground^, Vec3(40, 1, 40, 0), True)
    var ctl = CharacterController(Vec3(0, 0.95, 0, 0))
    var pace = STRIDE / (CYCLE / 2)
    var locks: List[FootLock] = [FootLock(), FootLock()]
    var shown: List[Vec3] = [Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0)]
    var down = shown.copy()
    var was: List[Bool] = [False, False]
    var out = Walked(0, 0, 0, 0, 0)
    var phase = Real(0.25)
    for f in range(frames):
        var head = turn * Real(f) * DT
        var fwd = Vec3(sin(head), 0, cos(head), 0)
        var right = Vec3(cos(head), 0, -sin(head), 0)
        var before = ctl.foot()
        ctl.update(sc, fwd * (pace * speed), 0, DT, Vec3(0, -9.8, 0, 0))
        out.travelled += length(ctl.foot() - before)
        phase += DT / CYCLE
        if phase >= 1:
            phase -= 1
        for k in range(2):
            var ph = phase + 0.5 * Real(k)
            if ph >= 1:
                ph -= 1
            var a = _foot_local(ph)
            var hip = ctl.foot() + Vec3(0, 0.85, 0, 0) + right * (Real(0.1) if k == 0 else Real(-0.1))
            var under = hip + fwd * a[0]
            var hit = sc.ray_cast(under, Vec3(0, -1, 0, 0), 3, QueryFilter.all())
            var ankle = Vec3(under[0], hit.point[1] + 0.08 + a[1], under[2], 0)
            if a[2]:
                ankle = foot_plant(ankle, 0.08, hit.point[1], hit.normal, 0.3, 0.5).ankle
            var target = locks[k].update(ankle, a[2], DT) if lock else ankle
            var leg = Pose(3)
            leg.set(0, hip, Quat.identity())
            leg.set(1, hip + Vec3(0, -0.46, 0, 0) + fwd * 0.05, Quat.identity())
            leg.set(2, hip + Vec3(0, -0.92, 0, 0), Quat.identity())
            _ = two_bone_pose(leg, [-1, 0, 1], 0, 1, 2, target, hip + fwd - Vec3(0, 0.4, 0, 0))
            var at = leg.p(2)
            if f >= 60:  # the first second: the character settles on the ground and gets up to speed
                out.miss = max(out.miss, length(at - target))
                out.jump = max(out.jump, length(at - shown[k]))
                if a[2] and was[k]:
                    out.slide = max(out.slide, length(at - down[k]))
                elif a[2]:
                    out.stances += 1
            if a[2] and (not was[k] or f < 60):
                down[k] = at
            was[k] = a[2]
            shown[k] = at
    return out^


def main() raises:
    var s = Suite("foot_lock")

    # 1. Walking: the feet of the plain clip slide by the difference in speed, the locked ones stay.
    var plain = _walk(1.3, 0, 0, False)
    var held = _walk(1.3, 0, 0, True)
    s.check(held.stances >= 16 and held.travelled > 10, "walk at 1.3 times the clip's speed: 10 m, 16 stances")
    s.check(plain.slide > 0.1, "without the lock a foot slides more than 10 cm per stance")
    s.check(held.slide < 1e-3, "with the lock less than 1 mm")
    s.check(held.miss < 1e-3, "the leg reaches the held foot")
    s.check(held.jump < plain.jump * 2, "no jump when it lets go")
    var slow = _walk(0.6, 0, 0, True)
    s.check(slow.slide < 1e-3 and slow.miss < 1e-3, "slower than the clip: less than 1 mm")
    var bend = _walk(1, 0.8, 0, True)
    s.check(_walk(1, 0.8, 0, False).slide > 0.02, "turning at the clip's speed: the plain feet slide")
    s.check(bend.slide < 1e-3, "turning: locked feet do not")
    for tilt in [Real(0.2), -0.2]:
        var hill = _walk(1.2, 0.3, tilt, True)
        s.check(hill.stances >= 16 and hill.slide < 1e-3, "on a slope of " + String(tilt) + " rad, turning: less than 1 mm")

    # 2. One foot by hand.
    var k = FootLock(0.35, 12)
    var a = k.update(Vec3(0, 0.1, 0, 0), True, DT)
    var b = k.update(Vec3(0.2, 0.1, 0, 0), True, DT)
    s.check(a == b and k.locked, "in contact: the place it came down")
    k.carry(Vec3(0, 0.05, 0.3, 0))
    s.check(length(k.update(Vec3(0.2, 0.1, 0.3, 0), True, DT) - Vec3(0, 0.15, 0.3, 0)) < 1e-6, "a moving platform takes the foot along")
    var c = k.update(Vec3(0.25, 0.1, 0.3, 0), False, DT)
    s.check(not k.locked and c[0] > 0 and c[0] < 0.1, "lifting off: starts from where it was")
    for _ in range(60):
        c = k.update(Vec3(0.25, 0.1, 0.3, 0), False, DT)
    s.check(length(c - Vec3(0.25, 0.1, 0.3, 0)) < 1e-4, "a second later it is the animation's")

    # 3. Extremes.
    var t = FootLock(0.35, 12)
    _ = t.update(Vec3(0, 0, 0, 0), True, DT)
    var far = t.update(Vec3(5, 0, 0, 0), True, DT)
    s.check(not t.locked and far[0] > 0, "animation 5 m away: the lock lets go")
    _ = t.update(Vec3(5, 0, 0, 0), True, DT)
    s.check(not t.locked, "and does not take hold again in the same contact")
    _ = t.update(Vec3(5, 0, 0, 0), False, DT)
    _ = t.update(Vec3(5, 0, 0, 0), True, DT)
    s.check(t.locked, "but in the next one")
    t.reset()
    s.check(t.update(Vec3(9, 0, 0, 0), True, DT) == Vec3(9, 0, 0, 0), "after a teleport and reset: the new place at once")
    var nan = t.update(Vec3(Real(0) / Real(0), 0, 0, 0), True, DT)
    s.check(not isfinite(nan[0]) and t.locked and t.anchor == Vec3(9, 0, 0, 0), "NaN: handed back, the lock is unharmed")
    var chatter = FootLock()
    var worst = Real(0)
    var last = chatter.update(Vec3(0, 0, 0, 0), True, DT)
    for f in range(600):  # contact flickers every frame while the body moves 1 m/s
        var now = chatter.update(Vec3(Real(f + 1) * DT, 0, 0, 0), f % 2 == 0, DT)
        worst = max(worst, length(now - last))
        last = now
    s.check(worst < 0.1, "contact flickering every frame: no step above 10 cm")
    var again = FootLock()
    _ = again.update(Vec3(0, 0, 0, 0), True, DT)
    _ = again.update(Vec3(0.3, 0, 0, 0), True, DT)
    var lifted = again.update(Vec3(0.3, 0, 0, 0), False, DT)
    s.check(again.update(Vec3(0.3, 0, 0, 0), True, DT) == lifted, "down again before the release is over: held where it is shown")
    var zero = FootLock()
    _ = zero.update(Vec3(0, 0, 0, 0), True, DT)
    _ = zero.update(Vec3(0.1, 0, 0, 0), True, 0)
    s.check(zero.update(Vec3(0.1, 0, 0, 0), False, 0) == Vec3(0, 0, 0, 0), "dt = 0: the foot stays")
    s.finish()
