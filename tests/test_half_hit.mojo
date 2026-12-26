# tier: integration
"""A box that meets a block with a part of its face only (#397).

The four sides of the reference face used to go out by the whole margin of the
pair, whatever way the box moved, so a box was pushed beside the block: at
4 m/s and 60 steps a second it turned at 9 to 14 rad/s where 22 is right. A side
now goes out by what the box moves in over it until it arrives, and no more.

What is measured is the lever arm of the blow, I w / (m dv): the distance of the
line it acts along from the centre. It does not depend on how far the blow has
come at the end of a step."""

from harness.runner import Suite
from geometry.quat import Quat
from geometry.vec import Real, Vec3, dot, length
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig
from scheduler.rng import SplitMix64, range_f
from std.math import abs, max, min

comptime DT: Real = 1.0 / 60.0
comptime Z = Vec3(0, 0, 0, 0)


def _add(mut sc: ContactScene6[QuatBody6], var b: QuatBody6, h: Vec3, hull: Bool, fixed: Bool) raises -> Int:
    if not hull:
        return sc.add(b^, h, fixed).index()
    var v = List[Real]()
    for c in range(8):
        v.append(h[0] if c & 1 != 0 else -h[0])
        v.append(h[1] if c & 2 != 0 else -h[1])
        v.append(h[2] if c & 4 != 0 else -h[2])
    return sc.add_hull(b^, v^, fixed).index()


def _arm(v: Real, gap: Real, over: Real, hull: Bool, block_first: Bool, q: Quat) raises -> Tuple[Real, Real]:
    """A cube of 0.2 whose face the block covers from `over` above the middle
    up: the lever arm of the blow, and how much of the speed it took."""
    var sc = ContactScene6[QuatBody6]()
    var cfg = SolverConfig()
    cfg.default_friction = 0
    var block = QuatBody6.at_rest(q.rotate(Vec3(0.1, over + 0.1, 0, 0)), Inertia3.box(1, 0.1, 0.1, 0.5))
    block.q = q
    var cube = QuatBody6.at_rest(q.rotate(Vec3(-0.1 - gap, 0, 0, 0)), Inertia3.box(1, 0.1, 0.1, 0.1))
    cube.q = q
    cube.vel = q.rotate(Vec3(v, 0, 0, 0))
    var i: Int
    if block_first:
        _ = _add(sc, block^, Vec3(0.1, 0.1, 0.5, 0), hull, True)
        i = _add(sc, cube^, Vec3(0.1, 0.1, 0.1, 0), hull, False)
    else:
        i = _add(sc, cube^, Vec3(0.1, 0.1, 0.1, 0), hull, False)
        _ = _add(sc, block^, Vec3(0.1, 0.1, 0.5, 0), hull, True)
    for _ in range(Int(gap / (v * DT)) + 4):
        sc.step(DT, Z, cfg)
        ref b = sc.bset.bodies[i]
        var lost = v - dot(b.linear_velocity(), q.rotate(Vec3(1, 0, 0, 0)))
        if lost > 0.05 * v:
            return (length(b.omega_world()) * (Real(0.04) / 6) / lost, lost / v)
    return (Real(0), Real(0))


def _fall(beside: Real, sideways: Real, hull: Bool) raises -> Tuple[Real, Real]:
    """A cube falls at 4 m/s past the edge of a block, `beside` it, moving
    `sideways` towards it. Returns the speed it falls at when it is level with
    the block, and how deep it got into the block's top."""
    var sc = ContactScene6[QuatBody6]()
    var cfg = SolverConfig()
    cfg.default_friction = 0
    _ = _add(sc, QuatBody6.at_rest(Vec3(1, -1, 0, 0), Inertia3.box(1, 1, 1, 1)), Vec3(1, 1, 1, 0), hull, True)
    var b = QuatBody6.at_rest(Vec3(-0.1 - beside, 0.3, 0, 0), Inertia3.box(1, 0.1, 0.1, 0.1))
    b.vel = Vec3(sideways, -4, 0, 0)
    var i = _add(sc, b^, Vec3(0.1, 0.1, 0.1, 0), hull, False)
    var deep = Real(0)
    for _ in range(5):
        sc.step(DT, Z, cfg)
        ref c = sc.bset.bodies[i]
        var corner = c.position() + c.q.rotate(Vec3(0.1, -0.1, 0, 0))
        if corner[0] > 0.005:
            deep = max(deep, -corner[1])
    return (-sc.bset.bodies[i].linear_velocity()[1], deep)


def _throws_apart(mu: Real, e: Real, block: Bool) raises -> Real:
    """The farthest a box of the column gets from where the first throw puts it."""
    var rng = SplitMix64.seeded(5)
    var first = List[Vec3]()
    var far = Real(0)
    var starts: List[Vec3] = [Vec3(-1.2, 0.8, 0, 0), Vec3(0.3, 0.25, 0, 0), Vec3(0.32, 0.75, 0, 0)]
    for shot in range(33):
        var sc = ContactScene6[QuatBody6]()
        _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 20, 0.5, 20)), Vec3(20, 0.5, 20, 0), True)
        for i in range(3):
            var at = starts[i]
            if i == 0 and shot > 0:
                at += Vec3(range_f(rng, -1, 1), range_f(rng, -1, 1), range_f(rng, -1, 1), 0) * Real(1e-6)
            var b = QuatBody6.at_rest(at, Inertia3.box(1, 0.25, 0.25, 0.25))
            if i == 0:
                b.vel = Vec3(4, -1, 0, 0)
            sc.set_restitution(sc.add(b, Vec3(0.25, 0.25, 0.25, 0), False).index(), e)
        var cfg = SolverConfig()
        cfg.default_friction = mu
        if not block:
            cfg.block_hit_speed = 0
        for _ in range(48):
            sc.step(1.0 / 60, Vec3(0, -9.8, 0, 0), cfg)
        for i in range(3):
            var p = sc.bset.bodies[i + 1].position()
            if shot == 0:
                first.append(p)
            else:
                far = max(far, length(p - first[i]))
    return far


def main() raises:
    var s = Suite("half_hit")
    var turned = Quat.from_axis_angle(Vec3(0.6, 0.64, 0.48, 0), 0.7)

    # ---- 1. straight at the edge of a block
    for h in range(2):
        for v in [Real(1), 2, 4, 8, 20]:
            for over in [Real(0.05), 0.08]:
                var lo = Real(1e9)
                var hi = Real(0)
                for k in range(24):
                    var a = _arm(v, 0.3 + v * DT * Real(k) / 24, over, h == 1, k % 2 == 0, turned if k % 3 == 0 else Quat.identity())
                    lo = min(lo, a[0] / over)
                    hi = max(hi, a[0] / over)
                var name = String("hull" if h == 1 else "box") + " at " + String(v) + " m/s, block from " + String(over) + " up"
                print("  ", name, ": lever arm / right one", lo, "to", hi)
                if v > 8:
                    continue  # the cube turns by more than a radian in the step of the blow
                # A hull contact keeps its point on the surface of the body
                # added second. When that is the block, the point is off the
                # cube by the gap, and its arm grows as the cube turns: 16 %
                # at 8 m/s.
                var most = Real(1.2) if h == 1 and v == 8 else Real(1.1)
                s.check(lo > 0.9 and hi < most, name + ": the blow acts at the block's edge")

    # ---- 2. past the edge of a block, and over it on the way down
    for h in range(2):
        var name = String("hull" if h == 1 else "box")
        # (up to 2 mm beside counts as touching, contact_gen.TOUCH_SHARE)
        for beside in [Real(0.003), 0.005, 0.01, 0.03]:
            var f = _fall(beside, 0, h == 1)
            s.check(f[0] > 3.99, name + " falling " + String(beside) + " beside a block is not held: " + String(f[0]) + " m/s")
        for beside in [Real(0), 0.02, 0.05, 0.08]:
            # it comes in 0.3 while it falls 0.2, so its corner lands on the top
            var f = _fall(beside, 6, h == 1)
            print("  ", name, "coming in from", beside, "beside: deepest", f[1])
            s.check(f[1] < 0.01, name + " that comes in over the block lands on it")

    # ---- boxes stacked flush: a throw 1e-6 m beside another ends beside it
    for block in range(2):
        for k in range(2):
            var far = _throws_apart([Real(0.6), 0.9][k], [Real(0.45), 0.95][k], block == 1)
            var name = String("a flush column, mu ") + ["0.6", "0.9"][k] + (", blows solved together" if block == 1 else "")
            print("  ", name, ": 33 throws end within 2 mm of each other:", far < 0.002)
            s.check(far < 0.002, name + ": throws 1e-6 m apart end " + String(far * 1000) + " mm apart")
    s.finish()
