# tier: integration
"""Gradients of box contacts (ROADMAP 17.84, checks 2 and 6).

Where a formula exists (a box that slides to a stop, one at rest) the gradient is compared with it; elsewhere with central
differences over a range of steps, using only steps that keep the contact schedule -- the number of contact points at every
frame. Forward mode, four directions at once and reverse mode must agree. At a switch each side has its own derivative.

A float32 difference needs a step of 1e-3, and in that range a clamp somewhere (friction, a contact that lifts off) often
changes: that is why the capsule's differences are 5 % off. `test_world_f64` runs this file again with 64-bit numbers, where
a step of 1e-6 stays on one side of every clamp; there each gradient must be the difference to 1e-6."""

from std.math import isfinite, sqrt
from std.sys import size_of
from harness.runner import Suite
from geometry.vec import Real, Vec3, normalize
from geometry.quat import Quat
from geometry.field import DualBatch, DualReal, RealF, RevReal, SolverField, Tape, rev_seed
from geometry.field3 import QF, V3
from physics.diffsolver import DiffWorld

comptime DT: Real = 1.0 / 60
comptime G: Real = 9.8
comptime N = 4  # inputs: friction, speed, half height, mass of the box that is hit or carried

comptime SLIDE = 0  # one box that slides, and stops
comptime LAND = 1  # one that falls tilted with a sideways speed
comptime PUSH = 2  # one that slides into another
comptime STACK = 3  # two on top of each other, the lower one kicked
comptime ROLL = 4  # a capsule across a box


def _name(scene: Int) -> String:
    var names: List[String] = ["slides", "lands tilted", "pushes another", "kicked from under", "a capsule rolls off"]
    return names[scene]


def _start(scene: Int) -> List[Real]:
    if scene == LAND:
        return [0.4, 1.5, 0.2, 1]
    if scene == PUSH:
        return [0.3, 3.0, 0.2, 1.5]
    if scene == STACK:
        return [0.4, 2.5, 0.2, 0.7]
    if scene == ROLL:
        return [0.5, 0.8, 0.2, 1]
    return [0.4, 2.0, 0.2, 1]


def _run[F: SolverField](scene: Int, x: List[F], frames: Int, mut points: List[Int]) -> F:
    """Where the first moving box is after `frames`; `points` gets the number of contact points of every frame."""
    comptime V = V3[F]
    var w = DiffWorld[F]()
    w.iters = 2
    w.mu = x[0]
    var zero = F.zero()
    var speed = V(x[1], zero, zero)
    var half = V(F.const(0.3), x[2], F.const(0.25))
    var i: Int
    _ = w.add_fixed_box(V.const(Vec3(0, -0.5, 0, 0)), QF[F].identity(), V.const(Vec3(20, 0.5, 20, 0)))
    if scene == LAND:
        i = w.add_box(V(zero, x[2] + F.const(0.3), zero), speed, half, F.const(2))
        w.bodies[i].q = QF[F].const(Quat.from_axis_angle(normalize(Vec3(1, 0.2, 0.5, 0)), 0.25))
    elif scene == ROLL:
        _ = w.add_box(V(zero, x[2], zero), V.zero(), half, F.const(3))
        i = w.add_capsule(V(zero, x[2] * F.const(2) + F.const(0.1), zero), speed, F.const(0.1), F.const(0.2), x[3])
        w.bodies[i].q = QF[F].const(Quat.from_axis_angle(Vec3(1, 0, 0, 0), 1.5))
    else:
        i = w.add_box(V(zero, x[2], zero), speed, half, F.const(2))
    if scene == PUSH:
        _ = w.add_box(V(F.const(0.8), F.const(0.25), F.const(0.05)), V.zero(), V.const(Vec3(0.25, 0.25, 0.25, 0)), x[3])
    if scene == STACK:
        _ = w.add_box(V(F.const(0.05), x[2] * F.const(2) + F.const(0.15), zero), V.zero(), V.const(Vec3(0.2, 0.15, 0.2, 0)), x[3])
    for _ in range(frames):
        w.step(DT)
        points.append(len(w.contacts))
    return w.bodies[i].pos.x


def _plain(scene: Int, x: List[Real], frames: Int, mut points: List[Int]) -> Real:
    return _run[RealF](scene, [RealF(v) for v in x], frames, points).v


def _same(a: List[Int], b: List[Int]) -> Bool:
    for i in range(len(a)):
        if a[i] != b[i]:
            return False
    return True


def _difference(scene: Int, x: List[Real], i: Int, frames: Int) -> Tuple[Real, Real, Int]:
    """The central difference in input `i` that its neighbours agree with best, over steps that keep the schedule; how far
    they are apart, and how many steps kept it."""
    var ref_points = List[Int]()
    _ = _plain(scene, x, frames, ref_points)
    var vals = List[Real]()
    for h in [Real(3e-2), 1e-2, 5e-3, 2e-3, 1e-3, 5e-4]:
        var lo = x.copy()
        var hi = x.copy()
        lo[i] -= h * max(x[i], 0.2)
        hi[i] += h * max(x[i], 0.2)
        var pl = List[Int]()
        var ph = List[Int]()
        var a = _plain(scene, lo, frames, pl)
        var b = _plain(scene, hi, frames, ph)
        if _same(pl, ref_points) and _same(ph, ref_points):
            vals.append((b - a) / (hi[i] - lo[i]))
    if len(vals) == 0:
        return (0, 0, 0)
    var best = vals[0]
    var gap = Real(1e30)
    for k in range(1, len(vals)):
        if abs(vals[k] - vals[k - 1]) < gap:
            gap = abs(vals[k] - vals[k - 1])
            best = (vals[k] + vals[k - 1]) * 0.5
    return (best, gap, len(vals))


def _forward(scene: Int, x: List[Real], frames: Int) -> List[Real]:
    var g = List[Real]()
    for i in range(N):
        var d = List[DualReal]()
        for k in range(N):
            d.append(DualReal(x[k], Real(1) if k == i else Real(0)))
        var p = List[Int]()
        g.append(_run[DualReal](scene, d, frames, p).b)
    return g^


def _exact(mut s: Suite) raises:
    """With 64-bit numbers: every gradient against central differences of 1e-5, 1e-6 and 1e-7."""
    var x: List[Real]
    for scene in range(6):
        var frames = 40 if scene != LAND else 24
        var of = scene
        var name: String
        if scene == 5:
            of = PUSH
            frames = 20
            x = _start(PUSH)
            x[1] = 1.29  # just fast enough to arrive
            name = "just arrives"
        else:
            x = _start(scene)
            name = _name(scene)
        var g = _forward(of, x, frames)
        var size = Real(0)
        var worst = Real(0)
        for i in range(N):
            size = max(size, abs(g[i]))
        for i in range(N):
            var off = Real(1e30)
            for h in [Real(1e-5), 1e-6, 1e-7]:
                var lo = x.copy()
                var hi = x.copy()
                lo[i] -= h
                hi[i] += h
                var p = List[Int]()
                var d = (_plain(of, hi, frames, p) - _plain(of, lo, frames, p)) / (2 * h)
                off = min(off, abs(g[i] - d))
            worst = max(worst, off)
        print("   64 bits,", name, ": largest difference / largest gradient", worst / size)
        s.check(worst < 1e-6 * size, "64 bits, " + name + ": the gradient is the derivative")


def main() raises:
    var s = Suite("diff_boxes_grad")
    if size_of[Real]() == 8:
        _exact(s)
        s.finish()
        return

    # 1. the three modes and the differences
    for scene in range(5):
        # (the capsule until it goes over the edge; after that see below)
        var frames = 34 if scene == ROLL else (40 if scene != LAND else 24)
        var x = _start(scene)
        var fwd = _forward(scene, x, frames)
        var p = List[Int]()
        var four = _run[DualBatch](scene, [DualBatch.seed(x[k], k) for k in range(N)], frames, p)
        var t = Tape()
        var seeds = [rev_seed(t, x[k]) for k in range(N)]
        p = List[Int]()
        var out = _run[RevReal](scene, [v for v in seeds], frames, p)
        var adj = t.grad(out.idx)
        var size = Real(0)
        var modes = Real(0)
        var dd = Real(0)
        var ff = Real(0)
        var df = Real(0)
        var used = 0
        var row = String("")
        for i in range(N):
            var rev = adj[seeds[i].idx]
            size = max(size, abs(fwd[i]))
            modes = max(modes, max(abs(rev - fwd[i]), abs(four.b[i] - fwd[i])))
            var d = _difference(scene, x, i, frames)
            row += "  " + String(fwd[i]) + " / " + (String(d[0]) if d[2] > 0 else String("-")) + " (" + String(d[2]) + ")"
            if d[2] > 1:
                used += 1
                dd += d[0] * d[0]
                ff += fwd[i] * fwd[i]
                df += d[0] * fwd[i]
        var cosine = df / max(sqrt(dd * ff), Real(1e-20))
        print("  ", _name(scene), ": gradient / difference (steps used)", row, "| cosine", cosine, "| ratio", sqrt(ff / max(dd, 1e-20)), "| nodes", len(t.nodes))
        s.check(modes <= 1e-3 * size, _name(scene) + ": forward, four at once and reverse agree")
        s.check(used >= 3, _name(scene) + ": differences exist for most inputs")
        s.check(cosine >= 0.999, _name(scene) + ": the direction of the differences")
        s.check(abs(sqrt(ff / max(dd, 1e-20)) - 1) < 0.02, _name(scene) + ": and their size")

    # Past the edge the capsule's place is a jagged function of its speed (over 0.003 m/s its slope goes from 0.5
    # to 0.9, and 32-bit rounding tells the modes apart), so one gradient says little there; over a range of speeds their mean is the difference of the ends.
    var _p = List[Int]()
    var x = _start(ROLL)
    var sum = Real(0)
    # One speed in twenty has a gradient more than 0.5 off the mean of 0.5 (a contact point that runs along the box's edge),
    # so the mean settles slowly: 0.44, 0.47, 0.488 and 0.490 with 200, 1000, 5000 and 20000 speeds in 64 bits.
    comptime SPEEDS = 5000
    for k in range(SPEEDS):
        x[1] = 0.7 + 0.2 * (Real(k) + 0.5) / SPEEDS
        sum += _run[DualReal](ROLL, [DualReal(x[j], Real(1) if j == 1 else Real(0)) for j in range(N)], 40, _p).b
    x[1] = 0.7
    var slow = _plain(ROLL, x, 40, _p)
    x[1] = 0.9
    var whole = (_plain(ROLL, x, 40, _p) - slow) / 0.2
    print("   rolls off at 0.7 to 0.9 m/s: mean gradient", sum / SPEEDS, "difference of the ends", whole)
    s.almost(Float64(sum / SPEEDS), Float64(whole), "rolls off: the mean gradient over a range of speeds", tol=0.05 * Float64(whole))

    # 2. formulas: a box that slides to a stop goes v^2 / (2 mu g)
    x = _start(SLIDE)
    var g = _forward(SLIDE, x, 60)
    var far = x[1] * x[1] / (2 * x[0] * G)
    print("   stopped: dx/dmu", g[0], "formula", -far / x[0], "; dx/dv", g[1], "formula", 2 * far / x[1], "; height, mass", g[2], g[3])
    s.almost(Float64(g[0] * x[0] / far), -1, "slides to a stop: dx/dmu = -v^2 / (2 mu^2 g)", tol=0.02)
    s.almost(Float64(g[1] * x[1] / far), 2, "slides to a stop: dx/dv = v / (mu g)", tol=0.02)
    s.check(abs(g[2]) < 0.02 * far, "its height does not matter")

    # 3. nothing to see: a box at rest
    var rest = _forward(SLIDE, [0.4, 0, 0.2, 1], 60)
    s.check(abs(rest[0]) < 1e-6 and abs(rest[2]) < 1e-5, "at rest: friction and height do not move it")
    s.check(isfinite(rest[1]) and abs(rest[1]) < 1e-3, "at rest: held by friction, a small push goes nowhere")

    # 4. on both sides of a switch: whether the box reaches the second one before the end
    var hit = -1
    var last = Real(0)
    x = _start(PUSH)
    for k in range(200):
        x[1] = 0.5 + 0.01 * Real(k)
        var p = List[Int]()
        _ = _plain(PUSH, x, 20, p)
        var most = 0
        for n in p:
            most = max(most, n)
        if hit < 0 and most > 8:
            hit = k
            last = x[1]
    s.check(hit > 0, "there is a speed at which it arrives")
    for side in range(2):
        # one-sided differences that stay on their side
        x[1] = last + (Real(0.1) if side == 1 else Real(-0.05))
        var d = _difference(PUSH, x, 1, 20)
        var f = _forward(PUSH, x, 20)[1]
        print("   speed", x[1], "(arrives at", last, "): gradient", f, "difference", d[0], "steps", d[2])
        s.check(d[2] > 0, "beside the switch: a step that stays on this side")
        s.almost(Float64(f), Float64(d[0]), "beside the switch: the derivative of this side", tol=0.05 * max(abs(Float64(d[0])), 0.1))
    s.finish()
