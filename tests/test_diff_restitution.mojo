# tier: integration
"""Restitution in the differentiable solver (ROADMAP 17.84, check 3): its gradient, and many worlds at once.

`test_diff_boxes` compares the bounces themselves with the production solver. Here the height after a bounce is
differentiated by the restitution: against the formula of a box that falls flat, against differences, in every mode. In
`test_world_f64` the differences are of 64-bit numbers."""

from std.math import isfinite, nan
from std.sys import size_of
from harness.runner import Suite
from geometry.vec import Real, Vec3
from geometry.quat import Quat
from geometry.field import DualBatch, DualReal, RealF, RevBatch, RevReal, SolverField, BatchTape, Tape, rev_batch_seed, rev_seed
from geometry.field3 import QF, V3
from physics.diffsolver import DiffWorld

comptime DT: Real = 1.0 / 60
comptime W = 8

comptime FLAT = 0  # a box that falls flat
comptime EDGE = 1  # one that falls on its edge, and turns
comptime LEDGE = 2  # one on a fixed box that is the bouncier of the two
comptime BALL = 3  # a ball on a plane


def _run[F: SolverField](scene: Int, e: F, height: F, down: F, frames: Int) -> F:
    """Its height after `frames`, thrown down with speed `down`."""
    comptime V = V3[F]
    var w = DiffWorld[F]()
    w.iters = 2
    var zero = F.zero()
    var half = V.const(Vec3(0.3, 0.2, 0.25, 0))
    var at = V(zero, height, zero)
    var vel = V(zero, zero - down, zero)
    if scene == BALL:
        _ = w.add_plane(Vec3(0, 1, 0, 0), 0)
        var b = w.add_sphere(at, vel, F.const(0.2), F.const(1))
        w.bodies[b].restitution = e
    else:
        _ = w.add_fixed_box(V.const(Vec3(0, -0.5, 0, 0)), QF[F].identity(), V.const(Vec3(20, 0.5, 20, 0)))
        if scene == LEDGE:
            var low = w.add_fixed_box(V.const(Vec3(0, 0.2, 0, 0)), QF[F].identity(), V.const(Vec3(0.5, 0.2, 0.5, 0)))
            w.bodies[low].restitution = e
        var b = w.add_box(at, vel, half, F.const(2))
        if scene == EDGE:
            w.bodies[b].q = QF[F].const(Quat.from_axis_angle(Vec3(0, 0, 1, 0), 0.3))
        w.bodies[b].restitution = F.const(0.1) if scene == LEDGE else e
    for _ in range(frames):
        w.step(DT)
    return w.bodies[len(w.bodies) - 1].pos.y


def _start(scene: Int) -> Real:
    return 1.4 if scene == LEDGE else 1.0


def _slope(scene: Int, x: List[Real], i: Int, frames: Int, h: Real) -> Real:
    var hi = x.copy()
    var lo = x.copy()
    hi[i] += h
    lo[i] -= h
    return (
        _run[RealF](scene, RealF(hi[0]), RealF(hi[1]), RealF(hi[2]), frames).v
        - _run[RealF](scene, RealF(lo[0]), RealF(lo[1]), RealF(lo[2]), frames).v
    ) / (2 * h)


def _gradients(mut s: Suite) raises:
    var names: List[String] = ["falls flat", "falls on its edge", "on a bouncy ledge", "ball on a plane"]
    comptime WIDE = size_of[Real]() == 8
    for scene in range(4):
        var frames = 45
        var x: List[Real] = [0.6, _start(scene), 0.3]
        var g = List[Real]()
        for i in range(3):
            var d = [DualReal(x[k], Real(1) if k == i else Real(0)) for k in range(3)]
            g.append(_run[DualReal](scene, d[0], d[1], d[2], frames).b)
        var four = _run[DualBatch](scene, DualBatch.seed(x[0], 0), DualBatch.seed(x[1], 1), DualBatch.seed(x[2], 2), frames)
        var t = Tape()
        var se = rev_seed(t, x[0])
        var sz = rev_seed(t, x[1])
        var sv = rev_seed(t, x[2])
        var adj = t.grad(_run[RevReal](scene, se, sz, sv, frames).idx)
        var rev: List[Real] = [adj[se.idx], adj[sz.idx], adj[sv.idx]]
        var size = max(abs(g[0]), abs(g[1]), abs(g[2]))
        print("  ", names[scene], ": d height / d restitution", g[0], ", / d start", g[1], ", / d speed", g[2])
        s.check(abs(g[0]) > 0.1, names[scene] + ": the restitution matters")
        var modes = Real(0)
        var off = Real(0)
        for i in range(3):
            modes = max(modes, abs(four.b[i] - g[i]), abs(rev[i] - g[i]))
            var best = Real(1e30)
            for step in [Real(1), 0.5, 0.2]:
                best = min(best, abs(_slope(scene, x, i, frames, step * (Real(1e-5) if WIDE else Real(1e-2))) - g[i]))
            off = max(off, best)
        s.check(modes < 1e-4 * size, names[scene] + ": four directions at once and reverse mode agree")
        print("     64 bits:" if WIDE else "    ", "off the differences by", off / size, "of the gradient")
        # (a step of 32-bit numbers crosses a clamp when the box turns; the exact check is the 64-bit one)
        if WIDE or scene != EDGE:
            s.check(off < (Real(1e-6) if WIDE else Real(0.02)) * size, names[scene] + ": the gradient is the difference")


def _formula(mut s: Suite) raises:
    """A box that falls flat leaves with e times the speed it arrives with: `t` later the height has e v t, so its derivative
    is v t. The impulse comes at the end of the step, so t is a whole number of frames."""
    var frames = 45
    var v = Real(0)
    var last = Real(0)
    var hit = -1
    var w = DiffWorld[RealF]()
    comptime V = V3[RealF]
    w.iters = 2
    _ = w.add_fixed_box(V.const(Vec3(0, -0.5, 0, 0)), QF[RealF].identity(), V.const(Vec3(20, 0.5, 20, 0)))
    var b = w.add_box(V.const(Vec3(0, 1, 0, 0)), V.zero(), V.const(Vec3(0.3, 0.2, 0.25, 0)), RealF(2))
    w.bodies[b].restitution = RealF(0.6)
    for f in range(frames):
        w.step(DT)
        var now = w.bodies[b].vel.y.v
        if now > 0 and hit < 0:
            hit = f
            v = -last
        last = now
    var want = v * DT * Real(frames - 1 - hit)
    var got = _run[DualReal](FLAT, DualReal(0.6, 1), DualReal(1, 0), DualReal(0, 0), frames).b
    print("   falls flat: arrives at frame", hit, "with", v, "m/s; formula", want, "gradient", got)
    s.check(hit > 0, "it bounces")
    s.check(abs(got - want) < 1e-3 * want, "falls flat: d height / d restitution is speed times time")


def _batch(mut s: Suite) raises:
    """Eight worlds with another restitution each (none, all of it, one that is not a number) that arrive at other times, some
    too slowly to bounce: every lane is its world, bit for bit."""
    var e: List[Real] = [0, 1, 0.5, 0.3, 0.7, nan[DType.float32]().cast[Real.dtype](), 0.9, 0.2]
    var z: List[Real] = [1, 1.1, 0.9, 0.22, 0.8, 1, 0.23, 1.6]
    for scene in range(4):
        var bt = BatchTape[W]()
        var se = rev_batch_seed[W](bt, _lanes(e))
        var sz = rev_batch_seed[W](bt, _lanes(z))
        var out = _run[RevBatch[W]](scene, se, sz, RevBatch[W].const(0.3), 45)
        var adj = bt.grad(out.idx)
        var bad = 0
        var sound = 0
        var worst = Real(0)
        for k in range(W):
            var t = Tape()
            var oe = rev_seed(t, e[k])
            var oz = rev_seed(t, z[k])
            var one = _run[RevReal](scene, oe, oz, RevReal.const(0.3), 45)
            bad += Int(not _same(one.lane(0), out.lane(k)))
            if not isfinite(one.lane(0)):
                continue
            var g = t.grad(one.idx)
            var size = max(abs(g[oe.idx]), abs(g[oz.idx]), Real(1e-3))
            var off = max(abs(g[oe.idx] - adj[se.idx][k]), abs(g[oz.idx] - adj[sz.idx][k])) / size
            sound += Int(isfinite(off))
            worst = max(worst, off)
        print("   scene", scene, ": numbers that differ", bad, "| largest relative difference of a gradient", worst)
        s.eqi(bad, 0, "scene " + String(scene) + ": every lane is its world, bit for bit")
        s.eqi(sound, W - 1, "scene " + String(scene) + ": every sound world has a gradient, the broken one shows")
        s.check(worst < 1e-4, "scene " + String(scene) + ": and it is the one of the world alone")


def _lanes(x: List[Real]) -> SIMD[Real.dtype, W]:
    var v = SIMD[Real.dtype, W](0)
    for k in range(W):
        v[k] = x[k]
    return v


def _same(a: Real, b: Real) -> Bool:
    return a == b or (a != a and b != b)


def main() raises:
    var s = Suite("diff_restitution")
    _gradients(s)
    if size_of[Real]() == 4:
        _formula(s)
        _batch(s)
    s.finish()
