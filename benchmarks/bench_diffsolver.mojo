"""The differentiable contact solver as two seams (ROADMAP 17.20, 17.18).

World layout (17.18): N independent worlds, each one sphere rolling on a
plane, stepped (a) one `RealF` world after another, (b) eight at a time in
the SIMD lanes of `BatchReal[8]`, and (c) the same batches fanned out over
cores. Lane k of a batch is bit-identical to scalar world k
(`test_diffsolver`), so the rows compare the same computation in three
layouts. N = 1 is the control: a batch of one world pays for eight lanes.

Gradient (17.20): the derivative of the final position w.r.t. NP launch
parameters (one per sphere, NP spheres in one world), by central finite
differences (2·NP rollouts), forward mode (NP `DualReal` rollouts, or NP/4
`DualBatch` ones) and reverse mode (one `RevReal` rollout plus one tape
sweep). Reverse is flat in NP by construction; the interesting number is
where its taping overhead is paid back.

Batch x reverse (17.84): d x_final / d vx0 for 8 one-sphere worlds (30
frames), as 8 `RevReal` rollouts + sweeps vs ONE `RevBatch[8]` rollout and
sweep (lane k = world k, bit for bit; `test_rev_batch`).

Shapes (17.84): four bodies stacked on a fixed box as balls, boxes or
capsules lying crosswise, four boxes hanging on each other by ball joints and
by hinges, and the four boxes landing with `impact_time`, 10 frames: forward,
four derivatives, reverse, and eight worlds in reverse. The tape's nodes and
its memory for the 10 frames are printed too.
"""

from std.benchmark import keep
from std.math import pi
from std.sys import size_of
from std.time import perf_counter_ns
from harness.bench import BenchTable
from geometry.vec import Real, Vec3
from geometry.field import (
    SolverField, RealF, DualReal, DualBatch, RevReal, BatchReal, Tape, rev_seed,
    RevBatch, BatchTape, rev_batch_seed, TapeNode, BatchTapeNode,
)
from geometry.vec import WorldType
from geometry.field3 import QF, V3
from geometry.quat import Quat
from physics.diffsolver import DiffWorld, step_worlds_parallel

comptime DT: Real = 1.0 / 60.0
comptime FRAMES = 30
comptime REPS = 3
comptime GFRAMES = 10  # gradient rows: the tape grows with frames x pairs


def _world[F: SolverField](vx: F) -> DiffWorld[F]:
    var w = DiffWorld[F]()
    _ = w.add_plane(Vec3(0, 1, 0, 0), 0)
    _ = w.add_sphere(
        V3[F](F.zero(), F.const(0.5), F.zero()),
        V3[F](vx, F.zero(), F.zero()),
        F.const(0.5),
        F.const(1),
    )
    return w^


def _layout_rows(mut t: BenchTable, n: Int) raises:
    var best = Int.max
    for _ in range(REPS):
        var ws = List[DiffWorld[RealF]]()
        for k in range(n):
            ws.append(_world[RealF](RealF(Real(k % 7) * 0.5)))
        var t0 = Int(perf_counter_ns())
        for k in range(n):
            for _ in range(FRAMES):
                ws[k].step(DT)
        var d = Int(perf_counter_ns()) - t0
        keep(ws[0].bodies[0].pos.x.v)
        best = min(best, d)
    t.add("scalar worlds, sequential", n, "world-step", best, n * FRAMES)

    var nb = (n + 7) // 8
    var b2 = Int.max
    for _ in range(REPS):
        var ws = List[DiffWorld[BatchReal[8]]]()
        for k in range(nb):
            ws.append(_world[BatchReal[8]](BatchReal[8].const(Real(k % 7) * 0.5)))
        var t0 = Int(perf_counter_ns())
        for k in range(nb):
            for _ in range(FRAMES):
                ws[k].step(DT)
        var d = Int(perf_counter_ns()) - t0
        keep(ws[0].bodies[0].pos.x.v[0])
        b2 = min(b2, d)
    t.add("BatchReal[8] lanes, sequential", n, "world-step", b2, n * FRAMES)

    var b3 = Int.max
    for _ in range(REPS):
        var ws = List[DiffWorld[BatchReal[8]]]()
        for k in range(nb):
            ws.append(_world[BatchReal[8]](BatchReal[8].const(Real(k % 7) * 0.5)))
        var t0 = Int(perf_counter_ns())
        step_worlds_parallel[8](ws, DT, FRAMES)
        var d = Int(perf_counter_ns()) - t0
        keep(ws[0].bodies[0].pos.x.v[0])
        b3 = min(b3, d)
    t.add("BatchReal[8] lanes x cores", n, "world-step", b3, n * FRAMES)


def _chain[F: SolverField](vx: List[F]) -> DiffWorld[F]:
    """NP spheres in a row on the plane, each with its own launch speed."""
    var w = DiffWorld[F]()
    _ = w.add_plane(Vec3(0, 1, 0, 0), 0)
    for i in range(len(vx)):
        _ = w.add_sphere(
            V3[F](F.const(Real(i) * 1.5), F.const(0.5), F.zero()),
            V3[F](vx[i], F.zero(), F.zero()),
            F.const(0.5),
            F.const(1),
        )
    return w^


def _loss[F: SolverField](w: DiffWorld[F]) -> F:
    var s = F.zero()
    for i in range(len(w.bodies)):
        s = s + w.bodies[i].pos.x
    return s


def _grad_rows(mut t: BenchTable, np: Int) raises:
    var base = List[Real]()
    for i in range(np):
        base.append(1 + Real(i % 5) * 0.25)

    var best = Int.max
    for _ in range(REPS):
        var t0 = Int(perf_counter_ns())
        for p in range(np):
            for sgn in range(2):
                var v = List[RealF]()
                for i in range(np):
                    var e = Real(1e-2) if i == p else Real(0)
                    v.append(RealF(base[i] + (e if sgn == 0 else -e)))
                var w = _chain[RealF](v)
                for _ in range(GFRAMES):
                    w.step(DT)
                keep(_loss(w).v)
        best = min(best, Int(perf_counter_ns()) - t0)
    t.add("central FD (2·NP rollouts)", np, "gradient", best, 1)

    var b2 = Int.max
    for _ in range(REPS):
        var t0 = Int(perf_counter_ns())
        for p in range(np):
            var v = List[DualReal]()
            for i in range(np):
                v.append(DualReal.seed(base[i]) if i == p else DualReal.const(base[i]))
            var w = _chain[DualReal](v)
            for _ in range(GFRAMES):
                w.step(DT)
            keep(_loss(w).b)
        b2 = min(b2, Int(perf_counter_ns()) - t0)
    t.add("forward DualReal (NP rollouts)", np, "gradient", b2, 1)

    var b3 = Int.max
    for _ in range(REPS):
        var t0 = Int(perf_counter_ns())
        var p0 = 0
        while p0 < np:
            var v = List[DualBatch]()
            for i in range(np):
                var lane = i - p0
                v.append(
                    DualBatch.seed(base[i], lane) if lane >= 0 and lane < 4 else DualBatch.const(base[i])
                )
            var w = _chain[DualBatch](v)
            for _ in range(GFRAMES):
                w.step(DT)
            keep(_loss(w).b[0])
            p0 += 4
        b3 = min(b3, Int(perf_counter_ns()) - t0)
    t.add("forward DualBatch (NP/4 rollouts)", np, "gradient", b3, 1)

    var b4 = Int.max
    for _ in range(REPS):
        var t0 = Int(perf_counter_ns())
        var tape = Tape()
        var v = List[RevReal]()
        for i in range(np):
            v.append(rev_seed(tape, base[i]))
        var w = _chain[RevReal](v)
        for _ in range(GFRAMES):
            w.step(DT)
        var g = tape.grad(_loss(w).idx)
        keep(g[v[0].idx])
        b4 = min(b4, Int(perf_counter_ns()) - t0)
    t.add("reverse RevReal (1 rollout + sweep)", np, "gradient", b4, 1)


def _rev_batch_rows(mut t: BenchTable):
    var b1 = Int.max
    for _ in range(REPS):
        var t0 = Int(perf_counter_ns())
        for k in range(8):
            var tape = Tape()
            var v = rev_seed(tape, Real(0.5) * Real(k))
            var w = _world[RevReal](v)
            for _ in range(FRAMES):
                w.step(DT)
            keep(tape.grad(w.bodies[0].pos.x.idx)[v.idx])
        b1 = min(b1, Int(perf_counter_ns()) - t0)
    t.add("8 x RevReal (8 rollouts + 8 sweeps)", 8, "world-gradient", b1, 8)
    var b2 = Int.max
    for _ in range(REPS):
        var t0 = Int(perf_counter_ns())
        var tape = BatchTape[8]()
        var lanes = SIMD[WorldType, 8](0)
        for k in range(8):
            lanes[k] = Real(0.5) * Real(k)
        var v = rev_batch_seed(tape, lanes)
        var w = _world[RevBatch[8]](v)
        for _ in range(FRAMES):
            w.step(DT)
        keep(tape.grad(w.bodies[0].pos.x.idx)[v.idx][7])
        b2 = min(b2, Int(perf_counter_ns()) - t0)
    t.add("RevBatch[8] (1 rollout + 1 sweep)", 8, "world-gradient", b2, 8)


comptime SHAPES = 6


def _shape_name(shape: Int) -> String:
    var names: List[String] = [
        "balls", "boxes", "capsules", "boxes on ball joints", "boxes on hinges", "boxes landing, impact_time",
    ]
    return names[shape]


def _hanging[F: SolverField](hinges: Bool, vx: F) raises -> DiffWorld[F]:
    """Four boxes under a fixed one, each held at its top by the one above."""
    comptime V = V3[F]
    var w = DiffWorld[F]()
    var above = w.add_fixed_box(V.const(Vec3(0, 0, 0, 0)), QF[F].identity(), V.const(Vec3(0.2, 0.1, 0.2, 0)))
    for i in range(4):
        var b = w.add_box(V.const(Vec3(0, -0.3 * Real(i + 1), 0, 0)), V(vx, F.zero(), F.zero()), V.const(Vec3(0.2, 0.1, 0.2, 0)), F.const(1))
        var la = V.const(Vec3(0, -0.15, 0, 0))
        var lb = V.const(Vec3(0, 0.15, 0, 0))
        if hinges:
            w.add_hinge(above, b, la, lb, Vec3(0, 0, 1, 0))
        else:
            w.add_ball_joint(above, b, la, lb)
        above = b
    return w^


def _scene[F: SolverField](shape: Int, vx: F) raises -> DiffWorld[F]:
    if shape == 3 or shape == 4:
        return _hanging[F](shape == 4, vx)
    var w = _stack[F](1 if shape == 5 else shape, vx)
    if shape == 5:
        w.impact_time = True
        for i in range(4):  # all four land, one after another
            w.bodies[i + 1].pos.y = w.bodies[i + 1].pos.y + F.const(0.01 * Real(i + 1))
    return w^


def _stack[F: SolverField](shape: Int, vx: F) -> DiffWorld[F]:
    """Four bodies on each other on a fixed box: 0 balls, 1 boxes, 2 capsules."""
    comptime V = V3[F]
    var w = DiffWorld[F]()
    _ = w.add_fixed_box(V.const(Vec3(0, -0.5, 0, 0)), QF[F].identity(), V.const(Vec3(20, 0.5, 20, 0)))
    for i in range(4):
        var at = V.const(Vec3(0, 0.1 + 0.2 * Real(i), 0, 0))
        var v = V(vx, F.zero(), F.zero())
        if shape == 0:
            _ = w.add_sphere(at, v, F.const(0.1), F.const(1))
        elif shape == 1:
            _ = w.add_box(at, v, V.const(Vec3(0.2, 0.1, 0.2, 0)), F.const(1))
        else:
            var c = w.add_capsule(at, v, F.const(0.1), F.const(0.3), F.const(1))
            var axis = Vec3(1, 0, 0, 0) if i % 2 == 0 else Vec3(0, 0, 1, 0)
            w.bodies[c].q = QF[F].const(Quat.from_axis_angle(axis, pi / 2))
    return w^


def _ns[F: SolverField](shape: Int, vx: F) raises -> Int:
    var w = _scene[F](shape, vx)
    var t0 = Int(perf_counter_ns())
    for _ in range(GFRAMES):
        w.step(DT)
    var d = Int(perf_counter_ns()) - t0
    keep(_loss(w).value())
    return d


def _mb(bytes: Int) -> String:
    return String(bytes // 1000000) + " MB"


def _shape_rows(mut t: BenchTable) raises:
    for shape in range(SHAPES):
        var name = _shape_name(shape)
        var best = Array[Int, 4](fill=Int.max)
        var nodes = 0
        var bnodes = 0
        for _ in range(REPS):
            best[0] = min(best[0], _ns(shape, RealF(0.5)))
            best[1] = min(best[1], _ns(shape, DualBatch.seed(0.5, 0)))
            var t0 = Int(perf_counter_ns())
            var tape = Tape()
            var v = rev_seed(tape, Real(0.5))
            var w = _scene[RevReal](shape, v)
            for _ in range(GFRAMES):
                w.step(DT)
            keep(tape.grad(_loss(w).idx)[v.idx])
            best[2] = min(best[2], Int(perf_counter_ns()) - t0)
            nodes = len(tape.nodes)
            t0 = Int(perf_counter_ns())
            var bt = BatchTape[8]()
            var bv = rev_batch_seed(bt, SIMD[WorldType, 8](0.5))
            var bw = _scene[RevBatch[8]](shape, bv)
            for _ in range(GFRAMES):
                bw.step(DT)
            keep(bt.grad(_loss(bw).idx)[bv.idx][7])
            bnodes = len(bt.nodes)
            best[3] = min(best[3], Int(perf_counter_ns()) - t0)
        t.add("4 " + name + ": forward RealF", 4, "world-step", best[0], GFRAMES)
        t.add("4 " + name + ": DualBatch (4 derivatives)", 4, "world-step", best[1], GFRAMES)
        t.add("4 " + name + ": RevReal, rollout + sweep, " + String(nodes // GFRAMES) + " nodes/step, " + _mb(nodes * size_of[TapeNode]()), 4, "world-step", best[2], GFRAMES)
        t.add("4 " + name + ": RevBatch[8], rollout + sweep, " + _mb(bnodes * size_of[BatchTapeNode[8]]()), 4, "world-step", best[3], GFRAMES * 8)


def main() raises:
    var t = BenchTable("Batched worlds: scalar vs SIMD lanes vs lanes x cores (30 frames, 1 sphere/world)")
    for n in [1, 8, 64, 512, 4096]:
        _layout_rows(t, n)
    t.print_report()
    print("")
    var g = BenchTable("Gradient of sum(x_final) w.r.t. NP launch speeds (10 frames, NP spheres; every sphere pair is carried, O(NP^2))")
    for np in [1, 2, 4, 8, 16]:
        _grad_rows(g, np)
    g.print_report()
    print("")
    var rb = BenchTable("Batch x reverse: 8 worlds' gradients (30 frames, 1 sphere/world, 17.84)")
    _rev_batch_rows(rb)
    rb.print_report()
    print("")
    var sh = BenchTable("What a kind of body costs: 4 bodies, 10 frames (17.84)")
    _shape_rows(sh)
    sh.print_report()
