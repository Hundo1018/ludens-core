# tier: integration
"""Many worlds of boxes at once (ROADMAP 17.84, checks 5 and 6): lane k of a batch is world k alone, primal and gradient,
although every world touches with other features and at other times; a world that is not a number, or whose numbers overflow
float32, stays alone."""

from std.math import inf, isfinite, nan
from harness.runner import Suite
from geometry.vec import Real, Vec3, WorldType, normalize
from geometry.quat import Quat
from geometry.field import BatchTape, RevBatch, RevReal, SolverField, Tape, rev_batch_seed, rev_seed
from geometry.field3 import QF, V3
from physics.diffsolver import DiffWorld

comptime DT: Real = 1.0 / 60
comptime W = 8
comptime FRAMES = 30


def _run[F: SolverField](turn: List[Quat], mu: F, v: F, height: F, mut counts: List[List[Int]]) -> List[F]:
    """A tilted box and a capsule fall on a box that stands on the floor; the pose after `FRAMES`."""
    comptime V = V3[F]
    var w = DiffWorld[F]()
    w.iters = 2
    w.mu = mu
    var zero = F.zero()
    var q = QF[F](F.lanes([a.x for a in turn]), F.lanes([a.y for a in turn]), F.lanes([a.z for a in turn]), F.lanes([a.w for a in turn]))
    _ = w.add_fixed_box(V.const(Vec3(0, -0.5, 0, 0)), QF[F].identity(), V.const(Vec3(20, 0.5, 20, 0)))
    _ = w.add_box(V.const(Vec3(0, 0.2, 0, 0)), V.zero(), V.const(Vec3(0.4, 0.2, 0.4, 0)), F.const(3))
    var i = w.add_box(V(zero, height, zero), V(v, zero, zero), V.const(Vec3(0.2, 0.15, 0.25, 0)), F.const(1))
    w.bodies[i].q = q
    var c = w.add_capsule(V(F.const(0.1), height + F.const(0.5), zero), V.zero(), F.const(0.08), F.const(0.15), F.const(0.5))
    w.bodies[c].q = q
    for _ in range(FRAMES):
        w.step(DT)
        var row = List[Int](length=F.LANES, fill=0)
        for p in w.patches:
            for k in range(F.LANES):
                row[k] = row[k] + p.count[k]
        counts.append(row^)
    ref b = w.bodies[i]
    ref d = w.bodies[c]
    return [b.pos.x, b.pos.y, b.pos.z, b.q.x, b.q.y, b.q.z, b.q.w, d.pos.x, d.pos.y, d.pos.z, b.pos.x + d.pos.y + b.q.z]


def _bits(a: Real, b: Real) -> Bool:
    """The same number, or both none."""
    return a == b or (not isfinite(a) and not isfinite(b))


def _check(mut s: Suite, name: String, turn: List[Quat], mu: List[Real], v: List[Real], height: List[Real], broken: Int) raises:
    comptime R = RevBatch[W]
    comptime S = SIMD[WorldType, W]
    var t = BatchTape[W]()
    var sm = S(0)
    var sv = S(0)
    var sh = S(0)
    for k in range(W):
        sm[k] = mu[k]
        sv[k] = v[k]
        sh[k] = height[k]
    var bm = rev_batch_seed(t, sm)
    var bv = rev_batch_seed(t, sv)
    var bh = rev_batch_seed(t, sh)
    var counts = List[List[Int]]()
    var out = _run[R](turn, bm, bv, bh, counts)
    var g = t.grad(out[len(out) - 1].idx)
    var primal = 0
    var worst = Real(0)
    var other = 0  # frames at which this world has another number of points than world 0
    var finite = 0
    for k in range(W):
        var one = Tape()
        var om = rev_seed(one, mu[k])
        var ov = rev_seed(one, v[k])
        var oh = rev_seed(one, height[k])
        var c1 = List[List[Int]]()
        var alone = _run[RevReal]([turn[k]], om, ov, oh, c1)
        for i in range(len(alone)):
            if not _bits(alone[i].v, out[i].v[k]):
                primal += 1
        for f in range(FRAMES):
            if c1[f][0] != counts[f][k]:
                primal += 1
            if counts[f][k] != counts[f][0]:
                other += 1
        if k == broken:
            s.check(not isfinite(out[0].v[k]) or abs(out[0].v[k]) > 1e10, name + ": the broken world is not repaired")
            continue
        var a = one.grad(alone[len(alone) - 1].idx)
        var want: List[Real] = [a[om.idx], a[ov.idx], a[oh.idx]]
        var got: List[Real] = [g[bm.idx][k], g[bv.idx][k], g[bh.idx][k]]
        var size = Real(1e-3)
        for i in range(3):
            size = max(size, abs(want[i]))
        var ok = True
        for i in range(3):
            if not isfinite(got[i]) or not isfinite(want[i]):
                ok = False
            else:
                worst = max(worst, abs(got[i] - want[i]) / size)
        if ok:
            finite += 1
    print("  ", name, ": numbers that differ", primal, "| largest relative difference of a gradient", worst, "| frames with another number of points than world 0:", other, "| nodes", len(t.nodes))
    s.eqi(primal, 0, name + ": every lane is its world, bit for bit")
    s.eqi(finite, W - (1 if broken >= 0 else 0), name + ": every sound world has a gradient")
    s.check(worst < 1e-4, name + ": and it is the one of the world alone")
    s.check(other > 20, name + ": the worlds do touch differently")


def main() raises:
    var s = Suite("diff_boxes_batch")
    var turn = List[Quat]()
    var mu = List[Real]()
    var v = List[Real]()
    var height = List[Real]()
    for k in range(W):
        turn.append(Quat.from_axis_angle(normalize(Vec3(1, 0.3 * Real(k), 0.5 - 0.2 * Real(k), 0)), 0.25 * Real(k)))
        mu.append(0.2 + 0.08 * Real(k))
        v.append(0.3 * Real(k) - 0.5)
        height.append(0.65 + 0.05 * Real(k))
    _check(s, "eight worlds", turn, mu, v, height, -1)
    var sick = height.copy()
    sick[3] = nan[WorldType]()
    _check(s, "one is not a number", turn, mu, v, sick, 3)
    var fast = v.copy()
    fast[5] = 3e19  # its square is beyond float32
    _check(s, "one overflows", turn, mu, fast, height, 5)
    s.finish()
