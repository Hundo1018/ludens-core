# tier: component
"""Per-lane access of the solver scalars (ROADMAP 17.84): the contact features of a box pair differ from world to world, so
a differentiable box contact reads each lane's value, and picks a different operand in each lane."""

from std.math import isfinite, nan
from harness.runner import Suite
from geometry.vec import Real, WorldType
from geometry.field import (
    BatchReal, BatchTape, DualBatch, DualReal, DualTape, RealF, RevBatch, RevDual, RevReal, SolverField, Tape,
    hvp_seed, rev_batch_seed, rev_seed,
)


def _square_of_pick[F: SolverField](xs: List[F], idx: List[Int]) -> F:
    """xs[idx]^2 + 3 xs[0]."""
    var p = F.pick(xs, idx)
    return p * p + F.const(3) * xs[0]


def main() raises:
    var s = Suite("field_lanes")

    s.eqi(RealF.LANES, 1, "one lane for a plain scalar")
    s.eqi(BatchReal[8].LANES, 8, "W lanes for a batch")
    s.eqi(RevBatch[4].LANES, 4, "W lanes for a reverse batch")

    var plain = _square_of_pick([RealF(2), RealF(5), RealF(7)], [1])
    s.almost(Float64(plain.v), 31, "RealF: the picked one", tol=0)
    s.almost(Float64(RealF(2.5).lane(0)), 2.5, "RealF: its lane", tol=0)
    s.almost(Float64(RealF.lanes([4]).v), 4, "RealF: from lanes", tol=0)

    var fwd = _square_of_pick([DualReal(2, 1), DualReal(5, 10), DualReal(7, 100)], [2])
    s.almost(Float64(fwd.a), 55, "DualReal: value", tol=0)
    s.almost(Float64(fwd.b), 2 * 7 * 100 + 3, "DualReal: the picked one's derivative", tol=0)

    var four = _square_of_pick([DualBatch.seed(2, 0), DualBatch.seed(5, 1), DualBatch.seed(7, 2)], [1])
    s.check(four.b[0] == 3 and four.b[1] == 10 and four.b[2] == 0, "DualBatch: one derivative per direction")

    var t = Tape()
    var a = rev_seed(t, 2)
    var b = rev_seed(t, 5)
    var r = _square_of_pick([a, b, RevReal.const(7)], [1])
    var g = t.grad(r.idx)
    s.check(r.v == 31 and g[a.idx] == 3 and g[b.idx] == 10, "RevReal: value and gradient")

    var dt = DualTape()
    var da = hvp_seed(dt, 2, 1)
    var db = hvp_seed(dt, 5, 1)
    var dr = _square_of_pick([da, db], [1])
    var dg = dt.grad(dr.idx)
    s.check(dg[db.idx].a == 10 and dg[db.idx].b == 2, "RevDual: gradient and second derivative")

    # A batch: every lane its own operand, one world is not a number.
    comptime V = SIMD[WorldType, 4]
    var bad = V(1, 2, nan[WorldType](), 4)
    var idx: List[Int] = [1, 0, 2, 2]
    var bx: List[BatchReal[4]] = [BatchReal[4](bad), BatchReal[4](V(10, 20, 30, 40)), BatchReal[4](V(100, 200, 300, 400))]
    var p = BatchReal[4].pick(bx, idx)
    s.check(p.v[0] == 10 and p.v[1] == 2 and p.v[2] == 300 and p.v[3] == 400, "BatchReal: each lane picks its own")
    s.almost(Float64(p.lane(3)), 400, "BatchReal: a lane's value", tol=0)
    var from_lanes = BatchReal[4].lanes([1, 2, 3, 4])
    s.check(from_lanes.v[0] == 1 and from_lanes.v[3] == 4, "BatchReal: from lanes")

    var bt = BatchTape[4]()
    var ba = rev_batch_seed(bt, bad)
    var bb = rev_batch_seed(bt, V(10, 20, 30, 40))
    var bc = RevBatch[4].const(7)
    var br = RevBatch[4].pick([ba, bb, bc], idx)
    var sq = br * br
    var bg = bt.grad(sq.idx)
    s.check(sq.v[0] == 100 and sq.v[1] == 4 and sq.v[2] == 49 and sq.v[3] == 49, "RevBatch: values, the bad one is not picked")
    s.check(bg[bb.idx][0] == 20 and bg[bb.idx][1] == 0 and bg[ba.idx][1] == 4, "RevBatch: the gradient goes to the one each lane picked")
    s.check(bg[ba.idx][0] == 0 and bg[ba.idx][2] == 0 and bg[ba.idx][3] == 0, "RevBatch: and to no other")
    var none = RevBatch[4].pick([bc, RevBatch[4].const(9)], [0, 1, 0, 1])
    s.check(none.idx < 0 and none.v[0] == 7 and none.v[1] == 9, "RevBatch: constants stay off the tape")
    s.finish()
