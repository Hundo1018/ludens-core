# tier: component
"""How the reverse-mode tapes keep their nodes (ROADMAP 17.84).

A tape grows by blocks that never move, so recording does not copy what it
has, and `clear` keeps the blocks for the next recording. The numbers of the
gradients themselves are in `test_field_lanes`, `test_hvp`, `test_rev_batch`
and the solver tests; here the tapes are long enough for several blocks."""

from std.sys import size_of
from harness.runner import Suite
from geometry.vec import Real, WorldType
from geometry.field import (
    BlockList, Tape, TapeNode, DualTape, BatchTape, RevReal, RevDual, RevBatch,
    rev_seed, rev_batch_seed, hvp_seed, BLOCK, SolverField,
)


def _blocks(mut s: Suite):
    var x = BlockList[Int]()
    s.check(len(x) == 0, "a new list is empty")
    var n = 3 * BLOCK + 5
    var ok = True
    for i in range(n):
        x.append(7 * i + 1)
        # lengths at both sides of every border
        ok = ok and len(x) == i + 1
    s.check(ok, "the length counts every element")
    for i in range(n):
        ok = ok and x[i] == 7 * i + 1
    s.check(ok, String(n) + " elements in 4 blocks read back")
    var first = Int(x.blocks[0])
    var third = Int(x.blocks[2])
    x.clear()
    s.check(len(x) == 0, "clear empties it")
    for i in range(n):
        x.append(-i)
    for i in range(n):
        ok = ok and x[i] == -i
    s.check(ok, "and it fills again")
    s.check(
        Int(x.blocks[0]) == first and Int(x.blocks[2]) == third and len(x.blocks) == 4,
        "in the memory it had",
    )
    # shorter than before: nothing of the longer one shows
    x.clear()
    for i in range(BLOCK + 1):
        x.append(i)
    s.check(len(x) == BLOCK + 1 and x[BLOCK] == BLOCK and x[BLOCK - 1] == BLOCK - 1, "one more than a block")


def _chain[F: SolverField](x: F, y: F, n: Int) -> F:
    """y + n x, then times y: d/dx = n y, d/dy = 2 y + n x."""
    var a = y
    for _ in range(n):
        a = a + x
    return a * y


def _long_tapes(mut s: Suite):
    var n = 2 * BLOCK + 100
    var fn_ = Real(n)
    var t = Tape()
    for pas in range(2):
        t.clear()
        var x = rev_seed(t, 0.5)
        var y = rev_seed(t, 4)
        var r = _chain(x, y, n)
        var g = t.grad(r.idx)
        var name: String = "RevReal over 3 blocks" if pas == 0 else "RevReal after clear"
        s.check(len(t.nodes) == n + 3 and len(g) == n + 3, name + ": nodes")
        s.check(g[x.idx] == 4 * fn_ and g[y.idx] == 8 + fn_ * 0.5, name + ": gradient")
        # an output in the middle: what was recorded after it does not count
        var h = t.grad(BLOCK + 1)
        s.check(h[x.idx] == Real(BLOCK) and h[y.idx] == 1 and h[r.idx] == 0, name + ": gradient of a node next to a border")

    var dt = DualTape()
    var dx = hvp_seed(dt, 0.5, 1)
    var dy = hvp_seed(dt, 4, 0)
    var dr = _chain(dx, dy, n)
    var dg = dt.grad(dr.idx)
    s.check(dg[dx.idx].a == 4 * fn_ and dg[dy.idx].a == 8 + fn_ * 0.5, "RevDual over 3 blocks: gradient")
    s.check(dg[dx.idx].b == 0 and dg[dy.idx].b == fn_, "RevDual over 3 blocks: second derivative")

    var bt = BatchTape[4]()
    var bx = rev_batch_seed(bt, SIMD[WorldType, 4](0, 0.5, 1, 2))
    var by = rev_batch_seed(bt, SIMD[WorldType, 4](1, 2, 4, 8))
    var br = _chain(bx, by, n)
    var bg = bt.grad(br.idx)
    var ok = True
    for k in range(4):
        ok = ok and bg[bx.idx][k] == by.v[k] * fn_ and bg[by.idx][k] == 2 * by.v[k] + fn_ * bx.v[k]
    s.check(ok, "RevBatch over 3 blocks: the gradient of every lane")


def _outside(mut s: Suite):
    var t = Tape()
    s.check(len(t.grad(0)) == 0, "the gradient of an empty tape is empty")
    var x = rev_seed(t, 3)
    var g = t.grad(RevReal.const(2).idx)
    s.check(len(g) == 1 and g[x.idx] == 0, "a constant has gradient 0")


def main() raises:
    var s = Suite("tape")
    # with 32-bit world numbers; the 64-bit build has 24
    s.check(size_of[TapeNode]() == 8 + 2 * size_of[Real](), "a node is two 32-bit indices and two numbers")
    _blocks(s)
    _long_tapes(s)
    _outside(s)
    s.finish()
