# tier: component
"""The pressure equation of a box of water (`numerics/box_poisson.mojo`), in 2-D and 3-D.

ORDINARY    a product of cosines is an eigenvector of the closed box's equation, with a known eigenvalue, and one of half
            cosines of the box that is open at one end: the solver finds both.
EXTREME     boxes with odd sides and holes, faces open from 1e-4 to 1, and bodies from 8 times to 1/10,000 of the density of
            the water, some of them smaller than a cell, some in the same cells. `b` is made from a known `x` by adding the
            equation up in Float64, term by term as the module's docstring has it; the solver has to find a `b` like it.
            The preconditioner is symmetric and positive on the same boxes: conjugate gradients stall at 1e-5 otherwise.
"""
from std.math import pi, sqrt
from geometry.trig import cos
from geometry.vec import Real, Vec3, dot
from harness.runner import Suite
from numerics.box_poisson import BodyTerm, BoxPoisson


struct Dice(Copyable, Movable):
    var s: UInt64

    def __init__(out self, seed: UInt64):
        self.s = seed * 0x9E3779B97F4A7C15 + 1

    def roll(mut self) -> Float64:
        """0 to 1 (xorshift64*)."""
        self.s ^= self.s >> 12
        self.s ^= self.s << 25
        self.s ^= self.s >> 27
        return Float64((self.s * 0x2545F4914F6CDD1D) >> 11) / 9007199254740992.0

    def vec(mut self, size: Float64) -> Vec3:
        return Vec3(Real(size * (self.roll() - 0.5)), Real(size * (self.roll() - 0.5)), Real(size * (self.roll() - 0.5)), 0)


def link[D: Int](mut op: BoxPoisson[D], i: Int, j: Int, k: Int, axis: Int, w: Real):
    """The face between cell (i, j, k) and the next one along `axis`."""
    op.grids[0].w[2 * axis + 1][op.slot(i, j, k)] = w
    var to = op.slot(i + (1 if axis == 0 else 0), j + (1 if axis == 1 else 0), k + (1 if axis == 2 else 0))
    op.grids[0].w[2 * axis][to] = w


def wave(a: Float64, b: Float64, i: Int, j: Int, k: Int) -> Float64:
    """At the centre of a cell; `k` < 0 in 2-D."""
    return cos(a * (Float64(i) + 0.5)) * cos(b * (Float64(j) + 0.5)) * (cos(b * (Float64(k) + 0.5)) if k >= 0 else 1.0)


def waves[D: Int](mut s: Suite, n: Int, open_end: Bool) raises:
    """A product of cosines; with `open_end` the cells at the end of x have a face to air half a cell away."""
    var nz = n if D == 3 else 1
    var op = BoxPoisson[D](n, n, nz)
    # (m + 1/2) pi / (n + 1/2): 0 slope at one end, 0 half a cell beyond the last face at the other
    var a = 1.5 * pi / (Float64(n) + 0.5) if open_end else 2 * pi / Float64(n)
    var b = pi / Float64(n)
    var value = 2 - 2 * cos(a) + 2 - 2 * cos(b)
    if D == 3:
        value += 2 - 2 * cos(b)
    for k in range(nz):
        for j in range(n):
            for i in range(n):
                if i + 1 < n:
                    link(op, i, j, k, 0, 1)
                elif open_end:
                    op.grids[0].leak[op.slot(i, j, k)] = 1
                if j + 1 < n:
                    link(op, i, j, k, 1, 1)
                if k + 1 < nz:
                    link(op, i, j, k, 2, 1)
                var x = wave(a, b, i, j, k if D == 3 else -1)
                op.rhs[op.slot(i, j, k)] = Real(value * x)
    op.finish()
    var r = op.solve(1e-6, 100)
    var worst = Float64(0)
    var mean = Float64(0)
    for k in range(nz):
        for j in range(n):
            for i in range(n):
                mean += Float64(op.x[op.slot(i, j, k)]) / Float64(n * n * nz)
    for k in range(nz):
        for j in range(n):
            for i in range(n):
                var x = wave(a, b, i, j, k if D == 3 else -1)
                worst = max(worst, abs(Float64(op.x[op.slot(i, j, k)]) - (0.0 if open_end else mean) - x))
    print(String(D, "-D"), n, "cells a side,", "open end" if open_end else "closed", " iters", r.iters, " worst error", worst)
    s.check(r.converged and r.iters <= 12 and worst < 1e-4, String(D, "-D, ", n, " a side: the cosines come back, in 12 iterations or fewer"))


struct Box[D: Int](Movable):
    """A random box and what it was made of."""

    var op: BoxPoisson[Self.D]
    var on: List[Int]  # slots of the cells with a face or a leak
    var want: List[Float64]  # x, by slot
    var size: Float64  # |b|

    def __init__(out self, seed: UInt64, heavy: Float64):
        """`heavy`: what the bodies weigh, over the water they push away."""
        var dice = Dice(seed)
        var nx = 5 + Int(dice.roll() * 9)
        var ny = 5 + Int(dice.roll() * 9)
        var nz = 5 + Int(dice.roll() * 9) if Self.D == 3 else 1
        self.op = BoxPoisson[Self.D](nx, ny, nz)
        self.on = List[Int]()
        self.want = List[Float64](length=len(self.op.rhs), fill=0)
        self.size = 0
        var level = 1 + Int(dice.roll() * Float64(ny - 1))
        var wet = List[Bool]()
        for _ in range(nx * ny * nz):
            wet.append(dice.roll() > 0.12)
        for k in range(nz):
            for j in range(level):
                for i in range(nx):
                    if not wet[(k * ny + j) * nx + i]:
                        continue
                    for a in range(Self.D):
                        var to = (k * ny + j) * nx + i + (1 if a == 0 else (nx if a == 1 else nx * ny))
                        if (i if a == 0 else (j if a == 1 else k)) + 1 >= (nx if a == 0 else (level if a == 1 else nz)) or not wet[to]:
                            continue
                        var open = Real(1) if dice.roll() < 0.6 else Real(10.0 ** (-4 * dice.roll()))
                        link(self.op, i, j, k, a, open)
                    if j + 1 == level:
                        self.op.grids[0].leak[self.op.slot(i, j, k)] = Real(1 + 9 * dice.roll())
        for k in range(nz):
            for j in range(level):
                for i in range(nx):
                    if self.op.grids[0].linked(self.op.slot(i, j, k)):
                        self.on.append(self.op.slot(i, j, k))
        for b in range(4):
            # its cells follow each other in the list: 1 to 40 of them, and body 1 begins where body 0 does
            var cells = min([1, 40, 2, 20][b], len(self.on))
            var m = Real(1 / (heavy * Float64(cells)))
            var c = BodyTerm(m, Vec3(6 * m, 0, 0, 0), Vec3(0, 6 * m, 0, 0), Vec3(0, 0, 6 * m, 0))
            var first = Int(dice.roll() * Float64(len(self.on) - cells)) if b > 1 else 0
            for e in range(cells):
                c.rows.append(self.on[first + e])
                var f = dice.vec(2)
                var t = dice.vec(1)
                c.rows.add(e, f if Self.D == 3 else Vec3(f[0], f[1], 0, 0), t if Self.D == 3 else Vec3(0, 0, t[2], 0))
            self.op.bodies.append(c^)
        for q in self.on:
            self.want[q] = 10 * dice.roll()
        var made = self.times(self.want)
        for q in self.on:
            self.op.rhs[q] = Real(made[q])
            self.size += made[q] * made[q]
        self.size = sqrt(self.size)
        self.op.finish()

    def times(self, x: List[Float64]) -> List[Float64]:
        """A x in Float64."""
        var out = List[Float64](length=len(x), fill=0)
        ref g = self.op.grids[0]
        for q in self.on:
            out[q] = Float64(g.leak[q]) * x[q]
            for s in range(2 * Self.D):
                if g.w[s][q] > 0:
                    out[q] += Float64(g.w[s][q]) * (x[q] - x[g.beside(q, s)])
        for b in range(len(self.op.bodies)):
            ref c = self.op.bodies[b]
            var f = SIMD[DType.float64, 4](0)
            var t = SIMD[DType.float64, 4](0)
            for e in range(c.rows.n):
                f += c.rows.get(e)[0].cast[DType.float64]() * x[c.rows.at[e]]
                t += c.rows.get(e)[1].cast[DType.float64]() * x[c.rows.at[e]]
            f *= Float64(c.minv)
            t *= SIMD[DType.float64, 4](Float64(c.ix[0]), Float64(c.iy[1]), Float64(c.iz[2]), 0)
            for e in range(c.rows.n):
                var v = c.rows.get(e)
                out[c.rows.at[e]] += (f * v[0].cast[DType.float64]()).reduce_add() + (t * v[1].cast[DType.float64]()).reduce_add()
        return out^


def boxes[D: Int](mut s: Suite) raises:
    for heavy in [8.0, 1.0, 0.01, 0.0001]:
        var most = 0
        var worst = Float64(0)
        var all = True
        for seed in range(40):
            var b = Box[D](UInt64(seed + 1), heavy)
            var r = b.op.solve(1e-6, 300)
            all = all and r.converged
            most = max(most, r.iters)
            var got = List[Float64]()
            for v in b.op.x:
                got.append(Float64(v))
            var left = b.times(got)
            var sum = Float64(0)
            for q in b.on:
                var e = left[q] - Float64(b.op.rhs[q])
                sum += e * e
            worst = max(worst, sqrt(sum) / b.size)
        print(String(D, "-D"), "bodies", heavy, " most iters", most, " worst residual in Float64", worst)
        s.check(all and worst < 2e-5, String(D, "-D, bodies of ", heavy, " times the density: 40 boxes solved"))


def symmetric[D: Int](mut s: Suite) raises:
    var worst = Float64(0)
    var least = Float64(1)
    for seed in range(40):
        var b = Box[D](UInt64(seed + 1), 0.5)
        var dice = Dice(UInt64(seed + 100))
        var u = List[Real](length=len(b.op.r), fill=0)
        var v = List[Real](length=len(b.op.r), fill=0)
        for q in b.on:
            u[q] = Real(dice.roll() - 0.5)
            v[q] = Real(dice.roll() - 0.5)
        b.op.r = u.copy()
        var uu = b.op.precondition()
        var uv = Float64(0)
        for q in b.on:
            uv += Float64(b.op.grids[0].x[q]) * Float64(v[q])
        b.op.r = v.copy()
        var vv = b.op.precondition()
        var vu = Float64(0)
        for q in b.on:
            vu += Float64(b.op.grids[0].x[q]) * Float64(u[q])
        worst = max(worst, abs(uv - vu) / sqrt(abs(uu * vv)))
        least = min(least, min(uu, vv))
    print(String(D, "-D"), "preconditioner: u . M v and v . M u differ by", worst, " least u . M u", least)
    s.check(worst < 1e-4 and least > 0, String(D, "-D, the preconditioner is symmetric and positive"))


def main() raises:
    var s = Suite("box_poisson")
    for n in [8, 21, 64]:
        waves[2](s, n, False)
        waves[2](s, n, True)
    for n in [8, 21, 32]:
        waves[3](s, n, False)
        waves[3](s, n, True)
    boxes[2](s)
    boxes[3](s)
    symmetric[2](s)
    symmetric[3](s)
    s.finish()
