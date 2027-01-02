"""The pressure equation of water in a box of cells, D = 2 or 3, solved by conjugate gradients with one multigrid cycle as
preconditioner (ROADMAP 17.97; McAdams, Sifakis & Teran 2010, "A parallel multigrid Poisson solver for fluids simulation
on large grids"; Aanjaneya 2018, "An efficient solver for two-way coupling rigid bodies with incompressible flow").

    sum_s w_s (x_c - x_s) + leak_c x_c + sum_b [J_b^T M_b J_b x]_c = b_c        for every cell c that is in the equation

`w_s` is the weight of the face to the neighbour on side s, `leak` the weight of the faces beyond which x is 0 (a water
surface), and J_b the force and torque that x puts on rigid body b, M_b its inverse mass: rank 6 a body.

Layout. Cells are kept by colour, those with i + j + k even first, so a red-black sweep reads one half and writes the other,
4 cells at a time. Cell i of a row is number i // 2 of its colour; its neighbours in y and z have the same number, those in
x that number or the one beside it. Cells that are not in the equation have weights and `inv` 0 and need no test.

One cycle for the faces alone, symmetric as conjugate gradients need it:
  * A red-black Gauss-Seidel sweep, the residual to the next grid, its cycle, back, and a black-red sweep.
  * The next grid has cells twice as wide. The weight of a face is half the sum of the faces it covers (their area, over
    twice the distance), `LEAK` times that sum for the leaks, which end nearer than the next cell's centre.
  * Between grids values are interpolated linearly per axis, weights 3/4 and 1/4, and collected by the transpose of that. At
    a wall of the box a cell keeps the whole weight: giving 1/4 to nothing takes twice the iterations.

The bodies (balancing methods of domain decomposition, Mandel 1993, with the bodies as the domains). What a body adds to the
equation grows without limit as it gets lighter, and a sweep cannot bring that down: with the bodies inside the cycle, water
with a box of 1/1000 of its density was not solved at all. So each body gets the 6 vectors C = D^-1 J^T, D the faces'
diagonal, which is how the pressure round it answers to a push. With Q = C (C^T A C)^-1 C^T, one step of the preconditioner is

    x += Q (b - A x) for every body in turn, x += cycle(b - A x), x += Q (b - A x) for every body, last one first

symmetric again. After Q nothing is left of the error that C can take away, however light the body: 8 to 11 iterations from
the water's own density down to 1/10,000 of it. A C has what bodies that share a cell do to each other; leaving that out
takes 11 iterations for 6 where they lie close together.
"""

from std.math import sqrt
from geometry.vec import Real, Vec3, dot
from .cg import CgResult, KrylovSystem, conjugate_gradients

comptime W = 4
comptime V = SIMD[Real.dtype, W]


@always_inline
def _get(of: List[Real], q: Int) -> V:
    debug_assert(q >= 0 and q + W <= len(of), "BoxPoisson: read outside the grid")
    return of.unsafe_ptr().unsafe_load[width=W](q)


@always_inline
def _put[n: SIMDLength, //](mut to: List[Real], q: Int, v: SIMD[Real.dtype, n]):
    debug_assert(q >= 0 and q + Int(n) <= len(to), "BoxPoisson: write outside the grid")
    to.unsafe_ptr().unsafe_store(q, v)


@always_inline
def _add(mut to: List[Real], q: Int, v: V):
    _put(to, q, _get(to, q) + v)


comptime Wrench = Tuple[Vec3, Vec3]  # a force and a torque


struct WrenchRows(Copyable, Movable):
    """A force and a torque for each of a list of cells: the sparse 6-column matrix J^T, or one like it. Kept 4 cells at a
    time, all their f.x, then f.y, to t.z; the cells that fill up the last 4 are slot 0, which no grid uses, with zeros."""

    var at: List[Int]
    var c: List[Real]
    var n: Int

    def __init__(out self):
        self.at = List[Int]()
        self.c = List[Real]()
        self.n = 0

    def reserve(mut self, cells: Int):
        self.at.reserve(cells + W)
        self.c.reserve(6 * (cells + W))

    def append(mut self, q: Int):
        """Cell `q`, with zeros."""
        if self.n % W == 0:
            for _ in range(W):
                self.at.append(0)
            for _ in range(6 * W):
                self.c.append(0)
        self.at[self.n] = q
        self.n += 1

    @always_inline
    def add(mut self, e: Int, f: Vec3, t: Vec3):
        """To the `e`-th cell."""
        debug_assert(e >= 0 and e < self.n, "WrenchRows: no such cell")
        var p = self.c.unsafe_ptr().unsafe_offset(e // W * 6 * W + e % W)
        for a in range(3):
            p.unsafe_offset(a * W)[] += f[a]
            p.unsafe_offset((a + 3) * W)[] += t[a]

    @always_inline
    def get(self, e: Int) -> Wrench:
        debug_assert(e >= 0 and e < self.n, "WrenchRows: no such cell")
        var p = self.c.unsafe_ptr().unsafe_offset(e // W * 6 * W + e % W)
        return (
            Vec3(p[], p.unsafe_offset(W)[], p.unsafe_offset(2 * W)[], 0),
            Vec3(p.unsafe_offset(3 * W)[], p.unsafe_offset(4 * W)[], p.unsafe_offset(5 * W)[], 0),
        )

    def gather(self, x: List[Real]) -> Wrench:
        """Each row times its cell of `x`, added up."""
        var sum = Array[V, 6](fill=V(0))
        for e in range(0, self.n, W):
            var v = V(0)
            comptime for k in range(W):
                v[k] = x.unsafe_ptr().unsafe_offset(self._cell(e + k, len(x)))[]
            comptime for a in range(6):
                sum[a] += _get(self.c, 6 * e + a * W) * v
        return (
            Vec3(sum[0].reduce_add(), sum[1].reduce_add(), sum[2].reduce_add(), 0),
            Vec3(sum[3].reduce_add(), sum[4].reduce_add(), sum[5].reduce_add(), 0),
        )

    def scatter(self, by: Wrench, mut to: List[Real]):
        """Each row times `by` added to its cell."""
        for e in range(0, self.n, W):
            var v = V(0)
            comptime for a in range(3):
                v += _get(self.c, 6 * e + a * W) * by[0][a] + _get(self.c, 6 * e + (a + 3) * W) * by[1][a]
            comptime for k in range(W):
                to.unsafe_ptr().unsafe_offset(self._cell(e + k, len(to)))[] += v[k]

    @always_inline
    def _cell(self, e: Int, slots: Int) -> Int:
        var q = self.at.unsafe_get(e)
        debug_assert(q >= 0 and q < slots, "WrenchRows: a cell outside the grid")
        return q


struct BodyTerm(Copyable, Movable):
    """J of one body, a row per cell it touches, and its inverse mass and inertia."""

    var rows: WrenchRows
    var minv: Real
    var ix: Vec3
    var iy: Vec3
    var iz: Vec3

    def __init__(out self, minv: Real, ix: Vec3, iy: Vec3, iz: Vec3):
        self.rows = WrenchRows()
        self.minv = minv
        self.ix = ix
        self.iy = iy
        self.iz = iz

    def moves(self) -> Bool:
        """Whether the pressure can move it at all."""
        return self.rows.n > 0 and (self.minv > 0 or dot(self.ix, self.ix) + dot(self.iy, self.iy) + dot(self.iz, self.iz) > 0)

    def answer(self, v: Wrench) -> Wrench:
        return (v[0] * self.minv, Vec3(dot(self.ix, v[1]), dot(self.iy, v[1]), dot(self.iz, v[1]), 0))


struct _Six(Copyable, Movable):
    """A 6 x 6 matrix between wrenches, in blocks of 3 rows: force of force, force of torque, torque of force, torque of
    torque."""

    var r: List[Vec3]

    def __init__(out self):
        self.r = List[Vec3](length=12, fill=Vec3(0))

    def get(self, k: Int, j: Int) -> Real:
        return self.r[k % 3 + 6 * (k // 3) + 3 * (j // 3)][j % 3]

    def put(mut self, k: Int, j: Int, v: Real):
        self.r[k % 3 + 6 * (k // 3) + 3 * (j // 3)][j % 3] = v

    def row(self, k: Int) -> Wrench:
        var at = k % 3 + 6 * (k // 3)
        return (self.r[at], self.r[at + 3])

    def add(mut self, a: Wrench, b: Wrench):
        """The column `a` times the row `b`."""
        for k in range(3):
            self.r[k] += b[0] * a[0][k]
            self.r[k + 3] += b[1] * a[0][k]
            self.r[k + 6] += b[0] * a[1][k]
            self.r[k + 9] += b[1] * a[1][k]

    def times(self, v: Wrench) -> Wrench:
        ref r = self.r
        return (
            Vec3(dot(r[0], v[0]) + dot(r[3], v[1]), dot(r[1], v[0]) + dot(r[4], v[1]), dot(r[2], v[0]) + dot(r[5], v[1]), 0),
            Vec3(dot(r[6], v[0]) + dot(r[9], v[1]), dot(r[7], v[0]) + dot(r[10], v[1]), dot(r[8], v[0]) + dot(r[11], v[1]), 0),
        )

    def turned(self, v: Wrench) -> Wrench:
        """The transpose times `v`."""
        var f = Vec3(0)
        var t = Vec3(0)
        for a in range(3):
            f += self.r[a] * v[0][a] + self.r[a + 6] * v[1][a]
            t += self.r[a + 3] * v[0][a] + self.r[a + 9] * v[1][a]
        return (f, t)


struct _Touch(Movable):
    """Which bodies touch a cell: a chain of entries per cell."""

    var first: List[Int]  # per slot, -1 for none
    var next: List[Int]
    var body: List[Int]
    var row: List[Int]

    def __init__(out self, slots: Int, bodies: List[BodyTerm]):
        self.first = List[Int](length=slots, fill=-1)
        self.next = List[Int]()
        self.body = List[Int]()
        self.row = List[Int]()
        for b in range(len(bodies)):
            if not bodies[b].moves():
                continue
            for e in range(bodies[b].rows.n):
                self.next.append(self.first[bodies[b].rows.at[e]])
                self.first[bodies[b].rows.at[e]] = len(self.next) - 1
                self.body.append(b)
                self.row.append(e)


struct _Push(Movable):
    """One body's 6 vectors C = D^-1 J^T with what A makes of them, and E^-1."""

    var c: WrenchRows
    var ac: WrenchRows  # the faces' and its own part of A C, on the cells of C and those beside them
    var on: List[Int]  # the other bodies that share a cell with it
    var by: List[_Six]  # M J C of each
    var back: _Six  # E^-1

    def __init__[D: Int](out self, b: Int, bodies: List[BodyTerm], g: _Grid[D], touch: _Touch, mut here: List[Int]):
        """`here` is -1 for every slot, and is so again after."""
        ref j = bodies[b].rows
        self.c = WrenchRows()
        self.ac = j.copy()  # D C = J^T
        self.on = List[Int]()
        self.by = List[_Six]()
        self.back = _Six()
        self.c.reserve(j.n)
        self.ac.reserve(4 * j.n)
        for e in range(j.n):
            var q = j.at[e]
            var v = j.get(e)
            here[q] = e
            self.c.append(q)
            self.c.add(e, v[0] * g.inv[q], v[1] * g.inv[q])
        for e in range(j.n):
            var q = j.at[e]
            var v = self.c.get(e)
            var near = g.around(q)
            for s in range(2 * D):
                var w = g.w[s][q]
                if w == 0:
                    continue
                var to = near[s]
                if here[to] < 0:
                    here[to] = self.ac.n
                    self.ac.append(to)
                self.ac.add(here[to], v[0] * -w, v[1] * -w)
        for e in range(self.ac.n):
            here[self.ac.at[e]] = -1
        var push = _Six()  # E = C^T A C
        var own = _Six()  # J C
        for e in range(j.n):
            var v = self.c.get(e)
            push.add(v, self.ac.get(e))
            own.add(j.get(e), v)
            var t = touch.first[j.at[e]]
            while t >= 0:
                var o = touch.body[t]
                if o != b:
                    var n = 0
                    while n < len(self.on) and self.on[n] != o:
                        n += 1
                    if n == len(self.on):
                        self.on.append(o)
                        self.by.append(_Six())
                    self.by[n].add(bodies[o].rows.get(touch.row[t]), v)
                t = touch.next[t]
        for n in range(len(self.on)):
            self.by[n] = Self._answered(self.by[n], bodies[self.on[n]], push)
        own = Self._answered(own, bodies[b], push)
        for e in range(j.n):
            var v = own.turned(j.get(e))
            self.ac.add(e, v[0], v[1])
        var m = List[Float64](length=36, fill=0)
        for k in range(36):
            m[k] = Float64(push.get(k // 6, k % 6))
        _invert(m, 6)
        for k in range(36):
            self.back.put(k // 6, k % 6, Real(m[k]))

    @staticmethod
    def _answered(jc: _Six, body: BodyTerm, mut push: _Six) -> _Six:
        """M J C of a body from its J C; (J C)^T M J C added to `push`."""
        var out = _Six()
        for a in range(3):
            out.r[a] = jc.r[a] * body.minv
            out.r[a + 3] = jc.r[a + 3] * body.minv
            var i = body.ix if a == 0 else (body.iy if a == 1 else body.iz)
            out.r[a + 6] = jc.r[6] * i[0] + jc.r[7] * i[1] + jc.r[8] * i[2]
            out.r[a + 9] = jc.r[9] * i[0] + jc.r[10] * i[1] + jc.r[11] * i[2]
        for k in range(6):
            push.add(jc.row(k), out.row(k))
        return out^


def _invert(mut m: List[Float64], n: Int):
    """A symmetric matrix with no negative eigenvalue, inverted in place by Gauss-Jordan sweeps, the row with most of its
    diagonal left first. Rows with less than `DEPENDS` left are given by the others (a body cannot move along z in 2-D, and
    one smaller than a cell touches fewer than 6) and get zeros: what is left of them is rounding, and its inverse would be
    anything."""
    comptime DEPENDS = 1e-3
    var done = List[Bool](length=n, fill=False)
    var first = List[Float64]()
    for k in range(n):
        first.append(m[n * k + k])
    for a in range(n):
        for b in range(a):  # its two halves were rounded apart
            m[n * a + b] = 0.5 * (m[n * a + b] + m[n * b + a])
            m[n * b + a] = m[n * a + b]
    for _ in range(n):
        var k = -1
        var most = DEPENDS
        for q in range(n):
            if not done[q] and first[q] > 0 and m[n * q + q] / first[q] > most:
                most = m[n * q + q] / first[q]
                k = q
        if k < 0:
            break
        done[k] = True
        var d = m[n * k + k]
        for a in range(n):
            if a == k:
                continue
            var f = m[n * a + k] / d
            for b in range(n):
                if b != k:
                    m[n * a + b] -= f * m[n * k + b]
        for a in range(n):
            if a != k:
                m[n * a + k] /= d
                m[n * k + a] /= d
        m[n * k + k] = -1 / d
    for a in range(n):
        for b in range(n):
            m[n * a + b] = -m[n * a + b] if done[a] and done[b] else 0


struct _Grid[D: Int](Movable):
    var nx: Int
    var ny: Int
    var nz: Int
    var row: Int  # slots from one row of a colour to the next
    var half: Int  # slots from one colour to the other
    var pad: Int  # slots before the first row: a plane, so that every neighbour can be read
    var w: List[List[Real]]  # per side: -x, +x, -y, +y, -z, +z
    var leak: List[Real]
    var diag: List[Real]
    var inv: List[Real]  # 1 / diag, or 0
    var x: List[Real]
    var b: List[Real]
    var live: List[Int]  # rows with a cell in the equation
    var j: List[Int]  # per row
    var k: List[Int]
    var odd: List[Int]  # parity of j + k

    def __init__(out self, nx: Int, ny: Int, nz: Int):
        self.nx = nx
        self.ny = ny
        self.nz = nz
        self.row = ((nx + 1) // 2 + W - 1) // W * W
        self.pad = self.row * (ny if Self.D == 3 else 1) + W
        self.half = self.row * ny * nz + 2 * self.pad
        self.w = List[List[Real]]()
        for _ in range(2 * Self.D):
            self.w.append(List[Real](length=2 * self.half, fill=0))
        self.leak = List[Real](length=2 * self.half, fill=0)
        self.diag = List[Real](length=2 * self.half, fill=0)
        self.inv = List[Real](length=2 * self.half, fill=0)
        self.x = List[Real](length=2 * self.half, fill=0)
        self.b = List[Real](length=2 * self.half, fill=0)
        self.live = List[Int]()
        self.j = List[Int](capacity=ny * nz)
        self.k = List[Int](capacity=ny * nz)
        self.odd = List[Int](capacity=ny * nz)
        for r in range(ny * nz):
            self.j.append(r % ny)
            self.k.append(r // ny)
            self.odd.append((r % ny + r // ny) & 1)

    def slot(self, i: Int, j: Int, k: Int) -> Int:
        return ((i + j + k) & 1) * self.half + self.pad + (k * self.ny + j) * self.row + (i >> 1)

    def linked(self, q: Int) -> Bool:
        """Whether the cell of slot `q` has a neighbour in the equation, or a leak."""
        var any = self.leak[q] > 0
        for s in range(2 * Self.D):
            any = any or self.w[s][q] > 0
        return any

    def around(self, q: Int) -> Array[Int, 6]:
        """The slots of the neighbours of slot `q`, by side; in 2-D the last two are not cells."""
        var black = q >= self.half
        var r = ((q - self.half if black else q) - self.pad) // self.row
        var ot = q - self.half if black else q + self.half
        var x = ot + (1 - self.odd[r] if black else self.odd[r])
        var up = self.row * self.ny
        return [x - 1, x, ot - self.row, ot + self.row, ot - up, ot + up]

    def beside(self, q: Int, s: Int) -> Int:
        """The slot of the neighbour on side `s`."""
        return self.around(q)[s]

    def ready(mut self):
        """The diagonal, once the weights are in."""
        self.live.clear()
        for r in range(self.ny * self.nz):
            var any = V(0)
            for c in range(2):
                var q = c * self.half + self.pad + r * self.row
                for m in range(q, q + self.row, W):
                    var d = _get(self.leak, m)
                    comptime for s in range(2 * Self.D):
                        d += _get(self.w[s], m)
                    var on = d.gt(V(0))
                    _put(self.diag, m, d)
                    _put(self.inv, m, on.select(1 / on.select(d, V(1)), V(0)))
                    any += d
            if any.reduce_add() > 0:
                self.live.append(r)

    @always_inline
    def _near(self, x: List[Real], c: Int, r: Int, odd: Int, m: Int) -> V:
        """The weighted neighbours of the 4 cells from number `m` of row `r` of colour `c`."""
        var me = c * self.half + self.pad + r * self.row + m
        var ot = (1 - c) * self.half + self.pad + r * self.row + m
        var sh = odd if c == 0 else 1 - odd
        var a = _get(self.w[0], me) * _get(x, ot + sh - 1)
        a += _get(self.w[1], me) * _get(x, ot + sh)
        a += _get(self.w[2], me) * _get(x, ot - self.row)
        a += _get(self.w[3], me) * _get(x, ot + self.row)
        comptime if Self.D == 3:
            var up = self.row * self.ny
            a += _get(self.w[4], me) * _get(x, ot - up)
            a += _get(self.w[5], me) * _get(x, ot + up)
        return a

    @always_inline
    def _steps(self, x: List[Real], c: Int, r: Int, odd: Int, m: Int, mid: V) -> V:
        """The weighted differences to the neighbours. Rounding grows with the differences, not with x as it would in the
        diagonal times x less `_near`: deep water has a pressure 10 to 100 times what it changes by from cell to cell."""
        var me = c * self.half + self.pad + r * self.row + m
        var ot = (1 - c) * self.half + self.pad + r * self.row + m
        var sh = odd if c == 0 else 1 - odd
        var a = _get(self.w[0], me) * (mid - _get(x, ot + sh - 1))
        a += _get(self.w[1], me) * (mid - _get(x, ot + sh))
        a += _get(self.w[2], me) * (mid - _get(x, ot - self.row))
        a += _get(self.w[3], me) * (mid - _get(x, ot + self.row))
        comptime if Self.D == 3:
            var up = self.row * self.ny
            a += _get(self.w[4], me) * (mid - _get(x, ot - up))
            a += _get(self.w[5], me) * (mid - _get(x, ot + up))
        return a

    def _sweep(mut self, c: Int):
        """Every cell of colour `c` solved for with its neighbours as they are."""
        for r in self.live:
            var odd = self.odd[r]
            var q = c * self.half + self.pad + r * self.row
            for m in range(0, self.row, W):
                var v = (_get(self.b, q + m) + self._near(self.x, c, r, odd, m)) * _get(self.inv, q + m)
                _put(self.x, q + m, v)

    def _start(mut self):
        """The first half sweep, from x = 0."""
        for r in self.live:
            var q = self.pad + r * self.row
            for m in range(q, q + self.row, W):
                _put(self.x, m, _get(self.b, m) * _get(self.inv, m))
                _put(self.x, m + self.half, V(0))

    def apply(self, x: List[Real], mut out: List[Real]) -> Float64:
        """`out` = the faces' and leaks' part of A x; returns x times that."""
        var sum = Float64(0)
        for r in self.live:
            var odd = self.odd[r]
            var line = V(0)
            for c in range(2):
                var q = c * self.half + self.pad + r * self.row
                for m in range(0, self.row, W):
                    var at = _get(x, q + m)
                    var v = _get(self.leak, q + m) * at + self._steps(x, c, r, odd, m, at)
                    _put(out, q + m, v)
                    line += at * v
            sum += Float64(line.reduce_add())
        return sum


struct _Lines(Movable):
    """Rows of a grid in plain order, one spare cell on each side."""

    var nx: Int
    var ny: Int
    var nz: Int
    var step: Int
    var v: List[Real]

    def __init__(out self, n: Int, ny: Int, nz: Int):
        self.nx = n
        self.ny = ny
        self.nz = nz
        self.step = (n + 2 + 2 * W - 1) // (2 * W) * (2 * W) + 2 * W
        self.v = List[Real](length=self.step * ny * nz, fill=0)

    def at(self, r: Int) -> Int:
        return r * self.step + W

    def clear(mut self):
        for q in range(0, len(self.v), W):
            _put(self.v, q, V(0))


def _split(src: _Lines, r: Int, half: Int, row: Int, odd: Int, first: Int, scale: Real, mut to: List[Real]):
    """Row `r` in plain order to its two colours; `first` is the slot of the row's first red cell."""
    var ev = first + (half if odd == 1 else 0)
    var od = first + (0 if odd == 1 else half)
    var q = src.at(r)
    var m = 0
    while m < row:
        if 2 * m + 2 * W <= src.step - W:
            var a = (src.v.unsafe_ptr().unsafe_load[width=2 * W](q + 2 * m) * scale).deinterleave()
            _put(to, ev + m, a[0])
            _put(to, od + m, a[1])
        m += W


struct BoxPoisson[D: Int](KrylovSystem, Movable):
    """Set `rhs`, the first guess `x` and the weights by `slot`, add the bodies, `finish`, then `solve`; the answer is in `x`."""

    comptime LEAK: Real = 0.7
    comptime LAST = 4  # more sweeps each way on the coarsest grid
    var grids: List[_Grid[Self.D]]
    var lines: List[_Lines]  # of the grid after
    var bodies: List[BodyTerm]
    var pushes: List[_Push]  # of those that move
    var rhs: List[Real]
    var x: List[Real]
    var more: List[Float64]  # what x is to change by: x is rounded once, at the end
    var r: List[Real]
    var p: List[Real]
    var ap: List[Real]

    def __init__(out self, nx: Int, ny: Int, nz: Int):
        self.grids = List[_Grid[Self.D]]()
        self.grids.append(_Grid[Self.D](nx, ny, nz))
        self.lines = List[_Lines]()
        self.bodies = List[BodyTerm]()
        self.pushes = List[_Push]()
        var n = 2 * self.grids[0].half
        self.rhs = List[Real](length=n, fill=0)
        self.x = List[Real](length=n, fill=0)
        self.more = List[Float64](length=n, fill=0)
        self.r = List[Real](length=n, fill=0)
        self.p = List[Real](length=n, fill=0)
        self.ap = List[Real](length=n, fill=0)

    def slot(self, i: Int, j: Int, k: Int) -> Int:
        return self.grids[0].slot(i, j, k)

    def finish(mut self):
        """After the last weight and body: the coarser grids, and what the bodies need."""
        self.grids[0].ready()
        while True:
            ref g = self.grids[len(self.grids) - 1]
            if max(g.nx, max(g.ny, g.nz)) <= 2:
                break
            var n = self._coarser(g)
            self.lines.append(_Lines(n.nx, n.ny, n.nz))
            self.grids.append(n^)
        var here = List[Int](length=len(self.rhs) if len(self.bodies) > 0 else 0, fill=-1)
        var touch = _Touch(len(here), self.bodies)
        for b in range(len(self.bodies)):
            if self.bodies[b].moves():
                self.pushes.append(_Push(b, self.bodies, self.grids[0], touch, here))

    @staticmethod
    def _coarser(g: _Grid[Self.D]) -> _Grid[Self.D]:
        var n = _Grid[Self.D]((g.nx + 1) // 2, (g.ny + 1) // 2, (g.nz + 1) // 2)
        var rows = n.ny * n.nz
        var sums = List[_Lines]()  # +x, +y, +z faces and leaks
        for _ in range(Self.D + 1):
            sums.append(_Lines(n.nx, n.ny, n.nz))
        for r in g.live:
            var j = g.j[r]
            var k = g.k[r]
            var odd = g.odd[r]
            var red = g.pad + r * g.row
            var ev = red + (g.half if odd == 1 else 0)
            var od = red + (0 if odd == 1 else g.half)
            var to = sums[0].at((k >> 1) * n.ny + (j >> 1))
            for m in range(0, g.row, W):
                _add(sums[0].v, to + m, _get(g.w[1], od + m))
                _add(sums[Self.D].v, to + m, _get(g.leak, ev + m) + _get(g.leak, od + m))
                if j & 1 == 1:
                    _add(sums[1].v, to + m, _get(g.w[3], ev + m) + _get(g.w[3], od + m))
                comptime if Self.D == 3:
                    if k & 1 == 1:
                        _add(sums[2].v, to + m, _get(g.w[5], ev + m) + _get(g.w[5], od + m))
        for r in range(rows):
            var odd = n.odd[r]
            var first = n.pad + r * n.row
            _split(sums[0], r, n.half, n.row, odd, first, 0.5, n.w[1])
            _split(sums[1], r, n.half, n.row, odd, first, 0.5, n.w[3])
            if r % n.ny > 0:
                _split(sums[1], r - 1, n.half, n.row, odd, first, 0.5, n.w[2])
            comptime if Self.D == 3:
                _split(sums[2], r, n.half, n.row, odd, first, 0.5, n.w[5])
                if r >= n.ny:
                    _split(sums[2], r - n.ny, n.half, n.row, odd, first, 0.5, n.w[4])
            _split(sums[Self.D], r, n.half, n.row, odd, first, Self.LEAK, n.leak)
            # the face below a cell is the one above its neighbour
            var q = sums[0].at(r)
            for i in range(n.nx - 1, 0, -1):
                sums[0].v[q + i] = sums[0].v[q + i - 1]
            sums[0].v[q] = 0
            _split(sums[0], r, n.half, n.row, odd, first, 0.5, n.w[0])
        n.ready()
        return n^

    @staticmethod
    def _down(g: _Grid[Self.D], mut to: _Lines):
        """The residual of `g` collected on the next grid. The last half sweep was black and left none there. Cells outside the
        equation were given some by the grid before; passed on, it would come back to none of them, and the cycle would not
        be symmetric."""
        to.clear()
        var ev = List[Real](length=g.row + 2 * W, fill=0)
        var od = List[Real](length=g.row + 2 * W, fill=0)
        for r in g.live:
            var odd = g.odd[r]
            var red = g.pad + r * g.row
            for m in range(0, g.row, W):
                var v = _get(g.b, red + m) - _get(g.diag, red + m) * _get(g.x, red + m) + g._near(g.x, 0, r, odd, m)
                v = _get(g.inv, red + m).gt(V(0)).select(v, V(0))
                _put(ev if odd == 0 else od, W + m, v)
                _put(od if odd == 0 else ev, W + m, V(0))
            # at the walls of the box a cell keeps the whole
            od[W - 1] = ev[W]
            ev[W + to.nx] = od[W + to.nx - 1]
            var j = g.j[r]
            var k = g.k[r]
            var j1 = min(max((j >> 1) + (1 if j & 1 == 1 else -1), 0), to.ny - 1)
            var k1 = min(max((k >> 1) + (1 if k & 1 == 1 else -1), 0), to.nz - 1)
            var a = to.at((k >> 1) * to.ny + (j >> 1))
            var b = to.at((k >> 1) * to.ny + j1)
            var c = to.at(k1 * to.ny + (j >> 1))
            var d = to.at(k1 * to.ny + j1)
            for m in range(0, to.nx, W):
                var t = (_get(ev, W + m) + _get(od, W + m)) * 0.75
                t += (_get(ev, W + m + 1) + _get(od, W + m - 1)) * 0.25
                comptime if Self.D == 3:
                    _add(to.v, a + m, t * 0.5625)
                    _add(to.v, b + m, t * 0.1875)
                    _add(to.v, c + m, t * 0.1875)
                    _add(to.v, d + m, t * 0.0625)
                else:
                    _add(to.v, a + m, t * 0.75)
                    _add(to.v, b + m, t * 0.25)

    @staticmethod
    def _give(n: _Grid[Self.D], mut by: _Lines):
        """The x of `n` in plain order, with its end cells once more beyond the walls."""
        for r in range(n.ny * n.nz):
            var odd = n.odd[r]
            var first = n.pad + r * n.row
            var ev = first + (n.half if odd == 1 else 0)
            var od = first + (0 if odd == 1 else n.half)
            var q = by.at(r)
            for m in range(0, (n.nx + 1) // 2, W):
                var v = _get(n.x, ev + m).interleave(_get(n.x, od + m))
                _put(by.v, q + 2 * m, v)
            by.v[q - 1] = by.v[q]
            by.v[q + n.nx] = by.v[q + n.nx - 1]

    @staticmethod
    def _up(n: _Lines, mut g: _Grid[Self.D]):
        """The next grid's x added to this one's."""
        var t = List[Real](length=n.nx + 4 * W, fill=0)
        for r in g.live:
            var j = g.j[r]
            var k = g.k[r]
            var j1 = min(max((j >> 1) + (1 if j & 1 == 1 else -1), 0), n.ny - 1)
            var k1 = min(max((k >> 1) + (1 if k & 1 == 1 else -1), 0), n.nz - 1)
            var a = n.at((k >> 1) * n.ny + (j >> 1)) - 1
            var b = n.at((k >> 1) * n.ny + j1) - 1
            var c = n.at(k1 * n.ny + (j >> 1)) - 1
            var d = n.at(k1 * n.ny + j1) - 1
            for m in range(0, n.nx + 2, W):
                comptime if Self.D == 3:
                    _put(t, m, _get(n.v, a + m) * 0.5625 + (_get(n.v, b + m) + _get(n.v, c + m)) * 0.1875 + _get(n.v, d + m) * 0.0625)
                else:
                    _put(t, m, _get(n.v, a + m) * 0.75 + _get(n.v, b + m) * 0.25)
            var odd = g.odd[r]
            var red = g.pad + r * g.row
            var ev = red + (g.half if odd == 1 else 0)
            var od = red + (0 if odd == 1 else g.half)
            for m in range(0, n.nx, W):
                var mid = _get(t, m + 1) * 0.75
                _add(g.x, ev + m, mid + _get(t, m) * 0.25)
                _add(g.x, od + m, mid + _get(t, m + 2) * 0.25)

    def cycle(mut self):
        """One cycle: x of the first grid from its b."""
        var last = len(self.grids) - 1
        for l in range(last + 1):
            ref g = self.grids[l]
            g._start()
            g._sweep(1)
            if l == last:
                for _ in range(Self.LAST):
                    g._sweep(0)
                    g._sweep(1)
            else:
                Self._down(self.grids[l], self.lines[l])
                ref n = self.grids[l + 1]
                for r in n.live:
                    _split(self.lines[l], r, n.half, n.row, n.odd[r], n.pad + r * n.row, 1, n.b)
        for l in range(last, -1, -1):
            if l < last:
                Self._give(self.grids[l + 1], self.lines[l])
                Self._up(self.lines[l], self.grids[l])
            ref g = self.grids[l]
            for _ in range(1 if l < last else Self.LAST + 1):
                g._sweep(1)
                g._sweep(0)

    def balance(mut self):
        """Water shut in by solids can only move about inside: each region of cells that no leak reaches gets its mean taken
        off `rhs`. Left in, the equations have no solution, and the solver gives up on all of the water. Before `finish`."""
        ref g = self.grids[0]
        var seen = List[Bool](length=len(self.rhs), fill=False)
        var todo = List[Int]()
        for r in range(g.ny * g.nz):
            for c in range(2):
                var q = c * g.half + g.pad + r * g.row
                for first in range(q, q + (g.nx + 1) // 2):
                    if seen[first] or (self.rhs[first] == 0 and not g.linked(first)):
                        continue
                    todo.clear()
                    todo.append(first)
                    seen[first] = True
                    var out = False
                    var sum = Float64(0)
                    var head = 0
                    while head < len(todo):
                        var at = todo[head]
                        head += 1
                        out = out or g.leak[at] > 0
                        sum += Float64(self.rhs[at])
                        for s in range(2 * Self.D):
                            if g.w[s][at] > 0:
                                var to = g.beside(at, s)
                                if not seen[to]:
                                    seen[to] = True
                                    todo.append(to)
                    if not out:
                        var mean = sum / Float64(len(todo))
                        for at in todo:
                            self.rhs[at] = Real(Float64(self.rhs[at]) - mean) if len(todo) > 1 else Real(0)

    def solve(mut self, tol: Real, limit: Int) -> CgResult:
        """The residual counts relative to `rhs`. The vectors are Float32, their sums over rows Float64."""
        var r = conjugate_gradients(self, Float64(tol), limit)
        for q in range(len(self.x)):
            self.x[q] = Real(Float64(self.x[q]) + self.more[q])
        return r

    def start(mut self) -> Tuple[Float64, Float64]:
        _ = self.grids[0].apply(self.x, self.ap)
        _ = self._moved(False)
        ref g = self.grids[0]
        var bb = Float64(0)
        var rr = Float64(0)
        for r in g.live:
            var line = V(0)
            var rest = V(0)
            for c in range(2):
                var q = c * g.half + g.pad + r * g.row
                for m in range(q, q + g.row, W):
                    # a cell with no way in or out has an empty row: nothing can be asked of it
                    var on = _get(g.inv, m).gt(V(0))
                    var v = on.select(_get(self.rhs, m), V(0))
                    var e = v - _get(self.ap, m)
                    _put(self.r, m, e)
                    line += v * v
                    rest += e * e
            bb += Float64(line.reduce_add())
            rr += Float64(rest.reduce_add())
        return (sqrt(bb), sqrt(rr))

    def zero(mut self):
        for q in range(len(self.x)):
            self.x[q] = 0

    def _moved(mut self, search: Bool) -> Float64:
        """The bodies' part of A x, or of A p, added to `ap`; returns p times it."""
        var sum = Float64(0)
        for b in range(len(self.bodies)):
            ref c = self.bodies[b]
            if not c.moves():
                continue
            var h = c.rows.gather(self.p if search else self.x)
            var v = c.answer(h)
            sum += Float64(dot(h[0], v[0]) + dot(h[1], v[1]))
            c.rows.scatter(v, self.ap)
        return sum

    def precondition(mut self) -> Float64:
        for r in self.grids[0].live:
            for c in range(2):
                var q = c * self.grids[0].half + self.grids[0].pad + r * self.grids[0].row
                for m in range(q, q + self.grids[0].row, W):
                    _put(self.grids[0].b, m, _get(self.r, m))
        # one body after the other, the cycle, and the bodies in turn backwards
        var by = List[Wrench](capacity=len(self.pushes))
        for b in range(len(self.pushes)):
            ref c = self.pushes[b]
            var y = c.back.times(c.c.gather(self.grids[0].b))
            by.append(y)
            c.ac.scatter((-y[0], -y[1]), self.grids[0].b)
            for n in range(len(c.on)):
                var v = c.by[n].times(y)
                self.bodies[c.on[n]].rows.scatter((-v[0], -v[1]), self.grids[0].b)
        self.cycle()
        ref g = self.grids[0]
        for b in range(len(self.pushes)):
            self.pushes[b].c.scatter(by[b], g.x)
        for b in range(len(self.pushes) - 1, -1, -1):
            ref c = self.pushes[b]
            var v = c.c.gather(self.r)
            var h = c.ac.gather(g.x)
            for n in range(len(c.on)):
                var u = c.by[n].turned(self.bodies[c.on[n]].rows.gather(g.x))
                h = (h[0] + u[0], h[1] + u[1])
            c.c.scatter(c.back.times((v[0] - h[0], v[1] - h[1])), g.x)
        var sum = Float64(0)
        for r in g.live:
            var line = V(0)
            for c in range(2):
                var q = c * g.half + g.pad + r * g.row
                for m in range(q, q + g.row, W):
                    line += _get(self.r, m) * _get(g.x, m)
            sum += Float64(line.reduce_add())
        return sum

    def search(mut self, beta: Float64) -> Float64:
        ref g = self.grids[0]
        for r in g.live:
            for c in range(2):
                var q = c * g.half + g.pad + r * g.row
                for m in range(q, q + g.row, W):
                    _put(self.p, m, _get(g.x, m) + Real(beta) * _get(self.p, m))
        return g.apply(self.p, self.ap) + self._moved(True)

    def advance(mut self, alpha: Float64) -> Float64:
        ref g = self.grids[0]
        var a = Real(alpha)
        var sum = Float64(0)
        for r in g.live:
            var line = V(0)
            for c in range(2):
                var q = c * g.half + g.pad + r * g.row
                for m in range(q, q + g.row, W):
                    var to = self.more.unsafe_ptr()
                    to.unsafe_store(m, to.unsafe_load[width=W](m) + (a * _get(self.p, m)).cast[DType.float64]())
                    var e = _get(self.r, m) - a * _get(self.ap, m)
                    _put(self.r, m, e)
                    line += e * e
            sum += Float64(line.reduce_add())
        return sqrt(sum)
