"""FLIP free-surface water on a MAC grid with walls, in D = 2 or 3
dimensions, with rigid bodies in it (ROADMAP 17.60, 17.97; Zhu & Bridson
2005; Batty, Bertails & Bridson 2007).

A closed box of nx x ny (x nz) cells (spacing dx, origin 0): u on the x
faces (nx + 1) x ny x nz, v on the y faces, w on the z faces, walls on all
sides, gravity along -y. In 2-D there is no w, nz is 1 and z is ignored.
One `step(dt)`:

  1. move the particles through the grid velocity (RK2, multilinear),
     clamped inside the box half a cell from the walls;
  2. particle velocities to the faces (multilinear weights); keep a copy;
  3. gravity on the v faces; wall faces 0;
  4. cells holding a particle are water, the rest air; solve
     -lap p = -div u dx^2 / dt over water cells only (p = 0 in air, no flux
     through walls; matrix-free CG with `_WaterMic`), subtract dt grad p on
     faces next to water;
  5. back to the particles: FLIP (add the grid change) blended with PIC,
     `flip` = 0.95.

`step_with(solids, bodies, dt)` is the same step with solids in the box:

  * Every face has an open fraction A and, per solid, a covered fraction s,
    from the solid's signed distance at the face's corners. Water may cross
    the open part only; on the covered part the solid's own velocity counts.
  * The pressure solve includes the bodies: the pressure p gives body k the
    impulse dt J_k p, and the equation gets the term dt J^T M^-1 J (Batty et
    al., eq. 13), so water and bodies are solved together. Taking turns
    diverges once the water a body has to push weighs more than the body; one
    solve does not, at any density. The term is rank 6 per body and is applied
    as such inside the CG product.
  * p = 0 sits where the water ends (from the particles), not at the next cell
    centre, or a float would ride half a cell too high.
  * A cell that is mostly inside a solid holds few particles or none. It
    counts as water when the water beside it, or above it, reaches it.
  * Particles bunch up in front of a solid and the water loses volume. After
    they moved, a second solve on the same grid spreads them: cells holding
    more than their share push particles out, by position only (Kugelstadt et
    al. 2019, "Implicit density projection for volume conserving liquids").
  * The particles take over the pressure's momentum exactly: `_owed`.
  * Both fractions are taken from the solid drawn in by `_SKIN` cells, so a
    body lying on the floor keeps a thin film under it: the pressure reaches
    its underside and it can lift off. They add up to one on every side face,
    or a push would not cost the water what it gives the body: taken from two
    shapes, a side that lies on a grid plane was open and covered at once and
    a thrown box lost up to 24 % of its momentum to nobody. On the level faces
    the covered part is scaled to the solid's true volume, for its buoyancy.

Not resolved: a solid thinner than a cell does not hold the water back.

`test_flip3`: still water stays still and hydrostatic; a dam break in a
thin slab follows the 2-D solver's front. `test_flip_solids`: buoyancy,
floating, displaced volume and momentum with bodies, in 2-D and 3-D.
"""

from std.math import floor, sqrt
from geometry.vec import Real, Vec3, cross, dot, length
from numerics.sparse import LinearOperator
from numerics.cg import CgResult, Preconditioner, pcg_with

comptime _SEEP: Real = 0.02  # how open a closed gap between a body that can move and what it lies on is to the pressure
comptime _AIR = 0
comptime _WATER = 1
comptime _SKIN: Real = 0.05  # cells
comptime _THETA_MIN: Real = 0.1
comptime _NEAR = 2  # cells: how far a face's owed momentum is spread
comptime _CALM: Real = 0.98  # with solids `flip` is this much less: `_owed` ends a leak of momentum that also calmed still water
comptime _REACH: Real = 0.33  # cells: how far past the nearest particle the water goes, seen from an air cell's centre


# -- bodies -----------------------------------------------------------------------------


struct FluidBody(Copyable, ImplicitlyCopyable, Movable):
    """A solid as the water sees it: mass, velocity, and how far it moved since its shape was given.

    `inv_mass` 0 with a zero inverse inertia (`ix`, `iy`, `iz`) is a wall or a scripted mover: it pushes and is not
    pushed. In 2-D the mass is per unit of depth and only `iz` is not 0."""

    var pos: Vec3  # centre of mass
    var vel: Vec3
    var omega: Vec3
    var inv_mass: Real
    var ix: Vec3  # rows of the inverse inertia, world axes
    var iy: Vec3
    var iz: Vec3
    var impulse: Vec3  # what the water gave it since it was made
    var spin: Vec3  # angular impulse about the centre
    var pos0: Vec3
    var turn: Vec3  # rotation vector since the shape was given
    var fall: Vec3  # acceleration it has on top of the water's gravity

    def __init__(out self, pos: Vec3, vel: Vec3 = Vec3(0), omega: Vec3 = Vec3(0), inv_mass: Real = 0, ix: Vec3 = Vec3(0), iy: Vec3 = Vec3(0), iz: Vec3 = Vec3(0)):
        self.pos = pos
        self.vel = vel
        self.omega = omega
        self.inv_mass = inv_mass
        self.ix = ix
        self.iy = iy
        self.iz = iz
        self.impulse = Vec3(0)
        self.spin = Vec3(0)
        self.pos0 = pos
        self.turn = Vec3(0)
        self.fall = Vec3(0)

    def at(self, p: Vec3) -> Vec3:
        return self.vel + cross(self.omega, p - self.pos)

    def spun(self, l: Vec3) -> Vec3:
        """Inverse inertia times an angular impulse."""
        return Vec3(dot(self.ix, l), dot(self.iy, l), dot(self.iz, l), 0)

    def push(mut self, lin: Vec3, ang: Vec3):
        self.vel += lin * self.inv_mass
        self.omega += self.spun(ang)
        self.impulse += lin
        self.spin += ang

    def move(mut self, dt: Real):
        self.pos += self.vel * dt
        self.turn += self.omega * dt

    def _rot(self, v: Vec3, back: Bool) -> Vec3:
        """`v` turned by `turn` (or back): Cayley's form, exact as a rotation, its angle right to third order."""
        var t = self.turn * (Real(-0.5) if back else Real(0.5))
        var k = 2 / (1 + dot(t, t))
        var c = cross(t, v)
        return v + (c + cross(t, c)) * k

    def to_shape(self, p: Vec3) -> Vec3:
        """The point of the shape as it was given that is now at `p`."""
        return self.pos0 + self._rot(p - self.pos, True)


trait FluidSolids:
    """The shapes of the solids in the water, in the tank's frame, as they were when their `FluidBody` was made."""

    def lo(self, k: Int) -> Vec3: ...

    def hi(self, k: Int) -> Vec3: ...

    def probe(self, k: Int, p: Vec3) -> Tuple[Real, Vec3]:
        """Signed distance from `p` to solid `k` (negative inside) and the outward normal there."""
        ...

    def volume(self, k: Int) -> Real:
        """Its volume (area in 2-D), or 0 to go by the grid's estimate, which a static solid can."""
        ...


@fieldwise_init
struct NoSolids(FluidSolids, ImplicitlyCopyable, Movable):
    def lo(self, k: Int) -> Vec3:
        return Vec3(0)

    def hi(self, k: Int) -> Vec3:
        return Vec3(0)

    def probe(self, k: Int, p: Vec3) -> Tuple[Real, Vec3]:
        return (Real(1e30), Vec3(0, 1, 0, 0))

    def volume(self, k: Int) -> Real:
        return 0


# -- covered fractions ------------------------------------------------------------------


def _covered2(a: Real, b: Real) -> Real:
    """How much of a segment is inside (distance < 0), from the distances at its ends."""
    if a < 0 and b < 0:
        return 1
    if a >= 0 and b >= 0:
        return 0
    return a / (a - b) if a < 0 else b / (b - a)


def _covered4(a: Real, b: Real, c: Real, d: Real) -> Real:
    """How much of a unit square is inside, from the distances at its corners in order round it: the area left when the
    square is clipped along the zero crossings of its edges."""
    var f = [a, b, c, d]
    if a < 0 and b < 0 and c < 0 and d < 0:
        return 1
    if a >= 0 and b >= 0 and c >= 0 and d >= 0:
        return 0
    var xs = [Real(0), Real(1), Real(1), Real(0)]
    var ys = [Real(0), Real(0), Real(1), Real(1)]
    var area = Real(0)
    var fx = Real(0)
    var fy = Real(0)
    var px = Real(0)
    var py = Real(0)
    var n = 0
    for q in range(4):
        var r = (q + 1) % 4
        for s in range(2):
            var x: Real
            var y: Real
            if s == 0:
                if not (f[q] < 0):
                    continue
                x = xs[q]
                y = ys[q]
            else:
                if (f[q] < 0) == (f[r] < 0):
                    continue
                var t = f[q] / (f[q] - f[r])
                x = xs[q] + t * (xs[r] - xs[q])
                y = ys[q] + t * (ys[r] - ys[q])
            if n == 0:
                fx = x
                fy = y
            else:
                area += px * y - x * py
            px = x
            py = y
            n += 1
    area += px * fy - fx * py
    return min(max(0.5 * area, Real(0)), Real(1))


# -- transfers --------------------------------------------------------------------------


def _corners[D: Int](x: Real, y: Real, z: Real, dx: Real, w: Int, h: Int, d: Int, ox: Real, oy: Real, oz: Real) -> Tuple[Int, SIMD[Real.dtype, 1 << D]]:
    """Of (x, y, z) on a staggered w x h x d grid whose (i, j, k) sample sits at ((i + ox) dx, (j + oy) dx, (k + oz) dx):
    the lowest of the samples around it, and the weight of each; the one at (a, e, g) from the lowest is a + 2 e + 4 g."""
    # not below 0, so the conversion rounds down; `floor` is a library call without SSE4.1
    var gx = min(max(x / dx - ox, Real(0)), Real(w - 1) - 1e-4)
    var gy = min(max(y / dx - oy, Real(0)), Real(h - 1) - 1e-4)
    var i = Int(gx)
    var j = Int(gy)
    var fx = gx - Real(i)
    var fy = gy - Real(j)
    var flat = SIMD[Real.dtype, 4](1 - fx, fx, 1 - fx, fx) * SIMD[Real.dtype, 4](1 - fy, 1 - fy, fy, fy)
    comptime if D == 3:
        var gz = min(max(z / dx - oz, Real(0)), Real(d - 1) - 1e-4)
        var k = Int(gz)
        var fz = gz - Real(k)
        var all = (flat * (1 - fz)).join(flat * fz)
        return ((k * h + j) * w + i, rebind[SIMD[Real.dtype, 1 << D]](all))
    else:
        return (j * w + i, rebind[SIMD[Real.dtype, 1 << D]](flat))


def _splat[D: Int](mut f: List[Real], mut wsum: List[Real], w: Int, h: Int, d: Int, dx: Real, x: Real, y: Real, z: Real, ox: Real, oy: Real, oz: Real, val: Real):
    var b = _corners[D](x, y, z, dx, w, h, d, ox, oy, oz)
    comptime for g in range(1 << (D - 2)):
        comptime for e in range(2):
            var q = b[0] + (g * h + e) * w
            debug_assert(q >= 0 and q + 1 < len(f), "FlipWater: a particle is outside the grid")
            var wt = b[1].slice[2, offset=4 * g + 2 * e]()
            f.unsafe_ptr().unsafe_store(q, f.unsafe_ptr().unsafe_load[width=2](q) + wt * val)
            wsum.unsafe_ptr().unsafe_store(q, wsum.unsafe_ptr().unsafe_load[width=2](q) + wt)


def _sample[D: Int](f: List[Real], w: Int, h: Int, d: Int, dx: Real, x: Real, y: Real, z: Real, ox: Real, oy: Real, oz: Real) -> Real:
    var b = _corners[D](x, y, z, dx, w, h, d, ox, oy, oz)
    var s = Real(0)
    comptime for g in range(1 << (D - 2)):
        comptime for e in range(2):
            var q = b[0] + (g * h + e) * w
            debug_assert(q >= 0 and q + 1 < len(f), "FlipWater: a sample is outside the grid")
            var r = b[1].slice[2, offset=4 * g + 2 * e]() * f.unsafe_ptr().unsafe_load[width=2](q)
            s += r[0]
            s += r[1]
    return s


# -- the pressure equation --------------------------------------------------------------


struct _Coupling(Movable):
    """What the pressure does to one body: per water cell, the force and torque of unit pressure (times dx^(D-1))."""

    var row: List[Int]  # water index
    var f: List[Vec3]
    var t: List[Vec3]
    var minv: Real  # scaled by the density and dx^D
    var ix: Vec3
    var iy: Vec3
    var iz: Vec3

    def __init__(out self, b: FluidBody, scale: Real):
        self.row = List[Int]()
        self.f = List[Vec3]()
        self.t = List[Vec3]()
        self.minv = b.inv_mass * scale
        self.ix = b.ix * scale
        self.iy = b.iy * scale
        self.iz = b.iz * scale

    def answer(self, f: Vec3, t: Vec3) -> Tuple[Vec3, Vec3]:
        return (f * self.minv, Vec3(dot(self.ix, t), dot(self.iy, t), dot(self.iz, t), 0))


struct _WaterLaplacian(LinearOperator, Movable):
    """-lap over the water cells (dx^2 = 1) through the open part of each face, p = 0 at the surface, plus the bodies.

    `off[2 D w + s]` is the neighbour of water cell w on side s (-x, +x, -y, +y, -z, +z), or -1, and `coef` the weight."""

    var sides: Int
    var off: List[Int]
    var coef: List[Real]
    var diag: List[Real]
    var bodies: List[_Coupling]

    def __init__(out self, sides: Int, n: Int):
        self.sides = sides
        self.off = List[Int](length=sides * n, fill=-1)
        self.coef = List[Real](length=sides * n, fill=0)
        self.diag = List[Real](length=n, fill=0)
        self.bodies = List[_Coupling]()

    def size(self) -> Int:
        return len(self.diag)

    def apply(self, x: List[Real], mut out: List[Real]):
        var m = self.sides
        debug_assert(len(x) >= len(self.diag) and len(out) >= len(self.diag), "FlipWater: a vector is too short")
        var off = self.off.unsafe_ptr()
        var coef = self.coef.unsafe_ptr()
        var at = x.unsafe_ptr()
        for q in range(len(self.diag)):
            var acc = self.diag[q] * at.unsafe_offset(q)[]
            for s in range(m * q, m * q + m):
                var o = off.unsafe_offset(s)[]
                if o >= 0:
                    acc -= coef.unsafe_offset(s)[] * at.unsafe_offset(o)[]
            out[q] = acc
        for b in range(len(self.bodies)):
            ref c = self.bodies[b]
            var f = Vec3(0)
            var t = Vec3(0)
            for e in range(len(c.row)):
                f += c.f[e] * x[c.row[e]]
                t += c.t[e] * x[c.row[e]]
            var v = c.answer(f, t)
            for e in range(len(c.row)):
                out[c.row[e]] += dot(c.f[e], v[0]) + dot(c.t[e], v[1])

    def diagonal(self, mut out: List[Real]):
        for q in range(len(self.diag)):
            out[q] = self.diag[q]
        for b in range(len(self.bodies)):
            ref c = self.bodies[b]
            for e in range(len(c.row)):
                var v = c.answer(c.f[e], c.t[e])
                out[c.row[e]] += dot(c.f[e], v[0]) + dot(c.t[e], v[1])


struct _WaterMic(Preconditioner, Movable):
    """Modified incomplete Cholesky, MIC(0), of the water cells in their order (Bridson, "Fluid Simulation", ch. 5), as
    (E - L) E^-1 (E - L^T) with L the lower neighbours' weights. A body counts by its diagonal only.

    The diagonal alone needs 82 iterations for sloshing water in 32 x 16 x 32 cells, this 18, at twice the cost each."""

    comptime KEEP: Float64 = 0.97  # how much of what the zero pattern drops goes into the diagonal
    comptime SAFE: Float64 = 0.25  # a pivot smaller than this part of the diagonal is replaced by the diagonal
    var sides: Int
    var off: List[Int]
    var coef: List[Float64]
    var inv: List[Float64]

    def __init__(out self, a: _WaterLaplacian):
        var n = a.size()
        var m = a.sides
        self.sides = m
        self.off = a.off.copy()
        self.coef = List[Float64](length=len(a.coef), fill=0)
        self.inv = List[Float64](length=n, fill=0)
        var diag = List[Real](length=n, fill=0)
        a.diagonal(diag)
        for s in range(len(a.coef)):
            self.coef[s] = Float64(a.coef[s])  # 0 where there is no neighbour
        for q in range(n):
            var e = Float64(diag[q])
            for s in range(0, m, 2):
                var o = self.off[m * q + s]
                if o < 0:
                    continue
                var c = self.coef[m * q + s]
                var rest = Float64(0)
                for u in range(1, m, 2):
                    if u != s + 1:
                        rest += self.coef[m * o + u]
                e -= c * (c + Self.KEEP * rest) * self.inv[o]
            if e < Self.SAFE * Float64(diag[q]):
                e = Float64(diag[q])
            self.inv[q] = 1 / e if e > 0 else 0  # a cell closed on every side has an empty row

    def solve(self, r: List[Float64], mut z: List[Float64]):
        var m = self.sides
        var n = len(self.inv)
        debug_assert(len(r) >= n and len(z) >= n, "FlipWater: a vector is too short")
        var off = self.off.unsafe_ptr()
        var coef = self.coef.unsafe_ptr()
        var inv = self.inv.unsafe_ptr()
        var of = r.unsafe_ptr()
        var to = z.unsafe_ptr()
        for q in range(n):
            var t = of.unsafe_offset(q)[]
            for s in range(m * q, m * q + m, 2):
                var o = off.unsafe_offset(s)[]
                if o >= 0:
                    t += coef.unsafe_offset(s)[] * to.unsafe_offset(o)[]
            to.unsafe_offset(q)[] = t * inv.unsafe_offset(q)[]
        for q in range(n - 1, -1, -1):
            var t = Float64(0)
            for s in range(m * q + 1, m * q + m, 2):
                var o = off.unsafe_offset(s)[]
                if o >= 0:
                    t += coef.unsafe_offset(s)[] * to.unsafe_offset(o)[]
            to.unsafe_offset(q)[] += t * inv.unsafe_offset(q)[]


def _balance(op: _WaterLaplacian, airy: List[Bool], mut rhs: List[Real]):
    """Water shut in by solids can only move about inside: each region of cells without an `airy` one gets its mean taken
    off `rhs`. Left in, the equations have no solution, and the solver gives up on all of the water."""
    var seen = List[Bool](length=len(rhs), fill=False)
    var todo = List[Int]()
    for first in range(len(rhs)):
        if seen[first]:
            continue
        todo.clear()
        todo.append(first)
        seen[first] = True
        var out = False
        var sum = Float64(0)
        var head = 0
        while head < len(todo):
            var q = todo[head]
            head += 1
            out = out or airy[q]
            sum += Float64(rhs[q])
            for s in range(op.sides * q, op.sides * (q + 1)):
                var o = op.off[s]
                if o >= 0 and op.coef[s] > 0 and not seen[o]:
                    seen[o] = True
                    todo.append(o)
        if not out:
            var mean = sum / Float64(len(todo))
            for q in todo:
                rhs[q] = Real(Float64(rhs[q]) - mean) if len(todo) > 1 else Real(0)


# -- the water --------------------------------------------------------------------------


@fieldwise_init
struct _Cover(ImplicitlyCopyable, Movable):
    """Body `body` covers the fraction `s` of face `face` of the faces across axis `axis`."""

    var axis: Int
    var face: Int
    var body: Int
    var s: Real


struct FlipWater[D: Int](Copyable, Movable):
    var nx: Int
    var ny: Int
    var nz: Int
    var dx: Real
    var gravity: Real  # along -y
    var flip: Real
    var density: Real  # what bodies feel; the water alone does not depend on it
    var share: Real  # how much of a cell one particle fills
    var px: List[Real]
    var py: List[Real]
    var pz: List[Real]  # 0 in 2-D
    var pu: List[Real]
    var pv: List[Real]
    var pw: List[Real]
    var u: List[Real]  # [(k ny + j)(nx + 1) + i]
    var v: List[Real]  # [(k (ny + 1) + j) nx + i]
    var w: List[Real]  # [(k ny + j) nx + i], k in [0, nz]; empty in 2-D
    var mark: List[Int]
    var p: List[Real]
    var last: CgResult

    def __init__(out self, nx: Int, ny: Int, nz: Int, dx: Real, gravity: Real = 9.8, density: Real = 1000) raises:
        comptime assert Self.D == 2 or Self.D == 3, "FlipWater is 2-D or 3-D"
        if nx < 2 or ny < 2 or (nz < 2 if Self.D == 3 else nz != 1) or not (dx > 0):
            raise Error("FlipWater: need >= 2 cells per axis (nz = 1 in 2-D) and dx > 0")
        if not (density > 0):
            raise Error("FlipWater: the density must be > 0")
        self.nx = nx
        self.ny = ny
        self.nz = nz
        self.dx = dx
        self.gravity = gravity
        self.flip = 0.95
        self.density = density
        self.share = 0.125 if Self.D == 3 else 0.25
        self.px = List[Real]()
        self.py = List[Real]()
        self.pz = List[Real]()
        self.pu = List[Real]()
        self.pv = List[Real]()
        self.pw = List[Real]()
        self.u = List[Real](length=(nx + 1) * ny * nz, fill=0)
        self.v = List[Real](length=nx * (ny + 1) * nz, fill=0)
        self.w = List[Real](length=nx * ny * (nz + 1) if Self.D == 3 else 0, fill=0)
        self.mark = List[Int](length=nx * ny * nz, fill=_AIR)
        self.p = List[Real](length=nx * ny * nz, fill=0)
        self.last = CgResult(True, False, 0, 0)

    def fill_box(mut self, x0: Real, y0: Real, z0: Real, x1: Real, y1: Real, z1: Real, per_axis: Int = 2):
        """Seed per_axis^D particles per cell (on a sub-grid) in the box. With solids, use one `per_axis` for all of it."""
        self.share = 1 / Real(per_axis**Self.D)
        var s = self.dx / Real(per_axis)
        var nxp = Int((x1 - x0) / s)
        var nyp = Int((y1 - y0) / s)
        var nzp = Int((z1 - z0) / s) if Self.D == 3 else 1
        for k in range(nzp):
            for j in range(nyp):
                for i in range(nxp):
                    self.px.append(x0 + (Real(i) + 0.5) * s)
                    self.py.append(y0 + (Real(j) + 0.5) * s)
                    self.pz.append(z0 + (Real(k) + 0.5) * s if Self.D == 3 else 0)
                    self.pu.append(0)
                    self.pv.append(0)
                    self.pw.append(0)

    def count(self) -> Int:
        return len(self.px)

    def pressure(self, i: Int, j: Int, k: Int) -> Real:
        """The last solve's pressure over the density (m^2/s^2)."""
        return self.p[(k * self.ny + j) * self.nx + i]

    def velocity(self, x: Real, y: Real, z: Real) -> Tuple[Real, Real, Real]:
        return self._gather(self.u, self.v, self.w, x, y, z)

    def _gather(self, u: List[Real], v: List[Real], w: List[Real], x: Real, y: Real, z: Real) -> Tuple[Real, Real, Real]:
        var nx = self.nx
        var ny = self.ny
        var nz = self.nz
        var c = Real(0)
        comptime if Self.D == 3:
            c = _sample[3](w, nx, ny, nz + 1, self.dx, x, y, z, 0.5, 0.5, 0)
        return (
            _sample[Self.D](u, nx + 1, ny, nz, self.dx, x, y, z, 0, 0.5, 0.5),
            _sample[Self.D](v, nx, ny + 1, nz, self.dx, x, y, z, 0.5, 0, 0.5),
            c,
        )

    def _advect(mut self, dt: Real):
        var lo = 0.5 * self.dx
        var hx = Real(self.nx) * self.dx - lo
        var hy = Real(self.ny) * self.dx - lo
        var hz = Real(self.nz) * self.dx - lo
        for k in range(len(self.px)):
            var v0 = self.velocity(self.px[k], self.py[k], self.pz[k])
            var vm = self.velocity(self.px[k] + 0.5 * dt * v0[0], self.py[k] + 0.5 * dt * v0[1], self.pz[k] + 0.5 * dt * v0[2])
            self.px[k] = min(max(self.px[k] + dt * vm[0], lo), hx)
            self.py[k] = min(max(self.py[k] + dt * vm[1], lo), hy)
            comptime if Self.D == 3:
                self.pz[k] = min(max(self.pz[k] + dt * vm[2], lo), hz)

    def _to_grid(mut self) -> List[List[Real]]:
        """The particles' velocities on the faces; returns the weight of the particles at each face, one list per axis."""
        var nx = self.nx
        var ny = self.ny
        var nz = self.nz
        var wu = List[Real](length=len(self.u), fill=0)
        var wv = List[Real](length=len(self.v), fill=0)
        var ww = List[Real](length=len(self.w), fill=0)
        for q in range(len(self.u)):
            self.u[q] = 0
        for q in range(len(self.v)):
            self.v[q] = 0
        for q in range(len(self.w)):
            self.w[q] = 0
        for k in range(len(self.px)):
            _splat[Self.D](self.u, wu, nx + 1, ny, nz, self.dx, self.px[k], self.py[k], self.pz[k], 0, 0.5, 0.5, self.pu[k])
            _splat[Self.D](self.v, wv, nx, ny + 1, nz, self.dx, self.px[k], self.py[k], self.pz[k], 0.5, 0, 0.5, self.pv[k])
            comptime if Self.D == 3:
                _splat[3](self.w, ww, nx, ny, nz + 1, self.dx, self.px[k], self.py[k], self.pz[k], 0.5, 0.5, 0, self.pw[k])
        for q in range(len(self.u)):
            if wu[q] > 0:
                self.u[q] /= wu[q]
        for q in range(len(self.v)):
            if wv[q] > 0:
                self.v[q] /= wv[q]
        for q in range(len(self.w)):
            if ww[q] > 0:
                self.w[q] /= ww[q]
        return [wu^, wv^, ww^]

    def _walls(mut self):
        var nx = self.nx
        var ny = self.ny
        var nz = self.nz
        for k in range(nz):
            for j in range(ny):
                self.u[(k * ny + j) * (nx + 1)] = 0
                self.u[(k * ny + j) * (nx + 1) + nx] = 0
        for k in range(nz):
            for i in range(nx):
                self.v[(k * (ny + 1)) * nx + i] = 0
                self.v[(k * (ny + 1) + ny) * nx + i] = 0
        comptime if Self.D == 3:
            for j in range(ny):
                for i in range(nx):
                    self.w[j * nx + i] = 0
                    self.w[(nz * ny + j) * nx + i] = 0

    def _cell(self, x: Real, y: Real, z: Real) -> Int:
        var i = min(max(Int(x / self.dx), 0), self.nx - 1)
        var j = min(max(Int(y / self.dx), 0), self.ny - 1)
        var l = min(max(Int(z / self.dx), 0), self.nz - 1)
        return (l * self.ny + j) * self.nx + i

    def _mark(mut self):
        for q in range(len(self.mark)):
            self.mark[q] = _AIR
        for k in range(len(self.px)):
            self.mark[self._cell(self.px[k], self.py[k], self.pz[k])] = _WATER

    # -- faces -------------------------------------------------------------------------------

    def _face(self, axis: Int, i: Int, j: Int, k: Int) -> Int:
        """Index of the low face of cell (i, j, k) across `axis`."""
        if axis == 0:
            return (k * self.ny + j) * (self.nx + 1) + i
        if axis == 1:
            return (k * (self.ny + 1) + j) * self.nx + i
        return (k * self.ny + j) * self.nx + i

    def _face_step(self, axis: Int) -> Int:
        """From a cell's low face to its high face."""
        return 1 if axis == 0 else (self.nx if axis == 1 else self.nx * self.ny)

    def _cell_step(self, axis: Int) -> Int:
        return 1 if axis == 0 else (self.nx if axis == 1 else self.nx * self.ny)

    def _face_point(self, axis: Int, i: Int, j: Int, k: Int) -> Vec3:
        var x = Real(i) + (Real(0) if axis == 0 else Real(0.5))
        var y = Real(j) + (Real(0) if axis == 1 else Real(0.5))
        var z = Real(k) + (Real(0) if axis == 2 else Real(0.5))
        return Vec3(x * self.dx, y * self.dx, z * self.dx if Self.D == 3 else 0, 0)

    def _face_cell(self, axis: Int, q: Int) -> Tuple[Int, Int, Int]:
        """(i, j, k) of the cell whose low face is `q`."""
        var w = self.nx + 1 if axis == 0 else self.nx
        var h = self.ny + 1 if axis == 1 else self.ny
        return (q % w, (q // w) % h, q // (w * h))

    # -- solids ------------------------------------------------------------------------------

    def _range(self, lo: Real, hi: Real, n: Int, whole: Bool) -> Tuple[Int, Int]:
        """Cells [a, b) that [lo, hi] reaches, one more on each side; only those in the box unless `whole`."""
        if whole:
            return (Int(floor(lo / self.dx)) - 1, Int(floor(hi / self.dx)) + 2)
        var a = Int(floor(max(lo / self.dx, Real(-2)))) - 1
        var b = Int(floor(min(hi / self.dx, Real(n + 2)))) + 2
        return (max(a, 0), min(b, n))

    def _cover[S: FluidSolids](self, solids: S, bodies: List[FluidBody], mut open: List[List[Real]], mut covers: List[_Cover], mut solid: List[Real]):
        """The open fraction of every face, what covers the rest, and the solid part of every cell.

        The grid sees a solid with its edges cut and its curves flattened, 3 to 4 % small for one of 6 cells. `volume`
        corrects that: every covered fraction of the solid is scaled so that they add up to its volume, and so do the push
        it gets and the water it moves aside."""
        open.clear()
        for a in range(Self.D):
            open.append(List[Real](length=len(self.u) if a == 0 else (len(self.v) if a == 1 else len(self.w)), fill=1))
        solid = List[Real](length=len(self.mark), fill=0)
        var skin = _SKIN * self.dx
        var cell = self.dx * self.dx * self.dx if Self.D == 3 else self.dx * self.dx
        var size = [self.nx, self.ny, self.nz]
        for b in range(len(bodies)):
            ref body = bodies[b]
            var shift = body.pos - body.pos0
            var span = length(solids.hi(b) - solids.lo(b))
            var slack = length(body.turn) * span
            var lo = solids.lo(b) + shift
            var hi = solids.hi(b) + shift
            var vol = solids.volume(b)
            var whole = vol > 0 and span < 64 * self.dx
            var outside = False
            for a in range(Self.D):
                outside = outside or not (lo[a] - slack < Real(size[a]) * self.dx) or not (hi[a] + slack > 0)
            if outside:
                continue
            var ri = self._range(lo[0] - slack, hi[0] + slack, self.nx, whole)
            var rj = self._range(lo[1] - slack, hi[1] + slack, self.ny, whole)
            var rk = self._range(lo[2] - slack, hi[2] + slack, self.nz, whole) if Self.D == 3 else (0, 1)
            var ni = ri[1] - ri[0]
            var nj = rj[1] - rj[0]
            var nk = rk[1] - rk[0]
            var mk = nk + 1 if Self.D == 3 else 1
            var dist = List[Real](capacity=(ni + 1) * (nj + 1) * mk)
            for k in range(mk):
                for j in range(nj + 1):
                    for i in range(ni + 1):
                        var at = Vec3(Real(ri[0] + i) * self.dx, Real(rj[0] + j) * self.dx, Real(rk[0] + k) * self.dx if Self.D == 3 else 0, 0)
                        dist.append(solids.probe(b, body.to_shape(at))[0])
            var sj = ni + 1
            var sk = (ni + 1) * (nj + 1)
            var first = len(covers)
            var sum = Real(0)
            for a in range(Self.D):
                var n1 = sj if a == 0 else 1
                var n2 = sk if a != 2 else sj
                for k in range(nk + (1 if a == 2 else 0)):
                    for j in range(nj + (1 if a == 1 else 0)):
                        for i in range(ni + (1 if a == 0 else 0)):
                            var n = (k * (nj + 1) + j) * (ni + 1) + i
                            var t: Real
                            comptime if Self.D == 3:
                                t = _covered4(dist[n] + skin, dist[n + n1] + skin, dist[n + n1 + n2] + skin, dist[n + n2] + skin)
                            else:
                                t = _covered2(dist[n] + skin, dist[n + n1] + skin)
                            if t <= 0:
                                continue
                            if a == 1:
                                sum += t
                            var fi = ri[0] + i
                            var fj = rj[0] + j
                            var fk = rk[0] + k
                            if whole and (
                                fi < 0 or fj < 0 or fk < 0 or fi >= self.nx + (1 if a == 0 else 0)
                                or fj >= self.ny + (1 if a == 1 else 0) or fk >= self.nz + (1 if a == 2 else 0)
                            ):
                                continue
                            var q = self._face(a, fi, fj, fk)
                            open[a][q] = max(open[a][q] - t, Real(0))
                            covers.append(_Cover(a, q, b, t))
            for k in range(nk):
                for j in range(nj):
                    for i in range(ni):
                        var ci = ri[0] + i
                        var cj = rj[0] + j
                        var ck = rk[0] + k
                        if ci < 0 or cj < 0 or ck < 0 or ci >= self.nx or cj >= self.ny or ck >= self.nz:
                            continue
                        var n = (k * (nj + 1) + j) * (ni + 1) + i
                        var c = (ck * self.ny + cj) * self.nx + ci
                        solid[c] = min(solid[c] + self._part(dist, n, sj, sk), Real(1))
            if body.inv_mass > 0:
                # Lying flat on the tank's floor or on another solid it would have no water under it and be held down by
                # what is above. Water does get there, so the side faces of the lowest layer let the pressure through.
                for e in range(first, len(covers)):
                    var a = covers[e].axis
                    var q = covers[e].face
                    if a == 1 or open[a][q] > 0:
                        continue
                    var c = self._face_cell(a, q)
                    var on = c[0] if a == 0 else c[2]
                    if on == 0 or on == size[a]:
                        continue
                    var low = self._face(1, c[0], c[1], c[2])
                    var beside = low - (1 if a == 0 else self.nx * (self.ny + 1))
                    if c[1] == 0 or covers[e].s < 1 or (open[1][low] > 0 and open[1][beside] > 0):
                        open[a][q] = _SEEP
            if whole and sum > 0:
                var fix = min(max(vol / (sum * cell), Real(0.5)), Real(2))
                for e in range(first, len(covers)):
                    if covers[e].axis == 1:
                        covers[e].s *= fix

    def _part(self, dist: List[Real], n: Int, sj: Int, sk: Int) -> Real:
        """The solid part of the cell whose lowest node is `n`: 2^D parts, each cut by a plane at its centre's distance."""
        var sum = Real(0)
        for q in range(1 << Self.D):
            var d = Real(0)
            for c in range(1 << Self.D):
                var wt = Real(1)
                for a in range(Self.D):
                    wt *= Real(0.75) if ((q >> a) & 1) == ((c >> a) & 1) else Real(0.25)
                d += wt * dist[n + (c & 1) + ((c >> 1) & 1) * sj + (c >> 2) * sk]
            sum += min(max(0.5 - 2 * d / self.dx, Real(0)), Real(1))
        return sum / Real(1 << Self.D)

    def _push_out[S: FluidSolids](mut self, solids: S, bodies: List[FluidBody], covers: List[_Cover]):
        """Particles that ended inside a solid go to its surface."""
        var near = List[Bool](length=len(self.mark), fill=False)
        for e in range(len(covers)):
            var c = self._face_cell(covers[e].axis, covers[e].face)
            var hi = c[0] if covers[e].axis == 0 else (c[1] if covers[e].axis == 1 else c[2])
            var n = self.nx if covers[e].axis == 0 else (self.ny if covers[e].axis == 1 else self.nz)
            var cell = (c[2] * self.ny + c[1]) * self.nx + c[0]
            if hi < n:
                near[cell] = True
            if hi > 0:
                near[cell - self._cell_step(covers[e].axis)] = True
        var lo = 0.5 * self.dx
        var hx = Real(self.nx) * self.dx - lo
        var hy = Real(self.ny) * self.dx - lo
        var hz = Real(self.nz) * self.dx - lo
        for q in range(len(self.px)):
            if not near[self._cell(self.px[q], self.py[q], self.pz[q])]:
                continue
            for b in range(len(bodies)):
                var at = bodies[b].to_shape(Vec3(self.px[q], self.py[q], self.pz[q], 0))
                var l = solids.lo(b)
                var h = solids.hi(b)
                if at[0] < l[0] or at[1] < l[1] or at[0] > h[0] or at[1] > h[1]:
                    continue
                if Self.D == 3 and (at[2] < l[2] or at[2] > h[2]):
                    continue
                var r = solids.probe(b, at)
                if r[0] >= 0:
                    continue
                var out = bodies[b]._rot(r[1], False) * (-r[0] + 0.01 * self.dx)
                self.px[q] = min(max(self.px[q] + out[0], lo), hx)
                self.py[q] = min(max(self.py[q] + out[1], lo), hy)
                comptime if Self.D == 3:
                    self.pz[q] = min(max(self.pz[q] + out[2], lo), hz)
                var p = Vec3(self.px[q], self.py[q], self.pz[q], 0)
                if solids.probe(b, bodies[b].to_shape(p))[0] > -0.1 * self.dx:
                    continue
                # the nearest side is against a wall of the tank: out along the axis that gets there first
                var step = 0.5 * self.dx
                var top = Vec3(hx, hy, hz, 0)
                var found = False
                for n in range(1, 2 * max(self.nx, max(self.ny, self.nz))):
                    for s in range(2 * Self.D):
                        var to = p
                        to[s // 2] += step * Real(n if s & 1 == 1 else -n)
                        if to[s // 2] < lo or to[s // 2] > top[s // 2] or solids.probe(b, bodies[b].to_shape(to))[0] < 0:
                            continue
                        self.px[q] = to[0]
                        self.py[q] = to[1]
                        self.pz[q] = to[2]
                        found = True
                        break
                    if found:
                        break

    def _surface(self) -> List[Real]:
        """For air cells beside water, how far the water of the nearest particle is from the cell's centre, in cells; 1e9
        elsewhere. `_REACH` makes a flat surface of 2 particles per cell and axis exact when it is on a cell boundary."""
        var phi = List[Real](length=len(self.mark), fill=1e9)
        var edge = List[Bool](length=len(self.mark), fill=False)
        for k in range(self.nz):
            for j in range(self.ny):
                for i in range(self.nx):
                    var c = (k * self.ny + j) * self.nx + i
                    if self.mark[c] != _WATER:
                        continue
                    for a in range(Self.D):
                        var at = i if a == 0 else (j if a == 1 else k)
                        var n = self.nx if a == 0 else (self.ny if a == 1 else self.nz)
                        var s = self._cell_step(a)
                        if at > 0 and self.mark[c - s] == _AIR:
                            edge[c] = True
                        if at < n - 1 and self.mark[c + s] == _AIR:
                            edge[c] = True
        var near = List[Real](length=len(self.mark), fill=1e9)
        for q in range(len(self.px)):
            var x = self.px[q] / self.dx
            var y = self.py[q] / self.dx
            var z = self.pz[q] / self.dx
            var c = self._cell(self.px[q], self.py[q], self.pz[q])
            if not edge[c]:
                continue
            var i = c % self.nx
            var j = (c // self.nx) % self.ny
            var k = c // (self.nx * self.ny)
            for a in range(-1, 2 * Self.D):
                var ci = i
                var cj = j
                var ck = k
                if a >= 0:
                    var d = 2 * (a & 1) - 1
                    if a < 2:
                        ci += d
                    elif a < 4:
                        cj += d
                    else:
                        ck += d
                    if ci < 0 or cj < 0 or ck < 0 or ci >= self.nx or cj >= self.ny or ck >= self.nz:
                        continue
                var ex = x - Real(ci) - 0.5
                var ey = y - Real(cj) - 0.5
                var ez = z - Real(ck) - 0.5 if Self.D == 3 else 0
                var to = (ck * self.ny + cj) * self.nx + ci
                near[to] = min(near[to], ex * ex + ey * ey + ez * ez)
        for c in range(len(phi)):
            if self.mark[c] == _AIR and near[c] < 1e8:
                phi[c] = Real(sqrt(near[c])) - _REACH
        return phi^

    def _flood(mut self, open: List[List[Real]], solid: List[Real], mut phi: List[Real]):
        """Cells a quarter or more covered or filled by solids, or alone in the water, that hold no particle become water when the water beside
        or above reaches them; from below only a gap of half a cell or less under something that closes it above. Left as
        air, such a gap under a hull has p = 0, and the water below it shoots up at the hull with g."""
        var need = List[Bool](length=len(self.mark), fill=False)
        var todo = List[Int]()
        for k in range(self.nz):
            for j in range(self.ny):
                for i in range(self.nx):
                    var c = (k * self.ny + j) * self.nx + i
                    if self.mark[c] == _WATER:
                        todo.append(c)
                        continue
                    var sum = Real(0)
                    var wet = 0
                    var all = 0
                    for a in range(Self.D):
                        var f = self._face(a, i, j, k)
                        sum += open[a][f] + open[a][f + self._face_step(a)]
                        var at = i if a == 0 else (j if a == 1 else k)
                        var n = self.nx if a == 0 else (self.ny if a == 1 else self.nz)
                        if at > 0:
                            all += 1
                            wet += 1 if self.mark[c - self._cell_step(a)] == _WATER else 0
                        if at < n - 1:
                            all += 1
                            wet += 1 if self.mark[c + self._cell_step(a)] == _WATER else 0
                    if wet == all:
                        self.mark[c] = _WATER
                        todo.append(c)
                    elif sum > 0 and (sum < 1.5 * Real(Self.D) or solid[c] > 0.25):
                        need[c] = True
        var head = 0
        while head < len(todo):
            var c = todo[head]
            head += 1
            var i = c % self.nx
            var j = (c // self.nx) % self.ny
            var k = c // (self.nx * self.ny)
            for s in range(2 * Self.D):
                if s == 3 and j < self.ny - 1:
                    var up1 = c + self.nx
                    if solid[up1] < 0.5 or open[1][self._face(1, i, j + 1, k) + self.nx] > 0:
                        continue
                var a = s // 2
                var up = s & 1
                var at = i if a == 0 else (j if a == 1 else k)
                var n = self.nx if a == 0 else (self.ny if a == 1 else self.nz)
                if (up == 0 and at == 0) or (up == 1 and at == n - 1):
                    continue
                var to = c + (self._cell_step(a) if up == 1 else -self._cell_step(a))
                if not need[to]:
                    continue
                var f = self._face(a, i, j, k) + (self._face_step(a) if up == 1 else 0)
                if open[a][f] <= 0:
                    continue
                need[to] = False
                self.mark[to] = _WATER
                # the surface runs on at the height it has next door
                if a != 1 and j < self.ny - 1 and self.mark[to + self.nx] == _AIR and phi[to + self.nx] > 1e8:
                    phi[to + self.nx] = phi[c + self.nx]
                todo.append(to)

    def _spread(mut self, open: List[List[Real]], solid: List[Real], phi: List[Real]):
        """Move particles from cells holding more than their volume to where there is room (module note)."""
        var nx = self.nx
        var ny = self.ny
        var nz = self.nz
        var nc = len(self.mark)
        var fill = List[Real](length=nc, fill=0)
        var none = List[Real](length=nc, fill=0)
        for q in range(len(self.px)):
            _splat[Self.D](fill, none, nx, ny, nz, self.dx, self.px[q], self.py[q], self.pz[q], 0.5, 0.5, 0.5, self.share)
        # the solids' part of each cell, spread the way the particles were
        var part = solid.copy()
        for a in range(Self.D):
            var step = self._cell_step(a)
            var n = nx if a == 0 else (ny if a == 1 else nz)
            var was = part.copy()
            for c in range(nc):
                var at = c % nx if a == 0 else ((c // nx) % ny if a == 1 else c // (nx * ny))
                part[c] = 0.75 * was[c] + 0.125 * (was[c - step] if at > 0 else was[c]) + 0.125 * (was[c + step] if at < n - 1 else was[c])
        var index = List[Int](length=nc, fill=-1)
        var cell_of = List[Int]()
        for c in range(nc):
            if self.mark[c] == _WATER:
                index[c] = len(cell_of)
                cell_of.append(c)
        var nw = len(cell_of)
        var op = _WaterLaplacian(2 * Self.D, nw)
        var rhs = List[Real](length=nw, fill=0)
        var most = Real(0)
        var airy = List[Bool](length=nw, fill=False)
        for q in range(nw):
            var c = cell_of[q]
            var i = c % nx
            var j = (c // nx) % ny
            var k = c // (nx * ny)
            var diag = Real(0)
            var deep = True
            for a in range(Self.D):
                var f = self._face(a, i, j, k)
                var at = i if a == 0 else (j if a == 1 else k)
                var n = nx if a == 0 else (ny if a == 1 else nz)
                for s in range(2):
                    if (s == 0 and at == 0) or (s == 1 and at == n - 1):
                        continue
                    var o = open[a][f + (self._face_step(a) if s == 1 else 0)]
                    var nb = c + (self._cell_step(a) if s == 1 else -self._cell_step(a))
                    if index[nb] >= 0:
                        op.off[2 * Self.D * q + 2 * a + s] = index[nb]
                        op.coef[2 * Self.D * q + 2 * a + s] = o
                        diag += o
                    else:
                        diag += o / self._theta(phi[nb])
                        deep = deep and o <= 0
            airy[q] = not deep
            op.diag[q] = diag
            var over = fill[c] + min(part[c], Real(1)) - 1
            if not deep:
                over = max(over, Real(0))
            if part[c] < 0.9:
                rhs[q] = min(max(over, Real(-0.25)), Real(0.25))
            most = max(most, abs(rhs[q]))
        if most < 0.01:
            return
        _balance(op, airy, rhs)
        var x = List[Real](length=nw, fill=0)
        _ = pcg_with(op, _WaterMic(op), rhs, x, 1e-2, 100)
        var psi = List[Real](length=nc, fill=0)
        for q in range(nw):
            psi[cell_of[q]] = x[q]
        # the shift across each face, in length
        var su = List[Real](length=len(self.u), fill=0)
        var sv = List[Real](length=len(self.v), fill=0)
        var sw = List[Real](length=len(self.w), fill=0)
        for c in range(nc):
            var i = c % nx
            var j = (c // nx) % ny
            var k = c // (nx * ny)
            for a in range(Self.D):
                var at = i if a == 0 else (j if a == 1 else k)
                if at == 0:
                    continue
                var l = c - self._cell_step(a)
                if self.mark[c] != _WATER and self.mark[l] != _WATER:
                    continue
                var f = self._face(a, i, j, k)
                if open[a][f] <= 0:
                    continue
                var d = psi[l] - psi[c]
                if self.mark[c] != self.mark[l]:
                    d = d / self._theta(phi[c] if self.mark[l] == _WATER else phi[l])
                d = min(max(d, Real(-0.5)), Real(0.5)) * self.dx
                if a == 0:
                    su[f] = d
                elif a == 1:
                    sv[f] = d
                else:
                    sw[f] = d
        var lo = 0.5 * self.dx
        var hx = Real(nx) * self.dx - lo
        var hy = Real(ny) * self.dx - lo
        var hz = Real(nz) * self.dx - lo
        for q in range(len(self.px)):
            var d = self._gather(su, sv, sw, self.px[q], self.py[q], self.pz[q])
            self.px[q] = min(max(self.px[q] + d[0], lo), hx)
            self.py[q] = min(max(self.py[q] + d[1], lo), hy)
            comptime if Self.D == 3:
                self.pz[q] = min(max(self.pz[q] + d[2], lo), hz)

    # -- the solve ---------------------------------------------------------------------------

    def _vel(self, axis: Int, q: Int) -> Real:
        return self.u[q] if axis == 0 else (self.v[q] if axis == 1 else self.w[q])

    def _project(mut self, dt: Real, open: List[List[Real]], covers: List[_Cover], phi: List[Real], mut bodies: List[FluidBody]) -> CgResult:
        """Without solids `open` and `phi` are empty: every face is open and p = 0 sits at the air cell's centre."""
        var nx = self.nx
        var ny = self.ny
        var nz = self.nz
        var nc = nx * ny * nz
        var solid = len(open) > 0
        var index = List[Int](length=nc, fill=-1)
        var cell_of = List[Int]()
        for c in range(nc):
            if self.mark[c] == _WATER:
                index[c] = len(cell_of)
                cell_of.append(c)
        var nw = len(cell_of)
        var op = _WaterLaplacian(2 * Self.D, nw)
        var rhs = List[Real](length=nw, fill=0)
        var free = not solid
        for q in range(nw):
            var c = cell_of[q]
            var i = c % nx
            var j = (c // nx) % ny
            var k = c // (nx * ny)
            var div = Real(0)
            var diag = Real(0)
            for a in range(Self.D):
                var f = self._face(a, i, j, k)
                var g = f + self._face_step(a)
                var af = open[a][f] if solid else Real(1)
                var ag = open[a][g] if solid else Real(1)
                if a == 0:
                    div = ag * self._vel(a, g) - af * self._vel(a, f)
                else:
                    div = div + ag * self._vel(a, g) - af * self._vel(a, f)
                var at = i if a == 0 else (j if a == 1 else k)
                var n = nx if a == 0 else (ny if a == 1 else nz)
                for s in range(2):
                    if (s == 0 and at == 0) or (s == 1 and at == n - 1):
                        continue
                    var o = af if s == 0 else ag
                    var nb = c - self._cell_step(a) if s == 0 else c + self._cell_step(a)
                    if index[nb] >= 0:
                        op.off[2 * Self.D * q + 2 * a + s] = index[nb]
                        op.coef[2 * Self.D * q + 2 * a + s] = o
                        diag += o
                    elif solid:
                        diag += o / self._theta(phi[nb])
                        free = free or o > 0
                    else:
                        diag += o
            op.diag[q] = diag
            rhs[q] = -(div / self.dx) * self.dx * self.dx / dt
        if solid:
            self._couple(dt, covers, index, bodies, op, rhs)
            if not free and nw > 0:
                # no surface: the pressure is known up to a constant, and only a net inflow of 0 can be met
                var mean = Float64(0)
                for q in range(nw):
                    mean += Float64(rhs[q])
                mean /= Float64(nw)
                for q in range(nw):
                    rhs[q] = Real(Float64(rhs[q]) - mean)
        var x = List[Real](length=nw, fill=0)
        for q in range(nw):
            x[q] = self.p[cell_of[q]]
        var r = pcg_with(op, _WaterMic(op), rhs, x, 1e-6, 4 * nw + 10)
        for c in range(nc):
            self.p[c] = 0
        for q in range(nw):
            self.p[cell_of[q]] = x[q]
        var s = dt / self.dx
        for k in range(nz):
            for j in range(ny):
                for i in range(nx):
                    var b = (k * ny + j) * nx + i
                    for a in range(Self.D):
                        if (i if a == 0 else (j if a == 1 else k)) == 0:
                            continue
                        var l = b - self._cell_step(a)
                        if self.mark[l] != _WATER and self.mark[b] != _WATER:
                            continue
                        var dp = self.p[b] - self.p[l]
                        if solid and self.mark[l] != self.mark[b]:
                            dp = dp / self._theta(phi[b] if self.mark[l] == _WATER else phi[l])
                        var f = self._face(a, i, j, k)
                        if a == 0:
                            self.u[f] -= s * dp
                        elif a == 1:
                            self.v[f] -= s * dp
                        else:
                            self.w[f] -= s * dp
        # the bodies' share: dt rho dx^(D-1) J p
        var unit = dt * self.density * (self.dx * self.dx if Self.D == 3 else self.dx)
        for b in range(len(op.bodies)):
            ref c = op.bodies[b]
            var f = Vec3(0)
            var t = Vec3(0)
            for e in range(len(c.row)):
                f += c.f[e] * x[c.row[e]]
                t += c.t[e] * x[c.row[e]]
            bodies[b].push(f * unit, t * unit)
        return r

    @staticmethod
    def _theta(air: Real) -> Real:
        """How far from a water centre to an air centre the surface is, from the air centre's distance to it."""
        return max(min(1 - air, Real(1)), _THETA_MIN)

    def _couple(self, dt: Real, covers: List[_Cover], index: List[Int], bodies: List[FluidBody], mut op: _WaterLaplacian, mut rhs: List[Real]):
        """The bodies' terms: their velocity in the divergence, their mass in the matrix."""
        var scale = self.density * (self.dx * self.dx * self.dx if Self.D == 3 else self.dx * self.dx)
        var slot = List[Int](length=len(rhs), fill=-1)
        var e = 0
        for b in range(len(bodies)):
            var c = _Coupling(bodies[b], scale)
            while e < len(covers) and covers[e].body == b:
                var a = covers[e].axis
                var at = self._face_cell(a, covers[e].face)
                var on = at[0] if a == 0 else (at[1] if a == 1 else at[2])
                var n = self.nx if a == 0 else (self.ny if a == 1 else self.nz)
                var cell = (at[2] * self.ny + at[1]) * self.nx + at[0]
                var fp = self._face_point(a, at[0], at[1], at[2])
                var axis = Vec3(Real(1) if a == 0 else Real(0), Real(1) if a == 1 else Real(0), Real(1) if a == 2 else Real(0), 0)
                var arm = cross(fp - bodies[b].pos, axis)
                var speed = dot(bodies[b].at(fp), axis)
                for side in range(2):
                    # side 0: the cell below the face, whose outward direction is +axis
                    if (side == 0 and on == 0) or (side == 1 and on == n):
                        continue
                    var q = index[cell - self._cell_step(a) if side == 0 else cell]
                    if q < 0:
                        continue
                    var s = covers[e].s if side == 0 else -covers[e].s
                    if slot[q] < 0:
                        slot[q] = len(c.row)
                        c.row.append(q)
                        c.f.append(Vec3(0))
                        c.t.append(Vec3(0))
                    c.f[slot[q]] += axis * s
                    c.t[slot[q]] += arm * s
                    rhs[q] -= s * speed * self.dx / dt
                e += 1
            for r in range(len(c.row)):
                slot[c.row[r]] = -1
            op.bodies.append(c^)

    def _solid_faces(mut self, open: List[List[Real]], covers: List[_Cover], bodies: List[FluidBody]):
        """A face with no open part, or one that only lets the pressure through, moves with what covers it."""
        for e in range(len(covers)):
            var a = covers[e].axis
            var q = covers[e].face
            if open[a][q] > _SEEP:
                continue
            var at = self._face_cell(a, q)
            var v = bodies[covers[e].body].at(self._face_point(a, at[0], at[1], at[2]))
            if a == 0:
                self.u[q] = v[0]
            elif a == 1:
                self.v[q] = v[1]
            else:
                self.w[q] = v[2]

    def _blur(self, axis: Int, mut f: List[Real]):
        """Every face of `axis` becomes the sum over the faces up to `_NEAR` away from it, along each direction in turn."""
        comptime W = 4
        var size = [self.nx + (1 if axis == 0 else 0), self.ny + (1 if axis == 1 else 0), self.nz + (1 if axis == 2 else 0)]
        var was = f.copy()
        var step = 1
        for a in range(Self.D):
            if a > 0:
                for q in range(len(f)):
                    was[q] = f[q]
            var line = step * size[a]
            for q in range(len(f)):
                f[q] = 0
            var to = f.unsafe_ptr()
            var of = was.unsafe_ptr()
            for first in range(0, len(f), line):
                for o in range(-min(_NEAR, size[a] - 1), min(_NEAR, size[a] - 1) + 1):
                    var q = first + max(-o, 0) * step
                    var end = first + (size[a] - max(o, 0)) * step
                    while q + W <= end:
                        to.unsafe_store(q, to.unsafe_load[width=W](q) + of.unsafe_load[width=W](q + o * step))
                        q += W
                    while q < end:
                        to.unsafe_store(q, to.unsafe_load[width=1](q) + of.unsafe_load[width=1](q + o * step))
                        q += 1
            step = line

    def _owed(self, axis: Int, dt: Real, open: List[List[Real]], phi: List[Real], weight: List[Real], was: List[Real], now: List[Real]) -> List[Real]:
        """`now`, the velocities at the faces across `axis`, plus what makes the particles get what the pressure gave the water.

        A face's change of velocity acts on the open part of the face in the solve, but on the weight of the particles
        around it when they take it over. The difference, summed over the faces, is momentum from nowhere: 3 % of a thrown
        box of 12 cells, 19 % of one of 6 in 3-D, 80 % of a light slow one. It is handed to the water within `_NEAR` cells
        in proportion to its weight, so the sum is exact. What gravity did is left out: still and falling water owe nothing."""
        var n = len(now)
        if axis >= Self.D:
            return now.copy()
        var due = List[Real](length=n, fill=0)
        var takes = List[Real](length=n, fill=0)
        var w = self.nx + (1 if axis == 0 else 0)
        var h = self.ny + (1 if axis == 1 else 0)
        var last = self.nx if axis == 0 else (self.ny if axis == 1 else self.nz)
        var back = self._cell_step(axis)
        var pull = self.gravity * dt if axis == 1 else Real(0)
        for k in range(self.nz + (1 if axis == 2 else 0)):
            for j in range(h):
                for i in range(w):
                    var q = (k * h + j) * w + i
                    var got = weight[q] * self.share
                    var on = i if axis == 0 else (j if axis == 1 else k)
                    var wall = on == 0 or on == last
                    var a = Real(0) if wall else open[axis][q]
                    if a > _SEEP:
                        takes[q] = got
                    else:
                        a = 0
                    # along gravity what goes beyond one step of it either way: 0 for still and for falling water
                    var d = now[q] - was[q]
                    d = min(d + pull, Real(0)) + max(d - pull, Real(0))
                    if d == 0:
                        continue
                    if a > 0:
                        var hi = (k * self.ny + j) * self.nx + i
                        var lo = hi - back
                        if self.mark[hi] != self.mark[lo]:
                            a *= self._theta(phi[lo] if self.mark[hi] == _WATER else phi[hi])
                        elif self.mark[hi] != _WATER:
                            a *= got  # no pressure acts here: only the covered part owes
                    due[q] = (a - got) * d
        var near = takes.copy()
        self._blur(axis, near)
        for q in range(n):
            due[q] = due[q] / near[q] if near[q] > 1e-6 else Real(0)
        self._blur(axis, due)
        for q in range(n):
            due[q] = now[q] + (due[q] if takes[q] > 0 else Real(0))
        return due^

    # -- step --------------------------------------------------------------------------------

    def step(mut self, dt: Real) raises:
        var none = List[FluidBody]()
        self.step_with(NoSolids(), none, dt)

    def step_with[S: FluidSolids](mut self, solids: S, mut bodies: List[FluidBody], dt: Real) raises:
        """One step with solid `k` of `solids` moving as `bodies[k]`. A body that can be pushed (`inv_mass` > 0) falls with
        the water's gravity, takes the pressure, and is moved along; its `impulse` and `spin` are the water's part."""
        if not (dt > 0):
            raise Error("FlipWater.step: dt must be > 0")
        var open = List[List[Real]]()
        var covers = List[_Cover]()
        var solid = List[Real]()
        self._advect(dt)
        if len(bodies) > 0:
            for b in range(len(bodies)):
                bodies[b].move(dt)
            self._cover(solids, bodies, open, covers, solid)
            self._push_out(solids, bodies, covers)
            self._mark()
            var gap = self._surface()
            self._flood(open, solid, gap)
            self._spread(open, solid, gap)
            self._push_out(solids, bodies, covers)
        var weight = self._to_grid()
        var u0 = self.u.copy()
        var v0 = self.v.copy()
        var w0 = self.w.copy()
        for q in range(len(self.v)):
            self.v[q] -= self.gravity * dt
        for b in range(len(bodies)):
            if bodies[b].inv_mass > 0:
                bodies[b].vel[1] -= self.gravity * dt
                bodies[b].vel += bodies[b].fall * dt
        self._walls()
        self._mark()
        var phi = List[Real]()
        if len(bodies) > 0:
            phi = self._surface()
            self._flood(open, solid, phi)
        self.last = self._project(dt, open, covers, phi, bodies)
        self._walls()
        if len(bodies) > 0:
            self._solid_faces(open, covers, bodies)
        var told = List[List[Real]]()
        if len(bodies) > 0:
            told = [
                self._owed(0, dt, open, phi, weight[0], u0, self.u),
                self._owed(1, dt, open, phi, weight[1], v0, self.v),
                self._owed(2, dt, open, phi, weight[2], w0, self.w),
            ]
        var flip = self.flip * _CALM if len(bodies) > 0 else self.flip
        for k in range(len(self.px)):
            var x = self.px[k]
            var y = self.py[k]
            var z = self.pz[k]
            var g = self._gather(told[0], told[1], told[2], x, y, z) if len(told) > 0 else self._gather(self.u, self.v, self.w, x, y, z)
            var o = self._gather(u0, v0, w0, x, y, z)
            self.pu[k] = flip * (self.pu[k] + g[0] - o[0]) + (1 - flip) * g[0]
            self.pv[k] = flip * (self.pv[k] + g[1] - o[1]) + (1 - flip) * g[1]
            comptime if Self.D == 3:
                self.pw[k] = flip * (self.pw[k] + g[2] - o[2]) + (1 - flip) * g[2]

    def max_dt(self, cfl: Real = 1.0) -> Real:
        var m = Real(0)
        for k in range(len(self.pu)):
            m = max(m, abs(self.pu[k]) + abs(self.pv[k]) + abs(self.pw[k]))
        return cfl * self.dx / m if m > 0 else Real(1e30)


comptime FlipWater3 = FlipWater[3]
"""3-D FLIP water. The older 2-D one, `physics.flip.FlipWater2`, samples the grid in another order and keeps its results."""
