# tier: component
"""`Lbm.collide` takes several cells at a time and `Lbm.stream` copies whole rows (issue #376). Both must give what the
one-cell-at-a-time method gives, bit for bit. The reference below is that method, written from the definitions.
Where the target has FMA (aarch64, skylake) the compiler fuses the two forms differently, so there they are compared
within `FUSED_TOL`.

  1. Lattices whose sides are not multiples of the lane count (1, 3, 5, 8, 17 cells), periodic and tunnel, with a body
     force, plain and with the Smagorinsky model, empty, with a wall, with a ball and with single solid cells: every
     distribution and the force on the solids after 6 steps.
  2. Cells without mass, with negative mass and with a density that is not a number, next to ordinary ones in the same
     group of lanes: the first two keep their values, the last spreads.
"""

from std.math import sqrt
from std.sys import CompilationTarget
from harness.runner import Suite
from geometry.vec import Real, Vec3
from scheduler.rng import Rng, SplitMix64
from fluid.d3q19 import Q
from fluid.lbm import Lbm, Cell, Boundary


struct Reference(Movable):
    """One cell at a time. `f` is [direction][cell], as in `Lbm`."""

    var f: List[Real]
    var force: Vec3

    def __init__(out self, l: Lbm):
        self.f = l.f.copy()
        self.force = Vec3(0, 0, 0, 0)

    def collide(mut self, l: Lbm):
        var n = l.cells()
        for c in range(n):
            if l.flag[c] != .fluid:
                continue
            var rho = Real(0)
            var u = [Real(0), Real(0), Real(0)]
            for i in range(Q):
                var v = self.f[i * n + c]
                rho += v
                u[0] += v * Real(l.ex[i])
                u[1] += v * Real(l.ey[i])
                u[2] += v * Real(l.ez[i])
            if rho <= 0:
                continue
            for k in range(3):
                u[k] /= rho
            if l.force_x != 0:
                u[0] += l.tau * l.force_x / rho
            var rate = Real(1) / l.tau
            if l.smagorinsky > 0:
                var q = [Real(0), Real(0), Real(0), Real(0), Real(0), Real(0)]  # xx yy zz xy xz yz
                for i in range(Q):
                    var neq = self.f[i * n + c] - l._feq(i, rho, u[0], u[1], u[2])
                    var e = [Real(l.ex[i]), Real(l.ey[i]), Real(l.ez[i])]
                    q[0] += e[0] * e[0] * neq
                    q[1] += e[1] * e[1] * neq
                    q[2] += e[2] * e[2] * neq
                    q[3] += e[0] * e[1] * neq
                    q[4] += e[0] * e[2] * neq
                    q[5] += e[1] * e[2] * neq
                var size = sqrt(2 * (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + 2 * (q[3] * q[3] + q[4] * q[4] + q[5] * q[5])))
                var cd = l.smagorinsky * l.smagorinsky
                rate = Real(1) / (0.5 * (l.tau + sqrt(l.tau * l.tau + 18 * Real(1.4142135) * cd * size / rho)))
            for i in range(Q):
                var v = self.f[i * n + c]
                self.f[i * n + c] = v + (l._feq(i, rho, u[0], u[1], u[2]) - v) * rate

    def stream(mut self, l: Lbm):
        var n = l.cells()
        var g = l.g.copy()  # a solid cell is not written: it keeps what the solver's other buffer holds
        self.force = Vec3(0, 0, 0, 0)
        for c in range(n):
            if l.flag[c] == .solid:
                continue
            var x = c % l.nx
            var y = c // l.nx % l.ny
            var z = c // (l.nx * l.ny)
            for i in range(Q):
                var sx = x - l.ex[i]
                if l.mode == .tunnel and (sx < 0 or sx >= l.nx):
                    g[i * n + c] = self.f[i * n + c]
                    continue
                var src = l.idx((sx + l.nx) % l.nx, (y - l.ey[i] + l.ny) % l.ny, (z - l.ez[i] + l.nz) % l.nz)
                if l.flag[src] == .solid:
                    var back = self.f[l.opp[i] * n + c]
                    g[i * n + c] = back
                    self.force[0] -= 2 * Real(l.ex[i]) * back
                    self.force[1] -= 2 * Real(l.ey[i]) * back
                    self.force[2] -= 2 * Real(l.ez[i]) * back
                else:
                    g[i * n + c] = self.f[i * n + src]
        self.f = g^


comptime FUSED = not CompilationTarget.is_x86() or CompilationTarget.has_fma()
comptime FUSED_TOL = Real(2e-5)  # measured 3.3e-6 on skylake; a value of a wrong cell differs by about 1e-2


def _same(a: Real, b: Real, mut worst: Real) -> Bool:
    if a.to_bits() == b.to_bits() or (a != a and b != b):
        return True
    worst = max(worst, abs(a - b))
    return FUSED and abs(a - b) <= FUSED_TOL  # False when only one is not a number


def _differ(l: Lbm, r: Reference, mut worst: Real) -> Int:
    var bad = 0
    for q in range(len(l.f)):
        if not _same(l.f[q], r.f[q], worst):
            bad += 1
    if not (_same(l.fx, r.force[0], worst) and _same(l.fy, r.force[1], worst) and _same(l.fz, r.force[2], worst)):
        bad += 1
    return bad


def _lattice(nx: Int, ny: Int, nz: Int, mode: Boundary, mut rng: SplitMix64) -> Lbm:
    var l = Lbm(nx, ny, nz, 0.01, mode)
    l.init_uniform(1, 0.05, 0.01, -0.02)
    for q in range(len(l.f)):
        l.f[q] *= Real(0.9 + 0.2 * rng.next_f32())
    return l^


def main() raises:
    var s = Suite("lbm_lanes")
    var rng = SplitMix64.seeded(376)
    var worst = Real(0)  # largest difference of all comparisons
    for size in [(1, 1, 1), (3, 5, 1), (5, 1, 3), (8, 8, 8), (17, 5, 9)]:
        var bad = 0
        var runs = 0
        for tunnel in [False, True]:
            if tunnel and size[0] < 2:
                continue  # a tunnel needs an inlet and an outlet cell
            for les in [Real(0), Real(0.17)]:
                for solids in range(4):  # none, a wall, a ball, single cells
                    var l = _lattice(size[0], size[1], size[2], Boundary.tunnel if tunnel else Boundary.periodic, rng)
                    l.smagorinsky = les
                    l.force_x = 1e-4 if solids % 2 == 0 else 0
                    if solids == 1:
                        l.set_solid_box(Vec3(0, 0, 0, 0), Vec3(Real(size[0]), 0, Real(size[2]), 0))
                    elif solids == 2:
                        l.set_solid_sphere(Real(size[0]) * 0.4, Real(size[1]) * 0.5, Real(size[2]) * 0.5, 2.2)
                    elif solids == 3:
                        for _ in range(3):
                            l.flag[Int(rng.next_f32() * Float32(l.cells()))] = .solid
                    var r = Reference(l)
                    for _ in range(6):
                        r.collide(l)
                        r.stream(l)
                        l.collide()
                        l.stream()
                        bad += _differ(l, r, worst)
                    runs += 1
        s.eqi(bad, 0, String(t"{size[0]} x {size[1]} x {size[2]}: {runs} lattices x 6 steps, values that differ from one cell at a time"))

    # broken cells in the same group of lanes as ordinary ones
    var l = _lattice(9, 2, 2, .periodic, rng)
    var n = l.cells()
    for i in range(Q):
        l.set_at(i, 1, 0)
        l.set_at(i, 2, -0.1)
    l.set_at(4, 3, Real(0) / Real(0))
    var r = Reference(l)
    r.collide(l)
    l.collide()
    var kept = True
    var spread = True
    for i in range(Q):
        kept = kept and l.at(i, 1) == 0 and l.at(i, 2) == Real(-0.1)
        spread = spread and l.at(i, 3) != l.at(i, 3)
    s.check(kept, "a cell with no mass or negative mass keeps its values")
    s.check(spread, "a density that is not a number spreads over the cell")
    var bad = 0
    for q in range(Q * n):
        if not _same(l.f[q], r.f[q], worst):
            bad += 1
    s.eqi(bad, 0, "values that differ from one cell at a time, broken cells")
    s.finish()
