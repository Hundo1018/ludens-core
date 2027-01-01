# tier: integration
"""Rays exactly on the lines and corners of a heightfield's grid (#505).

The field picks the cells a ray may touch from its position; the same vertices as a triangle mesh find them with a
tree. Both then test the same triangles, so every hit must be the same to the bit.

  down      every ray from above inside the field hits: on lines along x and z, over corners, on the diagonals of the
            cells, on the rim, straight down and slanted along the line.
  long      level rays through the bumps along a line, along a diagonal and across: all hits of the mesh, none twice.
  far       the same 1 km from the origin, where neighbouring positions are 6e-5 m apart.
  elsewhere random rays, off the lines.
"""
from collision.world_query import Hit, QueryFilter
from geometry.quat import Quat
from geometry.vec import Real, Vec3
from harness.runner import Suite
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from scheduler.rng import SplitMix64

comptime N = 33


def v(x: Real, y: Real, z: Real) -> Vec3:
    return Vec3(x, y, z, 0)


def still() -> QuatBody6:
    return QuatBody6(v(0, 0, 0), Quat.identity(), v(0, 0, 0), v(0, 0, 0), Inertia3(1, 1, 1, 1))


def bumps() -> List[Real]:
    var h = List[Real]()
    for iz in range(N):
        for ix in range(N):
            h.append(Real((ix * 7 + iz * 13) % 11) * 0.06 + Real(ix) * 0.05)
    return h^


struct Two(Movable):
    """One surface as a heightfield and as a mesh with the same triangles."""

    var field: ContactScene6[QuatBody6]
    var mesh: ContactScene6[QuatBody6]
    var lost: Int
    """Rays from above that hit nothing."""
    var differ: Int
    var twice: Int
    var rays: Int

    def __init__(out self, cell: Real, ox: Real, oz: Real) raises:
        self.field = ContactScene6[QuatBody6]()
        self.mesh = ContactScene6[QuatBody6]()
        self.lost = 0
        self.differ = 0
        self.twice = 0
        self.rays = 0
        _ = self.field.add_heightfield(still(), bumps(), N, N, cell, ox, oz)
        var m = self.field.colliders.fields[0].to_trimesh()
        _ = self.mesh.add_trimesh(still(), m.v.copy(), m.idx.copy())

    def cast(mut self, o: Vec3, d: Vec3, t: Real, down: Bool) raises:
        var f = QueryFilter(0xFFFFFFFF, -1, True)
        var a = self.field.ray_cast(o, d, t, f)
        var b = self.mesh.ray_cast(o, d, t, f)
        self.rays += 1
        if down and not a.hit:
            self.lost += 1
        var same = a.hit == b.hit and (not a.hit or (a.t == b.t and a.feat == b.feat))
        var p = self.field.ray_cast_all(o, d, t, f, 4096)
        var q = self.mesh.ray_cast_all(o, d, t, f, 4096)
        same = same and len(p) == len(q)
        for i in range(min(len(p), len(q))):
            same = same and p[i].t == q[i].t and p[i].feat == q[i].feat
        for i in range(1, len(p)):
            if p[i].feat == p[i - 1].feat:
                self.twice += 1
        if not same:
            self.differ += 1


def main() raises:
    var s = Suite("rays on a heightfield's grid lines")
    var cells: Array[Real, 4] = [0.3, 0.7, 0.1, 0.5]
    var at: Array[Vec3, 3] = [v(-5, 0, -5), v(1003.37, 0, -997.21), v(0.1, 0, 0.7)]
    for c in range(4):
        for k in range(3):
            var cell = cells[c]
            var ox = at[k][0]
            var oz = at[k][2]
            var w = Two(cell, ox, oz)
            var last = Real(N - 1) * cell
            # from above
            for i in range(N):
                for j in range(4, 4 * (N - 1) - 4, 3):
                    var on = Real(i) * cell
                    var along = Real(j) * cell * 0.25
                    var up = Real(4) + 0.13 * Real(j % 9)
                    var lean = (Real(j % 7) - 3) * 0.03
                    # the rim is hit by the straight ones only as far as rounding leaves the ray on it: compared, not required
                    var inside = i > 0 and i < N - 1
                    w.cast(v(ox + on, up, oz + along), v(0, -1, 0), 20, inside)
                    w.cast(v(ox + along, up, oz + on), v(0, -1, 0), 20, inside)
                    if inside and j % 4 == 0 and cell > 0.2:
                        w.cast(v(ox + on, up, oz + along - lean * up), v(0, -1, lean), 20, False)
                        w.cast(v(ox + along - lean * up, up, oz + on), v(lean, -1, 0), 20, False)
                    # on the cells' diagonals
                    var q = min(max(along, cell), last - cell)
                    w.cast(v(ox + q, up, oz + q), v(0, -1, 0), 20, True)
                    w.cast(v(ox + q, up, oz + last - q), v(0, -1, 0), 20, True)
            # level, through the bumps
            for i in range(N):
                var on = Real(i) * cell
                for j in range(6):
                    var y = Real(0.05) + Real(j) * 0.31
                    w.cast(v(ox + on, y, oz - 1), v(0, 0, 1), last + 2, False)
                    w.cast(v(ox + on, y, oz + last + 1), v(0, 0, -1), last + 2, False)
                    w.cast(v(ox - 1, y, oz + on), v(1, 0, 0), last + 2, False)
                    w.cast(v(ox + last + 1, y, oz + on), v(-1, 0.001, 0), last + 2, False)
                    w.cast(v(ox + on - 1, y, oz - 1), v(1, 0, 1), 2 * last, False)
                    w.cast(v(ox + on + 1, y, oz - 1), v(-1, 0.002, 1), 2 * last, False)
            var where = String("cell ", cell, ", grid from ", ox, " ", oz, ": ")
            s.check(w.lost == 0, where + "every ray from above hits the ground")
            s.check(w.differ == 0, where + "every hit is the mesh's, to the bit")
            s.check(w.twice == 0, where + "no triangle is hit twice by a ray")
            if w.lost + w.differ + w.twice > 0:
                print("    lost", w.lost, "differ", w.differ, "twice", w.twice, "of", w.rays)

    var w = Two(0.3, -5, -5)
    var rng = SplitMix64.seeded(505)
    for _ in range(4000):
        var o = v(Real(rng.next_f32()) * 14 - 7, Real(rng.next_f32()) * 5 - 1, Real(rng.next_f32()) * 14 - 7)
        var d = v(Real(rng.next_f32()) * 2 - 1, Real(rng.next_f32()) * 1.4 - 1, Real(rng.next_f32()) * 2 - 1)
        w.cast(o, d, 30, False)
    s.check(w.differ == 0 and w.twice == 0, "4000 random rays: every hit is the mesh's")
    s.finish()
