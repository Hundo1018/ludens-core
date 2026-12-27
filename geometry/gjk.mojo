"""GJK boolean intersection for convex shapes in 2D and 3D.

A convex shape is a cloud of points; its `support(dir)` is the farthest point
along `dir`. GJK walks a simplex over the Minkowski difference A-B, steering it
toward the origin; if the simplex can enclose the origin the shapes intersect.

One toolchain quirk shapes the data structures here:
  * `comptime if dim` does not refine `dim` to a literal in types, so every helper
    is `[dim]`-generic and dim-specific ops (cross/perp) sit behind `comptime if`.
The search itself runs in `Float64`: near the face of a large triangle the cross
products of the simplex lose the gap in Float32 (3319 of 4000 boxes 1 mm above a
34 m triangle were called overlapping, #330).
Perpendicular search directions use the triple product tprod(a,b,c)=b*(a.c)-c*(a.b).
"""

from diag.local_list import LocalList
from .vec import WorldType, Real, Vec3, dot, PadW


comptime _Vec[dim: Int] = SIMD[WorldType, PadW[dim]]
comptime _Wide[dim: Int] = SIMD[DType.float64, PadW[dim]]


trait Support3:
    """A 3D convex shape given by its support mapping (ROADMAP 17.52).

    `support_point(d)` is a point of the shape farthest along `d` (any one
    when several tie); `center_point()` is any interior point (EPA orients
    its normal from A's centre to B's). Point clouds (`ConvexPoly[3]`) and
    analytic shapes (`geometry.support`: ellipsoid, cylinder, box) both
    implement it, and `geometry.epa.epa3` / `geometry.gjk_distance.
    support_distance` run on either -- no sampling of round shapes."""

    def support_point(self, d: Vec3) -> Vec3:
        ...

    def center_point(self) -> Vec3:
        ...


struct ConvexPoly[dim: Int](Copyable, Movable, Support3):
    """Convex shape as a point cloud (its convex hull is what matters).

    Build with `add()`.
    """

    var points: LocalList[_Vec[Self.dim], 32]

    def __init__(out self):
        self.points = LocalList[_Vec[Self.dim], 32]()

    def add(mut self, p: _Vec[Self.dim]):
        self.points.append(p)

    def __len__(self) -> Int:
        return len(self.points)

    def support(self, dir: _Vec[Self.dim]) -> _Vec[Self.dim]:
        var best = self.points[0]
        var best_d = dot(best, dir)
        for i in range(1, len(self.points)):
            var d = dot(self.points[i], dir)
            if d > best_d:
                best_d = d
                best = self.points[i]
        return best

    def support_point(self, d: Vec3) -> Vec3:
        """`Support3` (3D only: other dims never reach a 3D query)."""
        comptime if Self.dim == 3:
            return rebind[Vec3](self.support(rebind[_Vec[Self.dim]](d)))
        else:
            var dd = _Vec[Self.dim](0)
            comptime for k in range(Self.dim):
                dd[k] = d[k]
            var r = self.support(dd)
            var o = Vec3(0, 0, 0, 0)
            comptime for k in range(Self.dim):
                o[k] = r[k]
            return o

    def center_point(self) -> Vec3:
        """`Support3`: the vertex average."""
        var c = _Vec[Self.dim](0)
        for i in range(len(self.points)):
            c += self.points[i]
        c = c / Real(len(self.points))
        var o = Vec3(0, 0, 0, 0)
        comptime for k in range(min(Self.dim, 3)):
            o[k] = c[k]
        return o


@fieldwise_init
struct Simplex[dim: Int](Copyable, Movable):
    """Up to 4 points held in explicit fields (`pa` is the most recent / "A")."""

    var pa: _Wide[Self.dim]
    var pb: _Wide[Self.dim]
    var pc: _Wide[Self.dim]
    var pd: _Wide[Self.dim]
    var n: Int

    @staticmethod
    def with1(a: _Wide[Self.dim]) -> Self:
        return Self(a, a, a, a, 1)

    def push(mut self, p: _Wide[Self.dim]):
        self.pd = self.pc
        self.pc = self.pb
        self.pb = self.pa
        self.pa = p
        if self.n < 4:
            self.n += 1

    def set2(mut self, a: _Wide[Self.dim], b: _Wide[Self.dim]):
        self.pa = a
        self.pb = b
        self.n = 2

    def set3(mut self, a: _Wide[Self.dim], b: _Wide[Self.dim], c: _Wide[Self.dim]):
        self.pa = a
        self.pb = b
        self.pc = c
        self.n = 3


def _tprod[dim: Int](a: _Wide[dim], b: _Wide[dim], c: _Wide[dim]) -> _Wide[dim]:
    """Vector triple product a x (b x c) = b*(a.c) - c*(a.b)."""
    return b * _dot[dim](a, c) - c * _dot[dim](a, b)


def _perp[dim: Int](ab: _Wide[dim]) -> _Wide[dim]:
    var r = _Wide[dim](0)
    r[0] = -ab[1]
    r[1] = ab[0]
    return r


def _dot[dim: Int](a: _Wide[dim], b: _Wide[dim]) -> Float64:
    return (a * b).reduce_add()


def _cross[dim: Int](a: _Wide[dim], b: _Wide[dim]) -> _Wide[dim]:
    var r = _Wide[dim](0)
    r[0] = a[1] * b[2] - a[2] * b[1]
    r[1] = a[2] * b[0] - a[0] * b[2]
    r[2] = a[0] * b[1] - a[1] * b[0]
    return r


def _farthest[dim: Int](p: ConvexPoly[dim], dir: _Wide[dim]) -> _Wide[dim]:
    var best = p.points[0].cast[DType.float64]()
    var best_d = _dot[dim](best, dir)
    for i in range(1, len(p.points)):
        var q = p.points[i].cast[DType.float64]()
        var d = _dot[dim](q, dir)
        if d > best_d:
            best_d = d
            best = q
    return best


def _mink[dim: Int](
    a: ConvexPoly[dim], b: ConvexPoly[dim], dir: _Wide[dim]
) -> _Wide[dim]:
    """Support of the Minkowski difference A-B: the farthest corners are looked for in `Float64` as well, since a
    direction rounded to `Real` can pick a corner of a 30 m triangle that is millimetres short."""
    return _farthest[dim](a, dir) - _farthest[dim](b, -dir)


@fieldwise_init
struct GjkHit[dim: Int](Copyable, Movable):
    """Result of `gjk_query`: whether the shapes intersect plus the terminating
    simplex (used as EPA's seed polytope when there is a hit)."""

    var hit: Bool
    var simplex: Simplex[Self.dim]


def gjk_query[dim: Int](a: ConvexPoly[dim], b: ConvexPoly[dim]) -> GjkHit[dim]:
    """GJK that also returns the final simplex (see `gjk_intersect` for the test)."""
    var d = _Wide[dim](0)
    d[0] = 1  # arbitrary initial direction
    var s = Simplex[dim].with1(_mink(a, b, d))
    d = -s.pa

    for _ in range(64):
        if _dot[dim](d, d) == 0:
            return GjkHit[dim](True, s.copy())  # origin already on the simplex
        var p = _mink(a, b, d)
        if _dot[dim](p, d) < 0:
            return GjkHit[dim](False, s.copy())  # no support past origin -> separated
        s.push(p)
        if _do_simplex[dim](s, d):
            return GjkHit[dim](True, s.copy())
    return GjkHit[dim](False, s.copy())


def gjk_intersect[dim: Int](a: ConvexPoly[dim], b: ConvexPoly[dim]) -> Bool:
    return gjk_query[dim](a, b).hit


def _do_simplex[dim: Int](mut s: Simplex[dim], mut d: _Wide[dim]) -> Bool:
    if s.n == 2:
        return _line[dim](s, d)
    comptime if dim == 2:
        return _triangle2[dim](s, d)
    else:
        if s.n == 3:
            return _triangle3[dim](s, d)
        return _tetra3[dim](s, d)


def _line[dim: Int](mut s: Simplex[dim], mut d: _Wide[dim]) -> Bool:
    var a = s.pa
    var b = s.pb
    var ab = b - a
    var ao = -a
    d = _tprod[dim](ab, ao, ab)
    if _dot[dim](d, d) == 0:
        d = _perp[dim](ab)  # origin on the segment: pick a perpendicular
    return False


def _triangle2[dim: Int](mut s: Simplex[dim], mut d: _Wide[dim]) -> Bool:
    var a = s.pa
    var b = s.pb
    var c = s.pc
    var ao = -a
    var ab = b - a
    var ac = c - a
    # Across each edge, away from the third corner. The last two arguments used to be the same vector: b x b = 0, so no
    # triangle ever sent the search on (#330).
    var ab_perp = -_tprod[dim](ab, ac, ab)
    var ac_perp = -_tprod[dim](ac, ab, ac)
    if _dot[dim](ab_perp, ao) > 0:
        s.set2(a, b)
        d = ab_perp
        return False
    if _dot[dim](ac_perp, ao) > 0:
        s.set2(a, c)
        d = ac_perp
        return False
    return True  # origin inside the triangle


def _triangle3[dim: Int](mut s: Simplex[dim], mut d: _Wide[dim]) -> Bool:
    var a = s.pa
    var b = s.pb
    var c = s.pc
    var ao = -a
    var ab = b - a
    var ac = c - a
    var abc = _cross[dim](ab, ac)

    if _dot[dim](_cross[dim](abc, ac), ao) > 0:
        if _dot[dim](ac, ao) > 0:
            s.set2(a, c)
            d = _tprod[dim](ac, ao, ac)
            return False
        s.set2(a, b)
        return _line[dim](s, d)
    if _dot[dim](_cross[dim](ab, abc), ao) > 0:
        s.set2(a, b)
        return _line[dim](s, d)
    if _dot[dim](abc, ao) > 0:
        s.set3(a, b, c)
        d = abc
    else:
        s.set3(a, c, b)
        d = -abc
    return False


def _tetra3[dim: Int](mut s: Simplex[dim], mut d: _Wide[dim]) -> Bool:
    var a = s.pa
    var b = s.pb
    var c = s.pc
    var dd = s.pd
    var ao = -a
    var ab = b - a
    var ac = c - a
    var ad = dd - a
    var abc = _cross[dim](ab, ac)
    var acd = _cross[dim](ac, ad)
    var adb = _cross[dim](ad, ab)

    if _dot[dim](abc, ao) > 0:
        s.set3(a, b, c)
        return _triangle3[dim](s, d)
    if _dot[dim](acd, ao) > 0:
        s.set3(a, c, dd)
        return _triangle3[dim](s, d)
    if _dot[dim](adb, ao) > 0:
        s.set3(a, dd, b)
        return _triangle3[dim](s, d)
    return True  # origin enclosed by the tetrahedron
