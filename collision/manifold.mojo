"""Contact manifolds: multi-point contact geometry for angular dynamics.

`Contact[dim]` (narrowphase.mojo) answers hit/normal/depth — enough for linear
response but not for torque: rotational dynamics needs to know WHERE the bodies
touch. `ContactManifold[dim]` carries up to four contact points (positions plus
per-point depths) sharing one normal, and `summary()` collapses back to a
`Contact` so parity against the single-point path stays checkable.

`ManifoldNarrowPhase` is the swap seam, mirroring `NarrowPhase` (per-proxy
registry, `test_manifold(a, b)`). First implementation:

  * `AABBManifoldNarrowPhase[dim]` — for axis-aligned boxes the contact patch
    is the overlap region's slab on the min-penetration axis: its corners over
    the other axes, at the slab centre on the contact axis. 2 points in 2D,
    4 points in 3D; every point carries the same axis overlap as depth.
  * `SATManifoldNarrowPhase` — 2D convex polygons: SAT axis + reference/
    incident edge clipping (`geometry/clip.mojo`), 1-2 points with per-point
    depths (2 for face-face, 1 for corner-face).
  * `OBBManifoldNarrowPhase` — 2D oriented boxes: the analytic 4-axis OBB test
    for the axis, then the same clipping over `to_polygon()`.
  * `GjkManifoldNarrowPhase` — 3D convex shapes: GJK + witness-tracking EPA
    (`geometry/epa.mojo`), one contact point at the witness midpoint.
  * `box_box_manifold` — ROTATED 3D boxes: 15-axis SAT (6 faces + 9 edge
    crosses, faces preferred within 5% to avoid axis flip jitter), then
    reference-face / incident-face quad clipping for face contacts (up to 4
    deepest points, per-point depth) or closest-point-of-edges for edge-edge.
    This is what gives tilted boxes their restoring torque — an axis-aligned
    manifold cannot (see ROADMAP 2.1 diagnosis).
"""

from diag.local_list import LocalList
from std.math import sqrt
from geometry.trig import cos, sin
from geometry.vec import WorldType, Real, Vec2, Vec3, dot, length, PadW, cross
from geometry.aabb import AABB
from geometry.shape import Polygon
from geometry.quickhull import convex_hull_2d
from geometry.sat import SATResult, sat_collide
from geometry.obb import OBB, obb_collide
from .clip import best_edge, clip_manifold
from geometry.gjk import ConvexPoly
from geometry.epa import epa_witness3
from .narrowphase import Contact


struct ContactManifold[dim: Int](Copyable, ImplicitlyCopyable, Movable):
    comptime MAX: Int = 4
    var hit: Bool
    var normal: SIMD[WorldType, PadW[Self.dim]]  # points from a -> b
    var count: Int
    var points: Array[SIMD[WorldType, PadW[Self.dim]], Self.MAX]
    var depths: Array[Real, Self.MAX]

    def __init__(out self):
        self.hit = False
        self.normal = SIMD[WorldType, PadW[Self.dim]](0)
        self.count = 0
        self.points = Array[SIMD[WorldType, PadW[Self.dim]], Self.MAX](
            fill=SIMD[WorldType, PadW[Self.dim]](0)
        )
        self.depths = Array[Real, Self.MAX](fill=0)

    def __init__(out self, *, copy: Self):
        """Explicit copy: `Array` stopped being `ImplicitlyCopyable` in
        Mojo 1.0, so a struct holding one no longer gets a synthesised one."""
        self.hit = copy.hit
        self.normal = copy.normal
        self.count = copy.count
        self.points = copy.points.copy()
        self.depths = copy.depths.copy()

    @staticmethod
    def miss() -> Self:
        return Self()

    @staticmethod
    def hit_along(normal: SIMD[WorldType, PadW[Self.dim]]) -> Self:
        var m = Self()
        m.hit = True
        m.normal = normal
        return m

    def add(mut self, p: SIMD[WorldType, PadW[Self.dim]], depth: Real):
        if self.count < Self.MAX:
            self.points[self.count] = p
            self.depths[self.count] = depth
            self.count += 1

    def max_depth(self) -> Real:
        var d = Real(0)
        for i in range(self.count):
            if self.depths[i] > d:
                d = self.depths[i]
        return d

    def summary(self) -> Contact[Self.dim]:
        """Collapse to the single-point contract (parity bridge)."""
        return Contact[Self.dim](self.hit, self.normal, self.max_depth())


trait ManifoldNarrowPhase(Movable, Deinitable):
    comptime dim: Int
    def test_manifold(self, a: Int, b: Int) -> ContactManifold[Self.dim]: ...


struct AABBManifoldNarrowPhase[D: Int](ManifoldNarrowPhase):
    comptime dim: Int = Self.D
    var boxes: List[AABB[Self.D]]

    def __init__(out self):
        self.boxes = List[AABB[Self.D]]()

    def add(mut self, box: AABB[Self.D]) -> Int:
        self.boxes.append(box)
        return len(self.boxes) - 1

    def test_manifold(self, a: Int, b: Int) -> ContactManifold[Self.D]:
        var ba = self.boxes[a]
        var bb = self.boxes[b]
        # Min-penetration axis, same rule as AABBNarrowPhase.test.
        var lo = SIMD[WorldType, PadW[Self.D]](0)
        var hi = SIMD[WorldType, PadW[Self.D]](0)
        var best_depth = Real(1.0e30)
        var best_axis = 0
        comptime for k in range(Self.D):
            var l = max(ba.min[k], bb.min[k])
            var h = min(ba.max[k], bb.max[k])
            if h - l <= 0:
                return ContactManifold[Self.D].miss()
            lo[k] = l
            hi[k] = h
            if h - l < best_depth:
                best_depth = h - l
                best_axis = k
        var n = SIMD[WorldType, PadW[Self.D]](0)
        var dir = bb.center()[best_axis] - ba.center()[best_axis]
        n[best_axis] = 1 if dir >= 0 else -1
        var m = ContactManifold[Self.D].hit_along(n)
        # Contact patch = the overlap slab's corners over the non-contact axes,
        # at the slab centre on the contact axis (2 points in 2D, 4 in 3D).
        var mid = (lo[best_axis] + hi[best_axis]) * Real(0.5)
        for mask in range(1 << (Self.D - 1)):
            var p = SIMD[WorldType, PadW[Self.D]](0)
            var bit = 0
            comptime for k in range(Self.D):
                if k == best_axis:
                    p[k] = mid
                else:
                    p[k] = hi[k] if ((mask >> bit) & 1) == 1 else lo[k]
                    bit += 1
            m.add(p, best_depth)
        return m


def _clipped_manifold(pa: Polygon, pb: Polygon, r: SATResult) -> ContactManifold[2]:
    """Manifold from an already-computed SAT result via edge clipping."""
    if not r.hit:
        return ContactManifold[2].miss()
    var m = ContactManifold[2].hit_along(r.normal)
    var pts = List[Vec2]()
    var ds = List[Real]()
    if clip_manifold(pa, pb, r.normal, pts, ds):
        for i in range(len(pts)):
            m.add(pts[i], ds[i])
    else:
        # Degenerate clip (barely touching): incident support point, SAT depth.
        m.add(best_edge(pb, -r.normal).maxv, r.depth)
    return m


struct SATManifoldNarrowPhase(ManifoldNarrowPhase):
    comptime dim: Int = 2
    var polys: List[Polygon]

    def __init__(out self):
        self.polys = List[Polygon]()

    def add(mut self, var p: Polygon) -> Int:
        self.polys.append(p^)
        return len(self.polys) - 1

    def add_cloud(mut self, points: List[Vec2]) raises -> Int:
        """A shape given as an unordered 2D point cloud; see the same method on
        `SATNarrowPhase`. Face clipping needs the CCW winding that
        `convex_hull_2d` establishes even more than the boolean test does."""
        return self.add(convex_hull_2d(points))

    def test_manifold(self, a: Int, b: Int) -> ContactManifold[2]:
        return _clipped_manifold(
            self.polys[a], self.polys[b], sat_collide(self.polys[a], self.polys[b])
        )


struct OBBManifoldNarrowPhase(ManifoldNarrowPhase):
    comptime dim: Int = 2
    var boxes: List[OBB]

    def __init__(out self):
        self.boxes = List[OBB]()

    def add(mut self, box: OBB) -> Int:
        self.boxes.append(box)
        return len(self.boxes) - 1

    def test_manifold(self, a: Int, b: Int) -> ContactManifold[2]:
        # Analytic 4-axis test for the normal, polygon clipping for the points.
        return _clipped_manifold(
            self.boxes[a].to_polygon(),
            self.boxes[b].to_polygon(),
            obb_collide(self.boxes[a], self.boxes[b]),
        )


struct GjkManifoldNarrowPhase(ManifoldNarrowPhase):
    comptime dim: Int = 3
    var shapes: List[ConvexPoly[3]]

    def __init__(out self):
        self.shapes = List[ConvexPoly[3]]()

    def add(mut self, var s: ConvexPoly[3]) -> Int:
        self.shapes.append(s^)
        return len(self.shapes) - 1

    def test_manifold(self, a: Int, b: Int) -> ContactManifold[3]:
        var w = epa_witness3(self.shapes[a], self.shapes[b])
        if not w.hit:
            return ContactManifold[3].miss()
        var m = ContactManifold[3].hit_along(w.normal)
        m.add((w.point_a + w.point_b) * Real(0.5), w.depth)
        return m


# --- rotated 3D box-box manifold (SAT + face clipping) -----------------------


comptime Axes3 = Array[Vec3, 3]


def _proj_radius(ax: Axes3, h: Vec3, l: Vec3) -> Real:
    """Half-width of an oriented box projected onto unit axis `l`."""
    return (
        h[0] * abs(dot(ax[0], l))
        + h[1] * abs(dot(ax[1], l))
        + h[2] * abs(dot(ax[2], l))
    )


def _face_verts(c: Vec3, ax: Axes3, h: Vec3, j: Int, sign: Real) -> Array[Vec3, 4]:
    """The 4 corners of face `j` (normal ax[j]*sign) of an oriented box."""
    var u = (j + 1) % 3
    var v = (j + 2) % 3
    var fc = c + ax[j] * (h[j] * sign)
    var eu = ax[u] * h[u]
    var ev = ax[v] * h[v]
    var out = Array[Vec3, 4](fill=fc)
    out[0] = fc + eu + ev
    out[1] = fc - eu + ev
    out[2] = fc - eu - ev
    out[3] = fc + eu - ev
    return out^


def _clip_poly_plane(
    pts: Array[Vec3, 8],
    n_in: Int,
    axis: Vec3,
    offset: Real,
) -> Tuple[Array[Vec3, 8], Int]:
    """Keep the part of the polygon with dot(axis, p) <= offset."""
    var out = Array[Vec3, 8](fill=Vec3(0, 0, 0, 0))
    var n_out = 0
    for i in range(n_in):
        var p0 = pts[i]
        var p1 = pts[(i + 1) % n_in]
        var d0 = dot(axis, p0) - offset
        var d1 = dot(axis, p1) - offset
        if d0 <= 0:
            if n_out < 8:
                out[n_out] = p0
                n_out += 1
        if d0 * d1 < 0:
            var t = d0 / (d0 - d1)
            if n_out < 8:
                out[n_out] = p0 + (p1 - p0) * t
                n_out += 1
    return (out^, n_out)


@fieldwise_init
struct StepMotion(Copyable, ImplicitlyCopyable, Movable):
    """What one body does in a step: its centre `at` moves by `disp`, and it
    turns about its centre by the rotation vector `rot`."""

    var at: Vec3
    var disp: Vec3
    var rot: Vec3

    def __init__(out self):
        """It stays where it is."""
        self.at = Vec3(0, 0, 0, 0)
        self.disp = Vec3(0, 0, 0, 0)
        self.rot = Vec3(0, 0, 0, 0)

    def turned(self, d: Vec3, t: Real) -> Vec3:
        """The direction `d` of the body after the fraction `t` of the step."""
        var a = length(self.rot)
        if a == 0:
            return d
        var k = self.rot / a
        a *= t
        return d * cos(a) + cross(k, d) * sin(a) + k * (dot(k, d) * (1 - cos(a)))

    def after(self, p: Vec3, t: Real) -> Vec3:
        """Where its point `p` is after the fraction `t` of the step."""
        return self.at + self.disp * t + self.turned(p - self.at, t)

    def before(self, p: Vec3, t: Real) -> Vec3:
        """The point of it that is at `p` after the fraction `t` of the step."""
        return self.at + self.turned(p - self.at - self.disp * t, -t)

    def goes(self, p: Vec3) -> Vec3:
        """How far its point `p` would go in the step at the speed it has now."""
        return self.disp + cross(self.rot, p - self.at)

    def closing(self, n: Vec3, r: Real) -> Real:
        """The most any point within `r` of the centre moves along `n` (unit)
        in a whole step: a point at p turns with rot x p, and
        dot(rot x p, n) = dot(p, n x rot) (Mirtich's bound). A car yawing on
        a floor does not close on the floor at all."""
        return dot(self.disp, n) + length(cross(n, self.rot)) * r


@fieldwise_init
struct Approach(Copyable, ImplicitlyCopyable, Movable):
    """How one body moves relative to another during the step, seen from the
    other. Each turns about its own centre. One motion for the pair, about
    either centre, holds for small angles only: a hull that turns by 0.7 rad
    20 m from the middle of its floor lands 5 m from where that takes it
    (`test_hull_irregular`, TURNING)."""

    var own: StepMotion
    var other: StepMotion

    def __init__(out self):
        """The bodies move together."""
        self.own = StepMotion()
        self.other = StepMotion()

    def __init__(out self, own: StepMotion):
        """The other body stays where it is."""
        self.own = own
        self.other = StepMotion()

    def reversed(self) -> Self:
        """How the other body moves relative to this one."""
        return Self(self.other, self.own)

    def depth(self, p: Vec3, now: Real, n: Vec3) -> Real:
        """How deep the contact point `p`, `now` deep, may get in this step;
        `n` points towards the other body. A point that moves away stays as
        deep as it is: a contact beside it may stop it."""
        return now + max(dot(self.own.goes(p) - self.other.goes(p), n), 0)

    def goes(self, p: Vec3) -> Vec3:
        """How far the body's point `p` would go in the step, seen from the other."""
        return self.own.goes(p) - self.other.goes(p)

    def after(self, p: Vec3, t: Real) -> Vec3:
        """Where the body's point `p` is after the fraction `t` of the step."""
        return self.other.before(self.own.after(p, t), t)

    def turn(self) -> Real:
        """The most the bodies turn relative to each other in the step, in rad."""
        return length(self.own.rot) + length(self.other.rot)

    def lands(self, p: Vec3, n: Vec3, level: Real) -> Optional[Vec3]:
        """Where the body's point `p` meets the plane dot(x, `n`) = `level`,
        coming from the side `n` points to: `p` itself when it is past the
        plane already; None when it is not past it at the end of the step.
        By false position with Illinois' halving, to a thousandth of its way:
        without the halving one end stays where it is, and for a body that
        turns by 0.7 rad four rounds left up to 9 mm."""
        var gap = dot(p, n) - level
        if gap <= 0:
            return p
        # no point turns faster than its distance from the centre allows
        if length(self.other.rot) == 0 and gap > dot(self.other.disp, n) + self.own.closing(-n, length(p - self.own.at)):
            return None
        var past = dot(self.after(p, 1), n) - level
        if past > 0:
            return None
        var near = (gap - past) * Real(1e-3)
        var t0 = Real(0)
        var t1 = Real(1)
        var q = p
        var last = 0  # the end that moved in the last round
        for _ in range(12):
            var t = t0 + (t1 - t0) * (gap / (gap - past))
            q = self.after(p, t)
            var d = dot(q, n) - level
            if abs(d) <= near:
                break
            if d > 0:
                t0 = t
                gap = d
                past *= Real(0.5) if last == 1 else 1
                last = 1
            else:
                t1 = t
                past = d
                gap *= Real(0.5) if last == -1 else 1
                last = -1
        return q


def spread4_core(
    pts: Span[Vec3, _], dep: Span[Real, _], c: Int, n: Vec3, touch: Bool = False
) -> Tuple[Array[Int, 4], Int]:
    """Indices of at most 4 contact points (ROADMAP 17.52). Up to 4: all, in
    order. More (a clipped face with many vertices, e.g. a tessellated
    cylinder's cap, or two boxes face to face with a slight yaw): the deepest
    and those that add the most area to it (`_widen`) -- a spread patch.
    Keeping the first four in polygon order put all four on one arc of a
    32-gon and the cylinder tipped over; keeping the four deepest of a box
    pair's 8 clipped points (depths equal to 1e-7) could keep two points at
    one corner and none at another, and a resting 3-box stack kicked.

    `touch`: the points need not lie in one plane, and those that touch come
    first (`_fill`). A point up to 1e-4 of the patch's radius above the
    surface counts as touching: a hull rocked for ever while one of its
    corners, 3 um above the floor, lost its place to one 14 mm up every 18
    steps.

    Works on spans of the first `c` points and returns at most 4 indices in
    a fixed array (no allocation: the box-box path calls it for every
    manifold, ROADMAP 17.79)."""
    var out = Array[Int, 4](fill=-1)
    if c <= 4:
        for i in range(c):
            out[i] = i
        return (out^, c)
    # the deepest point -- or, among points within a tolerance of the
    # deepest (a flat contact, depths equal to round-off), the one farthest
    # from the centroid. The tolerance is relative to the patch (2.8e-5 of
    # its radius: 1e-5 for a 0.25 m box face); an absolute 1e-5 tied two
    # points at one scale and not at 16x, which reordered the manifold
    # (ROADMAP 17.75 scale residual).
    var dmax = dep[0]
    var cen = pts[0]
    for i in range(1, c):
        dmax = max(dmax, dep[i])
        cen = cen + pts[i]
    cen = cen / Real(c)
    var rad2 = Real(0)
    for i in range(c):
        var dv = pts[i] - cen
        rad2 = max(rad2, dot(dv, dv))
    var deep = dmax - Real(2.8e-5) * sqrt(rad2)
    var tied = 0
    var far = Real(-1)
    out[0] = 0  # NaN depths or points match no comparison (#207): keep an index in range
    for i in range(c):
        if dep[i] >= deep:
            tied += 1
            var dv = pts[i] - cen
            var f2 = dot(dv, dv)
            if f2 > far:
                far = f2
                out[0] = i
    var first = -sqrt(rad2) * Real(1e-4) if touch else Real.min
    var k = 1
    _fill(pts, dep, c, n, first, rad2, out, k)
    if k == 1 or tied == 1 or tied == c:
        return (out^, k)
    # All but the first are corners of the patch. The first may lie on a side,
    # near the corner that is the deepest: an edge nearly parallel to a clip
    # plane crosses it anywhere along its length, and starting there left a
    # corner of a resting box unsupported. So its place is given again, now
    # that the others are known: to one as deep that adds more area, or to any
    # point that does when one of the others is as deep. The others are those
    # that are `first` deep, if it is: what it adds to points that do not touch
    # is no measure, for they carry nothing.
    var again = Array[Int, 4](fill=-1)
    var least = first if dep[out[0]] >= first else Real.min
    var others = 0
    var met = False
    for q in range(1, k):
        if dep[out[q]] >= least:
            again[others] = out[q]
            others += 1
            met = met or dep[out[q]] >= deep
    k = others
    if not met:
        _widen(pts, dep, c, n, deep, rad2, again, k)
        if k == others:
            again[k] = out[0]
            k += 1
    _fill(pts, dep, c, n, first, rad2, again, k, out[0])
    if k == others:
        return (again^, k)
    out[0] = again[others]  # in the order they were in
    for q in range(others):
        out[1 + q] = again[q]
    for q in range(others + 1, k):
        out[q] = again[q]
    return (out^, k)


def _fill(
    pts: Span[Vec3, _], dep: Span[Real, _], c: Int, n: Vec3, first: Real, rad2: Real, mut on: Array[Int, 4], mut k: Int,
    stay: Int = -1,
):
    """Add to the first `k` indices in `on` up to four in all. Of the points
    `first` deep or deeper, which touch, one that lies clearly below those
    picked goes before the one that adds the most area: a body that comes down
    fast has its whole under side below the surface at the end of the step, but
    it lands on the lowest corners (`test_manifold`, a box on its lower edge).
    Then the others, by area."""
    while first > Real.min and k < 4:
        var was = k
        _lowest_between(pts, dep, c, n, first, rad2, Real(2e-2), on, k)
        if k == was:
            _widen(pts, dep, c, n, first, rad2, on, k, k + 1, stay)
        if k == was:
            _lowest_between(pts, dep, c, n, first, rad2, Real(1e-3), on, k)
        if k == was:
            break
    _widen(pts, dep, c, n, Real.min, rad2, on, k, 4, stay)


def _widen(
    pts: Span[Vec3, _], dep: Span[Real, _], c: Int, n: Vec3, least: Real, rad2: Real, mut on: Array[Int, 4], mut k: Int,
    upto: Int = 4, stay: Int = -1,
):
    """Add to the first `k` indices in `on` (at least one) those of the first
    `c` points, `least` deep or deeper, that add the most to the polygon they
    span, until there are `upto` or no point adds any: to one point the
    farthest from it, to two the farthest from the line through them, to three
    the one that adds the largest triangle outside theirs. `stay` goes before
    a point that adds no more than it does: the place was its own
    (`spread4_core`), and it is the deepest.

    A point less than a thousandth of the patch's radius (its square: `rad2`)
    outside the polygon adds nothing: but for rounding it lies on a side or a
    corner. A hull across the seams of a mesh has such a point at every
    crossing of a seam with its outline, twice; in the place of a corner that
    was still 0.2 mm above the floor it kept the hull rocking (ROADMAP
    17.19)."""
    var near2 = rad2 * Real(1e-6)
    while k < upto:
        var most = Real(0)
        var next = -1
        var kept = Real(0)
        for i in range(c):
            if dep[i] < least:
                continue
            var adds = Real(0)
            if k == 1:
                var d = pts[i] - pts[on[0]]
                if dot(d, d) > near2:
                    adds = dot(d, d)
            for x in range(k):
                for y in range(x + 1, k):
                    var e = pts[on[y]] - pts[on[x]]
                    var least2 = near2 * dot(e, e)
                    var beyond = dot(cross(e, pts[i] - pts[on[x]]), n)
                    if beyond * beyond <= least2:
                        continue
                    if k == 3:
                        # three points in a line have no side to them: by
                        # rounding (FMA), `i` could be inside all three edges
                        var third = dot(cross(e, pts[on[3 - x - y]] - pts[on[x]]), n)
                        if third * beyond > 0 and third * third > least2:
                            continue  # on the triangle's side of this edge
                    adds = max(adds, abs(beyond))
            if i == stay:
                kept = adds
            if adds > most:
                most = adds
                next = i
        if next < 0:
            if k > 1:
                next = _past_the_ends(pts, dep, c, least, near2, on, k)
            if next < 0:
                return
        elif kept >= most * Real(0.999):
            next = stay
        on[k] = next
        k += 1


def _past_the_ends(
    pts: Span[Vec3, _], dep: Span[Real, _], c: Int, least: Real, near2: Real, on: Array[Int, 4], k: Int
) -> Int:
    """Of the points `least` deep or deeper that add no area to the first `k` in `on`, the one farthest past the ends of
    the line on which they all are then, or -1. (An edge across a mesh has its points in a line. Where the deepest
    is not at an end, the end farther from it was the second, and the other end had no contact.)"""
    var e = pts[on[1]] - pts[on[0]]
    var lo = Real(0)
    var hi = Real(0)
    for q in range(1, k):
        var t = dot(pts[on[q]] - pts[on[0]], e)
        lo = min(lo, t)
        hi = max(hi, t)
    var most = sqrt(near2 * dot(e, e))
    var next = -1
    for i in range(c):
        if dep[i] < least:
            continue
        var t = dot(pts[i] - pts[on[0]], e)
        var past = max(lo - t, t - hi)
        if past > most:
            most = past
            next = i
    return next


def _lowest_between(
    pts: Span[Vec3, _], dep: Span[Real, _], c: Int, n: Vec3, least: Real, rad2: Real, share: Real,
    mut on: Array[Int, 4], mut k: Int,
):
    """Add to the first `k` indices in `on`, if they are two or three, that of
    the first `c` points, `least` deep or deeper, that lies lowest below the line
    or the triangle they span (below the nearest place on it, for a point
    beside it), and by more than `share` of the patch's radius. It may add no
    area, so `_widen` leaves it out; but held up by the others alone it would
    come to lie that much too deep. (A hull came down at 25 rad/s on three
    corners almost in a line; without a contact the one in the middle went
    12 mm into the floor.)"""
    if k < 2 or k > 3:
        return
    var most = sqrt(rad2) * share
    var same2 = rad2 * Real(1e-6)
    var next = -1
    for i in range(c):
        if dep[i] < least or i == on[0] or i == on[1] or (k == 3 and i == on[2]):
            continue
        var held = dep[on[0]]
        var inside = False
        if k == 3:
            var e = pts[on[1]] - pts[on[0]]
            var f = pts[on[2]] - pts[on[0]]
            var d = pts[i] - pts[on[0]]
            var area = dot(cross(e, f), n)
            if area * area > same2 * max(dot(e, e), dot(f, f)):  # not three in a line
                var u = dot(cross(d, f), n) / area
                var v = dot(cross(e, d), n) / area
                inside = u >= 0 and v >= 0 and u + v <= 1
                held += (dep[on[1]] - dep[on[0]]) * u + (dep[on[2]] - dep[on[0]]) * v
        if not inside:
            var near = Real.max
            for x in range(k):
                for y in range(x + 1, k):
                    var e = pts[on[y]] - pts[on[x]]
                    var d = pts[i] - pts[on[x]]
                    e = e - n * dot(e, n)  # seen along n
                    d = d - n * dot(d, n)
                    var t = min(max(dot(d, e) / max(dot(e, e), Real(1e-30)), 0), 1)
                    var by = d - e * t
                    var there = dep[on[x]] + (dep[on[y]] - dep[on[x]]) * t
                    if dot(by, by) < near - same2:
                        near = dot(by, by)
                        held = there
                    elif dot(by, by) <= near + same2:  # as near: where two edges meet, or three points are in a line
                        held = max(held, there)
        if dep[i] - held > most:
            most = dep[i] - held
            next = i
    if next >= 0:
        on[k] = next
        k += 1


def spread4(pts: Span[Vec3, _], dep: Span[Real, _], n: Vec3, move: Approach = Approach()) -> LocalList[Int, 4]:
    """At most four of the contact points of a hull, a mesh or a distance
    field, any number of them, `n` from the body that moves by `move` to the
    other: `spread4_core`, and those that touch before the step ends come
    first.

    The lower side of a hull may be several facets a fraction of a degree
    apart, and it lies on the corners of all of them. A corner left out for a
    wider point that does not touch yet sinks, is taken for another in turn,
    and the hull rocks for ever. A corner that comes down in this step counts
    as much as one that lies: a plate fell flat on a floor of 10 cm squares,
    four points at one end of it touched, and the other end, 15 mm above the
    floor and left without a contact, went 54 mm through it (ROADMAP 17.19)."""
    var soon = LocalList[Real, 32]()
    for i in range(len(pts)):
        soon.append(move.depth(pts[i], dep[i], n))
    var r = spread4_core(pts, soon.items(), len(pts), n, True)
    var out = LocalList[Int, 4]()
    for k in range(r[1]):
        out.append(r[0][k])
    return out^


@always_inline
def incident_face(iax: Axes3, nf: Vec3) -> Tuple[Int, Real]:
    """Axis and side of the box face that looks most against `nf`."""
    var best_k = 0
    var best_d = Real(1e30)
    var best_sign = Real(1)
    for k in range(3):
        var d = dot(iax[k], nf)
        if d < best_d:
            best_d = d
            best_k = k
            best_sign = 1
        if -d < best_d:
            best_d = -d
            best_k = k
            best_sign = -1
    return (best_k, best_sign)


comptime SIDE_SLACK: Real = 0.001
"""Share of the reference face's smaller half width that its sides are moved
out by at least (0.25 mm for a 0.5 m box). Boxes stacked flush have their
corners on the sides, and the last bit decided which were cut off: two throws
at a column of boxes 1e-6 m apart ended 59 mm apart, with this 0.2 mm."""


def side_room(gap: Real, way: Vec3, nf: Vec3, side: Vec3) -> Tuple[Real, Bool]:
    """How far outside a side of the reference face (its outward direction is
    `side`) a corner may be and still be over the face when it arrives: what it
    moves inward until then. The corner is `gap` above the face, whose normal
    is `nf`, and moves by `way` relative to it in the step. The flag says that
    it arrives within the step. Zero for a corner that touches already."""
    var inward = -dot(way, side)
    var closing = -dot(way, nf)
    if gap <= 0 or closing <= 0 or inward <= 0:
        return (Real(0), False)
    if gap < closing:
        return (inward * (gap / closing), True)
    return (inward, False)


# When the corners of the last step stay (`_stay`), all relative to the patch:
# how far one may have moved, how much less deep, and how much less area.
comptime STAY_MOVE: Real = 0.05
comptime STAY_DEPTH: Real = 1e-3
comptime STAY_AREA: Real = 0.9


struct LastCorners(Copyable, ImplicitlyCopyable, Movable):
    """The four contact points a pair of boxes had in the last step, moved
    with one of the boxes to where they are now (`_stay`)."""

    var at: Array[Vec3, 4]

    def __init__(out self, at: Array[Vec3, 4]):
        self.at = at.copy()

    def __init__(out self, *, copy: Self):
        self.at = copy.at.copy()


@always_inline
def _span4(pts: Span[Vec3, _], on: Array[Int, 4]) -> Real:
    """Twice the area of the convex quadrilateral with these corners, in any
    order: of the three ways to pair them, the diagonals give the most."""
    var most: Real = 0
    for k in range(1, 4):
        var i = 1 if k != 1 else 2
        var j = 3 if k != 3 else 2
        var w = cross(pts[on[k]] - pts[on[0]], pts[on[j]] - pts[on[i]])
        most = max(most, dot(w, w))
    return sqrt(most)


def _stay(pts: Span[Vec3, _], dep: Span[Real, _], c: Int, last: LastCorners, mut on: Array[Int, 4]):
    """Give `on`, four of the `c` > 4 points, the corners of the last step
    instead, if they are still among the points, as deep and as far apart.

    Two boxes face to face at 45 degrees meet in an octagon, and two sets of
    four corners are equally good. Rounding chose another one in each step:
    the friction of the last step then went to corners 0.4 m away, and a
    stack slid 26 mm in 30 s (#293)."""
    var kept = Array[Int, 4](fill=-1)
    var size: Real = 0
    for i in range(1, c):
        var d = pts[i] - pts[0]
        size = max(size, dot(d, d))
    for k in range(4):
        var near = size * Real(STAY_MOVE * STAY_MOVE)
        for i in range(c):
            var d = pts[i] - last.at[k]
            if dot(d, d) < near and i != kept[0] and i != kept[1] and i != kept[2]:
                near = dot(d, d)
                kept[k] = i
        if kept[k] < 0:
            return
    var low = Real.max
    var high = Real.min
    var low_kept = Real.max
    var high_kept = Real.min
    for k in range(4):
        low = min(low, dep[on[k]])
        high = max(high, dep[on[k]])
        low_kept = min(low_kept, dep[kept[k]])
        high_kept = max(high_kept, dep[kept[k]])
    var slack = sqrt(size) * STAY_DEPTH
    if low_kept < low - slack or high_kept < high - slack:
        return
    if _span4(pts, kept) < STAY_AREA * _span4(pts, on):
        return
    on = kept^


def _face_manifold(
    rc: Vec3,
    rax: Axes3,
    rh: Vec3,
    ic: Vec3,
    iax: Axes3,
    ih: Vec3,
    j: Int,
    sign: Real,
    n_out: Vec3,
    spec: Real = 0,
    move: Optional[Approach] = None,
    last: Optional[LastCorners] = None,
) -> ContactManifold[3]:
    """Clip the incident box's most anti-parallel face against reference face
    `j` of the reference box; `n_out` is the manifold normal (a -> b).

    `spec` > 0 (speculative margin, `box_box_manifold`): the incident face is
    the real one, so the points lie on the body, and each depth is the real
    one plus `2 spec`. `move` is how the incident box moves relative to the
    reference one: a side plane goes out by what the corners come in over it
    until they arrive (`side_room`), and by `SIDE_SLACK`. Without `move` all four go out by `spec`,
    and a box that meets a block with its upper half only, straight on, was
    pushed up to `spec` beside the block: at 4 m/s it turned at 9 to 14 rad/s
    instead of 22 (#397)."""
    var nf = rax[j] * sign  # reference face outward normal (toward incident)
    # incident face: axis of the incident box most anti-parallel to nf
    var inc = incident_face(iax, nf)
    var quad4 = _face_verts(ic, iax, ih, inc[0], inc[1])
    var pts = Array[Vec3, 8](fill=Vec3(0, 0, 0, 0))
    for i in range(4):
        pts[i] = quad4[i]
    var count = 4
    # clip against the reference face's 4 side planes
    var u = (j + 1) % 3
    var v = (j + 2) % 3
    var face_off = dot(nf, rc + rax[j] * (rh[j] * sign))
    var room = Array[Real, 4](fill=spec)  # +u, -u, +v, -v
    if move and spec > 0:
        room = Array[Real, 4](fill=min(spec, SIDE_SLACK * min(rh[u], rh[v])))
        for i in range(4):
            var gap = dot(nf, quad4[i]) - face_off
            if gap <= 0:
                continue  # touches already: no room (`side_room`)
            var way = move.value().goes(quad4[i])
            for s in range(4):
                var side = rax[u if s < 2 else v] * (Real(1) if s % 2 == 0 else Real(-1))
                room[s] = max(room[s], side_room(gap, way, nf, side)[0])
    var r = _clip_poly_plane(pts, count, rax[u], dot(rax[u], rc) + rh[u] + room[0])
    pts = r[0].copy()
    count = r[1]
    r = _clip_poly_plane(pts, count, -rax[u], -(dot(rax[u], rc) - rh[u] - room[1]))
    pts = r[0].copy()
    count = r[1]
    r = _clip_poly_plane(pts, count, rax[v], dot(rax[v], rc) + rh[v] + room[2])
    pts = r[0].copy()
    count = r[1]
    r = _clip_poly_plane(pts, count, -rax[v], -(dot(rax[v], rc) - rh[v] - room[3]))
    pts = r[0].copy()
    count = r[1]
    if count == 0:
        return ContactManifold[3].miss()
    # A side that cuts a whole edge off leaves the polygon starting at another
    # corner. Points equally deep are solved in this order, and a hit comes out
    # differently: start at the one nearest to the face's first corner.
    var start = 0
    if move:
        var near = Real(1e30)
        for i in range(count):
            var d = pts[i] - quad4[0]
            if dot(d, d) < near:
                near = dot(d, d)
                start = i
    # keep points behind the reference face; depth = distance behind
    var m = ContactManifold[3].hit_along(n_out)
    # the points behind the face (depth > 4e-6 of the reference box's half
    # extent along the normal: 1e-6 for a 0.25 m box; relative so a scene
    # scaled by 2^k keeps the same points, ROADMAP 17.75), then a spread
    # four of them
    # (fixed arrays: at most 8 clipped points, no allocation per manifold;
    # the List versions were ~2400 allocations per step for 200 boxes,
    # ROADMAP 17.79)
    var cand = Array[Vec3, 8](fill=Vec3(0, 0, 0, 0))
    var cdep = Array[Real, 8](fill=0)
    var nc = 0
    var behind = Real(4e-6) * rh[j]
    for q in range(count):
        ref p = pts[(start + q) % count]
        var dd = face_off - dot(nf, p) + 2 * spec  # >0 means behind the face
        if dd > behind:
            cand[nc] = p
            cdep[nc] = dd
            nc += 1
    var picked = spread4_core(Span(cand), Span(cdep), nc, nf)
    var pick = picked[0].copy()
    var np = picked[1]
    if nc <= 4:
        # unchanged order for up to four: deepest first, as before
        np = 0
        var used = Array[Bool, 8](fill=False)
        for _ in range(nc):
            var bi = -1
            var bd = Real(-1)
            for i in range(nc):
                if not used[i] and cdep[i] > bd:
                    bd = cdep[i]
                    bi = i
            used[bi] = True
            pick[np] = bi
            np += 1
    elif np == 4 and last:
        _stay(Span(cand), Span(cdep), nc, last.value(), pick)
    for k in range(np):
        m.add(cand[pick[k]], cdep[pick[k]])
    if m.count == 0:
        return ContactManifold[3].miss()
    return m


def _closest_on_edges(
    pa: Vec3, ua: Vec3, ha: Real, pb: Vec3, ub: Vec3, hb: Real
) -> Tuple[Vec3, Vec3]:
    """Closest points of two box edges, each given by its midpoint, unit
    direction and half length; the edges must not be parallel. Unlike
    `_seg_seg_closest`, no cut-off depends on the size of the boxes."""
    var d = pb - pa
    var c = dot(ua, ub)
    var qa = dot(ua, d)
    var qb = dot(ub, d)
    var l = cross(ua, ub)
    var s = min(max((qa - c * qb) / dot(l, l), -ha), ha)
    var t = c * s - qb
    if abs(t) > hb:
        t = hb if t > 0 else -hb
        s = min(max(c * t + qa, -ha), ha)
    return (pa + ua * s, pb + ub * t)


@fieldwise_init
struct BoxAxis(Copyable, ImplicitlyCopyable, Movable):
    """The axis two boxes touch along (`box_box_axis`)."""

    var edge: Bool
    """An edge of each box, `a`'s along its axis `ja` and `b`'s along `jb`;
    else a face, of `a` (`on_a`) or `b`, across its axis `ja`."""
    var on_a: Bool
    var ja: Int
    var jb: Int
    var axis: Vec3
    """Unit, either way round."""
    var overlap: Real
    """How deep the boxes overlap along it, `2 spec` included."""


@always_inline
def box_box_axis(
    ca: Vec3, axa: Axes3, ha: Vec3, cb: Vec3, axb: Axes3, hb: Vec3, spec: Real = 0,
) -> Optional[BoxAxis]:
    """The axis of least overlap of two oriented boxes up to `2 spec` apart, or
    None. Also what the differentiable contact fixes before it differentiates
    (`collision.manifold_field`)."""
    var gap = 2 * spec
    var t = cb - ca
    # What an overlap may be off by: an axis that should lie in the face of a
    # floor of 1000 m leans out of it by the last bit.
    var rounding = Real(1e-6) * (ha[0] + ha[1] + ha[2] + hb[0] + hb[1] + hb[2])
    var best_overlap = Real(1e30)
    var best_axis = Vec3(0, 0, 0, 0)
    var best_is_a = True
    var best_j = 0
    # 6 face axes, then 9 edge-cross axes, taken only if they are better by 5 %
    # and by more than rounding.
    for j in range(3):
        var l = axa[j]
        var overlap = _proj_radius(axa, ha, l) + _proj_radius(axb, hb, l) - abs(
            dot(t, l)
        ) + gap
        if overlap < 0:
            return None
        if overlap < best_overlap:
            best_overlap = overlap
            best_axis = l
            best_is_a = True
            best_j = j
    for j in range(3):
        var l = axb[j]
        var overlap = _proj_radius(axa, ha, l) + _proj_radius(axb, hb, l) - abs(
            dot(t, l)
        ) + gap
        if overlap < 0:
            return None
        # Face to face the two axes are as good as each other but for rounding.
        # The larger face is the reference then, so that the points are the
        # corners of the smaller one, whichever box is `a`. With `spec` they
        # were up to that far outside it when the smaller one was the
        # reference: a 0.2 m cube that landed flat at 50 m/s went 12 cm into
        # the floor when it had been added before the floor.
        var level = best_is_a and abs(overlap - best_overlap) < Real(1e-4) * min(ha[best_j], hb[j]) + rounding
        level = level and abs(dot(l, best_axis)) > Real(0.99999)
        var ka = (best_j + 1) % 3
        var larger = hb[(j + 1) % 3] * hb[(j + 2) % 3] > ha[ka] * ha[(ka + 1) % 3]
        if (larger if level else overlap < best_overlap):
            best_overlap = overlap
            best_axis = l
            best_is_a = False
            best_j = j
    var best_edge_axis = Vec3(0, 0, 0, 0)
    var best_edge_overlap = Real(1e30)
    var ea = 0
    var eb = 0
    for ja in range(3):
        for jb in range(3):
            var l = cross(axa[ja], axb[jb])
            var ll = dot(l, l)
            if ll < Real(1e-10):
                continue  # near-parallel edges: face axes cover this
            l = l / sqrt(ll)
            var overlap = _proj_radius(axa, ha, l) + _proj_radius(
                axb, hb, l
            ) - abs(dot(t, l)) + gap
            if overlap < 0:
                return None
            if overlap < best_edge_overlap:
                best_edge_overlap = overlap
                best_edge_axis = l
                ea = ja
                eb = jb
    if best_edge_overlap < best_overlap * Real(0.95) - rounding:
        return BoxAxis(True, False, ea, eb, best_edge_axis, best_edge_overlap)
    return BoxAxis(False, best_is_a, best_j, 0, best_axis, best_overlap)


def _reversed(move: Optional[Approach]) -> Optional[Approach]:
    if move:
        return move.value().reversed()
    return None


def box_box_manifold(
    ca: Vec3,
    axa: Axes3,
    ha: Vec3,
    cb: Vec3,
    axb: Axes3,
    hb: Vec3,
    spec: Real = 0,
    move: Optional[Approach] = None,
    last: Optional[LastCorners] = None,
) -> ContactManifold[3]:
    """Contact manifold between two ORIENTED 3D boxes (world-frame axes).

    `spec` >= 0 is half the speculative margin (`contact_gen.try_pair`): the
    boxes may be up to `2 spec` apart, and each depth is the real one plus
    `2 spec`. Everything is measured on the real boxes. Growing the extents by
    `spec` instead moves a corner or an edge out by more than `spec` (1.41 and
    1.73 times), so a box on its edge or corner was held off the floor (#325),
    and it moves the points sideways: a 0.1 m box at 50 m/s (margin 0.85 m)
    got contact points 0.527 m from its centre, and a head-on hit left it
    spinning at 28 rad/s (ROADMAP 17.19, 2026-11-25).

    `move` is how a moves relative to b in the step; see `_face_manifold`.
    `last`: the pair's four corners of the last step, which stay if they are as
    good as any (`_stay`)."""
    var t = cb - ca
    var found = box_box_axis(ca, axa, ha, cb, axb, hb, spec)
    if not found:
        return ContactManifold[3].miss()
    var f = found.value()
    if f.edge:
        # Edge-edge contact: single point midway between the closest points of
        # the two edges. An edge is at right angles to n, so only the other two
        # axes say which of the four parallel edges it is (#325: the sign of
        # the rounding error along the edge itself put the point at its end).
        var n = f.axis
        var ea = f.ja
        var eb = f.jb
        if dot(t, n) < 0:
            n = -n
        var pa = ca
        var pb = cb
        for j in range(3):
            if j != ea:
                pa = pa + axa[j] * (ha[j] if dot(axa[j], n) > 0 else -ha[j])
            if j != eb:
                pb = pb - axb[j] * (hb[j] if dot(axb[j], n) > 0 else -hb[j])
        var w = _closest_on_edges(pa, axa[ea], ha[ea], pb, axb[eb], hb[eb])
        var m = ContactManifold[3].hit_along(n)
        m.add((w[0] + w[1]) * Real(0.5), f.overlap)
        return m
    # Face contact: clip incident against reference.
    if f.on_a:
        var sign = Real(1) if dot(t, f.axis) >= 0 else Real(-1)
        var n = f.axis * sign  # a -> b
        return _face_manifold(ca, axa, ha, cb, axb, hb, f.ja, sign, n, spec, _reversed(move), last)
    else:
        # reference face on B; its outward normal points toward A (= -n).
        var sign = Real(1) if dot(-t, f.axis) >= 0 else Real(-1)
        var n = f.axis * (-sign)  # a -> b
        return _face_manifold(cb, axb, hb, ca, axa, ha, f.ja, sign, n, spec, move, last)


def flat_on_edge(
    m: ContactManifold[3], ca: Vec3, axa: Axes3, ha: Vec3, cb: Vec3, axb: Axes3, hb: Vec3,
    spec: Real, level: Real, slop: Real,
) -> ContactManifold[3]:
    """`m` of `box_box_manifold`, unless its one point is that of two edges
    and its normal is a face's but for an angle of cosine `level`: then the
    contact of that face, if it has several points and none is deeper than the
    edges' by more than `slop`.

    A face that leans on an edge by a degree touches it with one end, and the
    axis of least overlap is that of the two edges. Held at that end only, the
    body turned until the other end touched, and so on in every tick: a chain
    over a step never slept (#381), and a box tipped over a rim about the
    wrong axis (#320)."""
    if m.count != 1:
        return m
    var n = m.normal
    var near = level
    var on_a = True
    var j = -1
    for k in range(3):
        if abs(dot(axa[k], n)) > near:
            near = abs(dot(axa[k], n))
            on_a = True
            j = k
    for k in range(3):
        if abs(dot(axb[k], n)) > near:
            near = abs(dot(axb[k], n))
            on_a = False
            j = k
    if j < 0:
        return m
    var axis = axa[j] if on_a else axb[j]
    var along = Real(1) if dot(axis, n) >= 0 else Real(-1)
    var f = _face_manifold(ca, axa, ha, cb, axb, hb, j, along, axis * along, spec) if on_a else _face_manifold(
        cb, axb, hb, ca, axa, ha, j, -along, axis * along, spec
    )
    if f.count < 2:
        return m
    var deepest = 0
    for k in range(f.count):
        if f.depths[k] > m.depths[0] + slop:
            return m
        if f.depths[k] > f.depths[deepest]:
            deepest = k
    # along the face's normal it is a little farther out of the edges
    f.depths[deepest] = max(f.depths[deepest], (m.depths[0] - 2 * spec) / near + 2 * spec)
    return f


# --- sphere / capsule manifolds ----------------------------------------------


def sphere_sphere_manifold(
    ca: Vec3, ra: Real, cb: Vec3, rb: Real
) -> ContactManifold[3]:
    """One-point manifold between two spheres (normal a -> b)."""
    var d = cb - ca
    var d2 = dot(d, d)
    var rsum = ra + rb
    if d2 > rsum * rsum:
        return ContactManifold[3].miss()
    var dist = sqrt(max(d2, Real(1e-12)))
    var n = d / dist if dist > 1e-6 else Vec3(0, 1, 0, 0)
    var m = ContactManifold[3].hit_along(n)
    m.add(ca + n * (ra - (rsum - dist) * 0.5), rsum - dist)
    return m


def _box_closest_local(lp: Vec3, h: Vec3) -> Vec3:
    return Vec3(
        min(max(lp[0], -h[0]), h[0]),
        min(max(lp[1], -h[1]), h[1]),
        min(max(lp[2], -h[2]), h[2]),
        0,
    )


def _box_local_world(c: Vec3, ax: Axes3, lp: Vec3) -> Vec3:
    return c + ax[0] * lp[0] + ax[1] * lp[1] + ax[2] * lp[2]


def _box_to_local(c: Vec3, ax: Axes3, p: Vec3) -> Vec3:
    var d = p - c
    return Vec3(dot(d, ax[0]), dot(d, ax[1]), dot(d, ax[2]), 0)


def sphere_box_manifold(
    cs: Vec3, r: Real, cb: Vec3, axb: Axes3, hb: Vec3
) -> ContactManifold[3]:
    """One-point manifold; normal points SPHERE -> BOX (caller flips)."""
    var lp = _box_to_local(cb, axb, cs)
    var q = _box_closest_local(lp, hb)
    var dl = lp - q
    var d2 = dot(dl, dl)
    # "centre on the surface" cut-off relative to the radius (ROADMAP 17.76):
    # an absolute 1e-12 sent the same centre down different branches at
    # different unit scales (`test_unit_scale` on targets without FMA)
    var tiny = r * r * 1e-12
    if d2 > r * r and d2 > tiny:
        return ContactManifold[3].miss()
    var n_world: Vec3
    var depth: Real
    var point: Vec3
    if d2 > tiny:
        # centre outside the box: normal along centre -> surface point
        var dist = sqrt(d2)
        var nl = dl / dist
        n_world = axb[0] * nl[0] + axb[1] * nl[1] + axb[2] * nl[2]
        n_world = -n_world  # sphere -> box
        depth = r - dist
        point = _box_local_world(cb, axb, q)
    else:
        # centre inside: min-axis pushout
        var pen = Real(1e30)
        var axk = 0
        comptime for k in range(3):
            var pk = hb[k] - abs(lp[k])
            if pk < pen:
                pen = pk
                axk = k
        var sgn = Real(1) if lp[axk] >= 0 else Real(-1)
        n_world = axb[axk] * (-sgn)  # sphere(inside) -> box interior dir
        depth = pen + r
        point = cs
    var m = ContactManifold[3].hit_along(n_world)
    m.add(point, depth)
    return m


def _seg_box_closest_t(
    p0: Vec3, p1: Vec3, cb: Vec3, axb: Axes3, hb: Vec3
) -> Real:
    """Parameter t of the segment point closest to the box (ternary search on
    the convex distance function — deterministic, ~1e-4 accuracy)."""
    var lo = Real(0)
    var hi = Real(1)
    for _ in range(40):
        var t1 = lo + (hi - lo) / 3
        var t2 = hi - (hi - lo) / 3
        var a1 = p0 + (p1 - p0) * t1
        var a2 = p0 + (p1 - p0) * t2
        var l1 = _box_to_local(cb, axb, a1)
        var l2 = _box_to_local(cb, axb, a2)
        var d1 = l1 - _box_closest_local(l1, hb)
        var d2v = l2 - _box_closest_local(l2, hb)
        if dot(d1, d1) < dot(d2v, d2v):
            hi = t2
        else:
            lo = t1
    return (lo + hi) * 0.5


@fieldwise_init
struct AxisPoint(Copyable, ImplicitlyCopyable, Movable):
    """Where a contact point of a capsule comes from (`capsule_box_probed`)."""

    var t: Real
    """Along the axis: 0 = its lower end, 1 = its upper end."""
    var plane: Int
    """Where the axis crosses the plane of a side of the box: +-(1 + box axis), 0 = it does not."""
    var face: Int
    """The face it presses on, +-(1 + box axis); 0 = the nearest point of the box, whatever it is."""


@always_inline
def _clip_slab(l0: Real, ld: Real, h: Real, axis: Int, mut lo: AxisPoint, mut hi: AxisPoint):
    """Keeps the part of the segment `l0 + t ld` that is within +-h."""
    if abs(ld) <= 1e-6 * h:
        return  # beside the slab or in it, all along
    var up = 1 if ld > 0 else -1
    var a = (-Real(up) * h - l0) / ld
    var b = (Real(up) * h - l0) / ld
    if a > lo.t:
        lo.t = a
        lo.plane = -up * (axis + 1)
    if b < hi.t:
        hi.t = b
        hi.plane = up * (axis + 1)


def capsule_box_probed(
    cc: Vec3, cax: Vec3, hl: Real, r: Real, cb: Vec3, axb: Axes3, hb: Vec3
) -> Tuple[ContactManifold[3], Array[AxisPoint, 2]]:
    """`capsule_box_manifold`, and where on the axis each point came from.

    Over a face the points are the two ends of the part of the axis that is
    over it (as a face of a hull is clipped); along an edge, those of the part
    beside it. Every point of an axis level with the face is equally near, so
    the nearest one is a matter of rounding, and with an end it could leave
    both points in one half (#357: the capsule tipped 0.25 degrees)."""
    var p0 = cc - cax * hl
    var p1 = cc + cax * hl
    var l0 = _box_to_local(cb, axb, p0)
    var ld = _box_to_local(cb, axb, p1) - l0
    var near = _seg_box_closest_t(p0, p1, cb, axb, hb)
    var lp = l0 + ld * near
    var out = 0  # sides of the box the nearest point is beyond
    var face = 0
    var least = Real(1e30)
    var free = 0
    for k in range(3):
        var beyond = abs(lp[k]) - hb[k]
        if beyond > 1e-3 * r:
            out += 1
        else:
            free = k
        if -beyond < least:
            least = -beyond
            face = k
    var m = ContactManifold[3].miss()
    var at = Array[AxisPoint, 2](fill=AxisPoint(0, 0, 0))
    if out <= 2:
        var lo = AxisPoint(0, 0, 0)
        var hi = AxisPoint(1, 0, 0)
        for k in range(3):
            if (out <= 1 and k != face) or (out == 2 and k == free):
                _clip_slab(l0[k], ld[k], hb[k], k, lo, hi)
        if lo.t <= hi.t and out <= 1:
            var sgn = Real(1) if lp[face] >= 0 else Real(-1)
            lo.face = Int(sgn) * (face + 1)
            hi.face = lo.face
            var gap_lo = (l0[face] + ld[face] * lo.t) * sgn - hb[face]
            var gap_hi = (l0[face] + ld[face] * hi.t) * sgn - hb[face]
            if gap_hi < gap_lo:
                swap(lo, hi)
                swap(gap_lo, gap_hi)
            if gap_lo > r:
                return (m, at^)
            m = ContactManifold[3].hit_along(axb[face] * -sgn)
            # (a point of the axis inside the box is the contact point itself)
            m.add(p0 + (p1 - p0) * lo.t - axb[face] * (sgn * max(gap_lo, 0)), r - gap_lo)
            at[0] = lo
            var apart = (p1 - p0) * (hi.t - lo.t)
            if gap_hi <= r and dot(apart, apart) > r * r * 0.04:
                m.add(p0 + (p1 - p0) * hi.t - axb[face] * (sgn * max(gap_hi, 0)), r - gap_hi)
                at[1] = hi
            return (m, at^)
        if lo.t < hi.t and out == 2:
            var here = sphere_box_manifold(p0 + (p1 - p0) * near, r, cb, axb, hb)
            var a = sphere_box_manifold(p0 + (p1 - p0) * lo.t, r, cb, axb, hb)
            var b = sphere_box_manifold(p0 + (p1 - p0) * hi.t, r, cb, axb, hb)
            var apart = (p1 - p0) * (hi.t - lo.t)
            if (
                here.hit and a.hit and b.hit and dot(apart, apart) > r * r * 0.04
                and min(a.depths[0], b.depths[0]) > here.depths[0] - 1e-3 * r
            ):
                m = ContactManifold[3].hit_along(a.normal)
                m.add(a.points[0], a.depths[0])
                m.add(b.points[0], b.depths[0])
                at[0] = lo
                at[1] = hi
                return (m, at^)
    var have = False
    var probes = Array[Real, 3](fill=0)
    probes[0] = near
    probes[1] = 0
    probes[2] = 1
    for pi in range(3):
        var t = probes[pi]
        var sp = p0 + (p1 - p0) * t
        var sm = sphere_box_manifold(sp, r, cb, axb, hb)
        if not sm.hit:
            continue
        if not have:
            m = ContactManifold[3].hit_along(sm.normal)
            m.add(sm.points[0], sm.depths[0])
            have = True
            at[0] = AxisPoint(t, 0, 0)
        else:
            # keep distinct probe points only (avoid t*==endpoint dupes)
            var dpt = sm.points[0] - m.points[0]
            if dot(dpt, dpt) > r * r * 0.04:
                m.add(sm.points[0], sm.depths[0])
                at[1] = AxisPoint(t, 0, 0)
        if m.count >= 2:
            break
    return (m, at^)


def capsule_box_manifold(
    cc: Vec3, cax: Vec3, hl: Real, r: Real, cb: Vec3, axb: Axes3, hb: Vec3
) -> ContactManifold[3]:
    """Up to 2 points: the ends of what lies over a face or along an edge of
    the box, else the deepest point of the axis and a penetrating end;
    normal points CAPSULE -> BOX."""
    return capsule_box_probed(cc, cax, hl, r, cb, axb, hb)[0]


def _seg_seg_closest(
    a0: Vec3, a1: Vec3, b0: Vec3, b1: Vec3
) -> Tuple[Vec3, Vec3]:
    """Closest points between two segments (standard clamped solve)."""
    var d1 = a1 - a0
    var d2 = b1 - b0
    var rr = a0 - b0
    var la = dot(d1, d1)
    var lb = dot(d2, d2)
    var f = dot(d2, rr)
    var s = Real(0)
    var t = Real(0)
    if la > 1e-12 and lb > 1e-12:
        var c = dot(d1, rr)
        var b = dot(d1, d2)
        var den = la * lb - b * b
        if abs(den) > 1e-12:
            s = min(max((b * f - c * lb) / den, 0), 1)
        t = (b * s + f) / lb
        if t < 0:
            t = 0
            s = min(max(-c / la, 0), 1)
        elif t > 1:
            t = 1
            s = min(max((b - c) / la, 0), 1)
    elif la > 1e-12:
        s = min(max(-dot(d1, rr) / la, 0), 1)
    elif lb > 1e-12:
        t = min(max(f / lb, 0), 1)
    return (a0 + d1 * s, b0 + d2 * t)


def capsule_capsule_manifold(
    ca: Vec3, axa: Vec3, ha: Real, ra: Real,
    cb: Vec3, axb: Vec3, hb: Real, rb: Real,
) -> ContactManifold[3]:
    var pts = _seg_seg_closest(
        ca - axa * ha, ca + axa * ha, cb - axb * hb, cb + axb * hb
    )
    return sphere_sphere_manifold(pts[0], ra, pts[1], rb)


def capsule_sphere_manifold(
    cc: Vec3, cax: Vec3, hl: Real, r: Real, cs: Vec3, rs: Real
) -> ContactManifold[3]:
    """Normal points CAPSULE -> SPHERE."""
    var p0 = cc - cax * hl
    var p1 = cc + cax * hl
    var d = p1 - p0
    var t = Real(0)
    var l2 = dot(d, d)
    if l2 > 1e-12:
        t = min(max(dot(cs - p0, d) / l2, 0), 1)
    return sphere_sphere_manifold(p0 + d * t, r, cs, rs)
