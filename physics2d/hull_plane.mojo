"""A convex polyhedron seen from a plane (ROADMAP 17.107): the points whose hull
is its shadow or its cross-section, a polygon of at most 8 corners for them, and
the part of a line that is inside it.

A `Poly2` has at most 8 vertices. Of an outline with more, the one nearest the
line between its neighbours is left out, again and again; half of the largest
distance that is then missing is added as a radius, so the polygon is as far
outside as inside. `tests/test_dim_hull_mixed.mojo` measures it.
"""

from geometry.vec import Real, Vec2, Vec3, dot
from geometry.quat import Quat
from .collide2d import LINEAR_SLOP
from .hull3 import Hull3
from .shape2d import MAX_POLY, Poly2, dot2, len2, norm2, right_perp
from .shape3d import Shape3


def hull_shadow_points(h: Hull3, q: Quat) -> List[Vec2]:
    """The corners of the hull with orientation `q`, seen along z."""
    var out = List[Vec2](capacity=len(h.v))
    for v in h.v:
        var p = q.rotate(v)
        out.append(Vec2(p[0], p[1]))
    return out^


def hull_section_points(h: Hull3, q: Quat, z: Real) -> List[Vec2]:
    """Where the edges of the hull with orientation `q`, its centre at height
    `z`, go through z = 0. None when it does not reach through the plane."""
    var p = List[Vec3](capacity=len(h.v))
    var below = False
    var above = False
    for v in h.v:
        var x = q.rotate(v) + Vec3(0, 0, z, 0)
        below = below or x[2] < 0
        above = above or x[2] > 0
        p.append(x)
    var out = List[Vec2]()
    if not (below and above):
        return out^
    for x in p:
        if x[2] == 0:
            out.append(Vec2(x[0], x[1]))
    for e in h.edges:
        var a = p[e.a]
        var b = p[e.b]
        if (a[2] < 0 and b[2] > 0) or (a[2] > 0 and b[2] < 0):
            var t = a[2] / (a[2] - b[2])
            out.append(Vec2(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
    return out^


def few_corners(outline: List[Vec2]) -> Poly2:
    """A polygon of at most 8 corners for a convex outline, counter-clockwise."""
    var n = len(outline)
    var size: Real = 0
    for k in range(1, n):
        size = max(size, len2(outline[k] - outline[0]))
    var hair = min(Real(0.25) * LINEAR_SLOP, Real(0.005) * size)
    var v = outline.copy()
    while n > 3:
        var least = Real.max
        var out = 0
        for k in range(n):
            var a = v[k - 1 if k > 0 else n - 1]
            var e = v[k + 1 if k + 1 < n else 0] - a
            var d = dot2(v[k] - a, norm2(right_perp(e)))
            if d < least:
                least = d
                out = k
        if n <= MAX_POLY and least >= hair:
            break
        _ = v.pop(out)
        n -= 1
    var p = Poly2()
    for k in range(n):
        p._set(k, v[k], norm2(right_perp(v[k + 1 if k + 1 < n else 0] - v[k])))
    p.count = n
    var most: Real = 0
    for x in outline:
        var beyond = -Real.max
        for k in range(n):
            beyond = max(beyond, dot2(x - p.vert(k), p.norm(k)))
        most = max(most, beyond)
    if most > hair:
        p.radius = Real(0.5) * most
    return p


@fieldwise_init
struct HullChord(Copyable, ImplicitlyCopyable, Movable):
    """The part of a line inside a hull, from t0 through face f0 to t1 through
    face f1; none when t0 > t1."""

    var t0: Real
    var t1: Real
    var f0: Int
    var f1: Int


def hull_chord(s: Shape3, start: Vec3, along: Vec3) -> HullChord:
    """Of the line start + t along, `start` from the centre of the placed hull."""
    ref h = s.poly()
    var p = Vec3(dot(start, s.a0), dot(start, s.a1), dot(start, s.a2), 0)
    var d = Vec3(dot(along, s.a0), dot(along, s.a1), dot(along, s.a2), 0)
    var c = HullChord(-1e30, 1e30, 0, 0)
    for f in range(len(h.normal)):
        var go = dot(h.normal[f], d)
        var left = h.offset[f] - dot(h.normal[f], p)
        if abs(go) < Real(1e-6):
            if left < 0:
                return HullChord(1e30, -1e30, 0, 0)
        elif go > 0:
            if left / go < c.t1:
                c.t1 = left / go
                c.f1 = f
        elif left / go > c.t0:
            c.t0 = left / go
            c.f0 = f
    return c


def hull_extent(s: Shape3, n: Vec3) -> Real:
    """How far the placed hull reaches from its centre along the unit vector n."""
    var u = Vec3(dot(n, s.a0), dot(n, s.a1), dot(n, s.a2), 0)
    var most = -Real.max
    for v in s.poly().v:
        most = max(most, dot(v, u))
    return most
