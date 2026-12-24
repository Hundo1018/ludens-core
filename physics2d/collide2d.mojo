"""2D contact manifolds (ROADMAP 17.106): circle, capsule and convex polygon
pairs, all as rounded convex polygons (`shape2d.Poly2`).

The polygon pair follows Box2D v3's b2CollidePolygons: SAT on the core
polygons picks the reference edge, the incident edge is clipped against
it, and when the cores are apart by more than a tenth of the linear slop
the closest features come from a segment distance (vertex-vertex normals).
Points closer than `speculative` (separation may be positive) are kept, so
the solver can stop a body before it reaches the other one.

All inputs are in the world frame; the normal points from A to B; each
point sits midway between the two surfaces and carries a feature id that
stays the same while the same features touch (warm starting).
"""

from std.math import sqrt
from geometry.vec import Real, Vec2
from .shape2d import Poly2, dot2, cross2, norm2, len2, left_perp

comptime LINEAR_SLOP: Real = 0.005
comptime SPECULATIVE: Real = 4 * LINEAR_SLOP
comptime _FLT_EPS: Real = 1.1920929e-07


@fieldwise_init
struct CPoint2(Copyable, ImplicitlyCopyable, Movable):
    var point: Vec2  # world, midway between the surfaces
    var separation: Real  # < 0 = overlap
    var id: UInt32  # feature key


@fieldwise_init
struct Manifold2(Copyable, ImplicitlyCopyable, Movable):
    var normal: Vec2  # from A to B
    var count: Int
    var p0: CPoint2
    var p1: CPoint2

    @staticmethod
    def empty() -> Self:
        var z = CPoint2(Vec2(0, 0), 0, 0)
        return Self(Vec2(0, 1), 0, z, z)

    def point(self, i: Int) -> CPoint2:
        return self.p0 if i == 0 else self.p1

    def flipped(self) -> Self:
        """The same contact seen from B (normal reversed)."""
        return Self(-self.normal, self.count, self.p0, self.p1)


@always_inline
def _make_id(a: Int, b: Int) -> UInt32:
    return (UInt32(a & 0xFF) << 8) | UInt32(b & 0xFF)


def _one(n: Vec2, ca: Vec2, cb: Vec2, id: UInt32) -> Manifold2:
    var m = Manifold2.empty()
    m.normal = n
    m.count = 1
    m.p0 = CPoint2((ca + cb) * Real(0.5), dot2(cb - ca, n), id)
    return m


def collide_circles(a: Poly2, b: Poly2, speculative: Real) -> Manifold2:
    var d = b.vert(0) - a.vert(0)
    var dist = len2(d)
    if dist - a.radius - b.radius > speculative:
        return Manifold2.empty()
    var n = d / dist if dist > Real(1e-9) else Vec2(0, 1)
    var ca = a.vert(0) + n * a.radius
    var cb = b.vert(0) - n * b.radius
    return _one(n, ca, cb, 0)


def _closest_on_segment(a: Vec2, b: Vec2, p: Vec2) -> Tuple[Vec2, Real]:
    var e = b - a
    var ee = dot2(e, e)
    var t: Real = 0
    if ee > 0:
        t = min(max(dot2(p - a, e) / ee, Real(0)), Real(1))
    return (a + e * t, t)


def collide_poly_circle(p: Poly2, c: Poly2, speculative: Real) -> Manifold2:
    """Polygon or capsule (A) against a circle (B)."""
    var center = c.vert(0)
    var radius = p.radius + c.radius
    if p.count == 2:
        var q = _closest_on_segment(p.vert(0), p.vert(1), center)[0]
        var d = center - q
        var dist = len2(d)
        if dist - radius > speculative:
            return Manifold2.empty()
        var n = d / dist if dist > Real(1e-9) else p.norm(0)
        return _one(n, q + n * p.radius, center - n * c.radius, 0)
    var best = 0
    var sep = -Real.max
    for i in range(p.count):
        var s = dot2(p.norm(i), center - p.vert(i))
        if s > sep:
            sep = s
            best = i
    if sep - radius > speculative:
        return Manifold2.empty()
    var v1 = p.vert(best)
    var v2 = p.vert((best + 1) % p.count)
    var u1 = dot2(center - v1, v2 - v1)
    var u2 = dot2(center - v2, v1 - v2)
    if u1 < 0 and sep > _FLT_EPS:
        var d = center - v1
        var dist = len2(d)
        if dist - radius > speculative:
            return Manifold2.empty()
        var n = d / dist
        return _one(n, v1 + n * p.radius, center - n * c.radius, UInt32(best))
    if u2 < 0 and sep > _FLT_EPS:
        var d = center - v2
        var dist = len2(d)
        if dist - radius > speculative:
            return Manifold2.empty()
        var n = d / dist
        return _one(n, v2 + n * p.radius, center - n * c.radius, UInt32((best + 1) % p.count))
    var n = p.norm(best)
    var ca = center - n * (dot2(center - v1, n) - p.radius)
    return _one(n, ca, center - n * c.radius, UInt32(best))


def _max_separation(p1: Poly2, p2: Poly2) -> Tuple[Int, Real]:
    var best = 0
    var max_sep = -Real.max
    for i in range(p1.count):
        var n = p1.norm(i)
        var v1 = p1.vert(i)
        var si = Real.max
        for j in range(p2.count):
            var sij = dot2(n, p2.vert(j) - v1)
            if sij < si:
                si = sij
        if si > max_sep:
            max_sep = si
            best = i
    return (best, max_sep)


@fieldwise_init
struct _SegDist(Copyable, ImplicitlyCopyable, Movable):
    var c1: Vec2
    var c2: Vec2
    var f1: Real
    var f2: Real
    var dist_sq: Real


def _segment_distance(p1: Vec2, q1: Vec2, p2: Vec2, q2: Vec2) -> _SegDist:
    """Closest points of segments p1-q1 and p2-q2 (Box2D's b2SegmentDistance)."""
    var d1 = q1 - p1
    var d2 = q2 - p2
    var r = p1 - p2
    var dd1 = dot2(d1, d1)
    var dd2 = dot2(d2, d2)
    var rd1 = dot2(r, d1)
    var rd2 = dot2(r, d2)
    var eps_sq = _FLT_EPS * _FLT_EPS
    var f1: Real = 0
    var f2: Real = 0
    if dd1 < eps_sq or dd2 < eps_sq:
        if dd1 >= eps_sq:
            f1 = min(max(-rd1 / dd1, Real(0)), Real(1))
        elif dd2 >= eps_sq:
            f2 = min(max(rd2 / dd2, Real(0)), Real(1))
    else:
        var d12 = dot2(d1, d2)
        var denom = dd1 * dd2 - d12 * d12
        if denom != 0:
            f1 = min(max((d12 * rd2 - rd1 * dd2) / denom, Real(0)), Real(1))
        f2 = (d12 * f1 + rd2) / dd2
        if f2 < 0:
            f2 = 0
            f1 = min(max(-rd1 / dd1, Real(0)), Real(1))
        elif f2 > 1:
            f2 = 1
            f1 = min(max((d12 - rd1) / dd1, Real(0)), Real(1))
    var c1 = p1 + d1 * f1
    var c2 = p2 + d2 * f2
    var d = c1 - c2
    return _SegDist(c1, c2, f1, f2, dot2(d, d))


def _clip(a: Poly2, b: Poly2, edge_a: Int, edge_b: Int, flip: Bool, speculative: Real) -> Manifold2:
    var i11: Int
    var i12: Int
    var i21: Int
    var i22: Int
    var r1: Real
    var r2: Real
    var normal: Vec2
    var v11: Vec2
    var v12: Vec2
    var v21: Vec2
    var v22: Vec2
    if flip:
        i11 = edge_b
        i12 = (edge_b + 1) % b.count
        i21 = edge_a
        i22 = (edge_a + 1) % a.count
        normal = b.norm(i11)
        v11 = b.vert(i11)
        v12 = b.vert(i12)
        v21 = a.vert(i21)
        v22 = a.vert(i22)
        r1 = b.radius
        r2 = a.radius
    else:
        i11 = edge_a
        i12 = (edge_a + 1) % a.count
        i21 = edge_b
        i22 = (edge_b + 1) % b.count
        normal = a.norm(i11)
        v11 = a.vert(i11)
        v12 = a.vert(i12)
        v21 = b.vert(i21)
        v22 = b.vert(i22)
        r1 = a.radius
        r2 = b.radius
    var tangent = left_perp(normal)
    var lower1: Real = 0
    var upper1 = dot2(v12 - v11, tangent)
    var upper2 = dot2(v21 - v11, tangent)
    var lower2 = dot2(v22 - v11, tangent)
    var v_lower = v22
    if lower2 < lower1 and upper2 - lower2 > _FLT_EPS:
        var t = (lower1 - lower2) / (upper2 - lower2)
        v_lower = v22 + (v21 - v22) * t
    var v_upper = v21
    if upper2 > upper1 and upper2 - lower2 > _FLT_EPS:
        var t = (upper1 - lower2) / (upper2 - lower2)
        v_upper = v22 + (v21 - v22) * t
    var sep_lower = dot2(v_lower - v11, normal)
    var sep_upper = dot2(v_upper - v11, normal)
    v_lower = v_lower + normal * (Real(0.5) * (r1 - r2 - sep_lower))
    v_upper = v_upper + normal * (Real(0.5) * (r1 - r2 - sep_upper))
    var radius = r1 + r2
    var m = Manifold2.empty()
    if not flip:
        m.normal = normal
        if sep_lower - radius <= speculative:
            m.p0 = CPoint2(v_lower, sep_lower - radius, _make_id(i11, i22))
            m.count = 1
        if sep_upper - radius <= speculative:
            var cp = CPoint2(v_upper, sep_upper - radius, _make_id(i12, i21))
            if m.count == 0:
                m.p0 = cp
            else:
                m.p1 = cp
            m.count += 1
    else:
        m.normal = -normal
        if sep_upper - radius <= speculative:
            m.p0 = CPoint2(v_upper, sep_upper - radius, _make_id(i21, i12))
            m.count = 1
        if sep_lower - radius <= speculative:
            var cp = CPoint2(v_lower, sep_lower - radius, _make_id(i22, i11))
            if m.count == 0:
                m.p0 = cp
            else:
                m.p1 = cp
            m.count += 1
    return m


def collide_polygons(a: Poly2, b: Poly2, speculative: Real) -> Manifold2:
    """Two polygons or capsules (2..8 core vertices each)."""
    var ra = _max_separation(a, b)
    var rb = _max_separation(b, a)
    var edge_a = ra[0]
    var sep_a = ra[1]
    var edge_b = rb[0]
    var sep_b = rb[1]
    var radius = a.radius + b.radius
    if sep_a > speculative + radius or sep_b > speculative + radius:
        return Manifold2.empty()
    var flip: Bool
    if sep_b > sep_a + Real(0.1) * LINEAR_SLOP:
        flip = True
        var dir = b.norm(edge_b)
        var min_dot = Real.max
        edge_a = 0
        for i in range(a.count):
            var d = dot2(dir, a.norm(i))
            if d < min_dot:
                min_dot = d
                edge_a = i
    else:
        flip = False
        var dir = a.norm(edge_a)
        var min_dot = Real.max
        edge_b = 0
        for i in range(b.count):
            var d = dot2(dir, b.norm(i))
            if d < min_dot:
                min_dot = d
                edge_b = i
    if max(sep_a, sep_b) > Real(0.1) * LINEAR_SLOP:
        var i11 = edge_a
        var i12 = (edge_a + 1) % a.count
        var i21 = edge_b
        var i22 = (edge_b + 1) % b.count
        var v11 = a.vert(i11)
        var v12 = a.vert(i12)
        var v21 = b.vert(i21)
        var v22 = b.vert(i22)
        var r = _segment_distance(v11, v12, v21, v22)
        var vertex_vertex = (r.f1 == 0 or r.f1 == 1) and (r.f2 == 0 or r.f2 == 1)
        if vertex_vertex:
            var pa = v11 if r.f1 == 0 else v12
            var pb = v21 if r.f2 == 0 else v22
            var ia = i11 if r.f1 == 0 else i12
            var ib = i21 if r.f2 == 0 else i22
            var dist = sqrt(r.dist_sq)
            if dist > speculative + radius:
                return Manifold2.empty()
            var n = norm2(pb - pa)
            if dist < Real(1e-9):
                n = a.norm(edge_a)
            return _one(n, pa + n * a.radius, pb - n * b.radius, _make_id(ia, ib))
    return _clip(a, b, edge_a, edge_b, flip, speculative)


def collide_face(a: Vec2, b: Vec2, body: Poly2, speculative: Real) -> Manifold2:
    """`body` against the one-sided segment a -> b whose normal is
    right_perp(b - a): the incident body edge clipped to the segment, or the
    circle's centre projected onto it. Used for a tile face that must be the
    contact normal."""
    var face = Poly2.capsule(a, b, 0)
    if body.count == 1:
        var n = face.norm(0)
        var c = body.vert(0)
        var t = dot2(c - a, b - a)
        if t < 0 or t > dot2(b - a, b - a):
            return Manifold2.empty()
        var s = dot2(c - a, n) - body.radius
        if s > speculative:
            return Manifold2.empty()
        return _one(n, c - n * (body.radius + s), c - n * body.radius, 0)
    var dir = face.norm(0)
    var edge_b = 0
    var min_dot = Real.max
    for i in range(body.count):
        var d = dot2(dir, body.norm(i))
        if d < min_dot:
            min_dot = d
            edge_b = i
    # clipping assumes that the edges overlap along the face: it extends an
    # edge that ends beside it
    var t = b - a
    var tt = dot2(t, t)
    var u1 = dot2(body.vert(edge_b) - a, t)
    var u2 = dot2(body.vert((edge_b + 1) % body.count) - a, t)
    if max(u1, u2) < 0 or min(u1, u2) > tt:
        return Manifold2.empty()
    var m = _clip(face, body, 0, edge_b, False, speculative)
    var out = Manifold2.empty()
    out.normal = m.normal
    for i in range(m.count):
        var cp = m.point(i)
        var u = dot2(cp.point - a, t)
        if u >= -LINEAR_SLOP * len2(t) and u <= tt + LINEAR_SLOP * len2(t):
            if out.count == 0:
                out.p0 = cp
            else:
                out.p1 = cp
            out.count += 1
    return out


def collide(a: Poly2, b: Poly2, speculative: Real) -> Manifold2:
    """Dispatch on the vertex counts (1 = circle)."""
    if a.count == 1 and b.count == 1:
        return collide_circles(a, b, speculative)
    if b.count == 1:
        return collide_poly_circle(a, b, speculative)
    if a.count == 1:
        return collide_poly_circle(b, a, speculative).flipped()
    return collide_polygons(a, b, speculative)
