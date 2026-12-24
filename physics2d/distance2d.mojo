"""2D distance and shape cast (ROADMAP 17.106): GJK on the core polygons
of two `Poly2`, then the radii; a translational cast by conservative
advancement.

`distance(a, b)` follows Box2D's b2ShapeDistance (simplex of up to three
Minkowski-difference vertices, barycentric solve), but it ends as van den
Bergen's GJK does: when the next vertex is not nearer to the origin than the
simplex by more than rounding. Box2D ends when the next vertex was in the last
simplex. Parallel sides put more than three vertices on one line, and rounding
can pick them in turn without end, none of them in the last simplex.
`cast(a, delta, b)` moves `a` along `delta` (t in [0, 1]) and returns the
first t at which the rounded shapes are within `CAST_TOLERANCE`: each step
advances by gap / (delta . n), which cannot pass the contact because the
shapes stay on either side of the separating line with normal n until the
gap along n has closed. A ray is the cast of a zero-radius circle.
"""

from std.math import sqrt
from geometry.vec import Real, Vec2
from .shape2d import Poly2, dot2, cross2, cross_sv, len2, norm2

comptime CAST_TOLERANCE: Real = 0.001
comptime _GJK_ITERS = 20
comptime _NEARER: Real = 1e-6  # a vertex within this angle of the simplex is not nearer
comptime _CAST_ITERS = 30


@fieldwise_init
struct Distance2(Copyable, ImplicitlyCopyable, Movable):
    var distance: Real  # between the rounded surfaces; < 0 when the cores are apart but the radii overlap
    var core_distance: Real  # between the core polygons (0 when they overlap)
    var pa: Vec2  # closest point on a's surface
    var pb: Vec2  # closest point on b's surface
    var normal: Vec2  # from a to b (zero when the cores overlap)
    var overlap: Bool  # the rounded shapes overlap (distance < 0, or the cores touch)


@fieldwise_init
struct _SV(Copyable, ImplicitlyCopyable, Movable):
    var wa: Vec2
    var wb: Vec2
    var w: Vec2
    var a: Real


def _support(p: Poly2, d: Vec2) -> Int:
    var best = 0
    var bv = dot2(p.vert(0), d)
    for i in range(1, p.count):
        var v = dot2(p.vert(i), d)
        if v > bv:
            bv = v
            best = i
    return best


def _sv(a: Poly2, b: Poly2, ia: Int, ib: Int) -> _SV:
    var wa = a.vert(ia)
    var wb = b.vert(ib)
    return _SV(wa, wb, wb - wa, 1)


def distance(a: Poly2, b: Poly2) -> Distance2:
    var v1 = _sv(a, b, 0, 0)
    var v2 = v1
    var v3 = v1
    var count = 1
    for _ in range(_GJK_ITERS):
        if count == 2:
            var e12 = v2.w - v1.w
            var d12_2 = -dot2(v1.w, e12)
            var d12_1 = dot2(v2.w, e12)
            if d12_2 <= 0:
                v1.a = 1
                count = 1
            elif d12_1 <= 0:
                v2.a = 1
                v1 = v2
                count = 1
            else:
                var inv = Real(1) / (d12_1 + d12_2)
                v1.a = d12_1 * inv
                v2.a = d12_2 * inv
        elif count == 3:
            var w1 = v1.w
            var w2 = v2.w
            var w3 = v3.w
            var e12 = w2 - w1
            var d12_1 = dot2(w2, e12)
            var d12_2 = -dot2(w1, e12)
            var e13 = w3 - w1
            var d13_1 = dot2(w3, e13)
            var d13_2 = -dot2(w1, e13)
            var e23 = w3 - w2
            var d23_1 = dot2(w3, e23)
            var d23_2 = -dot2(w2, e23)
            var n123 = cross2(e12, e13)
            var d123_1 = n123 * cross2(w2, w3)
            var d123_2 = n123 * cross2(w3, w1)
            var d123_3 = n123 * cross2(w1, w2)
            if d12_2 <= 0 and d13_2 <= 0:
                v1.a = 1
                count = 1
            elif d12_1 > 0 and d12_2 > 0 and d123_3 <= 0:
                var inv = Real(1) / (d12_1 + d12_2)
                v1.a = d12_1 * inv
                v2.a = d12_2 * inv
                count = 2
            elif d13_1 > 0 and d13_2 > 0 and d123_2 <= 0:
                var inv = Real(1) / (d13_1 + d13_2)
                v1.a = d13_1 * inv
                v3.a = d13_2 * inv
                v2 = v3
                count = 2
            elif d12_1 <= 0 and d23_2 <= 0:
                v2.a = 1
                v1 = v2
                count = 1
            elif d13_1 <= 0 and d23_1 <= 0:
                v3.a = 1
                v1 = v3
                count = 1
            elif d23_1 > 0 and d23_2 > 0 and d123_1 <= 0:
                var inv = Real(1) / (d23_1 + d23_2)
                v2.a = d23_1 * inv
                v3.a = d23_2 * inv
                v1 = v3
                count = 2
            else:
                var inv = Real(1) / (d123_1 + d123_2 + d123_3)
                v1.a = d123_1 * inv
                v2.a = d123_2 * inv
                v3.a = d123_3 * inv
                count = 3
        if count == 3:
            break
        var d: Vec2
        if count == 1:
            d = -v1.w
        else:
            var e12 = v2.w - v1.w
            var sgn = cross2(e12, -v1.w)
            d = cross_sv(1, e12) if sgn > 0 else Vec2(e12[1], -e12[0])
        if dot2(d, d) < Real(1e-12):
            break
        var nv = _sv(a, b, _support(a, -d), _support(b, d))
        var on = nv.w - v1.w
        if dot2(on, d) <= _NEARER * (abs(on[0]) + abs(on[1])) * (abs(d[0]) + abs(d[1])):
            break
        if count == 1:
            v2 = nv
        else:
            v3 = nv
        count += 1
    var pa: Vec2
    var pb: Vec2
    if count == 1:
        pa = v1.wa
        pb = v1.wb
    elif count == 2:
        pa = v1.wa * v1.a + v2.wa * v2.a
        pb = v1.wb * v1.a + v2.wb * v2.a
    else:
        pa = v1.wa * v1.a + v2.wa * v2.a + v3.wa * v3.a
        pb = pa
    var core = len2(pb - pa)
    var n = Vec2(0, 0)
    if core > Real(1e-9):
        n = (pb - pa) / core
        pa = pa + n * a.radius
        pb = pb - n * b.radius
        var dist = core - a.radius - b.radius
        return Distance2(dist, core, pa, pb, n, dist < 0)
    return Distance2(-a.radius - b.radius, 0, pa, pb, n, True)


@fieldwise_init
struct Cast2(Copyable, ImplicitlyCopyable, Movable):
    var hit: Bool
    var fraction: Real  # of the translation
    var point: Vec2  # contact point at `fraction`
    var normal: Vec2  # surface normal of the target, pointing toward the moving shape

    @staticmethod
    def miss() -> Self:
        return Self(False, 1, Vec2(0, 0), Vec2(0, 0))


def _moved(p: Poly2, d: Vec2) -> Poly2:
    var q = p
    for i in range(p.count):
        var v = p.vert(i) + d
        q.vx[2 * i] = v[0]
        q.vx[2 * i + 1] = v[1]
    return q


def cast(a: Poly2, delta: Vec2, b: Poly2) -> Cast2:
    """First fraction t in [0, 1] at which `a` moved by t * delta touches `b`.
    Shapes already touching at t = 0 hit with fraction 0 when `delta` moves
    `a` toward `b` (or the cores overlap), and miss when it moves away."""
    var t: Real = 0
    for it in range(_CAST_ITERS):
        var at = _moved(a, delta * t)
        var r = distance(at, b)
        if r.core_distance == 0:
            if it == 0:
                return Cast2(True, 0, r.pa, -norm2(delta))
            return Cast2(True, t, r.pa, -norm2(delta))
        var vn = dot2(delta, r.normal)
        if r.distance <= CAST_TOLERANCE:
            if vn <= 0 and it == 0:
                return Cast2.miss()
            return Cast2(True, t, (r.pa + r.pb) * Real(0.5), -r.normal)
        if vn <= 0:
            return Cast2.miss()
        t += (r.distance - Real(0.5) * CAST_TOLERANCE) / vn
        if t > 1:
            return Cast2.miss()
    return Cast2.miss()
