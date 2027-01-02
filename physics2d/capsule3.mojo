"""A 3D capsule seen from a plane (ROADMAP 17.107): its shadow, its
cross-section, and the part of a line that is inside it.

The shadow is a 2D capsule. The cross-section with a plane that is not parallel
to the axis is a part of an ellipse, closed by an arc of a circle where an end
of the capsule is in the plane. A `Poly2` has at most 8 vertices, so it is
taken as a polygon with rounded corners. The rounding is the least radius of
curvature of the outline. The vertices are placed where an integral over the
outline, of the root of the radius of curvature that is left, has equal steps:
then every edge is about equally far from the outline (the asymptotic optimum of
a polygon in a convex curve; Gruber, "Approximation of convex bodies", 1983).
One more pass evens out what is left, and half of the largest distance is
added to the radius, so the polygon is as far outside as inside.
`tests/test_dim_capsule_mixed.mojo` measures it.
"""

from std.math import acos, atan2, sqrt
from geometry.trig import cos, sin
from geometry.vec import Real, Vec2, Vec3, dot
from .collide2d import LINEAR_SLOP
from .shape2d import Poly2, dot2, len2, norm2, right_perp
from .shape3d import Shape3

comptime _PI: Real = 3.14159265358979
comptime _PARTS = 8  # of the ellipse's arc, for the integral


def capsule_shadow(s: Shape3, axis: Vec3) -> Poly2:
    """Of a capsule whose axis points along `axis`, on z = 0, about its centre."""
    var e = Vec2(axis[0], axis[1]) * s.h[1]
    if len2(e) * Real(2) < LINEAR_SLOP:
        return Poly2.circle(Vec2(0, 0), s.r)
    return Poly2.capsule(-e, e, s.r)


@fieldwise_init
struct _Cut(Copyable, ImplicitlyCopyable, Movable):
    """The outline of a cross-section: x along the axis' shadow, y across."""

    var r: Real
    var up: Real  # the axis' part along the plane's normal, above 0
    var flat: Real  # and in the plane
    var z: Real  # height of the centre
    var lo: Real  # the heights of the axis' points with a ball that reaches the plane
    var hi: Real

    @always_inline
    def far(self, n: Vec2) -> Vec2:
        """Its point farthest along the unit vector `n`."""
        var k = self.flat * n[0] / self.up
        var h = min(max(self.r * k / sqrt(1 + k * k), self.lo), self.hi)
        var ball = sqrt(max((self.r - h) * (self.r + h), Real(0)))
        return Vec2((h - self.z) / self.up * self.flat + ball * n[0], ball * n[1])


def capsule_section(s: Shape3, axis: Vec3, z: Real) -> Poly2:
    """Of a capsule with its centre at height `z`, by z = 0, about the
    projection of its centre. Nothing (count 0) when it does not reach the
    plane."""
    var r = s.r
    var hl = s.h[1]
    var a = axis if axis[2] >= 0 else -axis
    var up = min(a[2], Real(1))
    if not (abs(z) - hl * up < r):
        return Poly2()
    var along = Vec2(a[0], a[1])
    if Real(2) * hl * up < Real(1e-4) * r:  # parallel to the plane, or a ball
        var ball = sqrt(max((r - z) * (r + z), Real(0)))
        if hl * len2(along) * Real(2) < LINEAR_SLOP:
            return Poly2.circle(Vec2(0, 0), ball)
        return Poly2.capsule(along * -hl, along * hl, ball)
    var flat = len2(along)
    along = along * (Real(1) / flat) if flat > 0 else Vec2(1, 0)
    var c = _Cut(r, up, flat, z, max(z - hl * up, -r), min(z + hl * up, r))
    # the radii of the circles at the two ends, and the angles of the outline's normal up to which they go
    var ball0 = sqrt((r - c.hi) * (r + c.hi))
    var ball1 = sqrt((r - c.lo) * (r + c.lo))
    var end0 = acos(min(max(c.hi * up / max(ball0 * flat, Real(1e-12)), Real(-1)), Real(1)))
    var end1 = acos(min(max(c.lo * up / max(ball1 * flat, Real(1e-12)), Real(-1)), Real(1)))
    # the ellipse, by its own angle
    var big = r / up
    var x0 = atan2(max(r * sin(end0), Real(0)), big * cos(end0))
    var x1 = atan2(max(r * sin(end1), Real(0)), big * cos(end1))

    @always_inline
    def curve(x: Real) {imm} -> Tuple[Real, Real]:
        """Its radius of curvature, and how fast the normal turns with x."""
        var d = (big * sin(x)) ** 2 + (r * cos(x)) ** 2
        return (d * sqrt(d) / (big * r), big * r / d)

    var rho = min(curve(x0)[0], curve(x1)[0])
    if end0 > 0:
        rho = min(rho, ball0)
    if end1 < _PI:
        rho = min(rho, ball1)
    # the integral over the upper half: the circle at one end, the ellipse in parts, the other circle
    var sum = Array[Real, _PARTS + 3](fill=0)
    sum[1] = sqrt(max(ball0 - rho, Real(0))) * end0
    var step = (x1 - x0) / Real(_PARTS)
    for k in range(_PARTS):
        var at = curve(x0 + step * (Real(k) + Real(0.5)))
        sum[k + 2] = sum[k + 1] + sqrt(max(at[0] - rho, Real(0))) * at[1] * step
    sum[_PARTS + 2] = sum[_PARTS + 1] + sqrt(max(ball1 - rho, Real(0))) * (_PI - end1)
    var all = sum[_PARTS + 2]

    @always_inline
    def corner(want: Real) {imm} -> Vec2:
        """The core's outline where the integral is `want`."""
        var k = 0
        while k < _PARTS + 1 and sum[k + 1] < want:
            k += 1
        var part = min((want - sum[k]) / (sum[k + 1] - sum[k]), Real(1)) if sum[k + 1] > sum[k] else Real(0)
        var n: Vec2
        if 0 < k <= _PARTS:
            var x = x0 + step * (Real(k - 1) + part)
            n = norm2(Vec2(r * cos(x), big * sin(x)))
        else:
            var t = end0 * part if k == 0 else end1 + (_PI - end1) * part
            n = Vec2(cos(t), sin(t))
        var p = c.far(n) - n * rho
        return Vec2(p[0], max(p[1], Real(0)))

    # five corners from tip to tip; the lower half mirrors them
    var p = Array[Vec2, 5](fill=Vec2(0, 0))
    var at = Array[Real, 5](fill=0)
    p[0] = c.far(Vec2(1, 0)) - Vec2(rho, 0)
    p[4] = c.far(Vec2(-1, 0)) + Vec2(rho, 0)
    for k in range(1, 4):
        at[k] = all * Real(k) * Real(0.25)
        p[k] = corner(at[k])
    at[4] = all
    var most: Real = 0
    for turn in range(2):
        var off = Array[Real, 4](fill=0)
        most = 0
        for k in range(4):
            var e = p[k + 1] - p[k]
            var l = len2(e)
            if l > 0:
                var n = right_perp(e) * (Real(1) / l)
                off[k] = max(dot2(c.far(n) - p[k], n) - rho, Real(0))
                most = max(most, off[k])
        if turn == 1 or most < Real(1e-3) * r:
            break
        var width = Array[Real, 4](fill=0)
        var total: Real = 0
        for k in range(4):
            width[k] = (at[k + 1] - at[k]) / sqrt(max(off[k] / most, Real(0.04)))
            total += width[k]
        for k in range(1, 4):
            at[k] = at[k - 1] + width[k - 1] * all / total
            p[k] = corner(at[k])
    var v = Array[Vec2, 8](fill=Vec2(0, 0))
    for k in range(8):
        var q = p[k] if k < 5 else Vec2(p[8 - k][0], -p[8 - k][1])
        v[k] = Vec2(along[0] * q[0] - along[1] * q[1], along[1] * q[0] + along[0] * q[1])
    return _rounded(v, rho + Real(0.5) * most, min(Real(0.25) * LINEAR_SLOP, Real(0.01) * r))


def _rounded(corners: Array[Vec2, 8], radius: Real, hair: Real) -> Poly2:
    """The hull of these corners, counter-clockwise, grown by `radius`; those
    less than `hair` outside the line between their neighbours are left out."""
    var v = corners.copy()
    var n = 8
    while n > 2:
        var least = hair
        var out = -1
        for k in range(n):
            var a = v[k - 1 if k > 0 else n - 1]
            var e = v[k + 1 if k + 1 < n else 0] - a
            var d = v[k] - a
            var l2 = dot2(e, e)
            d = d - e * (min(max(dot2(d, e) / l2, Real(0)), Real(1)) if l2 > 0 else Real(0))
            if len2(d) < least:
                least = len2(d)
                out = k
        if out < 0:
            break
        n -= 1
        for k in range(out, n):
            v[k] = v[k + 1]
    if n == 2:
        if len2(v[1] - v[0]) < hair:
            return Poly2.circle((v[0] + v[1]) * Real(0.5), radius)
        return Poly2.capsule(v[0], v[1], radius)
    var p = Poly2()
    for k in range(n):
        p._set(k, v[k], norm2(right_perp(v[k + 1 if k + 1 < n else 0] - v[k])))
    p.count = n
    p.radius = radius
    return p


def capsule_chord(s: Shape3, x: Vec3, n: Vec3) -> Optional[Vec2]:
    """The part of the line x + t n (`n` a unit vector) that is inside the
    placed capsule `s`, from t0 to t1."""
    var d = x - s.c
    var t0: Real = 1e30
    var t1: Real = -1e30
    for end in range(2):  # the balls at the ends
        var tip = s.a1 * (s.h[1] if end == 0 else -s.h[1])
        var o = d - tip
        var b = dot(o, n)
        var o2 = o - n * b
        var left = s.r * s.r - dot(o2, o2)
        if left > 0:
            t0 = min(t0, -b - sqrt(left))
            t1 = max(t1, -b + sqrt(left))
    # the cylinder between them
    var da = dot(d, s.a1)
    var na = dot(n, s.a1)
    var g = 1 - na * na
    var lo: Real = -1e30
    var hi: Real = 1e30
    var side = d - s.a1 * da
    if g > 1e-9:
        var across = n - s.a1 * na
        var b = dot(side, across) / g
        var o = side - across * b
        var left = (s.r * s.r - dot(o, o)) / g
        if left <= 0:
            lo = 1
            hi = 0
        else:
            lo = -b - sqrt(left)
            hi = -b + sqrt(left)
    elif dot(side, side) >= s.r * s.r:
        lo = 1
        hi = 0
    if abs(na) > 1e-9:
        lo = max(lo, min((-s.h[1] - da) / na, (s.h[1] - da) / na))
        hi = min(hi, max((-s.h[1] - da) / na, (s.h[1] - da) / na))
    elif abs(da) > s.h[1]:
        hi = lo - 1
    if hi > lo:
        t0 = min(t0, lo)
        t1 = max(t1, hi)
    if not (t1 > t0):
        return None
    return Vec2(t0, t1)
