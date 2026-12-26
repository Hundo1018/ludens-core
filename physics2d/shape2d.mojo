"""2D shapes for `physics2d` (ROADMAP 17.106): rotation, transform, and the
three shape kinds every 2D body uses.

Every shape is a rounded convex polygon: `count` core vertices plus a
radius. A circle is one vertex with a radius, a capsule two vertices with a
radius, a box or convex polygon 3..8 vertices with radius 0. One collision
routine per pair kind then covers them all (`collide2d`).

Rotation is stored as (cos, sin) and integrated without trig
(`Rot2.integrate`), so stepping a world calls no sin / cos and gives the
same bits on native x86-64 and wasm64.
"""

from std.math import sqrt
from geometry.vec import WorldType, Real, Vec2
from geometry.trig import sin, cos

comptime MAX_POLY = 8
comptime PI: Real = 3.14159265358979323846


@always_inline
def dot2(a: Vec2, b: Vec2) -> Real:
    return a[0] * b[0] + a[1] * b[1]


@always_inline
def cross2(a: Vec2, b: Vec2) -> Real:
    return a[0] * b[1] - a[1] * b[0]


@always_inline
def cross_sv(s: Real, v: Vec2) -> Vec2:
    """Cross of scalar s and vector v, for a scalar (angular velocity) and a vector."""
    return Vec2(-s * v[1], s * v[0])


@always_inline
def right_perp(v: Vec2) -> Vec2:
    return Vec2(v[1], -v[0])


@always_inline
def left_perp(v: Vec2) -> Vec2:
    return Vec2(-v[1], v[0])


@always_inline
def len2(v: Vec2) -> Real:
    return sqrt(v[0] * v[0] + v[1] * v[1])


@always_inline
def norm2(v: Vec2) -> Vec2:
    var l = len2(v)
    if l < Real(1e-12):
        return Vec2(0, 0)
    return v / l


@fieldwise_init
struct Rot2(Copyable, ImplicitlyCopyable, Movable):
    """A rotation as (cos, sin)."""

    var c: Real
    var s: Real

    @staticmethod
    def identity() -> Self:
        return Self(1, 0)

    @staticmethod
    def from_angle(a: Real) -> Self:
        return Self(cos(a), sin(a))

    @always_inline
    def rotate(self, v: Vec2) -> Vec2:
        return Vec2(self.c * v[0] - self.s * v[1], self.s * v[0] + self.c * v[1])

    @always_inline
    def inv_rotate(self, v: Vec2) -> Vec2:
        return Vec2(self.c * v[0] + self.s * v[1], -self.s * v[0] + self.c * v[1])

    def integrate(self, da: Real) -> Self:
        """Rotate by a small angle `da` and renormalise (Box2D v3's
        b2IntegrateRotation): no trig, exact for the step's first order."""
        var c = self.c - da * self.s
        var s = self.s + da * self.c
        var m = sqrt(c * c + s * s)
        var inv = Real(1) / m if m > 0 else Real(0)
        return Self(c * inv, s * inv)

    def mul(self, o: Self) -> Self:
        """Composition: apply o, then self."""
        return Self(self.c * o.c - self.s * o.s, self.s * o.c + self.c * o.s)

    def inv_mul(self, o: Self) -> Self:
        """Composition: apply o, then the inverse of self."""
        return Self(self.c * o.c + self.s * o.s, self.c * o.s - self.s * o.c)


@fieldwise_init
struct Xf2(Copyable, ImplicitlyCopyable, Movable):
    var p: Vec2
    var q: Rot2

    @always_inline
    def apply(self, v: Vec2) -> Vec2:
        return self.q.rotate(v) + self.p

    @always_inline
    def inv_apply(self, v: Vec2) -> Vec2:
        return self.q.inv_rotate(v - self.p)


struct Poly2(Copyable, ImplicitlyCopyable, Movable):
    """A rounded convex polygon in some frame: `count` vertices (1 = circle,
    2 = capsule, 3..8 = polygon), outward edge normals (edge i runs from
    vertex i to i + 1) and a radius. A value type (vertices in two 16-lane
    registers), so building one per pair allocates nothing."""

    var vx: SIMD[WorldType, 16]  # x0 y0 x1 y1 ...
    var nx: SIMD[WorldType, 16]
    var radius: Real
    var count: Int

    def __init__(out self):
        self.vx = SIMD[WorldType, 16](0)
        self.nx = SIMD[WorldType, 16](0)
        self.radius = 0
        self.count = 0

    @always_inline
    def vert(self, i: Int) -> Vec2:
        return Vec2(self.vx[2 * i], self.vx[2 * i + 1])

    @always_inline
    def norm(self, i: Int) -> Vec2:
        return Vec2(self.nx[2 * i], self.nx[2 * i + 1])

    @always_inline
    def _set(mut self, i: Int, v: Vec2, n: Vec2):
        self.vx[2 * i] = v[0]
        self.vx[2 * i + 1] = v[1]
        self.nx[2 * i] = n[0]
        self.nx[2 * i + 1] = n[1]

    @staticmethod
    def circle(center: Vec2, r: Real) -> Self:
        var p = Self()
        p._set(0, center, Vec2(0, 1))
        p.radius = r
        p.count = 1
        return p

    @staticmethod
    def capsule(a: Vec2, b: Vec2, r: Real) -> Self:
        var p = Self()
        var t = norm2(b - a)
        p._set(0, a, right_perp(t))
        p._set(1, b, left_perp(t))
        p.radius = r
        p.count = 2
        return p

    @staticmethod
    def box(hx: Real, hy: Real, center: Vec2 = Vec2(0, 0)) -> Self:
        var p = Self()
        p._set(0, center + Vec2(-hx, -hy), Vec2(0, -1))
        p._set(1, center + Vec2(hx, -hy), Vec2(1, 0))
        p._set(2, center + Vec2(hx, hy), Vec2(0, 1))
        p._set(3, center + Vec2(-hx, hy), Vec2(-1, 0))
        p.count = 4
        return p

    @staticmethod
    def polygon(verts: List[Vec2]) raises -> Self:
        """A convex polygon from counter-clockwise vertices (3..8). Raises on
        a wrong count, a clockwise or non-convex outline, or a zero-length
        edge."""
        var k = len(verts)
        if k < 3 or k > MAX_POLY:
            raise Error("Poly2.polygon: need 3..8 vertices, got " + String(k))
        var p = Self()
        for i in range(k):
            var a = verts[i]
            var b = verts[(i + 1) % k]
            var c = verts[(i + 2) % k]
            var e = b - a
            if len2(e) < Real(1e-6):
                raise Error("Poly2.polygon: zero-length edge at vertex " + String(i))
            if cross2(e, c - b) <= 0:
                raise Error("Poly2.polygon: vertices must be convex and counter-clockwise")
            p._set(i, a, norm2(right_perp(e)))
        p.count = k
        return p

    def transformed(self, xf: Xf2) -> Self:
        var p = Self()
        for i in range(self.count):
            p._set(i, xf.apply(self.vert(i)), xf.q.rotate(self.norm(i)))
        p.radius = self.radius
        p.count = self.count
        return p

    def bounds(self) -> Tuple[Vec2, Vec2]:
        """AABB of this (already placed) shape."""
        var lo = self.vert(0)
        var hi = lo
        for i in range(1, self.count):
            var w = self.vert(i)
            lo = min(lo, w)
            hi = max(hi, w)
        var r = Vec2(self.radius, self.radius)
        return (lo - r, hi + r)


@fieldwise_init
struct MassData2(Copyable, ImplicitlyCopyable, Movable):
    var mass: Real
    var center: Vec2  # body frame
    var inertia: Real  # about `center`


def mass_of(p: Poly2, density: Real) -> MassData2:
    """Mass, centroid and rotational inertia (about the centroid) of a shape
    with uniform `density` (kg / m^2). Polygons with a radius other than 0
    (other than capsules) are treated as their core polygon."""
    if p.count == 1:
        var r = p.radius
        var m = density * PI * r * r
        return MassData2(m, p.vert(0), m * Real(0.5) * r * r)
    if p.count == 2:
        var r = p.radius
        var a = p.vert(0)
        var b = p.vert(1)
        var l = len2(b - a)
        var ddd = l
        var box_m = density * (Real(2) * r * ddd)
        var circ_m = density * (PI * r * r)
        var m = box_m + circ_m
        var c = (a + b) * Real(0.5)
        # box about its centre + two half discs (parallel axis to their own
        # centroids, at l/2 + 4r/(3 pi) from c; Box2D's b2ComputeCapsuleMass)
        var lc = Real(4) * r / (Real(3) * PI)
        var h = Real(0.5) * l
        var circle_inertia = circ_m * (Real(0.5) * r * r + h * h + Real(2) * h * lc)
        var box_inertia = box_m * (Real(4) * r * r + l * l) / Real(12)
        return MassData2(m, c, circle_inertia + box_inertia)
    # polygon: triangle fan from the first vertex
    var origin = p.vert(0)
    var area: Real = 0
    var center = Vec2(0, 0)
    var rot_i: Real = 0
    var inv3 = Real(1) / Real(3)
    for i in range(1, p.count - 1):
        var e1 = p.vert(i) - origin
        var e2 = p.vert(i + 1) - origin
        var d = cross2(e1, e2)
        var tri = Real(0.5) * d
        area += tri
        center += (e1 + e2) * (tri * inv3)
        var intx2 = e1[0] * e1[0] + e2[0] * e1[0] + e2[0] * e2[0]
        var inty2 = e1[1] * e1[1] + e2[1] * e1[1] + e2[1] * e2[1]
        rot_i += (Real(0.25) * inv3 * d) * (intx2 + inty2)
    var m = density * area
    center = center / area
    var c = origin + center
    # inertia about the origin vertex, then shift to the centroid
    var i0 = density * rot_i
    var i_c = i0 - m * dot2(center, center)
    return MassData2(m, c, i_c)


def core_arm(p: Poly2, arm: Vec2, out_n: Vec2) -> Vec2:
    """`dim_world.shape_core_arm` in 2D: the part of the contact anchor `arm`
    that goes round when the body turns."""
    if p.count == 1:
        return Vec2(0, 0)
    if p.count == 2:  # the centre of mass is the middle of the line
        var e = (p.vert(1) - p.vert(0)) * 0.5
        var t = dot2(arm, e) / dot2(e, e)
        return e * min(max(t, Real(-1)), Real(1))
    return arm - out_n * p.radius


def core_reach(p: Poly2, outer: Real) -> Real:
    """How far from the centre of mass the farthest point is that goes round
    when the body turns, of a shape within `outer` of it."""
    if p.count == 1:
        return 0
    if p.count == 2:
        return len2(p.vert(1) - p.vert(0)) * 0.5
    return outer - p.radius
