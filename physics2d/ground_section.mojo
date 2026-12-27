"""What a plane cuts from a triangle mesh or a height field, and the contacts
of a 2D body with it (`dim_mixed`, ROADMAP 17.107).

The section is a set of line segments, one for each triangle that the plane
goes through. The rules are those of `collide_ground`, one dimension lower:

  * The side: a mesh holds a body on the side its centre is on, a field only
    from outside of the ground. Behind a segment, but nearest to an end from
    which the line bends back, the body lies over that end and not inside.
  * A normal at the end of a segment has to lie between those of the two
    segments that meet there. One that does not: over a flat seam or a valley
    the segment holds with its face; beyond a ridge the contact is the other's.
  * Segments with one normal become one contact of at most 2 points.

A corner that is in the plane counts as above it. So a plane along the lines
of a grid cuts one of the two triangles at each of them, and a mesh that only
touches the plane from above has no section. The segment that goes on at an
end is found by its place, because then triangles between the two may be cut
in a single point.

Reference: Box2D's chain segments, which know the points before and after
them (https://box2d.org/documentation/md_simulation.html); those are
one-sided and their points are given, here both sides hold.
"""

from geometry.vec import Real, Vec2, Vec3, dot
from .collide2d import CPoint2, Manifold2, collide, collide_face
from .collide_ground import _BENDS, _BESIDE, _DROP, _FACE, _KEEP, _RIDGE, _SAME, _USE_FACE, _VALLEY
from .ground3 import Ground3
from .shape2d import Poly2, cross2, dot2, len2, norm2, right_perp
from .shape3d import Shape3

comptime MAX_ROWS = 8  # contacts of one body with one mesh; the deepest stay
comptime _POINT: Real = 1e-4  # metres: a shorter segment is a point, and ends this near are one
comptime _LEVEL: Real = 0.1  # sine: below this the ground's up direction does not count as one in the plane


@fieldwise_init
struct CutPlane(Copyable, ImplicitlyCopyable, Movable):
    """A plane and its axes; `u` x `v` = `n`."""

    var o: Vec3
    var u: Vec3
    var v: Vec3
    var n: Vec3

    @always_inline
    def coords(self, p: Vec3) -> Vec3:
        var d = p - self.o
        return Vec3(dot(d, self.u), dot(d, self.v), dot(d, self.n), 0)

    @always_inline
    def flat(self, d: Vec3) -> Vec2:
        return Vec2(dot(d, self.u), dot(d, self.v))


@fieldwise_init
struct Segment(Copyable, ImplicitlyCopyable, Movable):
    """From `a` to `b` in plane coordinates; `n` is right_perp(b - a), the
    front of its triangle. `at_a`, `at_b`: the direction in which the segment
    that goes on there ends, 0 when there is none or more than one."""

    var a: Vec2
    var b: Vec2
    var n: Vec2
    var at_a: Vec2
    var at_b: Vec2
    var slope: Real  # how far the segment goes along `n` when its triangle goes 1 along the plane's normal

    def flipped(self) -> Self:
        return Self(self.b, self.a, -self.n, self.at_b, self.at_a, -self.slope)


@always_inline
def _same_place(p: Vec2, q: Vec2) -> Bool:
    return len2(p - q) <= _POINT


struct GroundSection(Movable):
    """The part of a ground's section near a rectangle; the lists are kept
    from call to call."""

    var segs: List[Segment]
    var is_field: Bool
    var up: Vec2  # a field's own y axis in the plane
    var near: List[Int]

    def __init__(out self):
        self.segs = List[Segment]()
        self.is_field = False
        self.up = Vec2(0, 0)
        self.near = List[Int]()

    def cut(mut self, ground: Shape3, pl: CutPlane, lo: Vec2, hi: Vec2):
        """Fills `segs` with all of the section that meets the rectangle."""
        self.segs.clear()
        ref g = ground.ground()
        self.is_field = g.is_field
        self.up = pl.flat(ground.a1)
        var mid = (lo + hi) * Real(0.5)
        var half = (hi - lo) * Real(0.5) + _POINT
        var o = pl.o + pl.u * mid[0] + pl.v * mid[1] - ground.c
        var axes = [ground.a0, ground.a1, ground.a2]
        var c = Vec3(0, 0, 0, 0)
        var e = Vec3(0, 0, 0, 0)
        for k in range(3):
            c[k] = dot(o, axes[k])
            e[k] = abs(dot(pl.u, axes[k])) * half[0] + abs(dot(pl.v, axes[k])) * half[1] + _POINT
        g.near(c - e, c + e, self.near)
        for t in self.near:
            var r = g.tri(t)
            if r.flat():
                continue
            var p = [
                pl.coords(ground.c + ground.turned(r.a)),
                pl.coords(ground.c + ground.turned(r.b)),
                pl.coords(ground.c + ground.turned(r.c)),
            ]
            var ends = [Vec2(0, 0), Vec2(0, 0)]
            var count = 0
            for k in range(3):
                var from_p = p[k]
                var to_p = p[(k + 1) % 3]
                if (from_p[2] >= 0) == (to_p[2] >= 0):
                    continue
                # from the same end for both triangles of the edge
                if from_p[2] < 0:
                    swap(from_p, to_p)
                var s = from_p[2] / (from_p[2] - to_p[2])
                ends[count] = Vec2(from_p[0] + s * (to_p[0] - from_p[0]), from_p[1] + s * (to_p[1] - from_p[1]))
                count += 1
            if count != 2 or _same_place(ends[0], ends[1]):
                continue
            var front = pl.flat(ground.turned(r.n))
            var n = right_perp(norm2(ends[1] - ends[0]))
            var none = Vec2(0, 0)
            var slope = dot(ground.turned(r.n), pl.n) / max(len2(front), Real(1e-9))
            if dot2(n, front) >= 0:
                self.segs.append(Segment(ends[0], ends[1], n, none, none, slope))
            else:
                self.segs.append(Segment(ends[1], ends[0], -n, none, none, slope))
        self._join()

    def _join(mut self):
        for i in range(len(self.segs)):
            self.segs[i].at_a = self._goes_on(i, self.segs[i].a)
            self.segs[i].at_b = self._goes_on(i, self.segs[i].b)

    def _goes_on(self, i: Int, p: Vec2) -> Vec2:
        var out = Vec2(0, 0)
        var found = 0
        for k in range(len(self.segs)):
            if k == i:
                continue
            var s = self.segs[k]
            if _same_place(s.a, p):
                out = norm2(s.a - s.b)
                found += 1
            elif _same_place(s.b, p):
                out = norm2(s.b - s.a)
                found += 1
        return out if found == 1 else Vec2(0, 0)

    def _under(self, s: Segment, centre: Vec2) -> Bool:
        """Is `centre` straight below the segment of a field?"""
        var along = right_perp(self.up)
        var x = dot2(centre, along)
        var x0 = dot2(s.a, along)
        var x1 = dot2(s.b, along)
        return min(x0, x1) <= x <= max(x0, x1)

    def touch(self, body: Poly2, centre: Vec2, spec: Real, mut out: List[Manifold2]):
        """The contacts of `body`, one for each normal, from the ground to
        the body. Points up to `spec` apart are kept."""
        out.clear()
        for k in range(len(self.segs)):
            var s = self.segs[k]
            var over = False
            if dot2(centre - s.a, s.n) < 0:
                if self.is_field and len2(self.up) > _LEVEL:
                    over = not self._under(s, centre)
                else:
                    var along = dot2(centre - s.a, s.b - s.a)
                    if along <= 0:
                        over = dot2(s.at_a, s.n) > _BENDS
                    elif along >= dot2(s.b - s.a, s.b - s.a):
                        over = dot2(s.at_b, s.n) > _BENDS
                if not over:
                    if self.is_field:  # in the ground: out through this face, from any depth
                        _put(out, collide_face(s.a, s.b, body, spec))
                        continue
                    s = s.flipped()
            var m = collide(Poly2.capsule(s.a, s.b, 0), body, spec)
            if m.count == 0:
                continue
            var what = _judge(s, m.normal, over, self.is_field)
            if what == _USE_FACE:
                var was = _deepest(m)
                m = collide_face(s.a, s.b, body, spec)
                if m.count == 0 or _deepest(m) > max(_VALLEY, 4 * was):
                    continue
            if what != _DROP:
                _put(out, m)

    def nearest(self, centre: Vec2) -> Int:
        """The segment nearest to `centre`, -1 for none. Where two of them
        meet at the nearest point, the one that faces `centre` more: on the
        other one the point can be on the wrong side."""
        var best = -1
        var least: Real = 0
        var most: Real = 0
        for k in range(len(self.segs)):
            var s = self.segs[k]
            var e = s.b - s.a
            var x = min(max(dot2(centre - s.a, e) / dot2(e, e), Real(0)), Real(1))
            var far = len2(centre - s.a - e * x)
            var off = abs(dot2(centre - s.a, s.n))
            if best < 0 or far < least - _POINT or (far <= least + _POINT and off > most):
                best = k
                least = far
                most = off
        return best

    def is_past(self, centre: Vec2, front: Bool) -> Bool:
        """Is `centre` on the other side of the line than `front` says?"""
        var k = self.nearest(centre)
        return k >= 0 and (dot2(centre - self.segs[k].a, self.segs[k].n) < 0) == front

    def let_out(self, body: Poly2, centre: Vec2, front: Bool, spec: Real, mut out: List[Manifold2]):
        """The contact that brings a body whose centre is past the line back
        to its side, from any depth: through the nearest segment."""
        out.clear()
        var k = self.nearest(centre)
        if k >= 0:
            var s = self.segs[k] if front else self.segs[k].flipped()
            _put(out, collide_face(s.a, s.b, body, spec))

    def pierces(self, body: Poly2, centre: Vec2, slop: Real) -> Bool:
        """Is some of `body` more than `slop` in the ground, or across a sheet of it?"""
        var ms = List[Manifold2]()
        self.touch(body, centre, 0, ms)
        for m in ms:
            if _deepest(m) > slop:
                return True
        return False


def side_left(ground: Shape3, pl: CutPlane, at: Vec3) -> Int:
    """A point goes from `at`, in plane coordinates, straight to the plane:
    the side of the ground that it left on its way, 1 for the front, -1 for the
    back, 0 when it goes through no triangle or comes back to the same side.

    A triangle has the point when a line from it to one side crosses one of its
    edges: an edge that two triangles share then counts for one of them only."""
    ref g = ground.ground()
    var o = pl.o + pl.u * at[0] + pl.v * at[1] - ground.c
    var axes = [ground.a0, ground.a1, ground.a2]
    var lo = Vec3(0, 0, 0, 0)
    var hi = Vec3(0, 0, 0, 0)
    for k in range(3):
        var from_k = dot(o + pl.n * at[2], axes[k])
        var to_k = dot(o, axes[k])
        lo[k] = min(from_k, to_k) - _POINT
        hi[k] = max(from_k, to_k) + _POINT
    var near = List[Int]()
    g.near(lo, hi, near)
    var side = 0
    var first: Real = 0
    var times = 0
    for t in near:
        var r = g.tri(t)
        var n = ground.turned(r.n)
        var steep = dot(n, pl.n)
        if r.flat() or steep == 0:
            continue
        var p = [
            pl.coords(ground.c + ground.turned(r.a)),
            pl.coords(ground.c + ground.turned(r.b)),
            pl.coords(ground.c + ground.turned(r.c)),
        ]
        var has = False
        for k in range(3):
            var e0 = p[k]
            var e1 = p[(k + 1) % 3]
            if (e0[1] > at[1]) == (e1[1] > at[1]):
                continue
            # from the same end for both triangles of the edge
            if e0[1] > e1[1]:
                swap(e0, e1)
            has = has != (at[0] < e0[0] + (at[1] - e0[1]) / (e1[1] - e0[1]) * (e1[0] - e0[0]))
        if not has:
            continue
        var flat = pl.flat(n)
        var z = p[0][2] - (flat[0] * (at[0] - p[0][0]) + flat[1] * (at[1] - p[0][1])) / steep
        if (z >= 0) == (z >= at[2]):
            continue
        times += 1
        if side == 0 or abs(z - at[2]) < first:
            side = 1 if (at[2] - z) * steep > 0 else -1
            first = abs(z - at[2])
    return side if times % 2 == 1 else 0


def covers(ground: Shape3, p: Vec3) -> Bool:
    """Is `p` in the solid part of a height field, at any depth?"""
    ref g = ground.ground()
    if not g.is_field:
        return False
    var o = p - ground.c
    var at = Vec3(dot(o, ground.a0), dot(o, ground.a1), dot(o, ground.a2), 0)
    if at[0] < g.lo[0] or at[0] > g.hi[0] or at[2] < g.lo[2] or at[2] > g.hi[2] or at[1] > g.hi[1]:
        return False
    var near = List[Int]()
    g.near(Vec3(at[0], g.lo[1], at[2], 0), Vec3(at[0], g.hi[1], at[2], 0), near)
    for t in near:
        var r = g.tri(t)
        var v = [r.a - at, r.b - at, r.c - at]
        var inside = True
        for k in range(3):
            var a = v[k]
            var b = v[(k + 1) % 3]
            inside = inside and (b[2] - a[2]) * a[0] - (b[0] - a[0]) * a[2] <= 0
        if inside:
            return dot(r.n, v[0]) > 0
    return False


def _judge(s: Segment, m: Vec2, over: Bool, is_field: Bool) -> Int:
    """Is `m`, from the segment to the body, a normal of the line here?"""
    var up = dot2(m, s.n)
    if up > _FACE:
        return _KEEP
    if over and up < -_BENDS:
        return _DROP
    if up < (_VALLEY if is_field else -_BENDS):
        return _USE_FACE
    var w = s.at_b if dot2(m, s.b - s.a) > 0 else s.at_a
    if dot2(m, w) >= -_BESIDE:
        return _KEEP
    return _DROP if over or dot2(w, s.n) > _RIDGE else _USE_FACE


def _deepest(m: Manifold2) -> Real:
    var d = -m.p0.separation
    return max(d, -m.p1.separation) if m.count > 1 else d


def _put(mut out: List[Manifold2], m: Manifold2):
    """Adds `m`, or its points to the contact with the same normal: of these
    the two outermost stay."""
    if m.count == 0:
        return
    for k in range(len(out)):
        if dot2(out[k].normal, m.normal) <= _SAME:
            continue
        for i in range(m.count):
            _widen(out[k], m.point(i))
        return
    if len(out) < MAX_ROWS:
        out.append(m)
        return
    var least = 0
    for k in range(1, len(out)):
        if _deepest(out[k]) < _deepest(out[least]):
            least = k
    if _deepest(out[least]) < _deepest(m):
        out[least] = m


def _widen(mut m: Manifold2, p: CPoint2):
    var along = right_perp(m.normal)
    if m.count == 1:
        if _same_place(m.p0.point, p.point):
            if p.separation < m.p0.separation:
                m.p0 = p
            return
        m.p1 = p
        m.count = 2
        return
    var x0 = dot2(m.p0.point, along)
    var x1 = dot2(m.p1.point, along)
    var x = dot2(p.point, along)
    if x < min(x0, x1):
        if x0 < x1:
            m.p0 = p
        else:
            m.p1 = p
    elif x > max(x0, x1):
        if x0 > x1:
            m.p0 = p
        else:
            m.p1 = p
