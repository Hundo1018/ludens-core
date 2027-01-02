"""Contacts and casts of a ball, box, capsule or hull with a triangle mesh or
a height field (`ground3`, ROADMAP 17.107).

  * One triangle is a flat shape with two faces (`collide_hull._Flat`) or, for
    a ball, its nearest point.
  * The side: a mesh holds a body on the side its centre is on, a field only
    from above. Behind the plane of a triangle, but nearest to an edge from
    which the surface bends back (in a field: not straight below the
    triangle), the body lies over that edge and not inside: then only what
    does not push it in counts.
  * The normal at an edge or corner has to lie between those of the triangles
    that meet there (`Ground3.away`). One that does not: over a flat seam or a
    valley the triangle holds with its face, or not at all; beyond a ridge the
    contact is the other triangle's.
  * Triangles with one normal become one group of at most 4 points, so a box
    on a flat floor has 4 points however the floor is cut.
"""

from std.math import sqrt
from geometry.gjk_distance import support_distance
from geometry.vec import Real, Vec3, dot
from collision.collider_set import ShapeKind
from collision.manifold import ContactManifold, spread4_core
from .collide_hull import Cast3, _EXACT, _FACE_SLACK, _Cast, _Ends, _Flat, _best_face, _clip, _flat_flat, _is_flat, _most, _round_face, _round_flat
from .distance2d import CAST_TOLERANCE
from .ground3 import Ground3, Tri3
from .shape3d import Shape3

comptime MAX_GROUPS = 16  # of one body with one mesh; the deepest stay
comptime _GROUP_POINTS = 16
comptime _SAME: Real = 0.9999  # cosine of 0.8 degrees: normals of one group
comptime _FACE: Real = 0.9999995  # cosine of 0.06 degrees: the triangle's own normal
comptime _LEAN: Real = 0.02  # an edge that leans more than this along the normal's tilt touches with its end only
comptime _BESIDE: Real = 1e-3  # sine: how far a normal may be out of its range
comptime _RIDGE: Real = 0.17  # sine of 10 degrees: from here on the two sides of an edge are two surfaces
comptime _BENDS: Real = 1e-3
comptime _VALLEY: Real = 0.05  # metres: a face that is deeper than this in a valley is not what was touched
comptime _CAST_ITERS = 32

comptime _KEEP = 0
comptime _USE_FACE = 1
comptime _DROP = 2


struct _Group(Copyable, Movable):
    var n: Vec3  # from the ground to the body
    var count: Int
    var p: Array[Vec3, _GROUP_POINTS]
    var depth: Array[Real, _GROUP_POINTS]

    def __init__(out self, n: Vec3):
        self.n = n
        self.count = 0
        self.p = Array[Vec3, _GROUP_POINTS](fill=n)
        self.depth = Array[Real, _GROUP_POINTS](fill=0)

    def deepest(self) -> Real:
        var d = self.depth[0]
        for i in range(1, self.count):
            d = max(d, self.depth[i])
        return d

    def cut(mut self):
        """Down to 4 points."""
        var pick = spread4_core(Span(self.p), Span(self.depth), self.count, self.n)
        var p = self.p.copy()
        var d = self.depth.copy()
        for i in range(pick[1]):
            self.p[i] = p[pick[0][i]]
            self.depth[i] = d[pick[0][i]]
        self.count = pick[1]

    def ends(mut self):
        """Down to the two outermost: what a line has on a plane."""
        var far: Real = -1
        var a = 0
        var b = 1
        for i in range(self.count):
            for j in range(i + 1, self.count):
                var o = self.p[i] - self.p[j]
                if dot(o, o) > far:
                    far = dot(o, o)
                    a = i
                    b = j
        var p = self.p[b]
        var d = self.depth[b]
        self.p[0] = self.p[a]
        self.depth[0] = self.depth[a]
        self.p[1] = p
        self.depth[1] = d
        self.count = 2

    def add(mut self, x: Vec3, d: Real):
        for i in range(self.count):
            var o = self.p[i] - x
            if dot(o, o) < Real(1e-8):  # the corner two triangles share
                self.depth[i] = max(self.depth[i], d)
                return
        if self.count == _GROUP_POINTS:
            self.cut()
        self.p[self.count] = x
        self.depth[self.count] = d
        self.count += 1


struct GroundTouch(Movable):
    """What `touch_ground` found; the lists are kept from call to call."""

    var out: List[ContactManifold[3]]  # one per normal, from the ground to the body
    var near: List[Int]
    var groups: List[_Group]

    def __init__(out self):
        self.out = List[ContactManifold[3]]()
        self.near = List[Int]()
        self.groups = List[_Group]()

    def _add(mut self, m: ContactManifold[3], n: Vec3):
        var g = -1
        for i in range(len(self.groups)):
            if dot(self.groups[i].n, n) > _SAME:
                g = i
                break
        if g < 0:
            g = len(self.groups)
            if g == MAX_GROUPS:
                g = 0
                for i in range(1, MAX_GROUPS):
                    if self.groups[i].deepest() < self.groups[g].deepest():
                        g = i
                if self.groups[g].deepest() >= _most(m):
                    return
                self.groups[g] = _Group(n)
            else:
                self.groups.append(_Group(n))
        for i in range(m.count):
            self.groups[g].add(m.points[i], m.depths[i])


@fieldwise_init
struct _Nearest(Copyable, ImplicitlyCopyable, Movable):
    var p: Vec3
    var corner: Int  # -1 none
    var edge: Int  # from corner k to the next; -1 none


def _nearest(t: Tri3) -> _Nearest:
    """The point of the triangle nearest the origin (Ericson, Real-Time
    Collision Detection 5.1.5), and what it is on."""
    var u = t.b - t.a
    var v = t.c - t.a
    var d1 = -dot(u, t.a)
    var d2 = -dot(v, t.a)
    if d1 <= 0 and d2 <= 0:
        return _Nearest(t.a, 0, -1)
    var d3 = -dot(u, t.b)
    var d4 = -dot(v, t.b)
    if d3 >= 0 and d4 <= d3:
        return _Nearest(t.b, 1, -1)
    var vc = d1 * d4 - d3 * d2
    if vc <= 0 and d1 >= 0 and d3 <= 0:
        return _Nearest(t.a + u * (d1 / (d1 - d3)), -1, 0)
    var d5 = -dot(u, t.c)
    var d6 = -dot(v, t.c)
    if d6 >= 0 and d5 <= d6:
        return _Nearest(t.c, 2, -1)
    var vb = d5 * d2 - d1 * d6
    if vb <= 0 and d2 >= 0 and d6 <= 0:
        return _Nearest(t.a + v * (d2 / (d2 - d6)), -1, 2)
    var va = d3 * d6 - d5 * d4
    if va <= 0 and d4 >= d3 and d5 >= d6:
        return _Nearest(t.b + (t.c - t.b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6))), -1, 1)
    return _Nearest(t.n * dot(t.n, t.a), -1, -1)


struct _Side(Copyable, ImplicitlyCopyable, Movable):
    """A triangle about the body's centre, turned so that its front is the
    side the body is on."""

    var t: Tri3
    var i: Int
    var turned: Bool
    var over: Bool  # behind its plane, but not inside

    def __init__(out self, g: Ground3, i: Int, center: Vec3):
        var t = g.tri(i)
        self.i = i
        self.turned = False
        self.over = False
        self.t = Tri3(t.a - center, t.b - center, t.c - center, t.n)
        if dot(self.t.n, self.t.a) <= 0:
            return
        if g.is_field:
            self.over = not _under(self.t)  # behind a slope on the far side of a hill, not in the ground
            return
        var q = _nearest(self.t)
        if q.edge >= 0:
            self.over = self._bends(g, q.edge)
        elif q.corner >= 0:
            self.over = self._bends(g, q.corner) or self._bends(g, (q.corner + 2) % 3)
        if not self.over:
            self.turned = True
            self.t = Tri3(self.t.a, self.t.c, self.t.b, -t.n)

    def _bends(self, g: Ground3, k: Int) -> Bool:
        """Does the surface fall away behind edge `k`?"""
        var w = self.away(g, k)
        return Bool(w) and dot(w.value(), self.t.n) > _BENDS

    def away(self, g: Ground3, k: Int) -> Optional[Vec3]:
        return g.away(self.i, 2 - k if self.turned else k)

    def _at_edge(self, g: Ground3, k: Int, m: Vec3) -> Int:
        var w = self.away(g, k)
        if not w or dot(m, w.value()) >= -_BESIDE:
            return _KEEP
        return _DROP if self.over or dot(w.value(), self.t.n) > _RIDGE else _USE_FACE

    def judge(self, g: Ground3, m: Vec3) -> Int:
        """Is `m`, from the triangle to the body, a normal of the surface here?"""
        var up = dot(m, self.t.n)
        if up > _FACE:
            return _KEEP
        if self.over and up < -_BENDS:
            return _DROP
        if g.is_field and up < _VALLEY:
            return _USE_FACE
        var v = [self.t.a, self.t.b, self.t.c]
        var top = 0
        for i in range(1, 3):
            if dot(v[i], m) > dot(v[top], m):
                top = i
        var tilt = _LEAN * sqrt(max(1 - up * up, Real(0)))  # near the triangle's normal every edge is level
        for k in [top, (top + 2) % 3]:
            var u = v[(k + 1) % 3] - v[k]
            if abs(dot(u, m)) < tilt * sqrt(dot(u, u)):
                return self._at_edge(g, k, m)
        return max(self._at_edge(g, top, m), self._at_edge(g, (top + 2) % 3, m))


def _ball(g: Ground3, s: _Side, r: Real, spec: Real) -> ContactManifold[3]:
    """The ball is about the origin."""
    var none = ContactManifold[3].miss()
    var h = -dot(s.t.n, s.t.a)
    if h - r > spec or (h < -r - spec and not g.is_field):
        return none
    if g.is_field and h < 0:
        if s.over:
            return none
        var m = ContactManifold[3].hit_along(s.t.n)
        m.add(s.t.n * (Real(-0.5) * (h + r)), r - h)
        return m
    var q = _nearest(s.t)
    var l = sqrt(dot(q.p, q.p))
    if l - r > spec:
        return none
    var n = s.t.n
    if (q.edge >= 0 or q.corner >= 0) and l > Real(1e-5) * r:
        n = q.p * (Real(-1) / l)
        if s.judge(g, n) != _KEEP:
            return none  # beside this triangle: it is over another
    var m = ContactManifold[3].hit_along(n)
    m.add(q.p - n * (Real(0.5) * (l - r)), r - l)
    return m


def _under(t: Tri3) -> Bool:
    """Is the origin straight below or above the triangle of a field?"""
    var v = [t.a, t.b, t.c]
    for k in range(3):
        var p = v[k]
        var q = v[(k + 1) % 3]
        if (q[2] - p[2]) * p[0] - (q[0] - p[0]) * p[2] > 0:
            return False
    return True


def _line(g: Ground3, s: _Side, a: Shape3, f: _Flat, spec: Real) -> ContactManifold[3]:
    """A capsule about the origin; the normal from the triangle to it."""
    var p = -a.a1 * a.h[1]
    var d = a.a1 * (2 * a.h[1])
    var h0 = dot(s.t.n, p) - f.off[0]
    var h1 = h0 + dot(s.t.n, d)
    if min(h0, h1) - a.r > spec or (max(h0, h1) < -a.r - spec and not g.is_field):
        return ContactManifold[3].miss()
    var m: ContactManifold[3]
    if min(h0, h1) <= Real(1e-5) * a.r:
        var at = support_distance(_Ends(p, d), 0, f, 0)
        if at.dist > Real(1e-5) * a.r and not at.overlap:
            if g.is_field and max(h0, h1) < 0 and not s.over:
                m = ContactManifold[3].hit_along(s.t.n)
                _round_face(f, 0, p, d, a.r, spec, m)
                return m
            if at.dist - a.r > spec:
                return ContactManifold[3].miss()
            m = ContactManifold[3].hit_along(-at.normal)
            m.add(at.pb - at.normal * (Real(0.5) * (at.dist - a.r)), a.r - at.dist)
            return m
    m = _round_flat(a, f, Vec3(0, 0, 0, 0), spec)
    m.normal = -m.normal
    return m


def _on_face(f: _Flat, body: _Flat, spec: Real) -> ContactManifold[3]:
    """`_flat_flat` for the common case, a body that lies on the triangle: not
    deeper than another axis would have to be better by, and with its lowest
    point over it. No points in every other case."""
    var none = ContactManifold[3].miss()
    var on = _best_face(f, body, spec)
    if on.f != 0 or on.sep > spec or on.sep < -_FACE_SLACK:
        return none
    if _best_face(body, f, spec).sep > on.sep + _FACE_SLACK:
        return none
    var m = _clip(f, 0, body, spec, f.n[0])
    return m if m.count > 0 and _most(m) >= -on.sep - _EXACT else none


def touch_ground(s: Shape3, ground: Shape3, spec: Real, mut w: GroundTouch):
    """Fills `w.out`. Points up to `spec` apart are kept."""
    w.out.clear()
    w.groups.clear()
    ref g = ground.ground()
    var o = s.c - ground.c
    var center = Vec3(dot(o, ground.a0), dot(o, ground.a1), dot(o, ground.a2), 0)
    var a = s
    a.c = Vec3(0, 0, 0, 0)
    a.a0 = _into(ground, s.a0)
    a.a1 = _into(ground, s.a1)
    a.a2 = _into(ground, s.a2)
    var b = a.bounds()
    var more = Vec3(spec, spec, spec, 0)
    g.near(center + b[0] - more, center + b[1] + more, w.near)
    if len(w.near) == 0:
        return
    if s.kind == ShapeKind.sphere:
        for q in range(len(w.near)):
            var side = _Side(g, w.near[q], center)
            if side.t.flat():
                continue
            var m = _ball(g, side, s.r, spec)
            if m.count > 0:
                w._add(m, m.normal)
    elif s.kind == ShapeKind.capsule:
        var f = _Flat()
        for q in range(len(w.near)):
            var side = _Side(g, w.near[q], center)
            if side.t.flat():
                continue
            f.put(side.t.a, side.t.b, side.t.c, side.t.n, 2 if side.over else 1)
            var m = _line(g, side, a, f, spec)
            if m.count == 0:
                continue
            var what = side.judge(g, m.normal)
            if what == _USE_FACE:
                var was = _most(m)
                m = ContactManifold[3].hit_along(side.t.n)
                _round_face(f, 0, -a.a1 * a.h[1], a.a1 * (2 * a.h[1]), a.r, spec, m)
                if m.count == 0 or _most(m) > max(_VALLEY, 4 * was):
                    continue
            if what != _DROP:
                w._add(m, m.normal)
    else:
        var body = _Flat(a, a.c)
        var f = _Flat()
        for q in range(len(w.near)):
            var side = _Side(g, w.near[q], center)
            if side.t.flat():
                continue
            f.put(side.t.a, side.t.b, side.t.c, side.t.n, 2 if side.over else 1)
            var m = _on_face(f, body, spec)
            if m.count > 0:
                w._add(m, side.t.n)
                continue
            m = _flat_flat(f, body, spec)
            if m.count == 0:
                continue
            var what = side.judge(g, m.normal)
            if what == _USE_FACE:
                var was = _most(m)
                m = _clip(f, 0, body, spec, side.t.n)
                if m.count == 0 or _most(m) > max(_VALLEY, 4 * was):
                    continue
            if what != _DROP:
                w._add(m, m.normal)
    for i in range(len(w.groups)):
        if s.kind == ShapeKind.capsule and w.groups[i].count > 2:
            w.groups[i].ends()
        elif w.groups[i].count > 4:
            w.groups[i].cut()
        var m = ContactManifold[3].hit_along(ground.turned(w.groups[i].n))
        for k in range(w.groups[i].count):
            m.add(s.c + ground.turned(w.groups[i].p[k]), w.groups[i].depth[k])
        w.out.append(m)


@always_inline
def _into(s: Shape3, p: Vec3) -> Vec3:
    return Vec3(dot(p, s.a0), dot(p, s.a1), dot(p, s.a2), 0)


def collide_ground(a: Shape3, b: Shape3, spec: Real) -> ContactManifold[3]:
    """As `collide3d.collide3`; `a` or `b` is a mesh or field. Of several
    normals the one of the deepest point."""
    var w = GroundTouch()
    if a.is_ground() and b.is_ground():
        return ContactManifold[3].miss()
    touch_ground(b if a.is_ground() else a, a if a.is_ground() else b, spec, w)
    if len(w.out) == 0:
        return ContactManifold[3].miss()
    var k = 0
    for i in range(1, len(w.out)):
        if _most(w.out[i]) > _most(w.out[k]):
            k = i
    var m = w.out[k]
    if b.is_ground():
        m.normal = -m.normal
    return m


def cast_ground(s: Shape3, d: Vec3, ground: Shape3) -> Optional[Real]:
    """First fraction of `d` at which `s` touches `ground`."""
    var c = cast_onto[False](s, d, ground)
    return Optional(c.value().fraction) if c else None


def cast_onto[leaves: Bool](s: Shape3, d: Vec3, ground: Shape3) -> Optional[Cast3]:
    """The first touch of `s`, moved by `d` without turning, with a triangle:
    of a field one that its centre comes nearer to. `leaves` as in
    `cast_solid`; without it the same rule is for a mesh."""
    ref g = ground.ground()
    var center = _into(ground, s.c - ground.c)
    var way = _into(ground, d)
    var a = s
    a.c = Vec3(0, 0, 0, 0)
    a.a0 = _into(ground, s.a0)
    a.a1 = _into(ground, s.a1)
    a.a2 = _into(ground, s.a2)
    var b = a.bounds()
    var near = List[Int]()
    g.near(center + min(b[0], b[0] + way), center + max(b[1], b[1] + way), near)
    var best: Real = 2
    var at_best = Cast3(2, center, center)  # in the frame of the ground
    var f = _Flat()
    for i in near:
        var t = g.tri(i)
        var h = dot(t.n, center - t.a)
        var by = dot(t.n, way)
        if t.flat() or (by >= 0 if g.is_field else not leaves and h * by >= 0):
            continue
        f.put(t.a - center, t.b - center, t.c - center, t.n, 2)
        var at: Real = 0
        var point = center
        var normal = t.n if by < 0 else -t.n  # where the two overlap from the start
        for it in range(_CAST_ITERS):
            var moving = _Cast(a, way * at)
            var q = support_distance(moving, moving.radius(), f, 0)
            if q.dist <= -moving.radius() if leaves else q.overlap:
                point = center + q.pa
                break
            var closing = dot(way, q.normal)
            if q.dist <= CAST_TOLERANCE:
                if closing <= 0 and it == 0:
                    at = 2
                point = center + (q.pa + q.pb) * Real(0.5)
                normal = -q.normal
                break
            if closing <= 0:
                at = 2
                break
            at += (q.dist - Real(0.5) * CAST_TOLERANCE) / closing
            if at >= best or at > 1:
                at = 2
                break
        if at < best:
            best = at
            at_best = Cast3(at, point, normal)
    if best > 1:
        return None
    return Cast3(best, ground.c + ground.turned(at_best.point), ground.turned(at_best.normal))


def over_ground(s: Shape3, ground: Shape3) -> Bool:
    """Does `s` overlap a triangle, or lie in the ground below a field?"""
    ref g = ground.ground()
    var center = _into(ground, s.c - ground.c)
    var a = s
    a.c = Vec3(0, 0, 0, 0)
    a.a0 = _into(ground, s.a0)
    a.a1 = _into(ground, s.a1)
    a.a2 = _into(ground, s.a2)
    var b = a.bounds()
    var near = List[Int]()
    g.near(center + b[0], center + b[1], near)
    var f = _Flat()
    var it = _Cast(a, a.c)
    for i in near:
        var t = g.tri(i)
        if t.flat():
            continue
        var t0 = Tri3(t.a - center, t.b - center, t.c - center, t.n)
        if g.is_field and dot(t0.n, t0.a) > 0 and _under(t0):
            return True
        f.put(t0.a, t0.b, t0.c, t0.n, 2)
        if support_distance(it, it.radius(), f, 0).dist <= 0:
            return True
    return False
