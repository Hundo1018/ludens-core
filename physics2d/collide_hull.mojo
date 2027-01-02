"""Contacts and casts in which a convex polyhedron (`hull3`) takes part, with
another one, a box, a capsule or a sphere (ROADMAP 17.107).

  * Two flat shapes (hull or box): the separating axes are the normals of both
    and the cross products of their edges; a pair of edges counts only when it
    makes a face of the Minkowski difference (the arcs of their faces' normals
    cross on the unit sphere). Along a face's normal the other shape's face is
    clipped to it, along two edges there is one point.
  * Apart, but within the speculative distance: when the clipped face holds
    the nearest point the face's normal is exact; if not, GJK finds the
    nearest points, and there is one contact point unless a face is within 5
    degrees.
  * A ball or a capsule: its centre or axis against the flat shape, in the same
    order: over a face, near an edge or a corner, inside.

References: Gregorius, "The Separating Axis Test between Convex Polyhedra" (GDC
2013); Box3D's hull collision (https://box2d.org/posts/2026/07/simd-for-collision/).
"""

from std.math import sqrt
from geometry.vec import Real, Vec3, dot, cross
from geometry.gjk import Support3
from geometry.gjk_distance import ConvexDistance, support_distance
from collision.collider_set import ShapeKind
from collision.manifold import ContactManifold, spread4_core
from .collide2d import LINEAR_SLOP
from .distance2d import CAST_TOLERANCE
from .hull3 import HULL_MAX_EDGES, HULL_MAX_VERTICES, HullEdge
from .line3 import FACE_FIRST, Line3, line_line, nearest_lines
from .shape3d import Shape3

comptime _MAX_FACES = 86  # with 128 edges
comptime _LEAN: Real = 0.05  # an axis this far out of the contact plane touches an edge with its end only
comptime _ALONG: Real = 0.95  # a capsule crossing an edge at more than 18 degrees touches it in one point
comptime _FLAT: Real = 0.9962  # cosine of 5 degrees, as in `collide3d`
comptime _FACE_SLACK: Real = 5e-4  # metres of overlap by which another axis has to beat the first face
comptime _EXACT: Real = 2e-5  # metres: a clipped point this near the face's distance is the nearest place
comptime _CAST_ITERS = 32


struct _Flat(Support3):
    """A hull, a box or one triangle in world axes, about an origin near both
    shapes. A triangle has a front and a back; with `nf` = 1 its back is not
    looked at."""

    var s: Shape3
    var center: Vec3
    var nv: Int
    var nf: Int
    var v: Array[Vec3, HULL_MAX_VERTICES]
    var n: Array[Vec3, _MAX_FACES]
    var off: Array[Real, _MAX_FACES]

    def __init__(out self, s: Shape3, origin: Vec3):
        self.s = s
        self.center = s.c - origin
        self.v = Array[Vec3, HULL_MAX_VERTICES](fill=self.center)
        self.n = Array[Vec3, _MAX_FACES](fill=s.a0)
        self.off = Array[Real, _MAX_FACES](fill=0)
        if s.kind == ShapeKind.hull:
            ref h = s.poly()
            self.nv = len(h.v)
            self.nf = len(h.normal)
            for i in range(self.nv):
                self.v[i] = self.center + s.turned(h.v[i])
            for f in range(self.nf):
                self.n[f] = s.turned(h.normal[f])
                self.off[f] = h.offset[f] + dot(self.n[f], self.center)
        else:
            self.nv = 8
            self.nf = 6
            for i in range(8):
                self.v[i] = self.center + s.turned(Vec3(s.h[0] if i & 1 else -s.h[0], s.h[1] if i & 2 else -s.h[1], s.h[2] if i & 4 else -s.h[2], 0))
            for f in range(6):
                var k = f // 2
                var ax = s.a0 if k == 0 else (s.a1 if k == 1 else s.a2)
                self.n[f] = ax if f % 2 == 1 else -ax
                self.off[f] = s.h[k] + dot(self.n[f], self.center)

    def __init__(out self):
        """A triangle, to be `put`."""
        var zero = Vec3(0, 0, 0, 0)
        self.s = Shape3(ShapeKind.trimesh, zero, 0)
        self.center = zero
        self.v = Array[Vec3, HULL_MAX_VERTICES](fill=zero)
        self.n = Array[Vec3, _MAX_FACES](fill=zero)
        self.off = Array[Real, _MAX_FACES](fill=0)
        self.nv = 3
        self.nf = 2

    @always_inline
    def put(mut self, a: Vec3, b: Vec3, c: Vec3, n: Vec3, faces: Int):
        """The corners of the triangle, counterclockwise about `n`."""
        self.center = (a + b + c) / Real(3)
        self.v[0] = a
        self.v[1] = b
        self.v[2] = c
        self.n[0] = n
        self.n[1] = -n
        self.off[0] = dot(n, self.center)
        self.off[1] = -self.off[0]
        self.nf = faces

    def rim(self, f: Int) -> Int:
        """How many vertices the face has."""
        if self.nv == 3:
            return 3
        if self.s.kind == ShapeKind.hull:
            ref h = self.s.poly()
            return h.start[f + 1] - h.start[f]
        return 4

    def rim_vertex(self, f: Int, i: Int) -> Int:
        """Counterclockwise from outside."""
        if self.nv == 3:
            return i if f == 0 else 2 - i
        if self.s.kind == ShapeKind.hull:
            ref h = self.s.poly()
            return h.loop[h.start[f] + i]
        var k = f // 2
        var j = i if f % 2 == 1 else 3 - i
        var out = (f % 2) << k
        if j == 1 or j == 2:
            out |= 1 << ((k + 1) % 3)
        if j >= 2:
            out |= 1 << ((k + 2) % 3)
        return out

    def ne(self) -> Int:
        if self.nv == 3:
            return 3
        return len(self.s.poly().edges) if self.s.kind == ShapeKind.hull else 12

    def edge(self, e: Int) -> HullEdge:
        """Its direction is that of cross(normal of `left`, normal of `right`)."""
        if self.nv == 3:
            return HullEdge(e, (e + 1) % 3, 0, 1)
        if self.s.kind == ShapeKind.hull:
            return self.s.poly().edges[e]
        var k = e // 4
        var u = (k + 1) % 3
        var w = (k + 2) % 3
        var su = e & 1
        var sw = (e >> 1) & 1
        var a = (su << u) | (sw << w)
        var fu = 2 * u + su
        var fw = 2 * w + sw
        if su == sw:
            return HullEdge(a, a | (1 << k), fu, fw)
        return HullEdge(a, a | (1 << k), fw, fu)

    def support_point(self, d: Vec3) -> Vec3:
        var best = self.v[0]
        var most = dot(best, d)
        for i in range(1, self.nv):
            var x = dot(self.v[i], d)
            if x > most:
                most = x
                best = self.v[i]
        return best

    def center_point(self) -> Vec3:
        return self.center


@fieldwise_init
struct _Face(Copyable, ImplicitlyCopyable, Movable):
    var sep: Real
    var f: Int


def _best_face(a: _Flat, b: _Flat, spec: Real) -> _Face:
    """The face of `a` that `b` is farthest in front of."""
    var best = _Face(-Real.max, 0)
    for f in range(a.nf):
        var low = Real.max
        for i in range(b.nv):
            low = min(low, dot(a.n[f], b.v[i]))
        var sep = low - a.off[f]
        if sep > best.sep:
            best = _Face(sep, f)
            if sep > spec:
                return best
    return best


@fieldwise_init
struct _Edges(Copyable, ImplicitlyCopyable, Movable):
    var sep: Real
    var a: Int
    var b: Int
    var n: Vec3  # from a to b


def _best_edges(a: _Flat, b: _Flat) -> _Edges:
    var best = _Edges(-Real.max, -1, -1, Vec3(0, 0, 0, 0))
    var ub = Array[Vec3, HULL_MAX_EDGES](fill=Vec3(0, 0, 0, 0))
    var eb = Array[HullEdge, HULL_MAX_EDGES](fill=HullEdge(0, 0, 0, 0))
    var nb = b.ne()
    for j in range(nb):
        eb[j] = b.edge(j)
        ub[j] = b.v[eb[j].b] - b.v[eb[j].a]
    for i in range(a.ne()):
        var ea = a.edge(i)
        var ua = a.v[ea.b] - a.v[ea.a]
        var nl = a.n[ea.left]
        var nr = a.n[ea.right]
        for j in range(nb):
            var bl = dot(b.n[eb[j].left], ua)
            var br = dot(b.n[eb[j].right], ua)
            if bl * br >= 0:
                continue
            var al = dot(nl, ub[j])
            var ar = dot(nr, ub[j])
            if al * ar >= 0 or bl * ar >= 0:
                continue
            var n = cross(ua, ub[j])
            var l = dot(n, n)
            if l < Real(2.5e-5) * dot(ua, ua) * dot(ub[j], ub[j]):
                continue
            n = n * (Real(1) / sqrt(l))
            if a.nv == 3 and abs(dot(n, nl)) > Real(0.999999):
                continue  # the triangle's own normal, from which its centre tells no side
            if dot(n, a.v[ea.a] - a.center) < 0:
                n = -n
            var sep = dot(n, b.v[eb[j].a] - a.v[ea.a])
            if sep > best.sep:
                best = _Edges(sep, i, j, n)
    return best


comptime _CLIP = 2 * HULL_MAX_VERTICES


def _clip(r: _Flat, f: Int, other: _Flat, spec: Real, normal: Vec3) -> ContactManifold[3]:
    """The face of `other` that looks at the face `f` of `r`, cut to the prism
    over `f`: at most 4 points half way between the surfaces."""
    var up = r.n[f]
    var k = 0
    var least = dot(other.n[0], up)
    for g in range(1, other.nf):
        var d = dot(other.n[g], up)
        if d < least:
            least = d
            k = g
    var p = Array[Vec3, _CLIP](fill=up)
    var q = Array[Vec3, _CLIP](fill=up)
    var count = other.rim(k)
    for i in range(count):
        p[i] = other.v[other.rim_vertex(k, i)]
    var sides = r.rim(f)
    var from_v = r.v[r.rim_vertex(f, sides - 1)]
    for i in range(sides):
        var to_v = r.v[r.rim_vertex(f, i)]
        var out = cross(to_v - from_v, up)
        var lim = dot(out, from_v)
        from_v = to_v
        if count == 0:
            break
        var kept = 0
        var last = p[count - 1]
        var dl = dot(out, last) - lim
        for j in range(count):
            var here = p[j]
            var dh = dot(out, here) - lim
            if (dl > 0) != (dh > 0) and kept < _CLIP:
                q[kept] = last + (here - last) * (dl / (dl - dh))
                kept += 1
            if dh <= 0 and kept < _CLIP:
                q[kept] = here
                kept += 1
            last = here
            dl = dh
        count = kept
        for j in range(count):
            p[j] = q[j]
    var depth = Array[Real, _CLIP](fill=0)
    var kept = 0
    for i in range(count):
        var sep = dot(up, p[i]) - r.off[f]
        if sep <= spec:
            p[kept] = p[i] - up * (Real(0.5) * sep)
            depth[kept] = -sep
            kept += 1
    var m = ContactManifold[3].hit_along(normal)
    var pick = spread4_core(Span(p), Span(depth), kept, up)
    for i in range(pick[1]):
        m.add(p[pick[0][i]], depth[pick[0][i]])
    return m


def _most(m: ContactManifold[3]) -> Real:
    var d = -Real.max
    for i in range(m.count):
        d = max(d, m.depths[i])
    return d


def _set_deepest(mut m: ContactManifold[3], point: Vec3, depth: Real, beside: Bool):
    """Adds the point; in place of the shallowest when there are 4. A vertex
    `beside` the face is not where the two overlap: the deepest point found
    over the face takes its depth."""
    if m.count == 0 or (m.count < 4 and not beside):
        m.add(point, depth)
        return
    var at = 0
    for j in range(1, m.count):
        if (m.depths[j] > m.depths[at]) == beside:
            at = j
    if not beside:
        m.points[at] = point
    m.depths[at] = depth


def _flat_flat(a: _Flat, b: _Flat, spec: Real) -> ContactManifold[3]:
    var fa = _best_face(a, b, spec)
    if fa.sep > spec:
        return ContactManifold[3].miss()
    var fb = _best_face(b, a, spec)
    if fb.sep > spec:
        return ContactManifold[3].miss()
    var on_b = fb.sep > fa.sep + _FACE_SLACK
    var sep = fb.sep if on_b else fa.sep
    var apart = sep > 0
    var e = _Edges(-Real.max, -1, -1, Vec3(0, 0, 0, 0))
    if not apart:
        e = _best_edges(a, b)
        if e.sep > spec:
            return ContactManifold[3].miss()
        apart = e.sep > 0
    if not apart and e.a >= 0 and e.sep > sep * FACE_FIRST + _FACE_SLACK:
        return _edge_contact(a, b, e, spec)
    var m = _clip(b, fb.f, a, spec, -b.n[fb.f]) if on_b else _clip(a, fa.f, b, spec, a.n[fa.f])
    if not apart:
        if _most(m) < -sep - _EXACT:  # the deepest vertex is on another face of it, or beside this one
            var up = b.n[fb.f] if on_b else a.n[fa.f]
            var x = a.support_point(-up) if on_b else b.support_point(-up)
            var y = _onto_face(b, fb.f, x) if on_b else _onto_face(a, fa.f, x)
            var side = x - y - up * dot(x - y, up)
            _set_deepest(m, y + up * (Real(0.5) * sep), -sep, dot(side, side) > _EXACT * _EXACT)
        return m
    if m.count > 0 and sep > 0 and -_most(m) <= sep + _EXACT:
        return m
    var g = support_distance(a, 0, b, 0)
    if g.dist > spec:
        return ContactManifold[3].miss()
    if g.overlap or g.dist <= 1e-6:
        if e.a >= 0 and e.sep > sep:
            return _edge_contact(a, b, e, spec)
        if m.count > 0:
            return m
    return _near(a, b, g.pa, g.pb, g.normal, g.dist, spec)


def _edge_contact(a: _Flat, b: _Flat, e: _Edges, spec: Real) -> ContactManifold[3]:
    """One point, or the face within 5 degrees of the edges' normal, as in
    `collision.manifold.flat_on_edge`."""
    var near = _FLAT
    var on_a = True
    var f = -1
    for k in range(a.nf):
        if dot(a.n[k], e.n) > near:
            near = dot(a.n[k], e.n)
            f = k
    for k in range(b.nf):
        if -dot(b.n[k], e.n) > near:
            near = -dot(b.n[k], e.n)
            on_a = False
            f = k
    if f >= 0:
        var m = _clip(a, f, b, spec, a.n[f]) if on_a else _clip(b, f, a, spec, -b.n[f])
        if m.count > 1 and _most(m) <= -e.sep + LINEAR_SLOP:
            # along the face's normal it is a little farther out of the edges
            var at = 0
            for i in range(1, m.count):
                if m.depths[i] > m.depths[at]:
                    at = i
            m.depths[at] = max(m.depths[at], -e.sep / near)
            return m
    return _edge_point(a, b, e)


def _edge_point(a: _Flat, b: _Flat, e: _Edges) -> ContactManifold[3]:
    var la = _line(a, a.edge(e.a))
    var lb = _line(b, b.edge(e.b))
    var st = nearest_lines(la, lb)
    var m = ContactManifold[3].hit_along(e.n)
    m.add(Real(0.5) * (la.c + la.u * st[0] + lb.c + lb.u * st[1]), -e.sep)
    return m


def _line(a: _Flat, e: HullEdge) -> Line3:
    var d = a.v[e.b] - a.v[e.a]
    var l = sqrt(dot(d, d))
    return Line3((a.v[e.a] + a.v[e.b]) * Real(0.5), d * (Real(1) / l), l * Real(0.5), 0)


def _near(a: _Flat, b: _Flat, pa: Vec3, pb: Vec3, n: Vec3, gap: Real, spec: Real) -> ContactManifold[3]:
    """The nearest points, and what a face within 5 degrees holds beside them."""
    var point = (pa + pb) * Real(0.5)
    var most = _FLAT
    var f = -1
    var on_b = False
    for k in range(a.nf):
        if dot(a.n[k], n) > most:
            most = dot(a.n[k], n)
            f = k
    for k in range(b.nf):
        if -dot(b.n[k], n) > most:
            most = -dot(b.n[k], n)
            f = k
            on_b = True
    var m = ContactManifold[3].hit_along(n)
    if f >= 0:
        m = _clip(b, f, a, spec, n) if on_b else _clip(a, f, b, spec, n)
    if m.count == 0:
        m.add(point, -gap)
        return m
    var near = 0
    var least = Real.max
    for i in range(m.count):
        m.depths[i] = min(m.depths[i], -gap)
        var o = m.points[i] - point
        if dot(o, o) < least:
            least = dot(o, o)
            near = i
    m.points[near] = point
    m.depths[near] = -gap
    return m


def _over_face(b: _Flat, f: Int, p: Vec3, d: Vec3) -> Tuple[Real, Real]:
    """From which to which `t` the line p + d t, 0 <= t <= 1, is over the face."""
    var lo: Real = 0
    var hi: Real = 1
    var sides = b.rim(f)
    var from_v = b.v[b.rim_vertex(f, sides - 1)]
    for i in range(sides):
        var to_v = b.v[b.rim_vertex(f, i)]
        var out = cross(to_v - from_v, b.n[f])
        var over = dot(out, p - from_v)
        var by = dot(out, d)
        from_v = to_v
        if abs(by) > Real(1e-9) * dot(out, out):
            if by > 0:
                hi = min(hi, -over / by)
            else:
                lo = max(lo, -over / by)
        elif over > 0:
            return (1, 0)
    return (lo, hi)


def _round_face(b: _Flat, f: Int, p: Vec3, d: Vec3, r: Real, spec: Real, mut m: ContactManifold[3]):
    """Adds the ends of the part of the line that is over the face."""
    var t = _over_face(b, f, p, d)
    if t[0] > t[1]:
        return
    var lo = t[0]
    var hi = t[1]
    var one = (hi - lo) * sqrt(dot(d, d)) <= Real(0.1) * r
    if one and dot(d, b.n[f]) < 0:
        lo = hi
    for at in [lo, hi]:
        var x = p + d * at
        var sep = dot(b.n[f], x) - b.off[f] - r
        if sep <= spec:
            m.add(x - b.n[f] * (r + Real(0.5) * sep), -sep)
        if one:
            return


@fieldwise_init
struct _Ends(Support3):
    var p: Vec3
    var d: Vec3

    def support_point(self, d: Vec3) -> Vec3:
        return self.p + self.d if dot(self.d, d) > 0 else self.p

    def center_point(self) -> Vec3:
        return self.p + self.d * Real(0.5)


def _round_flat(a: Shape3, b: _Flat, origin: Vec3, spec: Real) -> ContactManifold[3]:
    """From the ball or capsule to the flat shape."""
    var r = a.r
    var hl = a.h[1] if a.kind == ShapeKind.capsule else Real(0)
    var p = a.c - origin - a.a1 * hl
    var d = a.a1 * (2 * hl)
    var f = 0
    var sep = -Real.max
    for k in range(b.nf):
        var low = dot(b.n[k], p) + min(dot(b.n[k], d), Real(0)) - b.off[k]
        if low > sep:
            sep = low
            f = k
    if sep - r > spec:
        return ContactManifold[3].miss()
    var side = _Side(-Real.max, -1, d)
    if sep <= Real(1e-5) * r:
        side = _line_edges(b, p, d)
        if side.sep <= Real(1e-5) * r:
            return _round_in(b, p, d, r, f, sep, side, spec)
    var m = ContactManifold[3].hit_along(-b.n[f])
    var t = _over_face(b, f, p, d)
    if sep > 0 and t[0] <= t[1]:
        var low = dot(b.n[f], p) - b.off[f] + min(dot(b.n[f], d) * t[0], dot(b.n[f], d) * t[1])
        if low <= sep + _EXACT * r:
            _round_face(b, f, p, d, r, spec, m)
            return m
    var g = support_distance(_Ends(p, d), 0, b, 0)
    if g.dist - r > spec:
        return ContactManifold[3].miss()
    if g.overlap or g.dist <= Real(1e-5) * r:
        return _round_in(b, p, d, r, f, sep, side, spec)
    var n = g.normal
    m = ContactManifold[3].hit_along(n)
    var point = g.pb - n * (Real(0.5) * (g.dist - r))
    var face = -1
    var most = _FLAT
    for k in range(b.nf):
        if -dot(b.n[k], n) > most:
            most = -dot(b.n[k], n)
            face = k
    if face >= 0:
        var over = ContactManifold[3].hit_along(n)
        _round_face(b, face, p, d, r, spec, over)
        m.add(point, r - g.dist)
        var far = -1
        var least = Real(0.01) * r * r
        for j in range(over.count):
            var o = over.points[j] - point
            if dot(o, o) > least:
                least = dot(o, o)
                far = j
        if far >= 0:
            m.add(over.points[far], min(over.depths[far], r - g.dist))
        return m
    if hl > 0 and abs(dot(n, a.a1)) < _LEAN:  # along an edge: two points
        for k in range(b.ne()):
            var l = _line(b, b.edge(k))
            if abs(dot(a.a1, l.u)) < _ALONG:
                continue
            var o = g.pb - l.c
            var at = dot(o, l.u)
            var side = o - l.u * at
            if abs(at) < l.hl * Real(0.999) and dot(side, side) < Real(1e-8) * l.hl * l.hl and abs(dot(n, l.u)) < 1e-2:
                return line_line(Line3(a.c - origin, a.a1, hl, r), l, spec)
    m.add(point, r - g.dist)
    return m


@fieldwise_init
struct _Side(Copyable, ImplicitlyCopyable, Movable):
    var sep: Real
    var edge: Int
    var out: Vec3


def _line_edges(b: _Flat, p: Vec3, d: Vec3) -> _Side:
    """The edge across which the line p + d t is farthest out of `b`."""
    var best = _Side(-Real.max, -1, d)
    var dd = dot(d, d)
    if dd == 0:
        return best
    for k in range(b.ne()):
        var e = b.edge(k)
        if dot(b.n[e.left], d) * dot(b.n[e.right], d) >= 0:
            continue
        var u = b.v[e.b] - b.v[e.a]
        var n = cross(d, u)
        var l = dot(n, n)
        if l < Real(1e-6) * dd * dot(u, u):
            continue
        n = n * (Real(1) / sqrt(l))
        if dot(n, b.v[e.a] - b.center) < 0:
            n = -n
        var sep = dot(n, p - b.v[e.a])
        if sep > best.sep:
            best = _Side(sep, k, n)
    return best


def _onto_face(b: _Flat, f: Int, x: Vec3) -> Vec3:
    """The point of the face nearest `x`."""
    var on = x - b.n[f] * (dot(b.n[f], x) - b.off[f])
    var best = on
    var least = Real.max
    var beside = False
    var sides = b.rim(f)
    var from_v = b.v[b.rim_vertex(f, sides - 1)]
    for i in range(sides):
        var to_v = b.v[b.rim_vertex(f, i)]
        var u = to_v - from_v
        beside = beside or dot(cross(u, b.n[f]), on - from_v) > 0
        var q = from_v + u * min(max(dot(on - from_v, u) / dot(u, u), Real(0)), Real(1))
        var o = on - q
        if dot(o, o) < least:
            least = dot(o, o)
            best = q
        from_v = to_v
    return best if beside else on


def _round_in(b: _Flat, p: Vec3, d: Vec3, r: Real, f: Int, sep: Real, side: _Side, spec: Real) -> ContactManifold[3]:
    """The centre or axis is inside: out along the axis of least overlap."""
    if side.edge >= 0 and side.sep > sep * FACE_FIRST:
        var m = ContactManifold[3].hit_along(-side.out)
        var l = _line(b, b.edge(side.edge))
        var long = sqrt(dot(d, d))
        var c = p + d * Real(0.5)
        var st = nearest_lines(Line3(c, d * (Real(1) / long), long * Real(0.5), r), l)
        m.add(Real(0.5) * (c + d * (st[0] / long) - side.out * r + l.c + l.u * st[1]), r - side.sep)
        return m
    var out = b.n[f]
    var m = ContactManifold[3].hit_along(-out)
    _round_face(b, f, p, d, r, spec, m)
    if _most(m) < r - sep:  # the deeper end is beside the face: it counts, at the rim
        var at = 0
        for j in range(1, m.count):
            if m.depths[j] > m.depths[at]:
                at = j
        var point = _onto_face(b, f, p + d if dot(d, out) < 0 else p) + out * (Real(0.5) * (sep - r))
        if m.count == 0:
            m.add(point, r - sep)
        else:
            m.points[at] = point
            m.depths[at] = r - sep
    return m


def _moved(m: ContactManifold[3], by: Vec3, flip: Bool) -> ContactManifold[3]:
    var out = m
    for i in range(m.count):
        out.points[i] = m.points[i] + by
    if flip:
        out.normal = -m.normal
    return out


def _is_flat(s: Shape3) -> Bool:
    return s.kind == ShapeKind.hull or s.kind == ShapeKind.box


def collide_hull(a: Shape3, b: Shape3, spec: Real) -> ContactManifold[3]:
    """As `collide3d.collide3`; `a` or `b` is a hull."""
    if not _is_flat(a):
        return _moved(_round_flat(a, _Flat(b, b.c), b.c, spec), b.c, False)
    if not _is_flat(b):
        return _moved(_round_flat(b, _Flat(a, a.c), a.c, spec), a.c, True)
    return _moved(_flat_flat(_Flat(a, b.c), _Flat(b, b.c), spec), b.c, False)


def hull_over(s: Shape3, p: Vec3) -> Real:
    """How far `p`, from the hull's centre, is over the face it is farthest
    over; below 0 inside. Never more than the distance."""
    ref h = s.poly()
    var q = Vec3(dot(p, s.a0), dot(p, s.a1), dot(p, s.a2), 0)
    var most = -Real.max
    for f in range(len(h.normal)):
        most = max(most, dot(h.normal[f], q) - h.offset[f])
    return most


struct _Cast(Support3):
    """What of a shape is left without its radius, moved by `by`."""

    var s: Shape3

    def __init__(out self, s: Shape3, by: Vec3):
        self.s = s
        self.s.c = s.c + by

    def radius(self) -> Real:
        return Real(0) if self.s.kind == ShapeKind.hull else self.s.r

    def support_point(self, d: Vec3) -> Vec3:
        if self.s.kind == ShapeKind.sphere:
            return self.s.c
        var u = Vec3(dot(d, self.s.a0), dot(d, self.s.a1), dot(d, self.s.a2), 0)
        if self.s.kind != ShapeKind.hull:
            var h = self.s.h
            return self.s.c + self.s.turned(Vec3(h[0] if u[0] > 0 else -h[0], h[1] if u[1] > 0 else -h[1], h[2] if u[2] > 0 else -h[2], 0))
        ref hull = self.s.poly()
        var v = Span(hull.core) if self.s.r > 0 else Span(hull.v)
        var k = 0
        var most = dot(v[0], u)
        for i in range(1, len(v)):
            var x = dot(v[i], u)
            if x > most:
                most = x
                k = i
        return self.s.c + self.s.turned(v[k])

    def center_point(self) -> Vec3:
        return self.s.c


def hull_support(s: Shape3) -> _Cast:
    """The placed hull as a `Support3`; its core when `s` marks that."""
    return _Cast(s, Vec3(0, 0, 0, 0))


@fieldwise_init
struct Cast3(Copyable, ImplicitlyCopyable, Movable):
    """What a shape that moves meets."""

    var fraction: Real  # of the way
    var point: Vec3
    var normal: Vec3  # unit, toward the moving shape; against the way where the two overlap from the start


def cast_solid[leaves: Bool](a: Shape3, d: Vec3, b: Shape3) -> Optional[Cast3]:
    """The first touch of `a`, moved by `d` without turning, with `b`: Newton
    steps on GJK's distance, as `collide3d._cast_round`. Neither is a mesh or
    field. `leaves`: what overlaps `b` by its radius only and goes away does
    not touch it."""
    # about b, so that the coordinates are small
    var near = a
    near.c = a.c - b.c
    var target = b
    target.c = Vec3(0, 0, 0, 0)
    var other = _Cast(target, target.c)
    var t: Real = 0
    for it in range(_CAST_ITERS):
        var moving = _Cast(near, d * t)
        var g = support_distance(moving, moving.radius(), other, other.radius())
        if g.dist <= -moving.radius() - other.radius() if leaves else g.overlap:
            return Cast3(t, b.c + g.pa, against(d))
        var vn = dot(d, g.normal)
        if g.dist <= CAST_TOLERANCE:
            if vn <= 0 and it == 0:
                return None
            return Cast3(t, b.c + (g.pa + g.pb) * Real(0.5), -g.normal)
        if vn <= 0:
            return None
        t += (g.dist - Real(0.5) * CAST_TOLERANCE) / vn
        if t > 1:
            return None
    return None


def against(d: Vec3) -> Vec3:
    """The unit vector opposite to `d`; 0 for 0."""
    var l = sqrt(dot(d, d))
    return d * (Real(-1) / l) if l > 0 else d


def cast_hull(a: Shape3, d: Vec3, b: Shape3) -> Optional[Real]:
    """First fraction of `d` at which `a` touches `b`."""
    var c = cast_solid[False](a, d, b)
    return Optional(c.value().fraction) if c else None


def gap3(a: Shape3, b: Shape3) -> ConvexDistance:
    """GJK's distance, normal from a to b; `overlap`: even without their
    radii they do, and there is no normal. Neither is a mesh or field."""
    var near = a
    near.c = a.c - b.c
    var target = b
    target.c = Vec3(0, 0, 0, 0)
    var p = _Cast(near, target.c)
    var q = _Cast(target, target.c)
    var g = support_distance(p, p.radius(), q, q.radius())
    g.overlap = g.dist <= -p.radius() - q.radius()
    return g
