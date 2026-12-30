"""Contacts and casts of the 3D shapes (`shape3d`), the 3D side of `collide2d`
and `distance2d` (ROADMAP 17.107).

A capsule is a line grown by a radius, so its contact is that of the line.

  * With a box: the nearest points of line and box, found without iteration
    (`_nearest_t`). Nearest to a face, or within 5 degrees of one: the line is
    clipped to the face, and both ends hold it. Nearest to an edge: the edge
    is a capsule without radius. The line itself inside the box: the axis of
    least overlap out of the 3 faces and the 3 cross products.
  * With a capsule: the nearest points, or the two ends of the part where the
    capsules run beside each other. Lines at an angle are beside each other
    only as far as they stay in line with the normal (`line3`), so the two
    points close up into one as the angle grows.

References: Gregorius, "Robust Contact Creation for Physics Simulations" (GDC
2015); Box2D v3 `b2CollideCapsules`.
"""

from std.math import sqrt
from geometry.vec import Real, Vec3, dot, cross
from geometry.gjk_distance import support_distance
from geometry.support import SupportBox
from collision.collider_set import ShapeKind
from collision.manifold import ContactManifold, LastCorners, box_box_manifold, flat_on_edge, sphere_box_manifold, sphere_sphere_manifold
from collision.toi import swept_box_toi
from .collide2d import LINEAR_SLOP
from .distance2d import CAST_TOLERANCE
from .collide_ground import cast_ground, collide_ground
from .collide_hull import cast_hull, collide_hull
from .line3 import FACE_FIRST, Line3, line_line, nearest_lines
from .shape3d import Shape3

comptime _FLAT: Real = 0.9962  # cosine of 5 degrees: a normal so near a face's is that face's contact
comptime _CAST_ITERS = 32


def _nearest_t(p: Vec3, d: Vec3, h: Vec3) -> Real:
    """The t in [-1, 1] at which p + t d is nearest the box `h` about the
    origin. The slope of the squared distance never falls and is straight
    between the places where the line passes a side, so its zero is between
    two of those. Where it is 0 all along (beside a face, inside), the middle."""

    @always_inline
    def slope(t: Real) {imm} -> Real:
        var q = p + d * t
        return dot(d, q - min(max(q, -h), h))

    var lo: Real = -1
    var hi: Real = 1
    var at_lo = slope(lo)
    var at_hi = slope(hi)
    if at_lo > 0:
        return lo
    if at_hi < 0:
        return hi
    var first: Real = 1  # the zeros found: from first to last
    var last: Real = -1
    if at_lo == 0:
        first = lo
        last = lo
    if at_hi == 0:
        first = min(first, hi)
        last = hi
    for k in range(3):
        if d[k] == 0:
            continue
        for side in [-h[k], h[k]]:
            var t = (side - p[k]) / d[k]
            if not (t > -1 and t < 1):
                continue
            var g = slope(t)
            if g == 0:
                first = min(first, t)
                last = max(last, t)
            elif g < 0:
                if t > lo:
                    lo = t
                    at_lo = g
            elif t < hi:
                hi = t
                at_hi = g
    if first <= last:
        return Real(0.5) * (first + last)
    return lo + (hi - lo) * (-at_lo / (at_hi - at_lo))


def _line_face(p: Vec3, d: Vec3, r: Real, box: Shape3, k: Int, side: Real, spec: Real, mut m: ContactManifold[3]):
    """Adds the ends of the part of the line p +- d (box axes) over the box's
    face `side` k, held along the face's normal."""
    var lo: Real = -1
    var hi: Real = 1
    for j in range(3):
        if j == k:
            continue
        if abs(d[j]) > 1e-9:
            var t0 = (-box.h[j] - p[j]) / d[j]
            var t1 = (box.h[j] - p[j]) / d[j]
            lo = max(lo, min(t0, t1))
            hi = min(hi, max(t0, t1))
    if lo > hi:
        return
    var long = sqrt(dot(d, d))
    var one = (hi - lo) * long <= Real(0.1) * r
    if one and d[k] * side < 0:  # the lower end
        lo = hi
    for t in [lo, hi]:
        var q = p + d * t
        var sep = q[k] * side - box.h[k] - r
        if sep <= spec:
            # half way between the two surfaces
            q[k] = side * (box.h[k] + Real(0.5) * sep)
            m.add(box.c + box.a0 * q[0] + box.a1 * q[1] + box.a2 * q[2], -sep)
        if one:
            return


def _capsule_box(a: Shape3, b: Shape3, spec: Real) -> ContactManifold[3]:
    """From the capsule to the box."""
    var o = a.c - b.c
    var p = Vec3(dot(o, b.a0), dot(o, b.a1), dot(o, b.a2), 0)
    var u = Vec3(dot(a.a1, b.a0), dot(a.a1, b.a1), dot(a.a1, b.a2), 0)
    var d = u * a.h[1]
    var q = p + d * _nearest_t(p, d, b.h)
    var on = min(max(q, -b.h), b.h)
    var off = q - on
    var gap = sqrt(dot(off, off))
    if gap - a.r > spec:
        return ContactManifold[3].miss()
    if gap <= Real(1e-5) * a.r:
        return _capsule_in_box(a, b, p, u, spec)
    var n = off * (Real(1) / gap)  # box axes, out of the box
    var out = b.a0 * n[0] + b.a1 * n[1] + b.a2 * n[2]
    var k = 0
    for j in range(1, 3):
        if abs(n[j]) > abs(n[k]):
            k = j
    if abs(n[k]) >= _FLAT:
        var m = ContactManifold[3].hit_along(-out)
        var nearest = on + n * (Real(0.5) * (gap - a.r))
        var point = b.c + b.a0 * nearest[0] + b.a1 * nearest[1] + b.a2 * nearest[2]
        if abs(n[k]) == 1:
            _line_face(p, d, a.r, b, k, n[k], spec, m)
            if m.count > 0:
                return m
            m.add(point, a.r - gap)
            return m
        # over the rim: the nearest point itself, and the far end of what is over the face
        var over = ContactManifold[3].hit_along(-out)
        _line_face(p, d, a.r, b, k, Real(1) if n[k] > 0 else Real(-1), spec, over)
        m.add(point, a.r - gap)
        var far = -1
        var most = Real(0.01) * a.r * a.r
        for j in range(over.count):
            var e = over.points[j] - point
            if dot(e, e) > most:
                most = dot(e, e)
                far = j
        if far >= 0:
            m.add(over.points[far], min(over.depths[far], a.r - gap))
        return m
    # an edge that the normal is across
    for j in range(3):
        if off[j] == 0:
            var ax = b.a0 if j == 0 else (b.a1 if j == 1 else b.a2)
            var c = on
            c[j] = 0
            var edge = Line3(b.c + b.a0 * c[0] + b.a1 * c[1] + b.a2 * c[2], ax, b.h[j], 0)
            return line_line(Line3(a.c, a.a1, a.h[1], a.r), edge, spec)
    var m = ContactManifold[3].hit_along(-out)
    var corner = on + n * (Real(0.5) * (gap - a.r))
    m.add(b.c + b.a0 * corner[0] + b.a1 * corner[1] + b.a2 * corner[2], a.r - gap)
    return m


def _capsule_in_box(a: Shape3, b: Shape3, p: Vec3, u: Vec3, spec: Real) -> ContactManifold[3]:
    """The capsule's line goes into the box: out along the axis of least
    overlap. `p`, `u`: its centre and direction in the box's axes."""
    var hl = a.h[1]
    var best: Real = 1e30
    var k = 0
    for j in range(3):
        var deep = b.h[j] + hl * abs(u[j]) - abs(p[j])
        if deep < best:
            best = deep
            k = j
    var edge = -1
    var across = Vec3(0, 0, 0, 0)
    for j in range(3):
        var e = Vec3(0, 0, 0, 0)
        e[j] = 1
        var l = cross(u, e)
        var ll = sqrt(dot(l, l))
        if ll < 1e-3:
            continue
        l = l * (Real(1) / ll)
        if dot(l, p) < 0:
            l = -l
        var deep = dot(abs(l), b.h) - dot(l, p)
        if deep < best * FACE_FIRST:
            best = deep
            edge = j
            across = l
    if edge < 0:
        var side = Real(1) if p[k] >= 0 else Real(-1)
        var ax = b.a0 if k == 0 else (b.a1 if k == 1 else b.a2)
        var m = ContactManifold[3].hit_along(ax * -side)
        # the deeper end of the line may be beside the face: it counts, at the rim
        _line_face(p, u * hl, a.r, b, k, side, spec, m)
        var low = p - u * (hl if u[k] * side >= 0 else -hl)
        low = min(max(low, -b.h), b.h)
        var deepest: Real = -1e30
        var at = 0
        for j in range(m.count):
            if m.depths[j] > deepest:
                deepest = m.depths[j]
                at = j
        if deepest < best + a.r:
            low[k] = side * (b.h[k] - Real(0.5) * (best + a.r))
            var point = b.c + b.a0 * low[0] + b.a1 * low[1] + b.a2 * low[2]
            if m.count == 0:
                m.add(point, best + a.r)
            else:
                m.points[at] = point
                m.depths[at] = best + a.r
        return m
    var out = b.a0 * across[0] + b.a1 * across[1] + b.a2 * across[2]
    var c = Vec3(
        b.h[0] if across[0] >= 0 else -b.h[0], b.h[1] if across[1] >= 0 else -b.h[1], b.h[2] if across[2] >= 0 else -b.h[2], 0
    )
    c[edge] = 0
    var ax = b.a0 if edge == 0 else (b.a1 if edge == 1 else b.a2)
    var rim = Line3(b.c + b.a0 * c[0] + b.a1 * c[1] + b.a2 * c[2], ax, b.h[edge], 0)
    var st = nearest_lines(Line3(a.c, a.a1, hl, a.r), rim)
    var m = ContactManifold[3].hit_along(-out)
    m.add(Real(0.5) * (a.c + a.a1 * st[0] - out * a.r + rim.c + rim.u * st[1]), best + a.r)
    return m


def _flipped(m: ContactManifold[3]) -> ContactManifold[3]:
    var f = m
    f.normal = -m.normal
    return f


def _ball_on_line(ball: Shape3, a: Shape3) -> Vec3:
    """The point of the capsule's axis nearest the ball's centre."""
    return a.c + a.a1 * min(max(dot(ball.c - a.c, a.a1), -a.h[1]), a.h[1])


def collide3(a: Shape3, b: Shape3, spec: Real, last: Optional[LastCorners] = None) -> ContactManifold[3]:
    """Normal from a to b; `depths[k]` is the penetration of the real shapes
    (negative = apart). Points up to `spec` apart are kept."""
    if a.is_ground() or b.is_ground():
        return collide_ground(a, b, spec)
    if a.kind == ShapeKind.hull or b.kind == ShapeKind.hull:
        return collide_hull(a, b, spec)
    var hs = spec * Real(0.5)
    var m: ContactManifold[3]
    match a.kind:
        case .capsule:
            if b.kind == ShapeKind.box:
                return _capsule_box(a, b, spec)
            if b.kind == ShapeKind.capsule:
                return line_line(Line3(a.c, a.a1, a.h[1], a.r), Line3(b.c, b.a1, b.h[1], b.r), spec)
            m = sphere_sphere_manifold(_ball_on_line(b, a), a.r + hs, b.c, b.r + hs)
        case .sphere:
            if b.kind == ShapeKind.box:
                m = sphere_box_manifold(a.c, a.r + spec, b.c, b.axes(), b.h)
            else:
                var at = b.c if b.kind == ShapeKind.sphere else _ball_on_line(a, b)
                m = sphere_sphere_manifold(a.c, a.r + hs, at, b.r + hs)
        case _:
            if b.kind == ShapeKind.capsule:
                return _flipped(_capsule_box(b, a, spec))
            if b.kind == ShapeKind.sphere:
                m = sphere_box_manifold(b.c, b.r + spec, a.c, a.axes(), a.h)
                m.normal = -m.normal
            else:
                m = box_box_manifold(a.c, a.axes(), a.h, b.c, b.axes(), b.h, hs, None, last)
                m = flat_on_edge(m, a.c, a.axes(), a.h, b.c, b.axes(), b.h, hs, _FLAT, LINEAR_SLOP)
    if not m.hit:
        m.count = 0
    for k in range(m.count):
        m.depths[k] = m.depths[k] - spec
    return m


def _cast_ball(p0: Vec3, r: Real, d: Vec3, b: Shape3) -> Optional[Real]:
    """A ball moved by `d` against a shape at rest: Newton steps on the
    distance, which is convex along the motion, so a step never passes the
    first contact."""
    var rr = r + (Real(0) if b.kind == ShapeKind.box else b.r)
    var h = Vec3(0, 0, 0, 0) if b.kind == ShapeKind.sphere else b.h
    var o = p0 - b.c
    var p = Vec3(dot(o, b.a0), dot(o, b.a1), dot(o, b.a2), 0)
    var v = Vec3(dot(d, b.a0), dot(d, b.a1), dot(d, b.a2), 0)
    var t: Real = 0
    for it in range(_CAST_ITERS):
        var at = p + v * t
        var off = at - min(max(at, -h), h)
        var core = sqrt(dot(off, off))
        if core == 0:
            return t
        var vn = -dot(v, off) / core
        var dist = core - rr
        if dist <= CAST_TOLERANCE:
            if vn <= 0 and it == 0:
                return None
            return t
        if vn <= 0:
            return None
        t += (dist - Real(0.5) * CAST_TOLERANCE) / vn
        if t > 1:
            return None
    return None


def _cast_round(a: Shape3, d: Vec3, b: Shape3) -> Optional[Real]:
    """The same steps for a capsule and a box or capsule, with GJK's distance."""
    var ra = a.round()
    var rb = b.round()
    var other = SupportBox(b.c, b.a0, b.a1, b.a2, b.h)
    var t: Real = 0
    for it in range(_CAST_ITERS):
        var g = support_distance(SupportBox(a.c + d * t, a.a0, a.a1, a.a2, a.h), ra, other, rb)
        if g.dist <= -ra - rb:  # the lines, or line and box, meet
            return t
        var vn = dot(d, g.normal)
        if g.dist <= CAST_TOLERANCE:
            if vn <= 0 and it == 0:
                return None
            return t
        if vn <= 0:
            return None
        t += (g.dist - Real(0.5) * CAST_TOLERANCE) / vn
        if t > 1:
            return None
    return None


def cast3(a: Shape3, d: Vec3, b: Shape3) -> Optional[Real]:
    """First fraction of `d` at which `a` touches `b`; no rotation."""
    if a.is_ground() or b.is_ground():
        if a.is_ground() and b.is_ground():
            return None
        return cast_ground(a, d, b) if b.is_ground() else cast_ground(b, -d, a)
    if a.kind == ShapeKind.hull or b.kind == ShapeKind.hull:
        return cast_hull(a, d, b)
    if a.kind == ShapeKind.sphere:
        return _cast_ball(a.c, a.r, d, b)
    if b.kind == ShapeKind.sphere:
        return _cast_ball(b.c, b.r, -d, a)
    if a.kind == ShapeKind.capsule or b.kind == ShapeKind.capsule:
        return _cast_round(a, d, b)
    var r = swept_box_toi(b.c, b.axes(), b.h, a.c, a.axes(), a.h, d)
    if r.hit:
        return r.t
    return None
