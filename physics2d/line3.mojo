"""Two straight lines of limited length and their contact: what
`collide3d` and `collide_hull` share."""

from std.math import sqrt
from geometry.vec import Real, Vec3, dot, cross, tangent_basis
from collision.manifold import ContactManifold

comptime FACE_FIRST: Real = 0.95  # an edge's overlap has to be this much smaller than a face's
comptime _IN_LINE: Real = 0.1  # two lines are beside each other up to this sideways distance, relative to their distance


@fieldwise_init
struct Line3(Copyable, ImplicitlyCopyable, Movable):
    """The axis of a capsule, or an edge of a box: `c` +- `u` `hl`, grown by `r`."""

    var c: Vec3
    var u: Vec3
    var hl: Real
    var r: Real


def nearest_lines(a: Line3, b: Line3) -> Tuple[Real, Real]:
    """Where on each line, from its centre, it is nearest the other."""
    var d = b.c - a.c
    var ab = dot(a.u, b.u)
    var ad = dot(a.u, d)
    var bd = dot(b.u, d)
    var den = 1 - ab * ab
    var s: Real
    if den > 1e-6:
        s = min(max((ad - ab * bd) / den, -a.hl), a.hl)
    else:  # parallel: the middle of the part where they are side by side
        var reach = abs(ab) * b.hl
        s = Real(0.5) * (min(max(ad - reach, -a.hl), a.hl) + min(max(ad + reach, -a.hl), a.hl))
    var t = min(max(ab * s - bd, -b.hl), b.hl)
    s = min(max(ad + ab * t, -a.hl), a.hl)
    return (s, t)


def line_line(a: Line3, b: Line3, spec: Real) -> ContactManifold[3]:
    """From a to b, for the real radii; depths negative when apart."""
    var st = nearest_lines(a, b)
    var pa = a.c + a.u * st[0]
    var pb = b.c + b.u * st[1]
    var d = pb - pa
    var gap = sqrt(dot(d, d))
    var both = a.r + b.r
    if gap - both > spec:
        return ContactManifold[3].miss()
    var n: Vec3
    if gap > Real(1e-5) * both:
        n = d * (Real(1) / gap)
    else:  # the lines meet
        n = cross(a.u, b.u)
        var l = sqrt(dot(n, n))
        n = n * (Real(1) / l) if l > 1e-4 else tangent_basis(a.u)[0]
        if dot(n, b.c - a.c) < 0:
            n = -n
    var m = ContactManifold[3].hit_along(n)
    var ab = dot(a.u, b.u)
    if abs(ab) > 0.5:
        # b's ends, along a, and how fast b goes sideways from there
        var ad = dot(a.u, b.c - a.c)
        var lo = max(ad - abs(ab) * b.hl, -a.hl)
        var hi = min(ad + abs(ab) * b.hl, a.hl)
        var side = abs(dot(b.u, cross(n, a.u))) / abs(ab)
        if side * (hi - lo) > _IN_LINE * gap:
            var far = _IN_LINE * gap / side
            lo = max(lo, st[0] - far)
            hi = min(hi, st[0] + far)
        if hi - lo > Real(0.1) * max(a.r, b.r):
            var deepest = spec - 1e30
            var nearest = 0
            var off: Real = 1e30
            for at in [lo, hi]:
                var qa = a.c + a.u * at
                var qb = b.c + b.u * ((at - ad) / ab)
                var sep = dot(qb - qa, n) - both
                if sep <= spec:
                    if abs(at - st[0]) < off:
                        off = abs(at - st[0])
                        nearest = m.count
                    deepest = max(deepest, -sep)
                    m.add(Real(0.5) * (qa + n * a.r + qb - n * b.r), -sep)
            if m.count > 0:
                if deepest < both - gap:  # the normal leans along the lines: neither end is the nearest place
                    m.points[nearest] = Real(0.5) * (pa + n * a.r + pb - n * b.r)
                    m.depths[nearest] = both - gap
                return m
    m.add(Real(0.5) * (pa + n * a.r + pb - n * b.r), both - gap)
    return m
