"""Balls and capsules against convex hulls, by the nearest point of the centre or of the axis (#329).

A round shape is its core -- a point, or a segment -- grown by a radius, so its contact with a hull is the contact of the
core with the radius taken off the distance (D. Gregorius's way for a capsule and a box; docs/design/17.19-contacts.md):

1. The direction. Most contacts are with a face, and then the core's lowest point over the face furthest from it lies
   inside that face: found from the planes alone. Otherwise GJK gives the nearest pair, and EPA the way out for an axis
   that runs through the hull.
2. The points. A ball has one. A capsule touches along its axis: from the nearest point the axis is followed both ways
   until it leaves the hull's surface, and those two ends are the contact -- over a face, and along an edge. Where the
   surface bulges between them the nearest point is a third.
"""
from std.math import sqrt
from geometry.vec import Real, Vec3, dot, length
from geometry.epa import epa3
from geometry.gjk import ConvexPoly
from geometry.gjk_distance import support_distance
from geometry.support import SupportCapsule
from .hull import HullShape
from .manifold import ContactManifold

comptime _FALLS: Real = 0.0875  # tan 5 degrees: a surface that falls away faster than this no longer carries the axis


@fieldwise_init
struct _Way(ImplicitlyCopyable):
    """The shortest way between a core and the hull: `gap` along `n` (out of the hull; < 0 inside), at `p` on the core."""

    var n: Vec3
    var gap: Real
    var p: Vec3


def _lowest(a: Vec3, b: Vec3, n: Vec3) -> Vec3:
    return a if dot(a, n) <= dot(b, n) else b


def _way_out(h: HullShape, a: Vec3, b: Vec3, reach: Real) -> Optional[_Way]:
    """The way between the segment `a b` and the hull, both in the hull's frame; none if they are over `reach` apart."""
    var best = _Way(Vec3(0, 1, 0, 0), Real(-1e30), a)
    for f in range(h.nf()):
        var n = h.face(f)
        var p = _lowest(a, b, n)
        var gap = dot(p, n) - h.face_offset(f)
        if gap > best.gap:
            best = _Way(n, gap, p)
    if best.gap > reach:
        return None
    var ball = length(b - a) == 0
    if best.gap <= 0 and ball and h.nf() > 0:
        return best
    var slack = (length(best.p) + reach) * Real(1e-6)
    if best.gap > slack:
        var foot = best.p - best.n * best.gap
        var over = True
        for f in range(h.nf()):
            if dot(foot, h.face(f)) > h.face_offset(f) + slack:
                over = False
                break
        if over:
            return best
    var mid = (a + b) * 0.5
    var hl = length(b - a) * 0.5
    var core = SupportCapsule(mid, (b - mid) / hl if hl > 0 else Vec3(0, 1, 0, 0), 0, hl)
    var poly = h.world(Vec3(0, 0, 0, 0), Vec3(1, 0, 0, 0), Vec3(0, 1, 0, 0), Vec3(0, 0, 1, 0))
    var d = support_distance(core, 0, poly, 0)
    if d.dist > slack:
        if d.dist > reach:
            return None
        return _Way(-d.normal, d.dist, d.pa)
    var w = epa3(core, poly)
    return _Way(-w.normal, -w.depth, w.point_a)


def _gap_along(h: HullShape, w: _Way, p: Vec3, slack: Real) -> Real:
    """How far `p` is from the hull along the contact's normal: nowhere less than at the nearest point. The foot may be
    `slack` to the side: along an edge a hair's turn puts it past the edge, where a steep side is far below."""
    var gap = w.gap
    for f in range(h.nf()):
        var c = dot(h.face(f), w.n)
        if c > Real(0.1):  # (a side's plane says nothing about how high `p` is)
            var give = slack * sqrt(max(1 - c * c, 0))
            gap = max(gap, (dot(p, h.face(f)) - h.face_offset(f) - give) / c)
    return gap


def _reach_along(h: HullShape, w: _Way, u: Vec3, far: Real, slack: Real) -> Real:
    """How far the axis goes on from the nearest point in direction `u`, at most `far`, before it leaves the hull's
    surface: its foot passes a border, or the surface falls away by more than 5 degrees. That holds for an axis along an
    edge as it does over a face."""
    var out = far
    var foot = w.p - w.n * w.gap
    for f in range(h.nf()):
        var k = h.face(f)
        var rate = dot(u, k) - max(dot(k, w.n), 0) * _FALLS
        var room = max(h.face_offset(f) - dot(foot, k), 0) + slack
        if rate * out > room:
            out = room / rate
    return out


def round_hull_manifold(
    c: Vec3, axis: Vec3, hl: Real, r: Real, h: HullShape, pos: Vec3, ax0: Vec3, ax1: Vec3, ax2: Vec3
) -> ContactManifold[3]:
    """The capsule `c +- axis hl` grown by `r` (a ball: `hl` 0) against hull `h` at `pos` with axes `ax0 ax1 ax2`. The
    normal goes from the round shape to the hull; the points are on the hull."""
    var o = c - pos
    var lc = Vec3(dot(o, ax0), dot(o, ax1), dot(o, ax2), 0)
    var u = Vec3(dot(axis, ax0), dot(axis, ax1), dot(axis, ax2), 0)
    var found = _way_out(h, lc - u * hl, lc + u * hl, r)
    if not found:
        return ContactManifold[3].miss()
    var w = found.value()
    var n = w.n
    var m = ContactManifold[3].hit_along(-(ax0 * n[0] + ax1 * n[1] + ax2 * n[2]))

    def put(mut m: ContactManifold[3], p: Vec3, gap: Real) {imm}:
        var q = p - n * gap
        m.add(pos + ax0 * q[0] + ax1 * q[1] + ax2 * q[2], r - gap)

    if hl == 0 or h.nf() == 0:
        put(m, w.p, w.gap)
        return m^
    var at = min(max(dot(w.p - lc, u), -hl), hl)
    var slack = hl * Real(4e-3)
    var p0 = w.p - u * _reach_along(h, w, -u, hl + at, slack)
    var p1 = w.p + u * _reach_along(h, w, u, hl - at, slack)
    var g0 = _gap_along(h, w, p0, slack)
    var g1 = _gap_along(h, w, p1, slack)
    if max(g0, g1) >= r or length(p1 - p0) < 5 * slack:  # one end is out of reach, or the capsule stands on its end
        put(m, w.p, w.gap)
        return m^
    put(m, p0, g0)
    put(m, p1, g1)
    if w.gap < min(g0, g1) - Real(3e-5) * r:
        put(m, w.p, w.gap)
    return m^
