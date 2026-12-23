"""Ray against sphere and capsule: the entry distance, or nothing on a miss.

Character sweeps (`gameplay/character.mojo`) and hitscan weapons
(`gameplay/combat.mojo`) use the same function, so a ray that starts inside a
capsule is a hit at distance 0 for both.
"""

from std.math import sqrt
from .vec import Real, Vec3, dot

comptime _EPS = Real(1e-6)


def closest_on_segment(a: Vec3, b: Vec3, p: Vec3) -> Vec3:
    """Point of segment a-b nearest to p (a when the segment has no length)."""
    var ab = b - a
    var l2 = dot(ab, ab)
    if l2 <= _EPS * _EPS:
        return a
    var t = max(Real(0), min(Real(1), dot(p - a, ab) / l2))
    return a + ab * t


def ray_sphere(o: Vec3, d: Vec3, c: Vec3, r: Real) -> Optional[Real]:
    """Entry distance of the ray (o, unit d) into the sphere. None on a miss,
    and when o is inside or past it."""
    var oc = o - c
    var bb = dot(d, oc)
    var cc = dot(oc, oc) - r * r
    var h = bb * bb - cc
    if h < 0:
        return None
    var t = -bb - sqrt(h)
    if t < 0:
        return None
    return t


def ray_capsule(o: Vec3, d: Vec3, a: Vec3, b: Vec3, r: Real) -> Optional[Real]:
    """Entry distance of the ray (o, unit d) into the capsule a-b of radius r:
    0 if o is inside, None if it misses. The first entry of a union of convex
    pieces is the earliest entry of any piece."""
    var sp = closest_on_segment(a, b, o)
    if dot(o - sp, o - sp) <= r * r:
        return Real(0)
    var best = Optional[Real](None)
    for c in [a, b]:
        if case .some(t) = ray_sphere(o, d, c, r):
            if t < best.or_else(Real.max):
                best = t
    var ba = b - a
    var baba = dot(ba, ba)
    if baba > _EPS * _EPS:
        var oa = o - a
        var bard = dot(ba, d)
        var baoa = dot(ba, oa)
        var rdoa = dot(d, oa)
        var oaoa = dot(oa, oa)
        var qa = baba - bard * bard
        if qa > _EPS:
            var qb = baba * rdoa - baoa * bard
            var qc = baba * oaoa - baoa * baoa - r * r * baba
            var h = qb * qb - qa * qc
            if h >= 0:
                var t = (-qb - sqrt(h)) / qa
                var y = baoa + t * bard
                if t >= 0 and y > 0 and y < baba and t < best.or_else(Real.max):
                    best = t
    return best
