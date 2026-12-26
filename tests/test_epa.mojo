# tier: component
from harness.runner import Suite
from std.math import isfinite
from geometry.quat import Quat
from geometry.vec import length, normalize, Real, Vec2, Vec3
from geometry.gjk import ConvexPoly
from geometry.gjk_distance import convex_distance
from geometry.epa import epa_witness3, gjk_collide
from scheduler.rng import range_i, SplitMix64


def _r(mut rng: SplitMix64) -> Real:
    """In -1 .. 1."""
    return Real(range_i(rng, -10000, 10001)) * Real(1e-4)


def _box2(cx: Float32, cy: Float32, hx: Float32, hy: Float32) -> ConvexPoly[2]:
    var p = ConvexPoly[2]()
    p.add(Vec2(cx - hx, cy - hy))
    p.add(Vec2(cx + hx, cy - hy))
    p.add(Vec2(cx + hx, cy + hy))
    p.add(Vec2(cx - hx, cy + hy))
    return p^


def _corners(mut rng: SplitMix64, at: Vec3) -> ConvexPoly[3]:
    """A random tetrahedron: the mean of its corners is anywhere but in the middle."""
    var p = ConvexPoly[3]()
    for _ in range(4):
        p.add(at + Vec3(_r(rng), _r(rng), _r(rng), 0))
    return p^


def _way_out(mut rng: SplitMix64) -> Tuple[Int, Int, Int]:
    """Random pairs of `_corners`: (pairs that overlap, still overlapping after `b` moved by the depth + 1 mm along the
    normal, already apart after a move 2 mm shorter)."""
    var hits = 0
    var stuck = 0
    var early = 0
    for _ in range(6000):
        var a = _corners(rng, Vec3(0, 0, 0, 0))
        var b = _corners(rng, Vec3(_r(rng), _r(rng), _r(rng), 0))
        var x = epa_witness3(a, b)
        if not x.hit or x.depth < 5e-3:
            continue
        hits += 1
        for k in range(2):
            var moved = List[Vec3]()
            for c in b.points.items():
                moved.append(c + x.normal * (x.depth + (Real(1e-3) if k == 0 else Real(-2e-3))))
            var over = convex_distance(a.points.items(), 0, moved, 0).overlap
            stuck += Int(k == 0 and over)
            early += Int(k == 1 and not over)
    return (hits, stuck, early)


def main() raises:
    var s = Suite("epa")

    var a = _box2(0, 0, 1, 1)  # [-1,1]^2

    # Overlap by 0.5 along +x.
    var bx = _box2(1.5, 0, 1, 1)
    var rx = gjk_collide[2](a, bx)
    s.check(rx.hit, "x-overlap hit")
    s.almost(Float64(rx.depth), 0.5, "x-overlap depth", 2e-2)
    s.check(rx.normal[0] > 0.9, "x-overlap normal +x")
    s.check(abs(Float64(rx.normal[1])) < 0.1, "x-overlap normal y ~0")

    # Overlap by 0.5 along +y.
    var by = _box2(0, 1.5, 1, 1)
    var ry = gjk_collide[2](a, by)
    s.check(ry.hit, "y-overlap hit")
    s.almost(Float64(ry.depth), 0.5, "y-overlap depth", 2e-2)
    s.check(ry.normal[1] > 0.9, "y-overlap normal +y")

    # Disjoint.
    var far = _box2(3, 0, 1, 1)
    s.check(not gjk_collide[2](a, far).hit, "disjoint miss")

    # What was left of a crate that had been flung away, 45000 km wide, on a triangle of 0.25 m. In Float32 the first
    # tetrahedron has no inside: the next point is in front of all four faces.
    var crate = ConvexPoly[3]()
    crate.add(Vec3(-36252904, -17540696, -6778505, 0))
    crate.add(Vec3(1623150, -39834276, 4618297, 0))
    crate.add(Vec3(-28364704, 12698853, 26158288, 0))
    crate.add(Vec3(9511348, -9594729, 37555090, 0))
    crate.add(Vec3(-12490174, 7955425, -35877764, 0))
    crate.add(Vec3(25385878, -14338157, -24480960, 0))
    crate.add(Vec3(-4601976, 38194970, -2940971, 0))
    crate.add(Vec3(33274076, 15901391, 8455831, 0))
    var tri = ConvexPoly[3]()
    tri.add(Vec3(10, 0.20000005, -2, 0))
    tri.add(Vec3(10, 0.20000005, -1.75, 0))
    tri.add(Vec3(10.25, 0.25000006, -1.75, 0))
    var w = epa_witness3(crate, tri)
    s.check(w.hit and isfinite(w.depth) and w.depth >= 0, "a polytope without volume: a contact, with a finite depth")
    s.almost(Float64(length(w.normal)), 1, "and a unit normal", 1e-3)

    # Turned crates from 1 mm to 100000 km on that triangle: an answer at every scale, also where the search does not end
    # because Float32 cannot tell 0.1 mm there.
    var rng = SplitMix64(43)
    var hits = 0
    var good = 0
    for k in range(4000):
        var half = Real(10) ** (Real(k % 12) - 3)
        var q = Quat.from_axis_angle(normalize(Vec3(_r(rng), _r(rng), _r(rng) + 0.01, 0)), 3 * _r(rng))
        var at = Vec3(10.05, 0.2, -1.8, 0) + Vec3(_r(rng), _r(rng), _r(rng), 0) * half * Real(0.9)
        var c = ConvexPoly[3]()
        for i in range(8):
            c.add(at + q.rotate(Vec3(half if i & 1 else -half, half if i & 2 else -half, half if i & 4 else -half, 0)))
        var x = epa_witness3(c, tri)
        hits += Int(x.hit)
        var long = length(x.normal)
        good += Int(x.hit and x.depth >= 0 and x.depth < 4 * half + 1 and long > 0.99 and long < 1.01)
    s.check(hits > 2000, "most of them overlap it")
    s.eqi(good, hits, "each of those: a depth no larger than the crate, and a unit normal")

    # The normal is the way out, wherever the two middles are: it used to be turned round when the mean of b's corners lay
    # on the other side of a's.
    var solid = _way_out(rng)
    print("  tetrahedra: overlapping", solid[0], "still overlapping after the move", solid[1], "apart too early", solid[2])
    s.check(solid[0] > 1000 and solid[1] == 0 and solid[2] == 0, "random tetrahedra: moved by the depth along the normal they are apart, 2 mm less and they are not")

    s.finish()
