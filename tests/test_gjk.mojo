# tier: component
from harness.runner import Suite
from geometry.quat import Quat
from geometry.vec import Real, Vec2, Vec3, dot, length, normalize
from geometry.epa import gjk_collide
from geometry.gjk import ConvexPoly, gjk_intersect
from scheduler.rng import range_i, SplitMix64


def _square(cx: Float32, cy: Float32) -> ConvexPoly[2]:
    var p = ConvexPoly[2]()
    p.add(Vec2(cx - 1, cy - 1))
    p.add(Vec2(cx + 1, cy - 1))
    p.add(Vec2(cx + 1, cy + 1))
    p.add(Vec2(cx - 1, cy + 1))
    return p^


def _cube(cx: Float32, cy: Float32, cz: Float32) -> ConvexPoly[3]:
    var p = ConvexPoly[3]()
    for sx in range(2):
        for sy in range(2):
            for sz in range(2):
                p.add(
                    Vec3(
                        cx + (Float32(sx) * 2 - 1),
                        cy + (Float32(sy) * 2 - 1),
                        cz + (Float32(sz) * 2 - 1),
                        0,
                    )
                )
    return p^


def _r(mut rng: SplitMix64) -> Real:
    """In -1 .. 1."""
    return Real(range_i(rng, -10000, 10001)) * Real(1e-4)


def _corners2(mut rng: SplitMix64, at: Vec2, n: Int) -> ConvexPoly[2]:
    var p = ConvexPoly[2]()
    for _ in range(n):
        p.add(at + Vec2(_r(rng), _r(rng)))
    return p^


def _overlap2(a: ConvexPoly[2], b: ConvexPoly[2]) -> Real:
    """How deep the hulls of the two clouds overlap; negative when apart (separating axes). Every pair of points gives an
    axis: the hull's edges are among them, and the others only give more room."""
    var best = Real(1e30)
    for side in range(2):
        ref p = a.points if side == 0 else b.points
        for i in range(len(p)):
            for j in range(len(p)):
                var e = p[j] - p[i]
                if length(e) < Real(1e-6):
                    continue
                var u = Vec2(e[1], -e[0]) / length(e)
                var hi = Real(-1e30)
                var lo = Real(1e30)
                for q in a.points.items():
                    hi = max(hi, dot(q, u))
                for q in b.points.items():
                    lo = min(lo, dot(q, u))
                best = min(best, hi - lo)
    return best


def _random2(mut rng: SplitMix64, corners: Int) -> Tuple[Int, Int, Int, Int]:
    """6000 pairs: (apart, of these called overlapping, overlapping, of these called apart); within 1 mm: not counted."""
    var apart = 0
    var false_hits = 0
    var over = 0
    var false_misses = 0
    for _ in range(6000):
        var a = _corners2(rng, Vec2(0, 0), corners)
        var b = _corners2(rng, Vec2(_r(rng), _r(rng)) * 2, corners)
        var deep = _overlap2(a, b)
        var hit = gjk_intersect[2](a, b)
        if deep < -1e-3:
            apart += 1
            false_hits += Int(hit)
        elif deep > 1e-3:
            over += 1
            false_misses += Int(not hit)
    return (apart, false_hits, over, false_misses)


def _way_out2(mut rng: SplitMix64, corners: Int) -> Tuple[Int, Int, Int, Int]:
    """6000 random pairs, those that overlap by 5 mm or more: (how many, EPA's depth off by 1 mm, still overlapping after
    `b` moved by the depth + 1 mm along the normal, already apart after a move 2 mm shorter)."""
    var over = 0
    var off = 0
    var stuck = 0
    var early = 0
    for _ in range(6000):
        var a = _corners2(rng, Vec2(0, 0), corners)
        var b = _corners2(rng, Vec2(_r(rng), _r(rng)), corners)
        var deep = _overlap2(a, b)
        if deep < 5e-3:
            continue
        over += 1
        var x = gjk_collide[2](a, b)
        off += Int(not x.hit or abs(x.depth - deep) > 1e-3)
        for k in range(2):
            var moved = ConvexPoly[2]()
            for c in b.points.items():
                moved.add(c + x.normal * (x.depth + (Real(1e-3) if k == 0 else Real(-2e-3))))
            var left = _overlap2(a, moved)
            stuck += Int(k == 0 and left > 0)
            early += Int(k == 1 and left < 0)
    return (over, off, stuck, early)


def _near_triangle(mut rng: SplitMix64, gap: Real, side: Real, beside: Bool) -> Int:
    """4000 turned boxes of 0.1 .. 0.5 m whose nearest corner is `gap` above the inside of a triangle with edges of about
    `side`, or `beside` it: in its plane, `gap` outside an edge (`gap` < 0: into it). The two are turned together. How
    many are called overlapping."""
    var hits = 0
    var left = 4000
    while left > 0:
        var all = Quat.from_axis_angle(normalize(Vec3(_r(rng), _r(rng), _r(rng) + Real(0.01), 0)), 3 * _r(rng))
        var tri = ConvexPoly[3]()
        tri.add(all.rotate(Vec3(-side / 2, 0, -side / 3, 0)))
        tri.add(all.rotate(Vec3(side / 2, 0, -side / 3, 0)))
        tri.add(all.rotate(Vec3(0, 0, side * 2 / 3, 0)))
        var q = Quat.from_axis_angle(normalize(Vec3(_r(rng), _r(rng), _r(rng) + Real(0.01), 0)), 3 * _r(rng))
        var half = Vec3(_r(rng), _r(rng), _r(rng), 0) * Real(0.2)
        var c = List[Vec3]()
        var up = Vec3(0, 0, -1, 0) if beside else Vec3(0, 1, 0, 0)
        var low = up * Real(1e30)
        for i in range(8):
            var v = Vec3(
                (abs(half[0]) + Real(0.05)) * (Real(1) if i & 1 else Real(-1)),
                (abs(half[1]) + Real(0.05)) * (Real(1) if i & 2 else Real(-1)),
                (abs(half[2]) + Real(0.05)) * (Real(1) if i & 4 else Real(-1)),
                0,
            )
            c.append(q.rotate(v))
            if dot(c[i], up) < dot(low, up):
                low = c[i]
        # Beside the edge, the box goes through the triangle's plane by a centimetre on both sides of that corner; with
        # less, whether it does is a matter of rounding.
        var under = low[1]
        var over = low[1]
        for v in c:
            under = min(under, v[1])
            over = max(over, v[1])
        if beside and (low[1] - under < Real(0.01) or over - low[1] < Real(0.01)):
            continue
        left -= 1
        var at = Vec3(_r(rng) * side / 10, 0, -side / 3 if beside else _r(rng) * side / 10, 0)
        var to = at + up * gap - low
        var box = ConvexPoly[3]()
        for v in c:
            box.add(all.rotate(v + to))
        hits += Int(gjk_intersect[3](box, tri))
    return hits


def main() raises:
    var s = Suite("gjk")

    # 2D
    s.check(gjk_intersect[2](_square(0, 0), _square(1, 0)), "2d overlap")
    s.check(gjk_intersect[2](_square(0, 0), _square(0, 0)), "2d self overlap")
    s.check(not gjk_intersect[2](_square(0, 0), _square(3, 0)), "2d disjoint x")
    s.check(not gjk_intersect[2](_square(0, 0), _square(0, 5)), "2d disjoint y")
    s.check(gjk_intersect[2](_square(0, 0), _square(1.9, 1.9)), "2d corner overlap")

    # 3D
    s.check(gjk_intersect[3](_cube(0, 0, 0), _cube(1, 0, 0)), "3d overlap")
    s.check(not gjk_intersect[3](_cube(0, 0, 0), _cube(3, 0, 0)), "3d disjoint x")
    s.check(not gjk_intersect[3](_cube(0, 0, 0), _cube(0, 0, 4)), "3d disjoint z")
    s.check(gjk_intersect[3](_cube(0, 0, 0), _cube(1.5, 1.5, 1.5)), "3d corner overlap")

    # Random shapes against the separating axes. In 2D the direction out of a triangle's edge was always zero, so that a
    # simplex of three points called everything overlapping (#330).
    var rng = SplitMix64(330)
    for corners in range(3, 7):
        var r = _random2(rng, corners)
        print("  2d,", corners, "corners: apart", r[0], "called overlapping", r[1], "| overlapping", r[2], "called apart", r[3])
        s.check(r[0] > 500 and r[2] > 500, "2d random: both kinds are there")
        s.eqi(r[1], 0, "2d random: none that is apart is called overlapping")
        s.eqi(r[3], 0, "2d random: none that overlaps is called apart")

    # The way out that EPA finds from there: it used to be turned round where the middle of b's corners lay on the other
    # side of a's.
    for corners in range(3, 7):
        var w = _way_out2(rng, corners)
        print("  2d,", corners, "corners: overlapping", w[0], "| depth off", w[1], "still overlapping after the move", w[2], "apart too early", w[3])
        s.check(w[0] > 1000, "2d way out: enough pairs")
        s.eqi(w[1], 0, "2d way out: the depth is the least one of the separating axes")
        s.eqi(w[2], 0, "2d way out: apart after a move by the depth along the normal")
        s.eqi(w[3], 0, "2d way out: not before")

    # A box just above a triangle or just outside its edge, and just into it. Beside the edge of a 34 m triangle the
    # Float32 search called most of them overlapping.
    for size in range(4):
        var side: Real = [Real(1), Real(34), Real(200), Real(1000)][size]
        var gap: Real = [Real(1e-4), Real(1e-3), Real(1e-3), Real(5e-3)][size]
        for beside in [False, True]:
            var apart = _near_triangle(rng, gap, side, beside)
            var into = _near_triangle(rng, -gap, side, beside)
            print("  box", gap, "m", "beside" if beside else "above", "a triangle of", side, "m: called overlapping", apart, "| that far into it", into, "of 4000")
            s.eqi(apart, 0, "3d: a box beside or above a triangle does not overlap it")
            s.eqi(into, 4000, "3d: a box into a triangle overlaps it")

    s.finish()
