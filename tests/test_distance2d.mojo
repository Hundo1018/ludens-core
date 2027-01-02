# tier: component
"""Distance of two convex shapes whose sides are parallel (ROADMAP 17.106): `physics2d.distance2d.distance`
against the smallest distance between corners and sides, in Float64.

Parallel sides are the usual case beside a tile map: a box that slides on a floor, or lies on a slope of 45 degrees.
The corners of the difference of the two shapes then lie on one line, and rounding decides which of them is the
farthest.

  1. Six pairs at which `distance` went round between the same corners until its rounds ran out, and called the shapes
     overlapping although they are 0.16 to 1.7 m apart: three in the build without fused multiply-add, three in the
     builds with it.
  2. 200000 random pairs of a box and a box or half of a square, at the origin and 1 km away, turned by any angle and
     by multiples of 45 degrees: the distance is right within 5 um at the origin and 0.3 mm at 1 km (where coordinates
     are 0.06 mm apart), and shapes that are apart are never called overlapping.
  3. The same for 120000 pairs of similar polygons of 4, 6 and 8 corners: any size, 20 to 100 times as long as wide,
     and 0.5 mm apart.
"""

from std.math import sqrt
from geometry.trig import cos, sin
from harness.runner import Suite
from geometry.vec import Real, Vec2
from physics2d.distance2d import distance
from physics2d.shape2d import Poly2, Rot2, Xf2


comptime SLACK: Float64 = 5e-6
comptime SLACK_FAR: Float64 = 3e-4  # 1 km from the origin


struct Dice(Copyable, Movable):
    """A stream of numbers that is the same on every platform."""

    var state: UInt64

    def __init__(out self, seed: UInt64):
        self.state = seed

    def next(mut self, lo: Real, hi: Real) -> Real:
        self.state = self.state * 6364136223846793005 + 1442695040888963407
        var x = self.state
        x = (x ^ (x >> 33)) * 0xFF51AFD7ED558CCD
        return lo + (hi - lo) * Real(Float64(x >> 40) / Float64(1 << 24))

    def below(mut self, n: Int) -> Int:
        return min(Int(self.next(0, Real(n))), n - 1)


def to_side(p: Vec2, a: Vec2, b: Vec2) -> Float64:
    """The distance from p to the segment from a to b."""
    var ex = Float64(b[0]) - Float64(a[0])
    var ey = Float64(b[1]) - Float64(a[1])
    var px = Float64(p[0]) - Float64(a[0])
    var py = Float64(p[1]) - Float64(a[1])
    var l2 = ex * ex + ey * ey
    var t = max(Float64(0), min(Float64(1), (px * ex + py * ey) / l2)) if l2 > 0 else Float64(0)
    var dx = px - ex * t
    var dy = py - ey * t
    return sqrt(dx * dx + dy * dy)


def parted(a: Poly2, b: Poly2) -> Bool:
    """Whether the line of a side of a has all of b on its outer side."""
    for i in range(a.count):
        var p = a.vert(i)
        var q = a.vert((i + 1) % a.count)
        var nx = Float64(q[1]) - Float64(p[1])
        var ny = Float64(p[0]) - Float64(q[0])
        var least = Float64(1e30)
        for k in range(b.count):
            var v = b.vert(k)
            least = min(least, (Float64(v[0]) - Float64(p[0])) * nx + (Float64(v[1]) - Float64(p[1])) * ny)
        if least > 0:
            return True
    return False


def true_distance(a: Poly2, b: Poly2) -> Float64:
    if not parted(a, b) and not parted(b, a):
        return 0
    var least = Float64(1e30)
    for i in range(a.count):
        for k in range(b.count):
            least = min(least, to_side(a.vert(i), b.vert(k), b.vert((k + 1) % b.count)))
            least = min(least, to_side(b.vert(k), a.vert(i), a.vert((i + 1) % a.count)))
    return least


struct Pair(Copyable, Movable):
    var a: Poly2
    var b: Poly2

    def __init__(out self, seed: Int, right_turns: Bool, far: Real) raises:
        """Two boxes, or a box and half of a square, that have the directions of their sides in common."""
        var dice = Dice(UInt64(seed + 1))
        var turn = Real(dice.below(8)) * 0.78539816 if right_turns else dice.next(0, 6.283)
        var q = Rot2.from_angle(turn)
        var a = Poly2.box(dice.next(0.05, 1), dice.next(0.05, 1))
        var b = Poly2.box(dice.next(0.05, 1), dice.next(0.05, 1))
        if dice.below(2) == 0:
            var h = dice.next(0.1, 1)
            var half = Poly2.polygon([Vec2(-h, -h), Vec2(h, -h), Vec2(-h, h)])
            b = half.transformed(Xf2(Vec2(0, 0), Rot2.from_angle(0.78539816)))
        var c = Vec2(dice.next(-far, far), dice.next(-far, far))
        self.a = a.transformed(Xf2(c, q))
        self.b = b.transformed(Xf2(c + Vec2(dice.next(-2.5, 2.5), dice.next(-2.5, 2.5)), q))


struct Count(Copyable, Movable):
    var overlapping: Int  # shapes that are apart and are called overlapping
    var off: Int  # distances that are wrong by more than the slack
    var apart: Int

    def __init__(out self):
        self.overlapping = 0
        self.off = 0
        self.apart = 0

    def add(mut self, a: Poly2, b: Poly2, far: Bool):
        var slack = SLACK_FAR if far else SLACK
        var want = true_distance(a, b)
        var got = Float64(distance(a, b).core_distance)
        if want > slack:
            self.apart += 1
            if got == 0:
                self.overlapping += 1
        if abs(got - want) > slack:
            self.off += 1

    def check(self, mut s: Suite, what: String) raises:
        s.check(self.apart > 1000, what + ": pairs that are apart")
        s.eqi(self.overlapping, 0, what + ": apart but called overlapping")
        s.eqi(self.off, 0, what + ": wrong distance")


def case_known(mut s: Suite) raises:
    var seeds: List[Int] = [174359, 397181, 15496, 16253, 27126, 17607]
    var turned: List[Bool] = [False, False, True, False, True, True]
    for i in range(len(seeds)):
        var p = Pair(seeds[i], turned[i], Real(1000) if i == 5 else Real(0))
        var want = true_distance(p.a, p.b)
        var got = distance(p.a, p.b)
        var name = "pair " + String(seeds[i]) + " with parallel sides: "
        s.almost(Float64(got.core_distance), want, name + "the distance", tol=SLACK_FAR if i == 5 else SLACK)
        s.check(not got.overlap, name + "not overlapping")


def case_boxes(mut s: Suite) raises:
    for part in range(4):
        var far = part >= 2
        var turns = part & 1 == 1
        var n = Count()
        for k in range(50000):
            var p = Pair(k, turns, Real(1000) if far else Real(0))
            n.add(p.a, p.b, far)
        n.check(s, String("boxes 1 km away" if far else "boxes at the origin") + (", turned by 45 degrees" if turns else ""))


def ring(n: Int, rx: Real, ry: Real) raises -> Poly2:
    """A polygon of n corners on an ellipse; for an even n opposite sides are parallel."""
    var pts = List[Vec2]()
    for i in range(n):
        var a = 6.2831853 * Real(i) / Real(n)
        pts.append(Vec2(rx * cos(a), ry * sin(a)))
    return Poly2.polygon(pts)


def case_polygons(mut s: Suite) raises:
    var kinds: List[String] = ["polygons", "slivers", "polygons 0.5 mm apart"]
    for part in range(6):
        var far = part >= 3
        var kind = part % 3
        var n = Count()
        for k in range(20000):
            var dice = Dice(UInt64(k + 1))
            var q = Rot2.from_angle(dice.next(0, 6.283))
            var corners = 2 * (2 + dice.below(3))
            var rx = dice.next(0.05, 1)
            var ry = rx * dice.next(0.01, 0.05) if kind == 1 else rx
            var size = dice.next(0.2, 3)
            var reach = Real(1000) if far else Real(0)
            var c = Vec2(dice.next(-reach, reach), dice.next(-reach, reach))
            var off = Vec2(dice.next(-3, 3), dice.next(-3, 3))
            var a = ring(corners, rx, ry).transformed(Xf2(c, q))
            var other = ring(corners, rx * size, ry * size)
            var b = other.transformed(Xf2(c + off, q))
            if kind == 2:
                for _ in range(20):
                    var gap = distance(a, b)
                    if gap.core_distance < 0.001:
                        break
                    off = off - gap.normal * (gap.core_distance - 0.0005)
                    b = other.transformed(Xf2(c + off, q))
            n.add(a, b, far)
        n.check(s, kinds[kind] + (" 1 km away" if far else " at the origin"))


def main() raises:
    var s = Suite("distance2d")
    case_known(s)
    case_boxes(s)
    case_polygons(s)
    s.finish()
