# tier: component
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3, dot, cross, length
from geometry.aabb import AABB2, AABB3
from geometry.shape import Polygon
from geometry.sat import sat_collide
from geometry.obb import OBB, obb_collide
from geometry.gjk import ConvexPoly
from geometry.epa import gjk_collide, epa_witness3
from std.math import sqrt
from geometry.trig import cos, sin
from std.random import seed, random_float64
from geometry.quat import Quat
from collision.narrowphase import AABBNarrowPhase
from collision.manifold import (
    ContactManifold,
    AABBManifoldNarrowPhase,
    SATManifoldNarrowPhase,
    OBBManifoldNarrowPhase,
    Approach,
    Axes3,
    box_box_manifold,
    GjkManifoldNarrowPhase,
    StepMotion,
    spread4,
)


def _cube(cx: Float32, cy: Float32, cz: Float32, h: Float32) -> ConvexPoly[3]:
    var p = ConvexPoly[3]()
    p.add(Vec3(cx - h, cy - h, cz - h, 0))
    p.add(Vec3(cx + h, cy - h, cz - h, 0))
    p.add(Vec3(cx + h, cy + h, cz - h, 0))
    p.add(Vec3(cx - h, cy + h, cz - h, 0))
    p.add(Vec3(cx - h, cy - h, cz + h, 0))
    p.add(Vec3(cx + h, cy - h, cz + h, 0))
    p.add(Vec3(cx + h, cy + h, cz + h, 0))
    p.add(Vec3(cx - h, cy + h, cz + h, 0))
    return p^


def _axes(q: Quat) -> Axes3:
    var out = Axes3(fill=Vec3(0, 0, 0, 0))
    out[0] = q.rotate(Vec3(1, 0, 0, 0))
    out[1] = q.rotate(Vec3(0, 1, 0, 0))
    out[2] = q.rotate(Vec3(0, 0, 1, 0))
    return out^


def _closest_by_search(a: Tuple[Vec3, Vec3], b: Tuple[Vec3, Vec3]) -> Vec3:
    """The middle between the closest points of two segments, by scanning the
    first one four times, each scan ten steps around the best point of the
    last one. In Float64: the distance hardly changes near its minimum."""
    var a0 = a[0].cast[DType.float64]()
    var a1 = a[1].cast[DType.float64]()
    var b0 = b[0].cast[DType.float64]()
    var e = b[1].cast[DType.float64]() - b0
    var best_s = Float64(0.5)
    var span = Float64(0.5)
    var out = a0
    for _ in range(4):
        var best = Float64(1e30)
        var mid = best_s
        for k in range(-200, 201):
            var s = min(max(mid + span * Float64(k) / 200, 0), 1)
            var p = a0 + (a1 - a0) * s
            var t = min(max(((p - b0) * e).reduce_add() / (e * e).reduce_add(), 0), 1)
            var q = b0 + e * t
            var d = ((p - q) * (p - q)).reduce_add()
            if d < best:
                best = d
                best_s = s
                out = (p + q) * 0.5
        span = span / 20
    return out.cast[DType.float32]()


def _edge_along(c: Vec3, ax: Axes3, h: Vec3, j: Int, n: Vec3) -> Tuple[Vec3, Vec3]:
    """The box edge along axis `j` that lies furthest along `n`."""
    var p = c
    for k in range(3):
        if k != j:
            p = p + ax[k] * (h[k] if dot(ax[k], n) > 0 else -h[k])
    return (p - ax[j] * h[j], p + ax[j] * h[j])


def _between_takes_no_place(mut s: Suite):
    """A hull lies on the corners of its lower side. Where it lies across the
    seams of a mesh it also has a point at every crossing of a seam with the
    side's outline, one from each triangle there. Such a point supports
    nothing that the corners at both ends do not: none of the four places is
    for it as long as a corner is without one, also when that corner is still
    a fraction of a millimetre above the floor. With a crossing in its place
    the hull turned towards the missing corner, was thrown back when it came
    in, and never came to rest (`test_hull_irregular`, ROADMAP 17.19)."""
    var short = 0
    for k in range(600):
        var touch = 2 + k % 3  # this many corners lie on the floor, the others hang above it
        var by = Real(random_float64(0.05, 1))
        var corners = List[Vec3]()
        var depths = List[Real]()
        for q in range(4):  # one in each quarter of a stretched circle
            var t = (Float64(q) + random_float64(0.25, 0.75)) * 1.5707963
            corners.append(Vec3(Real(cos(t)), 0, Real(sin(t)) * by, 0))
            depths.append(Real(random_float64(1e-4, 5e-4) if q < touch else random_float64(-5e-4, -1e-5)))
        var pts = corners.copy()
        var dep = depths.copy()
        for q in range(touch if touch == 4 else touch - 1):  # the sides with both ends on the floor
            for _ in range(Int(random_float64(1, 4))):
                var t = Real(random_float64(0.05, 0.95))
                var at = corners[q] + (corners[(q + 1) % 4] - corners[q]) * t
                for _ in range(2):  # from the triangles on both sides of the seam, rounded differently
                    pts.append(at + Vec3(Real(random_float64(-1e-6, 1e-6)), 0, Real(random_float64(-1e-6, 1e-6)), 0))
                    dep.append(depths[q] + (depths[(q + 1) % 4] - depths[q]) * t)
        for i in range(len(pts) - 1, 0, -1):  # in any order
            var j = Int(random_float64(0, Float64(i + 1)))
            if j != i:
                pts.swap_elements(i, j)
                dep.swap_elements(i, j)
        var found = 0
        for i in spread4(pts, dep, Vec3(0, -1, 0, 0)).items():
            for q in range(4):
                found += Int(length(pts[i] - corners[q]) == 0)
        short += Int(found < 4)
    s.eqi(short, 0, "600 patches of four corners with points between them: the four corners are picked")


def _the_deepest_stays(mut s: Suite):
    """The lower side of a hull need not be flat. Where its lowest corner is
    in the middle and a ring of others touches too, or will before the step
    ends, the four places go round the ring as far as area goes; without a
    point the corner in the middle sinks (a plate went 39 mm into a floor of
    10 cm squares)."""
    var lost = 0
    for k in range(300):
        var ring = 4 + k % 9
        var at = Int(random_float64(0, Float64(ring + 1)))
        var pts = List[Vec3]()
        var dep = List[Real]()
        for q in range(ring):
            if q == at:
                pts.append(Vec3(Real(random_float64(-0.3, 0.3)), 0, Real(random_float64(-0.1, 0.1)), 0))
                dep.append(Real(random_float64(5e-4, 1e-3)))
            var t = (Float64(q) + random_float64(0, 0.8)) * 6.2831853 / Float64(ring)
            pts.append(Vec3(Real(cos(t)), 0, Real(sin(t)) * 0.4, 0))
            dep.append(Real(random_float64(0, 4e-4)))
        if at == ring:
            pts.append(Vec3(0.05, 0, -0.02, 0))
            dep.append(Real(1e-3))
        var found = False
        for i in spread4(pts, dep, Vec3(0, -1, 0, 0)).items():
            found = found or i == at
        lost += Int(not found)
    s.eqi(lost, 0, "300 rings of corners around a deeper one: the deeper one is picked")


def _those_that_touch_come_first(mut s: Suite):
    """Two or three corners touch, some of them equally deep, inside a ring of
    corners that are 4 to 10 mm above the floor. All that touch are picked: a
    plate of 32 corners tilted by 1.4 degrees lay on three of them, and each
    time two were equally deep one of these lost its place to a corner of the
    ring, for it lies between the other and the ring; so the plate rocked for
    ever, with a period of 8 steps (`test_hull_irregular`)."""
    var lost = 0
    for k in range(600):
        var ring = 4 + k % 9
        var low = 2 + k % 2
        var pts = List[Vec3]()
        var dep = List[Real]()
        var ties = 1 + k // 2 % low
        var turn = random_float64(0, 6.28)
        for q in range(low):
            var t = turn + (Float64(q) + random_float64(0, 0.6)) * 6.2831853 / Float64(low)
            var r = random_float64(0.05, 0.3)
            pts.append(Vec3(Real(cos(t) * r), 0, Real(sin(t) * r), 0))
            dep.append(Real(2e-4) if q <= ties else Real(random_float64(0, 1.5e-4)))
        for q in range(ring):
            var t = (Float64(q) + random_float64(0, 0.8)) * 6.2831853 / Float64(ring)
            pts.append(Vec3(Real(cos(t)), 0, Real(sin(t)) * 0.6, 0))
            dep.append(-Real(random_float64(4e-3, 1e-2)))
        var got = 0
        for i in spread4(pts, dep, Vec3(0, -1, 0, 0)).items():
            got += Int(i < low)
        lost += Int(got < low)
    s.eqi(lost, 0, "600 rings of corners that do not touch around two or three that do: those are all picked")

    # one of the three on the line between the others, and lower than that line
    lost = 0
    for k in range(300):
        var ring = 4 + k % 9
        var turn = random_float64(0, 6.28)
        var out = Vec3(Real(cos(turn)), 0, Real(sin(turn)), 0) * 0.3
        var d0 = random_float64(0.02, 0.06)
        var d1 = random_float64(0, 0.01)
        var at = random_float64(0.2, 0.8)
        var pts: List[Vec3] = [-out, out, out * Real(2 * at - 1)]
        var dep: List[Real] = [Real(d0), Real(d1), Real(d0 + (d1 - d0) * at + random_float64(0.2, 0.9) * (d0 - d1) * at)]
        for q in range(ring):
            var t = (Float64(q) + random_float64(0, 0.8)) * 6.2831853 / Float64(ring)
            pts.append(Vec3(Real(cos(t)), 0, Real(sin(t)) * 0.6, 0))
            dep.append(-Real(random_float64(4e-3, 1e-2)))
        var got = 0
        for i in spread4(pts, dep, Vec3(0, -1, 0, 0)).items():
            got += Int(i < 3)
        lost += Int(got < 3)
    s.eqi(lost, 0, "300 of them around three that do, one of these below the line between the others: all three are picked")

    # one of the three hangs a little above the floor, by up to 5e-5 of the ring's radius
    lost = 0
    for k in range(600):
        var ring = 4 + k % 9
        var turn = random_float64(0, 6.28)
        var pts = List[Vec3]()
        var dep = List[Real]()
        for q in range(3):
            var t = turn + (Float64(q) + random_float64(0, 0.6)) * 2.0943951
            var r = random_float64(0.05, 0.3)
            pts.append(Vec3(Real(cos(t) * r), 0, Real(sin(t) * r), 0))
            dep.append(Real(random_float64(0, 2e-4)) if q < 2 else -Real(random_float64(1e-7, 5e-5)))
        for q in range(ring):
            var t = (Float64(q) + random_float64(0, 0.8)) * 6.2831853 / Float64(ring)
            pts.append(Vec3(Real(cos(t)), 0, Real(sin(t)) * 0.6, 0))
            dep.append(-Real(random_float64(4e-3, 1e-2)))
        var got = 0
        for i in spread4(pts, dep, Vec3(0, -1, 0, 0)).items():
            got += Int(i < 3)
        lost += Int(got < 3)
    s.eqi(lost, 0, "600 of them around three, one of these up to 0.05 mm above the floor: all three are picked")


def _all_in_a_line(mut s: Suite):
    """Points in a line, as on the edge of a hull across many seams, up to 0.1 um beside it. Four of them hold the
    others up: the depths at the rest lie above the lines between these. The four are picked, whichever of the lines
    between the points picked so far a point is measured from."""
    var lost = 0
    for k in range(3000):
        var turn = random_float64(0, 6.28)
        var along = Vec3(Real(cos(turn)), 0, Real(sin(turn)), 0)
        var beside = Vec3(-along[2], 0, along[0], 0) * [Real(0), Real(1e-8), Real(1e-7)][k % 3]
        var x: List[Float64] = [-1, random_float64(-0.7, -0.15), random_float64(0.15, 0.7), 1]
        var bend = random_float64(0.01, 0.05)
        var lean = random_float64(-0.03, 0.03)
        var pts = List[Vec3]()
        var dep = List[Real]()
        for q in range(4):
            pts.append(along * Real(x[q]) + beside * Real(random_float64(-1, 1)))
            dep.append(Real(0.1 + lean * x[q] - bend * x[q] * x[q]))
        for _ in range(1 + k % 5):  # above the lines between them
            var q = k // 3 % 3
            var t = random_float64(0.1, 0.9)
            pts.append(along * Real(x[q] + (x[q + 1] - x[q]) * t) + beside * Real(random_float64(-1, 1)))
            dep.append(dep[q] + (dep[q + 1] - dep[q]) * Real(t) - Real(random_float64(1e-3, 5e-3)))
        var got = 0
        for i in spread4(pts, dep, Vec3(0, -1, 0, 0)).items():
            got += Int(i < 4)
        lost += Int(got < 4)
    s.eqi(lost, 0, "3000 rows of points in a line: the four that hold up the others are picked")


def _the_lower_edge_lands(mut s: Suite):
    """A box leaning by 10 to 45 degrees comes down so fast that all six
    corners on its under side would be below the floor at the end of the step.
    It lands on its lower edge, so both ends of that have a contact. The area
    alone took the four outer corners, up to 14 cm higher, and one end: a 0.2 m
    cube at 50 m/s went 57 to 76 mm into the floor with the other."""
    var lost = 0
    for _ in range(600):
        var h = Vec3(Real(random_float64(0.05, 0.3)), Real(random_float64(0.05, 0.3)), Real(random_float64(0.05, 0.3)), 0)
        var lean = Quat.from_axis_angle(Vec3(0, 0, 1, 0), Real(random_float64(0.17453293, 0.78539816)))
        var q = (Quat.from_axis_angle(Vec3(1, 0, 0, 0), Real(random_float64(-0.05, 0.05))) * lean).normalized()
        var pts = List[Vec3]()
        for k in range(8):
            pts.append(q.rotate(Vec3(h[0] if k & 1 else -h[0], h[1] if k & 2 else -h[1], h[2] if k & 4 else -h[2], 0)))
        var low = Real.max
        var high = Real.min
        for p in pts:
            low = min(low, p[1])
            high = max(high, p[1])
        var n = Vec3(0, -1, 0, 0)
        var fall = (high - low) * Real(random_float64(1, 5))
        var under = List[Vec3]()
        var dep = List[Real]()
        var edge = List[Vec3]()
        for k in range(8):
            if k & 3 == 1 or k & 3 == 2 or k & 3 == 0:  # all but the upper edge
                under.append(pts[k])
                dep.append(low - pts[k][1] - Real(0.01))
            if k & 3 == 0:
                edge.append(pts[k])
        var move = Approach(StepMotion(Vec3(0, 0, 0, 0), Vec3(0, -fall, 0, 0), Vec3(0, 0, 0, 0)))
        var got = 0
        for i in spread4(under, dep, n, move).items():
            got += Int(length(under[i] - edge[0]) == 0 or length(under[i] - edge[1]) == 0)
        lost += Int(got < 2)
    s.eqi(lost, 0, "600 boxes that come down on an edge, all of their under side within the step: both ends of the edge are picked")

    # The edge is level, and its ends are as deep but for rounding. Each end
    # adds as much area to three points at the other end as the corners beside
    # it, 14 cm higher, which took its place in one order of the points out of
    # fourteen: a cube at 50 m/s went 15 mm into a height field on that side.
    # With FMA one in 900 lost it another way: the corners at one end are in a
    # line, and by rounding the other end was within that "triangle".
    lost = 0
    for k in range(20000):
        var h = Vec3(Real(random_float64(0.05, 0.3)), Real(random_float64(0.05, 0.3)), Real(random_float64(0.05, 0.3)), 0)
        if k % 2 == 0:
            h[1] = h[0]
        var lean = 0.78539816 if k % 4 < 2 else random_float64(0.17453293, 1.3962634)
        var turn = random_float64(0, 6.2831853) if k % 8 < 4 else 0.0
        var c = Vec3(Real(cos(lean)), Real(sin(lean)), 0, 0)
        var along = Vec3(Real(cos(turn)), 0, Real(sin(turn)), 0)
        var pts = List[Vec3]()
        var up = List[Real]()
        for q in range(8):
            var x = h[0] if q & 1 else -h[0]
            var y = h[1] if q & 2 else -h[1]
            var z = h[2] if q & 4 else -h[2]
            var side = x * c[0] - y * c[1]
            pts.append(Vec3(side * along[0] - z * along[2], 0, side * along[2] + z * along[0], 0))
            up.append(x * c[1] + y * c[0] + Real(random_float64(-3e-8, 3e-8)))
        var under = List[Vec3]()
        var dep = List[Real]()
        for q in range(8):
            if q & 3 != 3:  # all but the upper edge
                under.append(pts[q])
                dep.append(up[0] - up[q] - Real(0.01))
        for i in range(len(under) - 1, 0, -1):  # in any order
            var j = Int(random_float64(0, Float64(i + 1)))
            if j != i:
                under.swap_elements(i, j)
                dep.swap_elements(i, j)
        var move = Approach(StepMotion(Vec3(0, 0, 0, 0), Vec3(0, -1.5, 0, 0), Vec3(0, 0, 0, 0)))
        var got = 0
        for i in spread4(under, dep, Vec3(0, -1, 0, 0), move).items():
            got += Int(length(under[i] - pts[0]) == 0 or length(under[i] - pts[4]) == 0)
        lost += Int(got < 2)
    s.eqi(lost, 0, "20000 of them on a level edge, their corners in any order: both ends of the edge are picked")


def _as64(v: Vec3) -> SIMD[DType.float64, 4]:
    return v.cast[DType.float64]()


def _cross64(a: SIMD[DType.float64, 4], b: SIMD[DType.float64, 4]) -> SIMD[DType.float64, 4]:
    return SIMD[DType.float64, 4](a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0], 0)


def _turned64(rot: Vec3, t: Float64, d: SIMD[DType.float64, 4]) -> SIMD[DType.float64, 4]:
    """`d` turned by `t` times the rotation vector `rot`, with a quaternion."""
    var r = _as64(rot)
    var a = sqrt((r * r).reduce_add())
    if a == 0:
        return d
    var u = r / a * sin(a * t / 2)
    return d + 2 * cos(a * t / 2) * _cross64(u, d) + 2 * _cross64(u, _cross64(u, d))


def _seen64(own: StepMotion, other: StepMotion, p: Vec3, t: Float64) -> SIMD[DType.float64, 4]:
    """Where the point `p` of the body that moves by `own` is after `t` of the
    step, for one who moves with the body of `other`."""
    var at = _as64(own.at)
    var from_ = _as64(other.at)
    var world = at + _as64(own.disp) * t + _turned64(own.rot, t, _as64(p) - at)
    return from_ + _turned64(other.rot, -t, world - from_ - _as64(other.disp) * t)


def _each_about_its_own_centre(mut s: Suite):
    """How one body moves for another when both move and turn, wherever their
    centres are: against the same worked out in Float64 with quaternions."""

    def u() -> Real:
        return Real(random_float64(-1, 1))

    seed(84)
    var place = 0.0
    var back = 0.0
    var rate = 0.0
    var bound = 0.0
    var lands = 0
    var wrong = 0
    for k in range(3000):
        var own = StepMotion(Vec3(u(), u(), u(), 0) * 30, Vec3(u(), u(), u(), 0), Vec3(u(), u(), u(), 0) * 1.5)
        var other = StepMotion(Vec3(u(), u(), u(), 0) * 30, Vec3(u(), u(), u(), 0), Vec3(u(), u(), u(), 0) * 1.5)
        if k % 3 == 0:
            other.rot = Vec3(0, 0, 0, 0)  # a floor
        elif k % 3 == 1:
            own.rot = Vec3(0, 0, 0, 0)
        var way = Approach(own, other)
        var p = own.at + Vec3(u(), u(), u(), 0)
        var t = Real(random_float64(0, 1))
        var got = way.after(p, t)
        place = max(place, Float64(abs(_as64(got) - _seen64(own, other, p, Float64(t))).reduce_max()))
        back = max(back, Float64(length(way.reversed().after(got, t) - p)))
        var n = Vec3(u(), u(), u(), 0)
        n = n / length(n)
        var speed = ((_seen64(own, other, p, 1e-4) - _seen64(own, other, p, -1e-4)) * _as64(n)).reduce_add() / 2e-4
        rate = max(rate, abs(Float64(way.depth(p, 0.25, n)) - 0.25 - max(speed, 0)))
        # no point within 1.5 m of the centre goes faster along `n`, one goes as fast
        var c = cross(n, own.rot)
        if length(c) > 0:
            c = c / length(c)
        var most = own.closing(n, 1.5)
        bound = max(bound, Float64(abs(most - dot(own.goes(own.at + c * 1.5), n))))
        wrong += Int(dot(own.goes(own.at + Vec3(u(), u(), u(), 0) * 0.8), n) > most)
        # it lands on a plane if it is past it when the step ends
        var gap = Real(random_float64(-0.2, 2))
        var level = dot(p, n) - gap
        var end = (_seen64(own, other, p, 1) * _as64(n)).reduce_add() - Float64(level)
        var there = way.lands(p, n, level)
        if abs(end) > 1e-4:
            wrong += Int(Bool(there) != (end < 0 or gap <= 0))
        if there and gap > 0:
            lands += 1
            var off = Float64(abs(dot(there.value(), n) - level))
            wrong += Int(off > 1.1e-3 * (Float64(gap) - end) + 2e-5)
    print("  two that move and turn: place off by", place, "| and back", back, "| speed", rate, "| bound", bound, "| landings", lands, "wrong", wrong)
    s.check(place < 5e-5 and back < 5e-5, "a point of one is where the other sees it, 30 m from the origin (0.05 mm)")
    s.check(rate < 1e-4 and bound < 1e-5, "...it moves as fast as they do together, and no point faster than the bound")
    s.check(lands > 300 and wrong == 0, "...and lands on the planes that it reaches, to a thousandth of its way")


def _flat_on_a_larger_one(mut s: Suite):
    """Two boxes face to face: the contact points are the corners of the
    smaller face, whichever of the two comes first. With the smaller one as
    the first body they were points of the larger face up to half the margin
    beside it, and a 0.2 m cube that landed flat at 50 m/s went 12 cm through
    the floor when it had been added before it. On a floor of 1000 m the axes
    that should be level are off by a millimetre at its end, and a crossing of
    two edges, up to 500 m away, could look like the shorter way out."""
    for size in [Float64(20), 200, 2000]:
        _flat_on(s, size)


def _flat_on(mut s: Suite, size: Float64):
    var far = Real(0)
    var few = 0
    for _ in range(4000):
        var a = Vec3(Real(random_float64(0.05, 0.5)), Real(random_float64(0.02, 0.5)), Real(random_float64(0.05, 0.5)), 0)
        var round = sqrt(a[0] * a[0] + a[2] * a[2])  # it fits on the larger one turned by any angle
        var b = Vec3(
            round * Real(random_float64(size / 20, size)), Real(random_float64(0.02, 5)), round * Real(random_float64(size / 20, size)), 0
        )
        var turn = Quat.from_axis_angle(Vec3(0, 1, 0, 0), Real(random_float64(0, 6.28)))
        var all = Quat.from_axis_angle(
            Vec3(Real(random_float64(-1, 1)), Real(random_float64(-1, 1)), Real(random_float64(-1, 1)), 0), Real(random_float64(0, 3))
        ).normalized()
        # the thinnest margin still holds points: less than 4e-6 of the larger one's thickness counts as none
        var spec = Real(random_float64(1e-3, 0.5))
        var gap = spec * Real(random_float64(-0.1, 1.9))
        var away = all.rotate(Vec3(0, a[1] + b[1] + gap, 0, 0))
        var qa = (all * turn).normalized()
        for first in [False, True]:
            var none = Vec3(0, 0, 0, 0)
            var m = box_box_manifold(away, _axes(qa), a, none, _axes(all), b, spec) if first else box_box_manifold(
                none, _axes(all), b, away, _axes(qa), a, spec
            )
            few += Int(m.count != 4)
            for k in range(m.count):
                var near = Real.max
                for sx in [Real(-1), 1]:
                    for sz in [Real(-1), 1]:
                        var c = away + qa.rotate(Vec3(sx * a[0], -a[1], sz * a[2], 0))
                        near = min(near, length(c - m.points[k]))
                far = max(far, near / length(a))
    var what = " up to " + String(Int(size)) + " times its size"
    s.eqi(few, 0, "4000 boxes flat on one" + what + ", either of them first: 4 points")
    s.check(far < 1e-2, "each of them a corner of the smaller box, on one" + what)
    print("   flat on a box", what, ": the farthest point from a corner", far, "of the smaller one's size")


def main() raises:
    var s = Suite("manifold")

    # 2D — same scene as test_narrowphase's AABB case, so parity is direct.
    var mn = AABBManifoldNarrowPhase[2]()
    _ = mn.add(AABB2(Vec2(0, 0), Vec2(2, 2)))  # 0
    _ = mn.add(AABB2(Vec2(1.5, 0), Vec2(3.5, 2)))  # 1 overlaps by 0.5 in x
    _ = mn.add(AABB2(Vec2(10, 10), Vec2(11, 11)))  # 2 far
    var an = AABBNarrowPhase[2]()
    _ = an.add(AABB2(Vec2(0, 0), Vec2(2, 2)))
    _ = an.add(AABB2(Vec2(1.5, 0), Vec2(3.5, 2)))
    _ = an.add(AABB2(Vec2(10, 10), Vec2(11, 11)))

    var m = mn.test_manifold(0, 1)
    var c = an.test(0, 1)
    s.check(m.hit, "2d hit")
    s.check(m.count == 2, "2d manifold has 2 points")
    # Parity with the single-point path via summary().
    s.almost(Float64(m.summary().depth), Float64(c.depth), "2d depth parity")
    s.check(
        m.normal[0] == c.normal[0] and m.normal[1] == c.normal[1],
        "2d normal parity",
    )
    # Points lie in the overlap region x in [1.5,2], y in [0,2],
    # on the contact plane x = 1.75.
    for i in range(m.count):
        s.almost(Float64(m.points[i][0]), 1.75, "2d point on contact plane")
        s.check(
            m.points[i][1] >= 0 and m.points[i][1] <= 2, "2d point in overlap"
        )
        s.almost(Float64(m.depths[i]), 0.5, "2d per-point depth")
    s.check(m.points[0][1] != m.points[1][1], "2d points distinct")
    s.check(not mn.test_manifold(0, 2).hit, "2d far miss")
    s.check(mn.test_manifold(0, 2).count == 0, "2d miss has no points")

    # 3D — box resting on a ground box: contact axis y, 4 corner points.
    var mn3 = AABBManifoldNarrowPhase[3]()
    _ = mn3.add(AABB3(Vec3(0, 0, 0, 0), Vec3(2, 2, 2, 0)))  # 0 ground
    _ = mn3.add(AABB3(Vec3(0.25, 1.9, 0.25, 0), Vec3(1.75, 3.9, 1.75, 0)))  # 1 on top
    var an3 = AABBNarrowPhase[3]()
    _ = an3.add(AABB3(Vec3(0, 0, 0, 0), Vec3(2, 2, 2, 0)))
    _ = an3.add(AABB3(Vec3(0.25, 1.9, 0.25, 0), Vec3(1.75, 3.9, 1.75, 0)))

    var m3 = mn3.test_manifold(0, 1)
    var c3 = an3.test(0, 1)
    s.check(m3.hit, "3d hit")
    s.check(m3.count == 4, "3d manifold has 4 points")
    s.almost(Float64(m3.summary().depth), Float64(c3.depth), "3d depth parity")
    s.check(m3.normal[1] == c3.normal[1], "3d normal parity (+y)")
    # Points are the 4 corners of overlap rect x,z in [0.25,1.75], y = 1.95.
    var seen_x_lo = False
    var seen_x_hi = False
    for i in range(m3.count):
        s.almost(Float64(m3.points[i][1]), 1.95, "3d point on contact plane")
        s.check(
            m3.points[i][0] >= 0.25 and m3.points[i][0] <= 1.75,
            "3d point in overlap x",
        )
        s.check(
            m3.points[i][2] >= 0.25 and m3.points[i][2] <= 1.75,
            "3d point in overlap z",
        )
        s.almost(Float64(m3.depths[i]), 0.1, "3d per-point depth")
        if m3.points[i][0] < 1.0:
            seen_x_lo = True
        else:
            seen_x_hi = True
    s.check(seen_x_lo and seen_x_hi, "3d corners span the overlap rect")

    # SAT clipping manifold — face-face squares -> 2 points on the incident face.
    var sm = SATManifoldNarrowPhase()
    _ = sm.add(Polygon.box(0, 0, 1, 1))  # 0
    _ = sm.add(Polygon.box(1.5, 0, 1, 1))  # 1 overlap 0.5 in x
    _ = sm.add(Polygon.box(5, 0, 1, 1))  # 2 far
    var ms = sm.test_manifold(0, 1)
    var cs = sat_collide(Polygon.box(0, 0, 1, 1), Polygon.box(1.5, 0, 1, 1))
    s.check(ms.hit, "sat hit")
    s.check(ms.count == 2, "sat face-face -> 2 points")
    s.almost(Float64(ms.summary().depth), Float64(cs.depth), "sat depth parity")
    s.check(
        ms.normal[0] == cs.normal[0] and ms.normal[1] == cs.normal[1],
        "sat normal parity",
    )
    for i in range(ms.count):
        s.almost(Float64(ms.points[i][0]), 0.5, "sat point on incident face")
        s.check(
            ms.points[i][1] >= -1 and ms.points[i][1] <= 1,
            "sat point in overlap band",
        )
        s.almost(Float64(ms.depths[i]), 0.5, "sat per-point depth")
    s.check(ms.points[0][1] != ms.points[1][1], "sat points distinct")
    s.check(not sm.test_manifold(0, 2).hit, "sat far miss")

    # OBB clipping manifold — 45-degree diamond corner into a face -> 1 point.
    var square = OBB(Vec2(0, 0), Vec2(1, 1), 0)
    var diamond = OBB(Vec2(1.5, 0), Vec2(1, 1), 0.7853981633974483)
    var om = OBBManifoldNarrowPhase()
    _ = om.add(square)
    _ = om.add(diamond)
    var mo = om.test_manifold(0, 1)
    var co = obb_collide(square, diamond)
    s.check(mo.hit, "obb hit")
    s.check(mo.count == 1, "obb corner-face -> 1 point")
    s.almost(Float64(mo.summary().depth), Float64(co.depth), "obb depth parity")
    s.check(mo.normal[0] == co.normal[0], "obb normal parity (+x)")
    # The single point is the diamond's leftmost corner (1.5 - sqrt(2), 0).
    s.almost(
        Float64(mo.points[0][0]), 0.08578643762690485, "obb corner x", 1e-3
    )
    s.almost(Float64(mo.points[0][1]), 0.0, "obb corner y", 1e-3)
    s.almost(
        Float64(mo.depths[0]), Float64(co.depth), "obb per-point depth", 1e-3
    )

    # 3D EPA — cubes overlapping by 0.5 in x (was boolean-only / zero depth).
    var ge = gjk_collide[3](_cube(0, 0, 0, 1), _cube(1.5, 0, 0, 1))
    s.check(ge.hit, "epa3 hit")
    s.almost(Float64(ge.depth), 0.5, "epa3 nonzero depth (axis parity)", 1e-3)
    s.almost(Float64(ge.normal[0]), 1.0, "epa3 normal +x", 1e-3)

    # Witness points: deepest point of A on x=1, of B on x=0.5, and
    # point_a - point_b == normal * depth.
    var w = epa_witness3(_cube(0, 0, 0, 1), _cube(1.5, 0, 0, 1))
    s.check(w.hit, "witness hit")
    s.almost(Float64(w.point_a[0]), 1.0, "witness a on face x=1", 1e-3)
    s.almost(Float64(w.point_b[0]), 0.5, "witness b on face x=0.5", 1e-3)
    for k in range(3):
        s.almost(
            Float64(w.point_a[k] - w.point_b[k]),
            Float64(w.normal[k] * w.depth),
            "witness offset = normal*depth",
            1e-3,
        )
    s.check(not epa_witness3(_cube(0, 0, 0, 1), _cube(5, 0, 0, 1)).hit, "witness miss")

    # Deep penetration: offset (0.25, 0.1, 0) -> min axis x, depth 1.75.
    var wd = epa_witness3(_cube(0, 0, 0, 1), _cube(0.25, 0.1, 0, 1))
    s.check(wd.hit, "deep hit")
    s.almost(Float64(wd.depth), 1.75, "deep depth 1.75", 1e-3)
    s.almost(Float64(abs(wd.normal[0])), 1.0, "deep normal +-x", 1e-3)

    # GJK manifold seam: one witness-midpoint contact.
    var gm = GjkManifoldNarrowPhase()
    _ = gm.add(_cube(0, 0, 0, 1))
    _ = gm.add(_cube(1.5, 0, 0, 1))
    _ = gm.add(_cube(5, 0, 0, 1))
    var mg = gm.test_manifold(0, 1)
    s.check(mg.hit, "gjk manifold hit")
    s.check(mg.count == 1, "gjk manifold 1 witness point")
    s.almost(Float64(mg.points[0][0]), 0.75, "gjk manifold point at midpoint", 1e-3)
    s.almost(Float64(mg.summary().depth), Float64(ge.depth), "gjk manifold depth parity", 1e-3)
    s.check(not gm.test_manifold(0, 2).hit, "gjk manifold far miss")

    # Rotated box-box manifold: axis-aligned parity with the AABB path.
    var idax = Axes3(fill=Vec3(0, 0, 0, 0))
    idax[0] = Vec3(1, 0, 0, 0)
    idax[1] = Vec3(0, 1, 0, 0)
    idax[2] = Vec3(0, 0, 1, 0)
    var bb = box_box_manifold(
        Vec3(1, 1, 1, 0), idax, Vec3(1, 1, 1, 0),
        Vec3(1, 2.9, 1, 0), idax, Vec3(0.75, 1, 0.75, 0),
    )
    s.check(bb.hit, "bb hit")
    s.check(bb.count == 4, "bb axis-aligned -> 4 points")
    s.check(bb.normal[1] == 1, "bb normal +y (parity with AABB path)")
    for i in range(bb.count):
        s.almost(Float64(bb.depths[i]), 0.1, "bb per-point depth", 1e-4)
        s.almost(Float64(bb.points[i][1]), 1.9, "bb point on incident face", 1e-4)
        s.check(
            bb.points[i][0] >= 0.25 and bb.points[i][0] <= 1.75,
            "bb point in overlap x",
        )
    s.check(not box_box_manifold(
        Vec3(0, 0, 0, 0), idax, Vec3(1, 1, 1, 0),
        Vec3(5, 0, 0, 0), idax, Vec3(1, 1, 1, 0),
    ).hit, "bb far miss")

    # Tilted box on the ground: the manifold must be depth-ASYMMETRIC — the
    # dipped edge is deeper, which is what gives the solver a restoring torque.
    var th = Float32(0.05)
    var tax = Axes3(fill=Vec3(0, 0, 0, 0))
    tax[0] = Vec3(cos(th), sin(th), 0, 0)
    tax[1] = Vec3(-sin(th), cos(th), 0, 0)
    tax[2] = Vec3(0, 0, 1, 0)
    var tb = box_box_manifold(
        Vec3(0, -1, 0, 0), idax, Vec3(10, 1, 10, 0),
        Vec3(0, 0.245, 0, 0), tax, Vec3(0.25, 0.25, 0.25, 0),
    )
    s.check(tb.hit, "tilted bb hit")
    s.check(tb.count >= 2, "tilted bb has a patch")
    s.check(tb.normal[1] == 1, "tilted bb normal from ground face")
    # The kept contacts are the DIPPED edge: the patch centroid is displaced
    # from the box centre (x=0), so the normal impulses restore the tilt.
    var cx = Float64(0)
    for i in range(tb.count):
        cx += Float64(tb.points[i][0])
    cx /= Float64(tb.count)
    s.check(cx < -0.1, "tilted bb patch offset to the dipped edge (restoring)")

    # Speculative margin (`spec`, ROADMAP 17.19, 2026-11-25): between two
    # faces the depths are those of boxes grown by `spec`, the points stay on
    # the real incident face. A 0.1 m box 0.68 m in front of a 2 x 2 m wall face, spec
    # 0.427 (the 50 m/s bullet of test_ccd6): inflating the extents had put
    # the four points at y, z = +-0.527.
    var sp = Real(0.42666665)
    var wb = box_box_manifold(
        Vec3(0, 0, 0, 0), idax, Vec3(0.05, 2, 2, 0),
        Vec3(-0.83333325, 0, 0, 0), idax, Vec3(0.1, 0.1, 0.1, 0), sp,
    )
    var wi = box_box_manifold(
        Vec3(0, 0, 0, 0), idax, Vec3(0.05 + sp, 2 + sp, 2 + sp, 0),
        Vec3(-0.83333325, 0, 0, 0), idax, Vec3(0.1 + sp, 0.1 + sp, 0.1 + sp, 0),
    )
    s.check(wb.hit and wi.hit, "spec bb hit, like the inflated boxes")
    s.check(wb.count == 4, "spec bb 4 points")
    s.check(wb.normal[0] == wi.normal[0], "spec bb normal = inflated normal")
    for i in range(wb.count):
        s.almost(Float64(wb.points[i][0]), -0.73333325, "spec bb point on the real face", 1e-5)
        s.check(abs(wb.points[i][1]) <= 0.1 + 1e-6 and abs(wb.points[i][2]) <= 0.1 + 1e-6,
            "spec bb point inside the real face")
        s.almost(Float64(wb.depths[i]), Float64(wi.depths[i]), "spec bb depth = inflated depth", 1e-5)
    s.check(not box_box_manifold(
        Vec3(0, 0, 0, 0), idax, Vec3(1, 1, 1, 0),
        Vec3(5, 0, 0, 0), idax, Vec3(1, 1, 1, 0), 0.4,
    ).hit, "spec bb miss beyond the margin")
    var zb = box_box_manifold(
        Vec3(1, 1, 1, 0), idax, Vec3(1, 1, 1, 0),
        Vec3(1, 2.9, 1, 0), idax, Vec3(0.75, 1, 0.75, 0), 0,
    )
    var same = zb.count == bb.count
    for i in range(min(zb.count, bb.count)):
        same = same and zb.depths[i] == bb.depths[i] and zb.points[i][0] == bb.points[i][0]
    s.check(same, "spec 0 is bit-identical to no spec")

    # Edge on edge (#325): the one contact point lies where the two edges
    # cross. Two beams, 4 m long, each turned 45 degrees about its length so
    # an edge is up, the upper one moved sideways along both lengths.
    var qa = Quat.from_axis_angle(Vec3(1, 0, 0, 0), 0.78539816)
    var qb = (Quat.from_axis_angle(Vec3(0, 1, 0, 0), 1.57079633) * qa).normalized()
    var beam = Vec3(2, 0.1, 0.1, 0)
    var up = Real(0.2828427) - 0.002
    for k in range(7):
        var x = Real(0.3) * Real(k)
        var eb = box_box_manifold(
            Vec3(0, 0, 0, 0), _axes(qa), beam, Vec3(x, up, -0.5 * x, 0), _axes(qb), beam,
        )
        s.check(eb.hit and eb.count == 1 and eb.normal[1] > 0.9999, "crossed beams: one point, normal up")
        s.almost(Float64(eb.points[0][0]), Float64(x), "crossed beams: point at the crossing (x)", 1e-4)
        s.almost(Float64(eb.points[0][1]), Float64(up * 0.5), "crossed beams: point between the edges (y)", 1e-4)
        s.almost(Float64(eb.points[0][2]), 0, "crossed beams: point at the crossing (z)", 1e-4)
        s.almost(Float64(eb.depths[0]), 0.002, "crossed beams: depth", 1e-5)

    # With a speculative margin the depth is the real one plus the margin,
    # also between two edges: 5 mm apart, 2 cm of margin. Two boxes grown by
    # 1 cm each have their edges 1.41 cm further out, not 1 cm.
    for gap in [Real(0.005), Real(-0.002)]:
        var sb = box_box_manifold(
            Vec3(0, 0, 0, 0), _axes(qa), beam, Vec3(0.3, 0.2828427 + gap, 0, 0), _axes(qb), beam, 0.01,
        )
        s.check(sb.hit and sb.count == 1 and sb.normal[1] > 0.9999, "crossed beams with a margin: one point, normal up")
        s.almost(Float64(sb.depths[0]), 0.02 - Float64(gap), "crossed beams with a margin: real depth + margin", 1e-5)
    s.check(not box_box_manifold(
        Vec3(0, 0, 0, 0), _axes(qa), beam, Vec3(0.3, 0.2828427 + 0.021, 0, 0), _axes(qb), beam, 0.01,
    ).hit, "crossed beams further apart than the margin: no contact")

    # The same for random boxes: whenever the normal is that of an edge pair,
    # the point is halfway between the closest points of those two edges.
    seed(325)
    var pairs = 0
    var worst = Float64(0)
    var tries = 0
    while pairs < 1000 and tries < 200000:
        tries += 1
        var r = Array[Float64, 14](fill=0)
        for i in range(14):
            r[i] = random_float64(-1, 1)
        var q1 = Quat(Real(r[0]), Real(r[1]), Real(r[2]), Real(r[3]))
        var q2 = Quat(Real(r[4]), Real(r[5]), Real(r[6]), Real(r[7]))
        if q1.x * q1.x + q1.y * q1.y + q1.z * q1.z + q1.w * q1.w < 0.01 or q2.x * q2.x + q2.y * q2.y + q2.z * q2.z + q2.w * q2.w < 0.01:
            continue
        var a1 = _axes(q1.normalized())
        var a2 = _axes(q2.normalized())
        var h1 = Vec3(0.55 + 0.45 * Real(r[8]), 0.55 + 0.45 * Real(r[9]), 0.4, 0)
        var h2 = Vec3(0.3, 0.55 + 0.45 * Real(r[10]), 0.6, 0)
        var c2 = Vec3(Real(r[11]), Real(r[12]), Real(r[13]), 0) * 1.6
        var m = box_box_manifold(Vec3(0, 0, 0, 0), a1, h1, c2, a2, h2)
        if not m.hit or m.count != 1:
            continue
        # which edge pair has this normal (a corner on a face has one point
        # as well, with that face's normal)
        var face = False
        for i in range(3):
            face = face or abs(dot(a1[i], m.normal)) > 0.9999 or abs(dot(a2[i], m.normal)) > 0.9999
        if face:
            continue
        var ja = -1
        var jb = -1
        for i in range(3):
            for j in range(3):
                var l = cross(a1[i], a2[j])
                var ll = dot(l, l)
                if ll > 0.03 and abs(dot(l, m.normal)) > 0.99999 * sqrt(ll):
                    ja = i
                    jb = j
        if ja < 0:
            continue
        var e1 = _edge_along(Vec3(0, 0, 0, 0), a1, h1, ja, m.normal)
        var e2 = _edge_along(c2, a2, h2, jb, -m.normal)
        var off = m.points[0] - _closest_by_search(e1, e2)
        worst = max(worst, sqrt(Float64(dot(off, off))))
        pairs += 1
    s.eqi(pairs, 1000, "random boxes: 1000 edge contacts found")
    s.check(worst < 1e-4, "random boxes: every edge contact is halfway between the two edges' closest points")
    if worst >= 1e-4:
        print("  worst distance of an edge contact from the closest points:", worst, "m")

    _between_takes_no_place(s)
    _the_deepest_stays(s)
    _those_that_touch_come_first(s)
    _all_in_a_line(s)
    _the_lower_edge_lands(s)
    _each_about_its_own_centre(s)
    _flat_on_a_larger_one(s)

    s.finish()
