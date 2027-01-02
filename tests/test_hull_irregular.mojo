# tier: integration
"""Irregular hulls in the production solver (ROADMAP 17.5 groundwork).

Fracture fragments are convex hulls of arbitrary shape, and until now only
boxes and a regular tetrahedron had ever been dropped on a floor. Irregular
hulls sank through it. The cause was the speculative margin, which inflated
a hull by pushing each vertex out along its own octant, which keeps a BOX's
faces flat but bends every other hull's, so only one vertex of a sloped face
still counted as lying on it; the contact patch collapsed to a single point that
hopped from frame to frame and the hull rocked and sank. Hulls are no longer
inflated: `hull_manifold` takes the margin and produces the speculative contact
(negative depth) itself.

  ordinary     a right triangular prism dropped apex-down topples onto a face
               and rests; a prism of 32 sides stands on its end.
  integration  cubes whose corners were moved at random (no side is exactly
               flat) and hulls of points on a ball, 64 of each: every one comes
               to rest on the floor, none of its corners in it, and falls
               asleep; on a box, a hull and a mesh. So do 331 hulls of 5 to
               32 points on a stretched ball: those of 3000 that one of nine
               trial versions of the contact choice kept awake or let through;
               also on a grid of 10 cm squares, without CCD, and with their
               own mass and inertia (`add_compound`).
  TURNING      hulls that land turning by up to 0.7 rad in a step do not go
               through the floor, 20 m from its centre no more than at it.
  extreme      speculative contact at the manifold level: hulls a gap apart
               produce a contact with negative depth only inside the margin and
               only along a face axis; margin 0 is exactly the old behaviour.
"""

from geometry.trig import cos, sin
from harness.runner import Suite
from geometry.vec import Real, Vec3, normalize
from geometry.quat import Quat
from geometry.polytope import convex_hull
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6
from collision.collider_set import CompoundSpec
from collision.hull import HullShape, hull_manifold

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)


def _lowest(sc: ContactScene6[QuatBody6], b: Int, v: List[Real]) -> Float64:
    var wl = 1e9
    for i in range(len(v) // 3):
        var w = sc.bset.bodies[b].act(Vec3(v[3 * i], v[3 * i + 1], v[3 * i + 2], 0))
        wl = min(wl, Float64(w[1]))
    return wl


def _floor(mut sc: ContactScene6[QuatBody6], floor: String, off: Real = 0) raises:
    """A floor whose top is y = 0: 60 x 60 m, or a 2 x 2 m sheet of 10 cm
    squares around x = `off`."""
    var under = QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 30, 1, 30))
    if floor == "mesh":
        _ = sc.add_trimesh(under^, [-30, 0, -30, 30, 0, -30, 30, 0, 30, -30, 0, 30], [0, 2, 1, 0, 3, 2])
    elif floor == "grid":
        var v = List[Real]()
        var tri = List[Int]()
        for z in range(21):
            for x in range(21):
                v.append(Real(x) * Real(0.1) - 1 + off)
                v.append(0)
                v.append(Real(z) * Real(0.1) - 1)
        for z in range(20):
            for x in range(20):
                var o = z * 21 + x
                for k in [o, o + 22, o + 1, o, o + 21, o + 22]:
                    tri.append(k)
        _ = sc.add_trimesh(under^, v, tri)
    elif floor == "hull":
        var slab = List[Real]()
        for k in range(8):
            slab.append(Real(30 if k & 1 == 1 else -30))
            slab.append(Real(1 if k & 2 == 2 else -1))
            slab.append(Real(30 if k & 4 == 4 else -30))
        _ = sc.add_hull(under^, slab^, True)
    else:
        _ = sc.add(under^, Vec3(30, 1, 30, 0), True)


def _drop(v: List[Real], y0: Real, frames: Int, floor: String = "box") raises -> List[Float64]:
    """Drop a hull on a floor whose top is y = 0; [lowest world vertex y, step at which it fell asleep or -1, |up.y|]."""
    var sc = ContactScene6[QuatBody6]()
    _floor(sc, floor)
    var b = sc.add_hull(
        QuatBody6.at_rest(Vec3(0, y0, 0, 0), Inertia3.box(5, 0.25, 0.25, 0.25)), v.copy(), False
    ).index()
    var asleep = -1
    for k in range(frames):
        sc.step_soft(DT, G)
        if sc.bset.sleeping[b]:
            asleep = k
            break
    var up = sc.bset.bodies[b].q.rotate(Vec3(0, 1, 0, 0))
    return [_lowest(sc, b, v), Float64(asleep), Float64(abs(up[1]))]


struct _Solid(Movable):
    """The hull of some points as a body: the points about its centre of mass,
    and the box with the same moments about x, y and z."""

    var corners: List[Real]
    var half: Vec3
    var volume: Float64

    def __init__(out self, points: List[Real]):
        var p = List[Float64]()
        for x in points:
            p.append(Float64(x))
        var h = convex_hull(p)
        var c = h.centroid()
        var it = h.inertia_tensor()
        self.corners = List[Real]()
        self.half = Vec3(0, 0, 0, 0)
        self.volume = Float64(h.volume())
        for k in range(len(p)):
            self.corners.append(Real(p[k] - Float64(c[k % 3])))
        for a in range(3):
            var around = Float64(it[0]) + Float64(it[1]) + Float64(it[2]) - 2 * Float64(it[a])
            self.half[a] = Real((1.5 * around / self.volume) ** 0.5)

    def inertia(self, mass: Real) -> Inertia3:
        return Inertia3.box(mass, self.half[0], self.half[1], self.half[2])


def _drop_stretched(corners: List[Real], floor: String, ccd: Bool, own: Bool) raises -> List[Float64]:
    """Drop the hull of `corners` from 0.8 m; [lowest corner y, step at which
    it fell asleep or -1]. Its inertia is that of the hull itself (`own`,
    through `add_compound`) or of the box with the same moments."""
    var solid = _Solid(corners)
    ref v = solid.corners
    var sc = ContactScene6[QuatBody6]()
    _floor(sc, floor)
    var at = Vec3(0, 0.8, 0, 0)
    var b: Int
    var local = v.copy()  # the corners in the body's frame
    if own:
        var spec = CompoundSpec()
        spec.hull(v, Vec3(0, 0, 0, 0), Quat.identity())
        b = sc.add_compound(QuatBody6.at_rest(at, Inertia3.box(1, 1, 1, 1)), spec, 1000, False).index()
        var back = sc.bset.bodies[b].q.conjugate()
        for k in range(len(v) // 3):
            var q = back.rotate(at + Vec3(v[3 * k], v[3 * k + 1], v[3 * k + 2], 0) - sc.bset.bodies[b].pos)
            for a in range(3):
                local[3 * k + a] = q[a]
    else:
        b = sc.add_hull(QuatBody6.at_rest(at, solid.inertia(5)), v.copy(), False).index()
    var asleep = -1
    for k in range(600):
        sc.step_soft(DT, G, ccd=ccd)
        if sc.bset.sleeping[b]:
            asleep = k
            break
    return [_lowest(sc, b, local), Float64(asleep)]


def _prism() -> List[Real]:
    var v = List[Real]()
    for q in [
        -0.25, 0.16666666666666666, 0.25, -0.25, 0.16666666666666666, -0.25,
        0.125, -0.33333333333333337, -0.25, 0.125, 0.16666666666666666, -0.25,
        0.125, 0.16666666666666666, 0.25, 0.125, -0.33333333333333337, 0.25,
    ]:
        v.append(Real(q))
    return v^


def _jittered_cube(seed: Int, jit: Float64) -> List[Real]:
    var rng = UInt64(seed * 7919 + 13)
    var v = List[Real]()
    for k in range(8):
        for a in range(3):
            rng = rng * 6364136223846793005 + 1442695040888963407
            var r = Float64((rng >> 33) % 2001) / 1000.0 - 1.0
            var base = 0.25 if ((k >> a) & 1) == 1 else -0.25
            v.append(Real(base + jit * r))
    return v^


def _ball(seed: Int, corners: Int) -> List[Real]:
    var rng = UInt64(seed * 7919 + 13)
    var v = List[Real]()
    for _ in range(corners):
        while True:
            rng = rng * 6364136223846793005 + 1442695040888963407
            var x = Float64((rng >> 33) % 2001) / 1000.0 - 1.0
            rng = rng * 6364136223846793005 + 1442695040888963407
            var y = Float64((rng >> 33) % 2001) / 1000.0 - 1.0
            rng = rng * 6364136223846793005 + 1442695040888963407
            var z = Float64((rng >> 33) % 2001) / 1000.0 - 1.0
            var l = (x * x + y * y + z * z) ** 0.5
            if l > 0.3 and l < 1.0:
                v.append(Real(0.3 * x / l))
                v.append(Real(0.3 * y / l))
                v.append(Real(0.3 * z / l))
                break
    return v^


def _sides(n: Int, radius: Real, half: Real) -> List[Real]:
    """A prism of `n` sides standing along y."""
    var v = List[Real]()
    for k in range(n):
        var a = 6.283185307179586 * Float64(k) / Float64(n)
        for up in [-half, half]:
            v.append(radius * Real(cos(a)))
            v.append(up)
            v.append(radius * Real(sin(a)))
    return v^


def _all_rest(mut s: Suite, what: String, floor: String, count: Int, corners: Int, moved: Float64) raises:
    """Drop `count` random hulls; each has to fall asleep within 10 s with its lowest corner on the floor."""
    var awake = 0
    var last = 0.0
    var low = 1.0
    var high = -1.0
    for seed in range(count):
        var r = _drop(_jittered_cube(seed, moved), 0.6, 600, floor) if corners == 8 else _drop(_ball(seed, corners), 0.8, 600, floor)
        awake += Int(r[1] < 0)
        last = max(last, r[1])
        low = min(low, r[0])
        high = max(high, r[0])
    print("  ", count, what, "on a", floor, ": awake after 10 s", awake, "| last asleep at step", last, "| lowest corner", low * 1000, "to", high * 1000, "mm")
    s.check(awake == 0, what + " on a " + floor + " fall asleep")
    s.check(low > -2e-3 and high < 1e-3, "...with their lowest corner on it (2 mm)")


def _hard() -> List[List[Int]]:
    """The stretched random hulls that have failed at some time: [stretch,
    corners, seeds...]. While 17.19's contact work went on, 3000 of them were
    dropped again and again on each of the four floors of `_floor`; one of the
    331 below was still moving after 10 s, or had a corner through the floor,
    in at least one of nine versions."""
    return [
        [0, 5, 5, 18, 21, 26, 29, 41, 44, 70, 76, 77, 93, 99, 103, 104],
        [0, 7, 21, 28, 43, 65, 85, 93, 103, 104, 108, 109, 118, 122, 124],
        [0, 9, 9, 54, 72, 85, 93, 97, 103, 104, 118],
        [0, 12, 1, 10, 21, 29, 33, 34, 35, 38, 41, 75, 85],
        [0, 20, 9, 29, 34, 58, 68, 70, 111, 113],
        [0, 32, 0, 5, 9, 33, 34, 42, 48, 51, 53, 54, 58, 63, 68, 70, 111, 116],
        [1, 5, 2, 15, 16, 22, 23, 28, 44, 50, 51, 55, 56, 70, 72, 89, 98, 99, 113, 122],
        [1, 7, 49, 55, 57, 66, 100, 103, 108, 114],
        [1, 9, 7, 36, 45, 55, 78, 92, 96, 99, 103, 114],
        [1, 12, 1, 5, 51, 56, 57, 86, 87, 92, 96, 100, 108, 113, 124],
        [1, 20, 5, 12, 26, 29, 40, 45, 46, 48, 59, 68, 69, 93, 99, 103, 109, 118, 122],
        [
            1, 32, 9, 14, 22, 23, 24, 29, 33, 44, 45, 46, 48, 53, 54, 57, 64, 65, 66, 67, 69, 71, 72, 78, 79, 84, 86,
            99, 102, 103, 107, 109, 110, 111, 114, 118,
        ],
        [
            2, 5, 5, 7, 8, 14, 23, 26, 29, 33, 38, 54, 57, 62, 64, 65, 66, 70, 73, 76, 81, 82, 90, 98, 99, 100, 103,
            108, 111, 112, 114,
        ],
        [2, 7, 6, 8, 12, 22, 25, 29, 39, 43, 52, 66, 72, 74, 82, 89, 97, 98, 103, 107, 108, 111, 119, 122],
        [2, 9, 1, 5, 7, 12, 14, 16, 29, 49, 64, 65, 66, 71, 76, 82, 89, 93, 101, 106, 107, 108, 111, 122, 124],
        [2, 12, 1, 10, 12, 21, 23, 34, 41, 43, 65, 79, 93, 99, 102, 104, 111, 120],
        [2, 20, 12, 19, 23, 29, 33, 34, 36, 44, 54, 56, 65, 79, 80, 82, 84, 99, 102, 111],
        [
            2, 32, 0, 1, 2, 9, 12, 21, 23, 24, 25, 29, 33, 34, 35, 42, 43, 51, 52, 53, 57, 58, 63, 69, 72, 74, 75, 76,
            79, 80, 84, 90, 100, 111, 116,
        ],
        [3, 5, 54, 64, 73, 81, 83, 89, 90, 104],
        [3, 7, 64, 71, 98],
        [3, 9, 85, 118],
        [3, 12, 75],
        [3, 20, 46, 113],
        [3, 32, 48, 49, 65],
    ]


def _stretched(mut s: Suite, floor: String, ccd: Bool, own: Bool) raises:
    """Drop the hulls of `_hard`: plates, needles and lumps up to 0.6 m long
    and down to 6 cm thin. Each has to fall asleep within 10 s, all of its
    corners on the floor."""
    var by: List[Vec3] = [Vec3(1, 0.3, 0.6, 0), Vec3(0.2, 1, 0.4, 0), Vec3(1, 0.1, 1, 0), Vec3(1, 1, 1, 0)]
    var count = 0
    var awake = 0
    var through = 0
    var last = 0.0
    var low = 1.0
    for row in _hard():
        for k in range(2, len(row)):
            var v = _ball(row[k] + 5000, row[1])
            for i in range(len(v)):
                v[i] *= by[row[0]][i % 3]
            var r = _drop_stretched(v, floor, ccd, own)
            count += 1
            awake += Int(r[1] < 0)
            through += Int(r[0] < -3e-3)
            last = max(last, r[1])
            low = min(low, r[0])
    var what = String("stretched hulls on a ") + floor + (" with" if ccd else " without") + " CCD" + (
        ", their own inertia" if own else ""
    )
    print("  ", count, what, ": awake after 10 s", awake, "| a corner under the floor", through, "| last asleep at step", last, "| lowest corner", low * 1000, "mm")
    s.check(count == 331 and awake == 0, what + " fall asleep")
    s.check(through == 0, "...with no corner under it (3 mm)")


def _land_turning(seed: Int, corners: Int, floor: String, steps: Int, off: Real = 0) raises -> Optional[Float64]:
    """A stretched hull 0 to 2 cm above the floor, `off` m from the floor's own
    centre, comes down at up to 5 m/s and turns at up to 43 rad/s, 0.7 rad in a
    step; its lowest corner in `steps`, nothing for a hull with hardly any
    volume."""
    var by: List[Vec3] = [Vec3(1, 0.3, 0.6, 0), Vec3(0.2, 1, 0.4, 0), Vec3(1, 0.1, 1, 0), Vec3(1, 1, 1, 0)]
    var rng = UInt64(seed * 104729 + 77)
    var u = List[Real]()
    for _ in range(12):
        rng = rng * 6364136223846793005 + 1442695040888963407
        u.append(Real(Float64((rng >> 33) % 2001) / 1000.0 - 1.0))
    var points = _ball(seed + 9000, corners)
    for k in range(len(points)):
        points[k] *= by[seed % 4][k % 3]
    var solid = _Solid(points)
    if solid.volume < 2e-4:
        return None
    ref v = solid.corners
    var q = Quat.from_axis_angle(normalize(Vec3(u[0], u[1], u[2], 0) + Vec3(1e-3, 0, 0, 0)), 3.1 * u[3])
    var under = Real(0)  # its lowest corner, seen from its centre
    for k in range(len(v) // 3):
        under = min(under, q.rotate(Vec3(v[3 * k], v[3 * k + 1], v[3 * k + 2], 0))[1])
    var sc = ContactScene6[QuatBody6]()
    _floor(sc, floor, off)
    var at = QuatBody6.at_rest(Vec3(off + 0.3 * u[4], 0.01 + 0.01 * u[5] - under, 0.3 * u[6], 0), solid.inertia(5))
    at.q = q
    at.vel = Vec3(2 * u[7], -2.5 + 2.5 * u[8], 0, 0)
    at.omega = Vec3(u[9], u[10], u[11], 0) * 25
    var b = sc.add_hull(at^, v.copy(), False).index()
    var low = 0.0
    for _ in range(steps):
        sc.step_soft(DT, G, ccd=True)
        low = min(low, _lowest(sc, b, v))
    return low


def _turning(mut s: Suite, floor: String) raises:
    """A hull that lands turning gets no deeper on one floor than on another.
    What is left after the first step comes from hulls that the hit itself
    sets turning, and from more than four corners landing at once."""
    # Far from the floor's centre as well: a hull turns about its own. While
    # its way was reckoned about the floor's, 20 m off one had no contact in
    # the first step and went 1 cm through.
    var sunk = 0
    for seed in range(400):
        if case .some(y) = _land_turning(seed, 5, floor, 1, 20):
            sunk += Int(y < -5e-3)
    s.eqi(sunk, 0, "400 hulls that land 20 m from the centre of a " + floor + ", turning: none is 5 mm deep after the step")
    var all = 0
    var deep = 0
    var worst = 0.0
    for c in [(5, 400, 1), (5, 200, 5), (8, 200, 5), (14, 200, 5)]:
        var count = 0
        var low = 0.0
        for seed in range(c[1]):
            if case .some(y) = _land_turning(seed, c[0], floor, c[2]):
                count += 1
                low = min(low, y)
                deep += Int(c[2] > 1 and y < -5e-3)
        if c[2] == 1:
            print("  ", count, "hulls of 5 corners land turning on a", floor, ": lowest corner after the first step", low * 1000, "mm")
            s.check(low > -5e-3, "after the step in which it lands no corner of a hull is 5 mm deep in a " + floor)
        else:
            all += count
            worst = min(worst, low)
    print("  ", all, "hulls of 5, 8 and 14 corners, 5 steps: more than 5 mm deep", deep, "| lowest corner", worst * 1000, "mm")
    s.check(deep * 40 <= all and worst > -0.05, "...in five steps at most 1 in 40 gets 5 mm deep, none 50 mm")


def _anchors(mut s: Suite, floor: String) raises:
    """The points where a cube is about to touch a floor turn with the cube:
    they lie on its own lower face, not on the floor or past it."""
    for up in range(1, 6):
        var sc = ContactScene6[QuatBody6]()
        _floor(sc, floor)
        var at = QuatBody6.at_rest(Vec3(0, 0.25 + 0.01 * Real(up), 0, 0), Inertia3.box(5, 0.25, 0.25, 0.25))
        at.vel = Vec3(0, -9, 0, 0)
        _ = sc.add_hull(at^, _jittered_cube(1, 0.0), False)
        sc.step_soft(DT, G, ccd=True)
        var n = 0
        var off = Real(0)
        for pr in sc.cache:
            for k in range(pr.m.count):
                n += 1
                off = max(off, abs(pr.ra[k][1] + 0.25))
        s.check(n > 0 and off < 1e-4, "a cube " + String(up) + " cm above a " + floor + ": its contact points lie on its own face")


def main() raises:
    var s = Suite("hull_irregular")

    # ---- ordinary --------------------------------------------------------
    var pr = _drop(_prism(), 0.9, 300)
    print("  prism apex-down: lowest vertex", pr[0], "asleep", pr[1])
    s.check(pr[0] > -0.02, "a triangular prism dropped apex-down does not sink")
    s.check(pr[1] >= 0, "...and falls asleep")
    for floor in ["box", "hull", "mesh"]:
        var st = _drop(_sides(32, 0.25, 0.4), 0.41, 300, String(floor))
        print("  prism of 32 sides on a", floor, ": |up.y|", st[2], "asleep at step", st[1])
        s.check(st[2] > 0.99999 and st[1] >= 0, "a prism of 32 sides stands on its end on a " + String(floor))

    # ---- integration -----------------------------------------------------
    for c in [(8, 0.0), (8, 0.001), (8, 0.003), (8, 0.01), (8, 0.03), (8, 0.06), (14, 0.0), (40, 0.0)]:
        var what = String("cubes with their corners moved by up to ") + String(c[1]) if c[0] == 8 else String("balls of ") + String(c[0]) + " corners"
        _all_rest(s, what, "box", 64, c[0], c[1])
        _all_rest(s, what, "hull", 16, c[0], c[1])
        _all_rest(s, what, "mesh", 16, c[0], c[1])

    for floor in ["box", "hull", "mesh", "grid"]:
        _stretched(s, String(floor), True, False)
    _stretched(s, "box", False, False)
    _stretched(s, "grid", True, True)
    for floor in ["box", "hull", "mesh", "grid"]:
        _turning(s, String(floor))
        if floor != "box" and floor != "hull":  # there the cube is the second body
            _anchors(s, String(floor))

    # ---- extreme: speculative contact at the manifold ---------------------
    var a = _jittered_cube(1, 0.0)  # a clean cube, +-0.25
    var fa = HullShape(a.copy())
    var ex = Vec3(1, 0, 0, 0)
    var ey = Vec3(0, 1, 0, 0)
    var ez = Vec3(0, 0, 1, 0)
    var zero = Vec3(0, 0, 0, 0)
    var na = fa.world_normals(ex, ey, ez).to_list()
    var pa = fa.world(zero, ex, ey, ez)
    # upper cube, 1 cm above the lower one's top face (0.25): gap = 0.01
    var pb = fa.world(Vec3(0, 0.51, 0, 0), ex, ey, ez)
    var none = hull_manifold(pa, pb, na, na)
    s.check(not none.hit, "margin 0: a gap is a miss (the old behaviour)")
    var near = hull_manifold(pa, pb, na, na, 0.02)
    s.check(near.hit and near.count == 4, "margin 0.02: a 1 cm gap is a speculative 4-point contact")
    s.almost(Float64(near.depths[0]), -0.01, "...at depth -gap", 1e-5)
    s.almost(Float64(near.normal[1]), 1.0, "...normal a -> b", 1e-6)
    var far = fa.world(Vec3(0, 0.56, 0, 0), ex, ey, ez)
    s.check(not hull_manifold(pa, far, na, na, 0.02).hit, "a 6 cm gap is beyond a 2 cm margin")
    var over = fa.world(Vec3(0, 0.45, 0, 0), ex, ey, ez)
    var m0 = hull_manifold(pa, over, na, na)
    var m2 = hull_manifold(pa, over, na, na, 0.02)
    s.check(m0.hit and m2.hit and m0.count == m2.count, "a real overlap is unchanged by a margin")
    s.almost(Float64(m0.depths[0]), 0.05, "...depth 0.05", 1e-5)
    s.almost(Float64(m2.depths[0]), 0.05, "...also with a margin", 1e-5)
    s.finish()
