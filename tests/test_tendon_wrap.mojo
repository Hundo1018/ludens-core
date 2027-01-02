# tier: component  (override: exercises the physics articulated-body code alone, like test_tendon)
"""ROADMAP 13.4 gate: a wrapped spatial tendon has the length of the shortest path round the sphere.

Two references that do not use `physics.tendon`'s tangent-arc-tangent formula:

1. hand-derived values for A and B on opposite sides of the centre (theta = pi): L = 2 sqrt(d^2 - r^2) + r (pi - 2
   acos(r / d)), e.g. d = 1, r = 0.5 gives 2 * 0.8660254 + 0.5 * pi / 3 = 2.2556503;
2. a taut string: a polyline of 160 points from A to B, each interior point moved to the midpoint of its neighbours
   and pushed out of the sphere, repeated until the length stops changing. Its chords along the arc cut slightly into
   the sphere, so it differs from the true length by O(1/K^2) in either direction (measured: under 1e-5).

Cases: the symmetric ones, 40 random placements where the wrap engages (both ends outside, arc > 0), and placements
just past the onset (the arc a few milliradians)."""
from std.math import sqrt, pi
from geometry.trig import acos
from harness.runner import Suite
from geometry.vec import Real, Vec3, length, dot
from physics.chain import Chain, ChainLink
from physics.tendon import SpatialTendon, WrapSphere
from scheduler.rng import XorShift64, range_f

comptime K = 160


def one_link() -> Chain:
    var c = Chain()
    c.add_link(ChainLink.revolute(Vec3(0, 0, 1, 0), Vec3(0.0, 0, 0, 0), Vec3(0.0, 0, 0, 0), 1.0, Vec3(0.02, 0.02, 0.02, 0)))
    return c^


def tendon_length(c: Chain, a: Vec3, b: Vec3, centre: Vec3, r: Real) raises -> Float64:
    """The tendon from world point a to world point b (both on link 0, which sits at the origin unrotated at q = 0)."""
    var t = SpatialTendon()
    var o = c.point_world(0, Vec3(0, 0, 0, 0))
    t.add_site(0, a - o)
    t.add_site(0, b - o)
    t.wrap_last(centre, r)
    return Float64(t.length(c))


def string_length(a: Vec3, b: Vec3, centre: Vec3, r: Real) -> Float64:
    """Taut-string relaxation in Float64 (see the module docstring)."""
    var px = List[Float64]()
    var py = List[Float64]()
    var pz = List[Float64]()
    var cx = Float64(centre[0])
    var cy = Float64(centre[1])
    var cz = Float64(centre[2])
    var rr = Float64(r)
    # start on the straight segment, nudged off the centre line so the push-out has a direction
    var mx = Float64((a[1] - centre[1]) * (b[2] - centre[2]) - (a[2] - centre[2]) * (b[1] - centre[1]))
    var my = Float64((a[2] - centre[2]) * (b[0] - centre[0]) - (a[0] - centre[0]) * (b[2] - centre[2]))
    var mz = Float64((a[0] - centre[0]) * (b[1] - centre[1]) - (a[1] - centre[1]) * (b[0] - centre[0]))
    for i in range(K + 1):
        var t = Float64(i) / Float64(K)
        var s = 1e-3 * t * (1 - t)
        px.append(Float64(a[0]) * (1 - t) + Float64(b[0]) * t + s * mx)
        py.append(Float64(a[1]) * (1 - t) + Float64(b[1]) * t + s * my)
        pz.append(Float64(a[2]) * (1 - t) + Float64(b[2]) * t + s * mz)
    var prev = Float64(1e30)
    for it in range(200000):
        for i in range(1, K):
            var x = 0.5 * (px[i - 1] + px[i + 1])
            var y = 0.5 * (py[i - 1] + py[i + 1])
            var z = 0.5 * (pz[i - 1] + pz[i + 1])
            var dx = x - cx
            var dy = y - cy
            var dz = z - cz
            var d = sqrt(dx * dx + dy * dy + dz * dz)
            if d < rr:
                x = cx + dx * rr / d
                y = cy + dy * rr / d
                z = cz + dz * rr / d
            px[i] = x
            py[i] = y
            pz[i] = z
        if it % 500 == 499:
            var l = Float64(0)
            for i in range(K):
                l += sqrt((px[i + 1] - px[i]) ** 2 + (py[i + 1] - py[i]) ** 2 + (pz[i + 1] - pz[i]) ** 2)
            if abs(prev - l) < 1e-10:
                return l
            prev = l
    return prev


def main() raises:
    var s = Suite("tendon_wrap")
    var c = one_link()
    # 1. symmetric, hand-derived: A and B at distance d on opposite sides of the centre
    var sym_err = Float64(0)
    var cases: List[Tuple[Float64, Float64, Float64]] = [(1.0, 0.5, 2.2556503), (2.0, 0.5, 2 * sqrt(3.75) + 0.5 * (pi - 2 * acos(0.25))),
                                                        (0.6, 0.59, 2 * sqrt(0.36 - 0.3481) + 0.59 * (pi - 2 * acos(0.59 / 0.6)))]
    for cs in cases:
        var d = Real(cs[0])
        var r = Real(cs[1])
        var centre = Vec3(0.3, 0.2, -0.1, 0)
        var L = tendon_length(c, centre - Vec3(d, 0, 0, 0), centre + Vec3(d, 0, 0, 0), centre, r)
        sym_err = max(sym_err, abs(L - cs[2]))
        print("  symmetric d", cs[0], "r", cs[1], ": tendon", L, " hand", cs[2])
    s.check(sym_err < 2e-6, "opposite sides: tendon == 2 sqrt(d^2 - r^2) + r (pi - 2 acos(r/d)) (worst " + String(sym_err) + ")")
    # 2. random placements with the wrap engaged, against the taut string
    var rng = XorShift64(0x13A4)
    var n = 0
    var worst = Float64(0)
    while n < 40:
        var centre = Vec3(range_f(rng, -1, 1), range_f(rng, -1, 1), range_f(rng, -1, 1), 0)
        var r = range_f(rng, 0.1, 0.6)
        var a = centre + Vec3(range_f(rng, -1.5, 1.5), range_f(rng, -1.5, 1.5), range_f(rng, -1.5, 1.5), 0)
        var b = centre + Vec3(range_f(rng, -1.5, 1.5), range_f(rng, -1.5, 1.5), range_f(rng, -1.5, 1.5), 0)
        var da = length(a - centre)
        var db = length(b - centre)
        if da < r * 1.05 or db < r * 1.05:
            continue
        var theta = acos(Float64(dot(a - centre, b - centre) / (da * db)))
        var arc = theta - acos(Float64(r / da)) - acos(Float64(r / db))
        if arc < 0.05:
            continue
        var L = tendon_length(c, a, b, centre, r)
        var S = string_length(a, b, centre, r)
        var rel = (S - L) / L
        worst = max(worst, abs(rel))
        n += 1
    print("  40 random wraps: worst |string - tendon| / tendon", worst)
    s.check(worst < 2e-4, "random wraps: tendon length within 2e-4 of the taut string (" + String(worst) + ")")
    # 3. just past the onset: the chord grazes the sphere, the arc is a few milliradians
    var onset_worst = Float64(0)
    for k in range(1, 6):
        var centre = Vec3(0, 0, 0, 0)
        var r = Real(0.3)
        var h = Real(0.3) - Real(k) * Real(1e-3)  # the chord passes h above the centre: inside by k mm
        var a = Vec3(-1.0, h, 0, 0)
        var b = Vec3(1.0, h, 0, 0)
        var L = tendon_length(c, a, b, centre, r)
        var S = string_length(a, b, centre, r)
        onset_worst = max(onset_worst, abs(S - L) / L)
        s.check(L > Float64(length(b - a)), "onset " + String(k) + " mm: longer than the chord")
    print("  onset (chord 1..5 mm inside): worst relative difference", onset_worst)
    s.check(onset_worst < 2e-4, "onset: tendon within 2e-4 of the taut string")
    s.finish()
