# tier: integration
"""Balls and capsules against convex hulls (#329). They met a hull as a cube and as a box: a ball turned by 45 degrees
came to rest at 1.41 radii, and one that rolled stopped after 0.43 m.

NEAREST   random balls and capsules against random hulls: distance, normal and point are those of the nearest pair of
          features, found by going through every triangle that three corners make.
INSIDE    a centre inside the hull is pushed out through the nearest face, an axis that runs through it by the shortest
          way of all; a hull without faces (a point, a line) still has a contact.
EDGE      a capsule parallel to an edge is held at both ends.
FLOOR     a floor made as a hull holds and rolls a ball and a capsule as the same floor made as a box, however they are
          turned about their own middle.
ROLLOFF   the normal turns without a jump while a ball goes round an edge and round a corner.
LYING     a capsule that lies on a face has two contacts: at its ends, or where the face ends below it.
"""
from std.math import sqrt
from geometry.trig import cos, sin
from std.random import seed, random_float64
from harness.runner import Suite
from geometry.vec import Real, Vec3, cross, dot, length, normalize
from geometry.quat import Quat
from collision.hull import HullShape
from collision.round_hull import round_hull_manifold
from collision.manifold import ContactManifold, _seg_seg_closest
from collision.trimesh import closest_point_on_triangle
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6


def _rnd(lo: Real, hi: Real) -> Real:
    return Real(random_float64(Float64(lo), Float64(hi)))


def _rdir() -> Vec3:
    while True:
        var v = Vec3(_rnd(-1, 1), _rnd(-1, 1), _rnd(-1, 1), 0)
        var l = length(v)
        if l > 0.1 and l < 1:
            return v / l


def _hull(n: Int, size: Vec3) -> HullShape:
    var flat = List[Real]()
    for _ in range(n):
        var d = _rdir()
        for k in range(3):
            flat.append(d[k] * size[k])
    return HullShape(flat)


def _box(h: Vec3) -> HullShape:
    var flat = List[Real]()
    for sx in [-1, 1]:
        for sy in [-1, 1]:
            for sz in [-1, 1]:
                flat.append(h[0] * Real(sx))
                flat.append(h[1] * Real(sy))
                flat.append(h[2] * Real(sz))
    return HullShape(flat)


def _nearest(h: HullShape, a: Vec3, b: Vec3) -> Tuple[Real, Vec3, Vec3]:
    """(distance, point of the segment a b, point of the hull) by brute force over all triangles of corners."""
    var best = Real(1e30)
    var pa = a
    var pb = a
    var n = h.nv()
    for i in range(n):
        for j in range(i + 1, n):
            var e = _seg_seg_closest(a, b, h.vert(i), h.vert(j))
            if length(e[0] - e[1]) < best:
                best = length(e[0] - e[1])
                pa = e[0]
                pb = e[1]
            for k in range(j + 1, n):
                for p in [a, b]:
                    var q = closest_point_on_triangle(p, h.vert(i), h.vert(j), h.vert(k))
                    if length(p - q) < best:
                        best = length(p - q)
                        pa = p
                        pb = q
    return (best, pa, pb)


def _outside(h: HullShape, a: Vec3, b: Vec3) -> Bool:
    """A plane through the nearest pair parts the two."""
    var r = _nearest(h, a, b)
    if r[0] < 0.01:
        return False
    var n = (r[1] - r[2]) / r[0]
    for i in range(h.nv()):
        if dot(n, h.vert(i) - r[2]) > 1e-3:
            return False
    return min(dot(n, a - r[2]), dot(n, b - r[2])) > 0


def _deepest(m: ContactManifold[3]) -> Int:
    var k = 0
    for i in range(1, m.count):
        if m.depths[i] > m.depths[k]:
            k = i
    return k


def _nearest_pairs(mut s: Suite) raises:
    seed(3)
    for capsule in [False, True]:
        var worst_d = Real(0)
        var worst_n = Real(1)
        var worst_p = Real(0)
        var missed = 0
        var ghosts = 0
        var seen = 0
        while seen < 1000:
            var h = _hull(4 + seen % 9, Vec3(_rnd(0.2, 1), _rnd(0.2, 1), _rnd(0.2, 1), 0))
            var ax = _rdir()
            var hl = _rnd(0.05, 0.8) if capsule else Real(0)
            var c = _rdir() * _rnd(0.3, 1.9)
            if not _outside(h, c - ax * hl, c + ax * hl):
                continue
            seen += 1
            var want = _nearest(h, c - ax * hl, c + ax * hl)
            var r = want[0] + 0.05
            var pos = Vec3(3, -2, 1, 0)
            var q = Quat.from_axis_angle(_rdir(), _rnd(0, 3))
            var ex = Vec3(1, 0, 0, 0)
            var ey = Vec3(0, 1, 0, 0)
            var ez = Vec3(0, 0, 1, 0)
            var m = round_hull_manifold(
                pos + q.rotate(c), q.rotate(ax), hl, r, h, pos, q.rotate(ex), q.rotate(ey), q.rotate(ez)
            )
            ghosts += Int(round_hull_manifold(c, ax, hl, want[0] - 0.002, h, Vec3(0, 0, 0, 0), ex, ey, ez).hit)
            if not m.hit or m.count == 0:
                missed += 1
                continue
            var k = _deepest(m)
            var n = q.rotate((want[2] - want[1]) / want[0])
            worst_d = max(worst_d, abs(m.depths[k] - 0.05))
            worst_n = min(worst_n, dot(n, m.normal))
            var off = m.points[k] - (pos + q.rotate(want[2]))
            # a capsule parallel to an edge or a face has more than one nearest point: judge how far off the surface
            worst_p = max(worst_p, abs(dot(off, n)) if capsule else length(off))
        var who = "capsules" if capsule else "balls"
        s.eqi(missed, 0, "1000 " + who + " against hulls: none is missed")
        s.eqi(ghosts, 0, "1000 " + who + " 2 mm out of reach: no contact")
        s.check(worst_d < 1e-4, who + ": the depth is that of the nearest pair, worst " + String(worst_d))
        s.check(worst_n > 0.99999, who + ": so is the normal, worst cosine " + String(worst_n))
        # (an end of a capsule may stand past the hull's border by 0.4 % of its half length, here 3.2 mm)
        s.check(worst_p < (Real(4e-3) if capsule else Real(1e-3)), who + ": so is the point, worst " + String(worst_p))


def _inside(mut s: Suite) raises:
    seed(5)
    var bad = 0
    var ex = Vec3(1, 0, 0, 0)
    var ey = Vec3(0, 1, 0, 0)
    var ez = Vec3(0, 0, 1, 0)
    for i in range(500):
        var h = _hull(8 + i % 8, Vec3(1, 1, 1, 0))
        var c = _rdir() * _rnd(0, 0.2)
        var near = Real(1e30)
        var n = ex
        for f in range(h.nf()):
            var gap = h.face_offset(f) - dot(h.face(f), c)
            if gap < near:
                near = gap
                n = h.face(f)
        if near < 0:
            continue
        var m = round_hull_manifold(c, ey, 0, 0.1, h, Vec3(0, 0, 0, 0), ex, ey, ez)
        if not m.hit or abs(m.depths[0] - near - 0.1) > 1e-4 or dot(m.normal, n) > -0.9999:
            bad += 1
    s.eqi(bad, 0, "a centre inside a hull leaves through the nearest face (500 hulls)")
    # a capsule stuck through a plate: out along the short way, sideways never
    var plate = _box(Vec3(1, 0.05, 1, 0))
    var m = round_hull_manifold(Vec3(0.1, 0.02, 0, 0), normalize(Vec3(1, 0.02, 0, 0)), 0.3, 0.05, plate, Vec3(0, 0, 0, 0), ex, ey, ez)
    s.check(m.hit and m.normal[1] < -0.999, "a capsule lying in a plate is pushed out through the near side")
    s.eqi(m.count, 2, "with a contact at both ends")


def _stuck(mut s: Suite) raises:
    """An axis that runs through the hull: out along the shortest way of all, an edge's too."""
    seed(9)
    var deep = Real(0)
    var by_edge = 0
    var seen = 0
    var ex = Vec3(1, 0, 0, 0)
    var ey = Vec3(0, 1, 0, 0)
    var ez = Vec3(0, 0, 1, 0)
    while seen < 500:
        var h = _box(Vec3(_rnd(0.2, 1), _rnd(0.2, 1), _rnd(0.2, 1), 0))
        var ax = _rdir()
        var c = _rdir() * _rnd(0, 1)
        comptime HL: Real = 1.5
        var face = Real(1e30)
        var edge = Real(1e30)
        for f in range(h.nf()):
            face = min(face, h.face_offset(f) - min(dot(h.face(f), c - ax * HL), dot(h.face(f), c + ax * HL)))
        for k in range(3):
            var n = cross(ax, ex if k == 0 else ey if k == 1 else ez)
            if length(n) < 0.05:
                continue
            n = n / length(n)
            if dot(n, c) < 0:
                n = -n
            var most = Real(-1e30)
            for i in range(h.nv()):
                most = max(most, dot(n, h.vert(i)))
            edge = min(edge, most - dot(n, c))
        var want = min(face, edge)
        if want < 0.01:
            continue
        seen += 1
        by_edge += Int(edge < face * 0.8)
        var m = round_hull_manifold(c, ax, HL, 0.1, h, Vec3(0, 0, 0, 0), ex, ey, ez)
        deep = max(deep, abs(m.depths[_deepest(m)] - want - 0.1) if m.hit else Real(9))
    s.check(deep < 1e-3, "an axis through a hull leaves by the shortest way (500 boxes), worst depth error " + String(deep))
    s.check(by_edge > 100, "in " + String(by_edge) + " of them that is past an edge")


def _without_faces(mut s: Suite) raises:
    """Hulls that are a point or a line have no face at all."""
    var ex = Vec3(1, 0, 0, 0)
    var ey = Vec3(0, 1, 0, 0)
    var ez = Vec3(0, 0, 1, 0)
    var o = Vec3(0, 0, 0, 0)
    var dot_hull: List[Real] = [0, 0, 0]
    var line: List[Real] = [-1, 0, 0, 1, 0, 0]
    for flat in [dot_hull.copy(), line.copy()]:
        var h = HullShape(flat)
        for hl in [Real(0), 0.3]:
            var what = String(h.nv()) + " points, half length " + String(hl)
            var m = round_hull_manifold(Vec3(0, 0.2, 0, 0), ez, hl, 0.25, h, o, ex, ey, ez)
            s.check(m.count == 1 and abs(m.depths[0] - 0.05) < 1e-5 and m.normal[1] < -0.9999, "above a hull of " + what)
            s.check(not round_hull_manifold(Vec3(0, 0.3, 0, 0), ez, hl, 0.25, h, o, ex, ey, ez).hit, "out of reach of a hull of " + what)
            m = round_hull_manifold(o, ez, hl, 0.25, h, o, ex, ey, ez)
            s.check(not m.hit or m.depths[0] < 1, "on a hull of " + what + ": a depth of its own size")


def _along_an_edge(mut s: Suite) raises:
    """A capsule parallel to an edge is held at both ends, at whatever angle it leans on it."""
    var ex = Vec3(1, 0, 0, 0)
    var ey = Vec3(0, 1, 0, 0)
    var ez = Vec3(0, 0, 1, 0)
    var h = _box(Vec3(1, 1, 1, 0))
    for deg in [Real(1), 3, 10, 45, 80, 89]:
        for turn in [Real(0), 0.002, -0.002]:
            var a = deg * 0.01745329252
            var n = Vec3(sin(a), cos(a), 0, 0)
            var ax = normalize(ez + cross(n, ez) * turn)
            var m = round_hull_manifold(Vec3(1, 1, 0, 0) + n * 0.1, ax, 0.4, 0.12, h, Vec3(0, 0, 0, 0), ex, ey, ez)
            var far = abs(m.points[0][2] - m.points[1][2]) if m.count == 2 else Real(0)
            s.check(
                far > 0.79 and dot(m.normal, n) < -0.9999 and abs(m.depths[0] - 0.02) < 1e-3 and abs(m.depths[1] - 0.02) < 1e-3,
                "along an edge, " + String(deg) + " degrees round it, turned " + String(turn) + ": " + String(m.count) + " points, " + String(far) + " apart",
            )


def _corners(h: Vec3) -> List[Float32]:
    var out = List[Float32]()
    for sx in [-1, 1]:
        for sy in [-1, 1]:
            for sz in [-1, 1]:
                out.append(h[0] * Real(sx))
                out.append(h[1] * Real(sy))
                out.append(h[2] * Real(sz))
    return out^


def _run(hull: Bool, capsule: Bool, deg: Real, push: Real) raises -> Tuple[Real, Real]:
    """(height after 4 s, way after the push)."""
    var sc = ContactScene6[QuatBody6]()
    var g = QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 40, 1, 40))
    var fh = Vec3(20, 1, 20, 0)
    if hull:
        _ = sc.add_hull(g^, _corners(fh), True)
    else:
        _ = sc.add(g^, fh, True)
    var b = QuatBody6.at_rest(Vec3(0, 0.26, 0, 0), Inertia3.box(1, 0.2, 0.2, 0.2))
    var a = deg * 0.01745329252
    b.q = Quat.from_axis_angle(Vec3(0, 0, 1, 0), a)
    if capsule:
        b.q = (Quat.from_axis_angle(Vec3(1, 0, 0, 0), 1.57079633) * Quat.from_axis_angle(Vec3(0, 1, 0, 0), a)).normalized()
        _ = sc.add_capsule(b^, 0.25, 0.3, False)
    else:
        _ = sc.add_sphere(b^, 0.25, False)
    for _ in range(30):
        sc.step_soft(1.0 / 60.0, Vec3(0, -9.8, 0, 0))
    if push > 0:
        sc.bset.bodies[1].set_velocity(Vec3(push, 0, 0, 0), Vec3(0, 0, 0, 0))
    var x0 = sc.bset.bodies[1].position()[0]
    for _ in range(210):
        sc.step_soft(1.0 / 60.0, Vec3(0, -9.8, 0, 0))
    var p = sc.bset.bodies[1].position()
    return (p[1], p[0] - x0)


def _floor(mut s: Suite) raises:
    for capsule in [False, True]:
        var who = "capsule" if capsule else "ball"
        for deg in [Real(0), 17, 45]:
            var want = _run(False, capsule, deg, 0)[0]
            var got = _run(True, capsule, deg, 0)[0]
            s.almost(Float64(got), Float64(want), "a " + who + " turned " + String(deg) + " rests on a hull as on a box", tol=1e-3)
            for push in [Real(0.5), 2]:
                var far = _run(False, capsule, deg, push)[1]
                var way = _run(True, capsule, deg, push)[1]
                s.check(
                    abs(way - far) < 0.01 * far and far > push * 2,
                    "a " + who + " turned " + String(deg) + " pushed at " + String(push) + " rolls as far: "
                    + String(way) + " and " + String(far),
                )


def _rolloff(mut s: Suite) raises:
    var h = _box(Vec3(1, 1, 1, 0))
    var ex = Vec3(1, 0, 0, 0)
    var ey = Vec3(0, 1, 0, 0)
    var ez = Vec3(0, 0, 1, 0)
    var o = Vec3(0, 0, 0, 0)
    comptime R: Real = 0.25
    for path in range(2):
        var last = Vec3(0, -1, 0, 0)
        var jump = Real(0)
        var off = Real(0)
        for k in range(1201):
            # 0.3 m over the top, 90 degrees round the edge (or the corner), 0.3 m down the side
            var u = Real(k) / 400
            var out = ex if path == 0 else normalize(Vec3(1, 0, 1, 0))
            var rim = Vec3(1, 1, 0, 0) if path == 0 else Vec3(1, 1, 1, 0)
            var c: Vec3
            var n: Vec3
            if u < 1:
                n = ey
                c = rim + ey * R - out * (0.3 * (1 - u))
            elif u < 2:
                var a = (u - 1) * 1.5707963
                n = ey * cos(a) + out * sin(a)
                c = rim + n * R
            else:
                n = out
                c = rim + out * R - ey * (0.3 * (u - 2))
            var m = round_hull_manifold(c, ey, 0, R + 0.01, h, o, ex, ey, ez)
            if not m.hit:
                off = 9
                break
            off = max(off, length(m.normal + n))
            jump = max(jump, length(m.normal - last))
            last = m.normal
        var what = "an edge" if path == 0 else "a corner"
        s.check(jump < 0.006, "round " + what + " the normal turns at most 0.34 degrees a step of 0.225, most " + String(jump))
        s.check(off < 2e-3, "and points from the ball to the hull, worst " + String(off))


def _lying(mut s: Suite) raises:
    var ex = Vec3(1, 0, 0, 0)
    var ey = Vec3(0, 1, 0, 0)
    var ez = Vec3(0, 0, 1, 0)
    var o = Vec3(0, 0, 0, 0)
    var h = _box(Vec3(1, 1, 1, 0))
    for lean in [Real(0), 0.001, 0.02, -0.02]:
        var ax = normalize(Vec3(1, lean, 0, 0))
        var m = round_hull_manifold(Vec3(0, 1.1 + 0.4 * abs(lean), 0, 0), ax, 0.4, 0.12, h, o, ex, ey, ez)
        s.check(m.count == 2 and abs(m.points[0][0] - m.points[1][0]) > 0.79, "a capsule on a face, lean " + String(lean) + ": both ends")
        var x = Vec3(1.1, 1.1 + 0.4 * abs(lean), 0, 0)
        m = round_hull_manifold(x, ax, 0.4, 0.14, h, o, ex, ey, ez)
        var lo = min(m.points[0][0], m.points[1][0])
        var hi = max(m.points[0][0], m.points[1][0])
        s.check(m.count == 2 and abs(lo - 0.7) < 5e-3 and abs(hi - 1) < 5e-3, "over an edge: its end and the edge, " + String(lo) + " " + String(hi))
        # across a beam narrower than the capsule is long: neither end is over it
        m = round_hull_manifold(Vec3(0, 1.1 + 0.05 * abs(lean), 0, 0), ax, 0.4, 0.12, _box(Vec3(0.05, 1, 1, 0)), o, ex, ey, ez)
        s.check(m.count == 2 and abs(abs(m.points[0][0]) - 0.05) < 2e-3 and abs(abs(m.points[1][0]) - 0.05) < 2e-3, "across a beam: both edges of the beam")
    var up = round_hull_manifold(Vec3(0, 1.5, 0, 0), ey, 0.4, 0.12, h, o, ex, ey, ez)
    s.check(up.count == 1 and abs(up.depths[0] - 0.02) < 1e-5, "a capsule that stands has one")
    var a: Real = 0.0698  # 4 degrees
    var tilted = round_hull_manifold(Vec3(0, 1.1 + 0.4 * sin(a), 0, 0), Vec3(cos(a), sin(a), 0, 0), 0.4, 0.12, h, o, ex, ey, ez)
    s.check(tilted.count == 1 and tilted.points[0][0] < -0.39, "a capsule on one end, the other out of reach, has one")
    # a roof of two faces 4 degrees apart: the ends hang over the slopes, the ridge holds the middle
    var roof = List[Real]()
    for sx in [-1, 1]:
        for sz in [-1, 1]:
            for y in [Real(-1), 1 - 0.035]:
                roof.append(Real(sx))
                roof.append(y)
                roof.append(Real(sz))
    for sz in [-1, 1]:
        roof.append(0)
        roof.append(1)
        roof.append(Real(sz))
    var m = round_hull_manifold(Vec3(0, 1.09, 0, 0), ex, 0.4, 0.12, HullShape(roof), o, ex, ey, ez)
    var top = Real(0)
    for k in range(m.count):
        top = max(top, m.depths[k])
    s.almost(Float64(top), 0.03, "a capsule over a blunt ridge is held by the ridge", tol=1e-4)
    # slopes of 10 degrees: the ends are 7 cm above them and no contact
    for i in range(len(roof) // 3):
        if roof[3 * i] != 0 and roof[3 * i + 1] > 0:
            roof[3 * i + 1] = 1 - 0.176
    m = round_hull_manifold(Vec3(0, 1.09, 0, 0), ex, 0.4, 0.3, HullShape(roof), o, ex, ey, ez)
    var wide = Real(0)
    for k in range(m.count):
        wide = max(wide, abs(m.points[k][0]))
    s.check(m.count > 0 and wide < 0.03, "over a sharper one it touches the ridge only, farthest " + String(wide))


def main() raises:
    var s = Suite("round_hull")
    _nearest_pairs(s)
    _inside(s)
    _stuck(s)
    _without_faces(s)
    _along_an_edge(s)
    _floor(s)
    _rolloff(s)
    _lying(s)
    s.finish()
