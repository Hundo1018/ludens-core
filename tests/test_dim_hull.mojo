# tier: integration
"""Convex polyhedra in `World[3]` (ROADMAP 17.107 step 3).

  1. Building: a cube, a brick turned in its cloud, a tetrahedron, a wedge, a
     cube with points inside, on its faces and doubled. Faces, edges, mass and
     inertia; a cloud without volume is refused.
  2. 400 random clouds: closed (Euler), every point inside, every loop
     counterclockwise and in its plane, both faces of an edge know it, the
     body frame's centre of mass at the origin and its inertia diagonal.
  3. Contacts of 20,000 random pairs (hull against hull, box, capsule, ball)
     against GJK: a hit exactly when the gap is below the speculative
     distance, the deepest point has the pair's gap; of an overlapping pair,
     moving one out by the
     depth parts the two; the points are within their depth of both.
  4. A cube made as a hull against `Shape3.box`: at rest, sliding and thrown.
  5. At rest: tetrahedron, wedge, a 1 mm sheet, a needle 100 times as long as
     thick, a 32-sided drum, from 1 cm to 10 m: they stop and sleep.
  6. A tower of 10 bricks and one of 10 drums stand for 10 s. 200 shards fall
     into a box: none gets out, none is 3 cm in the floor.
  7. Shot at a 5 cm wall at 100 .. 600 m/s: none gets through.
  8. A hull of another world is refused, and any by a `MixedWorld`. Two runs of a heap give one hash.
"""

from std.math import cos, sin, sqrt
from harness.runner import Suite
from geometry.vec import Real, Vec3, dot, cross
from geometry.quat import Quat
from geometry.gjk_distance import convex_distance
from geometry.polytope import convex_hull
from collision.collider_set import ShapeKind
from physics2d.collide3d import collide3
from physics2d.dim_mixed import MixedWorld
from physics2d.dim_world import BodyId, World
from physics2d.hull3 import Hull3
from physics2d.motion import Motion
from physics2d.shape3d import Shape3

comptime DT: Real = 1.0 / 60.0
comptime SPEC: Real = 0.02


struct Dice(Copyable, Movable):
    var state: UInt64

    def __init__(out self, seed: UInt64):
        self.state = seed

    def next(mut self, lo: Real, hi: Real) -> Real:
        self.state = self.state * 6364136223846793005 + 1442695040888963407
        return lo + (hi - lo) * Real(Int((self.state >> 33) % 1000003)) / Real(1000003)


def turned(mut d: Dice) -> Quat:
    return Quat(d.next(-1, 1), d.next(-1, 1), d.next(-1, 1), d.next(-1, 1)).normalized()


def brick(hx: Real, hy: Real, hz: Real, q: Quat = Quat.identity(), at: Vec3 = Vec3(0, 0, 0, 0)) -> List[Vec3]:
    var out = List[Vec3]()
    for k in range(8):
        var p = Vec3(hx if k & 1 else -hx, hy if k & 2 else -hy, hz if k & 4 else -hz, 0)
        out.append(q.rotate(p) + at)
    return out^


def refused(cloud: List[Vec3]) -> Bool:
    try:
        _ = Hull3(cloud)
    except:
        return True
    return False


def shape_is(h: Hull3, v: Int, e: Int, f: Int) -> Bool:
    return len(h.v) == v and len(h.edges) == e and len(h.normal) == f


def building(mut s: Suite) raises:
    var cube = Hull3(brick(0.5, 0.5, 0.5))
    s.check(shape_is(cube, 8, 12, 6), "a cube has 8 vertices, 12 edges, 6 faces")
    s.almost(Float64(cube.volume), 1, "its volume", tol=1e-6)
    s.almost(Float64(cube.inertia[0]), 1.0 / 6, "its inertia", tol=1e-6)
    s.check(abs(cube.inner - 0.5) < 1e-6 and abs(cube.outer - 0.8660254) < 1e-6, "its inner and outer radius")
    var q = Quat.from_euler(0.4, 0.9, -0.3)
    var at = Vec3(3, -2, 5, 0)
    var b = Hull3(brick(0.2, 0.5, 1, q, at))
    s.check(shape_is(b, 8, 12, 6), "a brick turned and moved in its cloud, too")
    var o = b.center - at
    s.check(sqrt(dot(o, o)) < 1e-5, "its centre of mass is found")
    var want = List[Real]()
    for k in range(3):
        want.append(b.inertia[k] / b.volume)
    sort(want)
    s.check(abs(want[0] / Real(0.29 / 3) - 1) < 1e-4 and abs(want[1] / Real(1.04 / 3) - 1) < 1e-4 and abs(want[2] / Real(1.25 / 3) - 1) < 1e-4, "and its principal inertia")
    var most: Real = 0
    for p in b.v:
        var c = b.turn.rotate(p) + b.center
        var near = Real.max
        for r in brick(0.2, 0.5, 1, q, at):
            var d = c - r
            near = min(near, sqrt(dot(d, d)))
        most = max(most, near)
    s.check(most < 2e-6, "`turn` and `center` put its vertices back, within " + String(most))
    var tetra = List[Vec3]([Vec3(0, 0, 0, 0), Vec3(1, 0, 0, 0), Vec3(0, 1, 0, 0), Vec3(0, 0, 1, 0)])
    var t = Hull3(tetra)
    s.check(shape_is(t, 4, 6, 4), "a tetrahedron")
    s.almost(Float64(t.volume), 1.0 / 6, "its volume", tol=1e-6)
    var wedge = List[Vec3]([Vec3(0, 0, 0, 0), Vec3(2, 0, 0, 0), Vec3(0, 1, 0, 0), Vec3(0, 0, 1, 0), Vec3(2, 0, 1, 0), Vec3(0, 1, 1, 0)])
    s.check(shape_is(Hull3(wedge), 6, 9, 5), "a wedge")
    var full = brick(0.5, 0.5, 0.5)
    for x in range(5):
        for y in range(5):
            for z in range(5):
                full.append(Vec3(Real(x) / 4 - 0.5, Real(y) / 4 - 0.5, Real(z) / 4 - 0.5, 0))
    s.check(shape_is(Hull3(full), 8, 12, 6), "points on and in a cube, some of them twice, leave the cube")
    s.check(refused(List[Vec3]([Vec3(0, 0, 0, 0), Vec3(1, 0, 0, 0), Vec3(0, 1, 0, 0)])), "3 points are refused")
    var sheet = List[Vec3]()
    for k in range(9):
        sheet.append(Vec3(Real(k % 3), Real(k // 3), 0, 0))
    s.check(refused(sheet), "points in one plane are refused")
    var bad = brick(1, 1, 1)
    bad[3][1] = Real.max * 2
    s.check(refused(bad), "a point at infinity is refused")
    var d = Dice(3)
    var many = List[Vec3]()
    for _ in range(300):
        many.append(turned(d).rotate(Vec3(1, 0, 0, 0)))
    s.check(refused(many), "more than 64 vertices are refused")


def random_clouds(mut s: Suite) raises:
    var d = Dice(17)
    var open = 0
    var outside: Real = 0
    var loops = 0
    var edges = 0
    var middle: Real = 0
    var mixed: Real = 0
    for k in range(400):
        var size = Real(10) ** d.next(-2, 1)
        var squash = Vec3(1, Real(10) ** d.next(-2, 0), Real(10) ** d.next(-1, 0), 0)
        var q = turned(d)
        var cloud = List[Vec3]()
        for _ in range(4 + k % 28):
            var p = Vec3(d.next(-1, 1), d.next(-1, 1), d.next(-1, 1), 0)
            if k % 2 == 0:
                p = p / sqrt(dot(p, p) + 1e-6)
            cloud.append(q.rotate(p * squash * size) + Vec3(size, 0, 0, 0))
        var h = Hull3(cloud)
        var nf = len(h.normal)
        open += Int(len(h.v) - len(h.edges) + nf != 2)
        for c in cloud:
            var p = h.turn.conjugate().rotate(c - h.center)
            for f in range(nf):
                outside = max(outside, (dot(h.normal[f], p) - h.offset[f]) / size)
        for f in range(nf):
            var n = h.start[f + 1] - h.start[f]
            var sum = Vec3(0, 0, 0, 0)
            for i in range(n):
                var a = h.v[h.loop[h.start[f] + i]]
                var b = h.v[h.loop[h.start[f] + (i + 1) % n]]
                sum += cross(a, b)
                loops += Int(abs(dot(h.normal[f], a) - h.offset[f]) > 3e-4 * size)
            loops += Int(n < 3 or dot(sum, h.normal[f]) <= 0)
        for e in h.edges:
            for w in range(2):
                var f = e.left if w == 0 else e.right
                var a = e.a if w == 0 else e.b
                var b = e.b if w == 0 else e.a
                var found = False
                for i in range(h.start[f], h.start[f + 1]):
                    var j = i + 1 if i + 1 < h.start[f + 1] else h.start[f]
                    found = found or (h.loop[i] == a and h.loop[j] == b)
                edges += Int(not found)
        var flat = List[Float64]()
        for p in h.v:
            for j in range(3):
                flat.append(Float64(p[j]))
        var again = convex_hull(flat)
        var com = again.centroid()
        var t = again.inertia_tensor()
        for j in range(3):
            middle = max(middle, abs(Real(com[j])) / size)
            mixed = max(mixed, abs(Real(t[3 + j] / max(t[0], max(t[1], t[2])))))
            mixed = max(mixed, abs(Real(t[j] / Float64(h.inertia[j]) - 1)))
    s.check(open == 0, "400 random hulls are closed")
    s.check(outside < 1.1e-4, "no point is outside by more than what a face may bulge, by " + String(outside) + " of the size")
    s.check(loops == 0, "their loops run counterclockwise in their planes, wrong: " + String(loops))
    s.check(edges == 0, "both faces of an edge have it in their loop, not so: " + String(edges))
    s.check(middle < 1e-4 and mixed < 1e-3, "origin at the centre of mass, axes principal: off by " + String(middle) + ", " + String(mixed))


def points(s: Shape3) -> List[Vec3]:
    """Of the shape without its radius, in the world."""
    var out = List[Vec3]()
    if s.kind == ShapeKind.hull:
        for p in s.poly().v:
            out.append(s.c + s.turned(p))
    elif s.kind == ShapeKind.sphere:
        out.append(s.c)
    elif s.kind == ShapeKind.capsule:
        out.append(s.c - s.a1 * s.h[1])
        out.append(s.c + s.a1 * s.h[1])
    else:
        for p in brick(s.h[0], s.h[1], s.h[2]):
            out.append(s.c + s.turned(p))
    return out^


def radius(s: Shape3) -> Real:
    return s.r if s.kind == ShapeKind.sphere or s.kind == ShapeKind.capsule else Real(0)


def random_cloud(mut d: Dice, n: Int, size: Real) -> List[Vec3]:
    var squash = Vec3(1, d.next(0.1, 1), d.next(0.1, 1), 0)
    var cloud = List[Vec3]()
    for _ in range(n):
        var p = Vec3(d.next(-1, 1), d.next(-1, 1), d.next(-1, 1), 0)
        cloud.append(p * squash * (size / sqrt(dot(p, p) + 1e-6)))
    return cloud^


def pairs(mut s: Suite) raises:
    var d = Dice(99)
    var w = World[3](Vec3(0, 0, 0, 0))
    var hulls = List[Shape3]()
    for k in range(200):
        if k % 5 == 0:
            hulls.append(w.hull(Hull3(brick(d.next(0.1, 1), d.next(0.1, 1), d.next(0.1, 1)))))
        else:
            hulls.append(w.hull(Hull3(random_cloud(d, 4 + k % 29, d.next(0.3, 1.2)))))
    for other in range(4):
        var hits = 0
        var lapped = 0
        var wrong = 0
        var off: Real = 0
        var stuck = 0
        var beside = 0
        for k in range(5000):
            var b = hulls[Int(d.next(0, 199.9))]
            var a = hulls[Int(d.next(0, 199.9))]
            if other == 1:
                a = Shape3.box(d.next(0.1, 1), d.next(0.1, 1), d.next(0.1, 1))
            elif other == 2:
                a = Shape3.capsule(d.next(0.05, 0.5), d.next(0, 1))
            elif other == 3:
                a = Shape3.sphere(d.next(0.05, 1))
            var qa = turned(d)
            var qb = turned(d)
            if k % 4 == 0:  # face to face, or nearly
                qb = qa * Quat.from_axis_angle(Vec3(0, 0, 1, 0), d.next(0, 3))
                if k % 8 == 0:
                    qb = (qb * Quat.from_axis_angle(Vec3(1, 0, 0, 0), d.next(-0.1, 0.1))).normalized()
            var way = turned(d).rotate(Vec3(1, 0, 0, 0))
            a = a.placed(Vec3(0, 0, 0, 0), qa)
            b = b.placed(way * 5, qb)
            # to a gap from -0.1 to 0.03
            var g = convex_distance(points(a), radius(a), points(b), radius(b))
            var want = d.next(-0.1, 0.03)
            for _ in range(30):
                var step = (g.dist - want) / max(dot(way, g.normal), Real(0.2))
                b.c = b.c - way * step
                g = convex_distance(points(a), radius(a), points(b), radius(b))
                if g.dist < 0.001:
                    break
            if d.next(0, 1) < 0.5 and g.dist <= 0.001:
                b.c = b.c - way * d.next(0, 0.05)
                g = convex_distance(points(a), radius(a), points(b), radius(b))
            var flip = k % 2 == 1
            var m = collide3(b, a, SPEC) if flip else collide3(a, b, SPEC)
            var n = -m.normal if flip else m.normal
            if abs(g.dist - SPEC) > 1e-4 and (m.count > 0) != (g.dist < SPEC):
                wrong += 1
            if m.count == 0:
                continue
            hits += 1
            var deep = -Real.max
            for j in range(m.count):
                deep = max(deep, m.depths[j])
            if g.dist > 1e-4:
                off = max(off, abs(deep + g.dist))
            elif deep > 0:
                lapped += 1
                var out = b
                out.c = b.c + n * (deep + 1e-4)
                var after = convex_distance(points(a), radius(a), points(out), radius(out))
                stuck += Int(after.overlap)  # GJK has no depth for shapes without a radius
            for j in range(m.count):
                var at = List[Vec3]([m.points[j]])
                var ga = convex_distance(points(a), radius(a), at, 0).dist
                var gb = convex_distance(points(b), radius(b), at, 0).dist
                beside += Int(max(ga, gb) > abs(m.depths[j]) + 1e-3)
        var name = String(["hull", "box", "capsule", "ball"][other])
        s.check(hits > 2000 and lapped > 500, "5000 pairs hull and " + name + ": enough touch")
        s.check(wrong == 0, "hit or miss as GJK, not so: " + String(wrong))
        s.check(off < 1e-4, "the deepest point has the gap, off by " + String(off))
        s.check(stuck == 0, "moved out by the depth they are apart, not so: " + String(stuck))
        # deep in, a corner can stick out beside the face it is under
        s.check(beside <= 5, "a point is within its depth of both, but for 5 of 5000 at most; not so: " + String(beside))
    _ = w^  # it owns the hulls


def ground(mut w: World[3], size: Real = 1) raises:
    _ = w.add_body(Shape3.box(20 * size, size, 20 * size), Vec3(0, -size, 0, 0), Quat.identity(), Motion.static, 1)


def drop(mut w: World[3], h: Hull3, shape: Shape3, at: Vec3, q: Quat = Quat.identity(), density: Real = 500) raises -> BodyId:
    """Puts the hull as its cloud was, turned by `q`, moved to `at`."""
    return w.add_body(shape, at + q.rotate(h.center), (q * h.turn).normalized(), Motion.dynamic, density)


def lowest(w: World[3], id: BodyId) -> Real:
    var low = Real.max
    var i = id.slot
    for v in w.shape[i].poly().v:
        low = min(low, (w.c[i] + w.q[i].rotate(v))[1])
    return low


def as_box(mut s: Suite) raises:
    var cube = Hull3(brick(0.5, 0.5, 0.5))
    for way in range(3):  # at rest, sliding, thrown
        var a = World[3](Vec3(0, -10, 0, 0))
        var b = World[3](Vec3(0, -10, 0, 0))
        ground(a)
        ground(b)
        var hull = a.hull(cube.copy())
        var q = Quat.from_axis_angle(Vec3(0, 0, 1, 0), 0.7) if way == 2 else Quat.identity()
        var at = Vec3(0, Real(3) if way == 2 else Real(0.5), 0, 0)
        var x = drop(a, cube, hull, at, q)
        var y = b.add_body(Shape3.box(0.5, 0.5, 0.5), at, q, Motion.dynamic, 500)
        var v = Vec3(Real(0) if way == 0 else Real(4), 0, 0, 0)
        a.set_velocity(x, v, Vec3(0, 0, 0, 0))
        b.set_velocity(y, v, Vec3(0, 0, 0, 0))
        for _ in range(360):
            a.step(DT)
            b.step(DT)
        var o = a.c[x.slot] - b.c[y.slot]
        var name = String(["at rest", "sliding", "thrown"][way])
        s.check(sqrt(dot(o, o)) < (Real(0.3) if way == 2 else Real(0.02)), String(t"a cube hull {name} ends where the box does, off {sqrt(dot(o, o))}"))
        s.check(a.is_sleeping(x) and b.is_sleeping(y), "both sleep, " + name)
        _ = a^


def drum(sides: Int, r: Real, hy: Real) -> List[Vec3]:
    var out = List[Vec3]()
    for k in range(sides):
        var t = Real(k) * Real(6.2831853) / Real(sides)
        out.append(Vec3(r * cos(t), -hy, r * sin(t), 0))
        out.append(Vec3(r * cos(t), hy, r * sin(t), 0))
    return out^


def rest(mut s: Suite) raises:
    for size in [Real(0.01), Real(0.1), Real(1), Real(10)]:
        for kind in range(5):
            var cloud: List[Vec3]
            if kind == 0:
                cloud = [Vec3(1, 1, 1, 0) * (size / 2), Vec3(1, -1, -1, 0) * (size / 2), Vec3(-1, 1, -1, 0) * (size / 2), Vec3(-1, -1, 1, 0) * (size / 2)]
            elif kind == 1:
                cloud = [Vec3(-1, 0, -1, 0) * (size / 2), Vec3(1, 0, -1, 0) * (size / 2), Vec3(-1, 0, 1, 0) * (size / 2), Vec3(1, 0, 1, 0) * (size / 2), Vec3(-1, 1, -1, 0) * (size / 2), Vec3(-1, 1, 1, 0) * (size / 2)]
            elif kind == 2:
                cloud = brick(size / 2, max(size / 200, Real(0.0005)), size / 2)
            elif kind == 3:
                cloud = brick(size / 2, size / 200, size / 200)
            else:
                cloud = drum(32, size / 2, size / 4)
            var h = Hull3(cloud)
            var w = World[3](Vec3(0, -10, 0, 0))
            ground(w, max(size, 1))
            var shape = w.hull(h.copy())
            var id = drop(w, h, shape, Vec3(0, size, 0, 0), Quat.from_axis_angle(Vec3(0.6, 0, 0.8, 0), 0.4))
            var slept = -1
            for k in range(900):
                w.step(DT)
                if slept < 0 and w.is_sleeping(id):
                    slept = k
            var name = String(["tetrahedron", "wedge", "sheet", "needle", "drum"][kind])
            var low = lowest(w, id)
            s.check(slept >= 0, String(t"a {name} of {size} m comes to rest and sleeps"))
            s.check(abs(low) < 0.006, String(t"a {name} of {size} m lies on the floor, off {low}"))
            _ = w^


def towers(mut s: Suite) raises:
    for kind in range(2):
        var h = Hull3(brick(0.5, 0.25, 0.25) if kind == 0 else drum(32, 0.4, 0.25))
        var w = World[3](Vec3(0, -10, 0, 0))
        ground(w)
        var shape = w.hull(h.copy())
        var top = List[BodyId]()
        for k in range(10):
            var q = Quat.from_axis_angle(Vec3(0, 1, 0, 0), Real(k % 2) * Real(1.5707964))
            top.append(drop(w, h, shape, Vec3(0, Real(0.25) + Real(k) * Real(0.5), 0, 0), q))
        for _ in range(600):
            w.step(DT)
        var c = w.c[top[9].slot]
        var name = String(["bricks", "drums"][kind])
        s.check(abs(c[1] - 4.75) < 0.05 and abs(c[0]) + abs(c[2]) < 0.05, String(t"a tower of 10 {name} stands for 10 s, its top at {c}"))
        s.check(w.is_sleeping(top[9]), "and sleeps, " + name)
        _ = w^


def heap(count: Int) raises -> Tuple[UInt64, Real, Int, Real]:
    """Shards in an open box 4 m wide: hash, lowest point, how many are out, fastest."""
    var d = Dice(5)
    var w = World[3](Vec3(0, -10, 0, 0))
    ground(w)
    for k in range(4):
        var at = Vec3(0, 5, 0, 0)
        at[0 if k < 2 else 2] = Real(2.5) if k % 2 == 0 else Real(-2.5)
        _ = w.add_body(Shape3.box(Real(0.5) if k < 2 else Real(3), 5, Real(3) if k < 2 else Real(0.5)), at, Quat.identity(), Motion.static, 1)
    var ids = List[BodyId]()
    for k in range(count):
        var h = Hull3(random_cloud(d, 4 + k % 20, d.next(0.1, 0.4)))
        var shape = w.hull(h.copy())
        ids.append(drop(w, h, shape, Vec3(d.next(-1.4, 1.4), 0.6 + Real(k) * Real(0.04), d.next(-1.4, 1.4), 0), turned(d)))
    for _ in range(600):
        w.step(DT)
    var low = Real.max
    var out = 0
    var fast: Real = 0
    for id in ids:
        var c = w.c[id.slot]
        low = min(low, lowest(w, id))
        out += Int(abs(c[0]) > 2 or abs(c[2]) > 2 or c[1] < -0.03)
        fast = max(fast, sqrt(dot(w.v[id.slot], w.v[id.slot])))
    var hash = w.hash()
    _ = w^
    return (hash, low, out, fast)


def heaps(mut s: Suite) raises:
    var a = heap(200)
    s.check(a[2] == 0, String(t"200 shards stay in the box, out: {a[2]}"))
    # light shards under heavy ones: boxes of the same sizes are pressed in 1.8 cm
    s.check(a[1] > -0.03, String(t"none is 3 cm in the floor, lowest {a[1]}"))
    s.check(a[3] < 0.5, String(t"they come to rest, fastest {a[3]}"))
    var b = heap(60)
    var c = heap(60)
    s.check(b[0] == c[0], "the same heap twice, the same hash")


def shots(mut s: Suite) raises:
    var d = Dice(17)
    var through = 0
    for k in range(60):
        var w = World[3](Vec3(0, 0, 0, 0))
        _ = w.add_body(Shape3.box(0.025, 5, 5), Vec3(0, 0, 0, 0), Quat.identity(), Motion.static, 1)
        var h = Hull3(random_cloud(d, 4 + k % 20, d.next(0.05, 0.5)))
        var shape = w.hull(h.copy())
        var id = drop(w, h, shape, Vec3(-3 + d.next(0, 1), 0, 0, 0), turned(d))
        w.set_velocity(id, Vec3(100 + Real(k % 6) * 100, 0, 0, 0), Vec3(d.next(-20, 20), d.next(-20, 20), d.next(-20, 20), 0))
        for _ in range(20):
            w.step(DT)
        through += Int(w.c[id.slot][0] > 0)
        _ = w^
    s.check(through == 0, String(t"60 shots at 100 .. 600 m/s at a 5 cm wall, through: {through}"))


def strangers(mut s: Suite) raises:
    var a = World[3](Vec3(0, -10, 0, 0))
    var b = World[3](Vec3(0, -10, 0, 0))
    var shape = a.hull(Hull3(brick(0.5, 0.5, 0.5)))
    var said = False
    try:
        _ = b.add_body(shape, Vec3(0, 0, 0, 0), Quat.identity(), Motion.dynamic, 1)
    except:
        said = True
    s.check(said, "a hull of another world is refused")
    var m = MixedWorld(Vec3(0, -10, 0, 0))
    var told = False
    try:
        _ = m.add_3d(m.w3.hull(Hull3(brick(0.5, 0.5, 0.5))), Vec3(0, 0, 0, 0), Quat.identity(), Motion.dynamic)
    except:
        told = True
    s.check(told, "a MixedWorld refuses a hull: it has no shadow and no section of one yet")
    _ = a^
    _ = m^


def main() raises:
    var s = Suite("dim_hull")
    building(s)
    random_clouds(s)
    pairs(s)
    as_box(s)
    rest(s)
    towers(s)
    heaps(s)
    shots(s)
    strangers(s)
    s.finish()
