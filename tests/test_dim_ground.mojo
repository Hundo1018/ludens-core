# tier: integration
"""Static triangle meshes and height fields in `World[3]` (ROADMAP 17.107 step 3).

  1. 20,000 random pairs of a ball, box, capsule or hull and one triangle
     against GJK: a hit exactly when the gap is below the speculative
     distance, with the pair's gap; moved out by the depth, the two are apart.
  2. Sliding at 1 .. 20 m/s over a flat floor cut into triangles of 0.1 to
     1 m, against one box as the floor: the same speed and height.
  3. A box made of 12 triangles against `Shape3.box`: as a floor, a ramp and a
     wall. What slides off its edge keeps its speed; bodies that fall between
     nine of them do not get inside.
  4. 200 mixed bodies on random hills, as a field and as a mesh: none gets through.
  5. Shot at 5 .. 100 m/s at a field, and at a mesh from above and below.
  6. A ball in a groove touches both sides, on a ridge it is held; a single
     triangle's edge and corner; a triangle without area is not there.
  7. Events: a box that slides over 100 triangles begins to touch once.
  8. What is refused; a mesh that is turned and one that moves; removing it
     wakes what lies on it; sensors and `overlaps`. Two runs give one hash.
"""

from std.math import sqrt
from geometry.trig import cos, sin
from harness.runner import Suite
from geometry.vec import Real, Vec3, dot, cross
from geometry.quat import Quat
from geometry.gjk import ConvexPoly
from geometry.gjk_distance import ConvexDistance, support_distance
from geometry.support import SupportBox
from collision.collider_set import ShapeKind
from collision.contact_events import ContactPhase
from collision.trimesh import HeightField, TriMesh
from physics2d.collide3d import collide3
from physics2d.collide_hull import hull_support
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


def shard(mut d: Dice, size: Real) raises -> Hull3:
    var pts = List[Vec3]()
    for _ in range(12):
        pts.append(Vec3(d.next(-size, size), d.next(-size, size), d.next(-size, size), 0))
    return Hull3(pts)


def soup(corners: List[Vec3]) raises -> TriMesh:
    """Three corners per triangle, none shared: as many exporters write it."""
    var v = List[Real]()
    var idx = List[Int]()
    for i in range(len(corners)):
        for k in range(3):
            v.append(corners[i][k])
        idx.append(i)
    return TriMesh(v, idx)


def hills(seed: UInt64, n: Int, cell: Real, high: Real) raises -> HeightField:
    var d = Dice(seed)
    var h = List[Real]()
    for _ in range(n * n):
        h.append(d.next(0, high))
    var half = Real(n - 1) * cell * Real(0.5)
    return HeightField(h, n, n, cell, -half, -half)


def crate(h: Vec3) raises -> TriMesh:
    var c = List[Vec3]()
    for k in range(3):
        for side in range(2):
            var o = Vec3(0, 0, 0, 0)
            var u = Vec3(0, 0, 0, 0)
            var w = Vec3(0, 0, 0, 0)
            o[k] = h[k] if side == 1 else -h[k]
            u[(k + 1) % 3] = h[(k + 1) % 3]
            w[(k + 2) % 3] = h[(k + 2) % 3]
            if side == 0:
                u = -u
            var p = [o - u - w, o + u - w, o + u + w, o - u + w]
            for i in [0, 1, 2, 0, 2, 3]:
                c.append(p[i])
    return soup(c)


def shape_of(mut w: World[3], kind: Int, size: Real, mut d: Dice) raises -> Shape3:
    if kind == 0:
        return Shape3.sphere(size)
    if kind == 1:
        return Shape3.box(size, size * d.next(0.4, 1), size * d.next(0.4, 1))
    if kind == 2:
        return Shape3.capsule(size * Real(0.6), size * d.next(0.3, 1))
    return w.hull(shard(d, size))


def apart(s: Shape3, tri: ConvexPoly[3]) -> ConvexDistance:
    """From the shape to the triangle, by GJK."""
    if s.kind == ShapeKind.box:
        return support_distance(SupportBox(s.c, s.a0, s.a1, s.a2, s.h), 0, tri, 0)
    if s.kind == ShapeKind.hull:
        return support_distance(hull_support(s), 0, tri, 0)
    var line = ConvexPoly[3]()
    line.add(s.c - s.a1 * (s.h[1] if s.kind == ShapeKind.capsule else Real(0)))
    if s.kind == ShapeKind.capsule:
        line.add(s.c + s.a1 * s.h[1])
    return support_distance(line, s.r, tri, 0)


def pairs(mut s: Suite) raises:
    var d = Dice(11)
    var names = ["ball", "box", "capsule", "hull"]
    for kind in range(4):
        var wrong = 0
        var hits = 0
        var worst: Real = 0
        var still = 0
        var deep = 0
        for _ in range(5000):
            var w = World[3](Vec3(0, 0, 0, 0))
            var size = d.next(0.05, 1)
            var a = shape_of(w, kind, size, d).placed(Vec3(d.next(-1, 1), d.next(-1, 1), d.next(-1, 1), 0), turned(d))
            var tri = ConvexPoly[3]()
            var c = List[Vec3]()
            for _ in range(3):
                c.append(Vec3(d.next(-1, 1), d.next(-1, 1), d.next(-1, 1), 0))
                tri.add(c[len(c) - 1])
            var g = w.mesh(soup(c)).placed(Vec3(0, 0, 0, 0), Quat.identity())
            var m = collide3(a, g, SPEC)
            var t = apart(a, tri)
            var gap = Real(0) if t.overlap else t.dist
            if abs(gap - SPEC) > 1e-4 and (m.count > 0) != (gap < SPEC):
                wrong += 1
            if m.count == 0:
                continue
            hits += 1
            var most = -Real.max
            for k in range(m.count):
                most = max(most, m.depths[k])
            if not t.overlap and gap > 1e-3:
                worst = max(worst, abs(most + gap))
            elif most > 0:
                deep += 1
                var b = a
                b.c = a.c - m.normal * (most + Real(1e-3))
                var u = apart(b, tri)
                still += Int(u.overlap or u.dist < 0)
            _ = w^
        s.check(wrong == 0 and hits > 1000, String(names[kind], ": a hit exactly when GJK's gap is below 2 cm (", hits, " hits, ", wrong, " wrong)"))
        s.check(worst <= 2e-4, String(names[kind], ": the deepest point has GJK's gap, within 0.2 mm"))
        s.check(still == 0 and deep > 300, String(names[kind], ": moved out by the depth it is apart (", deep, " overlaps, ", still, " still in)"))


def slide(kind: Int, cell: Real, speed: Real, as_field: Bool) raises -> Tuple[Real, Real, Real]:
    """Largest difference of speed (relative), of height and to the side from the box floor."""
    var n = Int(Real(24) / cell) + 1
    var ws = [World[3](Vec3(0, -9.81, 0, 0)), World[3](Vec3(0, -9.81, 0, 0))]
    var ids = List[BodyId]()
    for k in range(2):
        var floor: Shape3
        var y: Real = 0
        if k == 0:
            floor = Shape3.box(20, 1, 20)
            y = -1
        else:
            var h = HeightField(List[Real](length=n * n, fill=0), n, n, cell, -2, -2)
            floor = ws[1].field(h^) if as_field else ws[1].mesh(h.to_trimesh())
        _ = ws[k].add_body(floor, Vec3(0, y, 0, 0), Quat.identity(), .static)
        var sh: Shape3
        if kind == 3:
            sh = ws[k].hull(Hull3([Vec3(-0.3, -0.2, -0.3, 0), Vec3(0.3, -0.2, -0.3, 0), Vec3(0.3, -0.2, 0.3, 0), Vec3(-0.3, -0.2, 0.3, 0), Vec3(-0.2, 0.2, -0.2, 0), Vec3(0.2, 0.2, -0.2, 0), Vec3(0.2, 0.2, 0.2, 0), Vec3(-0.2, 0.2, 0.2, 0)]))
        elif kind == 2:
            sh = Shape3.capsule(0.25, 0.3)
        elif kind == 1:
            sh = Shape3.box(0.3, 0.2, 0.25)
        else:
            sh = Shape3.sphere(0.25)
        var q = Quat.from_axis_angle(Vec3(1, 0, 0, 0), Real(1.5707964)) if kind == 2 else Quat.identity()
        var up = -sh.placed(Vec3(0, 0, 0, 0), q).bounds()[0][1]
        var id = ws[k].add_body(sh, Vec3(0, up, 0.013, 0), q, .dynamic)
        ws[k].set_velocity(id, Vec3(speed, 0, speed * Real(0.11), 0), Vec3(0, 0, 0, 0))
        ws[k].friction[id.slot] = 0.1
        ids.append(id)
    var dv: Real = 0
    var dy: Real = 0
    var dz: Real = 0
    for _ in range(min(60, Int(Real(18) / speed / DT))):
        for k in range(2):
            ws[k].step(DT)
        var v0 = ws[0].v[ids[0].slot]
        var v1 = ws[1].v[ids[1].slot]
        dv = max(dv, sqrt(dot(v1 - v0, v1 - v0)) / speed)
        var o = ws[1].c[ids[1].slot] - ws[0].c[ids[0].slot]
        dy = max(dy, abs(o[1]))
        dz = max(dz, abs(o[2]))
    return (dv, dy, dz)


def seams(mut s: Suite) raises:
    var names = ["ball", "box", "capsule", "hull"]
    for kind in range(4):
        var dv: Real = 0
        var dy: Real = 0
        for as_field in [True, False]:
            for cell in [Real(0.1), Real(0.37), Real(1)]:
                for speed in [Real(1), Real(5), Real(20)]:
                    var r = slide(kind, cell, speed, as_field)
                    dv = max(dv, r[0])
                    dy = max(dy, r[1])
        s.check(dv <= 0.01, String(names[kind], ": slides over seams as over one box, speed within 1 %"))
        s.check(dy <= 1e-3, String(names[kind], ": and height within 1 mm"))


def crates(mut s: Suite) raises:
    var worst: Real = 0
    var corner: Real = 0
    var asleep = 0
    var n = 0
    # floor, ramp of 20 degrees, floor against a wall
    for scene in range(3):
        for kind in range(3):
            var at = [Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0)]
            for k in range(2):
                var w = World[3](Vec3(0, -9.81, 0, 0) if scene < 2 else Vec3(6, -9.81, 0, 0))
                var h = Vec3(2, 0.5, 2, 0)
                var q = Quat.from_axis_angle(Vec3(0, 0, 1, 0), Real(0.35) if scene == 1 else Real(0))
                _ = w.add_body(Shape3.box(2, 0.5, 2) if k == 0 else w.mesh(crate(h)), Vec3(0, -0.5, 0, 0), q, .static)
                if scene == 2:
                    _ = w.add_body(Shape3.box(0.5, 2, 2) if k == 0 else w.mesh(crate(Vec3(0.5, 2, 2, 0))), Vec3(1, 1, 0, 0), Quat.identity(), .static)
                var sh = Shape3.box(0.2, 0.15, 0.2)
                if kind == 1:
                    sh = Shape3.sphere(0.2)
                elif kind == 2:
                    sh = Shape3.capsule(0.15, 0.2)
                var lie = Quat.from_axis_angle(Vec3(1, 0, 0, 0), Real(1.5707964)) if kind == 2 else q
                if scene == 1 and kind > 0:
                    continue
                var up = q.rotate(Vec3(0, 1, 0, 0))
                var b = w.add_body(sh, up * (Real(0.7) if kind == 1 else Real(0.65)) + Vec3(0, -0.5, 0, 0), lie, .dynamic)
                for _ in range(300):
                    w.step(DT)
                at[k] = w.c[b.slot]
                asleep += Int(k == 1 and not w.awake[b.slot])
            if scene == 1 and kind > 0:
                continue
            n += 1
            var o = at[1] - at[0]
            if scene == 2 and kind == 2:
                corner = sqrt(dot(o, o))
            else:
                worst = max(worst, sqrt(dot(o, o)))
    s.check(worst <= 1e-3, "a box of 12 triangles as floor, ramp and wall: at rest within 1 mm of the same box")
    # it rolls against the wall and stays turned by up to 2 degrees about the vertical, on either floor
    s.check(corner <= 0.012, "and a capsule that rolled against the wall within 12 mm: " + String(corner))
    s.eqi(asleep, n, "and everything on it sleeps")


def blocks(mut s: Suite) raises:
    var slowest: Real = 9
    var hop: Real = 0
    for kind in range(4):
        var w = World[3](Vec3(0, -9.81, 0, 0))
        _ = w.add_body(w.mesh(crate(Vec3(1, 0.5, 1, 0))), Vec3(0, -0.5, 0, 0), Quat.identity(), .static)
        var d = Dice(3)
        var sh = Shape3.sphere(0.2)
        if kind == 1:
            sh = Shape3.box(0.2, 0.2, 0.2)
        elif kind == 2:
            sh = Shape3.capsule(0.2, 0.2)
        elif kind == 3:
            sh = w.hull(shard(d, 0.3))
        var b = w.add_body(sh, Vec3(0, -sh.bounds()[0][1], 0.1, 0), Quat.identity(), .dynamic)
        w.friction[b.slot] = 0
        w.set_velocity(b, Vec3(1.5, 0, 0, 0), Vec3(0, 0, 0, 0))
        for _ in range(75):
            w.step(DT)
            slowest = min(slowest, w.v[b.slot][0])
            hop = max(hop, w.v[b.slot][1])
        _ = w^
    s.check(slowest > 1.45, String("slides off a block without losing speed (", slowest, " of 1.5 m/s)"))
    s.check(hop < 0.05, String("and without a hop (", hop, " m/s)"))

    var inside = 0
    var under = 0
    var d = Dice(8)
    var w = World[3](Vec3(0, -9.81, 0, 0))
    var flat = HeightField(List[Real](length=144, fill=0), 12, 12, 1, -5.5, -5.5)
    _ = w.add_body(w.mesh(flat.to_trimesh()), Vec3(0, 0, 0, 0), Quat.identity(), .static)
    var half = Vec3(0.5, 1, 0.5, 0)
    var block = w.mesh(crate(half))
    for k in range(9):
        _ = w.add_body(block, Vec3(Real(k % 3) * Real(1.6) - Real(1.6), 1, Real(k // 3) * Real(1.6) - Real(1.6), 0), Quat.identity(), .static)
    var ids = List[BodyId]()
    for k in range(200):
        ids.append(w.add_body(shape_of(w, k % 4, d.next(0.1, 0.4), d), Vec3(d.next(-2, 2), d.next(3, 12), d.next(-2, 2), 0), turned(d), .dynamic))
    for _ in range(300):
        w.step(DT)
        for id in ids:
            var c = w.c[id.slot]
            for k in range(9):
                var o = c - Vec3(Real(k % 3) * Real(1.6) - Real(1.6), 1, Real(k // 3) * Real(1.6) - Real(1.6), 0)
                inside += Int(abs(o[0]) < half[0] and abs(o[1]) < half[1] and abs(o[2]) < half[2])
    for id in ids:
        var c = w.c[id.slot]
        under += Int(c[1] < 0 and abs(c[0]) < 5.5 and abs(c[2]) < 5.5)
    _ = w^
    s.eqi(inside, 0, "200 mixed bodies fall between 9 blocks made of triangles: none gets inside one")
    s.eqi(under, 0, "nor under the floor")


def below(h: HeightField, p: Vec3) raises -> Bool:
    """Is the point under the surface?"""
    var x = min(max((p[0] - h.ox) / h.cell, Real(0)), Real(h.nx - 1) - Real(1e-3))
    var z = min(max((p[2] - h.oz) / h.cell, Real(0)), Real(h.nz - 1) - Real(1e-3))
    var t = 2 * (Int(z) * (h.nx - 1) + Int(x))
    for k in range(2):
        var tri = h.tri(t + k)
        var a = tri.points[0]
        var u = tri.points[1] - a
        var v = tri.points[2] - a
        var o = p - a
        var det = u[0] * v[2] - u[2] * v[0]
        var i = (o[0] * v[2] - o[2] * v[0]) / det
        var j = (u[0] * o[2] - u[2] * o[0]) / det
        if i >= -1e-4 and j >= -1e-4 and i + j <= 1.0001:
            return p[1] < a[1] + u[1] * i + v[1] * j
    return False


def rain(seed: UInt64, as_mesh: Bool, n: Int, ticks: Int) raises -> Tuple[Int, Int, UInt64]:
    """Bodies under the surface, bodies that are not finite, the hash."""
    var d = Dice(seed)
    var w = World[3](Vec3(0, -9.81, 0, 0))
    var h = hills(seed * 7 + 1, 25, 1, 1.5)
    _ = w.add_body(w.mesh(h.to_trimesh()) if as_mesh else w.field(h.copy()), Vec3(0, 0, 0, 0), Quat.identity(), .static)
    for wall in range(4):
        var x = wall < 2
        var by: Real = 11 if wall % 2 == 0 else -11
        _ = w.add_body(Shape3.box(Real(1) if x else Real(12), 30, Real(12) if x else Real(1)), Vec3(by if x else 0, 0, 0 if x else by, 0), Quat.identity(), .static)
    var ids = List[BodyId]()
    for k in range(n):
        var sh = shape_of(w, k % 4, d.next(0.15, 0.5), d)
        ids.append(w.add_body(sh, Vec3(d.next(-8, 8), d.next(3, 14), d.next(-8, 8), 0), turned(d), .dynamic))
    for _ in range(ticks):
        w.step(DT)
    var under = 0
    var bad = 0
    for id in ids:
        var c = w.c[id.slot]
        bad += Int(not (c[0] == c[0] and c[1] == c[1] and c[2] == c[2]))
        under += Int(below(h, c))
    return (under, bad, w.hash())


def terrain(mut s: Suite) raises:
    for as_mesh in [False, True]:
        var under = 0
        var bad = 0
        for seed in range(2):
            var r = rain(UInt64(seed + 3), as_mesh, 200, 300)
            under += r[0]
            bad += r[1]
        var name = "a mesh" if as_mesh else "a field"
        s.eqi(under, 0, String("400 mixed bodies on hills that are ", name, ": centres under the surface"))
        s.eqi(bad, 0, String("and not finite, ", name))
    s.check(rain(9, True, 60, 200)[2] == rain(9, True, 60, 200)[2], "two runs give one hash")


def shots(mut s: Suite) raises:
    var names = ["at a field from above", "at a mesh from above", "at a mesh from below"]
    for way in range(3):
        var d = Dice(UInt64(way + 21))
        var through = 0
        for k in range(240):
            var w = World[3](Vec3(0, 0, 0, 0))
            var h = hills(UInt64(k + 1), 9, 0.7, 0.6)
            _ = w.add_body(w.field(h.copy()) if way == 0 else w.mesh(h.to_trimesh()), Vec3(0, 0, 0, 0), Quat.identity(), .static)
            var sh = shape_of(w, k % 4, d.next(0.05, 0.4), d)
            var up: Real = -1 if way == 2 else 1
            var speed = d.next(5, 100)
            var from_y = d.next(1.2, 3)
            var b = w.add_body(sh, Vec3(d.next(-1, 1), from_y if up > 0 else -from_y, d.next(-1, 1), 0), turned(d), .dynamic)
            w.set_velocity(b, Vec3(d.next(-0.3, 0.3) * speed, -up * speed, d.next(-0.3, 0.3) * speed, 0), Vec3(d.next(-10, 10), d.next(-10, 10), d.next(-10, 10), 0))
            for _ in range(60):
                w.step(DT)
                var c = w.c[b.slot]
                if abs(c[0]) > 2.7 or abs(c[2]) > 2.7:
                    break
                if below(h, c) == (up > 0):
                    through += 1
                    break
        s.eqi(through, 0, String("240 shots ", names[way], ": through"))


def corners(mut s: Suite) raises:
    var w = World[3](Vec3(0, -9.81, 0, 0))
    var groove: List[Vec3] = [Vec3(-2, 2, -2, 0), Vec3(0, 0, -2, 0), Vec3(0, 0, 2, 0), Vec3(-2, 2, -2, 0), Vec3(0, 0, 2, 0), Vec3(-2, 2, 2, 0), Vec3(2, 2, -2, 0), Vec3(0, 0, -2, 0), Vec3(0, 0, 2, 0), Vec3(2, 2, -2, 0), Vec3(0, 0, 2, 0), Vec3(2, 2, 2, 0)]
    _ = w.add_body(w.mesh(soup(groove)), Vec3(0, 0, 0, 0), Quat.identity(), .static)
    var ball = w.add_body(Shape3.sphere(0.5), Vec3(0.02, 1, 0.1, 0), Quat.identity(), .dynamic)
    for _ in range(240):
        w.step(DT)
    s.almost(Float64(w.c[ball.slot][1]), 0.5 * 1.41421356, "a ball in a groove of 90 degrees lies on both sides", tol=3e-3)
    s.almost(Float64(w.c[ball.slot][0]), 0, "in the middle", tol=3e-3)

    for k in range(3):
        # a ridge, an edge and a corner under the middle of a ball
        var c: List[Vec3]
        if k == 0:
            c = [Vec3(0, 0, -2, 0), Vec3(0, 0, 2, 0), Vec3(-2, -2, 0, 0), Vec3(0, 0, -2, 0), Vec3(0, 0, 2, 0), Vec3(2, -2, 0, 0)]
        elif k == 1:
            c = [Vec3(0, 0, -2, 0), Vec3(0, 0, 2, 0), Vec3(0, -2, 0, 0)]
        else:
            c = [Vec3(0, 0, 0, 0), Vec3(-1, -2, -1, 0), Vec3(1, -2, 1, 0)]
        var r = World[3](Vec3(0, 0, 0, 0))
        _ = r.add_body(r.mesh(soup(c)), Vec3(0, 0, 0, 0), Quat.identity(), .static)
        var b = r.add_body(Shape3.sphere(0.3), Vec3(0, 1, 0, 0), Quat.identity(), .dynamic)
        r.set_velocity(b, Vec3(0, -3, 0, 0), Vec3(0, 0, 0, 0))
        for _ in range(60):
            r.step(DT)
        var name = ["a ridge", "the edge of a triangle", "the corner of a triangle"]
        s.almost(Float64(r.c[b.slot][1]), 0.3, String("a ball dropped on ", name[k], " stops there"), tol=6e-3)

    var none = World[3](Vec3(0, -9.81, 0, 0))
    _ = none.add_body(none.mesh(soup([Vec3(-1, 0, 0, 0), Vec3(0, 0, 0, 0), Vec3(1, 0, 0, 0)])), Vec3(0, 0, 0, 0), Quat.identity(), .static)
    var falls = none.add_body(Shape3.box(0.3, 0.3, 0.3), Vec3(0, 0.5, 0, 0), Quat.identity(), .dynamic)
    for _ in range(60):
        none.step(DT)
    s.check(none.c[falls.slot][1] < -3, "a triangle without area holds nothing")


def events(mut s: Suite) raises:
    var w = World[3](Vec3(0, -9.81, 0, 0))
    w.events_on = True
    var h = HeightField(List[Real](length=61 * 11, fill=0), 61, 11, 0.2, -1, -1)
    _ = w.add_body(w.mesh(h.to_trimesh()), Vec3(0, 0, 0, 0), Quat.identity(), .static)
    var b = w.add_body(Shape3.box(0.25, 0.1, 0.25), Vec3(0, 0.1, 0, 0), Quat.identity(), .dynamic)
    w.friction[b.slot] = 0
    w.set_velocity(b, Vec3(8, 0, 0, 0), Vec3(0, 0, 0, 0))
    var began = 0
    var ended = 0
    var most = 0
    for _ in range(70):
        w.step(DT)
        most = max(most, len(w.events))
        for e in w.events:
            began += Int(e.kind == ContactPhase.began)
            ended += Int(e.kind == ContactPhase.ended)
    s.check(w.c[b.slot][0] > 9, "the box crossed 45 cells")
    s.eqi(began, 1, "a box that slides over triangles begins to touch once")
    s.eqi(ended, 0, "and never stops")
    s.eqi(most, 1, "one event a tick for the whole mesh")


def rest(mut s: Suite) raises:
    var w = World[3](Vec3(0, -9.81, 0, 0))
    var flat = HeightField(List[Real](length=25, fill=0), 5, 5, 1, -2, -2)
    var mesh = w.mesh(flat.to_trimesh())
    var field = w.field(flat.copy())
    var refused = 0
    for sh in [mesh, field]:
        try:
            _ = w.add_body(sh, Vec3(0, 0, 0, 0), Quat.identity(), .dynamic)
        except:
            refused += 1
    var other = World[3](Vec3(0, 0, 0, 0))
    try:
        _ = other.add_body(mesh, Vec3(0, 0, 0, 0), Quat.identity(), .static)
    except:
        refused += 1
    var mixed = MixedWorld(Vec3(0, -9.81, 0, 0))
    try:
        _ = mixed.add_3d(mesh, Vec3(0, 0, 0, 0), Quat.identity(), .static)
    except:
        refused += 1
    try:
        _ = w.mesh(TriMesh(List[Real](), List[Int]()))
    except:
        refused += 1
    try:
        _ = w.field(HeightField([Real(0)], 1, 1, 1))
    except:
        refused += 1
    try:
        _ = w.field(HeightField([Real(0), Real(0), Real(0), Real(0) / Real(0)], 2, 2, 1))
    except:
        refused += 1
    s.eqi(refused, 7, "refused: a mesh or field that is dynamic, of another world (also given to a MixedWorld), empty or not finite")

    var g = w.add_body(mesh, Vec3(0, 0, 0, 0), Quat.identity(), .kinematic)
    var b = w.add_body(Shape3.box(0.2, 0.2, 0.2), Vec3(0.1, 0.2, 0.1, 0), Quat.identity(), .dynamic)
    for _ in range(120):
        w.step(DT)
    s.check(not w.awake[b.slot], "a box on a mesh sleeps")
    s.check(w.overlaps(Shape3.sphere(0.3).placed(Vec3(1, 0.1, 1, 0), Quat.identity())), "`overlaps` sees the mesh")
    s.check(not w.overlaps(Shape3.sphere(0.3).placed(Vec3(1, 0.5, 1, 0), Quat.identity())), "and not beside it")
    w.set_velocity(g, Vec3(0, 1, 0, 0), Vec3(0, 0, 0, 0))
    for _ in range(60):
        w.step(DT)
    s.almost(Float64(w.c[b.slot][1]), 1.2, "a mesh that rises takes the sleeping box along", tol=0.03)
    w.set_velocity(g, Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0))
    for _ in range(120):
        w.step(DT)
    w.remove_body(g)
    for _ in range(30):
        w.step(DT)
    s.check(w.c[b.slot][1] < 0.6, "without the mesh it falls")

    # turned by 90 degrees the floor is a wall, solid from both sides
    var up = World[3](Vec3(0, 0, 0, 0))
    _ = up.add_body(up.mesh(flat.to_trimesh()), Vec3(3, 0, 0, 0), Quat.from_axis_angle(Vec3(0, 0, 1, 0), Real(1.5707964)), .static)
    var left = up.add_body(Shape3.box(0.2, 0.2, 0.2), Vec3(1, 0, 0, 0), Quat.identity(), .dynamic)
    var right = up.add_body(Shape3.box(0.2, 0.2, 0.2), Vec3(5, 0, 0, 0), Quat.identity(), .dynamic)
    up.set_velocity(left, Vec3(8, 0, 0, 0), Vec3(0, 0, 0, 0))
    up.set_velocity(right, Vec3(-8, 0, 0, 0), Vec3(0, 0, 0, 0))
    for _ in range(60):
        up.step(DT)
    s.check(up.c[left.slot][0] > 2 and up.c[left.slot][0] < 2.81, "a mesh turned into a wall holds from the left")
    s.check(up.c[right.slot][0] < 4 and up.c[right.slot][0] > 3.19, "and from the right")

    var zone = World[3](Vec3(0, 0, 0, 0))
    zone.events_on = True
    var z = zone.add_body(zone.mesh(flat.to_trimesh()), Vec3(0, 0, 0, 0), Quat.identity(), .static)
    zone.set_sensor(z, True)
    var p = zone.add_body(Shape3.sphere(0.2), Vec3(0, 1, 0, 0), Quat.identity(), .dynamic)
    zone.set_velocity(p, Vec3(0, -4, 0, 0), Vec3(0, 0, 0, 0))
    var began = 0
    var ended = 0
    for _ in range(40):
        zone.step(DT)
        for e in zone.events:
            began += Int(e.kind == ContactPhase.began)
            ended += Int(e.kind == ContactPhase.ended)
    s.check(began == 1 and ended == 1 and zone.c[p.slot][1] < -1, "a mesh as a sensor reports what goes through")


def main() raises:
    var s = Suite("dim_ground")
    pairs(s)
    seams(s)
    crates(s)
    blocks(s)
    terrain(s)
    shots(s)
    corners(s)
    events(s)
    rest(s)
    s.finish()
