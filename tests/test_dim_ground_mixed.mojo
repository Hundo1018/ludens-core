# tier: integration
"""2D bodies and the section of a triangle mesh or height field in `MixedWorld`
(ROADMAP 17.107 step 3). `test_dim_ground` is the same for 3D bodies.

  1. Sliding at 1 .. 20 m/s over a flat floor cut into triangles of 0.1 to
     1 m, with the plane on a grid line, between two and aslant, against one
     box as the floor: the same speed and height.
  2. A box made of 12 triangles as floor, ramp and wall, and a stack of ten
     on it for 10 s, against the same box made in 2D: a section holds with a
     line, as a 2D box does (a 3D box holds with two, and gives half as much).
  3. Random hills, as a field and as a mesh: 200 mixed bodies rain on them,
     and bodies are shot at them at 5 .. 200 m/s. None gets through, nor
     into a closed mesh that moves, on planes in any direction.
  4. Seen from above: the section of a hill is a contour line, solid inside.
  5. A shadow in the ground refuses the lowering, a plane that would put a
     body in the ground refuses the move, and a mesh is not lowered.
  6. A mesh that moves pushes and carries; sleep, waking, events, sensors.
     Two runs give one hash.
  7. A closed mesh and a box that turn out of the plane: the edge of the
     section can be faster than anything moves, and takes no body in.
"""

from std.math import sqrt
from geometry.trig import cos, sin
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3, cross
from geometry.aabb import AABB
from geometry.quat import Quat
from collision.contact_events import ContactPhase
from collision.trimesh import HeightField, TriMesh
from physics2d.dim_mixed import DimChange, EntityId, MixedWorld, Plane3
from physics2d.motion import Motion
from physics2d.shape2d import Poly2, Rot2, len2
from physics2d.shape3d import Shape3

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.81, 0, 0)


struct Dice(Copyable, Movable):
    var state: UInt64

    def __init__(out self, seed: UInt64):
        self.state = seed

    def next(mut self, lo: Real, hi: Real) -> Real:
        self.state = self.state * 6364136223846793005 + 1442695040888963407
        return lo + (hi - lo) * Real(Int((self.state >> 33) % 1000003)) / Real(1000003)


def crate(h: Vec3) raises -> TriMesh:
    """A box of 12 triangles with corners of their own."""
    var v = List[Real]()
    var idx = List[Int]()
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
                idx.append(len(v) // 3)
                for c in range(3):
                    v.append(p[i][c])
    return TriMesh(v, idx)


def hills(seed: UInt64, n: Int, cell: Real, high: Real) raises -> HeightField:
    var d = Dice(seed)
    var h = List[Real]()
    for _ in range(n * n):
        h.append(d.next(0, high))
    var half = Real(n - 1) * cell * Real(0.5)
    return HeightField(h, n, n, cell, -half, -half)


def shape_of(kind: Int, size: Real) raises -> Poly2:
    if kind == 0:
        return Poly2.circle(Vec2(0, 0), size)
    if kind == 1:
        return Poly2.box(size, size * Real(0.7))
    if kind == 2:
        return Poly2.capsule(Vec2(-size * Real(0.6), 0), Vec2(size * Real(0.6), 0), size * Real(0.6))
    var v = List[Vec2]()
    for k in range(8):
        var a = (Real(k) + Real(0.5)) * Real(0.7853982)
        v.append(Vec2(size * cos(a), size * sin(a)))
    return Poly2.polygon(v)


def upright(z: Real, yaw: Real) -> Plane3:
    """A plane seen from the side."""
    return Plane3.make(Vec3(0, 0, z, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), yaw))


def body2(w: MixedWorld, id: EntityId) -> Tuple[Vec2, Vec2, Real]:
    var j = w.body(id).slot
    ref f = w.w2s[w.plane_of(id)]
    return (f.c[j], f.v[j], f.w[j])


def slide(kind: Int, cell: Real, speed: Real, as_field: Bool, pl: Plane3) raises -> Tuple[Real, Real]:
    var n = Int(Real(24) / cell) + 1
    var v = [Vec2(0, 0), Vec2(0, 0)]
    var c = [Vec2(0, 0), Vec2(0, 0)]
    var dv: Real = 0
    var dy: Real = 0
    var ws = [MixedWorld(G), MixedWorld(G)]
    var ids = List[EntityId]()
    for k in range(2):
        var at = ws[k].add_plane(pl)
        if k == 0:
            _ = ws[k].add_3d(Shape3.box(30, 1, 30), Vec3(0, -1, 0, 0), Quat.identity(), .static)
        else:
            var h = HeightField(List[Real](length=n * n, fill=0), n, n, cell, -2, -2)
            var floor = ws[k].field(h^) if as_field else ws[k].mesh(h.to_trimesh())
            _ = ws[k].add_3d(floor, Vec3(0, 0, 0, 0), Quat.identity(), .static)
        var sh = shape_of(kind, 0.25)
        var id = ws[k].add_2d(sh, Vec2(0, -sh.bounds()[0][1]), Rot2.identity(), .dynamic, 1, at)
        var j = ws[k].body(id).slot
        ws[k].w2s[at].v[j] = Vec2(speed, 0)
        ws[k].w2s[at].friction[j] = 0.1
        ids.append(id)
    for _ in range(min(60, Int(Real(18) / speed / DT))):
        for k in range(2):
            ws[k].step(DT)
            var b = body2(ws[k], ids[k])
            c[k] = b[0]
            v[k] = b[1]
        dv = max(dv, len2(v[1] - v[0]) / speed)
        dy = max(dy, abs(c[1][1] - c[0][1]))
    return (dv, dy)


def seams(mut s: Suite) raises:
    var names = ["circle", "box", "capsule", "octagon"]
    for kind in range(4):
        var dv: Real = 0
        var dy: Real = 0
        for as_field in [True, False]:
            for cell in [Real(0.1), Real(0.37), Real(1)]:
                for speed in [Real(1), Real(5), Real(20)]:
                    for at in range(3):
                        var pl = upright(0, 0) if at == 0 else (upright(0.041, 0) if at == 1 else upright(0.2, -0.3))
                        var r = slide(kind, cell, speed, as_field, pl)
                        dv = max(dv, r[0])
                        dy = max(dy, r[1])
        s.check(dv <= 0.01, String(names[kind], ": slides over seams as over one box, speed within 1 %: ", dv))
        s.check(dy <= 1e-3, String(names[kind], ": and height within 1 mm: ", dy))


def crates(mut s: Suite) raises:
    var worst: Real = 0
    var asleep = 0
    var n = 0
    for scene in range(3):  # floor, ramp of 20 degrees, floor against a wall
        for kind in range(4):
            if scene == 1 and kind != 1:
                continue
            var at = [Vec2(0, 0), Vec2(0, 0)]
            for k in range(2):
                var w = MixedWorld(G if scene < 2 else Vec3(6, -9.81, 0, 0))
                var lean = Real(0.35) if scene == 1 else Real(0)
                var q = Quat.from_axis_angle(Vec3(0, 0, 1, 0), lean)
                if k == 0:
                    _ = w.add_2d(Poly2.box(2, 0.5), Vec2(0, -0.5), Rot2.from_angle(lean), .static)
                else:
                    _ = w.add_3d(w.mesh(crate(Vec3(2, 0.5, 2, 0))), Vec3(0, -0.5, 0, 0), q, .static)
                if scene == 2:
                    if k == 0:
                        _ = w.add_2d(Poly2.box(0.5, 2), Vec2(1, 1), Rot2.identity(), .static)
                    else:
                        _ = w.add_3d(w.mesh(crate(Vec3(0.5, 2, 2, 0))), Vec3(1, 1, 0, 0), Quat.identity(), .static)
                var up = q.rotate(Vec3(0, 1, 0, 0)) * Real(0.66)
                var b = w.add_2d(shape_of(kind, 0.2), Vec2(up[0], up[1] - 0.5), Rot2.from_angle(lean), .dynamic)
                for _ in range(300):
                    w.step(DT)
                at[k] = body2(w, b)[0]
                asleep += Int(k == 1 and w.is_sleeping(b))
            n += 1
            worst = max(worst, len2(at[1] - at[0]))
    s.check(worst <= 1e-3, String("a box of 12 triangles as floor, ramp and wall: at rest within 1 mm of where a floor made in 2D holds them: ", worst))
    s.eqi(asleep, n, "all of them asleep")

    var off = [Real(0), Real(0)]
    for k in range(2):
        var w = MixedWorld(G)
        if k == 0:
            _ = w.add_2d(Poly2.box(2, 0.5), Vec2(0, -0.5), Rot2.identity(), .static)
        else:
            _ = w.add_3d(w.mesh(crate(Vec3(2, 0.5, 2, 0))), Vec3(0, -0.5, 0, 0), Quat.identity(), .static)
        var ids = List[EntityId]()
        for i in range(10):
            ids.append(w.add_2d(Poly2.box(0.2, 0.2), Vec2(0, Real(0.2) + Real(0.4) * Real(i)), Rot2.identity(), .dynamic))
        for _ in range(600):
            w.step(DT)
        for i in range(10):
            off[k] = max(off[k], abs(body2(w, ids[i])[0][0]))
    s.check(off[1] <= off[0] + Real(1e-3), String("ten boxes on it stand as on a floor made in 2D: ", off[1], " against ", off[0]))


def height_at(h: HeightField, x: Real, z: Real) -> Real:
    """The height of the ground at a place inside of the field."""
    var out = List[Int]()
    h.candidates(AABB[3](Vec3(x, -100, z, 0), Vec3(x, 100, z, 0)), out)
    for t in out:
        var r = h.tri(t).points.copy()
        var n = cross(r[1] - r[0], r[2] - r[0])
        var inside = True
        for k in range(3):
            var a = r[k]
            var b = r[(k + 1) % 3]
            inside = inside and (b[2] - a[2]) * (a[0] - x) - (b[0] - a[0]) * (a[2] - z) <= Real(1e-5)
        if inside:
            return r[0][1] - (n[0] * (x - r[0][0]) + n[2] * (z - r[0][2])) / n[1]
    return 0


def rain(seed: UInt64, as_mesh: Bool, n: Int, ticks: Int) raises -> Tuple[Int, Real, UInt64]:
    """How many are under the ground at the end, the fastest, and the hash."""
    var w = MixedWorld(G)
    var d = Dice(seed)
    var h = hills(seed + 100, 33, 0.8, 1.2)
    var pl = upright(d.next(-3, 3), d.next(-0.6, 0.6))
    var at = w.add_plane(pl)
    var ground = w.mesh(h.to_trimesh()) if as_mesh else w.field(h.copy())
    _ = w.add_3d(ground, Vec3(0, 0, 0, 0), Quat.identity(), .static)
    var ids = List[EntityId]()
    for i in range(n):
        var p = Vec2(d.next(-8, 8), Real(2) + Real(i // 10) * Real(0.9))
        var id = w.add_2d(shape_of(i % 4, d.next(0.08, 0.35)), p, Rot2.from_angle(d.next(-3, 3)), .dynamic, 1, at)
        w.w2s[at].v[w.body(id).slot] = Vec2(d.next(-3, 3), d.next(-6, 0))
        ids.append(id)
    for _ in range(ticks):
        w.step(DT)
    var under = 0
    var fast: Real = 0
    for i in range(n):
        var b = body2(w, ids[i])
        var p = pl.from_plane(b[0][0], b[0][1], 0)
        if abs(p[0]) < 12.7 and abs(p[2]) < 12.7:
            under += Int(p[1] < height_at(h, p[0], p[2]))
            fast = max(fast, len2(b[1]))
    return (under, fast, w.hash())


def terrain(mut s: Suite) raises:
    for as_mesh in [False, True]:
        var under = 0
        var fast: Real = 0
        for seed in range(5):
            var r = rain(UInt64(seed), as_mesh, 40, 600)
            under += r[0]
            fast = max(fast, r[1])
        var what = "mesh" if as_mesh else "field"
        s.eqi(under, 0, String("200 bodies on hills, ", what, ": none under the ground"))
        s.check(fast < 1, String("and after 10 s none is fast: ", fast))
    s.check(rain(3, True, 40, 200)[2] == rain(3, True, 40, 200)[2], "two runs give one hash")


def shots(mut s: Suite) raises:
    for scene in range(3):  # field, mesh from above, mesh from below
        var through = 0
        for i in range(400):
            var d = Dice(UInt64(1000 * scene + i))
            var w = MixedWorld(Vec3(0, 0, 0, 0))
            var h = hills(UInt64(i % 7), 25, 0.5, 0.8)
            var pl = upright(0 if i % 5 == 0 else d.next(-2, 2), 0 if i % 5 == 0 else d.next(-0.5, 0.5))
            var at = w.add_plane(pl)
            _ = w.add_3d(w.field(h.copy()) if scene == 0 else w.mesh(h.to_trimesh()), Vec3(0, 0, 0, 0), Quat.identity(), .static)
            var from_y = Real(3) if scene < 2 else Real(-2)
            var id = w.add_2d(shape_of(i % 4, d.next(0.05, 0.3)), Vec2(d.next(-1, 1), from_y), Rot2.from_angle(d.next(-3, 3)), .dynamic, 1, at)
            var speeds = [Real(5), Real(20), Real(60), Real(200)]
            var a = d.next(-0.8, 0.8)
            var v = Vec2(sin(a), -cos(a) if scene < 2 else cos(a)) * speeds[(i // 4) % 4]
            w.w2s[at].v[w.body(id).slot] = v
            w.w2s[at].w[w.body(id).slot] = d.next(-20, 20)
            var bad = False
            for _ in range(60):
                w.step(DT)
                var b = body2(w, id)
                var p = pl.from_plane(b[0][0], b[0][1], 0)
                if abs(p[0]) > 5.9 or abs(p[2]) > 5.9:
                    break
                var over = p[1] - height_at(h, p[0], p[2])
                bad = bad or (over < 0 if scene < 2 else over > 0)
            through += Int(bad)
        s.eqi(through, 0, String(["400 shots at a field", "400 at a mesh", "400 at a mesh from below"][scene], ": none through"))


def from_above(mut s: Suite) raises:
    """A cone of height 2 and radius 4; the plane y = 1 cuts it at radius 2."""
    var n = 41
    var h = List[Real]()
    for z in range(n):
        for x in range(n):
            var p = Vec2(Real(x) * Real(0.25) - 5, Real(z) * Real(0.25) - 5)
            h.append(max(Real(2) - len2(p) * Real(0.5), Real(0)))
    var hill = HeightField(h, n, n, 0.25, -5, -5)
    var least: Real = 100
    var out: Real = 0
    for i in range(24):
        for as_mesh in [False, True]:
            var w = MixedWorld(Vec3(0, 0, 0, 0))
            var at = w.add_plane(Plane3.xz(1))
            _ = w.add_3d(w.mesh(hill.to_trimesh()) if as_mesh else w.field(hill.copy()), Vec3(0, 0, 0, 0), Quat.identity(), .static)
            var a = Real(i) * Real(0.2617994)
            var go = Vec2(cos(a), sin(a))
            var id = w.add_2d(shape_of(i % 4, 0.2), go * Real(4), Rot2.from_angle(a), .dynamic, 1, at)
            w.w2s[at].v[w.body(id).slot] = -go * (Real(3) if i % 2 == 0 else Real(60))
            for _ in range(90):
                w.step(DT)
                least = min(least, len2(body2(w, id)[0]))
            # inside of the mesh, which is hollow, a body stays inside
            if as_mesh:
                var inner = w.add_2d(Poly2.circle(Vec2(0, 0), 0.2), Vec2(0, 0), Rot2.identity(), .dynamic, 1, at)
                w.w2s[at].v[w.body(inner).slot] = go * 50
                for _ in range(60):
                    w.step(DT)
                    out = max(out, len2(body2(w, inner)[0]))
    s.check(least > 2, String("a hill seen from above holds at its contour line: ", least))
    s.check(out < 2, String("and a hollow one holds what is inside: ", out))


def refused(mut s: Suite) raises:
    var w = MixedWorld(G)
    var flat = HeightField(List[Real](length=81, fill=0), 9, 9, 1, -4, -4)
    var floor = w.add_3d(w.field(flat.copy()), Vec3(0, 0, 0, 0), Quat.identity(), .static)
    s.check(w.lower(floor) == DimChange.refused_invalid, "a height field is not lowered")
    # beside the ground its shadow is on the edge of it
    var high = w.add_3d(Shape3.box(0.2, 0.2, 0.2), Vec3(0, 1, 6, 0), Quat.identity(), .dynamic)
    var half = w.add_3d(Shape3.box(0.2, 0.2, 0.2), Vec3(0, 0.1, 6, 0), Quat.identity(), .dynamic)
    var deep = w.add_3d(Shape3.box(0.2, 0.2, 0.2), Vec3(1, -3, 6, 0), Quat.identity(), .dynamic)
    var h = w.hash()
    s.check(w.lower(half) == DimChange.refused_overlap, "a shadow on the line is refused")
    s.check(w.lower(deep) == DimChange.refused_overlap, "and one deep in the ground")
    s.check(w.hash() == h, "and nothing changed")
    s.check(w.lower(high) == DimChange.ok, "one above it is lowered")
    for _ in range(120):
        w.step(DT)
    s.almost(Float64(body2(w, high)[0][1]), 0.2, "and comes to rest on the line", tol=0.006)
    s.check(w.raise_up(high) == DimChange.ok, "and is raised again")

    # a mesh with a step of 1 m at z = 0: on the other side of it the body would be in the ground
    var u = MixedWorld(G)
    var steps = List[Real]()
    for z in range(9):
        for _ in range(9):
            steps.append(Real(1) if z >= 5 else Real(0))
    _ = u.add_3d(u.field(HeightField(steps, 9, 9, 1, -4, -4)), Vec3(0, 0, 0, 0), Quat.identity(), .static)
    var at = u.add_plane(upright(-1, 0))
    var b = u.add_3d(Shape3.box(0.2, 0.2, 0.2), Vec3(0, 0.3, -1, 0), Quat.identity(), .dynamic)
    s.check(u.lower(b, at) == DimChange.ok, "lowered beside the step")
    s.check(u.move_plane(at, upright(2, 0)) == DimChange.refused_overlap, "the plane does not move to where a body would be in the ground")
    s.check(u.move_plane(at, upright(-2, 0)) == DimChange.ok, "but to a free place")


def moving(mut s: Suite) raises:
    var w = MixedWorld(G)
    w.events_on = True
    var lift = w.add_3d(w.mesh(crate(Vec3(2, 0.5, 2, 0))), Vec3(0, -0.5, 0.1, 0), Quat.identity(), .kinematic)
    var b = w.add_2d(Poly2.box(0.2, 0.2), Vec2(0, 0.2), Rot2.identity(), .dynamic)
    var began = 0
    var ended = 0
    var worst: Real = 0
    w.w3.set_velocity(w.body(lift), Vec3(1, 0.5, 0, 0), Vec3(0, 0, 0, 0))
    for t in range(120):
        w.step(DT)
        for e in w.events:
            began += Int(e.kind == ContactPhase.began)
            ended += Int(e.kind == ContactPhase.ended)
        if t > 60:
            worst = max(worst, abs(body2(w, b)[0][1] - w.position3(lift)[1] - Real(0.7)))
    s.check(worst < 0.006, String("a mesh that rises carries a 2D body: ", worst))
    s.check(abs(body2(w, b)[1][0] - 1) < 0.02, "and takes it along")
    s.check(began == 1 and ended == 0, String("one contact began: ", began, ", ended: ", ended))

    var push = MixedWorld(Vec3(0, 0, 0, 0))
    var wall = push.add_3d(push.mesh(crate(Vec3(0.5, 1, 1, 0))), Vec3(-2, 0, 0, 0), Quat.identity(), .kinematic)
    var ball = push.add_2d(Poly2.circle(Vec2(0, 0), 0.3), Vec2(0, 0), Rot2.identity(), .dynamic)
    push.w3.set_velocity(push.body(wall), Vec3(3, 0, 0, 0), Vec3(0, 0, 0, 0))
    for _ in range(60):
        push.step(DT)
    s.check(body2(push, ball)[0][0] >= push.position3(wall)[0] + Real(0.79), "a wall that comes pushes it")

    var rest = MixedWorld(G)
    var floor = rest.add_3d(rest.mesh(crate(Vec3(2, 0.5, 2, 0))), Vec3(0, -0.5, 0, 0), Quat.identity(), .static)
    var box = rest.add_2d(Poly2.box(0.2, 0.2), Vec2(0, 0.2), Rot2.identity(), .dynamic)
    for _ in range(120):
        rest.step(DT)
    s.check(rest.is_sleeping(box), "it falls asleep on a mesh")
    rest.w3.remove_body(rest.body(floor))
    for _ in range(30):
        rest.step(DT)
    s.check(body2(rest, box)[0][1] < 0, "and falls when the mesh is gone")

    var zone = MixedWorld(Vec3(0, 0, 0, 0))
    zone.events_on = True
    var sheet = zone.add_3d(zone.mesh(HeightField(List[Real](length=81, fill=0), 9, 9, 1, -4, -4).to_trimesh()), Vec3(0, 0, 0.2, 0), Quat.identity(), .static)
    zone.w3.set_sensor(zone.body(sheet), True)
    var p = zone.add_2d(Poly2.circle(Vec2(0, 0), 0.2), Vec2(0, 1), Rot2.identity(), .dynamic)
    zone.w2s[0].v[zone.body(p).slot] = Vec2(0, -4)
    began = 0
    ended = 0
    for _ in range(40):
        zone.step(DT)
        for e in zone.events:
            began += Int(e.kind == ContactPhase.began)
            ended += Int(e.kind == ContactPhase.ended)
    s.check(began == 1 and ended == 1 and body2(zone, p)[0][1] < -1, "a mesh as a sensor reports what goes through")


def closed(mut s: Suite) raises:
    """Shots at a closed mesh that moves, on planes in any direction. From
    a line a body is parted to the side that its centre is on, so one that
    gets in stays in: 28 of these did before moving meshes were swept."""
    var inside = 0
    var d = Dice(77)
    var h = Vec3(1, 0.6, 0.8, 0)
    for i in range(1000):
        var pl = Plane3.make(Vec3(0, 0, 0, 0), Quat.identity())
        if i % 5 > 0:
            var axis = Vec3(d.next(-1, 1), d.next(-1, 1), d.next(0.1, 1), 0)
            var q = Quat.from_axis_angle(axis * (Real(1) / sqrt((axis * axis).reduce_add())), d.next(-3, 3))
            pl = Plane3.make(Vec3(d.next(-0.4, 0.4), d.next(-0.3, 0.3), d.next(-0.3, 0.3), 0), q)
        var a = d.next(-3.1, 3.1)
        var way = Vec2(cos(a), sin(a))
        var w = MixedWorld(Vec3(0, 0, 0, 0))
        var at = w.add_plane(pl)
        var rock = w.add_3d(w.mesh(crate(h)), Vec3(0, 0, 0, 0), Quat.identity(), .kinematic)
        w.w3.set_velocity(w.body(rock), Vec3(0.3, 0, 0, 0), Vec3(0, 0, 0, 0))
        var id = w.add_2d(
            shape_of(i % 4, d.next(0.05, 0.3)), way * Real(-3) + Vec2(-way[1], way[0]) * d.next(-0.6, 0.6), Rot2.from_angle(a), .dynamic, 1, at
        )
        w.w2s[at].v[w.body(id).slot] = way * [Real(20), Real(100), Real(100)][i % 3]
        w.w2s[at].w[w.body(id).slot] = d.next(-15, 15)
        var bad = False
        for _ in range(60):
            w.step(DT)
            var c = body2(w, id)[0]
            var p = pl.from_plane(c[0], c[1], 0) - w.position3(rock)
            bad = bad or (abs(p[0]) < h[0] - 0.02 and abs(p[1]) < h[1] - 0.02 and abs(p[2]) < h[2] - 0.02)
        inside += Int(bad)
    s.eqi(inside, 0, "1000 shots at a closed mesh that moves: none ends inside")


def turning(mut s: Suite) raises:
    """A solid that turns out of the plane. Where one of its faces is nearly
    parallel to the plane, the edge of the section goes over the plane faster
    than any point of the solid, and took 2D bodies into it (#446)."""
    var h = Vec3(1, 0.6, 0.8, 0)
    for scene in range(4):  # a closed mesh, a box, bodies at rest at the mesh, bodies in the hollow of the mesh
        var d = Dice(77)
        var stays = 0
        var end = 0
        var fast: Real = 0
        var n = 500
        for i in range(n):
            var axis = Vec3(d.next(-1, 1), d.next(-1, 1), d.next(0.1, 1), 0)
            var q = Quat.from_axis_angle(axis * (Real(1) / sqrt((axis * axis).reduce_add())), d.next(-3, 3))
            var pl = Plane3.make(Vec3(d.next(-0.4, 0.4), d.next(-0.3, 0.3), d.next(-0.3, 0.3), 0), q)
            var a = d.next(-3.1, 3.1)
            var way = Vec2(cos(a), sin(a))
            var w = MixedWorld(Vec3(0, 0, 0, 0))
            var at = w.add_plane(pl)
            var rock = w.add_3d(
                Shape3.box(h[0], h[1], h[2]) if scene == 1 else w.mesh(crate(h)), Vec3(0, 0, 0, 0), Quat.identity(), .kinematic
            )
            w.w3.set_velocity(w.body(rock), Vec3(0.3, 0, 0, 0), Vec3(0, 0, 6, 0))
            var size = d.next(0.05, 0.3) if scene != 3 else Real(0.05)
            var from_c = way * Real(-3) + Vec2(-way[1], way[0]) * d.next(-0.6, 0.6)
            if scene == 2:
                from_c = way * Real(-1.6)
                var o = pl.from_plane(from_c[0], from_c[1], 0)
                if abs(o[0]) < h[0] + 0.05 and abs(o[1]) < h[1] + 0.05 and abs(o[2]) < h[2] + 0.05:
                    continue  # it would begin in the mesh
            elif scene == 3:
                var o = pl.to_plane(Vec3(0, 0, 0, 0))
                from_c = Vec2(o[0], o[1])
            var id = w.add_2d(shape_of(i % 4, size), from_c, Rot2.from_angle(a), .dynamic, 1, at)
            var speed = [Real(20), Real(100), Real(100)][i % 3] if scene < 2 else Real(0)
            w.w2s[at].v[w.body(id).slot] = way * speed
            var ticks = 0
            var inside = False
            for _ in range(60):
                w.step(DT)
                var b = body2(w, id)
                var o = w.w3.q[w.body(rock).slot].conjugate().rotate(pl.from_plane(b[0][0], b[0][1], 0) - w.position3(rock))
                inside = abs(o[0]) < h[0] - 0.02 and abs(o[1]) < h[1] - 0.02 and abs(o[2]) < h[2] - 0.02
                ticks += Int(inside)
                fast = max(fast, len2(b[1]) - speed)
            stays += Int(ticks > 1)
            end += Int(inside)
        if scene == 0:
            s.eqi(stays, 0, "500 shots at a closed mesh that turns out of the plane: none is inside for more than one tick")
        elif scene == 1:
            s.check(stays <= 8, String("500 at a box: few are, as at one that turns in the plane: ", stays))
        elif scene == 2:
            s.eqi(stays, 0, "bodies at rest beside the mesh: none is taken in")
        else:
            s.eqi(end, n, "what is in the hollow of a mesh stays in it")
        if scene != 3:
            s.eqi(end, 0, "none is inside at the end")
            # no point of the solid is faster than 6 x 1.42 + 0.3 m/s
            s.check(fast < 9, String("the edge gives them no speed of its own: at most ", fast, " m/s more"))


def main() raises:
    var s = Suite("dim_ground_mixed")
    seams(s)
    crates(s)
    terrain(s)
    shots(s)
    closed(s)
    turning(s)
    from_above(s)
    refused(s)
    moving(s)
    s.finish()
