# tier: integration
"""Queries of `World[D]`, one program for both dimensions (ROADMAP 17.107
step 4): `physics2d.dim_query`. What only a tile grid has is in
`test_query2d`.

  1. Against the 3D solver: 60 static bodies (boxes, balls, capsules, hulls,
     a triangle mesh, a height field) at the same places in a `World[3]` and a
     `ContactScene6`. Rays, balls, capsules, boxes and rounded boxes get the
     same first body, to within 1.1 mm along its normal.
  2. Against itself: at the fraction a cast reports the shape is within 1.1 mm
     of the body it names, and a little before that of none.
  3. Both dimensions: boxes of a `World[2]`, and the same 8 m deep: the same
     fractions and normals.
  4. Pushes: moved by what `push_out` says, a shape that one body holds is out
     of it, its middle inside the body or not.
  5. The seams of a mesh: no ray of 4000 aimed at an edge or corner goes
     through.
  6. Filters, and what a field and a sheet hold.
  7. Extreme: no way, a way that is not finite, 10 km, touching and going
     away, inside, an empty world, a slot that was freed.
"""

from collision.trimesh import HeightField, TriMesh
from collision.world_query import Hit as Hit6, QueryFilter, QueryShape, pose3_of
from geometry.quat import Quat
from geometry.trig import cos, sin
from geometry.vec import Real, Vec2, Vec3, dot
from harness.runner import Suite
from physics.rigid6 import Inertia3, Pose6, QuatBody6
from physics.solver6 import ContactScene6
from physics2d.dim_query import Hit, cast_shape, overlap_aabb, overlap_shape, push_out, raycast
from physics2d.dim_world import BodyId, World
from physics2d.hull3 import Hull3
from physics2d.motion import Motion
from physics2d.shape2d import Poly2, Rot2
from physics2d.shape3d import Shape3


struct Dice:
    var s: UInt64

    def __init__(out self, seed: Int):
        self.s = UInt64(seed) * 0x9E3779B97F4A7C15 + 1

    def next(mut self, lo: Real, hi: Real) -> Real:
        self.s ^= self.s << 13
        self.s ^= self.s >> 7
        self.s ^= self.s << 17
        return lo + (hi - lo) * Real(Float64(self.s >> 40) / Float64(1 << 24))


def turned(mut d: Dice) -> Quat:
    var a = Vec3(d.next(-1, 1), d.next(-1, 1), d.next(0.1, 1), 0)
    return Quat.from_axis_angle(a / dot(a, a) ** 0.5, d.next(-3, 3))


def spot(mut d: Dice, far: Real) -> Vec3:
    return Vec3(d.next(-far, far), d.next(-far, far), d.next(-far, far), 0)


def unit(mut d: Dice) -> Vec3:
    while True:
        var v = spot(d, 1)
        var l = dot(v, v)
        if l < 1 and l > 0.01:
            return v / l ** 0.5


def grown(s: Shape3, by: Real) -> Shape3:
    """`s` and what is within `by` of it."""
    var g = s
    g.r += by
    return g


def names_it(l: List[BodyId], slot: Int) -> Bool:
    for b in l:
        if b.slot == slot:
            return True
    return False


struct Both(Movable):
    """One set of bodies in both worlds."""

    var w: World[3]
    var sc: ContactScene6[QuatBody6]

    def __init__(out self, seed: Int) raises:
        self.w = World[3](Vec3(0, -9.8, 0, 0))
        self.sc = ContactScene6[QuatBody6]()
        var d = Dice(seed)
        for k in range(60):
            var at = spot(d, 8)
            var q = turned(d)
            var h = Vec3(d.next(0.05, 1.5), d.next(0.05, 1.5), d.next(0.05, 1.5), 0)
            var b = QuatBody6.at_rest(at, Inertia3.box(1, 1, 1, 1))
            b.set_pose(Pose6(at, q))
            var s: Shape3
            if k % 4 == 0:
                s = Shape3.sphere(h[0])
                _ = self.sc.add_sphere(b^, h[0], True)
            elif k % 4 == 1:
                s = Shape3.capsule(h[0] * 0.5, h[1])
                _ = self.sc.add_capsule(b^, h[0] * 0.5, h[1], True)
            elif k % 4 == 2:
                s = Shape3.box(h[0], h[1], h[2])
                _ = self.sc.add(b^, h, True)
            else:
                var flat: List[Real] = []
                var v: List[Vec3] = []
                for i in range(8):  # a block with a smaller top
                    var by = Real(0.6) if i & 2 else Real(1)
                    v.append(Vec3(h[0] * by if i & 1 else -h[0] * by, h[1] if i & 2 else -h[1], h[2] * by if i & 4 else -h[2] * by, 0))
                    for c in range(3):
                        flat.append(v[i][c])
                var h3 = Hull3(v)  # about its centre of mass and along its own axes
                at = at + q.rotate(h3.center)
                q = q * h3.turn
                s = self.w.hull(h3^)
                _ = self.sc.add_hull(b^, flat^, True)
            _ = self.w.add_body(s, at, q, Motion.static)
        var rest = QuatBody6.at_rest(Vec3(0, 0, 0, 0), Inertia3.box(1, 1, 1, 1))
        # hills below, a folded sheet above
        var n = 21
        var low: List[Real] = []
        for iz in range(n):
            for ix in range(n):
                low.append(Real(-7) + sin(Real(ix) * 0.7) * cos(Real(iz) * 0.5))
        _ = self.sc.add_heightfield(rest, low, n, n, 1, -10, -10)
        _ = self.w.add_body(self.w.field(HeightField(low, n, n, 1, -10, -10)), Vec3(0, 0, 0, 0), Quat.identity(), Motion.static)
        var v: List[Real] = []
        var t: List[Int] = []
        for iz in range(9):
            for ix in range(9):
                v.extend([Real(ix) * 2 - 8, Real(7) + (Real(0.8) if ix & 1 else Real(0)), Real(iz) * 2 - 8])
                if ix < 8 and iz < 8:
                    var c = iz * 9 + ix
                    t.extend([c, c + 9, c + 1, c + 1, c + 9, c + 10])
        _ = self.sc.add_trimesh(rest, v, t)
        _ = self.w.add_body(self.w.mesh(TriMesh(v, t)), Vec3(0, 0, 0, 0), Quat.identity(), Motion.static)


def against_the_solver(mut s: Suite) raises:
    var b = Both(5)
    var d = Dice(17)
    var f = QueryFilter.all()
    var names = ["ray", "ball", "capsule", "box", "rounded box"]
    for kind in range(5):
        var hits = 0
        var other = 0  # a hit for one, a miss for the other, or another body
        var far: Real = 0
        var tilt = 0  # another side of an edge
        var off = 0  # not near the body a hit names
        var early = 0  # something touched before that
        var n = 4000 if kind < 2 else 1500
        for _ in range(n):
            var at = spot(d, 9)
            var u = unit(d)
            var dist = d.next(0.1, 12)
            var q = turned(d)
            var h = Vec3(d.next(0.05, 0.6), d.next(0.05, 0.6), d.next(0.05, 0.6), 0)
            var shape: Shape3
            if kind == 0:
                shape = Shape3.sphere(0)
            elif kind == 1:
                shape = Shape3.sphere(h[0])
            elif kind == 2:
                shape = Shape3.capsule(h[0], h[1])
            elif kind == 3:
                shape = Shape3.box(h[0], h[1], h[2])
            else:
                shape = Shape3.rounded_box(h[0], h[1], h[2], 0.04)
            shape = shape.placed(at, q)
            if len(overlap_shape(b.w, shape)) > 0 or at[1] < -6:
                continue  # inside: item 7; or below the field
            var a = raycast(b.w, at, u * dist) if kind == 0 else cast_shape(b.w, shape, u * dist)
            var c: Hit6
            if kind == 0:
                c = b.sc.ray_cast(at, u, dist, f)
            else:  # not sphere_cast and capsule_cast: next to a corner of a hull those stop too early
                var qs: QueryShape
                if kind == 1:
                    qs = QueryShape.sphere(h[0])
                elif kind == 2:
                    qs = QueryShape.capsule(h[0], h[1])
                elif kind == 3:
                    qs = QueryShape.box(h)
                else:
                    qs = QueryShape.rounded_box(h, 0.04)
                c = b.sc.shape_cast(qs, pose3_of(at, q), u, dist, f)
            if c.hit and c.body == 60 and c.normal[1] < 0:
                continue  # the field from below: nothing there for a query
            if a.hit:
                hits += 1
                var on = shape
                on.c = at + u * (dist * a.fraction)
                off += Int(not names_it(overlap_shape(b.w, grown(on, 1.1e-3)), a.body.slot))
                on.c = on.c - u * min(Real(0.02), dist * a.fraction)
                early += Int(dist * a.fraction > 0.02 and len(overlap_shape(b.w, on)) > 0)
            if a.hit != c.hit:
                other += 1
            elif a.hit:
                # along the normal: a grazing shape goes far while it comes 1 mm nearer
                var apart = abs(a.fraction * dist - c.t) * min(abs(dot(u, a.normal)), abs(dot(u, c.normal)))
                if a.body.slot != c.body and apart > 1.1e-3:
                    other += 1
                elif a.body.slot == c.body:
                    far = max(far, apart)
                    tilt += Int(dot(a.normal, c.normal) < 0.95)
        print(" ", names[kind], "hits", hits, "other", other, "apart", far, "tilt", tilt, "off", off, "early", early)
        s.check(hits > n // 6, String(names[kind], ": enough hits"))
        s.check(other <= n // 500, String(names[kind], ": the same first body as the 3D solver, but for 2 grazes in 1000"))
        s.check(far <= 1.1e-3, String(names[kind], ": stopped within 1.1 mm of where that stops it, along the normal"))
        s.check(tilt <= n // 200, String(names[kind], ": with the same normal, but for 5 edges in 1000"))
        s.check(off == 0, String(names[kind], ": at the hit it is within 1.1 mm of the body"))
        s.check(early == 0, String(names[kind], ": and touches nothing 2 cm before"))


def both_dimensions(mut s: Suite) raises:
    var flat = World[2](Vec2(0, 0))
    var deep = World[3](Vec3(0, 0, 0, 0))
    var d = Dice(3)
    for _ in range(40):
        var x = d.next(-8, 8)
        var y = d.next(-8, 8)
        var hx = d.next(0.05, 1)
        var hy = d.next(0.05, 1)
        var a = d.next(-3, 3)
        _ = flat.add_body(Poly2.box(hx, hy), Vec2(x, y), Rot2.from_angle(a), Motion.static)
        _ = deep.add_body(Shape3.box(hx, hy, 8), Vec3(x, y, 0, 0), Quat.from_axis_angle(Vec3(0, 0, 1, 0), a), Motion.static)
    var hits = 0
    var differ = 0
    var far: Real = 0
    var tilt: Real = 1
    var lists = 0
    for k in range(3000):
        var o = Vec2(d.next(-9, 9), d.next(-9, 9))
        var by = Vec2(d.next(-9, 9), d.next(-9, 9))
        var r = Real(0) if k % 3 == 0 else d.next(0.05, 0.5)
        var l = Real(0) if k % 3 < 2 else d.next(0.05, 0.8)
        var s2 = Poly2.circle(o, r) if l == 0 else Poly2.capsule(o - Vec2(0, l), o + Vec2(0, l), r)
        var s3 = Shape3.capsule(r, l).placed(Vec3(o[0], o[1], 0, 0), Quat.identity())
        var a = cast_shape(flat, s2, by)
        var c = cast_shape(deep, s3, Vec3(by[0], by[1], 0, 0))
        var in2 = overlap_shape(flat, s2)
        var in3 = overlap_shape(deep, s3)
        var same = len(in2) == len(in3)
        if same:
            for i in range(len(in2)):
                same = same and in2[i].slot == in3[i].slot
        lists += Int(not same)
        if a.hit != c.hit or (a.hit and a.body.slot != c.body.slot):
            differ += 1
        elif a.hit:
            hits += 1
            far = max(far, abs(a.fraction - c.fraction) * dot(Vec3(by[0], by[1], 0, 0), Vec3(by[0], by[1], 0, 0)) ** 0.5)
            tilt = min(tilt, a.normal[0] * c.normal[0] + a.normal[1] * c.normal[1])
    print("  both dimensions: hits", hits, "differ", differ, "apart", far, "tilt", tilt, "other overlaps", lists)
    s.check(hits > 1000 and differ <= 3, "2D and 3D name the same body")
    s.check(lists <= 3, "and the same overlaps")


def pushes(mut s: Suite) raises:
    var d = Dice(23)
    var names = ["ball", "capsule", "box", "rounded box"]
    for kind in range(4):
        var held = 0
        var still = 0
        var short = 0
        for k in range(3000):
            var w = World[3](Vec3(0, 0, 0, 0))
            var h = Vec3(d.next(0.2, 1.5), d.next(0.2, 1.5), d.next(0.2, 1.5), 0)
            var on: Shape3
            if k % 3 == 0:
                on = Shape3.sphere(h[0])
            elif k % 3 == 1:
                on = Shape3.capsule(h[0], h[1])
            else:
                on = Shape3.box(h[0], h[1], h[2])
            _ = w.add_body(on, Vec3(0, 0, 0, 0), turned(d), Motion.static)
            var g = Vec3(d.next(0.1, 0.5), d.next(0.1, 0.5), d.next(0.1, 0.5), 0)
            var a: Shape3
            if kind == 0:
                a = Shape3.sphere(g[0])
            elif kind == 1:
                a = Shape3.capsule(g[0], g[1])
            elif kind == 2:
                a = Shape3.box(g[0], g[1], g[2])
            else:
                a = Shape3.rounded_box(g[0], g[1], g[2], 0.05)
            a = a.placed(spot(d, 1.2), turned(d))
            var p = push_out(w, a)
            short += Int((len(p) > 0) != (len(overlap_shape(w, a)) > 0))
            if len(p) == 0:
                continue
            held += 1
            a.c = a.c + p[0].normal * (p[0].depth + Real(2e-3))
            still += Int(len(overlap_shape(w, a)) > 0)
        print("  pushes:", names[kind], "held", held, "still in", still, "missing", short)
        s.check(held > 800 and still == 0, String(names[kind], ": pushed out, it is out"))
        s.eqi(short, 0, String(names[kind], ": a push for each overlap, and none without"))


def seams(mut s: Suite) raises:
    var b = World[3](Vec3(0, 0, 0, 0))
    var v: List[Real] = []
    var t: List[Int] = []
    for iz in range(11):
        for ix in range(11):
            v.extend([Real(ix) * 0.37, sin(Real(ix * 3 + iz)) * 0.1, Real(iz) * 0.41])
            if ix < 10 and iz < 10:
                var c = iz * 11 + ix
                t.extend([c, c + 11, c + 1, c + 1, c + 11, c + 12])
    _ = b.add_body(b.mesh(TriMesh(v, t)), Vec3(0, 0, 0, 0), Quat.identity(), Motion.static)
    var d = Dice(7)
    var through = 0
    for k in range(4000):
        var i = Int(d.next(1, 9.99))
        var j = Int(d.next(1, 9.99))
        var c = (j * 11 + i) * 3
        var e = c + 3 if k % 2 == 0 else c + 33
        var m = d.next(0, 1) if k % 4 < 2 else Real(0)
        var aim = Vec3(v[c], v[c + 1], v[c + 2], 0) * (1 - m) + Vec3(v[e], v[e + 1], v[e + 2], 0) * m
        var from_ = aim + Vec3(d.next(-1, 1), d.next(2, 5) * (Real(1) if k % 8 < 4 else Real(-1)), d.next(-1, 1), 0)
        through += Int(not raycast(b, from_, (aim - from_) * 2).hit)
    s.eqi(through, 0, "no ray goes through an edge or corner of a mesh, from above or below")


def filters(mut s: Suite) raises:
    var w = World[3](Vec3(0, 0, 0, 0))
    var ids: List[BodyId] = []
    for k in range(4):
        ids.append(w.add_body(Shape3.box(0.5, 0.5, 0.5), Vec3(Real(k) * 2, 0, 0, 0), Quat.identity(), Motion.static))
    var o = Vec3(-3, 0, 0, 0)
    var by = Vec3(20, 0, 0, 0)
    s.check(raycast(w, o, by).body == ids[0], "the nearest of a row")
    s.check(raycast(w, o, by, ignore=0).body == ids[1], "ignore skips one")
    w.set_sensor(ids[1], True)
    s.check(raycast(w, o, by, ignore=0).body == ids[2], "a sensor is not seen")
    w.set_filter(ids[2], 2, 0xFFFFFFFF)
    s.check(raycast(w, o, by, mask=1, ignore=0).body == ids[3], "nor what the mask leaves out")
    s.eqi(len(overlap_aabb(w, Vec3(-1, -1, -1, 0), Vec3(9, 1, 1, 0), mask=1)), 2, "and overlaps use the same filters")
    w.set_one_way(ids[3], True)
    var ball = Shape3.sphere(0.2).placed(Vec3(6, 3, 0, 0), Quat.identity())
    s.check(cast_shape(w, ball, Vec3(0, -6, 0, 0)).body == ids[3], "a one-way body stops what comes down on it")
    s.check(not cast_shape(w, ball, Vec3(0, -6, 0, 0), one_way=False).hit, "but not what drops through")
    ball.c[1] = -3
    s.check(not cast_shape(w, ball, Vec3(0, 6, 0, 0)).hit, "nor what comes from below")
    ball.c[1] = 0.5
    s.eqi(len(push_out(w, ball)), 0, "and it pushes nothing out")
    w.remove_body(ids[0])
    s.check(not raycast(w, o, Vec3(4, 0, 0, 0)).hit, "a freed slot is not seen")

    var g = World[3](Vec3(0, 0, 0, 0))
    _ = g.add_body(g.field(HeightField([Real(0), 0, 0, 0], 2, 2, 10, -5, -5)), Vec3(0, 0, 0, 0), Quat.identity(), Motion.static)
    _ = g.add_body(g.mesh(TriMesh([Real(-5), 4, -5, -5, 4, 5, 5, 4, -5, 5, 4, 5], [0, 1, 2, 2, 1, 3])), Vec3(0, 0, 0, 0), Quat.identity(), Motion.static)
    var up = Vec3(0, 20, 0, 0)
    s.check(raycast(g, Vec3(1, 3, 1, 0), -up).body.slot == 0 and raycast(g, Vec3(1, 3, 1, 0), -up).normal[1] > 0.999, "a field is met from above")
    s.check(raycast(g, Vec3(1, -3, 1, 0), up).body.slot == 1 and raycast(g, Vec3(1, -3, 1, 0), up).normal[1] < -0.999, "not from below, a mesh is")
    var p = push_out(g, Shape3.capsule(0.3, 0.5).placed(Vec3(1, -0.3, 1, 0), Quat.identity()))
    s.check(len(p) == 1 and p[0].normal[1] > 0.999 and abs(p[0].depth - 1.1) < 2e-3, "a capsule mostly under a field is pushed up, all of it")
    p = push_out(g, Shape3.rounded_box(0.3, 0.3, 0.3, 0.05).placed(Vec3(1, 0.25, 1, 0), Quat.identity()))
    s.check(len(p) == 1 and p[0].normal[1] > 0.999 and abs(p[0].depth - 0.05) < 2e-4, "a rounded box by its outer faces")


def extreme[D: Int](mut s: Suite, mut w: World[D], ball: World[D].S, step: World[D].V, tag: String) raises:
    """`ball` has radius 0.5 and touches the only body, a box of 1 m, whose
    face is along `step` (unit) from it."""
    var nan = Real(0) / Real(0)
    var none = cast_shape(w, ball, World[D].V(0))
    s.check(not none.hit, tag + ": touching, and no way to go: no hit")
    s.check(not cast_shape(w, ball, -step).hit, tag + ": touching and going away: no hit")
    var on = cast_shape(w, ball, step)
    s.check(on.hit and on.fraction == 0, tag + ": touching and going in: at once")
    s.check(not cast_shape(w, ball, step * nan).hit, tag + ": a way that is not finite: no hit")
    s.check(not cast_shape(w, ball, step * (1 / Real(0))).hit, tag + ": an infinite way: no hit")
    var far = raycast(w, step * -5000, step * 10000)
    s.check(far.hit and abs(far.fraction * 10000 - 5000) < 2, tag + ": a ray of 10 km")
    var inside = raycast(w, step * 0.6, step * 3)
    s.check(inside.hit and inside.fraction == 0, tag + ": a ray that starts inside: at once")
    var empty = World[D](World[D].V(0))
    s.check(not raycast(empty, step, step).hit and len(overlap_shape(empty, ball)) == 0 and len(push_out(empty, ball)) == 0, tag + ": an empty world")


def main() raises:
    var s = Suite("dim_query")
    against_the_solver(s)
    both_dimensions(s)
    pushes(s)
    seams(s)
    filters(s)
    var flat = World[2](Vec2(0, 0))
    _ = flat.add_body(Poly2.box(0.5, 0.5), Vec2(0.5, 0), Rot2.identity(), Motion.static)
    extreme[2](s, flat, Poly2.circle(Vec2(-0.5002, 0), 0.5), Vec2(1, 0), "2D")
    var deep = World[3](Vec3(0, 0, 0, 0))
    _ = deep.add_body(Shape3.box(0.5, 0.5, 0.5), Vec3(0.5, 0, 0, 0), Quat.identity(), Motion.static)
    extreme[3](s, deep, Shape3.sphere(0.5).placed(Vec3(-0.5002, 0, 0, 0), Quat.identity()), Vec3(1, 0, 0, 0), "3D")
    var refused = 0
    try:
        _ = deep.add_body(Shape3.rounded_box(0.5, 0.5, 0.5, 0.1), Vec3(5, 0, 0, 0), Quat.identity(), Motion.static)
    except:
        refused = 1
    s.eqi(refused, 1, "a rounded box is for queries: no body")
    s.finish()
