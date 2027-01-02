# tier: integration
"""The character of a `World[3]` in rough places (ROADMAP 17.107 step 4);
plain courses are in `test_character_dims`.

  1. 24 walkers, 10 s each, with random wishes, jumps and sudden turns, over a
     height field with 35-degree hills, 40 rocks (hulls, boxes, balls,
     capsules) that lie in it, a folded mesh as a bridge, and 12 loose crates: none goes
     under the ground, none ends a tick more than 2 cm inside a static body,
     none stands still for good.
  2. A lift, a turntable and a carousel: the walker stays at its place on
     them, and turns with what turns.
  3. A crate of 20 kg is pushed along. A one-way body is jumped through and
     stood on, and dropped through.
  4. Extreme: 60 m/s down onto a field and a sheet, started half in the
     ground, `up` that is not +y.
"""

from collision.trimesh import HeightField, TriMesh
from gameplay.world_walk import walk, walker
from geometry.quat import Quat
from geometry.trig import cos, sin
from geometry.vec import Real, Vec3, dot
from harness.runner import Suite
from physics2d.dim_query import push_out, raycast
from physics2d.dim_world import BodyId, World
from physics2d.hull3 import Hull3
from physics2d.motion import Motion
from physics2d.shape3d import Shape3

comptime DT: Real = 1.0 / 60.0
comptime G: Real = -9.8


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


def height(x: Real, z: Real) -> Real:
    return sin(x * 0.5) * cos(z * 0.45) * Real(1.4)


def rough(seed: Int) raises -> World[3]:
    """Body 0 is the ground, bodies 1 to 41 lie still, the rest are loose."""
    var w = World[3](Vec3(0, G, 0, 0))
    var d = Dice(seed)
    var n = 41
    var h: List[Real] = []
    for iz in range(n):
        for ix in range(n):
            var edge = ix == 0 or iz == 0 or ix == n - 1 or iz == n - 1
            h.append(Real(12) if edge else height(Real(ix - 20), Real(iz - 20)))
    _ = w.add_body(w.field(HeightField(h, n, n, 1, -20, -20)), Vec3(0, 0, 0, 0), Quat.identity(), .static)
    for k in range(40):
        var at = Vec3(d.next(-16, 16), 0, d.next(-16, 16), 0)
        at[1] = height(at[0], at[2]) + d.next(-0.3, 0.3)
        var size = d.next(0.15, 1)
        var s: Shape3
        if k % 4 == 0:
            s = Shape3.sphere(size)
        elif k % 4 == 1:
            s = Shape3.box(size, size * d.next(0.3, 1), size)
        elif k % 4 == 2:
            s = Shape3.capsule(size * Real(0.4), size)
        else:
            var c: List[Vec3] = []
            for _ in range(12):
                c.append(Vec3(d.next(-size, size), d.next(-size, size), d.next(-size, size), 0))
            s = w.hull(Hull3(c))
        _ = w.add_body(s, at, turned(d), .static)
    var v: List[Real] = []
    var t: List[Int] = []
    for iz in range(13):
        for ix in range(4):
            v.extend([Real(ix) - 1.5, Real(2.2) + sin(Real(iz) * 0.5) * 0.3, Real(iz) - 6])
            if ix < 3 and iz < 12:
                var c = iz * 4 + ix
                t.extend([c, c + 4, c + 1, c + 1, c + 4, c + 5])
    _ = w.add_body(w.mesh(TriMesh(v, t)), Vec3(0, 0, 0, 0), Quat.identity(), .static)
    for _ in range(12):
        var x = d.next(-10, 10)
        var z = d.next(-10, 10)
        _ = w.add_body(Shape3.box(0.3, 0.3, 0.3), Vec3(x, height(x, z) + 4, z, 0), turned(d), .dynamic, 100)
    return w^


def rough_ground(mut s: Suite) raises:
    var under = 0
    var inside = 0
    var stuck = 0
    var deepest: Real = 0
    var near = 0
    for seed in range(1, 25):
        var w = rough(seed)
        var d = Dice(seed + 100)
        var m = walker[3](w, Vec3(d.next(-12, 12), 6, d.next(-12, 12), 0))
        var wish = Vec3(3, 0, 0, 0)
        var gone: Real = 0
        for k in range(600):
            if k % 20 == 0:
                var a = d.next(-3.14, 3.14)
                wish = Vec3(cos(a), 0, sin(a), 0) * d.next(1, 7)
            var was = m.cc.position
            walk(m, w, wish, d.next(0, 1) < 0.03, k % 50 < 20, False, DT)
            w.step(DT)
            var p = m.cc.position
            gone += dot(p - was, p - was) ** 0.5
            under += Int(not (p[1] > ground_at(w, p)))
            var body = Shape3.capsule(m.cc.cfg.radius, m.cc.cfg.half_height).placed(p, Quat.identity())
            for q in push_out(w, body, ignore=m.cc.own):
                if q.body.slot <= 41:
                    deepest = max(deepest, q.depth)
                    inside += Int(q.depth > 0.02)
            body.r += 0.02
            near += Int(len(push_out(w, body, ignore=m.cc.own)) > 0)
        stuck += Int(gone < 5)
    print("  rough ground: under", under, "inside", inside, "deepest", deepest, "stuck", stuck)
    s.eqi(under, 0, "24 walkers, 600 ticks each: none under the ground")
    s.eqi(inside, 0, "none more than 2 cm inside what lies still")
    s.check(near > 5000, "and most ticks were within 2 cm of something")
    s.eqi(stuck, 0, "each walked more than 5 m")


def ground_at(w: World[3], p: Vec3) raises -> Real:
    """The height of the field there: from just above it, past everything that lies on it."""
    var x = min(max(p[0], Real(-19.9)), Real(19.9))
    var z = min(max(p[2], Real(-19.9)), Real(19.9))
    var from_ = Vec3(x, 20, z, 0)
    for _ in range(12):
        var h = raycast(w, from_, Vec3(0, -40, 0, 0))
        if not h.hit:
            break
        if h.body.slot == 0:
            return h.point[1]
        from_ = Vec3(x, h.point[1] - 0.05, z, 0)
    return -100


def carried(mut s: Suite) raises:
    for what in range(3):
        var w = World[3](Vec3(0, G, 0, 0))
        var lift = w.add_body(Shape3.box(3, 0.25, 3), Vec3(0, -0.25, 0, 0), Quat.identity(), .kinematic)
        var m = walker[3](w, Vec3(1, 0.93, 0, 0))
        var local = Vec3(1, 0, 0, 0)
        var off: Real = 0
        var air = 0
        for k in range(300):
            var t = Real(k + 1) * DT
            var at = Vec3(0, -0.25, 0, 0)
            var q = Quat.identity()
            if what == 0:
                at = Vec3(2 * sin(t), -0.25 + 1 - cos(t), 0, 0)
            else:
                q = Quat.from_axis_angle(Vec3(0, 1, 0, 0), t)
                if what == 2:
                    at = Vec3(3 * sin(t), -0.25, 3 - 3 * cos(t), 0)
            w.move_to(lift, at, q, DT)
            walk(m, w, Vec3(0, 0, 0, 0), False, False, False, DT)
            w.step(DT)
            if k > 5:
                var on = w.position(lift) + w.rotation(lift).rotate(local)
                off = max(off, max(abs(m.cc.position[0] - on[0]), abs(m.cc.position[2] - on[2])))
                air += Int(not m.cc.on_ground)
        var name = ["a lift that sways", "a turntable", "a carousel"][what]
        print(" ", name, "off", off, "ticks in the air", air)
        s.check(off < 0.05 and air == 0, String(name, " carries the walker, within 5 cm in 5 s"))


def crates(mut s: Suite) raises:
    var f = World[3](Vec3(0, G, 0, 0))
    _ = f.add_body(Shape3.box(30, 1, 30), Vec3(0, -1, 0, 0), Quat.identity(), .static)
    var c = f.add_body(Shape3.box(0.4, 0.4, 0.4), Vec3(2, 0.4, 0, 0), Quat.identity(), .dynamic, 40)
    var p = walker[3](f, Vec3(0, 0.93, 0, 0))
    for _ in range(240):
        walk(p, f, Vec3(2, 0, 0, 0), False, False, False, DT)
        f.step(DT)
    print("  crate at", f.position(c)[0], "walker", p.cc.position[0])
    s.check(f.position(c)[0] > 4 and p.cc.position[0] < f.position(c)[0], "a crate of 20 kg is pushed along")
    var w = World[3](Vec3(0, G, 0, 0))
    _ = w.add_body(Shape3.box(30, 1, 30), Vec3(0, -1, 0, 0), Quat.identity(), .static)
    var shelf = w.add_body(Shape3.box(2, 0.1, 2), Vec3(0, 1, 0, 0), Quat.identity(), .static)
    w.set_one_way(shelf, True)
    var m = walker[3](w, Vec3(0, 0.93, 0, 0))
    m.cfg.jump_speed = 6
    for k in range(120):
        walk(m, w, Vec3(0, 0, 0, 0), k == 10, k >= 10, False, DT)
        w.step(DT)
    s.check(abs(m.cc.foot()[1] - 1.1) < 0.02 and m.cc.ground_one_way, "up through a one-way shelf and onto it")
    for k in range(90):
        walk(m, w, Vec3(0, 0, 0, 0), k == 0, k == 0, k == 0, DT)
        w.step(DT)
    s.check(abs(m.cc.foot()[1]) < 0.02, "and down through it")


def extreme(mut s: Suite) raises:
    for sheet in range(2):
        var w = World[3](Vec3(0, G, 0, 0))
        var g = HeightField([Real(0), 0, 0, 0], 2, 2, 20, -10, -10)
        _ = w.add_body(w.mesh(g.to_trimesh()) if sheet else w.field(g^), Vec3(0, 0, 0, 0), Quat.identity(), .static)
        var m = walker[3](w, Vec3(0.3, 50, 0.2, 0))
        m.cc.velocity = Vec3(0, -60, 0, 0)
        for _ in range(90):
            walk(m, w, Vec3(0, 0, 0, 0), False, False, False, DT)
            w.step(DT)
        s.check(m.cc.on_ground and abs(m.cc.foot()[1]) < 0.02, String("60 m/s down onto ", "a sheet" if sheet else "a field"))
        m.cc.position = Vec3(3, 0.5, 3, 0)
        for _ in range(60):
            walk(m, w, Vec3(0, 0, 0, 0), False, False, False, DT)
            w.step(DT)
        s.check(m.cc.on_ground and abs(m.cc.foot()[1]) < 0.02, String("half in ", "a sheet" if sheet else "a field", ": pushed up onto it"))
    # gravity along +x: the wall at x = 5 is the floor
    var w = World[3](Vec3(9.8, 0, 0, 0))
    _ = w.add_body(Shape3.box(1, 20, 20), Vec3(6, 0, 0, 0), Quat.identity(), .static)
    var m = walker[3](w, Vec3(3, 0, 0, 0))
    m.cc.set_up(Vec3(-1, 0, 0, 0))
    for _ in range(120):
        walk(m, w, Vec3(0, 2, 0, 0), False, False, False, DT)
        w.step(DT)
    var own = w.rotation(w.id_of(m.cc.own)).rotate(Vec3(0, 1, 0, 0))
    s.check(m.cc.on_ground and abs(m.cc.foot()[0] - 5) < 0.02 and m.cc.position[1] > 2, "walks on a wall when up is its normal")
    s.check(abs(own[0]) > 0.999, "and its body stands the same way")


def main() raises:
    var s = Suite("character_world3")
    rough_ground(s)
    carried(s)
    crates(s)
    extreme(s)
    s.finish()
