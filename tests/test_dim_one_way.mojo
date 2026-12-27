# tier: integration
"""One-way bodies between the dimensions (ROADMAP 17.107, #339): a 2D platform
under a 3D body and a 3D platform under a 2D body follow the rule of
`World._one_way_ok`. dt = 1/60.

Seen from the side (gravity in the plane) the cross-section of a 3D body goes
through a one-way platform from below and from beside and stands on it from
above, as a 2D body of the same outline does, and nothing holds it along the
normal, as with one-way tiles. Seen from above (gravity on the plane) the
platform holds along the normal like any other.

  1. Jump: box, ball and capsule go up through the platform and stand on it, at
     most 2 cm from the 2D body of the same cross-section at any tick of 2 s.
  2. From below at 8 to 300 m/s, from beside at 5 and 60 m/s: through, with
     the speed kept. From above at 1 to 300 m/s: on top.
  3. `drop_through`: off the upper platform and onto the lower one, also out of
     sleep, also at 60 m/s.
  4. A kinematic platform carries a crate up, and passes one from below.
  5. Seen from above: held along the normal from 1 to 100 m/s, let through by
     `drop_through`; in the plane as in 1 and 2.
  6. A one-way 3D body: a 2D crate goes up through it and stands on it, from
     1 to 200 m/s, and drops through it when asked to.
  7. A row of platforms: balls and boxes that come slanting down on the seams
     at 5 to 60 m/s, turning at up to 20 rad/s, stay on it, as they do on one that is not one-way.
  8. A crowd of 60 on five storeys, moving: nothing NaN, twice the same hash.
"""

from std.math import isfinite, sqrt
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3
from geometry.quat import Quat
from physics2d.shape2d import Poly2, Rot2
from physics2d.dim_world import Shape3
from physics2d.motion import Motion
from physics2d.dim_mixed import EntityId, MixedWorld

comptime DT: Real = 1.0 / 60.0
comptime SIDE = Vec3(0, -10, 0, 0)
comptime DOWN = Vec3(0, 0, -10, 0)
comptime NONE = Vec3(0, 0, 0, 0)


struct Rng(Movable):
    var s: UInt64

    def __init__(out self, seed: UInt64):
        self.s = seed

    def next(mut self) -> UInt64:
        self.s = self.s * 6364136223846793005 + 1442695040888963407
        return self.s >> 33

    def span(mut self, lo: Real, hi: Real) -> Real:
        return lo + (hi - lo) * Real(Int(self.next() % 10000)) / Real(10000)


def shelf(mut w: MixedWorld, at: Vec2, half: Vec2, one_way: Bool = True, motion: Motion = Motion.static) raises -> EntityId:
    var p = w.add_2d(Poly2.box(half[0], half[1]), at, Rot2.identity(), motion, 1, 0)
    w.w2s[0].one_way[w.body(p).slot] = one_way
    return p


def crate(mut w: MixedWorld, at: Vec3, v: Vec3, half: Real = 0.3) raises -> EntityId:
    var e = w.add_3d(Shape3.box(half, half, half), at, Quat.identity(), Motion.dynamic, 1)
    w.w3.v[w.body(e).slot] = v
    return e


def jump(kind: Int, z: Real) raises -> Tuple[Real, Real]:
    """A body jumps at 8 m/s from 1 m under the platform: the most that its 3D
    form is from its 2D form in 2 s, and where it ends."""
    var a = MixedWorld(SIDE)
    var b = MixedWorld(SIDE)
    _ = shelf(a, Vec2(0, 2), Vec2(3, 0.1))
    _ = shelf(b, Vec2(0, 2), Vec2(3, 0.1))
    var ea: EntityId
    var eb: EntityId
    if kind == 0:
        ea = a.add_3d(Shape3.box(0.3, 0.3, 0.3), Vec3(0, 1, z, 0), Quat.identity(), Motion.dynamic, 1)
        eb = b.add_2d(Poly2.box(0.3, 0.3), Vec2(0, 1), Rot2.identity(), Motion.dynamic, 1, 0)
    elif kind == 1:
        ea = a.add_3d(Shape3.sphere(0.3), Vec3(0, 1, z, 0), Quat.identity(), Motion.dynamic, 1)
        eb = b.add_2d(Poly2.circle(Vec2(0, 0), sqrt(Real(0.09) - z * z)), Vec2(0, 1), Rot2.identity(), Motion.dynamic, 1, 0)
    else:
        ea = a.add_3d(Shape3.capsule(0.2, 0.3), Vec3(0, 1, z, 0), Quat.identity(), Motion.dynamic, 1)
        eb = b.add_2d(Poly2.capsule(Vec2(0, -0.3), Vec2(0, 0.3), sqrt(Real(0.04) - z * z)), Vec2(0, 1), Rot2.identity(), Motion.dynamic, 1, 0)
    a.w3.v[a.body(ea).slot] = Vec3(0, 8, 0, 0)
    b.w2s[0].v[b.body(eb).slot] = Vec2(0, 8)
    var worst: Real = 0
    for _ in range(120):
        a.step(DT)
        b.step(DT)
        worst = max(worst, abs(a.position3(ea)[1] - b.position3(eb)[1]))
    return (worst, a.position3(ea)[1])


def flight(gravity: Vec3, at: Vec3, v: Vec3, ticks: Int, drop: Int = 0, half: Real = 0.1) raises -> Tuple[Vec3, Vec3]:
    """A crate thrown at a platform 6 m wide at the origin: where it is after
    `ticks`, and its velocity."""
    var w = MixedWorld(gravity)
    _ = shelf(w, Vec2(0, 0), Vec2(3, half))
    var e = crate(w, at, v)
    if drop > 0:
        w.w3.drop_through(w.body(e), drop)
    for _ in range(ticks):
        w.step(DT)
    return (w.position3(e), w.w3.v[w.body(e).slot])


def flat_flight(y: Real, vy: Real, drop: Int = 0) raises -> Real:
    """A 2D crate thrown at a one-way 3D platform at the origin: its height
    after 2 s."""
    var w = MixedWorld(SIDE)
    var p = w.add_3d(Shape3.box(3, 0.1, 2), Vec3(0, 0, 0.5, 0), Quat.identity(), Motion.static, 1)
    w.w3.one_way[w.body(p).slot] = True
    var e = w.add_2d(Poly2.box(0.3, 0.3), Vec2(0, y), Rot2.identity(), Motion.dynamic, 1, 0)
    w.w2s[0].v[w.body(e).slot] = Vec2(0, vy)
    if drop > 0:
        w.w2s[0].drop_through(w.body(e), drop)
    for _ in range(120):
        w.step(DT)
    return w.position3(e)[1]


def slanting(one_way: Bool, seeds: Int) raises -> Int:
    """Bodies that come slanting down on a row of platforms of 1 m: how many
    are under it 1 s later."""
    var rng = Rng(339)
    var fell = 0
    for k in range(seeds):
        var w = MixedWorld(SIDE)
        for x in range(-20, 20):
            _ = shelf(w, Vec2(Real(x) + 0.5, -0.1), Vec2(0.5, 0.1), one_way)
        var r = rng.span(0.1, 0.4)
        var shape = Shape3.sphere(r) if k % 2 == 0 else Shape3.box(r, r, r)
        var speed = rng.span(5, 60)
        var slope = rng.span(0.2, 1.5)
        var turn = Quat.identity() if k % 2 == 0 else Quat.from_axis_angle(Vec3(0, 0, 1, 0), rng.span(0, 1.5))
        var e = w.add_3d(shape, Vec3(rng.span(-0.5, 0.5), 1.5 + r, rng.span(-0.5, 0.5) * r, 0), turn, Motion.dynamic, 1)
        w.w3.v[w.body(e).slot] = Vec3(speed * slope / 3, -speed, 0, 0)
        w.w3.w[w.body(e).slot] = Vec3(0, 0, rng.span(-20, 20), 0)
        for _ in range(20):
            w.step(DT)
        if w.position3(e)[1] < 0 and abs(w.position3(e)[0]) < 19:
            fell += 1
    return fell


def storeys() raises -> UInt64:
    var w = MixedWorld(SIDE)
    var rng = Rng(5)
    _ = shelf(w, Vec2(0, -0.5), Vec2(12, 0.5), False)
    var lifts = List[EntityId]()
    for k in range(5):
        lifts.append(shelf(w, Vec2(0, 1.5 * Real(k + 1)), Vec2(6, 0.1), True, Motion.kinematic))
    var ids = List[EntityId]()
    for k in range(60):
        var at = Vec3(rng.span(-5, 5), rng.span(0.5, 10), rng.span(-0.1, 0.1), 0)
        if k % 3 == 0:
            ids.append(w.add_2d(Poly2.box(0.2, 0.2), Vec2(at[0], at[1]), Rot2.identity(), Motion.dynamic, 1, 0))
        elif k % 3 == 1:
            ids.append(crate(w, at, NONE, 0.2))
        else:
            ids.append(w.add_3d(Shape3.sphere(0.2), at, Quat.identity(), Motion.dynamic, 1))
    for t in range(400):
        for k in range(5):
            w.w2s[0].v[w.body(lifts[k]).slot] = Vec2(0, Real(0.5) if (t // 60 + k) % 2 == 0 else Real(-0.5))
        if t % 50 == 0:
            for k in range(60):
                if w.dimension(ids[k]) == 3 and k % 2 == 0:
                    w.w3.v[w.body(ids[k]).slot] = Vec3(rng.span(-3, 3), 9, 0, 0)
                elif w.dimension(ids[k]) == 3:
                    w.w3.drop_through(w.body(ids[k]), 15)
        w.step(DT)
        for k in range(60):
            var p = w.position3(ids[k])
            if not (isfinite(p[0]) and isfinite(p[1]) and isfinite(p[2])):
                return 0
    return w.hash() | 1


def main() raises:
    var s = Suite("dim_one_way")

    # 1. the jump of the issue
    for kind in range(3):
        for z in [Real(0), Real(0.1)]:
            var r = jump(kind, z)
            var name = "jump, shape " + String(kind) + " at z " + String(z)
            s.check(r[0] < 0.02 and r[1] > 2.1, name + ": " + String(r[0]) + " m from the 2D body, ends at y " + String(r[1]))

    # 2. each way, slow and fast
    for fast in [Real(8), Real(60), Real(300)]:
        var up = flight(NONE, Vec3(0, -2, 0.1, 0), Vec3(0, fast, 0, 0), 60)
        s.check(abs(up[0][1] - (fast - 2)) < 0.01 * fast and abs(up[1][1] - fast) < 1e-3 * fast, "up through it at " + String(fast) + " m/s: y " + String(up[0][1]))
    for fast in [Real(5), Real(60)]:
        var by = flight(NONE, Vec3(-5, 0, 0.1, 0), Vec3(fast, 0, 0, 0), 120)
        s.check(abs(by[0][0] - (2 * fast - 5)) < 0.01 * fast and abs(by[0][1]) < 1e-3, "from beside at " + String(fast) + " m/s: x " + String(by[0][0]))
    for fast in [Real(1), Real(20), Real(60), Real(300)]:
        var down = flight(SIDE, Vec3(0, 3, 0.1, 0), Vec3(0, -fast, 0, 0), 120)
        s.check(abs(down[0][1] - 0.4) < 0.01, "from above at " + String(fast) + " m/s: y " + String(down[0][1]))

    # 3. asked to drop
    var w = MixedWorld(SIDE)
    _ = shelf(w, Vec2(0, 0), Vec2(3, 0.1))
    _ = shelf(w, Vec2(0, -3), Vec2(3, 0.1))
    var e = crate(w, Vec3(0, 0.5, 0.1, 0), NONE)
    for _ in range(120):
        w.step(DT)
    var slept = w.is_sleeping(e)
    var high = w.position3(e)[1]
    w.w3.drop_through(w.body(e), 20)
    for _ in range(120):
        w.step(DT)
    s.check(slept and abs(high - 0.4) < 0.01 and abs(w.position3(e)[1] + 2.6) < 0.01, "it sleeps on the upper one, y " + String(high) + ", and drops to the lower one, y " + String(w.position3(e)[1]))
    s.check(flight(SIDE, Vec3(0, 3, 0.1, 0), Vec3(0, -60, 0, 0), 60, 30)[0][1] < -50, "at 60 m/s nothing slows one that drops")

    # 4. a platform that moves
    var k = MixedWorld(SIDE)
    var lift = shelf(k, Vec2(0, 0), Vec2(3, 0.1), True, Motion.kinematic)
    k.w2s[0].v[k.body(lift).slot] = Vec2(0, 1)
    var on = crate(k, Vec3(-1, 0.5, 0.1, 0), NONE)
    var over = k.add_3d(Shape3.box(0.3, 0.3, 0.3), Vec3(1, 1.5, 0.1, 0), Quat.identity(), Motion.kinematic, 1)
    for _ in range(180):
        k.step(DT)
    s.check(abs(k.position3(on)[1] - k.position3(lift)[1] - 0.4) < 0.02, "a lift carries the crate: " + String(k.position3(on)[1] - k.position3(lift)[1]) + " m above it")
    s.check(k.position3(over)[1] == 1.5, "and goes past one that hangs in the air")

    # 5. seen from above
    for fast in [Real(1), Real(20), Real(100)]:
        var r = flight(DOWN, Vec3(0, 0, 2, 0), Vec3(0, 0, -fast, 0), 120, 0, 3)
        s.check(abs(r[0][2] - 0.3) < 0.01, "gravity on the plane, along the normal at " + String(fast) + " m/s: z " + String(r[0][2]))
    s.check(flight(DOWN, Vec3(0, 0, 2, 0), NONE, 120, 120, 3)[0][2] < -10, "one that drops goes through")
    for fast in [Real(5), Real(60)]:
        var r = flight(Vec3(0, 0, -0.001, 0), Vec3(0, -2, 0, 0), Vec3(0, fast, 0, 0), 60)
        s.check(abs(r[0][1] - (fast - 2)) < 0.01 * fast, "in the plane from below at " + String(fast) + " m/s: y " + String(r[0][1]))
        r = flight(Vec3(0, 0, -0.001, 0), Vec3(0, 2, 0, 0), Vec3(0, -fast, 0, 0), 60)
        s.check(r[0][1] > 0.39, "and from above it is held: y " + String(r[0][1]))

    # 6. the platform is the 3D body
    s.check(flat_flight(-1, 8) > 0.39, "a 2D crate jumps through a one-way 3D body and stands on it: y " + String(flat_flight(-1, 8)))
    for fast in [Real(1), Real(20), Real(200)]:
        var y = flat_flight(3, -fast)
        s.check(abs(y - 0.4) < 0.01, "from above at " + String(fast) + " m/s: y " + String(y))
    s.check(flat_flight(-3, 200) > 100, "from below at 200 m/s")
    s.check(flat_flight(0.4, 0, 60) < -10, "it drops through when asked to")

    # 7. the seams of a row
    var solid = slanting(False, 400)
    var row = slanting(True, 400)
    s.check(row <= solid, "400 bodies slanting down on a row: " + String(row) + " under it, " + String(solid) + " on solid ones")

    # 8. a crowd
    var h = storeys()
    s.check(h != 0 and h == storeys(), "60 bodies on five moving storeys: finite, twice the same hash")
    s.finish()
