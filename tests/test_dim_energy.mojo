# tier: integration
"""Collisions in `World[D]` never add kinetic energy (ROADMAP 17.107 step 3;
issue #289). No gravity, no damping, so the kinetic energy of a closed room
can only fall, whatever the restitution.

Two causes were measured before the fix. (a) 3D: the world inverse inertia
of a turning plate was refreshed every substep while the effective masses of
its contacts were computed once a tick, so impulses overshot: x 57 in one
tick at restitution 0. (b) The restitution stage gives every contact its own
rebound; a body with several impacts in one tick got back more than the
impacts took: x 4e18 after 120 ticks at restitution 1.

  1. Rooms: 60 bodies (boxes, circles / spheres, rods / plates, a mix) at up
     to 500 m/s per axis in a closed room, D = 2 and 3, restitution 0, 0.5
     and 1, 120 ticks, 4 seeds: the energy never exceeds 1.001 x the start,
     and nothing is outside.
  2. One ball between two walls at restitution 1: keeps its speed within
     1e-4 over 600 ticks (the limit does not brake a clean bounce).
  3. One ball dropped at restitution 0.8 rebounds to 0.603 of its height, as
     before the limit (0.64 less what the rebound speed loses by being taken
     at the start of the tick), while a second ball bounces far away.
  4. A row of 5 touching balls hit by a sixth at restitution 1: momentum
     within 1e-4, energy not above the start.
  5. A single 3D plate thrown at a wall edge on, spinning at 30 rad/s:
     energy never above the start.
  6. A ball at rest hit by a kinematic wall at 5 m/s, restitution 1, leaves
     at 10 m/s: a driven wall may add energy.
  7. With `max_mass_ratio = 10`, rows of 5 to 60 light boxes at 5 to 600 m/s
     into a plate 20 to 5000 times as heavy as one of them, 500 rows for D = 2
     and for D = 3. The plate free: every velocity is bit for bit that of a
     world without the option, and the momentum is kept within 1e-4 (a box
     that flew into one that lay on the plate acted with a tenth of the mass of
     the plate, and a row left with up to 79 times its momentum). The plate
     against a static wall: no tick adds more than a quarter of the first
     energy (3.1 times before).
  8. The same rows without the option, free and at a wall (issue #354): no
     tick adds more than 1e-3 of the first energy (up to 0.095 before: the
     impulses of the impact were still on the contacts in the ticks after it
     and pushed the row apart), and a free row keeps its momentum.
  9. A box that starts up to 0.15 m inside a smooth 45 degree slope is as
     fast as gravity makes it, within 0.05 m/s after 0.25 s. A limit that took
     the work of gravity from how far the box moved counted the push out of
     the slope as a climb: 0.14 to 0.61 m/s instead of 1.77.
 10. Free 3D and 2D bodies that meet, one of each or four of each, beside each
     other or from any side, at 5, 60 and 600 m/s, 300 scenes each (issue
     #483): no tick adds more than 1e-3 of the first energy (1e-2 for four
     from any side), and they keep their momentum in the plane within 1e-5
     (up to 0.13 of it changed beside each other, and 0.16 from any side, issue
     #488: without anything that held them they acted with scaled masses). So
     does one 3D body that gravity presses on a loose plate and that slides
     along it.
"""

from std.memory import bitcast
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3
from geometry.quat import Quat
from scheduler.rng import Pcg32
from physics2d.shape2d import Poly2, Rot2
from physics2d.dim_math import kinetic
from physics2d.dim_mixed import MixedWorld
from physics2d.dim_world import World, Shape3, rot_rotate
from physics2d.motion import Motion

comptime DT: Real = 1.0 / 60.0


def ke2(w: World[2]) -> Float64:
    var s: Float64 = 0
    for k in range(len(w.c)):
        if w.motion[k] != Motion.dynamic:
            continue
        var v = w.v[k]
        s += 0.5 * Float64(w.mass[k]) * (Float64(v[0]) * Float64(v[0]) + Float64(v[1]) * Float64(v[1]))
        s += 0.5 * Float64(w.inertia[k]) * Float64(w.w[k]) * Float64(w.w[k])
    return s


def ke3(w: World[3]) -> Float64:
    var s: Float64 = 0
    for k in range(len(w.c)):
        if w.motion[k] != Motion.dynamic:
            continue
        var v = w.v[k]
        var lw = rot_rotate[3](w.q[k].conjugate(), w.w[k])
        for ax in range(3):
            s += 0.5 * Float64(w.mass[k]) * Float64(v[ax]) * Float64(v[ax])
            s += 0.5 * Float64(w.inertia[k][ax]) * Float64(lw[ax]) * Float64(lw[ax])
    return s


def room2(seed: Int, e: Real, kind: Int) raises -> Tuple[Float64, Int]:
    """Largest energy / start over the run, and the bodies outside at the end."""
    var w = World[2](Vec2(0, 0))
    for side in range(2):
        var p = Real(-5.005) if side == 0 else Real(5.005)
        _ = w.add_body(Poly2.box(5.01, 0.005), Vec2(0, p), Rot2.identity(), Motion.static)
        _ = w.add_body(Poly2.box(0.005, 5.01), Vec2(p, 0), Rot2.identity(), Motion.static)
    var rng = Pcg32.seeded(UInt64(seed))
    for i in range(60):
        var kk = kind if kind < 3 else i % 3
        var sh = Poly2.box(0.15, 0.1) if kk == 0 else (Poly2.circle(Vec2(0, 0), 0.12) if kk == 1 else Poly2.box(0.4, 0.03))
        var s = w.add_body(sh, Vec2(Real(i % 10) - 4.5, Real(i // 10) * 1.2 - 3), Rot2.identity(), Motion.dynamic).slot
        w.v[s] = Vec2(Real(rng.next_f32()) * 1000 - 500, Real(rng.next_f32()) * 1000 - 500)
        w.w[s] = Real(rng.next_f32()) * 60 - 30
        w.restitution[s] = e
    var e0 = ke2(w)
    var worst: Float64 = 0
    for _ in range(120):
        w.step(DT)
        worst = max(worst, ke2(w) / e0)
    var out = 0
    for k in range(4, len(w.c)):
        out += Int(not (abs(w.c[k][0]) < 5.01 and abs(w.c[k][1]) < 5.01))
    return (worst, out)


def room3(seed: Int, e: Real, kind: Int) raises -> Tuple[Float64, Int]:
    var w = World[3](Vec3(0, 0, 0, 0))
    comptime for ax in range(3):
        for side in range(2):
            var h = Vec3(5.01, 5.01, 5.01, 0)
            h[ax] = 0.005
            var p = Vec3(0, 0, 0, 0)
            p[ax] = Real(-5.005) if side == 0 else Real(5.005)
            _ = w.add_body(Shape3.box(h[0], h[1], h[2]), p, Quat.identity(), Motion.static)
    var rng = Pcg32.seeded(UInt64(seed))
    for i in range(60):
        var kk = kind if kind < 3 else i % 3
        var sh = Shape3.box(0.15, 0.1, 0.1) if kk == 0 else (Shape3.sphere(0.12) if kk == 1 else Shape3.box(0.4, 0.03, 0.2))
        var s = w.add_body(sh, Vec3(Real(i % 5) * 2 - 4, Real((i // 5) % 4) * 2 - 3, Real(i // 20) * 2 - 2, 0), Quat.identity(), Motion.dynamic).slot
        w.v[s] = Vec3(Real(rng.next_f32()) * 1000 - 500, Real(rng.next_f32()) * 1000 - 500, Real(rng.next_f32()) * 1000 - 500, 0)
        w.w[s] = Vec3(Real(rng.next_f32()) * 60 - 30, 0, Real(rng.next_f32()) * 60 - 30, 0)
        w.restitution[s] = e
    var e0 = ke3(w)
    var worst: Float64 = 0
    for _ in range(120):
        w.step(DT)
        worst = max(worst, ke3(w) / e0)
    var out = 0
    for k in range(6, len(w.c)):
        out += Int(not (abs(w.c[k][0]) < 5.01 and abs(w.c[k][1]) < 5.01 and abs(w.c[k][2]) < 5.01))
    return (worst, out)


struct Row(ImplicitlyCopyable, Movable):
    """What a row of boxes does to a plate: the most energy one tick added,
    over the first energy, and the momentum over the first, least and most."""

    var rise: Float64
    var low: Float64
    var high: Float64
    var hash: UInt64  # of every velocity in every tick

    def __init__(out self):
        self.rise = 0
        self.low = 1
        self.high = 1
        self.hash = 0

    def see(mut self, before: Float64, now: Float64, first: Float64, push: Float64):
        self.rise = max(self.rise, (now - before) / first)
        self.low = min(self.low, push)
        self.high = max(self.high, push)

    def join(mut self, o: Self):
        self.rise = max(self.rise, o.rise)
        self.low = min(self.low, o.low)
        self.high = max(self.high, o.high)


def row_into_plate[D: Int](seed: Int, wall: Bool, ratio: Real) raises -> Row:
    """With `wall` the plate leans on a static body, which takes the momentum.
    Nothing sleeps: a slow plate that fell asleep would lose its momentum."""
    var rng = Pcg32.seeded(UInt64(seed))
    var n = 5 + Int(rng.next_f32() * 56)
    var gap = Real(rng.next_f32()) * 0.5
    var speed = Real(5) * Real(120) ** Real(rng.next_f32())
    var heavy = Real(20) * Real(250) ** Real(rng.next_f32())
    var off = Real(rng.next_f32()) * 0.4
    var r = Row()
    comptime if D == 2:
        var w = World[2](Vec2(0, 0))
        w.max_mass_ratio = ratio
        w.time_to_sleep = 1e9
        # a box has the mass 0.04, the plate the area 0.2
        _ = w.add_body(Poly2.box(0.05, 1), Vec2(0, 0), Rot2.identity(), Motion.dynamic, heavy * 0.04 / 0.2)
        for k in range(n):
            var i = w.add_body(Poly2.box(0.1, 0.1), Vec2(-0.5 - (gap + 0.2) * Real(k), off), Rot2.identity(), Motion.dynamic, 1).slot
            w.v[i] = Vec2(speed, 0)
        if wall:
            _ = w.add_body(Poly2.box(1, 5), Vec2(1.05, 0), Rot2.identity(), Motion.static)
        var first = ke2(w)
        var last = first
        for _ in range(60):
            w.step(DT)
            var push: Float64 = 0
            for i in range(len(w.v)):
                push += Float64(w.mass[i] * w.v[i][0])
                for ax in range(D):
                    r.hash = r.hash * 1099511628211 + UInt64(bitcast[DType.uint32](w.v[i][ax]))
            var now = ke2(w)
            r.see(last, now, first, push / Float64(Real(n) * 0.04 * speed))
            last = now
    else:
        var w = World[3](Vec3(0, 0, 0, 0))
        w.max_mass_ratio = ratio
        w.time_to_sleep = 1e9
        _ = w.add_body(Shape3.box(0.05, 1, 1), Vec3(0, 0, 0, 0), Quat.identity(), Motion.dynamic, heavy * 0.008 / 0.4)
        for k in range(n):
            var i = w.add_body(Shape3.box(0.1, 0.1, 0.1), Vec3(-0.5 - (gap + 0.2) * Real(k), off, 0, 0), Quat.identity(), Motion.dynamic, 1).slot
            w.v[i] = Vec3(speed, 0, 0, 0)
        if wall:
            _ = w.add_body(Shape3.box(1, 5, 5), Vec3(1.05, 0, 0, 0), Quat.identity(), Motion.static)
        var first = ke3(w)
        var last = first
        for _ in range(60):
            w.step(DT)
            var push: Float64 = 0
            for i in range(len(w.v)):
                push += Float64(w.mass[i] * w.v[i][0])
                for ax in range(D):
                    r.hash = r.hash * 1099511628211 + UInt64(bitcast[DType.uint32](w.v[i][ax]))
            var now = ke3(w)
            r.see(last, now, first, push / Float64(Real(n) * 0.008 * speed))
            last = now
    return r


def state(w: MixedWorld) -> Tuple[Float64, Vec2]:
    """Kinetic energy, and the momentum in the plane."""
    ref a = w.w3
    ref b = w.w2s[0]
    var e: Float64 = 0
    var p = Vec2(0, 0)
    for i in range(len(a.c)):
        e += kinetic[3](a.mass[i], a.inertia[i], a.q[i], a.v[i], a.w[i])
        p = p + Vec2(a.v[i][0], a.v[i][1]) * a.mass[i]
    for i in range(len(b.c)):
        e += kinetic[2](b.mass[i], b.inertia[i], b.q[i], b.v[i], b.w[i])
        p = p + b.v[i] * b.mass[i]
    return (e, p)


def meet(mut rng: Pcg32, many: Int, beside: Bool, fast: Real, down: Real = 0) raises -> Tuple[Float64, Real]:
    """`many` free 3D boxes and as many 2D ones that meet: the most energy a
    tick adds, over the first, and how far the momentum in the plane gets from
    the first, over all masses times `fast`. `down`: gravity on the plane."""

    def at(mut rng: Pcg32, lo: Real, hi: Real) -> Real:
        return lo + (hi - lo) * Real(rng.next_f32())

    var w = MixedWorld(Vec3(0, 0, -down, 0))
    var mass: Real = 0
    for m in range(many):
        var h = Vec3(at(rng, 0.1, 0.8), at(rng, 0.1, 0.8), at(rng, 0.1, 0.8), 0)
        var c = Vec3(at(rng, -0.3, 0.3) - 1.8 * Real(m), at(rng, -0.3, 0.3), 0, 0)
        var turn = Quat.from_axis_angle(Vec3(0, 0, 1, 0), at(rng, -3, 3))
        var spin = Vec3(0, 0, at(rng, -10, 10), 0)
        var v = Vec3(at(rng, -0.2, 0.2), at(rng, -0.2, 0.2), 0, 0) * fast
        var b = Vec2(at(rng, 0.05, 0.6), at(rng, 0.05, 0.6))
        var c2 = Vec2(at(rng, 2, 3) + 1.5 * Real(m), at(rng, -0.5, 0.5))
        var v2 = Vec2(-at(rng, 0.2, 1), at(rng, -0.2, 0.2)) * fast
        if not beside:
            turn = Quat.from_euler(at(rng, -3, 3), at(rng, -1.5, 1.5), at(rng, -3, 3))
            spin = Vec3(at(rng, -10, 10), at(rng, -10, 10), at(rng, -10, 10), 0)
            c = c + Vec3(0, 0, at(rng, 1.4, 2), 0)
            v = v + Vec3(0, 0, -at(rng, 0.2, 1) * fast, 0)
            c2 = Vec2(at(rng, -0.6, 0.6) - 1.8 * Real(m), at(rng, -0.6, 0.6))
            v2 = v2 * 0.1
        var i = w.body(w.add_3d(Shape3.box(h[0], h[1], h[2]), c, turn, Motion.dynamic, at(rng, 0.1, 10))).slot
        w.w3.v[i] = v
        w.w3.w[i] = spin
        var j = w.body(w.add_2d(Poly2.box(b[0], b[1]), c2, Rot2.from_angle(at(rng, -3, 3)), Motion.dynamic, at(rng, 0.5, 10))).slot
        w.w2s[0].v[j] = v2
        w.w2s[0].w[j] = at(rng, -10, 10)
        mass += w.w3.mass[i] + w.w2s[0].mass[j]
    var first = state(w)
    var was = first[0]
    var most: Float64 = 0
    var off: Real = 0
    for _ in range(60):
        w.step(DT)
        var now = state(w)
        most = max(most, (now[0] - was) / first[0])
        was = now[0]
        var d = now[1] - first[1]
        off = max(off, max(abs(d[0]), abs(d[1])) / (mass * fast))
    return (most, off)


def main() raises:
    var s = Suite("dim_energy")

    # 1. rooms
    for e in [Real(0), Real(0.5), Real(1)]:
        for kind in range(4):
            var worst2: Float64 = 0
            var worst3: Float64 = 0
            var out = 0
            for seed in [11, 12, 17, 29]:
                var a = room2(seed, e, kind)
                var b = room3(seed, e, kind)
                worst2 = max(worst2, a[0])
                worst3 = max(worst3, b[0])
                out += a[1] + b[1]
            var tag = "room, restitution " + String(e) + ", shapes " + String(kind) + ": "
            s.check(worst2 <= 1.001, tag + "2D energy never above the start, got x " + String(worst2))
            s.check(worst3 <= 1.001, tag + "3D energy never above the start, got x " + String(worst3))
            s.eqi(out, 0, tag + "nothing outside")

    # 2. a clean bounce keeps its speed
    var w = World[2](Vec2(0, 0))
    _ = w.add_body(Poly2.box(0.5, 5), Vec2(-3, 0), Rot2.identity(), Motion.static)
    _ = w.add_body(Poly2.box(0.5, 5), Vec2(3, 0), Rot2.identity(), Motion.static)
    var ball = w.add_body(Poly2.circle(Vec2(0, 0), 0.2), Vec2(0, 0), Rot2.identity(), Motion.dynamic).slot
    w.v[ball] = Vec2(7, 0)
    w.restitution[ball] = 1
    for _ in range(600):
        w.step(DT)
    s.almost(Float64(abs(w.v[ball][0])), 7, "one ball between two walls, restitution 1: speed kept", tol=7e-4)

    # 3. a drop next to another bounce
    var d = World[3](Vec3(0, -10, 0, 0))
    _ = d.add_body(Shape3.box(50, 0.5, 50), Vec3(0, -0.5, 0, 0), Quat.identity(), Motion.static)
    var one = d.add_body(Shape3.sphere(0.2), Vec3(0, 2.2, 0, 0), Quat.identity(), Motion.dynamic).slot
    var two = d.add_body(Shape3.sphere(0.2), Vec3(20, 1.1, 0, 0), Quat.identity(), Motion.dynamic).slot
    d.restitution[one] = 0.8
    d.restitution[two] = 1
    var hit = False
    var top: Real = 0
    for _ in range(90):
        d.step(DT)
        hit = hit or d.v[one][1] > 0
        if hit:
            top = max(top, d.c[one][1] - 0.2)
    s.almost(Float64(top / 2), 0.60316, "dropped at restitution 0.8: rebounds as before the limit", tol=1e-4)

    # 4. a row of balls
    var r = World[2](Vec2(0, 0))
    for i in range(6):
        var x = Real(i) * 0.4 if i > 0 else Real(-2)
        var id = r.add_body(Poly2.circle(Vec2(0, 0), 0.2), Vec2(x, 0), Rot2.identity(), Motion.dynamic).slot
        r.restitution[id] = 1
    r.v[0] = Vec2(10, 0)
    var p0 = r.mass[0] * 10
    var k0 = ke2(r)
    var kmax: Float64 = 0
    for _ in range(60):
        r.step(DT)
        kmax = max(kmax, ke2(r) / k0)
    var p: Real = 0
    for i in range(6):
        p += r.mass[i] * r.v[i][0]
    s.almost(Float64(p / p0), 1, "row of balls: momentum kept", tol=1e-4)
    s.check(kmax <= 1.0001, "row of balls: energy never above the start, got x " + String(kmax))

    # 5. one spinning plate against a wall
    for e in [Real(0), Real(1)]:
        var worst: Float64 = 0
        for k in range(20):
            var g = World[3](Vec3(0, 0, 0, 0))
            _ = g.add_body(Shape3.box(0.5, 5, 5), Vec3(4, 0, 0, 0), Quat.identity(), Motion.static)
            var pl = g.add_body(Shape3.box(0.4, 0.03, 0.2), Vec3(0, 0, 0, 0), Quat.from_euler(Real(k) * 0.3, Real(k) * 0.17, Real(k) * 0.11), Motion.dynamic).slot
            g.restitution[pl] = e
            g.v[pl] = Vec3(300, 20, 0, 0)
            g.w[pl] = Vec3(30, 0, 30, 0)
            var g0 = ke3(g)
            for _ in range(30):
                g.step(DT)
                worst = max(worst, ke3(g) / g0)
        s.check(worst <= 1.02, "spinning plate, restitution " + String(e) + ": energy never above the start, got x " + String(worst))

    # 6. a driven wall
    var k6 = World[2](Vec2(0, 0))
    var wall = k6.add_body(Poly2.box(0.5, 5), Vec2(-2, 0), Rot2.identity(), Motion.kinematic).slot
    var hitb = k6.add_body(Poly2.circle(Vec2(0, 0), 0.2), Vec2(0, 0), Rot2.identity(), Motion.dynamic).slot
    k6.v[wall] = Vec2(5, 0)
    k6.restitution[hitb] = 1
    for _ in range(60):
        k6.step(DT)
    s.almost(Float64(k6.v[hitb][0]), 10, "kinematic wall at 5 m/s, restitution 1: the ball leaves at 10 m/s", tol=1e-3)

    # 7. rows of light boxes into a heavy plate
    for d in range(2, 4):
        var free = Row()
        var held = Row()
        var other = 0
        var bare = Row()
        for seed in range(500):
            var r = row_into_plate[2](seed, False, 10) if d == 2 else row_into_plate[3](seed, False, 10)
            var plain = row_into_plate[2](seed, False, 0) if d == 2 else row_into_plate[3](seed, False, 0)
            other += Int(r.hash != plain.hash)
            free.join(r)
            bare.join(plain)
            if seed < 250:
                bare.rise = max(bare.rise, (row_into_plate[2](seed, True, 0) if d == 2 else row_into_plate[3](seed, True, 0)).rise)
            held.join(row_into_plate[2](seed, True, 10) if d == 2 else row_into_plate[3](seed, True, 10))
        for seed in [745, 935, 1452, 2056, 2138, 2823, 3100, 3640]:
            held.join(row_into_plate[2](seed, True, 10) if d == 2 else row_into_plate[3](seed, True, 10))
        var tag = String(d) + "D, rows of light boxes into a heavy plate: "
        s.eqi(other, 0, tag + "of 500 free ones differ from a world without max_mass_ratio")
        s.check(free.low > 0.9999 and free.high < 1.0001, tag + "the momentum over the first: " + String(free.low) + " to " + String(free.high))
        s.check(bare.rise < 1e-3, tag + "without max_mass_ratio no tick adds energy (#354), most over the first: " + String(bare.rise))
        s.check(bare.low > 0.9999 and bare.high < 1.0001, tag + "and the momentum over the first: " + String(bare.low) + " to " + String(bare.high))
        s.check(held.rise < 0.25, tag + "at a wall, the most energy one tick adds, over the first: " + String(held.rise))

    # 9. pushed out of a smooth slope while sliding (the slope lies along x, gravity is tilted)
    var g9: Real = 7.0710678
    for deep in [Real(0), Real(0.05), Real(0.15)]:
        var a = World[2](Vec2(g9, -g9))
        a.friction[a.add_body(Poly2.box(100, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static).slot] = 0
        var ab = a.add_body(Poly2.box(0.3, 0.2), Vec2(0, 0.2 - deep), Rot2.identity(), Motion.dynamic).slot
        a.friction[ab] = 0
        var b = World[3](Vec3(g9, -g9, 0, 0))
        b.friction[b.add_body(Shape3.box(100, 0.5, 5), Vec3(0, -0.5, 0, 0), Quat.identity(), Motion.static).slot] = 0
        var bb = b.add_body(Shape3.box(0.3, 0.2, 0.2), Vec3(0, 0.2 - deep, 0, 0), Quat.identity(), Motion.dynamic).slot
        b.friction[bb] = 0
        for _ in range(15):
            a.step(DT)
            b.step(DT)
        var tag = " m inside a smooth slope: after 0.25 s as fast as gravity makes it"
        s.almost(Float64(a.v[ab][0]), Float64(g9) * 0.25, "2D, " + String(deep) + tag, tol=0.05)
        s.almost(Float64(b.v[bb][0]), Float64(g9) * 0.25, "3D, " + String(deep) + tag, tol=0.05)

    # 10. free bodies of the two dimensions that meet
    for many in [1, 4]:
        for beside in [True, False]:
            for fast in [Real(5), Real(60), Real(600)]:
                var rng = Pcg32.seeded(483)
                var most: Float64 = 0
                var off: Real = 0
                for _ in range(300):
                    var got = meet(rng, many, beside, fast)
                    most = max(most, got[0])
                    off = max(off, got[1])
                var what = String(many, " and ", many, " free bodies, ", "beside each other" if beside else "from any side", ", ", fast, " m/s: ")
                s.check(most <= (0.01 if many == 4 and not beside else 0.001), what + String("a tick adds at most ", most, " of the energy"))
                s.check(off <= 1e-5, what + String("the momentum changes by at most ", off))
    var pressed = Pcg32.seeded(488)
    var slid: Real = 0
    for _ in range(300):
        slid = max(slid, meet(pressed, 1, False, 5, 10)[1])
    s.check(slid <= 1e-5, String("300 bodies that come down on a loose plate and stay on it: the momentum in the plane changes by at most ", slid))
    s.finish()
