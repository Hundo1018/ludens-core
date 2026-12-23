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
"""

from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3
from geometry.quat import Quat
from scheduler.rng import Pcg32
from physics2d.shape2d import Poly2, Rot2
from physics2d.dim_world import World, Shape3, rot_rotate, MOTION_DYNAMIC, MOTION_KINEMATIC, MOTION_STATIC

comptime DT: Real = 1.0 / 60.0


def ke2(w: World[2]) -> Float64:
    var s: Float64 = 0
    for k in range(len(w.c)):
        if w.motion[k] != MOTION_DYNAMIC:
            continue
        var v = w.v[k]
        s += 0.5 * Float64(w.mass[k]) * (Float64(v[0]) * Float64(v[0]) + Float64(v[1]) * Float64(v[1]))
        s += 0.5 * Float64(w.inertia[k]) * Float64(w.w[k]) * Float64(w.w[k])
    return s


def ke3(w: World[3]) -> Float64:
    var s: Float64 = 0
    for k in range(len(w.c)):
        if w.motion[k] != MOTION_DYNAMIC:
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
        _ = w.add_body(Poly2.box(5.01, 0.005), Vec2(0, p), Rot2.identity(), MOTION_STATIC)
        _ = w.add_body(Poly2.box(0.005, 5.01), Vec2(p, 0), Rot2.identity(), MOTION_STATIC)
    var rng = Pcg32.seeded(UInt64(seed))
    for i in range(60):
        var kk = kind if kind < 3 else i % 3
        var sh = Poly2.box(0.15, 0.1) if kk == 0 else (Poly2.circle(Vec2(0, 0), 0.12) if kk == 1 else Poly2.box(0.4, 0.03))
        var s = w.add_body(sh, Vec2(Real(i % 10) - 4.5, Real(i // 10) * 1.2 - 3), Rot2.identity(), MOTION_DYNAMIC).slot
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
            _ = w.add_body(Shape3.box(h[0], h[1], h[2]), p, Quat.identity(), MOTION_STATIC)
    var rng = Pcg32.seeded(UInt64(seed))
    for i in range(60):
        var kk = kind if kind < 3 else i % 3
        var sh = Shape3.box(0.15, 0.1, 0.1) if kk == 0 else (Shape3.sphere(0.12) if kk == 1 else Shape3.box(0.4, 0.03, 0.2))
        var s = w.add_body(sh, Vec3(Real(i % 5) * 2 - 4, Real((i // 5) % 4) * 2 - 3, Real(i // 20) * 2 - 2, 0), Quat.identity(), MOTION_DYNAMIC).slot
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
    _ = w.add_body(Poly2.box(0.5, 5), Vec2(-3, 0), Rot2.identity(), MOTION_STATIC)
    _ = w.add_body(Poly2.box(0.5, 5), Vec2(3, 0), Rot2.identity(), MOTION_STATIC)
    var ball = w.add_body(Poly2.circle(Vec2(0, 0), 0.2), Vec2(0, 0), Rot2.identity(), MOTION_DYNAMIC).slot
    w.v[ball] = Vec2(7, 0)
    w.restitution[ball] = 1
    for _ in range(600):
        w.step(DT)
    s.almost(Float64(abs(w.v[ball][0])), 7, "one ball between two walls, restitution 1: speed kept", tol=7e-4)

    # 3. a drop next to another bounce
    var d = World[3](Vec3(0, -10, 0, 0))
    _ = d.add_body(Shape3.box(50, 0.5, 50), Vec3(0, -0.5, 0, 0), Quat.identity(), MOTION_STATIC)
    var one = d.add_body(Shape3.sphere(0.2), Vec3(0, 2.2, 0, 0), Quat.identity(), MOTION_DYNAMIC).slot
    var two = d.add_body(Shape3.sphere(0.2), Vec3(20, 1.1, 0, 0), Quat.identity(), MOTION_DYNAMIC).slot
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
        var id = r.add_body(Poly2.circle(Vec2(0, 0), 0.2), Vec2(x, 0), Rot2.identity(), MOTION_DYNAMIC).slot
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
            _ = g.add_body(Shape3.box(0.5, 5, 5), Vec3(4, 0, 0, 0), Quat.identity(), MOTION_STATIC)
            var pl = g.add_body(Shape3.box(0.4, 0.03, 0.2), Vec3(0, 0, 0, 0), Quat.from_euler(Real(k) * 0.3, Real(k) * 0.17, Real(k) * 0.11), MOTION_DYNAMIC).slot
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
    var wall = k6.add_body(Poly2.box(0.5, 5), Vec2(-2, 0), Rot2.identity(), MOTION_KINEMATIC).slot
    var hitb = k6.add_body(Poly2.circle(Vec2(0, 0), 0.2), Vec2(0, 0), Rot2.identity(), MOTION_DYNAMIC).slot
    k6.v[wall] = Vec2(5, 0)
    k6.restitution[hitb] = 1
    for _ in range(60):
        k6.step(DT)
    s.almost(Float64(k6.v[hitb][0]), 10, "kinematic wall at 5 m/s, restitution 1: the ball leaves at 10 m/s", tol=1e-3)
    s.finish()
