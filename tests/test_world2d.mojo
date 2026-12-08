# tier: integration
"""2D rigid-body world (ROADMAP 17.106): `physics2d.World2`.

dt = 1/60, gravity (0, -10) unless stated.

  1. Mass: box 2 x 1 m at density 3 = 6 kg, I = m (w^2 + h^2) / 12;
     circle r 0.5 at 1 = pi / 4; capsule = rectangle + disc; a triangle's
     centroid at the mean of its vertices.
  2. Resting: a box and a circle dropped on a static ground box come to
     rest on it (within the linear slop) and fall asleep; a 10-box stack
     stands for 5 s (top box drifts < 1 cm sideways).
  3. Tiles: a frictionless box sliding at 5 m/s across a 40-tile floor keeps
     its speed and never lifts (the seams expose no faces); a box dropped
     into a 1-tile pit lands on the pit floor.
  4. One-way tiles: a circle thrown up from below passes through and lands
     on top; it stays there; `drop_through` lets it fall through.
  5. Fast bodies: a circle at 60 m/s does not pass a 0.2 m static wall.
  6. Restitution 0.5: a ball dropped onto the floor rebounds at half the
     impact speed (within 5 %).
  7. Kinematic platform starting at 2 m/s: the box lags by the friction
     ramp (v^2 / 2 mu g = 0.33 m), then rides without slipping.
  8. Sleep and wake: a sleeping box is woken by a box dropped on it.
  9. NaN guard: a body given a NaN velocity is put back and counted.
 10. Invalid input raises; a removed body's id raises; the slot is reused
     with a new generation.
 11. Determinism: the same scene built twice steps to the same hash.
"""

from std.math import sqrt
from harness.runner import Suite
from geometry.vec import Real, Vec2
from diag.counters import NAN_QUARANTINED
from physics2d.shape2d import Poly2, mass_of, PI
from physics2d.world2d import World2, BodyId2, MOTION_STATIC, MOTION_KINEMATIC, MOTION_DYNAMIC
from physics2d.tile2d import TileGrid2, TILE_SOLID, TILE_ONE_WAY

comptime DT: Real = 1.0 / 60.0


def run(mut w: World2, steps: Int):
    for _ in range(steps):
        w.step(DT)


def case_mass(mut s: Suite) raises:
    var b = mass_of(Poly2.box(1, 0.5), 3)
    s.almost(Float64(b.mass), 6, "box mass", tol=1e-5)
    s.almost(Float64(b.inertia), Float64(6 * (4 + 1) / Real(12)), "box inertia", tol=1e-5)
    var c = mass_of(Poly2.circle(Vec2(0, 0), 0.5), 1)
    s.almost(Float64(c.mass), Float64(PI / 4), "circle mass", tol=1e-6)
    s.almost(Float64(c.inertia), Float64(PI / 4 * Real(0.125)), "circle inertia", tol=1e-6)
    var k = mass_of(Poly2.capsule(Vec2(-0.5, 0), Vec2(0.5, 0), 0.25), 2)
    s.almost(Float64(k.mass), Float64(2 * (1 * 0.5 + PI * 0.0625)), "capsule mass", tol=1e-5)
    var tri = List[Vec2]()
    tri.append(Vec2(0, 0))
    tri.append(Vec2(3, 0))
    tri.append(Vec2(0, 3))
    var t = mass_of(Poly2.polygon(tri), 1)
    s.almost(Float64(t.center[0]), 1, "triangle centroid x", tol=1e-5)
    s.almost(Float64(t.center[1]), 1, "triangle centroid y", tol=1e-5)
    s.almost(Float64(t.mass), 4.5, "triangle mass", tol=1e-5)


def case_rest(mut s: Suite) raises:
    var w = World2()
    _ = w.add_box(Vec2(0, -1), 20, 1, MOTION_STATIC)
    var box = w.add_box(Vec2(-2, 2), 0.5, 0.5, MOTION_DYNAMIC)
    var ball = w.add_circle(Vec2(2, 3), 0.5, MOTION_DYNAMIC)
    run(w, 240)
    s.almost(Float64(w.position(box)[1]), 0.5, "box rests on ground", tol=0.01)
    s.almost(Float64(w.position(ball)[1]), 0.5, "circle rests on ground", tol=0.01)
    s.check(not w.is_awake(box), "box asleep after 4 s")
    s.check(not w.is_awake(ball), "circle asleep after 4 s")
    print("  box y", w.position(box)[1], "circle y", w.position(ball)[1])

    var st = World2()
    _ = st.add_box(Vec2(0, -1), 20, 1, MOTION_STATIC)
    var top = BodyId2(0, 0)
    for i in range(10):
        top = st.add_box(Vec2(0, 0.5 + Real(i) * 1.0), 0.5, 0.5, MOTION_DYNAMIC)
    run(st, 300)
    var p = st.position(top)
    s.check(abs(p[0]) < 0.01, "10-box stack: top drifts < 1 cm")
    s.almost(Float64(p[1]), 9.5, "10-box stack: top height", tol=0.05)
    print("  stack top", p[0], p[1], "awake", st.awake_count())


def floor_grid(width: Int) raises -> TileGrid2:
    var g = TileGrid2(Vec2(0, 0), 1, width, 8)
    for x in range(width):
        g.set(x, 0, TILE_SOLID)
    return g^


def case_tiles(mut s: Suite) raises:
    var w = World2()
    var g = floor_grid(40)
    g.friction = 0
    w.set_tiles(g^)
    var box = w.add_box(Vec2(2, 1.5), 0.5, 0.5, MOTION_DYNAMIC)
    w.set_friction(box, 0)
    run(w, 30)
    w.set_velocity(box, Vec2(5, 0))
    var max_vy: Real = 0
    var min_vx: Real = 1e9
    for _ in range(300):
        w.step(DT)
        max_vy = max(max_vy, abs(w.velocity(box)[1]))
        min_vx = min(min_vx, w.velocity(box)[0])
        if w.position(box)[0] > 37:
            break
    s.check(max_vy < 0.01, "sliding box never lifts at a tile seam")
    s.check(min_vx > 4.99, "sliding box keeps its speed")
    s.almost(Float64(w.position(box)[1]), 1.5, "sliding box stays on the floor", tol=0.01)
    print("  slide max |vy|", max_vy, "min vx", min_vx)

    var p = World2()
    var pg = floor_grid(10)
    pg.set(5, 0, 0)  # a 1-tile pit...
    pg.set(5, 0, TILE_SOLID)
    pg.set(4, 1, TILE_SOLID)
    pg.set(6, 1, TILE_SOLID)
    p.set_tiles(pg^)
    var c = p.add_box(Vec2(5.5, 4), 0.3, 0.3, MOTION_DYNAMIC)
    run(p, 180)
    s.almost(Float64(p.position(c)[1]), 1.3, "box lands in a 1-tile pit", tol=0.01)
    s.almost(Float64(p.position(c)[0]), 5.5, "box stays centred in the pit", tol=0.01)


def case_one_way(mut s: Suite) raises:
    var w = World2()
    var g = floor_grid(10)
    for x in range(3, 7):
        g.set(x, 3, TILE_ONE_WAY)
    w.set_tiles(g^)
    var ball = w.add_circle(Vec2(5, 1.5), 0.4, MOTION_DYNAMIC)
    run(w, 10)
    w.set_velocity(ball, Vec2(0, 10))
    run(w, 120)
    s.almost(Float64(w.position(ball)[1]), 4.4, "passes up through a one-way tile and lands on it", tol=0.01)
    run(w, 60)
    s.almost(Float64(w.position(ball)[1]), 4.4, "stays on the one-way tile", tol=0.01)
    w.drop_through(ball, 20)
    run(w, 120)
    s.almost(Float64(w.position(ball)[1]), 1.4, "drop_through falls to the floor", tol=0.01)


def case_fast(mut s: Suite) raises:
    var w = World2(Vec2(0, 0))
    _ = w.add_box(Vec2(10, 0), 0.1, 2, MOTION_STATIC)
    var b = w.add_circle(Vec2(0, 0), 0.1, MOTION_DYNAMIC)
    w.set_velocity(b, Vec2(60, 0))
    run(w, 60)
    s.check(w.position(b)[0] < 10, "60 m/s circle stopped by a 0.2 m wall")
    print("  fast circle x", w.position(b)[0])


def case_restitution(mut s: Suite) raises:
    var w = World2()
    _ = w.add_box(Vec2(0, -1), 5, 1, MOTION_STATIC)
    var b = w.add_circle(Vec2(0, 5), 0.5, MOTION_DYNAMIC)
    w.set_restitution(b, 0.5)
    var impact: Real = 0
    var rebound: Real = 0
    for _ in range(120):
        var before = w.velocity(b)[1]
        w.step(DT)
        var after = w.velocity(b)[1]
        if before < 0 and after > 0 and impact == 0:
            impact = -before
            rebound = after
    s.check(impact > 0, "ball hits the floor")
    s.almost(Float64(rebound / impact), 0.5, "rebound / impact = restitution", tol=0.05)
    print("  impact", impact, "rebound", rebound)


def case_kinematic(mut s: Suite) raises:
    var w = World2()
    var plat = w.add_box(Vec2(0, 0), 2, 0.25, MOTION_KINEMATIC)
    var box = w.add_box(Vec2(0, 0.75), 0.5, 0.5, MOTION_DYNAMIC)
    run(w, 30)
    var dx_mid: Real = 0
    for k in range(120):
        w.move_to(plat, Vec2(Real(k + 1) * 2 * DT, 0), DT)
        w.step(DT)
        if k == 59:
            dx_mid = w.position(box)[0] - w.position(plat)[0]
    var dx = w.position(box)[0] - w.position(plat)[0]
    # friction (mu 0.6) takes 2 / 6 s to bring the box to 2 m/s: it lags
    # 2^2 / (2 * 6) = 0.33 m, then rides without slipping
    s.almost(Float64(dx), -0.3333, "box lags by the friction ramp", tol=0.01)
    s.check(abs(dx - dx_mid) < 1e-3, "then rides the moving platform without slipping")
    s.almost(Float64(w.position(plat)[0]), 4, "platform moved 4 m", tol=1e-3)
    print("  platform x", w.position(plat)[0], "box - platform", dx)


def case_wake(mut s: Suite) raises:
    var w = World2()
    _ = w.add_box(Vec2(0, -1), 20, 1, MOTION_STATIC)
    var a = w.add_box(Vec2(0, 0.5), 0.5, 0.5, MOTION_DYNAMIC)
    run(w, 120)
    s.check(not w.is_awake(a), "box asleep")
    var b = w.add_box(Vec2(0, 3), 0.5, 0.5, MOTION_DYNAMIC)
    var woke = False
    for _ in range(120):
        w.step(DT)
        if w.is_awake(a):
            woke = True
    s.check(woke, "falling box wakes the sleeping one")
    s.almost(Float64(w.position(b)[1]), 1.5, "dropped box rests on the other", tol=0.02)


def case_nan(mut s: Suite) raises:
    var w = World2()
    var b = w.add_circle(Vec2(0, 5), 0.5, MOTION_DYNAMIC)
    run(w, 10)
    var y = w.position(b)[1]
    w.v[b.slot] = Vec2(Real.MAX, 0) * 10
    w.step(DT)
    s.check(w.counters.get(NAN_QUARANTINED) == 1, "NaN counted")
    s.almost(Float64(w.position(b)[1]), Float64(y), "body put back at the step start", tol=1e-6)
    run(w, 10)
    s.check(w.position(b)[1] < y, "simulation continues after the guard")


def case_errors(mut s: Suite) raises:
    var w = World2()
    var raised = 0
    try:
        _ = w.add_circle(Vec2(0, 0), 0, MOTION_DYNAMIC)
    except:
        raised += 1
    try:
        _ = w.add_box(Vec2(0, 0), 1, 1, 7)
    except:
        raised += 1
    try:
        var bad = List[Vec2]()
        bad.append(Vec2(0, 0))
        bad.append(Vec2(0, 1))
        bad.append(Vec2(1, 0))
        _ = w.add_polygon(Vec2(0, 0), bad, MOTION_DYNAMIC)
    except:
        raised += 1
    var b = w.add_circle(Vec2(0, 0), 1, MOTION_DYNAMIC)
    w.remove_body(b)
    try:
        _ = w.position(b)
    except:
        raised += 1
    try:
        w.set_restitution(b, 0.5)
    except:
        raised += 1
    s.eqi(raised, 5, "5 invalid calls raise")
    var c = w.add_circle(Vec2(0, 0), 1, MOTION_DYNAMIC)
    s.check(c.slot == b.slot and c.gen == b.gen + 1, "slot reused with a new generation")
    s.check(not w.is_valid(b) and w.is_valid(c), "old id invalid, new id valid")


def scene_hash() raises -> UInt64:
    var w = World2()
    var g = floor_grid(30)
    for x in range(8, 14):
        g.set(x, 4, TILE_ONE_WAY)
    w.set_tiles(g^)
    for i in range(60):
        var p = Vec2(2 + Real(i % 12) * 2.1, 6 + Real(i // 12) * 1.3)
        if i % 3 == 0:
            _ = w.add_box(p, 0.4, 0.3, MOTION_DYNAMIC)
        elif i % 3 == 1:
            _ = w.add_circle(p, 0.35, MOTION_DYNAMIC)
        else:
            _ = w.add_capsule(p, Vec2(-0.3, 0), Vec2(0.3, 0), 0.2, MOTION_DYNAMIC)
    run(w, 240)
    return w.hash()


def case_determinism(mut s: Suite) raises:
    var a = scene_hash()
    var b = scene_hash()
    s.check(a == b, "same scene, same hash")
    print("  scene hash", hex(a))


def main() raises:
    var s = Suite("world2d")
    case_mass(s)
    case_rest(s)
    case_tiles(s)
    case_one_way(s)
    case_fast(s)
    case_restitution(s)
    case_kinematic(s)
    case_wake(s)
    case_nan(s)
    case_errors(s)
    case_determinism(s)
    s.finish()
