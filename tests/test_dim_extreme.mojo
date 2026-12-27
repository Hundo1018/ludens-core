# tier: integration
"""Extreme values, the same cases for `World[2]` and `World[3]` (ROADMAP
17.107, case table row 16 in `docs/design/17.107-dimension-param.md`).
dt = 1/60, gravity 10 along -y. Each case runs once with D = 2 (boxes are
`Poly2`) and once with D = 3 (`Shape3`), labelled "2D" / "3D".

  1. Mass ratio 100 : 1: a box of density 100 on a box of density 1 on the
     floor, 300 ticks: the light box is not crushed (its centre stays within
     0.05 of its half height above the floor) and the heavy one stays on it.
  2. A box at 60 m/s against a static wall 0.2 m thick, no gravity: it never
     gets past the wall in 60 ticks.
  3. Two boxes that start 0.5 m inside each other, no gravity: the relative
     displacement of one tick never exceeds `max_push` x dt, and they end
     apart.
  4. A tower of 10 boxes for 5 s: the top box drifts less than 0.05
     sideways and stays within 0.1 of its height. For D = 2 the drift is not
     larger than `World2`'s on the same tower.
  5. A NaN put into one body's velocity: the step goes on, the body is put
     back finite and at rest, `NAN_QUARANTINED` counts 1, another body keeps
     falling.
  6. A plate 1 mm thick dropped on its edge: 300 ticks later no point of it
     is more than 0.01 below the floor and nothing is NaN.
  7. Mass ratio 2000 : 1 on a thin body: a box of 0.864 kg and a sphere land
     on a 1 mm plate of 0.00044 kg that stands on its edge (3D), a box of
     1.44 kg lands on a 1 mm bar of 0.0012 kg (2D). With
     `max_mass_ratio = 10` the plate is never more than 0.02 below the floor
     and never moves faster than 12 m/s along y (the fall alone gives 7). With
     the option off the 3D plate goes deeper than that limit (0.047); of the
     100 poses of case 10, 26 then go deeper than 0.05 and the worst falls
     through the floor: that is the measured reason the option exists.
  8. A bullet of 0.1 kg at 40 m/s straight down onto a box of density 400
     that rests on a box of density 1 (`max_mass_ratio = 10`): the bullet in
     flight is not grouped with the heavy box, so the light box under them is
     never more than 0.02 into the floor.
  9. A small box at 40 m/s straight down onto a box 0.5 m thick that has
     gone to sleep on the floor (a tick moves it 0.67 m, more than the box):
     it never gets below the sleeping box's top by more than 0.1. Also run
     on `World2`.
 10. Case 7's 3D scene with 100 random plate poses and box offsets
     (`max_mass_ratio = 10`): no plate is ever more than 0.12 below the
     floor, at most 5 go deeper than 0.05, and every plate ends within 0.01
     of it. Measured over 400 poses with the end-of-tick sweep: worst 0.104,
     7 deeper than 0.05, mean 0.008 (without the sweep 0.093, 13, 0.013).
     Without the mass ratio option 40 of 200 went deeper than 0.08 and 5
     fell through the floor.
 11. A NaN far away does not reach the others: a tower of 6 boxes, 30 boxes
     falling in a grid, and one more body 30 m to the side. At tick 20 that
     body's velocity gets a NaN in one run and not in the other. For the
     next 60 ticks every other body has bit for bit the same position in
     both runs, the body is finite again and `NAN_QUARANTINED` is 1. The same
     with a NaN position: before the fix that body was put back at its NaN
     start pose every tick (counted 30 times, then asleep and NaN for good).
 12. The tower gate of the 3D solver (`tests/test_solver_gates.mojo`,
     ROADMAP 2.1) on `World[2]` and `World[3]`: ten 0.5 m boxes of 2 kg set
     down with gaps (5 cm over the floor, 2 cm between boxes), box i shifted
     sideways by the offset times -1, 0 or +1, eight offsets from 0 to 1 cm,
     1000 steps. Same limits: every box within 5 cm of the one below, height
     error under 4 cm, top box within 5 cm of the axis.
 13. The same tower dropped from 0.1 m as one piece on `World[3]`, 100
     offsets from 0 to 1 cm, 600 ticks: none falls (issue #290). With last
     tick's impulses matched by the index of the manifold point, which
     changes place, 24 of 400 fell (two builds, 200 offsets each).
 14. Four boxes turned 0.3, 0.6 or 0.785 rad on one or two lighter boxes
     (`World[3]`), 40 offsets each, 10 s: none moves 5 cm. The contact keeps
     4 of the 8 corners of the overlap and changes between two sets of 4. On
     the solver before this case 75 of these 240 stacks moved further.
 15. 40 random stacks: a light cube, on it four cubes up to 8 times as heavy,
     each turned by its own angle and up to 0.1 m off the middle, never
     asleep. From 1 s to 30 s no cube moves 5 mm sideways (#293: before the
     corners of the last tick were kept, 37 of 100 did in 60 s, up to
     0.22 m). And `box_box_manifold` keeps the last corners only while they
     are as deep as the best."""

from std.math import isfinite, nan
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3, length
from geometry.quat import Quat
from collision.manifold import Axes3, LastCorners, box_box_manifold
from diag.counters import NAN_QUARANTINED
from physics2d.shape2d import Poly2, Rot2
from physics2d.world2d import World2
from physics2d.dim_world import World, Shape3, shape_bounds
from physics2d.motion import Motion

comptime DT: Real = 1.0 / 60.0


def w2(g: Real) -> World[2]:
    return World[2](Vec2(0, -g))


def w3(g: Real) -> World[3]:
    return World[3](Vec3(0, -g, 0, 0))


def axes(q: Quat) -> Axes3:
    return [q.rotate(Vec3(1, 0, 0, 0)), q.rotate(Vec3(0, 1, 0, 0)), q.rotate(Vec3(0, 0, 1, 0))]


def box2(mut w: World[2], x: Real, y: Real, hx: Real, hy: Real, motion: Motion, density: Real = 1) raises -> Int:
    return w.add_body(Poly2.box(hx, hy), Vec2(x, y), Rot2.identity(), motion, density).slot


def box3(mut w: World[3], x: Real, y: Real, hx: Real, hy: Real, motion: Motion, density: Real = 1) raises -> Int:
    """The 2D box with a depth of `hx` on each side of z = 0."""
    return w.add_body(Shape3.box(hx, hy, hx), Vec3(x, y, 0, 0), Quat.identity(), motion, density).slot


def tower2(n: Int, jitter: Real) raises -> World[2]:
    var w = w2(10)
    _ = box2(w, 0, -1, 10, 1, Motion.static)
    for i in range(n):
        _ = box2(w, jitter * Real((i * 7) % 3 - 1), Real(0.3) + Real(0.52) * Real(i), 0.25, 0.25, Motion.dynamic, 8)
    return w^


def tower3(n: Int, jitter: Real) raises -> World[3]:
    var w = w3(10)
    _ = box3(w, 0, -1, 10, 1, Motion.static)
    for i in range(n):
        _ = box3(w, jitter * Real((i * 7) % 3 - 1), Real(0.3) + Real(0.52) * Real(i), 0.25, 0.25, Motion.dynamic, 16)
    return w^


def g2_mass_ok() raises -> Bool:
    var a = tower2(1, 0)
    var b = tower3(1, 0)
    return abs(a.mass[1] - 2) < 1e-4 and abs(b.mass[1] - 2) < 1e-4


def crowd2() raises -> World[2]:
    """A floor, a tower of 6, 30 boxes falling in a grid, one body 30 m away (last slot)."""
    var w = w2(10)
    _ = box2(w, 0, -0.5, 40, 0.5, Motion.static)
    for k in range(6):
        _ = box2(w, -6, Real(0.5) + Real(k), 0.5, 0.5, Motion.dynamic)
    for k in range(30):
        _ = box2(w, Real(k % 6) * Real(1.3), Real(2) + Real(k // 6) * Real(1.3), 0.3, 0.3, Motion.dynamic)
    _ = box2(w, 30, 5, 0.5, 0.5, Motion.dynamic)
    return w^


def crowd3() raises -> World[3]:
    var w = w3(10)
    _ = box3(w, 0, -0.5, 40, 0.5, Motion.static)
    for k in range(6):
        _ = box3(w, -6, Real(0.5) + Real(k), 0.5, 0.5, Motion.dynamic)
    for k in range(30):
        _ = box3(w, Real(k % 6) * Real(1.3), Real(2) + Real(k // 6) * Real(1.3), 0.3, 0.3, Motion.dynamic)
    _ = box3(w, 30, 5, 0.5, 0.5, Motion.dynamic)
    return w^


def main() raises:
    var s = Suite("dim_extreme")

    # 1. mass ratio 100 : 1
    var a2 = w2(10)
    _ = box2(a2, 0, -0.5, 10, 0.5, Motion.static)
    var l2 = box2(a2, 0, 0.25, 0.25, 0.25, Motion.dynamic, 1)
    var h2 = box2(a2, 0, 0.75, 0.25, 0.25, Motion.dynamic, 100)
    var a3 = w3(10)
    _ = box3(a3, 0, -0.5, 10, 0.5, Motion.static)
    var l3 = box3(a3, 0, 0.25, 0.25, 0.25, Motion.dynamic, 1)
    var h3 = box3(a3, 0, 0.75, 0.25, 0.25, Motion.dynamic, 100)
    for _ in range(300):
        a2.step(DT)
        a3.step(DT)
    s.check(abs(a2.c[l2][1] - 0.25) < 0.05, "2D 100:1: the light box is not crushed, y = " + String(a2.c[l2][1]))
    s.check(a2.c[h2][1] - a2.c[l2][1] > 0.45, "2D 100:1: the heavy box stays on it")
    s.check(abs(a3.c[l3][1] - 0.25) < 0.05, "3D 100:1: the light box is not crushed, y = " + String(a3.c[l3][1]))
    s.check(a3.c[h3][1] - a3.c[l3][1] > 0.45, "3D 100:1: the heavy box stays on it")

    # 2. 60 m/s against a 0.2 m wall
    var b2 = w2(0)
    _ = box2(b2, 0, 0, 0.1, 3, Motion.static)
    var f2 = box2(b2, -3, 0, 0.1, 0.1, Motion.dynamic)
    b2.v[f2] = Vec2(60, 0)
    var b3 = w3(0)
    _ = b3.add_body(Shape3.box(0.1, 3, 3), Vec3(0, 0, 0, 0), Quat.identity(), Motion.static)
    var f3 = box3(b3, -3, 0, 0.1, 0.1, Motion.dynamic)
    b3.v[f3] = Vec3(60, 0, 0, 0)
    var far2: Real = -10
    var far3: Real = -10
    for _ in range(60):
        b2.step(DT)
        b3.step(DT)
        far2 = max(far2, b2.c[f2][0])
        far3 = max(far3, b3.c[f3][0])
    s.check(far2 < -0.15, "2D 60 m/s: never past the wall, farthest x = " + String(far2))
    s.check(far3 < -0.15, "3D 60 m/s: never past the wall, farthest x = " + String(far3))

    # 3. initial penetration 0.5
    var c2 = w2(0)
    var p2 = box2(c2, 0, 0, 0.5, 0.5, Motion.dynamic)
    var q2 = box2(c2, 0.5, 0.1, 0.5, 0.5, Motion.dynamic)
    var c3 = w3(0)
    var p3 = box3(c3, 0, 0, 0.5, 0.5, Motion.dynamic)
    var q3 = box3(c3, 0.5, 0.1, 0.5, 0.5, Motion.dynamic)
    var push2: Real = 0
    var push3: Real = 0
    var gap2 = c2.c[q2][0] - c2.c[p2][0]
    var gap3 = c3.c[q3][0] - c3.c[p3][0]
    for _ in range(90):
        c2.step(DT)
        c3.step(DT)
        var n2 = c2.c[q2][0] - c2.c[p2][0]
        var n3 = c3.c[q3][0] - c3.c[p3][0]
        push2 = max(push2, abs(n2 - gap2) / DT)
        push3 = max(push3, abs(n3 - gap3) / DT)
        gap2 = n2
        gap3 = n3
    s.check(push2 <= c2.max_push + 0.01, "2D overlap 0.5: pushed apart at no more than max_push, got " + String(push2))
    s.check(push3 <= c3.max_push + 0.01, "3D overlap 0.5: pushed apart at no more than max_push, got " + String(push3))
    s.check(gap2 > 0.98, "2D overlap 0.5: they end apart, gap " + String(gap2))
    s.check(gap3 > 0.98, "3D overlap 0.5: they end apart, gap " + String(gap3))

    # 4. a tower of 10 for 5 s
    var t2 = w2(10)
    var t3 = w3(10)
    var old = World2(Vec2(0, -10))
    _ = box2(t2, 0, -0.5, 10, 0.5, Motion.static)
    _ = box3(t3, 0, -0.5, 10, 0.5, Motion.static)
    _ = old.add_box(Vec2(0, -0.5), 10, 0.5, Motion.static)
    var top2 = 0
    var top3 = 0
    var top_old = old.add_box(Vec2(0, 0.5), 0.5, 0.5, Motion.dynamic)
    for k in range(10):
        top2 = box2(t2, 0, Real(0.5) + Real(k), 0.5, 0.5, Motion.dynamic)
        top3 = box3(t3, 0, Real(0.5) + Real(k), 0.5, 0.5, Motion.dynamic)
        if k > 0:
            top_old = old.add_box(Vec2(0, Real(0.5) + Real(k)), 0.5, 0.5, Motion.dynamic)
    for _ in range(300):
        t2.step(DT)
        t3.step(DT)
        old.step(DT)
    var drift_old = abs(old.position(top_old)[0])
    s.check(abs(t2.c[top2][0]) < 0.05 and abs(t2.c[top2][1] - 9.5) < 0.1, "2D tower of 10: the top box stays in place")
    s.check(abs(t2.c[top2][0]) <= drift_old + 1e-6, "2D tower of 10: drift not larger than World2's")
    s.check(
        abs(t3.c[top3][0]) < 0.05 and abs(t3.c[top3][2]) < 0.05 and abs(t3.c[top3][1] - 9.5) < 0.1,
        "3D tower of 10: the top box stays in place, x = " + String(t3.c[top3][0]) + " y = " + String(t3.c[top3][1]),
    )

    # 5. NaN in a velocity
    var n2 = w2(10)
    var bad2 = box2(n2, 0, 5, 0.5, 0.5, Motion.dynamic)
    var good2 = box2(n2, 4, 5, 0.5, 0.5, Motion.dynamic)
    var n3 = w3(10)
    var bad3 = box3(n3, 0, 5, 0.5, 0.5, Motion.dynamic)
    var good3 = box3(n3, 4, 5, 0.5, 0.5, Motion.dynamic)
    n2.step(DT)
    n3.step(DT)
    n2.v[bad2] = Vec2(nan[DType.float32](), 0)
    n3.v[bad3] = Vec3(nan[DType.float32](), 0, 0, 0)
    for _ in range(10):
        n2.step(DT)
        n3.step(DT)
    s.check(n2.counters.get(NAN_QUARANTINED) == 1, "2D NaN: counted once")
    s.check(isfinite(n2.c[bad2][0]) and isfinite(n2.c[bad2][1]) and isfinite(n2.v[bad2][0]), "2D NaN: the body is finite again")
    s.check(n2.c[good2][1] < 4.9, "2D NaN: another body keeps falling")
    s.check(n3.counters.get(NAN_QUARANTINED) == 1, "3D NaN: counted once")
    s.check(isfinite(n3.c[bad3][0]) and isfinite(n3.c[bad3][1]) and isfinite(n3.v[bad3][0]), "3D NaN: the body is finite again")
    s.check(n3.c[good3][1] < 4.9, "3D NaN: another body keeps falling")

    # 6. a 1 mm plate on its edge
    var e2 = w2(10)
    _ = box2(e2, 0, -0.5, 10, 0.5, Motion.static)
    var pl2 = e2.add_body(Poly2.box(0.0005, 0.3), Vec2(0, 0.5), Rot2.from_angle(0.05), Motion.dynamic).slot
    var e3 = w3(10)
    _ = box3(e3, 0, -0.5, 10, 0.5, Motion.static)
    var pl3 = e3.add_body(Shape3.box(0.0005, 0.3, 0.3), Vec3(0, 0.5, 0, 0), Quat.from_euler(0.2, 0.1, 0.05), Motion.dynamic).slot
    var low2: Real = 10
    var low3: Real = 10
    for _ in range(300):
        e2.step(DT)
        e3.step(DT)
        low2 = min(low2, e2.world_shape[pl2].bounds()[0][1])
        low3 = min(low3, shape_bounds[3](e3.world_shape[pl3])[0][1])
    s.check(low2 > -0.01, "2D plate: never more than 0.01 into the floor, lowest " + String(low2))
    s.check(low3 > -0.01, "3D plate: never more than 0.01 into the floor, lowest " + String(low3))
    s.check(isfinite(e2.c[pl2][1]) and isfinite(e3.c[pl3][1]), "plates: nothing is NaN")

    # 7. 2000 : 1 on a thin body, max_mass_ratio on and off
    var held: Real = 0  # the lowest point of the 3D plate at ratio 10
    for mode in range(2):
        var ratio: Real = 10 if mode == 0 else 0
        var r1: Real = 0.5810001
        var r2: Real = -1.402
        var r3: Real = 2.493
        var h3 = w3(10)
        h3.max_mass_ratio = ratio
        _ = box3(h3, 0, -0.5, 10, 0.5, Motion.static)
        var hp3 = h3.add_body(Shape3.box(0.0005, 0.33, 0.33), Vec3(0, 0.6, 0, 0), Quat.from_euler(r1, r2, r3), Motion.dynamic).slot
        _ = h3.add_body(Shape3.box(0.3, 0.3, 0.3), Vec3(r2 * 0.2, 1.6, r1 * 0.1, 0), Quat.from_euler(r3, r2, r1), Motion.dynamic, 4)
        _ = h3.add_body(Shape3.sphere(0.3), Vec3(r1 * 0.1, 2.6, r2 * 0.2, 0), Quat.identity(), Motion.dynamic, 4)
        var h2 = w2(10)
        h2.max_mass_ratio = ratio
        _ = box2(h2, 0, -0.5, 10, 0.5, Motion.static)
        var hp2 = h2.add_body(Poly2.box(0.0005, 0.3), Vec2(0, 0.4), Rot2.from_angle(0.4), Motion.dynamic).slot
        _ = h2.add_body(Poly2.box(0.3, 0.3), Vec2(0.05, 1.6), Rot2.from_angle(0.3), Motion.dynamic, 4)
        var hl3: Real = 10
        var hl2: Real = 10
        var hv3: Real = 0
        var hv2: Real = 0
        for _ in range(120):
            h3.step(DT)
            h2.step(DT)
            hl3 = min(hl3, shape_bounds[3](h3.world_shape[hp3])[0][1])
            hl2 = min(hl2, h2.world_shape[hp2].bounds()[0][1])
            hv3 = max(hv3, abs(h3.v[hp3][1]))
            hv2 = max(hv2, abs(h2.v[hp2][1]))
        if mode == 0:
            held = hl3
            s.check(hl3 > -0.02, "3D 2000:1, ratio 10: the plate is never more than 0.02 into the floor, lowest " + String(hl3))
            s.check(hv3 < 12, "3D 2000:1, ratio 10: the plate is not thrown, fastest " + String(hv3))
            s.check(hl2 > -0.02, "2D 2000:1, ratio 10: the bar is never more than 0.02 into the floor, lowest " + String(hl2))
            s.check(hv2 < 12, "2D 2000:1, ratio 10: the bar is not thrown, fastest " + String(hv2))
        else:
            s.check(
                hl3 < 2 * held,
                "3D 2000:1, option off: the plate is pressed at least twice as deep into the floor as with ratio 10, lowest "
                + String(hl3) + " against " + String(held),
            )

    # 8. a bullet onto a heavy box on a light box
    var k2 = w2(10)
    k2.max_mass_ratio = 10
    _ = box2(k2, 0, -0.5, 10, 0.5, Motion.static)
    var bl2 = box2(k2, 0, 0.25, 0.25, 0.25, Motion.dynamic, 1)
    _ = box2(k2, 0, 0.75, 0.25, 0.25, Motion.dynamic, 400)
    var k3 = w3(10)
    k3.max_mass_ratio = 10
    _ = box3(k3, 0, -0.5, 10, 0.5, Motion.static)
    var bl3 = box3(k3, 0, 0.25, 0.25, 0.25, Motion.dynamic, 1)
    _ = box3(k3, 0, 0.75, 0.25, 0.25, Motion.dynamic, 400)
    for _ in range(60):
        k2.step(DT)
        k3.step(DT)
    var bu2 = box2(k2, 0, 2.0, 0.05, 0.05, Motion.dynamic, 10)
    var bu3 = box3(k3, 0, 2.0, 0.05, 0.05, Motion.dynamic, 100)
    k2.v[bu2] = Vec2(0, -40)
    k3.v[bu3] = Vec3(0, -40, 0, 0)
    var bd2: Real = 10
    var bd3: Real = 10
    for _ in range(60):
        k2.step(DT)
        k3.step(DT)
        bd2 = min(bd2, k2.world_shape[bl2].bounds()[0][1])
        bd3 = min(bd3, shape_bounds[3](k3.world_shape[bl3])[0][1])
    s.check(bd2 > -0.02, "2D bullet: the light box under the heavy one is never more than 0.02 into the floor, lowest " + String(bd2))
    s.check(bd3 > -0.02, "3D bullet: the light box under the heavy one is never more than 0.02 into the floor, lowest " + String(bd3))
    s.check(k2.c[bu2][1] > 0.9 and k3.c[bu3][1] > 0.9, "bullets: stopped by the heavy box")

    # 9. a fast body onto a sleeping one
    var z2 = w2(10)
    _ = box2(z2, 0, -0.5, 10, 0.5, Motion.static)
    var zs2 = box2(z2, 0, 0.25, 0.25, 0.25, Motion.dynamic)
    var z3 = w3(10)
    _ = box3(z3, 0, -0.5, 10, 0.5, Motion.static)
    var zs3 = box3(z3, 0, 0.25, 0.25, 0.25, Motion.dynamic)
    var zo = World2(Vec2(0, -10))
    _ = zo.add_box(Vec2(0, -0.5), 10, 0.5, Motion.static)
    var zso = zo.add_box(Vec2(0, 0.25), 0.25, 0.25, Motion.dynamic)
    for _ in range(120):
        z2.step(DT)
        z3.step(DT)
        zo.step(DT)
    s.check(not z2.awake[zs2] and not z3.awake[zs3] and not zo.is_awake(zso), "sleeper: the boxes are asleep before the hit")
    var zb2 = box2(z2, 0, 1.5, 0.05, 0.05, Motion.dynamic)
    var zb3 = box3(z3, 0, 1.5, 0.05, 0.05, Motion.dynamic)
    var zbo = zo.add_box(Vec2(0, 1.5), 0.05, 0.05, Motion.dynamic)
    z2.v[zb2] = Vec2(0, -40)
    z3.v[zb3] = Vec3(0, -40, 0, 0)
    zo.set_velocity(zbo, Vec2(0, -40), 0)
    var zl2: Real = 10
    var zl3: Real = 10
    var zlo: Real = 10
    for _ in range(30):
        z2.step(DT)
        z3.step(DT)
        zo.step(DT)
        zl2 = min(zl2, z2.c[zb2][1])
        zl3 = min(zl3, z3.c[zb3][1])
        zlo = min(zlo, zo.position(zbo)[1])
    s.check(zl2 > 0.45, "2D sleeper: the fast box does not pass into the sleeping one, lowest centre " + String(zl2))
    s.check(zl3 > 0.45, "3D sleeper: the fast box does not pass into the sleeping one, lowest centre " + String(zl3))
    s.check(zlo > 0.45, "World2 sleeper: the fast box does not pass into the sleeping one, lowest centre " + String(zlo))
    # 10. case 7 with random poses
    var seed: UInt64 = 20261212
    var deepest: Real = 10
    var deep = 0  # poses that go deeper than 0.05
    var worst_end: Real = 10
    for _ in range(100):
        var x = w3(10)
        x.max_mass_ratio = 10
        _ = box3(x, 0, -0.5, 10, 0.5, Motion.static)
        seed = seed * 6364136223846793005 + 1442695040888963407
        var q1 = Real(Int((seed >> 33) % 6000)) / Real(1000) - 3
        seed = seed * 6364136223846793005 + 1442695040888963407
        var q2 = Real(Int((seed >> 33) % 3000)) / Real(1000) - 1.5
        seed = seed * 6364136223846793005 + 1442695040888963407
        var q3 = Real(Int((seed >> 33) % 6000)) / Real(1000) - 3
        var pp = x.add_body(Shape3.box(0.0005, 0.33, 0.33), Vec3(0, 0.6, 0, 0), Quat.from_euler(q1, q2, q3), Motion.dynamic).slot
        _ = x.add_body(Shape3.box(0.3, 0.3, 0.3), Vec3(q2 * 0.2, 1.6, q1 * 0.1, 0), Quat.from_euler(q3, q2, q1), Motion.dynamic, 4)
        _ = x.add_body(Shape3.sphere(0.3), Vec3(q1 * 0.1, 2.6, q2 * 0.2, 0), Quat.identity(), Motion.dynamic, 4)
        var low: Real = 10
        for _ in range(240):
            x.step(DT)
            low = min(low, shape_bounds[3](x.world_shape[pp])[0][1])
        deepest = min(deepest, low)
        deep += Int(low < -0.05)
        worst_end = min(worst_end, shape_bounds[3](x.world_shape[pp])[0][1])
    s.check(deepest > -0.12, "3D 2000:1, 100 random poses: no plate is ever more than 0.12 into the floor, deepest " + String(deepest))
    s.check(deep <= 5, "3D 2000:1, 100 random poses: at most 5 go deeper than 0.05, got " + String(deep))
    s.check(worst_end > -0.01, "3D 2000:1, 100 random poses: every plate ends on the floor, lowest " + String(worst_end))
    # 11. a NaN far away leaves the others bit for bit as they were
    for kind in range(2):
        var c2 = crowd2()
        var d2 = crowd2()
        var c3 = crowd3()
        var d3 = crowd3()
        for _ in range(20):
            c2.step(DT)
            d2.step(DT)
            c3.step(DT)
            d3.step(DT)
        var far2 = len(c2.alive) - 1
        var far3 = len(c3.alive) - 1
        if kind == 0:
            c2.v[far2] = Vec2(nan[DType.float32](), 0)
            c3.v[far3] = Vec3(0, nan[DType.float32](), 0, 0)
        else:
            c2.c[far2] = Vec2(nan[DType.float32](), nan[DType.float32]())
            c3.c[far3] = Vec3(nan[DType.float32](), 0, 0, 0)
        var same2 = True
        var same3 = True
        for _ in range(60):
            c2.step(DT)
            d2.step(DT)
            c3.step(DT)
            d3.step(DT)
            for k in range(far2):
                if not (c2.c[k][0] == d2.c[k][0] and c2.c[k][1] == d2.c[k][1]):
                    same2 = False
            for k in range(far3):
                if not (c3.c[k][0] == d3.c[k][0] and c3.c[k][1] == d3.c[k][1] and c3.c[k][2] == d3.c[k][2]):
                    same3 = False
        var what = "NaN velocity far away: " if kind == 0 else "NaN position far away: "
        s.check(same2, "2D " + what + "every other body bit for bit as without it")
        s.check(same3, "3D " + what + "every other body bit for bit as without it")
        s.check(isfinite(c2.c[far2][0]) and isfinite(c2.c[far2][1]) and isfinite(c3.c[far3][0]), what + "that body is finite again")
        s.check(c2.counters.get(NAN_QUARANTINED) == 1 and c3.counters.get(NAN_QUARANTINED) == 1, what + "counted once in each world, got " + String(c2.counters.get(NAN_QUARANTINED)) + " and " + String(c3.counters.get(NAN_QUARANTINED)))

    # 12. the 3D solver's tower gate
    var stand2 = True
    var stand3 = True
    var sag2: Real = 0
    var sag3: Real = 0
    var off2: Real = 0
    var off3: Real = 0
    for j in [Real(0), Real(0.0005), Real(0.001), Real(0.002), Real(0.003), Real(0.005), Real(0.008), Real(0.01)]:
        var g2 = tower2(10, j)
        var g3 = tower3(10, j)
        for _ in range(1000):
            g2.step(DT)
            g3.step(DT)
        for i in range(10):
            var want = Real(0.25) + Real(0.5) * Real(i)
            sag2 = max(sag2, abs(g2.c[i + 1][1] - want))
            sag3 = max(sag3, abs(g3.c[i + 1][1] - want))
            if i > 0:
                if abs(g2.c[i + 1][0] - g2.c[i][0]) > 0.05:
                    stand2 = False
                if abs(g3.c[i + 1][0] - g3.c[i][0]) > 0.05 or abs(g3.c[i + 1][2] - g3.c[i][2]) > 0.05:
                    stand3 = False
        off2 = max(off2, abs(g2.c[10][0]))
        off3 = max(off3, abs(g3.c[10][0]), abs(g3.c[10][2]))
    s.check(g2_mass_ok(), "the boxes are 2 kg in both worlds")
    s.check(stand2, "2D tower gate, 8 offsets, 1000 steps: every box within 5 cm of the one below")
    s.check(sag2 < 0.04, "2D tower gate: height error under 4 cm, worst " + String(sag2))
    s.check(off2 < 0.05, "2D tower gate: top box within 5 cm of the axis, worst " + String(off2))
    s.check(stand3, "3D tower gate, 8 offsets, 1000 steps: every box within 5 cm of the one below")
    s.check(sag3 < 0.04, "3D tower gate: height error under 4 cm, worst " + String(sag3))
    s.check(off3 < 0.05, "3D tower gate: top box within 5 cm of the axis, worst " + String(off3))

    # 13. dropped as one piece
    var fell = 0
    for m in range(100):
        var j = Real(m) * Real(0.0001)
        var x = w3(10)
        _ = x.add_body(Shape3.box(2, 0.5, 2), Vec3(0, -0.5, 0, 0), Quat.identity(), Motion.static)
        var last = 0
        for i in range(10):
            last = x.add_body(Shape3.box(0.25, 0.25, 0.25), Vec3(j * Real((i * 7) % 3 - 1), Real(0.35) + Real(0.5) * Real(i), 0, 0), Quat.identity(), Motion.dynamic).slot
        for _ in range(600):
            x.step(DT)
        fell += Int(not (abs(x.c[last][1] - 4.75) < 0.04))
    s.eqi(fell, 0, "tower of ten dropped 0.1 m, 100 offsets: none falls")

    # 14. boxes turned on a lighter box: the contact keeps 4 of the overlap's
    # 8 corners, and not the same 4 every tick. 40 offsets, 10 s
    for under in range(1, 3):
        for yaw in [Real(0.3), Real(0.6), Real(0.7853982)]:
            var moved = 0
            var most: Real = 0
            for o in range(40):
                var w = World[3](Vec3(0, -10, 0, 0))
                _ = w.add_body(Shape3.box(20, 0.5, 20), Vec3(0, -0.5, 0, 0), Quat.identity(), Motion.static)
                var z = Real(0.0037) * Real(o)
                for i in range(under):
                    _ = w.add_body(Shape3.box(0.5, 0.5, 0.5), Vec3(0, Real(i) + 0.5, 0, 0), Quat.identity(), Motion.dynamic)
                for i in range(4):
                    _ = w.add_body(Shape3.box(0.5, 0.5, 0.5), Vec3(0, Real(under + i) + 0.5, z, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), yaw), Motion.dynamic, 4)
                for i in range(1, under + 5):
                    w.can_sleep[i] = False
                for _ in range(600):
                    w.step(Real(1) / 60)
                var m: Real = 0
                for i in range(under + 1, under + 5):
                    m = max(m, max(abs(w.c[i][2] - z), abs(w.c[i][0])))
                most = max(most, m)
                if not (m < 0.05):
                    moved += 1
            s.check(moved == 0, "4 boxes turned by " + String(yaw) + " on " + String(under) + " lighter ones stay within 5 cm, moved " + String(moved) + " of 40, most " + String(most))

    # 15. random stacks on a light cube, each cube turned on its own: from
    # 1 s to 30 s none moves by more than 5 mm (#293)
    var state: UInt64 = 293

    def rnd() {mut} -> Real:
        state = state * 6364136223846793005 + 1442695040888963407
        return Real((state >> 40).cast[DType.float32]()) / Real(16777216)

    var slid = 0
    var farthest: Real = 0
    for _ in range(40):
        var w = w3(10)
        _ = w.add_body(Shape3.box(20, 0.5, 20), Vec3(0, -0.5, 0, 0), Quat.identity(), Motion.static)
        _ = w.add_body(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 0.5, 0, 0), Quat.identity(), Motion.dynamic)
        var density = 1 + 7 * rnd()
        for i in range(4):
            var turn = Quat.from_axis_angle(Vec3(0, 1, 0, 0), rnd() * 1.5707964)
            _ = w.add_body(Shape3.box(0.5, 0.5, 0.5), Vec3(0, Real(i) + 1.5, (rnd() - 0.5) * 0.2, 0), turn, Motion.dynamic, density)
        for i in range(1, 6):
            w.can_sleep[i] = False
        for _ in range(60):
            w.step(DT)
        var at = [w.c[i] for i in range(6)]
        for _ in range(1740):
            w.step(DT)
        var m: Real = 0
        for i in range(1, 6):
            m = max(m, abs(w.c[i][0] - at[i][0]), abs(w.c[i][2] - at[i][2]))
        farthest = max(farthest, m)
        slid += Int(not (m < 0.005))
    s.check(slid == 0, "40 random stacks on a light cube: none slides 5 mm in 29 s, slid " + String(slid) + ", most " + String(farthest))

    # the corners of the last tick stay only while they are as good as any
    var flat = axes(Quat.identity())
    var h = Vec3(0.5, 0.5, 0.5, 0)
    var turned = Quat.from_axis_angle(Vec3(0, 1, 0, 0), 0.7853982)
    var top = Vec3(0, 0.999, 0, 0)
    var fresh = box_box_manifold(Vec3(0), flat, h, top, axes(turned), h)
    var others = Array[Vec3, 4](fill=Vec3(0, 0, 0, 0))
    for k in range(4):
        others[k] = turned.rotate(fresh.points[k])
    var kept = box_box_manifold(Vec3(0), flat, h, top, axes(turned), h, 0, None, LastCorners(others))
    var same = 0
    for k in range(4):
        for q in range(4):
            same += Int(length(kept.points[k] - others[q]) < 1e-4)
    s.eqi(fresh.count, 4, "two boxes at 45 degrees: four of eight corners")
    s.eqi(same, 4, "the four of the last tick stay when the other four are as good")
    var tilted = Quat.from_axis_angle(Vec3(1, 0, 0, 0), 0.02) * turned
    var new = box_box_manifold(Vec3(0), flat, h, top, axes(tilted), h)
    kept = box_box_manifold(Vec3(0), flat, h, top, axes(tilted), h, 0, None, LastCorners(others))
    var low: Real = 0
    var low_kept: Real = 0
    for k in range(4):
        low = max(low, new.depths[k])
        low_kept = max(low_kept, kept.depths[k])
    s.check(low_kept > low - 0.002, "tilted by 0.02: the deepest corner is among them, " + String(low_kept) + " of " + String(low))
    s.finish()
