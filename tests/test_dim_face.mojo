# tier: integration
"""A 3D body that reaches a 2D entity along the plane's normal is stopped by
it, as by a thin plate (ROADMAP 17.107; `MixedWorld` face contacts in
`physics2d/dim_mixed.mojo`). dt = 1/60.

Before face contacts a ball of radius 0.2 went through the middle of a 2D
box and was pushed sideways by 0.046 m (20 m/s) to 0.58 m (0.3 m/s).

  1. No gravity, plane z = 0, a dynamic 2D box 1 x 1 at the origin. A ball of
     radius 0.2 comes along -z at 0.3, 2, 20 and 60 m/s onto the box: it
     never gets nearer the plane than 0.17, is not pushed sideways (less
     than 0.01), and the 2D box does not move.
  2. The same ball beside the box (x = 1): nothing stops it, it ends past
     the plane.
  3. From the other side (along +z): stopped the same way.
  4. A ball of radius 1 and density 1000 at 10 m/s onto a 2D box 0.3 wide:
     stopped (a 2D entity does not move along the normal, whatever the
     masses). Its lowest point just outside the box (x = 0.4): not stopped.
  5. Top view: plane y = 0 seen from above, gravity along -y. A tilted 3D
     box dropped on a static 2D box comes to rest on it (lowest point within
     0.02 of the plane for the last 60 of 300 ticks); a 3D box dropped on a
     2D circle too; a ball dropped where there is no 2D entity falls through
     the plane.
  6. The support leaves: a 3D box asleep on a dynamic 2D box; the 2D box is
     sent away at 5 m/s; within 2 s the 3D box has fallen through the plane.
  7. 200 random balls (radius 0.1 to 0.4, speed 1 to 60, either side) aimed
     inside a 2D box 2 x 2: none ends on the other side of the plane.
  8. A body already across the plane is still handled by the cross-section
     contact: a ball of radius 0.5 centred 0.2 from the plane and moving in
     the plane at 2 m/s pushes a 2D box (as `test_dim_cross`).
  9. Top view: a 3D box 1 x 0.2 x 1 dropped flat on a static 2D box 0.4
     wide, and on a 2D circle of radius 0.2 (every vertex of the 3D box is
     outside the 2D entity): it rests on it. Dropped off-centre on the 2D
     box so that its centre is not over it: it tips and falls past.
 10. Friction, top view, no damping: a dynamic 2D box 2 x 2 moving at
     2 m/s in the plane with a 3D box at rest on it. After 1 s the 3D box
     moves with it (within 0.05 m/s of the 2D box) and the in-plane momentum
     of the pair is what it was (relative error below 1e-3).
 11. Friction on a static 2D box 20 x 20: a 3D box sliding at 3 m/s stops,
     after 0.75 m (v^2 / (2 x 0.6 x 10)) within 0.15.
 12. Warm start, top view: towers of 0.5 m 3D boxes on a static 2D box,
     set down and dropped from 0.1 m, four and ten high, eight sideways
     offsets up to 1 cm (the offsets of `test_dim_extreme` case 12), also at
     density 100. After 600 ticks the lowest box is never more than 2 mm
     past the plane at rest (measured 0.3 mm under four, 0.7 mm under
     ten), every box is within 5 cm of the one below, and the top box is
     within 4 cm of its height. Before the warm start the lowest of four
     was 3.8 mm past the plane and the tower of ten went 17 mm in and fell. (Dropped from 1 m as one piece
     a tower of ten falls over on a 3D floor too, in 2 of 3 offsets
     measured, so that drop is not a check of this contact.)
 13. Warm start, the support moves: a 2D box 4 x 4 is sped up by 1 m/s^2
     for 2 s (a tower 2 m high and 0.5 m wide tips above 2.5 m/s^2) and
     coasts for 1 s with a tower of four 3D boxes on it; the top box stays
     within 5 cm of the bottom one in the plane and the bottom one moves
     with the 2D box (within 0.05 m/s).
 14. Warm start, a reused slot: a box of density 100 at rest on a 2D box
     is removed and a box of density 1 takes its slot at the same place;
     it is never faster than 0.2 m/s upward. (Measured 0.0 with and without
     the generation check: an impulse that is too large is taken back in
     the same substep, so this guards the behaviour, not that check.)
"""

from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3
from geometry.quat import Quat
from physics2d.shape2d import Poly2, Rot2
from physics2d.dim_world import Shape3, shape_bounds
from physics2d.motion import Motion
from physics2d.dim_mixed import MixedWorld, Plane3

comptime DT: Real = 1.0 / 60.0


@fieldwise_init
struct Shot(Copyable, ImplicitlyCopyable, Movable):
    var nearest: Real  # smallest side * z of the ball's centre
    var end_z: Real
    var drift: Real  # largest |x - x0| + |y - y0|
    var box_moved: Real
    var faces: Int  # ticks with a face contact


def shoot(radius: Real, density: Real, x: Real, side: Real, speed: Real, half: Real, ticks: Int) raises -> Shot:
    """A 2D box of half width `half` at the origin of plane z = 0, a ball at
    (x, 0, side * (radius + 0.5)) moving toward the plane at `speed`."""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    var box = w.add_2d(Poly2.box(half, half), Vec2(0, 0), Rot2.identity(), Motion.dynamic)
    var ball = w.add_3d(Shape3.sphere(radius), Vec3(x, 0, side * (radius + 0.5), 0), Quat.identity(), Motion.dynamic, density)
    var bs = w.body(ball).slot
    var xs = w.body(box).slot
    w.w3.v[bs] = Vec3(0, 0, -side * speed, 0)
    var o = Shot(100, 0, 0, 0, 0)
    for _ in range(ticks):
        w.step(DT)
        var c = w.w3.c[bs]
        o.nearest = min(o.nearest, side * c[2])
        o.drift = max(o.drift, abs(c[0] - x) + abs(c[1]))
        o.box_moved = max(o.box_moved, abs(w.w2s[0].c[xs][0]) + abs(w.w2s[0].c[xs][1]))
        if w.face_contact_count() > 0:
            o.faces += 1
    o.end_z = side * w.w3.c[bs][2]
    return o


def top_view() raises -> MixedWorld:
    """Plane y = 0 seen from above, gravity -y, no z = 0 entities."""
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    var top = w.add_plane(Plane3.xz(0))
    _ = w.set_default_plane(top)
    return w^


def lowest(w: MixedWorld, slot: Int) -> Real:
    return shape_bounds[3](w.w3.world_shape[slot])[0][1]


def main() raises:
    var s = Suite("dim_face")

    # 1. stopped at every speed
    var speeds = [Real(0.3), Real(2), Real(20), Real(60)]
    for k in range(4):
        var o = shoot(0.2, 1, 0.1, 1, speeds[k], 0.5, 300)
        var tag = "ball at " + String(speeds[k]) + " m/s: "
        s.check(o.nearest > 0.17, tag + "never nearer the plane than 0.17, got " + String(o.nearest))
        s.check(o.drift < 0.01, tag + "not pushed sideways, drift " + String(o.drift))
        s.check(o.box_moved < 1e-4, tag + "the 2D box does not move, moved " + String(o.box_moved))
        s.check(o.faces > 0, tag + "a face contact was made")

    # 2. beside the box
    var miss = shoot(0.2, 1, 1.0, 1, 2, 0.5, 300)
    s.check(miss.end_z < -1, "ball beside the box: passes the plane, ends at " + String(miss.end_z))
    s.check(miss.faces == 0, "ball beside the box: no face contact")

    # 3. the other side
    var back = shoot(0.2, 1, 0.1, -1, 20, 0.5, 300)
    s.check(back.nearest > 0.17, "from the other side: stopped, nearest " + String(back.nearest))

    # 4. heavy on small
    var heavy = shoot(1, 1000, 0, 1, 10, 0.15, 300)
    s.check(heavy.nearest > 0.97, "heavy ball on a small 2D box: stopped, nearest " + String(heavy.nearest))
    s.check(heavy.box_moved < 1e-4, "heavy ball on a small 2D box: the box does not move")
    var edge = shoot(1, 1000, 0.4, 1, 10, 0.15, 300)
    s.check(edge.end_z < -1, "heavy ball whose lowest point is outside the box: passes, ends at " + String(edge.end_z))

    # 5. top view, gravity along the normal
    var t = top_view()
    _ = t.add_2d(Poly2.box(1, 1), Vec2(0, 0), Rot2.identity(), Motion.static, 1, 1)
    _ = t.add_2d(Poly2.circle(Vec2(0, 0), 0.8), Vec2(4, 0), Rot2.identity(), Motion.static, 1, 1)
    var on_box = t.body(t.add_3d(Shape3.box(0.3, 0.2, 0.25), Vec3(0.1, 1.0, -0.1, 0), Quat.from_euler(0.3, 0.2, 0.1), Motion.dynamic)).slot
    var on_circle = t.body(t.add_3d(Shape3.box(0.2, 0.2, 0.2), Vec3(4, 1.0, 0, 0), Quat.identity(), Motion.dynamic)).slot
    var nothing = t.body(t.add_3d(Shape3.sphere(0.3), Vec3(8, 1.0, 0, 0), Quat.identity(), Motion.dynamic)).slot
    var rest_lo: Real = 10
    var rest_hi: Real = -10
    var circ_lo: Real = 10
    var deepest: Real = 10
    for k in range(300):
        t.step(DT)
        deepest = min(deepest, min(lowest(t, on_box), lowest(t, on_circle)))
        if k >= 240:
            rest_lo = min(rest_lo, lowest(t, on_box))
            rest_hi = max(rest_hi, lowest(t, on_box))
            circ_lo = min(circ_lo, lowest(t, on_circle))
    s.check(rest_lo > -0.02 and rest_hi < 0.02, "top view: the tilted box rests on the 2D box, lowest point " + String(rest_lo) + " to " + String(rest_hi))
    s.check(circ_lo > -0.02 and circ_lo < 0.02, "top view: the box rests on the 2D circle, lowest point " + String(circ_lo))
    s.check(deepest > -0.05, "top view: never more than 0.05 past the plane while landing, got " + String(deepest))
    s.check(t.w3.c[nothing][1] < -5, "top view: the ball with nothing under it falls through the plane")

    # 6. the support leaves
    var u = top_view()
    var plat = u.body(u.add_2d(Poly2.box(1, 1), Vec2(0, 0), Rot2.identity(), Motion.dynamic, 1, 1)).slot
    var rider = u.body(u.add_3d(Shape3.box(0.3, 0.2, 0.3), Vec3(0, 0.25, 0, 0), Quat.identity(), Motion.dynamic)).slot
    for _ in range(120):
        u.step(DT)
    s.check(not u.w3.awake[rider], "support: the 3D box is asleep on the 2D box")
    s.check(abs(lowest(u, rider)) < 0.02, "support: it rests on the plane")
    u.w2s[1].v[plat] = Vec2(5, 0)
    u.w2s[1]._wake(plat)
    for _ in range(120):
        u.step(DT)
    s.check(u.w3.c[rider][1] < -1, "support: after the 2D box left, the 3D box fell through the plane, y = " + String(u.w3.c[rider][1]))

    # 7. random shots inside a 2 x 2 box
    var seed: UInt64 = 4242
    var through = 0
    var worst: Real = 10
    for _ in range(200):
        seed = seed * 6364136223846793005 + 1442695040888963407
        var radius = Real(0.1) + Real(Int((seed >> 33) % 3000)) / Real(10000)
        seed = seed * 6364136223846793005 + 1442695040888963407
        var speed = Real(1) + Real(Int((seed >> 33) % 5900)) / Real(100)
        seed = seed * 6364136223846793005 + 1442695040888963407
        var x = Real(Int((seed >> 33) % 1800)) / Real(1000) - Real(0.9)
        seed = seed * 6364136223846793005 + 1442695040888963407
        var side: Real = 1 if (seed >> 33) % 2 == 0 else -1
        var o = shoot(radius, 1, x, side, speed, 1, 90)
        worst = min(worst, o.nearest - radius)
        if o.end_z < 0:
            through += 1
    s.check(through == 0, "200 random shots: none ends on the other side, got " + String(through))
    s.check(worst > -0.03, "200 random shots: never more than 0.03 past the plane, got " + String(worst))

    # 8. a body across the plane still uses the cross-section contact
    var x8 = MixedWorld(Vec3(0, 0, 0, 0))
    var b8 = x8.body(x8.add_2d(Poly2.box(0.5, 0.5), Vec2(0, 0), Rot2.identity(), Motion.dynamic)).slot
    var a8 = x8.body(x8.add_3d(Shape3.sphere(0.5), Vec3(-2, 0.1, 0.2, 0), Quat.identity(), Motion.dynamic)).slot
    x8.w3.v[a8] = Vec3(2, 0, 0, 0)
    var crossed = 0
    for _ in range(120):
        x8.step(DT)
        crossed = max(crossed, x8.cross_contact_count())
    s.check(crossed > 0 and x8.face_contact_count() == 0, "across the plane: a cross-section contact, no face contact")
    s.check(x8.w2s[0].v[b8][0] > 0.1, "across the plane: the 2D box was pushed along x")
    # 9. a 3D box wider than the 2D entity under it
    var f = top_view()
    _ = f.add_2d(Poly2.box(0.2, 0.2), Vec2(0, 0), Rot2.identity(), Motion.static, 1, 1)
    _ = f.add_2d(Poly2.circle(Vec2(0, 0), 0.2), Vec2(5, 0), Rot2.identity(), Motion.static, 1, 1)
    _ = f.add_2d(Poly2.box(0.2, 0.2), Vec2(10, 0), Rot2.identity(), Motion.static, 1, 1)
    var wide_box = f.body(f.add_3d(Shape3.box(0.5, 0.1, 0.5), Vec3(0.05, 0.6, -0.05, 0), Quat.identity(), Motion.dynamic)).slot
    var wide_circle = f.body(f.add_3d(Shape3.box(0.5, 0.1, 0.5), Vec3(5.03, 0.6, 0.02, 0), Quat.identity(), Motion.dynamic)).slot
    var tipping = f.body(f.add_3d(Shape3.box(0.5, 0.1, 0.5), Vec3(10.45, 0.6, 0, 0), Quat.identity(), Motion.dynamic)).slot
    var wb_lo: Real = 10
    var wc_lo: Real = 10
    for k in range(300):
        f.step(DT)
        if k >= 240:
            wb_lo = min(wb_lo, lowest(f, wide_box))
            wc_lo = min(wc_lo, lowest(f, wide_circle))
    s.check(abs(wb_lo) < 0.02, "wide 3D box on a small 2D box: rests on it, lowest point " + String(wb_lo))
    s.check(abs(wc_lo) < 0.02, "wide 3D box on a small 2D circle: rests on it, lowest point " + String(wc_lo))
    s.check(f.w3.c[tipping][1] < -1, "wide 3D box with its centre beside the 2D box: tips and falls past, y = " + String(f.w3.c[tipping][1]))

    # 10. a moving 2D platform carries what is on it
    var g = top_view()
    var gp = g.body(g.add_2d(Poly2.box(1, 1), Vec2(0, 0), Rot2.identity(), Motion.dynamic, 1, 1)).slot
    var gr = g.body(g.add_3d(Shape3.box(0.2, 0.1, 0.2), Vec3(0, 0.1, 0, 0), Quat.identity(), Motion.dynamic)).slot
    g.w2s[1].v[gp] = Vec2(2, 0)
    var m2 = g.w2s[1].mass[gp]
    var m3 = g.w3.mass[gr]
    var p0 = m2 * 2
    for _ in range(60):
        g.step(DT)
    var v2 = g.w2s[1].v[gp][0]
    var v3 = g.w3.v[gr][0]
    s.check(abs(v3 - v2) < 0.05 and v3 > 1, "moving 2D box: the 3D box on it moves with it, " + String(v3) + " and " + String(v2))
    s.check(abs(m2 * v2 + m3 * v3 - p0) < 1e-3 * p0, "moving 2D box: in-plane momentum kept, " + String(m2 * v2 + m3 * v3) + " of " + String(p0))
    s.check(abs(lowest(g, gr)) < 0.02, "moving 2D box: the 3D box stays on the plane")

    # 11. sliding to a stop
    var sl = top_view()
    _ = sl.add_2d(Poly2.box(10, 10), Vec2(0, 0), Rot2.identity(), Motion.static, 1, 1)
    var sr = sl.body(sl.add_3d(Shape3.box(0.2, 0.1, 0.2), Vec3(0, 0.1, 0, 0), Quat.identity(), Motion.dynamic)).slot
    sl.w3.v[sr] = Vec3(3, 0, 0, 0)
    for _ in range(120):
        sl.step(DT)
    s.check(abs(sl.w3.v[sr][0]) < 0.01, "sliding: the 3D box stops, v = " + String(sl.w3.v[sr][0]))
    s.check(abs(sl.w3.c[sr][0] - 0.75) < 0.15, "sliding: it stops after 0.75 m, got " + String(sl.w3.c[sr][0]))

    # 12. warm start: towers on a 2D box
    for n in [4, 10]:
        for density in [Real(1), Real(100)]:
            for drop in [Real(0), Real(0.1)]:
                var worst_low: Real = 10
                var worst_top: Real = 0
                var stands = True
                for j in [Real(0), Real(0.0005), Real(0.001), Real(0.002), Real(0.003), Real(0.005), Real(0.008), Real(0.01)]:
                    var tw = top_view()
                    _ = tw.add_2d(Poly2.box(2, 2), Vec2(0, 0), Rot2.identity(), Motion.static, 1, 1)
                    var ids = List[Int]()
                    for i in range(n):
                        var x = j * Real((i * 7) % 3 - 1)
                        ids.append(tw.body(tw.add_3d(Shape3.box(0.25, 0.25, 0.25), Vec3(x, Real(0.25) + drop + Real(0.5) * Real(i), 0, 0), Quat.identity(), Motion.dynamic, density)).slot)
                    for k in range(600):
                        tw.step(DT)
                        if k >= 300:
                            worst_low = min(worst_low, lowest(tw, ids[0]))
                    for i in range(1, n):
                        var d = tw.w3.c[ids[i]] - tw.w3.c[ids[i - 1]]
                        if abs(d[0]) > 0.05 or abs(d[2]) > 0.05:
                            stands = False
                    worst_top = max(worst_top, abs(tw.w3.c[ids[n - 1]][1] - (Real(0.5) * Real(n) - Real(0.25))))
                var tag = "tower of " + String(n) + ", density " + String(density) + ", drop " + String(drop) + ": "
                s.check(stands, tag + "every box within 5 cm of the one below")
                s.check(worst_low > -0.002, tag + "the lowest box at rest is within 2 mm of the plane, got " + String(worst_low))
                s.check(worst_top < 0.04, tag + "the top box is within 4 cm of its height, off by " + String(worst_top))

    # 13. warm start: a moving support
    var mv = top_view()
    var mp = mv.body(mv.add_2d(Poly2.box(2, 2), Vec2(0, 0), Rot2.identity(), Motion.dynamic, 1, 1)).slot
    var riders = List[Int]()
    for i in range(4):
        riders.append(mv.body(mv.add_3d(Shape3.box(0.25, 0.25, 0.25), Vec3(0, Real(0.25) + Real(0.5) * Real(i), 0, 0), Quat.identity(), Motion.dynamic)).slot)
    for _ in range(30):
        mv.step(DT)
    for k in range(180):
        if k < 120:
            mv.w2s[1].v[mp] = mv.w2s[1].v[mp] + Vec2(DT, 0)
        mv.step(DT)
    var lean = mv.w3.c[riders[3]] - mv.w3.c[riders[0]]
    s.check(abs(lean[0]) < 0.05 and abs(lean[2]) < 0.05, "moving support: the top of the tower stays over the bottom, off by " + String(lean[0]))
    s.check(abs(mv.w3.v[riders[0]][0] - mv.w2s[1].v[mp][0]) < 0.05, "moving support: the bottom box moves with the 2D box, " + String(mv.w3.v[riders[0]][0]) + " against " + String(mv.w2s[1].v[mp][0]))
    s.check(lowest(mv, riders[0]) > -0.005, "moving support: the bottom box is within LINEAR_SLOP of the plane, got " + String(lowest(mv, riders[0])))

    # 14. warm start: a reused slot does not inherit the impulse
    var ru = top_view()
    _ = ru.add_2d(Poly2.box(2, 2), Vec2(0, 0), Rot2.identity(), Motion.static, 1, 1)
    var ru_heavy = ru.body(ru.add_3d(Shape3.box(0.25, 0.25, 0.25), Vec3(0, 0.25, 0, 0), Quat.identity(), Motion.dynamic, 100))
    for _ in range(60):
        ru.step(DT)
    ru.w3.remove_body(ru_heavy)
    var ru_light = ru.w3.add_body(Shape3.box(0.25, 0.25, 0.25), Vec3(0, 0.25, 0, 0), Quat.identity(), Motion.dynamic, 1)
    s.check(ru_light.slot == ru_heavy.slot, "reused slot: the new body has the removed body's slot")
    var up: Real = 0
    for _ in range(10):
        ru.step(DT)
        up = max(up, ru.w3.v[ru_light.slot][1])
    s.check(up < 0.2, "reused slot: a 1 kg box in the slot of a 100 kg box is not thrown up, fastest " + String(up) + " m/s")
    s.finish()
