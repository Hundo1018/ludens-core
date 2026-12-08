# tier: integration
"""2D distance, casts and world queries (ROADMAP 17.106): `physics2d.distance2d`,
`physics2d.query2d`, slope tiles and one-way bodies.

  1. Distance: two circles 3 m apart (radii 0.5 + 1) = 1.5; box to box gap
     0.25; overlapping cores report `overlap` with core distance 0.
  2. Cast: a box moved 5 m down onto a box 2 m below it stops at fraction
     0.4 (within the cast tolerance); moving away misses.
  3. Ray cast down onto a tile floor hits its top with normal +y; a body in
     the way is hit first; a one-way tile is hit from above and passed
     from below; `one_way = False` passes it from above too.
  4. Overlaps: `overlap_aabb` / `overlap_shape` list exactly the bodies
     inside; `overlap_tiles` the solid cells.
  5. Slope tiles: a circle dropped on a 45-degree ramp rolls down to the
     floor on the low side without a bump at the tile seams; a frictionless box
     sliding at 9 m/s (the corner hit on the 45-degree ramp keeps cos 45
     of its speed, 6.4 m/s, enough for 1 m) along the floor onto an
     up-slope climbs it (no catch at the slope's foot).
  6. One-way bodies: a ball thrown up through a one-way kinematic platform
     lands on it; a dynamic body cannot be made one-way.
"""

from harness.runner import Suite
from geometry.vec import Real, Vec2
from physics2d.shape2d import Poly2
from physics2d.distance2d import distance, cast, CAST_TOLERANCE
from physics2d.world2d import World2, MOTION_STATIC, MOTION_KINEMATIC, MOTION_DYNAMIC
from physics2d.tile2d import TileGrid2, TILE_SOLID, TILE_ONE_WAY, TILE_SLOPE_UP_RIGHT, TILE_SLOPE_UP_LEFT
from physics2d.query2d import raycast, cast_shape, overlap_aabb, overlap_shape, overlap_tiles

comptime DT: Real = 1.0 / 60.0


def case_distance(mut s: Suite):
    var a = Poly2.circle(Vec2(0, 0), 0.5)
    var b = Poly2.circle(Vec2(3, 0), 1)
    var r = distance(a, b)
    s.almost(Float64(r.distance), 1.5, "circles 3 m apart: 1.5 m", tol=1e-5)
    s.almost(Float64(r.normal[0]), 1, "normal from a to b", tol=1e-6)
    var c = Poly2.box(0.5, 0.5, Vec2(0, 0))
    var d = Poly2.box(0.5, 0.5, Vec2(1.25, 0.3))
    s.almost(Float64(distance(c, d).distance), 0.25, "box gap 0.25", tol=1e-5)
    var e = Poly2.box(0.5, 0.5, Vec2(0.5, 0))
    var o = distance(c, e)
    s.check(o.overlap and o.core_distance == 0, "overlapping boxes: overlap, cores touch")


def case_cast(mut s: Suite):
    var mover = Poly2.box(0.5, 0.5, Vec2(0, 3))
    var floor = Poly2.box(5, 0.5, Vec2(0, 0))
    var c = cast(mover, Vec2(0, -5), floor)
    s.check(c.hit, "box cast down hits the floor")
    s.almost(Float64(c.fraction), 0.4, "fraction 2 / 5", tol=Float64(CAST_TOLERANCE))
    s.almost(Float64(c.normal[1]), 1, "hit normal +y", tol=1e-5)
    s.check(not cast(mover, Vec2(0, 5), floor).hit, "moving away misses")


def tile_world() raises -> World2:
    var w = World2()
    var g = TileGrid2(Vec2(0, 0), 1, 20, 10)
    for x in range(20):
        g.set(x, 0, TILE_SOLID)
    for x in range(10, 13):
        g.set(x, 4, TILE_ONE_WAY)
    w.set_tiles(g^)
    return w^


def case_ray(mut s: Suite) raises:
    var w = tile_world()
    var h = raycast(w, Vec2(2.5, 5), Vec2(0, -10))
    s.check(h.hit and h.cell == 2, "ray hits floor cell (2, 0)")
    s.almost(Float64(h.point[1]), 1, "at the floor top", tol=0.002)
    s.almost(Float64(h.normal[1]), 1, "normal +y", tol=1e-5)
    var b = w.add_box(Vec2(2.5, 3), 0.5, 0.5, MOTION_STATIC)
    var hb = raycast(w, Vec2(2.5, 5), Vec2(0, -10))
    s.check(hb.hit and hb.body == b and hb.cell == -1, "body in the way is hit first")
    s.almost(Float64(hb.point[1]), 3.5, "at the box top", tol=0.002)
    var down = raycast(w, Vec2(11.5, 7), Vec2(0, -6))
    s.check(down.hit and down.cell == 4 * 20 + 11, "one-way tile hit from above")
    var up = raycast(w, Vec2(11.5, 2), Vec2(0, 6))
    s.check(not up.hit, "one-way tile passed from below")
    var through = raycast(w, Vec2(11.5, 7), Vec2(0, -6.5), one_way=False)
    s.check(through.hit and through.cell == 11, "one_way = False drops to the floor")


def case_overlap(mut s: Suite) raises:
    var w = tile_world()
    var a = w.add_circle(Vec2(3, 3), 0.5, MOTION_STATIC)
    var b = w.add_circle(Vec2(6, 3), 0.5, MOTION_STATIC)
    _ = w.add_circle(Vec2(9, 3), 0.5, MOTION_STATIC)
    var l = overlap_aabb(w, Vec2(2, 2), Vec2(7, 4))
    s.check(len(l) == 2 and l[0] == a and l[1] == b, "overlap_aabb finds the two inside")
    var l2 = overlap_shape(w, Poly2.circle(Vec2(3.8, 3), 0.4))
    s.check(len(l2) == 1 and l2[0] == a, "overlap_shape finds the one touched")
    var cells = overlap_tiles(w, Poly2.box(0.8, 0.3, Vec2(5.5, 1)))
    s.check(len(cells) == 3, "a 1.6 m box sunk into the floor overlaps 3 cells")


def case_slopes(mut s: Suite) raises:
    var w = World2()
    var g = TileGrid2(Vec2(0, 0), 1, 20, 10)
    for x in range(20):
        g.set(x, 0, TILE_SOLID)
    for y in range(1, 4):
        g.set(0, y, TILE_SOLID)
    # a ramp up to the right over x = 5..7, flat top at x = 8..9 on row 3
    for k in range(3):
        g.set(5 + k, 1 + k, TILE_SLOPE_UP_RIGHT)
        for y in range(1, 1 + k):
            g.set(5 + k, y, TILE_SOLID)
    for x in range(8, 10):
        for y in range(1, 4):
            g.set(x, y, TILE_SOLID)
    w.set_tiles(g^)
    var ball = w.add_circle(Vec2(6.8, 5), 0.3, MOTION_DYNAMIC)
    var max_vy: Real = 0
    for _ in range(240):
        w.step(DT)
        if w.position(ball)[0] < 4.5 and w.position(ball)[0] > 1.5:
            max_vy = max(max_vy, w.velocity(ball)[1])
    var p = w.position(ball)
    s.check(max_vy < 0.05, "no bump at the floor tile seams")
    s.check(p[0] < 5 and p[0] > 1.29, "ball rolls down the ramp to the low side")
    s.almost(Float64(p[1]), 1.3, "and rests on the floor", tol=0.01)
    print("  ball after ramp", p[0], p[1], "max vy on the floor", max_vy)

    var w2 = World2()
    var g2 = TileGrid2(Vec2(0, 0), 1, 20, 10)
    for x in range(20):
        g2.set(x, 0, TILE_SOLID)
    g2.set(10, 1, TILE_SLOPE_UP_LEFT)
    g2.set(6, 1, TILE_SLOPE_UP_RIGHT)
    for x in range(7, 10):
        g2.set(x, 1, TILE_SOLID)
    g2.friction = 0
    w2.set_tiles(g2^)
    var box = w2.add_box(Vec2(2, 1.25), 0.25, 0.25, MOTION_DYNAMIC)
    w2.set_friction(box, 0)
    for _ in range(10):
        w2.step(DT)
    w2.set_velocity(box, Vec2(9, 0))
    var max_x: Real = 0
    var max_y: Real = 0
    for _ in range(90):
        w2.step(DT)
        max_x = max(max_x, w2.position(box)[0])
        max_y = max(max_y, w2.position(box)[1])
    s.check(max_y > 2.2, "box slides up the ramp onto the step")
    s.check(max_x > 7, "and over it")
    print("  box over the step: max x", max_x, "max y", max_y)


def case_one_way_body(mut s: Suite) raises:
    var w = World2()
    _ = w.add_box(Vec2(0, -0.5), 10, 0.5, MOTION_STATIC)
    var plat = w.add_box(Vec2(0, 3), 1.5, 0.1, MOTION_KINEMATIC)
    w.set_one_way(plat, True)
    var ball = w.add_circle(Vec2(0, 0.4), 0.4, MOTION_DYNAMIC)
    for _ in range(10):
        w.step(DT)
    w.set_velocity(ball, Vec2(0, 10))
    for _ in range(150):
        w.step(DT)
    s.almost(Float64(w.position(ball)[1]), 3.5, "ball passes up through a one-way body and lands on it", tol=0.01)
    var raised = False
    try:
        w.set_one_way(ball, True)
    except:
        raised = True
    s.check(raised, "a dynamic body cannot be one-way")


def main() raises:
    var s = Suite("query2d")
    case_distance(s)
    case_cast(s)
    case_ray(s)
    case_overlap(s)
    case_slopes(s)
    case_one_way_body(s)
    s.finish()
