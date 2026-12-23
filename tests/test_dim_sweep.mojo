# tier: integration
"""Fast bodies against static geometry in `World[D]` (ROADMAP 17.107 step 3,
the CCD item).

The contact solver alone lets a body through a wall in two ways, both seen
in the train scene below: (a) a body almost at rest in front of the wall is
rammed from behind inside the tick, and no contact with the wall was made
because its own swept box at the start of the tick was small; (b) the
contact exists, but 4 substeps do not carry the wall's push down a chain of
bodies. The sweep at the end of the tick (`World.continuous`) stops the
centre in both.

  1. Trains of 100 and 300 boxes (gaps 0.05, 0.3, 1.0 m) at 600 m/s into a
     static wall, D = 2 and 3: no centre is ever behind the wall's face, no
     body is faster than the train, everything finite. With the sweep off
     the same scene does cross (the control).
  2. One body against a plate 1 mm thick at 60 .. 1e6 m/s: box, sphere /
     circle, a rod end on, a spinning rod.
  3. Sliding at 100 m/s along a floor and along a row of floor tiles: the
     sweep does not hold the body back.
  4. One-way platforms (body and tile): stops a fast fall, lets a fast rise
     and a requested drop through.
  5. A tile wall one cell thick.
  6. 60 bodies (boxes, rods, circles / spheres; restitution 0 and 0.5) at up
     to 500 m/s per axis inside a closed room with walls 1 cm thick, 300
     ticks: none gets out; a room where a box starts a tick deep in a
     corner; two runs give the same hash. Restitution above
     0.5 is left out: many fast bodies gain energy there with or without the
     sweep, until they are too fast for `Real` (its own issue).
  7. Filtered pairs are not swept; a body resting on the floor and hit by
     nothing is not touched by the sweep.
"""

from std.math import isfinite
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3
from geometry.quat import Quat
from scheduler.rng import Pcg32
from physics2d.shape2d import Poly2, Rot2
from physics2d.tile2d import TileGrid2, TILE_SOLID, TILE_ONE_WAY
from physics2d.dim_world import World, Shape3, MOTION_DYNAMIC, MOTION_STATIC

comptime DT: Real = 1.0 / 60.0


@fieldwise_init
struct TrainResult(Copyable, ImplicitlyCopyable, Movable):
    var behind: Int  # bodies whose centre was behind the wall's face at the end of any tick
    var bad: Int
    var vmax: Real


def train2(n: Int, gap: Real, ticks: Int, on: Bool) raises -> TrainResult:
    var w = World[2](Vec2(0, 0))
    w.continuous = on
    _ = w.add_body(Poly2.box(1, 50), Vec2(1, 0), Rot2.identity(), MOTION_STATIC, 1)
    for i in range(n):
        var s = w.add_body(Poly2.box(0.1, 0.1), Vec2(Real(-1) - (Real(0.2) + gap) * Real(i), 0), Rot2.identity(), MOTION_DYNAMIC, 1).slot
        w.v[s] = Vec2(600, 0)
    var behind = List[Bool](length=n + 1, fill=False)
    var r = TrainResult(0, 0, 0)
    for _ in range(ticks):
        w.step(DT)
        for k in range(1, n + 1):
            var c = w.c[k]
            if not isfinite(c[0]) or not isfinite(c[1]):
                r.bad += 1
            elif c[0] > 0 and abs(c[1]) < 50:
                behind[k] = True
            r.vmax = max(r.vmax, abs(w.v[k][0]))
    for k in range(n + 1):
        r.behind += Int(behind[k])
    return r


def train3(n: Int, gap: Real, ticks: Int, on: Bool) raises -> TrainResult:
    var w = World[3](Vec3(0, 0, 0, 0))
    w.continuous = on
    _ = w.add_body(Shape3.box(1, 50, 50), Vec3(1, 0, 0, 0), Quat.identity(), MOTION_STATIC, 1)
    for i in range(n):
        var s = w.add_body(Shape3.box(0.1, 0.1, 0.1), Vec3(Real(-1) - (Real(0.2) + gap) * Real(i), 0, 0, 0), Quat.identity(), MOTION_DYNAMIC, 1).slot
        w.v[s] = Vec3(600, 0, 0, 0)
    var behind = List[Bool](length=n + 1, fill=False)
    var r = TrainResult(0, 0, 0)
    for _ in range(ticks):
        w.step(DT)
        for k in range(1, n + 1):
            var c = w.c[k]
            if not isfinite(c[0]) or not isfinite(c[1]) or not isfinite(c[2]):
                r.bad += 1
            elif c[0] > 0 and abs(c[1]) < 50 and abs(c[2]) < 50:
                behind[k] = True
            r.vmax = max(r.vmax, abs(w.v[k][0]))
    for k in range(n + 1):
        r.behind += Int(behind[k])
    return r


def plate2(shape: Poly2, speed: Real, spin: Real) raises -> Real:
    """Largest x of the centre over 60 ticks; the plate's face is x = 0."""
    var w = World[2](Vec2(0, 0))
    _ = w.add_body(Poly2.box(0.0005, 20), Vec2(0.0005, 0), Rot2.identity(), MOTION_STATIC, 1)
    var s = w.add_body(shape, Vec2(-7.3, 0.4), Rot2.identity(), MOTION_DYNAMIC, 1).slot
    w.v[s] = Vec2(speed, 0)
    w.w[s] = spin
    var far = Real(-10)
    for _ in range(60):
        w.step(DT)
        if not isfinite(w.c[s][0]):
            return 1e9
        if abs(w.c[s][1]) < 20:
            far = max(far, w.c[s][0])
    return far


def plate3(shape: Shape3, speed: Real, spin: Real) raises -> Real:
    var w = World[3](Vec3(0, 0, 0, 0))
    _ = w.add_body(Shape3.box(0.0005, 20, 20), Vec3(0.0005, 0, 0, 0), Quat.identity(), MOTION_STATIC, 1)
    var s = w.add_body(shape, Vec3(-7.3, 0.4, 0.3, 0), Quat.identity(), MOTION_DYNAMIC, 1).slot
    w.v[s] = Vec3(speed, 0, 0, 0)
    w.w[s] = Vec3(0, spin * 0.6, spin * 0.8, 0)
    var far = Real(-10)
    for _ in range(60):
        w.step(DT)
        if not isfinite(w.c[s][0]):
            return 1e9
        if abs(w.c[s][1]) < 20 and abs(w.c[s][2]) < 20:
            far = max(far, w.c[s][0])
    return far


def tiles(width: Int, height: Int) raises -> TileGrid2:
    return TileGrid2(Vec2(0, 0), Real(1), width, height)


def one_way_case(tile: Bool, y0: Real, vy: Real, drop: Bool) raises -> Real:
    """A box of half size 0.2 above or below a one-way platform with its top
    at y = 5; the centre's y after 10 ticks without gravity."""
    var w = World[2](Vec2(0, 0))
    if tile:
        var g = tiles(10, 10)
        for x in range(10):
            g.set(x, 4, TILE_ONE_WAY)
        w.set_tiles(g^)
    else:
        var p = w.add_body(Poly2.box(5, 0.05), Vec2(5, 4.95), Rot2.identity(), MOTION_STATIC, 1).slot
        w.one_way[p] = True
    var s = w.add_body(Poly2.box(0.2, 0.2), Vec2(5.5, y0), Rot2.identity(), MOTION_DYNAMIC, 1).slot
    w.v[s] = Vec2(0, vy)
    if drop:
        w.drop_ticks[s] = 20
    for _ in range(10):
        w.step(DT)
    return w.c[s][1]


def room2(seed: Int, e: Real) raises -> Tuple[Int, UInt64]:
    var w = World[2](Vec2(0, -10))
    var walls = List[Int]()
    walls.append(w.add_body(Poly2.box(5.01, 0.005), Vec2(0, -5.005), Rot2.identity(), MOTION_STATIC, 1).slot)
    walls.append(w.add_body(Poly2.box(5.01, 0.005), Vec2(0, 5.005), Rot2.identity(), MOTION_STATIC, 1).slot)
    walls.append(w.add_body(Poly2.box(0.005, 5.01), Vec2(-5.005, 0), Rot2.identity(), MOTION_STATIC, 1).slot)
    walls.append(w.add_body(Poly2.box(0.005, 5.01), Vec2(5.005, 0), Rot2.identity(), MOTION_STATIC, 1).slot)
    var rng = Pcg32.seeded(UInt64(seed))
    for i in range(60):
        var sh = Poly2.box(0.15, 0.1) if i % 3 == 0 else (Poly2.circle(Vec2(0, 0), 0.12) if i % 3 == 1 else Poly2.box(0.4, 0.03))
        var s = w.add_body(sh, Vec2(Real(i % 10) - 4.5, Real(i // 10) * 1.2 - 3), Rot2.identity(), MOTION_DYNAMIC, 1).slot
        w.v[s] = Vec2(Real(rng.next_f32()) * 1000 - 500, Real(rng.next_f32()) * 1000 - 500)
        w.w[s] = Real(rng.next_f32()) * 60 - 30
        w.restitution[s] = e
    var out = 0
    for _ in range(300):
        w.step(DT)
    for k in range(4, len(w.c)):
        if not (abs(w.c[k][0]) < 5.01 and abs(w.c[k][1]) < 5.01):
            out += 1
    return (out, w.hash())


def room3(seed: Int, e: Real) raises -> Tuple[Int, UInt64]:
    var w = World[3](Vec3(0, -10, 0, 0))
    comptime for ax in range(3):
        for side in range(2):
            var h = Vec3(5.01, 5.01, 5.01, 0)
            h[ax] = 0.005
            var p = Vec3(0, 0, 0, 0)
            p[ax] = Real(-5.005) if side == 0 else Real(5.005)
            _ = w.add_body(Shape3.box(h[0], h[1], h[2]), p, Quat.identity(), MOTION_STATIC, 1)
    var rng = Pcg32.seeded(UInt64(seed))
    for i in range(60):
        var sh = Shape3.box(0.15, 0.1, 0.1) if i % 3 == 0 else (Shape3.sphere(0.12) if i % 3 == 1 else Shape3.box(0.4, 0.03, 0.2))
        var s = w.add_body(sh, Vec3(Real(i % 5) * 2 - 4, Real((i // 5) % 4) * 2 - 3, Real(i // 20) * 2 - 2, 0), Quat.identity(), MOTION_DYNAMIC, 1).slot
        w.v[s] = Vec3(Real(rng.next_f32()) * 1000 - 500, Real(rng.next_f32()) * 1000 - 500, Real(rng.next_f32()) * 1000 - 500, 0)
        w.w[s] = Vec3(Real(rng.next_f32()) * 60 - 30, 0, Real(rng.next_f32()) * 60 - 30, 0)
        w.restitution[s] = e
    var out = 0
    for _ in range(300):
        w.step(DT)
    for k in range(6, len(w.c)):
        if not (abs(w.c[k][0]) < 5.01 and abs(w.c[k][1]) < 5.01 and abs(w.c[k][2]) < 5.01):
            out += 1
    return (out, w.hash())


def main() raises:
    var s = Suite("dim_sweep")

    # 1. trains
    var behind = 0
    var bad = 0
    var vmax: Real = 0
    var gaps = [Real(0.05), Real(0.3), Real(1.0)]
    for k in range(3):
        var n = 300 if k == 2 else 100
        var a = train2(n, gaps[k], 60, True)
        var b = train3(n, gaps[k], 60, True)
        behind += a.behind + b.behind
        bad += a.bad + b.bad
        vmax = max(vmax, max(a.vmax, b.vmax))
    s.eqi(behind, 0, "trains: no centre is ever behind the wall's face")
    s.eqi(bad, 0, "trains: every position finite")
    s.check(vmax < 606, "trains: no body gets faster than the train")
    s.check(train2(100, 0.3, 60, False).behind > 0 and train3(100, 0.3, 60, False).behind > 0, "control: with the sweep off bodies do cross")

    # 2. one body, thin plate
    var speeds = [Real(60), Real(600), Real(1e4), Real(1e6)]
    for v in speeds:
        var worst = plate2(Poly2.box(0.1, 0.1), v, 0)
        worst = max(worst, plate2(Poly2.circle(Vec2(0, 0), 0.1), v, 0))
        worst = max(worst, plate2(Poly2.box(1.0, 0.02), v, 0))
        worst = max(worst, plate2(Poly2.box(1.0, 0.02), v, 50))
        s.check(worst < 0, "2D: box, circle, rod and spinning rod stop at a 1 mm plate")
        worst = plate3(Shape3.box(0.1, 0.1, 0.1), v, 0)
        worst = max(worst, plate3(Shape3.sphere(0.1), v, 0))
        worst = max(worst, plate3(Shape3.box(1.0, 0.02, 0.02), v, 0))
        worst = max(worst, plate3(Shape3.box(1.0, 0.02, 0.02), v, 50))
        s.check(worst < 0, "3D: box, sphere, rod and spinning rod stop at a 1 mm plate")

    # 3. sliding
    var f = World[2](Vec2(0, -10))
    var fl = f.add_body(Poly2.box(500, 0.5), Vec2(400, -0.5), Rot2.identity(), MOTION_STATIC, 1).slot
    f.friction[fl] = 0
    var fb = f.add_body(Poly2.box(0.2, 0.2), Vec2(0, 0.2), Rot2.identity(), MOTION_DYNAMIC, 1).slot
    f.v[fb] = Vec2(100, 0)
    var g = World[2](Vec2(0, -10))
    var grid = tiles(300, 3)
    for x in range(300):
        grid.set(x, 0, TILE_SOLID)
    grid.friction = 0
    g.set_tiles(grid^)
    var gb = g.add_body(Poly2.box(0.2, 0.2), Vec2(1, 1.2), Rot2.identity(), MOTION_DYNAMIC, 1).slot
    g.v[gb] = Vec2(100, 0)
    var h = World[3](Vec3(0, -10, 0, 0))
    var hl = h.add_body(Shape3.box(500, 0.5, 5), Vec3(400, -0.5, 0, 0), Quat.identity(), MOTION_STATIC, 1).slot
    h.friction[hl] = 0
    var hb = h.add_body(Shape3.box(0.2, 0.2, 0.2), Vec3(0, 0.2, 0, 0), Quat.identity(), MOTION_DYNAMIC, 1).slot
    h.v[hb] = Vec3(100, 0, 0, 0)
    for _ in range(120):
        f.step(DT)
        g.step(DT)
        h.step(DT)
    s.check(abs(f.c[fb][0] - 200) < 0.1 and f.c[fb][1] > 0.19, "slide: a box at 100 m/s on a 2D floor goes 200 m in 2 s")
    s.check(abs(g.c[gb][0] - 201) < 0.1 and g.c[gb][1] > 1.19, "slide: and over the seams of 200 floor tiles")
    s.check(abs(h.c[hb][0] - 200) < 0.1 and h.c[hb][1] > 0.19, "slide: and on a 3D floor")

    # 4. one-way platforms
    for t in range(2):
        var tile = t == 1
        s.check(one_way_case(tile, 8, -300, False) > 5, "one-way: a fall at 300 m/s stops on top")
        s.check(one_way_case(tile, 2, 300, False) > 20, "one-way: a rise at 300 m/s goes through")
        s.check(one_way_case(tile, 8, -300, True) < -20, "one-way: a requested drop at 300 m/s goes through")

    # 5. a tile wall
    var tw = World[2](Vec2(0, 0))
    var wall = tiles(20, 10)
    for y in range(10):
        wall.set(10, y, TILE_SOLID)
    tw.set_tiles(wall^)
    for i in range(8):
        var b = tw.add_body(Poly2.box(0.1, 0.1), Vec2(Real(8) - Real(i) * Real(0.25), 5.5), Rot2.identity(), MOTION_DYNAMIC, 1).slot
        tw.v[b] = Vec2(600, 0)
    var past = 0
    for _ in range(60):
        tw.step(DT)
        for k in range(len(tw.c)):
            if tw.c[k][0] > 10 and tw.c[k][1] > 0 and tw.c[k][1] < 10:
                past += 1
    s.eqi(past, 0, "tiles: 8 boxes at 600 m/s do not get into a wall one tile thick")

    # 6. closed rooms
    var out = 0
    for seed in range(1, 4):
        out += room2(seed, 0)[0] + room3(seed, 0)[0] + room2(seed, 0.5)[0] + room3(seed, 0.5)[0]
    s.eqi(out, 0, "rooms: 12 x 60 bodies at up to 500 m/s per axis, 300 ticks: none outside")
    # a box whose core overlaps the wall when the tick begins, without moving
    # along its shallowest axis: got out of this room before the ball decided
    s.eqi(room3(39, 0)[0], 0, "rooms: a box that starts the tick deep in a corner stays inside")
    s.check(room2(1, 0.5)[1] == room2(1, 0.5)[1] and room3(1, 0.5)[1] == room3(1, 0.5)[1], "rooms: the same run twice gives the same hash")

    # 7. filters, and nothing to do for a body at rest
    var q = World[3](Vec3(0, 0, 0, 0))
    var qw = q.add_body(Shape3.box(0.1, 5, 5), Vec3(5, 0, 0, 0), Quat.identity(), MOTION_STATIC, 1).slot
    var qb = q.add_body(Shape3.box(0.1, 0.1, 0.1), Vec3(0, 0, 0, 0), Quat.identity(), MOTION_DYNAMIC, 1).slot
    q.category[qw] = 2
    q.mask[qb] = 1
    q.v[qb] = Vec3(600, 0, 0, 0)
    q.step(DT)
    s.check(abs(q.c[qb][0] - 10) < 1e-3, "filter: a body that does not collide with the wall passes it")
    s.eqi(q.sweep_hits, 0, "filter: and is not counted as swept")
    s.eqi(f.sweep_hits + g.sweep_hits + h.sweep_hits, 0, "slide: the sweep never stopped the sliding boxes")
    s.finish()
