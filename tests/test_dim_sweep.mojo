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
  8. 600 long boards that lean by 1 to 40 degrees fall at 5 to 80 m/s past the
     rim of a 3D plate 1 cm thick. The rim turns them, so their core overlaps
     it when the next tick begins: they go along it, not through it. At most
     4 have the rim more than 5 cm behind the core's face (#455). So do they
     past a plate that moves in its plane, driven or free and heavy (#480),
     and past a free one about as heavy as they are (#481).
  12. 1000 thin plates that slide along a floor while they are 1 to 2.6 cm in
     it, among four others that fly and turn: none stands still for a tick
     while it has a speed. The sweep against bodies that move put them back
     to where the tick began when they touched the floor too.
"""

from std.math import isfinite
from geometry.trig import cos, sin
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3, dot
from geometry.quat import Quat
from scheduler.rng import Pcg32
from physics2d.shape2d import Poly2, Rot2
from physics2d.tile2d import TileGrid2, Tile
from physics2d.dim_world import World, Shape3, shape_bounds
from physics2d.motion import Motion

comptime DT: Real = 1.0 / 60.0


@fieldwise_init
struct TrainResult(Copyable, ImplicitlyCopyable, Movable):
    var behind: Int  # bodies whose centre was behind the wall's face at the end of any tick
    var bad: Int
    var vmax: Real


def train2(n: Int, gap: Real, ticks: Int, on: Bool) raises -> TrainResult:
    var w = World[2](Vec2(0, 0))
    w.continuous = on
    _ = w.add_body(Poly2.box(1, 50), Vec2(1, 0), Rot2.identity(), Motion.static, 1)
    for i in range(n):
        var s = w.add_body(Poly2.box(0.1, 0.1), Vec2(Real(-1) - (Real(0.2) + gap) * Real(i), 0), Rot2.identity(), Motion.dynamic, 1).slot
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
    _ = w.add_body(Shape3.box(1, 50, 50), Vec3(1, 0, 0, 0), Quat.identity(), Motion.static, 1)
    for i in range(n):
        var s = w.add_body(Shape3.box(0.1, 0.1, 0.1), Vec3(Real(-1) - (Real(0.2) + gap) * Real(i), 0, 0, 0), Quat.identity(), Motion.dynamic, 1).slot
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
    _ = w.add_body(Poly2.box(0.0005, 20), Vec2(0.0005, 0), Rot2.identity(), Motion.static, 1)
    var s = w.add_body(shape, Vec2(-7.3, 0.4), Rot2.identity(), Motion.dynamic, 1).slot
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
    _ = w.add_body(Shape3.box(0.0005, 20, 20), Vec3(0.0005, 0, 0, 0), Quat.identity(), Motion.static, 1)
    var s = w.add_body(shape, Vec3(-7.3, 0.4, 0.3, 0), Quat.identity(), Motion.dynamic, 1).slot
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
            g.set(x, 4, Tile.one_way)
        w.set_tiles(g^)
    else:
        var p = w.add_body(Poly2.box(5, 0.05), Vec2(5, 4.95), Rot2.identity(), Motion.static, 1).slot
        w.one_way[p] = True
    var s = w.add_body(Poly2.box(0.2, 0.2), Vec2(5.5, y0), Rot2.identity(), Motion.dynamic, 1).slot
    w.v[s] = Vec2(0, vy)
    if drop:
        w.drop_ticks[s] = 20
    for _ in range(10):
        w.step(DT)
    return w.c[s][1]


def room2(seed: Int, e: Real) raises -> Tuple[Int, UInt64]:
    var w = World[2](Vec2(0, -10))
    var walls = List[Int]()
    walls.append(w.add_body(Poly2.box(5.01, 0.005), Vec2(0, -5.005), Rot2.identity(), Motion.static, 1).slot)
    walls.append(w.add_body(Poly2.box(5.01, 0.005), Vec2(0, 5.005), Rot2.identity(), Motion.static, 1).slot)
    walls.append(w.add_body(Poly2.box(0.005, 5.01), Vec2(-5.005, 0), Rot2.identity(), Motion.static, 1).slot)
    walls.append(w.add_body(Poly2.box(0.005, 5.01), Vec2(5.005, 0), Rot2.identity(), Motion.static, 1).slot)
    var rng = Pcg32.seeded(UInt64(seed))
    for i in range(60):
        var sh = Poly2.box(0.15, 0.1) if i % 3 == 0 else (Poly2.circle(Vec2(0, 0), 0.12) if i % 3 == 1 else Poly2.box(0.4, 0.03))
        var s = w.add_body(sh, Vec2(Real(i % 10) - 4.5, Real(i // 10) * 1.2 - 3), Rot2.identity(), Motion.dynamic, 1).slot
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
            _ = w.add_body(Shape3.box(h[0], h[1], h[2]), p, Quat.identity(), Motion.static, 1)
    var rng = Pcg32.seeded(UInt64(seed))
    for i in range(60):
        var sh = Shape3.box(0.15, 0.1, 0.1) if i % 3 == 0 else (Shape3.sphere(0.12) if i % 3 == 1 else Shape3.box(0.4, 0.03, 0.2))
        var s = w.add_body(sh, Vec3(Real(i % 5) * 2 - 4, Real((i // 5) % 4) * 2 - 3, Real(i // 20) * 2 - 2, 0), Quat.identity(), Motion.dynamic, 1).slot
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


def between(mut rng: Pcg32, lo: Real, hi: Real) -> Real:
    return lo + (hi - lo) * Real(rng.next_f32())


def rim_depth(h: Vec3, at: Vec3, q: Quat, v: Vec3, spin: Real, pull: Real, plate: Bool, held: Motion = .static, density: Real = 1e5) raises -> Tuple[Real, Real]:
    """How deep the rim x = 0 of a plate at z = 0 gets behind the face of a
    falling board that looks to it, and where that face was when the board's
    lower end went through z = 0. All seen from the plate, which the board
    may push away."""
    var w = World[3](Vec3(0, 0, -pull, 0))
    var p = -1
    if plate:
        p = w.add_body(Shape3.box(1, 3, 0.005), Vec3(1, 0, 0, 0), Quat.identity(), held, density).slot
        if held != Motion.static:
            w.gravity_scale[p] = 0
            w.v[p] = Vec3(0, 0.5, 0, 0)
    var i = w.add_body(Shape3.box(h[0], h[1], h[2]), at, q, Motion.dynamic, 1).slot
    w.v[i] = v
    w.w[i] = Vec3(0, spin, 0, 0)
    var far: Real = -10
    var first: Real = -10
    var was = Vec2(0, -10)
    for t in range(-1, 40):
        if t >= 0:
            w.step(DT)
        var turn = w.q[i]
        var c = w.c[i]
        if p >= 0:
            var back = w.q[p].conjugate()
            turn = back * turn
            c = back.rotate(c - w.c[p]) + Vec3(1, 0, 0, 0)
        var axis = turn.rotate(Vec3(0, 0, 1, 0))
        var side = abs(turn.rotate(Vec3(1, 0, 0, 0))[0])
        if abs(axis[2]) < 0.3 or side < 0.3:
            break
        var along = -c[2] / axis[2]
        var x = c[0] + axis[0] * along + h[0] / side
        if along > h[2]:
            break
        if along >= -h[2]:
            if first == -10:
                first = was[0] + (x - was[0]) * (-h[2] - was[1]) / max(along - was[1], Real(1e-6))
            far = max(far, x * side)
        was = Vec2(x, along)
    return (far, first)


def meets(c: Vec3, x: Vec3, y: Vec3, z: Vec3, h: Vec3, mid: Vec3, u: Vec3, v: Vec3) -> Bool:
    """Whether the rectangle mid +- u +- v has a point in the box (centre c, axes x y z, half sizes h): the rectangle is
    cut by the six faces, one after the other."""
    var poly: List[Vec3] = [mid - u - v, mid + u - v, mid + u + v, mid - u + v]
    for f in range(6):
        var n = x if f // 2 == 0 else (y if f // 2 == 1 else z)
        var half = h[0] if f // 2 == 0 else (h[1] if f // 2 == 1 else h[2])
        if f % 2 == 1:
            n = -n
        var cut = List[Vec3]()
        for k in range(len(poly)):
            var p = poly[k]
            var q = poly[(k + 1) % len(poly)]
            var dp = ((p - c) * n).reduce_add() - half
            var dq = ((q - c) * n).reduce_add() - half
            if dp <= 0:
                cut.append(p)
            if (dp < 0 and dq > 0) or (dp > 0 and dq < 0):
                cut.append(p + (q - p) * (dp / (dp - dq)))
        if len(cut) == 0:
            return False
        poly = cut^
    return True


def depth_at(c: Vec3, q: Quat, h: Vec3, mid: Vec3, half: Vec3, tilt: Quat) -> Real:
    """How deep the wall (a rectangle, `half` wide in x and y, turned by `tilt`) is in the box: the largest distance from
    a point of the wall to the nearest of the six faces. Negative outside: how much the box has to grow to touch it."""
    var x = q.rotate(Vec3(1, 0, 0, 0))
    var y = q.rotate(Vec3(0, 1, 0, 0))
    var z = q.rotate(Vec3(0, 0, 1, 0))
    var u = tilt.rotate(Vec3(half[0], 0, 0, 0))
    var v = tilt.rotate(Vec3(0, half[1], 0, 0))
    var lo: Real = -0.2
    var hi = min(h[0], min(h[1], h[2]))
    if not meets(c, x, y, z, h - Vec3(lo, lo, lo, 0), mid, u, v):
        return lo
    for _ in range(18):
        var at = (lo + hi) / 2
        if meets(c, x, y, z, h - Vec3(at, at, at, 0), mid, u, v):
            lo = at
        else:
            hi = at
    return lo


def wall_depth(h: Vec3, at: Vec3, q: Quat, v: Vec3, spin: Real, pull: Real, held: Motion, dense: Real = 1e5) raises -> Real:
    """How deep a plate 1 cm thick (x 0 to 2, z = 0) gets into a board that
    falls past its rim, by all six faces of the board, in each of 40 ticks.
    `rim_depth` stops once the board lies flat."""
    var w = World[3](Vec3(0, 0, -pull, 0))
    var p = w.add_body(Shape3.box(1, 3, 0.005), Vec3(1, 0, 0, 0), Quat.identity(), held, dense).slot
    if held != Motion.static:
        w.gravity_scale[p] = 0
        w.v[p] = Vec3(0, 0.5, 0, 0)
    var i = w.add_body(Shape3.box(h[0], h[1], h[2]), at, q, Motion.dynamic, 1).slot
    w.v[i] = v
    w.w[i] = Vec3(0, spin, 0, 0)
    var most: Real = -1
    for _ in range(40):
        w.step(DT)
        most = max(most, depth_at(w.c[i], w.q[i], h, w.c[p], Vec3(1, 3, 0, 0), w.q[p]))
    return most


def energy_left(h: Vec3, at: Vec3, q: Quat, v: Vec3, spin: Real, dense: Real, bounce: Real) raises -> Float64:
    """The kinetic energy after 40 ticks of a board that falls past the rim
    of a free plate, both with restitution `bounce`, over that at the start."""
    var w = World[3](Vec3(0, 0, 0, 0))
    var ids: List[Int] = [w.add_body(Shape3.box(1, 3, 0.005), Vec3(1, 0, 0, 0), Quat.identity(), Motion.dynamic, dense).slot]
    ids.append(w.add_body(Shape3.box(h[0], h[1], h[2]), at, q, Motion.dynamic, 1).slot)
    w.v[ids[1]] = v
    w.w[ids[1]] = Vec3(0, spin, 0, 0)
    var first: Float64 = 0
    var now: Float64 = 0
    for k in range(2):
        w.restitution[ids[k]] = bounce
    for t in range(41):
        if t > 0:
            w.step(DT)
        now = 0
        for k in range(2):
            var i = ids[k]
            var u = w.q[i].conjugate().rotate(w.w[i])
            now += Float64(w.mass[i] * (w.v[i] * w.v[i]).reduce_add() + (w.inertia[i] * u * u).reduce_add())
        if t == 0:
            first = now
    return now / first


def under_weight[D: Int](ratio: Real, count: Int, seed: Int) raises -> Tuple[Int, Int]:
    """Thin plates that a box of `ratio` times their mass drives into the
    floor at 60 m/s, turned at random. How many get a corner more than 10 cm
    under the floor in 0.7 s, and how many weights got faster."""
    var rng = Pcg32.seeded(UInt64(seed))
    var deep = 0
    var faster = 0
    for _ in range(count):
        var thin = between(rng, 0.0005, 0.02)
        var a = between(rng, 0.2, 0.6)
        var b = between(rng, 0.2, 0.6)
        var half = between(rng, 0.15, 0.35)
        var x = between(rng, -0.2, 0.2)
        var z = between(rng, -0.2, 0.2)
        var t = List[Real]()
        for _k in range(6):
            t.append(between(rng, -3, 3))
        var low: Real = 0
        var speed: Real = 0
        comptime if D == 2:
            var w = World[2](Vec2(0, -10))
            w.max_mass_ratio = 0
            _ = w.add_body(Poly2.box(4000, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static, 1)
            var p = w.add_body(Poly2.box(thin, a), Vec2(0, 0.8), Rot2.from_angle(t[0]), Motion.dynamic, 1).slot
            var q = w.add_body(Poly2.box(half, half), Vec2(x, 1.9), Rot2.from_angle(t[1]), Motion.dynamic, ratio / w.inv_m[p] / (4 * half * half)).slot
            w.v[q] = Vec2(0, -60)
            for _t in range(40):
                w.step(DT)
                low = min(low, shape_bounds[2](w.world_shape[p])[0][1])
                speed = max(speed, abs(w.v[q][1]))
        else:
            var w = World[3](Vec3(0, -10, 0, 0))
            w.max_mass_ratio = 0
            _ = w.add_body(Shape3.box(4000, 0.5, 4000), Vec3(0, -0.5, 0, 0), Quat.identity(), Motion.static, 1)
            var p = w.add_body(Shape3.box(thin, a, b), Vec3(0, 0.8, 0, 0), Quat.from_euler(t[0], t[1] / 2, t[2]), Motion.dynamic, 1).slot
            var q = w.add_body(Shape3.box(half, half, half), Vec3(x, 1.9, z, 0), Quat.from_euler(t[3], t[4] / 2, t[5]), Motion.dynamic, ratio / w.inv_m[p] / (8 * half * half * half)).slot
            w.v[q] = Vec3(0, -60, 0, 0)
            for _t in range(40):
                w.step(DT)
                low = min(low, shape_bounds[3](w.world_shape[p])[0][1])
                speed = max(speed, abs(w.v[q][1]))
        deep += Int(low < -0.1)
        faster += Int(speed > 61)
    return (deep, faster)


def thrown_on_tiles(count: Int, seed: Int) raises -> Tuple[Int, Int]:
    """Thin plates thrown on a row of solid tiles at 60 m/s, turning. How many
    get a corner more than 3 cm under the row, and how many go through it."""
    var rng = Pcg32.seeded(UInt64(seed))
    var deep = 0
    var past = 0
    for _ in range(count):
        var w = World[2](Vec2(0, -10))
        var g = TileGrid2(Vec2(-100, -1), Real(1), 200, 1)
        for x in range(200):
            g.set(x, 0, Tile.solid)
        w.set_tiles(g^)
        var shape = Poly2.box(between(rng, 0.0005, 0.02), between(rng, 0.2, 0.6))
        var p = w.add_body(shape, Vec2(0, 0.8), Rot2.from_angle(between(rng, -3, 3)), Motion.dynamic, 1).slot
        w.v[p] = Vec2(between(rng, -20, 20), -60)
        w.w[p] = between(rng, -60, 60)
        var low: Real = 0
        for _t in range(60):
            w.step(DT)
            low = min(low, shape_bounds[2](w.world_shape[p])[0][1])
        deep += Int(low < -0.03)
        past += Int(w.c[p][1] < 0)
    return (deep, past)


def stands_still(count: Int, seed: Int) raises -> Tuple[Int, Int]:
    """Thin plates that are 1 to 2.6 cm deep in a floor and slide along it,
    among four others that fly and turn: in how many of `count` runs one
    stood still for a tick while it had a speed of more than 1 m/s, and the
    ticks in which that was so."""
    var rng = Pcg32.seeded(UInt64(seed))
    var runs = 0
    var ticks = 0
    for _ in range(count):
        var w = World[3](Vec3(0, 0, 0, 0))
        _ = w.add_body(Shape3.box(5, 1, 5), Vec3(0, -1, 0, 0), Quat.identity(), Motion.static)
        var p = w.add_body(Shape3.box(0.2, 0.03, 0.2), Vec3(0, between(rng, 0.004, 0.02), 0, 0), Quat.identity(), Motion.dynamic)
        w.set_velocity(p, Vec3(between(rng, 1, 6), between(rng, 0, 2), between(rng, -2, 2), 0), Vec3(0, between(rng, -8, 8), 0, 0))
        for _ in range(4):
            var q = Quat.from_axis_angle(Vec3(0, 0, 1, 0), between(rng, -1.5, 1.5))
            var at = Vec3(between(rng, 0.1, 0.5), between(rng, 0.1, 0.3), between(rng, -0.3, 0.3), 0)
            var b = w.add_body(Shape3.box(0.15, 0.03, 0.1), at, q, Motion.dynamic)
            w.set_velocity(
                b,
                Vec3(between(rng, -6, 2), between(rng, -6, 1), between(rng, -2, 2), 0),
                Vec3(between(rng, -12, 12), between(rng, -12, 12), between(rng, -12, 12), 0),
            )
        var any = False
        for _ in range(12):
            var was = w.c.copy()
            w.step(Real(1) / 60)
            for i in range(1, len(was)):
                var d = w.c[i] - was[i]
                if dot(d, d) < 1e-10 and dot(w.v[i], w.v[i]) > 1:
                    ticks += 1
                    any = True
        runs += Int(any)
    return (runs, ticks)


def caught_in_weight(nudge: Real) raises -> Real:
    """How far a thin plate gets under a row of tiles when a weight of 2000
    times its mass lands on it at 60 m/s and goes on with it inside (#491)."""
    var w = World[2](Vec2(0, -10))
    var g = TileGrid2(Vec2(-100, -1), 1, 200, 1)
    for x in range(200):
        g.set(x, 0, Tile.solid)
    w.set_tiles(g^)
    var p = w.add_body(Poly2.box(0.0072828257, 0.5513059), Vec2(0, 0.8), Rot2.from_angle(-1.0217768), Motion.dynamic, 1).slot
    var half: Real = 0.21368352
    var heavy = 2000 / w.inv_m[p] / (4 * half * half)
    var q = w.add_body(Poly2.box(half, half), Vec2(-0.23605074, 1.9), Rot2.from_angle(1.7365398), Motion.dynamic, heavy).slot
    w.v[q] = Vec2(nudge, -60)
    var low: Real = 0
    for _ in range(30):
        w.step(DT)
        low = min(low, shape_bounds[2](w.world_shape[p])[0][1])
    return -low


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
    var fl = f.add_body(Poly2.box(500, 0.5), Vec2(400, -0.5), Rot2.identity(), Motion.static, 1).slot
    f.friction[fl] = 0
    var fb = f.add_body(Poly2.box(0.2, 0.2), Vec2(0, 0.2), Rot2.identity(), Motion.dynamic, 1).slot
    f.v[fb] = Vec2(100, 0)
    var g = World[2](Vec2(0, -10))
    var grid = tiles(300, 3)
    for x in range(300):
        grid.set(x, 0, Tile.solid)
    grid.friction = 0
    g.set_tiles(grid^)
    var gb = g.add_body(Poly2.box(0.2, 0.2), Vec2(1, 1.2), Rot2.identity(), Motion.dynamic, 1).slot
    g.v[gb] = Vec2(100, 0)
    var h = World[3](Vec3(0, -10, 0, 0))
    var hl = h.add_body(Shape3.box(500, 0.5, 5), Vec3(400, -0.5, 0, 0), Quat.identity(), Motion.static, 1).slot
    h.friction[hl] = 0
    var hb = h.add_body(Shape3.box(0.2, 0.2, 0.2), Vec3(0, 0.2, 0, 0), Quat.identity(), Motion.dynamic, 1).slot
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
        wall.set(10, y, Tile.solid)
    tw.set_tiles(wall^)
    for i in range(8):
        var b = tw.add_body(Poly2.box(0.1, 0.1), Vec2(Real(8) - Real(i) * Real(0.25), 5.5), Rot2.identity(), Motion.dynamic, 1).slot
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
    var qw = q.add_body(Shape3.box(0.1, 5, 5), Vec3(5, 0, 0, 0), Quat.identity(), Motion.static, 1).slot
    var qb = q.add_body(Shape3.box(0.1, 0.1, 0.1), Vec3(0, 0, 0, 0), Quat.identity(), Motion.dynamic, 1).slot
    q.category[qw] = 2
    q.mask[qb] = 1
    q.v[qb] = Vec3(600, 0, 0, 0)
    q.step(DT)
    s.check(abs(q.c[qb][0] - 10) < 1e-3, "filter: a body that does not collide with the wall passes it")
    s.eqi(q.sweep_hits, 0, "filter: and is not counted as swept")
    s.eqi(f.sweep_hits + g.sweep_hits + h.sweep_hits, 0, "slide: the sweep never stopped the sliding boxes")

    # 8. leaning boards past the rim of a thin plate
    var rng = Pcg32.seeded(455)
    var boards = 0
    var deep = 0
    var at_driven = 0
    var at_heavy = 0
    var at_even = 0
    var real = 0
    var real_driven = 0
    var real_heavy = 0
    var dense: List[Real] = [1, 5, 15, 50]  # plates of 0.12, 0.6, 1.8 and 6 kg
    var real_light = [0, 0, 0, 0]
    var left: List[Float64] = [0, 0, 0, 0]
    var gains = 0
    while boards < 600:
        var h = Vec3(between(rng, 0.04, 0.12), between(rng, 0.1, 0.4), between(rng, 0.5, 2), 0)
        var tilt = between(rng, 1, 40) * Real(3.14159265 / 180.0)
        var turn = Quat.from_axis_angle(Vec3(0, 1, 0, 0), tilt)
        var at = Vec3(h[2] * sin(tilt) - h[0] / cos(tilt) - between(rng, 0.01, 0.2), 0, h[2] * cos(tilt) + 0.2, 0)
        var v = Vec3(between(rng, -1, 3), 0, -between(rng, 5, 80), 0)
        var spin = between(rng, -3, 3)
        var pull: Real = 10 if between(rng, 0, 1) < 0.5 else 0
        var free = rim_depth(h, at, turn, v, spin, pull, False)
        if free[1] > -0.005 or free[0] < 0.02:
            continue  # it comes down on the plate, or passes beside it
        boards += 1
        var past = rim_depth(h, at, turn, v, spin, pull, True)[0] - h[0] * 0.25
        deep += Int(past > 0.05)
        real += Int(wall_depth(h, at, turn, v, spin, pull, .static) - h[0] * 0.25 > 0.05)
        real_driven += Int(wall_depth(h, at, turn, v, spin, pull, .kinematic) - h[0] * 0.25 > 0.05)
        real_heavy += Int(wall_depth(h, at, turn, v, spin, pull, .dynamic) - h[0] * 0.25 > 0.05)
        for k in range(4):
            real_light[k] += Int(wall_depth(h, at, turn, v, spin, pull, .dynamic, dense[k]) - h[0] * 0.25 > 0.05)
            gains += Int(energy_left(h, at, turn, v, spin, dense[k], 0) > 1.001)
            left[k] += energy_left(h, at, turn, v, spin, dense[k], 1) / 600
        at_driven += Int(rim_depth(h, at, turn, v, spin, pull, True, .kinematic)[0] - h[0] * 0.25 > 0.05)
        at_heavy += Int(rim_depth(h, at, turn, v, spin, pull, True, .dynamic)[0] - h[0] * 0.25 > 0.05)
        at_even += Int(rim_depth(h, at, turn, v, spin, pull, True, .dynamic, 15)[0] - h[0] * 0.25 > 0.05)
    s.check(deep <= 4, "600 leaning boards past a thin rim: more than 5 cm into them " + String(deep) + " (at most 4)")
    s.check(at_driven <= 4, "the same past a plate that is driven along at 0.5 m/s: " + String(at_driven) + " (at most 4)")
    s.check(at_heavy <= 4, "and past a free one of 12 t: " + String(at_heavy) + " (at most 4)")
    s.check(at_even <= 4, "and past a free one of 1.8 kg: " + String(at_even) + " (at most 4)")

    var flat = Quat.from_axis_angle(Vec3(0, 1, 0, 0), 3.14159265 / 2)
    var lies = depth_at(Vec3(1, 0, 0.07, 0), flat, Vec3(0.1, 0.3, 1, 0), Vec3(1, 0, 0, 0), Vec3(1, 1, 0, 0), Quat.identity())
    var beside = depth_at(Vec3(1, 1.31, 0, 0), Quat.identity(), Vec3(0.1, 0.3, 1, 0), Vec3(1, 0, 0, 0), Vec3(1, 1, 0, 0), Quat.identity())
    s.almost(Float64(lies), 0.03, "the measure: a plate 3 cm into a board that lies on it", tol=1e-5)
    s.almost(Float64(beside), -0.01, "the measure: a plate 1 cm beside a board", tol=1e-5)
    s.eqi(real, 0, "all 40 ticks and faces: none of 600 boards takes a fixed plate more than 5 cm in")
    s.eqi(real_driven, 0, "nor a plate that is driven along at 0.5 m/s")
    s.eqi(real_heavy, 0, "nor a free one of 12 t")
    var names = ["0.12", "0.6", "1.8", "6"]
    for k in range(4):
        s.check(real_light[k] <= 2, "nor one of " + names[k] + " kg, but for " + String(real_light[k]) + " (at most 2)")
    s.eqi(gains, 0, "none of them ends with more energy than it began with")
    for k in range(4):
        s.check(left[k] > 0.7, "with restitution 1 a plate of " + names[k] + " kg and the board keep more than 0.7 of it on average")

    # 9. a thin plate between the floor and a weight that hits it at 60 m/s
    for ratio in [Real(12), Real(100), Real(2000)]:
        var in3 = under_weight[3](ratio, 300, 484)
        var in2 = under_weight[2](ratio, 300, 484)
        var name = " of 300 plates under " + String(Int(ratio)) + " times their mass"
        s.eqi(in3[0], 0, "D = 3: a corner more than 10 cm under the floor, none" + name)
        s.eqi(in2[0], 0, "D = 2: a corner more than 10 cm under the floor, none" + name)
        s.eqi(in3[1] + in2[1], 0, "and the weight never gets faster")

    # 10. a corner that slides over the seams of a tile floor
    var row = thrown_on_tiles(1000, 491)
    s.eqi(row[0], 0, "1000 thin plates thrown on a row of tiles: none gets a corner more than 3 cm under it")
    s.eqi(row[1], 0, "and none goes through")

    # 11. a plate that a weight has caught inside itself
    var under = 0
    for k in range(-20, 21):
        under += Int(caught_in_weight(Real(k) * 1e-3) > 0.05)
    s.eqi(under, 0, "41 plates inside a weight that slides on a row of tiles: none gets a corner more than 5 cm under it")

    # 12. plates in a floor that slide along it among others that move
    var still = stands_still(1000, 1)
    s.eqi(still[0], 0, "1000 thin plates deep in a floor among four others: none stands still for a tick while it is fast")
    s.finish()
