# tier: integration
"""One-way tiles beside solid ones at the same height (#346; `collide_tile` in
`physics2d/tile2d.mojo`). A body on the one-way cells slid against the side of
the solid cell and stopped. dt = 1/60.

  1. A box and a ball of `World[2]` and `World2` at 0.5 to 60 m/s from one-way
     to solid cells, in both directions: as over solid cells only.
  2. Random bodies over a row in which each cell is solid or one-way: they
     rise no faster and get as far as over solid cells only.
  3. The same up a slope whose top is followed by one-way cells, and off
     one-way cells down a slope.
  4. What comes from below, or drops through, is stopped by the side of the
     solid cell exactly as if the one-way cells were not there.
  5. A 3D box and ball in the plane of the tiles (`MixedWorld`).
  6. 20000 random maps and bodies, cell by cell: the contacts with solid cells
     and slopes are bit for bit those on the map without one-way cells.
  7. 3D bodies on random maps, seen from the side and from above: sliding,
     thrown at them, and long boxes that lean along the normal.
"""

from std.math import cos, sqrt
from harness.runner import Suite
from geometry.quat import Quat
from geometry.vec import Real, Vec2, Vec3
from collision.collider_set import ShapeKind
from physics2d.dim_mixed import MixedWorld
from physics2d.dim_world import Material, Shape3, World
from physics2d.motion import Motion
from physics2d.shape2d import Poly2, Rot2, Xf2
from physics2d.tile2d import Tile, TileGrid2, collide_tile, lowest_between
from physics2d.world2d import World2

comptime DT: Real = 1.0 / 60.0


struct Dice(Copyable, Movable):
    var state: UInt64

    def __init__(out self, seed: UInt64):
        self.state = seed

    def next(mut self, lo: Real, hi: Real) -> Real:
        self.state = self.state * 6364136223846793005 + 1442695040888963407
        return lo + (hi - lo) * Real(Int((self.state >> 33) % 1000003)) / Real(1000003)

    def below(mut self, n: Int) -> Int:
        self.state = self.state * 6364136223846793005 + 1442695040888963407
        return Int((self.state >> 33) % UInt64(n))


@fieldwise_init
struct Ride(Copyable, ImplicitlyCopyable, Movable):
    var up: Real  # the fastest it moved up or down
    var x: Real  # where it is at the end


def low_of(s: Poly2) -> Real:
    return s.bounds()[0][1]


def ride(var g: TileGrid2, shape: Poly2, from_x: Real, v: Real, friction: Real, ticks: Int, old: Bool) raises -> Ride:
    """The body rests on the cells, whose top is y = 0, for a second and then
    gets the speed `v`."""
    var at = Vec2(from_x, -low_of(shape))
    var spin = -v / shape.radius if shape.count == 1 else Real(0)
    var out = Ride(0, 0)
    g.friction = friction
    if old:
        var w = World2(Vec2(0, -10))
        var e = w.add_body(shape, at, Rot2.identity(), Motion.dynamic, 1)
        w.set_tiles(g^)
        for _ in range(60):
            w.step(DT)
        w.wake(e)
        w.v[e.slot] = Vec2(v, 0)
        w.w[e.slot] = spin
        for _ in range(ticks):
            w.step(DT)
            out.up = max(out.up, abs(w.v[e.slot][1]))
        out.x = w.position(e)[0]
        return out
    var w = World[2](Vec2(0, -10))
    var e = w.add_body(shape, at, Rot2.identity(), Motion.dynamic, 1)
    w.set_tiles(g^)
    for _ in range(60):
        w.step(DT)
    w.wake(e)
    w.v[e.slot] = Vec2(v, 0)
    w.w[e.slot] = spin
    for _ in range(ticks):
        w.step(DT)
        out.up = max(out.up, abs(w.v[e.slot][1]))
    out.x = w.c[e.slot][0]
    return out


def joined(left: Tile, right: Tile) raises -> TileGrid2:
    """A row of 80 cells of 1 m, of the one kind up to x = 0 and the other from
    there."""
    var g = TileGrid2(Vec2(-40, -1), 1, 80, 1)
    for x in range(80):
        g.set(x, 0, left if x < 40 else right)
    return g^


def some_shape(mut dice: Dice) raises -> Poly2:
    var kind = dice.below(4)
    var hx = dice.next(0.05, 0.6)
    var hy = dice.next(0.05, 0.6)
    if kind == 0:
        return Poly2.circle(Vec2(0, 0), hx)
    if kind == 1:
        return Poly2.capsule(Vec2(-hx, 0), Vec2(hx, 0), hy * 0.5)
    var s = Poly2.box(hx, hy)
    if kind == 2:
        s.radius = 0.05
    return s^


def mixed_row(seed: Int, old: Bool) raises -> Tuple[Ride, Ride]:
    """A random body over a random row, and over the same row all solid."""
    var out = List[Ride]()
    for solid in range(2):
        var dice = Dice(UInt64(seed + 1))
        var shape = some_shape(dice)
        var cell = [Real(0.1), Real(0.25), Real(0.5), Real(1)][dice.below(4)]
        # a ball that rolls faster sinks more than 5 mm into any floor (#336), and one-way cells let go at 2 cm
        var most = min(Real(40), 24 * sqrt(shape.radius)) if shape.count == 1 else Real(40)
        var v = Real(0.5) * (most * 2) ** dice.next(0, 1) * (Real(1) if dice.below(2) == 0 else Real(-1))
        var friction = dice.next(0, 0.6)
        var n = Int(Real(100) / cell)
        var g = TileGrid2(Vec2(-50, -cell), cell, n, 1)
        for x in range(n):
            g.set(x, 0, Tile.one_way if dice.below(2) == 0 and solid == 0 else Tile.solid)
        out.append(ride(g^, shape, dice.next(-1, 1), v, friction, 60, old))
    return (out[0], out[1])


def over_slope(up: Bool, one_way: Bool, ball: Bool, v: Real) raises -> Ride:
    """Up a slope onto the cells, or off them down a slope."""
    var g = TileGrid2(Vec2(-20, -1), 1, 40, 2)
    var flat = Tile.one_way if one_way else Tile.solid
    for x in range(40):
        if up:
            g.set(x, 0, Tile.solid)
            if x == 20:
                g.set(x, 1, Tile.slope_up_right)
            elif x > 20:
                g.set(x, 1, flat)
        elif x < 20:
            g.set(x, 0, flat)
        elif x == 20:
            g.set(x, 0, Tile.slope_up_left)
    var shape = Poly2.circle(Vec2(0, 0), 0.3) if ball else Poly2.box(0.3, 0.3)
    return ride(g^, shape, -1.2, v, 0, 60, False)


def from_below(seed: Int, drop: Bool, old: Bool) raises -> Tuple[Int, Int]:
    """A body among one-way cells below their top flies about in a room with
    solid cells in it. (ticks compared, ticks in which it is not where it is
    with no one-way cells) until it is above a one-way cell."""
    var dice = Dice(UInt64(seed + 5000))
    var shape = some_shape(dice)
    var v = Vec2(dice.next(-1, 1), dice.next(-1, 1)) * (2 * Real(20) ** dice.next(0, 1))
    var turn = dice.next(0, 6.28)
    var spin = dice.next(-5, 5)
    var pull = Vec2(0, -10) if drop else Vec2(0, dice.next(0, 10))
    var a = TileGrid2(Vec2(-3, -3), 1, 6, 6)
    for k in range(36):
        var x = k % 6
        var y = k // 6
        var wall = x == 0 or y == 0 or x == 5 or y == 5 or (dice.below(4) == 0 and not (2 <= x <= 3 and 2 <= y <= 3))
        a.kinds[k] = Tile.solid if wall else Tile.empty
    var b = a.copy()
    # one row of one-way cells, whose top the body is not above
    var row = 4 if not drop else 1 + dice.below(4)
    for x in range(6):
        if b.get(x, row) == Tile.empty:
            b.set(x, row, Tile.one_way)
    var top = b.top(row)
    var asked = 0
    var other = 0
    if old:
        var p = World2(pull)
        var q = World2(pull)
        p.set_tiles(a^)
        q.set_tiles(b^)
        var i = p.add_body(shape, Vec2(0, 0), Rot2.from_angle(turn), Motion.dynamic, 1)
        _ = q.add_body(shape, Vec2(0, 0), Rot2.from_angle(turn), Motion.dynamic, 1)
        p.v[i.slot] = v
        q.v[i.slot] = v
        p.w[i.slot] = spin
        q.w[i.slot] = spin
        if drop:
            p.drop_through(i, 200)
            q.drop_through(i, 200)
        for _ in range(90):
            if not drop and low_of(p.world_shape[i.slot]) > top - 0.03:
                break
            p.step(DT)
            q.step(DT)
            asked += 1
            other += Int(p.position(i) != q.position(i))
        return (asked, other)
    var p = World[2](pull)
    var q = World[2](pull)
    p.set_tiles(a^)
    q.set_tiles(b^)
    var i = p.add_body(shape, Vec2(0, 0), Rot2.from_angle(turn), Motion.dynamic, 1)
    _ = q.add_body(shape, Vec2(0, 0), Rot2.from_angle(turn), Motion.dynamic, 1)
    p.v[i.slot] = v
    q.v[i.slot] = v
    p.w[i.slot] = spin
    q.w[i.slot] = spin
    if drop:
        p.drop_through(i, 200)
        q.drop_through(i, 200)
    for _ in range(90):
        if not drop and low_of(p.world_shape[i.slot]) > top - 0.03:
            break
        p.step(DT)
        q.step(DT)
        asked += 1
        other += Int(p.c[i.slot] != q.c[i.slot])
    return (asked, other)


def ride_3d(left: Tile, right: Tile, shape: Shape3, v: Real) raises -> Ride:
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    w.w2s[0].set_tiles(joined(left, right))
    var high = shape.r if shape.kind == ShapeKind.sphere else shape.h[1]
    var e = w.add_3d(shape, Vec3(-1, high, 0, 0), Quat.identity(), Motion.dynamic, 1)
    for _ in range(60):
        w.step(DT)
    w.wake(e)
    var i = w.body(e).slot
    w.w3.v[i] = Vec3(v, 0, 0, 0)
    var out = Ride(0, 0)
    for _ in range(60):
        w.step(DT)
        out.up = max(out.up, abs(w.w3.v[i][1]))
    out.x = w.position3(e)[0]
    return out


def cell_by_cell(seed: Int) raises -> Tuple[Int, Int]:
    """A body at any angle on a random map with one-way cells, at most 2 cm deep
    in those. (contacts with the other cells, those that differ from the ones
    on the same map with solid cells instead)."""
    var dice = Dice(UInt64(seed + 9000))
    var cell = [Real(0.1), Real(0.25), Real(0.5), Real(1)][dice.below(4)]
    var a = TileGrid2(Vec2(-6 * cell, -cell), cell, 12, 2)
    for x in range(12):
        var t = dice.below(10)
        a.set(x, 0, Tile.empty if t == 0 else (Tile.slope_up_left if t == 1 else (Tile.slope_up_right if t == 2 else (Tile.one_way if t < 7 else Tile.solid))))
        if dice.below(10) == 0:
            a.set(x, 1, Tile.solid)
    var b = a.copy()
    for k in range(24):
        if b.kinds[k] == Tile.one_way:
            b.kinds[k] = Tile.solid
    var turn = dice.next(0, 6.283) if dice.below(3) == 0 else Real(dice.below(8)) * 0.78539816 + dice.next(-0.2, 0.2)
    var body = some_shape(dice).transformed(Xf2(Vec2(dice.next(-2, 2) * cell, 0), Rot2.from_angle(turn)))
    var gap = Real.max
    for x in range(12):
        if a.get(x, 0) == Tile.one_way:
            var left = a.origin[0] + Real(x) * cell
            gap = min(gap, lowest_between(body, left, left + cell))
    if gap == Real.max:
        return (0, 0)
    body = body.transformed(Xf2(Vec2(0, -gap - dice.next(-0.01, 0.0195)), Rot2.identity()))
    var asked = 0
    var other = 0
    for k in range(24):
        if a.kinds[k] == Tile.empty or a.kinds[k] == Tile.one_way:
            continue
        var m = collide_tile(a, k % 12, k // 12, body, 0.02, True)
        var n = collide_tile(b, k % 12, k // 12, body, 0.02, True)
        asked += Int(n.count > 0 or m.count > 0)
        var same = m.count == n.count and (m.count == 0 or m.normal == n.normal)
        for i in range(min(m.count, n.count)):
            same = same and m.point(i).separation == n.point(i).separation
        other += Int(not same)
    return (asked, other)


def ride_map(seed: Int, side: Bool, fill: Int, lean: Bool) raises -> Vec3:
    """Where a 3D body is that slid over a random map for 40 ticks: seen from
    the `side` or from above. Or a long box that leans along the normal falls
    on the map. `fill`: 0 for solid and one-way cells, 1 for solid ones, 2 for
    one-way ones."""
    var dice = Dice(UInt64(seed + 3000))
    var cell = [Real(0.25), Real(0.5), Real(1)][dice.below(3)]
    var n = Int(Real(60) / cell)
    var rows = 1 if side else Int(Real(6) / cell)
    var g = TileGrid2(Vec2(-30, -cell if side else -3), cell, n, rows)
    for k in range(n * rows):
        g.kinds[k] = Tile.one_way if (dice.below(2) == 0 and fill == 0) or fill == 2 else Tile.solid
    g.friction = dice.next(0, 0.5)
    var ball = dice.below(3) == 0 and not lean
    var h = Vec3(dice.next(0.1, 0.4), dice.next(0.1, 0.4), dice.next(0.3, 1.5) if lean else dice.next(0.1, 0.4), 0)
    var tilt = dice.next(0.2, 1.1) if lean else Real(0)
    var v = 2 * Real(30) ** dice.next(0, 1)
    if ball:
        v = min(v, 24 * sqrt(h[0]))
    if lean:
        v = dice.next(0, 5)
    var w = MixedWorld(Vec3(0, -10, 0, 0) if side else Vec3(0, 0, -10, 0))
    w.w2s[0].set_tiles(g^)
    var shape = Shape3.sphere(h[0]) if ball else Shape3.box(h[0], h[1], h[2])
    var high = h[0] if ball else (h[1] if side else h[2])
    if lean:
        high = h[1] / cos(tilt) + 0.05
    var at = Vec3(dice.next(-1, 1), high, 0, 0) if side else Vec3(dice.next(-1, 1), dice.next(-1, 1), high, 0)
    var e = w.add_3d(shape, at, Quat.from_axis_angle(Vec3(1, 0, 0, 0), tilt), Motion.dynamic, 1)
    var i = w.body(e).slot
    if not lean:
        for _ in range(30):
            w.step(DT)
        w.wake(e)
    var a = dice.next(-0.5, 0.5)
    w.w3.v[i] = Vec3(v, 0, dice.next(0, 3) if lean else Real(0), 0) if side else Vec3(v * cos(a), v * sqrt(1 - cos(a) * cos(a)), 0, 0)
    for _ in range(40):
        w.step(DT)
    return w.position3(e)


def lands_on(seed: Int, solid: Bool) raises -> Vec3:
    """Where a 3D body is 20 ticks after it was thrown at a random map from
    above, at up to 250 m/s. Some begin a few centimetres in the map."""
    var dice = Dice(UInt64(seed + 7000))
    var cell = [Real(0.25), Real(0.5), Real(1)][dice.below(3)]
    var n = Int(Real(60) / cell)
    var rows = Int(Real(6) / cell)
    var g = TileGrid2(Vec2(-30, -3), cell, n, rows)
    for k in range(n * rows):
        g.kinds[k] = Tile.one_way if dice.below(2) == 0 and not solid else Tile.solid
    g.friction = 0
    var ball = dice.below(2) == 0
    var h = Vec3(dice.next(0.03, 0.4), dice.next(0.03, 0.4), dice.next(0.03, 0.4), 0)
    var v = 2 * Real(100) ** dice.next(0, 1)
    var down = -(0.1 * Real(1500) ** dice.next(0, 1))
    var w = MixedWorld(Vec3(0, 0, -10, 0))
    w.w2s[0].set_tiles(g^)
    var shape = Shape3.sphere(h[0]) if ball else Shape3.box(h[0], h[1], h[2])
    var high = (h[0] if ball else h[2]) + dice.next(-0.05, 1)
    var at = Vec3(dice.next(-1, 1), dice.next(-1, 1), high, 0)
    var e = w.add_3d(shape, at, Quat.from_axis_angle(Vec3(1, 0, 0, 0), dice.next(0, 1)), Motion.dynamic, 1)
    var i = w.body(e).slot
    w.w3.set_material(w.body(e), Material(friction=0))
    var a = dice.next(-0.5, 0.5)
    w.w3.v[i] = Vec3(v * cos(a), v * sqrt(1 - cos(a) * cos(a)), down, 0)
    for _ in range(20):
        w.step(DT)
    return w.position3(e)


def apart(a: Vec3, b: Vec3) -> Real:
    var d = a - b
    return max(abs(d[0]), max(abs(d[1]), abs(d[2])))


def same(a: Ride, b: Ride) -> Bool:
    return a.up <= b.up * 1.01 + 0.002 and abs(a.x - b.x) <= 0.001


def main() raises:
    var s = Suite("tile_one_way_join")

    # 1. one-way cells, then solid ones
    for old in [False, True]:
        for ball in [False, True]:
            for v in [Real(0.5), Real(2), Real(5), Real(20), Real(60)]:
                for way in [Real(1), Real(-1)]:
                    var shape = Poly2.circle(Vec2(0, 0), 0.3) if ball else Poly2.box(0.3, 0.3)
                    var a = ride(joined(Tile.one_way, Tile.solid) if way > 0 else joined(Tile.solid, Tile.one_way), shape, -way, v * way, 0.6, 60, old)
                    var b = ride(joined(Tile.solid, Tile.solid), shape, -way, v * way, 0.6, 60, old)
                    var what = String("World2, " if old else "World[2], ") + ("a ball" if ball else "a box") + " at " + String(v * way) + " m/s from one-way to solid cells: "
                    s.check(same(a, b), what + "up " + String(a.up) + ", x " + String(a.x) + "; over solid ones " + String(b.up) + ", " + String(b.x))

    # 2. random rows
    for old in [False, True]:
        var jumps = 0
        var short = 0
        var worst: Real = 0
        for seed in range(150):
            var r = mixed_row(seed, old)
            jumps += Int(r[0].up > r[1].up * 1.05 + 0.02)
            var off = abs(r[0].x - r[1].x)
            short += Int(off > 0.05)
            worst = max(worst, off)
        var what = String("World2" if old else "World[2]") + ", 150 random bodies over rows of one-way and solid cells: "
        s.eqi(jumps, 0, what + "thrown up")
        s.eqi(short, 0, what + "more than 5 cm from where they get over solid ones, at most " + String(worst))

    # 3. slopes
    for up in [True, False]:
        for ball in [False, True]:
            for v in [Real(3), Real(6), Real(12)]:
                var a = over_slope(up, True, ball, v)
                var b = over_slope(up, False, ball, v)
                var what = String("a ball" if ball else "a box") + " at " + String(v) + " m/s " + ("up a slope onto one-way cells: " if up else "off one-way cells down a slope: ")
                s.check(abs(a.x - b.x) < 0.01 and a.up <= b.up * 1.01 + 0.01, what + "up " + String(a.up) + ", x " + String(a.x) + "; solid ones " + String(b.up) + ", " + String(b.x))

    # 4. from below and dropping through
    for old in [False, True]:
        for drop in [False, True]:
            var asked = 0
            var other = 0
            for seed in range(200):
                var r = from_below(seed, drop, old)
                asked += r[0]
                other += r[1]
            s.eqi(other, 0, String("World2, " if old else "World[2], ") + String(asked) + " ticks of bodies " + ("that drop through" if drop else "below the top of") + " one-way cells: not where they are without them")

    # 5. a 3D body in the plane of the tiles
    for ball in [False, True]:
        for v in [Real(2), Real(5), Real(20)]:
            var shape = Shape3.sphere(0.3) if ball else Shape3.box(0.3, 0.3, 0.3)
            var a = ride_3d(Tile.one_way, Tile.solid, shape, v)
            var b = ride_3d(Tile.solid, Tile.solid, shape, v)
            s.check(same(a, b), String("a 3D ball" if ball else "a 3D box") + " at " + String(v) + " m/s from one-way to solid cells: up " + String(a.up) + ", x " + String(a.x) + "; over solid ones " + String(b.up) + ", " + String(b.x))

    # 6. the contacts, cell by cell
    var asked = 0
    var other = 0
    for seed in range(20000):
        var r = cell_by_cell(seed)
        asked += r[0]
        other += r[1]
    s.eqi(other, 0, String(asked) + " contacts with solid cells and slopes beside one-way ones: not as beside solid ones")

    # 7. 3D bodies on random maps
    for side in [True, False]:
        var off = 0
        var worst: Real = 0
        for seed in range(100):
            var d = apart(ride_map(seed, side, 0, False), ride_map(seed, side, 1, False))
            off += Int(d > 0.02)
            worst = max(worst, d)
        s.eqi(off, 0, "100 3D bodies slide over random maps " + ("seen from the side" if side else "seen from above") + ": more than 2 cm from where they get over solid ones, at most " + String(worst))
    var thrown = 0
    var far: Real = 0
    var seeds = List[Int]()
    for seed in range(1200):
        seeds.append(seed)
    # a one-way cell below another one pushed these in the plane
    for seed in [3226, 3348, 3660, 3865, 4836]:
        seeds.append(seed)
    # just off the tiles, without a contact in the tick, these stood still at a solid cell beside a one-way one (#419)
    for seed in [6521, 7664]:
        seeds.append(seed)
    for seed in seeds:
        var d = apart(lands_on(seed, False), lands_on(seed, True))
        thrown += Int(d > 0.05)
        far = max(far, d)
    s.eqi(thrown, 0, "1207 3D bodies thrown at random maps from above: more than 5 cm from where they get on solid ones, at most " + String(far))
    var mixed = 0
    var all = 0
    for seed in range(250):
        var solid = ride_map(seed, True, 1, True)
        mixed += Int(apart(ride_map(seed, True, 0, True), solid) > 0.05)
        all += Int(apart(ride_map(seed, True, 2, True), solid) > 0.05)
    s.check(mixed <= 4, "250 long boxes that lean along the normal fall on random rows: " + String(mixed) + " more than 5 cm from where they are on solid ones, on one-way ones only " + String(all))
    s.finish()
