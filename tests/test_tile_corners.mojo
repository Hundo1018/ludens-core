# tier: integration
"""Outer corners of the ground that two tiles make together: the top of a roof
of two slopes, the crest before a slope, a slope on a wall (#345;
`collide_tile` in `physics2d/tile2d.mojo`). dt = 1/60.

  1. All 256 ways to fill the four cells around a grid point (empty, solid, the
     two slopes), a ball in 72 directions around it, 5 mm deep and 10 mm away:
     the cells hold it at the point of the ground that is nearest to it, and
     nowhere where the ground goes on.
  2. Balls, boxes, boxes with round corners and capsules touch random maps at
     any angle and are pressed 5 or 20 mm on: a contact holds them, and none
     says that they are deeper than that. At a line between two cells it did,
     up to 1.7 m, and the solver threw the body off.
  3. A ball and a box of `World[2]` and a ball of `World2` pass the top of a
     roof and the crest of a slope at 0 to 2 m/s. They get as deep into it as
     into a polygon of the same outline, to within 1 mm, and stay on top at
     0 m/s.
  4. Balls and boxes fly at 2 to 300 m/s into random maps: none stands still in
     the air while it has speed. Of the first 6000 scenes 6 did, for up to 38
     ticks: these six and 500 more.
  5. Boxes without friction are shot into a corridor of tiles, 1 m wide, that
     is as wide as they are to 12 cm narrower. At the end of it they turn a
     little and are pressed between its walls. None gets faster than it came,
     to within 1 %: at 3 m/s they reached up to 25.6 m/s, because two cells of
     one straight wall gave normals 0.1 to 0.4 degrees apart (#342).
"""

from std.math import cos, sin, sqrt
from harness.runner import Suite
from geometry.vec import Real, Vec2
from physics2d.distance2d import distance
from physics2d.shape2d import Poly2, Rot2, Xf2, dot2, len2
from physics2d.dim_world import Material, World
from physics2d.world2d import World2
from physics2d.motion import Motion
from physics2d.tile2d import Tile, TileGrid2, collide_tile

comptime DT: Real = 1.0 / 60.0
comptime HALF: Real = 0.70710678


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


def in_ground(g: TileGrid2, p: Vec2) -> Bool:
    var c = g.cell_of(p)
    var k = g.get(c[0], c[1])
    if k == Tile.empty:
        return False
    var off = (p - g.origin) / g.cell - Vec2(Real(c[0]), Real(c[1]))
    if k == Tile.slope_up_right:
        return off[1] <= off[0]
    if k == Tile.slope_up_left:
        return off[1] <= Real(1) - off[0]
    return True


@fieldwise_init
struct Holds(Copyable, ImplicitlyCopyable, Movable):
    var missing: Int  # balls that the nearest point of the ground does not hold
    var ghosts: Int  # contacts with a point where the ground goes on
    var asked: Int


def around_point(pattern: Int, deep: Real) raises -> Holds:
    """The four cells around grid point (2, 2) filled by the base 4 digits of
    `pattern`, and balls around it that are `deep` in the ground."""
    var g = TileGrid2(Vec2(0, 0), 1, 4, 4)
    var kinds = [Tile.empty, Tile.solid, Tile.slope_up_right, Tile.slope_up_left]
    for k in range(4):
        g.set(1 + k % 2, 1 + k // 2, kinds[(pattern >> (2 * k)) & 3])
    var out = Holds(0, 0, 0)
    for turn in range(72):
        var a = (Real(turn) + 0.37) * 5 * 3.14159265 / 180
        var c = Vec2(2, 2) + Vec2(cos(a), sin(a)) * 0.3
        if in_ground(g, c):
            continue
        var far = Real.max
        var off = Vec2(0, 0)
        for k in range(4):
            if g.get(1 + k % 2, 1 + k // 2) == Tile.empty:
                continue
            var d = distance(Poly2.circle(c, 0), g.cell_shape(1 + k % 2, 1 + k // 2))
            if d.distance < far:
                far = d.distance
                off = d.pa - d.pb
        if far > 0.45:
            continue
        out.asked += 1
        var ball = Poly2.circle(c, far + deep)
        var n = off / len2(off)
        var held = False
        for k in range(4):
            var m = collide_tile(g, 1 + k % 2, 1 + k // 2, ball, 0.02, True)
            for q in range(m.count):
                var sep = m.point(q).separation
                held = held or (dot2(m.normal, n) > 0.9999 and abs(sep + deep) < 1e-4)
                # the point of the ground that it says is nearest; around it no ground is on the ball's side
                var p = c - m.normal * (far + deep + sep)
                for w in range(16):
                    var b = (Real(w) + 0.5) * 3.14159265 / 8
                    var u = Vec2(cos(b), sin(b))
                    if in_ground(g, p + u * 0.01) and dot2(u, m.normal) > 0.05:
                        out.ghosts += 1
                        break
        out.missing += Int(not held)
    return out


def gap(g: TileGrid2, s: Poly2) -> Real:
    """The distance to the ground, up to 0.95 m."""
    var out: Real = 0.95
    var b = s.bounds()
    var lo = g.cell_of(b[0] - 1)
    var hi = g.cell_of(b[1] + 1)
    for y in range(lo[1], hi[1] + 1):
        for x in range(lo[0], hi[0] + 1):
            if g.get(x, y) != Tile.empty:
                out = min(out, distance(s, g.cell_shape(x, y)).distance)
    return out


def pressed(seed: Int, by: Real, middle: Vec2, cell: Real) raises -> Optional[Real]:
    """A body comes to a random map of 6 x 6 cells until it touches, and then
    moves on `by`: the separation of its deepest contact. None when it misses
    the map or only grazes it."""
    var dice = Dice(UInt64(seed))
    var g = TileGrid2(middle - 3 * cell, cell, 6, 6)
    var full = 1 + dice.below(7)
    var kinds = [Tile.solid, Tile.solid, Tile.slope_up_right, Tile.slope_up_left]
    for k in range(36):
        if dice.below(8) < full:
            g.kinds[k] = kinds[dice.below(4)]
    var kind = dice.below(4)
    var hx = dice.next(0.05, 0.8)
    var hy = dice.next(0.05, 0.8)
    var s = Poly2.box(hx, hy)
    if kind == 0:
        s = Poly2.circle(Vec2(0, 0), hx)
    elif kind == 2:
        s.radius = 0.1
    elif kind == 3:
        s = Poly2.capsule(Vec2(-hx, 0), Vec2(hx, 0), hy * 0.5)
    var turn = dice.next(0, 6.283) if dice.below(4) != 0 else Real(dice.below(8)) * 0.78539816
    var q = Rot2.from_angle(turn)
    var at = middle + Vec2(dice.next(-3, 3), dice.next(-3, 3))
    var a = dice.next(0, 6.283) if dice.below(4) != 0 else Real(dice.below(8)) * 0.78539816
    var way = Vec2(cos(a), sin(a))
    var free = gap(g, s.transformed(Xf2(at, q)))
    if free < 0.01:
        return None
    var near: Real = 2e-5 if middle[0] == 0 else 2e-4  # a Float32 at 1000 m has steps of 6e-5
    for _ in range(300):
        if free < near or len2(at - middle) > 6:
            break
        at = at + way * free
        free = gap(g, s.transformed(Xf2(at, q)))
    var body = s.transformed(Xf2(at + way * by, q))
    if free > near or gap(g, body) > 0:
        return None
    var out: Real = 1
    for k in range(36):
        var m = collide_tile(g, k % 6, k // 6, body, 0.02, False)
        for p in range(m.count):
            out = min(out, m.point(p).separation)
    return out


def ground(roof: Bool) raises -> TileGrid2:
    """Its top is y = 0 left of the crest of a slope of three cells; or all the
    way, with a roof of two slopes on it whose top is at (1, 1)."""
    var g = TileGrid2(Vec2(-6, -6), 1, 12, 12)
    for x in range(12 if roof else 6):
        g.set(x, 5, Tile.solid)
    if roof:
        g.set(6, 6, Tile.slope_up_right)
        g.set(7, 6, Tile.slope_up_left)
        return g^
    for k in range(3):
        g.set(6 + k, 5 - k, Tile.slope_up_left)
        for y in range(5 - k):
            g.set(6 + k, y, Tile.solid)
    return g^


def outline(roof: Bool) raises -> Poly2:
    if roof:
        return Poly2.polygon([Vec2(0, 0), Vec2(2, 0), Vec2(1, 1)])
    return Poly2.polygon([Vec2(-6, -3), Vec2(3, -3), Vec2(0, 0), Vec2(-6, 0)])


def into(roof: Bool, s: Poly2) -> Real:
    """How deep the shape is in the ground while it is over the two cells."""
    var top = Vec2(1, 1) if roof else Vec2(0, 0)
    var deep: Real = 0
    for k in range(s.count):
        var p = s.vert(k) - top
        var far = max((p[1] - p[0]) * HALF if roof else p[1], (p[0] + p[1]) * HALF)
        if p[1] > p[0] and (p[0] + p[1] > 0 if roof else p[0] > 0):
            far = len2(p)
        if abs(p[0]) < 1:
            deep = max(deep, s.radius - far)
    return deep


def passes(roof: Bool, ball: Bool, size: Real, v: Real, tiles: Bool) raises -> Tuple[Real, Real]:
    """How deep a body of `World[2]` gets into the corner, and its height at the
    end."""
    var w = World[2](Vec2(0, -10))
    if tiles:
        w.set_tiles(ground(roof))
    else:
        _ = w.add_body(outline(roof), Vec2(0, 0), Rot2.identity(), Motion.static, 1)
    var at = Vec2(1, 1.001 + size) if roof else Vec2(-0.5, size)
    var e = w.add_body(Poly2.circle(Vec2(0, 0), size) if ball else Poly2.box(size, size), at, Rot2.identity(), Motion.dynamic, 1)
    w.set_material(e, Material(friction=0))
    w.v[e.slot] = Vec2(v, 0)
    var deep: Real = 0
    for _ in range(60):
        w.step(DT)
        deep = max(deep, into(roof, w.world_shape[e.slot]))
    return (deep, w.c[e.slot][1])


def rolls(roof: Bool, size: Real, v: Real, tiles: Bool) raises -> Tuple[Real, Real]:
    """`passes` for a ball of `World2`."""
    var w = World2(Vec2(0, -10))
    if tiles:
        w.set_tiles(ground(roof))
    else:
        _ = w.add_body(outline(roof), Vec2(0, 0), Rot2.identity(), Motion.static, 1)
    var at = Vec2(1, 1.001 + size) if roof else Vec2(-0.5, size)
    var e = w.add_body(Poly2.circle(Vec2(0, 0), size), at, Rot2.identity(), Motion.dynamic, 1)
    w.v[e.slot] = Vec2(v, 0)
    var deep: Real = 0
    for _ in range(60):
        w.step(DT)
        deep = max(deep, into(roof, Poly2.circle(w.position(e), size)))
    return (deep, w.position(e)[1])


def stands_still(seed: Int) raises -> Int:
    """A body flies into a random map of 6 x 6 m. The most ticks in a row, of
    40, in which it stands still though it has speed."""
    var dice = Dice(UInt64(seed + 1000000))
    var w = World[2](Vec2(0, -10) if dice.below(2) == 0 else Vec2(0, 0))
    var cell = [Real(0.1), Real(0.25), Real(0.5), Real(1)][dice.below(4)]
    var n = min(Int(Real(6) / cell), 40)
    var full = 3 + dice.below(6)
    var g = TileGrid2(Vec2(-Real(n) * cell * 0.5, -Real(n) * cell * 0.5), cell, n, n)
    var other = [Tile.one_way, Tile.slope_up_right, Tile.slope_up_left]
    for k in range(n * n):
        if dice.below(8) < full:
            var t = dice.below(10)
            g.kinds[k] = other[t - 6] if 5 < t < 9 else Tile.solid
    var ball = dice.below(3) == 0
    var hx = dice.next(0.05, 0.4)
    var hy = dice.next(0.05, 0.4)
    var reach = hx if ball else sqrt(hx * hx + hy * hy)
    var at = Vec2(dice.next(-1, 1), dice.next(-1, 1))
    var a = g.cell_of(at - reach)
    var b = g.cell_of(at + reach)
    for y in range(max(a[1], 0), min(b[1], n - 1) + 1):
        for x in range(max(a[0], 0), min(b[0], n - 1) + 1):
            g.set(x, y, Tile.empty)
    var e = w.add_body(Poly2.circle(Vec2(0, 0), hx) if ball else Poly2.box(hx, hy), at, Rot2.from_angle(dice.next(0, 6)), Motion.dynamic, 1)
    w.set_tiles(g^)
    var way = Vec2(dice.next(-1, 1), dice.next(-1, 1))
    w.v[e.slot] = way * 2 * Real(150) ** dice.next(0, 1)
    w.w[e.slot] = dice.next(-50, 50)
    var still = 0
    var most = 0
    for _ in range(40):
        var was = w.c[e.slot]
        w.step(DT)
        still = still + 1 if len2(w.c[e.slot] - was) < 1e-5 and len2(w.v[e.slot]) > 1 else 0
        most = max(most, still)
    return most


def corridor(wider: Real, speed: Real) raises -> Real:
    """The greatest speed of 24 boxes that are `wider` than the corridor."""
    var top: Real = 0
    for n in range(24):
        var g = TileGrid2(Vec2(-6, -2.5), 1, 14, 5)
        for k in range(14 * 5):
            g.kinds[k] = Tile.solid
        for x in range(11):
            g.set(x, 2, Tile.empty)
        var w = World[2](Vec2(0, 0))
        w.set_tiles(g^)
        var b = w.add_body(Poly2.box(0.3 + 0.01 * Real(n), (1 + wider) / 2), Vec2(-3, 0), Rot2.identity(), .dynamic)
        w.set_material(b, Material(friction=0))
        w.v[b.slot] = Vec2(speed, 0)
        for _ in range(200):
            w.step(DT)
            top = max(top, len2(w.v[b.slot]))
    return top


def main() raises:
    var s = Suite("tile_corners")

    # 1. every corner that four cells can make
    for deep in [Real(0.005), Real(-0.01)]:
        var all = Holds(0, 0, 0)
        for pattern in range(256):
            var r = around_point(pattern, deep)
            all.missing += r.missing
            all.ghosts += r.ghosts
            all.asked += r.asked
        var what = String(all.asked) + (" balls 5 mm deep" if deep > 0 else " balls 10 mm away") + " around every pattern of four cells: "
        s.eqi(all.missing, 0, what + "not held at the nearest point")
        s.eqi(all.ghosts, 0, what + "contacts where the ground goes on")

    # 2. pressed into random maps
    for part in range(3):
        var by = [Real(0.005), Real(0.02), Real(0.005)][part]
        var middle = Vec2(0, 0) if part < 2 else Vec2(1000.1, -700.3)
        var tried = 0
        var loose = 0
        var wrong = 0
        var worst: Real = 0
        for k in range(20000):
            var d = pressed(k if k > 1 else [206714, 36859][k], by, middle, Real(1) if part < 2 else Real(0.3))
            if d:
                tried += 1
                loose += Int(d.value() > 1e-4)
                wrong += Int(d.value() < -by * 1.02 - 0.0006)
                worst = min(worst, d.value())
        var what = String(tried) + " bodies pressed " + String(by * 1000) + " mm into random maps" + (": " if part < 2 else " of small cells 1 km away: ")
        s.eqi(loose, 0, what + "not held")
        s.eqi(wrong, 0, what + "contacts that are deeper, at most " + String(-worst * 1000) + " mm")

    # 3. over a roof, down a crest
    for roof in [True, False]:
        for ball in [True, False]:
            for size in [Real(0.1), Real(0.2), Real(0.4)]:
                for v in [Real(0), Real(0.1), Real(0.5)] if roof else [Real(0.5), Real(1), Real(2)]:
                    var a = passes(roof, ball, size, v, True)
                    var b = passes(roof, ball, size, v, False)
                    var what = String("a ball" if ball else "a box") + " of " + String(size) + " m at " + String(v) + " m/s " + ("over a roof" if roof else "down a crest")
                    s.check(a[0] < b[0] + 0.001, what + ": " + String(a[0] * 1000) + " mm deep, on a polygon " + String(b[0] * 1000))
                    if roof and v == 0:
                        s.check(a[1] > 0.999 + size, what + " stays on top: " + String(a[1]))
                    if ball:
                        var c = rolls(roof, size, v, True)
                        var d = rolls(roof, size, v, False)
                        s.check(c[0] < d[0] + 0.001, "World2, " + what + ": " + String(c[0] * 1000) + " mm deep, on a polygon " + String(d[0] * 1000))
                        if roof and v == 0:
                            s.check(c[1] > 0.999 + size, "World2, " + what + " stays on top: " + String(c[1]))

    # 4. random flights
    for seed in [830, 1307, 2934, 3517, 3706, 5379]:
        s.check(stands_still(seed) < 4, "flight " + String(seed) + " into a random map stands still for " + String(stands_still(seed)) + " ticks")
    var worst = 0
    for seed in range(500):
        worst = max(worst, stands_still(seed))
    s.check(worst < 4, "500 more stand still for at most " + String(worst) + " ticks")

    # 5. a corridor that is too narrow
    for wider in [Real(0), Real(0.008), Real(0.02), Real(0.06), Real(0.12)]:
        for speed in [Real(3), Real(12), Real(60)]:
            var top = corridor(wider, speed)
            s.check(top < speed * 1.01, String("24 boxes ", wider * 1000, " mm wider than a corridor of tiles, at ", speed, " m/s: the fastest gets ", top))
    s.finish()
