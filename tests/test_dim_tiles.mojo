# tier: integration
"""3D bodies on the tile map of a plane (ROADMAP 17.107, #322;
`MixedWorld._meet_map` in `physics2d/dim_mixed.mojo`, `physics2d/dim_tiles.mojo`).
dt = 1/60.

Seen from the side (gravity in the plane) a 3D body stands on the tiles with
its cross-section, as a 2D body does. Seen from above (gravity on the plane)
it lies on them as on a plate. Before, it fell through both.

  1. Side view: box, ball and boxes tilted by 5 to 60 degrees come to rest on a
     row of tiles as on one static 2D box of the same outline.
  2. Side view: box and ball slide over 20 seams and more at 1 to 40 m/s
     without friction, and keep their height and speed; so they do on one plate.
  3. Side view: walls, stairs, slopes, one-way tiles and `drop_through`: where
     a 2D body of the same cross-section goes in a `World[2]`. Balls that come
     slanting down on one-way tiles stay on them.
  4. Seen from above: on a seam, a corner of four cells, at the rim with the
     centre over it and beside it, on a one-way and a slope tile, over holes
     wider and narrower than the body.
  5. A full sheet of tiles gives the contact points of one plate of its
     outline: random boxes and balls in any pose.
  6. Flat boxes over random maps with holes and slopes are held at the corners
     of what of their face is over solid cells, straight up inside the sheet.
  7. Random shots at random maps: nothing goes through where no hole is as
     large as the body, nothing hangs in the air, also not in a hole that is
     narrower than it, and what flies through a large hole, or past the
     rim of one on a slant, is not touched. A box that fills a row without tiles stays in the plane.
  8. `set_tile` and `set_tiles` wake the 3D bodies on the changed cells and no
     others.
  9. Contact events and forces name the map as `-1 - plane`, as for 2D bodies.
 10. Cells of 0.05 and 50 m, a sheet of 1 mm, a board of 100 m on a
     checkerboard, 1 km from the origin, 0.001 to 1e6 kg, a body between the
     maps of two planes: finite, not sunk in, and the same hash twice.
 11. What changes: a sensor, `drop_through` at 60 m/s, a plane that slides
     along itself, a map that appears around a body, a ball that goes to and
     fro over a seam, 2000 fast boxes on one-way cells.
"""

from std.math import isfinite, sqrt
from geometry.trig import cos, sin
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3, cross, dot
from geometry.quat import Quat
from collision.contact_events import ContactPhase
from collision.collider_set import ShapeKind
from physics2d.shape2d import Poly2, Rot2, cross2, dot2, len2
from physics2d.dim_world import BodyId, Material, Shape3, World
from physics2d.motion import Motion
from physics2d.tile2d import Tile, TileGrid2
from physics2d.dim_mixed import DimChange, EntityId, MixedWorld, Plane3

comptime DT: Real = 1.0 / 60.0
comptime DEG: Real = 3.14159265358979 / 180.0
comptime SIDE = Vec3(0, -10, 0, 0)  # gravity on plane z = 0 seen from the side
comptime DOWN = Vec3(0, 0, -10, 0)  # and seen from above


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

    def turn(mut self) -> Quat:
        return Quat(self.next(-1, 1), self.next(-1, 1), self.next(-1, 1), self.next(-1, 1)).normalized()


def about(axis: Int, deg: Real) -> Quat:
    var h = deg * DEG * Real(0.5)
    var a = Vec3(0, 0, 0, 0)
    a[axis] = sin(h)
    return Quat(a[0], a[1], a[2], cos(h))


def filled(origin: Vec2, cell: Real, width: Int, height: Int, kind: Tile = Tile.solid) raises -> TileGrid2:
    var g = TileGrid2(origin, cell, width, height)
    for k in range(width * height):
        g.kinds[k] = kind
    return g^


def speed(v: Vec3) -> Real:
    return sqrt(dot(v, v))


# ----------------------------------------------------------------------
# 1, 2: a row of tiles seen from the side


@fieldwise_init
struct Rest(Copyable, ImplicitlyCopyable, Movable):
    var y: Real
    var asleep: Int  # the tick in which it fell asleep, -1 for never


def side_drop(shape: Shape3, q: Quat, cell: Real, tiles: Bool, ticks: Int) raises -> Rest:
    """The body falls on a floor from x = -8 to 8 with its top at y = 0."""
    var w = MixedWorld(SIDE)
    if tiles:
        w.w2s[0].set_tiles(filled(Vec2(-8, -cell), cell, Int(Real(16) / cell + 0.5), 1))
    else:
        _ = w.add_2d(Poly2.box(8, cell * 0.5), Vec2(0, -cell * 0.5), Rot2.identity(), Motion.static, 1)
    var e = w.add_3d(shape, Vec3(0.13, 1.1, 0, 0), q, Motion.dynamic, 1)
    var asleep = -1
    for k in range(ticks):
        w.step(DT)
        if asleep < 0 and w.is_sleeping(e):
            asleep = k
    return Rest(w.position3(e)[1], asleep)


def flat_drop(ball: Bool, deg: Real, cell: Real, ticks: Int) raises -> Int:
    """The tick in which a 2D body falls asleep on the same tiles."""
    var w = World[2](Vec2(0, -10))
    w.set_tiles(filled(Vec2(-8, -cell), cell, Int(Real(16) / cell + 0.5), 1))
    var shape = Poly2.circle(Vec2(0, 0), 0.5) if ball else Poly2.box(0.5, 0.5)
    var b = w.add_body(shape, Vec2(0.13, 1.1), Rot2.from_angle(deg * DEG), Motion.dynamic, 1)
    for k in range(ticks):
        w.step(DT)
        if w.is_sleeping(b):
            return k
    return -1


@fieldwise_init
struct Slide(Copyable, ImplicitlyCopyable, Movable):
    var up: Real  # farthest from its height at rest
    var slower: Real  # largest change of speed, as a part of it
    var way: Real


def side_slide(shape: Shape3, v: Real, cell: Real, tiles: Bool) raises -> Slide:
    var w = MixedWorld(SIDE)
    var n = Int(Real(64) / cell + 0.5)
    if tiles:
        var g = filled(Vec2(-4, -cell), cell, n, 1)
        g.friction = 0
        w.w2s[0].set_tiles(g^)
    else:
        var f = w.add_2d(Poly2.box(32, cell * 0.5), Vec2(28, -cell * 0.5), Rot2.identity(), Motion.static, 1)
        w.w2s[0].set_material(w.body(f), Material(friction=0))
    var high = shape.r if shape.kind == ShapeKind.sphere else shape.h[1]
    var e = w.add_3d(shape, Vec3(-3, high, 0, 0), Quat.identity(), Motion.dynamic, 1)
    w.w3.set_material(w.body(e), Material(friction=0))
    var i = w.body(e).slot
    for _ in range(30):
        w.step(DT)
    var rest = w.position3(e)[1]
    w.w3.v[i] = Vec3(v, 0, 0, 0)
    w.wake(e)
    var out = Slide(0, 0, 0)
    var from_x = w.position3(e)[0]
    for _ in range(min(600, Int(Real(50) / v / DT))):
        w.step(DT)
        out.up = max(out.up, abs(w.position3(e)[1] - rest))
        out.slower = max(out.slower, abs(speed(w.w3.v[i]) - v) / v)
    out.way = w.position3(e)[0] - from_x
    return out


# ----------------------------------------------------------------------
# 3: against a 2D body of the same section


def scene(kind: Int) raises -> TileGrid2:
    """0 a wall, 1 stairs, 2 a slope down, 3 one-way tiles, 4 a slope up."""
    var g = TileGrid2(Vec2(-10, -1), 1, 24, 12)
    for x in range(24):
        g.set(x, 0, Tile.solid)
    if kind == 0:
        for y in range(1, 5):
            g.set(14, y, Tile.solid)
    elif kind == 1:
        for s in range(5):
            for y in range(1, 6 - s):
                g.set(8 + 2 * s, y, Tile.solid)
                g.set(9 + 2 * s, y, Tile.solid)
    elif kind == 2 or kind == 4:
        for s in range(4):
            var x = 9 + s if kind == 2 else 12 + s
            var y = 4 - s if kind == 2 else 1 + s
            g.set(x, y, Tile.slope_up_left if kind == 2 else Tile.slope_up_right)
            for below in range(1, y):
                g.set(x, below, Tile.solid)
    else:
        for x in range(8, 13):
            g.set(x, 3, Tile.one_way)
    return g^


def beside_2d(
    kind: Int, ball: Bool, at: Vec2, v: Vec2, drop: Int = -1, ticks: Int = 120, deg: Real = 0, friction: Real = 0.6
) raises -> Tuple[Real, Real, Vec2]:
    """How far apart a 3D body and the 2D body of its cross-section are at
    most in `ticks` ticks, at the end, and where the 3D one is then. `drop`:
    the tick in which both are told to drop through one-way tiles. A box that
    tumbles is no measure: two 2D boxes that fall on the slope 0.01 mm from
    each other end 25 cm apart."""
    var w = MixedWorld(SIDE)
    w.w2s[0].set_tiles(scene(kind))
    var e = w.add_3d(Shape3.sphere(0.4) if ball else Shape3.box(0.4, 0.4, 0.4), Vec3(at[0], at[1], 0, 0), about(2, deg), Motion.dynamic, 1)
    w.w3.set_material(w.body(e), Material(friction=friction))
    var flat = World[2](Vec2(0, -10))
    flat.set_tiles(scene(kind))
    var b = flat.add_body(Poly2.circle(Vec2(0, 0), 0.4) if ball else Poly2.box(0.4, 0.4), at, Rot2.from_angle(deg * DEG), Motion.dynamic, 1)
    flat.set_material(b, Material(friction=friction))
    if ball:
        # the ball turns about the normal with its own inertia, 2/5 m r^2: the disc gets the same per mass
        flat.inv_i_body[b.slot] = flat.inv_m[b.slot] / (Real(0.4) * Real(0.16))
        flat.inv_i[b.slot] = flat.inv_i_body[b.slot]
        flat.inertia[b.slot] = Real(1) / flat.inv_i_body[b.slot]
    var i = w.body(e).slot
    w.w3.v[i] = Vec3(v[0], v[1], 0, 0)
    flat.v[b.slot] = v
    var most: Real = 0
    var d: Real = 0
    for k in range(ticks):
        if k == drop:
            w.w3.drop_through(w.body(e), 12)
            flat.drop_through(b, 12)
        w.step(DT)
        flat.step(DT)
        var p = w.position3(e)
        d = len2(Vec2(p[0], p[1]) - flat.c[b.slot])
        most = max(most, d)
    var p = w.position3(e)
    return (most, d, Vec2(p[0], p[1]))


def one_way_row(kind: Tile, tilt: Real, vz: Real) raises -> Tuple[Real, Real]:
    """Seen from the side, a long box that leans along the normal falls on a
    row of such cells, and flies along the normal at `vz`: how low its centre
    gets in half a second, and how low it is then."""
    var w = MixedWorld(SIDE)
    w.w2s[0].set_tiles(filled(Vec2(-10, -1), 1, 20, 1, kind))
    var e = w.add_3d(Shape3.box(0.3, 0.3, 2), Vec3(0.2, 0.3 / cos(tilt) + 0.05, 0, 0), Quat.from_axis_angle(Vec3(1, 0, 0, 0), tilt), Motion.dynamic, 1)
    w.w3.v[w.body(e).slot] = Vec3(0, -1, vz, 0)
    var low: Real = 9
    for _ in range(30):
        w.step(DT)
        low = min(low, w.position3(e)[1])
    return (low, w.position3(e)[1])


def slants_through(mut dice: Dice) raises -> Bool:
    """Seen from the side, a ball comes slanting down at up to 60 m/s on a row
    of one-way cells: does it get through?"""
    var w = MixedWorld(SIDE)
    var cell = [Real(0.1), Real(0.25), Real(0.5), Real(1)][dice.below(4)]
    var g = filled(Vec2(-10, -cell), cell, Int(Real(80) / cell), 1, Tile.one_way)
    g.friction = 0
    w.w2s[0].set_tiles(g^)
    var r = dice.next(0.05, 0.4)
    var e = w.add_3d(Shape3.sphere(r), Vec3(dice.next(-1, 1), r + dice.next(0.01, 1), 0, 0), Quat.identity(), Motion.dynamic, 1)
    w.w3.v[w.body(e).slot] = Vec3(exp_between(dice, 2, 60), -exp_between(dice, 2, 60), 0, 0)
    run(w, 40)
    return w.position3(e)[1] < 0


def past_wall(cell: Real, ball: Bool, fast: Real, turn: Real) raises -> Bool:
    """A body flies in the plane at a wall of 80 m that is one cell thick: does
    it get through?"""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    var n = Int(Real(40) / cell + 0.5)
    w.w2s[0].set_tiles(filled(Vec2(2, -40), cell, 1, 2 * n))
    var e = w.add_3d(Shape3.sphere(0.3) if ball else Shape3.box(0.3, 0.2, 0.4), Vec3(-1, 0.1, 0.05, 0), about(2, turn), Motion.dynamic, 1)
    w.w3.v[w.body(e).slot] = Vec3(fast, 0, 0, 0)
    var mid = 2 + cell * 0.5
    var was = w.position3(e)
    for _ in range(60):
        w.step(DT)
        var p = w.position3(e)
        if p[0] > mid:
            return abs(was[1] + (p[1] - was[1]) * (mid - was[0]) / (p[0] - was[0])) < 40
        was = p
    return False


def drops_fast(fast: Real, drop: Bool) raises -> Real:
    """Seen from the side, a crate falls fast at a row of one-way cells, and is
    told to drop through it or not: how low it is 30 ticks later."""
    var w = MixedWorld(SIDE)
    w.w2s[0].set_tiles(filled(Vec2(-3, -0.5), 0.5, 12, 1, Tile.one_way))
    var e = w.add_3d(Shape3.box(0.4, 0.4, 0.4), Vec3(0.2, 1, 0, 0), Quat.identity(), Motion.dynamic, 1)
    w.w3.v[w.body(e).slot] = Vec3(0, -fast, 0, 0)
    if drop:
        w.w3.drop_through(w.body(e), 12)
    run(w, 30)
    return w.position3(e)[1]


def falls_flat(tiles: Bool, lean: Real, fast: Real, c: Real, gap: Int) raises -> Real:
    """Seen from the side: a plank goes through the plane, stands on the floor
    there and turns, so that its upper part comes down on a wall that begins
    `gap` metres above the floor. How far in front of the plane its top stays."""
    var w = MixedWorld(SIDE)
    if tiles:
        var g = TileGrid2(Vec2(-5, -1), 1, 10, 8)
        for x in range(10):
            g.set(x, 0, Tile.solid)
            for y in range(1 + gap, 8):
                g.set(x, y, Tile.solid)
        w.w2s[0].set_tiles(g^)
    else:
        _ = w.add_2d(Poly2.box(5, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static, 1)
        _ = w.add_2d(Poly2.box(5, 3.5 - Real(gap) * 0.5), Vec2(0, 3.5 + Real(gap) * 0.5), Rot2.identity(), Motion.static, 1)
    var up = Vec3(0, cos(lean * DEG), sin(lean * DEG), 0)
    var e = w.add_3d(Shape3.box(0.2, 1.5, 0.05), Vec3(0.1, 0.05 / sin(lean * DEG), 0, 0) + up * c, about(0, lean), Motion.dynamic, 1)
    var i = w.body(e).slot
    w.w3.w[i] = Vec3(-fast, 0, 0, 0)
    w.w3.v[i] = cross(w.w3.w[i], up * c)
    var low: Real = 9
    for _ in range(40):
        w.step(DT)
        low = min(low, w.position3(e)[2] + w.w3.q[i].rotate(Vec3(0, 1.5, 0, 0))[2])
    return low


# ----------------------------------------------------------------------
# 4: seen from above


@fieldwise_init
struct Lies(Copyable, ImplicitlyCopyable, Movable):
    var z: Real
    var asleep: Bool
    var tilt: Real  # how far its own z axis is from the normal (1 - cosine)
    var moved: Real  # in the plane


def above_drop(var g: TileGrid2, shape: Shape3, at: Vec2, q: Quat = Quat.identity(), ticks: Int = 180) raises -> Lies:
    var w = MixedWorld(DOWN)
    w.w2s[0].set_tiles(g^)
    var e = w.add_3d(shape, Vec3(at[0], at[1], 0.8, 0), q, Motion.dynamic, 1)
    for _ in range(ticks):
        w.step(DT)
    var p = w.position3(e)
    var up = w.w3.q[w.body(e).slot].rotate(Vec3(0, 0, 1, 0))
    return Lies(p[2], w.is_sleeping(e), Real(1) - abs(up[2]), len2(Vec2(p[0], p[1]) - at))


def with_hole(cell: Real, wide: Int) raises -> TileGrid2:
    """A sheet of 9 x 9 cells about the origin, without the wide x wide in the
    middle."""
    var g = filled(Vec2(-4.5 * cell, -4.5 * cell), cell, 9, 9)
    var lo = (9 - wide) // 2
    for y in range(lo, lo + wide):
        for x in range(lo, lo + wide):
            g.set(x, y, Tile.empty)
    return g^


def held_rows(var g: TileGrid2, shape: Shape3, at: Vec2, z: Real, q: Quat = Quat.identity()) raises -> Tuple[Int, Int]:
    """At how many points the map holds a body at rest there, and the first
    one's cell."""
    var w = MixedWorld(DOWN)
    w.w2s[0].set_tiles(g^)
    _ = w.add_3d(shape, Vec3(at[0], at[1], z, 0), q, Motion.dynamic, 1)
    w.step(DT)
    return (len(w.faces), w.faces[0].cell if len(w.faces) > 0 else -1)


def on_grid_lines(mut dice: Dice, k: Int) raises -> Int:
    """A box as wide as two cells lies half over the rim, its sides on grid
    lines, or a rounding error beside them. How many points hold it?"""
    var cell = [Real(0.3), Real(0.7), Real(0.1), Real(0.9)][k % 4]
    var wide = 3 + dice.below(30)
    var origin = Vec2(dice.next(-40, 40), dice.next(-40, 40))
    var x = origin[0] + Real(1 + dice.below(wide - 1)) * cell + Real(dice.below(3) - 1) * 2e-6
    return held_rows(filled(origin, cell, wide, 4), Shape3.box(cell, cell, 0.2), Vec2(x, origin[1] + Real(4) * cell), 0.2)[0]


def through_one_way(fast: Real, pull: Real, ticks: Int) raises -> Real:
    """A flat box flies along the normal at a sheet of one-way cells. How much
    slower is it so many ticks later?"""
    var w = MixedWorld(Vec3(0, 0, pull, 0))
    w.w2s[0].set_tiles(filled(Vec2(-3, -3), 1, 6, 6, Tile.one_way))
    var e = w.add_3d(Shape3.box(0.5, 0.4, 0.1), Vec3(0.2, 0.1, 1.7, 0), about(0, 5), Motion.dynamic, 1)
    var i = w.body(e).slot
    w.w3.v[i] = Vec3(0, 0, -fast, 0)
    run(w, ticks)
    return fast + w.w3.v[i][2]


def slides_far(fast: Real) raises -> Tuple[Real, Real]:
    """A crate lies on a sheet with every third column missing and flies over
    it, without friction: how far it gets in half a second, and how far off the
    sheet it is at most."""
    var w = MixedWorld(DOWN)
    var g = filled(Vec2(-3, -3), 0.25, 400, 24)
    for x in range(8, 400, 3):
        for y in range(24):
            g.set(x, y, Tile.empty)
    g.friction = 0
    w.w2s[0].set_tiles(g^)
    var e = w.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(-2, 0.1, 0.5, 0), Quat.identity(), Motion.dynamic, 1)
    w.w3.set_material(w.body(e), Material(friction=0))
    run(w, 10)
    var from_ = w.position3(e)
    w.w3.v[w.body(e).slot] = Vec3(fast, 0, 0, 0)
    var off: Real = 0
    for _ in range(30):
        w.step(DT)
        off = max(off, abs(w.position3(e)[2] - from_[2]))
    return (w.position3(e)[0] - from_[0], off)


# ----------------------------------------------------------------------
# 5, 6: the contact points


@fieldwise_init
struct Point(Copyable, ImplicitlyCopyable, Movable):
    var r: Vec3
    var normal: Vec3
    var sep: Real
    var soon: Real  # at the end of the tick, if nothing held it


def held_at(w: MixedWorld, v: Vec3, spin: Vec3) -> List[Point]:
    """The points at which the only 3D body is held; it came with `v` and
    `spin`."""
    var out = List[Point]()
    for k in range(len(w.faces)):
        ref f = w.faces[k]
        out.append(Point(f.r, f.normal, f.sep, f.sep + dot(v + cross(spin, f.r), f.normal) * DT))
    return out^


def unmatched(a: List[Point], b: List[Point], within: Real) -> Int:
    """Points of `a` that have no equal in `b`, of those that the body can
    reach in the tick."""
    var n = 0
    for k in range(len(a)):
        var found = min(a[k].sep, a[k].soon) > 0.005
        for m in range(len(b)):
            var dr = a[k].r - b[m].r
            var dn = a[k].normal - b[m].normal
            if dot(dr, dr) < within * within and dot(dn, dn) < within * within and abs(a[k].sep - b[m].sep) < within:
                found = True
                break
        n += 0 if found else 1
    return n


def some_body(mut dice: Dice, k: Int) -> Shape3:
    if k % 3 == 2:
        return Shape3.sphere(dice.next(0.1, 1.5))
    return Shape3.box(dice.next(0.05, 1.5), dice.next(0.05, 1.5), dice.next(0.02, 0.8))


def sheet_as_plate(mut dice: Dice, k: Int) raises -> Tuple[Int, Int]:
    """One body over a sheet of tiles and over one plate of its outline:
    contact points of the one that the other has not, and how many there are."""
    var cell = [Real(0.25), Real(0.4), Real(1)][k % 3]
    var nx = 2 + dice.below(6)
    var ny = 1 + dice.below(6)
    var half = Vec2(Real(nx), Real(ny)) * (cell * Real(0.5))
    var shape = some_body(dice, k)
    var q = dice.turn() if k % 2 == 0 else about(k // 2 % 3, dice.next(-20, 20)) * about(2, dice.next(0, 360))
    var at = Vec2(dice.next(-1.3, 1.3) * half[0], dice.next(-1.3, 1.3) * half[1])
    # so high that its lowest point is from 1 cm in the sheet to 3 cm above it
    var low: Real = shape.r
    if shape.kind != ShapeKind.sphere:
        low = 0
        for a in range(3):
            var e = Vec3(0, 0, 0, 0)
            e[a] = shape.h[a]
            low += abs(q.rotate(e)[2])
    var z = low + dice.next(-0.01, 0.03)
    var v = Vec3(dice.next(-3, 3), dice.next(-3, 3), dice.next(-3, 0), 0)
    var spin = Vec3(dice.next(-2, 2), dice.next(-2, 2), dice.next(-2, 2), 0)
    var a = MixedWorld(DOWN)
    a.w2s[0].set_tiles(filled(-half, cell, nx, ny))
    var b = MixedWorld(DOWN)
    _ = b.add_2d(Poly2.box(half[0], half[1]), Vec2(0, 0), Rot2.identity(), Motion.static, 1)
    for on_tiles in [True, False]:
        ref w = a if on_tiles else b
        var e = w.add_3d(shape, Vec3(at[0], at[1], z, 0), q, Motion.dynamic, 1)
        w.w3.v[w.body(e).slot] = v
        w.w3.w[w.body(e).slot] = spin
        w.step(DT)
    var pa = held_at(a, v, spin)
    var pb = held_at(b, v, spin)
    return (unmatched(pa, pb, 1e-3) + unmatched(pb, pa, 1e-3), len(pb))


def some_map(mut dice: Dice, cell: Real, n: Int, full: Int) raises -> TileGrid2:
    """A map of n x n cells about the origin, `full` of 8 filled: solid, one-way
    and slopes."""
    var half = Real(n) * cell * Real(0.5)
    var g = TileGrid2(Vec2(-half, -half), cell, n, n)
    for k in range(n * n):
        if dice.below(8) < full:
            var t = dice.below(10)
            g.kinds[k] = Tile.solid if t < 6 else (Tile.one_way if t == 6 else (Tile.slope_up_right if t == 7 else Tile.slope_up_left)) if t < 9 else Tile.solid
    return g^


def in_solid(g: TileGrid2, p: Vec2) -> Bool:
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


def held_as_far(mut dice: Dice, k: Int) raises -> Tuple[Real, Int, Int]:
    """A flat box over a random map. In 16 directions: how much farther than
    its contact points what of its face is over solid cells reaches (sampled
    every 1/80 of it). Then the points that are not held straight up, and
    how many points there are."""
    var cell = [Real(0.3), Real(0.5), Real(1)][k % 3]
    var g = some_map(dice, cell, 8, 3 + k % 5)
    var hx = dice.next(0.2, 1.2)
    var hy = dice.next(0.2, 1.2)
    var turn = dice.next(0, 360)
    var at = Vec2(dice.next(-0.8, 0.8), dice.next(-0.8, 0.8))
    var w = MixedWorld(DOWN)
    w.w2s[0].set_tiles(g.copy())
    _ = w.add_3d(Shape3.box(hx, hy, 0.2), Vec3(at[0], at[1], 0.2, 0), about(2, turn), Motion.dynamic, 1)
    w.step(DT)
    var pts = held_at(w, Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0))
    var u = Vec2(cos(turn * DEG), sin(turn * DEG))
    var v = Vec2(-u[1], u[0])
    var far = List[Real](length=16, fill=-1e9)
    for a in range(81):
        for b in range(81):
            var off = u * (hx * (Real(a) / 40 - 1)) + v * (hy * (Real(b) / 40 - 1))
            if in_solid(g, at + off):
                for d in range(16):
                    far[d] = max(far[d], off[0] * cos(Real(d) * 22.5 * DEG) + off[1] * sin(Real(d) * 22.5 * DEG))
    var short: Real = 0
    var slanted = 0
    for d in range(16):
        var got: Real = -1e9
        for m in range(len(pts)):
            got = max(got, pts[m].r[0] * cos(Real(d) * 22.5 * DEG) + pts[m].r[1] * sin(Real(d) * 22.5 * DEG))
        if far[d] > -1e8:
            short = max(short, far[d] - got)
    for m in range(len(pts)):
        slanted += 1 if pts[m].normal[2] < 0.9999 else 0
    return (short, slanted, len(pts))


# ----------------------------------------------------------------------
# 7: shots


@fieldwise_init
struct Shot(Copyable, ImplicitlyCopyable, Movable):
    var past: Bool
    var held: Int  # ticks in a row in which it stood still and had speed
    var bad: Bool


def shot(mut dice: Dice, k: Int) raises -> Shot:
    """A body shot at a map of which no hole is as large as the body, on a
    plane of any orientation, with gravity on it, in it or none."""
    var pl = Plane3.make(Vec3(dice.next(-3, 3), dice.next(-3, 3), dice.next(-3, 3), 0), dice.turn())
    var pull = [pl.n * Real(-10), pl.v * Real(-10), Vec3(0, 0, 0, 0)][k % 3]
    var w = MixedWorld(pull)
    var on = w.add_plane(pl)
    var cell: Real = 0.25
    var n = 24
    var g = filled(Vec2(-3, -3), cell, n, n)
    # single cells are missing, no two of them next to each other
    for y in range(1, n, 2):
        for x in range(1, n, 2):
            if dice.below(3) == 0:
                g.set(x, y, [Tile.empty, Tile.slope_up_left, Tile.slope_up_right][dice.below(3)])
    w.w2s[on].set_tiles(g^)
    var shape = Shape3.sphere(dice.next(0.3, 0.6)) if k % 4 == 0 else Shape3.box(dice.next(0.2, 0.6), dice.next(0.2, 0.6), dice.next(0.2, 0.6))
    var side: Real = 1 if k & 1 == 0 else -1
    var fast = exp_between(dice, 5, 2000)
    var hit = Vec2(dice.next(-1.5, 1.5), dice.next(-1.5, 1.5))
    var a = Vec3(dice.next(-1, 1), dice.next(-1, 1), side * dice.next(0.5, 1), 0)
    var l = speed(a)
    var way = pl.dir_from_plane(a[0], a[1], a[2]) * (Real(1) / l)
    var from_ = pl.from_plane(hit[0], hit[1], 0) + way * dice.next(1.2, 3)
    var e = w.add_3d(shape, from_, dice.turn(), Motion.dynamic, 1)
    var i = w.body(e).slot
    w.w3.v[i] = way * -fast
    w.w3.w[i] = Vec3(dice.next(-9, 9), dice.next(-9, 9), dice.next(-9, 9), 0)
    var out = Shot(False, 0, False)
    var now = 0
    for _ in range(40):
        var before = w.position3(e)
        w.step(DT)
        var p = w.position3(e)
        if not isfinite(p[0] + p[1] + p[2]):
            out.bad = True
            break
        var pc = pl.to_plane(p)
        if pc[2] * side < 0 and max(abs(pc[0]), abs(pc[1])) < 2.4:
            out.past = True
        now = now + 1 if speed(p - before) < 1e-5 and speed(w.w3.v[i]) > 1 else 0
        out.held = max(out.held, now)
        if max(abs(pc[0]), abs(pc[1])) > 2.4:
            break
    return out


def exp_between(mut dice: Dice, lo: Real, hi: Real) -> Real:
    var f = dice.next(0, 1)
    return lo * (hi / lo) ** f


def through_hole(mut dice: Dice, k: Int) raises -> Real:
    """A body flies through a hole of 3 x 3 cells that is wider than it: how
    far its way is from a straight line with a constant speed."""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    var cell: Real = 1
    w.w2s[0].set_tiles(with_hole(cell, 3))
    var shape = Shape3.sphere(0.5) if k & 1 == 0 else Shape3.box(0.4, 0.3, 0.5)
    var fast = exp_between(dice, 2, 2000)
    var at = Vec2(dice.next(-0.4, 0.4), dice.next(-0.4, 0.4))
    var from_ = Vec3(at[0], at[1], dice.next(1.5, 2.5), 0)
    var e = w.add_3d(shape, from_, dice.turn(), Motion.dynamic, 1)
    var i = w.body(e).slot
    var v = Vec3(dice.next(-0.1, 0.1), dice.next(-0.1, 0.1), -1, 0) * fast
    w.w3.v[i] = v
    var off: Real = 0
    for t in range(1, 200):
        w.step(DT)
        var p = w.position3(e)
        off = max(off, speed(p - from_ - v * (Real(t) * DT)) / max(Real(1), speed(p)))
        if p[2] < -3:
            return off
    return 1


def through_slanted(mut dice: Dice) raises -> Real:
    """A ball flies at a slant through a hole of 3 x 3 cells that is little
    wider than it, 3 cm and more past the rims, and begins with its centre
    over the hole: how far its way is from a straight line."""
    var r = dice.next(0.2, 0.6)
    var half = dice.next(1.15, 1.7) * r
    var up = r + dice.next(0.1, 0.6)
    var p: Vec2
    var slant: Vec2
    while True:
        p = Vec2(dice.next(-half, half), dice.next(-half, half))
        slant = Vec2(dice.next(-0.8, 0.8), dice.next(-0.8, 0.8))
        var free = True
        for a in range(2):
            free = free and (half - abs(p[a])) / sqrt(1 + slant[a] * slant[a]) > r + 0.03 and abs(p[a] + slant[a] * up) < half
        if free:
            break
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    w.w2s[0].set_tiles(with_hole(half / 1.5, 3))
    var from_ = Vec3(p[0] + slant[0] * up, p[1] + slant[1] * up, up, 0)
    var v = Vec3(-slant[0], -slant[1], -1, 0) * exp_between(dice, 150, 2000)
    var e = w.add_3d(Shape3.sphere(r), from_, Quat.identity(), Motion.dynamic, 1)
    w.w3.v[w.body(e).slot] = v
    var off: Real = 0
    for t in range(1, 10):
        w.step(DT)
        var q = w.position3(e)
        off = max(off, speed(q - from_ - v * (Real(t) * DT)) / max(Real(1), speed(q)))
    return off


def over_small_hole(mut dice: Dice, row: Bool, pull: Real) raises -> Int:
    """A spinning box starts in a hole of the map, or a missing row of cells,
    that is narrower than it. For how many ticks in a row does it stand still
    while it has a speed?"""
    var w = MixedWorld(Vec3(0, 0, pull, 0))
    var cell = dice.next(0.1, 0.35)
    var g = filled(Vec2(-10.5 * cell, -10.5 * cell), cell, 21, 21)
    for y in range(21 if row else 0):
        g.set(10, y, Tile.empty)
    g.set(10, 10, Tile.empty)
    w.w2s[0].set_tiles(g^)
    var shape = Shape3.box(dice.next(0.3, 0.6), dice.next(0.3, 0.6), dice.next(0.3, 0.6))
    var at = Vec3(dice.next(-0.3, 0.3) * cell, dice.next(-0.3, 0.3) * cell, dice.next(0.02, 0.4), 0)
    var e = w.add_3d(shape, at, dice.turn(), Motion.dynamic, 1)
    var i = w.body(e).slot
    w.w3.v[i] = Vec3(dice.next(-2, 2), dice.next(-2, 2), -dice.next(2, 40), 0)
    var axis = dice.turn()
    w.w3.w[i] = Vec3(axis.x, axis.y, axis.z, 0) * dice.next(0, 200)
    var most = 0
    var now = 0
    for _ in range(40):
        var before = w.position3(e)
        w.step(DT)
        now = now + 1 if speed(w.position3(e) - before) < 1e-5 and speed(w.w3.v[i]) > 1 else 0
        most = max(most, now)
    return most


def in_corridor(n: Int, over: Real, fast: Real) raises -> Tuple[Real, Real]:
    """A box slides in the plane, without gravity or friction, through a row
    without tiles to its end. It is `over` wider than the row on each side. How
    far does it leave the plane, and what is its top speed over the first?"""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    var g = filled(Vec2(-6, -2.5), 1, 14, 5)
    for x in range(11):
        g.set(x, 2, Tile.empty)
    w.w2s[0].set_tiles(g^)
    var thick = 0.2 + 0.05 * Real(n % 7)
    var up = 0.1 * thick * Real(n % 5 - 2)
    var e = w.add_3d(Shape3.box(0.3 + 0.01 * Real(n), 0.5 + over, thick), Vec3(-3, 0, up, 0), Quat.identity(), Motion.dynamic, 1)
    var i = w.body(e).slot
    w.w3.set_material(w.body(e), Material(friction=0))
    w.w3.v[i] = Vec3(fast, 0, 0, 0)
    var off: Real = 0
    var top: Real = 0
    for _ in range(200):
        w.step(DT)
        off = max(off, abs(w.position3(e)[2] - up))
        top = max(top, sqrt(dot(w.w3.v[i], w.w3.v[i])))
    return (off, top / fast)


def plank_in_hole(cell: Real, deg: Real, shift: Real) raises -> Tuple[Real, Bool]:
    """A plank through a hole of 1 x 1 m: one rim holds it from below, the
    opposite one from above. How far is it at most from where the same plank is
    in a hole between four plates, and do both sleep in the end?"""
    var wide = Int(Real(1) / cell + 0.5)
    var n = 8 * wide + wide
    var half = Real(n) * cell * Real(0.5)
    var g = filled(Vec2(-half, -half), cell, n, n)
    for y in range(4 * wide, 5 * wide):
        for x in range(4 * wide, 5 * wide):
            g.set(x, y, Tile.empty)
    var a = MixedWorld(DOWN)
    a.w2s[0].set_tiles(g^)
    var b = MixedWorld(DOWN)
    var m = (half - 0.5) * Real(0.5)
    for side in [Real(-1), Real(1)]:
        _ = b.add_2d(Poly2.box(m, half), Vec2(side * (0.5 + m), 0), Rot2.identity(), Motion.static, 1)
        _ = b.add_2d(Poly2.box(0.5, m), Vec2(0, side * (0.5 + m)), Rot2.identity(), Motion.static, 1)
    # its two long sides touch the two rims, to within 2 mm
    var t = deg * DEG
    var shape = Shape3.box(2.5, 0.3, 0.5 * sin(t) - 0.002)
    var at = Vec3(cos(t) * shift, 0.013, -sin(t) * shift, 0)
    var ea = a.add_3d(shape, at, about(1, deg), Motion.dynamic, 1)
    var eb = b.add_3d(shape, at, about(1, deg), Motion.dynamic, 1)
    var most: Real = 0
    for _ in range(180):
        a.step(DT)
        b.step(DT)
        most = max(most, speed(a.position3(ea) - b.position3(eb)))
    return (most, a.is_sleeping(ea) and b.is_sleeping(eb))


def rammed(cell: Real, pull: Real, x: Real, z: Real, push: Real, down: Real, turn: Real) raises -> Bool:
    """A block pushes a small box over the rim of a wall of tiles, while the
    box goes through the plane: does the box get into the wall?"""
    var w = MixedWorld(Vec3(0, 0, pull, 0))
    w.w2s[0].set_tiles(filled(Vec2(0, -5), cell, Int(Real(2) / cell + 0.5), Int(Real(10) / cell + 0.5)))
    var box = w.add_3d(Shape3.box(0.1, 0.1, 0.1), Vec3(x, 0.013, z, 0), about(1, turn), Motion.dynamic, 1)
    var half = Real(0.1) * (cos(turn * DEG) + abs(sin(turn * DEG)))
    var block = w.add_3d(Shape3.box(0.1, 3, 3), Vec3(x - half - 0.1, 0, 0, 0), Quat.identity(), Motion.kinematic, 1)
    w.w3.set_material(w.body(box), Material(friction=0))
    w.w3.set_material(w.body(block), Material(friction=0))
    var i = w.body(box).slot
    w.w3.v[w.body(block).slot] = Vec3(push, 0, 0, 0)
    w.w3.v[i] = Vec3(push, 0, -down if z > 0 else down, 0)
    var was = Vec3(x, 0, z, 0)
    for _ in range(12):
        w.step(DT)
        var c = w.w3.c[i]
        if c[0] > 0 and abs(c[2]) < 0.05:
            return True
        if was[2] * c[2] < 0 and (was + (c - was) * (was[2] / (was[2] - c[2])))[0] > 0:
            return True
        was = c
    return False


# ----------------------------------------------------------------------
# 8, 9


def run(mut w: MixedWorld, ticks: Int):
    for _ in range(ticks):
        w.step(DT)


def crates_asleep(gravity: Vec3) raises -> Tuple[MixedWorld, EntityId, EntityId, EntityId]:
    """Three crates asleep on 12 cells in a row, seen from above or from the
    side: on the cells 1 and 2, on top of that one, and on the cells 8 and 9."""
    var w = MixedWorld(gravity)
    var above = gravity[2] != 0
    w.w2s[0].set_tiles(filled(Vec2(-6, -1), 1, 12, 2 if above else 1))
    var crate = Shape3.box(0.5, 0.5, 0.5)
    var up = Vec3(0, 0, 1, 0) if above else Vec3(0, 1, 0, 0)
    var a = w.add_3d(crate, Vec3(-4, 0, 0, 0) + up * Real(0.501), Quat.identity(), Motion.dynamic, 1)
    var top = w.add_3d(crate, Vec3(-4, 0, 0, 0) + up * Real(1.502), Quat.identity(), Motion.dynamic, 1)
    var b = w.add_3d(crate, Vec3(3, 0, 0, 0) + up * Real(0.501), Quat.identity(), Motion.dynamic, 1)
    run(w, 120)
    return (w^, a, top, b)


def woken_by(gravity: Vec3, what: Int) raises -> Tuple[Bool, Bool, Bool, Real]:
    """Is each of the three crates awake after a step, when they slept before
    and `what` was done; and how far the first has gone 40 steps later."""
    var t = crates_asleep(gravity)
    ref w = t[0]
    var a = t[1]
    var top = t[2]
    var b = t[3]
    if not (w.is_sleeping(a) and w.is_sleeping(top) and w.is_sleeping(b)):
        raise Error("the crates do not sleep")
    var rows = 2 if gravity[2] != 0 else 1
    if what == 0:  # what is under the first is taken away
        for y in range(rows):
            w.w2s[0].set_tile(1, y, Tile.empty)
            w.w2s[0].set_tile(2, y, Tile.empty)
    elif what == 1:  # a cell between them
        w.w2s[0].set_tile(5, 0, Tile.empty)
    elif what == 2:  # nothing new
        w.w2s[0].set_tile(1, 0, Tile.solid)
    elif what == 3:  # another map
        w.w2s[0].set_tiles(filled(Vec2(0, -1), 1, 6, rows))
    elif what == 4:  # the plane goes 2 m down, and turns about its normal
        _ = w.move_plane(0, Plane3.make(Vec3(0, 0, -2, 0), about(2, 90)))
    var from_ = w.position3(a)
    w.step(DT)
    var out = (not w.is_sleeping(a), not w.is_sleeping(top), not w.is_sleeping(b))
    run(w, 40)
    return (out[0], out[1], out[2], speed(w.position3(a) - from_))


def log_of(gravity: Vec3, plane: Int) raises -> Tuple[Int, Int, Int, Real, Real, Bool]:
    """Events of a crate that falls on the tile map of `plane`, sleeps on it
    and falls on when it is gone: how many began with the map and with
    something else, how many ended, the force on the crate in its sleep as a
    part of its weight, the largest error of a normal, and whether the map was
    named in its sleep."""
    var w = MixedWorld(gravity)
    var pl = Plane3.xy(0)
    if plane > 0:
        pl = Plane3.make(Vec3(0.3, -0.2, 0.1, 0), Quat.identity())
        _ = w.add_plane(pl)
    w.w2s[plane].set_tiles(filled(Vec2(-3, -1), 1, 6, 2 if gravity[2] != 0 else 1))
    w.events_on = True
    var up = gravity * (Real(-0.1))
    var e = w.add_3d(Shape3.box(0.5, 0.5, 0.5), pl.origin + up, Quat.identity(), Motion.dynamic, 1)
    var began = 0
    var other = 0
    var ended = 0
    var off: Real = 0
    var force: Real = 0
    var named = False
    for k in range(200):
        if k == 150:
            named = False
            for t in w.contacts_of(e):
                named = named or t.b == -1 - plane
            force = dot(w.net_contact_force(e), up) / 10
            w.w2s[plane].set_tiles(TileGrid2(Vec2(0, 0), 1, 1, 1))
        w.step(DT)
        for ev in w.events:
            if ev.a != -1 - plane or ev.b != e.index:
                other += 1
            elif ev.kind == ContactPhase.began:
                began += 1
                off = max(off, speed(ev.normal - up))
            elif ev.kind == ContactPhase.ended:
                ended += 1
    return (began, other, ended, force, off, named)


# ----------------------------------------------------------------------
# 10


@fieldwise_init
struct Held(Copyable, ImplicitlyCopyable, Movable):
    var low: Real  # of its lowest corner below the plane, at most from the second half on
    var fast: Real  # its speed at the end
    var hash: UInt64
    var points: Int


def held_on(var g: TileGrid2, shape: Shape3, at: Vec2, density: Real, ticks: Int = 180) raises -> Held:
    """A body lies down on the map from 1 cm above it, seen from above."""
    var w = MixedWorld(DOWN)
    w.w2s[0].set_tiles(g^)
    var h = shape.r if shape.kind == ShapeKind.sphere else shape.h[2]
    var e = w.add_3d(shape, Vec3(at[0], at[1], h + Real(0.01), 0), Quat.identity(), Motion.dynamic, density)
    var low: Real = 0
    var points = 0
    for k in range(ticks):
        w.step(DT)
        points = max(points, len(w.faces))
        if k >= ticks // 2:
            var p = w.position3(e)
            if not isfinite(p[2]):
                return Held(1e9, 1e9, 0, 0)
            low = max(low, h - p[2])
    return Held(low, speed(w.w3.v[w.body(e).slot]), w.hash(), points)


def checkerboard(cell: Real, n: Int) raises -> TileGrid2:
    var half = cell * Real(n) * Real(0.5)
    var g = TileGrid2(Vec2(-half, -half), cell, n, n)
    for y in range(n):
        for x in range(y & 1, n, 2):
            g.set(x, y, Tile.solid)
    return g^


def in_corner() raises -> Tuple[Real, Real, Bool]:
    """A crate slides over the map of one plane into that of another, at right
    angles to it: how far it is from the place in the corner."""
    var w = MixedWorld(Vec3(5, 0, -8.7, 0))
    w.w2s[0].set_tiles(filled(Vec2(-6, -6), 0.5, 24, 24))
    var wall = w.add_plane(Plane3.from_view(Vec3(2, 0, 0, 0), Vec3(0, 1, 0, 0), Vec3(0, 0, 1, 0)))
    w.w2s[wall].set_tiles(filled(Vec2(-6, -6), 0.5, 24, 24))
    var e = w.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(-1, 0.1, 0.51, 0), Quat.identity(), Motion.dynamic, 1)
    w.w3.set_material(w.body(e), Material(friction=0))
    run(w, 240)
    var p = w.position3(e)
    return (p[0], p[2], w.is_sleeping(e))


# ----------------------------------------------------------------------


# ----------------------------------------------------------------------
# 11


def sensor_falls() raises -> Real:
    """How low a 3D sensor is a second after it was let go over the tiles."""
    var w = MixedWorld(DOWN)
    w.w2s[0].set_tiles(filled(Vec2(-3, -3), 1, 6, 6))
    var e = w.add_3d(Shape3.box(0.4, 0.4, 0.4), Vec3(0.2, 0.1, 1, 0), Quat.identity(), Motion.dynamic, 1)
    w.w3.set_sensor(w.body(e), True)
    run(w, 60)
    return w.position3(e)[2]


def drops_free(fast: Real, turned: Bool) raises -> Real:
    """Seen from the side, a small crate that comes at `fast` is to drop
    through a row of one-way cells: where it is 6 ticks later."""
    var w = MixedWorld(SIDE)
    w.w2s[0].set_tiles(filled(Vec2(-3, -0.5), 0.5, 12, 1, Tile.one_way))
    var e = w.add_3d(Shape3.box(0.1, 0.1, 0.1), Vec3(0.2, 1, 0, 0), about(2, 30) if turned else Quat.identity(), Motion.dynamic, 1)
    w.w3.v[w.body(e).slot] = Vec3(0, -fast, 0, 0)
    w.w3.drop_through(w.body(e), 12)
    run(w, 6)
    return w.position3(e)[1]


def plane_slides() raises -> Tuple[Bool, Bool, Real]:
    """The plane with the map under a sleeping crate moves 40 m along itself.
    Was it asleep, is it awake after a step, how far has it gone in 40 steps?
    The map stays where it is in the world."""
    var w = MixedWorld(DOWN)
    w.w2s[0].set_tiles(filled(Vec2(-3, -3), 1, 6, 6))
    var e = w.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0.2, 0.1, 0.501, 0), Quat.identity(), Motion.dynamic, 1)
    run(w, 120)
    var slept = w.is_sleeping(e)
    _ = w.move_plane(0, Plane3.make(Vec3(40, 0, 0, 0), Quat.identity()))
    var from_ = w.position3(e)
    w.step(DT)
    var woke = not w.is_sleeping(e)
    run(w, 40)
    return (slept, woke, speed(w.position3(e) - from_))


def rocks_on_seam(gravity: Vec3) raises -> Tuple[Int, Int]:
    """A ball on the line between two cells goes 0.8 mm to and fro: how many
    contacts begin and end."""
    var w = MixedWorld(gravity)
    var above = gravity[2] != 0
    w.w2s[0].set_tiles(filled(Vec2(-3, -1), 1, 6, 2 if above else 1))
    w.events_on = True
    var at = Vec3(0, 0.3, 0.5, 0) if above else Vec3(0, 0.5, 0, 0)
    var e = w.add_3d(Shape3.sphere(0.5), at, Quat.identity(), Motion.dynamic, 1)
    var i = w.body(e).slot
    var began = 0
    var ended = 0
    for k in range(120):
        w.w3.v[i][0] = 0.01 if ((k + 2) // 5) % 2 == 0 else -0.01
        w.step(DT)
        for ev in w.events:
            began += Int(ev.kind == ContactPhase.began)
            ended += Int(ev.kind == ContactPhase.ended)
    return (began, ended)


def map_appears() raises -> Tuple[Bool, Bool]:
    """A crate sleeps on a 3D floor, half through a plane without tiles, and
    a map with tiles there is set: did it sleep, and is it awake a step later?"""
    var w = MixedWorld(DOWN)
    _ = w.add_3d(Shape3.box(5, 5, 0.5), Vec3(0, 0, -1, 0), Quat.identity(), Motion.static, 1)
    var e = w.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0.2, 0.1, 0.001, 0), Quat.identity(), Motion.dynamic, 1)
    run(w, 120)
    var slept = w.is_sleeping(e)
    w.w2s[0].set_tiles(filled(Vec2(-3, -3), 1, 6, 6))
    w.step(DT)
    return (slept, not w.is_sleeping(e))


def through_pressed(k: Int) raises -> Bool:
    """A random box flies at 20 to 300 m/s at one-way cells that gravity
    presses it on: does its centre get through?"""
    var dice = Dice(UInt64(k))
    var w = MixedWorld(DOWN)
    w.w2s[0].set_tiles(filled(Vec2(-20, -20), 1, 40, 40, Tile.one_way))
    var h = Vec3(dice.next(0.05, 0.4), dice.next(0.05, 0.4), dice.next(0.05, 0.4), 0)
    var e = w.add_3d(Shape3.box(h[0], h[1], h[2]), Vec3(dice.next(-1, 1), dice.next(-1, 1), dice.next(0.8, 3), 0), dice.turn(), Motion.dynamic, 1)
    var i = w.body(e).slot
    w.w3.v[i] = Vec3(dice.next(-1, 1), dice.next(-1, 1), -1, 0) * exp_between(dice, 20, 300)
    w.w3.w[i] = Vec3(dice.next(-1, 1), dice.next(-1, 1), dice.next(-1, 1), 0) * exp_between(dice, 1, 100)
    for _ in range(30):
        w.step(DT)
        var c = w.w3.c[i]
        if c[2] < 0 and max(abs(c[0]), abs(c[1])) < 19:
            return True
    return False


def main() raises:
    var s = Suite("dim_tiles")

    # 1. a row of tiles seen from the side
    for cell in [Real(1), Real(0.25)]:
        for k in range(8):
            var shape = Shape3.sphere(0.5) if k == 1 else Shape3.box(0.5, 0.5, 0.5)
            var q = Quat.identity()
            var what = "box" if k == 0 else "ball"
            if k >= 2:
                var deg = [Real(5), Real(20), Real(40), Real(60), Real(30), Real(12)][k - 2]
                var axis = 2 if k < 6 else 0
                q = about(axis, deg)
                what = "box tilted " + String(Int(deg)) + (" degrees in the plane" if axis == 2 else " degrees out of the plane")
            var a = side_drop(shape, q, cell, True, 240)
            var b = side_drop(shape, q, cell, False, 240)
            # on small cells a 2D body falls asleep later than on one plate, too: one contact for each cell
            var flat = flat_drop(k == 1, [Real(0), Real(0), Real(5), Real(20), Real(40), Real(60), Real(0), Real(0)][k], cell, 240)
            s.check(
                abs(a.y - b.y) <= 0.005 and a.asleep >= 0 and b.asleep >= 0 and flat >= 0 and a.asleep <= max(b.asleep, flat) + 30,
                what + " on cells of " + String(cell) + " m rests as on one plate: " + String(a.y) + " and " + String(b.y)
                + ", asleep in tick " + String(a.asleep) + " and " + String(b.asleep) + ", a 2D body on these cells in " + String(flat),
            )

    # 2. over the seams
    for cell in [Real(1), Real(0.25)]:
        for ball in [False, True]:
            var shape = Shape3.sphere(0.5) if ball else Shape3.box(0.5, 0.5, 0.5)
            for v in [Real(1), Real(5), Real(15), Real(40)]:
                var a = side_slide(shape, v, cell, True)
                var b = side_slide(shape, v, cell, False)
                var seams = a.way / cell
                s.check(
                    a.up <= 0.001 and a.slower <= 0.001 and seams >= (Real(20) if v > 1 or cell < 1 else Real(9)),
                    ("ball" if ball else "box") + " at " + String(v) + " m/s over " + String(Int(seams)) + " seams: "
                    + String(a.up * 1000) + " mm (one plate " + String(b.up * 1000) + "), speed "
                    + String(a.slower * 100) + " % (" + String(b.slower * 100) + ")",
                )

    # 3. as a 2D body of the same section
    for ball in [False, True]:
        var what = String("ball") if ball else String("box")
        var wall = beside_2d(0, ball, Vec2(0, 0.41), Vec2(8, 0))
        s.check(wall[1] <= 0.02 and wall[2][0] < 3.62, what + " against a wall: " + String(wall[1]) + " m from the 2D body, x " + String(wall[2][0]))
        var stairs = beside_2d(1, ball, Vec2(-1, 5.41), Vec2(1.5, 0), friction=Real(0.6) if ball else Real(0))
        s.check(stairs[1] <= 0.02 and stairs[2][1] < 5, what + " down stairs: " + String(stairs[1]) + " m apart, y " + String(stairs[2][1]))
        # the box lies on the slope from the start
        var lies = Real(3.4) + Real(0.4 * 1.41421356)
        var down = beside_2d(2, ball, Vec2(-0.4, Real(4.6) if ball else lies), Vec2(0, 0), deg=Real(0) if ball else Real(-45))
        s.check(down[1] <= 0.02, what + " on a slope: " + String(down[1]) + " m apart, at " + String(down[2][0]) + ", " + String(down[2][1]))
        var up = beside_2d(4, ball, Vec2(-1, 0.41) if ball else Vec2(2.8, lies - 2.6), Vec2(9, 0) if ball else Vec2(5, 5), deg=Real(0) if ball else Real(45))
        s.check(up[1] <= 0.02, what + " up a slope: " + String(up[1]) + " m apart, at " + String(up[2][0]) + ", " + String(up[2][1]))
        var jump = beside_2d(3, ball, Vec2(0.5, 0.41), Vec2(0, 9))
        s.check(jump[1] <= 0.02 and abs(jump[2][1] - 3.4) < 0.01, what + " jumps through one-way tiles and lands on them: " + String(jump[1]) + " m apart, y " + String(jump[2][1]))
        var drop = beside_2d(3, ball, Vec2(0.5, 3.41), Vec2(0, 0), drop=30)
        s.check(drop[1] <= 0.02 and abs(drop[2][1] - 0.4) < 0.01, what + " drops through them: " + String(drop[1]) + " m apart, y " + String(drop[2][1]))

    var worst: Real = 0
    for tilt in [Real(0.35), Real(0.7), Real(1.0)]:
        for vz in [Real(0), Real(1), Real(3)]:
            var a = one_way_row(Tile.solid, tilt, vz)
            var b = one_way_row(Tile.one_way, tilt, vz)
            worst = max(worst, max(abs(a[0] - b[0]), abs(a[1] - b[1])))
    s.check(worst < 0.005, "nine long boxes that lean along the normal fall on one-way cells as on solid ones: " + String(worst) + " m apart")
    var low: Real = 9
    var low2: Real = 9
    for lean in [Real(20), Real(30), Real(40)]:
        for fast in [Real(3), Real(5), Real(8)]:
            for c in [Real(0.3), Real(0.8)]:
                for gap in [1, 2]:
                    low = min(low, falls_flat(True, lean, fast, c, gap))
                    low2 = min(low2, falls_flat(False, lean, fast, c, gap))
    s.check(
        low > 0.04 and low2 > 0.04,
        "36 planks that stand on the floor come down on a wall above it: their tops stay " + String(low) + " m in front of tiles, " + String(low2) + " of a plate",
    )
    for fast in [Real(5), Real(60), Real(500)]:
        var held = drops_fast(fast, False)
        var goes = drops_fast(fast, True)
        s.check(held > 0.39 and goes < -1, "a crate falls at " + String(fast) + " m/s on one-way cells: y " + String(held) + ", told to drop through " + String(goes))
    var past = 0
    for cell in [Real(1), Real(0.25), Real(0.05)]:
        for fast in [Real(40), Real(300), Real(2000)]:
            for turn in range(6):
                past += Int(past_wall(cell, turn == 5, fast, Real(turn) * 17))
    s.eqi(past, 0, "54 bodies fly in the plane at a wall one cell thick, at 40 to 2000 m/s: none gets through")

    var slant = Dice(363)
    var fell = 0
    for _ in range(1500):
        fell += Int(slants_through(slant))
    s.eqi(fell, 0, "1500 balls come slanting down on one-way cells: get through")

    # 4. seen from above
    var crate = Shape3.box(0.5, 0.5, 0.5)
    for k in range(6):
        var cell = [Real(1), Real(1), Real(1), Real(0.3), Real(3), Real(1)][k]
        var at = [Vec2(0.5, 0.5), Vec2(0, 0.5), Vec2(0, 0), Vec2(0.1, 0.2), Vec2(0, 0), Vec2(2.4, 0.3)][k]
        var what = ["in the middle of a cell", "on a seam", "where four cells meet", "on small cells", "on large cells", "with the rim under it"][k]
        var kind = Tile.solid
        var half = Real(Int(Real(3) / cell + 0.5)) * cell
        var r = above_drop(filled(-Vec2(half, half), cell, 2 * Int(half / cell + 0.5), 2 * Int(half / cell + 0.5), kind), crate, at)
        s.check(abs(r.z - 0.5) < 0.005 and r.asleep and r.tilt < 1e-4 and r.moved < 0.005, "a box " + what + ": z " + String(r.z) + ", asleep " + String(r.asleep) + ", moved " + String(r.moved))
        var b = above_drop(filled(-Vec2(half, half), cell, 2 * Int(half / cell + 0.5), 2 * Int(half / cell + 0.5), kind), Shape3.sphere(0.5), at)
        s.check(abs(b.z - 0.5) < 0.005 and b.asleep, "a ball " + what + ": z " + String(b.z) + ", asleep " + String(b.asleep))
    var tipped = above_drop(filled(Vec2(-3, -3), 1, 6, 6), crate, Vec2(3.1, 0.3))
    s.check(tipped.z < -5, "a box with its centre beside the rim falls: z " + String(tipped.z))
    var one_way = above_drop(filled(Vec2(-3, -3), 1, 6, 6, Tile.one_way), crate, Vec2(0.2, 0.3))
    s.check(abs(one_way.z - 0.5) < 0.005 and one_way.asleep, "one-way tiles hold what comes from above the plane: z " + String(one_way.z))
    for k in range(4):
        # the middle of a triangle is a third of the way from the right angle
        var g = TileGrid2(Vec2(0, 0), 2, 1, 1)
        g.set(0, 0, Tile.slope_up_left if k < 2 else Tile.slope_up_right)
        var third = Vec2(0.67, 0.67) if k < 2 else Vec2(1.33, 0.67)
        var other = Vec2(1.6, 1.6) if k < 2 else Vec2(0.4, 1.6)
        var r = above_drop(g^, Shape3.box(0.3, 0.3, 0.3), third if k & 1 == 0 else other)
        if k & 1 == 0:
            s.check(abs(r.z - 0.3) < 0.005 and r.asleep, "a box on a slope tile: z " + String(r.z))
        else:
            s.check(r.z < -5, "a box over the empty half of a slope tile falls: z " + String(r.z))
    var over = above_drop(with_hole(0.8, 1), crate, Vec2(0.05, 0.02))
    s.check(abs(over.z - 0.5) < 0.005 and over.asleep, "a box over a smaller hole: z " + String(over.z))
    var into = above_drop(with_hole(1.2, 1), crate, Vec2(0.05, 0.02))
    s.check(into.z < -5, "a box over a larger hole: z " + String(into.z))
    var turned = above_drop(with_hole(1.2, 1), crate, Vec2(0, 0), about(2, 45))
    s.check(abs(turned.z - 0.5) < 0.005 and turned.asleep, "the same box turned 45 degrees lies on the rims: z " + String(turned.z))
    var nest = above_drop(with_hole(0.8, 1), Shape3.sphere(0.5), Vec2(0.02, 0.01))
    s.check(abs(nest.z - 0.3) < 0.005 and nest.moved < 0.03, "a ball in a hole of 0.8 m: z " + String(nest.z) + " (0.3), moved " + String(nest.moved))
    var through = above_drop(with_hole(1.2, 1), Shape3.sphere(0.5), Vec2(0.02, 0.01))
    s.check(through.z < -5, "a ball over a hole of 1.2 m: z " + String(through.z))
    for deg in [Real(10), Real(35), Real(50)]:
        var a = above_drop(with_hole(0.8, 1), crate, Vec2(1.2, 0.1), about(0, deg), 300)
        s.check(abs(a.z - 0.5) < 0.005 and a.asleep, "a box dropped " + String(Int(deg)) + " degrees off level beside a hole: z " + String(a.z))

    s.eqi(held_rows(filled(Vec2(-2, -2), 1, 4, 4), crate, Vec2(0.5, 2), 0.5)[0], 4, "a crate that hangs half over the rim, with its sides on the grid lines: 4 points")
    var stairs = filled(Vec2(-2, -2), 1, 4, 4)
    for y in range(4):
        stairs.set(y, y, Tile.slope_up_right)
        for x in range(y):
            stairs.set(x, y, Tile.empty)
    s.eqi(held_rows(stairs^, crate, Vec2(0.5, 0.3), 0.5)[0], 5, "and at the end of a slope, in the middle of a diagonal: 5 points")
    var dice = Dice(4)
    var few = 9
    var many = 0
    for k in range(3000):
        var n = on_grid_lines(dice, k)
        few = min(few, n)
        many = max(many, n)
    s.check(few >= 4 and many <= 5, "3000 boxes with their sides on grid lines: " + String(few) + " to " + String(many) + " points each")
    var odd = 0
    for off in [Real(-3e-4), Real(-1e-4), Real(-5e-5), Real(-1e-5), Real(-4e-6), Real(0), Real(4e-6), Real(1e-5), Real(5e-5), Real(1e-4), Real(3e-4)]:
        for x in [Real(50), Real(49), Real(0), Real(-50)]:
            for y in [Real(50.3), Real(-50.3)]:
                odd += Int(held_rows(filled(Vec2(-50, -50), 1, 100, 100), Shape3.sphere(0.5), Vec2(x + off, y), 0.4)[0] != 1)
    s.eqi(odd, 0, "88 balls beside the rim, next to a corner or a seam: one point each")
    s.eqi(held_rows(filled(Vec2(-2, -2), 1, 4, 4), Shape3.sphere(0.5), Vec2(1.4, 2.3), 0.4)[1], 3 * 4 + 3, "a ball beside the rim names the cell there")
    for fast in [Real(3), Real(300)]:
        s.check(through_one_way(fast, 0, 60) == 0, "without gravity on the plane one-way cells do not stop what flies along the normal at " + String(fast) + " m/s")
        s.check(abs(through_one_way(fast, -10, 90) - fast) < 0.05, "with it they do")
    for fast in [Real(5), Real(60), Real(150)]:
        var r = slides_far(fast)
        s.check(abs(r[0] - fast * 0.5) < 0.01 * fast and r[1] < 0.002, "a crate slides over missing columns at " + String(fast) + " m/s: " + String(r[0]) + " m in half a second, " + String(r[1] * 1000) + " mm off the sheet")

    # 5. a sheet is a plate
    dice = Dice(1)
    var wrong = 0
    var some = 0
    var points = 0
    for k in range(1500):
        var r = sheet_as_plate(dice, k)
        wrong += 1 if r[0] > 0 else 0
        some += 1 if r[1] > 0 else 0
        points += r[1]
    s.check(wrong == 0 and some > 700, "1500 random bodies over a sheet and over one plate: " + String(wrong) + " with other contact points (" + String(some) + " touch, " + String(points) + " points)")

    # 6. random maps
    dice = Dice(2)
    worst = 0
    var leaning = 0
    var most = 0
    for k in range(400):
        var r = held_as_far(dice, k)
        worst = max(worst, r[0])
        leaning += r[1]
        most = max(most, r[2])
    s.check(worst < 0.01 and leaning == 0, "400 flat boxes over random maps: held to within " + String(worst) + " m of what is under them, " + String(leaning) + " slanted points, at most " + String(most) + " points")

    # 7. shots
    dice = Dice(3)
    past = 0
    var bad = 0
    var hang = 0
    for k in range(600):
        var r = shot(dice, k)
        past += 1 if r.past else 0
        bad += 1 if r.bad else 0
        hang = max(hang, r.held)
    s.check(past == 0 and bad == 0, "600 shots at 5 to 2000 m/s at maps with small holes: " + String(past) + " through, " + String(bad) + " not finite")
    s.check(hang <= 2, "none hangs in the air: at most " + String(hang) + " ticks")
    var off: Real = 0
    for k in range(200):
        off = max(off, through_hole(dice, k))
    s.check(off < 1e-3, "200 shots through a hole are not touched: " + String(off))
    off = 0
    for _ in range(200):
        off = max(off, through_slanted(dice))
    s.check(off < 1e-3, "nor are 200 balls that fly at a slant, 3 cm past the rims, at 150 to 2000 m/s: " + String(off))

    for row in range(2):
        hang = 0
        for pull in [Real(0), Real(-10)]:
            dice = Dice(7)
            for _ in range(150):
                hang = max(hang, over_small_hole(dice, row == 1, pull))
        s.check(hang <= 3, "300 spinning boxes that begin in a " + ("missing row" if row == 1 else "hole") + " narrower than they are: none hangs there, at most " + String(hang) + " ticks")
    # between 3D walls the end turns all of them out of the plane; here it did so to some of them, as long as the two
    # ends of a contact were solved one after the other (#344)
    var left = [0, 0, 0]
    var quick: Real = 0
    for k in range(144):
        var r = k // 24 % 3
        var went = in_corridor(k % 24, [Real(0), Real(0.03), Real(0.06)][r], Real(12) if k < 72 else Real(60))
        left[r] += Int(went[0] > 1e-3)
        quick = max(quick, went[1])
    s.check(quick <= 1.01, String("144 boxes in a row up to 12 cm narrower than they are do not speed up (#404), top speed over the first: ", quick))
    s.check(left[0] == 0 and left[1] == 0, String("boxes that slide along a row as wide as they are, or 6 cm narrower, into its end stay in the plane: ", left[0], " and ", left[1], " of 48 leave it"))
    s.check(left[2] <= 2, String("12 cm narrower: at most 2 of 48 leave it: ", left[2]))

    worst = 0
    var asleep = 0
    for cell in [Real(1), Real(0.25), Real(0.1)]:
        for p in [Vec2(20, -0.9), Vec2(20, -1.6), Vec2(35, -0.9), Vec2(35, -1.6), Vec2(50, -1.6)]:
            var r = plank_in_hole(cell, p[0], p[1])
            worst = max(worst, r[0])
            asleep += Int(r[1])
    # one body in a pair with all its tiles, against four pairs
    s.check(worst < 1e-3 and asleep == 15, "15 planks stuck in a hole lie as between four plates: " + String(worst) + " m apart, " + String(asleep) + " asleep")
    past = 0
    for cell in [Real(1), Real(0.25)]:
        for pull in [Real(0), Real(-10)]:
            for x in [Real(-0.005), Real(-0.02), Real(-0.05), Real(-0.08)]:
                for z in [Real(0.03), Real(0.05), Real(0.07), Real(-0.05)]:
                    for push in [Real(8), Real(16)]:
                        for down in [Real(5), Real(10), Real(20)]:
                            for turn in [Real(0), Real(10)]:
                                past += Int(rammed(cell, pull, x, z, push, down, turn))
    s.eqi(past, 0, "768 boxes pushed over the rim of a wall while they go through the plane: none gets into it")

    # 8. a map that changes
    for gravity in [SIDE, DOWN]:
        var where = String("seen from above: ") if gravity[2] != 0 else String("seen from the side: ")
        var r = woken_by(gravity, 0)
        s.check(r[0] and r[1] and not r[2] and r[3] > 1, where + "without its cells the crate wakes with the one on it, and falls " + String(r[3]) + " m; the far one sleeps on: " + String(not r[2]))
        r = woken_by(gravity, 1)
        s.check(not r[0] and not r[1] and not r[2] and r[3] == 0, where + "a cell beside them wakes nobody")
        r = woken_by(gravity, 2)
        s.check(not r[0] and not r[1] and not r[2] and r[3] == 0, where + "a cell that stays what it is wakes nobody")
        r = woken_by(gravity, 3)
        s.check(r[0] and r[1] and r[2] and r[3] > 1, where + "another map wakes all, and the first falls " + String(r[3]) + " m")
    var gone = woken_by(DOWN, 4)
    s.check(gone[0] and gone[1] and gone[2] and gone[3] > 1, "a map that goes down with its plane wakes all, and they fall " + String(gone[3]) + " m")
    var w = MixedWorld(DOWN)
    var second = w.add_plane(Plane3.xy(1))
    w.w2s[second].set_tiles(filled(Vec2(-3, -3), 1, 6, 6))
    var e = w.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0.2, 0.1, 1.51, 0), Quat.identity(), Motion.dynamic, 1)
    run(w, 120)
    var slept = w.is_sleeping(e)
    s.check(slept and w.remove_plane(second) == DimChange.ok, "a crate sleeps on the map of a second plane, which is taken away")
    run(w, 40)
    s.check(w.position3(e)[2] < 0.5, "then it falls: z " + String(w.position3(e)[2]))

    # 9. events and forces
    for k in range(4):
        var r = log_of(SIDE if k < 2 else DOWN, k & 1)
        var what = String("seen from the side") if k < 2 else String("seen from above")
        s.check(
            r[0] == r[2] and r[0] >= 1 and r[0] <= 4 and r[1] == 0 and r[5] and r[4] < 1e-3,
            what + ", plane " + String(k & 1) + ": " + String(r[0]) + " contacts with the map began, " + String(r[2]) + " ended, " + String(r[1]) + " with others",
        )
        s.check(abs(r[3] - 1) < 0.01, "  the map holds the sleeping crate with " + String(r[3]) + " of its weight")

    # 10. extremes
    var small = held_on(filled(Vec2(-2, -2), 0.05, 80, 80), crate, Vec2(0.013, 0.021), 1)
    s.check(small.low < 0.005 and small.fast < 1e-3, "a crate on cells of 5 cm: " + String(small.low * 1000) + " mm deep, " + String(small.points) + " points")
    var large = held_on(filled(Vec2(-100, -100), 50, 4, 4), crate, Vec2(0.1, 49.9), 1)
    s.check(large.low < 0.005 and large.fast < 1e-3, "a crate on cells of 50 m: " + String(large.low * 1000) + " mm deep")
    var thin = held_on(filled(Vec2(-3, -3), 1, 6, 6), Shape3.box(0.5, 0.5, 0.0005), Vec2(0.2, 0.1), 1)
    s.check(thin.low < 0.005 and thin.fast < 1e-3, "a sheet of 1 mm: " + String(thin.low * 1000) + " mm deep")
    for holes in [False, True]:
        var board = held_on(checkerboard(1, 100), Shape3.box(49.2, 49.1, 0.5) if holes else Shape3.box(49.7, 49.6, 0.5), Vec2(-0.45, 0.52) if holes else Vec2(0.05, 0.02), 1, 120)
        s.check(
            board.low < 0.005 and board.fast < 1e-2 and board.points <= 32,
            "a board of 100 m on a checkerboard" + (", its corners over holes" if holes else "") + ": " + String(board.low * 1000) + " mm deep, " + String(board.points) + " points",
        )
    var apart = TileGrid2(Vec2(-10, -10), 1, 20, 20)
    for k in range(100):
        apart.set(k % 10 * 2, k // 10 * 2, Tile.solid)
    var wide = held_on(apart^, Shape3.box(10.5, 10.5, 0.2), Vec2(-0.5, -0.5), 1, 120)
    s.check(wide.low < 0.005 and wide.fast < 1e-2, "a board of 21 m on 100 single cells: " + String(wide.low * 1000) + " mm deep, at " + String(wide.fast) + " m/s")
    var far = held_on(filled(Vec2(997, -1003), 1, 6, 6), crate, Vec2(1000.3, -999.8), 1)
    s.check(far.low < 0.005 and far.fast < 1e-3, "1 km from the origin: " + String(far.low * 1000) + " mm deep")
    for density in [Real(0.001), Real(1e6)]:
        for ball in [False, True]:
            var m = held_on(filled(Vec2(-3, -3), 1, 6, 6), Shape3.sphere(0.5) if ball else crate, Vec2(0.2, 0.1), density)
            s.check(m.low < 0.005 and m.fast < 1e-3, ("a ball" if ball else "a crate") + " of density " + String(density) + ": " + String(m.low * 1000) + " mm deep")
    var corner = in_corner()
    s.check(abs(corner[0] - 1.5) < 0.005 and abs(corner[1] - 0.5) < 0.005 and corner[2], "in the corner of two maps: x " + String(corner[0]) + " (1.5), z " + String(corner[1]) + " (0.5), asleep " + String(corner[2]))
    var again = held_on(checkerboard(0.3, 20), Shape3.box(1.7, 0.4, 0.2), Vec2(0.05, 0.02), 1)
    var twice = held_on(checkerboard(0.3, 20), Shape3.box(1.7, 0.4, 0.2), Vec2(0.05, 0.02), 1)
    s.check(again.hash == twice.hash and again.hash != 0, "the same bits in a second run")

    # 11. sensors, planes and maps that change, one-way cells
    var sensed = sensor_falls()
    s.check(sensed < -4, "a 3D sensor falls through the tiles: z " + String(sensed))
    for fast in [Real(60), Real(200)]:
        var fell_to = max(drops_free(fast, False), drops_free(fast, True))
        var free = 1 - fast * 6 * DT - 10 * 21 * DT * DT
        s.check(fell_to < free + 0.01, "nothing slows a crate that drops through at " + String(fast) + " m/s: y " + String(fell_to) + " (" + String(free) + ")")
    var slid = plane_slides()
    s.check(slid[0] and not slid[1] and slid[2] == 0, "a plane that slides 40 m along itself does not wake the crate on its map, which goes " + String(slid[2]) + " m")
    var there = map_appears()
    s.check(there[0] and there[1], "a map that appears around a sleeping crate wakes it")
    var rocks = rocks_on_seam(DOWN)
    s.check(rocks[0] == 1 and rocks[1] == 0, "a ball goes 0.8 mm to and fro over a seam: " + String(rocks[0]) + " contact began, " + String(rocks[1]) + " ended")
    var got = 0
    for k in range(2000):
        got += Int(through_pressed(k))
    s.eqi(got, 0, "2000 boxes at 20 to 300 m/s on one-way cells: none gets through")
    s.finish()
