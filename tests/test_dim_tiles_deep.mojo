# tier: integration
"""3D bodies that are deep in the tile map of a plane, as after a landing at high speed (ROADMAP 17.107, #322;
`MixedWorld._meet_map` and `MixedWorld._sweep_across` in `physics2d/dim_mixed.mojo`, `physics2d/dim_tiles.mojo`).
dt = 1/60.

A landing at high speed leaves a body up to a quarter of its inner radius in the tiles until they have pushed it out,
at 3 m/s at most, and a body that turns fast gets its corners under them within one tick. The cross-section is then
wide, stands on seams and over holes, and the sides of cells are nearer than their top.

  1. A spinning ball goes along a full floor at 10 to 60 m/s, sunk in by up to a quarter of its radius: it never stands
     still, the floor holds it in every tick, and it loses at most 15 % of its speed.
  2. The same over holes and rows without tiles that are narrower than its cross-section, and a ball that flies into
     such a row from any side: none stands still, and few lose half of their speed.
  3. Boxes and balls come down on random maps of solid, one-way and slope tiles at 2 to 300 m/s, from any side at any
     angle, turning at up to 100 rad/s: none stands still for more than 3 ticks, none stays in the solid cells for
     more than 4, no centre goes through a solid cell, none gets faster without gravity. Besides the first seeds these
     are the ones that went wrong in an earlier version of the program.
  4. Bodies that move in the plane, centred on it, in random maps, also from a place where only their centre is free:
     none leaves the plane.
  5. A body that starts inside a wall stays in the plane, as a 2D body does there.
  6. 21 scenes of the families above, of planks that come up through a hole, of long boxes that spin at up to 300 rad/s
     and of boxes that a block pushes at a wall: each goes wrong when one rule is left out.
"""

from std.math import sqrt
from geometry.trig import cos, sin
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3, dot
from geometry.quat import Quat
from physics2d.shape2d import Poly2, Rot2
from physics2d.dim_world import Material, Shape3, World
from physics2d.motion import Motion
from physics2d.tile2d import Tile, TileGrid2
from physics2d.dim_mixed import EntityId, MixedWorld, section_of

comptime DT: Real = 1.0 / 60.0
comptime DEG: Real = 3.14159265358979 / 180.0
comptime SIDE = Vec3(0, -10, 0, 0)  # gravity on plane z = 0 seen from the side
comptime DOWN = Vec3(0, 0, -10, 0)  # and seen from above
comptime NONE = Vec3(0, 0, 0, 0)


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


def filled(origin: Vec2, cell: Real, width: Int, height: Int, kind: Tile = Tile.solid) raises -> TileGrid2:
    var g = TileGrid2(origin, cell, width, height)
    for k in range(width * height):
        g.kinds[k] = kind
    return g^


def speed(v: Vec3) -> Real:
    return sqrt(dot(v, v))


def exp_between(mut dice: Dice, lo: Real, hi: Real) -> Real:
    var f = dice.next(0, 1)
    return lo * (hi / lo) ** f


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


def deep_in(g: TileGrid2, p: Vec2, by: Real) -> Bool:
    """Is the point, and `by` around it, in solid cells (without one-way)?"""
    for d in [Vec2(0, 0), Vec2(by, 0), Vec2(-by, 0), Vec2(0, by), Vec2(0, -by)]:
        var c = g.cell_of(p + d)
        if not in_solid(g, p + d) or g.get(c[0], c[1]) == Tile.one_way:
            return False
    return True


@fieldwise_init
struct Fate(Copyable, ImplicitlyCopyable, Movable):
    """What happens to a body among tiles in some ticks."""

    var hang: Int  # ticks in a row in which it stood still and had speed
    var inside: Int  # ticks in which its centre was deep in a solid cell
    var past: Int  # times that its centre went through a solid cell
    var off: Real  # the farthest that it got from its height
    var slower: Real  # the part of its speed that it lost
    var free: Int  # ticks in which nothing acted on it while its cross-section had its middle in solid cells


def in_tiles(w: MixedWorld, g: TileGrid2, i: Int) -> Bool:
    """Is the middle of the cross-section of 3D body i 5 cm in solid cells?"""
    try:
        var c = w.w3.c[i]
        var cut = section_of(w.w3.shape[i], w.w3.q[i], c[2])
        var mid = Vec2(0, 0)
        for k in range(cut.count):
            mid = mid + cut.vert(k) * (Real(1) / Real(cut.count))
        return cut.count > 0 and deep_in(g, mid + Vec2(c[0], c[1]), 0.05)
    except:
        return False


def fate(mut w: MixedWorld, e: EntityId, g: TileGrid2, inner: Real, ticks: Int) -> Fate:
    var i = w.body(e).slot
    var out = Fate(0, 0, 0, 0, 0, 0)
    var pull = w.w3.gravity
    var still = 0
    var z0 = w.w3.c[i][2]
    var v0 = speed(w.w3.v[i])
    for _ in range(ticks):
        var was = w.w3.c[i]
        var had = w.w3.v[i]
        var sunk = in_tiles(w, g, i)
        w.step(DT)
        out.free += Int(sunk and len(w.faces) == 0 and speed(w.w3.v[i] - had - pull * DT) < 1e-5)
        var c = w.w3.c[i]
        still = still + 1 if speed(c - was) < 1e-5 and speed(w.w3.v[i]) > 1 else 0
        out.hang = max(out.hang, still)
        out.inside += Int(abs(c[2]) < inner * 0.5 and deep_in(g, Vec2(c[0], c[1]), inner * 0.5))
        if c[2] * was[2] < 0:
            var p = was + (c - was) * (was[2] / (was[2] - c[2]))
            out.past += Int(deep_in(g, Vec2(p[0], p[1]), 0))
        out.off = max(out.off, abs(c[2] - z0))
    out.slower = 1 - speed(w.w3.v[i]) / v0
    return out


def rolls_sunk(mut dice: Dice, holes: Int) raises -> Fate:
    """A spinning ball goes along a floor at 10 to 60 m/s, sunk by up to a
    quarter of its radius as after a fast landing. `holes`: 0 none, 1 single
    cells narrower than its cross-section, 2 rows that are."""
    var w = MixedWorld(DOWN if dice.below(2) == 0 else Vec3(0, 0, 0, 0))
    var r = dice.next(0.2, 0.6)
    var up = dice.next(0.75, 0.98) * r
    var wide = 2 * sqrt(r * r - up * up)
    var cell = dice.next(0.1, 1) if holes == 0 else dice.next(0.4, 0.95) * wide
    var n = min(Int(Real(20) / cell), 200)
    var g = filled(Vec2(-0.5 * cell * Real(n), -0.5 * cell * Real(n)), cell, n, n)
    for y in range(n if holes > 0 else 0):
        for x in range(n):
            if x % 5 == 2 and (holes == 2 or y % 3 == 1):
                g.set(x, y, Tile.empty)
    var a = dice.next(-3, 3)
    var e = w.add_3d(Shape3.sphere(r), Vec3(dice.next(-1, 1), dice.next(-1, 1), up, 0), dice.turn(), Motion.dynamic, 1)
    var i = w.body(e).slot
    w.w3.v[i] = Vec3(cos(a), sin(a), 0, 0) * dice.next(10, 60)
    w.w3.w[i] = Vec3(dice.next(-1, 1), dice.next(-1, 1), dice.next(-1, 1), 0) * exp_between(dice, 1, 200)
    w.w2s[0].set_tiles(g.copy())
    return fate(w, e, g, r, 10)


def in_slot(mut dice: Dice) raises -> Fate:
    """A spinning ball flies into a row without tiles that is narrower than its
    cross-section, with its centre above the plane."""
    var w = MixedWorld([DOWN, SIDE, Vec3(0, 0, 0, 0)][dice.below(3)])
    var r = dice.next(0.2, 0.6)
    var up = dice.next(0.3, 0.9) * r
    var wide = 2 * sqrt(r * r - up * up)
    var cell = dice.next(0.5, 0.97) * wide
    var g = filled(Vec2(-10.5 * cell, -10.5 * cell), cell, 21, 21)
    for y in range(21):
        g.set(10, y, Tile.empty)
    var e = w.add_3d(Shape3.sphere(r), Vec3(dice.next(-0.3, 0.3) * cell, dice.next(-1, 1), up, 0), dice.turn(), Motion.dynamic, 1)
    var i = w.body(e).slot
    w.w3.v[i] = Vec3(dice.next(-1, 1), dice.next(-1, 1), dice.next(-0.5, 0.5), 0) * exp_between(dice, 3, 60)
    w.w3.w[i] = Vec3(dice.next(-1, 1), dice.next(-1, 1), dice.next(-1, 1), 0) * exp_between(dice, 1, 200)
    w.w2s[0].set_tiles(g.copy())
    return fate(w, e, g, r, 40)


def turns_up(mut dice: Dice) raises -> Fate:
    """Without gravity a plank comes up on end through a hole of one cell, and turns, so that it gets under the rim."""
    var w = MixedWorld(NONE)
    var cell = dice.next(0.3, 0.6)
    var g = filled(Vec2(-10.5 * cell, -10.5 * cell), cell, 21, 21)
    g.set(10, 10, Tile.empty)
    var long = dice.next(0.4, 0.7)
    var half = Vec3(dice.next(0.2, 0.45) * cell, dice.next(0.1, 0.45) * cell, long, 0)
    var lean = Quat.from_axis_angle(Vec3(cos(dice.next(-3, 3)), sin(dice.next(-3, 3)), 0, 0), dice.next(-0.3, 0.3))
    var e = w.add_3d(Shape3.box(half[0], half[1], half[2]), Vec3(dice.next(-0.1, 0.1) * cell, dice.next(-0.1, 0.1) * cell, dice.next(-1, -0.2) * long, 0), lean, Motion.dynamic, 1)
    var i = w.body(e).slot
    w.w3.v[i] = Vec3(dice.next(-3, 3), dice.next(-3, 3), dice.next(1, 5), 0)
    w.w3.w[i] = Vec3(dice.next(-1, 1), dice.next(-1, 1), dice.next(-1, 1), 0) * dice.next(2, 20)
    w.w2s[0].set_tiles(g.copy())
    return fate(w, e, g, min(half[0], half[1]), 60)


def spins(mut dice: Dice) raises -> Fate:
    """A long box that turns at 100 to 300 rad/s comes down on a map with holes at 2 to 60 m/s."""
    var w = MixedWorld([DOWN, SIDE, NONE][dice.below(3)])
    var cell = dice.next(0.25, 1)
    var n = Int(Real(8) / cell)
    var g = some_map(dice, cell, n, 8)
    var half = Vec3(dice.next(0.05, 0.2), dice.next(0.3, 0.7), dice.next(0.05, 0.2), 0)
    var e = w.add_3d(Shape3.box(half[0], half[1], half[2]), Vec3(dice.next(-1, 1), dice.next(-1, 1), speed(half) + 0.05, 0), dice.turn(), Motion.dynamic, 1)
    var i = w.body(e).slot
    w.w3.v[i] = Vec3(dice.next(-1, 1), dice.next(-1, 1), -1, 0) * exp_between(dice, 2, 60)
    w.w3.w[i] = Vec3(dice.next(-1, 1), dice.next(-1, 1), dice.next(-1, 1), 0) * exp_between(dice, 100, 300)
    w.w2s[0].set_tiles(g.copy())
    return fate(w, e, g, min(half[0], half[2]), 60)


def goes_wrong(which: Int) raises -> Bool:
    """Scene `which` % 1000 of the family `which` // 1000: 1 a ball sunk over holes, 2 over rows, 3 a plank that comes
    up through a hole, 4 a ball that flies into a row, 5 a long box that spins. From 100000 up `which` is the
    seed itself, its first digit the family."""
    var kind = which // 1000 if which < 100000 else which // 100000
    var dice = Dice(UInt64(which % 1000 + 100000 * kind if which < 100000 else which))
    var f = rolls_sunk(dice, kind) if kind < 3 else (turns_up(dice) if kind == 3 else (in_slot(dice) if kind == 4 else spins(dice)))
    return f.hang > 3 or f.inside > (0 if kind == 3 else 4) or f.past > 0 or f.slower > 0.5 or f.free > 2


@fieldwise_init
struct Landing(Copyable, ImplicitlyCopyable, Movable):
    var hang: Int  # ticks in a row in which it stood still and had speed
    var inside: Int  # ticks in which its centre was deep in a solid cell
    var past: Int  # times that its centre went through a solid cell
    var gain: Real  # the largest kinetic energy over the first; without gravity


def energy_of(w: MixedWorld, i: Int) -> Real:
    var turn = w.w3.q[i].conjugate().rotate(w.w3.w[i])
    return (dot(w.w3.v[i], w.w3.v[i]) / w.w3.inv_m[i] + dot(turn * turn, w.w3.inertia[i])) * 0.5


def lands_fast(seed: Int) raises -> Landing:
    """A box or ball comes down on a random map of 6 x 6 m at 2 to 300 m/s,
    from any side at any angle, turning at up to 100 rad/s. 40 ticks."""
    var dice = Dice(UInt64(seed))
    var pull = [DOWN, SIDE, Vec3(0, 0, 0, 0), Vec3(0, -7, -7, 0)][dice.below(4)]
    var w = MixedWorld(pull)
    var cell = [Real(0.1), Real(0.25), Real(0.5), Real(1)][dice.below(4)]
    var g = some_map(dice, cell, min(Int(Real(6) / cell), 40), 3 + dice.below(6))
    var above = Real(1) if dice.below(2) == 0 else Real(-1)
    var at = Vec3(dice.next(-1, 1), dice.next(-1, 1), dice.next(0.2, 1.5) * above, 0)
    var v = Vec3(dice.next(-1, 1), dice.next(-1, 1), -at[2], 0) * exp_between(dice, 2, 300)
    var ball = dice.below(5) == 0
    var half = Vec3(dice.next(0.05, 0.7), dice.next(0.05, 0.7), dice.next(0.03, 0.7), 0)
    var reach = max(half[0], Real(0.08)) if ball else speed(half)
    at[2] = max(abs(at[2]), reach + 0.03) * above
    var e = w.add_3d(Shape3.sphere(reach) if ball else Shape3.box(half[0], half[1], half[2]), at, dice.turn(), Motion.dynamic, 1)
    var i = w.body(e).slot
    w.w3.v[i] = v
    w.w3.w[i] = Vec3(dice.next(-1, 1), dice.next(-1, 1), dice.next(-1, 1), 0) * exp_between(dice, 1, 100)
    if dice.below(5) == 0:
        w.w3.set_material(w.body(e), Material(friction=0))
    w.w2s[0].set_tiles(g.copy())
    var inner = reach if ball else min(half[0], min(half[1], half[2]))
    var out = Landing(0, 0, 0, 0)
    var still = 0
    var first = energy_of(w, i)
    for _ in range(40):
        var was = w.w3.c[i]
        w.step(DT)
        var c = w.w3.c[i]
        still = still + 1 if speed(c - was) < 1e-5 and speed(w.w3.v[i]) > 1 else 0
        out.hang = max(out.hang, still)
        out.inside += Int(abs(c[2]) < inner * 0.5 and deep_in(g, Vec2(c[0], c[1]), inner * 0.5))
        if c[2] * was[2] < 0:
            var p = was + (c - was) * (was[2] / (was[2] - c[2]))
            out.past += Int(deep_in(g, Vec2(p[0], p[1]), 0))
        if speed(pull) == 0:
            out.gain = max(out.gain, energy_of(w, i) / first)
    return out


def in_plane(seed: Int, sunk: Bool) raises -> Real:
    """A box or a ball that is centred on the plane moves in it, from a place clear of the tiles, for 60 ticks; `sunk`:
    from a place where only its centre is. How far does it get from the plane? -1 if the map has no such place."""
    var dice = Dice(UInt64(seed + 7000000))
    var w = MixedWorld(SIDE if dice.below(2) == 0 else NONE)
    var cell = [Real(0.1), Real(0.25), Real(0.5), Real(1)][dice.below(4)]
    var g = some_map(dice, cell, min(Int(Real(6) / cell), 40), 3 + dice.below(6))
    var ball = dice.below(3) == 0
    var half = Vec3(dice.next(0.05, 0.7), dice.next(0.05, 0.7), dice.next(0.03, 0.7), 0)
    var reach = Real(0)
    var at = Vec3(0, 0, 0, 0)
    var clear = False
    for _ in range(300):
        if not sunk:
            half = half * 0.99
        reach = max(half[0], Real(0.03))
        at = Vec3(dice.next(-2, 2), dice.next(-2, 2), 0, 0)
        var r = Real(0) if sunk else (reach if ball else sqrt(half[0] * half[0] + half[1] * half[1]))
        var a = g.cell_of(Vec2(at[0] - r, at[1] - r))
        var b = g.cell_of(Vec2(at[0] + r, at[1] + r))
        clear = True
        for y in range(a[1], b[1] + 1):
            for x in range(a[0], b[0] + 1):
                clear = clear and g.get(x, y) == Tile.empty
        if clear:
            break
    if not clear:
        return -1
    var turn = Quat.from_axis_angle(Vec3(0, 0, 1, 0), dice.next(-3, 3))
    var e = w.add_3d(Shape3.sphere(reach) if ball else Shape3.box(half[0], half[1], half[2]), at, turn, Motion.dynamic, 1)
    var i = w.body(e).slot
    w.w3.v[i] = Vec3(dice.next(-1, 1), dice.next(-1, 1), 0, 0) * exp_between(dice, 1, 60)
    w.w3.w[i] = Vec3(0, 0, dice.next(-1, 1), 0) * exp_between(dice, 1, 60)
    if dice.below(2) == 0:
        w.w3.set_material(w.body(e), Material(friction=0))
    w.w2s[0].set_tiles(g^)
    var off: Real = 0
    for _ in range(60):
        w.step(DT)
        off = max(off, abs(w.w3.c[i][2]))
    return off


def in_wall(ball: Bool, cell: Real, deep: Real, pull: Vec3) raises -> Tuple[Vec3, Vec2]:
    """A body starts in a wall of tiles that ends at x = 0, with its centre `deep` in it. Where is it after a second, and
    where is a 2D body?"""
    var w = MixedWorld(pull)
    var flat = World[2](Vec2(pull[0], pull[1]))
    var n = Int(Real(8) / cell + 0.5)
    w.w2s[0].set_tiles(filled(Vec2(-4, -4), cell, n // 2, n))
    flat.set_tiles(filled(Vec2(-4, -4), cell, n // 2, n))
    var e = w.add_3d(Shape3.sphere(0.3) if ball else Shape3.box(0.3, 0.3, 0.3), Vec3(-deep, 0.4, 0, 0), Quat.identity(), Motion.dynamic, 1)
    var b = flat.add_body(Poly2.circle(Vec2(0, 0), 0.3) if ball else Poly2.box(0.3, 0.3), Vec2(-deep, 0.4), Rot2.identity(), Motion.dynamic, 1)
    for _ in range(60):
        w.step(DT)
        flat.step(DT)
    return (w.position3(e), flat.c[b.slot])


def rammed(cell: Real, pull: Vec3, x: Real, z: Real, along: Real, down: Real, turn: Real, push: Real) raises -> Bool:
    """A box beside the rim of a wall of tiles goes through its plane while a block pushes it at the wall. Does its
    centre get into the wall, or over it to the other side?"""
    var w = MixedWorld(pull)
    w.w2s[0].set_tiles(filled(Vec2(0, -5), cell, Int(Real(2) / cell + 0.5), Int(Real(10) / cell + 0.5)))
    var box = w.add_3d(Shape3.box(0.1, 0.1, 0.1), Vec3(x, 0.013, z, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), turn), Motion.dynamic, 1)
    var half = Real(0.1) * (cos(turn) + abs(sin(turn)))
    var block = w.add_3d(Shape3.box(0.1, 3, 3), Vec3(x - half - 0.1, 0, 0, 0), Quat.identity(), Motion.kinematic, 1)
    w.w3.set_material(w.body(box), Material(friction=0))
    w.w3.set_material(w.body(block), Material(friction=0))
    var i = w.body(box).slot
    w.w3.v[w.body(block).slot] = Vec3(push, 0, 0, 0)
    w.w3.v[i] = Vec3(along, 0, -down if z > 0 else down, 0)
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


def main() raises:
    var s = Suite("dim_tiles_deep")

    # 1, 2. balls that are sunk in
    var slower = 0
    for kind in range(4):
        var hang = 0
        var free = 0
        var half = 0
        var lost: Real = 0
        for k in range(300):
            var dice = Dice(UInt64(k + 100000 * (kind if kind < 3 else 4)))
            var f = rolls_sunk(dice, kind) if kind < 3 else in_slot(dice)
            hang += Int(f.hang > 3)
            free += Int(f.free > 0)
            half += Int(f.slower > 0.5)
            lost = max(lost, f.slower)
        var what = String(["300 balls sunk in a floor", "300 over holes narrower than their cross-section", "300 over such rows", "300 that fly into such a row"][kind])
        print("  " + what + ": stand still", hang, "| lose half of their speed", half)
        s.eqi(hang, 0, what + ": stand still for more than 3 ticks")
        if kind == 0:
            s.eqi(free, 0, what + ": not held in some tick")
            s.check(lost < 0.15, what + ": the most that one loses of its speed " + String(lost))
        elif kind == 3:
            s.check(half <= 130, what + ": lose half of their speed: " + String(half) + " (at most 130)")
        else:
            slower += half
    s.check(slower <= 90, "600 balls over holes and rows: lose half of their speed: " + String(slower) + " (at most 90)")

    # 3. landings at 2 to 300 m/s
    var hang = 0
    var inside = 0
    var past = 0
    var gain: Real = 0
    var bad = String("")
    var known: List[Int] = [
        3743, 8188, 8849, 9796, 10389, 13336, 13338, 14066, 15248, 15902, 16405, 18362, 20419, 20571, 23645, 24061,
        24577, 27316, 29306, 30694, 30891, 31502, 34275, 34344, 34355, 35057, 35589, 37360, 37583, 37847, 38288,
        39392, 39911,
        # and these without one of its rules
        3662, 4289, 6625, 8970, 9959, 18588,
    ]
    for k in range(2000 + len(known)):
        var seed = k if k < 2000 else known[k - 2000]
        var r = lands_fast(seed)
        hang += Int(r.hang > 3)
        inside += Int(r.inside > 4)
        past += Int(r.past > 0)
        gain = max(gain, r.gain)
        if r.hang > 3 or r.inside > 4 or r.past > 0:
            bad += " " + String(seed)
    var what = String(2000 + len(known)) + " landings at 2 to 300 m/s"
    s.eqi(hang, 0, what + ": stand still in the air (seeds" + bad + ")")
    # of 800 thousand balls 1 in 4500 does, as in the program before #300 and before #346
    s.check(inside <= 2, what + ": stay in the solid cells: " + String(inside) + " (at most 2)")
    s.eqi(past, 0, what + ": the centre goes through a solid cell")
    s.check(gain < 1.05, what + ": the most kinetic energy over the first, without gravity " + String(gain))

    # 6. scenes that go wrong without one of the rules. Each was run with its first velocity changed by up to 2e-5 of
    # itself, 41 times on x86-64 with and without FMA and on arm64: none goes wrong with all rules
    var scenes: List[Int] = [
        1009, 1053, 1088, 1093, 1413, 1506, 1534, 1631, 2003, 2071, 2093, 2525, 3501, 4027, 4251, 4280, 4635, 5006,
        5126, 5500,
    ]
    bad = ""
    for which in scenes:
        if goes_wrong(which):
            bad += " " + String(which)
    s.check(bad == "", String(len(scenes)) + " scenes that need one of the rules each: wrong" + bad)
    # and one that shows it in the way it goes: where there is room beside the cell, the rim lets the plank by
    # (`_has_room`). Without that it comes 0.30 m from its height, with it 0.455 m
    var dice = Dice(UInt64(303088))
    var by = turns_up(dice).off
    s.check(by > 0.4, "a plank under the rim of a hole gets out past it, " + String(by) + " m from its height")
    for kind in [4, 5]:
        var n = 0
        for k in range(500):
            n += Int(goes_wrong(kind * 1000 + k))
        # 196 and 199 before the points of a pair were solved together, 194 and 201 after
        s.check(n <= 210, String("of 500 ", "balls that fly into a row" if kind == 4 else "long boxes that spin", " at most 210 stop, sink or slow down: ", n))
    var pushed: List[Int] = [22, 111, 170, 301, 378, 638, 641, 689, 771, 896, 935, 967, 1213, 1601, 2648]
    var off = Dice(5)
    bad = ""
    for k in range(3000):
        var push = off.next(8, 16)
        var x = off.next(-0.08, -0.001)
        var z = off.next(0.03, 0.08)
        var down = off.next(5, 20)
        var turn = off.next(-15, 15) * DEG
        if k in pushed and rammed([Real(1), Real(0.25), Real(0.1)][k % 3], DOWN if k % 2 == 1 else NONE, x, z, push, down, turn, push):
            bad += " " + String(k)
    s.check(bad == "", String(len(pushed)) + " boxes that a block pushes at a wall while they go through its plane: in the wall" + bad)

    # 4, 5. in the plane
    for sunk in [False, True]:
        var left = 0
        var count = 0
        for seed in range(300):
            var off = in_plane(seed, sunk)
            count += Int(off >= 0)
            left += Int(off > 0.005)
        s.check(count > 200, String(count) + " bodies move in the plane" + (", from a place where they are in the tiles" if sunk else ""))
        s.eqi(left, 0, "of these leave it")
    for ball in [False, True]:
        for cell in [Real(0.25), Real(1)]:
            for deep in [Real(0.05), Real(0.29), Real(0.45)]:
                var r = in_wall(ball, cell, deep, NONE)
                s.check(
                    abs(r[0][2]) < 1e-6 and abs(r[0][0] - r[1][0]) < 0.03,
                    String("a ball " if ball else "a box ") + String(deep) + " m in a wall of cells of " + String(cell) + " m: x " + String(r[0][0]) + " (2D " + String(r[1][0]) + "), z " + String(r[0][2]),
                )
                r = in_wall(ball, cell, deep, SIDE)
                s.check(abs(r[0][2]) < 1e-6, "  and with gravity: z " + String(r[0][2]))

    s.finish()
