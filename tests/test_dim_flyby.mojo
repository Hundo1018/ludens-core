# tier: integration
"""Balls that fly past other bodies of the same `World[D]` (ROADMAP 17.107,
#300). dt = 1/60, no gravity.

A contact is made at the start of the tick for all that may touch within it.
Its normal is the one of that moment, and the solver took a ball that would
go by for one that comes: at 30 m/s, 2 cm beside a box, it left with 12.7 m/s
to the side.

  1. The table of the issue: a ball past a ball and past a box, 2 to 300 m/s,
     gaps of 1 mm to 50 cm, 16 phases of the tick: no speed to the side.
  2. Random ones, D = 2 and 3: past balls, boxes, capsules and tiles, that
     stand, move and turn, at 2 to 300 m/s. What the free way keeps 3 cm away
     is not touched; what it brings 3 cm too near is. `World2` touches the
     same ones.
  3. What must keep its contact: a ball let go up to 20 cm above the floor
     (gravity brings it there within the tick), and balls that drift together
     when a fast one hits the row (one that does not arrive in this tick does
     not go by).
  4. A long bar that turns into the ball's way.
  5. Tiles: a ball that passes a ledge and lands on the floor.
  6. Balls that come slanting down on a row of one-way tiles, or of one-way
     bodies, stay on it, in `World[D]` and `World2`.
"""

from std.math import cos, sin, sqrt, exp, log
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3, dot
from geometry.quat import Quat
from geometry.gjk_distance import convex_distance
from physics2d.shape2d import Poly2, Rot2, len2, dot2
from physics2d.dim_world import Shape3, World, shape_place
from physics2d.flyby import outside
from physics2d.motion import Motion
from physics2d.world2d import World2
from physics2d.tile2d import Tile, TileGrid2

comptime DT: Real = 1.0 / 60.0


struct Dice(Copyable, Movable):
    var s: UInt64

    def __init__(out self, seed: UInt64):
        self.s = seed * 0x9E3779B97F4A7C15 + 0x1234567

    def next(mut self, lo: Real, hi: Real) -> Real:
        self.s ^= self.s << 13
        self.s ^= self.s >> 7
        self.s ^= self.s << 17
        return lo + (hi - lo) * Real(Float64(self.s >> 11) * (1.0 / 9007199254740992.0))

    def fast(mut self, lo: Real, hi: Real) -> Real:
        return exp(self.next(log(lo), log(hi)))


def past_ball_3d(v: Real, gap: Real, phase: Real, box: Bool) raises -> Real:
    var w = World[3](Vec3(0, 0, 0, 0))
    _ = w.add_body(Shape3.box(0.5, 0.5, 0.5) if box else Shape3.sphere(0.5), Vec3(0, 0, 0, 0), Quat.identity(), Motion.static, 1)
    var a = w.add_body(Shape3.sphere(0.5), Vec3(-3 - v * DT * phase, 1 + gap, 0, 0), Quat.identity(), Motion.dynamic, 1).slot
    w.v[a] = Vec3(v, 0, 0, 0)
    for _ in range(Int(8 / (v * DT)) + 2):
        w.step(DT)
    return abs(w.v[a][1])


def past_ball_2d(v: Real, gap: Real, phase: Real, box: Bool) raises -> Real:
    var w = World[2](Vec2(0, 0))
    var o = Vec2(0, 0)
    _ = w.add_body(Poly2.box(0.5, 0.5) if box else Poly2.circle(o, 0.5), o, Rot2.identity(), Motion.static, 1)
    var a = w.add_body(Poly2.circle(o, 0.5), Vec2(-3 - v * DT * phase, 1 + gap), Rot2.identity(), Motion.dynamic, 1).slot
    w.v[a] = Vec2(v, 0)
    for _ in range(Int(8 / (v * DT)) + 2):
        w.step(DT)
    return abs(w.v[a][1])


def random_2d(mut dice: Dice, kind: Int) raises -> Tuple[Real, Bool, Bool]:
    """A circle past a circle (0), a box (1), a capsule (2)
    or 4 x 4 tiles (3): how far does the free way keep it away, was it touched,
    and was it in `World2`?"""
    var r = dice.next(0.1, 0.6)
    var o = Vec2(0, 0)
    var other = Poly2.circle(o, 1) if kind == 0 else Poly2.box(1, 1)
    if kind == 2:
        other = Poly2.capsule(Vec2(-0.9, -0.3), Vec2(0.9, 0.3), 0.3)
    var turn = dice.next(-10, 10) if kind < 3 else Real(0)
    var u = Vec2(dice.next(-10, 10), dice.next(-10, 10)) if kind < 3 else o
    var start_turn = dice.next(-3, 3) if kind < 3 else Real(0)
    var a = dice.next(-3.14, 3.14)
    var way = Vec2(cos(a), sin(a))
    var fast = dice.fast(2, 300)
    var when = dice.next(1.7, 4) / fast + dice.next(0, 1) * DT
    var at = Vec2(-way[1], way[0]) * dice.next(-2.6, 2.6)
    var v = way * fast
    var w = World[2](o)
    var old = World2(o)
    var p0 = at - v * when
    if kind == 3:
        var g = TileGrid2(Vec2(-1, -1), 0.5, 4, 4)
        for k in range(16):
            g.kinds[k] = Tile.solid
        w.set_tiles(g.copy())
        old.set_tiles(g^)
    else:
        var b = w.add_body(other, u * -when, Rot2.from_angle(start_turn - turn * when), Motion.kinematic, 1).slot
        w.v[b] = u
        w.w[b] = turn
        old.set_velocity(old.add_body(other, u * -when, Rot2.from_angle(start_turn - turn * when), Motion.kinematic, 1), u, turn)
    var i = w.add_body(Poly2.circle(o, r), p0, Rot2.identity(), Motion.dynamic, 1).slot
    w.v[i] = v
    var io = old.add_body(Poly2.circle(o, r), p0, Rot2.identity(), Motion.dynamic, 1)
    old.set_velocity(io, v)
    var ticks = Int(2 * when / DT) + 3
    var near: Real = 1e9
    for k in range(ticks * 64):
        var t = Real(k) * DT / 64
        near = min(near, outside(shape_place[2](other, u * (t - when), Rot2.from_angle(start_turn + turn * (t - when))), p0 + v * t))
        if k == 0 and near < r + 0.03:
            return (Real(0), False, False)  # it starts in the other
    var touched = False
    var also = False
    for _ in range(ticks):
        w.step(DT)
        old.step(DT)
        touched = touched or len2(w.v[i] - v) > 0.01
        also = also or len2(old.v[io.slot] - v) > 0.01
    return (near - r, touched, also)


def random_3d(mut dice: Dice, kind: Int) raises -> Tuple[Real, Bool]:
    """A sphere past a sphere (0), a box (1) or a capsule (2)."""
    var r = dice.next(0.1, 0.6)
    var h = Vec3(dice.next(0.3, 1), dice.next(0.3, 1), dice.next(0.3, 1), 0)
    var u = Vec3(dice.next(-10, 10), dice.next(-10, 10), dice.next(-10, 10), 0)
    var turn = dice.next(-10, 10)
    var lean = Quat.from_euler(dice.next(-3, 3), dice.next(-1.5, 1.5), dice.next(-3, 3))
    var axis = lean.rotate(Vec3(0, 0, 1, 0))
    var a = dice.next(-3.14, 3.14)
    var c = dice.next(-1, 1)
    var way = Vec3(cos(a) * sqrt(1 - c * c), sin(a) * sqrt(1 - c * c), c, 0)
    var fast = dice.fast(2, 300)
    var when = dice.next(1.9, 4) / fast + dice.next(0, 1) * DT
    var off = Vec3(dice.next(-2, 2), dice.next(-2, 2), dice.next(-2, 2), 0)
    var at = off - way * dot(off, way)
    var v = way * fast
    var w = World[3](Vec3(0, 0, 0, 0))
    var shape = Shape3.box(h[0], h[1], h[2]) if kind == 1 else (Shape3.capsule(h[0], h[1]) if kind == 2 else Shape3.sphere(h[0]))
    var b = w.add_body(shape, u * -when, Quat.from_axis_angle(axis, -turn * when) * lean, Motion.kinematic, 1).slot
    w.v[b] = u
    w.w[b] = axis * turn
    var i = w.add_body(Shape3.sphere(r), at - v * when, Quat.identity(), Motion.dynamic, 1).slot
    w.v[i] = v
    var ticks = Int(2 * when / DT) + 3
    var near: Real = 1e9
    for k in range(ticks * 64):
        var t = Real(k) * DT / 64 - when
        var p = at + v * t - u * t
        if kind > 0:
            var q = (Quat.from_axis_angle(axis, turn * t) * lean).conjugate().rotate(p)
            var line = kind == 2  # what is within h[0] of a line
            var d = Vec3(abs(q[0]) if line else max(abs(q[0]) - h[0], 0), max(abs(q[1]) - h[1], 0), abs(q[2]) if line else max(abs(q[2]) - h[2], 0), 0)
            near = min(near, sqrt(dot(d, d)) - (h[0] if line else Real(0)))
        else:
            near = min(near, sqrt(dot(p, p)) - h[0])
        if k == 0 and near < r + 0.03:
            return (Real(0), False)
    var touched = False
    for _ in range(ticks):
        w.step(DT)
        var dv = w.v[i] - v
        touched = touched or sqrt(dot(dv, dv)) > 0.01
    return (near - r, touched)


def let_go(height: Real, three: Bool) raises -> Real:
    """How deep does a ball get that is let go so far above the floor?"""
    var w2 = World[2](Vec2(0, -10))
    var w3 = World[3](Vec3(0, -10, 0, 0))
    _ = w2.add_body(Poly2.box(5, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static, 1)
    _ = w3.add_body(Shape3.box(5, 0.5, 5), Vec3(0, -0.5, 0, 0), Quat.identity(), Motion.static, 1)
    var a = w2.add_body(Poly2.circle(Vec2(0, 0), 0.3), Vec2(0, 0.3 + height), Rot2.identity(), Motion.dynamic, 1).slot
    var b = w3.add_body(Shape3.sphere(0.3), Vec3(0, 0.3 + height, 0, 0), Quat.identity(), Motion.dynamic, 1).slot
    var deep: Real = 0
    for _ in range(30):
        if three:
            w3.step(DT)
            deep = max(deep, 0.3 - w3.c[b][1])
        else:
            w2.step(DT)
            deep = max(deep, 0.3 - w2.c[a][1])
    return deep


def rammed(gap: Real, drift: Real, three: Bool) raises -> Real:
    """Ten balls in a row that drift together, hit by one of five times the
    density at 40 m/s: how far do two get into each other?"""
    var w2 = World[2](Vec2(0, 0))
    var w3 = World[3](Vec3(0, 0, 0, 0))
    var at = List[Int]()
    for q in range(11):
        var x = Real(q) * (0.4 + gap) if q < 10 else Real(-0.5)
        var v = drift * Real(9 - q) / 9 if q < 10 else Real(40)
        var density = Real(1) if q < 10 else Real(5)
        var a = w2.add_body(Poly2.circle(Vec2(0, 0), 0.2), Vec2(x, 0), Rot2.identity(), Motion.dynamic, density).slot
        var b = w3.add_body(Shape3.sphere(0.2), Vec3(x, 0, 0, 0), Quat.identity(), Motion.dynamic, density).slot
        w2.v[a] = Vec2(v, 0)
        w3.v[b] = Vec3(v, 0, 0, 0)
        at.append(b if three else a)
    var most: Real = 0
    for _ in range(10):
        if three:
            w3.step(DT)
        else:
            w2.step(DT)
        for q in range(9):
            most = max(most, 0.4 - (w3.c[at[q + 1]][0] - w3.c[at[q]][0] if three else w2.c[at[q + 1]][0] - w2.c[at[q]][0]))
    return most


def past_bar(mut dice: Dice) raises -> Tuple[Int, Bool]:
    """One tick of a ball at 20 to 200 m/s near a bar 4 m long that turns at
    up to 60 rad/s: does the free way bring it 3 cm too near within the tick
    (-1), or keep it 3 cm away for two (1)? And was it touched?"""
    var bar = Poly2.box(2, 0.05)
    var o = Vec2(0, 0)
    var turn = dice.next(-60, 60)
    var a0 = dice.next(-3, 3)
    var r = dice.next(0.1, 0.4)
    var a = dice.next(-3.14, 3.14)
    var way = Vec2(cos(a), sin(a))
    var v = way * dice.fast(20, 200)
    var at = Vec2(-way[1], way[0]) * dice.next(-2.4, 2.4) - way * dice.next(0, 3)
    var near: Real = 1e9
    var kind = 0
    for k in range(513):
        var t = Real(k) * DT / 256
        near = min(near, outside(shape_place[2](bar, o, Rot2.from_angle(a0 + turn * t)), at + v * t))
        if k == 0 and near < r + 0.03:
            return (0, False)
        if k == 256 and near < r - 0.03:
            kind = -1
    if near > r + 0.03:
        kind = 1
    var w = World[2](o)
    w.w[w.add_body(bar, o, Rot2.from_angle(a0), Motion.kinematic, 1).slot] = turn
    var i = w.add_body(Poly2.circle(o, r), at, Rot2.identity(), Motion.dynamic, 1).slot
    w.v[i] = v
    w.step(DT)
    return (kind, len2(w.v[i] - v) > 0.01)


def past_ledge(v: Real, phase: Real) raises -> Tuple[Real, Real]:
    """A ball falls past a tile, 1 cm beside it, onto a floor of tiles: its
    speed to the side, and its height over the floor at the end."""
    var g = TileGrid2(Vec2(0, 0), 1, 6, 6)
    for x in range(6):
        g.kinds[x] = Tile.solid
    g.kinds[3 * 6 + 1] = Tile.solid
    var w = World[2](Vec2(0, 0))
    w.set_tiles(g^)
    var i = w.add_body(Poly2.circle(Vec2(0, 0), 0.4), Vec2(2.41, 4.3 + v * DT * phase), Rot2.identity(), Motion.dynamic, 1).slot
    w.v[i] = Vec2(0, -v)
    var side: Real = 0
    for _ in range(12):
        w.step(DT)
        side = max(side, abs(w.v[i][0]))
    return (side, w.c[i][1] - 1.4)


def one_way_row(mut dice: Dice, tiles: Bool, old: Bool) raises -> Bool:
    """A ball comes slanting down at up to 60 m/s on a row of one-way tiles or
    one-way bodies: does it get through? `old`: in `World2`."""
    var side = [Real(0.1), Real(0.25), Real(0.5), Real(1)][Int(dice.next(0, 3.999))]
    var r = dice.next(0.05, 0.4)
    var v = Vec2(dice.fast(2, 60), -dice.fast(2, 60))
    var at = Vec2(dice.next(-1, 1), r + dice.next(0.01, 1))
    var n = Int(Real(50) / side) if tiles else Int(Real(16) / side)
    var from_x = Real(-4)
    var g = TileGrid2(Vec2(from_x, -side), side, n, 1)
    for x in range(n):
        g.set(x, 0, Tile.one_way)
    g.friction = 0
    if old:
        var w = World2(Vec2(0, -10))
        if tiles:
            w.set_tiles(g^)
        else:
            for x in range(n):
                var b = w.add_body(Poly2.box(side * 0.5, side * 0.5), Vec2(from_x + (Real(x) + 0.5) * side, -side * 0.5), Rot2.identity(), Motion.static, 1)
                w.one_way[b.slot] = True
        var e = w.add_body(Poly2.circle(Vec2(0, 0), r), at, Rot2.identity(), Motion.dynamic, 1).slot
        w.v[e] = v
        for _ in range(40 if tiles else 12):
            w.step(DT)
        return w.c[e][1] < 0 and w.c[e][0] < from_x + Real(n) * side
    var w = World[2](Vec2(0, -10))
    if tiles:
        w.set_tiles(g^)
    else:
        for x in range(n):
            var b = w.add_body(Poly2.box(side * 0.5, side * 0.5), Vec2(from_x + (Real(x) + 0.5) * side, -side * 0.5), Rot2.identity(), Motion.static, 1)
            w.one_way[b.slot] = True
    var e = w.add_body(Poly2.circle(Vec2(0, 0), r), at, Rot2.identity(), Motion.dynamic, 1).slot
    w.v[e] = v
    for _ in range(40 if tiles else 12):
        w.step(DT)
    return w.c[e][1] < 0 and w.c[e][0] < from_x + Real(n) * side


def main() raises:
    var s = Suite("dim_flyby")

    # 1. the table of the issue
    for box in [False, True]:
        for d in [2, 3]:
            var worst: Real = 0
            var count = 0
            for v in [Real(2), 10, 30, 100, 300]:
                for gap in [Real(0.001), 0.02, 0.05, 0.5]:
                    for k in range(16):
                        var side = past_ball_2d(v, gap, Real(k) / 16, box) if d == 2 else past_ball_3d(v, gap, Real(k) / 16, box)
                        worst = max(worst, side)
                        count += Int(side > 0.01)
            s.check(count == 0, "D = " + String(d) + ", past a " + ("box" if box else "ball") + ": of 320 pushed " + String(count) + ", at most " + String(worst) + " m/s")

    # 2. random ones
    var names = ["2D past a circle", "2D past a box", "2D past a capsule", "2D past tiles", "3D past a ball", "3D past a box", "3D past a capsule"]
    for kind in range(7):
        var dice = Dice(UInt64(40 + kind))
        var free = 0
        var pushed = 0
        var met = 0
        var missed = 0
        var other = 0
        for _ in range(3000):
            var f: Tuple[Real, Bool]
            if kind < 4:
                var g = random_2d(dice, kind)
                f = (g[0], g[1])
                other += Int(g[1] != g[2])
            else:
                f = random_3d(dice, kind - 4)
            if f[0] > 0.03:
                free += 1
                pushed += Int(f[1])
            elif f[0] < -0.03:
                met += 1
                missed += Int(not f[1])
        s.check(free > 500 and pushed == 0, names[kind] + ": of " + String(free) + " that stay 3 cm away pushed " + String(pushed))
        s.check(met > 500 and missed == 0, names[kind] + ": of " + String(met) + " that come 3 cm too near not touched " + String(missed))
        if kind < 4:
            # `World[2]` sweeps against bodies that move as if they did not turn: a corner that passes 2.9 cm away stops
            # one circle; `World2` has no such sweep
            s.check(other <= Int(kind == 1), names[kind] + ": of 3000 World2 touches others: " + String(other))

    # 3. what must keep its contact
    for d in [2, 3]:
        var deep: Real = 0
        for k in range(1, 200):
            deep = max(deep, let_go(Real(k) * 0.001, d == 3))
        s.check(deep < 2e-4, "D = " + String(d) + ": let go 1 to 199 mm above the floor, a ball gets at most " + String(deep) + " m into it")
        var over: Real = 0
        for k in range(100):
            over = max(over, rammed(0.0005 + Real(k % 10) * 0.001, Real(k // 10 + 1) * 0.02, d == 3))
        s.check(over < 0.08, "D = " + String(d) + ": in a row that drifts together and is hit at 40 m/s, balls get at most " + String(over) + " m into each other")

    # 4. a bar that turns
    var dice = Dice(5)
    var free = 0
    var pushed = 0
    var met = 0
    var missed = 0
    for _ in range(6000):
        var f = past_bar(dice)
        free += Int(f[0] == 1)
        pushed += Int(f[0] == 1 and f[1])
        met += Int(f[0] == -1)
        missed += Int(f[0] == -1 and not f[1])
    s.check(free > 2000 and pushed == 0, "past a bar that turns: of " + String(free) + " that stay 3 cm away pushed " + String(pushed))
    # the end of the bar brings no contact where only its turn does (#344)
    s.check(met > 1000 and missed <= 360, "past a bar that turns: of " + String(met) + " that come 3 cm too near not touched in that tick " + String(missed))

    # 5. past a ledge onto the floor
    var side: Real = 0
    var off: Real = 0
    for v in [Real(60), 120, 240]:
        for k in range(16):
            var f = past_ledge(v, Real(k) / 16)
            side = max(side, f[0])
            off = max(off, abs(f[1]))
    s.check(side < 0.01 and off < 0.01, "48 balls past a ledge land on the floor under them: to the side " + String(side) + " m/s, off the floor by " + String(off))
    # 6. one-way rows
    for old in [False, True]:
        var name = String("World2") if old else String("World[2]")
        for tiles in [True, False]:
            var dice = Dice(367)
            var fell = 0
            for _ in range(1000 if tiles else 500):
                fell += Int(one_way_row(dice, tiles, old))
            if tiles:
                s.eqi(fell, 0, name + ": 1000 balls that come slanting down on one-way tiles: get through")
            else:
                # 11 and 15 before balls passed bodies too; without the
                # exception for one-way bodies 19 and 30
                s.check(fell <= 17, name + ": 500 such balls on a row of one-way bodies: get through " + String(fell) + " (at most 17)")

    s.finish()
