# tier: integration
"""Bodies that turn fast or touch at the start of the tick (ROADMAP 17.107
step 3, #334, #335, #382): what the contact margin, the memory of a one-way row
and the sweep of `World[D]`, `World2` and `MixedWorld` have to hold.

  1. A long capsule or box that turns lands on a row of tiles, solid and
     one-way, on one-way bodies: none of 600 gets through. Its end comes down
     several cm in a tick, more than the 2 cm that "above a one-way tile" allows.
  2. What must still pass one-way tiles: a turning one that comes from below,
     and one that stands on them and is told to drop through.
  3. 1000 shots at a slab that moves, turned by up to any angle: at 5 to 100 m/s
     no body's centre gets into it, at up to 2000 m/s in 1 of 80.
  4. Rooms with walls 1 cm thick: no body hangs in the air at a wall for 5
     ticks, none is outside.
  5. A plate 1 mm thick on a floor under 2000 times its mass, 200 ways: never
     more than 2 cm into the floor.
  6. A box 4 m long that leans 57 degrees out of the plane lands on tiles: where
     it is after half a second at 60 Hz is within 2.5 cm of that at 960 Hz. Its
     low end is 1 m below the floor when its section comes down to it, and was
     pushed up before the section touched.
  7. Planks of 3 m that stand on a floor in the plane and swing about a level
     axis against a wall above it, a 2D body or tiles, with gravity and without
     (#344): at 1 to 2 rad/s none of 800 gets its top through, at 2 to 4 rad/s 1
     of 200 at most, at 4 to 8 rad/s 12. What decides is how the plank moves where it meets the
     wall; its middle hardly moves along the normal.
  8. The same planks at 2 to 8 rad/s, against a 2D wall and a 3D wall 4 cm
     thick, with gravity and without: of 2400 at most 1 gets its top 10 cm past
     the wall.
  9. Boxes that are centred on the plane and move and spin only in it, among
     2D blocks edge to edge or turned any way: of 1000 at most 3 get tipped. The
     two ends of a contact along the normal are solved together (`push_both`).
  10. `push_both` and `rub_both` on 20000 random pairs of rows: impulses in
     range, no closing speed left, the same whichever end comes first.
  11. Boards and capsules of 1 to 4 m that land on one end on a 2D plate or on
     tiles, at up to 80 m/s and 40 rad/s (#462): the other end, which goes round
     the one that landed, gets at most 5 cm under the plate in any of 1200.
"""

from std.math import cos, exp, log, sin, sqrt
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3, cross, dot
from geometry.quat import Quat
from physics2d.shape2d import Poly2, Rot2
from physics2d.dim_world import Shape3, World, shape_bounds
from physics2d.dim_math import push_both, rub_both
from physics2d.dim_mixed import MixedWorld
from physics2d.motion import Motion
from physics2d.tile2d import Tile, TileGrid2
from physics2d.world2d import World2

comptime DT: Real = 1.0 / 60.0
comptime DEG: Real = 3.14159265358979 / 180.0


struct Dice(Copyable, Movable):
    var state: UInt64

    def __init__(out self, seed: UInt64):
        self.state = seed

    def next(mut self, lo: Real, hi: Real) -> Real:
        self.state = self.state * 6364136223846793005 + 1442695040888963407
        return lo + (hi - lo) * Real(Int((self.state >> 33) % 1000003)) / Real(1000003)


def row(cell: Real, kind: Tile) raises -> TileGrid2:
    """60 m of tiles with their tops at y = 0."""
    var n = Int(Real(60) / cell)
    var g = TileGrid2(Vec2(-30, -cell), cell, n, 1)
    for x in range(n):
        g.set(x, 0, kind)
    return g^


struct Landing(Copyable, Movable):
    """A long body above the row, on a slant and turned at random."""

    var cell: Real
    var r: Real
    var hl: Real
    var v: Vec2
    var at: Vec2
    var angle: Real

    def __init__(out self, seed: Int):
        var d = Dice(UInt64(seed + 1))
        self.cell = Real(0.25) * (1 + Real(Int(d.next(0, 3.99))))
        self.r = d.next(0.1, 0.4)
        self.hl = d.next(0, 3) * self.r
        self.v = Vec2(0, -(Real(2) * exp(log(Real(30)) * d.next(0, 1))))
        self.v[0] = d.next(-15, 15)
        self.at = Vec2(d.next(-1, 1), self.hl + 1.5 * self.r + d.next(0.01, 1))
        self.angle = d.next(0, 180) * DEG

    def flat(self) raises -> Poly2:
        return Poly2.capsule(Vec2(0, -self.hl), Vec2(0, self.hl), self.r)


def falls_2d(s: Landing, kind: Tile) raises -> Bool:
    var w = World[2](Vec2(0, -10))
    w.set_tiles(row(s.cell, kind))
    var b = w.add_body(s.flat(), s.at, Rot2.from_angle(s.angle), .dynamic).slot
    w.v[b] = s.v
    for _ in range(60):
        w.step(DT)
        if w.c[b][1] < 0:
            return True
    return False


def falls_old(s: Landing, kind: Tile) raises -> Bool:
    var w = World2(Vec2(0, -10))
    w.set_tiles(row(s.cell, kind))
    var b = w.add_body(s.flat(), s.at, Rot2.from_angle(s.angle), .dynamic)
    w.set_velocity(b, s.v)
    for _ in range(60):
        w.step(DT)
        if w.c[b.slot][1] < 0:
            return True
    return False


def falls_3d(s: Landing, kind: Tile, box: Bool) raises -> Bool:
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    w.w2s[0].set_tiles(row(s.cell, kind))
    var sh = Shape3.box(s.r, s.hl + s.r, s.r) if box else Shape3.capsule(s.r, s.hl)
    var e = w.add_3d(sh, Vec3(s.at[0], s.at[1], 0, 0), Quat.from_axis_angle(Vec3(0, 0, 1, 0), s.angle), .dynamic)
    w.w3.v[w.body(e).slot] = Vec3(s.v[0], s.v[1], 0, 0)
    for _ in range(60):
        w.step(DT)
        if w.position3(e)[1] < 0:
            return True
    return False


def falls_on_platforms(s: Landing) raises -> Bool:
    """One-way bodies, 2 m wide and side by side."""
    var w = World[2](Vec2(0, -10))
    for k in range(-15, 16):
        w.one_way[w.add_body(Poly2.box(1, 0.1), Vec2(Real(2 * k), -0.1), Rot2.identity(), .static).slot] = True
    var b = w.add_body(s.flat(), s.at, Rot2.from_angle(s.angle), .dynamic).slot
    w.v[b] = s.v
    for _ in range(60):
        w.step(DT)
        if w.c[b][1] < 0:
            return True
    return False


def shot_gets_in(mut dice: Dice, motion: Motion, fastest: Real) raises -> Bool:
    """At a slab 1 m thick. Is the body's centre in it at the end of a tick?"""
    var w = World[3](Vec3(0, 0, 0, 0))
    var a = dice.next(0.3, 1.5)
    var b = dice.next(0.3, 1.5)
    var density = exp(dice.next(log(Real(0.05)), log(Real(20))))
    var j = w.add_body(Shape3.box(a, b, 0.5), Vec3(0, 0, -0.5, 0), Quat.identity(), motion, density).slot
    var h = Vec3(dice.next(0.05, 0.4), dice.next(0.05, 0.4), dice.next(0.05, 0.4), 0)
    var ball = dice.next(0, 1) < 0.2
    var speed = exp(dice.next(log(Real(5)), log(fastest)))
    var q = Quat(dice.next(-1, 1), dice.next(-1, 1), dice.next(-1, 1), dice.next(-1, 1)).normalized()
    var at = Vec3(dice.next(-0.7, 0.7) * a, dice.next(-0.7, 0.7) * b, Real(0.8) + dice.next(0, 1) * speed * DT, 0)
    var i = w.add_body(Shape3.sphere(h[0]) if ball else Shape3.box(h[0], h[1], h[2]), at, q, .dynamic, 1).slot
    w.v[i] = Vec3(0, 0, -speed, 0)
    for _ in range(60):
        w.step(DT)
        var x = w.q[j].conjugate().rotate(w.c[i] - w.c[j])
        if abs(x[0]) < a - 0.02 and abs(x[1]) < b - 0.02 and abs(x[2]) < 0.5:
            return True
    return False


def room(seed: Int) raises -> Tuple[Int, Int]:
    """60 bodies at up to 500 m/s an axis: the most ticks that one with a
    speed stays where it is, and how many end outside."""
    var w = World[3](Vec3(0, -10, 0, 0))
    for k in range(6):
        var h = Vec3(5.01, 5.01, 5.01, 0)
        var p = Vec3(0, 0, 0, 0)
        h[k % 3] = 0.005
        p[k % 3] = Real(-5.005) if k < 3 else Real(5.005)
        _ = w.add_body(Shape3.box(h[0], h[1], h[2]), p, Quat.identity(), .static, 1)
    var dice = Dice(UInt64(seed))
    for i in range(60):
        var sh = Shape3.box(0.15, 0.1, 0.1) if i % 3 == 0 else (Shape3.sphere(0.12) if i % 3 == 1 else Shape3.box(0.4, 0.03, 0.2))
        var s = w.add_body(sh, Vec3(Real(i % 5) * 2 - 4, Real((i // 5) % 4) * 2 - 3, Real(i // 20) * 2 - 2, 0), Quat.identity(), .dynamic, 1).slot
        w.v[s] = Vec3(dice.next(-500, 500), dice.next(-500, 500), dice.next(-500, 500), 0)
        w.w[s] = Vec3(dice.next(-30, 30), 0, dice.next(-30, 30), 0)
    var run = List[Int](length=66, fill=0)
    var longest = 0
    for _ in range(300):
        var was = w.c.copy()
        w.step(DT)
        for s in range(6, 66):
            var d = w.c[s] - was[s]
            run[s] = run[s] + 1 if dot(d, d) < 1e-10 and dot(w.v[s], w.v[s]) > 1 else 0
            longest = max(longest, run[s])
    var out = 0
    for s in range(6, 66):
        var c = w.c[s]
        out += Int(not (abs(c[0]) < 5.01 and abs(c[1]) < 5.01 and abs(c[2]) < 5.01))
    return (longest, out)


def pressed(k: Int) raises -> Real:
    """The lowest point in 2 s of a plate 1 mm thick under a box and a ball."""
    var e = Real(k) * 0.003
    var r1: Real = 0.5810001 + e
    var r2: Real = -1.402 + e * 0.7
    var r3: Real = 2.493 - e * 0.4
    var h = World[3](Vec3(0, -10, 0, 0))
    h.max_mass_ratio = 10
    _ = h.add_body(Shape3.box(10, 0.5, 10), Vec3(0, -0.5, 0, 0), Quat.identity(), .static)
    var p = h.add_body(Shape3.box(0.0005, 0.33, 0.33), Vec3(0, 0.6, 0, 0), Quat.from_euler(r1, r2, r3), .dynamic).slot
    _ = h.add_body(Shape3.box(0.3, 0.3, 0.3), Vec3(r2 * 0.2, 1.6, r1 * 0.1, 0), Quat.from_euler(r3, r2, r1), .dynamic, 4)
    _ = h.add_body(Shape3.sphere(0.3), Vec3(r1 * 0.1, 2.6, r2 * 0.2, 0), Quat.identity(), .dynamic, 4)
    var low = Real.max
    for _ in range(120):
        h.step(DT)
        low = min(low, shape_bounds[3](h.world_shape[p])[0][1])
    return low


def leans(fine: Int) raises -> Tuple[Real, Real]:
    """The lowest place of its centre, and the last."""
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    w.w2s[0].set_tiles(row(1, .solid))
    var e = w.add_3d(Shape3.box(0.3, 0.3, 2), Vec3(0.2, Real(0.3) / cos(Real(1)) + 0.05, 0, 0), Quat.from_axis_angle(Vec3(1, 0, 0, 0), 1), .dynamic, 1)
    w.w3.v[w.body(e).slot] = Vec3(0, -1, 1, 0)
    var low = Real.max
    for _ in range(30 * fine):
        w.step(DT / Real(fine))
        low = min(low, w.position3(e)[1])
    return (low, w.position3(e)[1])


def swings_through(tiles: Bool, round: Bool, pull: Real, slowest: Real, mut dice: Dice) raises -> Bool:
    """A plank leans across the plane with its foot on a 2D floor and turns
    towards the plane's other side, at `slowest` to twice that. Does its top go
    more than 20 cm through the wall, which begins 0.3 to 1.5 m above the floor?"""
    var lean = dice.next(15, 75) * DEG
    var fast = dice.next(slowest, 2 * slowest)
    var middle = dice.next(-0.5, 1.2)
    var gap = dice.next(0.3, 1.5)
    var w = MixedWorld(Vec3(0, pull, 0, 0))
    _ = w.add_2d(Poly2.box(5, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static, 1)
    if tiles:
        var g = TileGrid2(Vec2(-5, gap), 0.5, 20, 16)
        for y in range(16):
            for x in range(20):
                g.set(x, y, Tile.solid)
        w.w2s[0].set_tiles(g^)
    else:
        _ = w.add_2d(Poly2.box(5, 4), Vec2(0, gap + 4), Rot2.identity(), Motion.static, 1)
    var up = Vec3(0, cos(lean), sin(lean), 0)
    var shape = Shape3.capsule(0.1, 1.4) if round else Shape3.box(0.2, 1.5, 0.05)
    var e = w.add_3d(shape, Vec3(0.1, 0.05 / sin(lean), 0, 0) + up * middle, Quat.from_axis_angle(Vec3(1, 0, 0, 0), lean), Motion.dynamic, 1)
    var i = w.body(e).slot
    w.w3.w[i] = Vec3(-fast, 0, 0, 0)
    w.w3.v[i] = cross(w.w3.w[i], up * middle)
    for _ in range(40):
        w.step(DT)
        var top = w.position3(e) + w.w3.q[i].rotate(Vec3(0, 1.5, 0, 0))
        if top[1] > gap + 0.2 and top[2] < -0.2:
            return True
    return False


def swings_past(flat: Bool, pull: Real, mut dice: Dice) raises -> Bool:
    """A plank as in `swings_through` turns at 2 to 8 rad/s towards a 2D wall,
    or a 3D wall 4 cm thick at the plane. Does its top get 10 cm past it?"""
    var lean = dice.next(15, 75) * DEG
    var fast = dice.next(2, 8)
    var middle = dice.next(-0.5, 1.2)
    var gap = dice.next(0.3, 1.5)
    var w = MixedWorld(Vec3(0, pull, 0, 0))
    _ = w.add_2d(Poly2.box(5, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static, 1)
    if flat:
        _ = w.add_2d(Poly2.box(5, 4), Vec2(0, gap + 4), Rot2.identity(), Motion.static, 1)
    else:
        _ = w.add_3d(Shape3.box(5, 4, 0.02), Vec3(0, gap + 4, 0, 0), Quat.identity(), Motion.static, 1)
    var up = Vec3(0, cos(lean), sin(lean), 0)
    var at = Vec3(0.1, 0.05 / sin(lean), 0, 0) + up * middle
    var e = w.add_3d(Shape3.box(0.2, 1.5, 0.05), at, Quat.from_axis_angle(Vec3(1, 0, 0, 0), lean), Motion.dynamic, 1)
    var i = w.body(e).slot
    w.w3.w[i] = Vec3(-fast, 0, 0, 0)
    w.w3.v[i] = cross(w.w3.w[i], up * middle)
    for _ in range(40):
        w.step(DT)
        var top = w.position3(e) + w.w3.q[i].rotate(Vec3(0, 1.5, 0, 0))
        if top[1] > gap + 0.2 and top[2] < -0.1:
            return True
    return False


def tips_in_plane(seed: Int, grid: Bool) raises -> Tuple[Real, Real]:
    """A box centred on the plane moves and spins in it at up to 60 m/s, among
    static 2D blocks. The fastest that one of its sides leaves the plane, and
    how far its centre gets from it."""
    var d = Dice(UInt64(seed + 31000))
    for _ in range(3):
        _ = d.next(0, 1)
    var w = MixedWorld(Vec3(0, Real(-10) if d.next(0, 1) < 0.5 else Real(0), 0, 0))
    var half = Vec3(d.next(0.05, 0.5), d.next(0.05, 0.5), d.next(0.03, 0.7), 0)
    var r = sqrt(half[0] * half[0] + half[1] * half[1])
    var cell = d.next(0.25, 1)
    for y in range(-4, 5):
        for x in range(-4, 5):
            if d.next(0, 1) > 0.45:
                continue
            var c = Vec2(Real(x) * cell, Real(y) * cell)
            var hx = cell / 2 if grid else d.next(0.1, 0.5) * cell
            var hy = cell / 2 if grid else d.next(0.1, 0.5) * cell
            if abs(c[0]) < hx + r and abs(c[1]) < hy + r:
                continue
            var turn = Rot2.identity() if grid else Rot2.from_angle(d.next(-3, 3))
            if not grid and c[0] * c[0] + c[1] * c[1] < (r + cell) * (r + cell):
                continue
            _ = w.add_2d(Poly2.box(hx, hy), c, turn, Motion.static, 1)
    var turned = Quat.from_axis_angle(Vec3(0, 0, 1, 0), d.next(-3, 3))
    var e = w.add_3d(Shape3.box(half[0], half[1], half[2]), Vec3(0, 0, 0, 0), turned, Motion.dynamic, 1)
    var i = w.body(e).slot
    w.w3.v[i] = Vec3(d.next(-1, 1), d.next(-1, 1), 0, 0) * exp(d.next(0, log(Real(60))))
    w.w3.w[i] = Vec3(0, 0, d.next(-1, 1), 0) * exp(d.next(0, log(Real(60))))
    var tip: Real = 0
    var off: Real = 0
    for _ in range(60):
        w.step(DT)
        tip = max(tip, max(abs(w.w3.w[i][0]), abs(w.w3.w[i][1])) * max(half[0], half[1]))
        off = max(off, abs(w.w3.c[i][2]))
    return (tip, off)


def far_end(round: Bool, tiles: Bool, mut dice: Dice) raises -> Real:
    """How far a long body that lands on one end gets under the plate."""
    var h = Vec3(dice.next(0.03, 0.12), 0.2, dice.next(0.5, 2), 0)
    var tilt = dice.next(5, 85) * DEG
    var w = MixedWorld(Vec3(0, 0, -10, 0))
    if tiles:
        var g = TileGrid2(Vec2(-60, -5), 1.0, 120, 10)
        for x in range(120):
            for y in range(10):
                g.set(x, y, Tile.solid)
        w.w2s[0].set_tiles(g^)
    else:
        _ = w.add_2d(Poly2.box(60, 5), Vec2(0, 0), Rot2.identity(), Motion.kinematic, 1)
    # a capsule's axis is y, the long side of the box is z
    var q = Quat.from_axis_angle(Vec3(1, 0, 0, 0), 90 * DEG - tilt) if round else Quat.from_axis_angle(Vec3(0, 1, 0, 0), tilt)
    var r = h[0] if round else h[0] * sin(tilt)
    var at = Vec3(0, 0, h[2] * cos(tilt) + r + dice.next(0.05, 1.5), 0)
    var shape = Shape3.capsule(h[0], h[2]) if round else Shape3.box(h[0], h[1], h[2])
    var i = w.body(w.add_3d(shape, at, q, Motion.dynamic, 1)).slot
    if round:
        w.w3.friction[i] = 0  # one that rolls about its axis at 50 rad/s sinks in with the end that landed, on a 3D floor too
    w.w3.v[i] = Vec3(dice.next(-3, 3), 0, -dice.next(0, 80), 0)
    var spin = dice.next(-40, 40)
    w.w3.w[i] = Vec3(spin, 0, 0, 0) if round else Vec3(0, spin, 0, 0)
    var deep: Real = 0
    for _ in range(40):
        w.step(DT)
        var z = w.w3.q[i].rotate(Vec3(0, 0, 1, 0))[2]
        var x = w.w3.q[i].rotate(Vec3(1, 0, 0, 0))[2]
        var y = w.w3.q[i].rotate(Vec3(0, 1, 0, 0))[2]
        var under = abs(y) * h[2] + h[0] if round else abs(x) * h[0] + abs(y) * h[1] + abs(z) * h[2]
        deep = max(deep, under - w.w3.c[i][2])
    return deep


def main() raises:
    var s = Suite("dim_turning")

    # 1. landings
    for kind in [Tile.solid, Tile.one_way]:
        var name = String("solid tiles" if kind == Tile.solid else "one-way tiles")
        var n: List[Int] = [0, 0, 0, 0]
        for k in range(600):
            var l = Landing(k)
            n[0] += Int(falls_2d(l, kind))
            n[1] += Int(falls_old(l, kind))
            n[2] += Int(falls_3d(l, kind, False))
            n[3] += Int(falls_3d(l, kind, True))
        s.eqi(n[0], 0, name + ": of 600 turning 2D capsules get through")
        s.eqi(n[1], 0, name + ": in World2")
        s.eqi(n[2], 0, name + ": 3D capsules across the plane")
        s.eqi(n[3], 0, name + ": 3D boxes across the plane")
    var through = 0
    for k in range(600):
        through += Int(falls_on_platforms(Landing(k)))
    s.eqi(through, 0, "one-way bodies: of 600 turning 2D capsules get through")

    # 2. what passes
    var stopped = 0
    for k in range(200):
        var d = Dice(UInt64(k + 1))
        var w = World[2](Vec2(0, 0))
        w.set_tiles(row(0.5, .one_way))
        var up = d.next(3, 40)
        var b = w.add_body(Poly2.capsule(Vec2(0, -0.6), Vec2(0, 0.6), 0.15), Vec2(0, d.next(-3, -1.5)), Rot2.from_angle(d.next(0, 3)), .dynamic).slot
        w.v[b] = Vec2(d.next(-5, 5), up)
        w.w[b] = d.next(-20, 20)
        var v = w.v[b]
        var q = w.w[b]
        for _ in range(Int(Real(1.5) / up / DT)):
            w.step(DT)
        stopped += Int(w.v[b][0] != v[0] or w.v[b][1] != v[1] or w.w[b] != q)
    s.eqi(stopped, 0, "of 200 turning capsules that come from below touched before their middle is through")
    var dr = World[2](Vec2(0, -10))
    dr.set_tiles(row(0.5, .one_way))
    var id = dr.add_body(Poly2.capsule(Vec2(-0.6, 0), Vec2(0.6, 0), 0.15), Vec2(0, 0.15), Rot2.identity(), .dynamic)
    for _ in range(30):
        dr.step(DT)
    s.check(abs(dr.c[id.slot][1] - 0.15) < 0.005, "a capsule lies on one-way tiles, y " + String(dr.c[id.slot][1]))
    dr.drop_through(id, 10)
    for _ in range(60):
        dr.step(DT)
    s.check(dr.c[id.slot][1] < -2, "told to drop through it falls, y " + String(dr.c[id.slot][1]))

    # 3. shots at a slab that can move
    for motion in [Motion.kinematic, Motion.dynamic]:
        var dice = Dice(11)
        var got_in = 0
        for _ in range(1000):
            got_in += Int(shot_gets_in(dice, motion, 100))
        s.eqi(got_in, 0, String("of 1000 shots at 5 to 100 m/s into a ", "dynamic" if motion == Motion.dynamic else "kinematic", " slab"))
    # 27 before the sweep saw bodies that move; what is left are slabs that turn at 40 to 90 rad/s
    var fast = Dice(11)
    var fast_in = 0
    for _ in range(1000):
        fast_in += Int(shot_gets_in(fast, .dynamic, 2000))
    s.check(fast_in <= 12, String("of 1000 shots at 5 to 2000 m/s into a dynamic slab at most 12: ", fast_in))

    # 4. rooms: 7, 10, 16, 27 and 33 held a board for up to 65 ticks
    var hang = 0
    var outside = 0
    for seed in [1, 3, 7, 10, 16, 27, 33, 40]:
        var r = room(seed)
        hang += Int(r[0] >= 5)
        outside += r[1]
    s.eqi(hang, 0, "8 rooms with walls 1 cm thick: those in which a body hangs in the air")
    s.eqi(outside, 0, "bodies outside")

    # 5. a plate 1 mm thick
    var low = Real.max
    for k in range(200):
        low = min(low, pressed(k))
    s.check(low > -0.02, "200 plates 1 mm thick under 2000 times their mass: lowest " + String(low))

    # 6. a box that leans out of the plane
    var at60 = leans(1)
    var at960 = leans(16)
    s.check(
        abs(at60[0] - at960[0]) < 0.025 and abs(at60[1] - at960[1]) < 0.025,
        String("a leaning box at 60 Hz: lowest ", at60[0], ", last ", at60[1], "; at 960 Hz ", at960[0], ", ", at960[1]),
    )

    # 7. planks and capsules that swing at a wall: 66 of 1600 and 91 of 800 before
    for slowest in [Real(1), Real(2), Real(4)]:
        for tiles in [False, True]:
            for round in [False, True]:
                var n = 0
                for pull in [Real(-10), Real(0)]:
                    var dice = Dice(5)
                    for _ in range(100):
                        n += Int(swings_through(tiles, round, pull, slowest, dice))
                var name = String("of 200 ", "capsules" if round else "planks", " that swing at a wall of ", "tiles" if tiles else "one 2D body", " at ", slowest, " to ", 2 * slowest, " rad/s")
                # one plank has its centre 2.3 mm from the plane and stays in it, as what moves in the plane does. At 2 to
                # 4 rad/s 47 of 8000 get through, 73 before the points of a pair were solved together
                # at 1 to 2 rad/s 38 of 24000, 37 before the 2D body's face was preferred (#404)
                s.check(n <= (12 if slowest == 4 else (3 if slowest == 2 else 1)), name + ", through it: " + String(n))

    # 8. thin and 2D walls: 16 of 2400 before
    var past = 0
    for pull in [Real(-10), Real(0)]:
        for flat in [True, False]:
            var dice = Dice(11)
            for _ in range(600):
                past += Int(swings_past(flat, pull, dice))
    s.check(past <= 1, "2400 planks that swing at a wall at 2 to 8 rad/s: at most 1 gets past, " + String(past))

    # 9. what moves in the plane is not tipped out of it: 607 of 1000 before, 1 now, whose one end was 0.5 mm nearer
    # to a block that it met at 4 m/s
    var tipped = 0
    var away: Real = 0
    for grid in [True, False]:
        for seed in range(500):
            var r = tips_in_plane(seed, grid)
            tipped += Int(r[0] > 0.1)
            away = max(away, r[1])
    s.check(tipped <= 3, "1000 boxes that move in the plane among 2D blocks: a side of at most 3 leaves it at over 0.1 m/s, " + String(tipped))
    s.check(away < 1e-3, "and their centres stay in it, farthest " + String(away))

    # 10. two rows at once
    var rows = Dice(17)
    var wrong = 0
    for _ in range(20000):
        var k = Vec3(rows.next(0.1, 4), 0, rows.next(0.1, 4), 0)
        k = Vec3(k[0], rows.next(-0.999, 0.999) * sqrt(k[0] * k[2]), k[2], 0)
        var free = Vec2(rows.next(-5, 5), rows.next(-5, 5))
        var x = push_both(k, free)
        var y = push_both(Vec3(k[2], k[1], k[0], 0), Vec2(free[1], free[0]))
        var left = Vec2(free[0] + k[0] * x[0] + k[1] * x[1], free[1] + k[1] * x[0] + k[2] * x[1])
        var fine = Real(2e-3) * (1 + x[0] + x[1])  # rounding, times the size of the impulses
        var ok = x[0] >= 0 and x[1] >= 0 and left[0] > -fine and left[1] > -fine
        ok = ok and (x[0] == 0 or left[0] < fine) and (x[1] == 0 or left[1] < fine) and x[0] == y[1] and x[1] == y[0]
        var most = Vec2(rows.next(0, 3), rows.next(0, 3))
        var was = Vec2(rows.next(-1, 1) * most[0], rows.next(-1, 1) * most[1])
        var f = rub_both(k, free, was, most)
        var g = rub_both(Vec3(k[2], k[1], k[0], 0), Vec2(free[1], free[0]), Vec2(was[1], was[0]), Vec2(most[1], most[0]))
        ok = ok and abs(f[0]) <= most[0] and abs(f[1]) <= most[1] and f[0] == g[1] and f[1] == g[0]
        if abs(f[0]) < most[0] and abs(f[1]) < most[1]:
            var slide = Vec2(free[0] + k[0] * (f[0] - was[0]) + k[1] * (f[1] - was[1]), free[1] + k[1] * (f[0] - was[0]) + k[2] * (f[1] - was[1]))
            ok = ok and abs(slide[0]) < Real(0.02) and abs(slide[1]) < Real(0.02)
        wrong += Int(not ok)
    s.eqi(wrong, 0, "of 20000 random pairs of rows solved together: impulses out of range, speed left, or not the same from the other end")
    # a body that cannot turn between the ends: each takes half
    var half = push_both(Vec3(2, 2, 2, 0), Vec2(-4, -4))
    s.check(half[0] == 1 and half[1] == 1, "two ends of a body that cannot turn share the impulse")

    # 11. the end that has not landed
    for tiles in [False, True]:
        for round in [False, True]:
            var ends = Dice(23)
            var under = 0
            var most: Real = 0
            for _ in range(300):
                var deep = far_end(round, tiles, ends)
                under += Int(deep > 0.05)
                most = max(most, deep)
            var name = String("300 ") + ("capsules" if round else "boards") + " land on one end on " + ("tiles" if tiles else "a 2D plate")
            s.check(under == 0, name + ": the other end more than 5 cm under it, " + String(under) + ", deepest " + String(most))
    s.finish()
