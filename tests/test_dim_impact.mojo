# tier: integration
"""What a box does when it lands level (ROADMAP 17.107 step 3; issues #321 and
#332).

  1. Boxes, planks and columns that fall 0.1, 1 and 5 m, exactly level, stay
     level: on a 3D floor, on a plate and a tile map that lie flat, on a 2D
     floor and a row of tiles seen from the side, in `World[2]` and in
     `World2`. The contact points of a pair were solved once each per
     substep, the first took most of the impact, and a column 1 m high that
     fell 1 m got 4.4 rad/s and lay on the floor in the end.
  2. Without gravity, on a slab of 1 to 1000 times the density that floats
     free: they hardly turn (0.26 rad/s for each m/s before).
  3. Rods without friction that come down fast at the end of a plate, with
     their middle over it on arrival, go on along it. They were held at the
     points that were over the plate when the tick began, and turned. The same
     for a sheet of tiles, and for a 3D slab.
"""
from std.math import acos, sqrt
from geometry.vec import Real, Vec2, Vec3, dot
from geometry.quat import Quat
from harness.runner import Suite
from physics2d.shape2d import Poly2, Rot2
from physics2d.motion import Motion
from physics2d.tile2d import TileGrid2, Tile
from physics2d.dim_world import Material, Shape3, World
from physics2d.dim_mixed import MixedWorld
from physics2d.world2d import World2

comptime DT: Real = Real(1) / 60
comptime DEG: Real = 3.14159265 / 180


def sheet(low: Vec2, cell: Real, nx: Int, ny: Int) raises -> TileGrid2:
    var g = TileGrid2(low, cell, nx, ny)
    for y in range(ny):
        for x in range(nx):
            g.set(x, y, Tile.solid)
    return g^


def tilt_of(up: Real) -> Real:
    return acos(min(max(up, Real(-1)), Real(1))) / DEG


def drop_3d(floor: Int, h: Vec3, drop: Real) raises -> Real:
    """The most that a 3D box leans in 3 seconds, degrees. `h[2]` is upwards."""
    var flat = floor < 3
    var up = Vec3(0, 0, 1, 0) if flat else Vec3(0, 1, 0, 0)
    var w = MixedWorld(up * -10)
    if floor == 0:
        _ = w.add_3d(Shape3.box(5, 5, 0.5), Vec3(0, 0, -0.5, 0), Quat.identity(), Motion.static, 1)
    elif floor == 1:
        _ = w.add_2d(Poly2.box(5, 5), Vec2(0, 0), Rot2.identity(), Motion.static, 1)
    elif floor == 2:
        w.w2s[0].set_tiles(sheet(Vec2(-5, -5), 0.5, 20, 20))
    elif floor == 3:
        _ = w.add_2d(Poly2.box(5, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static, 1)
    else:
        w.w2s[0].set_tiles(sheet(Vec2(-5, -1), 0.5, 20, 2))
    var shape = Shape3.box(h[0], h[1], h[2]) if flat else Shape3.box(h[0], h[2], h[1])
    var i = w.body(w.add_3d(shape, up * (h[2] + drop), Quat.identity(), Motion.dynamic, 1)).slot
    var low: Real = 1
    for _ in range(180):
        w.step(DT)
        low = min(low, dot(w.w3.q[i].rotate(up), up))
    return tilt_of(low)


def drop_2d(old: Bool, tiles: Bool, h: Vec2, drop: Real) raises -> Real:
    var low: Real = 1
    var floor = Poly2.box(5, 0.5)
    var box = Poly2.box(h[0], h[1])
    if old:
        var w = World2(Vec2(0, -10))
        if tiles:
            w.set_tiles(sheet(Vec2(-5, -1), 0.5, 20, 2))
        else:
            _ = w.add_body(floor, Vec2(0, -0.5), Rot2.identity(), Motion.static, 1)
        var i = w.add_body(box, Vec2(0, h[1] + drop), Rot2.identity(), Motion.dynamic, 1).slot
        for _ in range(180):
            w.step(DT)
            low = min(low, w.q[i].c)
    else:
        var w = World[2](Vec2(0, -10))
        if tiles:
            w.set_tiles(sheet(Vec2(-5, -1), 0.5, 20, 2))
        else:
            _ = w.add_body(floor, Vec2(0, -0.5), Rot2.identity(), Motion.static, 1)
        var i = w.add_body(box, Vec2(0, h[1] + drop), Rot2.identity(), Motion.dynamic, 1).slot
        for _ in range(180):
            w.step(DT)
            low = min(low, w.q[i].c)
    return tilt_of(low)


def on_a_raft(h: Vec3, heavy: Real, fast: Real) raises -> Real:
    """How fast a box turns after it hit a slab that floats free, without
    gravity, over its speed: radians per metre."""
    var w = World[3](Vec3(0, 0, 0, 0))
    _ = w.add_body(Shape3.box(2, 2, 0.1), Vec3(0, 0, -0.1, 0), Quat.identity(), Motion.dynamic, heavy * 0.1)
    var i = w.add_body(Shape3.box(h[0], h[1], h[2]), Vec3(0, 0, h[2] + 0.05, 0), Quat.identity(), Motion.dynamic, 1).slot
    w.v[i] = Vec3(0, 0, -fast, 0)
    for _ in range(10):
        w.step(DT)
    return sqrt(dot(w.w[i], w.w[i])) / fast


def goes_on(kind: Int, x: Real, u: Real, down: Real, tilt: Real) raises -> Real:
    """The part of its speed along the plate that a rod has left after 10 ticks.
    It comes down at the end of 6 m, `x` beside the rim at first. `kind`: a 2D
    plate, tiles, a 3D slab."""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    if kind == 0:
        var p = w.add_2d(Poly2.box(3, 3), Vec2(0, 0), Rot2.identity(), Motion.static, 1)
        w.w2s[0].set_material(w.body(p), Material(friction=0))
    elif kind == 1:
        w.w2s[0].set_tiles(sheet(Vec2(-3, -3), 0.5, 12, 12))
    else:
        var p = w.add_3d(Shape3.box(3, 3, 0.25), Vec3(0, 0, -0.25, 0), Quat.identity(), Motion.static, 1)
        w.w3.set_material(w.body(p), Material(friction=0))
    var q = Quat.from_axis_angle(Vec3(-0.6, 0.8, 0, 0), tilt * DEG)
    var rod = w.body(w.add_3d(Shape3.box(0.46, 0.12, 0.1), Vec3(3 + x, 0, 0.47, 0), q, Motion.dynamic, 1))
    w.w3.set_material(rod, Material(friction=0))
    w.w3.v[rod.slot] = Vec3(-u, 0, -down, 0)
    for _ in range(10):
        w.step(DT)
    return -w.w3.v[rod.slot][0] / u


def main() raises:
    var s = Suite("dim_impact")
    var sizes = [Vec3(0.5, 0.5, 0.5, 0), Vec3(0.5, 0.5, 0.1, 0), Vec3(2, 0.1, 0.25, 0), Vec3(0.1, 0.1, 0.5, 0), Vec3(0.1, 0.1, 1, 0)]
    var drops = [Real(0.1), Real(1), Real(5)]

    # 1. level drops
    for floor in range(9):
        var name = ["a 3D floor", "a plate", "tiles that lie flat", "a 2D floor from the side", "a row of tiles from the side", "the floor of World[2]", "the floor of World2", "tiles in World[2]", "tiles in World2"][floor]
        var most: Real = 0
        for h in sizes:
            for d in drops:
                most = max(most, drop_3d(floor, h, d) if floor < 5 else drop_2d(floor % 2 == 0, floor > 6, Vec2(h[0], h[2]), d))
        s.check(most < 1, String("15 level boxes that fall on ", name, ": lean at most ", most, " degrees"))

    # 2. on something that moves
    var most: Real = 0
    for h in sizes:
        for heavy in [Real(1), Real(10), Real(1000)]:
            for fast in [Real(1), Real(10), Real(100)]:
                most = max(most, on_a_raft(h, heavy, fast))
    s.check(most < 0.06, String("45 level boxes that hit a floating slab at 1 to 100 m/s: turn at most ", most, " rad/s for each m/s"))

    # 3. rods at the end of a plate
    for kind in range(3):
        var n = 0
        var lost = 0
        for tilt in [Real(0), Real(1), Real(4)]:
            for u in [Real(30), Real(50), Real(80)]:
                for down in [Real(60), Real(90), Real(120)]:
                    for k in range(16):
                        var x = Real(k) * Real(0.05)
                        if u * Real(0.37) / down >= x:  # its middle is over the plate when it arrives
                            n += 1
                            lost += Int(goes_on(kind, x, u, down, tilt) < 0.7)
        s.check(n > 100 and lost <= 2, String(n, " rods that land with their middle over the end of ", ["a plate", "a sheet of tiles", "a 3D slab"][kind], ": ", lost, " lose more than 30 % of their speed along it"))
    s.finish()
