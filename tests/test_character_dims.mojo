# tier: integration
"""One character program in both dimensions (ROADMAP 17.107 step 4).

The same course is built twice from one list of boxes: as static bodies of a
`World[2]`, and 8 m deep in a `ContactScene6`. `MoverOf[2]` and `MoverOf[3]`
get the same inputs, and every tick their feet, modes and grounding are
compared. Nothing in the course depends on z, so they must agree up to how
near each scene's sweep stops (`distance2d.CAST_TOLERANCE`, 1 mm, in 2D).
The same 3D course in a `World[3]` is compared with the `ContactScene6` one.

  1. Courses: flat ground, a 0.2 m step up and off it, a 20-degree ramp up
     and down, a 60-degree ramp that stops it, a wall, jumps (held, tapped,
     double, under a ceiling), a ledge climb, a vault, a ladder with the
     climb over its top, water, sliding down 30 degrees, gliding, an
     external push, and the capsule replaced by a rounded box.
  2. 3D stays in its plane: |z| < 1e-6 m in every course.
  3. What only 2D has: one-way tiles pass and hold (see also
     `test_character2d`), and a 3D scene never reports a cell.
  4. Extreme: a wish that is not finite, `dt = 0`, a 30 m/s run into a
     0.1 m wall, starting inside a wall, a character with no cylinder.
"""

from collision.walk_scene import WalkScene, WalkV
from gameplay.character import CharacterConfig, CharacterControllerOf
from gameplay.movement import LadderOf, MoveConfig, MoveMode, MoverOf
from gameplay.world_walk import WorldWalk, walk, walker
from geometry.quat import Quat
from geometry.vec import Real, Vec2, Vec3
from harness.runner import Suite
from physics.fields import WaterVolume
from physics.rigid6 import Inertia3, Pose6, QuatBody6
from physics.solver6 import ContactScene6
from physics2d.dim_world import World
from physics2d.motion import Motion
from physics2d.shape2d import Poly2, Rot2
from physics2d.shape3d import Shape3
from physics2d.tile2d import Tile, TileGrid2

comptime DT: Real = 1.0 / 60.0
comptime G: Real = -9.8


@fieldwise_init
struct Block(Copyable, ImplicitlyCopyable, Movable):
    """A static box: centre, half extents, angle."""

    var x: Real
    var y: Real
    var hx: Real
    var hy: Real
    var turn: Real


@fieldwise_init
struct Course(Copyable, Movable):
    var name: String
    var blocks: List[Block]
    var x: Real  # where the foot starts
    var y: Real
    var wish: Real  # m/s along x
    var ticks: Int
    var jump_at: Int  # ticks between presses; 0 = never
    var held: Int  # ticks the jump is held
    var what: Int  # which ability is on, below
    var near: Real  # how far apart the feet may be


comptime PLAIN = 0
comptime CLIMB = 1
comptime LADDER = 2
comptime WATER = 3
comptime SLIDE = 4
comptime GLIDE = 5
comptime PUSHED = 6
comptime BOX = 7
comptime DOUBLE = 8
comptime QUAKE = 9


@fieldwise_init
struct Seen(Copyable, Movable):
    """What a run did, tick by tick."""

    var x: List[Real]
    var y: List[Real]
    var mode: List[Int]
    var ground: List[Bool]
    var off: Real  # largest |z|
    var climbs: Int
    var vaults: Int


def along[D: Int](x: Real, y: Real) -> WalkV[D]:
    var v = WalkV[D](0)
    v[0] = x
    v[1] = y
    return v


def _corner[D: Int](x: Real, y: Real, z: Real) -> WalkV[D]:
    var v = along[D](x, y)
    comptime if D == 3:
        v[2] = z
    return v


def drive[D: Int, W: WalkScene](mut scene: W, c: Course) raises -> Seen where W.Dim == D:
    var cfg = CharacterConfig.default()
    var m = MoverOf[D](CharacterControllerOf[D](along[D](c.x, c.y + 0.92), cfg, Real(0.05) if c.what == BOX else Real(-1)))
    var waters = List[WaterVolume]()
    if c.what == CLIMB:
        m.climb_height = 1.2
    elif c.what == LADDER:
        m.ladders.append(LadderOf[D](_corner[D](1.6, 0, -1), _corner[D](2, 3, 1), along[D](-1, 0), 1.5))
    elif c.what == WATER:
        waters.append(WaterVolume(Vec3(-20, -5, -20, 0), Vec3(20, 2, 20, 0), 1000, 0, 0))
    elif c.what == SLIDE:
        m.slide_angle = 0.436332
    elif c.what == GLIDE:
        m.glide_sink = 2
    elif c.what == DOUBLE:
        m.cfg.max_jumps = 2
    elif c.what == QUAKE:
        m.cfg.model = .quake
    var out = Seen([], [], [], [], 0, 0, 0)
    for k in range(c.ticks):
        if c.what == PUSHED and k == 40:
            m.add_velocity(along[D](4, 3))
        var press = c.jump_at > 0 and k % c.jump_at == c.jump_at - 1
        var held = c.what == GLIDE or (c.jump_at > 0 and k >= c.jump_at - 1 and (k + 1) % c.jump_at < c.held)
        var up = Real(1.5) if c.what == WATER and k > 60 else Real(0)
        m.update(scene, along[D](c.wish, up), press, held, DT, along[D](0, G), waters)
        out.x.append(m.cc.foot()[0])
        out.y.append(m.cc.foot()[1])
        out.mode.append(m.mode.code())
        out.ground.append(m.cc.on_ground)
        comptime if D == 3:
            out.off = max(out.off, abs(m.cc.position[2]))
    out.climbs = m.climbs
    out.vaults = m.vaults
    return out^


def flat(c: Course) raises -> World[2]:
    var w = World[2](Vec2(0, G))
    for b in c.blocks:
        _ = w.add_body(Poly2.box(b.hx, b.hy), Vec2(b.x, b.y), Rot2.from_angle(b.turn), Motion.static)
    return w^


def deep(c: Course) raises -> ContactScene6[QuatBody6]:
    var sc = ContactScene6[QuatBody6]()
    for b in c.blocks:
        var at = Vec3(b.x, b.y, 0, 0)
        var body = QuatBody6.at_rest(at, Inertia3.box(1, b.hx, b.hy, 4))
        body.set_pose(Pose6(at, Quat.from_axis_angle(Vec3(0, 0, 1, 0), b.turn)))
        _ = sc.add(body^, Vec3(b.hx, b.hy, 4, 0), True)
    return sc^


def deep_world(c: Course) raises -> World[3]:
    var w = World[3](Vec3(0, G, 0, 0))
    for b in c.blocks:
        _ = w.add_body(Shape3.box(b.hx, b.hy, 4), Vec3(b.x, b.y, 0, 0), Quat.from_axis_angle(Vec3(0, 0, 1, 0), b.turn), Motion.static)
    return w^


def ground() -> Block:
    return Block(0, -1, 30, 1, 0)


def courses() -> List[Course]:
    var wall = Block(3, 1.5, 0.5, 1.5, 0)
    # top faces of the ramps: 20 and 60 degrees through (1, 0)
    var ramp = Block(4.9297, 0.8682, 4, 0.5, 0.349066)
    var steep = Block(1.5670, 1.4821, 2, 0.5, 1.047198)
    var hill = Block(0, 3, 10, 0.5, 0.523599)
    return [
        Course("flat", [ground()], 0, 0, 3, 120, 0, 0, PLAIN, 0.005),
        Course("step 0.2 m up and off", [ground(), Block(2.5, 0.1, 1, 0.1, 0)], 0, 0, 3, 120, 0, 0, PLAIN, 0.02),
        Course("ramp 20 deg up", [ground(), ramp], 0, 0, 2, 150, 0, 0, PLAIN, 0.01),
        Course("ramp 20 deg down", [ground(), ramp], 6, 2.1, -2, 180, 0, 0, PLAIN, 0.01),
        Course("ramp 60 deg stops it", [ground(), steep], 0, 0, 2, 120, 0, 0, PLAIN, 0.01),
        Course("wall", [ground(), wall], 0, 0, 3, 120, 0, 0, PLAIN, 0.01),
        Course("held jumps", [ground()], 0, 0, 2, 200, 70, 40, PLAIN, 0.01),
        Course("tapped jumps against a wall", [ground(), wall], 0, 0, 3, 200, 70, 3, PLAIN, 0.01),
        Course("double jump", [ground()], 0, 0, 2, 200, 25, 20, DOUBLE, 0.01),
        Course("jump under a ceiling", [ground(), Block(0, 2.5, 5, 0.25, 0)], 0, 0, 1, 120, 50, 30, PLAIN, 0.01),
        Course("ledge climb", [ground(), Block(4, 0.5, 2, 0.5, 0)], 0, 0, 2, 120, 0, 0, CLIMB, 0.01),
        Course("vault", [ground(), Block(2, 0.45, 0.1, 0.45, 0)], 0, 0, 2, 120, 0, 0, CLIMB, 0.01),
        Course("ladder and over its top", [ground(), Block(3, 1.5, 1, 1.5, 0)], 0, 0, 1, 260, 0, 0, LADDER, 0.02),
        Course("water", [ground()], 0, 0.5, 1, 180, 0, 0, WATER, 0.005),
        Course("slide down 30 deg", [hill], 0, 3.6, 0, 60, 0, 0, SLIDE, 0.02),
        Course("glide", [ground()], 0, 6, 1, 240, 0, 0, GLIDE, 0.005),
        Course("external push", [ground()], 0, 0, 1, 120, 0, 0, PUSHED, 0.005),
        Course("Quake model", [ground()], 0, 0, 4, 120, 50, 20, QUAKE, 0.01),
        Course("rounded box on a ledge", [ground(), Block(2.5, 0.1, 1, 0.1, 0)], 0, 0, 2, 150, 0, 0, BOX, 0.02),
        Course("30 m/s into a 0.1 m wall", [ground(), Block(3, 1.5, 0.05, 1.5, 0)], 0, 0, 30, 60, 0, 0, PLAIN, 0.01),
    ]


def main() raises:
    var s = Suite("character_dims")
    for c in courses():
        var w = flat(c)
        var sc = deep(c)
        var ws = WorldWalk(w)
        var a = drive[2](ws, c)
        var b = drive[3](sc, c)
        var far = Real(0)
        var modes = 0
        for k in range(c.ticks):
            var d = max(abs(a.x[k] - b.x[k]), abs(a.y[k] - b.y[k]))
            if d > far:
                far = d
            if a.mode[k] != b.mode[k] or a.ground[k] != b.ground[k]:
                modes += 1
        var e = c.ticks - 1
        print(" ", c.name, "| 2D", a.x[e], a.y[e], "| 3D", b.x[e], b.y[e], "| apart", far, "| modes differ", modes, "| z", b.off)
        s.check(far <= c.near, c.name + ": the feet stay together")
        s.check(modes <= 2, c.name + ": the same modes and grounding, but for 2 ticks")
        s.check(a.climbs == b.climbs and a.vaults == b.vaults, c.name + ": as many climbs and vaults")
        s.check(b.off < 1e-6, c.name + ": 3D stays at z = 0")
        # the same 3D course in a `World[3]`
        var w3 = deep_world(c)
        var ws3 = WorldWalk(w3)
        var d3 = drive[3](ws3, c)
        far = 0
        modes = 0
        for k in range(c.ticks):
            far = max(far, max(abs(d3.x[k] - b.x[k]), abs(d3.y[k] - b.y[k])))
            modes += Int(d3.mode[k] != b.mode[k] or d3.ground[k] != b.ground[k])
        print("    World[3]", d3.x[e], d3.y[e], "| apart", far, "| modes differ", modes, "| z", d3.off)
        s.check(far <= c.near, c.name + ": the same in a World[3]")
        s.check(modes <= 2 and d3.climbs == b.climbs and d3.vaults == b.vaults, c.name + ": with the same modes, climbs and vaults")
        s.check(d3.off < 1e-3, c.name + ": and stays at z = 0")
    extreme(s)
    s.finish()


def extreme(mut s: Suite) raises:
    var g = TileGrid2(Vec2(-10, -1), 1, 20, 10)
    for x in range(20):
        g.set(x, 0, Tile.solid)
    for x in range(8, 12):
        g.set(x, 3, Tile.one_way)
    var w = World[2](Vec2(0, -10))
    w.set_tiles(g^)
    var m = walker(w, Vec2(0.5, 0.7))
    var nan = Real(0) / Real(0)
    for _ in range(30):
        walk(m, w, Vec2(nan, nan), False, False, False, DT)
        w.step(DT)
    s.check(m.cc.on_ground and m.cc.position[0] == 0.5, "a wish that is not finite is no wish")
    s.check(m.cc.ground_cell == 10 and not m.cc.ground_one_way, "the cell it stands on")
    var at = m.cc.position
    walk(m, w, Vec2(5, 0), True, True, False, 0)
    s.check(m.cc.position[0] == at[0] and m.cc.position[1] == at[1], "dt = 0 changes nothing")
    var high = Real(0)
    walk(m, w, Vec2(0, 0), True, True, False, DT)
    w.step(DT)
    for _ in range(90):
        walk(m, w, Vec2(0, 0), False, True, False, DT)
        w.step(DT)
        high = max(high, m.cc.foot()[1])
    s.check(high > 3 and abs(m.cc.foot()[1] - 3) < 0.02 and m.cc.ground_one_way, "up through a one-way floor and onto it")
    walk(m, w, Vec2(0, 0), True, True, True, DT)
    for _ in range(90):
        walk(m, w, Vec2(0, 0), False, False, False, DT)
        w.step(DT)
    s.check(abs(m.cc.foot()[1]) < 0.02, "down and jump falls through it")

    var inside = World[2](Vec2(0, -10))
    _ = inside.add_body(Poly2.box(30, 1), Vec2(0, -1), Rot2.identity(), Motion.static)
    _ = inside.add_body(Poly2.box(0.5, 2), Vec2(1, 2), Rot2.identity(), Motion.static)
    var i = walker(inside, Vec2(0.3, 0.7))
    for _ in range(30):
        walk(i, inside, Vec2(0, 0), False, False, False, DT)
        inside.step(DT)
    s.check(i.cc.position[0] <= 0.2 and i.cc.on_ground, "pushed out of the wall it starts in")

    var cfg = CharacterConfig.default()
    cfg.half_height = 0
    var ball = walker(inside, Vec2(-5, 2), cfg)
    for _ in range(60):
        walk(ball, inside, Vec2(0, 0), False, False, False, DT)
        inside.step(DT)
    s.check(ball.cc.on_ground and abs(ball.cc.position[1] - 0.31) < 0.002, "no cylinder: a ball stands on its radius")
    var refused = 0
    cfg.radius = 0
    try:
        _ = walker(inside, Vec2(0, 5), cfg)
    except:
        refused += 1
    s.eqi(refused, 1, "a radius of 0 is refused")

    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 1, 1, 1)), Vec3(30, 1, 30, 0), True)
    var c3 = CharacterControllerOf[3](Vec3(0, 0.92, 0, 0))
    c3.update(sc, Vec3(0, 0, 0, 0), 0, DT, Vec3(0, G, 0, 0))
    s.check(c3.on_ground and c3.ground_cell == -1 and not c3.ground_one_way, "3D: no cell, no one-way floor")
