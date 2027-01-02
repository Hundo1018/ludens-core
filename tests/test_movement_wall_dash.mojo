# tier: integration
"""Wall slide, wall jump and dash (#175), each course in 2D and in 3D.

The acceptance, written before the code:
  1. Wall slide: pushing into a wall while falling, the fall speed is
     `slide_speed` from the first tick on; not without the push, not on a
     floor's edge.
  2. Wall jump: leaves at `jump_out` sideways and `jump_speed` upward, keeps
     that sideways speed for `lock_ticks` whatever the wish, works up to
     `reach` from the wall and for the coyote ticks after leaving it, and a
     press up to the buffer before reaching the wall counts.
  3. Dash: `dash_speed` x `dash_ticks` / 60 far, at one height, then a cool
     down; `air_dashes` in the air until the ground gives them back; a jump
     ends it; 60 m/s does not pass a 0.1 m wall.
  4. The same path in both dimensions, 1 cm at most apart (the shaft: 5 cm).
  5. All off by default: the presses change nothing.
"""

from collision.walk_scene import WalkScene, WalkV
from gameplay.character import CharacterControllerOf
from gameplay.movement import MoveMode, MoverOf, WallDash
from gameplay.world_walk import WorldWalk
from geometry.quat import Quat
from geometry.vec import Real, Vec2, Vec3, dot, length
from harness.runner import Suite
from physics.rigid6 import Inertia3, Pose6, QuatBody6
from physics.solver6 import ContactScene6
from physics2d.dim_world import World
from physics2d.motion import Motion
from physics2d.shape2d import Poly2, Rot2
from physics2d.tile2d import Tile, TileGrid2

comptime DT: Real = 1.0 / 60.0
comptime G: Real = -9.8


def xy[D: Int](x: Real, y: Real) -> WalkV[D]:
    var v = WalkV[D](0)
    v[0] = x
    v[1] = y
    return v


def moves() -> WallDash:
    var c = WallDash.off()
    c.slide_speed = 1.5
    c.jump_out = 5
    c.dash_speed = 15
    return c


def at[D: Int](x: Real, y: Real) -> MoverOf[D]:
    """A mover with every move on, centre at (x, y)."""
    var m = MoverOf[D](CharacterControllerOf[D](xy[D](x, y)))
    m.moves = moves()
    return m^


def tick[W: WalkScene](
    mut sc: W, mut m: MoverOf[W.Dim], x: Real, press: Bool = False, held: Bool = False, dash: Bool = False, y: Real = 0
):
    m.update(sc, xy[W.Dim](x, y), press, held, DT, xy[W.Dim](0, G), [], False, dash)


struct Path(Copyable, Movable):
    """The centres of a run, and its checks."""

    var x: List[Real]
    var y: List[Real]

    def __init__(out self):
        self.x = []
        self.y = []

    def add[D: Int](mut self, m: MoverOf[D]):
        self.x.append(m.cc.position[0])
        self.y.append(m.cc.position[1])


def slides[W: WalkScene](mut s: Suite, mut sc: W, tag: String, mut p: Path) raises:
    """The wall's face is at x = 2, its top at 12; a floor at 0."""
    var m = at[W.Dim](1.0, 8)
    var first = -1
    var fastest = Real(0)
    var slowest = Real(100)
    for t in range(150):
        tick(sc, m, 3)
        p.add(m)
        if m.mode == .wall:
            if first < 0:
                first = t
            fastest = max(fastest, -m.cc.velocity[1])
            slowest = min(slowest, -m.cc.velocity[1])
    print(" ", tag, "slides from tick", first, "at", slowest, "..", fastest, "m/s, ends at", m.cc.position[1])
    s.check(first > 0 and fastest < 1.5001 and slowest > 0, tag + ": a slide is never faster than its speed")
    s.almost(Float64(fastest), 1.5, tag + ": and reaches it", tol=1e-5)
    var free = at[W.Dim](1.68, 8)
    for _ in range(30):
        tick(sc, free, 0)
    s.check(free.mode == .fall and free.cc.velocity[1] < -4.5, tag + ": no wish, no slide")
    var away = at[W.Dim](1.68, 8)
    for _ in range(30):
        tick(sc, away, -0.01)
    s.check(away.mode == .fall, tag + ": a wish away from the wall, no slide")
    var stands = at[W.Dim](1.5, 0.92)
    for _ in range(60):
        tick(sc, stands, 3)
    s.check(stands.mode == .walk and stands.cc.on_ground, tag + ": on the floor against the wall it stands")


def jumps[W: WalkScene](mut s: Suite, mut sc: W, tag: String, mut p: Path) raises:
    var m = at[W.Dim](1.5, 6)
    for _ in range(30):
        tick(sc, m, 3)
        p.add(m)
    s.check(m.mode == .wall, tag + ": slides before the jump")
    var x0 = m.cc.position[0]
    var y0 = m.cc.position[1]
    tick(sc, m, 3, True, True)
    p.add(m)
    s.almost(Float64(m.cc.velocity[1]), 5 - 9.8 / 60, tag + ": leaves upward at the jump speed", tol=1e-4)
    for _ in range(9):
        tick(sc, m, 3, False, True)
        p.add(m)
    s.almost(Float64(x0 - m.cc.position[0]), 10 * 5 / 60.0, tag + ": 10 locked ticks away from the wall, against the wish", tol=2e-3)
    s.check(m.cc.position[1] > y0 + 0.5, tag + ": and up")
    tick(sc, m, 3, False, True)
    p.add(m)
    s.check(m.cc.velocity[0] > 0, tag + ": then the wish steers again")
    # reach: face at 2, radius 0.3
    for c in [(Real(1.62), True), (Real(1.55), False)]:
        var r = at[W.Dim](c[0], 6)
        tick(sc, r, 0)
        tick(sc, r, 0, True, True)
        s.check((r.cc.velocity[0] < -4.9) == c[1], tag + ": a jump " + String(1.7 - c[0]) + " m from the wall: " + String(c[1]))
    # coyote: leave the wall by wishing away, press n ticks later
    for c in [(5, True), (12, False)]:
        var r = at[W.Dim](1.6, 6)
        for _ in range(10):
            tick(sc, r, 3)
        for _ in range(c[0]):
            tick(sc, r, -3)
        tick(sc, r, -3, True, True)
        s.check((r.cc.velocity[1] > 4) == c[1], tag + ": pressed " + String(c[0]) + " ticks after leaving the wall: " + String(c[1]))
    # buffer: pressed 4 ticks before reaching the wall's reach
    var b = at[W.Dim](1.3, 6)
    var fired = False
    tick(sc, b, 3, True, True)
    for _ in range(8):
        tick(sc, b, 3, False, True)
        fired = fired or b.cc.velocity[0] < -4.9
    s.check(fired, tag + ": a press just before the wall jumps off it")
    # standing beside the wall: an ordinary jump
    var g = at[W.Dim](1.65, 0.92)
    for _ in range(5):
        tick(sc, g, 0)
    tick(sc, g, 0, True, True)
    s.check(g.cc.velocity[1] > 4 and abs(g.cc.velocity[0]) < 1e-5, tag + ": from the floor the jump is the ordinary one")


def dashes[W: WalkScene](mut s: Suite, mut sc: W, tag: String, mut p: Path) raises:
    """Left of the wall is free floor."""
    var m = at[W.Dim](-5, 0.92)
    for _ in range(5):
        tick(sc, m, -3)
    var x0 = m.cc.position[0]
    tick(sc, m, -3, dash=True)
    p.add(m)
    s.check(m.mode == .dash, tag + ": dashing")
    for _ in range(8):
        tick(sc, m, 0)
        p.add(m)
    s.almost(Float64(x0 - m.cc.position[0]), 9 * 15 / 60.0, tag + ": a dash is speed x time long", tol=1e-3)
    tick(sc, m, 0)
    p.add(m)
    s.check(m.mode == .walk, tag + ": then it walks")
    var again = 0
    for t in range(40):
        tick(sc, m, -3, dash=True)
        if m.mode == .dash:
            again = t + 2
            break
    s.check(again == 12, tag + ": the next one after the cool down of 12 ticks, got " + String(again))
    # in the air: level, once
    var a = at[W.Dim](-5, 8)
    for _ in range(10):
        tick(sc, a, 3)
    var y0 = a.cc.position[1]
    tick(sc, a, 3, dash=True)
    for _ in range(8):
        tick(sc, a, 0)
    s.almost(Float64(a.cc.position[1]), Float64(y0), tag + ": an air dash stays level", tol=1e-5)
    var air = 1
    var was = False
    for _ in range(40):
        tick(sc, a, -3, dash=True)
        if a.mode == .dash and not was:
            air += 1
        was = a.mode == .dash
    s.check(air == 1 and not a.cc.on_ground, tag + ": one in the air, got " + String(air))
    for _ in range(80):
        tick(sc, a, 0)
    tick(sc, a, -3, dash=True)
    s.check(a.mode == .dash, tag + ": the ground gives it back")
    # a jump ends a dash from the floor
    tick(sc, a, -3, True, True)
    s.check(a.mode != .dash and a.cc.velocity[1] > 4, tag + ": a jump ends the dash")
    # no wish: the way it last went; never moved: nothing
    var still = at[W.Dim](-5, 0.92)
    for _ in range(5):
        tick(sc, still, 0)
    tick(sc, still, 0, dash=True)
    s.check(still.mode == .walk, tag + ": one that never moved has no way to dash")
    # every direction: up, and down faster than the fall limit
    var u = at[W.Dim](-5, 4)
    u.moves.dash_any = True
    tick(sc, u, 0, dash=True, y=1)
    for _ in range(8):
        tick(sc, u, 0)
    s.almost(Float64(u.cc.position[1]), 4 + 9 * 15 / 60.0, tag + ": a dash upward", tol=1e-3)
    var d = at[W.Dim](-5, 9)
    d.moves.dash_any = True
    d.moves.dash_speed = 30
    d.cc.max_fall = 10
    tick(sc, d, 0, dash=True, y=-1)
    for _ in range(8):
        tick(sc, d, 0)
    s.almost(Float64(d.cc.position[1]), 9 - 9 * 30 / 60.0, tag + ": a dash downward ignores the fall limit", tol=1e-3)
    s.check(d.cc.max_fall == 10, tag + ": and the limit is still set")


def thin[W: WalkScene](mut s: Suite, mut sc: W, tag: String) raises:
    """A wall 0.1 m thick at x = -12."""
    var worst = Real(100)
    for k in range(40):
        var m = at[W.Dim](-8 - Real(k) * 0.05, 3)
        m.moves.dash_speed = 60
        tick(sc, m, -3, dash=True)
        for _ in range(12):
            tick(sc, m, -3)
        worst = min(worst, m.cc.position[0])
    print(" ", tag, "60 m/s dashes at a 0.1 m wall: furthest centre", worst)
    s.check(worst > -11.66, tag + ": no dash passes the wall")


def shaft[W: WalkScene](mut s: Suite, mut sc: W, tag: String, mut p: Path) raises:
    """Two walls 1.6 m apart, from x = 10.4 to 12: up by wall jumps alone."""
    var m = at[W.Dim](11.2, 0.92)
    var side = Real(3)
    for t in range(600):
        var press = t == 5 or (m.mode == .wall and not m.cc.on_ground)
        if m.lock == 0 and m.cc.wall_normal[0] != 0:
            side = -m.cc.wall_normal[0] * 3
        elif m.lock > 0:
            side = 3 if m.vel[0] > 0 else Real(-3)
        tick(sc, m, side, press, True)
        p.add(m)
        if m.cc.position[1] > 11:
            break
    print(" ", tag, "shaft: height", m.cc.position[1], "after", len(p.y), "ticks")
    s.check(m.cc.position[1] > 11, tag + ": climbs a shaft of 11 m by wall jumps")


def off[W: WalkScene](mut s: Suite, mut sc: W, tag: String) raises:
    var a = at[W.Dim](1.5, 6)
    a.moves = WallDash.off()
    var b = a.copy()
    for t in range(60):
        tick(sc, a, 3, t % 7 == 0, True, t % 5 == 0)
        tick(sc, b, 3, t % 7 == 0, True, False)
    s.check(a.mode == b.mode and a.cc.position[0] == b.cc.position[0] and a.cc.position[1] == b.cc.position[1], tag + ": off, a dash press does nothing")
    s.check(a.mode != .wall and a.mode != .dash, tag + ": off, no new mode")
    # not finite, no time, and a copy goes the same way
    var c = at[W.Dim](-5, 6)
    var nan = Real(0) / Real(0)
    tick(sc, c, nan, dash=True)
    s.check(c.mode == .fall and c.cc.position[0] == -5, tag + ": a wish that is no number does not dash")
    var was = c.cc.position[1]
    c.update(sc, xy[W.Dim](3, 0), True, True, 0, xy[W.Dim](0, G), [], False, True)
    s.check(c.cc.position[1] == was and c.mode == .fall, tag + ": no time, nothing happens")
    tick(sc, c, 3, dash=True)
    var e = c.copy()
    for t in range(100):
        tick(sc, c, 3, t % 9 == 0, t % 9 < 4, t % 11 == 0)
        tick(sc, e, 3, t % 9 == 0, t % 9 < 4, t % 11 == 0)
    s.check(c.cc.position[0] == e.cc.position[0] and c.cc.position[1] == e.cc.position[1], tag + ": a copy in the middle of a dash goes the same way")


def main() raises:
    var s = Suite("movement_wall_dash")
    # floor; wall with its face at 2; thin wall; the shaft's walls
    var blocks: List[List[Real]] = [
        [0, -1, 40, 1], [3, 6, 1, 6], [-12, 6, 0.05, 6], [9.4, 8, 1, 8], [13, 8, 1, 8],
    ]
    var w = World[2](Vec2(0, G))
    var sc = ContactScene6[QuatBody6]()
    for b in blocks:
        _ = w.add_body(Poly2.box(b[2], b[3]), Vec2(b[0], b[1]), Rot2.identity(), Motion.static)
        _ = sc.add(QuatBody6.at_rest(Vec3(b[0], b[1], 0, 0), Inertia3.box(1, 1, 1, 1)), Vec3(b[2], b[3], 20, 0), True)
    var ws = WorldWalk(w)
    var names: List[String] = ["slide", "wall jump", "dash", "shaft"]
    var near: List[Real] = [0.01, 0.01, 0.01, 0.05]
    for k in range(4):
        var a = Path()
        var b = Path()
        if k == 0:
            slides(s, ws, "2D", a)
            slides(s, sc, "3D", b)
        elif k == 1:
            jumps(s, ws, "2D", a)
            jumps(s, sc, "3D", b)
        elif k == 2:
            dashes(s, ws, "2D", a)
            dashes(s, sc, "3D", b)
        else:
            shaft(s, ws, "2D", a)
            shaft(s, sc, "3D", b)
        var far = Real(0)
        for i in range(min(len(a.x), len(b.x))):
            far = max(far, max(abs(a.x[i] - b.x[i]), abs(a.y[i] - b.y[i])))
        print(" ", names[k], "2D and 3D apart", far)
        s.check(len(a.x) == len(b.x) and far < near[k], names[k] + ": the same path in both dimensions")
    thin(s, ws, "2D")
    thin(s, sc, "3D")
    off(s, ws, "2D")
    off(s, sc, "3D")
    slanted(s)
    one_way(s)
    _ = w^
    s.finish()


def slanted(mut s: Suite) raises:
    """3D only: a wall turned by 30 degrees about the vertical, and the
    character's own up turned on its side."""
    var sc = ContactScene6[QuatBody6]()
    var body = QuatBody6.at_rest(Vec3(3, 6, 0, 0), Inertia3.box(1, 1, 1, 1))
    body.set_pose(Pose6(Vec3(3, 6, 0, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), 0.523599)))
    _ = sc.add(body^, Vec3(1, 6, 20, 0), True)
    var n = Quat.from_axis_angle(Vec3(0, 1, 0, 0), 0.523599).rotate(Vec3(-1, 0, 0, 0))
    var m = at[3](1, 8)
    for _ in range(40):
        m.update(sc, Vec3(3, 0, 0, 0), False, False, DT, Vec3(0, G, 0, 0), [])
    s.check(m.mode == .wall, "a slanted wall is slid on")
    m.update(sc, Vec3(3, 0, 0, 0), True, True, DT, Vec3(0, G, 0, 0), [])
    s.check(length(Vec3(m.vel[0] - 5 * n[0], m.vel[1], m.vel[2] - 5 * n[2], 0)) < 1e-3, "and jumped off along its normal")
    # no wish at all: the wall is found all around
    var q = at[3](1, 8)
    q.cc.position = m.cc.position
    for z in range(8):
        var r = at[3](0, 8)
        var out = Quat.from_axis_angle(Vec3(0, 1, 0, 0), 0.7853982 * Real(z)).rotate(Vec3(1, 0, 0, 0))
        var one = ContactScene6[QuatBody6]()
        var b = QuatBody6.at_rest(out * 1.35, Inertia3.box(1, 1, 1, 1))
        b.set_pose(Pose6(out * 1.35 + Vec3(0, 8, 0, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), 0.7853982 * Real(z))))
        _ = one.add(b^, Vec3(1, 6, 6, 0), True)
        r.update(one, Vec3(0, 0, 0, 0), False, False, DT, Vec3(0, G, 0, 0), [])
        r.update(one, Vec3(0, 0, 0, 0), True, True, DT, Vec3(0, G, 0, 0), [])
        s.check(dot(r.vel, out) < -4.9, "a wall at " + String(45 * z) + " degrees is found without a wish")
    # gravity along -x: the floor of the other courses is now a wall
    var side = ContactScene6[QuatBody6]()
    _ = side.add(QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 1, 1, 1)), Vec3(40, 1, 40, 0), True)
    var t = at[3](0, 0.4)
    t.cc.set_up(Vec3(1, 0, 0, 0))
    for _ in range(30):
        t.update(side, Vec3(0, -3, 0, 0), False, False, DT, Vec3(G, 0, 0, 0), [])
    s.check(t.mode == .wall and abs(t.cc.velocity[0] + 1.5) < 1e-4, "with up along x it slides along x")
    t.update(side, Vec3(0, -3, 0, 0), True, True, DT, Vec3(G, 0, 0, 0), [])
    s.check(t.vel[1] > 4.9 and t.cc.velocity[0] > 4, "and jumps off along y")


def one_way(mut s: Suite) raises:
    """2D only: the side of a one-way tile is no wall, a solid tile's is."""
    for kind in [Tile.one_way, Tile.solid]:
        var w = World[2](Vec2(0, G))
        var g = TileGrid2(Vec2(0, 0), 1, 10, 12)
        for y in range(12):
            g.set(5, y, kind)
        w.set_tiles(g^)
        var ws = WorldWalk(w)
        var m = at[2](4.65, 9.5)
        for _ in range(20):
            tick(ws, m, 3)
        var wall = m.mode == .wall
        s.check(wall == (kind == Tile.solid), "a column of tiles is a wall only when solid: " + String(wall))
        _ = w^
