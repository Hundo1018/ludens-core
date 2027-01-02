# tier: integration
"""2D platformer character (ROADMAP 17.106, 17.107 step 4):
`gameplay.movement.MoverOf[2]` in a `physics2d.dim_world.World[2]`
(`gameplay.world_walk`), the same program as the 3D character.

dt = 1/60, gravity (0, -10), the defaults of `walker` (capsule r 0.3, 0.6
from its centre to its top, 6 m/s, jump 8 m/s, coyote 6 ticks, buffer 6 ticks, cut 0.5).

  1. Standing: dropped on a tile floor it lands with its feet `skin` above
     the floor (within the cast tolerance 0.001) and is grounded.
  2. Walking: 1 s of full wish covers 6 - 6^2 / (2 * 60) = 5.7 m in
     continuous time; with 60 semi-implicit ticks the speed is 1, 2, .., 5 m/s
     for the first 5 ticks and 6 after: (15 + 55 * 6) / 60 = 5.75 m.
  3. Jump height: held, the apex is 8^2 / (2 * 10) = 3.2 m within one tick
     of travel; tapped (released at once) the jump is cut to under half.
  4. Coyote time: jumping 3 ticks after walking off a ledge jumps; 9
     ticks after does not. Jump buffer: a press 4 ticks before landing
     jumps on landing.
  5. Walls stop it; ceilings stop a jump.
  6. One-way tiles: jumping from below passes through and lands on top;
     standing stays; down + jump drops through to the floor.
  7. Slopes: walking up and down a 45-degree tile ramp it never leaves the
     ground and its feet follow the ramp.
  8. Moving platform: standing on a kinematic body moving at 2 m/s it
     moves with it (drift < 1 cm over 2 s); a one-way kinematic platform
     is passed from below and stood on.
  9. Crates: walking into a dynamic box pushes it.
 10. Same inputs, same positions (bit for bit).
"""

from harness.runner import Suite
from geometry.vec import Real, Vec2
from physics2d.dim_world import World
from physics2d.shape2d import Poly2, Rot2
from physics2d.motion import Motion
from physics2d.tile2d import TileGrid2, Tile
from gameplay.movement import MoverOf
from gameplay.world_walk import walk, walker

comptime DT: Real = 1.0 / 60.0


def level() raises -> World[2]:
    """40 x 20 tiles: floor row 0, walls at x 0 and 39, a ledge (rows 1-3,
    x 20..25), a one-way strip at row 3 (x 8..11), a ceiling block at row
    4 (x 30..32), and a ramp up from x 14 to the ledge... the ramp is
    x 17..19 rows 1..3."""
    var w = World[2](Vec2(0, -10))
    var g = TileGrid2(Vec2(0, 0), 1, 40, 20)
    for x in range(40):
        g.set(x, 0, Tile.solid)
    for y in range(1, 20):
        g.set(0, y, Tile.solid)
        g.set(39, y, Tile.solid)
    for x in range(20, 26):
        for y in range(1, 4):
            g.set(x, y, Tile.solid)
    for k in range(3):
        g.set(17 + k, 1 + k, Tile.slope_up_right)
        for y in range(1, 1 + k):
            g.set(17 + k, y, Tile.solid)
    for x in range(8, 12):
        g.set(x, 3, Tile.one_way)
    for x in range(30, 33):
        g.set(x, 4, Tile.solid)
    w.set_tiles(g^)
    return w^


def tick(mut c: MoverOf[2], mut w: World[2], wish: Real, press: Bool = False, held: Bool = False, down: Bool = False) raises:
    walk(c, w, Vec2(wish * 6, 0), press, held, down, DT)
    w.step(DT)


def settle(mut c: MoverOf[2], mut w: World[2]) raises:
    for _ in range(60):
        tick(c, w, 0)


def case_stand_walk(mut s: Suite) raises:
    var w = level()
    var c = walker(w, Vec2(3, 3))
    settle(c, w)
    s.check(c.cc.on_ground, "lands and is grounded")
    s.almost(Float64(c.cc.foot()[1]), 1.01, "feet a skin above the floor", tol=1e-3)
    var x0 = c.cc.position[0]
    for _ in range(60):
        tick(c, w, 1)
    s.almost(Float64(c.cc.position[0] - x0), 5.75, "60 ticks of walking cover 5.75 m", tol=0.005)
    s.almost(Float64(w.position(w.id_of(c.cc.own))[0]), Float64(c.cc.position[0]), "world body follows the controller", tol=1e-4)
    print("  walked", c.cc.position[0] - x0)


def case_jump(mut s: Suite) raises:
    var w = level()
    var c = walker(w, Vec2(3, 3))
    settle(c, w)
    var y0 = c.cc.foot()[1]
    var apex: Real = 0
    tick(c, w, 0, True, True)
    for _ in range(120):
        tick(c, w, 0, False, True)
        apex = max(apex, c.cc.foot()[1] - y0)
    s.almost(Float64(apex), 3.2, "held jump apex 3.2 m", tol=0.14)
    s.check(c.cc.on_ground, "lands again")
    var w2 = level()
    var c2 = walker(w2, Vec2(3, 3))
    settle(c2, w2)
    var y2 = c2.cc.foot()[1]
    var apex2: Real = 0
    tick(c2, w2, 0, True, True)
    for _ in range(90):
        tick(c2, w2, 0, False, False)
        apex2 = max(apex2, c2.cc.foot()[1] - y2)
    s.check(apex2 < 1.6, "tapped jump is cut below half")
    print("  apex held", apex, "tapped", apex2)


def run_off_ledge(late: Int) raises -> Bool:
    """Walk right off the ledge (x 26) and press jump `late` ticks after
    leaving the ground; True if it jumped (rose)."""
    var w = level()
    var c = walker(w, Vec2(23, 5))
    settle(c, w)
    var air = -1
    for _ in range(120):
        if air >= 0:
            air += 1
        var press = air == late
        tick(c, w, 1, press, press)
        if not c.cc.on_ground and air < 0:
            air = 0
        if press:
            return c.cc.velocity[1] > 0
    return False


def case_coyote_buffer(mut s: Suite) raises:
    s.check(run_off_ledge(3), "jump 3 ticks after the ledge: coyote jump")
    s.check(not run_off_ledge(9), "jump 9 ticks after the ledge: no jump")
    var w = level()
    var c = walker(w, Vec2(3, 4))
    var jumped_on_landing = False
    var pressed_at = -1
    for k in range(120):
        # press when 4 ticks from landing: the feet are within 4 ticks of fall
        var press = False
        if pressed_at < 0 and c.cc.velocity[1] < 0 and c.cc.foot()[1] + c.cc.velocity[1] * DT * 4 < 1.0:
            press = True
            pressed_at = k
        var was_air = not c.cc.on_ground
        tick(c, w, 0, press, True)
        if pressed_at >= 0 and k > pressed_at and was_air and c.cc.velocity[1] > 0:
            jumped_on_landing = True
            break
    s.check(jumped_on_landing, "buffered press jumps on landing")


def case_walls(mut s: Suite) raises:
    var w = level()
    var c = walker(w, Vec2(15, 3))
    settle(c, w)
    for _ in range(120):
        tick(c, w, 1)
        if c.cc.position[0] > 16.9:
            break
    # the ramp starts at 17; walk left into the wall at x 1 instead
    var w2 = level()
    var c2 = walker(w2, Vec2(3, 3))
    settle(c2, w2)
    for _ in range(90):
        tick(c2, w2, -1)
    s.almost(Float64(c2.cc.position[0]), 1.31, "wall stops it a radius + skin from x 1", tol=0.005)
    var w3 = level()
    var c3 = walker(w3, Vec2(31.5, 3))
    settle(c3, w3)
    tick(c3, w3, 0, True, True)
    var top: Real = 0
    for _ in range(60):
        tick(c3, w3, 0, False, True)
        top = max(top, c3.cc.position[1] + 0.6)
    s.check(top <= 4.0 + 1e-3, "ceiling at y 4 stops the jump")
    print("  wall x", c2.cc.position[0], "head top under ceiling", top)


def case_one_way(mut s: Suite) raises:
    var w = level()
    var c = walker(w, Vec2(9.5, 3))
    settle(c, w)
    tick(c, w, 0, True, True)
    for _ in range(120):
        tick(c, w, 0, False, True)
    s.almost(Float64(c.cc.foot()[1]), 4.01, "jumps up through the one-way strip and lands on it", tol=1e-3)
    s.check(c.cc.on_ground and c.cc.ground_one_way, "grounded on a one-way tile")
    for _ in range(30):
        tick(c, w, 0)
    s.almost(Float64(c.cc.foot()[1]), 4.01, "stays on it", tol=1e-3)
    tick(c, w, 0, True, True, True)
    for _ in range(90):
        tick(c, w, 0)
    s.almost(Float64(c.cc.foot()[1]), 1.01, "down + jump drops to the floor", tol=1e-3)


def case_slope(mut s: Suite) raises:
    var w = level()
    var c = walker(w, Vec2(14, 3))
    settle(c, w)
    var airborne = 0
    var max_err: Real = 0
    for _ in range(120):
        tick(c, w, 1)
        if not c.cc.on_ground:
            airborne += 1
        var fx = c.cc.position[0]
        if fx > 17.5 and fx < 19.5:
            # the capsule bottom touches the 45-degree ramp y = x - 16 at a
            # point r (1 - 1/sqrt 2) below its lowest centre point offset
            var want = (fx - 16) + 0.3 * (1.4142135 - 1) + 0.01 * 1.4142135
            max_err = max(max_err, abs(c.cc.foot()[1] - want))
        if c.cc.position[0] > 22:
            break
    s.check(airborne == 0, "walking up the ramp never leaves the ground")
    s.check(max_err < 0.02, "feet follow the ramp")
    s.almost(Float64(c.cc.foot()[1]), 4.01, "on the ledge top", tol=1e-3)
    var air_down = 0
    for _ in range(120):
        tick(c, w, -1)
        if not c.cc.on_ground:
            air_down += 1
        if c.cc.position[0] < 14:
            break
    s.check(air_down == 0, "walking down the ramp stays grounded (snap)")
    print("  ramp: airborne up", airborne, "down", air_down, "max feet error", max_err)


def case_platform(mut s: Suite) raises:
    var w = level()
    var plat = w.add_body(Poly2.box(1.5, 0.1), Vec2(5, 2), Rot2.identity(), Motion.kinematic)
    var c = walker(w, Vec2(5, 3.5))
    for _ in range(30):
        w.move_to(plat, Vec2(5, 2), Rot2.identity(), DT)
        tick(c, w, 0)
    s.check(c.cc.on_ground and c.cc.ground_body == plat.slot, "stands on the platform")
    var dx0 = c.cc.position[0] - w.position(plat)[0]
    for k in range(120):
        w.move_to(plat, Vec2(5 + Real(k + 1) * 2 * DT, 2), Rot2.identity(), DT)
        tick(c, w, 0)
    var dx = c.cc.position[0] - w.position(plat)[0]
    s.check(abs(dx - dx0) < 0.01, "carried by the 2 m/s platform")
    s.almost(Float64(w.position(plat)[0]), 9, "platform moved 4 m", tol=1e-3)

    var w2 = level()
    var p2 = w2.add_body(Poly2.box(1.5, 0.1), Vec2(5, 3), Rot2.identity(), Motion.kinematic)
    w2.set_one_way(p2, True)
    var c2 = walker(w2, Vec2(5, 2))
    settle(c2, w2)
    tick(c2, w2, 0, True, True)
    for _ in range(120):
        tick(c2, w2, 0, False, True)
    s.almost(Float64(c2.cc.foot()[1]), 3.11, "through a one-way kinematic platform and onto it", tol=1e-3)
    print("  platform drift", dx - dx0)


def case_crate(mut s: Suite) raises:
    var w = level()
    var crate = w.add_body(Poly2.box(0.4, 0.4), Vec2(6, 1.4), Rot2.identity(), Motion.dynamic)
    var c = walker(w, Vec2(3, 3))
    settle(c, w)
    var x0 = w.position(crate)[0]
    for _ in range(90):
        tick(c, w, 1)
    s.check(w.position(crate)[0] > x0 + 1, "walking into a crate pushes it")
    s.check(c.cc.position[0] < w.position(crate)[0], "and stays behind it")
    print("  crate moved", w.position(crate)[0] - x0)


def run_inputs() raises -> Tuple[Vec2, UInt64]:
    var w = level()
    var c = walker(w, Vec2(3, 3))
    for k in range(300):
        var wish = Real(1) if (k // 40) % 3 != 2 else Real(-1)
        var press = k % 50 == 10
        tick(c, w, wish, press, (k % 50) < 25, k % 97 == 0)
    return (c.cc.position, w.hash())


def case_determinism(mut s: Suite) raises:
    var a = run_inputs()
    var b = run_inputs()
    s.check(a[0][0] == b[0][0] and a[0][1] == b[0][1] and a[1] == b[1], "same inputs, same bits")
    print("  final", a[0][0], a[0][1], "hash", hex(a[1]))


def main() raises:
    var s = Suite("character2d")
    case_stand_walk(s)
    case_jump(s)
    case_coyote_buffer(s)
    case_walls(s)
    case_one_way(s)
    case_slope(s)
    case_platform(s)
    case_crate(s)
    case_determinism(s)
    s.finish()
