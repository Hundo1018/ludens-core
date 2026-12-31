# tier: integration
"""3D bodies at the rim of a 2D plate (17.107 step 3, issues #333 and #341): a box that leans on the rim of a wall and is
rammed by a fast block does not get through the wall, and a leaning board that falls past a rim keeps the rim outside."""
from std.math import abs, cos, sin
from geometry.quat import Quat
from geometry.vec import Real, Vec2, Vec3
from harness.runner import Suite
from physics2d.dim_mixed import MixedWorld
from physics2d.dim_world import Material, Shape3
from physics2d.motion import Motion
from physics2d.shape2d import Poly2, Rot2
from physics2d.tile2d import Tile, TileGrid2

comptime DT: Real = 1.0 / 60.0
comptime DEG: Real = 3.14159265358979 / 180.0


struct Dice(Copyable, Movable):
    var state: UInt64

    def __init__(out self, seed: UInt64):
        self.state = seed

    def next(mut self, lo: Real, hi: Real) -> Real:
        self.state = self.state * 6364136223846793005 + 1442695040888963407
        return lo + (hi - lo) * Real(Int((self.state >> 33) % 1000003)) / Real(1000003)


def rammed(mut dice: Dice) raises -> Tuple[Bool, Real]:
    """A 0.2 m box without friction, its centre up to 14 cm outside the face x = 0 of a 2 m wide 2D wall and up to 10 cm
    off its plane, turned by up to 30 degrees, goes through the plane at 5 to 30 m/s while a kinematic block hits it from
    behind at 20 to 300 m/s. Did its centre go through the plane over the wall, and how near did it come to the plane
    there?"""
    var x = dice.next(-0.14, 0)
    var z = dice.next(-0.1, 0.1)
    var vx = dice.next(0, 20)
    var vz = dice.next(5, 30)
    var turn = dice.next(-30, 30)
    var push = dice.next(20, 300)
    var late = dice.next(0.3, 2.5)
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    _ = w.add_2d(Poly2.box(1, 5), Vec2(1, 0), Rot2.identity(), Motion.static, 1)
    var box = w.add_3d(Shape3.box(0.1, 0.1, 0.1), Vec3(x, 0, z, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), turn * DEG), Motion.dynamic, 1)
    var half = Real(0.1) * (cos(turn * DEG) + abs(sin(turn * DEG)))
    var block = w.add_3d(Shape3.box(0.1, 3, 3), Vec3(x - half - 0.1 - push * DT * late, 0, 0, 0), Quat.identity(), Motion.kinematic, 1)
    w.w3.set_material(w.body(box), Material(friction=0))
    w.w3.set_material(w.body(block), Material(friction=0))
    var i = w.body(box).slot
    w.w3.v[w.body(block).slot] = Vec3(push, 0, 0, 0)
    w.w3.v[i] = Vec3(vx, 0, -vz if z > 0 else vz, 0)
    var low: Real = 9
    var over = False
    var was = Vec3(x, 0, z, 0)
    for _ in range(12):
        w.step(DT)
        var c = w.w3.c[i]
        for q in range(1, 51):
            var p = was + (c - was) * (Real(q) / 50)
            if p[0] > 0.001 and p[0] < 2:
                low = min(low, abs(p[2]))
        if was[2] * c[2] < 0:
            var at = (was + (c - was) * (was[2] / (was[2] - c[2])))[0]
            over = over or (at > 0 and at < 2)
        was = c
    return (over, low)


def face(w: MixedWorld, i: Int, h: Vec3) -> Tuple[Real, Real, Real]:
    """Where the face that looks to the rim goes through the plane, its slope there, and how far along the board."""
    var axis = w.w3.q[i].rotate(Vec3(0, 0, 1, 0))
    var side = w.w3.q[i].rotate(Vec3(1, 0, 0, 0))
    if abs(axis[2]) < 0.3 or abs(side[0]) < 0.3:
        return (Real(0), Real(0), Real(0))
    var along = -w.w3.c[i][2] / axis[2]
    return (w.w3.c[i][0] + axis[0] * along + h[0] / abs(side[0]), abs(side[0]), along)


def board(h: Vec3, at: Vec3, q: Quat, v: Vec3, spin: Real, pull: Real, plate: Bool, tiles: Bool = False) raises -> Tuple[Real, Real, Bool]:
    """How deep the rim got behind the face, where the face was at x when its lower end went through the plane, and
    whether the board got past. With `tiles` the 2 m wall is 4 by 4 solid cells instead of one 2D body."""
    var w = MixedWorld(Vec3(0, 0, -pull, 0))
    if plate and tiles:
        var g = TileGrid2(Vec2(0, -1), 0.5, 4, 4)
        for y in range(4):
            for x in range(4):
                g.set(x, y, Tile.solid)
        w.w2s[0].set_tiles(g^)
    elif plate:
        _ = w.add_2d(Poly2.box(1, 1), Vec2(1, 0), Rot2.identity(), Motion.kinematic, 1)
    var i = w.body(w.add_3d(Shape3.box(h[0], h[1], h[2]), at, q, Motion.dynamic, 1)).slot
    w.w3.v[i] = v
    w.w3.w[i] = Vec3(0, spin, 0, 0)
    var far: Real = -10
    var first: Real = -10
    var before = face(w, i, h)
    for _t in range(40):
        w.step(DT)
        var f = face(w, i, h)
        if f[1] == 0:
            break
        if f[2] > h[2]:
            return (far, first, True)
        if f[2] >= -h[2]:
            if first == -10:
                var part = (-h[2] - before[2]) / max(f[2] - before[2], Real(1e-6))
                first = before[0] + (f[0] - before[0]) * part
            far = max(far, f[0] * f[1])
        before = f
    return (far, first, False)


def spun(board_seed: Int, tiles: Bool, f: Real) raises -> Real:
    """A board 1 to 3 m long that turns at 30 to 60 rad/s falls at 2 to 60 m/s on a plate 4 m wide. How deep the plate
    gets into it in 1.5 s, as a part of its least half extent. `f` scales the speed."""
    var dice = Dice(UInt64(board_seed))
    for _ in range(3):
        _ = dice.next(0, 1)
    var h = Vec3(dice.next(0.04, 0.12), dice.next(0.1, 0.4), dice.next(0.5, 1.5), 0)
    var q = Quat.from_axis_angle(Vec3(0, 1, 0, 0), dice.next(0, 360) * DEG)
    var w = MixedWorld(Vec3(0, 0, -10, 0))
    if tiles:
        var g = TileGrid2(Vec2(-2, -1), 0.5, 8, 4)
        for y in range(4):
            for x in range(8):
                g.set(x, y, Tile.solid)
        w.w2s[0].set_tiles(g^)
    else:
        _ = w.add_2d(Poly2.box(2, 1), Vec2(0, 0), Rot2.identity(), Motion.static, 1)
    var i = w.body(w.add_3d(Shape3.box(h[0], h[1], h[2]), Vec3(dice.next(-1.8, 1.8), 0, h[2] + 0.2, 0), q, Motion.dynamic, 1)).slot
    w.w3.v[i] = Vec3(dice.next(-3, 3), 0, -dice.next(2, 60), 0) * f
    w.w3.w[i] = Vec3(0, dice.next(30, 60) * (Real(1) if dice.next(0, 1) < 0.5 else Real(-1)), 0, 0)
    var least = min(h[0], h[1])
    var most: Real = -9
    for _ in range(90):
        w.step(DT)
        var c = w.w3.c[i]
        if abs(c[0]) > 4 or abs(c[2]) > 2:
            continue
        var back = w.w3.q[i].conjugate()
        for y in range(-4, 5):
            for x in range(-40, 41):
                var l = back.rotate(Vec3(Real(x) * 0.05, Real(y) * 0.25, 0, 0) - c)
                most = max(most, min(min(h[0] - abs(l[0]), h[1] - abs(l[1])), h[2] - abs(l[2])))
    return most / least


def main() raises:
    var s = Suite("dim_rim")

    # #341: before the fix 8 of these 4000 went through, and 68 got to within 5 cm of the plane; now 0 and 3
    var over = 0
    var deep = 0
    for seed in [7, 8]:
        var dice = Dice(UInt64(seed))
        for _ in range(2000):
            var got = rammed(dice)
            over += Int(got[0])
            deep += Int(got[1] < 0.05)
    s.eqi(over, 0, "a box that leans on the rim of a wall, rammed at 20 to 300 m/s: none of 4000 gets through the wall")
    s.check(deep <= 10, "at most 10 sink in to within 5 cm of its plane (" + String(deep) + ")")

    # #333: a 3 m board, 10 cm thick, its lower end 6 cm beside the rim
    var h = Vec3(0.05, 0.3, 1.5, 0)
    for pull in [Real(10), Real(0)]:
        for tilt in [Real(5), Real(12), Real(20)]:
            for down in [Real(10), Real(30), Real(70)]:
                var q = Quat.from_axis_angle(Vec3(0, 1, 0, 0), tilt * DEG)
                var at = Vec3(h[2] * sin(tilt * DEG) - 0.06, 0, h[2] * cos(tilt * DEG) + 0.1, 0)
                var got = board(h, at, q, Vec3(0, 0, -down, 0), 0, pull, True)
                s.check(got[0] < 0.02, "a board " + String(Int(tilt)) + " degrees off, falling at " + String(Int(down)) + " m/s with gravity " + String(Int(pull)) + ": the rim stays within 2 cm of its face")

    # #419: long boards that turn over the rim until they lie almost in its plane, and boards 15 to 17 degrees off that
    # had lost the contact with the rim. Thickness, length, tilt, drift, fall, spin, gravity, how far beside the rim
    var steep: List[List[Real]] = [
        [0.0453, 1.96, 12.78, 2.757, -76.86, 0.788, 0, 0.086],
        [0.0833, 1.875, 11.59, -0.354, -70.25, 2.334, 10, 0.01],
        [0.0588, 1.612, 14.0, 1.555, -61.87, 0.657, 0, 0.147],
        [0.1098, 0.511, 9.786, -0.603, -13.78, 2.361, 10, 0.0242],
        [0.0948, 1.409, 8.952, -0.745, -47.21, 2.964, 0, 0.0622],
    ]
    for p in steep:
        var q = Quat.from_axis_angle(Vec3(0, 1, 0, 0), p[2] * DEG)
        var at = Vec3(p[1] * sin(p[2] * DEG) - p[0] / cos(p[2] * DEG) - p[7], 0, p[1] * cos(p[2] * DEG) + 0.2, 0)
        var got = board(Vec3(p[0], 0.2, p[1], 0), at, q, Vec3(p[3], 0, p[4], 0), p[5], p[6], True)
        var by = got[0] - p[0] * 0.25
        s.check(by < 0.01, "a board " + String(p[1] * 2) + " m long, falling at " + String(-p[4]) + " m/s, turns past the rim: less than 1 cm over the inset")
        if by >= 0.01:
            print("  over the inset by", by)

    # at random: tilt, thickness, length, speed, drift and spin. The core that is swept lies a quarter of the half
    # thickness inside the face. Boards whose lower end comes down on the plate are left out. Of 3000 boards 61 went more
    # than 5 cm in and 143 more than 2 cm before a turn was taken back in the plane (#419), then 3 and 13, and now 1 and 4.
    # Beside a wall of tiles 24 and 26 of 3000 went more than 5 cm in, at the corners that two cells share (#474), now 1.
    var dice = Dice(3)
    var all = 0
    var sunk = 0
    var far = 0
    var tile_sunk = 0
    var tile_far = 0
    while all < 700:
        var size = Vec3(dice.next(0.04, 0.12), dice.next(0.1, 0.4), dice.next(0.5, 2), 0)
        var tilt = dice.next(1, 40)
        var q = Quat.from_axis_angle(Vec3(0, 1, 0, 0), tilt * DEG)
        var at = Vec3(size[2] * sin(tilt * DEG) - size[0] / cos(tilt * DEG) - dice.next(0.01, 0.2), 0, size[2] * cos(tilt * DEG) + 0.2, 0)
        var v = Vec3(dice.next(-1, 3), 0, -dice.next(5, 80), 0)
        var spin = dice.next(-3, 3)
        var pull = Real(10) if dice.next(0, 1) < 0.5 else Real(0)
        var free = board(size, at, q, v, spin, pull, False)
        if free[1] > -0.005 or free[0] < 0.02:
            continue
        all += 1
        var over_inset = board(size, at, q, v, spin, pull, True)[0] - size[0] * 0.25
        sunk += Int(over_inset > 0.02)
        far += Int(over_inset > 0.05)
        var over_cell = board(size, at, q, v, spin, pull, True, True)[0] - size[0] * 0.25
        tile_sunk += Int(over_cell > 0.02)
        tile_far += Int(over_cell > 0.05)
    s.check(sunk <= 7, "700 boards at random: the rim is more than 2 cm behind the core's face for at most 7 (" + String(sunk) + ")")
    s.check(far <= 2, "more than 5 cm for at most 2 (" + String(far) + ")")
    s.check(tile_sunk <= 7, "the same boards beside a wall of tiles: more than 2 cm for at most 7 (" + String(tile_sunk) + ")")
    s.check(tile_far <= 2, "more than 5 cm for at most 2 (" + String(tile_far) + ")")

    # a board whose lower corner comes down on the plate 2 cm from the rim (#419). The sweep stopped it there, and the
    # next tick took the two for bodies beside each other, for that was the shorter way out: nothing held its fall, the
    # rim got up to 16 cm in, and the second one stood still in the air at 50 m/s. 21 speeds that differ by 2e-5 each
    var late = 0
    for tiles in range(2):
        for k in range(2):
            var h = Vec3(0.073995814, 0.22969794, 0.999313, 0) if k == 0 else Vec3(0.114854574, 0.12751544, 1.4073479, 0)
            var tilt = Real(11.734868) if k == 0 else Real(10.046491)
            var at = Vec3(0.09471543, 0, 1.1784266, 0) if k == 0 else Vec3(0.10679199, 0, 1.5857685, 0)
            var v = Vec3(1.5776923, 0, -70.324165, 0) if k == 0 else Vec3(1.3095424, 0, -49.947716, 0)
            var spin = Real(-2.7932878) if k == 0 else Real(-1.9047527)
            var pull = Real(10) if k == 0 else Real(0)
            for n in range(-10, 11):
                var f = Real(1) + Real(n) * Real(2e-5)
                var got = board(h, at, Quat.from_axis_angle(Vec3(0, 1, 0, 0), tilt * DEG), v * f, spin, pull, True, tiles == 1)
                late += Int(got[0] - h[0] * 0.25 > 0.05)
    s.eqi(late, 0, "two boards that land with a corner 2 cm inside the rim, 84 falls: the rim stays less than 5 cm in")

    # the sweep moves a body along its path with the turn it has at the end of the tick, so nothing held the turn itself:
    # a board that a rim had set turning by 0.7 radians a tick turned through the plate, and the plate stayed 7 cm in it,
    # 21 cm by the measure above (#419)
    var turned = 0
    for n in range(-20, 21):
        var f = Real(1) + Real(n) * Real(2e-5)
        var got = board(Vec3(0.074395925, 0.1982584, 1.6260644, 0), Vec3(0.5386332, 0, 1.617163, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), Real(29.36315) * DEG), Vec3(2.8812873, 0, -76.2104, 0) * f, -1.3984237, 10, True)
        turned += Int(got[0] - Real(0.074395925) * 0.25 > 0.05)
    s.eqi(turned, 0, "a board that the rim sets turning at 42 rad/s, 41 falls: it does not turn through the plate")

    # seven of 6000 such boards. Before the fix the plate and the tiles got to the middle of each of them at every speed;
    # over all 6000 on both it was 48, now 15
    var middle = 0
    for k in [1506, 2487, 2732, 3756, 5148, 5744, 6500]:
        for tiles in range(2):
            for n in range(-5, 6):
                middle += Int(spun(k, tiles == 1, Real(1) + Real(n) * Real(8e-5)) > 0.75)
    s.eqi(middle, 0, "boards that turn at 30 to 60 rad/s fall on a plate and on tiles, 154 falls: it never gets to the middle of one")

    s.finish()
