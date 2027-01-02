# tier: integration
"""A 3D body lies on a 2D entity wherever their outlines cross (ROADMAP
17.107; `MixedWorld` face contacts in `physics2d/dim_mixed.mojo`). dt = 1/60.

The contact used to look only at the 3D box's corners over the 2D shape and at
the 2D shape's own points under the box. A plank across a plate narrower than
it has neither, and fell through. A plank with one end more than `FACE_DEPTH`
past the plane was handled as one that passes through the plane, and fell
through too, although a plate held its middle.

Every scene is in "table" coordinates: x and y in the plane, z away from it on
the side the 3D bodies come from; gravity is 10 m/s^2 along -z. `Table` puts
them on a plane of any orientation, on either side of it.

  1. A plank 4 x 0.5 x 0.2 with its middle on a plate narrower than it: a bar
     0.5 wide, a circle and a capsule of radius 0.25, a hexagon, a plate inside
     its outline. Set down and dropped from 0.1 and 1 m, lying and on its side,
     the plate static and dynamic, from both sides of the plane: after 15 s it
     sleeps within 5 mm of its height, level within 0.01 rad. (Not on its side
     from 1 m: it tips over then on a 3D bar as well.)
  2. The same dropped tilted, 1 to 15 degrees along and 1 to 30 across: it
     ends lying on the plate, within 5 mm.
  3. Its centre 3 cm inside the plate's rim: it stays. 3 cm outside: it tips
     and falls past.
  4. A ramp from a 3D floor 1 m below up over the rim, at 20 and 35 degrees
     (at 35 its centre is below the plane): it rests there.
  5. A bridge over a gap of 2 m between two plates carries a box of three
     times its mass.
  6. Shot at the bar at 20 and 60 m/s, level and tilted 10 degrees, turned
     about z: a quarter of a second later the plank's centre has not been
     nearer to the plane than 5 cm. (It may then turn over and fall past.)
  7. 200 random boxes (0.1 to 3 m long) on random plates (3 to 8 corners,
     circles, capsules) on random planes, the centre inside the rim: all rest
     at their height within 5 mm. The same with the centre outside: none stays.
  8. The force on the plank asleep across the bar is its weight within 1 %; a
     2D sensor strip under its middle, with no corner over it, reports it.
  9. A dynamic bar moving at 2 m/s carries the plank with it; the momentum in
     the plane is kept (1e-3).
 10. Over the rim it goes the way it goes over that of a 3D plate 1 cm thick,
     within 2 cm and 5 % of the time: a plank sliding down over the rim almost
     without friction and a cube sliding across it; a ball rolling, which can
     leave the rim a tick earlier, within 3 cm. Planks that
     tip, straight, turned by 30 degrees and over the plate's corner, within
     5 cm: put down 1 mm aside, the plank on the 3D plate itself goes up to
     4.6 cm another way (built with FMA).
 11. A plank tipping off a dynamic plate pushes it the other way; the momentum
     in the plane is kept (1e-3).
 12. A plane seen from the side, gravity in it: a 3D body that goes through it
     stands on the 2D floor with its cross-section, however it leans. A box
     leaning 0 to 85 degrees towards the viewer, its centre in the plane and
     0.15 m off it on either side, comes to rest flat on the floor and stays
     that far from the plane; so does a ball 0.95 of its radius off it on its
     small section. Of 100 boxes turned any way, on one floor and on a floor
     of loose 2D blocks, at most 2 stay on an edge (#319). Pushed along the
     normal at 0.2 and 1 m/s, awake and asleep, a ball that stands on the
     floor stands on its section, smaller every tick, until 0.25 s later or
     until it has left the plane, and is never pushed away from the plane.
 13. As 10, 120 random throws: boxes of 0.1 to 1.6 m and balls, up to 10 cm
     beside the rim, sliding at up to 2 m/s, friction 0 to 0.9. All balls stay
     within 2 cm of their path on the 3D plate, half of the boxes within 3 cm
     and three quarters within 7 cm. (Started 1 mm to the side, one in ten of
      them leaves its own path on the 3D plate by more than 12 cm.)
 14. Bodies much heavier than a dynamic plate. A ball and a cube on its edge,
     500 kg, wedged in the gap between two plates of 1 kg that walls hold, stay
     as high as between static plates within 5 mm and sleep, the plates less
     than 5 mm in the walls. 1 to 10000 kg on boards of 0.2 to 5 kg, on a
     narrow and a wide plate, static and dynamic, stay in place and sleep
     within 1.5 s; awake and asleep, the force on the plate is within 1 % of
     that on a 3D body of its size. (A light body in a pile acts with a tenth
     of the heaviest one's mass, so under 5000 kg it is 1.1 times the weight.)
     A plank of 0.2 kg across a dynamic bar of 480 kg presses on it with its
     own weight.
 15. A plank that tips over the rim without sliding (friction 20) turns as fast
     as a rigid body about a hinge there, by its energy: within 3 % at 60 Hz
     and 1 % at 240 Hz, from 5 to 40 degrees.
 16. A floor in pieces, seen from the side: 200 boxes, 200 hulls and 200 capsules
     turned any way, their centres up to 0.6 of the smallest half extent off the plane,
     dropped on a row of static 2D blocks, of loose ones, and on tiles that a
     block goes on from. None leaves the plane at a joint, as none does on one
     long block (#427).
 17. The same floors, 600 plates 4 to 12 cm thick. One that turns on a corner
     which is a little past the plane does not lie on the floor's face with
     that corner: at most 1 of the 2400 leaves the plane (#449).
 18. Plates 2 to 5 cm thick that turn on such a floor until they are parallel
     to the plane: they stand on it all the same. 500 on one long block: none
     leaves the plane. 40 throws that went wrong before, on a row of blocks and
     on a row of loose ones: at most 6 do. Those stick in the joint between
     two blocks, which hold them from the sides only (#449).
 19. 20 more such throws on the two rows, which all left the plane while the
     plate that the plane cuts through its middle could count as lying on the
     block beside it: at most 3 do (#457).
 20. Such plates that hop while they are parallel to the plane, which cuts
     them, on the three floors and on tiles, each dropped from 41 heights
     within 0.4 mm. They touch nothing for a tick and stay in the plane all the
     same: none leaves it (#457).
 21. Four more, which the plane cuts through the middle, on the two
     floors that stand still and on the row of loose blocks. The lower edge swings to
     the front of the floor before the cross-section comes down on it: none
     leaves the plane.
"""

from std.math import atan2, sqrt, tan
from geometry.trig import sin, cos
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3, dot
from geometry.quat import Quat
from physics2d.shape2d import Poly2, Rot2
from physics2d.dim_world import Material, Shape3, World
from physics2d.motion import Motion
from physics2d.dim_mixed import MixedWorld, Plane3, EntityId
from physics2d.hull3 import Hull3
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


struct Table(Movable):
    """A mixed world with one more plane; its scenes are given in table
    coordinates (above)."""

    var w: MixedWorld
    var pl: Plane3
    var side: Real

    def __init__(out self, side: Real = 1, q: Quat = Quat.identity(), origin: Vec3 = Vec3(0, 0, 0, 0)):
        self.pl = Plane3.make(origin, q)
        self.side = side
        self.w = MixedWorld(self.pl.n * (Real(-10) * side))
        _ = self.w.add_plane(self.pl)

    def plate(mut self, shape: Poly2, x: Real, y: Real, turn: Real = 0, motion: Motion = Motion.static) raises -> EntityId:
        """On the plane; `turn` as seen from the table's upper side."""
        return self.w.add_2d(shape, Vec2(x, self.side * y), Rot2.from_angle(self.side * turn), motion, 1, 1)

    def turned(self, q: Quat) -> Quat:
        var frame = self.pl.q
        if self.side < 0:
            frame = frame * Quat(1, 0, 0, 0)  # half a turn about u: z is down
        return (frame * q).normalized()

    def put(mut self, shape: Shape3, at: Vec3, q: Quat, motion: Motion = Motion.dynamic, density: Real = 1) raises -> EntityId:
        var p = self.pl.from_plane(at[0], self.side * at[1], self.side * at[2])
        return self.w.add_3d(shape, p, self.turned(q), motion, density)

    def at(self, e: EntityId) -> Vec3:
        var p = self.pl.to_plane(self.w.w3.c[self.w.body(e).slot])
        return Vec3(p[0], self.side * p[1], self.side * p[2], 0)

    def axis(self, e: EntityId, a: Vec3) -> Vec3:
        """Where the body axis `a` points, table coordinates."""
        var d = self.pl.dir_to_plane(self.w.w3.q[self.w.body(e).slot].rotate(a))
        return Vec3(d[0], self.side * d[1], self.side * d[2], 0)

    def push(mut self, e: EntityId, v: Vec3):
        self.w.w3.v[self.w.body(e).slot] = self.pl.dir_from_plane(v[0], self.side * v[1], self.side * v[2])

    def support(mut self, kind: Int) raises -> EntityId:
        """What a pile stands on: a bar 0.4 wide (even) or a floor (odd); a 3D
        body (0, 1), a static (2, 3) or a dynamic 2D plate (4, 5)."""
        if kind < 2:
            var h = Shape3.box(0.2, 0.6, 0.05) if kind == 0 else Shape3.box(2, 2, 0.05)
            return self.put(h, Vec3(0, 0, -0.05, 0), Quat.identity(), Motion.static)
        return self.plate(Poly2.box(0.2, 0.6) if kind & 1 == 0 else Poly2.box(2, 2), 0, 0, 0, Motion.static if kind < 4 else Motion.dynamic)

    def press(self, e: EntityId) -> Real:
        """The force along the normal with which the entity holds up what lies
        on it, in the last tick (`events_on`)."""
        var f: Real = 0
        var all = self.w.contacts_of(e)  # seen from it: `push` is on the other
        for k in range(len(all)):
            f += self.side * dot(all[k].push, self.pl.n) / DT
        return f

    def run(mut self, ticks: Int):
        for _ in range(ticks):
            self.w.step(DT)


def about_y(deg: Real) -> Quat:
    return Quat.from_axis_angle(Vec3(0, 1, 0, 0), deg * DEG)


def about_x(deg: Real) -> Quat:
    return Quat.from_axis_angle(Vec3(1, 0, 0, 0), deg * DEG)


def about_z(deg: Real) -> Quat:
    return Quat.from_axis_angle(Vec3(0, 0, 1, 0), deg * DEG)


def ngon(n: Int, r: Real, squash: Real = 1) raises -> Poly2:
    var pts = List[Vec2]()
    for k in range(n):
        var a = Real(2) * Real(3.14159265358979) * Real(k) / Real(n)
        pts.append(Vec2(r * cos(a), r * squash * sin(a)))
    return Poly2.polygon(pts)


def small_plate(k: Int) raises -> Tuple[String, Poly2]:
    if k == 0:
        return (String("a bar 0.5 wide"), Poly2.box(0.25, 2))
    if k == 1:
        return (String("a circle of radius 0.25"), Poly2.circle(Vec2(0, 0), 0.25))
    if k == 2:
        return (String("a capsule of radius 0.25"), Poly2.capsule(Vec2(0, -1), Vec2(0, 1), 0.25))
    if k == 3:
        return (String("a hexagon 0.6 wide"), ngon(6, 0.3))
    return (String("a plate inside its outline"), Poly2.box(0.5, 0.2))


def rests(t: Table, e: EntityId, height: Real, up: Vec3) raises -> Tuple[Bool, String]:
    """Asleep, at `height` within 5 mm, the body axis `up` upright within 0.01."""
    var z = t.at(e)[2]
    var a = t.axis(e, up)
    var lean = sqrt(a[0] * a[0] + a[1] * a[1])
    var asleep = t.w.is_sleeping(e)
    var note = "height off by " + String((z - height) * 1000) + " mm, lean " + String(lean) + (", asleep" if asleep else ", awake")
    return (asleep and abs(z - height) < 0.005 and lean < 0.01, note)


@fieldwise_init
struct Throw(Copyable, Movable):
    """A body on its way over the rim of a plate 2 `half` wide, its top at
    z = 0; `floor`: with a 3D floor 1 m below."""

    var name: String
    var half: Vec2
    var shape: Shape3
    var at: Vec3
    var q: Quat
    var v: Vec3
    var friction: Real
    var floor: Bool
    var within: Real  # m


def path_apart(t: Throw, fine: Int = 1) raises -> Tuple[Real, Real, Real]:
    """How far the body's path gets from the one that it takes on a 3D plate
    1 cm thick, by its centre and its end together, up to 5 s or until its
    centre is 1 m down; and how long the two take. By path, not by tick: a
    plank that starts to tip 0.1 s later takes the same way. The 3D plate is
    run at `fine` ticks to one; above 1 only the centres are compared."""
    var m = Material(friction=t.friction)
    var thick = World[3](Vec3(0, 0, -10, 0))
    var flat = Table()
    var b = thick.add_body(t.shape, t.at, t.q, Motion.dynamic, 1)
    var e = flat.put(t.shape, t.at, t.q)
    thick.set_material(b, m)
    flat.w.w3.set_material(flat.w.body(e), m)
    thick.v[b.slot] = t.v
    flat.push(e, t.v)
    var top = thick.add_body(Shape3.box(t.half[0], t.half[1], 0.005), Vec3(0, 0, -0.005, 0), Quat.identity(), Motion.static, 1)
    var plate = flat.plate(Poly2.box(t.half[0], t.half[1]), 0, 0)
    thick.set_material(top, m)
    flat.w.w2s[1].set_material(flat.w.body(plate), m)
    if t.floor:
        var f = thick.add_body(Shape3.box(9, 9, 0.5), Vec3(0, 0, -1.5, 0), Quat.identity(), Motion.static, 1)
        var g = flat.put(Shape3.box(9, 9, 0.5), Vec3(0, 0, -1.5, 0), Quat.identity(), Motion.static)
        thick.set_material(f, m)
        flat.w.w3.set_material(flat.w.body(g), m)
    var end = Vec3(t.shape.h[0], 0, 0, 0)
    var both: Real = 1 if fine == 1 else 0  # 0: the end does not count
    var way = List[Tuple[Vec3, Vec3]]()  # the centre and the end, tick by tick
    way.append((t.at, (t.at + t.q.rotate(end)) * both))
    for _ in range(300):
        for _ in range(fine):
            thick.step(DT / Real(fine))
        var c = thick.c[b.slot]
        way.append((c, (c + thick.q[b.slot].rotate(end)) * both))
        if c[2] < Real(-1.0 if fine == 1 else -1.2):
            break
    var apart: Real = 0
    var ticks = 0
    while ticks < 300 and (ticks == 0 or flat.at(e)[2] >= -1):
        flat.run(1)
        ticks += 1
        var c = flat.at(e)
        var x = (c + flat.w.w3.q[flat.w.body(e).slot].rotate(end)) * both
        var near = Real.max
        for k in range(len(way) - 1):
            var c0 = way[k][0]
            var x0 = way[k][1]
            var dc = way[k + 1][0] - c0
            var dx = way[k + 1][1] - x0
            var l = dot(dc, dc) + dot(dx, dx)
            # the last stretch goes on: the last tick of one may be past that of the other
            var most = Real(1) if k + 2 < len(way) else Real(3)
            var f = min(max((dot(c - c0, dc) + dot(x - x0, dx)) / l, Real(0)), most) if l > 0 else Real(0)
            var u = c - c0 - dc * f
            var v = x - x0 - dx * f
            near = min(near, dot(u, u) + dot(v, v))
        apart = max(apart, sqrt(near))
    return (apart, Real(len(way) - 1) * DT, Real(ticks) * DT)


def thin_leaves(floor: Int, seed: Int, higher: Real = 0) raises -> Bool:
    """Does a plate 2 to 4 cm thick (from seed 10000 on, 4 to 5 cm), dropped
    turned any way on a floor in a plane seen from the side, leave the plane?
    The thickness goes by the last five digits of the seed."""
    var d = Dice(UInt64(seed) * 7919)
    for _ in range(3):
        _ = d.next(0, 1)
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    if floor == 0:
        _ = w.add_2d(Poly2.box(6, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static)
    elif floor == 3:
        var g = TileGrid2(Vec2(-6, -0.5), 0.5, 24, 1)
        for x in range(24):
            g.set(x, 0, Tile.solid)
        w.w2s[0].set_tiles(g^)
    elif floor == 1:
        for x in range(-7, 8):
            _ = w.add_2d(Poly2.box(0.4, 0.5), Vec2(Real(x) * 0.8, -0.5), Rot2.identity(), Motion.static)
    else:
        for x in range(-5, 6):
            _ = w.add_2d(Poly2.box(0.5, 0.2), Vec2(Real(x) * 1.02, -0.2), Rot2.identity(), Motion.dynamic, 1)
        _ = w.add_2d(Poly2.box(8, 0.5), Vec2(0, -0.9), Rot2.identity(), Motion.static)
    var lo: Real = 0.01 if seed % 100000 < 10000 else 0.02
    var hi: Real = 0.02 if seed % 100000 < 10000 else 0.025
    var thin = Vec3(d.next(0.4, 0.8), d.next(lo, hi), d.next(0.2, 0.6), 0)
    var q = Quat(d.next(-1, 1), d.next(-1, 1), d.next(-1, 1), d.next(-1, 1)).normalized()
    var e = w.add_3d(Shape3.box(thin[0], thin[1], thin[2]), Vec3(0, 1.2 + higher, d.next(-0.6, 0.6) * thin[1], 0), q, Motion.dynamic, 1)
    var b = w.body(e).slot
    for _ in range(200):
        w.step(DT)
        if abs(w.w3.c[b][0]) > 5.2 and w.w3.c[b][1] > -0.2:
            return False  # past the end of the floor
    return not (w.w3.c[b][1] > -0.2) or abs(w.w3.c[b][2]) > 1.5


def main() raises:
    var s = Suite("dim_plate")
    var plank = Vec3(2, 0.25, 0.1, 0)

    # 1. the middle of a plank on a plate narrower than it
    for k in range(5):
        var plate = small_plate(k)
        for on_side in [False, True]:
            if on_side and k == 4:
                continue  # 0.4 deep: the same as lying
            var half = Vec3(2, 0.1, 0.25, 0) if on_side else plank
            var failed = 0
            var worst = String("")
            for side in [Real(1), Real(-1)]:
                for drop in [Real(0), Real(0.1), Real(1)]:
                    if on_side and drop == 1:
                        continue
                    for motion in [Motion.static, Motion.dynamic]:
                        var t = Table(side, Quat.from_euler(0.4, -0.7, 0.2), Vec3(1, 2, 3, 0))
                        _ = t.plate(plate[1], 0, 0, 0, motion)
                        var e = t.put(Shape3.box(half[0], half[1], half[2]), Vec3(0, 0, half[2] + drop, 0), Quat.identity())
                        t.run(900)
                        var r = rests(t, e, half[2], Vec3(0, 0, 1, 0))
                        if not r[0]:
                            failed += 1
                            worst = " (side " + String(side) + ", drop " + String(drop) + ", motion " + String(motion) + ": " + r[1] + ")"
            s.check(failed == 0, "plank " + ("on its side " if on_side else "") + "on " + plate[0] + ": rests in " + ("8 of 8" if on_side else "12 of 12") + " ways, failed " + String(failed) + worst)

    # 2. dropped tilted
    for k in range(5):
        var plate = small_plate(k)
        var failed = 0
        var worst = String("")
        for tilt in [Vec2(1, 0), Vec2(5, 0), Vec2(15, 0), Vec2(-5, 0), Vec2(0, 1), Vec2(0, 10), Vec2(0, 30), Vec2(4, 7)]:
            var t = Table()
            _ = t.plate(plate[1], 0, 0)
            var rim: Real = 0.5 if k == 4 else 0.3
            var h = Real(0.1) / cos((abs(tilt[0]) + abs(tilt[1])) * DEG) + rim * tan(abs(tilt[0]) * DEG) + Real(0.25) * tan(abs(tilt[1]) * DEG) + Real(0.02)
            var e = t.put(Shape3.box(2, 0.25, 0.1), Vec3(0, 0, h, 0), about_y(tilt[0]) * about_x(tilt[1]))
            t.run(900)
            var r = rests(t, e, 0.1, Vec3(0, 0, 1, 0))
            if not r[0]:
                failed += 1
                worst = " (tilt " + String(tilt[0]) + ", " + String(tilt[1]) + ": " + r[1] + ")"
        s.check(failed == 0, "plank dropped tilted on " + plate[0] + ": ends lying on it, failed " + String(failed) + " of 8" + worst)

    # 3. the centre just inside and just outside the rim
    for k in range(4):
        var plate = small_plate(k)
        var rim: Real = 0.3 if k == 3 else 0.25
        var t = Table()
        _ = t.plate(plate[1], 0, 0)
        _ = t.plate(plate[1], 0, 6)
        var stays = t.put(Shape3.box(2, 0.25, 0.1), Vec3(rim - Real(0.03), 0, 0.1, 0), Quat.identity())
        var falls = t.put(Shape3.box(2, 0.25, 0.1), Vec3(rim + Real(0.03), 6, 0.1, 0), Quat.identity())
        t.run(600)
        var r = rests(t, stays, 0.1, Vec3(0, 0, 1, 0))
        s.check(r[0], "centre 3 cm inside the rim of " + plate[0] + ": stays, " + r[1])
        s.check(t.at(falls)[2] < -2, "centre 3 cm outside the rim of " + plate[0] + ": falls, height " + String(t.at(falls)[2]))

    # 4. a ramp over the rim
    for deg in [Real(20), Real(35)]:
        var t = Table()
        _ = t.plate(Poly2.box(1, 2), 1, 0)
        _ = t.put(Shape3.box(4, 4, 0.5), Vec3(-2, 0, -1.5, 0), Quat.identity(), Motion.static)
        # its lower face goes through the rim (x = 0, z = 0), its lower end is on the floor
        var foot = Vec3(-Real(1) / tan(deg * DEG), 0, -1, 0)
        var along = Vec3(cos(deg * DEG), 0, sin(deg * DEG), 0)
        var out = Vec3(-sin(deg * DEG), 0, cos(deg * DEG), 0)
        var start = foot + along * Real(1.5) + out * Real(0.1)
        var e = t.put(Shape3.box(1.5, 0.25, 0.1), start, about_y(-deg))
        t.run(600)
        var gone = t.at(e) - start
        s.check(sqrt(dot(gone, gone)) < 0.02 and t.w.is_sleeping(e), "ramp at " + String(deg) + " degrees: rests over the rim, moved " + String(sqrt(dot(gone, gone))) + " m" + (", asleep" if t.w.is_sleeping(e) else ", awake"))

    # 5. a bridge with a load
    var br = Table()
    _ = br.plate(Poly2.box(0.5, 1), -1.5, 0)
    _ = br.plate(Poly2.box(0.5, 1), 1.5, 0)
    var deck = br.put(Shape3.box(2, 0.25, 0.1), Vec3(0, 0, 0.1, 0), Quat.identity())
    var load = br.put(Shape3.box(0.25, 0.25, 0.25), Vec3(0, 0, 0.46, 0), Quat.identity(), Motion.dynamic, 9.6)
    br.run(600)
    var rd = rests(br, deck, 0.1, Vec3(0, 0, 1, 0))
    var rl = rests(br, load, 0.45, Vec3(0, 0, 1, 0))
    s.check(rd[0], "bridge: the plank rests on both plates, " + rd[1])
    s.check(rl[0], "bridge: the load of three times its mass rests on it, " + rl[1])

    # 6. shot at the bar
    var past = 0
    var lowest: Real = 10
    var shots = 0
    for speed in [Real(20), Real(60)]:
        for tilt in [Real(0), Real(10)]:
            for yaw in [Real(0), Real(20), Real(-35)]:
                for lift in [Real(1.3), Real(1.7), Real(2.1)]:
                    var t = Table()
                    _ = t.plate(Poly2.box(0.25, 3), 0, 0)
                    var e = t.put(Shape3.box(2, 0.25, 0.1), Vec3(0, 0, lift, 0), about_z(yaw) * about_y(tilt))
                    t.push(e, Vec3(0, 0, -speed, 0))
                    var low: Real = 10
                    for _ in range(16):
                        t.run(1)
                        low = min(low, t.at(e)[2])
                    shots += 1
                    lowest = min(lowest, low)
                    if low < 0.05:
                        past += 1
    s.check(past == 0, "shot at 20 and 60 m/s: the centre stays above the bar, " + String(past) + " of " + String(shots) + " did not, lowest " + String(lowest))

    # 7. random boxes on random plates
    var dice = Dice(2026)
    var fell = 0
    var stayed = 0
    var first_bad = String("")
    for c in range(200):
        var turn = Quat(dice.next(-1, 1), dice.next(-1, 1), dice.next(-1, 1), dice.next(-1, 1)).normalized()
        var side: Real = 1 if dice.next(0, 1) < 0.5 else -1
        var t = Table(side, turn, Vec3(dice.next(-20, 20), dice.next(-20, 20), dice.next(-20, 20), 0))
        var kind = Int(dice.next(0, 7.999))
        var size = dice.next(0.15, 1)
        var inner = size  # the plate's inner radius
        var plate: Poly2
        if kind == 6:
            plate = Poly2.circle(Vec2(0, 0), size)
        elif kind == 7:
            plate = Poly2.capsule(Vec2(-size, 0), Vec2(size, 0), size)
        else:
            var squash = dice.next(0.5, 1)
            plate = ngon(kind + 3, size, squash)
            inner = size * squash * cos(Real(3.14159265) / Real(kind + 3))
        var yaw = dice.next(-180, 180)
        var toward = dice.next(0, 6.2831853)
        # not so high that the drop tips it
        var half = Vec3(dice.next(0.05, 1.5), dice.next(0.05, 0.6), 0, 0)
        half[2] = dice.next(0.03, max(Real(0.03), min(Real(1.5) * inner, Real(2) * min(half[0], half[1]))))
        _ = t.plate(plate, 0, 0, dice.next(-3.14, 3.14))
        _ = t.plate(plate, 0, 40, dice.next(-3.14, 3.14))
        var near = dice.next(0, 0.5) * inner
        var far = Real(2.2) * size  # outside every plate of this size
        var q = about_z(yaw) * about_y(dice.next(-2, 2)) * about_x(dice.next(-2, 2))
        var lift = half[2] + Real(0.04) * max(half[0], half[1]) + Real(0.01)
        var a = t.put(Shape3.box(half[0], half[1], half[2]), Vec3(near * cos(toward), near * sin(toward), lift, 0), q)
        var b = t.put(Shape3.box(half[0], half[1], half[2]), Vec3(far * cos(toward), 40 + far * sin(toward), lift, 0), q)
        t.run(600)
        var r = rests(t, a, half[2], Vec3(0, 0, 1, 0))
        if not r[0]:
            fell += 1
            if first_bad == "":
                first_bad = " (case " + String(c) + ", plate kind " + String(kind) + " size " + String(size) + ", box " + String(half[0]) + " " + String(half[1]) + " " + String(half[2]) + ": " + r[1] + ")"
        if t.at(b)[2] > -1:
            stayed += 1
    s.check(fell == 0, "200 random boxes with the centre over the plate: all rest on it, failed " + String(fell) + first_bad)
    s.check(stayed == 0, "200 random boxes with the centre beside the plate: none stays, stayed " + String(stayed))

    # 8. force and sensor
    var ev = Table()
    ev.w.events_on = True
    _ = ev.plate(Poly2.box(0.25, 2), 0, 0)
    var strip = ev.plate(Poly2.box(0.1, 2), 1, 0)
    ev.w.w2s[1].set_sensor(ev.w.body(strip), True)
    var heavy = ev.put(Shape3.box(2, 0.25, 0.1), Vec3(0, 0, 0.1, 0), Quat.identity())
    var seen = 0
    for _ in range(300):
        ev.run(1)
        for k in range(len(ev.w.events)):
            if ev.w.events[k].a == strip.index or ev.w.events[k].b == strip.index:
                seen += 1
    var weight = ev.w.w3.mass[ev.w.body(heavy).slot] * 10
    var held = dot(ev.w.net_contact_force(heavy), ev.pl.n)
    s.check(abs(held - weight) < 0.01 * weight, "the bar carries the plank's weight " + String(weight) + ", got " + String(held))
    s.check(seen > 0, "a 2D sensor strip under the plank, no corner over it: reports it")

    # 9. a moving bar takes the plank along
    var mv = Table()
    var bar = mv.plate(Poly2.box(0.25, 2), 0, 0, 0, Motion.dynamic)
    var rider = mv.put(Shape3.box(2, 0.25, 0.1), Vec3(0, 0, 0.1, 0), Quat.identity())
    var bs = mv.w.body(bar).slot
    mv.w.w2s[1].v[bs] = Vec2(2, 0)
    var m2 = mv.w.w2s[1].mass[bs]
    var m3 = mv.w.w3.mass[mv.w.body(rider).slot]
    mv.run(60)
    var v2 = mv.w.w2s[1].v[bs][0]
    var v3 = mv.w.w3.v[mv.w.body(rider).slot][0]
    s.check(abs(v3 - v2) < 0.05 and v3 > 1, "moving bar: the plank goes with it, " + String(v3) + " and " + String(v2))
    s.check(abs(m2 * v2 + m3 * v3 - m2 * 2) < 1e-3 * m2 * 2, "moving bar: momentum in the plane kept, " + String(m2 * v2 + m3 * v3) + " of " + String(m2 * 2))
    s.check(abs(mv.at(rider)[2] - 0.1) < 0.005, "moving bar: the plank stays on it, height " + String(mv.at(rider)[2]))

    # 10. over the rim, against a 3D plate
    var bar2 = Vec2(0.25, 2)
    var still = Vec3(0, 0, 0, 0)
    var long = Shape3.box(2, 0.25, 0.1)
    var steep = Real(35)
    var foot = Vec3(0.25 - Real(1) / tan(steep * DEG), 0, -1, 0)
    var lean = foot + Vec3(cos(steep * DEG), 0, sin(steep * DEG), 0) * Real(1.5) + Vec3(-sin(steep * DEG), 0, cos(steep * DEG), 0) * Real(0.1)
    var throws = List[Throw]()
    throws.append(Throw("a plank tips over it", bar2, long, Vec3(0.28, 0, 0.1, 0), Quat.identity(), still, 0.6, False, 0.05))
    throws.append(Throw("a plank turned by 30 degrees tips over it", bar2, long, Vec3(0.3, 0, 0.1, 0), about_z(30), still, 0.6, False, 0.05))
    throws.append(Throw("a plank tips over the corner", Vec2(0.25, 0.25), long, Vec3(0.32, 0.24, 0.1, 0), about_z(45), still, 0.6, False, 0.05))
    throws.append(Throw("a plank slides down over it, friction 0.05", Vec2(-0.25 + 1.5, 2), Shape3.box(1.5, 0.25, 0.1), lean - Vec3(1.5, 0, 0, 0), about_y(-steep), still, 0.05, True, 0.02))
    throws.append(Throw("a ball rolls over it", bar2, Shape3.sphere(0.25), Vec3(0, 0, 0.25, 0), Quat.identity(), Vec3(0.5, 0, 0, 0), 0.6, False, 0.03))
    throws.append(Throw("a cube slides over it", bar2, Shape3.box(0.2, 0.2, 0.2), Vec3(0, 0, 0.2, 0), Quat.identity(), Vec3(1.5, 0, 0, 0), 0.2, False, 0.02))
    for k in range(len(throws)):
        var r = path_apart(throws[k])
        s.check(
            r[0] < throws[k].within and abs(r[2] - r[1]) <= 0.05 * r[1],
            "the rim: " + throws[k].name + " as over a 3D plate's, " + String(r[0]) + " m apart, in " + String(r[2]) + " s and " + String(r[1]) + " s",
        )

    # 11. off a plate that can move
    var fr = Table()
    var raft = fr.plate(Poly2.box(0.25, 2), 0, 0, 0, Motion.dynamic)
    var off = fr.put(Shape3.box(2, 0.25, 0.1), Vec3(0.28, 0, 0.1, 0), Quat.identity())
    fr.w.set_can_sleep(raft, False)
    var ra = fr.w.body(raft).slot
    var oa = fr.w.body(off).slot
    var worst_p: Real = 0
    var most: Real = 0
    for _ in range(170):
        fr.run(1)
        var p2 = fr.w.w2s[1].mass[ra] * fr.w.w2s[1].v[ra][0]
        var p3 = fr.w.w3.mass[oa] * fr.w.w3.v[oa][0]
        worst_p = max(worst_p, abs(p2 + p3))
        most = max(most, abs(p3))
    s.check(fr.at(off)[2] < -0.5, "a plank tips off a dynamic plate, height " + String(fr.at(off)[2]))
    s.check(fr.w.w2s[1].v[ra][0] < -0.05, "it pushes the plate the other way, at " + String(fr.w.w2s[1].v[ra][0]) + " m/s")
    s.check(worst_p < 1e-3 * most, "momentum in the plane kept, off by " + String(worst_p) + " of " + String(most))

    # 12. from the side
    var stood = 0
    var side_worst: Real = 0
    for lean in [0, 5, 20, 40, 45, 50, 60, 70, 85]:
        for off in [Real(0), Real(0.15), Real(-0.15)]:
            var side = MixedWorld(Vec3(0, -10, 0, 0))
            _ = side.add_2d(Poly2.box(5, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static)
            var e = side.add_3d(Shape3.box(0.5, 0.3, 0.2), Vec3(0, 0.5, off, 0), about_x(Real(lean)), Motion.dynamic)
            for _ in range(300):
                side.step(DT)
            var c = side.w3.c[side.body(e).slot]
            stood += 1 if side.is_sleeping(e) and min(abs(c[1] - 0.2), abs(c[1] - 0.3)) < 0.005 else 0
            side_worst = max(side_worst, abs(c[2] - off))
    s.check(stood == 27, "from the side: a leaning box comes to lie flat on the 2D floor, " + String(stood) + " of 27")
    s.check(side_worst < 0.005, "and stays as far from the plane, off by " + String(side_worst))
    for loose in range(2):
        var on_edge = 0
        for i in range(100):
            var side = MixedWorld(Vec3(0, -10, 0, 0))
            if loose == 1:
                for x in range(-3, 4):
                    _ = side.add_2d(Poly2.box(0.5, 0.2), Vec2(Real(x) * 1.02, -0.2), Rot2.identity(), Motion.dynamic, 1)
            _ = side.add_2d(Poly2.box(8, 0.5), Vec2(0, -0.5 - 0.4 * Real(loose)), Rot2.identity(), Motion.static)
            var u = Real(i)
            var h = Vec3(0.3 + 0.2 * sin(u), 0.3 + 0.2 * sin(2.3 * u), 0.3 + 0.2 * sin(3.7 * u), 0)
            var q = Quat(sin(1.3 * u), sin(2.9 * u + 1), sin(4.1 * u + 2), sin(5.3 * u + 3)).normalized()
            var off = 0.6 * sin(7.1 * u) * min(h[0], min(h[1], h[2]))
            var e = side.add_3d(Shape3.box(h[0], h[1], h[2]), Vec3(0, 1.2, off, 0), q, Motion.dynamic)
            for _ in range(400):
                side.step(DT)
            var turned = side.w3.q[side.body(e).slot]
            var flat: Real = 0
            for k in range(3):
                flat = max(flat, abs(turned.rotate(Vec3(Real(Int(k == 0)), Real(Int(k == 1)), Real(Int(k == 2)), 0))[1]))
            on_edge += Int(side.w3.c[side.body(e).slot][1] > -0.2 and flat < 0.995)
        s.check(on_edge <= 2, "from the side: of 100 boxes " + ("on loose 2D blocks" if loose == 1 else "on one floor") + " at most 2 stay on an edge (" + String(on_edge) + ")")
    var pool = MixedWorld(Vec3(0, -10, 0, 0))
    _ = pool.add_2d(Poly2.box(5, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static)
    var ball = pool.add_3d(Shape3.sphere(1), Vec3(0, 0.4, 0.95, 0), Quat.identity(), Motion.dynamic)
    for _ in range(300):
        pool.step(DT)
    var at = pool.w3.c[pool.body(ball).slot]
    s.check(abs(at[1] - sqrt(Real(1 - 0.95 * 0.95))) < 0.005 and at[2] == 0.95, "from the side: a ball far off the plane stands on its section, at height " + String(at[1]))
    var low: Real = 0
    var swept: Real = 0
    for turn in range(4):
        var push = Real(0.2) if turn % 2 == 0 else Real(1)
        var floor = MixedWorld(Vec3(0, -10, 0, 0))
        _ = floor.add_2d(Poly2.box(5, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static)
        var e = floor.add_3d(Shape3.sphere(0.5), Vec3(0, 0.3, 0.4, 0), Quat.identity(), Motion.dynamic)
        for _ in range(10 if turn < 2 else 120):
            floor.step(DT)
        s.check(floor.is_sleeping(e) == (turn >= 2), "a ball stands on the floor, " + String("awake" if turn < 2 else "asleep"))
        floor.wake(e)
        var i = floor.body(e).slot
        floor.w3.v[i] = floor.w3.v[i] + Vec3(0, 0, push, 0)
        for _ in range(15):
            var c = floor.w3.c[i]
            if c[2] < 0.49:
                low = max(low, sqrt(Real(0.25) - c[2] * c[2]) - c[1])
            floor.step(DT)
            swept = max(swept, abs(floor.w3.v[i][2] - push))
    s.check(low < 0.03, "pushed along the normal, a ball that stood on the floor stands on its section, below it by " + String(low))
    s.check(swept < 1e-3, "and is not pushed away from the plane, by " + String(swept) + " m/s")

    # 13. random throws over the rim
    var luck = Dice(77)
    var balls: Real = 0
    var boxes = List[Real]()
    for k in range(120):
        var h = Vec3(luck.next(0.05, 0.8), luck.next(0.05, 0.8), luck.next(0.05, 0.4), 0)
        var round = k % 4 == 3
        var half = Vec2(luck.next(0.3, 1.5), luck.next(0.3, 1.5))
        var at = Vec3(half[0] + luck.next(-0.2, 0.1), luck.next(-1, 1) * half[1], h[2] + luck.next(0, 0.05), 0)
        var q = about_z(luck.next(-90, 90))
        var v = Vec3(luck.next(0, 2), luck.next(-1, 1), 0, 0)
        var shape = Shape3.sphere(h[2]) if round else Shape3.box(h[0], h[1], h[2])
        var off = path_apart(Throw("", half, shape, at, q, v, luck.next(0, 0.9), False, 0), 32 if round else 1)[0]
        if round:
            balls = max(balls, off)
        else:
            boxes.append(off)
    sort(boxes)
    s.check(balls < 0.02, "30 random balls over the rim go the way of the 3D plate at 1/1920 s, off by up to " + String(balls))
    s.check(
        boxes[45] < 0.03 and boxes[67] < 0.07,
        "90 random boxes over the rim: half off by less than " + String(boxes[45]) + ", three quarters by less than " + String(boxes[67]),
    )
    # 14. bodies much heavier than the plate
    for kind in range(2):
        var what = String("a ball") if kind == 0 else String("a cube on its edge")
        var rest: Real = 0  # its height on plates that cannot move
        for motion in [Motion.static, Motion.dynamic]:
            var t = Table()
            var left = t.plate(Poly2.box(0.5, 0.5), -0.7, 0, 0, motion)
            var right = t.plate(Poly2.box(0.5, 0.5), 0.7, 0, 0, motion)
            _ = t.plate(Poly2.box(0.5, 2), -1.7, 0)
            _ = t.plate(Poly2.box(0.5, 2), 1.7, 0)
            var e: EntityId
            if kind == 0:
                e = t.put(Shape3.sphere(0.5), Vec3(0, 0, 0.47, 0), Quat.identity(), Motion.dynamic, 1000)
            else:
                e = t.put(Shape3.box(0.4, 0.4, 0.4), Vec3(0, 0, 0.375, 0), about_y(45), Motion.dynamic, 1000)
            t.run(600)
            if motion == Motion.static:
                rest = t.at(e)[2]
                continue
            var gone = max(abs(t.w.w2s[1].c[t.w.body(left).slot][0] + 0.7), abs(t.w.w2s[1].c[t.w.body(right).slot][0] - 0.7))
            s.check(
                abs(t.at(e)[2] - rest) < 0.005 and gone < 0.005 and t.w.is_sleeping(e),
                what + " of 500 kg asleep in the gap between two plates of 1 kg that walls hold: its height is "
                + String(t.at(e)[2]) + ", on static plates " + String(rest) + "; the plates went " + String(gone) + " m into the walls",
            )
    var slowest = 0
    var moved: Real = 0
    var force_off: Real = 0
    for heavy in [Real(1), Real(100), Real(5000), Real(10000)]:
        for board in [Real(1), Real(5), Real(25)]:
            var push = Array[Real, 2](fill=0)  # on a 3D body, narrow and wide
            for on in range(6):
                var t = Table()
                t.w.events_on = True
                var under = t.support(on)
                var light = t.put(Shape3.box(0.5, 0.5, 0.1), Vec3(0, 0, 0.1, 0), Quat.identity(), Motion.dynamic, board)
                var top = t.put(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 0, 0.7, 0), Quat.identity(), Motion.dynamic, heavy)
                var ticks = 0
                while ticks < 600 and not t.w.is_sleeping(top):
                    t.run(1)
                    ticks += 1
                slowest = max(slowest, ticks)
                moved = max(moved, max(abs(t.at(light)[2] - 0.1), abs(t.at(top)[2] - 0.7)))
                t.w.set_can_sleep(light, False)
                for awake in range(2):
                    if awake == 1:
                        t.run(120)
                    var f = t.press(under)
                    if on < 2:
                        push[on] = f
                    force_off = max(force_off, abs(f / push[on & 1] - 1))
    s.check(
        slowest <= 90 and moved < 0.01,
        "1 to 10000 kg on boards of 0.2 to 5 kg on plates: asleep after at most " + String(slowest) + " ticks, " + String(moved) + " m from where they were put",
    )
    s.check(force_off < 0.01, "and the force on the plate is that on a 3D body of its size, off by at most " + String(force_off * 100) + " %")
    var across = Table()
    across.w.events_on = True
    var beam = across.w.add_2d(Poly2.box(0.2, 0.6), Vec2(0, 0), Rot2.identity(), Motion.dynamic, 1000, 1)
    var light = across.put(Shape3.box(0.5, 0.5, 0.1), Vec3(0.02, 0.03, 0.12, 0), about_y(2), Motion.dynamic, 1)
    across.w.set_can_sleep(light, False)
    across.run(240)
    s.check(
        abs(across.press(beam) - 2) < 0.02 and abs(across.at(light)[2] - 0.1) < 0.005,
        "0.2 kg set down 2 degrees off level across a dynamic bar of 480 kg presses on it with " + String(across.press(beam)) + " N, its weight is 2 N",
    )
    # 15. tipping over the rim, against the energy of a body on a hinge
    for k in range(4):
        var a = [Real(0.5), 0.5, 2, 0.5][k]  # half length
        var c = [Real(0.05), 0.05, 0.1, 0.05][k]  # half thickness
        var d = [Real(0.05), 0.15, 0.4, 0.15][k]  # the centre is so far past the rim
        var hz = [Real(60), 60, 60, 240][k]
        var m = Material(friction=20)
        var t = Table()
        var plate = t.plate(Poly2.box(1, 1), -1, 0)
        var e = t.put(Shape3.box(a, 0.3, c), Vec3(d, 0, c, 0), Quat.identity())
        t.w.w2s[1].set_material(t.w.body(plate), m)
        t.w.w3.set_material(t.w.body(e), m)
        var inertia = (a * a + c * c) / 3 + d * d + c * c  # about the rim, per kg
        var worst: Real = 0
        var turned: Real = 0
        for _ in range(Int(hz) * 4):
            t.w.step(1 / hz)
            var up = t.axis(e, Vec3(0, 0, 1, 0))
            turned = atan2(sqrt(up[0] * up[0] + up[1] * up[1]), up[2])
            if turned > 40 * DEG:
                break
            if turned > 5 * DEG:
                var w = t.w.w3.w[t.w.body(e).slot]
                var hinged = sqrt(2 * 10 * (d * sin(turned) + c * (1 - cos(turned))) / inertia)
                worst = max(worst, abs(sqrt(dot(w, w)) / hinged - 1))
        s.check(
            turned > 40 * DEG and worst < (Real(0.03) if hz < 100 else Real(0.01)),
            "a plank " + String(2 * a) + " m long, its centre " + String(d) + " m past the rim, at " + String(hz)
            + " Hz: turned " + String(turned / DEG) + " degrees, its rate off that about a hinge by " + String(worst * 100) + " %",
        )

    # 16, 17. a floor in pieces
    var plates = 0
    for kind in range(4):
        var name = ["one long block", "a row of blocks", "a row of loose blocks", "tiles and a block"][kind]
        for body in range(4):
            var gone = 0
            var d = Dice(UInt64(449) if body == 3 else UInt64(427))
            for _ in range(600 if body == 3 else 200):
                var w = MixedWorld(Vec3(0, -10, 0, 0))
                if kind == 0:
                    _ = w.add_2d(Poly2.box(6, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static)
                elif kind == 1:
                    for x in range(-6, 7):
                        _ = w.add_2d(Poly2.box(0.4, 0.5), Vec2(Real(x) * 0.8, -0.5), Rot2.identity(), Motion.static)
                elif kind == 2:
                    for x in range(-5, 6):
                        _ = w.add_2d(Poly2.box(0.5, 0.2), Vec2(Real(x) * 1.02, -0.2), Rot2.identity(), Motion.dynamic, 1)
                    _ = w.add_2d(Poly2.box(8, 0.5), Vec2(0, -0.9), Rot2.identity(), Motion.static)
                else:
                    var g = TileGrid2(Vec2(-6, -0.5), 0.5, 12, 1)
                    for x in range(12):
                        g.set(x, 0, Tile.solid)
                    w.w2s[0].set_tiles(g^)
                    _ = w.add_2d(Poly2.box(3, 0.5), Vec2(3, -0.5), Rot2.identity(), Motion.static)
                var h = Vec3(d.next(0.1, 0.5), d.next(0.1, 0.5), d.next(0.1, 0.5), 0)
                var q = Quat(d.next(-1, 1), d.next(-1, 1), d.next(-1, 1), d.next(-1, 1)).normalized()
                var off = d.next(-0.6, 0.6) * min(h[0], min(h[1], h[2]))
                if body == 3:
                    h = Vec3(h[0] + 0.3, h[1] * 0.1 + 0.01, h[2], 0)
                    off *= 0.1
                var shape = Shape3.box(h[0], h[1], h[2])
                if body == 2:
                    shape = Shape3.capsule(h[0], h[1])
                elif body == 1:
                    var cloud = List[Vec3]()
                    for _ in range(12):
                        var p = Vec3(d.next(-1, 1), d.next(-1, 1), d.next(-1, 1), 0)
                        cloud.append(p * h * (1 / sqrt(dot(p, p) + 1e-6)))
                    shape = w.w3.hull(Hull3(cloud))
                    off *= 0.5
                var e = w.add_3d(shape, Vec3(0, 1.2, off, 0), q, Motion.dynamic, 1)
                for _ in range(200):
                    w.step(DT)
                var c = w.w3.c[w.body(e).slot]
                gone += Int((not (c[1] > -0.2) or abs(c[2]) > 1.5) and not abs(c[0]) > 5)  # a capsule may roll off the end
            if body == 3:
                plates += gone
                continue
            s.check(gone == 0, "200 " + String(["boxes", "hulls", "capsules"][body]) + " on " + String(name) + ": out of the plane " + String(gone))
    s.check(plates <= 1, "2400 thin plates on the four floors: out of the plane " + String(plates))

    # 18. thinner ones, which turn until they are parallel to the plane
    var out = 0
    for k in range(500):
        out += Int(thin_leaves(0, k))
    s.eqi(out, 0, "500 plates 2 to 4 cm thick on one long block: out of the plane")
    out = 0
    for k in [
        10, 284, 324, 553, 632, 743, 836, 866, 1160, 1332, 1380, 1393, 1406, 1417, 10673, 11318, 11366, 11367, 11527, 12737
    ]:
        out += Int(thin_leaves(1, k))
    for k in [
        104, 169, 189, 324, 341, 479, 668, 698, 834, 835, 855, 911, 942, 1045, 10087, 10218, 10542, 11112, 11561, 12512
    ]:
        out += Int(thin_leaves(2, k))
    s.check(out <= 6, "40 throws of them on rows of blocks: out of the plane " + String(out) + " (at most 6)")

    # 19. held by the sides of two blocks, with its middle in the plane
    out = 0
    for k in [101270, 212203, 212703]:
        out += Int(thin_leaves(1, k))
    for k in [
        519, 736, 1074, 10972, 100249, 100250, 100443, 100888, 101140, 101209, 101214, 101270, 111028, 112348, 112724, 200706, 200927
    ]:
        out += Int(thin_leaves(2, k))
    s.check(out <= 3, "20 throws of them into the joints between blocks: out of the plane " + String(out) + " (at most 3)")

    # 20. parallel to the plane and off the floor for a tick
    for of in [(0, 100003), (1, 112053), (2, 101005), (3, 669), (3, 821), (3, 100277)]:
        out = 0
        for n in range(-20, 21):
            out += Int(thin_leaves(of[0], of[1], Real(n) * Real(1e-5)))
        s.eqi(out, 0, "a plate that hops, 41 falls of " + String(of[1]) + " on floor " + String(of[0]) + ": out of the plane")

    # 21. its lower edge swings to the front of the floor before the
    # cross-section, right above that floor, comes down on it
    for of in [(0, 100266), (1, 100266), (2, 24), (2, 10270)]:
        out = 0
        for n in range(-20, 21):
            out += Int(thin_leaves(of[0], of[1], Real(n) * Real(1e-5)))
        s.eqi(out, 0, "a plate above its floor, 41 falls of " + String(of[1]) + " on floor " + String(of[0]) + ": out of the plane")
    s.finish()
