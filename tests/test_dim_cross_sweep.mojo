# tier: integration
"""Fast bodies of one dimension do not get through bodies of the other
(ROADMAP 17.107; `MixedWorld._sweep_across` in `physics2d/dim_mixed.mojo`).
dt = 1/60.

`World._sweep` stops a fast body at the static bodies of its own world only. A
3D body went through a 2D plate or wall, and a 2D body through a 3D wall, in the
two ways that `test_dim_sweep` names (rammed from behind inside the tick; more
bodies in a row than the substeps carry the push along) and in a third: a box
that meets a plate with one corner turns in that tick by up to a radian, and
ends it with half of itself under the plate.

  1. Trains of 100 and 300 boxes (gaps 0.05, 0.3, 1.0 m) at 600 m/s, and one at
     600.01 m/s: 3D boxes in the plane into a static 2D wall, 2D boxes into a
     static 3D wall, 3D boxes along the normal into a 2D plate (static, dynamic,
     kinematic, from both sides, on a plane of any orientation). No centre is
     ever behind, the energy never exceeds the start, everything finite. With the
     sweep off the same scenes do cross (the control).
  2. One body at 60 .. 1e6 m/s against a wall 1 mm thick or a plate of the
     other dimension: box, ball / circle, rod, spinning rod; the 3D bodies with
     their centre in the plane and off it.
  3. 900 random shots at random plates (3 to 8 corners, circles, capsules;
     static, dynamic, asleep, moving at up to 50 m/s) on random planes, 5 to
     2000 m/s, level, tilted and any way up, with gravity on the plate, in its
     plane and without: no centre goes through.
  4. Closed rooms: six 2D plates; three plates and three 3D walls; 60 bodies at
     up to 500 m/s per axis, 300 ticks. Four 3D walls round 60 2D bodies. None
     gets out, none is held in the air, and two runs give the same hash. 400
     bodies in the corner of a 3D wall and a 2D plate.
  5. What the sweep must leave alone: past the rim of a plate, sliding on a
     plate and along a 2D floor seen from the side at 100 m/s, pairs that do not
     collide, sensors, a crate that the contact pushes away in time. No body is
     stopped, and the hash is that with the sweep off. So is that of a pile that
     comes to rest.
  6. A plate that moves at 100 m/s in its plane does not take along the box
     that the sweep stops at it: no tick moves the box farther than its speed.
  7. Shot at a plate from either side, a box comes to rest on that side at its
     height, within 5 mm.
  8. One scene for each rule of the sweep, which fails without it: a coin that
     glides onto a plate while it is 1.5 cm deep in its plane; a box made inside
     a wall; a box that a block pushes slowly into a plate or a wall, which
     leaves it no room; a box that a block pushes at a wall while it goes
     through the wall's plane beside it, at once or a tick or two later, which
     is no landing on the wall; a plate that is under the box only at the moment
     when it arrives, by its motion or by its turn; 300 moving crates in the
     plane; rods that land on the end of a plate with half of them beside it; a
     small ball that meets a plate at a low angle; a plate that runs in under a
     leaning board which has its lower end through the plane, with gravity and
     without, also so far that the board's middle is behind the plate then; a
     box over a light plate that is struck and turns into it inside the tick; a
     board that meets a rim with its slanted face and has its middle over the
     plate; boxes that are partly under the plane when they come in over a
     plate; a rod that stands in a plate, shorter out to the side; leaning
     boards that fall past a rim, which must not hold them: they stood still in
     the air for up to 28 ticks and kept their speed, which no count of what
     goes through shows.
  9. Balls that fly at 2 to 2000 m/s past the rim of a plate, moving and
     turning too, of a tile map, and through holes little wider than they are
     (#300): 3 cm from it nothing touches them, and what comes 3 cm too near
     is touched as often as before.
 10. `plate_cast` against `convex_distance`: 2000 random bodies, plates and
     displacements of 5 cm to 300 m.
 11. 2D bodies at 20 to 1000 m/s against 3D boxes, balls and capsules that
     move, turn in the plane, or are pushed away: no centre ends a tick more
     than 2 cm inside one that is driven, as between two 2D bodies (#446), and
     at most 2 of 600 inside one that is free. One that is caught
     between such a box and a thin 2D wall is not put through the wall, and
     the energy of a solid that nothing drives never exceeds the start by
     more than 5 % (one of 1200 gets 2 % from the contact, with the sweep off too).
"""

from std.math import exp, isfinite, log, sqrt
from geometry.trig import cos, sin
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3, dot
from geometry.quat import Quat
from geometry.gjk_distance import convex_distance
from collision.collider_set import ShapeKind
from physics2d.shape2d import Poly2, Rot2
from physics2d.dim_world import Material, Shape3, shape_place
from physics2d.motion import Motion
from physics2d.tile2d import Tile, TileGrid2
from physics2d.dim_mixed import EntityId, MixedWorld, Plane3
from physics2d.dim_over import plate_cast
from physics2d.flyby import outside

comptime DT: Real = 1.0 / 60.0
comptime DEG: Real = 3.14159265358979 / 180.0


struct Dice(Copyable, Movable):
    var state: UInt64

    def __init__(out self, seed: UInt64):
        self.state = seed

    def next(mut self, lo: Real, hi: Real) -> Real:
        self.state = self.state * 6364136223846793005 + 1442695040888963407
        return lo + (hi - lo) * Real(Int((self.state >> 33) % 1000003)) / Real(1000003)

    def turn(mut self) -> Quat:
        return Quat(self.next(-1, 1), self.next(-1, 1), self.next(-1, 1), self.next(-1, 1)).normalized()


def set_sweep(mut w: MixedWorld, on: Bool):
    w.w3.continuous = on
    for pk in range(len(w.w2s)):
        w.w2s[pk].continuous = on


def hits(w: MixedWorld) -> Int:
    """Bodies that any sweep has stopped."""
    var n = w.sweep_hits + w.w3.sweep_hits
    for pk in range(len(w.w2s)):
        n += w.w2s[pk].sweep_hits
    return n


@fieldwise_init
struct Run(Copyable, ImplicitlyCopyable, Movable):
    var past: Int  # bodies whose centre was behind at the end of any tick
    var bad: Int  # positions that are not finite
    var energy: Float64  # the most, over the first

    def join(mut self, o: Self):
        self.past += o.past
        self.bad += o.bad
        self.energy = max(self.energy, o.energy)


def speed3(v: Vec3) -> Real:
    return sqrt(dot(v, v))


def energy(w: MixedWorld) -> Float64:
    """Kinetic energy of all dynamic bodies."""
    var e: Float64 = 0
    for i in range(len(w.w3.v)):
        if w.w3.motion[i] == Motion.dynamic:
            var turn = w.w3.q[i].conjugate().rotate(w.w3.w[i])
            e += 0.5 * Float64(w.w3.mass[i] * dot(w.w3.v[i], w.w3.v[i]) + dot(turn * turn, w.w3.inertia[i]))
    for p in range(len(w.w2s)):
        for i in range(len(w.w2s[p].v)):
            if w.w2s[p].motion[i] == Motion.dynamic:
                var v = w.w2s[p].v[i]
                var turn = w.w2s[p].w[i]
                e += 0.5 * Float64(w.w2s[p].mass[i] * (v[0] * v[0] + v[1] * v[1]) + w.w2s[p].inertia[i] * turn * turn)
    return e


@fieldwise_init
struct Held(Copyable, ImplicitlyCopyable, Movable):
    """The ticks in a row in which a body stood still although it was fast."""

    var now: Int
    var most: Int

    def see(mut self, d: Vec3, v: Vec3):
        self.now = self.now + 1 if speed3(d) < 1e-5 and speed3(v) > 1 else 0
        self.most = max(self.most, self.now)


def train_side(n: Int, gap: Real, three: Bool, on: Bool = True, speed: Real = 600) raises -> Run:
    """A row of 0.2 m boxes at `speed` along x into a wall whose face is x = 0:
    3D boxes with their centre in the plane into a 2D wall, or the other way
    round."""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    if three:
        _ = w.add_2d(Poly2.box(1, 50), Vec2(1, 0), Rot2.identity(), Motion.static, 1)
    else:
        _ = w.add_3d(Shape3.box(1, 50, 50), Vec3(1, 0, 0, 0), Quat.identity(), Motion.static, 1)
    set_sweep(w, on)
    var es = List[EntityId]()
    for i in range(n):
        var x = Real(-1) - (Real(0.2) + gap) * Real(i)
        if three:
            es.append(w.add_3d(Shape3.box(0.1, 0.1, 0.1), Vec3(x, 0, 0, 0), Quat.identity(), Motion.dynamic, 1))
            w.w3.v[w.body(es[i]).slot] = Vec3(speed, 0, 0, 0)
        else:
            es.append(w.add_2d(Poly2.box(0.1, 0.1), Vec2(x, 0), Rot2.identity(), Motion.dynamic, 1))
            w.w2s[0].v[w.body(es[i]).slot] = Vec2(speed, 0)
    var past = List[Bool](length=n, fill=False)
    var was = List[Vec3](length=n, fill=Vec3(-1, 0, 0, 0))
    var r = Run(0, 0, 0)
    var first = energy(w)
    for _ in range(120):
        w.step(DT)
        r.energy = max(r.energy, energy(w) / first)
        for k in range(n):
            var s = w.body(es[k]).slot
            var c = w.w3.c[s] if three else Vec3(w.w2s[0].c[s][0], w.w2s[0].c[s][1], 0, 0)
            if not isfinite(c[0]) or not isfinite(c[1]) or not isfinite(c[2]):
                r.bad += 1
            elif was[k][0] <= 0 and c[0] > 0:
                # thrown off the plane by more than this, it goes past the wall's face
                var p = was[k] + (c - was[k]) * (was[k][0] / (was[k][0] - c[0]))
                past[k] = past[k] or (abs(p[1]) < 50 and abs(p[2]) < 0.08)
            was[k] = c
    for k in range(n):
        r.past += Int(past[k])
    return r


def train_down(n: Int, gap: Real, motion: Motion, side: Real, q: Quat, on: Bool = True) raises -> Run:
    """The same along the normal of a plane into a plate 4 m wide, from `side`
    of it."""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    var pl = Plane3.make(Vec3(0.3, -0.2, 0.1, 0), q)
    _ = w.add_plane(pl)
    var plate = w.add_2d(Poly2.box(2, 2), Vec2(0, 0), Rot2.identity(), motion, 1, 1)
    set_sweep(w, on)
    var es = List[EntityId]()
    for i in range(n):
        var z = Real(1) + (Real(0.2) + gap) * Real(i)
        es.append(w.add_3d(Shape3.box(0.1, 0.1, 0.1), pl.from_plane(0, 0, side * z), pl.q, Motion.dynamic, 1))
        w.w3.v[w.body(es[i]).slot] = pl.n * (side * Real(-600))
    var past = List[Bool](length=n, fill=False)
    var was = List[Seen](length=n, fill=seen(w, plate, es[0]))
    var r = Run(0, 0, 0)
    var first = energy(w)
    for _ in range(120):
        for k in range(n):
            was[k] = seen(w, plate, es[k])
        w.step(DT)
        r.energy = max(r.energy, energy(w) / first)
        for k in range(n):
            var s = w.body(es[k]).slot
            if not isfinite(w.w3.c[s][0]) or not isfinite(w.w3.c[s][1]) or not isfinite(w.w3.c[s][2]):
                r.bad += 1
            else:
                past[k] = past[k] or through(w, plate, was[k], seen(w, plate, es[k]), side)
    for k in range(n):
        r.past += Int(past[k])
    return r


@fieldwise_init
struct Seen(Copyable, ImplicitlyCopyable, Movable):
    """The centre of a 3D body in the coordinates of a plane, and where a plate
    of that plane is at the same moment."""

    var at: Vec3
    var c: Vec2
    var q: Rot2


def seen(w: MixedWorld, plate: EntityId, e: EntityId) -> Seen:
    var pk = w.plane_of(plate)
    var j = w.body(plate).slot
    return Seen(w.planes[pk].to_plane(w.w3.c[w.body(e).slot]), w.w2s[pk].c[j], w.w2s[pk].q[j])


def through(w: MixedWorld, plate: EntityId, was: Seen, now: Seen, side: Real) -> Bool:
    """Did a centre that came from `side` go through the plate in this tick,
    2 cm inside its rim? A light plate that is hit turns by radians in a
    tick, so it is put where it was when the centre was in the plane."""
    if not (side * was.at[2] > 0 and side * now.at[2] <= 0):
        return False
    var pk = w.plane_of(plate)
    var j = w.body(plate).slot
    var part = was.at[2] / (was.at[2] - now.at[2])
    var at = was.at + (now.at - was.at) * part
    var q = was.q.mul(Rot2.from_angle(w.w2s[pk].w[j] * DT * part))
    var o = q.inv_rotate(Vec2(at[0], at[1]) - was.c - (now.c - was.c) * part)
    return outside(w.w2s[pk].shape[j], o + w.w2s[pk].local_center[j]) < -0.02


def at_wall(shape: Shape3, speed: Real, spin: Real, off: Real) raises -> Real:
    """The largest x of one 3D body shot at a 2D wall 1 mm thick whose face is
    x = 0, its centre `off` the plane."""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    _ = w.add_2d(Poly2.box(0.0005, 20), Vec2(0.0005, 0), Rot2.identity(), Motion.static, 1)
    var s = w.body(w.add_3d(shape, Vec3(-7.3, 0.4, off, 0), Quat.identity(), Motion.dynamic, 1)).slot
    w.w3.v[s] = Vec3(speed, 0, 0, 0)
    w.w3.w[s] = Vec3(0, spin * 0.6, spin * 0.8, 0)
    var far = Real(-10)
    for _ in range(60):
        w.step(DT)
        if not isfinite(w.w3.c[s][0]):
            return 1e9
        if abs(w.w3.c[s][1]) < 20:
            far = max(far, w.w3.c[s][0])
    return far


def flat_at_wall(shape: Poly2, speed: Real, spin: Real) raises -> Real:
    """The same for a 2D body at a 3D wall."""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    _ = w.add_3d(Shape3.box(0.0005, 20, 20), Vec3(0.0005, 0, 0, 0), Quat.identity(), Motion.static, 1)
    var s = w.body(w.add_2d(shape, Vec2(-7.3, 0.4), Rot2.identity(), Motion.dynamic, 1)).slot
    w.w2s[0].v[s] = Vec2(speed, 0)
    w.w2s[0].w[s] = spin
    var far = Real(-10)
    for _ in range(60):
        w.step(DT)
        if not isfinite(w.w2s[0].c[s][0]):
            return 1e9
        if abs(w.w2s[0].c[s][1]) < 20:
            far = max(far, w.w2s[0].c[s][0])
    return far


def at_plate(shape: Shape3, speed: Real, spin: Real, motion: Motion) raises -> Real:
    """The least height of one 3D body shot along the normal at a plate."""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    _ = w.add_2d(Poly2.box(20, 20), Vec2(0, 0), Rot2.identity(), motion, 1)
    var s = w.body(w.add_3d(shape, Vec3(0.4, 0.3, 7.3, 0), Quat.identity(), Motion.dynamic, 1)).slot
    w.w3.v[s] = Vec3(0, 0, -speed, 0)
    w.w3.w[s] = Vec3(spin * 0.6, spin * 0.8, 0, 0)
    var low = Real(10)
    for _ in range(60):
        w.step(DT)
        if not isfinite(w.w3.c[s][2]):
            return -1e9
        if abs(w.w3.c[s][0]) < 20 and abs(w.w3.c[s][1]) < 20:
            low = min(low, w.w3.c[s][2])
    return low


def some_plate(mut dice: Dice, k: Int) raises -> Poly2:
    var a = exp(dice.next(log(Real(0.1)), log(Real(0.8))))
    var b = exp(dice.next(log(Real(0.1)), log(Real(2))))
    if k % 4 == 1:
        return Poly2.circle(Vec2(0, 0), a)
    if k % 4 == 2:
        return Poly2.capsule(Vec2(0, -b), Vec2(0, b), a * Real(0.5))
    if k % 4 == 3:
        var n = 3 + k % 6
        var pts = List[Vec2]()
        for i in range(n):
            var t = Real(2) * Real(3.14159265358979) * Real(i) / Real(n)
            pts.append(Vec2(a * cos(t), b * sin(t)))
        return Poly2.polygon(pts)
    return Poly2.box(a, b)


def shot(mut dice: Dice, k: Int, fastest: Real) raises -> Bool:
    """One random body shot at one random plate: does its centre go through?"""
    var pl = Plane3.make(Vec3(dice.next(-3, 3), dice.next(-3, 3), dice.next(-3, 3), 0), dice.turn())
    var side: Real = 1 if k % 2 == 0 else -1
    var pull = (k // 16) % 3  # on the plate, none, in the plane
    var w = MixedWorld(pl.n * (Real(-10) * side) if pull == 0 else (pl.u * Real(10) if pull == 2 else Vec3(0, 0, 0, 0)))
    _ = w.add_plane(pl)
    var how = (k // 4) % 4  # static, dynamic, dynamic and asleep, kinematic
    if how == 2 and pull == 2:
        how = 1  # nothing holds it: it falls
    var plate = w.add_2d(
        some_plate(dice, k), Vec2(0, 0), Rot2.from_angle(dice.next(0, 6)), Motion.static if how == 0 else (Motion.kinematic if how == 3 else Motion.dynamic), 1, 1
    )
    var j = w.body(plate).slot
    if how == 2:
        for _ in range(60):
            w.step(DT)
        if not w.is_sleeping(plate):
            raise Error("the plate is awake")
    var h = Vec3(exp(dice.next(log(Real(0.05)), log(Real(1.5)))), exp(dice.next(log(Real(0.05)), log(Real(1.5)))), exp(dice.next(log(Real(0.05)), log(Real(0.8)))), 0)
    var yaw = Quat.from_axis_angle(Vec3(0, 0, 1, 0), dice.next(0, 360) * DEG)
    var q = yaw
    if k % 3 == 1:
        q = Quat.from_axis_angle(Vec3(1, 0, 0, 0), dice.next(-25, 25) * DEG) * Quat.from_axis_angle(Vec3(0, 1, 0, 0), dice.next(-25, 25) * DEG) * yaw
    elif k % 3 == 2:
        q = dice.turn()
    var shape = Shape3.sphere(h[0]) if k % 7 == 0 else Shape3.box(h[0], h[1], h[2])
    var speed = exp(dice.next(log(Real(5)), log(fastest)))
    var slope = Vec2(dice.next(-0.1, 0.1), dice.next(-0.1, 0.1)) * speed
    var reach = h[0]
    if k % 7 != 0:
        reach = abs(q.rotate(Vec3(h[0], 0, 0, 0))[2]) + abs(q.rotate(Vec3(0, h[1], 0, 0))[2]) + abs(q.rotate(Vec3(0, 0, h[2], 0))[2])
    var drift = Vec2(0, 0)
    if how == 3:
        # at most half its width in a tick, and while the body goes down by its height: a moving plate that comes to a
        # body from the side is not swept
        var half = -outside(w.w2s[1].shape[j], w.w2s[1].local_center[j])
        var most = min(Real(50), min(half / DT, Real(0.5) * half * speed / reach))
        drift = Vec2(dice.next(-most, most), dice.next(-most, most))
        w.w2s[1].v[j] = drift
        w.w2s[1].w[j] = dice.next(-10, 10)
    var up = reach + Real(0.03) + dice.next(0, 1.5) * speed * DT
    # its centre comes down inside the plate, at the place where that is then
    var aim = Vec2(dice.next(-0.05, 0.05), dice.next(-0.05, 0.05)) + (drift - slope) * (up / speed)
    var e = w.add_3d(shape, pl.from_plane(aim[0], aim[1], side * up), (pl.q * (q if side > 0 else Quat(1, 0, 0, 0) * q)).normalized(), Motion.dynamic, 1)
    var i = w.body(e).slot
    w.w3.v[i] = pl.dir_from_plane(slope[0], slope[1], -side * speed)
    w.w3.w[i] = Vec3(dice.next(-3, 3), dice.next(-3, 3), dice.next(-3, 3), 0)
    for _ in range(20):
        var was = seen(w, plate, e)
        w.step(DT)
        var now = seen(w, plate, e)
        if not isfinite(now.at[2]) or through(w, plate, was, now, side):
            return True
    return False


def room(seed: UInt64, walls: Int) raises -> Tuple[Int, Int, UInt64]:
    """A closed room 10 m wide of six plates (`walls`: of so many 3D walls and
    plates for the rest) with 60 bodies: how many are outside after 300 ticks,
    and the most ticks in a row in which one stood still although it was fast."""
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    var axes = [
        Quat.from_axis_angle(Vec3(0, 1, 0, 0), 90 * DEG),
        Quat.from_axis_angle(Vec3(1, 0, 0, 0), 90 * DEG),
        Quat.identity(),
    ]
    for k in range(6):
        var ax = k % 3
        var p = Vec3(0, 0, 0, 0)
        if k < walls:
            var h = Vec3(5.01, 5.01, 5.01, 0)
            h[ax] = 0.005
            p[ax] = Real(-5.005) if k < 3 else Real(5.005)
            _ = w.add_3d(Shape3.box(h[0], h[1], h[2]), p, Quat.identity(), Motion.static, 1)
        else:
            p[ax] = Real(-5) if k < 3 else Real(5)
            var pk = w.add_plane(Plane3.make(p, axes[ax]))
            _ = w.add_2d(Poly2.box(5.01, 5.01), Vec2(0, 0), Rot2.identity(), Motion.static, 1, pk)
    var dice = Dice(seed)
    var es = List[EntityId]()
    for i in range(60):
        var sh = Shape3.box(0.15, 0.1, 0.1) if i % 3 == 0 else (Shape3.sphere(0.12) if i % 3 == 1 else Shape3.box(0.4, 0.03, 0.2))
        es.append(w.add_3d(sh, Vec3(Real(i % 5) * 2 - 4, Real((i // 5) % 4) * 2 - 3, Real(i // 20) * 2 - 2, 0), Quat.identity(), Motion.dynamic, 1))
        var s = w.body(es[i]).slot
        w.w3.v[s] = Vec3(dice.next(-500, 500), dice.next(-500, 500), dice.next(-500, 500), 0)
        w.w3.w[s] = Vec3(dice.next(-30, 30), 0, dice.next(-30, 30), 0)
    var held = List[Held](length=60, fill=Held(0, 0))
    for _ in range(300):
        var was = w.w3.c.copy()
        w.step(DT)
        for i in range(60):
            var s = w.body(es[i]).slot
            held[i].see(w.w3.c[s] - was[s], w.w3.v[s])
    var out = 0
    var most = 0
    for i in range(60):
        var c = w.w3.c[w.body(es[i]).slot]
        out += Int(not (abs(c[0]) < 5.01 and abs(c[1]) < 5.01 and abs(c[2]) < 5.01))
        most = max(most, held[i].most)
    return (out, most, w.hash())


def flat_room(seed: UInt64) raises -> Tuple[Int, UInt64]:
    """60 2D bodies inside four 3D walls 1 cm thick."""
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    for k in range(4):
        var p = Vec3(0, 0, 0, 0)
        p[k % 2] = Real(-5.005) if k < 2 else Real(5.005)
        var h = Vec3(5.01, 5.01, 1, 0)
        h[k % 2] = 0.005
        _ = w.add_3d(Shape3.box(h[0], h[1], h[2]), p, Quat.identity(), Motion.static, 1)
    var dice = Dice(seed)
    var es = List[EntityId]()
    for i in range(60):
        var sh = Poly2.box(0.15, 0.1) if i % 3 == 0 else (Poly2.circle(Vec2(0, 0), 0.12) if i % 3 == 1 else Poly2.box(0.4, 0.03))
        es.append(w.add_2d(sh, Vec2(Real(i % 10) - 4.5, Real(i // 10) * 1.2 - 3), Rot2.identity(), Motion.dynamic, 1))
        var s = w.body(es[i]).slot
        w.w2s[0].v[s] = Vec2(dice.next(-500, 500), dice.next(-500, 500))
        w.w2s[0].w[s] = dice.next(-30, 30)
    for _ in range(300):
        w.step(DT)
    var out = 0
    for i in range(60):
        var c = w.w2s[0].c[w.body(es[i]).slot]
        out += Int(not (abs(c[0]) < 5.01 and abs(c[1]) < 5.01))
    return (out, w.hash())


def leaves_corner(mut dice: Dice) raises -> Bool:
    """A body that goes into both sides of the corner between a 3D wall 1 cm
    thick (x = 0) and a 2D plate (z = 0), each 1 cm longer than the room. It
    slides along the plate; is it ever behind the wall or the plate?"""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    _ = w.add_2d(Poly2.box(3.01, 3), Vec2(3, 0), Rot2.identity(), Motion.static, 1)
    _ = w.add_3d(Shape3.box(0.005, 3, 3.01), Vec3(-0.005, 0, 3, 0), Quat.identity(), Motion.static, 1)
    var kind = Int(dice.next(0, 3))
    var shape = Shape3.box(0.15, 0.1, 0.1) if kind == 0 else (Shape3.sphere(0.12) if kind == 1 else Shape3.box(0.4, 0.03, 0.2))
    var q = Quat.from_axis_angle(Vec3(dice.next(-1, 1), dice.next(-1, 1), dice.next(-1, 1), 0), dice.next(0, 3))
    var i = w.body(w.add_3d(shape, Vec3(dice.next(0.008, 0.1), 0, dice.next(0.008, 0.1), 0), q, Motion.dynamic, 1)).slot
    w.w3.v[i] = Vec3(-dice.next(0, 60), dice.next(-10, 10), -dice.next(0, 60), 0)
    w.w3.w[i] = Vec3(dice.next(-30, 30), dice.next(-30, 30), dice.next(-30, 30), 0)
    for _ in range(20):
        w.step(DT)
        var c = w.w3.c[i]
        if (c[0] < -0.011 and abs(c[2] - 3) < 3) or (c[2] < -0.011 and abs(c[0] - 3) < 3):
            return True
    return False


def left_alone(kind: Int, on: Bool) raises -> Tuple[Vec3, Int, UInt64]:
    """A scene in which no sweep has anything to stop; the first body's centre
    after a second."""
    var w = MixedWorld(Vec3(0, 0, -10, 0) if kind != 2 else Vec3(0, -10, 0, 0))
    set_sweep(w, on)
    var shape = Shape3.box(0.2, 0.2, 0.2)
    var at: Vec3
    var v = Vec3(100, 0, 0, 0)
    var plate = w.add_2d(Poly2.box(500, 0.5) if kind != 0 else Poly2.box(1, 1), Vec2(400, -0.5) if kind != 0 else Vec2(0, 0), Rot2.identity(), Motion.static, 1)
    if kind == 0:  # 1 cm past the rim, along the normal
        at = Vec3(1.21, 0, 30, 0)
        v = Vec3(0, 0, -300, 0)
    elif kind == 1:  # on a plate that lies
        at = Vec3(0, -0.5, 0.2, 0)
    elif kind == 2:  # on a floor seen from the side
        at = Vec3(0, 0.2, 0.05, 0)
    elif kind == 6:
        at = Vec3(0, -0.5, 0.25, 0)
    else:  # through a plate that it does not collide with, or that only reports it, or as a sensor
        at = Vec3(0, -0.5, 30, 0)
        v = Vec3(0, 0, -300, 0)
    var e = w.add_3d(shape, at, Quat.identity(), Motion.dynamic, 1)
    var i = w.body(e).slot
    var j = w.body(plate).slot
    w.w3.v[i] = v
    w.w3.set_material(w.body(e), Material(friction=0))
    w.w2s[0].set_material(w.body(plate), Material(friction=0))
    if kind == 3:
        w.w3.category[i] = 1
        w.w2s[0].mask[j] = 2
    elif kind == 4:
        w.w2s[0].set_sensor(w.body(plate), True)
    elif kind == 5:
        w.w3.set_sensor(w.body(e), True)
    if kind == 6:  # a pile that comes to rest: nothing in it is fast
        w.w3.v[i] = Vec3(0, 0, 0, 0)
        for k in range(1, 8):
            _ = w.add_3d(shape, Vec3(Real(k % 2) * 0.1, -0.5, Real(0.25) + Real(k) * Real(0.45), 0), Quat.identity(), Motion.dynamic, 1)
    for _ in range(60):
        w.step(DT)
    return (w.w3.c[i], hits(w), w.hash())


def on_moving(speed: Real, down: Real) raises -> Tuple[Real, Real]:
    """A box comes down on a plate that moves by: how much farther it goes in
    the plane in a tick than its speed takes it, and its least height."""
    var w = MixedWorld(Vec3(0, 0, -10, 0))
    var plate = w.add_2d(Poly2.box(30, 1), Vec2(-20, 0), Rot2.identity(), Motion.kinematic, 1)
    w.w2s[0].v[w.body(plate).slot] = Vec2(speed, 0)
    var i = w.body(w.add_3d(Shape3.box(0.1, 0.1, 0.1), Vec3(0, 0, 2.03, 0), Quat.identity(), Motion.dynamic, 1)).slot
    w.w3.v[i] = Vec3(0, 0, -down, 0)
    var more: Real = 0
    var low: Real = 10
    for _ in range(20):
        var c0 = w.w3.c[i]
        var v0 = w.w3.v[i]
        w.step(DT)
        var c = w.w3.c[i]
        var v1 = w.w3.v[i]
        more = max(more, abs(c[0] - c0[0]) - max(abs(v0[0]), abs(v1[0])) * DT)
        low = min(low, c[2])
    return (more, low)


def glides_on(speed: Real) raises -> Tuple[Vec3, Int]:
    """A coin 4 cm thick, 1.5 cm deep in the plane of a plate, glides at its
    rim and onto it, without friction; where it is after a second."""
    var w = MixedWorld(Vec3(0, 0, -10, 0))
    var plate = w.add_2d(Poly2.box(200, 5), Vec2(200, 0), Rot2.identity(), Motion.static, 1)
    var e = w.add_3d(Shape3.box(0.3, 0.3, 0.02), Vec3(-0.9, 0, 0.005, 0), Quat.identity(), Motion.dynamic, 1)
    w.w3.set_material(w.body(e), Material(friction=0))
    w.w2s[0].set_material(w.body(plate), Material(friction=0))
    var i = w.body(e).slot
    w.w3.v[i] = Vec3(speed, 0, 0, 0)
    for _ in range(60):
        w.step(DT)
    return (w.w3.c[i], w.sweep_hits)


def made_inside() raises -> Tuple[Real, Int]:
    """A box made with its centre in the plane and inside a 2D wall x > 0."""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    _ = w.add_2d(Poly2.box(1, 5), Vec2(1, 0), Rot2.identity(), Motion.static, 1)
    var q = Quat.from_axis_angle(Vec3(0, 0, 1, 0), 20 * DEG)
    var i = w.body(w.add_3d(Shape3.box(0.2, 0.2, 0.2), Vec3(0.3, 0, 0, 0), q, Motion.dynamic, 1)).slot
    for _ in range(120):
        w.step(DT)
    return (w.w3.c[i][0], w.sweep_hits)


def meets_moving(v: Real, spin: Real, down: Real, aside: Real) raises -> Real:
    """A plate runs, or turns, through under a falling box; how high the box is
    after 5 ticks. It arrives in the middle of the second tick. The plate is 2 m
    long and its middle is `aside` metres beside the box then, or it is a bar 4
    m long and 0.4 m wide, 1.5 m from its middle and turned by `aside` degrees."""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    var when = DT * 1.5
    if spin == 0:
        var p = w.add_2d(Poly2.box(1, 1), Vec2(aside - v * when, 0), Rot2.identity(), Motion.kinematic, 1)
        w.w2s[0].v[w.body(p).slot] = Vec2(v, 0)
    else:
        var p = w.add_2d(Poly2.box(2, 0.2), Vec2(-1.5, 0), Rot2.from_angle(aside * DEG - spin * when), Motion.kinematic, 1)
        w.w2s[0].w[w.body(p).slot] = spin
    var i = w.body(w.add_3d(Shape3.box(0.1, 0.1, 0.1), Vec3(0, 0, Real(0.1) + down * when, 0), Quat.identity(), Motion.dynamic, 1)).slot
    w.w3.v[i] = Vec3(0, 0, -down, 0)
    for _ in range(5):
        w.step(DT)
    return w.w3.c[i][2]


def squeezed(kind: Int, v: Real, half: Real, side: Real) raises -> Real:
    """A block of its own dimension pushes a box at `v` for a second into a
    static body of the other one: a 3D box along the normal into a 2D plate
    (kind 0), in the plane into a 2D wall (1), a 2D box into a 3D wall (2). The
    least that its centre was outside the surface."""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    var least = Real(10)
    if kind == 2:
        _ = w.add_3d(Shape3.box(1, 5, 5), Vec3(1, 0, 0, 0), Quat.identity(), Motion.static, 1)
        var i = w.body(w.add_2d(Poly2.box(half, half), Vec2(-half, 0), Rot2.identity(), Motion.dynamic, 1)).slot
        var p = w.body(w.add_2d(Poly2.box(0.1, 1), Vec2(Real(-2) * half - 0.15, 0), Rot2.identity(), Motion.kinematic, 1)).slot
        w.w2s[0].v[p] = Vec2(v, 0)
        for _ in range(60):
            w.step(DT)
            least = min(least, -w.w2s[0].c[i][0])
        return least
    var n = Vec3(0, 0, side, 0) if kind == 0 else Vec3(-1, 0, 0, 0)
    var block = Shape3.box(1, 1, 0.1) if kind == 0 else Shape3.box(0.1, 1, 1)
    _ = w.add_2d(Poly2.box(2, 2), Vec2(Real(0) if kind == 0 else Real(2), 0), Rot2.identity(), Motion.static, 1)
    var i = w.body(w.add_3d(Shape3.box(half, half, half), n * half, Quat.identity(), Motion.dynamic, 1)).slot
    var p = w.body(w.add_3d(block, n * (Real(2) * half + 0.15), Quat.identity(), Motion.kinematic, 1)).slot
    w.w3.v[p] = n * -v
    for _ in range(60):
        w.step(DT)
        least = min(least, dot(w.w3.c[i], n))
    return least


def rammed_at_rim(pull: Vec3, x: Real, z: Real, along: Real, down: Real, turn: Real, push: Real, late: Real, block_first: Bool = False) raises -> Bool:
    """A box at the rim of a wall that begins at x = 0, its centre outside, is
    on its way through the wall's plane at `down` while a block pushes it at the
    wall, which arrives after `late` ticks at `push`. Does the box's centre get
    into the wall, or over it to the other side? Added before the box, the block
    is the first body of their pair, and its contact points are others."""
    var w = MixedWorld(pull)
    _ = w.add_2d(Poly2.box(1, 5), Vec2(1, 0), Rot2.identity(), Motion.static, 1)
    var half = Real(0.1) * (cos(turn * DEG) + abs(sin(turn * DEG)))
    var ids = List[EntityId]()
    for k in range(2):
        if (k == 0) == block_first:
            ids.append(w.add_3d(Shape3.box(0.1, 3, 3), Vec3(x - half - 0.1 - push * DT * late, 0, 0, 0), Quat.identity(), Motion.kinematic, 1))
        else:
            ids.append(w.add_3d(Shape3.box(0.1, 0.1, 0.1), Vec3(x, 0, z, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), turn * DEG), Motion.dynamic, 1))
    var box = ids[1 if block_first else 0]
    var block = ids[0 if block_first else 1]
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


def over_gap(mut dice: Dice, plates: Int, pull: Real, from_above: Bool, spin: Real) raises -> Tuple[Int, Bool]:
    """A spinning 3D box over a gap that is narrower than it, between two static
    plates, three around a triangle, or four around a square. It comes from
    above at 5 to 100 m/s, or is in the gap from the beginning. For how many
    ticks in a row does it stand still while it has a speed, and does its centre
    go through the plane between them?"""
    var w = MixedWorld(Vec3(0, 0, pull, 0))
    var gap = dice.next(0.1, 0.35)
    if plates == 3:
        for k in range(3):
            var turn = Rot2.from_angle(Real(k) * 120 * DEG)
            _ = w.add_2d(Poly2.box(4, 2), turn.rotate(Vec2(0, 2 + gap * 0.5)), turn, Motion.static, 1)
    else:
        for side in [Real(-1), Real(1)]:
            _ = w.add_2d(Poly2.box(2, 4), Vec2(side * (2 + gap * 0.5), 0), Rot2.identity(), Motion.static, 1)
            if plates == 4:
                _ = w.add_2d(Poly2.box(gap * 0.5 + 0.1, 2), Vec2(0, side * (2 + gap * 0.5)), Rot2.identity(), Motion.static, 1)
    var shape = Shape3.box(dice.next(0.3, 0.6), dice.next(0.3, 0.6), dice.next(0.3, 0.6))
    var at = Vec3(dice.next(-0.3, 0.3) * gap, dice.next(-0.3, 0.3) * gap, dice.next(0.02, 0.4), 0)
    var v = Vec3(dice.next(-2, 2), dice.next(-2, 2), -dice.next(2, 40), 0)
    if from_above:
        var way = Vec3(dice.next(-1, 1), dice.next(-1, 1), dice.next(0.5, 1), 0)
        way = way * (Real(1) / speed3(way))
        at = way * dice.next(1.2, 3)
        v = way * -exp(dice.next(log(Real(5)), log(Real(100))))
    var i = w.body(w.add_3d(shape, at, dice.turn(), Motion.dynamic, 1)).slot
    w.w3.v[i] = v
    var axis = dice.turn()
    w.w3.w[i] = Vec3(axis.x, axis.y, axis.z, 0) * dice.next(0, spin)
    var held = Held(0, 0)
    var goes = False
    for _ in range(40):
        var was = w.w3.c[i]
        w.step(DT)
        var now = w.w3.c[i]
        held.see(now - was, w.w3.v[i])
        if was[2] >= 0 and now[2] < 0:
            var cut = was + (now - was) * (was[2] / (was[2] - now[2]))
            goes = goes or (abs(cut[0]) < 3.5 and abs(cut[1]) < 3.5)
    return (held.most, goes)


def in_corridor(n: Int, over: Real, fast: Real) raises -> Tuple[Real, Real]:
    """A 3D box slides in the plane, without gravity or friction, through a
    corridor of 1 m between two static plates to a third one at its end. It is
    `over` wider than the corridor on each side. How far does it leave the
    plane, and what is its top speed over the first?"""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    for side in [Real(-1), Real(1)]:
        var j = w.add_2d(Poly2.box(6, 1), Vec2(0, side * 1.5), Rot2.identity(), Motion.static, 1)
        w.w2s[0].set_material(w.body(j), Material(friction=0))
    _ = w.add_2d(Poly2.box(1, 3), Vec2(6, 0), Rot2.identity(), Motion.static, 1)
    var thick = 0.2 + 0.05 * Real(n % 7)
    var up = 0.1 * thick * Real(n % 5 - 2)
    var box = w.body(w.add_3d(Shape3.box(0.3 + 0.01 * Real(n), 0.5 + over, thick), Vec3(-3, 0, up, 0), Quat.identity(), Motion.dynamic, 1))
    w.w3.set_material(box, Material(friction=0))
    w.w3.v[box.slot] = Vec3(fast, 0, 0, 0)
    var off: Real = 0
    var top: Real = 0
    for _ in range(200):
        w.step(DT)
        off = max(off, abs(w.w3.c[box.slot][2] - up))
        top = max(top, sqrt(dot(w.w3.v[box.slot], w.w3.v[box.slot])))
    return (off, top / fast)


def pressed_on_wall(p: List[Real]) raises -> Real:
    """A 3D box falls through a plane along a static wall, and a 2D crate runs
    into it from the other side and presses it on the wall. Nothing has
    friction. How much of its speed along the normal does it lose? `p`: half
    sizes, axis of its lean (x, y) and angle, turn about the normal, distance
    from the wall, height, speed, the crate's place and speed."""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    var wall = w.add_2d(Poly2.box(2, 4), Vec2(-2, 0), Rot2.identity(), Motion.static, 1)
    var q = Quat.from_axis_angle(Vec3(p[3], p[4], 0, 0), p[5]) * Quat.from_axis_angle(Vec3(0, 0, 1, 0), p[6])
    var box = w.body(w.add_3d(Shape3.box(p[0], p[1], p[2]), Vec3(p[7], 0, p[8], 0), q, Motion.dynamic, 1))
    var crate = w.body(w.add_2d(Poly2.box(0.5, 1), Vec2(p[10], p[11]), Rot2.identity(), Motion.dynamic, 20))
    w.w2s[0].set_material(w.body(wall), Material(friction=0))
    w.w2s[0].set_material(crate, Material(friction=0))
    w.w3.set_material(box, Material(friction=0))
    w.w3.v[box.slot] = Vec3(0, 0, -p[9], 0)
    w.w2s[0].v[crate.slot] = Vec2(-p[12], 0)
    var least = p[9]
    for _ in range(30):
        w.step(DT)
        least = min(least, -w.w3.v[box.slot][2])
    return (p[9] - least) / p[9]


def into_running_crate(mut dice: Dice) raises -> Bool:
    """A 3D box in the plane, any way up, at 20 to 1000 m/s into a 2D crate that
    runs at up to 20 m/s. Does its centre go through the crate's?"""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    var half = Vec2(dice.next(0.05, 0.6), dice.next(0.2, 1))
    var j = w.body(w.add_2d(Poly2.box(half[0], half[1]), Vec2(0, 0), Rot2.identity(), Motion.kinematic, 1)).slot
    w.w2s[0].v[j] = Vec2(dice.next(-20, 20), 0)
    var h = Vec3(dice.next(0.05, 0.3), dice.next(0.05, 0.3), dice.next(0.05, 0.3), 0)
    var speed = exp(dice.next(log(Real(20)), log(Real(1000))))
    var z = dice.next(-0.5, 0.5) * min(h[0], min(h[1], h[2]))
    var at = Vec3(-half[0] - 0.6 - dice.next(0, 1) * speed * DT, dice.next(-0.5, 0.5) * half[1], z, 0)
    var i = w.body(w.add_3d(Shape3.box(h[0], h[1], h[2]), at, dice.turn(), Motion.dynamic, 1)).slot
    w.w3.v[i] = Vec3(speed, 0, 0, 0)
    for _ in range(20):
        var a = w.w3.c[i] - Vec3(w.w2s[0].c[j][0], w.w2s[0].c[j][1], 0, 0)
        w.step(DT)
        var b = w.w3.c[i] - Vec3(w.w2s[0].c[j][0], w.w2s[0].c[j][1], 0, 0)
        if a[0] < 0 and b[0] >= 0 and abs(a[1] - (b[1] - a[1]) * a[0] / (b[0] - a[0])) < half[1] - 0.02:
            return True
    return False


def into_crate(on: Bool) raises -> Tuple[Int, UInt64]:
    """A ball at 60 m/s into a crate that stands in the plane and can move."""
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    set_sweep(w, on)
    _ = w.add_2d(Poly2.box(50, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static, 1)
    _ = w.add_2d(Poly2.box(0.5, 0.5), Vec2(3, 0.5), Rot2.identity(), Motion.dynamic, 0.1)
    var i = w.body(w.add_3d(Shape3.sphere(0.3), Vec3(0, 0.5, 0, 0), Quat.identity(), Motion.dynamic, 1)).slot
    w.w3.v[i] = Vec3(60, 0, 0, 0)
    for _ in range(30):
        w.step(DT)
    return (w.sweep_hits, w.hash())


def lands_on_end(x: Real, down: Real, tilt: Real) raises -> Real:
    """A rod without friction comes down at the end of a plate and goes in over
    it at 50 m/s: the part of that speed which it has 10 ticks later."""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    var plate = w.add_2d(Poly2.box(3, 3), Vec2(-3, 0), Rot2.identity(), Motion.static, 1)
    w.w2s[0].set_material(w.body(plate), Material(friction=0))
    var q = Quat.from_axis_angle(Vec3(-0.6, 0.8, 0, 0), tilt * DEG)
    var rod = w.body(w.add_3d(Shape3.box(0.46, 0.12, 0.1), Vec3(x, 0, 0.47, 0), q, Motion.dynamic, 1))
    w.w3.set_material(rod, Material(friction=0))
    w.w3.v[rod.slot] = Vec3(-50, 0, -down, 0)
    for _ in range(10):
        w.step(DT)
    return w.w3.v[rod.slot][0] / -50


def low_angle(z: Real) raises -> Real:
    """A ball of 3 cm meets a plate at 100 m/s along it and 40 m/s down: how
    deep it is in the plate at the end of a tick, as a part of its radius."""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    _ = w.add_2d(Poly2.box(50, 50), Vec2(0, 0), Rot2.identity(), Motion.static, 1)
    var i = w.body(w.add_3d(Shape3.sphere(0.03), Vec3(0, 0, z, 0), Quat.identity(), Motion.dynamic, 1)).slot
    w.w3.v[i] = Vec3(100, 0, -40, 0)
    var deep: Real = 0
    for _ in range(10):
        w.step(DT)
        deep = max(deep, 1 - w.w3.c[i][2] / 0.03)
    return deep


def runs_under(pull: Real, u: Real, low: Real, gap: Real) raises -> Bool:
    """A board falls at 40 m/s and leans by 20 degrees, its lower end `low`
    through the plane. A plate 4 m wide comes at `u` from `gap` beside its upper
    end. Does the board's centre go through it? A plate at 100 m/s has passed
    under the board after 5 ticks."""
    var w = MixedWorld(Vec3(0, 0, -pull, 0))
    var h = Vec3(0.05, 0.3, 0.7, 0)
    var c = cos(20 * DEG)
    var s = sin(20 * DEG)
    var p = w.add_2d(Poly2.box(2, 2), Vec2(h[2] * s + h[0] * c + gap + 2, 0), Rot2.identity(), Motion.kinematic, 1)
    w.w2s[0].v[w.body(p).slot] = Vec2(-u, 0)
    var q = Quat.from_axis_angle(Vec3(0, 1, 0, 0), 20 * DEG)
    var i = w.body(w.add_3d(Shape3.box(h[0], h[1], h[2]), Vec3(0, 0, h[2] * c + h[0] * s - low, 0), q, Motion.dynamic, 1)).slot
    w.w3.v[i] = Vec3(0, 0, -40, 0)
    for _ in range(12):
        var a = w.w3.c[i] - Vec3(w.w2s[0].c[w.body(p).slot][0], 0, 0, 0)
        w.step(DT)
        var b = w.w3.c[i] - Vec3(w.w2s[0].c[w.body(p).slot][0], 0, 0, 0)
        if a[2] > 0 and b[2] <= 0 and abs(a[0] + (b[0] - a[0]) * a[2] / (a[2] - b[2])) < 2 - 0.02:
            return True
    return False


def falls_past(pull: Real, tilt: Real, twist: Real, v: Vec3, off: Real, wide: Real, thick: Real) raises -> Int:
    """A 3 m board that leans over a square plate comes down at `v` with its
    lower end `off` beside the rim. The most ticks in a row in which it was
    held."""
    var w = MixedWorld(Vec3(0, 0, -pull, 0))
    var q = Quat.from_axis_angle(Vec3(0, 1, 0, 0), tilt * DEG) * Quat.from_axis_angle(Vec3(0, 0, 1, 0), twist * DEG)
    _ = w.add_2d(Poly2.box(wide, wide), Vec2(wide, 0), Rot2.identity(), Motion.static, 1)
    var at = Vec3(Real(1.5) * sin(tilt * DEG) - off, 0, Real(1.5) * cos(tilt * DEG) + Real(0.1), 0)
    var i = w.body(w.add_3d(Shape3.box(thick, 0.3, 1.5), at, q, Motion.dynamic, 1)).slot
    w.w3.v[i] = v
    var held = Held(0, 0)
    for _ in range(30):
        var was = w.w3.c[i]
        w.step(DT)
        held.see(w.w3.c[i] - was, w.w3.v[i])
    return held.most


def runs_into(pull: Real, tilt: Real, u: Real, down: Real, low: Real, gap: Real) raises -> Tuple[Bool, Int]:
    """`runs_under` for a board that leans by `tilt`: the plate can get so far
    under it in one tick that its middle is on the other side of the plane.
    Does it still hang in the plate after 2 s, and the most ticks in a row in
    which the sweep stopped it."""
    var w = MixedWorld(Vec3(0, 0, -pull, 0))
    var h = Vec3(0.05, 0.3, 0.7, 0)
    var c = cos(tilt * DEG)
    var s = sin(tilt * DEG)
    var p = w.body(w.add_2d(Poly2.box(2, 2), Vec2(h[2] * s + h[0] * c + gap + 2, 0), Rot2.identity(), Motion.kinematic, 1)).slot
    w.w2s[0].v[p] = Vec2(-u, 0)
    var q = Quat.from_axis_angle(Vec3(0, 1, 0, 0), tilt * DEG)
    var i = w.body(w.add_3d(Shape3.box(h[0], h[1], h[2]), Vec3(0, 0, h[2] * c + h[0] * s - low, 0), q, Motion.dynamic, 1)).slot
    w.w3.v[i] = Vec3(0, 0, -down, 0)
    var run = 0
    var most = 0
    for _ in range(120):
        var before = w.sweep_hits
        w.step(DT)
        run = run + 1 if w.sweep_hits > before else 0
        most = max(most, run)
    var at = Vec2(w.w3.c[i][0], w.w3.c[i][1]) - w.w2s[0].c[p]
    return (abs(w.w3.c[i][2]) < 0.03 and abs(at[0]) < 2 and abs(at[1]) < 2, most)


def beside(mut dice: Dice, k: Int) raises -> Bool:
    """A box beside a plate that has a part of itself under the plane already
    comes in over the plate obliquely, at up to 1000 m/s: does its centre go
    through?"""
    var pull = k % 3  # on the plate, in the plane, none
    var w = MixedWorld(Vec3(0, 0, -10, 0) if pull == 0 else (Vec3(0, -10, 0, 0) if pull == 1 else Vec3(0, 0, 0, 0)))
    var a = dice.next(0.1, 2)
    var b = dice.next(0.1, 2)
    var how = (k // 3) % 3
    var plate = w.add_2d(Poly2.box(a, b), Vec2(-a, 0), Rot2.identity(), Motion.static if how == 0 else (Motion.dynamic if how == 1 else Motion.kinematic), 1)
    var h = List[Real]()
    for _ in range(3):
        h.append(exp(dice.next(log(Real(0.03)), log(Real(1.5)))))
    var q = dice.turn()
    var reach = Vec3(0, 0, 0, 0)
    for m in range(3):
        var u = q.rotate(Vec3(h[0] if m == 0 else Real(0), h[1] if m == 1 else Real(0), h[2] if m == 2 else Real(0), 0))
        reach = reach + Vec3(abs(u[0]), abs(u[1]), abs(u[2]), 0)
    var gap = dice.next(0.01, 0.3)
    var z = dice.next(0.02, 0.98) * reach[2]
    var e = w.add_3d(Shape3.box(h[0], h[1], h[2]), Vec3(reach[0] + gap, dice.next(-0.5, 0.5) * b, z, 0), q, Motion.dynamic, 1)
    var i = w.body(e).slot
    var along = exp(dice.next(log(Real(5)), log(Real(1000))))
    var down = along * dice.next(0.05, 1.5)
    w.w3.v[i] = Vec3(-along, dice.next(-0.3, 0.3) * along, -down, 0)
    w.w3.w[i] = Vec3(dice.next(-3, 3), dice.next(-3, 3), dice.next(-3, 3), 0)
    for _ in range(20):
        var was = seen(w, plate, e)
        w.step(DT)
        if through(w, plate, was, seen(w, plate, e), 1):
            return True
    return False


def struck(mut dice: Dice) raises -> Bool:
    """A box that hovers over a light plate is struck by a fast one beside its
    middle: it turns by radians in that tick, and into the plate. Does one of
    the two go through?"""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    var plate = w.add_2d(Poly2.box(2, 2), Vec2(0, 0), Rot2.identity(), Motion.dynamic, 1)
    var q = dice.turn()
    var up = Real(0.1) * (abs(q.rotate(Vec3(1, 0, 0, 0))[2]) + abs(q.rotate(Vec3(0, 1, 0, 0))[2]) + abs(q.rotate(Vec3(0, 0, 1, 0))[2]))
    var at = Vec3(0, 0, up + dice.next(0.021, 0.08), 0)
    var a = w.add_3d(Shape3.box(0.1, 0.1, 0.1), at, q, Motion.dynamic, 1)
    var yaw = dice.next(0, 6.28)
    var dive = dice.next(0, 1)
    var dir = Vec3(cos(yaw) * cos(dive), sin(yaw) * cos(dive), -sin(dive), 0)
    var speed = dice.next(100, 600)
    var off = Vec3(dice.next(-0.12, 0.12), dice.next(-0.12, 0.12), dice.next(0, 0.12), 0)
    var b = w.add_3d(Shape3.box(0.1, 0.1, 0.1), at + off - dir * dice.next(0.4, 1.5), dice.turn(), Motion.dynamic, 1)
    w.w3.v[w.body(b).slot] = dir * speed
    for _ in range(20):
        var a0 = seen(w, plate, a)
        var b0 = seen(w, plate, b)
        w.step(DT)
        if through(w, plate, a0, seen(w, plate, a), 1) or through(w, plate, b0, seen(w, plate, b), 1):
            return True
    return False


def past_rim(mut dice: Dice, rod: Bool) raises -> Bool:
    """Two of the random shots with their start varied by centimetres. A board
    at 365 m/s meets the rim of a light plate with its slanted face, and its
    middle comes down on it. A rod at 1374 m/s stands in a light plate after the
    first contact, turning at 270 rad/s, so that the way out is shorter to the
    side."""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    var by = Vec3(dice.next(-0.05, 0.05), dice.next(-0.05, 0.05), 0, 0)
    var turn = Vec3(dice.next(-0.3, 0.3), dice.next(-0.3, 0.3), dice.next(-0.3, 0.3), 0)
    var plate: EntityId
    var e: EntityId
    if rod:
        plate = w.add_2d(Poly2.circle(Vec2(0, 0), 0.66617113), Vec2(0, 0), Rot2.identity(), Motion.dynamic, 1)
        var q = Quat(-0.41067553, -0.91178155, 0, 0).normalized()
        e = w.add_3d(Shape3.box(0.109467305, 0.66862553, 0.1334678), Vec3(0.80025816, 0.7539549, -26.25895, 0) + by, q, Motion.dynamic, 1)
        w.w3.v[w.body(e).slot] = Vec3(-43.143044, -38.293945, 1373.6746, 0)
        w.w3.w[w.body(e).slot] = Vec3(-0.020856246, -0.20411646, -3.283792, 0) + turn
    else:
        plate = w.add_2d(Poly2.box(0.59057295, 0.16774192), Vec2(0, 0), Rot2(-0.44167206, 0.89717656), Motion.dynamic, 1)
        var q = Quat(0.1800961, 0.068665564, 0.402646, 0.89483345).normalized()
        e = w.add_3d(Shape3.box(0.79350543, 1.4488298, 0.09323434), Vec3(-0.68920565, -0.18552208, 9.7917, 0) + by, q, Motion.dynamic, 1)
        w.w3.v[w.body(e).slot] = Vec3(26.35596, 6.930832, -365.4061, 0)
        w.w3.w[w.body(e).slot] = Vec3(-1.5997825, -1.1249862, -1.0420011, 0) + turn
    for _ in range(20):
        var was = seen(w, plate, e)
        w.step(DT)
        if through(w, plate, was, seen(w, plate, e), Real(-1) if rod else Real(1)):
            return True
    return False


def corners3(s: Shape3, at: Vec3) -> List[Vec3]:
    if s.kind == ShapeKind.sphere:
        return [at]
    var out = List[Vec3]()
    for k in range(8):
        var h = Vec3(s.h[0] if k & 1 else -s.h[0], s.h[1] if k & 2 else -s.h[1], s.h[2] if k & 4 else -s.h[2], 0)
        out.append(at + s.a0 * h[0] + s.a1 * h[1] + s.a2 * h[2])
    return out^


def outline(ws: Poly2) -> List[Vec3]:
    """The corners of a plate, or 256 points round each rounded one."""
    var out = List[Vec3]()
    for k in range(ws.count):
        var v = ws.vert(k)
        for i in range(256 if ws.radius > 0 else 1):
            var a = 360 * DEG * Real(i) / 256
            out.append(Vec3(v[0] + ws.radius * cos(a), v[1] + ws.radius * sin(a), 0, 0))
    return out^


def casts(n: Int) raises -> Tuple[Int, Real, Real, Real]:
    """Random casts: how many hit, the largest distance at a hit, the least on
    the way to one, and the least on the way of a miss."""
    var dice = Dice(31)
    var hit = 0
    var at_hit: Real = 0
    var before: Real = 1e9
    var missed: Real = 1e9
    for k in range(n):
        var ws = Poly2.box(dice.next(0.05, 1), dice.next(0.05, 1))
        if k % 4 == 1:
            ws = Poly2.circle(Vec2(0, 0), dice.next(0.05, 1))
        elif k % 4 == 2:
            ws = Poly2.capsule(Vec2(-dice.next(0.1, 1), 0), Vec2(0.4, 0.3), dice.next(0.02, 0.5))
        elif k % 4 == 3:
            var pts = List[Vec2]()
            for i in range(3 + k % 6):
                var a = 360 * DEG * Real(i) / Real(3 + k % 6)
                pts.append(Vec2(Real(0.5) * cos(a), sin(a)))
            ws = Poly2.polygon(pts)
        ws = shape_place[2](ws, Vec2(dice.next(-0.5, 0.5), dice.next(-0.5, 0.5)), Rot2.from_angle(dice.next(0, 6)))
        var h = Vec3(exp(dice.next(-3.9, 0.3)), exp(dice.next(-3.9, 0.3)), exp(dice.next(-3.9, 0.3)), 0)
        var s = Shape3.sphere(h[0]) if k % 5 == 0 else Shape3.box(h[0], h[1], h[2])
        var far = exp(dice.next(log(Real(0.05)), log(Real(300))))
        var at = Vec3(dice.next(-1, 1), dice.next(-1, 1), dice.next(-1, 1), 0)
        at = at * (far / speed3(at))
        var aim = Vec3(dice.next(-1.5, 1.5), dice.next(-1.5, 1.5), dice.next(-0.5, 0.5), 0)
        if k % 7 == 0:  # straight down
            at = Vec3(aim[0], aim[1], far, 0)
        elif k % 7 == 1:  # in the plane
            at = Vec3(far, 0, dice.next(-0.1, 0.1), 0)
        var d = (aim - at) * dice.next(0.5, 2)
        s = s.placed(at, dice.turn() if k % 5 != 1 else Quat.identity())
        var plate = outline(ws)
        var r = s.r if s.kind == ShapeKind.sphere else Real(0)

        def gap(t: Real) {imm} -> Real:
            return convex_distance(plate, 0, corners3(s, at + d * t), r).dist

        if gap(0) < 0.0011:
            continue
        var c = plate_cast(s, d, ws)
        if c.hit:
            hit += 1
            at_hit = max(at_hit, gap(c.t))
            for i in range(10):
                before = min(before, gap(c.t * Real(i) / 10))
        else:
            # the distance is convex along the motion
            var a: Real = 0
            var b: Real = 1
            for _ in range(40):
                var m0 = a + (b - a) / 3
                var m1 = b - (b - a) / 3
                if gap(m0) < gap(m1):
                    b = m1
                else:
                    a = m0
            missed = min(missed, gap((a + b) / 2))
    return (hit, at_hit, before, missed)


def flies_by(mut dice: Dice, tiles: Bool, spin: Bool, fastest: Real) raises -> Tuple[Real, Bool]:
    """A ball flies at a slant past the rim of a square, 2 m wide: a plate that
    moves in its plane and turns (`spin`), or 4 x 4 cells of a tile map. How far
    does the free way keep the ball from it, and did anything touch the ball?
    Fractions of 1/64 tick give the first."""
    var r = dice.next(0.2, 0.6)
    var fast = exp_between(dice, 2, fastest)
    var angle = dice.next(0, 6.283)
    var slant = Vec2(cos(angle), sin(angle)) * dice.next(0, 1.2)
    var up = r + dice.next(0.1, 1)
    var v = Vec3(slant[0], slant[1], -1, 0) * fast
    var u = Vec2(0, 0) if tiles else Vec2(dice.next(-20, 20), dice.next(-20, 20))
    var w2 = dice.next(-20, 20) if spin else Real(0)
    # where it is when the ball goes through the plane, and the place of the ball there
    var when = up / fast
    var beside = dice.next(1 + 0.5 * r, 1 + 1.6 * r)
    var along = dice.next(-1.5, 1.5)
    var p = Vec2(beside, along) if dice.next(0, 1) < 0.5 else Vec2(along, -beside)
    var start = Vec3(p[0], p[1], 0, 0) - v * when
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    var square = Poly2.box(1, 1)
    if tiles:
        var g = TileGrid2(Vec2(-1, -1), 0.5, 4, 4)
        for k in range(16):
            g.kinds[k] = Tile.solid
        w.w2s[0].set_tiles(g^)
    else:
        var plate = w.add_2d(square, u * -when, Rot2.from_angle(-w2 * when), Motion.kinematic, 1, 0)
        w.w2s[0].v[w.body(plate).slot] = u
        w.w2s[0].w[w.body(plate).slot] = w2
    var e = w.add_3d(Shape3.sphere(r), start, Quat.identity(), Motion.dynamic, 1)
    w.w3.v[w.body(e).slot] = v
    var ticks = Int(2 * when / DT) + 3
    var near: Real = 1e9
    for k in range(ticks * 64):
        var t = Real(k) * DT / 64 - when
        var at = Vec2(p[0], p[1]) + Vec2(v[0], v[1]) * t
        var off = max(outside(shape_place[2](square, u * t, Rot2.from_angle(w2 * t)), at), Real(0))
        near = min(near, sqrt(off * off + v[2] * t * v[2] * t))
    var touched = False
    for k in range(1, ticks + 1):
        w.step(DT)
        var way = start + v * (Real(k) * DT)
        touched = touched or speed3(w.position3(e) - way) > 2e-3 * max(Real(1), speed3(way)) or speed3(w.w3.v[w.body(e).slot] - v) > 1e-3 * fast
    return (near - r, touched)


def through_hole(n: Int, tiles: Bool) raises -> Int:
    """Balls at 2 to 2000 m/s fly at a slant through a square hole that is
    little wider than they are, and touch nothing: how many get off their
    way?"""
    var dice = Dice(11)
    var pushed = 0
    for _ in range(n):
        var r = dice.next(0.2, 0.6)
        var half = dice.next(1.15, 1.7) * r
        var up = r + dice.next(0.1, 0.6)
        var p = Vec2(0, 0)
        var slant = Vec2(0, 0)
        var free = False
        while not free:
            p = Vec2(dice.next(-half, half), dice.next(-half, half))
            slant = Vec2(dice.next(-0.8, 0.8), dice.next(-0.8, 0.8))
            free = True
            for a in range(2):
                free = free and (half - abs(p[a])) / sqrt(1 + slant[a] * slant[a]) > r + 0.03
        var w = MixedWorld(Vec3(0, 0, 0, 0))
        if tiles:
            var g = TileGrid2(Vec2(-3 * half, -3 * half), 2 * half, 3, 3)
            for k in range(9):
                g.kinds[k] = Tile.empty if k == 4 else Tile.solid
            w.w2s[0].set_tiles(g^)
        else:
            for side in range(4):
                var out = Real(2 * half) if side & 1 == 0 else Real(-2 * half)
                var shape = Poly2.box(3 * half, half) if side >= 2 else Poly2.box(half, half)
                _ = w.add_2d(shape, Vec2(0, out) if side >= 2 else Vec2(out, 0), Rot2.identity(), Motion.static, 1, 0)
        var v = Vec3(-slant[0], -slant[1], -1, 0) * exp_between(dice, 2, 2000)
        var start = Vec3(p[0] + slant[0] * up, p[1] + slant[1] * up, up, 0)
        var e = w.add_3d(Shape3.sphere(r), start, Quat.identity(), Motion.dynamic, 1)
        w.w3.v[w.body(e).slot] = v
        var off = False
        for t in range(1, 200):
            w.step(DT)
            var at = w.position3(e)
            off = off or speed3(at - start - v * (Real(t) * DT)) > 2e-3 * max(Real(1), speed3(at))
            if at[2] < -2 * up:
                break
        pushed += Int(off)
    return pushed


def at_moving_solid(mut dice: Dice, k: Int, turn: Real, driven: Bool) raises -> Tuple[Bool, Real]:
    """A 2D body flies at a 3D solid that moves in the plane. Did its centre
    end a tick more than 2 cm inside, and the largest energy over the first."""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    var kind = (k // 4) % 3
    var solid = Shape3.box(1, 0.6, 0.8) if kind == 0 else (Shape3.sphere(0.7) if kind == 1 else Shape3.capsule(0.4, 0.6))
    var rock = w.add_3d(solid, Vec3(0, 0, 0, 0), Quat.identity(), Motion.kinematic if driven else Motion.dynamic, dice.next(0.1, 10))
    var go = Vec3(dice.next(-10, 10), dice.next(-10, 10), 0, 0)
    w.w3.set_velocity(w.body(rock), go, Vec3(0, 0, turn, 0))
    var a = dice.next(-3.1, 3.1)
    var way = Vec2(cos(a), sin(a))
    var speed = exp_between(dice, 20, 1000)
    var size = dice.next(0.05, 0.3)
    var shape = [Poly2.circle(Vec2(0, 0), size), Poly2.box(size, size), Poly2.capsule(Vec2(-size, 0), Vec2(size, 0), size * 0.5), Poly2.box(size, size * 0.5)][k % 4]
    var e = w.add_2d(shape, way * Real(-3) + Vec2(-way[1], way[0]) * dice.next(-0.6, 0.6), Rot2.from_angle(a), Motion.dynamic, 1)
    var j = w.body(e).slot
    var i = w.body(rock).slot
    w.w2s[0].v[j] = way * speed + Vec2(go[0], go[1])
    var first = energy(w)
    var most = first
    var inside = False
    for _ in range(30):
        w.step(DT)
        most = max(most, energy(w))
        var c = w.w2s[0].c[j]
        var p = w.w3.q[i].conjugate().rotate(Vec3(c[0], c[1], 0, 0) - w.w3.c[i])
        var deep = min(1 - abs(p[0]), Real(0.6) - abs(p[1]))
        if kind == 1:
            deep = Real(0.7) - speed3(p)
        elif kind == 2:
            deep = Real(0.4) - speed3(p - Vec3(0, min(max(p[1], Real(-0.6)), Real(0.6)), 0, 0))
        inside = inside or deep > 0.02
    return (inside, Real(most / first))


def caught(mut dice: Dice) raises -> Bool:
    """A 3D block at 5 to 60 m/s runs a fast 2D body against a 2D wall 2 cm
    thick. Is the body behind the wall?"""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    _ = w.add_2d(Poly2.box(0.01, 5), Vec2(0, 0), Rot2.identity(), Motion.static, 1)
    var block = w.add_3d(Shape3.box(0.5, 2, 0.5), Vec3(-dice.next(1.2, 2.5), 0, 0, 0), Quat.identity(), Motion.kinematic, 1)
    w.w3.set_velocity(w.body(block), Vec3(dice.next(5, 60), 0, 0, 0), Vec3(0, 0, 0, 0))
    var size = dice.next(0.05, 0.2)
    var e = w.add_2d(Poly2.box(size, size), Vec2(-0.3, dice.next(-1, 1)), Rot2.from_angle(dice.next(-3, 3)), Motion.dynamic, 1)
    w.w2s[0].v[w.body(e).slot] = Vec2(-exp_between(dice, 20, 1000), dice.next(-20, 20))
    for _ in range(4):
        w.step(DT)
        var c = w.w2s[0].c[w.body(e).slot]
        if c[0] > 0 and abs(c[1]) < 4.5:
            return True
    return False


def exp_between(mut dice: Dice, lo: Real, hi: Real) -> Real:
    return exp(dice.next(log(lo), log(hi)))


def main() raises:
    var s = Suite("dim_cross_sweep")

    # 1. trains
    var gaps = [Real(0.05), Real(0.3), Real(1)]
    var tilt = Quat(0.3, -0.5, 0.2, 0.7).normalized()
    var into_2d = Run(0, 0, 0)
    var into_3d = Run(0, 0, 0)
    var into_plate = Run(0, 0, 0)
    for k in range(3):
        var n = 300 if k == 2 else 100
        into_2d.join(train_side(n, gaps[k], True))
        into_3d.join(train_side(n, gaps[k], False))
        into_plate.join(train_down(n, gaps[k], Motion.static, 1, Quat.identity()))
        into_plate.join(train_down(n, gaps[k], Motion.dynamic, -1, tilt))
        into_plate.join(train_down(n, gaps[k], Motion.kinematic, 1, tilt))
    # a train is chaotic: at 600 m/s none got through on x86-64 and one did on arm64
    into_2d.join(train_side(300, 1, True, speed=600.01))
    s.eqi(into_2d.past, 0, "trains: no 3D box is ever behind the face of a 2D wall")
    s.eqi(into_3d.past, 0, "trains: no 2D box is ever behind the face of a 3D wall")
    s.eqi(into_plate.past, 0, "trains: no 3D box goes through a 2D plate, static, dynamic or kinematic")
    s.eqi(into_2d.bad + into_3d.bad + into_plate.bad, 0, "trains: every position finite")
    # one body may get faster than the train: the others give it their energy
    s.check(max(into_2d.energy, max(into_3d.energy, into_plate.energy)) < 1.001, "trains: the energy never exceeds the start")
    # 300: contacts alone hold all of 100 2D boxes since they look as far as a body can turn
    var without = [train_side(300, 0.05, True, False).past, train_side(300, 0.05, False, False).past, train_down(300, 0.05, Motion.static, 1, Quat.identity(), False).past]
    s.check(without[0] > 0 and without[1] > 0 and without[2] > 0, "control: with the sweep off bodies do cross")

    # 2. one body
    var speeds = [Real(60), Real(300), Real(1000), Real(1e4), Real(1e6)]
    for v in speeds:
        var far = Real(-10)
        var low = Real(10)
        for k in range(2):
            far = max(far, at_wall(Shape3.box(0.1, 0.1, 0.1), v, 0, Real(k) * 0.07))
            far = max(far, at_wall(Shape3.sphere(0.1), v, 0, Real(k) * 0.07))
            far = max(far, at_wall(Shape3.box(1, 0.04, 0.04), v, 0, Real(k) * 0.015))
        far = max(far, at_wall(Shape3.box(1, 0.04, 0.04), v, 50, 0))
        s.check(far < 0, "a 3D box, ball, rod and spinning rod stop at a 2D wall 1 mm thick")
        far = flat_at_wall(Poly2.box(0.1, 0.1), v, 0)
        far = max(far, flat_at_wall(Poly2.circle(Vec2(0, 0), 0.1), v, 0))
        far = max(far, flat_at_wall(Poly2.box(1, 0.02), v, 0))
        far = max(far, flat_at_wall(Poly2.box(1, 0.02), v, 50))
        s.check(far < 0, "a 2D box, circle, rod and spinning rod stop at a 3D wall 1 mm thick")
        for motion in [Motion.static, Motion.dynamic, Motion.kinematic]:
            low = min(low, at_plate(Shape3.box(0.1, 0.1, 0.1), v, 0, motion))
            low = min(low, at_plate(Shape3.sphere(0.1), v, 0, motion))
            low = min(low, at_plate(Shape3.box(0.02, 0.02, 1), v, 0, motion))
            low = min(low, at_plate(Shape3.box(0.02, 0.02, 1), v, 50, motion))
        s.check(low > 0, "a 3D box, ball, rod and spinning rod stop at a 2D plate")

    # 3. random shots
    var dice = Dice(977)
    var slow = 0
    var fast = 0
    for k in range(600):
        slow += Int(shot(dice, k, 100))
    for k in range(300):
        fast += Int(shot(dice, k, 2000))
    s.eqi(slow, 0, "600 random shots at 5 to 100 m/s: none through the plate")
    s.eqi(fast, 0, "300 random shots at 5 to 2000 m/s: none through the plate")

    # 4. closed rooms
    var out = 0
    var held = 0
    for seed in range(1, 4):
        var six = room(UInt64(seed), 0)
        var three = room(UInt64(seed), 3)
        out += six[0] + three[0]
        held = max(held, max(six[1], three[1]))
    s.eqi(out, 0, "rooms of six plates, and of three plates and three walls: none of 6 x 60 bodies outside after 300 ticks")
    s.check(held <= 3, "and none stands still in the air for more than 3 ticks while it has a speed")
    # a board that rolls off a 3D wall, and two in the corner of three plates: they stood still for 131, 15 and 14 ticks
    held = max(room(993, 3)[1], max(room(263, 0)[1], room(773, 0)[1]))
    s.check(held <= 3, "nor do the boards that roll off a wall or turn in a corner: " + String(held))
    var flat_out = 0
    for seed in range(1, 7):
        flat_out += flat_room(UInt64(seed))[0]
    s.eqi(flat_out, 0, "2D bodies between four 3D walls: none of 6 x 60 outside")
    s.check(room(1, 0)[2] == room(1, 0)[2] and flat_room(1)[1] == flat_room(1)[1], "rooms: the same run twice gives the same hash")

    var gone = 0
    for _ in range(400):
        gone += Int(leaves_corner(dice))
    s.eqi(gone, 0, "the corner of a 3D wall and a 2D plate: none of 400 slides out along the plate")

    # 5. nothing to stop
    var names = ["past the rim", "sliding on a plate", "sliding along a floor seen from the side", "a pair that does not collide", "a plate that is a sensor", "a body that is a sensor", "a pile that comes to rest"]
    for kind in range(7):
        var a = left_alone(kind, True)
        var b = left_alone(kind, False)
        s.eqi(a[1], 0, names[kind] + ": the sweep stops nothing")
        s.check(a[2] == b[2], names[kind] + ": the same hash as with the sweep off")
        if kind == 0 or (kind > 2 and kind < 6):
            s.check(a[0][2] < -260, names[kind] + ": goes on")
        elif kind < 3:
            s.almost(Float64(a[0][0]), 100, names[kind] + ": 100 m in a second", tol=0.1)

    var crate = into_crate(True)
    s.eqi(crate[0], 0, "a crate that the contact pushes away in time: the sweep stops nothing")
    s.check(crate[1] == into_crate(False)[1], "a crate that the contact pushes away in time: the same hash as with the sweep off")

    # 6. moving plates
    for v in [Real(20), Real(100)]:
        for down in [Real(30), Real(300)]:
            var r = on_moving(v, down)
            # contacts push bodies apart by up to 3 m/s (`max_push`)
            s.check(r[0] < 0.05, "a plate that moves by does not take the box along")
            s.check(r[1] > 0.08, "and the box stays on top of it")

    # 7. at rest afterwards
    for side in [Real(1), Real(-1)]:
        for v in [Real(20), Real(100), Real(600)]:
            var w = MixedWorld(Vec3(0, 0, Real(-10) * side, 0))
            _ = w.add_2d(Poly2.box(2, 2), Vec2(0, 0), Rot2.identity(), Motion.static, 1)
            var e = w.add_3d(Shape3.box(0.3, 0.2, 0.1), Vec3(0, 0, side * 3, 0), Quat.identity(), Motion.dynamic, 1)
            w.w3.v[w.body(e).slot] = Vec3(0, 0, -side * v, 0)
            for _ in range(180):
                w.step(DT)
            s.almost(Float64(side * w.w3.c[w.body(e).slot][2]), 0.1, "a box shot at a plate lies on the side it came from", tol=0.005)
            s.check(w.is_sleeping(e), "and sleeps")

    # 8. a scene for each rule
    for v in [Real(100), Real(300)]:
        var r = glides_on(v)
        s.eqi(r[1], 0, "a coin 1.5 cm deep in the plane glides onto a plate: the sweep stops nothing")
        s.check(r[0][0] > v * Real(0.98) - 0.9 and abs(r[0][2]) < 0.05, "and it goes on along the plate")
    var inside = made_inside()
    s.eqi(inside[1], 0, "a box made inside a wall: the sweep does not hold it")
    s.check(inside[0] < -0.19, "and it gets out")
    for down in [Real(60), Real(300)]:
        s.check(meets_moving(60, 0, down, -0.8) > 0.09, "a plate at 60 m/s that arrives together with a box stops it")
        s.check(meets_moving(60, 0, down, 1.3) < -1, "and one that has gone by does not")
    s.check(meets_moving(0, 20, 1000, 0) > 0.09, "a bar at 20 rad/s that arrives together with a box stops it")
    s.check(meets_moving(0, 20, 300, -5) > 0.09, "also with 5 degrees to go")
    s.check(meets_moving(0, 20, 1000, 30) < -1, "and one that has turned by does not")
    var room_left = Real(10)
    for v in [Real(1), Real(2), Real(5), Real(12)]:
        for half in [Real(0.1), Real(0.4)]:
            for kind in range(3):
                room_left = min(room_left, min(squeezed(kind, v, half, 1), squeezed(kind, v, half, -1)))
    s.check(room_left > 0.02, "a box that a block pushes into a plate or a wall of the other dimension: its centre stays outside")
    var rammed = 0
    for pull in [Real(0), Real(-10)]:
        for x in [Real(-0.005), Real(-0.02), Real(-0.05), Real(-0.08)]:
            for z in [Real(0.03), Real(0.05), Real(0.07), Real(-0.05)]:
                for push in [Real(8), Real(16)]:
                    for down in [Real(5), Real(10), Real(20)]:
                        for turn in [Real(0), Real(10)]:
                            for first in [False, True]:
                                rammed += Int(rammed_at_rim(Vec3(0, 0, pull, 0), x, z, push, down, turn, push, 0, first))
    s.eqi(rammed, 0, "a box pushed at a wall while it goes through the wall's plane beside it: none of 768 gets into the wall")
    # with gravity along the normal, which made a landing of what the rim had held: 13 of 4000 upright ones, and 19 of
    # 4000 that lean. Of those #341 is left
    for lean in [Real(0), Real(15)]:
        rammed = 0
        var some = Dice(5)
        for k in range(4000):
            var push = some.next(8, 16)
            rammed += Int(rammed_at_rim(Vec3(0, 0, -10, 0), some.next(-0.08, -0.005), some.next(0.03, 0.07), push, some.next(5, 20), some.next(-1, 1) * lean, push, 0, k % 2 == 1))
        s.check(rammed <= (0 if lean == 0 else 4), "4000 at random with gravity along the normal, up to " + String(lean) + " degrees off level: in the wall " + String(rammed))
    # x, z, along, down, turn, push, late: a random search found these, and what is up to 3 % off fails in the same way
    var struck_late = [
        [Real(-0.0466), Real(0.0866), Real(10.1), Real(24.8), Real(8.7), Real(25.9), Real(0.71)],
        [Real(-0.0461), Real(-0.0793), Real(3.13), Real(28.9), Real(-2.08), Real(154), Real(1.22)],
        [Real(-0.0578), Real(-0.0822), Real(11.8), Real(23.6), Real(-5.32), Real(172), Real(1.76)],
        [Real(-0.0001), Real(0.0857), Real(16.9), Real(30), Real(11.1), Real(46.2), Real(1.97)],
        [Real(-0.0049), Real(0.0729), Real(7.6), Real(27.9), Real(3.02), Real(31.7), Real(2.43)],
    ]
    var off = Dice(99)
    rammed = 0
    for k in range(200):
        var a = List[Real]()
        for v in range(7):
            a.append(struck_late[k % 5][v] * off.next(0.97, 1.03))
        rammed += Int(rammed_at_rim(Vec3(0, 0, 0, 0), a[0], a[1], a[2], a[3], a[4], a[5], a[6]))
    s.check(rammed <= 4, "and the block comes a tick or two later at 26 to 172 m/s: of 200 at most 4 get into the wall (" + String(rammed) + ")")
    # at random, 222 of 12000 before the points of a pair were solved together, 139 after
    rammed = 0
    for k in range(3000):
        rammed += Int(rammed_at_rim(Vec3(0, 0, 0, 0), off.next(-0.08, 0), off.next(0.05, 0.09) * (Real(1) if k % 2 == 0 else Real(-1)), off.next(3, 20), off.next(20, 32), off.next(-15, 15), off.next(20, 180), off.next(0.5, 2.6)))
    s.check(rammed <= 45, "3000 at random: at most 45 (" + String(rammed) + ")")
    var keeps = Real(1)
    for tilt in [Real(0), Real(1)]:
        for down in [Real(92), Real(96)]:
            for k in range(16):
                keeps = min(keeps, lands_on_end(Real(k) * 0.01, down, tilt))
    s.check(keeps > 0.95, "64 rods that land on the end of a plate go on along it")
    var deep = Real(0)
    for k in range(100):
        deep = max(deep, low_angle(Real(0.031) + Real(k) * 0.0015))
    s.check(deep < 0.25, "a small ball that meets a plate at a low angle does not get deeper than a quarter of its radius")
    var dice8 = Dice(5)
    var n8 = 0
    for _ in range(600):
        n8 += Int(struck(dice8))
    s.eqi(n8, 0, "a box that is struck over a light plate and turns into it: none of 600 goes through")
    n8 = 0
    for _ in range(60):
        n8 += Int(past_rim(dice8, False))
    s.eqi(n8, 0, "a board that meets the rim with its slanted face, its middle over the plate: none of 60 goes through")
    n8 = 0
    for _ in range(400):
        n8 += Int(past_rim(dice8, True))
    s.eqi(n8, 0, "a rod that stands in the plate, shorter out to the side: none of 400 goes through")
    var dice9 = Dice(4711)
    n8 = 0
    for k in range(1400):
        n8 += Int(beside(dice9, k))
    s.eqi(n8, 0, "boxes that are partly under the plane when they come in over a plate: none of 1400 goes through")
    n8 = 0
    for _ in range(3000):
        n8 += Int(into_running_crate(dice8))
    # 26 of 12000; 35 before the points of a pair were solved together
    s.check(n8 <= 10, "3D boxes in the plane at up to 1000 m/s into a moving 2D crate: of 3000 at most 10 go through (" + String(n8) + ")")
    n8 = 0
    for low in [Real(0.03), Real(0.1)]:
        for gap in [Real(0.05), Real(0.2)]:
            n8 += Int(runs_under(10, 100, low, gap)) + Int(runs_under(0, 40, low, gap))
    for _ in range(1000):
        n8 += Int(runs_under(dice8.next(0, 10), dice8.next(40, 110), dice8.next(0.02, 0.12), dice8.next(0.03, 0.25)))
    s.eqi(n8, 0, "a plate that runs in under a leaning board: none of 1008 goes through it")
    n8 = 0
    for pull in [Real(10), Real(0)]:
        for u in [Real(40), Real(60)]:
            for down in [Real(20), Real(40), Real(60)]:
                for low in [Real(0.03), Real(0.1)]:
                    for gap in [Real(0.05), Real(0.2)]:
                        n8 += Int(runs_into(pull, 50, u, down, low, gap)[0])
    s.eqi(n8, 0, "a plate that runs in so far that the board's middle is behind it: none of 48 hangs in the plate")
    var in_a_row = 0
    for tilt in [Real(20), Real(35)]:
        for down in [Real(10), Real(40)]:
            for low in [Real(0.03), Real(0.1)]:
                for gap in [Real(0.05), Real(0.2), Real(0.5)]:
                    in_a_row = max(in_a_row, runs_into(10, tilt, 60, down, low, gap)[1])
    s.check(in_a_row <= 3, "a plate that runs in under a board with gravity on it: the sweep stops no board for more than 3 ticks in a row")
    var most = 0
    for pull in [Real(10), Real(0)]:
        for tilt in [Real(5), Real(12), Real(14), Real(20)]:
            for twist in [Real(0), Real(20), Real(70)]:
                for down in [Real(30), Real(70)]:
                    for along in [Real(0), Real(-60), Real(60)]:
                        for off in [Real(0.06), Real(0.3)]:
                            for wide in [Real(0.05), Real(0.2)]:
                                for thick in [Real(0.05), Real(0.2), Real(0.5)]:
                                    most = max(most, falls_past(pull, tilt, twist, Vec3(along, 0, -down, 0), off, wide, thick))
    # these two were held for 3 ticks when a cross-section that is stopped stopped the fall too
    most = max(most, falls_past(0, 9, 70, Vec3(60, 0, -60, 0), 0.5, 0.05, 0.05))
    most = max(most, falls_past(10, 20, 20, Vec3(0, 0, -30, 0), 0.15, 0.2, 0.05))
    s.check(most <= 1, "1730 leaning boards that fall past a rim: none is held in the air")

    # 9. gaps that are narrower than the body
    for plates in range(2, 5):
        n8 = 0
        for pull in [Real(0), Real(-10)]:
            var dice10 = Dice(7)
            for _ in range(150):
                n8 += Int(over_gap(dice10, plates, pull, False, 200)[0] > 3)
        s.eqi(n8, 0, "300 spinning boxes in a gap between " + String(plates) + " plates from the beginning: none hangs there while it has a speed")
    var fell = 0
    n8 = 0
    for spin in [Real(20), Real(200)]:
        var dice11 = Dice(7)
        for k in range(400):
            var got = over_gap(dice11, 2, Real(-10) if k % 2 == 1 else Real(0), True, spin)
            n8 += Int(got[0] > 3)
            fell += Int(got[1])
    s.eqi(fell, 0, "800 boxes shot from above at a gap between two plates: none goes through")
    s.eqi(n8, 0, "and none hangs over it")
    # between 3D walls all 72 leave the plane at the end. Here 5 of 240 did at 60 m/s until the two ends of a contact
    # were solved together (#344), and none since
    var left = [0, 0, 0]
    var quick: Real = 0
    for n in range(72):
        var went = in_corridor(n % 24, Real(0.03) if n % 2 == 0 else Real(0.06), [Real(3), Real(12), Real(60)][n // 24])
        left[n // 24] += Int(went[0] > 1e-3)
        quick = max(quick, went[1])
    s.check(quick <= 1.01, String("72 boxes in a corridor 6 to 12 cm narrower than they are do not speed up (#404), top speed over the first: ", quick))
    s.eqi(left[0], 0, "24 boxes that slide at 3 m/s through a corridor 6 to 12 cm narrower than they are, into its end, stay in the plane")
    s.eqi(left[1] + left[2], 0, "nor do 48 at 12 and 60 m/s leave it")
    # a crate that can move does not make a gap. Those that lose speed do so with fine steps too (#407)
    var dice12 = Dice(20261227)
    n8 = 0
    for _ in range(1000):
        var p: List[Real] = [
            dice12.next(0.15, 0.35), dice12.next(0.15, 0.4), dice12.next(0.3, 1.3), dice12.next(-1, 1), dice12.next(-1, 1),
            dice12.next(-0.2, 0.2), dice12.next(0, 6.28), dice12.next(0.4, 0.8), dice12.next(0.5, 3), dice12.next(10, 30),
            dice12.next(2.5, 4.2), dice12.next(-0.5, 0.5), dice12.next(15, 30),
        ]
        n8 += Int(pressed_on_wall(p) > 0.05)
    s.check(n8 <= 310, "a box that falls along a wall and is pressed on it by a crate: at most 310 of 1000 lose more than 5 % of their speed (" + String(n8) + ")")
    n8 = 0
    for _ in range(600):
        var h = Vec3(dice12.next(0.2, 0.5), dice12.next(0.2, 0.5), dice12.next(0.3, 1.5), 0)
        var off = sqrt(h[0] * h[0] + h[1] * h[1]) + 0.02 + h[2] * 0.18
        var fast = dice12.next(5, 40)
        var when = dice12.next(2, 6) * DT
        var push = dice12.next(3, 30)
        # it gets there while the box is in the plane
        var far = 2 * off + 0.5 + push * (when + 2 * h[2] / fast * dice12.next(0, 0.5))
        var p: List[Real] = [h[0], h[1], h[2], dice12.next(-1, 1), dice12.next(-1, 1), dice12.next(-8, 8) * DEG, dice12.next(0, 6.28)]
        p += [off, h[2] + fast * when, fast, far, dice12.next(-0.5, 0.5), push]
        n8 += Int(pressed_on_wall(p) > 0.05)
    s.check(n8 <= 15, "random ones: at most 15 of 600, where the crate comes in under a corner")

    # 9. balls past a rim
    var rims = ["a plate that moves", "a tile map", "a plate that turns", "slow, a plate that turns"]
    var may_push = [0, 0, 4, 4]
    var may_miss = [16, 17, 18, 10]
    for kind in range(4):
        var dice10 = Dice(UInt64(300 + kind))
        var pushed = 0
        var passed = 0
        var missed = 0
        var met = 0
        for _ in range(1500 if kind < 3 else 3000):
            var f = flies_by(dice10, kind == 1, kind >= 2, Real(100) if kind < 3 else Real(15))
            if f[0] > 0.03:
                passed += 1
                pushed += Int(f[1])
            elif f[0] < -0.03:
                met += 1
                missed += Int(not f[1])
        s.check(passed > 400 and pushed <= may_push[kind], String(passed) + " balls fly past " + rims[kind] + ", 3 cm and more from it: pushed " + String(pushed))
        s.check(met > 500 and missed <= may_miss[kind], String(met) + " that come 3 cm and more too near: not touched " + String(missed))
    for tiles in [False, True]:
        s.eqi(through_hole(1000, tiles), 0, "1000 balls through a hole of " + ("a tile map" if tiles else "four plates") + ", 3 cm and more from its rims: pushed")

    # 10. the cast alone
    var r = casts(2000)
    s.check(r[0] > 300, "random casts: hits and misses")
    s.check(r[1] < 0.0011, "the body is within 1 mm of the plate at a hit")
    s.check(r[2] > 0.0004, "and never nearer than half of that on the way there")
    s.check(r[3] > 0.0004, "nor on the whole way when the cast misses")

    # 11. solids that move
    for turn in [Real(0), Real(6)]:
        for driven in [True, False]:
            var moving = Dice(446)
            var sunk = 0
            var gain: Real = 0
            for k in range(600):
                var got = at_moving_solid(moving, k, turn, driven)
                sunk += Int(got[0])
                if not driven:
                    gain = max(gain, got[1])
            var what = String("600 shots at a 3D solid that ", "is driven" if driven else "is free", ", turning at ", turn, " rad/s: ")
            s.eqi(sunk, 0, what + "more than 2 cm inside")
            s.check(gain < 1.001, what + String("at most 0.1 % of energy is gained: ", gain))
    # light solids, which a shot sets spinning at up to 100 rad/s (#486): these seeds had 19 of the 42 of 24000 that sank
    # in. The solid was put back on its way after the shot had been put beside it, and one that turned by more than half
    # a radian in a tick went over the centre of the shot
    for turn in [Real(0), Real(6)]:
        var sunk = 0
        for seed in [1002, 1006, 1011, 1014]:
            var moving = Dice(UInt64(seed))
            for k in range(600):
                sunk += Int(at_moving_solid(moving, k, turn, False)[0])
        s.eqi(sunk, 0, "2400 shots at a free 3D solid, turning at " + String(turn) + " rad/s when they come: more than 2 cm inside")
    var between = Dice(447)
    var behind = 0
    for _ in range(400):
        behind += Int(caught(between))
    s.eqi(behind, 0, "400 bodies that a 3D block runs against a thin 2D wall: none is put through it")
    s.finish()
