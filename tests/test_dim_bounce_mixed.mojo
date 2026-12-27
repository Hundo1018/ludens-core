# tier: integration
"""Restitution between 3D and 2D bodies in `MixedWorld` (ROADMAP 17.107
step 3). `test_dim_energy` is the same inside one world.

  1. A body flies at one of the other dimension that does not move, without
     gravity, at 2, 5 and 20 m/s and restitution 0.3, 0.8 and 1. A ball
     leaves at that part of its speed, within 0.5 %. A box and a capsule that
     land flat, on several points, do the same within 2 % and turn by less
     than 0.01 rad/s, also inside one world (#447). A 3D body against the rim and the face of a 2D plate and
     against tiles; a 2D body against a 3D box and a mesh.
  2. A 3D ball and a 2D disc of the same mass, head on, at restitution 1:
     they change speeds, and keep their momentum and energy.
  3. A closed room of 24 3D bodies and 24 2D bodies at up to 60 m/s,
     restitution 0, 0.5 and 1: the energy never exceeds 1.001 of the first.
  4. Under gravity a ball on a plate, and a disc on a 3D floor, at
     restitution 0.5: the bounces get lower and both fall asleep.
  5. A disc between a 3D wall that moves and nothing else leaves at twice the
     speed of the wall.
"""

from std.math import sqrt
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3, dot
from geometry.quat import Quat
from collision.trimesh import HeightField
from physics2d.dim_mixed import EntityId, MixedWorld, Plane3
from physics2d.motion import Motion
from physics2d.shape2d import Poly2, Rot2, dot2, len2
from physics2d.shape3d import Shape3
from physics2d.tile2d import Tile, TileGrid2
from scheduler.rng import Pcg32

comptime DT: Real = 1.0 / 60.0


def bouncy(mut w: MixedWorld, id: EntityId, e: Real):
    var j = w.body(id).slot
    if w.dimension(id) == 3:
        w.w3.restitution[j] = e
    else:
        w.w2s[w.plane_of(id)].restitution[j] = e


def speed3(w: MixedWorld, id: EntityId) -> Vec3:
    return w.w3.v[w.body(id).slot]


def speed2(w: MixedWorld, id: EntityId) -> Vec2:
    return w.w2s[w.plane_of(id)].v[w.body(id).slot]


def energy(w: MixedWorld) -> Float64:
    var s: Float64 = 0
    for i in range(len(w.w3.alive)):
        if w.w3.motion[i] == Motion.dynamic:
            s += w.w3._kinetic(i)
    for p in range(len(w.w2s)):
        for i in range(len(w.w2s[p].alive)):
            if w.w2s[p].motion[i] == Motion.dynamic:
                s += w.w2s[p]._kinetic(i)
    return s


def solid(kind: Int) raises -> Shape3:
    if kind == 0:
        return Shape3.sphere(0.2)
    if kind == 1:
        return Shape3.box(0.2, 0.2, 0.2)
    return Shape3.capsule(0.15, 0.1)


def flat(kind: Int) raises -> Poly2:
    if kind == 0:
        return Poly2.circle(Vec2(0, 0), 0.2)
    if kind == 1:
        return Poly2.box(0.2, 0.2)
    return Poly2.capsule(Vec2(-0.1, 0), Vec2(0.1, 0), 0.15)


def flown(at: Int, kind: Int, speed: Real, e: Real) raises -> Tuple[Real, Real]:
    """The part of its speed with which a body leaves, and its spin."""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    if at < 3:  # a 3D body: at the rim, at the face, at tiles
        var way = Vec3(0, -1, 0, 0) if at != 1 else Vec3(0, 0, -1, 0)
        var id = w.add_3d(solid(kind), way * Real(-1), Quat.identity(), .dynamic)
        bouncy(w, id, e)
        if at == 2:
            var g = TileGrid2(Vec2(-2.25, -1.5), 0.5, 9, 3)
            for x in range(9):
                for y in range(3):
                    g.set(x, y, Tile.solid)
            w.w2s[0].set_tiles(g^)
        else:
            _ = w.add_2d(Poly2.box(1, 0.5), Vec2(0, Real(-0.5) if at == 0 else Real(0)), Rot2.identity(), .static)
        w.w3.v[w.body(id).slot] = way * speed
        for _ in range(Int(Real(120) / speed) + 4):
            w.step(DT)
        var o = w.w3.w[w.body(id).slot]
        return (-dot(speed3(w, id), way) / speed, sqrt(dot(o, o)))
    var id = w.add_2d(flat(kind), Vec2(0.1, 1), Rot2.identity(), .dynamic)
    bouncy(w, id, e)
    if at == 3:
        _ = w.add_3d(Shape3.box(1, 0.5, 1), Vec3(0, -0.5, 0, 0), Quat.identity(), .static)
    else:
        var h = HeightField(List[Real](length=81, fill=0), 9, 9, 0.37, -1.4, -1.4)
        _ = w.add_3d(w.mesh(h.to_trimesh()), Vec3(0, 0, 0, 0), Quat.identity(), .static)
    w.w2s[0].v[w.body(id).slot] = Vec2(0, -speed)
    for _ in range(Int(Real(120) / speed) + 4):
        w.step(DT)
    return (speed2(w, id)[1] / speed, abs(w.w2s[0].w[w.body(id).slot]))


def same(kind: Int, speed: Real, e: Real, d3: Bool) raises -> Tuple[Real, Real]:
    """`flown` at a body of its own dimension."""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    if d3:
        var id = w.add_3d(solid(kind), Vec3(0, 1, 0, 0), Quat.identity(), .dynamic)
        bouncy(w, id, e)
        _ = w.add_3d(Shape3.box(1, 0.5, 1), Vec3(0, -0.5, 0, 0), Quat.identity(), .static)
        w.w3.v[w.body(id).slot] = Vec3(0, -speed, 0, 0)
        for _ in range(Int(Real(120) / speed) + 4):
            w.step(DT)
        var o = w.w3.w[w.body(id).slot]
        return (speed3(w, id)[1] / speed, sqrt(dot(o, o)))
    var id = w.add_2d(flat(kind), Vec2(0.1, 1), Rot2.identity(), .dynamic)
    bouncy(w, id, e)
    _ = w.add_2d(Poly2.box(1, 0.5), Vec2(0, -0.5), Rot2.identity(), .static)
    w.w2s[0].v[w.body(id).slot] = Vec2(0, -speed)
    for _ in range(Int(Real(120) / speed) + 4):
        w.step(DT)
    return (speed2(w, id)[1] / speed, abs(w.w2s[0].w[w.body(id).slot]))


def flights(mut s: Suite) raises:
    var names = ["3D at the rim", "3D at the face", "3D at tiles", "2D at a 3D box", "2D at a mesh", "2D at 2D", "3D at 3D"]
    for at in range(7):
        var ball: Real = 0
        var several: Real = 0
        var spin: Real = 0
        for speed in [Real(2), Real(5), Real(20)]:
            for e in [Real(0.3), Real(0.8), Real(1)]:
                for kind in range(3):
                    var got = flown(at, kind, speed, e) if at < 5 else same(kind, speed, e, at == 6)
                    if kind == 0:
                        ball = max(ball, abs(got[0] - e))
                    else:
                        several = max(several, abs(got[0] - e) / e)
                        spin = max(spin, got[1])
        s.check(ball < 0.005, String(names[at], ": a ball leaves at its restitution, off by at most ", ball))
        s.check(several < 0.02, String(names[at], ": so do a box and a capsule that land flat, off by at most a part ", several))
        s.check(spin < 0.01, String(names[at], ": and they turn by at most ", spin, " rad/s"))


def head_on(mut s: Suite) raises:
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    var ball = w.add_3d(Shape3.sphere(0.2), Vec3(-1, 0, 0, 0), Quat.identity(), .dynamic)
    var m3 = w.w3.mass[w.body(ball).slot]
    var disc = w.add_2d(Poly2.circle(Vec2(0, 0), 0.2), Vec2(0.5, 0), Rot2.identity(), .dynamic, m3 / Real(0.12566371))
    bouncy(w, ball, 1)
    bouncy(w, disc, 1)
    w.w3.v[w.body(ball).slot] = Vec3(6, 0, 0, 0)
    w.w2s[0].v[w.body(disc).slot] = Vec2(-2, 0)
    var e0 = energy(w)
    for _ in range(60):
        w.step(DT)
    var a = speed3(w, ball)[0]
    var b = speed2(w, disc)[0]
    s.check(abs(a + 2) < 0.02 and abs(b - 6) < 0.02, String("a ball and a disc of one mass change speeds: ", a, " ", b))
    s.check(abs(a + b - 4) < 1e-3, "and keep their momentum")
    s.check(energy(w) <= e0 * 1.0001, "and their energy")


def room(seed: Int, e: Real) raises -> Tuple[Float64, Int]:
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    comptime for ax in range(3):
        for side in range(2):
            var h = Vec3(4, 4, 4, 0)
            h[ax] = 0.5
            var p = Vec3(0, 0, 0, 0)
            p[ax] = Real(-3.5) if side == 0 else Real(3.5)
            var wall = w.add_3d(Shape3.box(h[0], h[1], h[2]), p, Quat.identity(), .static)
            bouncy(w, wall, e)
    var d = Pcg32.seeded(UInt64(seed))
    for i in range(48):
        var x = Real(i % 6) - Real(2.5)
        var y = Real((i // 6) % 4) * Real(1.2) - Real(1.8)
        var v = Vec3(Real(d.next_f32()) * 120 - 60, Real(d.next_f32()) * 120 - 60, Real(d.next_f32()) * 120 - 60, 0)
        if i < 24:
            var id = w.add_3d(solid(i % 3), Vec3(x, y, Real(1.5) if i % 2 == 0 else Real(-1.5), 0), Quat.identity(), .dynamic)
            w.w3.v[w.body(id).slot] = v
            bouncy(w, id, e)
        else:
            var id = w.add_2d(flat(i % 3), Vec2(x, y), Rot2.identity(), .dynamic, 30)
            w.w2s[0].v[w.body(id).slot] = Vec2(v[0], v[1])
            bouncy(w, id, e)
    var e0 = energy(w)
    var worst: Float64 = 0
    for _ in range(180):
        w.step(DT)
        worst = max(worst, energy(w) / e0)
    var out = 0
    for i in range(6, len(w.w3.alive)):
        out += Int(not (abs(w.w3.c[i][0]) < 3 and abs(w.w3.c[i][1]) < 3 and abs(w.w3.c[i][2]) < 3))
    for i in range(len(w.w2s[0].alive)):
        out += Int(not (abs(w.w2s[0].c[i][0]) < 3 and abs(w.w2s[0].c[i][1]) < 3))
    return (worst, out)


def rooms(mut s: Suite) raises:
    for e in [Real(0), Real(0.5), Real(1)]:
        var worst: Float64 = 0
        var out = 0
        for seed in range(6):
            var r = room(seed, e)
            worst = max(worst, r[0])
            out += r[1]
        s.check(worst <= 1.001, String("rooms at restitution ", e, ": the most energy, over the first: ", worst))
        s.eqi(out, 0, "and nothing is outside")


def rests(mut s: Suite) raises:
    var w = MixedWorld(Vec3(0, -9.81, 0, 0))
    # seen from above: the plate is a floor for the ball
    var above = w.add_plane(Plane3.xz(0))
    _ = w.add_2d(Poly2.box(1, 1), Vec2(0, 0), Rot2.identity(), .static, 1, above)
    var ball = w.add_3d(Shape3.sphere(0.2), Vec3(0, 1.2, 0, 0), Quat.identity(), .dynamic)
    _ = w.add_3d(Shape3.box(1, 0.5, 1), Vec3(4, -0.5, 0, 0), Quat.identity(), .static)
    var disc = w.add_2d(Poly2.circle(Vec2(0, 0), 0.2), Vec2(4, 1.2), Rot2.identity(), .dynamic)
    bouncy(w, ball, 0.5)
    bouncy(w, disc, 0.5)
    var top3: Real = 0
    var top2: Real = 0
    var fell3 = False
    var fell2 = False
    for _ in range(360):
        w.step(DT)
        var y3 = w.position3(ball)[1]
        var y2 = w.w2s[0].c[w.body(disc).slot][1]
        fell3 = fell3 or speed3(w, ball)[1] > 0
        fell2 = fell2 or speed2(w, disc)[1] > 0
        if fell3:
            top3 = max(top3, y3)
        if fell2:
            top2 = max(top2, y2)
    # it falls 1 m; a quarter of that, less what a tick takes
    s.check(top3 > 0.38 and top3 < 0.46, String("a ball on a plate goes up to a quarter: ", top3))
    s.check(top2 > 0.38 and top2 < 0.46, String("and a disc on a 3D floor: ", top2))
    s.check(w.is_sleeping(ball) and w.is_sleeping(disc), "and both fall asleep")


def driven(mut s: Suite) raises:
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    var wall = w.add_3d(Shape3.box(0.5, 1, 1), Vec3(-2, 0, 0, 0), Quat.identity(), .kinematic)
    w.w3.set_velocity(w.body(wall), Vec3(5, 0, 0, 0), Vec3(0, 0, 0, 0))
    var disc = w.add_2d(Poly2.circle(Vec2(0, 0), 0.2), Vec2(0, 0), Rot2.identity(), .dynamic)
    bouncy(w, disc, 1)
    for _ in range(40):
        w.step(DT)
    s.check(abs(speed2(w, disc)[0] - 10) < 0.1, String("a wall at 5 m/s sends a disc off at 10: ", speed2(w, disc)[0]))


def main() raises:
    var s = Suite("dim_bounce_mixed")
    flights(s)
    head_on(s)
    rooms(s)
    rests(s)
    driven(s)
    s.finish()
