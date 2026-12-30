# tier: integration
"""`teleport` of static level geometry in an `EmbedWorld` (#458).

A static triangle mesh stores world coordinates, and `teleport` used to move the body alone: the pose said the new place
while contacts, rays and overlaps stayed at the old one.

  like new   a tilted ramp put somewhere else, turned, answers a grid of rays and overlaps like one made there, and a ball
             comes to rest on it at the same height; the same through `teleport_many`.
  no drift   moved 1000 times and back: every vertex is where the first move put it.
  carried on a moved mesh goes through a save, an undo and a shift of the origin.
  extremes   teleported to where it is: the save does not change by a byte; a heightfield refuses to turn, and with
             it in the list `teleport_many` moves nothing; moved from under a sleeping box, the box falls.
"""
from embed.undo import UndoLog
from embed.world import EmbedWorld, unpack_body
from geometry.quat import Quat
from geometry.vec import Real, Vec3, length
from harness.runner import Suite

comptime DT: Float64 = 1.0 / 60.0


def v(x: Real, y: Real, z: Real) -> Vec3:
    return Vec3(x, y, z, 0)


def turned(axis: Vec3, angle: Real) -> Quat:
    return Quat.from_axis_angle(axis, angle)


def ramp(mut w: EmbedWorld, at: Vec3) raises -> Int64:
    var p: List[Vec3] = [v(-2, 0, -2), v(-2, 0, 2), v(2, 0.7, 2), v(2, 0.7, -2), v(0, 1.5, 0)]
    var t: List[Int] = [0, 1, 2, 0, 2, 3, 0, 1, 4]
    return w.add_trimesh(at, p, t)


def apart(a: EmbedWorld, b: EmbedWorld, at: Vec3) raises -> Real:
    """The largest difference of 121 rays from above; a ray or an overlap only one of them has counts 1000."""
    var worst = Real(0)
    for i in range(11):
        for k in range(11):
            var o = at + v(0.5 * Real(i) - 2.5, 6, 0.5 * Real(k) - 2.5)
            var p = a.raycast(o, v(0, -1, 0), 20)
            var q = b.raycast(o, v(0, -1, 0), 20)
            worst = max(worst, abs(p.t - q.t) if (p.body < 0) == (q.body < 0) else Real(1000))
            var c = o - v(0, 5.6, 0)
            if len(a.overlap_sphere(c, 0.31)) != len(b.overlap_sphere(c, 0.31)):
                worst = 1000
    return worst


def rest(mut w: EmbedWorld, at: Vec3) raises -> Real:
    var h = w.add_box(at + v(0.3, 3, 0.2), v(0.2, 0.2, 0.2), 1, False)
    for _ in range(40):
        w.physics_tick()
    return w.state(h).pos[1]


def like_new(mut s: Suite) raises:
    var to = v(7, 3, -4)
    for how in range(2):
        for k in range(3):
            var q = turned(v(0, 1, 0), 0) if k == 0 else (turned(v(0, 1, 0), 0.8) if k == 1 else turned(v(0.6, 0, 0.8), 0.5))
            var a = EmbedWorld(DT, v(0, -9.8, 0))
            var h = ramp(a, v(0, 0, 0))
            if how == 0:
                a.teleport(h, to, q)
            else:
                a.teleport_many([h], [to], [q])
            var b = EmbedWorld(DT, v(0, -9.8, 0))
            var p: List[Vec3] = [v(-2, 0, -2), v(-2, 0, 2), v(2, 0.7, 2), v(2, 0.7, -2), v(0, 1.5, 0)]
            for i in range(len(p)):
                p[i] = q.rotate(p[i])
            _ = b.add_trimesh(to, p, [0, 1, 2, 0, 2, 3, 0, 1, 4])
            var d = apart(a, b, to)
            var none = a.raycast(v(0.5, 6, 0.5), v(0, -1, 0), 20).body < 0
            s.check(d < 1e-4 and none, "a moved mesh answers rays and overlaps like one made there, and none where it was")
            s.check(abs(rest(a, to) - rest(b, to)) < 1e-3, "and a box on it is as high after 40 ticks")


def no_drift(mut s: Suite) raises:
    var w = EmbedWorld(DT, v(0, -9.8, 0))
    var h = ramp(w, v(0, 0, 0))
    var i = unpack_body(h).index()
    var home = turned(v(0, 1, 0), 0.3)
    w.teleport(h, v(1, 2, 3), home)
    var first = w.scene.colliders.meshes[w.scene.colliders.mesh_id[i]].v.copy()
    for k in range(1000):
        w.teleport(h, v(Real(k % 17) - 8, Real(k % 5), 0.1 * Real(k % 31)), turned(v(0, 1, 0), 0.01 * Real(k)))
    w.teleport(h, v(1, 2, 3), home)
    s.check(w.scene.colliders.meshes[w.scene.colliders.mesh_id[i]].v == first, "after 1000 moves and back every vertex is the same to the bit")


def carried_on(mut s: Suite) raises:
    var w = EmbedWorld(DT, v(0, -9.8, 0))
    var h = ramp(w, v(0, 0, 0))
    var before = w.save()
    var log = UndoLog()
    log.begin(w, "move")
    log.touch(w, h)
    w.teleport(h, v(6, 1, 0), turned(v(0, 1, 0), 0.4))
    log.commit(w)
    var after = w.save()
    var ok = log.undo(w) and w.save() == before and w.raycast(v(0.5, 6, 0.5), v(0, -1, 0), 20).body == h
    ok = ok and log.redo(w) and w.save() == after and w.raycast(v(0.5, 6, 0.5), v(0, -1, 0), 20).body < 0
    s.check(ok, "undone and redone: the save and the rays are those of before and after")
    var x = EmbedWorld(DT, v(0, -9.8, 0))
    x.load(after)
    s.check(apart(w, x, v(6, 1, 0)) == 0, "loaded: every ray is the same")
    w.teleport(h, v(2, 1, 0), Quat.identity())
    x.teleport(h, v(2, 1, 0), Quat.identity())
    s.check(w.save() == x.save(), "and it moves on like the world that was not saved")
    w.shift_origin(v(64, 0, -32))
    s.check(w.raycast(v(2.5 - 64, 6, 0.5 + 32), v(0, -1, 0), 20).body == h, "after a shift of the origin it is where its body is")
    w.teleport(h, v(-60, 1, 32), Quat.identity())
    s.check(w.raycast(v(-59.5, 6, 32.5), v(0, -1, 0), 20).body == h, "and can be moved again")


def extremes(mut s: Suite) raises:
    var w = EmbedWorld(DT, v(0, -9.8, 0))
    var h = ramp(w, v(0, 0, 0))
    var before = w.save()
    w.teleport(h, v(0, 0, 0), Quat.identity())
    s.check(w.save() == before, "teleported to where it is: nothing changes")
    var g = w.add_heightfield(List[Real](length=9, fill=0), 3, 3, 1, 20, 0)
    var ball = w.add_sphere(v(0, 9, 0), 0.2, 1, False)
    before = w.save()
    var refused = 0
    try:
        w.teleport(g, v(1, 0, 0), turned(v(0, 1, 0), 0.3))
    except:
        refused += 1
    try:
        w.teleport_many([ball, h, g], [v(1, 1, 1), v(1, 1, 1), v(1, 1, 1)], [Quat.identity(), Quat.identity(), turned(v(0, 1, 0), 0.3)])
    except:
        refused += 1
    s.check(refused == 2 and w.save() == before, "a heightfield cannot be turned, and a list with one in it moves nothing")

    var f = EmbedWorld(DT, v(0, -9.8, 0))
    var flat = f.add_trimesh(v(0, 0, 0), [v(-2, 0, -2), v(-2, 0, 2), v(2, 0, 2), v(2, 0, -2)], [0, 1, 2, 0, 2, 3])
    var box = f.add_box(v(0, 0.25, 0), v(0.25, 0.25, 0.25), 1, False)
    for _ in range(200):
        f.physics_tick()
    var slept = f.is_sleeping(box)
    f.teleport(flat, v(50, 0, 0), Quat.identity())
    for _ in range(60):
        f.physics_tick()
    s.check(slept and f.state(box).pos[1] < -3, "the floor taken from under a sleeping box: it falls")


def main() raises:
    var s = Suite("teleport_mesh")
    like_new(s)
    no_drift(s)
    carried_on(s)
    extremes(s)
    s.finish()
