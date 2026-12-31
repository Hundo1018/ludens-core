# tier: integration
"""Moving a heightfield (#458): `teleport`, `teleport_many`, a velocity and a parent take its surface along.

  like new   a bumpy field put somewhere else answers rays and overlaps like one made there, and a box rests as high.
  no drift   moved 1000 times and back: origin and heights are the same to the bit.
  dug        dug before and after a move: like a field made there and dug there; undone and redone.
  carried on through a save, undo and redo, a shift of the origin, and a scene file.
  follows    below a platform that travels it goes along with what lies on it; when the platform turns it stays, stands
             still and the world says why; below a turned parent it can be moved.
  soft       a soft body on a rising field rises at its speed.
  refused    a turn, a spin, becoming dynamic: an error and nothing changed. A distance field still cannot be moved.
"""
from embed.scene_io import export_scene, import_scene
from embed.undo import UndoLog
from embed.world import EmbedWorld, unpack_body
from geometry.quat import Quat
from geometry.sdf_grid import SdfGrid
from geometry.vec import Real, Vec3
from harness.runner import Suite
from physics.rigid6 import Inertia3, Pose6, QuatBody6
from physics.softbody import SoftBody
from physics.solver6 import ContactScene6

comptime DT: Float64 = 1.0 / 60.0
comptime NX = 21
comptime NZ = 18
comptime CELL: Real = 0.5
comptime OX: Real = -5
comptime OZ: Real = -4.25


def v(x: Real, y: Real, z: Real) -> Vec3:
    return Vec3(x, y, z, 0)


def bumps(up: Real = 0) -> List[Real]:
    var h = List[Real]()
    for iz in range(NZ):
        for ix in range(NX):
            h.append(Real((ix * 7 + iz * 13) % 11) * 0.06 + Real(ix) * 0.05 + up)
    return h^


def world() raises -> EmbedWorld:
    return EmbedWorld(DT, v(0, -9.8, 0))


def field(mut w: EmbedWorld, d: Vec3 = Vec3(0, 0, 0, 0)) raises -> Int64:
    return w.add_heightfield(bumps(d[1]), NX, NZ, CELL, OX + d[0], OZ + d[2])


def none() -> Quat:
    return Quat.identity()


def apart(a: EmbedWorld, b: EmbedWorld, at: Vec3) raises -> Real:
    """The largest difference of 400 rays, half of them slanted, none along a grid line; a ray or an overlap only one of them has counts 1000."""
    var worst = Real(0)
    for i in range(20):
        for k in range(20):
            var o = at + v(0.53 * Real(i) - 5.1, 5, 0.47 * Real(k) - 4.613)
            var d = v(0, -1, 0) if (i + k) % 2 == 0 else v(0.6, -0.8, 0)
            var p = a.raycast(o, d, 20)
            var q = b.raycast(o, d, 20)
            worst = max(worst, abs(p.t - q.t) if (p.body < 0) == (q.body < 0) else Real(1000))
            var c = o - v(0, 3.1 + 0.05 * Real(k), 0)
            if len(a.overlap_sphere(c, 0.31)) != len(b.overlap_sphere(c, 0.31)):
                worst = 1000
    return worst


def rest(mut w: EmbedWorld, at: Vec3) raises -> Vec3:
    var h = w.add_box(at + v(0.3, 2.4, 0.2), v(0.4, 0.2, 0.3), 1, False)
    for _ in range(90):
        w.physics_tick()
    return w.state(h).pos


def origin(w: EmbedWorld, h: Int64) raises -> List[Real]:
    ref c = w.scene.colliders
    ref f = c.fields[c.mesh_id[unpack_body(h).index()]]
    return [f.ox, f.oy, f.oz]


def heights(w: EmbedWorld, h: Int64) raises -> List[Real]:
    ref c = w.scene.colliders
    return c.fields[c.mesh_id[unpack_body(h).index()]].h.copy()


def like_new(mut s: Suite) raises:
    var far: List[Vec3] = [v(7.3, 3.1, -4.7), v(-812.5, -40.25, 1033), v(0, 0.001, 0)]
    for to in far:
        for how in range(2):
            var a = world()
            var h = field(a)
            if how == 0:
                a.teleport(h, to, none())
            else:
                a.teleport_many([h], [to], [none()])
            var b = world()
            _ = field(b, to)
            var gone = to[0] == 0 or a.raycast(v(0.5, 9, 0.5), v(0, -1, 0), 20).body < 0
            s.check(apart(a, b, to) < 2e-4 and gone, "rays and overlaps are those of a field made there, and none where it was")
            var p = rest(a, to)
            var q = rest(b, to)
            s.check(abs(p[1] - q[1]) < 1e-3, "and a box comes to rest as high")


def no_drift(mut s: Suite) raises:
    var w = world()
    var h = field(w)
    var was = origin(w, h)
    for k in range(1000):
        w.teleport(h, v(0.37 * Real(k % 17) - 8, 0.1 * Real(k % 53), 0.1 * Real(k % 31)), none())
    s.check(origin(w, h) != was, "it moved")
    w.teleport(h, v(0, 0, 0), none())
    s.check(origin(w, h) == was and heights(w, h) == bumps(), "after 1000 moves and back origin and heights are the same to the bit")


def dug(mut s: Suite) raises:
    var to = v(7.3, 3.1, -4.7)
    var a = world()
    var h = field(a)
    var log = UndoLog()
    var s0 = a.save()
    log.begin(a, "dig")
    log.touch_terrain(a, h, 1, 0.5, 1.5)
    _ = a.scene.deform_heightfield(unpack_body(h), 1, 0.5, 1.5, -0.8)
    log.commit(a)
    var s1 = a.save()
    log.begin(a, "move and dig")
    log.touch(a, h)
    a.teleport(h, to, none())
    _ = a.scene.deform_heightfield(unpack_body(h), to[0] - 2, to[2] + 1, 1.2, 0.6)
    log.commit(a)
    var s2 = a.save()
    log.begin(a, "dig there")
    log.touch_terrain(a, h, to[0], to[2], 2)
    _ = a.scene.deform_heightfield(unpack_body(h), to[0], to[2], 2, 0.4)
    log.commit(a)
    var s3 = a.save()
    var b = world()
    var g = unpack_body(field(b, to))
    _ = b.scene.deform_heightfield(g, to[0] + 1, to[2] + 0.5, 1.5, -0.8)
    _ = b.scene.deform_heightfield(g, to[0] - 2, to[2] + 1, 1.2, 0.6)
    _ = b.scene.deform_heightfield(g, to[0], to[2], 2, 0.4)
    s.check(apart(a, b, to) < 2e-4, "dug, moved and dug again: like a field made and dug there")
    var ok = log.undo(a) and a.save() == s2 and log.undo(a) and a.save() == s1 and log.undo(a) and a.save() == s0
    s.check(ok, "undone step by step: every save is the one of before")
    ok = log.redo(a) and a.save() == s1 and log.redo(a) and a.save() == s2 and log.redo(a) and a.save() == s3
    s.check(ok and apart(a, b, to) < 2e-4, "redone: the saves and the surface are those of after")


def carried_on(mut s: Suite) raises:
    var w = world()
    var h = field(w)
    w.teleport(h, v(6, 1, 0), none())
    var x = world()
    x.load(w.save())
    s.check(apart(w, x, v(6, 1, 0)) == 0 and origin(w, h) == origin(x, h), "loaded: every ray is the same")
    var p = rest(w, v(6, 1, 0))
    s.check(p == rest(x, v(6, 1, 0)) and w.save() == x.save(), "and both run on alike")
    w.teleport(h, v(2.3, 1.7, 0.1), none())
    x.teleport(h, v(2.3, 1.7, 0.1), none())
    s.check(w.save() == x.save(), "and move on alike")
    var fresh = world()
    _ = field(fresh, v(2.3 - 64, 1.7 - 8, 0.1 + 32))
    w.shift_origin(v(64, 8, -32))
    s.check(apart(w, fresh, v(2.3 - 64, 1.7 - 8, 0.1 + 32)) < 2e-4, "after a shift of the origin it is where a new one would be")
    s.check(w.state(h).pos == v(2.3 - 64, 1.7 - 8, 0.1 + 32), "and so is its body")
    for _ in range(3):
        w.physics_tick()
    s.check(apart(w, fresh, v(2.3 - 64, 1.7 - 8, 0.1 + 32)) < 2e-4, "also after some ticks")
    w.teleport(h, w.state(h).pos + v(5, 1, 0), none())
    var there = v(7.3 - 64, 2.7 - 8, 0.1 + 32)
    fresh = world()
    _ = field(fresh, there)
    s.check(apart(w, fresh, there) < 2e-4, "and it can be moved again")
    # shifted first, moved for the first time after that
    var y = world()
    var g = field(y)
    y.shift_origin(v(64, 8, -32))
    y.teleport(g, y.state(g).pos + v(3, 1, 2), none())
    fresh = world()
    _ = field(fresh, v(3 - 64, 1 - 8, 2 + 32))
    s.check(apart(y, fresh, v(3 - 64, 1 - 8, 2 + 32)) < 2e-4, "one that is first moved after a shift goes by the difference")


def in_a_scene(mut s: Suite) raises:
    var w = world()
    w.define_heightfield(77, bumps(), NX, NZ, CELL, OX, OZ)
    w.define_trimesh(78, [v(-2, 0.1, -2.3), v(-2, 0, 2), v(2.1, 0.7, 2), v(2, 0.7, -2)], [0, 1, 2, 0, 2, 3])
    var q = Quat.from_axis_angle(v(0.6, 0, 0.8), 0.7)
    var f = w.add_asset(77, v(0.3, 0.7, 1.1), none(), 1, True)
    var m = w.add_asset(78, v(20.3, 0.7, 1.1), q, 1, True)
    w.teleport(f, v(-3.7, 2.9, 0.4), none())
    w.teleport(m, v(23.3, 1.9, 1.3), q * q)
    var doc = export_scene(w)
    var x = world()
    x.define_heightfield(77, bumps(), NX, NZ, CELL, OX, OZ)
    x.define_trimesh(78, [v(-2, 0.1, -2.3), v(-2, 0, 2), v(2.1, 0.7, 2), v(2, 0.7, -2)], [0, 1, 2, 0, 2, 3])
    _ = import_scene(x, doc)
    s.check(apart(w, x, v(-3.7, 2.9, 0.4)) < 2e-4, "a moved field and a moved mesh go through a scene file")
    _ = w.scene.deform_heightfield(unpack_body(f), -3.7, 0.4, 1, 0.5)
    var refused = False
    try:
        _ = export_scene(w)
    except:
        refused = True
    s.check(refused, "a moved field that was dug is not its asset any more: the export says so")


def follows(mut s: Suite) raises:
    var w = world()
    var lift = w.add_box(v(0, -3, 0), v(0.5, 0.5, 0.5), 1, True)
    w.set_kinematic(lift)
    var h = field(w)
    w.set_entity_parent(w.entity_of(h), w.entity_of(lift))
    var box = w.add_box(v(0.3, 1.6, 0.2), v(0.4, 0.2, 0.3), 1, False)
    for _ in range(90):
        w.physics_tick()
    var from_ = w.state(box).pos
    s.check(w.scene.bset.is_static(unpack_body(h).index()), "it stays static while its parent stands still")
    w.set_velocity(lift, v(0.5, 1, -0.25), v(0, 0, 0))
    for _ in range(60):
        w.physics_tick()
    var by = w.state(lift).pos - v(0, -3, 0)
    var b = world()
    _ = field(b, by)
    s.check(by[1] > 0.9 and apart_field(w, b, by, box) < 2e-4, "below a platform that travels its surface goes along")
    var slip = w.state(box).pos - from_ - by
    s.check(abs(slip[0]) < 0.05 and abs(slip[1]) < 0.02 and abs(slip[2]) < 0.05, "and what lies on it too")
    w.set_velocity(lift, v(0, 0, 0), v(0, 1, 0))
    for _ in range(30):
        w.physics_tick()
    var i = unpack_body(h).index()
    s.check(w.error != "" and w.scene.bset.bodies[i].linear_velocity() == v(0, 0, 0), "when the platform turns it stands still and the world says why")
    s.check(abs(w.state(h).pos[1] - by[1]) < 1e-5, "where it was")
    # carried by a teleport, below a parent that is turned but does not turn
    var u = world()
    var post = u.add_box(v(2, -3, 1), v(0.5, 0.5, 0.5), 1, True)
    u.teleport(post, v(2, -3, 1), Quat.from_axis_angle(v(0.36, 0.48, 0.8), 1.1))
    var g = field(u)
    u.set_entity_parent(u.entity_of(g), u.entity_of(post))
    u.teleport(post, v(5.5, -2, 3), Quat.from_axis_angle(v(0.36, 0.48, 0.8), 1.1))
    b = world()
    _ = field(b, v(3.5, 1, 2))
    s.check(apart(u, b, v(3.5, 1, 2)) < 2e-4 and u.error == "", "below a turned parent it is carried by a teleport")
    u.shift_origin(v(16, 0, 0))
    for _ in range(3):
        u.physics_tick()
    b = world()
    _ = field(b, v(-12.5, 1, 2))
    s.check(apart(u, b, v(-12.5, 1, 2)) < 2e-4, "and by a shift of the origin")
    # a child that never moved, shifted, then carried
    var t = world()
    post = t.add_box(v(2, -3, 1), v(0.5, 0.5, 0.5), 1, True)
    g = field(t)
    t.set_entity_parent(t.entity_of(g), t.entity_of(post))
    t.shift_origin(v(16, 4, 0))
    t.physics_tick()
    t.teleport(post, v(3 - 16, -3 - 4, 1), none())
    b = world()
    _ = field(b, v(1 - 16, -4, 0))
    s.check(apart(t, b, v(1 - 16, -4, 0)) < 2e-4, "one that is first carried after a shift too")


def apart_field(a: EmbedWorld, b: EmbedWorld, at: Vec3, but: Int64) raises -> Real:
    """`apart` for vertical rays that do not meet the body `but` in `a`."""
    var worst = Real(0)
    for i in range(20):
        for k in range(20):
            var o = at + v(0.53 * Real(i) - 5.1, 5, 0.47 * Real(k) - 4.613)
            var p = a.raycast(o, v(0, -1, 0), 7)
            var q = b.raycast(o, v(0, -1, 0), 7)
            if p.body != but:
                worst = max(worst, abs(p.t - q.t) if (p.body < 0) == (q.body < 0) else Real(1000))
    return worst


def soft(mut s: Suite) raises:
    var rose = List[Real]()
    for up in range(2):
        var sc = ContactScene6[QuatBody6]()
        var at = QuatBody6.at_rest(v(0, 0, 0), Inertia3.box(Real(1), 1, 1, 1))
        var id = sc.add_heightfield(at, List[Real](length=81, fill=0), 9, 9, 0.5, -2, -2)
        sc.set_kinematic(id)
        _ = sc.add_soft(SoftBody.box_lattice(v(0.1, 0.31, 0.1), v(0.2, 0.2, 0.2), 4, 1, 1e-4))
        for _ in range(60):
            sc.step_soft(1.0 / 60, v(0, -9.8, 0))
        sc.set_velocity(id, v(0, Real(up), 0), v(0, 0, 0))
        for _ in range(60):
            sc.step_soft(1.0 / 60, v(0, -9.8, 0))
        var y = Real(0)
        for p in sc.softs[0].pts:
            y += p.x[1] / Real(len(sc.softs[0].pts))
        rose.append(y)
    s.check(abs(rose[1] - rose[0] - 1) < 0.02, "a soft body on a field that rises 1 m rises 1 m")


def refused(mut s: Suite) raises:
    var w = world()
    var h = field(w)
    var ball = w.add_sphere(v(0, 9, 0), 0.2, 1, False)
    var sd = w.scene.add_sdf(QuatBody6.at_rest(v(0, 0, 0), Inertia3.box(Real(1), 1, 1, 1)), SdfGrid(4, v(30, 0, 0), 0.5))
    var id = unpack_body(h)
    var before = w.save()
    var q = Quat.from_axis_angle(v(0, 1, 0), 0.01)
    var n = 0
    try:
        w.teleport(h, v(1, 0, 0), q)
    except:
        n += 1
    try:
        w.teleport_many([ball, h], [v(1, 1, 1), v(1, 1, 1)], [none(), q])
    except:
        n += 1
    try:
        w.set_velocity(h, v(1, 0, 0), v(0, 0.1, 0))
    except:
        n += 1
    try:
        w.scene.move_to(id, Pose6(v(1, 0, 0), q), 0.1)
    except:
        n += 1
    try:
        w.scene.teleport(sd, Pose6(v(1, 0, 0), none()))
    except:
        n += 1
    s.check(n == 5 and w.save() == before, "a turn, a spin and a moved distance field are refused, with nothing changed")
    w.teleport(h, v(0, 0, 0), none())
    s.check(w.save() == before, "teleported to where it is: nothing changes")
    w.set_kinematic(h)
    n = 0
    try:
        w.scene.set_dynamic(id)
    except:
        n += 1
    s.check(n == 1, "a field cannot become dynamic")


def main() raises:
    var s = Suite("move_heightfield")
    like_new(s)
    no_drift(s)
    dug(s)
    carried_on(s)
    in_a_scene(s)
    follows(s)
    soft(s)
    refused(s)
    s.finish()
