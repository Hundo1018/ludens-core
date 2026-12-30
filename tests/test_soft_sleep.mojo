# tier: integration
"""Soft bodies sleep, and what lies on them with them (#231). `test_hull_rest` has the pile of shards on a soft cube.

A soft body, the rigid bodies it touches and those in contact with them are one group. It sleeps when nothing in it has
gone farther than the sleep speed allows for the sleep time, judged by where things are: a body carried by a soft one
reports about g h while it stands still. Then nothing in it is computed.

  sleeps    a cube alone, a box on it, two slabs on it, two cubes under one plank, a cube that runs every 4th step
  not yet   a hanging cloth-like lattice at its turning points, a box sliding slowly, a body that may not sleep
  wakes     hit by a body, a particle moved or pushed, the floor removed, teleported or dug away, a platform that starts,
            the box on it pushed; a body passing far away wakes nothing
  saved     asleep and half-way there: the loaded scene goes on to the bit, and the cube still stops bodies between its
            particles
"""
from geometry.quat import Quat
from geometry.vec import Real, Vec3, length
from harness.runner import Suite
from physics.rigid6 import Inertia3, Pose6, QuatBody6
from physics.serialize import scene_from_bytes, scene_to_bytes
from physics.softbody import SoftBody
from physics.solver6 import ContactScene6

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)
comptime SCENE = ContactScene6[QuatBody6]


def v(x: Real, y: Real, z: Real) -> Vec3:
    return Vec3(x, y, z, 0)


def body(p: Vec3, h: Real = 0.2) -> QuatBody6:
    return QuatBody6.at_rest(p, Inertia3.box(1, h, h, h))


def cube(x: Real = 0, n: Int = 4) raises -> SoftBody:
    return SoftBody.box_lattice(v(x, 0.33, 0), v(0.3, 0.3, 0.3), n, 2, 1e-4)


def floor() raises -> SCENE:
    var sc = SCENE()
    _ = sc.add(body(v(0, -1, 0)), v(30, 1, 30), True)
    return sc^


def loaded() raises -> SCENE:
    """Body 1, a box, on soft cube 0."""
    var sc = floor()
    _ = sc.add_soft(cube())
    _ = sc.add(body(v(0, 0.9, 0.03)), v(0.2, 0.2, 0.2), False)
    return sc^


def run(mut sc: SCENE, n: Int):
    for _ in range(n):
        sc.step_soft(DT, G)


def steps_to_sleep(mut sc: SCENE, most: Int) -> Int:
    for k in range(most):
        var all = True
        for s in range(len(sc.softs)):
            all = all and sc.softs[s].asleep
        for i in range(len(sc.bset.bodies)):
            all = all and (not sc.bset.is_dynamic(i) or sc.bset.sleeping[i])
        if all:
            return k
        sc.step_soft(DT, G)
    return -1


def same(a: SCENE, b: SCENE) -> Bool:
    for s in range(len(a.softs)):
        if a.softs[s].asleep != b.softs[s].asleep:
            return False
        for i in range(len(a.softs[s].pts)):
            for k in range(3):
                if a.softs[s].pts[i].x[k] != b.softs[s].pts[i].x[k] or a.softs[s].pts[i].v[k] != b.softs[s].pts[i].v[k]:
                    return False
    for i in range(len(a.bset.bodies)):
        for k in range(3):
            if a.bset.bodies[i].pos[k] != b.bset.bodies[i].pos[k] or a.bset.bodies[i].vel[k] != b.bset.bodies[i].vel[k]:
                return False
        if a.bset.sleeping[i] != b.bset.sleeping[i]:
            return False
    return True


def sleeps(mut s: Suite) raises:
    var a = floor()
    _ = a.add_soft(cube())
    var t = steps_to_sleep(a, 600)
    s.check(t > 30, "a cube alone sleeps")
    var at = a.softs[0].pts[63].x
    run(a, 60)
    s.check(a.softs[0].asleep and length(a.softs[0].pts[63].x - at) == 0 and length(a.softs[0].pts[63].v) == 0, "and stands exactly still")
    var b = loaded()
    t = steps_to_sleep(b, 1200)
    s.check(t > 30, "a box on a cube: both sleep")
    s.check(length(b.bset.bodies[1].vel) == 0 and b.bset.bodies[1].pos[1] > 0.8, "the box lies on it with velocity 0")
    var c = floor()
    _ = c.add_soft(cube())
    c.softs[0].mu = 0.6
    for k in range(2):
        _ = c.add(QuatBody6.at_rest(v(0, 0.82 + 0.21 * Real(k), 0), Inertia3.box(1, 0.25, 0.1, 0.25)), v(0.25, 0.1, 0.25), False)
    s.check(steps_to_sleep(c, 1800) > 30, "two slabs on a cube, as heavy as it is, sleep")
    s.check(c.bset.bodies[2].pos[1] > 0.95, "standing")
    var d = floor()
    _ = d.add_soft(cube(-0.8))
    _ = d.add_soft(cube(0.8))
    _ = d.add(QuatBody6.at_rest(v(0, 0.72, 0), Inertia3.box(1, 1.2, 0.05, 0.2)), v(1.2, 0.05, 0.2), False)
    s.check(steps_to_sleep(d, 1800) > 30, "two cubes under one plank sleep")
    d.softs[0].pts[0].v = v(0, 3, 0)
    run(d, 1)
    s.check(not d.softs[0].asleep and not d.softs[1].asleep and not d.bset.sleeping[1], "a push on one cube wakes the plank and the other cube")
    var e = floor()
    _ = e.add_soft(cube())
    e.set_soft_period(0, 4, 1)
    s.check(steps_to_sleep(e, 1200) > 30, "a cube that runs every 4th step sleeps")


def not_yet(mut s: Suite) raises:
    var a = SCENE()
    var sheet = SoftBody.box_lattice(v(0, 0, 0), v(0.5, 0.05, 0.3), 4, 1, 1e-5)
    for i in range(len(sheet.pts)):
        if sheet.pts[i].x[0] < -0.45:
            sheet.pts[i].w = 0
    _ = a.add_soft(sheet^)
    var early = False
    for _ in range(600):
        var was = a.softs[0].pts[3].x
        a.step_soft(DT, G)
        var far = length(a.softs[0].pts[3].x - was)
        early = early or (a.softs[0].asleep and far > 0.0005)
    s.check(not early, "a lattice held at one side does not sleep while it swings")
    # a box pulled along the top, some cm/s
    var b = loaded()
    run(b, 300)
    var slept = False
    var x0 = b.bset.bodies[1].pos[0]
    for _ in range(120):
        var u = b.bset.bodies[1].vel
        b.bset.bodies[1].vel = v(0.1, u[1], u[2])
        b.bset.sleeping[1] = False
        b.step_soft(DT, G)
        slept = slept or b.softs[0].asleep
    var far = b.bset.bodies[1].pos[0] - x0
    s.check(not slept and far > 0.04 and b.bset.bodies[1].pos[1] > 0.8, "a box kept sliding at some cm/s keeps the cube awake")
    var c = floor()
    _ = c.add_soft(cube())
    var id = c.add(body(v(0, 0.9, 0)), v(0.2, 0.2, 0.2), False)
    c.set_can_sleep(id, False)
    s.check(steps_to_sleep(c, 900) < 0 and not c.softs[0].asleep, "with a body that may not sleep on it a cube does not")


def wakes(mut s: Suite) raises:
    var a = loaded()
    var t = steps_to_sleep(a, 1200)
    var ball = a.add_sphere(body(v(4, 0.35, 0)), 0.1, False)
    a.set_velocity(ball, v(15, 0, 0), v(0, 0, 0))
    run(a, 60)
    s.check(t > 0 and a.softs[0].asleep and a.bset.sleeping[1], "a ball that flies away wakes nothing")
    a.remove_body(ball)
    ball = a.add_sphere(body(v(-4, 0.35, 0)), 0.1, False)
    a.set_velocity(ball, v(15, 1, 0), v(0, 0, 0))
    var stopped = True
    for _ in range(40):
        a.step_soft(DT, G)
        stopped = stopped and a.bset.bodies[ball.index()].pos[0] < 0.3
    s.check(stopped and not a.softs[0].asleep and not a.bset.sleeping[1], "a ball at 15 m/s wakes the cube and the box and does not pass")
    a.remove_body(ball)
    s.check(steps_to_sleep(a, 1800) > 0, "and they come to rest again")
    var names: Array[String, 7] = [
        "a particle moved from outside", "a particle given a speed", "the floor removed", "the floor teleported down",
        "the box on it pushed", "the box on it removed", "wake_soft",
    ]
    for k in range(7):
        var b = loaded()
        _ = steps_to_sleep(b, 1200)
        var was = b.softs[0].asleep
        var top = b.softs[0].top_y()
        if k == 0:
            b.softs[0].pts[63].x += v(0, 0.05, 0)
        elif k == 1:
            b.softs[0].pts[63].v = v(0, 1, 0)
        elif k == 2:
            b.remove_body(b.bset.id_of(0))
        elif k == 3:
            b.teleport(b.bset.id_of(0), Pose6(v(0, -3, 0), Quat.identity()))
        elif k == 4:
            b.wake(b.bset.id_of(1))
            b.set_velocity(b.bset.id_of(1), v(0, 2, 0), v(0, 0, 0))
        elif k == 5:
            b.remove_body(b.bset.id_of(1))
        else:
            b.wake_soft(0)
        b.step_soft(DT, G)
        s.check(was and not b.softs[0].asleep, names[k] + " wakes the cube")
        if k == 2 or k == 3:
            run(b, 30)
            s.check(b.softs[0].top_y() < top - 0.5 and b.bset.bodies[1].pos[1] < 0.4, "cube and box fall")
        else:
            s.check(steps_to_sleep(b, 1800) > 0, "and it sleeps again")
    # a field dug away below, a platform that starts below
    var c = SCENE()
    var h = List[Real](length=21 * 21, fill=0)
    var f = c.add_heightfield(body(v(0, 0, 0)), h, 21, 21, 0.5, -5, -5)
    _ = c.add_soft(cube())
    s.check(steps_to_sleep(c, 1200) > 0, "a cube on a heightfield sleeps")
    _ = c.deform_heightfield(f, 4, 4, 0.8, -1)
    run(c, 1)
    s.check(c.softs[0].asleep, "a hole elsewhere leaves it asleep")
    _ = c.deform_heightfield(f, 0, 0, 2, -1)
    run(c, 60)
    s.check(not c.softs[0].asleep and c.softs[0].bottom_y() < -0.3, "a hole below it: it falls in")
    var p = SCENE()
    var lift = p.add(body(v(0, -0.5, 0)), v(3, 0.5, 3), False)
    p.set_kinematic(lift)
    _ = p.add_soft(cube())
    s.check(steps_to_sleep(p, 1200) > 0, "a cube on a platform that stands sleeps")
    p.set_velocity(lift, v(0, 0.5, 0), v(0, 0, 0))
    run(p, 120)
    s.check(not p.softs[0].asleep and abs(p.softs[0].bottom_y() - p.bset.bodies[0].pos[1] - 0.5) < 0.08, "the platform starts: it rides along")


def saved(mut s: Suite) raises:
    for k in range(3):
        var a = loaded()
        if k == 0:
            run(a, 100)
        else:
            var t = steps_to_sleep(a, 1200)
            if k == 1:
                a = loaded()
                run(a, t - 15)
        var b = scene_from_bytes(scene_to_bytes(a))
        var ok = same(a, b)
        for _ in range(200):
            run(a, 1)
            run(b, 1)
            ok = ok and same(a, b)
        s.check(ok, ["saved while it settles", "saved 15 steps before it sleeps", "saved asleep"][k] + ": the loaded scene goes on the same")
        var ball = v(-0.12, 1.4, 0.13)
        _ = a.add_sphere(body(ball), 0.03, False)
        _ = b.add_sphere(body(ball), 0.03, False)
        run(a, 120)
        run(b, 120)
        s.check(same(a, b), "and so it does with a small ball dropped on it")


def main() raises:
    var s = Suite("soft bodies sleep")
    sleeps(s)
    not_yet(s)
    wakes(s)
    saved(s)
    s.finish()
