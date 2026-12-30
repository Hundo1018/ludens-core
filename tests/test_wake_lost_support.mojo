# tier: integration
"""What sleeps on a thing wakes when the thing goes away (#439).

A box that slept on a platform stayed in the air when the platform was removed, teleported or made something that does
not collide: nothing woke it. Each change runs under a static and under a sleeping dynamic support, below one box, a
stack of ten (the whole island has to wake) and a hull on a triangle mesh; a second pile that touches none of it has
to sleep on. A caller that unloads a part of the world asks for no waking. A change that changes nothing wakes nobody.
"""
from harness.runner import Suite
from geometry.vec import Real, Vec3
from geometry.quat import Quat
from physics.body_set import BodyId
from physics.joints6 import Joint6
from physics.rigid6 import Inertia3, Pose6, QuatBody6
from physics.solver6 import ContactScene6

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)


def _box(mut sc: ContactScene6[QuatBody6], p: Vec3, h: Vec3, fixed: Bool) raises -> BodyId:
    return sc.add(QuatBody6.at_rest(p, Inertia3.box(1, h[0], h[1], h[2])), h, fixed)


def _asleep(sc: ContactScene6[QuatBody6], id: BodyId) -> Bool:
    return sc.bset.sleeping[id.index()]


struct Pile(Movable):
    var sc: ContactScene6[QuatBody6]
    var support: BodyId
    var on_it: List[BodyId]
    var apart: List[BodyId]

    def __init__(out self, fixed: Bool, high: Int, mesh: Bool) raises:
        self.sc = ContactScene6[QuatBody6]()
        self.on_it = List[BodyId]()
        self.apart = List[BodyId]()
        var cube = Vec3(0.25, 0.25, 0.25, 0)
        _ = _box(self.sc, Vec3(0, -10.5, 0, 0), Vec3(50, 0.5, 50, 0), True)
        if mesh:
            var v: List[Real] = [-2, 0, -2, 2, 0, -2, 2, 0, 2, -2, 0, 2]
            var t: List[Int] = [0, 2, 1, 0, 3, 2]
            self.support = self.sc.add_trimesh(QuatBody6.at_rest(Vec3(0, 0, 0, 0), Inertia3.box(1, 1, 1, 1)), v, t)
        else:
            if not fixed:
                _ = _box(self.sc, Vec3(0, -5, 0, 0), Vec3(2, 4.5, 2, 0), True)
            self.support = _box(self.sc, Vec3(0, -0.25, 0, 0), Vec3(1, 0.25, 1, 0), fixed)
        for k in range(high):
            self.on_it.append(_box(self.sc, Vec3(0, 0.25 + 0.5 * Real(k), 0, 0), cube, False))
        _ = _box(self.sc, Vec3(10, -0.25, 0, 0), Vec3(1, 0.25, 1, 0), True)
        for k in range(3):
            self.apart.append(_box(self.sc, Vec3(10, 0.25 + 0.5 * Real(k), 0, 0), cube, False))
        for _ in range(400):
            self.sc.step_soft(DT, G)

    def sleeps(self) -> Bool:
        var out = True
        for id in self.on_it:
            out = out and _asleep(self.sc, id)
        return out and self.others_sleep()

    def others_sleep(self) -> Bool:
        var out = True
        for id in self.apart:
            out = out and _asleep(self.sc, id)
        return out

    def any_asleep(self) -> Bool:
        for id in self.on_it:
            if _asleep(self.sc, id):
                return True
        return False


def _change(mut p: Pile, how: Int) raises:
    var i = p.support.index()
    if how == 0:
        p.sc.remove_body(p.support)
    elif how == 1:
        p.sc.teleport(p.support, Pose6(Vec3(-20, -0.25, 0, 0), Quat.identity()))
    elif how == 2:
        p.sc.teleport_many([p.support], [Pose6(Vec3(-20, -0.25, 0, 0), Quat.identity())])
    elif how == 3:
        p.sc.set_filter(i, 1, 0)
    else:
        p.sc.set_sensor(i, True)


def falls(mut s: Suite) raises:
    var names: List[String] = ["removed", "teleported", "teleported in a batch", "filtered out", "made a sensor"]
    for shape in range(4):
        var on: List[String] = ["a box on a static one", "ten boxes on a static one", "a box on a sleeping one", "a box on a mesh"]
        for how in range(5):
            if shape == 3 and (how == 1 or how == 2):
                continue  # a static mesh does not move with its body
            var p = Pile(shape != 2, 10 if shape == 1 else 1, shape == 3)
            var name = on[shape] + ", " + names[how]
            var before = p.sc.pose(p.on_it[0]).pos[1]
            var slept = p.sleeps()
            _change(p, how)
            var woke = not p.any_asleep()
            for _ in range(90):
                p.sc.step_soft(DT, G)
            var fell = before - p.sc.pose(p.on_it[0]).pos[1]
            s.check(slept and woke, name + ": all of it slept, and wakes")
            s.check(fell > 0.4, name + ": and falls")
            s.check(p.others_sleep(), name + ": the pile next to it sleeps on")


def stays(mut s: Suite) raises:
    var p = Pile(True, 3, False)
    p.sc.remove_body(p.support, wake_touching=False)
    s.check(p.sleeps(), "unloaded without waking: the pile sleeps on")
    var q = Pile(True, 3, False)
    var i = q.support.index()
    q.sc.set_filter(i, q.sc.colliders.category[i], q.sc.colliders.mask[i])
    q.sc.set_sensor(i, False)
    s.check(q.sleeps(), "the filter and the sensor flag it had already: nobody wakes")


def hangs(mut s: Suite) raises:
    var sc = ContactScene6[QuatBody6]()
    var hook = _box(sc, Vec3(0, 5, 0, 0), Vec3(0.1, 0.1, 0.1, 0), True)
    var load = _box(sc, Vec3(0, 4, 0, 0), Vec3(0.25, 0.25, 0.25, 0), False)
    var j = sc.add_joint(Joint6.ball(hook.index(), load.index(), Vec3(0, 0, 0, 0), Vec3(0, 1, 0, 0)))
    for _ in range(400):
        sc.step_soft(DT, G)
    var slept = _asleep(sc, load)
    sc.remove_joint(j)
    for _ in range(60):
        sc.step_soft(DT, G)
    s.check(slept and sc.pose(load).pos[1] < 1, "a body that slept on a joint falls when the joint is removed")


def main() raises:
    var s = Suite("wake_lost_support")
    falls(s)
    stays(s)
    hangs(s)
    s.finish()
