# tier: integration
"""When a force acts within a step of `World[D]`, `World2` and `MixedWorld`
(#434): whole, before the first substep. Gravity is spread over the substeps.

  1. A spring made with `add_force` or `add_torque` from where the body is
     keeps its amplitude. Spread over 4 substeps, one of 2 Hz grew 127 times
     in 10 s.
  2. A force that cancels gravity: the body rises by g dt (1 - 1/substeps) / 2
     a second. With gravity scale 0 it stays where it is.
  3. A force that pushes a box against a wall or along a floor does what the
     same force did when it was spread.
"""

from std.math import pi
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3
from geometry.quat import Quat
from physics2d.shape2d import Poly2, Rot2
from physics2d.dim_world import Shape3, World
from physics2d.dim_mixed import MixedWorld
from physics2d.motion import Motion
from physics2d.world2d import World2

comptime DT: Real = 1.0 / 60


def spring3(hz: Real, substeps: Int, ticks: Int) raises -> Tuple[Real, Real]:
    """The amplitude of a spring along x and of one about z in the last second;
    both began with 1 m and 0.1 rad."""
    var w = World[3](Vec3(0, 0, 0, 0))
    w.substeps = substeps
    var half = Real(0.05)
    var b = w.add_body(Shape3.box(0.5, 0.5, 0.5), Vec3(1, 0, 0, 0), Quat.from_axis_angle(Vec3(0, 0, 1, 0), 2 * half), Motion.dynamic, 1)
    var i = b.slot
    var k = (2 * pi * hz) ** 2
    var m = 1 / w.inv_m[i]
    var turn = m / 6  # a cube of side 1
    var far: Real = 0
    var round: Real = 0
    for t in range(ticks):
        var a = 2 * w.q[i].z
        w.add_force(b, Vec3(-k * m * w.c[i][0], 0, 0, 0))
        w.add_torque(b, Vec3(0, 0, -k * turn * a, 0))
        w.step(DT)
        if t >= ticks - 60:
            far = max(far, abs(w.c[i][0]))
            round = max(round, abs(2 * w.q[i].z))
    return (far, round * 10)


def spring2(hz: Real, substeps: Int, ticks: Int) raises -> Tuple[Real, Real]:
    """The same in `World[2]`, and in `World2`, which has to agree bit for bit."""
    var w = World[2](Vec2(0, 0))
    var u = World2(Vec2(0, 0))
    w.substeps = substeps
    u.substeps = substeps
    var b = w.add_body(Poly2.box(0.5, 0.5), Vec2(1, 0), Rot2.identity(), Motion.dynamic, 1)
    var c = u.add_body(Poly2.box(0.5, 0.5), Vec2(1, 0), Rot2.identity(), Motion.dynamic, 1)
    var k = (2 * pi * hz) ** 2 / w.inv_m[b.slot]
    var far: Real = 0
    var apart: Real = 0
    for t in range(ticks):
        w.add_force(b, Vec2(-k * w.c[b.slot][0], 0))
        u.add_force(c, Vec2(-k * u.position(c)[0], 0))
        w.step(DT)
        u.step(DT)
        apart = max(apart, abs(w.c[b.slot][0] - u.position(c)[0]))
        if t >= ticks - 60:
            far = max(far, abs(w.c[b.slot][0]))
    return (far, apart)


def main() raises:
    var s = Suite("dim_force_once")
    for substeps in [1, 2, 4, 8]:
        for hz in [Real(1), Real(2), Real(4)]:
            var tag = String(hz) + " Hz, " + String(substeps) + " substeps, 60 s: "
            var a = spring3(hz, substeps, 3600)
            s.check(abs(a[0] - 1) < 0.05, "3D, a force spring of " + tag + "amplitude 1 m, then " + String(a[0]))
            s.check(abs(a[1] - 1) < 0.05, "3D, a torque spring of " + tag + "amplitude 0.1 rad, then " + String(a[1] / 10))
            var b = spring2(hz, substeps, 3600)
            s.check(abs(b[0] - 1) < 0.05 and b[1] == 0, "2D, a force spring of " + tag + "amplitude 1 m, then " + String(b[0]) + ", World2 " + String(b[1]) + " m from it")

    # both worlds of a mixed one
    var m = MixedWorld(Vec3(0, 0, 0, 0))
    var e3 = m.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(1, 0, 5, 0), Quat.identity(), Motion.dynamic, 1)
    var e2 = m.add_2d(Poly2.box(0.5, 0.5), Vec2(1, 0), Rot2.identity(), Motion.dynamic, 1)
    var k = Real(4 * pi) ** 2
    var most3: Real = 0
    var most2: Real = 0
    for t in range(3600):
        var b3 = m.body(e3)
        var b2 = m.body(e2)
        m.w3.force[b3.slot] = Vec3(-k * m.position3(e3)[0] / m.w3.inv_m[b3.slot], 0, 0, 0)
        m.w2s[0].force[b2.slot] = Vec2(-k * m.w2s[0].c[b2.slot][0] / m.w2s[0].inv_m[b2.slot], 0)
        m.step(DT)
        if t >= 3540:
            most3 = max(most3, abs(m.position3(e3)[0]))
            most2 = max(most2, abs(m.w2s[0].c[b2.slot][0]))
    s.check(abs(most3 - 1) < 0.05 and abs(most2 - 1) < 0.05, "mixed world, 2 Hz, 60 s: amplitude 1 m, then " + String(most3) + " in 3D and " + String(most2) + " in 2D")

    for substeps in [1, 2, 4, 8]:
        var w = World[3](Vec3(0, -10, 0, 0))
        w.substeps = substeps
        var held = w.add_body(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 5, 0, 0), Quat.identity(), Motion.dynamic, 1)
        var free = w.add_body(Shape3.box(0.5, 0.5, 0.5), Vec3(5, 5, 0, 0), Quat.identity(), Motion.dynamic, 1)
        w.gravity_scale[free.slot] = 0
        for _ in range(600):
            w.add_force(held, Vec3(0, 10 / w.inv_m[held.slot], 0, 0))
            w.step(DT)
        var rise = 10 * DT * (1 - 1 / Real(substeps)) / 2 * 10
        s.check(abs(w.c[held.slot][1] - 5 - rise) < 5e-3, "a force against gravity, " + String(substeps) + " substeps, 10 s: up " + String(w.c[held.slot][1] - 5) + " m, by the formula " + String(rise))
        s.check(w.c[free.slot][1] == 5, "gravity scale 0: exactly where it was")

    # 3. 4 m/s2 along a floor with friction 0.2 (2 m/s2): x = t2 after 2 s; and 100 m/s2 against a wall
    var f = World[3](Vec3(0, -10, 0, 0))
    _ = f.add_body(Shape3.box(50, 0.5, 5), Vec3(0, -0.5, 0, 0), Quat.identity(), Motion.static, 1)
    _ = f.add_body(Shape3.box(0.5, 5, 5), Vec3(-3, 5, 0, 0), Quat.identity(), Motion.static, 1)
    var slides = f.add_body(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 0.5, -3, 0), Quat.identity(), Motion.dynamic, 1)
    var pressed = f.add_body(Shape3.box(0.5, 0.5, 0.5), Vec3(-2, 0.5, 3, 0), Quat.identity(), Motion.dynamic, 1)
    for i in range(len(f.friction)):
        f.friction[i] = 0.2
    var deep: Real = 0
    var off: Real = 0
    for _ in range(120):
        f.add_force(slides, Vec3(4 / f.inv_m[slides.slot], 0, 0, 0))
        f.add_force(pressed, Vec3(-100 / f.inv_m[pressed.slot], 0, 0, 0))
        f.step(DT)
        deep = max(deep, -2 - f.c[pressed.slot][0])
        off = max(off, f.c[pressed.slot][0] + 2)
    s.check(abs(f.c[slides.slot][0] - 4) < 0.1, "a push of twice the friction for 2 s: 4 m by the formula, " + String(f.c[slides.slot][0]))
    s.check(deep < 0.01 and off < 0.001, "10 g against a wall: " + String(deep) + " m into it, " + String(off) + " m off it")
    s.finish()
