# tier: integration
"""Round bodies that turn fast (`World[D]`, `MixedWorld`; issue #336).

The place where a ball touches the floor does not go round with the ball. The
solver used to turn it with the body when it measured the gap inside a tick, so
a small ball that friction had set turning by 1 rad a substep or more took the
floor for far away and sank into it, by up to 0.75 of its radius.

  1. Balls, circles and capsules of 0.03 to 0.3 m that hit a floor at a low
     angle at 10 to 400 m/s, from 100 heights each, for 10 ticks: never deeper
     than 5 % of the radius; than 10 % for a capsule that turns at 4000 rad/s
     and more.
  2. The same with a 2D plate that a ball crosses (its section rolls) and with
     one a ball falls on. A ball whose centre is 0.6 radius off the plane may
     be 1 cm deep: the contact there starts a tick late, turning or not.
  3. A ball that rolls at 1 m/s keeps its speed and its height.
"""

from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3
from geometry.quat import Quat
from physics2d.shape2d import Poly2, Rot2
from physics2d.dim_world import Material, Shape3, World
from physics2d.dim_mixed import MixedWorld
from physics2d.motion import Motion

comptime DT: Real = 1.0 / 60.0


def deepest3(shape: Shape3, q: Quat, r: Real, v: Real, up: Real, spin: Real) raises -> Real:
    var w = World[3](Vec3(0, 0, 0, 0))
    var floor = w.add_body(Shape3.box(200, 0.25, 200), Vec3(0, -0.25, 0, 0), Quat.identity(), Motion.static)
    var b = w.add_body(shape, Vec3(0, up, 0, 0), q, Motion.dynamic)
    w.set_material(floor, Material(friction=0.6))
    w.set_material(b, Material(friction=0.6))
    w.v[b.slot] = Vec3(v, -v / 10, 0, 0)
    w.w[b.slot] = Vec3(0, 0, -spin, 0)
    var deep: Real = 0
    for _ in range(10):
        w.step(DT)
        deep = max(deep, 1 - w.c[b.slot][1] / r)
    return deep


def deepest2(shape: Poly2, r: Real, v: Real, up: Real, spin: Real) raises -> Real:
    var w = World[2](Vec2(0, 0))
    var floor = w.add_body(Poly2.box(200, 0.25), Vec2(0, -0.25), Rot2.identity(), Motion.static)
    var b = w.add_body(shape, Vec2(0, up), Rot2.identity(), Motion.dynamic)
    w.set_material(floor, Material(friction=0.6))
    w.set_material(b, Material(friction=0.6))
    w.v[b.slot] = Vec2(v, -v / 10)
    w.w[b.slot] = -spin
    var deep: Real = 0
    for _ in range(10):
        w.step(DT)
        deep = max(deep, 1 - w.c[b.slot][1] / r)
    return deep


def deepest_crossing(r: Real, v: Real, up: Real, spin: Real, off: Real) raises -> Real:
    """The ball goes through the plane z = 0, where a 2D box is the floor;
    `off`: how far its centre is from the plane."""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    _ = w.add_2d(Poly2.box(200, 0.25), Vec2(0, -0.25), Rot2.identity(), Motion.static)
    var b = w.add_3d(Shape3.sphere(r), Vec3(0, up, off * r, 0), Quat.identity(), Motion.dynamic)
    var i = w.body(b).slot
    w.w3.v[i] = Vec3(v, -v / 10, 0, 0)
    w.w3.w[i] = Vec3(0, 0, -spin, 0)
    var deep: Real = 0
    for _ in range(10):
        w.step(DT)
        var z = w.w3.c[i][2]
        var cut = r * r - z * z
        if cut > 0:
            deep = max(deep, (cut ** 0.5 - w.w3.c[i][1]) / r)
    return deep


def deepest_on_plate(r: Real, v: Real, up: Real, spin: Real) raises -> Real:
    """The ball falls on a 2D plate along the plane's normal."""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    _ = w.add_2d(Poly2.box(200, 200), Vec2(0, 0), Rot2.identity(), Motion.static)
    var b = w.add_3d(Shape3.sphere(r), Vec3(0, 0, up, 0), Quat.identity(), Motion.dynamic)
    var i = w.body(b).slot
    w.w3.v[i] = Vec3(v, 0, -v / 10, 0)
    w.w3.w[i] = Vec3(0, spin, 0, 0)
    var deep: Real = 0
    for _ in range(10):
        w.step(DT)
        deep = max(deep, 1 - w.w3.c[i][2] / r)
    return deep


def main() raises:
    var s = Suite("dim_round")
    var lying = Quat.from_axis_angle(Vec3(1, 0, 0, 0), 1.5707963)  # a capsule's axis along z: it rolls along x
    for r in [Real(0.03), Real(0.1), Real(0.3)]:
        for v in [Real(10), Real(50), Real(100), Real(400)]:
            for turning in range(2):
                var worst = [Real(0), Real(0), Real(0), Real(0), Real(0), Real(0)]
                for k in range(100):
                    var up = r * (1 + Real(k) * 0.05) + 0.001
                    var spin = Real(turning) * v / r  # as fast as it would roll
                    worst[0] = max(worst[0], deepest3(Shape3.sphere(r), Quat.identity(), r, v, up, spin))
                    worst[1] = max(worst[1], deepest3(Shape3.capsule(r, 2 * r), lying, r, v, up, spin))
                    worst[2] = max(worst[2], deepest2(Poly2.circle(Vec2(0, 0), r), r, v, up, spin))
                    worst[3] = max(worst[3], deepest_crossing(r, v, up, spin, 0))
                    worst[4] = max(worst[4], deepest_crossing(r, v, up, spin, 0.6))
                    worst[5] = max(worst[5], deepest_on_plate(r, v, up, spin))
                var names = ["ball", "lying capsule", "circle", "ball across a plane", "ball 0.6 r off the plane", "ball on a 2D plate"]
                for m in range(6):
                    # a capsule at 4000 rad/s and more precesses by several radians in a substep:
                    # 5 of 200 sink in by 5 to 8.4 % for one tick (1.9 % while it did not precess, #463)
                    var fastest = m == 1 and v == 400 and turning == 1
                    # off the plane the ball first has to come down on the plate's thin edge: up to 1 cm for one tick
                    s.check(
                        worst[m] < (Real(0.1) if fastest else Real(0.05)) or (m == 4 and worst[m] * r < 0.01),
                        String(names[m], " of ", r, " m at ", v, " m/s", ", turning" if turning == 1 else "", ": sinks in by less than ", "10" if fastest else "5", " % (", worst[m], ")"),
                    )

    var w = World[3](Vec3(0, -10, 0, 0))
    _ = w.add_body(Shape3.box(50, 0.5, 50), Vec3(0, -0.5, 0, 0), Quat.identity(), Motion.static)
    var b = w.add_body(Shape3.sphere(0.25), Vec3(0, 0.25, 0, 0), Quat.identity(), Motion.dynamic).slot
    w.v[b] = Vec3(1, 0, 0, 0)
    w.w[b] = Vec3(0, 0, -4, 0)
    for _ in range(600):
        w.step(DT)
    s.check(abs(w.v[b][0] - 1) < 1e-3, String("a ball that rolls at 1 m/s still does after 10 s (", w.v[b][0], ")"))
    s.check(abs(w.c[b][1] - 0.25) < 1e-3, String("and is as high as before (", w.c[b][1], ")"))
    s.finish()
