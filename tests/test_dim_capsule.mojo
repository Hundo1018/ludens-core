# tier: integration
"""Capsules in `World[3]` (ROADMAP 17.107 step 3).

  1. Mass and inertia against `Inertia3.capsule`.
  2. Contacts of 20,000 random pairs (capsule against capsule, box, sphere)
     against GJK: a hit exactly when the gap is below the speculative
     distance, the deepest point has the pair's gap; where the axis itself is
     inside the other, moving it out by the depth parts the two.
  3. Two points where a capsule lies on a face, along an edge and on a
     parallel capsule; one where it stands or crosses.
  4. At rest: flat, on its end between walls, across a gap, on a log; a pile
     of logs and a crib of crossed logs stand for 10 s, then sleep.
  5. Rolling down a slope: a = g sin / (1 + I / (m r^2)).
  6. Shot at a 5 cm wall at 100 .. 600 m/s, along, across and turning: none
     gets through. Two capsules shot at each other do not pass.
  7. A chain of 10 capsules on ball joints falls over a step and is
     slower than 5 cm/s after 14 s, with rolling resistance and without.
  8. 1 mm to 100 m, density 1e-3 to 1e4: nothing is lost. Two runs of a heap
     of 60 mixed shapes give one hash.
  9. `MixedWorld` refuses a capsule: it has no shadow or cross-section yet.
"""

from std.math import isfinite, sin, cos, sqrt
from harness.runner import Suite
from geometry.vec import Real, Vec3, dot
from geometry.quat import Quat
from geometry.gjk_distance import support_distance
from geometry.support import SupportBox
from collision.collider_set import ShapeKind
from collision.manifold import ContactManifold
from physics.rigid6 import Inertia3
from physics2d.collide3d import collide3
from physics2d.dim_joint import JointDef
from physics2d.dim_mixed import MixedWorld
from physics2d.dim_world import BodyId, Material, World, shape_mass
from physics2d.motion import Motion
from physics2d.shape3d import Shape3
from scheduler.rng import Pcg32

comptime DT: Real = 1.0 / 60.0
comptime SPEC: Real = 0.02


def about(axis: Vec3, angle: Real) -> Quat:
    return Quat.from_axis_angle(axis, angle)


comptime X = Vec3(1, 0, 0, 0)
comptime Z = Vec3(0, 0, 1, 0)
comptime QUARTER: Real = 1.5707964


def gap(a: Shape3, b: Shape3) -> Real:
    """Real gap; every shape here is a box (maybe a line or a point) grown by a radius."""
    var ra = Real(0) if a.kind == ShapeKind.box else a.r
    var rb = Real(0) if b.kind == ShapeKind.box else b.r
    var ha = Vec3(0, 0, 0, 0) if a.kind == ShapeKind.sphere else a.h
    var hb = Vec3(0, 0, 0, 0) if b.kind == ShapeKind.sphere else b.h
    return support_distance(SupportBox(a.c, a.a0, a.a1, a.a2, ha), ra, SupportBox(b.c, b.a0, b.a1, b.a2, hb), rb).dist


def deepest(m: ContactManifold[3]) -> Real:
    var d: Real = -1e30
    for k in range(m.count):
        d = max(d, m.depths[k])
    return d


def mass(mut s: Suite):
    var worst: Real = 0
    for r in [Real(0.01), Real(0.3), Real(5)]:
        for hl in [Real(0), Real(0.02), Real(0.7), Real(40)]:
            var m = shape_mass[3](Shape3.capsule(r, hl), 700)
            var want = Real(700 * 3.14159265) * r * r * (Real(2) * hl + r * Real(4.0 / 3.0))
            var i = Inertia3.capsule(want, r, hl)
            worst = max(worst, abs(m[0] / want - 1))
            var it = Vec3(m[2][0] / i.ix - 1, m[2][1] / i.iy - 1, m[2][2] / i.iz - 1, 0)
            worst = max(worst, max(abs(it[0]), max(abs(it[1]), abs(it[2]))))
    s.check(worst < 1e-4, "mass and inertia of 12 capsules are those of Inertia3.capsule")


def between(mut dice: Pcg32, lo: Real, hi: Real) -> Real:
    return lo + (hi - lo) * dice.next_f32()


def any_shape(mut dice: Pcg32, kind: Int, near: Real) -> Shape3:
    var shape: Shape3
    if kind == 0:
        shape = Shape3.capsule(between(dice, 0.05, 0.5), between(dice, 0, 1.5))
    elif kind == 1:
        shape = Shape3.box(between(dice, 0.05, 1), between(dice, 0.05, 1), between(dice, 0.05, 1))
    else:
        shape = Shape3.sphere(between(dice, 0.05, 0.6))
    var at = Vec3(between(dice, -near, near), between(dice, -near, near), between(dice, -near, near), 0)
    var ax = Vec3(between(dice, -1, 1), between(dice, -1, 1), between(dice, -1, 1) + 1e-3, 0)
    var turn = Quat.identity() if between(dice, 0, 1) < 0.3 else about(ax * (Real(1) / sqrt(dot(ax, ax))), between(dice, 0, 6.28))
    return shape.placed(at, turn)


def contacts(mut s: Suite):
    var dice = Pcg32.seeded(11)
    var names = ["capsule", "box", "ball"]
    for kind in range(3):
        var wrong_hit = 0
        var wrong_gap = 0
        var stuck = 0
        var loose = 0
        var deep = 0
        for _ in range(20000):
            var a = any_shape(dice, 0, 0)
            var b = any_shape(dice, kind, 1.6)
            var flip = between(dice, 0, 1) < 0.5
            var m = collide3(b, a, SPEC) if flip else collide3(a, b, SPEC)
            var g = gap(a, b)
            if abs(g - SPEC) > 1e-4 and (m.count > 0) != (g < SPEC):
                wrong_hit += 1
                continue
            if m.count == 0:
                continue
            if abs(dot(m.normal, m.normal) - 1) > 1e-4:
                loose += 1
            # from the axis to the other's core
            var core = g + a.r + (Real(0) if kind == 1 else b.r)
            if core > 1e-3:
                if abs(-deepest(m) - g) > 1e-4:
                    wrong_gap += 1
            else:
                deep += 1
                var n = -m.normal if flip else m.normal
                var moved = b
                moved.c = b.c + n * (deepest(m) + 1e-3)
                var after = gap(a, moved)
                if after < -1e-4 or after > 0.05:
                    stuck += 1
        s.check(wrong_hit == 0, String(t"capsule-{names[kind]}: 20,000 pairs hit when nearer than 2 cm ({wrong_hit} do not)"))
        s.check(wrong_gap == 0, String(t"capsule-{names[kind]}: the deepest point has the pair's gap ({wrong_gap} do not)"))
        s.check(loose == 0, String(t"capsule-{names[kind]}: the normal has length 1"))
        s.check(deep > 50 or kind != 1, String(t"capsule-{names[kind]}: some axes are inside the other"))
        s.check(stuck == 0, String(t"capsule-{names[kind]}: the depth parts the deep ones ({stuck} not)"))


def points(mut s: Suite):
    var lies = Shape3.capsule(0.2, 1).placed(Vec3(0, 0.2, 0, 0), about(Z, QUARTER))
    var floor = Shape3.box(5, 1, 5).placed(Vec3(0, -1, 0, 0), Quat.identity())
    s.check(collide3(lies, floor, SPEC).count == 2, "lying on a face: two points")
    var m = collide3(lies, floor, SPEC)
    s.check(abs(m.points[0][0] - m.points[1][0]) > 1.99, "as far apart as its ends")
    s.check(dot(m.normal, Vec3(0, -1, 0, 0)) > 0.9999, "the normal goes down, from it to the floor")
    var narrow = Shape3.box(0.4, 1, 5).placed(Vec3(0.1, -1, 0, 0), Quat.identity())
    m = collide3(lies, narrow, SPEC)
    s.check(m.count == 2 and abs(abs(m.points[0][0] - m.points[1][0]) - 0.8) < 1e-3, "across a narrow box: the box's width")
    var stands = Shape3.capsule(0.2, 1).placed(Vec3(0, 1.2, 0, 0), Quat.identity())
    s.check(collide3(stands, floor, SPEC).count == 1, "standing: one point")
    var other = Shape3.capsule(0.2, 1).placed(Vec3(0.5, 0.6, 0, 0), about(Z, QUARTER))
    m = collide3(lies, other, SPEC)
    s.check(m.count == 2 and abs(abs(m.points[0][0] - m.points[1][0]) - 1.5) < 1e-3, "on a parallel one, half a metre along: two points over the common part")
    var across = Shape3.capsule(0.2, 1).placed(Vec3(0, 0.6, 0, 0), about(X, QUARTER))
    s.check(collide3(lies, across, SPEC).count == 1, "crossed: one point")
    # along the edge of a box, out of both faces
    var edge = Shape3.capsule(0.2, 1).placed(Vec3(5.14, 0.14, 0, 0), about(X, QUARTER))
    m = collide3(edge, floor, SPEC)
    s.check(m.count == 2 and abs(abs(m.points[0][2] - m.points[1][2]) - 2) < 1e-3, "along an edge: two points")
    # a pencil with one end over the rim, tilted a little: the inner end holds too
    var tilt = Shape3.capsule(0.2, 1).placed(Vec3(4.5, 0.2, 0, 0), about(Z, QUARTER - 0.002))
    s.check(collide3(tilt, floor, SPEC).count == 2, "over the rim, tilted by 0.1 degrees: two points")


def ground(mut w: World[3]) raises:
    _ = w.add_body(Shape3.box(50, 1, 50), Vec3(0, -1, 0, 0), Quat.identity(), Motion.static, 1)


def rest(mut s: Suite) raises:
    for r in [Real(0.05), Real(0.25)]:
        var w = World[3](Vec3(0, -10, 0, 0))
        ground(w)
        var log = w.add_body(Shape3.capsule(r, 1), Vec3(0, r + 0.3, 0, 0), about(Z, QUARTER) * about(X, 0.3), Motion.dynamic, 500)
        for _ in range(240):
            w.step(DT)
        s.check(abs(w.c[log.slot][1] - r) < 0.005, String(t"a log of radius {r} rests at its radius"))
        s.check(w.is_sleeping(log), String(t"and sleeps (radius {r})"))
    # over a gap 1.2 m wide
    var w = World[3](Vec3(0, -10, 0, 0))
    for side in [Real(-1), Real(1)]:
        _ = w.add_body(Shape3.box(1, 0.5, 1), Vec3(side * 1.6, -0.5, 0, 0), Quat.identity(), Motion.static, 1)
    var log = w.add_body(Shape3.capsule(0.1, 1), Vec3(0.1, 0.15, 0, 0), about(Z, QUARTER), Motion.dynamic, 500)
    # stands in a shaft
    for k in range(4):
        var at = Vec3(10, 1, 0, 0)
        at[0 if k < 2 else 2] += Real(0.31) if k % 2 == 0 else Real(-0.31)
        _ = w.add_body(Shape3.box(Real(0.1) if k < 2 else Real(0.5), 1, Real(0.5) if k < 2 else Real(0.1)), at, Quat.identity(), Motion.static, 1)
    _ = w.add_body(Shape3.box(2, 0.5, 2), Vec3(10, -0.5, 0, 0), Quat.identity(), Motion.static, 1)
    var up = w.add_body(Shape3.capsule(0.2, 0.8), Vec3(10, 1.1, 0, 0), Quat.identity(), Motion.dynamic, 500)
    for _ in range(300):
        w.step(DT)
    s.check(abs(w.c[log.slot][1] - 0.1) < 0.005, "a log over a gap is held by both sides")
    s.check(abs(w.c[up.slot][1] - 1) < 0.01, "one that stands in a shaft stays up")


def piles(mut s: Suite) raises:
    # 4 + 3 + 2 + 1 logs between two posts
    var w = World[3](Vec3(0, -10, 0, 0))
    ground(w)
    var r: Real = 0.2
    for side in [Real(-1), Real(1)]:
        _ = w.add_body(Shape3.box(0.1, 1, 1.5), Vec3(side * (4 * r + 0.1), 1, 0, 0), Quat.identity(), Motion.static, 1)
    var logs = List[BodyId]()
    var start = List[Vec3]()
    for row in range(4):
        for k in range(4 - row):
            var at = Vec3((Real(k) * 2 - Real(3 - row)) * r, r + Real(row) * r * 1.7320508, 0, 0)
            logs.append(w.add_body(Shape3.capsule(r, 1), at, about(X, QUARTER), Motion.dynamic, 500))
            start.append(at)
    for _ in range(600):
        w.step(DT)
    var far: Real = 0
    for k in range(len(logs)):
        var d = w.c[logs[k].slot] - start[k]
        far = max(far, sqrt(dot(d, d)))
    s.check(far < 0.02, String(t"a pile of 10 logs stands for 10 s (moved {far} m)"))
    s.check(w.awake_count() == 0, "and sleeps")
    # 8 layers of two logs, each layer across the last
    var c = World[3](Vec3(0, -10, 0, 0))
    ground(c)
    logs.clear()
    start.clear()
    for row in range(8):
        for side in [Real(-1), Real(1)]:
            var at = Vec3(side * 0.6 if row % 2 == 0 else Real(0), 0.1 + Real(row) * 0.2, Real(0) if row % 2 == 0 else side * 0.6, 0)
            logs.append(c.add_body(Shape3.capsule(0.1, 0.8), at, about(X, QUARTER) if row % 2 == 0 else about(Z, QUARTER), Motion.dynamic, 500))
            start.append(at)
    for _ in range(600):
        c.step(DT)
    far = 0
    for k in range(len(logs)):
        var d = c.c[logs[k].slot] - start[k]
        far = max(far, sqrt(dot(d, d)))
    s.check(far < 0.02, String(t"a crib of 8 crossed layers stands for 10 s (moved {far} m)"))
    s.check(c.awake_count() == 0, "and sleeps")


def slope(mut s: Suite) raises:
    var angle: Real = 0.2
    var w = World[3](Vec3(10 * sin(angle), -10 * cos(angle), 0, 0))
    _ = w.add_body(Shape3.box(200, 1, 50), Vec3(0, -1, 0, 0), Quat.identity(), Motion.static, 1)
    var r: Real = 0.25
    var shape = Shape3.capsule(r, 0.5)
    var log = w.add_body(shape, Vec3(0, r, 0, 0), about(X, QUARTER), Motion.dynamic, 500)
    for _ in range(30):
        w.step(DT)
    var v0 = w.v[log.slot][0]
    for _ in range(120):
        w.step(DT)
    var m = shape_mass[3](shape, 500)
    var want = 10 * sin(angle) / (1 + m[2][1] / (m[0] * r * r))
    var got = (w.v[log.slot][0] - v0) / 2
    s.check(abs(got / want - 1) < 0.02, String(t"it rolls down a slope at {got} m/s^2 (formula {want})"))
    s.check(abs(w.v[log.slot][2]) < 0.05, "and straight")


def shots(mut s: Suite) raises:
    var through = 0
    var n = 0
    for speed in [Real(100), Real(250), Real(600)]:
        for pose in range(4):
            for spin in [Real(0), Real(40)]:
                var w = World[3](Vec3(0, 0, 0, 0))
                _ = w.add_body(Shape3.box(0.025, 20, 20), Vec3(0.025, 0, 0, 0), Quat.identity(), Motion.static, 1)
                var q = Quat.identity() if pose == 0 else about(Z, QUARTER if pose == 1 else Real(pose) * 0.35)
                var b = w.add_body(Shape3.capsule(0.05, 0.4), Vec3(-7.3, 0.4, 0, 0), q, Motion.dynamic, 500)
                w.set_velocity(b, Vec3(speed, 0, 0, 0), Vec3(0, 3, spin, 0))
                for _ in range(60):
                    w.step(DT)
                    if not (w.c[b.slot][0] < 0.025):
                        through += 1
                        break
                n += 1
    s.check(through == 0, String(t"{n} shots at a 5 cm wall: {through} get through"))


def chain(mut s: Suite, rolling: Real) raises:
    var w = World[3](Vec3(0, -10, 0, 0))
    ground(w)
    _ = w.add_body(Shape3.box(0.5, 0.25, 2), Vec3(1.5, 0.25, 0, 0), Quat.identity(), Motion.static, 1)
    var links = List[BodyId]()
    for k in range(10):
        links.append(w.add_body(Shape3.capsule(0.08, 0.17), Vec3(Real(k) * 0.35, 2, 0.02 * Real(k % 2), 0), about(Z, QUARTER), Motion.dynamic, 500))
        w.set_material(links[k], Material(rolling=rolling))
        if k > 0:
            _ = w.add_joint(links[k - 1], links[k], JointDef[3].ball(Vec3(Real(k) * 0.35 - 0.175, 2, 0.01, 0)))
    var ok = True
    var fast: Real = 0
    for t in range(900):
        w.step(DT)
        for k in range(10):
            var i = links[k].slot
            ok = ok and isfinite(w.c[i][1]) and w.c[i][1] > 0.05
            if t >= 840:
                fast = max(fast, sqrt(dot(w.v[i], w.v[i])))
    s.check(ok, String(t"a chain of 10 (rolling {rolling}) never sinks into the floor"))
    s.check(fast < 0.05, String(t"and after 14 s no link is faster than 5 cm/s (rolling {rolling})"))


def heap(seed: Int) raises -> UInt64:
    var w = World[3](Vec3(0, -10, 0, 0))
    ground(w)
    var dice = Pcg32.seeded(UInt64(seed))
    for k in range(60):
        var shape = any_shape(dice, k % 3, 0)
        var q = about(Z, between(dice, 0, 3))
        shape = Shape3.capsule(shape.r, shape.h[1]) if k % 3 == 0 else (Shape3.box(shape.h[0], shape.h[1], shape.h[2]) if k % 3 == 1 else Shape3.sphere(shape.r))
        _ = w.add_body(shape, Vec3(between(dice, -1, 1), 1 + Real(k) * 0.7, between(dice, -1, 1), 0), q, Motion.dynamic, 500)
    for _ in range(400):
        w.step(DT)
    for k in range(1, 61):
        if not isfinite(w.c[k][1]) or w.c[k][1] < 0:
            raise Error("a body sank")
    return w.hash()


def extremes(mut s: Suite) raises:
    var bad = 0
    for r in [Real(0.001), Real(0.05), Real(10)]:
        for ratio in [Real(0), Real(0.01), Real(1), Real(10)]:
            for density in [Real(1e-3), Real(1e4)]:
                var w = World[3](Vec3(0, -10, 0, 0))
                _ = w.add_body(Shape3.box(500, 1, 500), Vec3(0, -1, 0, 0), Quat.identity(), Motion.static, 1)
                var b = w.add_body(Shape3.capsule(r, r * ratio), Vec3(0, r * (1 + ratio) + 0.01, 0, 0), about(Z, 0.4), Motion.dynamic, density)
                for _ in range(180):
                    w.step(DT)
                var y = w.c[b.slot][1]
                if not isfinite(y) or y < r - max(Real(0.005), r * 0.02) or y > r * (1 + ratio) + 0.03:
                    bad += 1
    s.check(bad == 0, String(t"1 mm to 100 m, 1e-3 to 1e4 kg/m^3: {bad} of 24 are lost"))
    s.check(heap(5) == heap(5), "a heap of 60 mixed shapes: two runs, one hash")


def mixed(mut s: Suite) raises:
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    var refused = False
    try:
        _ = w.add_3d(Shape3.capsule(0.2, 0.5), Vec3(0, 0, 3, 0), Quat.identity(), Motion.dynamic)
    except:
        refused = True
    s.check(refused, "MixedWorld refuses a capsule for now")


def main() raises:
    var s = Suite("dim_capsule")
    mass(s)
    contacts(s)
    points(s)
    rest(s)
    piles(s)
    slope(s)
    shots(s)
    chain(s, 0)
    chain(s, 0.002)
    extremes(s)
    mixed(s)
    s.finish()
