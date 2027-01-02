# tier: integration
"""Stacks of boxes in the differentiable solver against the production one (ROADMAP 17.84, check 1).

`physics.diffsolver.DiffWorld` runs the contact solve of `ContactScene6` over any scalar. Here with plain numbers, scene
by scene: at every frame every body must be within 1 mm and 0.1 degrees of its production twin. A tumbling scene is
compared until it has touched down on its last corner: after that both are right and differ by rounding that grows."""

from std.math import isfinite, pi, sqrt
from geometry.trig import acos
from harness.runner import Suite
from geometry.vec import Real, Vec3, length, normalize
from geometry.quat import Quat
from geometry.field import BatchReal, RealF
from geometry.field3 import QF, V3
from collision.collider_set import ShapeKind
from physics.diffsolver import DiffWorld
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig

comptime DT: Real = 1.0 / 60


@fieldwise_init
struct Part(Copyable, ImplicitlyCopyable, Movable):
    var kind: ShapeKind
    var half: Vec3  # box half extents; (radius, half length, 0) of a capsule, (radius, 0, 0) of a sphere
    var mass: Real  # 0 = fixed
    var pos: Vec3
    var q: Quat
    var vel: Vec3
    var omega: Vec3
    var bounce: Real  # restitution


def _box(half: Vec3, mass: Real, pos: Vec3, q: Quat = Quat.identity(), vel: Vec3 = Vec3(0, 0, 0, 0), w: Vec3 = Vec3(0, 0, 0, 0), bounce: Real = 0) -> Part:
    return Part(ShapeKind.box, half, mass, pos, q, vel, w, bounce)


def _floor() -> Part:
    return _box(Vec3(20, 0.5, 20, 0), 0, Vec3(0, -0.5, 0, 0))


def _twin(parts: List[Part]) raises -> ContactScene6[QuatBody6]:
    var sc = ContactScene6[QuatBody6]()
    for p in parts:
        var i: Inertia3
        var m = p.mass if p.mass > 0 else Real(1)
        if p.kind == ShapeKind.box:
            i = Inertia3.box(m, p.half[0], p.half[1], p.half[2])
        elif p.kind == ShapeKind.sphere:
            i = Inertia3.sphere(m, p.half[0])
        else:
            i = Inertia3.capsule(m, p.half[0], p.half[1])
        var b = QuatBody6.at_rest(p.pos, i)
        b.q = p.q
        b.vel = p.vel
        b.omega = p.omega
        if p.kind == ShapeKind.box:
            _ = sc.add(b, p.half, p.mass == 0)
        elif p.kind == ShapeKind.sphere:
            _ = sc.add_sphere(b, p.half[0], p.mass == 0)
        else:
            _ = sc.add_capsule(b, p.half[0], p.half[1], p.mass == 0)
        sc.set_restitution(len(sc.bset.bodies) - 1, p.bounce)
    return sc^


def _world(parts: List[Part]) -> DiffWorld[RealF]:
    var w = DiffWorld[RealF]()
    w.iters = 2
    comptime V = V3[RealF]
    for p in parts:
        var i: Int
        if p.kind == ShapeKind.sphere:
            i = w.add_sphere(V.const(p.pos), V.const(p.vel), RealF(p.half[0]), RealF(p.mass))
        elif p.kind == ShapeKind.capsule:
            i = w.add_capsule(V.const(p.pos), V.const(p.vel), RealF(p.half[0]), RealF(p.half[1]), RealF(p.mass))
        elif p.mass == 0:
            i = w.add_fixed_box(V.const(p.pos), QF[RealF].const(p.q), V.const(p.half))
        else:
            i = w.add_box(V.const(p.pos), V.const(p.vel), V.const(p.half), RealF(p.mass))
        w.bodies[i].q = QF[RealF].const(p.q)
        w.bodies[i].omega = V.const(p.omega)
        w.bodies[i].restitution = RealF(p.bounce)
    return w^


def _angle(a: Quat, b: Quat) -> Real:
    """Degrees between two orientations."""
    var d = a.conjugate() * b
    var v = sqrt(d.x * d.x + d.y * d.y + d.z * d.z)
    return 2 * v / max(abs(d.w), Real(1e-6)) * 180 / pi


def _compare(mut s: Suite, name: String, parts: List[Part], frames: Int, mu: Real = 0.5) raises:
    var sc = _twin(parts)
    var w = _world(parts)
    w.mu = RealF(mu)
    var cfg = SolverConfig()
    cfg.default_friction = mu
    cfg.block_hit_speed = 0  # `DiffWorld` solves the points of a blow one by one (#358)
    var far = Real(0)
    var turn = Real(0)
    var ball = Real(0)
    var at = -1
    var most = 0
    for f in range(frames):
        sc.step(DT, Vec3(0, -9.8, 0, 0), cfg)
        w.step(DT)
        most = max(most, len(w.contacts))
        for i in range(len(parts)):
            var p = sc.bset.bodies[i].position()
            var d = length(w.bodies[i].pos.value() - p)
            var a = _angle(sc.bset.bodies[i].q, w.bodies[i].q.value())
            if parts[i].kind == ShapeKind.sphere:
                # a ball turns by the first-order step here (nothing it does depends on its orientation)
                ball = max(ball, a)
                a = 0
            if not isfinite(d):
                d = 1e9
            if (d > 1e-3 or a > 0.1) and at < 0:
                at = f
            far = max(far, d)
            turn = max(turn, a)
    print("  ", name, ": most contact points", most, "| largest distance", far, "m | largest angle", turn, "degrees", "| ball " + String(ball) if ball > 0 else "")
    s.check(most > 0 or name == "a thrown plank", name + ": they touch")
    s.check(at < 0, name + ": within 1 mm and 0.1 degrees at every frame" + ("" if at < 0 else " (first at frame " + String(at) + ")"))


def main() raises:
    var s = Suite("diff_boxes")
    var h = Vec3(0.3, 0.2, 0.25, 0)
    var zero = Vec3(0, 0, 0, 0)

    _compare(s, "dropped flat", [_floor(), _box(h, 2, Vec3(0, 1, 0, 0))], 120)
    _compare(s, "slides to a stop", [_floor(), _box(h, 2, Vec3(0, 0.2, 0, 0), vel=Vec3(3, 0, 1, 0))], 120, 0.4)
    var tilt = Quat.from_axis_angle(normalize(Vec3(1, 0, 0.4, 0)), 0.3)
    _compare(s, "dropped on an edge", [_floor(), _box(h, 2, Vec3(0, 0.6, 0, 0), tilt)], 60)
    var corner = Quat.from_axis_angle(normalize(Vec3(1, 0.3, 0.7, 0)), 0.8)
    _compare(s, "dropped on a corner, spinning", [_floor(), _box(h, 2, Vec3(0, 0.8, 0, 0), corner, Vec3(1, 0, 0, 0), Vec3(2, 3, -1, 0))], 45)

    var tower: List[Part] = [_floor()]
    for i in range(5):
        tower.append(_box(Vec3(0.25, 0.25, 0.25, 0), 1, Vec3(0.01 * Real(i % 2), 0.25 + 0.5 * Real(i), 0, 0)))
    _compare(s, "tower of five", tower, 240)

    var pyramid: List[Part] = [_floor()]
    for row in range(3):
        for i in range(3 - row):
            pyramid.append(_box(
                Vec3(0.25, 0.25, 0.25, 0), 1, Vec3(0.55 * (Real(i) + 0.5 * Real(row)), 0.25 + 0.5 * Real(row), 0, 0),
            ))
    _compare(s, "pyramid of six", pyramid, 180)

    # two beams crossed on two blocks: contacts away from any corner
    var quarter = Quat.from_axis_angle(Vec3(0, 1, 0, 0), pi / 2)
    _compare(s, "crossed beams", [
        _floor(), _box(Vec3(0.2, 0.2, 0.2, 0), 1, Vec3(-0.6, 0.2, 0, 0)), _box(Vec3(0.2, 0.2, 0.2, 0), 1, Vec3(0.6, 0.2, 0, 0)),
        _box(Vec3(0.9, 0.05, 0.1, 0), 2, Vec3(0, 0.45, 0, 0)), _box(Vec3(0.7, 0.05, 0.1, 0), 1, Vec3(0.1, 0.56, 0, 0), quarter),
    ], 180)
    # an edge across an edge
    var on_edge = Quat.from_axis_angle(Vec3(0, 0, 1, 0), pi / 4)
    var ridge = _box(Vec3(0.3, 0.3, 2, 0), 0, zero, on_edge)
    _compare(s, "edge on an edge", [
        ridge, _box(Vec3(0.2, 0.2, 0.5, 0), 1, Vec3(0.02, 0.75, 0, 0), quarter * on_edge),
    ], 30)

    _compare(s, "capsule lying down", [
        _floor(), Part(ShapeKind.capsule, Vec3(0.15, 0.3, 0, 0), 1, Vec3(0, 0.5, 0, 0), Quat.from_axis_angle(Vec3(0, 0, 1, 0), 1.3), zero, zero, 0),
    ], 120)
    _compare(s, "ball and capsule on boxes", [
        _floor(), _box(Vec3(0.5, 0.2, 0.5, 0), 3, Vec3(0, 0.2, 0, 0)),
        Part(ShapeKind.sphere, Vec3(0.2, 0, 0, 0), 1, Vec3(0.1, 0.8, 0, 0), Quat.identity(), Vec3(0.5, 0, 0, 0), zero, 0),
        Part(ShapeKind.capsule, Vec3(0.1, 0.2, 0, 0), 1, Vec3(-0.25, 0.6, 0.2, 0), Quat.from_axis_angle(Vec3(1, 0, 0, 0), 1.2), zero, zero, 0),
    ], 60)
    # unequal moments, no contact with the floor for a while: the gyroscopic part alone
    _compare(s, "a thrown plank", [_floor(), _box(Vec3(0.6, 0.05, 0.15, 0), 1, Vec3(0, 4, 0, 0), vel=Vec3(1, 3, 0, 0), w=Vec3(1, 8, 0.5, 0))], 60)

    # Restitution (check 3). No box falls on a box that rests on the floor: which corner of the resting box is solved first is
    # up to rounding, and two iterations do not make that come out the same. The production solver alone differs by 0.03 m/s
    # there when the resting box is turned by 1e-5 rad.
    for e in [Real(0.5), 1]:
        _compare(s, "bounces, e = " + String(e), [_floor(), _box(h, 2, Vec3(0, 1.2, 0, 0), bounce=e)], 100)
    _compare(s, "bounces off its edge", [_floor(), _box(h, 2, Vec3(0, 0.8, 0, 0), tilt, bounce=0.6)], 40)
    _compare(s, "arrives below the threshold", [_floor(), _box(h, 2, Vec3(0, 0.24, 0, 0), bounce=0.9)], 60)
    _compare(s, "the bouncier of the two decides", [
        _box(Vec3(0.5, 0.2, 0.5, 0), 0, Vec3(0, 0.2, 0, 0), bounce=0.7), _box(Vec3(0.2, 0.15, 0.2, 0), 1, Vec3(0.02, 1.2, 0.01, 0), bounce=0.2),
    ], 50)
    # the bouncy part throws it up faster than the dull one would: that one must not hold it back
    _compare(s, "lands on two ledges at once", [
        _box(Vec3(0.3, 0.2, 0.5, 0), 0, Vec3(-0.15, 0.2, 0, 0), bounce=0.9), _box(Vec3(0.15, 0.2, 0.5, 0), 0, Vec3(0.35, 0.2, 0, 0), bounce=0.1),
        _box(h, 2, Vec3(0, 1.2, 0, 0)),
    ], 40)
    _compare(s, "ball and capsule bounce", [
        _floor(), _box(Vec3(0.8, 0.2, 0.5, 0), 3, Vec3(0, 0.2, 0, 0)),
        Part(ShapeKind.sphere, Vec3(0.2, 0, 0, 0), 1, Vec3(0.3, 1.2, 0, 0), Quat.identity(), Vec3(0.5, 0, 0, 0), zero, 0.8),
        Part(ShapeKind.capsule, Vec3(0.1, 0.2, 0, 0), 1, Vec3(-0.4, 1.1, 0.1, 0), Quat.from_axis_angle(Vec3(1, 0, 0, 0), 1.2), zero, zero, 0.5),
    ], 50)
    _compare(s, "hit from the side", [
        _floor(), _box(h, 2, Vec3(0, 0.2, 0, 0), vel=Vec3(4, 0, 0, 0), bounce=0.8), _box(h, 1, Vec3(1.2, 0.2, 0.05, 0)),
    ], 60)
    s.finish()
