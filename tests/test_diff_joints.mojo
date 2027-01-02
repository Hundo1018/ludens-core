# tier: integration
"""Ball joints and hinges in the differentiable solver (ROADMAP 17.84, check 7).

Scene by scene every body must stay within 1 mm and 0.1 degrees of its twin in `ContactScene6` (to 1e-9 m where the
numbers have 64 bits). Then the derivatives: of a
swing by its length against the formula of small swings, and of every scene's number against differences, in every mode
(exactly in `test_world_f64`, where the numbers have 64 bits); and eight worlds at once against each alone."""

from std.math import isfinite, nan, pi, sqrt
from geometry.trig import cos, sin
from std.sys import size_of
from harness.runner import Suite
from geometry.vec import Real, Vec3, length, normalize
from geometry.quat import Quat
from geometry.field import BatchTape, DualBatch, DualReal, RealF, RevBatch, RevReal, SolverField, Tape, rev_batch_seed, rev_seed
from geometry.field3 import QF, V3
from collision.collider_set import ShapeKind
from physics.diffsolver import DiffWorld
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6, Joint6
from physics.solver_config import SolverConfig

comptime DT: Real = 1.0 / 60
comptime W = 8

comptime PENDULUM = 0  # a capsule on a ball joint, thrown sideways: it swings in a cone
comptime BOB = 1  # a ball on a stick-free joint off its centre
comptime DOOR = 2  # a slab on a hinge, hit by a ball
comptime CHAIN = 3  # four capsules, let go level; the last ones reach the floor
comptime LEANING = 4  # a hinge whose axis leans: the slab turns about it under its weight
comptime FOLDING = 5  # a slab hung from a post that is body b, and a ball hinged to the slab's far edge
comptime SCENES = 6


def _name(scene: Int) -> String:
    var names: List[String] = ["pendulum", "ball bob", "door hit by a ball", "chain on the floor", "leaning hinge", "folding pair"]
    return names[scene]


def _world[F: SolverField](scene: Int, size: F, speed: F) raises -> DiffWorld[F]:
    """`size` is the length that matters in the scene, `speed` what it starts with."""
    comptime V = V3[F]
    var w = DiffWorld[F]()
    w.iters = 2
    var o = F.zero()
    var one = F.const(1)
    var pin = Vec3(0.02, 0.02, 0.02, 0)
    if scene == PENDULUM:
        var a = w.add_fixed_box(V.const(Vec3(0, 2, 0, 0)), QF[F].identity(), V.const(pin))
        var s = F.const(sin(Real(0.7)))
        var c = F.const(cos(Real(0.7)))
        var b = w.add_capsule(V(size * s, F.const(2) - size * c, o), V(o, o, speed), F.const(0.05), F.const(0.2), one)
        w.bodies[b].q = QF[F].const(Quat.from_axis_angle(Vec3(0, 0, 1, 0), 0.7))
        w.add_ball_joint(a, b, V.zero(), V(o, size, o))
    elif scene == BOB:
        var a = w.add_fixed_box(V.const(Vec3(0, 2, 0, 0)), QF[F].identity(), V.const(pin))
        var b = w.add_sphere(V(size, F.const(2), o), V(o, o, speed), F.const(0.1), one)
        w.add_ball_joint(a, b, V.zero(), V(o - size, o, o))
    elif scene == DOOR:
        var a = w.add_fixed_box(V.const(Vec3(-0.1, 1, 0, 0)), QF[F].identity(), V.const(pin))
        var b = w.add_box(V(size, one, o), V.zero(), V(size - F.const(0.05), F.const(0.5), F.const(0.03)), F.const(2))
        w.add_hinge(a, b, V.const(Vec3(0.1, 0, 0, 0)), V(o - size, o, o), Vec3(0, 1, 0, 0))
        _ = w.add_sphere(V.const(Vec3(0.55, 1.1, 0.6, 0)), V(o, o, o - speed), F.const(0.1), F.const(0.5))
    elif scene == CHAIN:
        _ = w.add_fixed_box(V.const(Vec3(0, -0.5, 0, 0)), QF[F].identity(), V.const(Vec3(20, 0.5, 20, 0)))
        var last = w.add_fixed_box(V.const(Vec3(0, 1, 0, 0)), QF[F].identity(), V.const(pin))
        var at = V.zero()
        for i in range(4):
            var x = size * F.const(2 * Real(i) + 1)
            var b = w.add_capsule(V(x, one, o), V(o, o, speed * F.const(Real(i))), F.const(0.04), F.const(0.2), one)
            w.bodies[b].q = QF[F].const(Quat.from_axis_angle(Vec3(0, 0, 1, 0), -pi / 2))
            w.add_ball_joint(last, b, at, V(o, o - size, o))
            last = b
            at = V(o, size, o)
    elif scene == FOLDING:
        var slab = w.add_box(V(size, one, o), V(o, o, speed), V(size - F.const(0.05), F.const(0.04), F.const(0.2)), F.const(2))
        var ball = w.add_sphere(V(size + size + F.const(0.15), one, o), V(o, speed, speed), F.const(0.1), one)
        var post = w.add_fixed_box(V.const(Vec3(0, 1, 0, 0)), QF[F].identity(), V.const(pin))
        w.add_ball_joint(slab, post, V(o - size, o, o), V.zero())
        w.add_hinge(slab, ball, V(size, o, o), V.const(Vec3(-0.15, 0, 0, 0)), Vec3(0, 0, 1, 0))
    else:
        var axis = normalize(Vec3(0.5, 1, 0, 0))
        var a = w.add_fixed_box(V.const(Vec3(0, 1, 0, 0)), QF[F].identity(), V.const(pin))
        var b = w.add_box(V(o, one, size), V(speed, o, o), V.const(Vec3(0.1, 0.3, 0.2, 0)), F.const(2))
        w.add_hinge(a, b, V.zero(), V(o, o, o - size), axis)
    return w^


def _twin(w: DiffWorld[RealF], scene: Int) raises -> ContactScene6[QuatBody6]:
    """The same bodies and joints in the production solver."""
    var sc = ContactScene6[QuatBody6]()
    for i in range(len(w.bodies)):
        ref p = w.bodies[i]
        var h = p.half.value()
        var m = p.mass.v
        var inertia: Inertia3
        if p.kind == ShapeKind.box:
            inertia = Inertia3.box(m, h[0], h[1], h[2])
        elif p.kind == ShapeKind.sphere:
            inertia = Inertia3.sphere(m, h[0])
        else:
            inertia = Inertia3.capsule(m, h[0], h[1])
        var b = QuatBody6.at_rest(p.pos.value(), inertia)
        b.q = p.q.value()
        b.vel = p.vel.value()
        if p.kind == ShapeKind.box:
            _ = sc.add(b, h, p.fixed)
        elif p.kind == ShapeKind.sphere:
            _ = sc.add_sphere(b, h[0], False)
        else:
            _ = sc.add_capsule(b, h[0], h[1], False)
    for j in w.joints:
        if j.hinge:
            var axis = j.axis_a.value()
            var made = Joint6.hinge(j.a, j.b, j.la.value(), j.lb.value(), axis)
            made.axis_b = j.axis_b.value()
            _ = sc.add_joint(made)
        else:
            _ = sc.add_joint(Joint6.ball(j.a, j.b, j.la.value(), j.lb.value()))
    return sc^


def _size(scene: Int) -> Real:
    var sizes: List[Real] = [0.6, 0.5, 0.45, 0.25, 0.35, 0.3]
    return sizes[scene]


def _speed(scene: Int) -> Real:
    var speeds: List[Real] = [0.8, 0.3, 3, 0.2, 0.5, 0.6]
    return speeds[scene]


def _compare(mut s: Suite) raises:
    for scene in range(SCENES):
        var w = _world[RealF](scene, RealF(_size(scene)), RealF(_speed(scene)))
        var sc = _twin(w, scene)
        var cfg = SolverConfig()
        cfg.block_hit_speed = 0  # `DiffWorld` solves the points of a blow one by one (#358)
        var far = Real(0)
        var turn = Real(0)
        var gap = Real(0)
        var moved = Real(0)
        var touches = 0
        var start = w.bodies[1].pos.value() if scene != CHAIN else w.bodies[2].pos.value()
        for _ in range(90):
            sc.step(DT, Vec3(0, -9.8, 0, 0), cfg)
            w.step(DT)
            touches = max(touches, len(w.contacts))
            for i in range(len(w.bodies)):
                far = max(far, length(w.bodies[i].pos.value() - sc.bset.bodies[i].position()))
                if w.bodies[i].is_sphere() and not w.bodies[i].jointed:
                    continue  # it turns to first order (module docstring of the solver): 0.15 degrees off at 11 rad/s
                var d = sc.bset.bodies[i].q.conjugate() * w.bodies[i].q.value()
                turn = max(turn, 2 * sqrt(d.x * d.x + d.y * d.y + d.z * d.z) * 180 / pi)
            for j in w.joints:
                gap = max(gap, length((w.bodies[j.b].act(j.lb) - w.bodies[j.a].act(j.la)).value()))
            moved = max(moved, length((w.bodies[1].pos.value() if scene != CHAIN else w.bodies[2].pos.value()) - start))
        print("  ", _name(scene), ": largest distance", far, "m | largest angle", turn, "degrees | joints open by", gap, "m | contacts", touches)
        if size_of[Real]() == 8:
            s.check(far < 1e-9 and turn < 1e-6, "64 bits, " + _name(scene) + ": the same motion as the production solver")
        else:
            # (rounding turns the capsules of the chain about their own axes once they lie on the floor)
            var most = Real(0.5) if scene == CHAIN else Real(0.1)
            s.check(far < 1e-3 and turn < most, _name(scene) + ": within 1 mm and " + String(most) + " degrees of the production solver at every frame")
        s.check(moved > 0.1, _name(scene) + ": it moves")
        s.check((touches > 0) == (scene == DOOR or scene == CHAIN or scene == FOLDING), _name(scene) + ": it touches something, or not")


def _out[F: SolverField](scene: Int, size: F, speed: F, frames: Int) raises -> F:
    """Where the last body is after `frames`, one number."""
    var w = _world[F](scene, size, speed)
    for _ in range(frames):
        w.step(DT)
    ref p = w.bodies[1 if scene == FOLDING else len(w.bodies) - 1].pos
    return p.x + p.y + p.z


def _gradients(mut s: Suite) raises:
    comptime WIDE = size_of[Real]() == 8
    for scene in range(SCENES):
        var frames = 40
        var x: List[Real] = [_size(scene), _speed(scene)]
        var g: List[Real] = [
            _out[DualReal](scene, DualReal(x[0], 1), DualReal(x[1], 0), frames).b,
            _out[DualReal](scene, DualReal(x[0], 0), DualReal(x[1], 1), frames).b,
        ]
        var four = _out[DualBatch](scene, DualBatch.seed(x[0], 0), DualBatch.seed(x[1], 1), frames)
        var t = Tape()
        var a = rev_seed(t, x[0])
        var b = rev_seed(t, x[1])
        var adj = t.grad(_out[RevReal](scene, a, b, frames).idx)
        var size = max(abs(g[0]), abs(g[1]))
        var modes = max(abs(four.b[0] - g[0]), abs(four.b[1] - g[1]), abs(adj[a.idx] - g[0]), abs(adj[b.idx] - g[1]))
        var off = Real(0)
        for i in range(2):
            var best = Real(1e30)
            for step in [Real(1), 0.5, 0.2, 0.1, 0.02]:
                var h = step * (Real(1e-5) if WIDE else Real(5e-3))
                var ds = h if i == 0 else Real(0)
                var dv = h if i == 1 else Real(0)
                var hi = _out[RealF](scene, RealF(x[0] + ds), RealF(x[1] + dv), frames).v
                var lo = _out[RealF](scene, RealF(x[0] - ds), RealF(x[1] - dv), frames).v
                best = min(best, abs((hi - lo) / (2 * h) - g[i]))
            off = max(off, best)
        print("  ", _name(scene), ": d / d size", g[0], ", / d speed", g[1])
        print("     64 bits:" if WIDE else "    ", "off the differences by", off / size, "of the gradient")
        s.check(modes < 1e-3 * size, _name(scene) + ": forward, four directions and reverse agree")
        # (32-bit differences: a contact that comes one step sooner is in every step size)
        if WIDE or (scene != DOOR and scene != CHAIN):
            s.check(off < (Real(1e-6) if WIDE else Real(0.02)) * size, _name(scene) + ": the gradient is the difference")


def _swing[F: SolverField](long: F, frames: Int) raises -> F:
    """The angle after `frames` of a small swing on a joint `long` above the centre."""
    comptime V = V3[F]
    var w = DiffWorld[F]()
    w.iters = 2
    var o = F.zero()
    var a = w.add_fixed_box(V.const(Vec3(0, 2, 0, 0)), QF[F].identity(), V.const(Vec3(0.02, 0.02, 0.02, 0)))
    var th = Real(0.02)
    var b = w.add_capsule(
        V(long * F.const(sin(th)), F.const(2) - long * F.const(cos(th)), o), V.zero(), F.const(0.05), F.const(0.2), F.const(1)
    )
    w.bodies[b].q = QF[F].const(Quat.from_axis_angle(Vec3(0, 0, 1, 0), th))
    w.add_ball_joint(a, b, V.zero(), V(o, long, o))
    for _ in range(frames):
        w.step(DT)
    return w.bodies[b].pos.x * long.recip()


def _formula(mut s: Suite) raises:
    """Small swings: th cos(k t) with k^2 = g L / (L^2 + I / m), so d / dL is -th t sin(k t) dk / dL."""
    var long = Real(0.6)
    var frames = 50
    var im = Inertia3.capsule(1, 0.05, 0.2).ix
    var t = DT * Real(frames)
    var d2 = long * long + im
    var k = sqrt(9.8 * long / d2)
    var dk = 9.8 * (im - long * long) / (d2 * d2) / (2 * k)
    var want = -Real(0.02) * t * sin(k * t) * dk
    var got = _swing[DualReal](DualReal(long, 1), frames)
    print("   small swing: angle", got.a, "(formula", Real(0.02) * cos(k * t), ") | d angle / d length", got.b, "(formula", want, ")")
    s.check(abs(got.b - want) < 0.03 * abs(want), "small swing: d angle / d length is that of the formula to 3 %")


def _batch(mut s: Suite) raises:
    for scene in range(SCENES):
        var bt = BatchTape[W]()
        var ss = SIMD[Real.dtype, W](0)
        var vs = SIMD[Real.dtype, W](0)
        for k in range(W):
            ss[k] = _size(scene) * (1 + 0.03 * Real(k))
            vs[k] = _speed(scene) * (Real(0.2) + 0.3 * Real(k))
        ss[5] = nan[DType.float32]().cast[Real.dtype]()
        var a = rev_batch_seed[W](bt, ss)
        var b = rev_batch_seed[W](bt, vs)
        var out = _out[RevBatch[W]](scene, a, b, 40)
        var adj = bt.grad(out.idx)
        var bad = 0
        var sound = 0
        var worst = Real(0)
        for k in range(W):
            var t = Tape()
            var a1 = rev_seed(t, ss[k])
            var b1 = rev_seed(t, vs[k])
            var one = _out[RevReal](scene, a1, b1, 40)
            var v = one.lane(0)
            if k == 5:
                # Not a number in one body. The others of that world may get it sooner in a batch, where they share
                # the slots of contacts that only other worlds have; the other worlds must not get it at all.
                continue
            bad += Int(not v == out.lane(k))
            var g = t.grad(one.idx)
            var size = max(abs(g[a1.idx]), abs(g[b1.idx]), Real(1e-3))
            var off = max(abs(g[a1.idx] - adj[a.idx][k]), abs(g[b1.idx] - adj[b.idx][k])) / size
            sound += Int(isfinite(off))
            worst = max(worst, off)
        print("   eight worlds,", _name(scene), ": numbers that differ", bad, "| largest relative difference of a gradient", worst)
        s.eqi(bad, 0, _name(scene) + ": every other lane is its world, bit for bit")
        s.eqi(sound, W - 1, _name(scene) + ": every sound world has a gradient")
        s.check(worst < 1e-3, _name(scene) + ": and it is the one of the world alone")


def _refusals(mut s: Suite) raises:
    comptime V = V3[RealF]
    var w = DiffWorld[RealF]()
    var a = w.add_fixed_box(V.zero(), QF[RealF].identity(), V.const(Vec3(1, 1, 1, 0)))
    var b = w.add_fixed_box(V.zero(), QF[RealF].identity(), V.const(Vec3(1, 1, 1, 0)))
    var pairs: List[Int] = [a, b, a, 7, -1, b, a, a]
    for k in range(4):
        var raised = False
        try:
            w.add_ball_joint(pairs[2 * k], pairs[2 * k + 1], V.zero(), V.zero())
        except:
            raised = True
        var why: List[String] = ["two fixed bodies", "a body that does not exist", "a negative index", "a body with itself"]
        s.check(raised, "refuses to join " + why[k])


def main() raises:
    var s = Suite("diff_joints")
    _gradients(s)
    _compare(s)
    if size_of[Real]() == 4:
        _formula(s)
        _batch(s)
        _refusals(s)
    s.finish()
