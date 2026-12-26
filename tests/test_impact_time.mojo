# tier: integration
"""When a body lands inside a substep (ROADMAP 17.84, check 8; `DiffWorld.impact_time`).

A time step that only knows "touching" or "not touching" has the wrong derivative by whatever moves the landing. A ball that
lands and rolls at once travels (6/7) / v further per metre of drop (v = its speed at the ground, start speed 3 m/s): it
keeps its speed for longer. The solver without the option says mu instead. Here every number is compared with the formula of
the exact motion, and with differences of the same program (exactly in `test_world_f64`, where numbers have 64 bits)."""

from std.math import isfinite, sqrt
from std.sys import size_of
from harness.runner import Suite
from geometry.vec import Real, Vec3, length
from geometry.quat import Quat
from geometry.field import BatchTape, DualBatch, DualReal, RealF, RevBatch, RevReal, SolverField, Tape, rev_batch_seed, rev_seed
from geometry.field3 import QF, V3
from physics.diffsolver import DiffWorld

comptime DT: Real = 1.0 / 60
comptime G: Real = 9.8
comptime W = 8

comptime ROLL = 0  # a ball that rolls as soon as it lands
comptime SLIDE = 1  # a ball that still slides when it has landed
comptime STOP = 2  # a box that lands flat and stops dead
comptime BOUNCE = 3  # a ball that comes up again
comptime CLASH = 4  # one ball flies into another, no gravity, nothing lost
comptime ROW = 5  # a box flies into the first of three that touch, on ice: their centre of mass does not care when
comptime TOP = 6  # a ball lands on a moving box that stands on the floor
comptime HINGED = 7  # a box lands and stops, through a hinge, a ball that does not reach the floor
comptime SCENES = 8


def _name(scene: Int) -> String:
    var names: List[String] = [
        "rolls at once", "slides on", "box stops dead", "bounces", "ball into ball", "box into a row", "ball on a sliding box", "ball hinged to a box",
    ]
    return names[scene]


def _world[F: SolverField](scene: Int, gap: F, on: Bool = True) raises -> DiffWorld[F]:
    comptime V = V3[F]
    var w = DiffWorld[F]()
    w.impact_time = on
    var o = F.zero()
    var one = F.const(1)
    var r = F.const(0.5)
    if scene == CLASH:
        w.gravity = V.zero()
        w.mu = o
        for i in range(2):
            var b = w.add_sphere(V((one + gap) * F.const(Real(i)), o, o), V(F.const(3 - 3 * Real(i)), o, o), r, one)
            w.bodies[b].restitution = one
        return w^
    _ = w.add_plane(Vec3(0, 1, 0, 0), 0)
    if scene == ROLL or scene == SLIDE:
        w.mu = F.const(Real(0.5) if scene == ROLL else Real(0.3))
        _ = w.add_sphere(V(o, r + gap, o), V(F.const(3), o, o), r, one)
    elif scene == STOP:
        w.mu = F.const(2)
        _ = w.add_box(V(o, F.const(0.1) + gap, o), V(one, o, o), V.const(Vec3(0.4, 0.1, 0.4, 0)), one)
    elif scene == BOUNCE:
        w.mu = o
        var b = w.add_sphere(V(o, r + gap, o), V(one, o, o), r, one)
        w.bodies[b].restitution = r
    elif scene == ROW:
        w.mu = o
        var half = V.const(Vec3(0.2, 0.2, 0.2, 0))
        for i in range(3):
            _ = w.add_box(V.const(Vec3(0.4 * Real(i), 0.2, 0, 0)), V.zero(), half, one)
        _ = w.add_box(V(F.const(-0.4) - gap, F.const(0.2), o), V(F.const(3), o, o), half, one)
    elif scene == HINGED:
        w.mu = r
        var a = w.add_box(V(o, F.const(0.3) + gap, o), V(one, o, o), V.const(Vec3(0.4, 0.3, 0.4, 0)), F.const(4))
        var b = w.add_sphere(V(F.const(0.6), F.const(0.5) + gap, o), V(one, o, o), F.const(0.1), one)
        w.add_hinge(a, b, V.const(Vec3(0.4, 0.2, 0, 0)), V.const(Vec3(-0.2, 0, 0, 0)), Vec3(0, 0, 1, 0))
    else:
        w.mu = F.const(0.2)
        _ = w.add_box(V.const(Vec3(0, 0.25, 0, 0)), V(one, o, o), V.const(Vec3(2, 0.25, 1, 0)), F.const(4))
        _ = w.add_sphere(V(o, one + gap, o), V.zero(), r, one)
    return w^


def _out[F: SolverField](scene: Int, gap: F, on: Bool = True, frames: Int = 45) raises -> F:
    var w = _world[F](scene, gap, on)
    return _after(w, scene, frames)


def _after[F: SolverField](mut w: DiffWorld[F], scene: Int, frames: Int) -> F:
    for _ in range(frames):
        w.step(DT)
    if scene == BOUNCE:
        return w.bodies[0].pos.y
    if scene == CLASH:
        return w.bodies[1].pos.x
    if scene == ROW:
        # what the four together have travelled
        return w.bodies[0].pos.x + w.bodies[1].pos.x + w.bodies[2].pos.x + w.bodies[3].pos.x
    if scene == TOP or scene == HINGED:
        return w.bodies[1].pos.x + w.bodies[0].pos.x
    return w.bodies[0].pos.x


def _wanted(scene: Int, gap: Real, frames: Int) -> Real:
    """The derivative of `_out` by the gap in the exact motion."""
    var v = sqrt(2 * G * gap)
    if scene == ROLL or scene == SLIDE:
        # friction takes what makes it roll, 2/7 of the speed, or mu times the blow
        return min(Real(0.5) if scene == ROLL else Real(0.3), Real(6) / 7 / v)
    if scene == STOP:
        return 1 / v
    if scene == BOUNCE:
        # it leaves later, with more speed, from more height
        return -0.5 + (DT * Real(frames) - v / G) * 1.5 * G / v
    return -1 if scene == ROW else 0


def _formulas(mut s: Suite) raises:
    for scene in range(TOP):
        var off = Array[Real, 3](fill=Real(0))
        for gap in [Real(0.05), 0.11, 0.2, 0.203, 0.33, 0.47, 0.7]:
            # a bounce is looked at near its top, before the next one
            if scene == BOUNCE and gap < 0.06:
                continue  # slower than the threshold: it stays down
            var frames = 45 if scene != BOUNCE else Int(sqrt(2 * gap / G) * 1.5 * 60)
            var want = _wanted(scene, gap, frames)
            for k in range(3):
                var w = _world[DualReal](scene, DualReal(gap, 1), k < 2)
                w.substeps = 16 if k == 1 else 4
                var e = abs(_after(w, scene, frames).b - want) / (1 if scene >= BOUNCE else abs(want))
                off[k] = max(off[k], e)
        print("  ", _name(scene), ": derivative off the exact one by", off[0] * 100, "%, with 16 substeps", off[1] * 100, "%, without the option", off[2] * 100, "%")
        # the error is that of the substep, so a quarter of it goes with four times as many
        var most = Real(0.05) if scene == BOUNCE else Real(0.012)
        s.check(off[0] < most and off[1] < most / 4 + 0.001, _name(scene) + ": the derivative is that of the exact motion, up to the size of a substep")
        s.check(off[2] > 0.2 or scene == ROW, _name(scene) + ": without the option it is not")


def _differences(mut s: Suite) raises:
    comptime WIDE = size_of[Real]() == 8
    for scene in range(SCENES):
        var worst = Real(0)
        var frames = 45 if scene != BOUNCE else 18  # (in the air)
        for gap in [Real(0.203), 0.371]:
            var g = _out[DualReal](scene, DualReal(gap, 1), frames=frames).b
            var four = _out[DualBatch](scene, DualBatch.seed(gap, 2), frames=frames).b[2]
            var t = Tape()
            var a = rev_seed(t, gap)
            var adj = t.grad(_out[RevReal](scene, a, frames=frames).idx)[a.idx]
            # (in 32 bits the hinge can make rounding a hundred thousand times larger at a landing)
            var most = Real(1e-6) if WIDE else (Real(1e-2) if scene == HINGED else Real(1e-3))
            s.check(max(abs(four - g), abs(adj - g)) < most * max(abs(g), 1), _name(scene) + ": forward, four directions and reverse agree")
            var best = Real(1e30)
            for k in [Real(4), 2, 1]:
                var h = k * (Real(1e-6) if WIDE else Real(1e-3))
                var d = (_out[RealF](scene, RealF(gap + h), frames=frames).v - _out[RealF](scene, RealF(gap - h), frames=frames).v) / (2 * h)
                best = min(best, abs(d - g))
            worst = max(worst, best)
        print("     64 bits:" if WIDE else "    ", _name(scene), ": off the differences by", worst)
        s.check(worst < (Real(1e-6) if WIDE else Real(0.05)), _name(scene) + ": the derivative is the difference")


def _motion(mut s: Suite) raises:
    """The option moves a landing by less than a substep, and leaves what stands alone."""
    for scene in range(SCENES):
        var a = _world[RealF](scene, RealF(0.2))
        var b = _world[RealF](scene, RealF(0.2), False)
        var far = Real(0)
        for _ in range(45):
            a.step(DT)
            b.step(DT)
            for i in range(len(a.bodies)):
                far = max(far, length(a.bodies[i].pos.value() - b.bodies[i].pos.value()))
        print("   with and without the option,", _name(scene), ": at most", far, "m apart")
        s.check(far < 0.03, _name(scene) + ": the same motion to a substep")
    var towers = List[DiffWorld[RealF]]()
    for k in range(2):
        var w = DiffWorld[RealF]()
        w.impact_time = k == 0
        _ = w.add_plane(Vec3(0, 1, 0, 0), 0)
        for i in range(5):
            _ = w.add_box(
                V3[RealF].const(Vec3(0, 0.5 + 1.02 * Real(i), 0, 0)), V3[RealF].zero(), V3[RealF].const(Vec3(0.5, 0.5, 0.5, 0)), RealF(1)
            )
        towers.append(w^)
    for _ in range(240):
        towers[0].step(DT)
        towers[1].step(DT)
    # each may settle to its own side of the axis, so each is held against the
    # place it was set down at
    var aside = Real(0)
    var high = Real(0)
    var fast = Real(0)
    for i in range(5):
        var at = [towers[0].bodies[i].pos.value(), towers[1].bodies[i].pos.value()]
        for k in range(2):
            aside = max(aside, length(Vec3(at[k][0], 0, at[k][2], 0)))
            fast = max(fast, length(towers[k].bodies[i].vel.value()))
        high = max(high, abs(at[0][1] - at[1][1]))
    print("   five boxes set down from 2 cm apart, after 4 s: at most", aside, "m aside,", high, "m between the heights, speed", fast)
    s.check(aside < 1e-3 and high < 1e-4 and fast < 1e-2, "a tower comes to rest as without the option")


def _batch(mut s: Suite) raises:
    """Eight worlds that land in different substeps, one of them not a number."""
    for scene in range(SCENES):
        var gaps = SIMD[Real.dtype, W](0.11, 0.2, 0.33, 0.47, 0.7, 0.5, 0.02, 5)
        gaps[5] /= 0
        gaps[5] *= 0
        var bt = BatchTape[W]()
        var a = rev_batch_seed[W](bt, gaps)
        var out = _out[RevBatch[W]](scene, a)
        var adj = bt.grad(out.idx)
        var bad = 0
        var worst = Real(0)
        for k in range(W):
            if k == 5:
                continue
            var t = Tape()
            var one = rev_seed(t, gaps[k])
            var alone = _out[RevReal](scene, one)
            bad += Int(not alone.lane(0) == out.lane(k))
            var g = t.grad(alone.idx)[one.idx]
            var e = abs(adj[a.idx][k] - g) / max(abs(g), 1)
            worst = max(worst, e if isfinite(e) else Real(1e30))
        print("   eight worlds,", _name(scene), ": numbers that differ", bad, "| gradients differ by at most", worst)
        s.check(bad == 0 and worst < 1e-3, _name(scene) + ": every world in a batch is the world alone")


def main() raises:
    var s = Suite("impact_time")
    _differences(s)
    if size_of[Real]() == 4:
        _formulas(s)
        _motion(s)
        _batch(s)
    s.finish()
