# tier: integration
"""System identification of a column of boxes (ROADMAP 17.84, check 4): the production solver throws a box at it, and the
friction and the restitution are found again from where the boxes were, through the differentiable solver.

The search looks at the first frames only and then at longer and longer parts, each from the last answer. All of it at once
ends in another valley from most of these starts: one bounce more or less moves the boxes by more than the unknowns do."""

from harness.runner import Suite
from geometry.vec import Real, Vec3, length
from geometry.field import DualBatch, RealF, SolverField
from geometry.field3 import QF, V3
from numerics.least_squares import Residuals, fit
from physics.diffsolver import DiffWorld
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig
from scheduler.rng import SplitMix64, range_f

comptime DT: Real = 1.0 / 60
comptime FRAMES = 48
comptime MU_MAX: Real = 2
comptime H = Vec3(0.25, 0.25, 0.25, 0)


def _starts(scene: Int) -> List[Vec3]:
    """The first box is thrown at a column of the others."""
    if scene == 0:
        return [Vec3(-1.2, 0.8, 0, 0), Vec3(0.3, 0.25, 0, 0), Vec3(0.32, 0.75, 0, 0)]
    return [Vec3(-1.2, 0.8, 0, 0), Vec3(0.3, 0.25, 0.05, 0), Vec3(0.32, 0.75, 0, 0), Vec3(0.3, 1.25, 0.02, 0)]


def _seen(scene: Int, mu: Real, e: Real, frames: Int, moved: Vec3 = Vec3(0, 0, 0, 0)) raises -> List[Vec3]:
    """Where production puts the boxes; `moved` is added to where the thrown one starts."""
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 20, 0.5, 20)), Vec3(20, 0.5, 20, 0), True)
    var first = True
    for p in _starts(scene):
        var b = QuatBody6.at_rest(p + moved if first else p, Inertia3.box(1, 0.25, 0.25, 0.25))
        if first:
            b.vel = Vec3(4, -1, 0, 0)
        first = False
        sc.set_restitution(sc.add(b, H, False).index(), e)
    var cfg = SolverConfig()
    cfg.default_friction = mu
    cfg.block_hit_speed = 0  # `DiffWorld` solves the points of a blow one by one (#358)
    var out = List[Vec3]()
    for f in range(frames):
        sc.step(DT, Vec3(0, -9.8, 0, 0), cfg)
        if f % 4 == 3:
            for i in range(1, len(sc.bset.bodies)):
                out.append(sc.bset.bodies[i].position())
    return out^


def _model[F: SolverField](scene: Int, mu: F, e: F, frames: Int) -> List[V3[F]]:
    comptime V = V3[F]
    var w = DiffWorld[F]()
    w.iters = 2
    w.mu = mu
    _ = w.add_fixed_box(V.const(Vec3(0, -0.5, 0, 0)), QF[F].identity(), V.const(Vec3(20, 0.5, 20, 0)))
    var first = True
    for p in _starts(scene):
        var i = w.add_box(V.const(p), V.const(Vec3(4, -1, 0, 0)) if first else V.zero(), V.const(H), F.const(1))
        w.bodies[i].restitution = e
        first = False
    var out = List[V]()
    for f in range(frames):
        w.step(DT)
        if f % 4 == 3:
            for i in range(1, len(w.bodies)):
                out.append(w.bodies[i].pos)
    return out^


struct Boxes(Residuals):
    var scene: Int
    var frames: Int
    var seen: List[Vec3]

    def __init__(out self, scene: Int, frames: Int, var seen: List[Vec3]):
        self.scene = scene
        self.frames = frames
        self.seen = seen^

    def evaluate(mut self, x: List[Real], mut r: List[Real], mut j: List[Real]) raises:
        var m = _model[DualBatch](self.scene, DualBatch.seed(x[0], 0), DualBatch.seed(x[1], 1), self.frames)
        for k in range(len(m)):
            var d = m[k] - V3[DualBatch].const(self.seen[k])
            for c in [d.x, d.y, d.z]:
                r.append(c.a)
                j.append(c.b[0])
                j.append(c.b[1])


def _own_spread(scene: Int, mu: Real, e: Real, seen: List[Vec3]) raises -> Real:
    """How far production's boxes get from `seen` when the thrown one starts up to 1e-7 m elsewhere. The hit at mu 0.9, e
    0.95 has two outcomes 7.4e-4 m apart, and the last bit chooses: 29 of 100 such starts end in the other one."""
    var rng = SplitMix64(5)
    var far = Real(0)
    for _ in range(32):
        var d = Vec3(range_f(rng, -1, 1), range_f(rng, -1, 1), range_f(rng, -1, 1), 0) * Real(1e-7)
        var other = _seen(scene, mu, e, FRAMES, d)
        for i in range(len(seen)):
            far = max(far, length(other[i] - seen[i]))
    return far


def _find(scene: Int, start: List[Real], seen: List[Vec3], mut evaluations: Int) raises -> List[Real]:
    var x = start.copy()
    for frames in [12, 16, 24, 32, 48]:
        var part = Boxes(scene, frames, seen.copy())
        # no restitution at all has no derivative (nothing bounces): the bound stays above it
        var got = fit(part, x, [0.01, 0.02], [MU_MAX, 1])
        evaluations += got.evaluations
        if got.x[0] >= MU_MAX:
            # nothing slides there, so nothing leads back: once more from where boxes do slide
            got = fit(part, [MU_MAX / 4, x[1]], [0.01, 0.02], [MU_MAX, 1])
            evaluations += got.evaluations
        x = got.x.copy()
    return x^


def main() raises:
    var s = Suite("sysid_boxes")
    var mus: List[Real] = [0.35, 0.6, 0.2, 0.9]
    var es: List[Real] = [0.5, 0.45, 0.7, 0.95]
    for scene in range(2):
        for k in range(4):
            var mu = mus[k]
            var e = es[k]
            var name = String("column of ") + String(2 + scene) + ", mu " + String(mu) + ", e " + String(e)
            var seen = _seen(scene, mu, e, FRAMES)
            var model = _model[RealF](scene, RealF(mu), RealF(e), FRAMES)
            var far = Real(0)
            for i in range(len(model)):
                far = max(far, length(model[i].value() - seen[i]))
            if far >= 1e-4:
                far -= _own_spread(scene, mu, e, seen)
            s.check(far < 1e-4, name + ": both solvers put the boxes in the same places")
            # friction wrong by a factor of 2, restitution by 0.4 (as far as it goes inside 0 .. 1)
            var worst = Real(0)
            var calls = 0
            for go in range(4):
                var start: List[Real] = [
                    mu * (Real(0.5) if go & 1 else Real(2)), min(max(e + (Real(0.4) if go & 2 else Real(-0.4)), 0.02), 1),
                ]
                var x = _find(scene, start, seen, calls)
                worst = max(worst, abs(x[0] - mu), abs(x[1] - e))
            print("  ", name, ": largest error of 4 starts", worst, "|", calls, "rollouts")
            s.check(worst < 1e-3, name + ": found again to 1e-3 from every start")

            # every coordinate off by up to 1 mm
            var rng = SplitMix64.seeded(7)
            var noisy = List[Vec3]()
            for p in seen:
                noisy.append(p + Vec3(range_f(rng, -1e-3, 1e-3), range_f(rng, -1e-3, 1e-3), range_f(rng, -1e-3, 1e-3), 0))
            var y = _find(scene, [mu * 2, max(e - Real(0.4), 0.02)], noisy, calls)
            print("      with 1 mm of noise", abs(y[0] - mu), abs(y[1] - e))
            s.check(max(abs(y[0] - mu), abs(y[1] - e)) < 5e-3, name + ": and to 5e-3 with 1 mm of noise")
    s.finish()
