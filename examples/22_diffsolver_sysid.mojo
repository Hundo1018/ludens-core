"""Example 22 — system identification through the contact solver.

Part one, one unknown. The production solver (`ContactScene6`) slides a ball along the floor with an
unknown friction coefficient and reports where it is after 0.5 s. We recover
the coefficient from that one number, two ways, both through
`physics.diffsolver.DiffWorld` -- the differentiable re-statement of the
same contact solve (ROADMAP 17.20 / 17.18):

  1. a coarse scan: eight candidate coefficients in ONE rollout, one per SIMD
     lane of `BatchReal[8]`;
  2. Newton refinement from the best lane, with the derivative
     d(x)/d(mu) carried by `DualReal` through every contact and friction
     impulse.

Part two, two unknowns and boxes (ROADMAP 17.84). A box is thrown at a column
of three; it bounces, slides and knocks it over. From where the four boxes were
every fourth frame, `numerics.least_squares.fit` recovers the friction and the
restitution, starting with the friction twice too large and the restitution 0.4
too small. `DualBatch` carries both derivatives through one rollout. The fit
sees the first 12 frames, then longer and longer parts: a bounce more or less
moves the boxes by more than the unknowns do, so the whole of it at once has
many valleys. `tests/test_sysid_boxes.mojo` has more cases and noise.

Run:

    pixi run mojo run -I build examples/22_diffsolver_sysid.mojo
"""

from geometry.vec import Real, Vec3
from geometry.field import SolverField, RealF, DualReal, BatchReal, DualBatch
from numerics.least_squares import Residuals, fit
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig
from geometry.field3 import QF, V3
from physics.diffsolver import DiffWorld

comptime DT: Real = 1.0 / 60.0
comptime FRAMES = 30
comptime V0: Real = 4.0


def observed_x(mu: Real) -> Real:
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(
        QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 50, 0.5, 50)),
        Vec3(50, 0.5, 50, 0),
        True,
    )
    var b = QuatBody6.at_rest(Vec3(0, 0.5, 0, 0), Inertia3.sphere(1, 0.5))
    b.vel = Vec3(V0, 0, 0, 0)
    _ = sc.add_sphere(b^, 0.5, False)
    for _ in range(FRAMES):
        sc.step_soft(DT, Vec3(0, -9.8, 0, 0), mu=mu)
    return sc.bset.bodies[1].position()[0]


def rollout[F: SolverField](mu: F) -> F:
    var w = DiffWorld[F]()
    w.mu = mu
    _ = w.add_plane(Vec3(0, 1, 0, 0), 0)
    _ = w.add_sphere(
        V3[F](F.zero(), F.const(0.5), F.zero()),
        V3[F](F.const(V0), F.zero(), F.zero()),
        F.const(0.5),
        F.const(1),
    )
    for _ in range(FRAMES):
        w.step(DT)
    return w.bodies[0].pos.x


comptime HALF = Vec3(0.25, 0.25, 0.25, 0)
comptime THROWN = Vec3(4, -1, 0, 0)  # the first box's velocity


def column() -> List[Vec3]:
    return [Vec3(-1.2, 0.8, 0, 0), Vec3(0.3, 0.25, 0.05, 0), Vec3(0.32, 0.75, 0, 0), Vec3(0.3, 1.25, 0.02, 0)]


def observed_boxes(mu: Real, e: Real, frames: Int) raises -> List[Vec3]:
    """Where the production solver has the boxes at every fourth frame."""
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 20, 0.5, 20)), Vec3(20, 0.5, 20, 0), True)
    var places = column()
    for k in range(len(places)):
        var b = QuatBody6.at_rest(places[k], Inertia3.box(1, 0.25, 0.25, 0.25))
        if k == 0:
            b.vel = THROWN
        sc.set_restitution(sc.add(b, HALF, False).index(), e)
    var cfg = SolverConfig()
    cfg.default_friction = mu
    var out = List[Vec3]()
    for f in range(frames):
        sc.step(DT, Vec3(0, -9.8, 0, 0), cfg)
        if f % 4 == 3:
            for i in range(1, len(places) + 1):
                out.append(sc.bset.bodies[i].position())
    return out^


struct Boxes(Residuals):
    """How far the boxes are from where they were seen, for a friction x[0] and a restitution x[1]."""

    var seen: List[Vec3]
    var frames: Int

    def __init__(out self, var seen: List[Vec3], frames: Int):
        self.seen = seen^
        self.frames = frames

    def evaluate(mut self, x: List[Real], mut r: List[Real], mut j: List[Real]) raises:
        comptime D = DualBatch
        comptime V = V3[D]
        var w = DiffWorld[D]()
        w.iters = 2  # `SolverConfig`'s
        w.mu = D.seed(x[0], 0)
        _ = w.add_fixed_box(V.const(Vec3(0, -0.5, 0, 0)), QF[D].identity(), V.const(Vec3(20, 0.5, 20, 0)))
        var places = column()
        for k in range(len(places)):
            var i = w.add_box(V.const(places[k]), V.const(THROWN) if k == 0 else V.zero(), V.const(HALF), D.const(1))
            w.bodies[i].restitution = D.seed(x[1], 1)
        var at = 0
        for f in range(self.frames):
            w.step(DT)
            if f % 4 != 3:
                continue
            for i in range(1, len(places) + 1):
                var d = w.bodies[i].pos - V.const(self.seen[at])
                at += 1
                for c in [d.x, d.y, d.z]:
                    r.append(c.a)
                    j.append(c.b[0])
                    j.append(c.b[1])


def recover_boxes() raises:
    var mu = Real(0.37)
    var e = Real(0.55)
    var seen = observed_boxes(mu, e, 48)
    print("column of three boxes hit by a fourth (true mu", mu, ", e", e, "hidden)")
    var x: List[Real] = [2 * mu, e - 0.4]
    print("  start            mu =", x[0], " e =", x[1])
    for frames in [12, 16, 24, 32, 48]:
        var part = Boxes(seen.copy(), frames)
        # the lower bound of e is above 0: with no restitution nothing bounces, and nothing has a derivative
        var got = fit(part, x, [0.01, 0.02], [2, 1])
        x = got.x.copy()
        print("  first", frames, "frames  mu =", x[0], " e =", x[1], " after", got.evaluations, "rollouts")
    print("recovered mu =", x[0], ", e =", x[1], " errors:", abs(x[0] - mu), abs(x[1] - e))


def main() raises:
    var true_mu = Real(0.37)
    var target = observed_x(true_mu)
    print("observed x after", FRAMES, "frames:", target, "(true mu hidden:", true_mu, ")")

    # 1. coarse scan, eight coefficients in one batched rollout
    var cand = SIMD[DType.float32, 8](0.05, 0.15, 0.25, 0.35, 0.45, 0.55, 0.65, 0.75)
    var xs = rollout[BatchReal[8]](BatchReal[8](cand)).v
    var best = 0
    for k in range(8):
        print("  mu =", cand[k], " x =", xs[k])
        if abs(xs[k] - target) < abs(xs[best] - target):
            best = k
    var mu = cand[best]
    print("scan picks mu =", mu)

    # 2. Newton on x(mu) = target, derivative from forward-mode AD
    for it in range(6):
        var r = rollout[DualReal](DualReal.seed(mu))
        var err = r.a - target
        print("  newton", it, " mu =", mu, " x - target =", err, " dx/dmu =", r.b)
        if abs(err) < 1e-5 or r.b == 0:
            break
        mu = mu - err / r.b
    print("recovered mu =", mu, " error vs truth:", abs(mu - true_mu))
    print()
    recover_boxes()
