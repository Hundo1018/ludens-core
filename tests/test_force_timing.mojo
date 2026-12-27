# tier: integration
"""When `add_force` acts within a step, and what follows from it (#432).

The force of a step is given whole before the first substep; gravity is spread over the substeps.
  spring   a force worked out from the position keeps its amplitude (spread over the substeps it grows without end).
  hover    a force that cancels gravity: the body rises by g dt (1 - 1/substeps) / 2; with gravity scale 0 it stays."""

from geometry.vec import Real, Vec3
from harness.runner import Suite
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig
from std.math import abs, max

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)


def _scene(at: Vec3) raises -> ContactScene6[QuatBody6]:
    var sc = ContactScene6[QuatBody6]()
    var id = sc.add(QuatBody6.at_rest(at, Inertia3.box(2, 0.5, 0.5, 0.5)), Vec3(0.5, 0.5, 0.5, 0), False)
    sc.set_sleep_thresholds(id, 0, 0)
    return sc^


def main() raises:
    var s = Suite("force_timing")
    for hz in [Real(0.5), 1, 2, 4]:
        for sub in [1, 4, 8]:
            var cfg = SolverConfig()
            cfg.substeps = sub
            var sc = _scene(Vec3(1, 0, 0, 0))
            var id = sc.bset.id_of(0)
            var w = Real(6.283185307179586) * hz
            var last = Real(0)
            for k in range(3600):
                sc.add_force(id, sc.pose(id).pos * (-2 * w * w))
                sc.step(DT, Vec3(0, 0, 0, 0), cfg)
                if k >= 3480:
                    last = max(last, abs(sc.pose(id).pos[0]))
            s.check(abs(last - 1) < 0.05, "a " + String(hz) + " Hz spring after 60 s, " + String(sub) + " substeps: the amplitude it began with")
    for sub in [1, 2, 4, 8]:
        var cfg = SolverConfig()
        cfg.substeps = sub
        var held = _scene(Vec3(0, 5, 0, 0))
        var free = _scene(Vec3(0, 5, 0, 0))
        var a = held.bset.id_of(0)
        var b = free.bset.id_of(0)
        free.set_gravity_scale(b, 0)
        for _ in range(600):
            held.add_force(a, Vec3(0, 2 * 9.8, 0, 0))
            held.step(DT, G, cfg)
            free.step(DT, G, cfg)
        var rise = 9.8 * DT * (1 - 1 / Real(sub)) / 2 * 10
        s.almost(Float64(held.pose(a).pos[1]), Float64(5 + rise), "force against gravity, " + String(sub) + " substeps: the rise the docstring gives", tol=2e-3)
        s.check(free.pose(b).pos[1] == 5, "gravity scale 0: exactly where it was")
    s.finish()
