# tier: integration
"""Stacked boxes that land together stay stacked (#398).

A single column of 0.2 m cubes falls from 1 m, some with a speed to start with,
and lands. The blow goes up the column while the step is solved: at its start
only the lowest box closes on something. A contact on its way that was solved
point by point turned its boxes, and the column fell.

Each column is dropped straight, and with every box moved by up to 0.1 mm to a
side of its own. A column of 20 is not held to stand: with boxes 0.1 mm off it
falls at 12 m/s also when every contact is solved with its points together, so
that is the column and not the solver."""

from harness.runner import Suite
from geometry.vec import Real, Vec3
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from physics.solver_config import ContactSolve, SolverConfig
from scheduler.rng import SplitMix64
from std.math import abs, max, sqrt

comptime DT: Real = 1.0 / 60.0


def _aside(n: Int, v: Real, off: Real, seed: Int, cfg: SolverConfig) raises -> Real:
    """How far to the side the farthest box is after 5 s."""
    var rng = SplitMix64.seeded(UInt64(seed))
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 20, 1, 20)), Vec3(20, 1, 20, 0), True)
    for k in range(n):
        var x = (Real(rng.next_f32()) * 2 - 1) * off
        var z = (Real(rng.next_f32()) * 2 - 1) * off
        var b = QuatBody6.at_rest(Vec3(x, 1.1 + 0.2 * Real(k), z, 0), Inertia3.box(1, 0.1, 0.1, 0.1))
        b.vel = Vec3(0, -v, 0, 0)
        _ = sc.add(b^, Vec3(0.1, 0.1, 0.1, 0), False)
    for _ in range(300):
        sc.step(DT, Vec3(0, -9.8, 0, 0), cfg)
    var far = Real(0)
    for k in range(n):
        var p = sc.bset.bodies[k + 1].position()
        far = max(far, max(abs(p[0]), abs(p[2])))
    return far


def main() raises:
    var s = Suite("landing_stack")
    for n in [5, 10]:
        for v in [Real(0), 2, 4, 8, 16]:
            var straight = _aside(n, v, 0, 0, SolverConfig())
            var mean = Real(0)
            var worst = Real(0)
            var fell = 0
            for seed in range(8):
                var d = _aside(n, v, 1e-4, seed, SolverConfig())
                mean += d / 8
                worst = max(worst, d)
                fell += 1 if d > 0.1 else 0
            var hits = sqrt(v * v + 2 * 9.8)
            print("  ", n, "boxes landing at", hits, "m/s: aside by", straight * 1000, "mm; 0.1 mm off: mean", mean * 1000, "worst", worst * 1000)
            var tag = String(n) + " boxes, " + String(v) + " m/s more"
            if n == 10 and v == 16:
                # at the edge: 2.4 cm on average with every contact solved so
                s.check(straight < 0.1 and fell <= 2, tag + ": at least 6 of 8 stand, " + String(fell) + " fell")
            else:
                # (one column alone is a throw of the dice: 10 boxes at 6 m/s stood 1.01 cm aside)
                s.check(straight < 0.015 and mean < 0.01, tag + ": within 1 cm of where they were, on average")
    # the control: without the rule the same column falls
    var off = SolverConfig()
    off.block_hit_speed = 0
    s.check(_aside(10, 8, 0, 0, off) > 0.1, "point by point the column falls")
    s.finish()
