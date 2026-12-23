"""ROADMAP 17.49: cost of the step-impulse report.

N boxes resting on one floor (N contacts, 120 warm-up steps, then 30 timed).
The accumulation runs every step: the substep-sum estimator adds each
pair's impulses after every substep's relax sweep, the last-substep one only
after the last. Events on adds the payload fill (one dict lookup per event).
The 100,000-contact rows run 7 rounds; "for 100 boxes" reports only the pairs of
100 flagged boxes (`set_contact_reporting`).
"""

from std.math import sqrt
from std.time import perf_counter_ns
from harness.bench import BenchTable, measure_ab
from geometry.vec import Real, Vec3
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig, ImpulseEstimate

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)
comptime STEPS = 30


def _scene(n: Int, events: Bool) raises -> ContactScene6[QuatBody6]:
    var sc = ContactScene6[QuatBody6]()
    var side = Int(sqrt(Float64(n))) + 1
    var hw = Real(side) * 0.4 + 2
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, hw, 0.5, hw)), Vec3(hw, 0.5, hw, 0), True)
    for i in range(n):
        var x = Real(i % side) * 0.6 - Real(side) * 0.3
        var z = Real(i // side) * 0.6 - Real(side) * 0.3
        var id = sc.add(QuatBody6.at_rest(Vec3(x, 0.2, z, 0), Inertia3.box(1, 0.2, 0.2, 0.2)), Vec3(0.2, 0.2, 0.2, 0), False)
        sc.set_can_sleep(id, False)
    sc.events_on = events
    return sc^


def _cfg(est: ImpulseEstimate) -> SolverConfig:
    var cfg = SolverConfig()
    cfg.impulse_estimator = est
    cfg.broadphase = True
    return cfg^


def _run(n: Int, events: Bool, est: ImpulseEstimate) raises -> Int:
    var sc = _scene(n, events)
    var cfg = _cfg(est)
    for _ in range(120):
        sc.step(DT, G, cfg)
    var t0 = Int(perf_counter_ns())
    for _ in range(STEPS):
        sc.step(DT, G, cfg)
    return Int(perf_counter_ns()) - t0


def _versus(
    name: String, mut sa: ContactScene6[QuatBody6], ca: SolverConfig, mut sb: ContactScene6[QuatBody6], cb: SolverConfig,
    n: Int, warm: Int, rounds: Int,
) raises:
    """One row: both scenes stepped in turn in one process (17.83 `measure_ab`)."""
    for _ in range(warm):
        sa.step(DT, G, ca)
        sb.step(DT, G, cb)

    def a() {mut sa, imm ca}:
        sa.step(DT, G, ca)

    def b() {mut sb, imm cb}:
        sb.step(DT, G, cb)

    var r = measure_ab(a, b, rounds=rounds)
    print("|", name, "|", n, "|", r.a_ns, "|", r.b_ns, "|", r.ratio(), "|", r.ratio_lo, "-", r.ratio_hi, "|", r.resolved(), "|")


def main() raises:
    var t = BenchTable("Step-impulse report (17.49): resting boxes, N contacts")
    for n in [256, 1024]:
        t.add("substep sum, events off", n, "step", _run(n, False, ImpulseEstimate.substep_sum), STEPS)
        t.add("last substep, events off", n, "step", _run(n, False, ImpulseEstimate.last_substep), STEPS)
        t.add("substep sum, events on", n, "step", _run(n, True, ImpulseEstimate.substep_sum), STEPS)
    t.print_report()

    # The sum estimator does three more accumulation passes per step than the
    # last-substep one; events on adds the payload of every contact.
    print("### Interleaved A / B\n")
    print("| A vs B | N | A ns/step | B ns/step | B / A | per-round range | resolved |")
    print("|---|---:|---:|---:|---:|---|---|")
    var last = _cfg(ImpulseEstimate.last_substep)
    var total = _cfg(ImpulseEstimate.substep_sum)
    var sa = _scene(1024, False)
    var sb = _scene(1024, False)
    _versus("last substep vs substep sum", sa, last, sb, total, 1024, 120, 21)
    comptime N = 100_000
    var off = _scene(N, False)
    var on = _scene(N, True)
    _versus("events off vs on", off, total, on, total, N, 5, 7)
    for i in range(100):
        on.set_contact_reporting(on.bset.id_of(1 + i * (N // 100)), True)
    _versus("events off vs on for 100 boxes", off, total, on, total, N, 2, 7)
