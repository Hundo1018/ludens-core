"""6-DOF rigid dynamics: representation cost + integrator quality.

Table 1 — ns/step of the two parity representations (`QuatBody6` vs
`ScrewBody6`, same physics; see `test_rigid6`) and the three spin integrators.
Table 2 — Dzhanibekov (intermediate-axis tumble) energy/momentum drift after
1e5 steps: what each integrator's cost buys in conservation quality.
Table 3 — the same tumble to 1e6 steps (ROADMAP 1.3 / 4.1 gate): the drift
curve of all four integrators, sampled at 1, 2, 5 x 10^k steps, plus the
largest |E/E0 - 1| seen at any step. `scripts/drift_plot.py` draws the
table as one log-log figure (`docs/figures/dzhanibekov-drift.svg`).
"""

from std.benchmark import keep
from std.math import sqrt
from harness.bench import BenchTable, measure
from geometry.vec import Real, Vec3
from geometry.quat import Quat
from geometry.motor import Motor3
from geometry.galie import Screw3
from physics.rigid6 import Inertia3, QuatBody6, ScrewBody6
from physics.integrator6 import (
    EulerSpin,
    Rk2Spin,
    MidpointSpin,
    LgvciSpin,
    SpinIntegrator,
    run_spin,
    spin_energy,
    spin_momentum_world,
)

comptime STEPS = 100000
comptime LONG = 1_000_000


def _checkpoints() -> List[Int]:
    var c = List[Int]()
    var k = 1
    while k <= LONG:
        for m in [1, 2, 5]:
            if m * k <= LONG and m * k >= 10:
                c.append(m * k)
        k *= 10
    return c^


def _curve[I: SpinIntegrator](w0: Vec3, ibox: Inertia3, cps: List[Int]) -> List[Float64]:
    """Energy drift at each checkpoint, then |L| drift at each checkpoint, then
    max |E/E0 - 1| over all steps (one list: 2 * len(cps) + 1 values)."""
    var e0 = Float64(spin_energy(w0, ibox))
    var l0v = spin_momentum_world(Motor3.identity(), w0, ibox)
    var l0 = Float64(sqrt(l0v[0] * l0v[0] + l0v[1] * l0v[1] + l0v[2] * l0v[2]))
    var pose = Motor3.identity()
    var w = w0
    var de = List[Float64]()
    var dl = List[Float64]()
    var emax = Float64(0)
    var next = 0
    for step in range(1, LONG + 1):
        var r = I.step(pose, w, ibox, DT)
        pose = r[0]
        w = r[1]
        var e = abs(Float64(spin_energy(w, ibox)) / e0 - 1.0)
        if e > emax:
            emax = e
        if next < len(cps) and step == cps[next]:
            var lv = spin_momentum_world(pose, w, ibox)
            de.append(e)
            dl.append(abs(Float64(sqrt(lv[0] * lv[0] + lv[1] * lv[1] + lv[2] * lv[2])) / l0 - 1.0))
            next += 1
    for v in dl:
        de.append(v)
    de.append(emax)
    return de^
comptime DT: Real = 0.001


def main() raises:
    var t = BenchTable("6-DOF rigid body: representation & integrator cost")
    var ibox = Inertia3.box(1, 0.1, 0.3, 0.6)
    var grav = Vec3(0, -9.8, 0, 0)

    var qb = QuatBody6(
        Vec3(0, 0, 0, 0), Quat.identity(), Vec3(1, 0, 0, 0), Vec3(0.3, 2, 0.4, 0), ibox
    )

    def bench_quat() {mut qb, imm grav}:
        for _ in range(STEPS):
            qb.step(DT, grav, Vec3(0, 0, 0, 0))
        keep(qb.pos[0])

    var ns_q = measure(bench_quat)
    t.add("QuatBody6 (world Newton-Euler)", 1, "step", ns_q, STEPS)

    var sb = ScrewBody6(Motor3.identity(), Screw3.zero(), ibox)
    sb.apply_impulse(Vec3(1, 0, 0, 0), Vec3(0, 0.5, 0, 0))

    def bench_screw() {mut sb, imm grav}:
        for _ in range(STEPS):
            sb.step(DT, grav, Vec3(0, 0, 0, 0))
        keep(sb.vel.b12)

    var ns_s = measure(bench_screw)
    t.add("ScrewBody6 (motor Lie-Poisson)", 1, "step", ns_s, STEPS)

    var w0 = Vec3(0.001, 3, 0.001, 0)

    def bench_euler() {imm w0, imm ibox}:
        var w = w0
        var r = run_spin[EulerSpin](Motor3.identity(), w, ibox, DT, STEPS)
        keep(r[1][0])

    def bench_rk2() {imm w0, imm ibox}:
        var w = w0
        var r = run_spin[Rk2Spin](Motor3.identity(), w, ibox, DT, STEPS)
        keep(r[1][0])

    def bench_mid() {imm w0, imm ibox}:
        var w = w0
        var r = run_spin[MidpointSpin](Motor3.identity(), w, ibox, DT, STEPS)
        keep(r[1][0])

    def bench_lgvci() {imm w0, imm ibox}:
        var w = w0
        var r = run_spin[LgvciSpin](Motor3.identity(), w, ibox, DT, STEPS)
        keep(r[1][0])

    t.add("EulerSpin", 1, "spin step", measure(bench_euler), STEPS)
    t.add("Rk2Spin", 1, "spin step", measure(bench_rk2), STEPS)
    t.add("MidpointSpin (implicit)", 1, "spin step", measure(bench_mid), STEPS)
    t.add("LgvciSpin (variational)", 1, "spin step", measure(bench_lgvci), STEPS)
    t.print_report()

    # Conservation quality: Dzhanibekov tumble drift after 1e5 steps.
    var e0 = Float64(spin_energy(w0, ibox))
    var l0v = spin_momentum_world(Motor3.identity(), w0, ibox)
    var l0 = Float64(sqrt(l0v[0] * l0v[0] + l0v[1] * l0v[1] + l0v[2] * l0v[2]))
    print("### Dzhanibekov drift after 1e5 steps (dt=0.001)")
    print("")
    print("| integrator | E/E0 - 1 | L/L0 - 1 |")
    print("|---|---:|---:|")

    var rese = run_spin[EulerSpin](Motor3.identity(), w0, ibox, DT, STEPS)
    var resr = run_spin[Rk2Spin](Motor3.identity(), w0, ibox, DT, STEPS)
    var resm = run_spin[MidpointSpin](Motor3.identity(), w0, ibox, DT, STEPS)
    var resv = run_spin[LgvciSpin](Motor3.identity(), w0, ibox, DT, STEPS)

    var names = [
        "EulerSpin",
        "Rk2Spin",
        "MidpointSpin (implicit)",
        "LgvciSpin (variational)",
    ]
    for i in range(4):
        var pose = rese[0]
        var w = rese[1]
        match i:
            case 1:
                pose = resr[0]
                w = resr[1]
            case 2:
                pose = resm[0]
                w = resm[1]
            case 3:
                pose = resv[0]
                w = resv[1]
            case _:
                pass
        var lv = spin_momentum_world(pose, w, ibox)
        var l = Float64(sqrt(lv[0] * lv[0] + lv[1] * lv[1] + lv[2] * lv[2]))
        print(
            "|",
            names[i],
            "|",
            Float64(spin_energy(w, ibox)) / e0 - 1.0,
            "|",
            l / l0 - 1.0,
            "|",
        )
    print("")

    # Table 3: the 1e6-step drift curve (1.3 / 4.1 gate).
    var cps = _checkpoints()
    var ce = _curve[EulerSpin](w0, ibox, cps)
    var cr = _curve[Rk2Spin](w0, ibox, cps)
    var cm = _curve[MidpointSpin](w0, ibox, cps)
    var cv = _curve[LgvciSpin](w0, ibox, cps)
    print("### Dzhanibekov drift curve to 1e6 steps (dt=0.001): |E/E0 - 1| and |L/L0 - 1|")
    print("")
    print("| steps | Euler E | RK2 E | Midpoint E | LGVCI E | Euler L | RK2 L | Midpoint L | LGVCI L |")
    print("|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
    var n = len(cps)
    for i in range(n):
        print(
            "|", cps[i], "|", ce[i], "|", cr[i], "|", cm[i], "|", cv[i],
            "|", ce[n + i], "|", cr[n + i], "|", cm[n + i], "|", cv[n + i], "|",
        )
    print("| max over all steps (E) |", ce[2 * n], "|", cr[2 * n], "|", cm[2 * n], "|", cv[2 * n], "| | | | |")
    print("")
