"""ROADMAP 2.1 / 2.2: solver variants on one table, and what warm starting buys.

The 2.1 gate asks for the Solver2D comparison: the same scenes through each
solver, stability and cost in one table. The 2-D ContactSolver seam that the
gate named was deleted on 2026-09-29 (user decision, ROADMAP 17.0 series), so
the four rows are the solver choices `ContactScene6` has now:

  plain PGS         `ContactScene6.step(dt, g, iters=8)`: impulse
                    Gauss-Seidel on contacts, no soft constraints, no
                    substeps, no joints (chain rows are n/a)
  soft PGS 1 x 8    `SolverConfig` with 1 substep and 8 iterations
  soft step 4 x 2   the default (17.100 item 4): 4 substeps, 2 iterations
  soft step 8 x 1   8 substeps, 1 iteration (the "small steps" end)
  block 4 x 2       the default with `contact_solver = CONTACT_BLOCK` (17.50):
                    a manifold's points solved together

Scenes (built by functions so they can move to `World[3]`, 17.107):

  tower 10          ten 0.5 m boxes stacked, live rotation, 1000 steps: the
                    largest height error (soft contacts sag), the top box's
                    lateral drift, and whether every box is still on the one
                    below (|dx|, |dz| < 0.25 m)
  mass ratio 100:1  a 200 kg box on a 2 kg box on the floor, 600 steps:
                    how far the light box is pressed into the floor
  long chain        30 links 0.5 m apart (boxes 0.44 m long, so neighbours
                    do not touch) with ball joints, hung from a static
                    anchor and released horizontally, a 10 kg weight on a
                    1 kg-link chain end, 600 steps: largest joint gap during
                    the swing and at the end

Table 2 (2.2): warm starting on and off. Off = the cross-frame impulse cache
(`ContactScene6.cache`, joint accumulators) is cleared before every step;
one substep, so `iters` is the whole iteration budget of a step. The tower's
sag after 300 steps for 1..128 iterations. The soft contacts settle at a
sag of about 3 cm whatever the solver (table 1), so the measure is the
fewest iterations that bring the sag within 1 cm of the warm-started
128-iteration value; a sag of metres means the tower fell.
"""

from std.math import sqrt, sin, cos
from harness.bench import now
from geometry.vec import Real, Vec3
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6, Joint6
from physics.solver_config import SolverConfig, CONTACT_BLOCK

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)


def tower(n: Int) raises -> ContactScene6[QuatBody6]:
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 10, 1, 10)), Vec3(10, 1, 10, 0), True)
    var bi = Inertia3.box(2, 0.25, 0.25, 0.25)
    for i in range(n):
        _ = sc.add(QuatBody6.at_rest(Vec3(0, 0.3 + 0.52 * Real(i), 0, 0), bi), Vec3(0.25, 0.25, 0.25, 0), False)
    return sc^


def mass_ratio() raises -> ContactScene6[QuatBody6]:
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 10, 1, 10)), Vec3(10, 1, 10, 0), True)
    _ = sc.add(QuatBody6.at_rest(Vec3(0, 0.26, 0, 0), Inertia3.box(2, 0.25, 0.25, 0.25)), Vec3(0.25, 0.25, 0.25, 0), False)
    _ = sc.add(QuatBody6.at_rest(Vec3(0, 0.78, 0, 0), Inertia3.box(200, 0.25, 0.25, 0.25)), Vec3(0.25, 0.25, 0.25, 0), False)
    return sc^


def chain(links: Int) raises -> ContactScene6[QuatBody6]:
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, 20, 0, 0), Inertia3.box(1, 0.05, 0.05, 0.05)), Vec3(0.05, 0.05, 0.05, 0), True)
    for i in range(links):
        var m = Real(10) if i == links - 1 else Real(1)
        var c = Vec3(0.25 + 0.5 * Real(i), 20, 0, 0)
        _ = sc.add(QuatBody6.at_rest(c, Inertia3.box(m, 0.22, 0.04, 0.04)), Vec3(0.22, 0.04, 0.04, 0), False)
        var la = Vec3(0, 0, 0, 0) if i == 0 else Vec3(0.25, 0, 0, 0)
        _ = sc.add_joint(Joint6.ball(i, i + 1, la, Vec3(-0.25, 0, 0, 0)))
    return sc^


def joint_gap(sc: ContactScene6[QuatBody6]) -> Float64:
    var worst = Float64(0)
    for k in range(len(sc.joints)):
        ref j = sc.joints[k]
        var d = sc.bset.bodies[j.a].act(j.la) - sc.bset.bodies[j.b].act(j.lb)
        worst = max(worst, Float64(sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2])))
    return worst


def _cfg(variant: Int) -> SolverConfig:
    var c = SolverConfig()
    if variant == 1:
        c.substeps = 1
        c.iters = 8
    elif variant == 3:
        c.substeps = 8
        c.iters = 1
    elif variant == 4:
        c.contact_solver = CONTACT_BLOCK
    return c^


def _step(mut sc: ContactScene6[QuatBody6], variant: Int, cfg: SolverConfig):
    if variant == 0:
        sc.step(DT, G, 8)
    else:
        sc.step(DT, G, cfg)


def _fmt(x: Float64) -> String:
    """Three significant digits."""
    if x == 0:
        return "0"
    var e = 0
    var a = abs(x)
    while a >= 10:
        a /= 10
        e += 1
    while a < 1:
        a *= 10
        e -= 1
    var m = Int(a * 100 + 0.5)
    if m >= 1000:
        m = 100
        e += 1
    var s = String(m // 100) + "." + ("0" if m % 100 < 10 else "") + String(m % 100)
    return ("-" if x < 0 else "") + s + ("e" + String(e) if e != 0 else "")


def main() raises:
    var names = ["plain PGS (8 iters)", "soft PGS 1 x 8", "soft step 4 x 2 (default)", "soft step 8 x 1", "block 4 x 2"]
    print("### Solver variants on one table (2.1): stability and cost\n")
    print("| solver | tower 10: max height err (m) | top drift (m) | standing | µs/step | 100:1: light box sink (m) | µs/step | chain 30: max gap in swing (m) | gap at end (m) | µs/step |")
    print("|---|---:|---:|---|---:|---:|---:|---:|---:|---:|")
    for v in range(5):
        var cfg = _cfg(v)
        var tw = tower(10)
        var t0 = now()
        for _ in range(1000):
            _step(tw, v, cfg)
        var t_tower = Float64(now() - t0) / 1000.0 / 1000.0
        var herr = Float64(0)
        var standing = True
        for i in range(10):
            var p = tw.bset.bodies[i + 1].position()
            herr = max(herr, abs(Float64(p[1]) - (0.25 + 0.5 * Float64(i))))
            if i > 0:
                var q = tw.bset.bodies[i].position()
                if abs(Float64(p[0] - q[0])) > 0.25 or abs(Float64(p[2] - q[2])) > 0.25 or Float64(p[1] - q[1]) < 0.25:
                    standing = False
        var top = tw.bset.bodies[10].position()
        var drift = Float64(sqrt(top[0] * top[0] + top[2] * top[2]))

        var mr = mass_ratio()
        t0 = now()
        for _ in range(600):
            _step(mr, v, cfg)
        var t_mr = Float64(now() - t0) / 600.0 / 1000.0
        var sink = 0.25 - Float64(mr.bset.bodies[1].position()[1])

        var line = "| " + names[v] + " | " + _fmt(herr) + " | " + _fmt(drift) + " | " + ("yes" if standing else "NO") + " | " + _fmt(t_tower)
        line += " | " + _fmt(sink) + " | " + _fmt(t_mr)
        if v == 0:
            line += " | n/a (no joints) | n/a | n/a |"
        else:
            var ch = chain(30)
            var worst = Float64(0)
            t0 = now()
            for _ in range(600):
                _step(ch, v, cfg)
                worst = max(worst, joint_gap(ch))
            var t_ch = Float64(now() - t0) / 600.0 / 1000.0
            line += " | " + _fmt(worst) + " | " + _fmt(joint_gap(ch)) + " | " + _fmt(t_ch) + " |"
        print(line)
    print()

    print("### Warm starting on / off (2.2): tower of 10, one substep, sag after 300 steps (m)\n")
    print("| iterations | warm start on | warm start off |")
    print("|---:|---:|---:|")
    var ref_sag = Float64(0)
    var rcfg = SolverConfig()
    rcfg.substeps = 1
    rcfg.iters = 128
    var rt = tower(10)
    for _ in range(300):
        rt.step(DT, G, rcfg)
    for i in range(10):
        ref_sag = max(ref_sag, (0.25 + 0.5 * Float64(i)) - Float64(rt.bset.bodies[i + 1].position()[1]))
    var first_on = -1
    var first_off = -1
    for it in [1, 2, 4, 8, 16, 32, 64, 128]:
        var res = List[Float64]()
        for warm in [True, False]:
            var cfg = SolverConfig()
            cfg.substeps = 1
            cfg.iters = it
            var tw = tower(10)
            for _ in range(300):
                if not warm:
                    tw.cache.clear()
                tw.step(DT, G, cfg)
            var sag = Float64(0)
            for i in range(10):
                sag = max(sag, (0.25 + 0.5 * Float64(i)) - Float64(tw.bset.bodies[i + 1].position()[1]))
            res.append(sag)
            if abs(sag - ref_sag) < 0.01:
                if warm and first_on < 0:
                    first_on = it
                if not warm and first_off < 0:
                    first_off = it
        print("|", it, "|", _fmt(res[0]), "|", _fmt(res[1]), "|")
    print()
    print("converged sag (warm start, 128 iterations):", _fmt(ref_sag), "m; fewest iterations within 1 cm of it: warm start on", first_on, ", off", ("> 128" if first_off < 0 else String(first_off)))
    print()
