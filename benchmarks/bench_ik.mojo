"""IK solvers (ROADMAP 17.3): analytic two-bone, FABRIK and the solver with an
automatic-differentiation Jacobian on the same leg, and the last two against
chain length.

The two-bone rows are the seam (`test_ik` and `test_ik_ad` check they put the
ankle in the same place). The chain rows sweep joints at a fixed tolerance,
reporting the iterations needed as well as the time.
"""

from std.benchmark import keep
from std.time import perf_counter_ns
from harness.bench import BenchTable
from geometry.vec import Real, Vec3
from procedural.ik import two_bone, fabrik
from procedural.ik_ad import jacobian_ik, two_bone_grad

comptime ITERS = 2000


def main() raises:
    var t = BenchTable("IK: analytic two-bone, FABRIK and Jacobian solver; the last two vs chain length")
    var hip = Vec3(0, 1, 0, 0)
    var knee = Vec3(0, 0.55, 0.05, 0)
    var ankle = Vec3(0, 0.1, 0, 0)
    var t0 = Int(perf_counter_ns())
    for i in range(ITERS):
        var r = two_bone(hip, knee, ankle, Vec3(0.2, 0.3 + Real(i % 7) * 0.01, 0.3, 0), Vec3(0, 0.5, 1, 0))
        keep(r.end[0])
    t.add("two-bone analytic", 3, "solve", Int(perf_counter_ns()) - t0, ITERS)
    var t1 = Int(perf_counter_ns())
    var used = 0
    for i in range(ITERS):
        var leg = List[Vec3]()
        leg.append(hip)
        leg.append(knee)
        leg.append(ankle)
        used += fabrik(leg, Vec3(0.2, 0.3 + Real(i % 7) * 0.01, 0.3, 0), 64, 1e-4)
        keep(leg[2][0])
    t.add("two-bone by FABRIK (" + String(used // ITERS) + " iters avg)", 3, "solve", Int(perf_counter_ns()) - t1, ITERS)
    var t2 = Int(perf_counter_ns())
    used = 0
    for i in range(ITERS):
        var leg: List[Vec3] = [hip, knee, ankle]
        used += jacobian_ik(leg, Vec3(0.2, 0.3 + Real(i % 7) * 0.01, 0.3, 0), 64, 1e-4)
        keep(leg[2][0])
    t.add("two-bone by Jacobian (" + String(used // ITERS) + " iters avg)", 3, "solve", Int(perf_counter_ns()) - t2, ITERS)
    var t3 = Int(perf_counter_ns())
    for i in range(ITERS):
        var g = two_bone_grad(0.45, 0.45, hip, Vec3(0.2, 0.3 + Real(i % 7) * 0.01, 0.3, 0), Vec3(0, 0.5, 1, 0))
        keep(g.mid[0][0])
    t.add("two-bone analytic with its 8 gradients", 3, "solve", Int(perf_counter_ns()) - t3, ITERS)
    for n in [4, 8, 16, 32, 64]:
        var tn = Int(perf_counter_ns())
        var it_sum = 0
        for i in range(ITERS // 10):
            var ch = List[Vec3]()
            for j in range(n):
                ch.append(Vec3(0, Real(j) / Real(n), 0, 0))
            it_sum += fabrik(ch, Vec3(0.4, 0.5 + Real(i % 5) * 0.02, 0.2, 0), 64, 1e-4)
            keep(ch[n - 1][0])
        var tj = Int(perf_counter_ns())
        var jt_sum = 0
        for i in range(ITERS // 10):
            var ch = List[Vec3]()
            for j in range(n):
                ch.append(Vec3(0, Real(j) / Real(n), 0, 0))
            jt_sum += jacobian_ik(ch, Vec3(0.4, 0.5 + Real(i % 5) * 0.02, 0.2, 0), 64, 1e-4)
            keep(ch[n - 1][0])
        var dj = Int(perf_counter_ns()) - tj
        t.add("FABRIK chain (" + String(it_sum // (ITERS // 10)) + " iters avg)", n, "solve", tj - tn, ITERS // 10)
        t.add("Jacobian chain (" + String(jt_sum // (ITERS // 10)) + " iters avg)", n, "solve", dj, ITERS // 10)
    t.print_report()
