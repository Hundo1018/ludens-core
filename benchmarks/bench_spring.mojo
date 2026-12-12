"""ROADMAP 17.108 (#171): cost of a damped-spring step and an inertial blend.

N springs on 3D vectors, one step each per frame (dt 1/60). Rows: `spring_damp` (the critical spring in
`camera_math`, the baseline; its half-life varies per spring, or the compiler hoists its `exp` out of the loop); `Spring[4].step` (coefficients computed per call: one exp, plus sin and cos when
underdamped); `Spring[4].apply` with one `SpringStep` shared by all N (what a system with one tuning does);
`InertialBlend[4].offset` (Bollo's quintic per lane).
"""

from std.time import perf_counter_ns
from harness.bench import BenchTable
from geometry.vec import Real, Vec3
from procedural.camera_math import spring_damp
from procedural.spring import Spring, SpringStep, InertialBlend

comptime DT: Real = 1.0 / 60.0
comptime FRAMES = 60


def _springs(n: Int, zeta: Real) raises -> List[Spring[4]]:
    var out = List[Spring[4]]()
    for i in range(n):
        var s = Spring[4](3, zeta, Vec3(Real(i % 7), 0, Real(i % 3), 0))
        s.retarget(Vec3(0, 1, 0, 0))
        out.append(s^)
    return out^


def main() raises:
    var t = BenchTable("Springs: one 3D step per spring per frame (ns per spring-step)")
    for n in [1000, 10000]:
        var xs = List[Vec3]()
        var vs = List[Vec3]()
        for i in range(n):
            xs.append(Vec3(Real(i % 7), 0, Real(i % 3), 0))
            vs.append(Vec3(0, 0, 0, 0))
        var t0 = Int(perf_counter_ns())
        for _ in range(FRAMES):
            for i in range(n):
                var r = spring_damp(xs[i], vs[i], Vec3(0, 1, 0, 0), 0.2 + Real(i % 4) * 0.01, DT)
                xs[i] = r[0]
                vs[i] = r[1]
        t.add("spring_damp (critical)", n, "step", Int(perf_counter_ns()) - t0, FRAMES * n)
        for zi in range(2):
            var zeta = Real(0.3) if zi == 0 else Real(1)
            var ss = _springs(n, zeta)
            t0 = Int(perf_counter_ns())
            for _ in range(FRAMES):
                for i in range(n):
                    ss[i].step(DT)
            t.add("Spring.step zeta " + String(zeta), n, "step", Int(perf_counter_ns()) - t0, FRAMES * n)
            ss = _springs(n, zeta)
            t0 = Int(perf_counter_ns())
            for _ in range(FRAMES):
                var k = SpringStep(ss[0].omega, zeta, DT)
                for i in range(n):
                    ss[i].apply(k)
            t.add("Spring.apply shared zeta " + String(zeta), n, "step", Int(perf_counter_ns()) - t0, FRAMES * n)
        var bs = List[InertialBlend[4]]()
        for i in range(n):
            var b = InertialBlend[4]()
            b.start(Vec3(Real(i % 5), 1, 0, 0), Vec3(1, 0, 0, 0), Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0), 2.0)
            bs.append(b^)
        var acc = Vec3(0, 0, 0, 0)
        t0 = Int(perf_counter_ns())
        for _ in range(FRAMES):
            for i in range(n):
                bs[i].advance(DT)
                acc += bs[i].offset()
        t.add("InertialBlend.offset", n, "eval", Int(perf_counter_ns()) - t0, FRAMES * n)
        if acc[0] == 12345:
            print("")  # keep acc live
    t.print_report()
