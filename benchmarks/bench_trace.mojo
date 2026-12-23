# bench-defines: -D LUDENS_TRACE
"""ROADMAP 17.10: trace span overhead, enabled against disabled, in ONE process.

`scripts/run_benchmarks.sh` runs this file with `-D LUDENS_TRACE` (the
`# bench-defines:` line above), so spans are compiled in and the run-time
`TraceBuffer.enabled` switch (17.80) picks the path. Each table pairs the two
paths in interleaved rounds (alternating which goes first) and reports the
median of the per-round ratios,
so the ratio does not carry the +-15 % drift seen between two processes on the
same machine (the 2026-09-29 progress note of 17.10).

  (a) spans around synthetic work of 0, 200, 2,000 and 20,000 ops: the fixed
      cost of one span (open + close + one event in a ring buffer) and what it
      is as a fraction of the work it wraps.
  (b) `ContactScene6` steps (5 spans and one counter sample per step) on 256
      and 1,024 resting boxes that never sleep, and a 1,000-box pile falling
      onto a floor. The two scenes of a pair are stepped alike, and their
      final snapshots are compared byte for byte: tracing must not change the
      simulation.
  (c) one million spans through a 4,096-event ring, and spans nested 64 deep.

Run: `mojo run -D LUDENS_TRACE -I build benchmarks/bench_trace.mojo`.
"""

from std.benchmark import keep
from std.math import sqrt
from harness.bench import BenchTable, now
from diag.level import TRACE_ON
from diag.trace import TraceBuffer
from geometry.vec import Real, Vec3
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig
from physics.serialize import scene_to_bytes

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)
comptime SPANS = 2000
comptime ROUNDS = 41


def _work(mut acc: Int, base: Int, count: Int):
    for i in range(count):
        acc += (base + i) * (base + i) % 97


def _pct(r: Float64) -> String:
    var h = Int((r - 1.0) * 10000.0 + (0.5 if r >= 1.0 else -0.5))  # hundredths of a percent
    var sign = "-" if h < 0 else ""
    var a = -h if h < 0 else h
    var frac = ("0" if a % 100 < 10 else "") + String(a % 100)
    return sign + String(a // 100) + "." + frac + " %"


@fieldwise_init
struct _AB(Copyable, Movable):
    var a_ns: Int  # minimum over the rounds
    var b_ns: Int
    var median: Float64  # median of the per-round ratios b / a
    var lo: Float64
    var hi: Float64


def _ab[FA: def () -> None, FB: def () -> None](a: FA, b: FB, rounds: Int) -> _AB:
    """Interleaved A/B like `harness.bench.measure_ab` (alternating which side
    runs first), but reporting the MEDIAN of the per-round ratios: on a shared
    host one stalled round moves the minimum of one side, not the median."""
    for _ in range(3):
        a()
        b()
    var best_a = Int.max
    var best_b = Int.max
    var q = List[Float64]()
    for r in range(rounds):
        var ta: Int
        var tb: Int
        if r % 2 == 0:
            var t0 = now()
            a()
            var t1 = now()
            b()
            var t2 = now()
            ta = t1 - t0
            tb = t2 - t1
        else:
            var t0 = now()
            b()
            var t1 = now()
            a()
            var t2 = now()
            tb = t1 - t0
            ta = t2 - t1
        best_a = min(best_a, ta)
        best_b = min(best_b, tb)
        q.append(Float64(tb) / Float64(max(ta, 1)))
    sort(q)
    return _AB(best_a, best_b, q[len(q) // 2], q[0], q[len(q) - 1])


def _span_table(mut lines: List[String]) raises:
    var t = BenchTable("trace (17.10): 2,000 spans around synthetic work, enabled vs disabled, interleaved")
    for work in [0, 200, 2000, 20000]:
        var on = TraceBuffer(4096)
        on.ring = True
        var off = TraceBuffer(4096)
        off.ring = True
        off.enabled = False
        var acc_a = 0
        var acc_b = 0

        def a() {mut off, mut acc_a, imm work}:
            for s in range(SPANS):
                off.begin("phase")
                _work(acc_a, s, work)
                off.end()

        def b() {mut on, mut acc_b, imm work}:
            for s in range(SPANS):
                on.begin("phase")
                _work(acc_b, s, work)
                on.end()

        var r = _ab(a, b, ROUNDS)
        keep(acc_a + acc_b)
        t.add("disabled, work " + String(work), SPANS, "span", r.a_ns, SPANS)
        t.add("enabled, work " + String(work), SPANS, "span", r.b_ns, SPANS)
        var per_span = Float64(r.a_ns) / Float64(SPANS) * (r.median - 1.0)
        lines.append(
            "| " + String(work) + " | " + String(Int(per_span + 0.5)) + " | " + _pct(r.median)
            + " | " + _pct(r.lo) + " .. " + _pct(r.hi) + " |"
        )
    t.print_report()


def _resting(n: Int) raises -> ContactScene6[QuatBody6]:
    var sc = ContactScene6[QuatBody6]()
    var side = Int(sqrt(Float64(n))) + 1
    var hw = Real(side) * 0.4 + 2
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, hw, 0.5, hw)), Vec3(hw, 0.5, hw, 0), True)
    for i in range(n):
        var x = Real(i % side) * 0.6 - Real(side) * 0.3
        var z = Real(i // side) * 0.6 - Real(side) * 0.3
        var id = sc.add(QuatBody6.at_rest(Vec3(x, 0.2, z, 0), Inertia3.box(1, 0.2, 0.2, 0.2)), Vec3(0.2, 0.2, 0.2, 0), False)
        sc.set_can_sleep(id, False)
    return sc^


def _pile(n: Int) raises -> ContactScene6[QuatBody6]:
    """`n` boxes in a 10 x 10 column grid, layered upward, dropped together."""
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 12, 0.5, 12)), Vec3(12, 0.5, 12, 0), True)
    for i in range(n):
        var col = i % 100
        var layer = i // 100
        var x = Real(col % 10) * 0.55 - 2.5 + Real(layer % 2) * 0.1
        var z = Real(col // 10) * 0.55 - 2.5
        var y = Real(0.3) + Real(layer) * 0.5
        _ = sc.add(QuatBody6.at_rest(Vec3(x, y, z, 0), Inertia3.box(1, 0.2, 0.2, 0.2)), Vec3(0.2, 0.2, 0.2, 0), False)
    return sc^


def _scene_pair(mut t: BenchTable, mut lines: List[String], label: String, bodies: Int, var sa: ContactScene6[QuatBody6], var sb: ContactScene6[QuatBody6], warm: Int) raises:
    sa.trace = TraceBuffer(4096)
    sa.trace.ring = True
    sa.trace.enabled = False
    sb.trace = TraceBuffer(4096)
    sb.trace.ring = True
    var cfg = SolverConfig()
    cfg.broadphase = True
    for _ in range(warm):
        sa.step(DT, G, cfg)
        sb.step(DT, G, cfg)

    def a() {mut sa, imm cfg}:
        sa.step(DT, G, cfg)

    def b() {mut sb, imm cfg}:
        sb.step(DT, G, cfg)

    var r = _ab(a, b, ROUNDS)
    var same = scene_to_bytes(sa) == scene_to_bytes(sb)
    if not same:
        raise Error("bench_trace: tracing changed the simulation (" + label + ")")
    var spans = len(sb.trace.events) + sb.trace.dropped
    t.add("disabled, " + label, bodies, "step", r.a_ns, 1)
    t.add("enabled, " + label, bodies, "step", r.b_ns, 1)
    lines.append(
        "| " + label + " | " + String(spans) + " | " + String(Int(Float64(r.a_ns) / 1000.0 + 0.5)) + " | " + _pct(r.median)
        + " | " + _pct(r.lo) + " .. " + _pct(r.hi) + " | " + ("yes" if same else "NO") + " |"
    )


def _scene_table(mut lines: List[String]) raises:
    var t = BenchTable("trace (17.10): ContactScene6 step, enabled vs disabled, interleaved (best of 41 rounds)")
    for n in [256, 1024]:
        _scene_pair(t, lines, String(n) + " resting boxes", n + 1, _resting(n), _resting(n), 60)
    _scene_pair(t, lines, "1000-box pile falling", 1001, _pile(1000), _pile(1000), 30)
    t.print_report()


def _extreme_table() raises:
    var t = BenchTable("trace (17.10): extreme span counts")
    comptime M = 1_000_000
    var ring = TraceBuffer(4096)
    ring.ring = True
    var t0 = now()
    for _ in range(M):
        ring.begin("s")
        ring.end()
    var t1 = now()
    if len(ring.events) != 4096 or ring.dropped != M - 4096:
        raise Error("bench_trace: ring kept " + String(len(ring.events)) + " dropped " + String(ring.dropped))
    t.add("1e6 spans into a 4,096 ring", M, "span", t1 - t0, M)

    comptime DEPTH = 64
    comptime FRAMES = 2000
    var deep = TraceBuffer(4096)
    deep.ring = True
    var t2 = now()
    for _ in range(FRAMES):
        for _ in range(DEPTH):
            deep.begin("nested")
        for _ in range(DEPTH):
            deep.end()
    var t3 = now()
    t.add("spans nested 64 deep", DEPTH * FRAMES, "span", t3 - t2, DEPTH * FRAMES)
    t.print_report()


def main() raises:
    if not TRACE_ON:
        print("bench_trace: built without -D LUDENS_TRACE, spans are compiled out; nothing to measure")
        return
    var span_lines = List[String]()
    _span_table(span_lines)
    print("### trace (17.10): span overhead summary (median of 41 per-round ratios enabled / disabled, and their range)\n")
    print("| work per span (ops) | ns per span (median) | overhead (median) | per-round range |")
    print("|---:|---:|---:|---|")
    for l in span_lines:
        print(l)
    print()

    var scene_lines = List[String]()
    _scene_table(scene_lines)
    print("### trace (17.10): solver step overhead summary\n")
    print("| scene | spans recorded | µs per step (disabled, best) | overhead (median) | per-round range | same snapshot |")
    print("|---|---:|---:|---:|---|---|")
    for l in scene_lines:
        print(l)
    print()

    _extreme_table()
