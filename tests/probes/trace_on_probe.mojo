"""Run by tests/test_trace_runtime.mojo with `-D LUDENS_TRACE` (ROADMAP
17.80): the run-time switch, ring mode, counter tracks and the
TRACE_DROPPED counter on a real solver step, the island fan-out as
worker tracks, and (17.10) that tracing does not change the simulation: a
traced and an untraced copy of a falling 64-box pile end in the same
snapshot bytes, and that snapshot's hash equals `TRACE_PARITY_HASH` (the
caller's hash of the same scene built WITHOUT `-D LUDENS_TRACE`). Also a
million spans through a ring and spans nested 10,000 deep. Exits non-zero on
failure."""

from harness.runner import Suite
from diag.level import TRACE_ON
from diag.trace import TraceBuffer
from diag.counters import TRACE_DROPPED
from geometry.vec import Real, Vec3
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig
from physics.serialize import scene_to_bytes
from std.os import getenv

comptime DT: Real = 1.0 / 60.0


def _pile_hash(traced: Bool) raises -> Tuple[UInt64, List[UInt8]]:
    """The scene `tests/test_trace_runtime.mojo` builds too: 64 boxes in four
    layers dropped on a floor, 120 steps. FNV-1a of the snapshot bytes."""
    var sc = ContactScene6[QuatBody6]()
    sc.trace = TraceBuffer(256)
    sc.trace.ring = True
    sc.trace.enabled = traced
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 6, 0.5, 6)), Vec3(6, 0.5, 6, 0), True)
    for i in range(64):
        var x = Real(i % 4) * 0.55 - 0.8 + Real((i // 16) % 2) * 0.1
        var z = Real((i // 4) % 4) * 0.55 - 0.8
        _ = sc.add(QuatBody6.at_rest(Vec3(x, 0.3 + Real(i // 16) * 0.5, z, 0), Inertia3.box(1, 0.2, 0.2, 0.2)), Vec3(0.2, 0.2, 0.2, 0), False)
    var cfg = SolverConfig()
    for _ in range(120):
        sc.step(DT, Vec3(0, -9.8, 0, 0), cfg)
    var bytes = scene_to_bytes(sc)
    var h: UInt64 = 14695981039346656037
    for b in bytes:
        h = (h ^ UInt64(b)) * 1099511628211
    return (h, bytes^)


def main() raises:
    var s = Suite("trace_on_probe")
    s.check(TRACE_ON, "built with -D LUDENS_TRACE")
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 5, 0.5, 5)), Vec3(5, 0.5, 5, 0), True)
    for k in range(4):
        _ = sc.add(QuatBody6.at_rest(Vec3(Real(k), 0.3, 0, 0), Inertia3.box(1, 0.25, 0.25, 0.25)), Vec3(0.25, 0.25, 0.25, 0), False)
    var cfg = SolverConfig()
    for _ in range(5):
        sc.step(DT, Vec3(0, -9.8, 0, 0), cfg)
    var on = len(sc.trace.events)
    sc.trace.enabled = False
    for _ in range(5):
        sc.step(DT, Vec3(0, -9.8, 0, 0), cfg)
    var off = len(sc.trace.events)
    print("  spans after 5 traced steps", on, " after 5 more with enabled = False", off)
    s.check(on > 0 and off == on, "run-time switch: no spans while disabled")
    sc.trace.enabled = True

    # toggling inside a span keeps nesting balanced
    var t = TraceBuffer(16)
    t.begin("outer")
    t.enabled = False
    t.begin("hidden")
    t.enabled = True
    t.end()  # closes "hidden" (opened while disabled): records nothing
    t.end()  # closes "outer"
    s.check(len(t.events) == 1 and t.events[0].name == "outer", "toggle mid-span: outer recorded once, hidden dropped silently")

    # ring mode keeps the newest
    var r = TraceBuffer(4)
    r.ring = True
    for i in range(10):
        r.begin("s" + String(i))
        r.end()
    var ord = r.ordered()
    print("  ring of 4 after 10 spans: oldest", r.events[ord[0]].name, " newest", r.events[ord[3]].name, " dropped", r.dropped)
    s.check(r.events[ord[0]].name == "s6" and r.events[ord[3]].name == "s9" and r.dropped == 6, "ring mode: keeps s6..s9")

    # counter track in the export
    var js = sc.trace.to_chrome_json()
    s.check('"ph":"C"' in js and "contact_manifolds" in js, "chrome json has counter (C) events")

    # small buffer: drops reach the shared counters
    var sm = ContactScene6[QuatBody6]()
    sm.trace = TraceBuffer(8)
    _ = sm.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 5, 0.5, 5)), Vec3(5, 0.5, 5, 0), True)
    for _ in range(10):
        sm.step(DT, Vec3(0, -9.8, 0, 0), cfg)
    print("  8-slot trace, 10 steps: dropped", sm.trace.dropped, " TRACE_DROPPED counter", sm.counters.get(TRACE_DROPPED))
    s.check(sm.trace.dropped > 0 and Int(sm.counters.get(TRACE_DROPPED)) == sm.trace.dropped, "TRACE_DROPPED counts the trace's drops")

    # 17.80 (c): island fan-out as worker tracks. 40 separate two-box
    # stacks, island-parallel; every island becomes one "island" span on a
    # lane (tid 1 + lane) with no two spans of a lane overlapping; a serial
    # dispatch packs them all onto one lane.
    var isl = ContactScene6[QuatBody6]()
    _ = isl.add(QuatBody6.at_rest(Vec3(40, -0.5, 0, 0), Inertia3.box(1, 50, 0.5, 5)), Vec3(50, 0.5, 5, 0), True)
    for k in range(40):
        for j in range(2):
            _ = isl.add(QuatBody6.at_rest(Vec3(Real(k) * 2, 0.25 + 0.51 * Real(j), 0, 0), Inertia3.box(1, 0.25, 0.25, 0.25)), Vec3(0.25, 0.25, 0.25, 0), False)
    var pc = SolverConfig()
    pc.parallel = True
    isl.trace.capacity = 4096
    isl.step(1.0 / 60.0, Vec3(0, -9.8, 0, 0), pc)
    var lanes = List[Int]()
    var spans = 0
    var overlap = False
    for i in range(len(isl.trace.events)):
        ref e = isl.trace.events[i]
        if e.name != "island":
            continue
        spans += 1
        if e.tid not in lanes:
            lanes.append(e.tid)
        for j in range(i):
            ref f = isl.trace.events[j]
            if f.name == "island" and f.tid == e.tid and f.t_begin_ns < e.t_end_ns and e.t_begin_ns < f.t_end_ns:
                overlap = True
    # the lane count depends on how the pool interleaved the islands (2 or
    # 3 measured on 4 cores): not printed, so the golden stays fixed
    print("island spans", spans, " lanes >= 1", len(lanes) >= 1)
    s.check(spans == 40 and len(lanes) >= 1 and not overlap and "island" in isl.trace.to_chrome_json(), "40 islands as spans on non-overlapping worker lanes, exported")
    var b: List[Int] = [0, 10, 20, 5]
    var e2: List[Int] = [10, 20, 30, 15]
    var lt = TraceBuffer(capacity=16)
    var nl = lt.add_lanes("w", b, e2)
    s.check(nl == 2 and lt.events[1].tid == 2 and lt.events[2].tid == 1, "packing: [0,10] [5,15] [10,20] [20,30] need 2 lanes")

    # 17.10: tracing must not change the simulation
    var traced = _pile_hash(True)
    var untraced = _pile_hash(False)
    s.check(traced[1] == untraced[1], "64-box pile, 120 steps: traced and untraced snapshots are byte-equal")
    var want = getenv("TRACE_PARITY_HASH")
    s.check(want != "" and String(traced[0]) == want, "the traced snapshot hash equals the hash of a build without -D LUDENS_TRACE")

    # 17.10 extremes: a million spans through a ring, nesting 10,000 deep
    var big = TraceBuffer(4096)
    big.ring = True
    for _ in range(1_000_000):
        big.begin("s")
        big.end()
    s.check(len(big.events) == 4096 and big.dropped == 1_000_000 - 4096, "1e6 spans into a 4,096 ring: 4,096 kept, the rest counted as dropped")
    var deep = TraceBuffer(20000)
    for i in range(10000):
        deep.begin("d" + String(i))
    for _ in range(10000):
        deep.end()
    var nested = len(deep.events) == 10000 and deep.events[0].name == "d9999" and deep.events[9999].name == "d0"
    for i in range(1, len(deep.events)):
        if deep.events[i].t_begin_ns > deep.events[i - 1].t_begin_ns or deep.events[i].t_end_ns < deep.events[i - 1].t_end_ns:
            nested = False
    s.check(nested, "10,000 nested spans close innermost first, each inside its parent")
    deep.end()  # stray end at depth 0: no-op
    s.check(len(deep.events) == 10000, "a stray end() at depth 0 records nothing")
    s.finish()
