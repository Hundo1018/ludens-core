"""ROADMAP 17.100 item 5: the production step's broadphase, rebuilt every
tick (`BVHBroadPhase`, `ContactScene6`'s default) against the persistent
fat-box tree (`DbvhBroadPhase`, re-inserts only proxies that left their fat
box), on the scenes the 17.100 cost table uses.

Scene: N awake boxes (0.5 m) dropped from a loose grid onto a ground slab;
ticks 1..T after spawn (the pile is moving the whole window). `step(cfg)`
with `cfg.broadphase = True`, 4 x 4 (the default) and 1 x 4 (4 substeps,
1 iteration). Each row is the best of `ROUNDS` runs, ms per tick; the last
column is an FNV hash of the serialized scene after the run, which must
match across backends (`collect_bp_pairs` sorts the candidates, so every
backend gives the solver the same pair sequence).

Run with `-D LUDENS_TRACE` to also print the "broadphase" span's share of
the traced step for each backend.
"""

from std.time import perf_counter_ns
from geometry.vec import Real, Vec3
from harness.bench import BenchTable
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from physics.serialize import scene_to_bytes
from physics.solver_config import SolverConfig
from collision.broadphase import BroadPhase
from collision.bp_bvh import BVHBroadPhase
from collision.bp_dbvh import DbvhBroadPhase
from diag.level import TRACE_ON

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)
comptime TICKS = 120
comptime ROUNDS = 3


def _pile[BP: BroadPhase](n: Int) -> ContactScene6[QuatBody6, BP]:
    var sc = ContactScene6[QuatBody6, BP]()
    var side = 1
    while side * side * side < n:
        side += 1
    var g = Real(side) * 1.2 + 4
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, g, 1, g)), Vec3(g, 1, g, 0), True)
    var bi = Inertia3.box(1, 0.25, 0.25, 0.25)
    var k = 0
    for y in range(side):
        for a in range(side):
            for b in range(side):
                if k == n:
                    break
                # every other row shifted by a quarter box so the pile topples
                var off = Real(0.12) if y % 2 == 1 else Real(0)
                var p = Vec3(Real(a) * 1.2 - Real(side) * 0.6 + off, 0.5 + Real(y) * 1.1, Real(b) * 1.2 - Real(side) * 0.6 + off, 0)
                _ = sc.add(QuatBody6.at_rest(p, bi), Vec3(0.25, 0.25, 0.25, 0), False)
                k += 1
    return sc^


def _fnv(b: List[UInt8]) -> UInt64:
    var h: UInt64 = 0xCBF29CE484222325
    for i in range(len(b)):
        h = (h ^ UInt64(b[i])) * 0x100000001B3
    return h


struct _Run(Copyable, Movable):
    var ns: Int
    var hash: UInt64
    var bp_share: Float64

    def __init__(out self, ns: Int, hash: UInt64, bp_share: Float64):
        self.ns = ns
        self.hash = hash
        self.bp_share = bp_share


def _run[BP: BroadPhase](n: Int, iters: Int) -> _Run:
    var best = Int.MAX
    var h: UInt64 = 0
    var share: Float64 = -1
    for _ in range(ROUNDS):
        var sc = _pile[BP](n)
        var cfg = SolverConfig()
        cfg.broadphase = True
        cfg.iters = iters
        var t0 = Int(perf_counter_ns())
        for _ in range(TICKS):
            sc.step(DT, G, cfg)
        best = min(best, Int(perf_counter_ns()) - t0)
        h = _fnv(scene_to_bytes(sc))
        comptime if TRACE_ON:
            var stats = sc.trace.stats()
            var total = 0
            var bp = 0
            for i in range(len(stats)):
                total += stats[i].total_ns
                if stats[i].name == "broadphase":
                    bp = stats[i].total_ns
            if total > 0:
                share = Float64(bp) * 100.0 / Float64(total)
    return _Run(best, h, share)


def main() raises:
    var t = BenchTable("17.100 item 5: rebuilt BVH vs persistent DBVH in step(cfg), falling pile, best of 3")
    var same = True
    for n in [50, 200, 1000]:
        for iters in [4, 1]:
            var a = _run[BVHBroadPhase[3]](n, iters)
            var b = _run[DbvhBroadPhase[3]](n, iters)
            var tag = "4x" + String(iters) + " N=" + String(n)
            t.add("bvh  " + tag, n, "tick", a.ns, TICKS)
            t.add("dbvh " + tag, n, "tick", b.ns, TICKS)
            if a.hash != b.hash:
                same = False
            print("  " + tag + " hash bvh " + hex(a.hash) + " dbvh " + hex(b.hash))
            comptime if TRACE_ON:
                print("  " + tag + " broadphase share bvh " + String(a.bp_share) + " % dbvh " + String(b.bp_share) + " %")
    t.print_report()
    print("hashes equal across backends:", same)
