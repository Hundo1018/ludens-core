"""Persistent vs rebuild broadphase on a frame-coherent workload.

N boxes jitter by ±0.02/frame (inside the ±0.1 fat margin most frames): the
persistent tree (`DbvhBroadPhase`) only touches escaped leaves and repairs its
pair cache locally, while the rebuild path (`BVHBroadPhase`) reconstructs the
whole tree and re-queries every box each frame. Same pair sets (`test_dbvh`).
N = 4,096 and 10,000 (the 2.3 gate's 1e4); the cube grows with N so the box
density, and so the pair count per box, stays the same.
"""

from std.benchmark import keep
from harness.bench import BenchTable, measure
from geometry.vec import Real, Vec3
from geometry.aabb import AABB
from scheduler.rng import Pcg32, Rng
from collision.broadphase import BroadPhase, Pair, BoxProxy
from collision.bp_bvh import BVHBroadPhase
from collision.bp_dbvh import DbvhBroadPhase

comptime FRAMES = 30


def _frame_items(
    cx: List[Real], cy: List[Real], cz: List[Real], f: Int
) -> List[BoxProxy[3]]:
    var items = List[BoxProxy[3]]()
    for i in range(len(cx)):
        # deterministic small jitter, no rng state shared with timing
        var ph = Real((i * 7 + f * 13) % 97) * 0.001
        var c = Vec3(cx[i] + ph, cy[i] - ph, cz[i] + ph * 0.5, 0)
        items.append(
            BoxProxy[3](i, AABB[3].from_center(c, Vec3(0.5, 0.5, 0.5, 0)))
        )
    return items^


def _run(mut t: BenchTable, n: Int) raises:
    var half = Real(40) * Real((Float64(n) / 4096.0) ** (1.0 / 3.0))
    var rng = Pcg32.seeded(11)
    var cx = List[Real]()
    var cy = List[Real]()
    var cz = List[Real]()
    for _ in range(n):
        cx.append((Real(rng.next_f32()) * 2 - 1) * half)
        cy.append((Real(rng.next_f32()) * 2 - 1) * half)
        cz.append((Real(rng.next_f32()) * 2 - 1) * half)

    var dbvh = DbvhBroadPhase[3]()
    var bvh = BVHBroadPhase[3]()
    # warm both structures once so the persistent tree exists
    var first = _frame_items(cx, cy, cz, 0)
    dbvh.rebuild(first)
    bvh.rebuild(first)

    def run_dbvh() {imm cx, imm cy, imm cz, mut dbvh}:
        try:
            for f in range(FRAMES):
                var items = _frame_items(cx, cy, cz, f)
                dbvh.rebuild(items)
                var out = List[Pair]()
                dbvh.pairs(out)
                keep(len(out))
        except:
            pass

    def run_bvh() {imm cx, imm cy, imm cz, mut bvh}:
        try:
            for f in range(FRAMES):
                var items = _frame_items(cx, cy, cz, f)
                bvh.rebuild(items)
                var out = List[Pair]()
                bvh.pairs(out)
                keep(len(out))
        except:
            pass

    t.add("DBVH (persistent + pair cache)", n, "frame", measure(run_dbvh, 2, 8), FRAMES)
    t.add("BVH (full rebuild)", n, "frame", measure(run_bvh, 2, 8), FRAMES)


def main() raises:
    var t = BenchTable("broadphase: persistent (incremental) vs rebuild")
    for n in [4096, 10000]:
        _run(t, n)
    t.print_report()
