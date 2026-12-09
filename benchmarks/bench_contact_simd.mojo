"""ROADMAP 17.100 item 3: the colored contact sweep, scalar (`sweep_colored`)
against 4 pairs per SIMD step (`SolverConfig.simd_contacts`,
`physics.contact_simd`), with the default serial Gauss-Seidel sweep for
reference.

Scenes: N awake boxes (0.5 m) dropped from a loose grid onto a ground slab
(the pile moves the whole window), and a 20-row box pyramid (210 boxes,
resting). `step(cfg)` with the broadphase on, 4 x 2 (the default since
17.100 item 4). Each row is the best of `ROUNDS` runs, ms per tick. The
scalar and SIMD colored runs must end with the same serialized scene; the
last line says whether they did.
"""

from std.time import perf_counter_ns
from geometry.vec import Real, Vec3
from harness.bench import BenchTable
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from physics.serialize import scene_to_bytes
from physics.solver_config import SolverConfig

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)
comptime ROUNDS = 3


def _pile(n: Int) -> ContactScene6[QuatBody6]:
    var sc = ContactScene6[QuatBody6]()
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
                var off = Real(0.12) if y % 2 == 1 else Real(0)
                var p = Vec3(Real(a) * 1.2 - Real(side) * 0.6 + off, 0.5 + Real(y) * 1.1, Real(b) * 1.2 - Real(side) * 0.6 + off, 0)
                _ = sc.add(QuatBody6.at_rest(p, bi), Vec3(0.25, 0.25, 0.25, 0), False)
                k += 1
    return sc^


def _pyramid(rows: Int) raises -> ContactScene6[QuatBody6]:
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 40, 1, 40)), Vec3(40, 1, 40, 0), True)
    var bi = Inertia3.box(1, 0.25, 0.25, 0.25)
    for r in range(rows):
        for c in range(rows - r):
            var x = (Real(c) - Real(rows - r - 1) * 0.5) * 0.51
            var id = sc.add(QuatBody6.at_rest(Vec3(x, 0.25 + Real(r) * 0.5, 0, 0), bi), Vec3(0.25, 0.25, 0.25, 0), False)
            sc.set_can_sleep(id, False)
    return sc^


def _fnv(b: List[UInt8]) -> UInt64:
    var h: UInt64 = 0xCBF29CE484222325
    for i in range(len(b)):
        h = (h ^ UInt64(b[i])) * 0x100000001B3
    return h


def _run(scene: Int, n: Int, ticks: Int, colored: Bool, simd: Bool) raises -> Tuple[Int, UInt64]:
    """scene 0 = falling pile of n, 1 = pyramid of n rows."""
    var best = Int.MAX
    var h: UInt64 = 0
    for _ in range(ROUNDS):
        var sc = _pile(n) if scene == 0 else _pyramid(n)
        var cfg = SolverConfig()
        cfg.broadphase = True
        cfg.colored = colored
        cfg.simd_contacts = simd
        var t0 = Int(perf_counter_ns())
        for _ in range(ticks):
            sc.step(DT, G, cfg)
        best = min(best, Int(perf_counter_ns()) - t0)
        h = _fnv(scene_to_bytes(sc))
    return (best, h)


def main() raises:
    var t = BenchTable("17.100 item 3: colored contact sweep, scalar vs 4 pairs per SIMD step (4 x 2, best of 3)")
    var same = True
    for sn in [(0, 200, 120), (0, 1000, 120), (1, 20, 120)]:
        var scene = sn[0]
        var n = sn[1]
        var ticks = sn[2]
        var tag = ("pile N=" + String(n)) if scene == 0 else ("pyramid " + String(n) + " rows")
        var gs = _run(scene, n, ticks, False, False)
        var sc = _run(scene, n, ticks, True, False)
        var sv = _run(scene, n, ticks, True, True)
        t.add("serial GS    " + tag, n, "tick", gs[0], ticks)
        t.add("colored      " + tag, n, "tick", sc[0], ticks)
        t.add("colored SIMD " + tag, n, "tick", sv[0], ticks)
        if sc[1] != sv[1]:
            same = False
    t.print_report()
    print("colored scalar and SIMD scenes equal:", same)
