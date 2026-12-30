"""Grid tools (`nav.grid`) native vs wasm64 (ROADMAP 17.109).

The maps of `benchmarks/bench_grid_nav.mojo` (25 % walls, costs 1..3; 2D 256 x 256, 3D 64^3). Case k (`which`):
0..4 = 2D A* axis / A* all neighbours / flow axis / flow all neighbours / field of view r 16, 5..9 the same in 3D
(field of view r 8); 10 = 2D Jump Point Search (all neighbours, every open cell at cost 1), 11 = 3D field of view
r 24 over 3 % walls. Native, `main` prints `which ms_per_call hash`; wasm64, `grid_hash(which, reps)` returns the
hash and `grid_ms(which, reps)` the ms per call.

    python3 scripts/grid_wasm_bench.py
"""

from std.time import perf_counter_ns
from geometry.vec import Real
from nav.grid import Cell, GridMap, GridAStar, GridFlow, field_of_view


struct Rng:
    var s: UInt64

    def __init__(out self, seed: UInt64):
        self.s = seed

    def below(mut self, n: Int) -> Int:
        self.s = self.s * 6364136223846793005 + 1442695040888963407
        return Int((self.s >> 33) % UInt64(n))


def make[D: Int](size: Cell) raises -> GridMap[D]:
    var g = GridMap[D](size)
    var r = Rng(174)
    for i in range(g.count()):
        g.cost[i] = 0 if r.below(100) < 25 else UInt8(1 + r.below(3))
    return g^


def _mix(h: UInt64, v: UInt64) -> UInt64:
    return (h ^ v) * 0x100000001B3


def run_d[D: Int](op: Int, reps: Int, size: Cell, a: Cell, b: Cell, mid: Cell, radius: Real) raises -> Tuple[UInt64, Float64]:
    var g = make[D](size)
    g.cost[g.index(a)] = 1
    g.cost[g.index(b)] = 1
    var h = UInt64(0xCBF29CE484222325)
    var t0 = perf_counter_ns()
    if op <= 1:
        var astar = GridAStar[D]()
        for _ in range(reps):
            var p = astar.find(g, a, b, op == 1)
            h = _mix(h, UInt64(p.cost.to_bits()))
            h = _mix(h, UInt64(p.expanded))
            for c in p.cells:
                h = _mix(h, UInt64(g.index(c)))
    elif op <= 3:
        var flow = GridFlow[D]()
        var goals = List[Cell]()
        goals.append(b)
        for _ in range(reps):
            _ = flow.build(g, goals, op == 3)
        for i in range(len(flow.cost)):
            h = _mix(h, UInt64(flow.cost[i].to_bits()))
            h = _mix(h, UInt64(flow.next[i] + 1))
    elif op == 5:
        # Jump Point Search: every open cell at cost 1
        for i in range(g.count()):
            if g.cost[i] != 0:
                g.cost[i] = 1
        var astar = GridAStar[D]()
        t0 = perf_counter_ns()
        for _ in range(reps):
            var p = astar.find(g, a, b, True, True)
            h = _mix(h, UInt64(p.cost.to_bits()))
            h = _mix(h, UInt64(p.expanded))
            for c in p.cells:
                h = _mix(h, UInt64(g.index(c)))
    elif op == 6:
        # field of view three times as far over 3 % walls
        var rs = Rng(1750)
        for i in range(g.count()):
            g.cost[i] = 0 if rs.below(100) < 3 else 1
        t0 = perf_counter_ns()
        for _ in range(reps):
            var v = field_of_view[D](g, mid, radius * 3)
            for i in range(len(v)):
                if v[i]:
                    h = _mix(h, UInt64(i))
    else:
        for _ in range(reps):
            var v = field_of_view[D](g, mid, radius)
            for i in range(len(v)):
                if v[i]:
                    h = _mix(h, UInt64(i))
    var ms = Float64(perf_counter_ns() - t0) / 1e6 / Float64(reps)
    return (h, ms)


def run(which: Int, reps: Int) raises -> Tuple[UInt64, Float64]:
    if which < 5:
        return run_d[2](which, reps, Cell(256, 256, 0, 0), Cell(1, 1, 0, 0), Cell(254, 254, 0, 0), Cell(128, 128, 0, 0), 16)
    if which == 10:
        return run_d[2](5, reps, Cell(256, 256, 0, 0), Cell(1, 1, 0, 0), Cell(254, 254, 0, 0), Cell(128, 128, 0, 0), 16)
    if which == 11:
        return run_d[3](6, reps, Cell(64, 64, 64, 0), Cell(1, 1, 1, 0), Cell(62, 62, 62, 0), Cell(32, 32, 32, 0), 8)
    if which == 12:
        return run_d[3](5, reps, Cell(64, 64, 64, 0), Cell(1, 1, 1, 0), Cell(62, 62, 62, 0), Cell(32, 32, 32, 0), 8)
    return run_d[3](which - 5, reps, Cell(64, 64, 64, 0), Cell(1, 1, 1, 0), Cell(62, 62, 62, 0), Cell(32, 32, 32, 0), 8)


@export
def grid_hash(which: Int64, reps: Int64) abi("C") -> UInt64:
    try:
        return run(Int(which), Int(reps))[0]
    except:
        return 0


@export
def grid_ms(which: Int64, reps: Int64) abi("C") -> Float64:
    """Milliseconds per call (the module's clock import)."""
    try:
        return run(Int(which), Int(reps))[1]
    except:
        return -1


def main() raises:
    for which in range(13):
        var r = run(which, 3)
        print(which, r[1], hex(r[0]))
