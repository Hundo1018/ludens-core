"""ROADMAP 17.109 (#174): grid tools over D = 2 and 3 (`nav.grid`).

A 256 x 256 tile grid and a 64^3 voxel volume, 25 % random walls (seed fixed), costs 1..3. Rows: A* from one corner
region to the opposite one (8 / 26 neighbours, and 4 / 6), the Dijkstra flow field toward one goal (every cell gets
its next step), and the field of view at radius 16 (2D) / 8 (3D) from the middle. Times are per call; `N` is the cell
count. Native x86-64 only here (no wasm64 row yet).
"""

from std.time import perf_counter_ns
from harness.bench import BenchTable
from nav.grid import find_many, line_clear, Cell, GridMap, GridAStar, GridFlow, field_of_view

comptime REPS = 5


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


def run[D: Int](mut t: BenchTable, size: Cell, a: Cell, b: Cell, mid: Cell, radius: Float32, label: String) raises:
    var g = make[D](size)
    g.cost[g.index(a)] = 1
    g.cost[g.index(b)] = 1
    var n = g.count()
    var astar = GridAStar[D]()
    for diag in range(2):
        var d = diag == 1
        var found = 0
        var t0 = Int(perf_counter_ns())
        for _ in range(REPS):
            if astar.find(g, a, b, d).found:
                found += 1
        var nb = "all neighbours" if d else "axis neighbours"
        t.add(label + " A* corner to corner, " + nb + (", found" if found == REPS else ", not found"), n, "find", Int(perf_counter_ns()) - t0, REPS)
    var flow = GridFlow[D]()
    var goals = List[Cell]()
    goals.append(b)
    for diag in range(2):
        var d = diag == 1
        var t1 = Int(perf_counter_ns())
        for _ in range(REPS):
            _ = flow.build(g, goals, d)
        var nb = "all neighbours" if d else "axis neighbours"
        t.add(label + " flow field, one goal, " + nb, n, "build", Int(perf_counter_ns()) - t1, REPS)
    var t0 = Int(perf_counter_ns())
    # many agents: 64 random routes, serial against the default worker count (one per physical core)
    var r = Rng(1748)
    var starts = List[Cell]()
    var ends = List[Cell]()
    while len(starts) < 64:
        var c0 = Cell(0)
        var c1 = Cell(0)
        comptime for k in range(D):
            c0[k] = Int64(r.below(Int(size[k])))
            c1[k] = Int64(r.below(Int(size[k])))
        if g.passable_at(c0) and g.passable_at(c1):
            starts.append(c0)
            ends.append(c1)
    for wi in range(2):
        var w = 1 if wi == 0 else 0
        var t2 = Int(perf_counter_ns())
        _ = find_many[D](g, starts, ends, True, w)
        var nm = "serial" if w == 1 else "all cores"
        t.add(label + " find_many 64 routes, all neighbours, " + nm, n, "batch", Int(perf_counter_ns()) - t2, 1)
    var vis = 0
    t0 = Int(perf_counter_ns())
    for _ in range(REPS):
        var v = field_of_view[D](g, mid, radius)
        vis += len(v)
    t.add(label + " field of view r " + String(Int(radius)), n, "fov", Int(perf_counter_ns()) - t0, REPS)
    comptime if D == 2:
        # the ring sweep against a segment walk per cell (the definition, what D = 3 runs), at r 16 and r 64
        for which in range(4):
            var rr = radius if which % 2 == 0 else radius * 4
            var sparse = which >= 2  # 3 % walls instead of 25 %: long rays
            var gs = g.copy()
            if sparse:
                var rs = Rng(1750)
                for i in range(gs.count()):
                    gs.cost[i] = 0 if rs.below(100) < 3 else 1
            var tag = ", 3 % walls" if sparse else ""
            var t3 = Int(perf_counter_ns())
            for _ in range(REPS):
                var v = field_of_view[D](gs, mid, rr)
                vis += len(v)
            t.add(label + " field of view r " + String(Int(rr)) + tag + ", ring sweep", n, "fov", Int(perf_counter_ns()) - t3, REPS)
            var t4 = Int(perf_counter_ns())
            var ri = Int(rr)
            for _ in range(REPS):
                var cnt = 0
                for y in range(Int(mid[1]) - ri, Int(mid[1]) + ri + 1):
                    for x in range(Int(mid[0]) - ri, Int(mid[0]) + ri + 1):
                        var c = Cell(Int64(x), Int64(y), 0, 0)
                        var dx = Float32(x - Int(mid[0]))
                        var dy = Float32(y - Int(mid[1]))
                        if gs.inside(c) and dx * dx + dy * dy <= rr * rr and line_clear[D](gs, mid, c):
                            cnt += 1
                vis += cnt
            t.add(label + " field of view r " + String(Int(rr)) + tag + ", segment per cell", n, "fov", Int(perf_counter_ns()) - t4, REPS)


def main() raises:
    var t = BenchTable("Grid tools: A*, flow field, field of view (ns per call)")
    run[2](t, Cell(256, 256, 0, 0), Cell(1, 1, 0, 0), Cell(254, 254, 0, 0), Cell(128, 128, 0, 0), 16, "2D 256x256")
    run[3](t, Cell(64, 64, 64, 0), Cell(1, 1, 1, 0), Cell(62, 62, 62, 0), Cell(32, 32, 32, 0), 8, "3D 64^3")
    t.print_report()
