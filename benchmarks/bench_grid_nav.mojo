"""ROADMAP 17.109 (#174): grid tools over D = 2 and 3 (`nav.grid`).

A 256 x 256 tile grid and a 64^3 voxel volume, 25 % random walls (seed fixed), costs 1..3. Rows: A* from one corner
region to the opposite one (8 / 26 neighbours, and 4 / 6), the Dijkstra flow field toward one goal (every cell gets
its next step), and the field of view at radius 16 (2D) / 8 (3D) from the middle. Times are per call; `N` is the cell
count. Native x86-64 only here (no wasm64 row yet).
"""

from std.time import perf_counter_ns
from harness.bench import BenchTable
from nav.grid import Cell, GridMap, GridAStar, GridFlow, field_of_view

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
    var t0 = Int(perf_counter_ns())
    for _ in range(REPS):
        _ = flow.build(g, goals, True)
    t.add(label + " flow field, one goal", n, "build", Int(perf_counter_ns()) - t0, REPS)
    var vis = 0
    t0 = Int(perf_counter_ns())
    for _ in range(REPS):
        var v = field_of_view[D](g, mid, radius)
        vis += len(v)
    t.add(label + " field of view r " + String(Int(radius)), n, "fov", Int(perf_counter_ns()) - t0, REPS)


def main() raises:
    var t = BenchTable("Grid tools: A*, flow field, field of view (ns per call)")
    run[2](t, Cell(256, 256, 0, 0), Cell(1, 1, 0, 0), Cell(254, 254, 0, 0), Cell(128, 128, 0, 0), 16, "2D 256x256")
    run[3](t, Cell(64, 64, 64, 0), Cell(1, 1, 1, 0), Cell(62, 62, 62, 0), Cell(32, 32, 32, 0), 8, "3D 64^3")
    t.print_report()
