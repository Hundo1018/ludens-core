"""ROADMAP 17.109 (#174): grid tools over D = 2 and 3 (`nav.grid`).

A 256 x 256 tile grid and a 64^3 voxel volume, 25 % random walls (seed fixed), costs 1..3. Rows: A* from one corner
region to the opposite one (8 / 26 neighbours, and 4 / 6), the Dijkstra flow field toward one goal (every cell gets
its next step), and the field of view at radius 16 (2D) / 8 (3D) from the middle. Times are per call; `N` is the cell
count. Jump Point Search needs one cost, so its rows use copies with every open cell at cost 1 (25 % and 3 % walls,
and rooms with doorways) and put plain A* beside it (all neighbours; axis-only JPS measured slower than the bucket-queue A*, so `find` does
not use it). The field of view rows set each ring sweep beside the segment walk per cell it equals.
wasm64 against native: `scripts/grid_wasm_bench.py`.
`flow_many` rows (#238): 8 goal sets (one random goal each), serial against all cores, 256^2 and 1024^2 (2D) and 64^3;
times are per batch of 8 fields.
"""

from std.time import perf_counter_ns
from harness.bench import BenchTable
from nav.grid import find_many, flow_many, line_clear, Cell, GridMap, GridAStar, GridFlow, field_of_view, field_of_view_walk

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


def in_rooms[D: Int](c: Cell) -> Bool:
    """Rooms of 8 cells a side; most walls have a doorway 2 cells wide at a place that changes from wall to wall."""
    var walls = 0
    var axis = 0
    var id = 0
    comptime for a in range(D):
        if c[a] % 9 == 8:
            walls += 1
            axis = a
        id = id * 7 + Int(c[a] // 9)
    if walls != 1:
        return walls == 0
    var door = (id * 5 + axis * 3) % 11  # 7 and more: none
    comptime for a in range(D):
        if a != axis and not (door <= Int(c[a] % 9) <= door + 1):
            return False
    return door < 7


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
    # Jump Point Search against A* on one-cost copies (25 % and 3 % walls, rooms), corner to corner; then the 64 routes
    for which in range(3):
        var gu = g.copy()
        if which == 1:
            var rs = Rng(1754)
            for i in range(gu.count()):
                gu.cost[i] = 0 if rs.below(100) < 3 else 1
        elif which == 2:
            for i in range(gu.count()):
                gu.cost[i] = 1 if in_rooms[D](gu.cell(i)) else 0
        for i in range(gu.count()):
            if gu.cost[i] != 0:
                gu.cost[i] = 1
        gu.cost[gu.index(a)] = 1
        gu.cost[gu.index(b)] = 1
        var tag = ["25 % walls", "3 % walls", "rooms"][which]
        for jp in range(2):
            var tj = Int(perf_counter_ns())
            var ex = 0
            for _ in range(REPS):
                ex = astar.find(gu, a, b, True, jp == 1).expanded
            var nm = "JPS" if jp == 1 else "A*"
            t.add(label + " one cost, " + tag + ", " + nm + ", all neighbours (" + String(ex) + " expanded)", n, "find", Int(perf_counter_ns()) - tj, REPS)
            var tm = Int(perf_counter_ns())
            _ = find_many[D](gu, starts, ends, True, 1, jp == 1)
            t.add(label + " one cost, " + tag + ", " + nm + ", find_many 64 routes, serial", n, "batch", Int(perf_counter_ns()) - tm, 1)
    var vis = 0
    t0 = Int(perf_counter_ns())
    for _ in range(REPS):
        var v = field_of_view[D](g, mid, radius)
        vis += len(v)
    t.add(label + " field of view r " + String(Int(radius)), n, "fov", Int(perf_counter_ns()) - t0, REPS)
    comptime if D == 3:
        # the shell sweep against a segment walk per cell (the definition), r 8 and r 24, 25 % and 3 % walls
        for which in range(4):
            var rr = radius if which % 2 == 0 else radius * 3
            var gs = g.copy()
            if which >= 2:
                var rs = Rng(1750)
                for i in range(gs.count()):
                    gs.cost[i] = 0 if rs.below(100) < 3 else 1
            var tag = ", 3 % walls" if which >= 2 else ""
            var t3 = Int(perf_counter_ns())
            for _ in range(REPS):
                vis += len(field_of_view[D](gs, mid, rr))
            t.add(label + " field of view r " + String(Int(rr)) + tag + ", shell sweep", n, "fov", Int(perf_counter_ns()) - t3, REPS)
            var t4 = Int(perf_counter_ns())
            for _ in range(REPS):
                vis += len(field_of_view_walk[D](gs, mid, rr))
            t.add(label + " field of view r " + String(Int(rr)) + tag + ", segment per cell", n, "fov", Int(perf_counter_ns()) - t4, REPS)
    comptime if D == 2:
        # the ring sweep against a segment walk per cell (the definition), at r 16 and r 64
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


def flow_rows[D: Int](mut t: BenchTable, size: Cell, reps: Int, label: String) raises:
    var g = make[D](size)
    var r = Rng(238)
    var sets = List[List[Cell]]()
    while len(sets) < 8:
        var c = Cell(0)
        comptime for k in range(D):
            c[k] = Int64(r.below(Int(size[k])))
        if g.passable_at(c):
            var one = List[Cell]()
            one.append(c)
            sets.append(one^)
    for diag in range(2):
        var nb = "all neighbours" if diag == 1 else "axis neighbours"
        for wi in range(2):
            var w = 1 if wi == 0 else 0
            var t0 = Int(perf_counter_ns())
            for _ in range(reps):
                _ = flow_many[D](g, sets, diag == 1, w)
            t.add(label + " flow_many 8 fields, " + nb + (", serial" if w == 1 else ", all cores"), g.count(), "batch",
                  Int(perf_counter_ns()) - t0, reps)


def main() raises:
    var t = BenchTable("Grid tools: A*, flow field, field of view (ns per call)")
    run[2](t, Cell(256, 256, 0, 0), Cell(1, 1, 0, 0), Cell(254, 254, 0, 0), Cell(128, 128, 0, 0), 16, "2D 256x256")
    run[3](t, Cell(64, 64, 64, 0), Cell(1, 1, 1, 0), Cell(62, 62, 62, 0), Cell(32, 32, 32, 0), 8, "3D 64^3")
    flow_rows[2](t, Cell(256, 256, 0, 0), REPS, "2D 256x256")
    flow_rows[2](t, Cell(1024, 1024, 0, 0), 2, "2D 1024x1024")
    flow_rows[3](t, Cell(64, 64, 64, 0), 2, "3D 64^3")
    t.print_report()
