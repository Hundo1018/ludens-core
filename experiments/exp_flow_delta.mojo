"""Probe for issue #238: one grid flow field built in parallel by distance buckets (a Delta-stepping variant).

Every move costs at least 1 (cell cost >= 1, step length >= 1), so all cells whose cost floor is k are final once the
buckets below k are done: a cell of bucket k can only lower another cell to k + 1 or more. Each bucket is one round:
its cells are split into chunks, each chunk proposes (cell, cost) relaxations into its own list on a worker thread,
then the proposals are merged in chunk order on the calling thread. The final cost of a cell is the minimum of
`cost[u] + length * cost(u)` over its settled neighbours u, the same expression `GridFlow.build` takes the minimum of,
so costs are bit-identical. The next cell is then chosen per cell as the neighbour that `GridFlow.build` keeps: the
first one popped (smallest (cost, index)) among those giving the final cost.

Checks cost and next against `GridFlow.build` cell by cell and prints serial / parallel times (best of `REPS`).
Decision rule (#238): implement only if the parallel build is at least 1.5 x faster than `GridFlow.build`.

Run: pixi run mojo run --target-cpu x86-64 -I build experiments/exp_flow_delta.mojo
"""

from std.time import perf_counter_ns
from std.sys import num_physical_cores
from std.math import floor
from max.algorithm import parallelize
from geometry.vec import Real
from nav.grid import Cell, GridMap, GridFlow, Moves

comptime REPS = 3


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


struct _Relax[D: Int](Copyable):
    var grid: Pointer[GridMap[Self.D], MutUnsafeUntrackedOrigin]
    var mv: Pointer[Moves[Self.D], MutUnsafeUntrackedOrigin]
    var cost: Pointer[List[Real], MutUnsafeUntrackedOrigin]
    var done: Pointer[List[Bool], MutUnsafeUntrackedOrigin]
    var front: Pointer[List[Int], MutUnsafeUntrackedOrigin]
    var pv: Pointer[List[List[Int]], MutUnsafeUntrackedOrigin]
    var pc: Pointer[List[List[Real]], MutUnsafeUntrackedOrigin]
    var chunk: Int

    def __init__(
        out self, mut grid: GridMap[Self.D], mut mv: Moves[Self.D], mut cost: List[Real], mut done: List[Bool],
        mut front: List[Int], mut pv: List[List[Int]], mut pc: List[List[Real]], chunk: Int,
    ):
        self.grid = Pointer(to=grid).unsafe_origin_cast[MutUnsafeUntrackedOrigin]()
        self.mv = Pointer(to=mv).unsafe_origin_cast[MutUnsafeUntrackedOrigin]()
        self.cost = Pointer(to=cost).unsafe_origin_cast[MutUnsafeUntrackedOrigin]()
        self.done = Pointer(to=done).unsafe_origin_cast[MutUnsafeUntrackedOrigin]()
        self.front = Pointer(to=front).unsafe_origin_cast[MutUnsafeUntrackedOrigin]()
        self.pv = Pointer(to=pv).unsafe_origin_cast[MutUnsafeUntrackedOrigin]()
        self.pc = Pointer(to=pc).unsafe_origin_cast[MutUnsafeUntrackedOrigin]()
        self.chunk = chunk

    def run(self, k: Int):
        var lo = k * self.chunk
        var hi = min(lo + self.chunk, len(self.front[]))
        self.pv[][k].clear()
        self.pc[][k].clear()
        for f in range(lo, hi):
            var u = self.front[][f]
            var c = self.grid[].cell(u)
            var cu = Real(Int(self.grid[].cost[u]))
            for m in range(len(self.mv[].off)):
                var v = self.mv[].allowed_at(self.grid[], c, u, m)
                if v < 0 or self.done[][v]:
                    continue
                var nc = self.cost[][u] + self.mv[].length[m] * cu
                if self.cost[][v] < 0 or nc < self.cost[][v]:
                    self.pv[][k].append(v)
                    self.pc[][k].append(nc)


def delta_build[D: Int](mut g: GridMap[D], goals: List[Cell], diagonal: Bool, workers: Int) -> Tuple[List[Real], List[Int]]:
    var n = g.count()
    var cost = List[Real](length=n, fill=Real(-1))
    var nxt = List[Int](length=n, fill=-1)
    var done = List[Bool](length=n, fill=False)
    var mv = Moves[D](diagonal)
    mv.bind(g)
    var buckets = List[List[Int]]()
    buckets.append(List[Int]())
    for gc in goals:
        if g.passable_at(gc):
            var i = g.index(gc)
            cost[i] = 0
            buckets[0].append(i)
    var chunks_max = 4 * workers
    var pv = List[List[Int]]()
    var pc = List[List[Real]]()
    for _ in range(chunks_max):
        pv.append(List[Int]())
        pc.append(List[Real]())
    var front = List[Int]()
    var k = 0
    while k < len(buckets):
        front.clear()
        for u in buckets[k]:
            if not done[u] and Int(floor(cost[u])) == k:
                done[u] = True
                front.append(u)
        buckets[k] = List[Int]()
        if len(front) > 0:
            var chunks = min(len(front), chunks_max)
            var chunk = (len(front) + chunks - 1) // chunks
            chunks = (len(front) + chunk - 1) // chunk
            var task = _Relax[D](g, mv, cost, done, front, pv, pc, chunk)
            if workers == 1 or chunks == 1:
                for j in range(chunks):
                    task.run(j)
            else:
                def work(j: Int) {imm task}:
                    task.run(j)

                parallelize(work, chunks, workers)
            for j in range(chunks):
                for p in range(len(pv[j])):
                    var v = pv[j][p]
                    var nc = pc[j][p]
                    if cost[v] < 0 or nc < cost[v]:
                        cost[v] = nc
                        var b = Int(floor(nc))
                        while len(buckets) <= b:
                            buckets.append(List[Int]())
                        buckets[b].append(v)
        k += 1
    # next cell: among settled neighbours giving the final cost, the first one Dijkstra pops, i.e. least (cost, index)
    for v in range(n):
        if cost[v] <= 0:
            continue
        var c = g.cell(v)
        var best = -1
        for m in range(len(mv.off)):
            var u = mv.allowed_at(g, c, v, m)
            if u < 0 or cost[u] < 0:
                continue
            if cost[u] + mv.length[m] * Real(Int(g.cost[u])) == cost[v]:
                if best < 0 or cost[u] < cost[best] or (cost[u] == cost[best] and u < best):
                    best = u
        nxt[v] = best
    return (cost^, nxt^)


def probe[D: Int](size: Cell, label: String) raises:
    var g = make[D](size)
    var r = Rng(238)
    var goals = List[Cell]()
    while len(goals) < 1:
        var c = Cell(0)
        comptime for a in range(D):
            c[a] = Int64(r.below(Int(size[a])))
        if g.passable_at(c):
            goals.append(c)
    var w = num_physical_cores()
    for diag in range(2):
        var d = diag == 1
        var f = GridFlow[D]()
        var t_serial = Int(1) << 62
        for _ in range(REPS):
            var t0 = Int(perf_counter_ns())
            _ = f.build(g, goals, d)
            t_serial = min(t_serial, Int(perf_counter_ns()) - t0)
        var t_one = Int(1) << 62
        var t_par = Int(1) << 62
        var same = True
        for wi in range(2):
            var ww = 1 if wi == 0 else w
            for _ in range(REPS):
                var t0 = Int(perf_counter_ns())
                var res = delta_build[D](g, goals, d, ww)
                var dt = Int(perf_counter_ns()) - t0
                if wi == 0:
                    t_one = min(t_one, dt)
                else:
                    t_par = min(t_par, dt)
                for i in range(g.count()):
                    if res[0][i] != f.cost[i] or res[1][i] != f.next[i]:
                        same = False
        print(label, "all neighbours" if d else "axis neighbours", "| GridFlow.build", Real(t_serial) / 1e6, "ms | buckets, 1 thread",
              Real(t_one) / 1e6, "ms | buckets,", w, "threads", Real(t_par) / 1e6, "ms | speedup over build",
              Real(t_serial) / Real(t_par), "| same cost and next:", same)


def main() raises:
    probe[2](Cell(256, 256, 0, 0), "2D 256x256")
    probe[2](Cell(1024, 1024, 0, 0), "2D 1024x1024")
    probe[3](Cell(64, 64, 64, 0), "3D 64^3")
