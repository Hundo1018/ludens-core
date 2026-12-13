"""Grid tools over a dimension parameter `D` (2 or 3): A*, Dijkstra flow fields, line-of-sight field of view, occupancy
and placement (ROADMAP 17.109, issue #174).

`GridMap[D]` is a box of `size[0] x ... x size[D-1]` cells, x fastest. Each cell has a step cost (0 = blocked, 1..255
= the cost of entering it, times the step length) and an owner (-1 = free; an owned cell blocks movement, so a placed
tower or crate is a wall). One program serves 2D tile maps and 3D voxel volumes; a `Cell` is `SIMD[DType.int64, 4]`
with the lanes past `D` zero.

Moves: `diagonal=False` steps along one axis (4 neighbours in 2D, 6 in 3D). `diagonal=True` also steps along 2 or 3
axes at once (8 in 2D, 26 in 3D) with length sqrt(k), but never cuts a corner: every cell that differs from the start
in a non-empty proper subset of the moved axes must be passable (Godot's `DIAGONAL_MODE_ONLY_IF_NO_OBSTACLES`).

`GridAStar[D]`: A* (Hart, Nilsson, Raphael 1968) with the octile distance generalised to D axes
(`d3 sqrt(3) + (d2 - d3) sqrt(2) + (d1 - d2)` over the sorted |delta|, or Manhattan without diagonals), admissible
because every cost is >= 1. `GridFlow[D]`: Dijkstra from one or more goals; every cell gets its cost to the nearest
goal and the next cell on a shortest route (many agents, one goal). Both pop ties by cell index (`nav.path.MinHeap`),
so the same input gives the same path on every platform. With orthogonal moves every key is an integer, so both use
Dial's bucket queue (`BucketQueue`), which pops in the same (key, index) order: same paths, about 38 % less time.
`find_many[D]`: many A* queries over worker threads, equal to running them in order (serial under `LUDENS_SERIAL`).

`field_of_view[D]`: a cell within `radius` (centre distance) is visible when the segment between the two cell centres
enters the interior of no blocked cell other than the target (blocked targets are visible: you see the wall). The walk
is Amanatides & Woo's DDA in exact integer arithmetic (centres at doubled coordinates, crossings compared by cross
multiplication), so a segment through a corner or along an edge never counts as entering the cells beside it.
Symmetric by construction: a sees b exactly when b sees a. D = 2 computes the same set ring by ring from exact slope
intervals of the blocked cells (`_fov_2d`), without a walk per cell; D = 3 walks a segment per cell.

Occupancy: `can_place` / `place` / `release` boxes of `extent` cells with an owner id; `place_keeps_route` tries a
placement and answers whether `a` still reaches `b` (maze-building tower defence), leaving the grid as it was.
"""

from std.math import sqrt
from std.sys import num_physical_cores
from std.sys.defines import get_defined_bool
from max.algorithm import parallelize
from geometry.vec import Real
from nav.path import MinHeap

# `-D LUDENS_SERIAL=True` (the wasm build, scheduler.build_opts): `find_many` runs on the calling thread.
comptime _SERIAL_ONLY = get_defined_bool["LUDENS_SERIAL", False]()

comptime Cell = SIMD[DType.int64, 4]
comptime _SQRT2: Real = 1.4142135623730951
comptime _SQRT3: Real = 1.7320508075688772


comptime _BUCKETS = 512  # > 255 (largest step cost) + 1 (largest heuristic change per step), a power of two


struct BucketQueue(Movable, Sized):
    """Dial's bucket queue for integer keys that never fall below the last popped key (or, before the first pop, the
    first key pushed after `clear`: that push starts the window) and never run more than `_BUCKETS - 1` ahead of it (orthogonal moves: step cost 1..255, Manhattan heuristic). Each bucket is a binary
    min-heap of cell indices, so pops come out in (key, index) order: the same order as `nav.path.MinHeap`, hence
    the same paths and expansion counts."""

    var bucket: List[List[Int]]
    var cur: Int
    var n: Int
    var fresh: Bool  # no push since `clear`: the first push sets the window

    def __init__(out self):
        self.bucket = List[List[Int]](capacity=_BUCKETS)
        for _ in range(_BUCKETS):
            self.bucket.append(List[Int]())
        self.cur = 0
        self.n = 0
        self.fresh = True

    def __len__(self) -> Int:
        return self.n

    def clear(mut self):
        if self.n > 0:
            for b in range(_BUCKETS):
                self.bucket[b].clear()
        self.n = 0
        self.cur = 0
        self.fresh = True

    def push(mut self, key: Int, v: Int):
        if self.fresh:
            self.cur = key
            self.fresh = False
        debug_assert(key >= self.cur and key < self.cur + _BUCKETS, "BucketQueue: key outside the window")
        ref h = self.bucket[key & (_BUCKETS - 1)]
        h.append(v)
        var i = len(h) - 1
        while i > 0:
            var p = (i - 1) // 2
            if h[p] <= v:
                break
            h[i] = h[p]
            i = p
        h[i] = v
        self.n += 1

    def pop(mut self) -> Int:
        """Smallest (key, index); the queue must not be empty."""
        while len(self.bucket[self.cur & (_BUCKETS - 1)]) == 0:
            self.cur += 1
        ref h = self.bucket[self.cur & (_BUCKETS - 1)]
        var top = h[0]
        var last = h.pop()
        var m = len(h)
        if m > 0:
            var i = 0
            while True:
                var l = 2 * i + 1
                if l >= m:
                    break
                var c = l
                if l + 1 < m and h[l + 1] < h[l]:
                    c = l + 1
                if h[c] >= last:
                    break
                h[i] = h[c]
                i = c
            h[i] = last
        self.n -= 1
        return top


def _len_of(k: Int) -> Real:
    if k == 1:
        return 1
    if k == 2:
        return _SQRT2
    return _SQRT3


struct GridMap[D: Int](Copyable, Movable):
    """Cells with a step cost (0 blocked) and an owner (-1 free); see the module docstring."""

    var size: Cell
    var cost: List[UInt8]
    var owner: List[Int32]

    def __init__(out self, size: Cell) raises:
        comptime assert Self.D == 2 or Self.D == 3, "GridMap: D is 2 or 3"
        var n = 1
        for a in range(Self.D):
            if size[a] <= 0:
                raise Error("GridMap: every size must be > 0")
            n *= Int(size[a])
        if n > 1 << 28:
            raise Error("GridMap: more than 2^28 cells")
        self.size = Cell(0)
        for a in range(Self.D):
            self.size[a] = size[a]
        self.cost = List[UInt8](length=n, fill=1)
        self.owner = List[Int32](length=n, fill=-1)

    def count(self) -> Int:
        return len(self.cost)

    def inside(self, c: Cell) -> Bool:
        comptime for a in range(Self.D):
            if c[a] < 0 or c[a] >= self.size[a]:
                return False
        return True

    def index(self, c: Cell) -> Int:
        var i = Int(c[Self.D - 1])
        comptime for k in range(1, Self.D):
            comptime a = Self.D - 1 - k
            i = i * Int(self.size[a]) + Int(c[a])
        return i

    def cell(self, i: Int) -> Cell:
        var c = Cell(0)
        var r = i
        comptime for a in range(Self.D):
            c[a] = Int64(r % Int(self.size[a]))
            r //= Int(self.size[a])
        return c

    def passable(self, i: Int) -> Bool:
        return self.cost[i] != 0 and self.owner[i] < 0

    def passable_at(self, c: Cell) -> Bool:
        return self.inside(c) and self.passable(self.index(c))

    def set_cost(mut self, c: Cell, v: Int) raises:
        if not self.inside(c) or v < 0 or v > 255:
            raise Error("GridMap.set_cost: cell outside or cost not in 0..255")
        self.cost[self.index(c)] = UInt8(v)

    def set_blocked(mut self, c: Cell) raises:
        self.set_cost(c, 0)

    # ---------------------------------------------------------------- occupancy

    def can_place(self, origin: Cell, extent: Cell) -> Bool:
        """Every cell of the box `origin .. origin + extent - 1` is inside, not blocked and free."""
        comptime for a in range(Self.D):
            if extent[a] <= 0 or origin[a] < 0 or origin[a] + extent[a] > self.size[a]:
                return False
        var n = 1
        comptime for a in range(Self.D):
            n *= Int(extent[a])
        for k in range(n):
            if not self.passable(self.index(origin + _box_offset[Self.D](k, extent))):
                return False
        return True

    def place(mut self, origin: Cell, extent: Cell, id: Int) raises:
        if id < 0 or id > Int(Int32.MAX):
            raise Error("GridMap.place: id must be in 0..2^31-1")
        if not self.can_place(origin, extent):
            raise Error("GridMap.place: the box does not fit (outside, blocked or owned)")
        self._fill(origin, extent, Int32(id))

    def release(mut self, id: Int) -> Int:
        """Free every cell owned by `id`; returns how many."""
        var n = 0
        for i in range(len(self.owner)):
            if Int(self.owner[i]) == id:
                self.owner[i] = -1
                n += 1
        return n

    def place_keeps_route(mut self, origin: Cell, extent: Cell, a: Cell, b: Cell, diagonal: Bool = False) -> Bool:
        """Would `a` still reach `b` with the box placed? False when the box does not fit. The grid is unchanged."""
        if not self.can_place(origin, extent) or not self.inside(a) or not self.inside(b):
            return False
        self._fill(origin, extent, Int32.MAX)
        var ok = reachable(self, a, b, diagonal)
        self._fill(origin, extent, -1)
        return ok

    def _fill(mut self, origin: Cell, extent: Cell, v: Int32):
        var n = 1
        comptime for a in range(Self.D):
            n *= Int(extent[a])
        for k in range(n):
            self.owner[self.index(origin + _box_offset[Self.D](k, extent))] = v


def _box_offset[D: Int](k: Int, extent: Cell) -> Cell:
    var c = Cell(0)
    var r = k
    comptime for a in range(D):
        c[a] = Int64(r % Int(extent[a]))
        r //= Int(extent[a])
    return c


struct Moves[D: Int](Copyable, Movable):
    """The neighbour offsets, their lengths, and for a diagonal move the side cells that must be passable."""

    var off: List[Cell]
    var length: List[Real]
    var side_start: List[Int]  # into `side`, one more entry than `off`
    var side: List[Cell]
    var stride: Cell  # index step per axis, set by `bind`
    var doff: List[Int]  # index delta of each move
    var dside: List[Int]  # index delta of each side cell

    def __init__(out self, diagonal: Bool):
        self.off = List[Cell]()
        self.length = List[Real]()
        self.side_start = List[Int]()
        self.side = List[Cell]()
        self.stride = Cell(0)
        self.doff = List[Int]()
        self.dside = List[Int]()
        var total = 1
        comptime for _ in range(Self.D):
            total *= 3
        for code in range(total):
            var o = Cell(0)
            var r = code
            var k = 0
            comptime for a in range(Self.D):
                o[a] = Int64(r % 3 - 1)
                r //= 3
                if o[a] != 0:
                    k += 1
            if k == 0 or (k > 1 and not diagonal):
                continue
            self.off.append(o)
            self.length.append(_len_of(k))
            self.side_start.append(len(self.side))
            # every non-empty proper subset of the moved axes
            var axes = List[Int]()
            comptime for a in range(Self.D):
                if o[a] != 0:
                    axes.append(a)
            for mask in range(1, (1 << k) - 1):
                var s = Cell(0)
                for j in range(k):
                    if (mask >> j) & 1 == 1:
                        s[axes[j]] = o[axes[j]]
                self.side.append(s)
        self.side_start.append(len(self.side))

    def bind(mut self, g: GridMap[Self.D]):
        """Index deltas for `g`'s size (moves are then checked without rebuilding cell indices)."""
        var st = 1
        comptime for a in range(Self.D):
            self.stride[a] = Int64(st)
            st *= Int(g.size[a])
        self.doff.clear()
        self.dside.clear()
        for m in range(len(self.off)):
            self.doff.append(Int((self.off[m] * self.stride).reduce_add()))
        for k in range(len(self.side)):
            self.dside.append(Int((self.side[k] * self.stride).reduce_add()))

    def allowed(self, g: GridMap[Self.D], c: Cell, m: Int) -> Bool:
        """Move `m` from `c`: target inside and passable, no corner cut."""
        var t = c + self.off[m]
        if not g.passable_at(t):
            return False
        for s in range(self.side_start[m], self.side_start[m + 1]):
            if not g.passable_at(c + self.side[s]):
                return False
        return True

    def allowed_at(self, g: GridMap[Self.D], c: Cell, ci: Int, m: Int) -> Int:
        """`allowed` for a `bind`-ed set, given `c`'s index `ci`: the target's index, or -1. Side cells lie in the box
        spanned by `c` and the target, so they are inside when the target is."""
        var t = c + self.off[m]
        comptime for a in range(Self.D):
            if t[a] < 0 or t[a] >= g.size[a]:
                return -1
        var ti = ci + self.doff[m]
        if not g.passable(ti):
            return -1
        for s in range(self.side_start[m], self.side_start[m + 1]):
            if not g.passable(ci + self.dside[s]):
                return -1
        return ti


def heuristic[D: Int](a: Cell, b: Cell, diagonal: Bool) -> Real:
    """Octile distance over D axes (Manhattan without diagonals); admissible since every cost is >= 1."""
    var d = abs(a - b)
    if not diagonal:
        return Real(Int(d[0] + d[1] + d[2]))
    var x = d[0]
    var y = d[1]
    var z = d[2]  # 0 for D = 2
    # sort descending: x >= y >= z
    if y > x:
        var t = x
        x = y
        y = t
    if z > y:
        var t = y
        y = z
        z = t
        if y > x:
            var t2 = x
            x = y
            y = t2
    return Real(Int(z)) * _SQRT3 + Real(Int(y - z)) * _SQRT2 + Real(Int(x - y))


def reachable[D: Int](g: GridMap[D], a: Cell, b: Cell, diagonal: Bool = False) -> Bool:
    """Breadth-first search: does `a` reach `b` (both must be passable)?"""
    if not g.passable_at(a) or not g.passable_at(b):
        return False
    var mv = Moves[D](diagonal)
    var seen = List[Bool](length=g.count(), fill=False)
    var q = List[Int]()
    var target = g.index(b)
    q.append(g.index(a))
    seen[q[0]] = True
    var h = 0
    while h < len(q):
        var u = q[h]
        h += 1
        if u == target:
            return True
        var c = g.cell(u)
        for m in range(len(mv.off)):
            if not mv.allowed(g, c, m):
                continue
            var v = g.index(c + mv.off[m])
            if not seen[v]:
                seen[v] = True
                q.append(v)
    return False


struct GridPath(Copyable, Movable):
    var found: Bool
    var cells: List[Cell]
    var cost: Real
    var expanded: Int

    def __init__(out self):
        self.found = False
        self.cells = List[Cell]()
        self.cost = 0
        self.expanded = 0


struct GridAStar[D: Int](Movable):
    """A* with reusable buffers (one per agent or per thread)."""

    var g: List[Real]
    var parent: List[Int]
    var stamp: List[Int]
    var closed: List[Int]
    var gen: Int
    var heap: MinHeap
    var bq: BucketQueue

    def __init__(out self):
        self.g = List[Real]()
        self.parent = List[Int]()
        self.stamp = List[Int]()
        self.closed = List[Int]()
        self.gen = 0
        self.heap = MinHeap()
        self.bq = BucketQueue()

    def find(mut self, grid: GridMap[Self.D], start: Cell, goal: Cell, diagonal: Bool = True) -> GridPath:
        var out = GridPath()
        if not grid.passable_at(start) or not grid.passable_at(goal):
            return out^
        var n = grid.count()
        if len(self.g) != n:
            self.g = List[Real](length=n, fill=0)
            self.parent = List[Int](length=n, fill=-1)
            self.stamp = List[Int](length=n, fill=0)
            self.closed = List[Int](length=n, fill=0)
            self.gen = 0
        self.gen += 1
        var gen = self.gen
        # orthogonal moves: integer keys (cost 1..255, Manhattan), Dial's buckets; with diagonals sqrt(2) / sqrt(3)
        # lengths make the keys real, so a binary heap. Both pop in (key, index) order.
        var ints = not diagonal
        self.heap.clear()
        self.bq.clear()
        var mv = Moves[Self.D](diagonal)
        mv.bind(grid)
        var s = grid.index(start)
        var t = grid.index(goal)
        self.g[s] = 0
        self.parent[s] = -1
        self.stamp[s] = gen
        var h0 = heuristic[Self.D](start, goal, diagonal)
        if ints:
            self.bq.push(Int(h0), s)
        else:
            self.heap.push(h0, s)
        var reached = False
        while (len(self.bq) if ints else len(self.heap)) > 0:
            var u = self.bq.pop() if ints else self.heap.pop()
            if self.closed[u] == gen:
                continue
            self.closed[u] = gen
            out.expanded += 1
            if u == t:
                reached = True
                break
            var c = grid.cell(u)
            for m in range(len(mv.off)):
                var v = mv.allowed_at(grid, c, u, m)
                if v < 0:
                    continue
                var vc = c + mv.off[m]
                if self.closed[v] == gen:
                    continue
                var ng = self.g[u] + mv.length[m] * Real(Int(grid.cost[v]))
                if self.stamp[v] != gen or ng < self.g[v]:
                    self.stamp[v] = gen
                    self.g[v] = ng
                    self.parent[v] = u
                    var f = ng + heuristic[Self.D](vc, goal, diagonal)
                    if ints:
                        self.bq.push(Int(f), v)
                    else:
                        self.heap.push(f, v)
        if not reached:
            return out^
        var rev = List[Int]()
        var c = t
        while c >= 0:
            rev.append(c)
            c = self.parent[c] if c != s else -1
        for k in range(len(rev)):
            out.cells.append(grid.cell(rev[len(rev) - 1 - k]))
        out.found = True
        out.cost = self.g[t]
        return out^


struct _FindTask[D: Int](Copyable):
    var grid: Pointer[GridMap[Self.D], MutUntrackedOrigin]
    var starts: Pointer[List[Cell], MutUntrackedOrigin]
    var goals: Pointer[List[Cell], MutUntrackedOrigin]
    var out: Pointer[List[GridPath], MutUntrackedOrigin]
    var chunk: Int
    var diagonal: Bool

    def __init__(
        out self, mut grid: GridMap[Self.D], mut starts: List[Cell], mut goals: List[Cell], mut out: List[GridPath],
        chunk: Int, diagonal: Bool,
    ):
        self.grid = Pointer(to=grid).unsafe_origin_cast[MutUntrackedOrigin]()
        self.starts = Pointer(to=starts).unsafe_origin_cast[MutUntrackedOrigin]()
        self.goals = Pointer(to=goals).unsafe_origin_cast[MutUntrackedOrigin]()
        self.out = Pointer(to=out).unsafe_origin_cast[MutUntrackedOrigin]()
        self.chunk = chunk
        self.diagonal = diagonal

    def run(self, k: Int):
        """Queries [k * chunk, (k + 1) * chunk) with one A* of their own; each writes only its own slot."""
        var lo = k * self.chunk
        var hi = min(lo + self.chunk, len(self.starts[]))
        var a = GridAStar[Self.D]()
        for q in range(lo, hi):
            self.out[][q] = a.find(self.grid[], self.starts[][q], self.goals[][q], self.diagonal)


def find_many[D: Int](
    mut grid: GridMap[D], mut starts: List[Cell], mut goals: List[Cell], diagonal: Bool = True, workers: Int = 0
) raises -> List[GridPath]:
    """A* for many agents at once: path q runs from `starts[q]` to `goals[q]`. The queries are cut into chunks and
    the chunks run on `workers` threads (0: one per physical core; 1: the calling thread). Every query is
    independent and reads only the grid, so the result equals `GridAStar.find` run in order, for any worker count
    (`tests/test_grid_nav.mojo`). The grid is taken `mut` only to hand out pointers; it is not written."""
    if len(starts) != len(goals):
        raise Error("find_many: starts and goals differ in length")
    var n = len(starts)
    var out = List[GridPath](capacity=n)
    for _ in range(n):
        out.append(GridPath())
    if n == 0:
        return out^
    var w = workers if workers > 0 else num_physical_cores()
    var chunks = min(n, 4 * w)
    var chunk = (n + chunks - 1) // chunks
    chunks = (n + chunk - 1) // chunk
    var task = _FindTask[D](grid, starts, goals, out, chunk, diagonal)
    comptime if _SERIAL_ONLY:
        for k in range(chunks):
            task.run(k)
    else:
        if w == 1:
            for k in range(chunks):
                task.run(k)
        else:
            def work(k: Int) {imm task}:
                task.run(k)

            parallelize(work, chunks, w)
    return out^


struct GridFlow[D: Int](Movable):
    """Cost to the nearest goal and the next cell toward it, for every cell (-1: a goal, or unreachable)."""

    var cost: List[Real]
    var next: List[Int]
    var heap: MinHeap
    var bq: BucketQueue

    def __init__(out self):
        self.cost = List[Real]()
        self.next = List[Int]()
        self.heap = MinHeap()
        self.bq = BucketQueue()

    def build(mut self, grid: GridMap[Self.D], goals: List[Cell], diagonal: Bool = True) -> Int:
        """Dijkstra from every passable goal; returns how many cells reach one. The move relation is symmetric
        (a corner cut is judged on the same side cells both ways), so costs from the goals are costs to them."""
        var n = grid.count()
        self.cost = List[Real](length=n, fill=Real(-1))
        self.next = List[Int](length=n, fill=-1)
        var ints = not diagonal  # integer costs: Dial's buckets (same pop order as the heap)
        self.heap.clear()
        self.bq.clear()
        var mv = Moves[Self.D](diagonal)
        mv.bind(grid)
        var done = List[Bool](length=n, fill=False)
        for gc in goals:
            if grid.passable_at(gc):
                var i = grid.index(gc)
                self.cost[i] = 0
                if ints:
                    self.bq.push(0, i)
                else:
                    self.heap.push(0, i)
        var reached = 0
        while (len(self.bq) if ints else len(self.heap)) > 0:
            var u = self.bq.pop() if ints else self.heap.pop()
            if done[u]:
                continue
            done[u] = True
            reached += 1
            var c = grid.cell(u)
            var cu = Real(Int(grid.cost[u]))
            for m in range(len(mv.off)):
                var v = mv.allowed_at(grid, c, u, m)
                if v < 0 or done[v]:
                    continue
                # walking v -> u enters u: cost of u times the step length
                var nc = self.cost[u] + mv.length[m] * cu
                if self.cost[v] < 0 or nc < self.cost[v]:
                    self.cost[v] = nc
                    self.next[v] = u
                    if ints:
                        self.bq.push(Int(nc), v)
                    else:
                        self.heap.push(nc, v)
        return reached

    def next_cell(self, grid: GridMap[Self.D], c: Cell) -> Cell:
        """The next cell toward the nearest goal; `c` itself at a goal or where no goal is reachable."""
        if not grid.inside(c):
            return c
        var i = grid.index(c)
        if self.next[i] < 0:
            return c
        return grid.cell(self.next[i])


def _frac_less(n1: Int64, d1: Int64, n2: Int64, d2: Int64) -> Bool:
    """n1/d1 < n2/d2 for d1, d2 > 0."""
    return n1 * d2 < n2 * d1


def line_clear[D: Int](g: GridMap[D], a: Cell, b: Cell) -> Bool:
    """The segment between the centres of `a` and `b` enters no blocked cell other than `a` and `b` (exact)."""
    var d = Cell(0)
    var step = Cell(0)
    var steps_left = Cell(0)
    var crossed = Cell(0)  # boundaries crossed per axis
    comptime for k in range(D):
        d[k] = abs(b[k] - a[k])
        step[k] = 1 if b[k] > a[k] else -1
        steps_left[k] = d[k]
    var c = a
    while True:
        var done = True
        comptime for k in range(D):
            if steps_left[k] > 0:
                done = False
        if done:
            return True
        # next crossing along axis k at t = (1 + 2 n_k) / (2 d_k) (centres at half cells); find the smallest
        var best = -1
        comptime for k in range(D):
            if steps_left[k] > 0:
                if best < 0 or _frac_less(1 + 2 * crossed[k], d[k], 1 + 2 * crossed[best], d[best]):
                    best = k
        var bn = 1 + 2 * crossed[best]
        var bd = d[best]
        comptime for k in range(D):
            if steps_left[k] > 0 and not _frac_less(bn, bd, 1 + 2 * crossed[k], d[k]):
                # same t as the best (ties: a corner or edge, the cells beside it are not entered)
                c[k] += step[k]
                crossed[k] += 1
                steps_left[k] -= 1
        if c != b and g.cost[g.index(c)] == 0:
            return False


struct _Frac(Copyable, ImplicitlyCopyable, Movable):
    """n / d with d > 0."""

    var n: Int64
    var d: Int64

    def __init__(out self, n: Int64, d: Int64):
        self.n = n
        self.d = d

    def less(self, o: Self) -> Bool:
        return self.n * o.d < o.n * self.d


struct _Shadows(Movable):
    """Open slope intervals (lo, hi), sorted by lo; two that only touch stay apart (a ray along the shared endpoint
    passes between two blocked cells through their common corner and enters neither)."""

    var lo: List[_Frac]
    var hi: List[_Frac]

    def __init__(out self):
        self.lo = List[_Frac]()
        self.hi = List[_Frac]()

    def covers(self, t: _Frac) -> Bool:
        """Some interval has lo < t < hi."""
        # the intervals are disjoint and sorted, so only the last one with lo < t can hold t
        var a = 0
        var b = len(self.lo)
        while a < b:
            var m = (a + b) // 2
            if self.lo[m].less(t):
                a = m + 1
            else:
                b = m
        return a > 0 and t.less(self.hi[a - 1])

    def add(mut self, lo: _Frac, hi: _Frac):
        """Union with (lo, hi), merging intervals that overlap (not ones that only touch). In place: the intervals
        from the first one ending after `lo` to the last one starting before `hi` are replaced by their union."""
        # first k with hi[k] > lo (they end in increasing order)
        var a = 0
        var b = len(self.lo)
        while a < b:
            var m = (a + b) // 2
            if lo.less(self.hi[m]):
                b = m
            else:
                a = m + 1
        var first = a
        var last = first  # one past the last interval with lo[k] < hi
        var cl = lo
        var ch = hi
        while last < len(self.lo) and self.lo[last].less(hi):
            if self.lo[last].less(cl):
                cl = self.lo[last]
            if ch.less(self.hi[last]):
                ch = self.hi[last]
            last += 1
        if last == first:
            self.lo.insert(first, cl)
            self.hi.insert(first, ch)
            return
        self.lo[first] = cl
        self.hi[first] = ch
        var drop = last - first - 1
        if drop > 0:
            for k in range(first + 1, len(self.lo) - drop):
                self.lo[k] = self.lo[k + drop]
                self.hi[k] = self.hi[k + drop]
            for _ in range(drop):
                _ = self.lo.pop()
                _ = self.hi.pop()


def _fov_2d[D: Int](g: GridMap[D], origin: Cell, radius: Real, mut out: List[Bool]):
    """D = 2, ring by ring: the same visibility as `line_clear` at O(r^2 log r) instead of a walk per cell.

    In the quarter where |minor| <= major (major = u, minor = v, one quarter per signed axis), the segment from the
    origin's centre to a target's centre can enter the interior of a cell only on an earlier ring (smaller u):
    within the target's own column it stays between the neighbours' interiors. So the target is visible exactly
    when its slope v / u lies in none of the open slope intervals that the blocked cells of rings 1 .. u - 1
    subtend (corner slopes (2v +- 1) / (2u +- 1)). A blocked cell of ring u itself never covers the slope of
    another cell of ring u ((v + 1) / u < (2v + 1) / (2u - 1) needs v > u - 1), so cells are added as met. Each quarter keeps its own intervals (a cell outside it cannot
    lie on a segment into it); cells on a diagonal belong to two quarters and get the same answer in both.
    Idea from restrictive precise-angle shadowcasting (Mingos 2010), here exact in integers."""
    var r = Int(radius)
    var r2 = radius * radius
    for q in range(4):
        var sh = _Shadows()
        for u in range(1, r + 1):
            for v in range(-u, u + 1):
                var c = origin
                if q == 0:
                    c[0] += Int64(u)
                    c[1] += Int64(v)
                elif q == 1:
                    c[0] -= Int64(u)
                    c[1] += Int64(v)
                elif q == 2:
                    c[0] += Int64(v)
                    c[1] += Int64(u)
                else:
                    c[0] += Int64(v)
                    c[1] -= Int64(u)
                if not g.inside(c):
                    continue
                var i = g.index(c)
                var vv = Int64(v)
                var uu = Int64(u)
                var dd = Real(u * u + v * v)
                if dd <= r2 and not sh.covers(_Frac(vv, uu)):
                    out[i] = True
                if g.cost[i] == 0:
                    # open slope interval of the cell's square: extreme corners (2v +- 1) / (2u +- 1)
                    var lo = _Frac(2 * vv - 1, 2 * uu - 1)
                    var alt = _Frac(2 * vv - 1, 2 * uu + 1)
                    if alt.less(lo):
                        lo = alt
                    var hi = _Frac(2 * vv + 1, 2 * uu - 1)
                    var alt2 = _Frac(2 * vv + 1, 2 * uu + 1)
                    if hi.less(alt2):
                        hi = alt2
                    sh.add(lo, hi)


def field_of_view[D: Int](g: GridMap[D], origin: Cell, radius: Real) -> List[Bool]:
    """Visible cells from `origin` within `radius` (centre distance), one flag per cell; see the module docstring.
    Owned cells do not block sight, blocked ones do. `origin` outside the grid sees nothing. D = 2 sweeps rings
    (`_fov_2d`, O(r^2 log r)); D = 3 walks a segment per cell (O(r^4))."""
    var out = List[Bool](length=g.count(), fill=False)
    if not g.inside(origin) or not (radius >= 0):
        return out^
    comptime if D == 2:
        out[g.index(origin)] = True
        _fov_2d[D](g, origin, radius, out)
        return out^
    var r = Int(radius)
    var lo = Cell(0)
    var hi = Cell(0)
    comptime for k in range(D):
        lo[k] = max(Int64(0), origin[k] - Int64(r))
        hi[k] = min(g.size[k] - 1, origin[k] + Int64(r))
    var ext = hi - lo + 1
    var n = 1
    comptime for k in range(D):
        n *= Int(ext[k])
    var r2 = radius * radius
    for i in range(n):
        var c = lo + _box_offset[D](i, ext)
        var dd: Real = 0
        comptime for k in range(D):
            var x = Real(Int(c[k] - origin[k]))
            dd += x * x
        if dd > r2:
            continue
        if line_clear[D](g, origin, c):
            out[g.index(c)] = True
    return out^
