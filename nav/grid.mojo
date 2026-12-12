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
so the same input gives the same path on every platform.

`field_of_view[D]`: a cell within `radius` (centre distance) is visible when the segment between the two cell centres
enters the interior of no blocked cell other than the target (blocked targets are visible: you see the wall). The walk
is Amanatides & Woo's DDA in exact integer arithmetic (centres at doubled coordinates, crossings compared by cross
multiplication), so a segment through a corner or along an edge never counts as entering the cells beside it.
Symmetric by construction: a sees b exactly when b sees a.

Occupancy: `can_place` / `place` / `release` boxes of `extent` cells with an owner id; `place_keeps_route` tries a
placement and answers whether `a` still reaches `b` (maze-building tower defence), leaving the grid as it was.
"""

from std.math import sqrt
from geometry.vec import Real
from nav.path import MinHeap

comptime Cell = SIMD[DType.int64, 4]
comptime _SQRT2: Real = 1.4142135623730951
comptime _SQRT3: Real = 1.7320508075688772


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

    def __init__(out self):
        self.g = List[Real]()
        self.parent = List[Int]()
        self.stamp = List[Int]()
        self.closed = List[Int]()
        self.gen = 0
        self.heap = MinHeap()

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
        self.heap.clear()
        var mv = Moves[Self.D](diagonal)
        mv.bind(grid)
        var s = grid.index(start)
        var t = grid.index(goal)
        self.g[s] = 0
        self.parent[s] = -1
        self.stamp[s] = gen
        self.heap.push(heuristic[Self.D](start, goal, diagonal), s)
        var reached = False
        while len(self.heap) > 0:
            var u = self.heap.pop()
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
                    self.heap.push(ng + heuristic[Self.D](vc, goal, diagonal), v)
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


struct GridFlow[D: Int](Movable):
    """Cost to the nearest goal and the next cell toward it, for every cell (-1: a goal, or unreachable)."""

    var cost: List[Real]
    var next: List[Int]
    var heap: MinHeap

    def __init__(out self):
        self.cost = List[Real]()
        self.next = List[Int]()
        self.heap = MinHeap()

    def build(mut self, grid: GridMap[Self.D], goals: List[Cell], diagonal: Bool = True) -> Int:
        """Dijkstra from every passable goal; returns how many cells reach one. The move relation is symmetric
        (a corner cut is judged on the same side cells both ways), so costs from the goals are costs to them."""
        var n = grid.count()
        self.cost = List[Real](length=n, fill=Real(-1))
        self.next = List[Int](length=n, fill=-1)
        self.heap.clear()
        var mv = Moves[Self.D](diagonal)
        mv.bind(grid)
        var done = List[Bool](length=n, fill=False)
        for gc in goals:
            if grid.passable_at(gc):
                var i = grid.index(gc)
                self.cost[i] = 0
                self.heap.push(0, i)
        var reached = 0
        while len(self.heap) > 0:
            var u = self.heap.pop()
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


def field_of_view[D: Int](g: GridMap[D], origin: Cell, radius: Real) -> List[Bool]:
    """Visible cells from `origin` within `radius` (centre distance), one flag per cell; see the module docstring.
    Owned cells do not block sight, blocked ones do. `origin` outside the grid sees nothing."""
    var out = List[Bool](length=g.count(), fill=False)
    if not g.inside(origin) or not (radius >= 0):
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
