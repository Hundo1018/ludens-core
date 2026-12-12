# tier: unit
"""`nav.grid` (ROADMAP 17.109, issue #174): grid A*, flow fields, field of view and placement over D = 2 and 3.

Against independent references on random grids: A* (orthogonal, unit cost) against breadth-first distances; weighted
diagonal A* against the Dijkstra flow field from the goal; flow-field routes descend to the goal; the field of view
against a brute-force test of the segment against every blocked cell's open box, in exact integer arithmetic, plus
symmetry. Fixed cases: no corner cutting, a line through a wall corner, multi-goal flow equals the minimum of single
goals, placement that cuts the only corridor. Extremes: start = goal, blocked start, unreachable goal, a 256 x 256 open
grid and a 64^3 open volume corner to corner (closed form), invalid sizes, costs and ids."""

from std.math import sqrt
from harness.runner import Suite
from geometry.vec import Real
from nav.grid import (
    Cell, GridMap, GridAStar, GridFlow, GridPath, Moves, field_of_view, line_clear, reachable,
)


struct Rng:
    var s: UInt64

    def __init__(out self, seed: UInt64):
        self.s = seed

    def below(mut self, n: Int) -> Int:
        self.s = self.s * 6364136223846793005 + 1442695040888963407
        return Int((self.s >> 33) % UInt64(n))


def random_grid[D: Int](size: Cell, wall_pct: Int, max_cost: Int, mut r: Rng) raises -> GridMap[D]:
    var g = GridMap[D](size)
    for i in range(g.count()):
        if r.below(100) < wall_pct:
            g.cost[i] = 0
        else:
            g.cost[i] = UInt8(1 + r.below(max_cost))
    return g^


def random_cell[D: Int](g: GridMap[D], mut r: Rng) -> Cell:
    return g.cell(r.below(g.count()))


def bfs_dist[D: Int](g: GridMap[D], a: Cell) -> List[Int]:
    var mv = Moves[D](False)
    var dist = List[Int](length=g.count(), fill=-1)
    if not g.passable_at(a):
        return dist^
    var q = List[Int]()
    q.append(g.index(a))
    dist[q[0]] = 0
    var h = 0
    while h < len(q):
        var u = q[h]
        h += 1
        var c = g.cell(u)
        for m in range(len(mv.off)):
            if mv.allowed(g, c, m):
                var v = g.index(c + mv.off[m])
                if dist[v] < 0:
                    dist[v] = dist[u] + 1
                    q.append(v)
    return dist^


def path_ok[D: Int](g: GridMap[D], p: GridPath, diagonal: Bool) -> Bool:
    """Every step is an allowed move and the summed cost equals `p.cost` (to 1e-4 relative)."""
    var mv = Moves[D](diagonal)
    var total: Real = 0
    for k in range(1, len(p.cells)):
        var a = p.cells[k - 1]
        var d = p.cells[k] - a
        var found = -1
        for m in range(len(mv.off)):
            if mv.off[m] == d:
                found = m
        if found < 0 or not mv.allowed(g, a, found):
            return False
        total += mv.length[found] * Real(Int(g.cost[g.index(p.cells[k])]))
    return abs(total - p.cost) <= 1e-4 * max(Real(1), total)


def astar_vs_bfs[D: Int](mut s: Suite, size: Cell, label: String) raises:
    var r = Rng(UInt64(174 + D))
    var g = random_grid[D](size, 30, 1, r)
    var astar = GridAStar[D]()
    var bad = 0
    var found = 0
    for _ in range(150):
        var a = random_cell(g, r)
        var b = random_cell(g, r)
        var dist = bfs_dist(g, a)
        var p = astar.find(g, a, b, False)
        var want = dist[g.index(b)] if g.passable_at(b) else -1
        if p.found != (want >= 0):
            bad += 1
        elif p.found:
            found += 1
            if Int(p.cost) != want or len(p.cells) != want + 1 or not path_ok(g, p, False):
                bad += 1
    s.check(bad == 0 and found > 30, label + ": orthogonal A* equals BFS in 150 pairs (" + String(found) + " found, " + String(bad) + " differ)")


def astar_vs_flow[D: Int](mut s: Suite, size: Cell, label: String) raises:
    var r = Rng(UInt64(1740 + D))
    var g = random_grid[D](size, 25, 5, r)
    var astar = GridAStar[D]()
    var flow = GridFlow[D]()
    var bad = 0
    var found = 0
    for _ in range(40):
        var a = random_cell(g, r)
        var b = random_cell(g, r)
        var goals = List[Cell]()
        goals.append(b)
        _ = flow.build(g, goals, True)
        var p = astar.find(g, a, b, True)
        var want = flow.cost[g.index(a)] if g.passable_at(a) else Real(-1)
        if p.found != (want >= 0):
            bad += 1
        elif p.found:
            found += 1
            if abs(p.cost - want) > 1e-4 * max(Real(1), want) or not path_ok(g, p, True):
                bad += 1
            # the flow route from a descends to b
            var c = a
            var steps = 0
            var last = want + 1
            while c != b and steps <= g.count():
                var cc = flow.cost[g.index(c)]
                if not (cc < last):
                    bad += 1
                    break
                last = cc
                c = flow.next_cell(g, c)
                steps += 1
            if c != b:
                bad += 1
    s.check(bad == 0 and found > 10, label + ": weighted diagonal A* cost equals the flow field's, routes descend (" + String(found) + " found, " + String(bad) + " bad)")


def frac_lt(n1: Int64, d1: Int64, n2: Int64, d2: Int64) -> Bool:
    return n1 * d2 < n2 * d1


def brute_clear[D: Int](g: GridMap[D], a: Cell, b: Cell) -> Bool:
    """Segment between doubled centres A = 2a + 1, B = 2b + 1 against every blocked cell's open box (2w, 2w + 2)."""
    for i in range(g.count()):
        if g.cost[i] != 0:
            continue
        var w = g.cell(i)
        if w == a or w == b:
            continue
        # interval of t in (lo, hi), fractions with positive denominators; start with [0, 1]
        var lo_n: Int64 = 0
        var lo_d: Int64 = 1
        var hi_n: Int64 = 1
        var hi_d: Int64 = 1
        var empty = False
        comptime for k in range(D):
            var A = 2 * a[k] + 1
            var dk = 2 * (b[k] - a[k])
            var l = 2 * w[k]
            var h = 2 * w[k] + 2
            if dk == 0:
                if not (l < A and A < h):
                    empty = True
            else:
                var n1 = l - A
                var n2 = h - A
                var den = dk
                if den < 0:
                    n1 = -n1
                    n2 = -n2
                    den = -den
                var e_n = min(n1, n2)
                var x_n = max(n1, n2)
                if frac_lt(lo_n, lo_d, e_n, den):
                    lo_n = e_n
                    lo_d = den
                if frac_lt(x_n, den, hi_n, hi_d):
                    hi_n = x_n
                    hi_d = den
        if not empty and frac_lt(lo_n, lo_d, hi_n, hi_d):
            return False
    return True


def fov_vs_brute[D: Int](mut s: Suite, size: Cell, radius: Real, label: String) raises:
    var r = Rng(UInt64(17400 + D))
    var g = random_grid[D](size, 25, 1, r)
    var bad = 0
    var asym = 0
    var visible = 0
    var hidden = 0
    for _ in range(6):
        var o = random_cell(g, r)
        var vis = field_of_view[D](g, o, radius)
        for i in range(g.count()):
            var c = g.cell(i)
            var dd: Real = 0
            comptime for k in range(D):
                dd += Real(Int(c[k] - o[k])) * Real(Int(c[k] - o[k]))
            var want = dd <= radius * radius and brute_clear(g, o, c)
            if vis[i] != want:
                bad += 1
            if want:
                visible += 1
            elif dd <= radius * radius:
                hidden += 1
            if line_clear[D](g, o, c) != line_clear[D](g, c, o):
                asym += 1
    s.check(bad == 0, label + ": field of view equals the brute-force segment test (" + String(bad) + " differ, " + String(visible) + " visible, " + String(hidden) + " hidden)")
    s.check(asym == 0 and visible > 50 and hidden > 50, label + ": line of sight is symmetric (" + String(asym) + " asymmetric)")


def fixed_cases(mut s: Suite) raises:
    # no corner cutting: walls at (1,0) and (0,1); (0,0) -> (1,1) must go round, or not at all
    var g = GridMap[2](Cell(3, 3, 0, 0))
    g.set_blocked(Cell(1, 0, 0, 0))
    g.set_blocked(Cell(0, 1, 0, 0))
    var a = GridAStar[2]()
    var p = a.find(g, Cell(0, 0, 0, 0), Cell(1, 1, 0, 0), True)
    s.check(not p.found, "a cell boxed in by two walls cannot leave diagonally (no corner cutting)")
    s.check(line_clear[2](g, Cell(0, 0, 0, 0), Cell(2, 2, 0, 0)), "a sight line through the corner where two walls touch is clear")
    var g2 = GridMap[2](Cell(5, 1, 0, 0))
    g2.set_blocked(Cell(2, 0, 0, 0))
    s.check(not line_clear[2](g2, Cell(0, 0, 0, 0), Cell(4, 0, 0, 0)), "a wall between two cells in a row blocks the line")
    s.check(line_clear[2](g2, Cell(0, 0, 0, 0), Cell(2, 0, 0, 0)), "the wall itself is visible")
    # multi-goal flow = min of single-goal flows
    var r = Rng(9)
    var m = random_grid[2](Cell(30, 30, 0, 0), 20, 3, r)
    var goals = List[Cell]()
    goals.append(Cell(2, 3, 0, 0))
    goals.append(Cell(27, 25, 0, 0))
    goals.append(Cell(15, 1, 0, 0))
    for gc in goals:
        m.cost[m.index(gc)] = 1
    var all = GridFlow[2]()
    _ = all.build(m, goals, True)
    var mins = List[Real](length=m.count(), fill=Real(-1))
    for gc in goals:
        var one = GridFlow[2]()
        var l = List[Cell]()
        l.append(gc)
        _ = one.build(m, l, True)
        for i in range(m.count()):
            if one.cost[i] >= 0 and (mins[i] < 0 or one.cost[i] < mins[i]):
                mins[i] = one.cost[i]
    var worst: Real = 0
    var mism = 0
    for i in range(m.count()):
        if (mins[i] < 0) != (all.cost[i] < 0):
            mism += 1
        elif mins[i] >= 0:
            worst = max(worst, abs(mins[i] - all.cost[i]))
    s.check(mism == 0 and worst <= 1e-4, "three-goal flow equals the minimum of single-goal flows (worst " + String(worst) + ")")


def placement(mut s: Suite) raises:
    # a 9 x 5 room with a wall at x = 4 except a 1-cell gap at y = 2
    var g = GridMap[2](Cell(9, 5, 0, 0))
    for y in range(5):
        if y != 2:
            g.set_blocked(Cell(4, Int64(y), 0, 0))
    var a = Cell(0, 2, 0, 0)
    var b = Cell(8, 2, 0, 0)
    s.check(reachable(g, a, b), "the gap connects both halves")
    var before = g.owner.copy()
    s.check(not g.place_keeps_route(Cell(4, 2, 0, 0), Cell(1, 1, 0, 0), a, b), "a tower in the gap would cut the route")
    s.check(g.place_keeps_route(Cell(1, 0, 0, 0), Cell(2, 2, 0, 0), a, b), "a 2 x 2 tower in a corner keeps it")
    var same = True
    for i in range(len(before)):
        if before[i] != g.owner[i]:
            same = False
    s.check(same, "place_keeps_route leaves the grid as it was")
    g.place(Cell(1, 0, 0, 0), Cell(2, 2, 0, 0), 7)
    s.check(not g.can_place(Cell(2, 1, 0, 0), Cell(2, 2, 0, 0)), "an overlapping box does not fit")
    s.check(not g.can_place(Cell(3, 0, 0, 0), Cell(2, 1, 0, 0)), "a box over a wall does not fit")
    s.check(not g.can_place(Cell(8, 4, 0, 0), Cell(2, 1, 0, 0)), "a box past the edge does not fit")
    s.check(not g.can_place(Cell(0, 0, 0, 0), Cell(0, 1, 0, 0)), "an empty box does not fit")
    s.eqi(g.release(7), 4, "release frees the 4 cells")
    s.eqi(g.release(7), 0, "releasing again frees none")
    var v = GridMap[3](Cell(6, 6, 6, 0))
    v.place(Cell(1, 1, 1, 0), Cell(2, 3, 4, 0), 3)
    s.eqi(v.release(3), 24, "a 2 x 3 x 4 box in a volume owns 24 cells")
    var raised = 0
    try:
        g.place(Cell(0, 0, 0, 0), Cell(1, 1, 0, 0), -1)
    except:
        raised += 1
    try:
        g.set_cost(Cell(0, 0, 0, 0), 256)
    except:
        raised += 1
    try:
        g.set_cost(Cell(9, 0, 0, 0), 1)
    except:
        raised += 1
    try:
        _ = GridMap[2](Cell(0, 5, 0, 0))
    except:
        raised += 1
    try:
        _ = GridMap[3](Cell(1 << 10, 1 << 10, 1 << 10, 0))
    except:
        raised += 1
    s.eqi(raised, 5, "negative id, cost 256, cell outside, size 0 and 2^30 cells raise")


def extremes(mut s: Suite) raises:
    var g = GridMap[2](Cell(256, 256, 0, 0))
    var a = GridAStar[2]()
    var p = a.find(g, Cell(0, 0, 0, 0), Cell(255, 255, 0, 0), True)
    s.check(p.found and abs(p.cost - 255 * Real(1.4142135623730951)) <= 1e-2, "256 x 256 open, corner to corner: 255 sqrt 2 (" + String(p.cost) + ")")
    var p2 = a.find(g, Cell(0, 0, 0, 0), Cell(255, 100, 0, 0), True)
    var want2 = 100 * Real(1.4142135623730951) + 155
    s.check(p2.found and abs(p2.cost - want2) <= 1e-2, "256 x 256 open, (255, 100): 100 sqrt 2 + 155 (" + String(p2.cost) + ")")
    var v = GridMap[3](Cell(64, 64, 64, 0))
    var a3 = GridAStar[3]()
    var p3 = a3.find(v, Cell(0, 0, 0, 0), Cell(63, 63, 63, 0), True)
    s.check(p3.found and abs(p3.cost - 63 * Real(1.7320508075688772)) <= 1e-2 and len(p3.cells) == 64, "64^3 open volume corner to corner: 63 sqrt 3 in 64 cells (" + String(p3.cost) + ")")
    var same = a.find(g, Cell(5, 5, 0, 0), Cell(5, 5, 0, 0), True)
    s.check(same.found and same.cost == 0 and len(same.cells) == 1, "start = goal: one cell, cost 0")
    g.set_blocked(Cell(5, 5, 0, 0))
    s.check(not a.find(g, Cell(5, 5, 0, 0), Cell(9, 9, 0, 0), True).found, "a blocked start finds nothing")
    var box = GridMap[2](Cell(10, 10, 0, 0))
    for k in range(10):
        box.set_blocked(Cell(5, Int64(k), 0, 0))
    var q = a.find(box, Cell(0, 0, 0, 0), Cell(9, 9, 0, 0), True)
    s.check(not q.found and q.expanded == 50, "an unreachable goal expands the 50 reachable cells and stops")
    var r1 = a.find(g, Cell(0, 0, 0, 0), Cell(255, 100, 0, 0), True)
    var r2 = a.find(g, Cell(0, 0, 0, 0), Cell(255, 100, 0, 0), True)
    var eq = len(r1.cells) == len(r2.cells)
    if eq:
        for k in range(len(r1.cells)):
            eq = eq and r1.cells[k] == r2.cells[k]
    s.check(eq, "the same query twice gives the same cells (ties broken by index)")
    var one = GridMap[2](Cell(1, 1, 0, 0))
    var vis = field_of_view[2](one, Cell(0, 0, 0, 0), 0)
    s.check(vis[0], "a 1-cell grid: the origin sees itself at radius 0")
    var none = field_of_view[2](one, Cell(3, 0, 0, 0), 5)
    s.check(not none[0], "an origin outside the grid sees nothing")


def main() raises:
    var s = Suite("grid_nav")
    astar_vs_bfs[2](s, Cell(40, 30, 0, 0), "2D 40 x 30")
    astar_vs_bfs[3](s, Cell(12, 12, 12, 0), "3D 12^3")
    astar_vs_flow[2](s, Cell(40, 30, 0, 0), "2D 40 x 30")
    astar_vs_flow[3](s, Cell(12, 12, 12, 0), "3D 12^3")
    fov_vs_brute[2](s, Cell(25, 25, 0, 0), 9, "2D 25 x 25, r 9")
    fov_vs_brute[3](s, Cell(9, 9, 9, 0), 4.5, "3D 9^3, r 4.5")
    fixed_cases(s)
    placement(s)
    extremes(s)
    s.finish()
