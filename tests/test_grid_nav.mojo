# tier: component
"""`nav.grid` (ROADMAP 17.109, issue #174): grid A*, flow fields, field of view and placement over D = 2 and 3.

Against independent references on random grids: A* (orthogonal, unit cost) against breadth-first distances; weighted
diagonal A* against the Dijkstra flow field from the goal; flow-field routes descend to the goal; the field of view
against a brute-force test of the segment against every blocked cell's open box, in exact integer arithmetic, plus
symmetry. Fixed cases: no corner cutting, a line through a wall corner, multi-goal flow equals the minimum of single
goals, placement that cuts the only corridor. Extremes: start = goal, blocked start, unreachable goal, a 256 x 256 open
grid and a 64^3 open volume corner to corner (closed form), invalid sizes, costs and ids."""

from std.collections import BinaryHeap
from std.math import sqrt
from harness.runner import Suite
from geometry.vec import Real
from nav.grid import (
    BucketQueue, Cell, GridMap, GridAStar, GridFlow, GridPath, Moves, field_of_view, field_of_view_walk, find_many,
    flow_many, line_clear, reachable,
)
from nav.path import SearchNode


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


def bucket_vs_heap(mut s: Suite) raises:
    """Dial's buckets pop in the same (key, index) order as the binary heap: 20000 random operations with keys
    anywhere in the window [last popped, last popped + 511], many ties, the queue emptied and refilled."""
    var r = Rng(1745)
    var bq = BucketQueue()
    var hp = BinaryHeap[SearchNode]()
    var bad = 0
    var pops = 0
    for round in range(4):
        bq.clear()
        hp.clear()
        var cur = round * 1000
        for op in range(5000):
            if len(hp) == 0 or r.below(3) != 0:
                # the first push after `clear` starts the window at `cur`; an emptied queue keeps its window
                var k = cur if op == 0 else cur + (511 if op % 97 == 0 else r.below(8 if round == 1 else 512))
                var v = r.below(50)
                bq.push(k, v)
                hp.push(SearchNode(Real(k), v))
            else:
                var kh = Int(hp.peek().key)
                var vh = hp.pop().id
                var vb = bq.pop()
                pops += 1
                if vh != vb:
                    bad += 1
                cur = kh
        while len(hp) > 0:
            var vh = hp.pop().id
            if bq.pop() != vh:
                bad += 1
            pops += 1
        if len(bq) != 0:
            bad += 1
    s.check(bad == 0 and pops > 10000, "bucket queue pops equal the heap's (" + String(pops) + " pops, " + String(bad) + " differ)")


def orthogonal_weighted[D: Int](mut s: Suite, size: Cell, label: String) raises:
    """Orthogonal moves with costs up to 255 (the bucket window's edge): A* cost equals the flow field's."""
    var r = Rng(UInt64(1746 + D))
    var g = random_grid[D](size, 20, 255, r)
    var astar = GridAStar[D]()
    var flow = GridFlow[D]()
    var bad = 0
    var found = 0
    for _ in range(40):
        var a = random_cell(g, r)
        var b = random_cell(g, r)
        var goals = List[Cell]()
        goals.append(b)
        _ = flow.build(g, goals, False)
        var p = astar.find(g, a, b, False)
        var want = flow.cost[g.index(a)] if g.passable_at(a) else Real(-1)
        if p.found != (want >= 0):
            bad += 1
        elif p.found:
            found += 1
            if p.cost != want or not path_ok(g, p, False):
                bad += 1
    s.check(bad == 0 and found > 10, label + ": orthogonal A* with costs 1..255 equals the flow field exactly (" + String(found) + " found, " + String(bad) + " bad)")


def same_path(a: GridPath, b: GridPath) -> Bool:
    if a.found != b.found or a.cost != b.cost or a.expanded != b.expanded or len(a.cells) != len(b.cells):
        return False
    for k in range(len(a.cells)):
        if a.cells[k] != b.cells[k]:
            return False
    return True


def many_vs_serial[D: Int](mut s: Suite, size: Cell, label: String) raises:
    """`find_many` on 1, 2, 3, 8 and the default number of workers equals `GridAStar.find` run in order (found,
    cost, every cell, expansion count), with and without diagonals; 0 and 1 queries; more workers than queries."""
    var r = Rng(UInt64(1747 + D))
    var g = random_grid[D](size, 25, 4, r)
    var starts = List[Cell]()
    var goals = List[Cell]()
    for _ in range(203):  # not a multiple of any chunk count
        starts.append(random_cell(g, r))
        goals.append(random_cell(g, r))
    var bad = 0
    var found = 0
    for diag in range(2):
        var d = diag == 1
        var ref_paths = List[GridPath]()
        var a = GridAStar[D]()
        for q in range(len(starts)):
            ref_paths.append(a.find(g, starts[q], goals[q], d))
            if ref_paths[q].found:
                found += 1
        var ws = List[Int]()
        for w in [1, 2, 3, 8, 0]:
            ws.append(w)
        for wi in range(len(ws)):
            var got = find_many[D](g, starts, goals, d, ws[wi])
            if len(got) != len(starts):
                bad += 1
                continue
            for q in range(len(starts)):
                if not same_path(got[q], ref_paths[q]):
                    bad += 1
    var empty_s = List[Cell]()
    var empty_g = List[Cell]()
    if len(find_many[D](g, empty_s, empty_g, True, 4)) != 0:
        bad += 1
    var one_s = List[Cell]()
    var one_g = List[Cell]()
    one_s.append(starts[0])
    one_g.append(goals[0])
    var one = find_many[D](g, one_s, one_g, True, 16)
    var a1 = GridAStar[D]()
    if len(one) != 1 or not same_path(one[0], a1.find(g, starts[0], goals[0], True)):
        bad += 1
    var raised = False
    try:
        _ = find_many[D](g, one_s, empty_g, True, 2)
    except:
        raised = True
    if not raised:
        bad += 1
    s.check(bad == 0 and found > 50, label + ": find_many equals serial A* for 1 / 2 / 3 / 8 / all workers (" + String(found) + " found, " + String(bad) + " differ)")


def fov_sweep_vs_lines(mut s: Suite) raises:
    """2D `field_of_view` (ring sweep) against `line_clear` per cell, the definition it must equal: 64 x 48 maps
    with 0 / 10 / 30 / 60 % walls and a checkerboard (every ray through corners), 30 origins each (corners and
    edges included), radius 0, 0.5, 1, 7.5, 40 and 200 (past the grid)."""
    var r = Rng(1749)
    var size = Cell(64, 48, 0, 0)
    var bad = 0
    var seen = 0
    var hidden = 0
    var radii = List[Real]()
    for x in [Real(0), Real(0.5), Real(1), Real(7.5), Real(40), Real(200)]:
        radii.append(x)
    for kind in range(5):
        var g = GridMap[2](size)
        for i in range(g.count()):
            var c = g.cell(i)
            if kind == 4:
                g.cost[i] = 0 if (c[0] + c[1]) % 2 == 1 else 1
            else:
                var pct = [0, 10, 30, 60][kind]
                g.cost[i] = 0 if r.below(100) < pct else 1
        for o in range(30):
            var org = Cell(Int64(r.below(64)), Int64(r.below(48)), 0, 0)
            if o == 0:
                org = Cell(0, 0, 0, 0)
            elif o == 1:
                org = Cell(63, 47, 0, 0)
            elif o == 2:
                org = Cell(0, 20, 0, 0)
            var rad = radii[o % len(radii)]
            var v = field_of_view[2](g, org, rad)
            for i in range(g.count()):
                var c = g.cell(i)
                var dx = Real(Int(c[0] - org[0]))
                var dy = Real(Int(c[1] - org[1]))
                var want = dx * dx + dy * dy <= rad * rad and line_clear[2](g, org, c)
                if v[i] != want:
                    bad += 1
                elif want:
                    seen += 1
                else:
                    hidden += 1
    s.check(bad == 0 and seen > 10000, "2D field of view sweep equals line_clear per cell (" + String(seen) + " visible, " + String(hidden) + " not, " + String(bad) + " differ)")


def maze_grid(w: Int, h: Int, mut r: Rng) raises -> GridMap[2]:
    """Corridors one cell wide (a depth-first maze on odd cells) with some walls knocked out: long straight jumps
    and many forced neighbours."""
    var g = GridMap[2](Cell(Int64(w), Int64(h), 0, 0))
    for i in range(g.count()):
        g.cost[i] = 0
    var stack = List[Int]()
    var cx = (w - 1) // 2
    var cy = (h - 1) // 2
    var seen = List[Bool](length=cx * cy, fill=False)
    stack.append(0)
    seen[0] = True
    g.cost[g.index(Cell(1, 1, 0, 0))] = 1
    while len(stack) > 0:
        var k = stack[len(stack) - 1]
        var x = k % cx
        var y = k // cx
        var opts = List[Int]()
        for d in range(4):
            var nx = x + [1, -1, 0, 0][d]
            var ny = y + [0, 0, 1, -1][d]
            if nx >= 0 and ny >= 0 and nx < cx and ny < cy and not seen[ny * cx + nx]:
                opts.append(d)
        if len(opts) == 0:
            _ = stack.pop()
            continue
        var d = opts[r.below(len(opts))]
        var nx = x + [1, -1, 0, 0][d]
        var ny = y + [0, 0, 1, -1][d]
        seen[ny * cx + nx] = True
        g.cost[g.index(Cell(Int64(2 * x + 1 + [1, -1, 0, 0][d]), Int64(2 * y + 1 + [0, 0, 1, -1][d]), 0, 0))] = 1
        g.cost[g.index(Cell(Int64(2 * nx + 1), Int64(2 * ny + 1), 0, 0))] = 1
        stack.append(ny * cx + nx)
    for _ in range(w * h // 40):
        g.cost[g.index(Cell(Int64(1 + r.below(w - 2)), Int64(1 + r.below(h - 2)), 0, 0))] = 1
    return g^


def jps_vs_astar(mut s: Suite) raises:
    """`find(jump=True)` (Jump Point Search) against A* on D = 2 maps with one cost: random walls 0 / 10 / 30 / 45 %,
    a maze, a checkerboard of 2 x 2 blocks (every diagonal squeezes past corners), a 1 x 60 and a 60 x 1 strip; cost
    1 and cost 7; diagonal moves (axis-only `jump` is plain A*, checked in `jps_falls_back`); 400 pairs each. Same
    found / not found, same cost, every step an allowed move (no corner cut), and fewer cells expanded in total."""
    var r = Rng(1751)
    var bad = 0
    var found = 0
    var exp_astar = 0
    var exp_jps = 0
    for kind in range(8):
        var g = GridMap[2](Cell(48, 36, 0, 0))
        if kind < 4:
            g = random_grid[2](Cell(48, 36, 0, 0), [0, 10, 30, 45][kind], 1, r)
        elif kind == 4:
            g = maze_grid(49, 37, r)
        elif kind == 5:
            for i in range(g.count()):
                var c = g.cell(i)
                g.cost[i] = 0 if ((c[0] // 2) + (c[1] // 2)) % 2 == 1 and r.below(3) > 0 else 1
        elif kind == 6:
            g = GridMap[2](Cell(1, 60, 0, 0))
            g.cost[g.index(Cell(0, 30, 0, 0))] = 0
        else:
            g = GridMap[2](Cell(60, 1, 0, 0))
        for cost in [1, 7]:
            for i in range(g.count()):
                if g.cost[i] != 0:
                    g.cost[i] = UInt8(cost)
            var a = GridAStar[2]()
            for _ in range(400):
                var p0 = random_cell(g, r)
                var p1 = random_cell(g, r)
                var want = a.find(g, p0, p1, True)
                var got = a.find(g, p0, p1, True, True)
                if want.found != got.found:
                    bad += 1
                    continue
                if not want.found:
                    continue
                found += 1
                exp_astar += want.expanded
                exp_jps += got.expanded
                var tol = 1e-5 * max(Real(1), want.cost)
                if abs(want.cost - got.cost) > tol or not path_ok(g, got, True) or got.cells[0] != p0:
                    bad += 1
                elif got.cells[len(got.cells) - 1] != p1:
                    bad += 1
    s.check(bad == 0 and found > 3000, "JPS equals A* cost on 8 maps x 2 costs (" + String(found) + " routes, " + String(bad) + " differ)")
    s.check(exp_jps * 3 < exp_astar, "JPS expands under a third of A*'s cells (" + String(exp_jps) + " against " + String(exp_astar) + ")")


def jps3_vs_astar(mut s: Suite) raises:
    """The same on D = 3 (26 moves): random walls 0 / 5 / 15 / 30 / 50 / 65 %, a 3D checkerboard with holes, rooms with
    doorways, a field of pillars, one straight shaft, a slab one cell thick, and lines longer than 64 and 128 cells
    (the scan is by words of 64) along each axis; cost 1 and cost 7."""
    var r = Rng(1755)
    var bad = 0
    var found = 0
    var exp_astar = 0
    var exp_jps = 0
    for kind in range(14):
        var size = Cell(14, 11, 12, 0)
        if kind == 9:
            size = Cell(1, 1, 40, 0)
        elif kind == 10:
            size = Cell(30, 1, 30, 0)
        elif kind == 11:
            size = Cell(140, 5, 4, 0)
        elif kind == 12:
            size = Cell(4, 131, 5, 0)
        elif kind == 13:
            size = Cell(5, 4, 66, 0)
        var g = GridMap[3](size)
        for i in range(g.count()):
            var c = g.cell(i)
            var wall = False
            if kind < 6:
                wall = r.below(100) < [0, 5, 15, 30, 50, 65][kind]
            elif kind == 6:
                wall = (c[0] + c[1] + c[2]) % 2 == 1 and r.below(3) > 0
            elif kind == 7:
                wall = (c[0] % 5 == 4 or c[1] % 5 == 4 or c[2] % 5 == 4) and r.below(8) > 0
            elif kind == 8:
                wall = c[0] % 3 == 1 and c[2] % 3 == 1
            elif kind >= 10:
                wall = r.below(100) < 20
            g.cost[i] = 0 if wall else 1
        for cost in [1, 7]:
            for i in range(g.count()):
                if g.cost[i] != 0:
                    g.cost[i] = UInt8(cost)
            var a = GridAStar[3]()
            for _ in range(300):
                var p0 = random_cell(g, r)
                var p1 = random_cell(g, r)
                var want = a.find(g, p0, p1, True)
                var got = a.find(g, p0, p1, True, True)
                if want.found != got.found:
                    bad += 1
                    continue
                if not want.found:
                    continue
                found += 1
                exp_astar += want.expanded
                exp_jps += got.expanded
                if abs(want.cost - got.cost) > 1e-5 * max(Real(1), want.cost) or not path_ok(g, got, True):
                    bad += 1
                elif got.cells[0] != p0 or got.cells[len(got.cells) - 1] != p1:
                    bad += 1
    s.check(bad == 0 and found > 5000, "3D JPS equals A* cost on 14 maps x 2 costs (" + String(found) + " routes, " + String(bad) + " differ)")
    s.check(exp_jps * 2 < exp_astar, "3D JPS expands under half of A*'s cells (" + String(exp_jps) + " against " + String(exp_astar) + ")")


def jps_falls_back(mut s: Suite) raises:
    """`jump=True` where JPS does not apply is plain A*, route for route: weighted 2D cells, axis-only moves on one
    cost, both in 2D and 3D. A 2D map whose only differing cost is under an owned cell (owned cells are not passable, so it still
    counts as one cost) does use JPS."""
    var r = Rng(1752)
    var bad = 0
    var g = random_grid[2](Cell(40, 30, 0, 0), 20, 5, r)
    var a = GridAStar[2]()
    for _ in range(100):
        var p0 = random_cell(g, r)
        var p1 = random_cell(g, r)
        for diag in range(2):
            if not same_path(a.find(g, p0, p1, diag == 1), a.find(g, p0, p1, diag == 1, True)):
                bad += 1
    var u = GridMap[2](Cell(30, 30, 0, 0))
    u.set_cost(Cell(10, 10, 0, 0), 9)
    u.owner[u.index(Cell(10, 10, 0, 0))] = 3
    var g1x = random_grid[2](Cell(40, 30, 0, 0), 25, 1, r)
    for _ in range(100):
        var p0 = random_cell(g1x, r)
        var p1 = random_cell(g1x, r)
        if not same_path(a.find(g1x, p0, p1, False), a.find(g1x, p0, p1, False, True)):
            bad += 1
    var pj = a.find(u, Cell(0, 0, 0, 0), Cell(29, 29, 0, 0), True, True)
    var pa = a.find(u, Cell(0, 0, 0, 0), Cell(29, 29, 0, 0), True)
    if pj.expanded >= pa.expanded or abs(pj.cost - pa.cost) > 1e-4:
        bad += 1
    var g3 = random_grid[3](Cell(10, 10, 10, 0), 25, 1, r)
    var gw = g3.copy()  # the same walls, costs 1..3
    for i in range(gw.count()):
        if gw.cost[i] != 0:
            gw.cost[i] = UInt8(1 + r.below(3))
    var a3 = GridAStar[3]()
    for _ in range(60):
        var p0 = random_cell(g3, r)
        var p1 = random_cell(g3, r)
        for diag in range(2):
            var want = a3.find(gw, p0, p1, True) if diag == 1 else a3.find(g3, p0, p1, False)
            var got = a3.find(gw, p0, p1, True, True) if diag == 1 else a3.find(g3, p0, p1, False, True)
            if not same_path(want, got):
                bad += 1
    var starts = List[Cell]()
    var goals = List[Cell]()
    var g1 = random_grid[2](Cell(40, 30, 0, 0), 25, 1, r)
    for _ in range(77):
        starts.append(random_cell(g1, r))
        goals.append(random_cell(g1, r))
    var many = find_many[2](g1, starts, goals, True, 3, True)
    for q in range(len(starts)):
        if not same_path(many[q], a.find(g1, starts[q], goals[q], True, True)):
            bad += 1
    s.check(bad == 0, "jump=True is plain A* on weighted cells and axis-only moves in 2D and 3D, uses JPS past an owned cell, find_many(jump) equals serial (" + String(bad) + " differ)")


def fov3_sweep_vs_lines(mut s: Suite) raises:
    """3D `field_of_view` (shell sweep) against `field_of_view_walk` (a `line_clear` walk per cell), the definition it
    must equal: 20 x 16 x 12 volumes with 0 / 5 / 20 / 45 % walls, a 3D checkerboard (rays through edges and corners),
    terrain (solid below a height field, rooms with doorways), 1 x 1 x 30 and 30 x 1 x 1 columns; 12 origins each
    (corners and edges included); radius 0, 0.5, 1, 1.8, 6.5, 40 (past the volume)."""
    var r = Rng(1753)
    var bad = 0
    var seen = 0
    var hidden = 0
    var radii = List[Real]()
    for x in [Real(0), Real(0.5), Real(1), Real(1.8), Real(6.5), Real(40)]:
        radii.append(x)
    for kind in range(8):
        var size = Cell(20, 16, 12, 0)
        if kind == 6:
            size = Cell(1, 1, 30, 0)
        elif kind == 7:
            size = Cell(30, 1, 1, 0)
        var g = GridMap[3](size)
        for i in range(g.count()):
            var c = g.cell(i)
            if kind < 4:
                g.cost[i] = 0 if r.below(100) < [0, 5, 20, 45][kind] else 1
            elif kind == 4:
                g.cost[i] = 0 if (c[0] + c[1] + c[2]) % 2 == 1 else 1
            elif kind == 5:
                var hgt = 3 + (c[0] * 7 + c[1] * 3) % 4
                var room = c[0] >= 4 and c[0] <= 12 and c[1] >= 3 and c[1] <= 10 and c[2] >= 5 and c[2] <= 9
                var shell = room and (c[0] == 4 or c[0] == 12 or c[1] == 3 or c[1] == 10 or c[2] == 9)
                var door = c[0] == 4 and c[1] == 6 and c[2] < 8
                g.cost[i] = 0 if c[2] < hgt or (shell and not door) else 1
            elif kind == 6 or kind == 7:
                g.cost[i] = 0 if i == 17 else 1
        for o in range(12):
            var org = g.cell(r.below(g.count()))
            if o == 0:
                org = Cell(0, 0, 0, 0)
            elif o == 1:
                org = size - Cell(1, 1, 1, 0)
            elif o == 2:
                org = Cell(0, size[1] // 2, size[2] - 1, 0)
            var rad = radii[o % len(radii)]
            var v = field_of_view[3](g, org, rad)
            var w = field_of_view_walk[3](g, org, rad)
            for i in range(g.count()):
                if v[i] != w[i]:
                    bad += 1
                elif w[i]:
                    seen += 1
                else:
                    hidden += 1
    s.check(bad == 0 and seen > 15000, "3D field of view sweep equals the walk per cell (" + String(seen) + " visible, " + String(hidden) + " not, " + String(bad) + " differ)")


def same_flow[D: Int](a: GridFlow[D], b: GridFlow[D]) -> Bool:
    if len(a.cost) != len(b.cost):
        return False
    for i in range(len(a.cost)):
        if a.cost[i] != b.cost[i] or a.next[i] != b.next[i]:
            return False
    return True


def flow_goal_sets[D: Int](g: GridMap[D], mut r: Rng) -> List[List[Cell]]:
    """Eleven goal sets: random singles and triples, a corner, the same cell three times, a wall, outside, none."""
    var sets = List[List[Cell]]()
    for k in range(5):
        var one = List[Cell]()
        one.append(random_cell[D](g, r))
        if k % 2 == 1:
            one.append(random_cell[D](g, r))
            one.append(random_cell[D](g, r))
        sets.append(one^)
    var corner = List[Cell]()
    corner.append(Cell(0))
    sets.append(corner^)
    var far = List[Cell]()
    far.append(g.size - Cell(1, 1, Int64(1 if D == 3 else 0), 0))
    sets.append(far^)
    var dup = List[Cell]()
    var c = random_cell[D](g, r)
    dup.append(c)
    dup.append(c)
    dup.append(c)
    sets.append(dup^)
    var wall = List[Cell]()
    for i in range(g.count()):
        if not g.passable(i):
            wall.append(g.cell(i))
            break
    sets.append(wall^)
    var outside = List[Cell]()
    outside.append(Cell(-1, 0, 0, 0))
    sets.append(outside^)
    sets.append(List[Cell]())
    return sets^


def flow_many_vs_serial[D: Int](mut s: Suite, size: Cell, label: String) raises:
    """`flow_many` equals `GridFlow.build` per goal set, cost and next cell, on 1 / 2 / 3 / 8 / all workers."""
    var r = Rng(238)
    var bad = 0
    var fields = 0
    var reached_any = 0
    for trial in range(4):
        var g = random_grid[D](size, 10 + 15 * trial, 1 + 2 * trial, r)
        var sets = flow_goal_sets[D](g, r)
        for diag in range(2):
            var want = List[GridFlow[D]]()
            var want_n = List[Int]()
            for q in range(len(sets)):
                var f = GridFlow[D]()
                want_n.append(f.build(g, sets[q], diag == 1))
                want.append(f^)
            var ws = [1, 2, 3, 8, 0]
            for w in ws:
                var got = flow_many[D](g, sets, diag == 1, w)
                for q in range(len(sets)):
                    fields += 1
                    if got[1][q] != want_n[q] or not same_flow[D](got[0][q], want[q]):
                        bad += 1
                    if got[1][q] > 0:
                        reached_any += 1
    s.check(bad == 0 and fields == 4 * 2 * 5 * 11 and reached_any > 200,
            label + ": flow_many equals serial GridFlow.build on 1 / 2 / 3 / 8 / all workers (" + String(fields)
            + " fields, " + String(bad) + " differ)")


def flow_many_extremes(mut s: Suite) raises:
    """All walls, a one-cell corridor, a goal in the corner, an unreachable room, overlapping goals, no goal sets."""
    # all walls: nothing is reached, every cost -1
    var walls = GridMap[2](Cell(16, 8, 0, 0))
    for i in range(walls.count()):
        walls.cost[i] = 0
    var sets = List[List[Cell]]()
    var g0 = List[Cell]()
    g0.append(Cell(3, 3, 0, 0))
    sets.append(g0^)
    var a = flow_many[2](walls, sets, True, 4)
    var none = a[1][0] == 0
    for i in range(walls.count()):
        none = none and a[0][0].cost[i] == -1 and a[0][0].next[i] == -1
    s.check(none, "all walls: no cell reached, every cost and next -1")

    # a 1-cell corridor 200 long, goal at the left end in the corner: cost is the distance, next points left
    var cor = GridMap[2](Cell(200, 3, 0, 0))
    for x in range(200):
        cor.cost[cor.index(Cell(Int64(x), 0, 0, 0))] = 0
        cor.cost[cor.index(Cell(Int64(x), 2, 0, 0))] = 0
    var cs = List[List[Cell]]()
    var left = List[Cell]()
    left.append(Cell(0, 1, 0, 0))
    cs.append(left^)
    var both = List[Cell]()
    both.append(Cell(0, 1, 0, 0))
    both.append(Cell(199, 1, 0, 0))
    cs.append(both^)
    var b = flow_many[2](cor, cs, True, 3)
    var line = b[1][0] == 200 and b[1][1] == 200
    for x in range(1, 200):
        var i = cor.index(Cell(Int64(x), 1, 0, 0))
        line = line and b[0][0].cost[i] == Real(x) and b[0][0].next[i] == cor.index(Cell(Int64(x - 1), 1, 0, 0))
        line = line and b[0][1].cost[i] == Real(min(x, 199 - x))
    s.check(line, "one-cell corridor: cost is the distance to the corner goal, two ends split it at the middle")

    # a room walled off from the goal: its cells stay -1 and the count leaves them out
    var room = GridMap[2](Cell(20, 20, 0, 0))
    for k in range(20):
        room.cost[room.index(Cell(10, Int64(k), 0, 0))] = 0
    var rs = List[List[Cell]]()
    var rg = List[Cell]()
    rg.append(Cell(19, 19, 0, 0))
    rs.append(rg^)
    var c = flow_many[2](room, rs, True, 2)
    var unreached = c[1][0] == 9 * 20
    for y in range(20):
        for x in range(10):
            unreached = unreached and c[0][0].cost[room.index(Cell(Int64(x), Int64(y), 0, 0))] == -1
    s.check(unreached, "a walled-off half is unreachable (-1) and not counted (" + String(c[1][0]) + " reached)")

    # overlapping goals: a goal listed three times and a superset with a duplicate give the plain single-goal field
    var open = GridMap[2](Cell(30, 30, 0, 0))
    var os = List[List[Cell]]()
    var single = List[Cell]()
    single.append(Cell(7, 9, 0, 0))
    os.append(single^)
    var three = List[Cell]()
    three.append(Cell(7, 9, 0, 0))
    three.append(Cell(7, 9, 0, 0))
    three.append(Cell(7, 9, 0, 0))
    os.append(three^)
    var d = flow_many[2](open, os, True, 8)
    ref dfl = d[0]
    var same3 = same_flow[2](dfl[0], dfl[1])
    s.check(same3 and d[1][0] == 900, "the same goal three times equals it once")

    var empty = List[List[Cell]]()
    var e = flow_many[2](open, empty, True, 0)
    s.check(len(e[0]) == 0 and len(e[1]) == 0, "no goal sets: no fields")


def main() raises:
    var s = Suite("grid_nav")
    astar_vs_bfs[2](s, Cell(40, 30, 0, 0), "2D 40 x 30")
    astar_vs_bfs[3](s, Cell(12, 12, 12, 0), "3D 12^3")
    astar_vs_flow[2](s, Cell(40, 30, 0, 0), "2D 40 x 30")
    astar_vs_flow[3](s, Cell(12, 12, 12, 0), "3D 12^3")
    bucket_vs_heap(s)
    orthogonal_weighted[2](s, Cell(40, 30, 0, 0), "2D 40 x 30")
    orthogonal_weighted[3](s, Cell(12, 12, 12, 0), "3D 12^3")
    many_vs_serial[2](s, Cell(40, 30, 0, 0), "2D 40 x 30")
    many_vs_serial[3](s, Cell(12, 12, 12, 0), "3D 12^3")
    flow_many_vs_serial[2](s, Cell(40, 30, 0, 0), "2D 40 x 30")
    flow_many_vs_serial[3](s, Cell(12, 12, 12, 0), "3D 12^3")
    flow_many_extremes(s)
    jps_vs_astar(s)
    jps3_vs_astar(s)
    jps_falls_back(s)
    fov_sweep_vs_lines(s)
    fov3_sweep_vs_lines(s)
    fov_vs_brute[2](s, Cell(25, 25, 0, 0), 9, "2D 25 x 25, r 9")
    fov_vs_brute[3](s, Cell(9, 9, 9, 0), 4.5, "3D 9^3, r 4.5")
    fixed_cases(s)
    placement(s)
    extremes(s)
    s.finish()
