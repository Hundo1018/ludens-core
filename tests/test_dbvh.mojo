# tier: integration
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3
from geometry.aabb import AABB, AABB3
from scheduler.rng import Pcg32, Rng
from collision.broadphase import BroadPhase, BruteForce, Pair, BoxProxy
from collision.bp_dbvh import DbvhBroadPhase


def _rf(mut rng: Pcg32, lo: Real, hi: Real) -> Real:
    return lo + (hi - lo) * Real(rng.next_f32())


def _same_pairs(a: List[Pair], b: List[Pair]) -> Bool:
    if len(a) != len(b):
        return False
    for i in range(len(a)):
        var pa = min(a[i].a, a[i].b)
        var pb = max(a[i].a, a[i].b)
        var found = False
        for j in range(len(b)):
            if min(b[j].a, b[j].b) == pa and max(b[j].a, b[j].b) == pb:
                found = True
                break
        if not found:
            return False
    return True


def _keys(p: List[Pair], n: Int) -> List[Int]:
    var k = List[Int]()
    for i in range(len(p)):
        k.append(min(p[i].a, p[i].b) * n + max(p[i].a, p[i].b))
    sort(k)
    return k^


def _box(x: Real, y: Real, z: Real, half: Real) -> AABB[3]:
    return AABB[3].from_center(Vec3(x, y, z, 0), Vec3(half, half, half, 0))


def _agree(mut tree: DbvhBroadPhase[3], items: List[BoxProxy[3]], n: Int) raises -> Bool:
    """The pairs of `items` and what overlaps every 97th box, against
    `BruteForce`; proxies are below `n`."""
    var brute = BruteForce[3]()
    tree.rebuild(items)
    brute.rebuild(items)
    var pt = List[Pair]()
    var pb = List[Pair]()
    tree.pairs(pt)
    brute.pairs(pb)
    var ok = _keys(pt, n) == _keys(pb, n)
    for i in range(0, len(items), 97):
        var qt = List[Int]()
        var qb = List[Int]()
        tree.query_region(items[i].box, qt)
        brute.query_region(items[i].box, qb)
        sort(qt)
        sort(qb)
        ok = ok and qt == qb
    return ok


def _sorted_arrivals(mut s: Suite) raises:
    """Bodies often join in the order of their place: a floor, a wall, a
    track. Without rotations each made the tree a chain as deep as it had
    boxes, and the first `rebuild` took 723 ms for 10,000 (issue #310)."""
    comptime N = 10000
    for shape in range(4):
        var name: String
        var items = List[BoxProxy[3]]()
        for i in range(N):
            var x = 3 * Real(i)
            if shape == 0:
                items.append(BoxProxy[3](i, _box(x, 0, 0, 1)))
            elif shape == 1:
                items.append(BoxProxy[3](i, _box(-x, 0, 0, 1.6)))  # neighbours overlap
            elif shape == 2:
                items.append(BoxProxy[3](i, _box(3 * Real(i % 100), 0, 3 * Real(i // 100), 1)))
            else:
                # the same row over one floor as long as all of it
                items.append(BoxProxy[3](i, _box(x, 0, 0, 1) if i > 0 else AABB[3](Vec3(-9, -2, -9, 0), Vec3(3 * N, -0.5, 9, 0))))
        if shape == 0:
            name = "a row"
        elif shape == 1:
            name = "a row backwards, neighbours overlapping"
        elif shape == 2:
            name = "100 rows of 100"
        else:
            name = "a row on one floor"
        var tree = DbvhBroadPhase[3]()
        var ok = _agree(tree, items, N)
        var high = tree.height()
        # every box moves out of its margin, then every other one leaves
        for i in range(N):
            var b = items[i].box
            items[i].box = AABB[3](b.min + Vec3(0.5, 0, 0.7, 0), b.max + Vec3(0.5, 0, 0.7, 0))
        ok = _agree(tree, items, N) and ok
        high = max(high, tree.height())
        var half = List[BoxProxy[3]]()
        for i in range(0, N, 2):
            half.append(items[i])
        ok = _agree(tree, half, N) and ok and tree.leaf_count() == N // 2
        ok = _agree(tree, items, N) and ok and tree.leaf_count() == N
        high = max(high, tree.height())
        s.check(ok, name + ": pairs and overlaps equal BruteForce after a move, half leaving and coming back")
        # 14 levels hold 10,000 boxes at best
        s.check(high <= 40, name + ": " + String(high) + " levels for 10,000 boxes, at most 40")


def _odd_boxes(mut s: Suite) raises:
    """Boxes a scene can hold that say nothing about surface: all in one
    place, no size, as large as a number can be."""
    var tree = DbvhBroadPhase[3]()
    var items = List[BoxProxy[3]]()
    s.check(_agree(tree, items, 1) and tree.height() == 0, "no boxes")
    for i in range(600):
        items.append(BoxProxy[3](i, _box(0, 0, 0, 1)))
    s.check(_agree(tree, items, 1000) and tree.height() <= 40, "600 equal boxes: " + String(tree.height()) + " levels")
    for i in range(600, 800):
        items.append(BoxProxy[3](i, _box(Real(i), 0, 0, 0)))
    for i in range(800, 803):
        items.append(BoxProxy[3](i, _box(0, 0, 0, 1e30)))
    s.check(_agree(tree, items, 1000) and tree.leaf_count() == 803, "with points and three boxes of 1e30 m")
    items.clear()
    s.check(_agree(tree, items, 1) and tree.leaf_count() == 0 and tree.height() == 0, "all of them gone")


def main() raises:
    var s = Suite("dbvh")
    comptime N = 200
    var rng = Pcg32.seeded(7)

    # random boxes in a 20-cube, then 30 frames of jitter random-walk;
    # the incremental tree must reproduce BruteForce's pair set every frame.
    # (coordinates kept as three scalar lists: bare List[SIMD3] is hazardous)
    var cx = List[Real]()
    var cy = List[Real]()
    var cz = List[Real]()
    for _ in range(N):
        cx.append(_rf(rng, -10, 10))
        cy.append(_rf(rng, -10, 10))
        cz.append(_rf(rng, -10, 10))

    var dbvh = DbvhBroadPhase[3]()
    var brute = BruteForce[3]()
    var all_match = True
    var region_match = True
    for _ in range(30):
        var items = List[BoxProxy[3]]()
        for i in range(N):
            cx[i] += _rf(rng, -0.05, 0.05)
            cy[i] += _rf(rng, -0.05, 0.05)
            cz[i] += _rf(rng, -0.05, 0.05)
            var half = Vec3(0.6, 0.6, 0.6, 0)
            items.append(
                BoxProxy[3](
                    i,
                    AABB[3].from_center(Vec3(cx[i], cy[i], cz[i], 0), half),
                )
            )
        dbvh.rebuild(items)
        brute.rebuild(items)
        var pd = List[Pair]()
        var pb = List[Pair]()
        dbvh.pairs(pd)
        brute.pairs(pb)
        if not _same_pairs(pd, pb):
            all_match = False
            print("  pair mismatch: dbvh", len(pd), "brute", len(pb))
        var probe = AABB3(Vec3(-2, -2, -2, 0), Vec3(2, 2, 2, 0))
        var qd = List[Int]()
        var qb = List[Int]()
        dbvh.query_region(probe, qd)
        brute.query_region(probe, qb)
        if len(qd) != len(qb):
            region_match = False
    s.check(all_match, "30 jitter frames: pair-set parity with BruteForce")
    s.check(region_match, "query_region parity")

    # teleport a box far away and back: pairs stay exact through big moves
    var items2 = List[BoxProxy[3]]()
    for i in range(N):
        var c = Vec3(cx[i], cy[i], cz[i], 0)
        if i == 0:
            c = Vec3(100, 100, 100, 0)
        items2.append(BoxProxy[3](i, AABB[3].from_center(c, Vec3(0.6, 0.6, 0.6, 0))))
    dbvh.rebuild(items2)
    brute.rebuild(items2)
    var pd2 = List[Pair]()
    var pb2 = List[Pair]()
    dbvh.pairs(pd2)
    brute.pairs(pb2)
    s.check(_same_pairs(pd2, pb2), "teleport out: parity holds")

    # ROADMAP 17.100 item 5: a proxy left out of a call (a removed body)
    # leaves the tree even when another proxy joins in the same call, so the
    # proxy count is unchanged; then the set shrinks by one more
    var items3 = List[BoxProxy[3]]()
    for i in range(N):
        if i != 1:
            items3.append(items2[i])
    var near1 = items2[1].box
    items3.append(BoxProxy[3](N, near1))  # takes proxy 1's place
    var swap_ok = True
    for step in range(2):
        if step == 1:
            _ = items3.pop()  # proxy N removed: the set shrinks
        dbvh.rebuild(items3)
        brute.rebuild(items3)
        var pd3 = List[Pair]()
        var pb3 = List[Pair]()
        dbvh.pairs(pd3)
        brute.pairs(pb3)
        var qd3 = List[Int]()
        var qb3 = List[Int]()
        dbvh.query_region(near1, qd3)
        brute.query_region(near1, qb3)
        swap_ok = swap_ok and _same_pairs(pd3, pb3) and len(qd3) == len(qb3)
        for k in range(len(qd3)):
            swap_ok = swap_ok and qd3[k] != 1
    s.check(swap_ok, "proxy dropped while another joins, then a shrink: pairs and query_region match BruteForce")

    # ROADMAP 2.3 gate size: 1e4 boxes at bench_dbvh's density (a 93.6-cube),
    # 5 jitter frames (some boxes escape their fat margin each frame), plus
    # 50 boxes teleported across the world in the last frame; sorted pair
    # keys must equal BruteForce's every frame.
    comptime NB = 10000
    var bx = List[Real]()
    var by = List[Real]()
    var bz = List[Real]()
    for _ in range(NB):
        bx.append(_rf(rng, -46.8, 46.8))
        by.append(_rf(rng, -46.8, 46.8))
        bz.append(_rf(rng, -46.8, 46.8))
    var big = DbvhBroadPhase[3]()
    var bbr = BruteForce[3]()
    var big_ok = True
    var pairs_seen = 0
    for f in range(5):
        var items = List[BoxProxy[3]]()
        for i in range(NB):
            bx[i] += _rf(rng, -0.15, 0.15)
            by[i] += _rf(rng, -0.15, 0.15)
            if f == 4 and i % 200 == 0:
                bx[i] = -bx[i]
                bz[i] = -bz[i]
            items.append(BoxProxy[3](i, AABB[3].from_center(Vec3(bx[i], by[i], bz[i], 0), Vec3(0.5, 0.5, 0.5, 0))))
        big.rebuild(items)
        bbr.rebuild(items)
        var pd = List[Pair]()
        var pb = List[Pair]()
        big.pairs(pd)
        bbr.pairs(pb)
        var kd = _keys(pd, NB)
        var kb = _keys(pb, NB)
        pairs_seen += len(kb)
        if kd != kb:
            big_ok = False
            print("  1e4 frame", f, "pair mismatch: dbvh", len(kd), "brute", len(kb))
    print("  1e4 boxes, 5 frames: brute-force pairs", pairs_seen)
    s.check(big_ok and pairs_seen > 1000, "1e4 boxes, 5 jitter frames and a teleport: pair keys equal BruteForce")

    _sorted_arrivals(s)
    _odd_boxes(s)
    s.finish()
