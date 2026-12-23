# tier: unit
"""`spatial.dyn_tree.DynTree` against a full loop over the same boxes.

 1. 20,000 random insertions, removals and moves with boxes from 1 mm to
    1 km, in 2D and 3D: every query finds exactly what the loop finds.
 2. Input in sorted order (a line, a row by row grid, boxes inside each
    other, one box many times, a floor under a grid, 60 random layouts of
    rows and layers), which makes a chain of a tree without rotations: the
    height stays below 4 log2(n), 8 log2(n) for boxes inside each other, and
    a query of one box looks at less than 10 log2(n) nodes. Measured over 400
    such layouts of 2,000 to 8,000 boxes: height 24 (median) to 51, nodes
    looked at 33 (median), 56 (99 %) to 101.
 3. Boxes without size, at 1e30, that only touch the query, and the empty
    tree.
 4. Taking everything out leaves an empty tree, and storage does not grow
    while the number of boxes stays the same.
"""

from geometry.aabb import AABB
from geometry.vec import PadW, Real, WorldType
from harness.runner import Suite
from scheduler.rng import Pcg32
from spatial.dyn_tree import DynTree


def box[D: Int](x: Real, y: Real, z: Real, h: Real) -> AABB[D]:
    var c = SIMD[WorldType, PadW[D]](0)
    var e = SIMD[WorldType, PadW[D]](0)
    var at = SIMD[WorldType, 4](x, y, z, 0)
    comptime for k in range(D):
        c[k] = at[k]
        e[k] = h
    return AABB[D](c - e, c + e)


def log2_up(n: Int) -> Int:
    var k = 0
    while (1 << k) < n:
        k += 1
    return k


def same_set(mut found: List[Int], want: List[Int]) -> Bool:
    """`want` is in ascending order."""
    if len(found) != len(want):
        return False
    sort(found)
    for i in range(len(want)):
        if found[i] != want[i]:
            return False
    return True


def churn[D: Int](mut s: Suite) raises:
    """1: random insertions, removals and moves."""
    var rng = Pcg32.seeded(20261223 + UInt64(D))
    var tree = DynTree[D]()
    var boxes = List[AABB[D]]()
    var leaf = List[Int]()
    for _ in range(600):
        boxes.append(box[D](0, 0, 0, 0))
        leaf.append(-1)
    var live = 0
    var peak = 0
    var wrong = 0
    var asked = 0
    var hits = 0
    var found = List[Int]()
    var want = List[Int]()
    for op in range(20000):
        var i = Int(rng.next_u32() % 600)
        # 1 mm to 1 km, most of them small
        var h = Real(0.0005) * Real(10.0) ** (Real(rng.next_f32()) * Real(rng.next_f32()) * 6)
        var span: Real = 60
        var b = box[D](Real(rng.next_f32()) * span, Real(rng.next_f32()) * span, Real(rng.next_f32()) * span, h)
        # the number of boxes goes up and down between 0 and 600
        var filling = (op // 2500) % 2 == 0
        if leaf[i] < 0:
            if filling or rng.next_u32() % 4 == 0:
                boxes[i] = b
                leaf[i] = tree.insert(i, b)
                live += 1
        elif filling or rng.next_u32() % 4 == 0:
            tree.remove(leaf[i])
            boxes[i] = b
            leaf[i] = tree.insert(i, b)
        else:
            tree.remove(leaf[i])
            leaf[i] = -1
            live -= 1
        peak = max(peak, live)
        if op % 4 == 0:
            var q = box[D](Real(rng.next_f32()) * span, Real(rng.next_f32()) * span, Real(rng.next_f32()) * span, Real(rng.next_f32()) * 5)
            found.clear()
            want.clear()
            _ = tree.query_region(q, found)
            for k in range(600):
                if leaf[k] >= 0 and boxes[k].overlaps(q):
                    want.append(k)
            asked += 1
            hits += len(want)
            if not same_set(found, want):
                wrong += 1
        if len(tree) != live:
            wrong += 1
    var d = String(D) + "D "
    s.check(asked == 5000 and hits > 10000, d + "the queries found something: " + String(hits) + " boxes in " + String(asked))
    s.eqi(wrong, 0, d + "queries that differ from the full loop")
    s.check(len(tree.nodes) <= 2 * peak, d + "storage: " + String(len(tree.nodes)) + " nodes for at most " + String(peak) + " boxes")
    for k in range(600):
        if leaf[k] >= 0:
            tree.remove(leaf[k])
    found.clear()
    var seen = tree.query_region(box[D](0, 0, 0, 1e6), found)
    s.check(len(tree) == 0 and len(found) == 0 and seen == 0 and tree.height() == 0, d + "everything taken out: an empty tree")


def in_order[D: Int](mut s: Suite, kind: Int, n: Int) raises:
    """2: sorted input."""
    var tree = DynTree[D]()
    var side = 1
    while side * side < n:
        side += 1
    var names = [String("a line"), String("a grid row by row"), String("boxes inside each other"), String("one box many times"), String("a line from both ends"), String("a floor under a grid")]
    var boxes = List[AABB[D]](capacity=n)
    for i in range(n):
        var b = box[D](Real(i) * 1.2, 0, 0, 0.5)
        if kind == 1:
            b = box[D](Real(i % side) * 1.2, Real(i // side) * 1.2, 0, 0.5)
        elif kind == 2:
            b = box[D](0, 0, 0, Real(i + 1) * 0.01)
        elif kind == 3:
            b = box[D](3, 4, 5, 0.5)
        elif kind == 4:
            b = box[D](Real(i // 2 if i % 2 == 0 else n - i // 2) * 1.2, 0, 0, 0.5)
        elif kind == 5:
            b = box[D](Real(i % side) * 1.2, Real(i // side) * 1.2, 0, 0.5) if i > 0 else box[D](0, 0, 0, Real(side) * 2)
        boxes.append(b)
        _ = tree.insert(i, b)
    var what = String(D) + "D " + names[kind] + ", " + String(n) + " boxes: "
    s.check(tree.height() <= (8 if kind == 2 else 4) * log2_up(n), what + "height " + String(tree.height()))
    if kind == 2 or kind == 3:
        return
    var looked = 0
    var found = List[Int]()
    for k in range(200):
        looked += tree.query_region(boxes[1 + (k * 7919) % (n - 1)], found)
    s.check(looked <= 200 * 10 * log2_up(n), what + "a query of one box looks at " + String(looked // 200) + " nodes")


def layouts(mut s: Suite) raises:
    """2: rows, columns and layers of random sizes, some with a floor under
    them, some shaken a little."""
    var rng = Pcg32.seeded(7)
    var tall = 0
    var looks = 0
    var high = 0
    var many = 0
    for _ in range(60):
        var n = 2000 + Int(rng.next_u32() % 6000)
        var row = 3 + Int(rng.next_u32() % 200)
        var col = 3 + Int(rng.next_u32() % 200)
        var gap = Real(1.0) + Real(rng.next_f32()) * 0.5
        var floor = rng.next_u32() % 3 == 0
        var shake = Real(rng.next_f32()) * 0.1 if rng.next_u32() % 2 == 0 else Real(0)
        var tree = DynTree[3]()
        var boxes = List[AABB[3]](capacity=n)
        for i in range(n):
            var b = box[3](Real(i % row) * gap + shake * Real(rng.next_f32()), Real(i // (row * col)) * gap, Real((i // row) % col) * gap + shake * Real(rng.next_f32()), 0.5)
            if floor and i == 0:
                b = box[3](0, -500, 0, 500)
            boxes.append(b)
            _ = tree.insert(i, b)
        var found = List[Int]()
        var looked = 0
        for k in range(100):
            looked += tree.query_region(boxes[1 + (k * 7919) % (n - 1)], found)
        tall = max(tall, tree.height())
        looks = max(looks, looked // 100)
        high += 1 if tree.height() > 4 * log2_up(n) else 0
        many += 1 if looked > 100 * 10 * log2_up(n) else 0
    s.eqi(high, 0, "60 random layouts: trees that are too high (the highest: " + String(tall) + ")")
    s.eqi(many, 0, "60 random layouts: queries that look at too many nodes (the most: " + String(looks) + ")")


def edges[D: Int](mut s: Suite) raises:
    """3: extreme boxes."""
    var d = String(D) + "D "
    var tree = DynTree[D]()
    var found = List[Int]()
    s.check(tree.query_region(box[D](0, 0, 0, 1), found) == 0 and len(found) == 0 and len(tree) == 0, d + "the empty tree finds nothing")
    var one = tree.insert(7, box[D](0, 0, 0, 0))
    _ = tree.query_region(box[D](0, 0, 0, 0), found)
    s.check(len(found) == 1 and found[0] == 7, d + "a point finds a box without size at the same place")
    found.clear()
    _ = tree.query_region(box[D](1, 0, 0, 1), found)
    s.check(len(found) == 1, d + "boxes that only touch overlap")
    found.clear()
    _ = tree.query_region(box[D](1.001, 0, 0, 1), found)
    s.check(len(found) == 0, d + "1 mm apart they do not")
    tree.remove(one)
    s.eqi(len(tree), 0, d + "the only box taken out")
    # huge boxes and boxes far away, next to small ones
    var boxes = List[AABB[D]]()
    for i in range(64):
        var far = Real(1e30) if i % 4 == 0 else (Real(-1e18) if i % 4 == 1 else Real(i))
        var h = Real(1e30) if i % 8 == 2 else Real(0.5)
        boxes.append(box[D](far, Real(i % 3), 0, h))
        _ = tree.insert(i, boxes[i])
    var wrong = 0
    for i in range(64):
        var want = List[Int]()
        for k in range(64):
            if boxes[k].overlaps(boxes[i]):
                want.append(k)
        found.clear()
        _ = tree.query_region(boxes[i], found)
        if not same_set(found, want):
            wrong += 1
    s.eqi(wrong, 0, d + "boxes of 1e30 m and at 1e30 m: queries that differ from the full loop")
    tree.clear()
    found.clear()
    _ = tree.query_region(box[D](0, 0, 0, 1e30), found)
    s.check(len(tree) == 0 and len(found) == 0, d + "cleared")


def main() raises:
    var s = Suite("dyn_tree")
    churn[2](s)
    churn[3](s)
    for kind in range(6):
        for n in [100, 10000]:
            in_order[2](s, kind, n)
            in_order[3](s, kind, n)
    layouts(s)
    edges[2](s)
    edges[3](s)
    s.finish()
