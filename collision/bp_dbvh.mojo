"""Persistent (incremental) BVH broadphase: the frame-coherent path.

Every other `BroadPhase` implementation rebuilds from scratch each frame; this
one keeps a dynamic tree of FAT (margin-inflated) AABBs across frames, Box2D
dynamic-tree style:

  * `rebuild(items)` is INCREMENTAL: a proxy is touched only when its tight
    box escapes its stored fat box — the leaf is removed, re-inserted (best
    sibling by a surface heuristic) with a fresh fat box, and the PAIR CACHE
    is repaired locally (drop pairs involving movers, re-query movers).
  * The cache invariant: it holds every FAT-overlap pair. Two un-moved
    proxies' tight boxes can only overlap if their fat boxes do, so emitting
    with a tight-overlap filter reproduces the BruteForce pair set exactly
    (`test_dbvh` parity), while frames where nothing escapes its margin cost
    near zero tree work (`bench_dbvh` vs the rebuild path).

The tree is `spatial.dyn_tree.DynTree`, which rotates: bodies that join in
sorted order (a floor, a wall, a track) would otherwise make a chain, and the
first `rebuild` of 10,000 in a row took 723 ms (issue #310). A proxy missing
from a `rebuild` call (a removed body) leaves the tree and the cache that
call; there is no full reset (ROADMAP 17.100 item 5: `ContactScene6`'s
default broadphase).
"""

from geometry.aabb import AABB
from geometry.vec import Real
from spatial.dyn_tree import DynTree
from .broadphase import BroadPhase, Pair, BoxProxy

comptime _MARGIN: Real = 0.1


def _fatten[D: Int](b: AABB[D]) -> AABB[D]:
    return AABB[D](b.min - _MARGIN, b.max + _MARGIN)


def _contains[D: Int](outer: AABB[D], inner: AABB[D]) -> Bool:
    comptime for k in range(D):
        if inner.min[k] < outer.min[k] or inner.max[k] > outer.max[k]:
            return False
    return True


struct DbvhBroadPhase[D: Int](BroadPhase):
    comptime dim: Int = Self.D
    var tree: DynTree[Self.D]  # the fat boxes, item = proxy
    var leaf_of: List[Int]  # proxy -> leaf of `tree` (-1 = absent)
    var tight: List[BoxProxy[Self.D]]  # proxy -> current tight box
    var cache: List[Pair]  # all FAT-overlap pairs
    var count: Int
    var stamp: List[Int]  # proxy -> last `rebuild` call that listed it
    var epoch: Int

    def __init__(out self):
        self.tree = DynTree[Self.D]()
        self.leaf_of = List[Int]()
        self.tight = List[BoxProxy[Self.D]]()
        self.cache = List[Pair]()
        self.count = 0
        self.stamp = List[Int]()
        self.epoch = 0

    def rebuild(mut self, items: List[BoxProxy[Self.D]]) raises:
        self.count = len(items)
        self.epoch += 1
        # ensure proxy-indexed slots
        var maxp = 0
        for i in range(len(items)):
            if items[i].proxy > maxp:
                maxp = items[i].proxy
        while len(self.leaf_of) <= maxp:
            self.leaf_of.append(-1)
            self.tight.append(
                BoxProxy[Self.D](-1, AABB[Self.D](0, 0))
            )
            self.stamp.append(0)
        var moved = List[Int]()
        for i in range(len(items)):
            var p = items[i].proxy
            self.stamp[p] = self.epoch
            self.tight[p] = items[i]
            var leaf = self.leaf_of[p]
            if leaf == -1:
                self.leaf_of[p] = self.tree.insert(p, _fatten[Self.D](items[i].box))
                moved.append(p)
            elif not _contains[Self.D](self.tree.nodes[leaf].box, items[i].box):
                self.tree.remove(leaf)
                self.leaf_of[p] = self.tree.insert(p, _fatten[Self.D](items[i].box))
                moved.append(p)
        # proxies this call did not list leave the tree; their pairs are
        # dropped below with the movers' (they are not re-queried)
        var gone = List[Int]()
        for p in range(len(self.leaf_of)):
            var leaf = self.leaf_of[p]
            if leaf != -1 and self.stamp[p] != self.epoch:
                self.tree.remove(leaf)
                self.leaf_of[p] = -1
                gone.append(p)
        if len(moved) == 0 and len(gone) == 0:
            return
        # repair the pair cache locally: drop movers' pairs, re-query movers
        var is_moved = List[Bool]()
        for _ in range(len(self.leaf_of)):
            is_moved.append(False)
        for i in range(len(moved)):
            is_moved[moved[i]] = True
        for i in range(len(gone)):
            is_moved[gone[i]] = True
        var kept = List[Pair]()
        for c in range(len(self.cache)):
            if not is_moved[self.cache[c].a] and not is_moved[self.cache[c].b]:
                kept.append(self.cache[c])
        var cands = List[Int]()  # reused: cleared per query, buffer kept (17.79)
        for i in range(len(moved)):
            var p = moved[i]
            var leaf = self.leaf_of[p]
            cands.clear()
            _ = self.tree.query_region(self.tree.nodes[leaf].box, cands)
            for k in range(len(cands)):
                var q = cands[k]
                if q == p:
                    continue
                # both moved: let the smaller endpoint own the pair
                if is_moved[q] and q < p:
                    continue
                kept.append(Pair(min(p, q), max(p, q)))
        self.cache = kept^

    def leaf_count(self) -> Int:
        """Proxies in the tree now (a removed body's proxy leaves it)."""
        return len(self.tree)

    def height(self) -> Int:
        """Levels of the tree: 0 when it is empty, 1 for one proxy."""
        return self.tree.height()

    def pairs(self, mut out: List[Pair]) raises:
        # cache holds fat-overlap pairs; emit with the exact tight filter
        for c in range(len(self.cache)):
            var a = self.cache[c].a
            var b = self.cache[c].b
            if self.tight[a].box.overlaps(self.tight[b].box):
                out.append(Pair(a, b))

    def query_region(self, box: AABB[Self.D], mut out: List[Int]) raises:
        var cands = List[Int]()
        _ = self.tree.query_region(box, cands)
        for k in range(len(cands)):
            if self.tight[cands[k]].box.overlaps(box):
                out.append(cands[k])
