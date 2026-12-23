"""A bounding-volume tree whose boxes come and go one at a time.

`BVH` (`bvh.mojo`) is built once over a whole set; this one is for a set that
changes a little every tick, such as the bodies at rest in a rigid-body
world. A new leaf goes down the path that adds the least surface (Goldsmith
and Salmon 1987; Box2D's dynamic tree), and every box on the way back up may
swap a child with a grandchild when that makes a smaller box (tree
rotations: Kensler 2008, Catto GDC 2019). Without them boxes that arrive in
sorted order, a floor laid row by row, make a chain: 10,000 boxes on a line
gave a tree 10,000 levels deep.

What a query finds does not depend on the shape of the tree, only its cost
does; the order of what it finds does depend on it.
"""

from std.bit import bit_width
from geometry.aabb import AABB
from geometry.vec import Real


@fieldwise_init
struct DynNode[dim: Int](Copyable, ImplicitlyCopyable, Movable):
    var box: AABB[Self.dim]
    var parent: Int32  # -1 for the root; in a free node the next free one
    var left: Int32  # -1 for a leaf
    var right: Int32
    var item: Int32  # leaves: the caller's number; others: levels below this one


struct DynTree[dim: Int](Movable, Sized):
    var nodes: List[DynNode[Self.dim]]
    var root: Int
    var _free: Int  # first free node, -1 for none
    var _leaves: Int

    def __init__(out self):
        self.nodes = List[DynNode[Self.dim]]()
        self.root = -1
        self._free = -1
        self._leaves = 0

    def __len__(self) -> Int:
        """How many boxes are in the tree."""
        return self._leaves

    def clear(mut self):
        self.nodes.clear()
        self.root = -1
        self._free = -1
        self._leaves = 0

    def insert(mut self, item: Int, box: AABB[Self.dim]) -> Int:
        """Adds a box and returns its leaf, the handle `remove` takes. The
        box must be finite."""
        var leaf = self._take(DynNode[Self.dim](box, -1, -1, -1, Int32(item)))
        self._leaves += 1
        if self.root < 0:
            self.root = leaf
            return leaf
        var i = self.root
        while self.nodes[i].left >= 0:
            # surface of a new parent here, against what the leaf adds to
            # this box and every box below it on the way down
            var joined = self.nodes[i].box.merge(box).surface_area()
            var grown = joined - self.nodes[i].box.surface_area()
            var l = Int(self.nodes[i].left)
            var r = Int(self.nodes[i].right)
            var cl = self._added(l, box)
            var cr = self._added(r, box)
            if joined < grown + cl and joined < grown + cr:
                break
            i = l if cl < cr else r
        var up = self.nodes[i].parent
        var p = self._take(DynNode[Self.dim](self.nodes[i].box.merge(box), up, Int32(i), Int32(leaf), 0))
        self.nodes[i].parent = Int32(p)
        self.nodes[leaf].parent = Int32(p)
        _ = self._measure(p)
        self._replace(Int(up), i, p)
        self._refit(Int(up))
        return leaf

    def remove(mut self, leaf: Int):
        """Takes out the box whose leaf `insert` returned."""
        self._leaves -= 1
        var p = Int(self.nodes[leaf].parent)
        self._give(leaf)
        if p < 0:
            self.root = -1
            return
        var other = Int(self.nodes[p].left)
        if other == leaf:
            other = Int(self.nodes[p].right)
        var up = self.nodes[p].parent
        self.nodes[other].parent = up
        self._replace(Int(up), p, other)
        self._give(p)
        self._refit(Int(up))

    def query_region(self, box: AABB[Self.dim], mut out: List[Int]) -> Int:
        """Appends the item of every box that overlaps `box`, touching
        included. Returns how many nodes it looked at."""
        var i = self.root
        if i < 0:
            return 0
        var seen = 0
        while True:
            seen += 1
            if self.nodes[i].box.overlaps(box):
                if self.nodes[i].left >= 0:
                    i = Int(self.nodes[i].left)
                    continue
                out.append(Int(self.nodes[i].item))
            # on to the next branch: up until this is a left child
            while True:
                var p = Int(self.nodes[i].parent)
                if p < 0:
                    return seen
                var r = Int(self.nodes[p].right)
                if r != i:
                    i = r
                    break
                i = p

    def height(self) -> Int:
        """Levels of the tree: 0 when it is empty, 1 for one box."""
        return 0 if self.root < 0 else Int(self._below(self.root)) + 1

    # ------------------------------------------------------------------

    def _take(mut self, node: DynNode[Self.dim]) -> Int:
        if self._free < 0:
            self.nodes.append(node)
            return len(self.nodes) - 1
        var i = self._free
        self._free = Int(self.nodes[i].parent)
        self.nodes[i] = node
        return i

    def _give(mut self, i: Int):
        self.nodes[i].parent = Int32(self._free)
        self._free = i

    @always_inline
    def _below(self, i: Int) -> Int32:
        """Levels below node `i`: 0 for a leaf."""
        return 0 if self.nodes[i].left < 0 else self.nodes[i].item

    @always_inline
    def _measure(mut self, i: Int) -> Bool:
        """Box and height of parent `i` from its children; False when they
        were right already."""
        var l = Int(self.nodes[i].left)
        var r = Int(self.nodes[i].right)
        var box = self.nodes[l].box.merge(self.nodes[r].box)
        var levels = max(self._below(l), self._below(r)) + 1
        if levels == self.nodes[i].item and box.min == self.nodes[i].box.min and box.max == self.nodes[i].box.max:
            return False
        self.nodes[i].box = box
        self.nodes[i].item = levels
        return True

    @always_inline
    def _replace(mut self, parent: Int, old: Int, new: Int):
        if parent < 0:
            self.root = new
        elif Int(self.nodes[parent].left) == old:
            self.nodes[parent].left = Int32(new)
        else:
            self.nodes[parent].right = Int32(new)

    @always_inline
    def _added(self, i: Int, box: AABB[Self.dim]) -> Real:
        """Surface that a leaf with `box` adds when it goes to node `i`."""
        var s = self.nodes[i].box.merge(box).surface_area()
        if self.nodes[i].left >= 0:
            s -= self.nodes[i].box.surface_area()
        return s

    def _refit(mut self, start: Int):
        """Repairs the parents from `start` up. A rotation looks two levels
        down, so two in a row that stay the same end it."""
        var i = start
        var same = 0
        while i >= 0 and same < 2:
            var changed = self._measure(i)
            changed = self._rotate(i) or changed
            same = 0 if changed else same + 1
            i = Int(self.nodes[i].parent)

    def _rotate(mut self, a: Int) -> Bool:
        """Swaps a child of `a` with a child of its other child, the one of
        the four ways that makes the box of the other child smallest, where
        that box gets smaller, or stays as large and the tree gets less high
        (equal boxes). Boxes inside each other gain nothing by surface, so a
        child that is far higher than the other gives up a level whatever it
        costs. Far: a floor under 10,000 boxes belongs next to all of them at
        the root, 20 levels apart; at a limit of 6 levels it was pushed down
        among them, and a query looked at 450 nodes instead of 46."""
        var x = Int(self.nodes[a].left)
        var y = Int(self.nodes[a].right)
        var hx = self._below(x)
        var hy = self._below(y)
        if hx == 0 and hy == 0:
            return False
        var worst = 2 * Int32(bit_width(UInt64(self._leaves))) + 8
        var forced = hx - hy > worst or hy - hx > worst
        var best: Real = Real.MAX if forced else Real(0)
        var level = self.nodes[a].item
        var down = -1  # the child of `a` that moves down
        var into = -1  # the child of `a` it moves into
        var out = -1  # the grandchild that takes its place
        for _ in range(2):
            # x moves down into y
            if self.nodes[y].left >= 0:
                var l = Int(self.nodes[y].left)
                var r = Int(self.nodes[y].right)
                var area = self.nodes[y].box.surface_area()
                for _ in range(2):
                    # in the place of l, next to r
                    var more = self.nodes[x].box.merge(self.nodes[r].box).surface_area() - area
                    if more <= best:
                        var high = max(self._below(l), max(self._below(x), self._below(r)) + 1) + 1
                        if high < level or (more < best and not forced):
                            best = more
                            level = high
                            down = x
                            into = y
                            out = l
                    swap(l, r)
            swap(x, y)
        if down < 0:
            return False
        self._replace(a, down, out)
        self._replace(into, out, down)
        self.nodes[out].parent = Int32(a)
        self.nodes[down].parent = Int32(into)
        _ = self._measure(into)
        self.nodes[a].item = level
        return True
