"""`IslandWork`: a step's contacts grouped by island, for the island-parallel and tiered solves (ROADMAP 17.100 item 6).
The scene keeps one and refills it, so a steady scene allocates nothing here (#308)."""

from .rigid6 import Body6
from .body_set import BodySet
from .contact6 import ContactConstraint, contact_island


def _refill(mut l: List[Int], n: Int, v: Int):
    """`l` = `n` times `v`, in the memory it has."""
    l.clear()
    for _ in range(n):
        l.append(v)


struct IslandWork(Movable):
    var labels: List[Int]  # islands in first-seen slot order
    var first: List[Int]  # each island's first slot
    var pairs: List[ContactConstraint]  # contacts regrouped per island, `plo[k] ..< phi[k]`, keeping their order
    var plo: List[Int]
    var phi: List[Int]
    var order: List[Int]  # where each of `pairs` came from
    var members: List[Int]  # slots of island k, ascending: `mstart[k] ..< mstart[k + 1]`
    var mstart: List[Int]
    var tier: List[Int]  # per island and the islands due, filled by the tiered solve
    var todo: List[Int]
    var _ordinal: List[Int]
    var _fill: List[Int]
    var _pl: List[Int]

    def __init__(out self):
        self.labels = List[Int]()
        self.first = List[Int]()
        self.pairs = List[ContactConstraint]()
        self.plo = List[Int]()
        self.phi = List[Int]()
        self.order = List[Int]()
        self.members = List[Int]()
        self.mstart = List[Int]()
        self.tier = List[Int]()
        self.todo = List[Int]()
        self._ordinal = List[Int]()
        self._fill = List[Int]()
        self._pl = List[Int]()

    def partition[B: Body6](mut self, bset: BodySet[B], pairs: List[ContactConstraint]):
        """Group `pairs` and the bodies by island: two stable counting sorts, O(bodies + pairs). A pair in no island
        (both ends inert) is left out."""
        var n = len(bset.bodies)
        self.labels.clear()
        self.first.clear()
        _refill(self._ordinal, n, -1)
        for i in range(n):
            var l = bset.island[i] if i < len(bset.island) else -1
            if l >= 0 and self._ordinal[l] < 0:
                self._ordinal[l] = len(self.labels)
                self.labels.append(l)
                self.first.append(i)
        var k = len(self.labels)
        _refill(self.mstart, k + 1, 0)
        for i in range(n):
            var l = bset.island[i] if i < len(bset.island) else -1
            if l >= 0:
                self.mstart[self._ordinal[l] + 1] += 1
        for o in range(k):
            self.mstart[o + 1] += self.mstart[o]
        self._fill.clear()
        for o in range(k):
            self._fill.append(self.mstart[o])
        _refill(self.members, self.mstart[k], -1)
        for i in range(n):
            var l = bset.island[i] if i < len(bset.island) else -1
            if l >= 0:
                var o = self._ordinal[l]
                self.members[self._fill[o]] = i
                self._fill[o] += 1
        _refill(self.plo, k + 1, 0)
        self._pl.clear()
        for pc in range(len(pairs)):
            var l = contact_island(bset, pairs[pc])
            var o = self._ordinal[l] if l >= 0 else -1
            self._pl.append(o)
            if o >= 0:
                self.plo[o + 1] += 1
        for o in range(k):
            self.plo[o + 1] += self.plo[o]
        self._fill.clear()
        self.phi.clear()
        for o in range(k):
            self._fill.append(self.plo[o])
            self.phi.append(self.plo[o + 1])
        _refill(self.order, self.plo[k], -1)
        for pc in range(len(pairs)):
            var o = self._pl[pc]
            if o >= 0:
                self.order[self._fill[o]] = pc
                self._fill[o] += 1
        self.pairs.clear()
        for j in range(len(self.order)):
            self.pairs.append(pairs[self.order[j]])
