"""Generations of despawned entity ids, shared by the six storage backends (ROADMAP 17.43).

A backend keeps `gens[id]`: the generation of the entity alive on `id`, or the one the next spawn there gets, always
past every handle given out on that id. Undo needs one exception. "delete a", then "spawn b on a's id", undone in
order, brings `a` back while `b`'s generation has been given out too: `gens[id]` goes back to `a.gen`, and the
generation to continue from after `a` dies again has to be kept somewhere. `Retired` keeps it, for those ids only: a
plain delete and its undo leave nothing here.
"""

from std.collections import Dict
from .entity import Entity


struct Retired(Copyable, Defaultable, Movable):
    var next: Dict[Int, Int]  # id alive on an older generation -> the generation the next spawn there gets

    def __init__(out self):
        self.next = Dict[Int, Int]()

    def ids(self) -> List[Int]:
        """Those in `next`, in order."""
        var out = List[Int]()
        for id in self.next.keys():
            out.append(id)
        sort(out)
        return out^

    def retire(mut self, mut gens: List[Int], mut free_ids: List[Int], e: Entity):
        """`e` was despawned: its id is free, and the next occupant's generation is past every one given out."""
        var g = e.gen + 1
        if len(self.next) > 0:
            g = max(g, self.next.pop(e.id, g))
        gens[e.id] = g
        free_ids.append(e.id)

    def reclaim(mut self, mut gens: List[Int], mut free_ids: List[Int], e: Entity) -> Bool:
        """Take `e`'s id off the free list for `e` itself. False, with nothing changed, when the id is in use or `e`
        was never given out. Searches from the end: an undo brings back what was retired last."""
        if e.id < 0 or e.id >= len(gens) or e.gen < 0 or e.gen >= gens[e.id]:
            return False
        for k in reversed(range(len(free_ids))):
            if free_ids[k] == e.id:
                _ = free_ids.pop(k)
                if gens[e.id] > e.gen + 1:
                    self.next[e.id] = gens[e.id]
                gens[e.id] = e.gen
                return True
        return False
