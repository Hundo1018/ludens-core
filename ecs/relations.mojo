"""Entity relationships as first-class data (the flecs-v4-style pair store).

A relation is a typed edge `(rel, source, target)` between two entities —
`ChildOf`, `Likes`, `Targets`, … Relation ids are plain comptime `Int`s, like
component ids. The store keeps three indexes so every query direction is a
lookup, not a scan:

  * forward: `(rel, source)` -> targets     — "whom does e point at?"
  * reverse: `(rel, target)` -> sources     — "who points at e?"
  * touch:   entity id -> every edge it participates in (either side), so
    `clear_entity` (despawn cleanup) is local.

List order is insertion order everywhere, so query results are deterministic.
Wildcard enumeration `(rel, *, *)` walks the forward index.

`CHILD_OF` is the one relation the engine itself reads (ROADMAP 17.97), and the only parent link there is: a source has
at most one target (relating it again replaces the parent) and a cycle is refused. A `World` owns one store as
`World.rels`; edges are added through the world, which refuses dead handles, and `World.despawn` removes them.
"""

from std.collections import Dict
from .entity import Entity

comptime CHILD_OF: Int = 0  # relation id: source is a child of target (one parent, no cycle)

comptime _SHIFT: Int = 1 << 32


def _pack(rel: Int, id: Int) -> Int:
    return rel * _SHIFT + id


@fieldwise_init
struct RelPair(Copyable, ImplicitlyCopyable, Movable):
    var src: Entity
    var dst: Entity


@fieldwise_init
struct EdgeAt(Copyable, ImplicitlyCopyable, Movable):
    """An edge taken out by `detach`, with the places it held in the target and source lists."""

    var rel: Int
    var src: Entity
    var dst: Entity
    var fwd_at: Int
    var rev_at: Int


def _place(l: List[Entity], id: Int) -> Int:
    for i in range(len(l)):
        if l[i].id == id:
            return i
    return -1


def _drop(mut d: Dict[Int, List[Entity]], k: Int, ent_id: Int) raises:
    if k not in d:
        return
    var kept = List[Entity]()
    var old = d[k].copy()
    for i in range(len(old)):
        if old[i].id != ent_id:
            kept.append(old[i])
    if len(kept) == 0:
        _ = d.pop(k)
    else:
        d[k] = kept^


def _drop_touch(mut touch: Dict[Int, List[Int]], ent_id: Int, packed: Int) raises:
    if ent_id not in touch:
        return
    var kept = List[Int]()
    var old = touch[ent_id].copy()
    for i in range(len(old)):
        if old[i] != packed:
            kept.append(old[i])
    if len(kept) == 0:
        _ = touch.pop(ent_id)
    else:
        touch[ent_id] = kept^


struct RelationStore(Movable, Deinitable):
    var fwd: Dict[Int, List[Entity]]  # pack(rel, src.id) -> targets
    var rev: Dict[Int, List[Entity]]  # pack(rel, dst.id) -> sources
    var touch: Dict[Int, List[Int]]  # entity id -> pack(rel, other.id)*2+dir
    var rel_ids: List[Int]  # distinct relation ids, insertion order
    var known: Dict[Int, Entity]  # id -> full Entity (generation kept)

    def __init__(out self):
        self.fwd = Dict[Int, List[Entity]]()
        self.rev = Dict[Int, List[Entity]]()
        self.touch = Dict[Int, List[Int]]()
        self.rel_ids = List[Int]()
        self.known = Dict[Int, Entity]()

    def is_empty(self) -> Bool:
        return len(self.touch) == 0

    def has(self, rel: Int, src: Entity, dst: Entity) raises -> Bool:
        var k = _pack(rel, src.id)
        if k not in self.fwd:
            return False
        ref ts = self.fwd[k]
        for i in range(len(ts)):
            if ts[i] == dst:
                return True
        return False

    def relate(mut self, rel: Int, src: Entity, dst: Entity) raises:
        """Add the edge (idempotent). `CHILD_OF` replaces the source's parent and raises, with nothing changed, when
        `dst` is `src` or one of its descendants."""
        if self.has(rel, src, dst):
            return
        if rel == CHILD_OF:
            var up = dst
            while up.id >= 0:
                if up.id == src.id:
                    raise Error("RelationStore: an entity cannot be a child of itself or of its own descendant")
                up = self.parent_of(up)
            var old = self.parent_of(src)
            if old.id >= 0:
                self.unrelate(CHILD_OF, src, old)
        self._insert(EdgeAt(rel, src, dst, -1, -1))

    def _insert(mut self, e: EdgeAt) raises:
        """Add an edge that is not there; a place of -1 (or past the end) is the end of the list."""
        var kf = _pack(e.rel, e.src.id)
        if kf not in self.fwd:
            self.fwd[kf] = List[Entity]()
        var kr = _pack(e.rel, e.dst.id)
        if kr not in self.rev:
            self.rev[kr] = List[Entity]()
        if e.fwd_at < 0 or e.fwd_at >= len(self.fwd[kf]):
            self.fwd[kf].append(e.dst)
        else:
            self.fwd[kf].insert(e.fwd_at, e.dst)
        if e.rev_at < 0 or e.rev_at >= len(self.rev[kr]):
            self.rev[kr].append(e.src)
        else:
            self.rev[kr].insert(e.rev_at, e.src)
        self.known[e.src.id] = e.src
        self.known[e.dst.id] = e.dst
        if e.src.id not in self.touch:
            self.touch[e.src.id] = List[Int]()
        self.touch[e.src.id].append(_pack(e.rel, e.dst.id) * 2)
        if e.dst.id not in self.touch:
            self.touch[e.dst.id] = List[Int]()
        self.touch[e.dst.id].append(_pack(e.rel, e.src.id) * 2 + 1)
        if e.rel not in self.rel_ids:
            self.rel_ids.append(e.rel)

    def unrelate(mut self, rel: Int, src: Entity, dst: Entity) raises:
        _drop(self.fwd, _pack(rel, src.id), dst.id)
        _drop(self.rev, _pack(rel, dst.id), src.id)
        _drop_touch(self.touch, src.id, _pack(rel, dst.id) * 2)
        _drop_touch(self.touch, dst.id, _pack(rel, src.id) * 2 + 1)

    def targets(self, rel: Int, src: Entity) raises -> List[Entity]:
        """(src, rel, ?) — insertion order."""
        var k = _pack(rel, src.id)
        if k not in self.fwd:
            return List[Entity]()
        return self.fwd[k].copy()

    def sources(self, rel: Int, dst: Entity) raises -> List[Entity]:
        """(?, rel, dst) — insertion order."""
        var k = _pack(rel, dst.id)
        if k not in self.rev:
            return List[Entity]()
        return self.rev[k].copy()

    def pairs(self, rel: Int) raises -> List[RelPair]:
        """Wildcard (rel, *, *): every edge of this relation."""
        var out = List[RelPair]()
        for entry in self.fwd.items():
            if entry.key // _SHIFT != rel:
                continue
            var src_id = entry.key % _SHIFT
            var src = self.known[src_id]
            for i in range(len(entry.value)):
                out.append(RelPair(src, entry.value[i]))
        return out^

    # ------------------------------------------------------------------ the tree of CHILD_OF

    def parent_of(self, e: Entity) raises -> Entity:
        """The parent, or `Entity(-1, -1)` for a root."""
        var k = _pack(CHILD_OF, e.id)
        if k in self.fwd and len(self.fwd[k]) > 0:
            return self.fwd[k][0]
        return Entity(-1, -1)

    def subtree(self, e: Entity) raises -> List[Entity]:
        """`e` and its descendants, every parent before its children, siblings in the order they were attached."""
        var out = List[Entity]()
        var todo = List[Entity]()
        todo.append(e)
        while len(todo) > 0:
            var x = todo.pop()
            out.append(x)
            var k = _pack(CHILD_OF, x.id)
            if k in self.rev:
                ref kids = self.rev[k]
                for i in reversed(range(len(kids))):
                    todo.append(kids[i])
        return out^

    # ------------------------------------------------------------------ removal

    def clear_entity(mut self, e: Entity) raises:
        """Remove every edge touching `e` (despawn cleanup, both directions). Costs the edges of `e` and, for each
        entity `e` points at, that entity's list of sources."""
        if e.id not in self.touch:
            return
        var edges = self.touch.pop(e.id)
        for i in range(len(edges)):
            var packed = edges[i] // 2
            var rel = packed // _SHIFT
            var other = packed % _SHIFT
            # e's own lists go whole at the end, so clearing the parent of n children costs n
            if other == e.id:
                continue
            if edges[i] % 2 == 0:
                _drop(self.rev, _pack(rel, other), e.id)
                _drop_touch(self.touch, other, _pack(rel, e.id) * 2 + 1)
            else:
                _drop(self.fwd, _pack(rel, other), e.id)
                _drop_touch(self.touch, other, _pack(rel, e.id) * 2)
        for rel in self.rel_ids:
            var k = _pack(rel, e.id)
            if k in self.fwd:
                _ = self.fwd.pop(k)
            if k in self.rev:
                _ = self.rev.pop(k)
        _ = self.known.pop(e.id)

    def detach(mut self, e: Entity) raises -> List[EdgeAt]:
        """Remove every edge touching `e` and return them, so `attach_back` can restore each at its old place (undo)."""
        var out = List[EdgeAt]()
        if e.id not in self.touch:
            return out^
        var edges = self.touch[e.id].copy()
        for t in edges:
            var packed = t // 2
            var rel = packed // _SHIFT
            var other = self.known[packed % _SHIFT]
            var src = e if t % 2 == 0 else other
            var dst = other if t % 2 == 0 else e
            if not self.has(rel, src, dst):
                continue  # an edge to itself is listed from both sides
            var fwd_at = _place(self.fwd[_pack(rel, src.id)], dst.id)
            var rev_at = _place(self.rev[_pack(rel, dst.id)], src.id)
            out.append(EdgeAt(rel, src, dst, fwd_at, rev_at))
            self.unrelate(rel, src, dst)
        self.clear_entity(e)
        return out^

    def attach_back(mut self, edges: List[EdgeAt]) raises:
        """Restore what `detach` returned. With nothing else changed in between, every list is as it was."""
        for i in reversed(range(len(edges))):
            if not self.has(edges[i].rel, edges[i].src, edges[i].dst):
                self._insert(edges[i])
