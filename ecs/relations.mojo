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
comptime MEMBER_OF: Int = 1  # relation id: source is a member of the group entity target (any number, no ownership)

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


@fieldwise_init
struct ListEntry(Copyable, ImplicitlyCopyable, Movable):
    """`who` in one of the lists of `owner`: at place `at` of its targets of relation `rel`, or of its sources. An edge is
    an entry in two lists."""

    var rel: Int
    var owner: Entity
    var who: Entity
    var at: Int
    var sources: Bool

    def key(self) -> Int:
        """Names the list, as in `Watch.was`."""
        return _pack(self.rel, self.owner.id) * 2 + (1 if self.sources else 0)


struct Relinked(Movable):
    """What a stretch of edits did to the lists: the entries only the old lists have, at their places there, and those only
    the new ones have. An entry that moved within its list is in both. By list, then ascending by place."""

    var before: List[ListEntry]
    var after: List[ListEntry]

    def __init__(out self):
        self.before = List[ListEntry]()
        self.after = List[ListEntry]()


@fieldwise_init
struct ListWas(Copyable, Movable):
    var owner: Entity
    var list: List[Entity]


struct Watch(Movable):
    """See `RelationStore.watch`."""

    var id: Int
    var was: Dict[Int, ListWas]  # by pack(rel, owner.id) * 2, + 1 for the list of sources

    def __init__(out self, id: Int):
        self.id = id
        self.was = Dict[Int, ListWas]()


def _place(l: List[Entity], id: Int) -> Int:
    for i in range(len(l)):
        if l[i].id == id:
            return i
    return -1


def _end_of_list(entries: List[ListEntry], lo: Int) -> Int:
    """Past the last of the entries from `lo` on that are in the same list."""
    var hi = lo + 1
    while hi < len(entries) and entries[hi].key() == entries[lo].key():
        hi += 1
    return hi


def _places(l: List[Entity], entries: List[ListEntry], lo: Int, hi: Int) -> List[Int]:
    """Where in `l` each of `entries[lo:hi]` is, -1 for one that is not there. They are looked for at their places first."""
    var out = List[Int](length=hi - lo, fill=-1)
    var rest = 0
    for i in range(lo, hi):
        if entries[i].at < len(l) and l[entries[i].at] == entries[i].who:
            out[i - lo] = entries[i].at
        else:
            rest += 1
    var place = Dict[Int, Int]()
    if rest > 8:
        for i in range(len(l)):
            place[l[i].id] = i
    for i in range(lo, hi):
        if out[i - lo] < 0:
            var at = place.get(entries[i].who.id, -1) if rest > 8 else _place(l, entries[i].who.id)
            if at >= 0 and l[at] == entries[i].who:
                out[i - lo] = at
    return out^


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
    var watches: List[Watch]
    var watch_ids: Int  # the last one given

    def __init__(out self):
        self.fwd = Dict[Int, List[Entity]]()
        self.rev = Dict[Int, List[Entity]]()
        self.touch = Dict[Int, List[Int]]()
        self.rel_ids = List[Int]()
        self.known = Dict[Int, Entity]()
        self.watches = List[Watch]()
        self.watch_ids = 0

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
        var kr = _pack(e.rel, e.dst.id)
        self._changing(kf * 2)
        self._changing(kr * 2 + 1)
        if kf not in self.fwd:
            self.fwd[kf] = List[Entity]()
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
        self._changing(_pack(rel, src.id) * 2)
        self._changing(_pack(rel, dst.id) * 2 + 1)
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

    # ------------------------------------------------------------------ undo (ROADMAP 17.43)

    def watch(mut self) -> Int:
        """Keep, from now on, every list as it was before its first change. Returns what `changes` and `unwatch` take. Any
        number can be open at a time; each sees all changes made since it began."""
        self.watch_ids += 1
        self.watches.append(Watch(self.watch_ids))
        return self.watch_ids

    def unwatch(mut self, id: Int):
        """Stop, and forget what was kept. An id that is not open is ignored."""
        for i in range(len(self.watches)):
            if self.watches[i].id == id:
                _ = self.watches.pop(i)
                return

    def _list(self, key: Int) raises -> List[Entity]:
        ref index = self.rev if key % 2 == 1 else self.fwd
        return index[key // 2].copy() if key // 2 in index else List[Entity]()

    def _changing(mut self, key: Int) raises:
        """List `key` (as in `Watch.was`) is about to change."""
        for i in range(len(self.watches)):
            if key not in self.watches[i].was:
                var owner = self.known.get(key // 2 % _SHIFT, Entity(-1, -1))
                self.watches[i].was[key] = ListWas(owner, self._list(key))

    def changes(self, id: Int) raises -> Relinked:
        """The difference between the lists when `watch` returned `id` and now."""
        var out = Relinked()
        for w in range(len(self.watches)):
            if self.watches[w].id != id:
                continue
            var keys = List[Int]()
            for k in self.watches[w].was.keys():
                keys.append(k)
            sort(keys)
            for k in keys:
                self._compare(k, self.watches[w].was[k], out)
        return out^

    def _compare(self, key: Int, was: ListWas, mut out: Relinked) raises:
        var now = self._list(key)
        var owner = self.known.get(key // 2 % _SHIFT, Entity(-1, -1))
        var lo = 0  # the part in which they differ
        var a = len(was.list)
        var b = len(now)
        if owner == was.owner:
            while lo < min(a, b) and was.list[lo] == now[lo]:
                lo += 1
            while min(a, b) > lo and was.list[a - 1] == now[b - 1]:
                a -= 1
                b -= 1
        var place = Dict[Int, Int]()  # in the old list, of what both can share
        if owner == was.owner and b > lo:
            for i in range(lo, a):
                place[was.list[i].id] = i
        # shared: those that follow each other in both, from the front on
        var shared = List[Bool](length=a - lo, fill=False)
        var last = lo - 1
        var rel = key // 2 // _SHIFT
        for i in range(lo, b):
            var at = place.get(now[i].id, -1)
            if at > last and was.list[at] == now[i]:
                shared[at - lo] = True
                last = at
            else:
                out.after.append(ListEntry(rel, owner, now[i], i, key % 2 == 1))
        for i in range(lo, a):
            if not shared[i - lo]:
                out.before.append(ListEntry(rel, was.owner, was.list[i], i, key % 2 == 1))

    def take(mut self, entries: List[ListEntry]) raises -> List[ListEntry]:
        """Take `entries`, one half of a `changes`, from their lists. Returns those that were not there any more. `put` of
        the other half then finishes the exchange: `after` out and `before` in undoes the change, the other way round does
        it again. In between a caller can remove the entities that only the first half has."""
        var missing = List[ListEntry]()
        var lo = 0
        while lo < len(entries):
            var hi = _end_of_list(entries, lo)
            var key = entries[lo].key()
            var l = self._list(key)
            if self.known.get(entries[lo].owner.id, Entity(-1, -1)) != entries[lo].owner:
                l.clear()  # it belongs to another entity with this id
            var at = _places(l, entries, lo, hi)
            var gone = List[Bool](length=len(l), fill=False)
            for i in range(lo, hi):
                if at[i - lo] < 0:
                    missing.append(entries[i])
                else:
                    gone[at[i - lo]] = True
            var kept = List[Entity]()
            for i in range(len(l)):
                if not gone[i]:
                    kept.append(l[i])
            if len(kept) < len(l):
                self._set_list(key, kept^)
            lo = hi
        self._index(entries)
        return missing^

    def put(mut self, entries: List[ListEntry], missing: List[ListEntry]) raises:
        """Put `entries` into their lists, each at its place. What others did to the lists meanwhile stays: an entry that is
        there already is left where it is, and so is one of `missing` (from `take`): it had only moved, and was removed."""
        var lost = Dict[Int, Dict[Int, Bool]]()
        for e in missing:
            if e.key() not in lost:
                lost[e.key()] = Dict[Int, Bool]()
            lost[e.key()][e.who.id] = True
        var lo = 0
        while lo < len(entries):
            var hi = _end_of_list(entries, lo)
            var key = entries[lo].key()
            var l = self._list(key)
            var at = _places(l, entries, lo, hi)
            var out = List[Entity](capacity=len(l) + hi - lo)
            var next = 0
            for i in range(lo, hi):
                if at[i - lo] >= 0 or (key in lost and entries[i].who.id in lost[key]):
                    continue
                while next < len(l) and len(out) < entries[i].at:
                    out.append(l[next])
                    next += 1
                out.append(entries[i].who)
            for i in range(next, len(l)):
                out.append(l[i])
            if len(out) > len(l):
                self._set_list(key, out^)
                self.known[entries[lo].owner.id] = entries[lo].owner
                if entries[lo].rel not in self.rel_ids:
                    self.rel_ids.append(entries[lo].rel)
            lo = hi
        self._index(entries)

    def _set_list(mut self, key: Int, var l: List[Entity]) raises:
        self._changing(key)
        ref index = self.rev if key % 2 == 1 else self.fwd
        if len(l) > 0:
            index[key // 2] = l^
        else:
            _ = index.pop(key // 2)

    def _index(mut self, entries: List[ListEntry]) raises:
        """Make `touch` of the owners of `entries` from their lists."""
        var done = Dict[Int, Bool]()
        for e in entries:
            if e.owner.id in done:
                continue
            done[e.owner.id] = True
            var out = List[Int]()
            for rel in self.rel_ids:
                for x in self._list(_pack(rel, e.owner.id) * 2):
                    out.append(_pack(rel, x.id) * 2)
                for x in self._list(_pack(rel, e.owner.id) * 2 + 1):
                    out.append(_pack(rel, x.id) * 2 + 1)
            if len(out) > 0:
                self.touch[e.owner.id] = out^
            elif e.owner.id in self.touch:
                _ = self.touch.pop(e.owner.id)

    # ------------------------------------------------------------------ saving

    def edges(self) -> List[EdgeAt]:
        """Every edge, ordered by relation, then target id, then place in the target's source list: the same list for
        two stores with the same edges in the same order, whatever happened before. `restore` takes it back."""
        var keys = List[Int]()
        for k in self.rev.keys():
            keys.append(k)
        sort(keys)
        var out = List[EdgeAt]()
        try:
            for k in keys:
                var rel = k // _SHIFT
                var dst = self.known[k % _SHIFT]
                ref srcs = self.rev[k]
                for i in range(len(srcs)):
                    out.append(EdgeAt(rel, srcs[i], dst, _place(self.fwd[_pack(rel, srcs[i].id)], dst.id), i))
        except err:
            debug_assert(False, "RelationStore.edges: the relation indexes disagree")
        return out^

    def restore(mut self, edges: List[EdgeAt]) raises:
        """Fill an empty store from `edges()`. Raises for a list that `edges` cannot give: an edge twice, a source with
        two parents, a `CHILD_OF` cycle, places that do not fit. The store is then unusable; drop it."""
        if not self.is_empty():
            raise Error("RelationStore.restore: the store is not empty")
        for e in edges:
            if e.rel < 0 or e.rel >= _SHIFT // 4:
                raise Error("RelationStore.restore: bad relation id")
            self._insert(EdgeAt(e.rel, e.src, e.dst, -1, -1))
        # places in the target lists: a permutation of what is there, or the list is refused
        var filled = Dict[Int, Int]()
        for e in edges:
            var k = _pack(e.rel, e.src.id)
            var n = len(self.fwd[k])
            if n == 1 and e.fwd_at == 0:
                continue
            if e.rel == CHILD_OF:
                raise Error("RelationStore.restore: an entity has two parents")
            if e.fwd_at < 0 or e.fwd_at >= n:
                raise Error("RelationStore.restore: bad place in a target list")
            self.fwd[k][e.fwd_at] = e.dst
            filled[k] = n
        for k in filled.keys():
            ref ts = self.fwd[k]
            var ids = List[Int]()
            for t in ts:
                ids.append(t.id)
            sort(ids)
            for i in range(1, len(ids)):
                if ids[i] == ids[i - 1]:
                    raise Error("RelationStore.restore: an edge or a place is listed twice")
        # every child is reached from a root, or its ancestors are a cycle
        var children = 0
        var reached = 0
        var roots = Dict[Int, Bool]()
        for e in edges:
            if e.rel != CHILD_OF:
                continue
            children += 1
            if self.parent_of(e.dst).id < 0 and e.dst.id not in roots:
                roots[e.dst.id] = True
                reached += len(self.subtree(e.dst)) - 1
        if reached != children:
            raise Error("RelationStore.restore: CHILD_OF has a cycle")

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
            self._changing(edges[i] ^ 1)
            if edges[i] % 2 == 0:
                _drop(self.rev, _pack(rel, other), e.id)
                _drop_touch(self.touch, other, _pack(rel, e.id) * 2 + 1)
            else:
                _drop(self.fwd, _pack(rel, other), e.id)
                _drop_touch(self.touch, other, _pack(rel, e.id) * 2)
        self._drop_lists(e.id)

    def _drop_lists(mut self, id: Int) raises:
        for i in range(len(self.rel_ids)):  # by index: `_changing` takes all of self
            var k = _pack(self.rel_ids[i], id)
            if k in self.fwd:
                self._changing(k * 2)
                _ = self.fwd.pop(k)
            if k in self.rev:
                self._changing(k * 2 + 1)
                _ = self.rev.pop(k)
        _ = self.known.pop(id)

    def clear_entities(mut self, gone: List[Entity]) raises:
        """`clear_entity` for many at once. Costs their edges plus one pass over each list they leave, so a group whose
        n members go together costs n and not n * n."""
        var dead = Dict[Int, Bool]()
        for e in gone:
            dead[e.id] = True
        var lists = Dict[Int, Bool]()  # pack(rel, other) * 2 + 1 for its `fwd` list, + 0 for its `rev` list
        var others = Dict[Int, Bool]()
        for e in gone:
            if e.id not in self.touch:
                continue
            for t in self.touch[e.id]:
                var other = (t // 2) % _SHIFT
                if other not in dead:
                    lists[t] = True
                    others[other] = True
        for item in lists.items():
            self._changing(item.key ^ 1)
            var k = item.key // 2
            ref index = self.rev if item.key % 2 == 0 else self.fwd
            var kept = List[Entity]()
            for x in index[k]:
                if x.id not in dead:
                    kept.append(x)
            if len(kept) == 0:
                _ = index.pop(k)
            else:
                index[k] = kept^
        for item in others.items():
            var kept = List[Int]()
            for t in self.touch[item.key]:
                if (t // 2) % _SHIFT not in dead:
                    kept.append(t)
            if len(kept) == 0:
                _ = self.touch.pop(item.key)
            else:
                self.touch[item.key] = kept^
        for e in gone:
            if e.id not in self.touch:
                continue
            _ = self.touch.pop(e.id)
            self._drop_lists(e.id)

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
