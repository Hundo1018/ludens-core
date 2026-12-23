"""The entities in a step of `embed.undo.UndoLog` (ROADMAP 17.43): which came and went, what changed about them, and the
edges between them (parent and child, group and member).

An entity that is there before and after keeps the fields that changed, one that came or went its whole row
(`embed.undo_rows.EntityRow`). A parent link belongs to the step when the child was named, a membership when either end
was. The edges go back to their places in the lists (`RelationStore.changes`), and what others did to those since stays.
"""

from std.sys import size_of
from ecs.entity import Entity
from ecs.field_diff import DiffSpan, FieldDiffs
from ecs.relations import CHILD_OF, ListEntry
from embed.entities import BodyLocal, EntityDim, EntityPersistent, EntityPose, pack_entity
from embed.undo_level import Level
from embed.undo_rows import due_of, entity_row, EntityRow, Fields, NO_SPAN
from embed.world import EmbedWorld, pack_body, unpack_body
from physics.body_set import BodyId

comptime NONE = Entity(-1, -1)


@fieldwise_init
struct EntityEdit(Copyable, ImplicitlyCopyable, Movable):
    """An entity before and after. `before` and `after` are its rows in `TreeEdit.rows`, -1 where it was not there; both
    -1: only the fields in `span` changed."""

    var e: Entity
    var bare: Bool  # it has no body
    var span: DiffSpan
    var before: Int
    var after: Int
    var due_before: UInt64  # `due_of`
    var due_after: UInt64

    def in_place(self) -> Bool:
        return self.before < 0 and self.after < 0

    def only_named(self) -> Bool:
        """No field changed (kept so that a drag's next transaction finds the same entities, or because it is due
        somewhere)."""
        return self.in_place() and self.span.n == 0

    def side(self, undo: Bool) -> Int:
        return self.before if undo else self.after

    def is_due(self) -> Bool:
        return self.due_before != 0 or self.due_after != 0


struct TreeEdit(Movable):
    var ents: List[EntityEdit]
    var rows: List[EntityRow]
    var before: List[ListEntry]  # the edges only the world before the edit has
    var after: List[ListEntry]

    def __init__(out self):
        self.ents = List[EntityEdit]()
        self.rows = List[EntityRow]()
        self.before = List[ListEntry]()
        self.after = List[ListEntry]()

    def is_empty(self) -> Bool:
        """Nothing was edited."""
        for x in self.ents:
            if not x.only_named():
                return False
        return not self.has_edges()

    def has_edges(self) -> Bool:
        return len(self.before) + len(self.after) > 0

    def is_drag(self) -> Bool:
        """The same entities with the same edges before and after."""
        for x in self.ents:
            if not x.in_place():
                return False
        return not self.has_edges()

    def bytes(self) -> Int:
        return (
            size_of[TreeEdit]() + len(self.ents) * size_of[EntityEdit]() + len(self.rows) * size_of[EntityRow]()
            + (len(self.before) + len(self.after)) * size_of[ListEntry]()
        )

    def edges(self, undo: Bool) -> List[ListEntry]:
        """Those of the side to go to."""
        return self.before.copy() if undo else self.after.copy()


# ------------------------------------------------------------------ recording


def close_tree(
    level: Level, world: EmbedWorld, f: Fields, mut d: FieldDiffs, mut turned: Dict[Int64, Bool]
) raises -> TreeEdit:
    """What changed about the entities since `level` was opened. `turned` gets the bodies that began or stopped to follow a
    parent. Raises when an entity went and took others with it that were not named."""
    var t = TreeEdit()
    ref ents = world.ents
    if not ents.on:
        return t^
    var named = Dict[Int64, Bool]()
    for x in level.ents:
        named[pack_entity(x.e)] = True
    for b in level.bodies:
        var e = ents.entity_of(unpack_body(b.handle))
        if e.id >= 0:
            named[pack_entity(e)] = True
    var links = ents.ecs.rels.changes(level.watch)
    var moved = Dict[Int64, Bool]()  # the children that have another parent
    for l in links.before:
        if _belongs(l, named):
            t.before.append(l)
            if l.rel == CHILD_OF and not l.sources:
                moved[pack_entity(l.owner)] = True
        elif l.rel == CHILD_OF and l.sources and pack_entity(l.owner) in named and not ents.ecs.is_alive(l.who):
            raise Error("UndoLog: an entity was removed with others below it that were not named")
    for l in links.after:
        if _belongs(l, named):
            t.after.append(l)
            if l.rel == CHILD_OF and not l.sources:
                moved[pack_entity(l.owner)] = True

    var gone = List[EntityEdit]()
    for x in level.ents:
        var there = ents.ecs.is_alive(x.e)
        var now = entity_row(world, x.e) if there else x.row
        if x.existed and there:
            var edit = EntityEdit(x.e, now.slot < 0, NO_SPAN, -1, -1, x.due, due_of(world, x.e))
            _close_in_place(t, level, edit, x.row, now, pack_entity(x.e) in moved, f, d)
            if x.row.carried != now.carried:
                turned[pack_body(ents.body(x.e))] = True
        elif x.existed:
            gone.append(EntityEdit(x.e, x.row.slot < 0, NO_SPAN, len(t.rows), -1, x.due, 0))
            t.rows.append(x.row)
        elif there:
            t.ents.append(EntityEdit(x.e, now.slot < 0, NO_SPAN, -1, len(t.rows), 0, due_of(world, x.e)))
            t.rows.append(now)
    var had = Dict[Int64, Bool]()  # the bodies that had an entity when they were named
    for x in level.ents:
        if x.existed and x.row.slot >= 0:
            had[pack_body(BodyId(x.row.slot, x.row.gen))] = True
    for b in level.bodies:  # their entities, if the world made them since
        var e = ents.entity_of(unpack_body(b.handle))
        if e.id < 0 or pack_entity(e) in level.ent_at or not world.is_alive(b.handle):
            continue
        var now = entity_row(world, e)
        if b.existed and b.handle not in had:
            var edit = EntityEdit(e, False, NO_SPAN, -1, -1, 0, due_of(world, e))
            _close_in_place(t, level, edit, EntityRow.fresh(ents.body(e)), now, pack_entity(e) in moved, f, d)
            if now.carried:
                turned[b.handle] = True
        else:
            t.ents.append(EntityEdit(e, False, NO_SPAN, -1, len(t.rows), 0, due_of(world, e)))
            t.rows.append(now)
    _by_place(gone, world)
    t.ents.extend(gone^)
    return t^


def _close_in_place(
    mut t: TreeEdit,
    level: Level,
    var x: EntityEdit,
    was: EntityRow,
    now: EntityRow,
    moved: Bool,
    f: Fields,
    mut d: FieldDiffs,
):
    """Fill in the span of `x`, and keep it if it says anything."""
    # a child with another parent has a place in both frames, also where the numbers are the same
    x.span = d.record(f.entity, was, now, f.placed) if moved else d.record(f.entity, was, now)
    if x.span.n > 0 or x.is_due() or (x.bare and level.merge_key != 0):
        t.ents.append(x)


def _by_place(mut gone: List[EntityEdit], world: EmbedWorld):
    """In the order that `take_entities`, which removes the last first, leaves the free list as the edit did."""
    if len(gone) < 2:
        return
    ref free = world.ents.ecs.backend.free_ids
    var place = Dict[Int, Int]()
    for k in range(len(free)):
        place[free[k]] = k
    var keys = List[Int]()
    for k in range(len(gone)):
        keys.append((place.get(gone[k].e.id, -1) + 1) * len(gone) + k)
    sort(keys)
    var out = List[EntityEdit](capacity=len(gone))
    for key in reversed(keys):
        out.append(gone[key % len(gone)])
    gone = out^


def _belongs(l: ListEntry, named: Dict[Int64, Bool]) -> Bool:
    var src = pack_entity(l.who if l.sources else l.owner)
    var dst = pack_entity(l.owner if l.sources else l.who)
    return src in named or (l.rel != CHILD_OF and dst in named)


def join_tree(mut a: TreeEdit, da: FieldDiffs, b: TreeEdit, db: FieldDiffs, mut all: FieldDiffs, f: Fields):
    """Make `a` followed by `b` one edit, its fields in `all`. Both are parts of a drag (`is_drag`)."""
    var at = Dict[Int64, Int]()
    for k in range(len(a.ents)):
        at[pack_entity(a.ents[k].e)] = k
    var of = List[Int](length=len(a.ents), fill=-1)  # the place of each in `b`
    for k in range(len(b.ents)):
        var i = at.get(pack_entity(b.ents[k].e), -1)
        if i < 0:
            of.append(k)
            var x = b.ents[k]
            x.span = NO_SPAN
            x.due_before = 0  # or it would be in `a`
            a.ents.append(x)
        else:
            of[i] = k
    var kept = List[EntityEdit]()
    for i in range(len(a.ents)):
        var x = a.ents[i]
        x.span = all.join(f.entity, da, x.span, db, b.ents[of[i]].span if of[i] >= 0 else NO_SPAN)
        x.due_after = b.ents[of[i]].due_after if of[i] >= 0 else UInt64(0)
        if x.bare or x.span.n > 0 or x.is_due():
            kept.append(x)
    a.ents = kept^


def bare_ones(tree: List[TreeEdit]) -> List[Int64]:
    """The entities without a body that a step (`Step.tree`) names. Those with one are named by it."""
    var out = List[Int64]()
    if len(tree) > 0:
        for x in tree[0].ents:
            if x.bare:
                out.append(pack_entity(x.e))
    return out^


# ------------------------------------------------------------------ is it possible


struct Family(Movable):
    """Who is there and who is whose child once a step is applied."""

    var gone: Dict[Int, Bool]  # by id
    var back: Dict[Int, Entity]
    var off: Dict[Int, Entity]  # child id -> the parent the step takes it from
    var under: Dict[Int, Entity]  # child id -> the parent the step gives it
    var moved: List[Entity]  # the children that are there afterwards and have another parent

    def __init__(out self, t: TreeEdit, removed: List[Int64], world: EmbedWorld, undo: Bool) raises:
        """`removed`: the bodies the step removes. Their entities go with them, also those the step does not know
        (`_losing`)."""
        self.gone = Dict[Int, Bool]()
        self.back = Dict[Int, Entity]()
        self.off = Dict[Int, Entity]()
        self.under = Dict[Int, Entity]()
        self.moved = List[Entity]()
        for x in t.ents:
            if x.in_place():
                continue
            if x.side(undo) < 0:
                self.gone[x.e.id] = True
            else:
                self.back[x.e.id] = x.e
        for h in _losing(t, removed, undo):
            var e = world.ents.entity_of(unpack_body(h))
            if e.id >= 0:
                self.gone[e.id] = True
        for l in t.edges(undo):
            if l.rel == CHILD_OF and not l.sources:
                self.under[l.owner.id] = l.who
                self.moved.append(l.owner)
        for l in t.edges(not undo):
            if l.rel == CHILD_OF and not l.sources:
                self.off[l.owner.id] = l.who
                if l.owner.id not in self.under and l.owner.id not in self.gone:
                    self.moved.append(l.owner)

    def has(self, world: EmbedWorld, e: Entity) raises -> Bool:
        if e.id in self.back:
            return self.back[e.id] == e
        return e.id not in self.gone and world.ents.ecs.is_alive(e)

    def parent(self, world: EmbedWorld, e: Entity) raises -> Entity:
        """Of `e`, which is there afterwards."""
        if e.id in self.under:
            return self.under[e.id]
        if e.id in self.off or e.id in self.back:
            return NONE
        return world.ents.ecs.parent_of(e)


def _losing(t: TreeEdit, removed: List[Int64], undo: Bool) -> List[Int64]:
    """The bodies whose entity goes, whichever they have by now: those that are removed, and those that get another one
    back. A body that was made again under its handle can have got a new entity after the edit, which the step does not
    know."""
    var out = removed.copy()
    for x in t.ents:
        if not x.in_place() and x.side(undo) >= 0:
            ref row = t.rows[x.side(undo)]
            if row.slot >= 0:
                out.append(pack_body(BodyId(row.slot, row.gen)))
    return out^


def _next_gen(world: EmbedWorld, id: Int) -> Int:
    """The generation of `id` that was not given out yet: every handle on it is from before."""
    ref be = world.ents.ecs.backend
    if id >= len(be.gens):
        return 0
    var next = be.gens[id]
    if be.is_alive(Entity(id, next)):
        next = max(next + 1, be.retired.next.get(id, 0))
    return next


def check_tree(t: TreeEdit, d: FieldDiffs, removed: List[Int64], world: EmbedWorld, undo: Bool, f: Fields) raises:
    """Raise when something done to the entities outside the log is in the way."""
    ref ecs = world.ents.ecs
    var then = Family(t, removed, world, undo)
    for x in t.ents:
        if x.only_named():
            continue
        if (x.in_place() or x.side(undo) < 0) and not ecs.is_alive(x.e):
            raise Error("UndoLog: an entity of this step was removed since, outside the log")
        if x.in_place() or x.side(undo) < 0:
            continue
        var id = x.e.id
        var taken = id < len(ecs.backend.gens) and ecs.is_alive(Entity(id, ecs.backend.gens[id])) and id not in then.gone
        if taken or x.e.gen >= _next_gen(world, id):
            raise Error("UndoLog: the number of an entity of this step is in use")
    for id in then.gone.keys():
        for c in ecs.children(Entity(id, ecs.backend.gens[id])):
            if c.id not in then.gone and c.id not in then.off:
                raise Error("UndoLog: something is below an entity of this step since, attached outside the log")
    for c in then.moved:
        if c.id not in then.back:
            if not ecs.is_alive(c):
                raise Error("UndoLog: an entity of this step was removed since, outside the log")
            var now = ecs.parent_of(c)
            if now != then.off.get(c.id, NONE) and now != then.under.get(c.id, NONE):
                raise Error("UndoLog: an entity of this step has another parent since, given outside the log")
        if c.id in then.under and not then.has(world, then.under[c.id]):
            raise Error("UndoLog: the parent of an entity of this step is not there any more")
    # nobody may end up below itself: up from each child that moves, over ground not walked before
    var walked = Dict[Int, Int]()
    for k in range(len(then.moved)):
        var x = then.moved[k]
        while x.id >= 0 and x.id not in walked:
            walked[x.id] = k
            x = then.parent(world, x)
        if x.id >= 0 and walked[x.id] == k:
            raise Error("UndoLog: the parent of an entity of this step is below it now")
    for x in t.ents:
        if x.in_place() and x.span.n > 0 and _row_then(x, d, world, undo, f).carried and then.parent(world, x.e).id < 0:
            raise Error("UndoLog: a body of this step has no parent to follow any more")


def _row_then(x: EntityEdit, d: FieldDiffs, world: EmbedWorld, undo: Bool, f: Fields) -> EntityRow:
    """The row of an entity that stays, with the fields that the step changes."""
    var row = entity_row(world, x.e)
    d.write(f.entity, x.span, row, not undo)
    return row


# ------------------------------------------------------------------ applying


def take_entities(mut t: TreeEdit, removed: List[Int64], mut world: EmbedWorld, undo: Bool) raises -> List[ListEntry]:
    """First part, before the bodies in `removed` go: the edges that the side to go to does not have, and the entities.
    Returns what `put_entities` needs. The step learns of the entity that the world made for a body of it since."""
    ref ents = world.ents
    var missing = ents.ecs.rels.take(t.edges(not undo))
    var gone = List[Entity]()
    var known = Dict[Int, Bool]()
    for x in t.ents:
        if not x.in_place() and x.side(undo) < 0:
            gone.append(x.e)
            known[x.e.id] = True
    for h in _losing(t, removed, undo):
        var e = world.ents.entity_of(unpack_body(h))
        if e.id < 0 or e.id in known:
            continue
        gone.append(e)
        var k = len(t.rows)
        t.rows.append(EntityRow.fresh(ents.body(e)))
        t.ents.append(EntityEdit(e, False, NO_SPAN, -1 if undo else k, k if undo else -1, 0, 0))
    for e in gone:
        var id = ents.body(e)
        if id.slot >= 0:
            ents.unlink(id.index())
    ents.ecs.despawn_all(gone)
    return missing^


def put_entities(t: TreeEdit, missing: List[ListEntry], d: FieldDiffs, mut world: EmbedWorld, undo: Bool, f: Fields) raises:
    """Second part, when the bodies that come back are there: their entities, the others that come back, and the edges."""
    for x in t.ents:
        if x.in_place() or x.side(undo) < 0:
            continue
        if not world.ents.ecs.respawn(x.e):
            debug_assert(False, "UndoLog: an entity cannot come back, which `check_tree` did not find")
        ref row = t.rows[x.side(undo)]
        if row.slot >= 0:
            world.ents.link(x.e, BodyId(row.slot, row.gen))
        _put_row(world, x.e, row)
    var edges = List[ListEntry]()
    for l in t.edges(undo):
        if world.ents.ecs.is_alive(l.owner) and world.ents.ecs.is_alive(l.who):  # a group may be gone
            edges.append(l)
    world.ents.ecs.rels.put(edges, missing)
    for x in t.ents:  # before the fields of the bodies, which say how such a body moves then
        if x.in_place() and world.ents.ecs.has[BodyLocal](x.e) and not _row_then(x, d, world, undo, f).carried:
            world._let_go(x.e)


def put_fields(t: TreeEdit, d: FieldDiffs, mut world: EmbedWorld, undo: Bool, f: Fields, exact: Bool) raises:
    """Third part, when the bodies have their fields: those of the entities that stay."""
    for x in t.ents:
        if x.in_place() and x.span.n > 0:
            _put_row(world, x.e, _row_then(x, d, world, undo, f))
    if exact:
        return
    for l in t.edges(undo):
        if l.rel == CHILD_OF and not l.sources and not world.ents.ecs.has[BodyLocal](l.owner):
            world._hold(l.owner)  # a body made static since, outside the log


def _put_row(mut world: EmbedWorld, e: Entity, row: EntityRow):
    ref ents = world.ents
    ents.ecs.set(e, EntityDim(row.dim, row.plane))
    ents.set_tags(e, row.tags)
    if row.persistent:
        ents.ecs.set(e, EntityPersistent())
    elif ents.ecs.has[EntityPersistent](e):
        ents.ecs.remove[EntityPersistent](e)
    if row.slot < 0:
        ents.set_local(e, row.local)
    elif row.carried:
        ents.ecs.set(e, BodyLocal(row.local, row.at, row.fixed))
    elif ents.ecs.has[BodyLocal](e):
        ents.ecs.remove[BodyLocal](e)


def on_the_way(t: TreeEdit, world: EmbedWorld, undo: Bool) raises -> Dict[Int, Bool]:
    """The ids of the entities whose body the next tick takes to the same place as on the side that the world is on now."""
    var out = Dict[Int, Bool]()
    for x in t.ents:
        var due = x.due_before if undo else x.due_after
        if due != 0 and due_of(world, x.e) == due:
            out[x.e.id] = True
    return out^


def moved_by(t: TreeEdit, d: FieldDiffs, undo: Bool, f: Fields) -> List[Int]:
    """The ids of the entities that are there afterwards and that the step puts somewhere."""
    var out = List[Int]()
    for x in t.ents:
        if not x.in_place():
            if x.side(undo) >= 0:
                out.append(x.e.id)
            continue
        for k in range(x.span.first, x.span.first + x.span.n):
            if f.placed[Int(d.field[k])]:
                out.append(x.e.id)
                break
    return out^
