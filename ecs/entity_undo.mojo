"""Undo and redo of entity edits (ROADMAP 17.43, #83): spawning and deleting entities, changing and removing components.

An editor must be able to take an edit back with every handle still valid:

- `delete(w, e)` takes e with its descendants (`World.set_parent`) as one step. Their components move to a graveyard
  world of the same backend and component pack; `undo` brings each entity back under the same id and generation
  (`World.respawn`) with its components and its relations, so what holds other entities (a relation, a link in a
  component) points at live handles again. `spawned(w, e)` is the opposite, for entities the caller just made.
- `change(w, e, value)` sets a component. Of a plain-data component the step keeps the bytes of the fields that
  changed (`ecs.field_diff`), so `undo` does not touch what the game wrote to the other fields since. A component the
  entity did not have, and one that is not plain data (it holds a `String`), is kept as a typed copy in the graveyard.
  `remove[C](w, e)` takes a component away and keeps it. All of them write through `World.set` / `World.remove`, so
  change tracking and observers see undo and redo like any other write.

    var eu = EntityUndo[SparseSetBackend[Pos, Vel], Pos, Vel]()
    eu.change(w, e, Pos(3, 4))           # one undo step
    eu.change(w, e, Pos(5, 6), True)     # merge: a drag stays one step (same entity, same component, top of the stack)
    eu.begin()                           # a transaction: everything until commit is one undo step
    eu.delete(w, child)
    eu.delete(w, parent)
    eu.commit()                          # or eu.abort(w): as if nothing had happened since begin
    _ = eu.undo(w)                       # parent and child are back
    _ = eu.undo(w)                       # Pos is what it was before the drag

Transactions nest: only the outermost `commit` closes the step, and `abort` takes back what the innermost open one did.
A closed step ends the redo chain; an empty transaction, an aborted one, and a change to the value that is there leave
no step. `undo` returns False with the world unchanged when there is nothing to undo, or when something done outside
this history is in the way: another entity on the id of a deleted one, children attached to a spawned one, a component
gone whose fields changed. The step stays then.

The oldest steps are dropped past `max_steps` or `max_bytes`; the latest one is always kept."""

from std.collections import Deque
from std.sys import size_of
from std.traits.copyable import is_trivially_copyable
from .component import ComponentType
from .entity import Entity
from .field_diff import DiffSpan, FieldDiffs, RowFields
from .relations import CHILD_OF, EdgeAt
from .schema import TypeSchema, schema_of
from .storage import StorageBackend
from .world import World

comptime NO_LIMIT = 1 << 62


enum UndoStep(Equatable, ImplicitlyCopyable, Writable):
    """What a recorded step did."""

    case deleted  # the entity
    case changed  # one of its components, kept whole on both sides
    case fields  # one of its components, of which the fields that changed are kept
    case spawned  # the entity


@fieldwise_init
struct DelStep(Copyable, Movable):
    """One recorded edit. Delete, and a spawn that was undone: `gone` and its components in `grave`. Change: `gone` is the
    entity, `cid` the component id, `grave` holds the component as it was before (none = it had none) and `after` as it
    is after. Fields: `fields` holds the parts of the component that changed."""

    var gone: Entity
    var grave: Entity
    var kind: UndoStep
    var cid: Int
    var after: Entity
    var txn: Int  # steps of one transaction share this number and undo together
    var edges: List[EdgeAt]  # delete: the relations the entity had, with their places in the lists
    var fields: FieldDiffs

    @staticmethod
    def bare(e: Entity, kind: UndoStep, txn: Int) -> Self:
        return Self(e, Entity(-1, 0), kind, -1, Entity(-1, 0), txn, List[EdgeAt](), FieldDiffs())

    def span(self) -> DiffSpan:
        return DiffSpan(0, len(self.fields.field), 0)


struct EntityUndo[B: StorageBackend, *Cs: ComponentType](Movable):
    comptime N: Int = len(Self.Cs)
    var grave: World[Self.B]
    var past: Deque[DelStep]
    var future: List[DelStep]
    var rows: List[RowFields]  # the fields of each component type; none for one that is not plain data
    var max_steps: Int  # undo steps (transactions) kept
    var max_bytes: Int
    var depth: Int  # open `begin`s
    var marks: List[Int]  # how long `past` was at each of them
    var next_txn: Int
    var open_txn: Int  # the number of the open transaction, -1 when none
    var closed: Int  # steps in `past` without the open transaction
    var held: Int  # bytes of all records in `past` and `future`

    def __init__(out self, max_steps: Int = 1000, max_bytes: Int = NO_LIMIT):
        self.grave = World[Self.B]()
        self.past = Deque[DelStep]()
        self.future = List[DelStep]()
        self.rows = List[RowFields]()
        self.max_steps = max_steps
        self.max_bytes = max_bytes
        self.depth = 0
        self.marks = List[Int]()
        self.next_txn = 0
        self.open_txn = -1
        self.closed = 0
        self.held = 0
        comptime for i in range(Self.N):
            comptime T = Self.Cs[i]
            comptime if is_trivially_copyable[T]:
                self.rows.append(RowFields(schema_of[T]()))
            else:
                self.rows.append(RowFields(TypeSchema("", 0, 0)))

    @staticmethod
    def _slot_of[C: ComponentType]() -> Int:
        comptime for i in range(Self.N):
            comptime if Self.Cs[i].ID == C.ID:
                return i
        return -1

    @staticmethod
    def _row_of(cid: Int) -> Int:
        comptime for i in range(Self.N):
            comptime T = Self.Cs[i]
            if T.ID == cid:
                return i
        return -1

    # ------------------------------------------------------------------ transactions

    def begin(mut self):
        if self.depth == 0:
            self.open_txn = self.next_txn
            self.next_txn += 1
        self.marks.append(len(self.past))
        self.depth += 1

    def commit(mut self) raises:
        if self.depth == 0:
            raise Error("EntityUndo.commit: no transaction is open")
        self.depth -= 1
        var mark = self.marks.pop()
        if self.depth == 0:
            self.open_txn = -1
            if len(self.past) > mark:
                self._close()

    def abort(mut self, mut w: World[Self.B]) raises:
        """Take back everything recorded since the matching `begin` and forget it. The redo chain is as it was then.
        Raises, with the world and the transaction as they are, when something done outside this history is in the way."""
        if self.depth == 0:
            raise Error("EntityUndo.abort: no transaction is open")
        var keep = len(self.future)
        if not self._back(w, self.marks[len(self.marks) - 1]):
            raise Error("EntityUndo.abort: an edit outside this history is in the way")
        while len(self.future) > keep:
            self._forget(self.future.pop())
        _ = self.marks.pop()
        self.depth -= 1
        if self.depth == 0:
            self.open_txn = -1

    def forget(mut self) raises:
        """Close the innermost transaction without a record: what was done since its `begin` stays and is not undone."""
        if self.depth == 0:
            raise Error("EntityUndo.forget: no transaction is open")
        var mark = self.marks.pop()
        while len(self.past) > mark:
            self._forget(self.past.pop())
        self.depth -= 1
        if self.depth == 0:
            self.open_txn = -1

    def drop_redo(mut self):
        """Forget the steps that were undone."""
        while len(self.future) > 0:
            self._forget(self.future.pop())

    def join_last(mut self) raises -> Bool:
        """Make the two latest steps one, with one record for a component that both changed. False when nothing is left of
        them, because the second put back what the first had changed."""
        if self.depth > 0 or self.closed < 2:
            raise Error("EntityUndo.join_last: there are no two closed steps")
        var late = List[DelStep]()
        var txn = self.past[len(self.past) - 1].txn
        while self.past[len(self.past) - 1].txn == txn:
            late.append(self.past.pop())
        txn = self.past[len(self.past) - 1].txn
        self.closed -= 1
        while len(late) > 0:
            var s = late.pop()
            s.txn = txn
            self._join_record(s^)
        if len(self.past) > 0 and self.past[len(self.past) - 1].txn == txn:
            return True
        self.closed -= 1
        return False

    def _join_record(mut self, var s: DelStep) raises:
        """Put `s` on `past`: into the last record of its step that is about the same component of the same entity, when
        that is one of the same kind."""
        for k in reversed(range(len(self.past))):
            var r = self.past[k].copy()
            if r.txn != s.txn or s.cid < 0:
                break
            if r.gone != s.gone or (r.cid >= 0 and r.cid != s.cid):
                continue
            if r.kind != s.kind:
                break
            if s.kind == .changed:
                swap(r.after, s.after)
                self.past[k] = r^
                self._forget(s)
                return
            var all = FieldDiffs()
            _ = all.join(self.rows[Self._row_of(s.cid)], r.fields, r.span(), s.fields, s.span())
            self.held -= self._cost(r) + self._cost(s)
            if len(all.field) > 0:
                r.fields = all^
                self.held += self._cost(r)
                self.past[k] = r^
                return
            var over = List[DelStep]()
            while len(self.past) > k + 1:
                over.append(self.past.pop())
            _ = self.past.pop()
            while len(over) > 0:
                self.past.append(over.pop())
            return
        self.past.append(s^)

    def steps(self) -> Int:
        """Undo steps on the stack (a transaction counts once, an open one when it has edits)."""
        return self.closed + (1 if self.depth > 0 and len(self.past) > self.marks[0] else 0)

    def bytes(self) -> Int:
        """What the records hold, in both directions."""
        return self.held

    def drop_oldest(mut self):
        """Forget the oldest closed step."""
        if self.closed == 0:
            return
        var first = self.past[0].txn
        while len(self.past) > 0 and self.past[0].txn == first:
            try:
                self._forget(self.past.popleft())
            except:
                debug_assert(False, "EntityUndo: the stack is empty")
        self.closed -= 1

    def _txn(mut self) -> Int:
        if self.depth > 0:
            return self.open_txn
        self.next_txn += 1
        return self.next_txn - 1

    def _cost(self, s: DelStep) -> Int:
        var n = size_of[DelStep]() + len(s.edges) * size_of[EdgeAt]() + s.fields.bytes()
        var a = self.grave.is_alive(s.grave)
        var b = self.grave.is_alive(s.after)
        comptime for i in range(Self.N):
            comptime T = Self.Cs[i]
            if a and self.grave.has[T](s.grave):
                n += size_of[T]()
            if b and self.grave.has[T](s.after):
                n += size_of[T]()
        return n

    def _push(mut self, var s: DelStep, redo_side: Bool):
        self.held += self._cost(s)
        if redo_side:
            self.future.append(s^)
        else:
            self.past.append(s^)

    def _forget(mut self, s: DelStep):
        """`s` left its stack for good."""
        self.held -= self._cost(s)
        if self.grave.is_alive(s.grave):
            self.grave.despawn(s.grave)
        if self.grave.is_alive(s.after):
            self.grave.despawn(s.after)

    def _record(mut self, var s: DelStep):
        self._push(s^, False)
        if self.depth == 0:
            self._close()

    def _close(mut self):
        """The records on top of `past` are a finished step."""
        self.closed += 1
        self.drop_redo()
        while self.closed > 1 and (self.closed > self.max_steps or self.held > self.max_bytes):
            self.drop_oldest()

    # ------------------------------------------------------------------ entities

    def _move_out(mut self, mut w: World[Self.B], e: Entity, kind: UndoStep, txn: Int) raises -> DelStep:
        """Copy e's components to a new graveyard entity, take its edges and despawn e from `w`."""
        var g = self.grave.spawn()
        comptime for i in range(Self.N):
            comptime T = Self.Cs[i]
            if w.has[T](e):
                self.grave.set(g, w.get[T](e))
        var edges = w.rels.detach(e)
        w.despawn(e)
        return DelStep(e, g, kind, -1, Entity(-1, 0), txn, edges^, FieldDiffs())

    def _move_back(mut self, mut w: World[Self.B], s: DelStep) raises -> Bool:
        if not w.respawn(s.gone):
            return False
        comptime for i in range(Self.N):
            comptime T = Self.Cs[i]
            if self.grave.has[T](s.grave):
                w.set(s.gone, self.grave.get[T](s.grave))
        # an edge whose other end was deleted outside this history is gone for good
        var edges = List[EdgeAt]()
        for x in s.edges:
            if w.is_alive(x.src) and w.is_alive(x.dst):
                edges.append(x)
        w.rels.attach_back(edges)
        return True

    def delete(mut self, mut w: World[Self.B], e: Entity) raises:
        """Despawn `e` and everything below it, as one step."""
        if not w.is_alive(e):
            raise Error("EntityUndo.delete: the entity is not alive")
        var gone = w.rels.subtree(e)
        self.begin()
        for i in reversed(range(len(gone))):  # children first: each goes alone, and undo starts from the top
            self._record(self._move_out(w, gone[i], .deleted, self.open_txn))
        self.commit()

    def spawned(mut self, w: World[Self.B], e: Entity) raises:
        """The caller just made `e`, and everything below it, with their components: one step whose undo removes them."""
        if not w.is_alive(e):
            raise Error("EntityUndo.spawned: the entity is not alive")
        self.begin()
        for x in w.rels.subtree(e):
            self._record(DelStep.bare(x, .spawned, self.open_txn))
        self.commit()

    # ------------------------------------------------------------------ component edits

    def _put(mut self, mut w: World[Self.B], e: Entity, cid: Int, from_grave: Entity):
        """Make component `cid` of e what the graveyard entity holds: its value, or absent."""
        comptime for i in range(Self.N):
            comptime T = Self.Cs[i]
            if T.ID == cid:
                if self.grave.has[T](from_grave):
                    w.set(e, self.grave.get[T](from_grave))
                elif w.has[T](e):
                    w.remove[T](e)

    def _write(self, mut w: World[Self.B], s: DelStep, redo: Bool) -> Bool:
        """Put the old or the new bytes of the changed fields into the component. False when it is not there."""
        comptime for i in range(Self.N):
            comptime T = Self.Cs[i]
            if T.ID == s.cid:
                if not w.has[T](s.gone):
                    return False
                var v = w.get[T](s.gone)
                s.fields.write(self.rows[i], s.span(), v, redo)
                w.set(s.gone, v)
        return True

    def change[C: ComponentType](mut self, mut w: World[Self.B], e: Entity, var value: C, merge: Bool = False) raises:
        """Set a component as one undo step. With `merge`, a change to the same component of the same entity on top of
        the stack absorbs this one (the step keeps its first `before`), so a drag is undone in one step."""
        if not w.is_alive(e):
            raise Error("EntityUndo.change: the entity is not alive")
        if merge and self._join(w, e, value):
            w.set(e, value^)
            return
        var step = DelStep.bare(e, .fields, self._txn())
        step.cid = C.ID
        if is_trivially_copyable[C] and w.has[C](e):
            _ = step.fields.record(self.rows[Self._slot_of[C]()], w.get[C](e), value)
            w.set(e, value^)
            if len(step.fields.field) > 0:
                self._record(step^)
            return
        step.kind = .changed
        step.grave = self.grave.spawn()
        if w.has[C](e):
            self.grave.set(step.grave, w.get[C](e))
        step.after = self.grave.spawn()
        self.grave.set(step.after, value.copy())
        w.set(e, value^)
        self._record(step^)

    def _join[C: ComponentType](mut self, w: World[Self.B], e: Entity, value: C) raises -> Bool:
        """Make the change of component C to `value` part of the record on top, if that one changed the same component
        and belongs to the innermost open transaction (or, with none open, nothing waits to be redone)."""
        var first = self.marks[len(self.marks) - 1] if self.depth > 0 else 0
        if len(self.past) <= first or (self.depth == 0 and len(self.future) > 0):
            return False
        ref top = self.past[len(self.past) - 1]
        if top.gone != e or top.cid != C.ID or (top.kind == .fields and not w.has[C](e)):
            return False
        var s = self.past.pop()
        self.held -= self._cost(s)
        if s.kind == .changed:
            self.grave.set(s.after, value.copy())
            self._push(s^, False)
            return True
        ref f = self.rows[Self._slot_of[C]()]
        var last = FieldDiffs()
        var span = last.record(f, w.get[C](e), value)
        var all = FieldDiffs()
        _ = all.join(f, s.fields, s.span(), last, span)
        if len(all.field) > 0:
            s.fields = all^
            self._push(s^, False)
        elif self.depth == 0 and (len(self.past) == 0 or self.past[len(self.past) - 1].txn != s.txn):
            self.closed -= 1  # the drag ends where it began
        return True

    def remove[C: ComponentType](mut self, mut w: World[Self.B], e: Entity) raises:
        """Remove a component as one undo step. Removing one the entity does not have records nothing."""
        if not w.is_alive(e):
            raise Error("EntityUndo.remove: the entity is not alive")
        if not w.has[C](e):
            return
        var step = DelStep.bare(e, .changed, self._txn())
        step.cid = C.ID
        step.grave = self.grave.spawn()
        self.grave.set(step.grave, w.get[C](e))
        step.after = self.grave.spawn()  # holds nothing: the component is absent afterwards
        w.remove[C](e)
        self._record(step^)

    # ------------------------------------------------------------------ undo / redo

    def _apply(mut self, mut w: World[Self.B], s: DelStep, redo: Bool) raises -> Bool:
        """Undo or redo the record `s`, which is off its stack, and put what reverses that on the other one. False, with
        nothing changed, when an edit outside this history is in the way."""
        if s.kind == .deleted or s.kind == .spawned:
            if (s.kind == .deleted) != redo:  # back to life
                if not self._move_back(w, s):
                    return False
                self._forget(s)
                self._push(DelStep.bare(s.gone, s.kind, s.txn), not redo)
                return True
            if not w.is_alive(s.gone) or len(w.rels.sources(CHILD_OF, s.gone)) > 0:
                return False
            self._forget(s)
            self._push(self._move_out(w, s.gone, s.kind, s.txn), not redo)
            return True
        if not w.is_alive(s.gone):
            return False
        if s.kind == .changed:
            self._put(w, s.gone, s.cid, s.after if redo else s.grave)
        elif not self._write(w, s, redo):
            return False
        self.held -= self._cost(s)
        self._push(s.copy(), not redo)
        return True

    def _back(mut self, mut w: World[Self.B], to: Int) raises -> Bool:
        """Undo the records of `past` from `to` on, newest first; all of them or, returning False, none."""
        var done = 0
        while len(self.past) > to:
            var s = self.past.pop()
            if not self._apply(w, s, False):
                self.past.append(s^)
                self._again(w, done)
                return False
            done += 1
        return True

    def _again(mut self, mut w: World[Self.B], n: Int) raises:
        for _ in range(n):
            var s = self.future.pop()
            if not self._apply(w, s, True):
                raise Error("EntityUndo: a step could not be put back")

    def undo(mut self, mut w: World[Self.B]) raises -> Bool:
        if len(self.past) == 0 or self.depth > 0:
            return False
        var k = len(self.past) - 1
        while k > 0 and self.past[k - 1].txn == self.past[len(self.past) - 1].txn:
            k -= 1
        if not self._back(w, k):
            return False
        self.closed -= 1
        return True

    def redo(mut self, mut w: World[Self.B]) raises -> Bool:
        if len(self.future) == 0 or self.depth > 0:
            return False
        var txn = self.future[len(self.future) - 1].txn
        var before = len(self.past)
        while len(self.future) > 0 and self.future[len(self.future) - 1].txn == txn:
            var s = self.future.pop()
            if not self._apply(w, s, True):
                self.future.append(s^)
                if not self._back(w, before):
                    raise Error("EntityUndo: a step could not be put back")
                return False
        self.closed += 1
        return True
