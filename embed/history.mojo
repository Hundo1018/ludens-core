"""One history for a level (`EmbedWorld`) and the game's own entities (`ecs.world.World`) (ROADMAP 17.43, #83).

An edit in an editor often changes both: deleting a crate removes its body, with its joints, and the game entity that has
its health and its name. `History` holds an `UndoLog` for the level and an `EntityUndo` for the game's components, opens and
closes their transactions together, and undoes them together:

    var h = History[ReactiveBackend[Health, Label], Health, Label]()
    h.begin(level, "delete crate")
    h.log.touch(level, body)       # what the edit changes is named to `log`, or made through `ecs`
    level.remove(body)
    h.ecs.delete(game, crate)
    h.commit(level)
    _ = h.undo(level, game)        # both are back, each under its old handle

A transaction that changed one side only is a step of that side. Edits go through `log` and `ecs` while a transaction of the
history is open; one made outside of it is refused at the next call, because its place among the steps is not known.

Consecutive transactions with the same non-zero `merge_key` are one step when the level's part allows it (`UndoLog`): a drag
that moves a body and writes a component is undone at once, and is no step when both end where they began.

`undo` and `redo` raise, with nothing changed on either side, when something done outside the history is in the way on one
of them. `max_steps` and `max_bytes` count both sides."""

from std.collections import Deque
from ecs.component import ComponentType
from ecs.entity_undo import EntityUndo
from ecs.storage import StorageBackend
from ecs.world import World
from embed.undo import NO_LIMIT, Outcome, UndoLog
from embed.world import EmbedWorld
from embed.world_error import WorldError


@fieldwise_init
struct Part(Copyable, Movable):
    """A step: which sides it is on."""

    var name: String
    var key: Int
    var level: Bool
    var ecs: Bool


struct History[B: StorageBackend, *Cs: ComponentType](Movable):
    var log: UndoLog
    var ecs: EntityUndo[Self.B, *Self.Cs]
    var past: Deque[Part]
    var future: List[Part]
    var in_log: Int  # how many of `past` are on that side
    var in_ecs: Int
    var name: String  # of the open transaction
    var key: Int
    var max_steps: Int
    var max_bytes: Int

    def __init__(out self, max_steps: Int = 1000, max_bytes: Int = NO_LIMIT):
        self.log = UndoLog(NO_LIMIT, NO_LIMIT)
        self.ecs = EntityUndo[Self.B, *Self.Cs](NO_LIMIT, NO_LIMIT)
        self.past = Deque[Part]()
        self.future = List[Part]()
        self.in_log = 0
        self.in_ecs = 0
        self.name = String()
        self.key = 0
        self.max_steps = max_steps
        self.max_bytes = max_bytes

    def can_undo(self) -> Bool:
        return len(self.past) > 0

    def can_redo(self) -> Bool:
        return len(self.future) > 0

    def undo_name(self) -> String:
        return self.past[len(self.past) - 1].name if len(self.past) > 0 else String()

    def redo_name(self) -> String:
        return self.future[len(self.future) - 1].name if len(self.future) > 0 else String()

    def steps(self) -> Int:
        return len(self.past)

    def depth(self) -> Int:
        """How many transactions are open."""
        return self.log.depth

    def bytes(self) -> Int:
        """What the steps of both sides hold, in both directions."""
        return self.log.bytes() + self.ecs.bytes()

    def drop_oldest(mut self):
        """Forget the oldest step."""
        if len(self.past) == 0:
            return
        if self.past[0].level:
            self.log.drop_oldest()
        if self.past[0].ecs:
            self.ecs.drop_oldest()
        self._count(self.past[0].copy(), -1)
        try:
            _ = self.past.popleft()
        except:
            debug_assert(False, "History: the stack is empty")

    def _count(mut self, p: Part, by: Int):
        self.in_log += by * Int(p.level)
        self.in_ecs += by * Int(p.ecs)

    def _in_step(self) raises WorldError:
        if self.log.depth != self.ecs.depth:
            raise Error("History: a transaction of one side was opened or closed without the other")
        if self.log.steps() != self.in_log or self.ecs.closed != self.in_ecs:
            raise Error("History: an edit was recorded outside a transaction of the history")

    # ------------------------------------------------------------------ transactions

    def begin(mut self, mut level: EmbedWorld, name: String, merge_key: Int = 0) raises WorldError:
        """Open a transaction, inside the open one if there is one. A step has the name and the key of the outermost."""
        self._in_step()
        if self.log.depth == 0:
            self.name = name
            self.key = merge_key
        self.log.begin(level, name, merge_key)
        self.ecs.begin()

    def commit(mut self, mut level: EmbedWorld) raises WorldError:
        """Close the innermost transaction. The outermost one becomes a step, unless it changed nothing: that leaves no
        step and keeps the redo chain. When the level's part raises (`UndoLog.commit`), neither side keeps a step."""
        self._in_step()
        var top = len(self.past) - 1
        var same = self.log.depth == 1 and self.key != 0 and top >= 0 and self.past[top].key == self.key
        var came: Outcome
        try:
            came = self.log._commit(level, same and self.past[top].level)
        except e:
            self.ecs.forget()
            raise e^
        self.ecs.commit()
        if self.ecs.depth > 0:
            return
        var changed = self.ecs.closed > self.in_ecs
        if came == .nothing and not changed:
            return
        self.log.drop_redo()
        self.ecs.drop_redo()
        self.future.clear()
        if not same or (came == .step and self.past[top].level):
            var p = Part(self.name, self.key, came == .step, changed)
            self._count(p, 1)
            self.past.append(p^)
        else:
            self._join(came, changed)
        while len(self.past) > 1 and (len(self.past) > self.max_steps or self.bytes() > self.max_bytes):
            self.drop_oldest()

    def _join(mut self, came: Outcome, changed: Bool) raises WorldError:
        """The transaction becomes part of the latest step."""
        var p = self.past.pop()
        self._count(p, -1)
        if came != .nothing:
            p.level = came != .cancelled
        if changed:
            p.ecs = self.ecs.join_last() if p.ecs else True
        if p.level or p.ecs:
            self._count(p, 1)
            self.past.append(p^)

    def abort(mut self, mut level: EmbedWorld, mut game: World[Self.B]) raises WorldError:
        """Take back what was done on both sides since the innermost `begin` and close that transaction. Raises, with both
        and the transaction as they are, when something done outside the history is in the way on one of them."""
        self._in_step()
        if self.log.depth == 0:
            raise Error("History.abort: no transaction is open")
        if self.log.is_forgotten(level):
            self.ecs.abort(game)
            self.log.abort(level)
            return
        var st = self.log._way_back(level)
        self.ecs.abort(game)
        self.log._take_back(st, level)

    # ------------------------------------------------------------------ undo / redo

    def undo(mut self, mut level: EmbedWorld, mut game: World[Self.B]) raises WorldError -> Bool:
        """Undo the latest step on both sides. False when there is none."""
        return self._go(level, game, True)

    def redo(mut self, mut level: EmbedWorld, mut game: World[Self.B]) raises WorldError -> Bool:
        return self._go(level, game, False)

    def _go(mut self, mut level: EmbedWorld, mut game: World[Self.B], undo: Bool) raises WorldError -> Bool:
        self._in_step()
        if self.log.depth > 0:
            raise Error("History: a transaction is open")
        if (len(self.past) if undo else len(self.future)) == 0:
            return False
        var p = self.past[len(self.past) - 1].copy() if undo else self.future[len(self.future) - 1].copy()
        if p.level:
            _ = self.log._ready(level, undo)
        if p.ecs and not (self.ecs.undo(game) if undo else self.ecs.redo(game)):
            raise Error("History: an edit of the game's entities outside the history is in the way")
        if p.level:
            self.log._go(level, undo)
        if undo:
            self.future.append(self.past.pop())
        else:
            self.past.append(self.future.pop())
        self._count(p, -1 if undo else 1)
        return True
