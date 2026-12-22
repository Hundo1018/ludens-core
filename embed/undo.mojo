"""Undo and redo for edits to a world (ROADMAP 17.43, ludens-core #83).

An editor groups its edits into transactions and names what it is going to change:

    log.begin("move")
    log.touch(world, h)          # before changing body h
    world.teleport(h, ...)
    log.commit(world)            # an edit that changed nothing leaves no step

    log.begin("add")
    var h = world.add_box(...)
    log.created(world, h)        # a body that did not exist before the transaction
    log.commit(world)

    log.begin("delete")
    log.touch(world, h)
    world.remove_joint(j)        # joints of a named body, and contact rules, need no name of their own
    world.remove(h)
    log.commit(world)

`touch_joint` / `created_joint` name a joint between bodies that are not named, `touch_terrain` a part of a heightfield,
`touch_scene` an edit that belongs to no body (a contact rule, a surface material, a drive). A body can have any shape; the
edit may change any of its properties, its collision layer, tier and host values, make it static or kinematic, move the
vertices of its mesh, dig its heightfield, edit edge flags and triangle materials, or replace its shape.

A step holds the fields that changed (`embed.undo_step`), so `undo` puts those back and leaves alone what the simulation
did since. A removed body comes back under its old handle: the selection and references an editor holds are valid again.
Right after the edit (no tick since) `undo` also puts back who was asleep, so the world's save is the one from before, byte
for byte; later it wakes what it touches. The contact impulses of the last step are not kept.

Transactions nest: `commit` of an inner one makes its edits part of the outer one, `abort` takes back the innermost one.
Consecutive transactions with the same non-zero `merge_key` on the same bodies merge into one step (a drag is one undo).
A new step ends the redo chain; the oldest steps are dropped past `max_steps` or `max_bytes`, the latest is always kept.

`undo` and `redo` raise, with nothing changed, when something done outside the log is in the way: another body in the slot
of a removed one, a joint on a body that would go, a body of the step removed. The log goes on after `EmbedWorld.load` of a
save of the same world (an editor's play and stop), but not across a load inside a transaction.

It keeps no entity state (ROADMAP 17.97): touching a body whose entity has a parent or children raises, and a body brought
back by an undo is a new entity.

`SnapshotUndo` is the other implementation of the same contract: one deterministic snapshot (`EmbedWorld.save`) per step. It
restores everything `save` holds and the host's materials, and costs memory in proportion to the world.
"""

from std.collections import Deque
from collision.collider_set import SHAPE_HEIGHTFIELD
from embed.undo_step import apply, check, close, field_of, Fields, join, Level, Step
from embed.world import EmbedWorld, unpack_body
from geometry.vec import Real

comptime NO_LIMIT = 1 << 62


struct UndoLog(Movable):
    var past: Deque[Step]
    var future: List[Step]
    var levels: List[Level]  # open transactions, the outermost first
    var depth: Int  # how many
    var max_steps: Int
    var max_bytes: Int
    var held: Int  # bytes of all steps in `past` and `future`
    var fields: Fields

    def __init__(out self, max_steps: Int = 1000, max_bytes: Int = NO_LIMIT):
        self.past = Deque[Step]()
        self.future = List[Step]()
        self.levels = List[Level]()
        self.depth = 0
        self.max_steps = max_steps
        self.max_bytes = max_bytes
        self.held = 0
        self.fields = Fields()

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

    def bytes(self) -> Int:
        """What the closed steps hold, in both directions."""
        return self.held

    def drop_oldest(mut self):
        """Forget the oldest step."""
        if len(self.past) > 0:
            self.held -= self.past[0].cost
            try:
                _ = self.past.popleft()
            except:
                debug_assert(False, "UndoLog: the stack is empty")

    # ------------------------------------------------------------------ naming what an edit changes

    def begin(mut self, name: String, merge_key: Int = 0):
        """Open a transaction, inside the open one if there is one. A step has the name and the `merge_key` of the
        outermost; a key other than 0 lets it merge with the step before it."""
        self.levels.append(Level(name, merge_key))
        self.depth += 1

    def _open(self, who: String) raises -> Int:
        if self.depth == 0:
            raise Error("UndoLog." + who + ": no open transaction")
        return self.depth - 1

    def touch(mut self, world: EmbedWorld, h: Int64) raises:
        """Call before changing or removing body `h`. Touching a body twice in a transaction is harmless."""
        var n = self._open("touch")
        if h in self.levels[n].body_at:
            return
        if not world.is_alive(h):
            raise Error("UndoLog.touch: the handle is not a live body")
        if world.entity_linked(h):
            raise Error("UndoLog.touch: the body's entity has a parent or children, which this log does not keep; use SnapshotUndo")
        self.levels[n].add_body(world, h, True)

    def created(mut self, world: EmbedWorld, h: Int64) raises:
        """Call right after adding body `h` inside the transaction."""
        var n = self._open("created")
        if not world.is_alive(h):
            raise Error("UndoLog.created: the handle is not a live body")
        for k in range(self.depth):
            if h in self.levels[k].body_at:
                raise Error("UndoLog.created: the body is already in this transaction")
        self.levels[n].add_body(world, h, False)

    def touch_joint(mut self, world: EmbedWorld, slot: Int) raises:
        """Call before changing or removing joint `slot`. Touching it twice is harmless."""
        var n = self._open("touch_joint")
        if slot not in self.levels[n].joint_at:
            self.levels[n].add_joint(world, slot, True)

    def created_joint(mut self, world: EmbedWorld, slot: Int) raises:
        """Call right after adding the joint in slot `slot` inside the transaction."""
        var n = self._open("created_joint")
        for k in range(self.depth):
            if slot in self.levels[k].joint_at:
                raise Error("UndoLog.created_joint: the joint is already in this transaction")
        self.levels[n].add_joint(world, slot, False)

    def touch_terrain(mut self, world: EmbedWorld, h: Int64, cx: Real, cz: Real, radius: Real) raises:
        """Call before digging or raising heightfield `h` within `radius` of world (cx, cz), with what
        `ContactScene6.deform_heightfield` gets. It keeps the blocks of heights the edit can reach; `touch` keeps all."""
        var n = self._open("touch_terrain")
        if not world.is_alive(h) or world.scene.colliders.shape[unpack_body(h).index()] != SHAPE_HEIGHTFIELD:
            raise Error("UndoLog.touch_terrain: the handle is not a live heightfield")
        self.levels[n].look(world)
        self.levels[n].add_ground(world, h, world.scene.colliders.fields[field_of(world, h)].blocks_in(cx, cz, radius))

    def touch_scene(mut self, world: EmbedWorld) raises:
        """Call before an edit that belongs to no body: a contact rule, a surface material, a drive."""
        self.levels[self._open("touch_scene")].look(world)

    # ------------------------------------------------------------------ closing a transaction

    def commit(mut self, world: EmbedWorld) raises:
        """Close the innermost transaction. The outermost one becomes a step, unless it changed nothing: that leaves no
        step and keeps the redo chain."""
        var n = self._open("commit")
        var top = self.levels.pop()
        self.depth = n
        if n > 0:
            self.levels[n - 1].absorb(top^)
            return
        var st = close(top, world, self.fields)
        if not st.is_empty():
            self._push(st^)

    def _push(mut self, var st: Step) raises:
        for k in range(len(self.future)):
            self.held -= self.future[k].cost
        self.future.clear()
        var n = len(self.past)
        if n > 0 and join(self.past[n - 1], st, self.fields):
            self.held -= self.past[n - 1].cost
            if self.past[n - 1].is_empty():
                _ = self.past.pop()  # dragged back to where it started: no step at all
                return
            self.past[n - 1].cost = self.past[n - 1].bytes()
            self.held += self.past[n - 1].cost
        else:
            st.cost = st.bytes()
            self.held += st.cost
            self.past.append(st^)
        while len(self.past) > 1 and (len(self.past) > self.max_steps or self.held > self.max_bytes):
            self.drop_oldest()

    def abort(mut self, mut world: EmbedWorld) raises:
        """Take back what was done since the innermost `begin` and close that transaction. Raises, with the world and the
        transaction as they are, when something the transaction did not name is in the way."""
        var n = self._open("abort")
        if self.levels[n].seen and self.levels[n].loads != world.loads:
            self.depth = n
            _ = self.levels.pop()
            raise Error("UndoLog.abort: the world was loaded or cleared inside the transaction, which is forgotten")
        var st = close(self.levels[n], world, self.fields)
        check(st, world, True)
        apply(st, world, True, self.fields)
        _ = self.levels.pop()
        self.depth = n

    # ------------------------------------------------------------------ undo / redo

    def undo(mut self, mut world: EmbedWorld) raises -> Bool:
        """Undo the latest step. False when there is none. Raises, with nothing changed and the step still on the stack,
        when something done outside the log is in the way."""
        if self.depth > 0:
            raise Error("UndoLog.undo: a transaction is open")
        var n = len(self.past) - 1
        if n < 0:
            return False
        check(self.past[n], world, True)
        apply(self.past[n], world, True, self.fields)
        self.future.append(self.past.pop())
        return True

    def redo(mut self, mut world: EmbedWorld) raises -> Bool:
        if self.depth > 0:
            raise Error("UndoLog.redo: a transaction is open")
        var n = len(self.future) - 1
        if n < 0:
            return False
        check(self.future[n], world, False)
        apply(self.future[n], world, False, self.fields)
        self.past.append(self.future.pop())
        return True


struct Snapshot(Copyable, Equatable, Movable):
    """A `save` and what it leaves out for the host: the material of each body."""

    var data: List[UInt8]
    var material: List[UInt32]
    var material_gen: List[UInt32]

    def __init__(out self):
        self.data = List[UInt8]()
        self.material = List[UInt32]()
        self.material_gen = List[UInt32]()

    def __init__(out self, world: EmbedWorld):
        self.data = world.save()
        self.material = world.material.copy()
        self.material_gen = world.material_gen.copy()

    def __eq__(self, o: Self) -> Bool:
        return self.data == o.data and self.material == o.material and self.material_gen == o.material_gen

    def put_back(self, mut world: EmbedWorld) raises:
        world.load(self.data)
        world.material = self.material.copy()
        world.material_gen = self.material_gen.copy()

    def bytes(self) -> Int:
        return len(self.data) + 4 * (len(self.material) + len(self.material_gen))


struct SnapshotUndo(Movable):
    """The same contract with one deterministic snapshot per step: `begin` keeps the world, `commit` keeps the world after
    the edit, `undo` / `redo` load them. Simple and complete (whatever `save` holds comes back), but each step costs two
    snapshots, which is the whole world however small the edit, and takes back what the simulation did since too."""

    var before: List[Snapshot]
    var after: List[Snapshot]
    var fbefore: List[Snapshot]
    var fafter: List[Snapshot]
    var pending: Snapshot
    var open: Bool

    def __init__(out self):
        self.before = List[Snapshot]()
        self.after = List[Snapshot]()
        self.fbefore = List[Snapshot]()
        self.fafter = List[Snapshot]()
        self.pending = Snapshot()
        self.open = False

    def can_undo(self) -> Bool:
        return len(self.before) > 0

    def can_redo(self) -> Bool:
        return len(self.fbefore) > 0

    def begin(mut self, world: EmbedWorld) raises:
        if self.open:
            raise Error("SnapshotUndo.begin: a transaction is open")
        self.pending = Snapshot(world)
        self.open = True

    def commit(mut self, world: EmbedWorld) raises:
        if not self.open:
            raise Error("SnapshotUndo.commit: no open transaction")
        self.open = False
        var now = Snapshot(world)
        if now == self.pending:
            return
        self.fbefore.clear()
        self.fafter.clear()
        self.before.append(self.pending.copy())
        self.after.append(now^)

    def undo(mut self, mut world: EmbedWorld) raises -> Bool:
        if len(self.before) == 0:
            return False
        self.before[len(self.before) - 1].put_back(world)
        self.fbefore.append(self.before.pop())
        self.fafter.append(self.after.pop())
        return True

    def redo(mut self, mut world: EmbedWorld) raises -> Bool:
        if len(self.fbefore) == 0:
            return False
        self.fafter[len(self.fafter) - 1].put_back(world)
        self.before.append(self.fbefore.pop())
        self.after.append(self.fafter.pop())
        return True

    def bytes(self) -> Int:
        var n = 0
        for i in range(len(self.before)):
            n += self.before[i].bytes() + self.after[i].bytes()
        return n
