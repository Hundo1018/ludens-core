"""Undo and redo for edits to a world (ROADMAP 17.43, ludens-core #83).

An editor groups its edits into transactions and names what it is going to change:

    log.begin(world, "move")
    log.touch(world, h)          # before changing body h
    world.teleport(h, ...)
    log.commit(world)            # an edit that changed nothing leaves no step

    log.begin(world, "add")
    var h = world.add_box(...)
    log.created(world, h)        # a body that did not exist before the transaction
    log.commit(world)

    log.begin(world, "delete")
    log.touch(world, h)
    world.remove_joint(j)        # joints of a named body, and contact rules, need no name of their own
    world.remove(h)
    log.commit(world)

`touch_joint` / `created_joint` name a joint between bodies that are not named, `touch_terrain` a part of a heightfield.
Edits that belong to no body (a contact rule, a surface material, a drive) are found without a name. A body can have any
shape; the edit may change any of its properties, its collision layer, tier and host values, make it static or kinematic,
move the vertices of its mesh, dig its heightfield, edit edge flags and triangle materials, or replace its shape.

A step holds the fields that changed (`embed.undo_step`), so `undo` puts those back and leaves alone what the simulation
did since. A removed body comes back under its old handle: the selection and references an editor holds are valid again.
Right after the edit `undo` also puts back who was asleep, so the world's save is the one from before, byte for byte. After a
tick it wakes what it touches instead; so too when a body that the edit woke does not stand as it did, because others moved,
pushed or kept it awake. What it does not see is a bare `wake`, or a change of a joint alone, outside the log in that same
tick: the body sleeps again. The contact impulses of the last step are not kept.

Transactions nest: `commit` of an inner one makes its edits part of the outer one, `abort` takes back the innermost one.
Consecutive transactions with the same non-zero `merge_key` on the same bodies merge into one step (a drag is one undo).
A new step ends the redo chain; the oldest steps are dropped past `max_steps` or `max_bytes`, the latest is always kept.

`undo` and `redo` raise, with nothing changed, when something done outside the log is in the way: another body in the slot
of a removed one, a joint on a body that would go, a body of the step removed. The log goes on after `EmbedWorld.load` of a
save of the same world (an editor's play and stop), but not across a load inside a transaction.

Entities (ROADMAP 17.97, `embed.undo_tree`): `touch` of a body also names what is below its entity, which moves and goes with
it; `touch_entity` and `created_entity` name an entity with or without a body. A removed one comes back under its old handle,
with its parent, children and groups in their old places in each list. An edit of the game's own components in the same step
is `embed.history.History`.

Ropes: `touch_rope` / `created_rope` name one, with its joint; a rope on a body or joint that is named needs no name. Its
particles are laid anew in the next tick if what holds an end is elsewhere by then (`WorldRope.fit`).

Water tanks: `touch_water_tank` before one is removed, `created_water_tank` after one is added. It comes back with its water as it
was when it was removed; what slept in it was woken and stays awake.

Not part of a step: soft bodies, the 2-D water tank, the bonds of a fractured object, and the settings of the whole scene
(gravity, solver, unit scale, the table of solver tiers, load stiffness, tracking of joint loads). Which tier a body is in is.

`SnapshotUndo` is the other implementation of the same contract, `EditLog`: one deterministic snapshot (`EmbedWorld.save`) on
either side of a step. It restores everything `save` holds and the host's materials, and costs memory in proportion to the
world.
"""

from std.collections import Deque
from collision.collider_set import ShapeKind
from ecs.entity import Entity
from embed.entities import pack_entity
from embed.undo_apply import apply, check, look
from embed.undo_level import Level
from embed.undo_rows import field_of, Fields
from embed.undo_step import close, join, mark_rest, Step
from embed.world import EmbedWorld, unpack_body
from geometry.vec import Real
from embed.world_error import WorldError

comptime NO_LIMIT = 1 << 62


enum Outcome(Equatable, ImplicitlyCopyable, Writable):
    """What became of a transaction (`UndoLog._commit`)."""

    case nothing  # it changed nothing, or is part of the transaction around it
    case step  # one of its own
    case joined  # part of the step before it
    case cancelled  # so too, and that ended where it began: neither is left


trait EditLog(Movable, Deinitable):
    """What an editor needs of its history. `UndoLog` and `SnapshotUndo` give back the same worlds
    (`tests/test_undo_parity.mojo`); code that is generic over this trait takes one of them when it is compiled.

    The two agree on which steps a `merge_key` makes one if it is only used for transactions that change fields of the same
    things, such as a drag. One that makes or removes something, or replaces a shape, gets the key 0."""

    def begin(mut self, mut world: EmbedWorld, name: String, merge_key: Int = 0) raises WorldError:
        ...

    def touch(mut self, world: EmbedWorld, h: Int64, below: Bool = True) raises WorldError:
        ...

    def created(mut self, world: EmbedWorld, h: Int64) raises WorldError:
        ...

    def touch_entity(mut self, world: EmbedWorld, e: Int64, below: Bool = True) raises WorldError:
        ...

    def created_entity(mut self, world: EmbedWorld, e: Int64) raises WorldError:
        ...

    def touch_joint(mut self, world: EmbedWorld, slot: Int) raises WorldError:
        ...

    def created_joint(mut self, world: EmbedWorld, slot: Int) raises WorldError:
        ...

    def touch_rope(mut self, world: EmbedWorld, r: Int) raises WorldError:
        ...

    def created_rope(mut self, world: EmbedWorld, r: Int) raises WorldError:
        ...

    def touch_cloth(mut self, world: EmbedWorld, c: Int) raises WorldError:
        ...

    def created_cloth(mut self, world: EmbedWorld, c: Int) raises WorldError:
        ...

    def touch_water_tank(mut self, world: EmbedWorld, t: Int) raises WorldError:
        ...

    def created_water_tank(mut self, world: EmbedWorld, t: Int) raises WorldError:
        ...

    def touch_terrain(mut self, world: EmbedWorld, h: Int64, cx: Real, cz: Real, radius: Real) raises WorldError:
        ...

    def commit(mut self, mut world: EmbedWorld) raises WorldError:
        ...

    def abort(mut self, mut world: EmbedWorld) raises WorldError:
        ...

    def undo(mut self, mut world: EmbedWorld) raises WorldError -> Bool:
        ...

    def redo(mut self, mut world: EmbedWorld) raises WorldError -> Bool:
        ...

    def steps(self) -> Int:
        ...

    def bytes(self) -> Int:
        ...

    def can_undo(self) -> Bool:
        ...

    def can_redo(self) -> Bool:
        ...

    def undo_name(self) -> String:
        ...

    def redo_name(self) -> String:
        ...


struct UndoLog(EditLog):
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

    def drop_redo(mut self):
        """Forget the steps that were undone."""
        for k in range(len(self.future)):
            self.held -= self.future[k].cost
        self.future.clear()

    # ------------------------------------------------------------------ naming what an edit changes

    def begin(mut self, mut world: EmbedWorld, name: String, merge_key: Int = 0):
        """Open a transaction, inside the open one if there is one. A step has the name and the `merge_key` of the
        outermost; a key other than 0 lets it merge with the step before it."""
        self.levels.append(Level(world, name, merge_key))
        self.depth += 1

    def _open(self, who: String) raises WorldError -> Int:
        if self.depth == 0:
            raise Error("UndoLog." + who + ": no open transaction")
        return self.depth - 1

    def touch(mut self, world: EmbedWorld, h: Int64, below: Bool = True) raises WorldError:
        """Call before changing or removing body `h`. Touching a body twice in a transaction is harmless."""
        var n = self._open("touch")
        if world.is_alive(h):
            var e = world.ents.entity_of(unpack_body(h))
            if e.id >= 0:
                self._name(world, e, below)
            else:
                self.levels[n].add_body(world, h, True)
        elif h not in self.levels[n].body_at:
            raise WorldError(.stale, "UndoLog.touch: the handle is not a live body")

    def _name(mut self, world: EmbedWorld, e: Entity, below: Bool) raises WorldError:
        var n = self.depth - 1
        if not below:
            self.levels[n].add_entity(world, e, True)
            return
        for x in world.ents.ecs.rels.subtree(e):
            self.levels[n].add_entity(world, x, True)

    def created(mut self, world: EmbedWorld, h: Int64) raises WorldError:
        """Call right after adding body `h` inside the transaction."""
        var n = self._open("created")
        if not world.is_alive(h):
            raise WorldError(.stale, "UndoLog.created: the handle is not a live body")
        for k in range(self.depth):
            if h in self.levels[k].body_at:
                raise Error("UndoLog.created: the body is already in this transaction")
        var e = world.ents.entity_of(unpack_body(h))
        if e.id >= 0:
            self.levels[n].add_entity(world, e, False)
        else:
            self.levels[n].add_body(world, h, False)

    def touch_entity(mut self, world: EmbedWorld, e: Int64, below: Bool = True) raises WorldError:
        """Call before changing or removing entity `e`, whether it has a body or not."""
        var n = self._open("touch_entity")
        if world.entity_alive(e):
            self._name(world, world.ents.unpack(e), below)
        elif e not in self.levels[n].ent_at:
            raise Error("UndoLog.touch_entity: the handle is not a live entity")

    def created_entity(mut self, world: EmbedWorld, e: Int64) raises WorldError:
        """Call right after making entity `e` inside the transaction. What was made below it is named too."""
        var n = self._open("created_entity")
        if not world.entity_alive(e):
            raise Error("UndoLog.created_entity: the handle is not a live entity")
        for k in range(self.depth):
            if e in self.levels[k].ent_at:
                raise Error("UndoLog.created_entity: the entity is already in this transaction")
        for x in world.ents.ecs.rels.subtree(world.ents.unpack(e)):
            var known = False
            for k in range(self.depth):
                known = known or pack_entity(x) in self.levels[k].ent_at
            if not known:
                self.levels[n].add_entity(world, x, False)

    def touch_joint(mut self, world: EmbedWorld, slot: Int) raises WorldError:
        """Call before changing or removing joint `slot`. Touching it twice is harmless."""
        var n = self._open("touch_joint")
        if slot not in self.levels[n].joint_at:
            self.levels[n].add_joint(world, slot, True)

    def created_joint(mut self, world: EmbedWorld, slot: Int) raises WorldError:
        """Call right after adding the joint in slot `slot` inside the transaction."""
        var n = self._open("created_joint")
        for k in range(self.depth):
            if slot in self.levels[k].joint_at:
                raise Error("UndoLog.created_joint: the joint is already in this transaction")
        self.levels[n].add_joint(world, slot, False)

    def touch_rope(mut self, world: EmbedWorld, r: Int) raises WorldError:
        """Call before cutting or removing rope `r`. Touching it twice is harmless."""
        var n = self._open("touch_rope")
        if r in self.levels[n].rope_at:
            return
        var j = world.ropes[world._rope(r)].joint
        if j >= 0:
            self.touch_joint(world, j)
        self.levels[n].add_rope(world, r, True)

    def created_rope(mut self, world: EmbedWorld, r: Int) raises WorldError:
        """Call right after `add_rope` inside the transaction."""
        var n = self._open("created_rope")
        for k in range(self.depth):
            if r in self.levels[k].rope_at:
                raise Error("UndoLog.created_rope: the rope is already in this transaction")
        var j = world.ropes[world._rope(r)].joint
        if j >= 0:
            self.created_joint(world, j)
        self.levels[n].add_rope(world, r, False)

    def touch_cloth(mut self, world: EmbedWorld, c: Int) raises WorldError:
        """Call before removing cloth `c`, letting go of a vertex or setting its wind. Touching it twice is harmless."""
        var n = self._open("touch_cloth")
        self.levels[n].add_cloth(world, world._cloth(c), True)

    def created_cloth(mut self, world: EmbedWorld, c: Int) raises WorldError:
        """Call right after `add_cloth` or `add_cloth_asset` inside the transaction."""
        var n = self._open("created_cloth")
        for k in range(self.depth):
            if c in self.levels[k].cloth_at:
                raise Error("UndoLog.created_cloth: the cloth is already in this transaction")
        self.levels[n].add_cloth(world, world._cloth(c), False)

    def touch_water_tank(mut self, world: EmbedWorld, t: Int) raises WorldError:
        """Call before removing tank `t`. Touching it twice is harmless."""
        var n = self._open("touch_water_tank")
        self.levels[n].add_tank(world, world._tank(t), True)

    def created_water_tank(mut self, world: EmbedWorld, t: Int) raises WorldError:
        """Call right after `add_water_tank` inside the transaction."""
        var n = self._open("created_water_tank")
        for k in range(len(self.levels)):
            if t in self.levels[k].tank_at:
                raise Error("UndoLog.created_water_tank: the tank is already in this transaction")
        self.levels[n].add_tank(world, world._tank(t), False)

    def touch_terrain(mut self, world: EmbedWorld, h: Int64, cx: Real, cz: Real, radius: Real) raises WorldError:
        """Call before digging or raising heightfield `h` within `radius` of world (cx, cz), with what
        `ContactScene6.deform_heightfield` gets. It keeps the blocks of heights the edit can reach; `touch` keeps all."""
        var n = self._open("touch_terrain")
        if not world.is_alive(h) or world.scene.colliders.shape[unpack_body(h).index()] != ShapeKind.heightfield:
            raise Error("UndoLog.touch_terrain: the handle is not a live heightfield")
        self.levels[n].add_ground(world, h, world.scene.colliders.fields[field_of(world, h)].blocks_in(cx, cz, radius))

    # ------------------------------------------------------------------ closing a transaction

    def commit(mut self, mut world: EmbedWorld) raises WorldError:
        """Close the innermost transaction. The outermost one becomes a step, unless it changed nothing: that leaves no
        step and keeps the redo chain."""
        _ = self._commit(world, True)

    def _commit(mut self, mut world: EmbedWorld, may_join: Bool) raises WorldError -> Outcome:
        """`commit`, and what became of the transaction. Without `may_join` it does not merge with the step before it."""
        var n = self._open("commit")
        var top = self._pop()
        if top.loads != world.loads:
            if n > 0:
                self.levels[n - 1].absorb(top^)  # the outermost one says so, unless it named nothing at all
            elif not top.names_nothing():
                raise Error("UndoLog.commit: the world was loaded or cleared inside the transaction, which is forgotten")
            return .nothing
        if n > 0:
            world.ents.ecs.rels.unwatch(top.watch)
            self.levels[n - 1].absorb(top^)
            return .nothing
        try:
            var st = _close(top, world, self.fields)
            return Outcome.nothing if st.is_empty() else self._push(st^, world, may_join)
        finally:
            world.ents.ecs.rels.unwatch(top.watch)

    def _pop(mut self) raises WorldError -> Level:
        self.depth -= 1
        return self.levels.pop()

    def _push(mut self, var st: Step, world: EmbedWorld, may_join: Bool) raises WorldError -> Outcome:
        self.drop_redo()
        var n = len(self.past)
        var came = Outcome.step
        if may_join and n > 0 and join(self.past[n - 1], st, self.fields):
            self.held -= self.past[n - 1].cost
            if self.past[n - 1].is_empty():
                _ = self.past.pop()  # dragged back to where it started: no step at all
                return .cancelled
            mark_rest(self.past[n - 1], world, self.fields)
            self.past[n - 1].cost = self.past[n - 1].bytes()
            self.held += self.past[n - 1].cost
            came = .joined
        else:
            st.cost = st.bytes()
            self.held += st.cost
            self.past.append(st^)
        while len(self.past) > 1 and (len(self.past) > self.max_steps or self.held > self.max_bytes):
            self.drop_oldest()
        return came

    def is_forgotten(self, world: EmbedWorld) -> Bool:
        """The world was loaded or cleared since the innermost `begin`: what that transaction names is not there any more."""
        return self.depth > 0 and self.levels[self.depth - 1].loads != world.loads

    def abort(mut self, mut world: EmbedWorld) raises WorldError:
        """Take back what was done since the innermost `begin` and close that transaction. Raises, with the world and the
        transaction as they are, when something the transaction did not name is in the way."""
        _ = self._open("abort")
        if self.is_forgotten(world):
            if not self._pop().names_nothing():
                raise Error("UndoLog.abort: the world was loaded or cleared inside the transaction, which is forgotten")
            return
        var st = self._way_back(world)
        self._take_back(st, world)

    def _way_back(self, mut world: EmbedWorld) raises WorldError -> Step:
        """What the innermost transaction did. Raises when something is in the way of taking it back."""
        var st = _close(self.levels[self.depth - 1], world, self.fields)
        look(st, world)
        check(st, world, True, self.fields)
        return st^

    def _take_back(mut self, mut st: Step, mut world: EmbedWorld) raises WorldError:
        apply(st, world, True, self.fields)
        world.ents.ecs.rels.unwatch(self._pop().watch)

    # ------------------------------------------------------------------ undo / redo

    def undo(mut self, mut world: EmbedWorld) raises WorldError -> Bool:
        """Undo the latest step. False when there is none. Raises, with nothing changed and the step still on the stack,
        when something done outside the log is in the way."""
        if not self._ready(world, True):
            return False
        self._go(world, True)
        return True

    def redo(mut self, mut world: EmbedWorld) raises WorldError -> Bool:
        if not self._ready(world, False):
            return False
        self._go(world, False)
        return True

    def _ready(self, mut world: EmbedWorld, undo: Bool) raises WorldError -> Bool:
        """Is there a step in that direction? Raises when something is in the way of it."""
        if self.depth > 0:
            raise Error("UndoLog." + ("undo" if undo else "redo") + ": a transaction is open")
        if (len(self.past) if undo else len(self.future)) == 0:
            return False
        if undo:
            look(self.past[len(self.past) - 1], world)
            check(self.past[len(self.past) - 1], world, True, self.fields)
        else:
            look(self.future[len(self.future) - 1], world)
            check(self.future[len(self.future) - 1], world, False, self.fields)
        return True

    def _go(mut self, mut world: EmbedWorld, undo: Bool) raises WorldError:
        if undo:
            apply(self.past[len(self.past) - 1], world, True, self.fields)
            self.future.append(self.past.pop())
        else:
            apply(self.future[len(self.future) - 1], world, False, self.fields)
            self.past.append(self.future.pop())


def _close(level: Level, mut world: EmbedWorld, f: Fields) raises WorldError -> Step:
    if level.is_behind(world):
        world._sync_entities()
    return close(level, world, f)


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

    def put_back(self, mut world: EmbedWorld) raises WorldError:
        world.load(self.data)
        world.material = self.material.copy()
        world.material_gen = self.material_gen.copy()

    def bytes(self) -> Int:
        return len(self.data) + 4 * (len(self.material) + len(self.material_gen))


@fieldwise_init
struct SnapshotStep(Copyable, Movable):
    var name: String
    var merge_key: Int
    var named: List[Tuple[Int, Int64]]  # what the edit was said to change: `NAMED_*` and the handle or slot
    var before: Snapshot
    var after: Snapshot


# bits
comptime NAMED_BODY = 1
comptime NAMED_ENTITY = 2
comptime NAMED_JOINT = 4
comptime NAMED_ROPE = 16  # so is one that names a rope
comptime NAMED_CLOTH = 32  # and a cloth
comptime NAMED_TANK = 64  # and a water tank
comptime NAMED_NEW = 8  # something made: the step is not part of a drag


struct SnapshotUndo(EditLog):
    """The same contract with the whole world: `begin` keeps a snapshot, `commit` keeps the world after the edit, `undo` and
    `redo` load them. Simple and complete (whatever `save` holds comes back), but each step costs two snapshots, however
    small the edit, and takes back what the simulation did since too. The names are only used to tell a drag."""

    var past: List[SnapshotStep]
    var future: List[SnapshotStep]
    var open: List[SnapshotStep]  # the outermost transaction first; `after` is empty
    var kinds: List[Dict[Int64, Int]]  # for each of them: id -> the kinds it is named as, a bit each

    def __init__(out self):
        self.past = List[SnapshotStep]()
        self.future = List[SnapshotStep]()
        self.open = List[SnapshotStep]()
        self.kinds = List[Dict[Int64, Int]]()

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
        var n = 0
        for st in self.past:
            n += st.before.bytes() + st.after.bytes()
        for st in self.future:
            n += st.before.bytes() + st.after.bytes()
        return n

    def begin(mut self, mut world: EmbedWorld, name: String, merge_key: Int = 0):
        self.open.append(SnapshotStep(name, merge_key, List[Tuple[Int, Int64]](), Snapshot(world), Snapshot()))
        self.kinds.append(Dict[Int64, Int]())

    def _name(mut self, kind: Int, id: Int64, there: Bool) raises WorldError:
        var n = len(self.open)
        if n == 0:
            raise Error("SnapshotUndo: no open transaction")
        var kinds = self.kinds[n - 1].get(id, 0)
        if kinds & kind != 0:
            return
        if not there:
            raise Error("SnapshotUndo: the handle names nothing that is there")
        self.kinds[n - 1][id] = kinds | kind
        self.open[n - 1].named.append((kind, id))

    def touch(mut self, world: EmbedWorld, h: Int64, below: Bool = True) raises WorldError:
        self._name(NAMED_BODY, h, world.is_alive(h))

    def created(mut self, world: EmbedWorld, h: Int64) raises WorldError:
        self._name(NAMED_NEW, h, world.is_alive(h))

    def touch_entity(mut self, world: EmbedWorld, e: Int64, below: Bool = True) raises WorldError:
        self._name(NAMED_ENTITY, e, world.entity_alive(e))

    def created_entity(mut self, world: EmbedWorld, e: Int64) raises WorldError:
        self._name(NAMED_NEW, e, world.entity_alive(e))

    def touch_joint(mut self, world: EmbedWorld, slot: Int) raises WorldError:
        self._name(NAMED_JOINT, Int64(slot), 0 <= slot < len(world.scene.joints))

    def created_joint(mut self, world: EmbedWorld, slot: Int) raises WorldError:
        self._name(NAMED_NEW, Int64(slot), 0 <= slot < len(world.scene.joints))

    def touch_rope(mut self, world: EmbedWorld, r: Int) raises WorldError:
        self._name(NAMED_ROPE, Int64(r), 0 <= r < len(world.ropes) and world.ropes[r].alive)

    def created_rope(mut self, world: EmbedWorld, r: Int) raises WorldError:
        self._name(NAMED_ROPE, Int64(r), 0 <= r < len(world.ropes) and world.ropes[r].alive)

    def touch_cloth(mut self, world: EmbedWorld, c: Int) raises WorldError:
        self._name(NAMED_CLOTH, Int64(c), 0 <= c < len(world.cloths) and world.cloths[c].alive)

    def created_cloth(mut self, world: EmbedWorld, c: Int) raises WorldError:
        self._name(NAMED_CLOTH, Int64(c), 0 <= c < len(world.cloths) and world.cloths[c].alive)

    def touch_water_tank(mut self, world: EmbedWorld, t: Int) raises WorldError:
        self._name(NAMED_TANK, Int64(t), 0 <= t < len(world.tanks) and world.tanks[t].alive)

    def created_water_tank(mut self, world: EmbedWorld, t: Int) raises WorldError:
        self._name(NAMED_TANK, Int64(t), 0 <= t < len(world.tanks) and world.tanks[t].alive)

    def touch_terrain(mut self, world: EmbedWorld, h: Int64, cx: Real, cz: Real, radius: Real) raises WorldError:
        self._name(NAMED_BODY, h, world.is_alive(h))

    def commit(mut self, mut world: EmbedWorld) raises WorldError:
        if len(self.open) == 0:
            raise Error("SnapshotUndo.commit: no open transaction")
        var st = self.open.pop()
        _ = self.kinds.pop()
        var n = len(self.open)
        if n > 0:
            for x in st.named:
                self._name(x[0], x[1], True)
            return
        st.after = Snapshot(world)
        if st.after == st.before:
            return
        self.future.clear()
        n = len(self.past)
        if n == 0 or not _is_drag(self.past[n - 1], st):
            self.past.append(st^)
            return
        self.past[n - 1].after = st.after.copy()
        if self.past[n - 1].after == self.past[n - 1].before:
            _ = self.past.pop()

    def abort(mut self, mut world: EmbedWorld) raises WorldError:
        if len(self.open) == 0:
            raise Error("SnapshotUndo.abort: no open transaction")
        _ = self.kinds.pop()
        self.open.pop().before.put_back(world)

    def undo(mut self, mut world: EmbedWorld) raises WorldError -> Bool:
        return self._go(world, True)

    def redo(mut self, mut world: EmbedWorld) raises WorldError -> Bool:
        return self._go(world, False)

    def _go(mut self, mut world: EmbedWorld, undo: Bool) raises WorldError -> Bool:
        if len(self.open) > 0:
            raise Error("SnapshotUndo: a transaction is open")
        if undo and len(self.past) > 0:
            self.past[len(self.past) - 1].before.put_back(world)
            self.future.append(self.past.pop())
            return True
        if not undo and len(self.future) > 0:
            self.future[len(self.future) - 1].after.put_back(world)
            self.past.append(self.future.pop())
            return True
        return False


def _is_drag(a: SnapshotStep, b: SnapshotStep) -> Bool:
    """`b` goes on with what `a` began: the same key and the same names, nothing made."""
    if b.merge_key == 0 or a.merge_key != b.merge_key or len(a.named) != len(b.named):
        return False
    for i in range(len(a.named)):
        if a.named[i][0] >= NAMED_NEW or a.named[i][0] != b.named[i][0] or a.named[i][1] != b.named[i][1]:
            return False
    return True
