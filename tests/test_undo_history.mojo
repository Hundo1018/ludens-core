# tier: integration
"""One history for a level and the game's own entities (ROADMAP 17.43, acceptance row 9), `embed.history.History`.

  1. A crate that sleeps on another, joined to it, is deleted with its game entity and what is below that: undo gives the
     level's save back byte for byte (joint, material, who sleeps; not the impulses of the last step) and the game's
     entities under their handles, the observers of the game's world get each removal and each return, and the level steps on.
  2. A drag that moves a body and writes a component is one step, and none when both end where they began.
  3. Steps with the same key but on different sides, or with one side back at its start; with another key on one side only.
  4. Something in the way on one side leaves both as they are, for undo, redo and abort.
  5. Nested transactions, a load inside one, an edit outside one, limits, the redo chain.
  6. Random edits on both sides, back and forth."""

from ecs.component import ComponentType
from ecs.entity import Entity
from ecs.reactive_backend import ComponentEvent, ObsEvent, ReactiveBackend
from ecs.sparse_backend import SparseSetBackend
from ecs.world import World
from embed.history import History
from embed.world import EmbedWorld, pack_body, unpack_body
from geometry.quat import Quat
from geometry.vec import dot, Real, Vec3
from harness.runner import Suite
from physics.joints6 import JointKind
from scheduler.rng import range_i, SplitMix64

comptime DT = 1.0 / 60.0
comptime O = Vec3(0, 0, 0, 0)
comptime HALF = Vec3(0.5, 0.5, 0.5, 0)
comptime ID = Quat(0, 0, 0, 1)


@fieldwise_init
struct Health(ComponentType):
    comptime ID: Int = 0
    var hp: Int
    var armor: Int


@fieldwise_init
struct Label(ComponentType):
    comptime ID: Int = 1
    var text: String


@fieldwise_init
struct OfBody(ComponentType):
    comptime ID: Int = 2
    var h: Int64


comptime Watched = ReactiveBackend[Health, Label, OfBody]
comptime Game = World[Watched]
comptime Hist = History[Watched, Health, Label, OfBody]


def level() raises -> EmbedWorld:
    var w = EmbedWorld(DT, Vec3(0, -9.81, 0, 0))
    _ = w.add_box(Vec3(0, -0.5, 0, 0), Vec3(50, 0.5, 50, 0), 0, True)
    return w^


def bytes_of(mut w: EmbedWorld) raises -> List[UInt8]:
    """The save without what an undo cannot give back: how often each slot was used, and the impulses of the last step."""
    ref sc = w.scene
    sc.bset.gen_hwm = sc.bset.generation.copy()
    sc.cache.clear()
    for c in range(len(sc.joints)):
        sc.joints[c].acc = O
        sc.joints[c].acc_ang = O
        sc.jext[c] = sc.jext[c].at_rest()
    return w.save()


def level_of(w: EmbedWorld) raises -> String:
    """The live bodies and joints, without which slots were used in between."""
    var out = String()
    for i in range(len(w.scene.bset)):
        if w.scene.bset.is_removed(i):
            continue
        var b = w.state(pack_body(w.scene.bset.id_of(i)))
        out += String(i) + ":" + String(w.scene.bset.generation[i])
        for k in range(3):
            out += " " + String(b.pos[k].to_bits()) + " " + String(b.vel[k].to_bits())
        out += " " + String(w.scene.bset.friction[i].to_bits()) + "\n"
    for j in range(len(w.scene.joints)):
        ref c = w.scene.joints[j]
        if c.kind != JointKind.broken:
            out += "joint " + String(j) + " " + String(c.a) + " " + String(c.b) + "\n"
    return out


def game_of(g: Game) raises -> String:
    var out = String()
    for id in range(len(g.backend.gens)):
        var e = Entity(id, g.backend.gens[id])
        if not g.is_alive(e):
            continue
        out += String(id) + ":" + String(e.gen)
        if g.has[Health](e):
            var h = g.get[Health](e)
            out += " health " + String(h.hp) + " " + String(h.armor)
        if g.has[Label](e):
            out += " label " + g.get[Label](e).text
        if g.has[OfBody](e):
            out += " body " + String(g.get[OfBody](e).h)
        var p = g.parent_of(e)
        out += " under " + String(p.id) + " above"
        for c in g.children(e):
            out += " " + String(c.id)
        out += "\n"
    return out


def refused(mut h: Hist, mut w: EmbedWorld, mut g: Game, redo: Bool = False) raises -> Bool:
    """Undo (or redo) raises and leaves both sides and the steps as they are."""
    var a = bytes_of(w)
    var b = game_of(g)
    var n = h.steps()
    try:
        _ = h.redo(w, g) if redo else h.undo(w, g)
    except:
        return bytes_of(w) == a and game_of(g) == b and h.steps() == n
    return False


def ids(evs: List[ObsEvent], kind: ComponentEvent) -> List[Int]:
    var out = List[Int]()
    for e in evs:
        if e.kind == kind:
            out.append(e.id)
    sort(out)
    return out^


def _crate(mut s: Suite) raises:
    var w = level()
    var g = Game()
    var h = Hist()
    var low = w.add_box(Vec3(0, 0.5, 0, 0), HALF, 1, False)
    var top = w.add_box(Vec3(0, 1.5, 0, 0), HALF, 1, False)
    var far = w.add_box(Vec3(3, 0.5, 0, 0), HALF, 1, False)
    var j = w.add_ball_joint(low, top, Vec3(0, 0.5, 0, 0), Vec3(0, -0.5, 0, 0))
    w.set_material(top, 7)
    w.set_user(top, 99)
    var crate = g.spawn2(Health(40, 3), Label("crate"))
    g.set(crate, OfBody(top))
    var lid = g.spawn1(Label("lid"))
    g.set_parent(lid, crate)
    var other = g.spawn2(Health(5, 0), OfBody(far))
    for _ in range(300):
        w.physics_tick()
    s.check(w.is_sleeping(top) and w.is_sleeping(low), "the crates sleep")
    var on_health = g.backend.observe1[Health](ComponentEvent.added.bit() | ComponentEvent.removed.bit())
    var on_label = g.backend.observe1[Label](ComponentEvent.added.bit() | ComponentEvent.removed.bit())

    var was = bytes_of(w)
    var game_was = game_of(g)
    h.begin(w, "delete crate")
    h.log.touch(w, top)
    w.remove_joint(j)
    w.remove(top)
    h.ecs.delete(g, crate)
    h.commit(w)
    var now = level_of(w)
    var game_now = game_of(g)
    s.check(h.steps() == 1 and h.undo_name() == "delete crate" and h.bytes() > 0, "one step")
    s.check(not w.is_alive(top) and not g.is_alive(crate) and not g.is_alive(lid) and g.is_alive(other), "deleted on both sides")
    s.check(ids(g.backend.drain(on_health), .removed) == [crate.id], "the observer of Health saw it go")
    s.check(ids(g.backend.drain(on_label), .removed) == [crate.id, lid.id], "that of Label both")

    s.check(h.undo(w, g), "undo")
    s.check(bytes_of(w) == was, "the level's save is the one from before, byte for byte")
    s.check(game_of(g) == game_was, "and so are the game's entities")
    s.check(w.is_alive(top) and w.is_sleeping(top) and w.get_material(top) == 7 and w.get_user(top) == 99, "the crate sleeps again, with its material")
    s.check(g.get[OfBody](crate).h == top and g.parent_of(lid) == crate, "the old handles hold")
    s.check(ids(g.backend.drain(on_health), .added) == [crate.id], "the observer of Health saw it come")
    s.check(ids(g.backend.drain(on_label), .added) == [crate.id, lid.id], "that of Label both")

    s.check(h.can_redo() and h.redo_name() == "delete crate" and h.redo(w, g), "redo")
    s.check(level_of(w) == now and game_of(g) == game_now, "as after the edit")
    s.check(ids(g.backend.drain(on_health), .removed) == [crate.id] and len(g.backend.drain(on_label)) == 2, "the observers saw it")
    s.check(h.undo(w, g) and bytes_of(w) == was and game_of(g) == game_was, "undone again")

    w.set_velocity(low, Vec3(2, 0, 1, 0), O)
    var most = Real(0)
    for _ in range(240):
        w.physics_tick()
        var a = w.state(low)
        var b = w.state(top)
        var gap = a.pos + a.rot.rotate(Vec3(0, 0.5, 0, 0)) - b.pos - b.rot.rotate(Vec3(0, -0.5, 0, 0))
        most = max(most, dot(gap, gap))
    s.check(most < 1e-4, "it steps on, and the joint holds within 1 cm")
    # the joint shares the push, so both start at 1 m/s and friction 0.6 stops them after 1 / (2 * 0.6 * 9.81) = 0.085 m
    var a = w.state(low).pos
    var b = w.state(top).pos
    s.check(abs(a[0] - 0.085) < 0.01 and abs(b[0] - a[0]) < 0.01 and b[1] > 1.49, "they slid as one stack")
    s.check(w.is_sleeping(low) and w.is_sleeping(top), "and sleep again")


def _drag(mut s: Suite) raises:
    var w = level()
    var g = Game()
    var h = Hist()
    var a = w.add_box(Vec3(0, 0.5, 0, 0), HALF, 0, True)
    var b = w.add_box(Vec3(4, 0.5, 0, 0), HALF, 0, True)
    var ea = g.spawn2(Health(10, 1), Label("a"))
    var eb = g.spawn1(Health(20, 2))
    var was = level_of(w)
    var game_was = game_of(g)
    for k in range(1, 11):
        h.begin(w, "drag", 7)
        h.log.touch(w, a)
        w.teleport(a, Vec3(Real(k), 0.5, 0, 0), ID)
        h.ecs.change(g, ea, Health(10 + k, 1))
        h.ecs.change(g, ea, Label("a" + String(k)))
        h.commit(w)
    s.check(h.steps() == 1 and h.log.steps() == 1 and h.ecs.steps() == 1, "ten moves are one step")
    var now = level_of(w)
    var game_now = game_of(g)
    s.check(h.undo(w, g) and level_of(w) == was and game_of(g) == game_was, "undone at once")
    s.check(h.redo(w, g) and level_of(w) == now and game_of(g) == game_now, "redone at once")
    h.begin(w, "drag", 7)
    h.log.touch(w, a)
    w.teleport(a, Vec3(0, 0.5, 0, 0), ID)
    h.ecs.change(g, ea, Health(10, 1))
    h.commit(w)
    s.check(h.steps() == 1 and h.log.steps() == 0 and level_of(w) == was, "the body is back where it began: a step of the game only")
    s.check(h.undo(w, g) and game_of(g) == game_was and h.steps() == 0, "undone")
    s.check(h.redo(w, g) and g.get[Label](ea).text == "a10" and g.get[Health](ea).hp == 10, "redone")
    _ = h.undo(w, g)

    # numbers only, there and back
    for k in [3, 5, 0]:
        h.begin(w, "drag", 8)
        h.log.touch(w, a)
        w.teleport(a, Vec3(Real(k), 0.5, 0, 0), ID)
        h.ecs.change(g, ea, Health(10 + k, 1))
        h.commit(w)
        if k == 3:
            s.check(h.steps() == 1 and not h.can_redo(), "a new step ends the redo chain")
    s.check(h.steps() == 0 and h.bytes() == 0 and level_of(w) == was and game_of(g) == game_was, "both back where they began: no step")

    # one side at a time, with one key
    h.begin(w, "one side", 9)
    h.ecs.change(g, ea, Health(1, 1))
    h.commit(w)
    h.begin(w, "one side", 9)
    h.log.touch(w, a)
    w.teleport(a, Vec3(1, 0.5, 0, 0), ID)
    h.commit(w)
    h.begin(w, "one side", 9)
    h.ecs.change(g, ea, Health(2, 1))
    h.commit(w)
    s.check(h.steps() == 1 and h.log.steps() == 1 and h.ecs.steps() == 1, "a drag that began on the other side is one step")
    s.check(h.undo(w, g) and level_of(w) == was and game_of(g) == game_was, "undone at once")
    _ = h.redo(w, g)
    h.begin(w, "one side", 9)
    h.ecs.change(g, ea, Health(10, 1))
    h.commit(w)
    s.check(h.steps() == 1 and h.log.steps() == 1 and h.ecs.steps() == 0, "the component is back: a step of the level only")
    _ = h.undo(w, g)

    # the same key on another body, and another key
    for k in range(3):
        h.begin(w, "nudge", 3 if k < 2 else 4)
        h.log.touch(w, a if k == 0 else b)
        w.teleport(a if k == 0 else b, Vec3(Real(5 + k), 0.5, 0, 0), ID)
        h.ecs.change(g, eb, Health(30 + k, 2))
        h.commit(w)
    s.check(h.steps() == 3 and h.ecs.steps() == 3, "another body, another key: steps of their own, on both sides")
    s.check(h.undo(w, g) and g.get[Health](eb).hp == 31 and w.state(b).pos[0] == 6, "the last one undone")
    s.check(h.undo(w, g) and g.get[Health](eb).hp == 30 and w.state(b).pos[0] == 4, "the one before")
    s.check(h.undo(w, g) and level_of(w) == was and game_of(g) == game_was, "and the first")

    # components only, so the level's log has no say
    for k in range(2):
        h.begin(w, "health", 5 + k)
        h.ecs.change(g, eb, Health(40 + k, 2))
        h.commit(w)
    s.check(h.steps() == 2 and h.undo(w, g) and g.get[Health](eb).hp == 40, "another key, components only: two steps")
    s.check(h.undo(w, g) and game_of(g) == game_was and h.steps() == 0, "both undone")


def _in_the_way(mut s: Suite) raises:
    var w = level()
    var g = Game()
    var h = Hist()
    var a = w.add_box(Vec3(0, 0.5, 0, 0), HALF, 1, False)
    var e = g.spawn2(Health(10, 1), Label("a"))
    h.begin(w, "delete")
    h.log.touch(w, a)
    w.remove(a)
    h.ecs.delete(g, e)
    h.commit(w)
    var thief = w.add_box(Vec3(9, 0.5, 0, 0), HALF, 1, False)
    s.check(unpack_body(thief).slot == unpack_body(a).slot and refused(h, w, g), "another body in the slot: neither side is undone")
    w.remove(thief)
    var same = g.spawn()
    s.check(same.id == e.id and refused(h, w, g), "another entity on the id: neither side is undone")
    g.despawn(same)
    s.check(h.undo(w, g) and w.is_alive(a) and g.is_alive(e), "both gone: undone")
    w.remove(a)
    s.check(refused(h, w, g, True), "the body removed outside: neither side is redone")

    # abort
    var b = w.add_box(Vec3(2, 0.5, 0, 0), HALF, 0, True)
    for k in range(2):
        h.begin(w, "move and delete")
        h.log.touch(w, b)
        w.teleport(b, Vec3(5, 0.5, 0, 0), ID)
        h.ecs.delete(g, e)
        if k == 0:
            same = g.spawn()
        else:
            w.remove(b)
            b = w.add_box(Vec3(2, 0.5, 0, 0), HALF, 0, True)  # not named, in the slot of the removed one
        var level_now = bytes_of(w)
        var game_now = game_of(g)
        var stopped = False
        try:
            h.abort(w, g)
        except:
            stopped = True
        s.check(stopped and h.depth() == 1 and bytes_of(w) == level_now and game_of(g) == game_now, "abort refused: both sides stay, the transaction is open")
        if k == 0:
            g.despawn(same)
        else:
            w.remove(b)
        h.abort(w, g)
        s.check(h.depth() == 0 and g.is_alive(e) and g.get[Label](e).text == "a", "abort when it is gone")
    s.check(h.steps() == 0 and h.can_redo(), "the steps are as before")


def _transactions(mut s: Suite) raises:
    var w = level()
    var g = Game()
    var h = Hist()
    var a = w.add_box(Vec3(0, 0.5, 0, 0), HALF, 0, True)
    var e = g.spawn1(Health(1, 0))
    s.check(not h.undo(w, g) and not h.redo(w, g) and h.undo_name() == "" and h.redo_name() == "", "nothing to undo")
    h.begin(w, "nothing")
    h.log.touch(w, a)
    h.ecs.change(g, e, Health(1, 0))
    h.commit(w)
    s.check(h.steps() == 0, "a transaction that changed nothing leaves no step")

    # nested
    h.begin(w, "outer")
    h.ecs.change(g, e, Health(2, 0))
    h.begin(w, "kept")
    h.log.touch(w, a)
    w.teleport(a, Vec3(1, 0.5, 0, 0), ID)
    h.commit(w)
    var mid = level_of(w)
    h.begin(w, "dropped")
    h.log.touch(w, a)
    w.teleport(a, Vec3(2, 0.5, 0, 0), ID)
    h.ecs.change(g, e, Health(3, 3))
    h.abort(w, g)
    s.check(h.depth() == 1 and level_of(w) == mid and g.get[Health](e).hp == 2, "the inner one taken back on both sides")
    var stopped = 0
    try:
        _ = h.undo(w, g)
    except:
        stopped += 1
    try:
        _ = h.redo(w, g)
    except:
        stopped += 1
    s.check(stopped == 2, "no undo and no redo inside a transaction")
    h.commit(w)
    s.check(h.steps() == 1 and h.undo_name() == "outer", "one step")
    s.check(h.undo(w, g) and w.state(a).pos[0] == 0 and g.get[Health](e).hp == 1, "undone")

    # one side of the redo chain goes with the other
    h.begin(w, "game only")
    h.ecs.change(g, e, Health(5, 0))
    h.commit(w)
    s.check(not h.can_redo() and not h.log.can_redo(), "a step of the game ends the level's redo chain too")
    _ = h.undo(w, g)
    h.begin(w, "level only")
    h.log.touch(w, a)
    w.teleport(a, Vec3(1, 0.5, 0, 0), ID)
    h.commit(w)
    s.check(not h.can_redo() and len(h.ecs.future) == 0 and h.steps() == 1, "and the other way round")
    s.check(h.undo(w, g) and w.state(a).pos[0] == 0, "undone")

    # a load inside: the level's part is forgotten
    var blob = w.save()
    h.begin(w, "load")
    h.log.touch(w, a)
    h.ecs.change(g, e, Health(6, 0))
    w.load(blob)
    stopped = 0
    try:
        h.commit(w)
    except:
        stopped = 1
    s.check(stopped == 1 and h.depth() == 0 and h.steps() == 0 and g.get[Health](e).hp == 6, "a load inside: commit says so and leaves no step")
    h.begin(w, "load")
    h.log.touch(w, a)
    h.ecs.change(g, e, Health(7, 0))
    w.load(blob)
    stopped = 0
    try:
        h.abort(w, g)
    except:
        stopped = 1
    s.check(stopped == 1 and h.depth() == 0 and g.get[Health](e).hp == 6, "abort says so, and takes the game's part back")
    h.begin(w, "after the load")
    h.ecs.change(g, e, Health(8, 0))
    h.commit(w)
    s.check(h.steps() == 1, "the history goes on")

    # outside a transaction
    h.ecs.change(g, e, Health(9, 0))
    stopped = 0
    try:
        h.begin(w, "x")
    except:
        stopped += 1
    s.check(stopped == 1 and refused(h, w, g), "an edit recorded outside a transaction is refused at the next call")
    _ = h.ecs.undo(g)
    s.check(h.undo(w, g) and g.get[Health](e).hp == 6, "taken back there, the history goes on")
    h.log.begin(w, "one side only")
    stopped = 0
    try:
        h.begin(w, "x")
    except:
        stopped += 1
    try:
        h.commit(w)
    except:
        stopped += 1
    s.check(stopped == 2, "a transaction opened on one side is refused too")


def _limits(mut s: Suite) raises:
    var w = level()
    var g = Game()
    var h = Hist(3)
    var a = w.add_box(Vec3(0, 0.5, 0, 0), HALF, 0, True)
    var e = g.spawn1(Health(0, 0))
    var ok = True
    for k in range(1, 12):
        h.begin(w, String(k))
        if k % 3 != 0:
            h.log.touch(w, a)
            w.teleport(a, Vec3(Real(k), 0.5, 0, 0), ID)
        if k % 3 != 1:
            h.ecs.change(g, e, Health(k, 0))
        h.commit(w)
        ok = ok and h.steps() == min(k, 3) and h.log.steps() + h.ecs.steps() <= 5
    s.check(ok, "three steps kept, of eleven on the one, the other and both sides")
    s.check(h.undo(w, g) and h.undo(w, g) and h.undo(w, g) and not h.undo(w, g), "three undone")
    s.check(w.state(a).pos[0] == 8 and g.get[Health](e).hp == 8, "that is the state after the eighth")
    s.check(h.redo(w, g) and h.redo(w, g) and h.redo(w, g) and w.state(a).pos[0] == 11 and g.get[Health](e).hp == 11, "and redone")
    h.drop_oldest()
    s.check(h.steps() == 2 and h.undo_name() == "11", "the oldest dropped")
    h.drop_oldest()
    h.drop_oldest()
    h.drop_oldest()
    s.check(h.steps() == 0 and h.bytes() == 0 and h.log.steps() == 0 and h.ecs.steps() == 0, "all dropped: nothing is held")

    h.max_steps = 1000
    for k in range(2):
        h.begin(w, "size")
        h.log.touch(w, a)
        w.teleport(a, Vec3(Real(20 + k), 0.5, 0, 0), ID)
        h.ecs.change(g, e, Health(20 + k, 0))
        h.commit(w)
    h.max_bytes = h.bytes()
    for k in range(20):
        h.begin(w, "size")
        if k % 2 == 0:
            h.log.touch(w, a)
            w.teleport(a, Vec3(Real(k), 0.5, 0, 0), ID)
        else:
            h.ecs.change(g, e, Health(k, 0))
        h.commit(w)
        ok = ok and h.bytes() <= h.max_bytes and h.steps() > 1
    s.check(ok, "the bytes of both sides stay below the limit")
    h.max_bytes = 1
    h.begin(w, "last")
    h.ecs.change(g, e, Health(100, 0))
    h.commit(w)
    s.check(h.steps() == 1 and h.undo(w, g) and g.get[Health](e).hp == 19, "the latest step is always kept")


def _other_backend(mut s: Suite) raises:
    """A backend without observers, and one component."""
    var w = level()
    var g = World[SparseSetBackend[Health]]()
    var h = History[SparseSetBackend[Health], Health]()
    var a = w.add_box(Vec3(0, 0.5, 0, 0), HALF, 0, True)
    var e = g.spawn1(Health(1, 1))
    h.begin(w, "both")
    h.log.touch(w, a)
    w.remove(a)
    h.ecs.delete(g, e)
    h.commit(w)
    s.check(h.undo(w, g) and w.is_alive(a) and g.get[Health](e).armor == 1, "another backend: undone")
    s.check(h.redo(w, g) and not w.is_alive(a) and not g.is_alive(e), "redone")


def pick(mut rng: SplitMix64, g: Game) -> Entity:
    """A live entity, or none in ten tries."""
    for _ in range(10):
        var id = range_i(rng, 0, max(1, len(g.backend.gens)))
        if id < len(g.backend.gens) and g.is_alive(Entity(id, g.backend.gens[id])):
            return Entity(id, g.backend.gens[id])
    return Entity(-1, 0)


def _edit(mut h: Hist, mut w: EmbedWorld, mut g: Game, mut rng: SplitMix64) raises:
    var k = range_i(rng, 0, 9)
    var place = Vec3(Real(range_i(rng, -20, 20)) * 0.5, Real(range_i(rng, 1, 20)) * 0.5, Real(range_i(rng, -20, 20)) * 0.5, 0)
    var i = range_i(rng, 1, len(w.scene.bset) + 1)
    var body = Int64(-1)
    if i < len(w.scene.bset) and not w.scene.bset.is_removed(i):
        body = pack_body(w.scene.bset.id_of(i))
    var e = pick(rng, g)
    if k == 0:
        var b = w.add_box(place, HALF, 1, False)
        h.log.created(w, b)
        h.ecs.spawned(g, g.spawn2(Health(range_i(rng, 1, 50), 0), OfBody(b)))
    elif k == 1 and e.id >= 0:
        var c = g.spawn1(Label("n" + String(range_i(rng, 0, 100))))
        g.set_parent(c, e)
        h.ecs.spawned(g, c)
    elif k == 2 and body >= 0:
        h.log.touch(w, body)
        w.remove(body)
    elif k == 3 and e.id >= 0:
        h.ecs.delete(g, e)
    elif k <= 5 and e.id >= 0:
        h.ecs.change(g, e, Health(range_i(rng, 1, 50), range_i(rng, 0, 3)))
    elif k == 6 and e.id >= 0:
        h.ecs.change(g, e, Label("t" + String(range_i(rng, 0, 100))))
    elif body >= 0:
        h.log.touch(w, body)
        w.teleport(body, place, ID)
        w.scene.set_friction(i, Real(range_i(rng, 1, 9)) * 0.1)


def _random(mut s: Suite) raises:
    var bad = 0
    var first = String()
    var steps = 0
    for seed in range(40):
        var rng = SplitMix64(UInt64(9000 + seed))
        var w = level()
        var g = Game()
        var h = Hist()
        for k in range(3):
            _ = g.spawn2(Health(k, k), OfBody(w.add_box(Vec3(Real(2 * k), 0.5, 0, 0), HALF, 1, False)))
        var seen = List[String]()
        seen.append(level_of(w) + game_of(g))
        for i in range(40):
            h.begin(w, String(i), range_i(rng, 0, 3))
            for _ in range(range_i(rng, 1, 4)):
                _edit(h, w, g, rng)
            if range_i(rng, 0, 3) == 0:
                var mid = level_of(w) + game_of(g)
                h.begin(w, "inner")
                for _ in range(3):
                    _edit(h, w, g, rng)
                h.abort(w, g)
                if level_of(w) + game_of(g) != mid:
                    bad += 1
                    if first == "":
                        first = "abort, seed " + String(seed) + ", edit " + String(i)
            h.commit(w)
            while len(seen) > h.steps():
                _ = seen.pop()
            seen.append(level_of(w) + game_of(g))
            if range_i(rng, 0, 6) == 0 and h.undo(w, g):  # the next edit ends this redo chain
                _ = seen.pop()
            steps += 1
        var at = h.steps()
        for _ in range(3 * at):
            var back = range_i(rng, 0, 5) > 1
            if (back and at == 0) or (not back and at == len(seen) - 1):
                continue
            _ = h.undo(w, g) if back else h.redo(w, g)
            at += -1 if back else 1
            if level_of(w) + game_of(g) != seen[at]:
                bad += 1
                if first == "":
                    first = "seed " + String(seed) + ", to state " + String(at)
    s.check(bad == 0, String(steps) + " random transactions back and forth" + (String() if bad == 0 else " [" + String(bad) + " wrong; " + first + "]"))


def main() raises:
    var s = Suite("undo_history")
    _crate(s)
    _drag(s)
    _in_the_way(s)
    _transactions(s)
    _limits(s)
    _other_backend(s)
    _random(s)
    s.finish()
