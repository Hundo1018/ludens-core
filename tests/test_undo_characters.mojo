# tier: integration
"""Undo of characters (ROADMAP 17.97 slice 9), with `UndoLog` and with `SnapshotUndo`.

  at once    random scripts of making and removing characters, dragging, crouching, riding and getting off, giving input and
             removing what they ride: back and forth without a tick, each state is the recorded one, to the bit.
  later      the same with ticks between and after the edits (`UndoLog`): each character has the spec, seat and input it had.
  drag       dragging a character is one step, and undoing it brings it back at rest.
  in the way what happened outside the log is refused and changes nothing.
"""

from embed.characters import CharacterSpec
from embed.undo import EditLog, SnapshotUndo, UndoLog
from embed.world import EmbedWorld, pack_body, unpack_body
from geometry.quat import Quat
from geometry.vec import Real, Vec3, length
from harness.runner import Suite
from physics.serialize import BinWriter
from scheduler.rng import range_i, SplitMix64

comptime DT = 1.0 / 60.0
comptime G = Vec3(0, -9.81, 0, 0)


def v(x: Real, y: Real, z: Real) -> Vec3:
    return Vec3(x, y, z, 0)


def stage(mut w: EmbedWorld) raises -> List[Int64]:
    var hs = List[Int64]()
    _ = w.add_box(v(0, -0.5, 0), v(30, 0.5, 30), 0, True)
    for i in range(4):
        hs.append(w.add_box(v(Real(i) * 3, 0.5, 4), v(0.5, 0.4, 0.8), 20, False))
        hs.append(w.add_character(v(Real(i) * 3, 0.95, 0)))
    return hs^


def people(w: EmbedWorld, all: Bool) raises -> List[UInt8]:
    """The characters that are there."""
    var out = BinWriter()
    for c in w.characters:
        if not w.scene.bset.is_valid(c.id):
            continue
        if all:
            c.write(w.scene, out)
            var b = w.scene.bset.bodies[c.id.index()].copy()
            out.wv(b.position())
            out.wv(b.linear_velocity())
            out.wv(w.scene.colliders.half[c.id.index()])
            out.wi(Int(w.scene.colliders.mask[c.id.index()]))
            continue
        out.wi(c.id.slot)
        out.wi(Int(c.id.gen))
        for n in c.spec().numbers():
            out.wf(n)
        out.wi(c.seat.slot if w.scene.bset.is_valid(c.seat) else -1)
        out.wv(c.wish)
        out.wf(w.scene.colliders.half[c.id.index()][1])
    return out.b.copy()


def edit[L: EditLog](mut w: EmbedWorld, mut log: L, mut rng: SplitMix64) raises:
    var here = List[Int64]()
    for c in w.characters:
        if w.scene.bset.is_valid(c.id):
            here.append(pack_body(c.id))
    var cars = List[Int64]()
    for i in range(1, len(w.scene.bset)):
        var h = pack_body(w.scene.bset.id_of(i))
        if w.is_alive(h) and w.find_character(h) < 0:
            cars.append(h)
    if len(here) == 0 or len(cars) == 0:
        raise Error("nothing left")
    var h = here[range_i(rng, 0, len(here))]
    var car = cars[range_i(rng, 0, len(cars))]
    var k = w.find_character(h)
    var what = range_i(rng, 0, 8)
    if what == 0:
        var sp = CharacterSpec()
        sp.move.max_jumps = 1 + range_i(rng, 0, 3)
        log.created(w, w.add_character(v(Real(range_i(rng, -9, 9)), 1.5, -3), sp))
        return
    if what == 1:
        log.touch(w, h)
        w.remove(h)
        return
    if what == 2:
        log.touch(w, car)
        w.remove(car)
        return
    log.touch(w, h)
    if what == 3:
        w.teleport(h, w.state(h).pos + v(Real(range_i(rng, -5, 5)) * 0.1, 0.1, 0.2), Quat.identity())
    elif what == 4 or what == 5:
        if w.characters[k].rides() and w.scene.bset.is_valid(w.characters[k].seat):
            w.get_off(h, v(0, 2, 0))
        elif not w.characters[k].rides():
            w.ride(h, car, v(0, 1.4, 0))
        else:
            raise Error("nothing left")
    elif what == 6 and not w.characters[k].rides():
        _ = w.crouch(h, 0.2 + 0.1 * Real(range_i(rng, 0, 5)))
    else:
        w.set_character_input(h, v(Real(range_i(rng, 1, 4)), 0, 0), False)


def new_log() -> UndoLog:
    return UndoLog()


def new_snapshots() -> SnapshotUndo:
    return SnapshotUndo()


def scripts[L: EditLog, //, make: def() thin -> L](ticks: Int, mut s: Suite, name: String) raises:
    var wrong = 0
    var steps = 0
    var errors = 0
    for seed in range(40):
        var w = EmbedWorld(DT, G)
        _ = stage(w)
        for _ in range(20):
            w.physics_tick()
        var log = make()
        var rng = SplitMix64(UInt64(seed + 1))
        var before = List[List[UInt8]]()
        var after = List[List[UInt8]]()
        for _ in range(14):
            var was = people(w, ticks == 0)
            var n = log.steps()
            log.begin(w, "edit")
            try:
                edit(w, log, rng)
            except e:
                log.abort(w)
                if "nothing left" not in String(e):
                    print("  ", String(e))
                    errors += 1
                continue
            log.commit(w)
            if log.steps() == n + 1:
                before.append(was^)
                after.append(people(w, ticks == 0))
                steps += 1
            for _ in range(ticks):
                w.physics_tick()
        for _ in range(2):
            for k in reversed(range(len(before))):
                wrong += Int(not log.undo(w) or people(w, ticks == 0) != before[k])
                for _ in range(ticks):
                    w.physics_tick()
            for k in range(len(after)):
                wrong += Int(not log.redo(w) or people(w, ticks == 0) != after[k])
                for _ in range(ticks):
                    w.physics_tick()
        if w.error != "":
            print("  ", w.error)
            errors += 1
    print("  ", name, "edits", steps, " wrong", wrong)
    s.check(steps > 300 and wrong == 0 and errors == 0, name + ": every state on the way back and forth is the recorded one")


def main() raises:
    var s = Suite("undo_characters")
    scripts[new_log](0, s, "UndoLog, at once")
    scripts[new_snapshots](0, s, "SnapshotUndo, at once")
    scripts[new_log](5, s, "UndoLog, later")

    var w = EmbedWorld(DT, G)
    var hs = stage(w)
    var log = UndoLog()
    for _ in range(30):
        w.physics_tick()
    var from_ = w.state(hs[1]).pos
    for k in range(5):
        log.begin(w, "drag", 7)
        log.touch(w, hs[1])
        w.teleport(hs[1], v(-3 - Real(k), 3, 0), Quat.identity())
        log.commit(w)
    s.check(log.steps() == 1, "dragging a character is one step")
    for _ in range(20):
        w.physics_tick()
    _ = log.undo(w)
    var top = Real(0)
    for _ in range(60):
        w.physics_tick()
        top = max(top, length(w.characters[0].mover.cc.velocity))
    s.check(length(w.state(hs[1]).pos - from_) < 0.02 and top < 1, "undone after 20 ticks it stands where it was")

    log = UndoLog()
    log.begin(w, "input")
    log.touch(w, hs[1])
    w.set_character_input(hs[1], v(1, 0, 0), False)
    log.commit(w)
    w.remove(hs[1])
    var h0 = w.hash()
    var refused = False
    try:
        _ = log.undo(w)
    except:
        refused = w.hash() == h0
    s.check(refused, "a character removed outside the log is refused, with nothing changed")
    s.finish()
