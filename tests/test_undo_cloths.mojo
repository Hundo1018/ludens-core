# tier: integration
"""Undo of cloths (ROADMAP 17.97 slice 8), with `UndoLog` and with `SnapshotUndo`.

  at once    random scripts of making and removing cloths, letting go of vertices, setting the wind, removing and dragging the
             bodies that hold them: back and forth without a tick, each state is the recorded one, vertices included.
  later      the same with ticks between and after the edits (`UndoLog`): each cloth has the pins and wind it had.
  far        a cloth put back when its pole is 20 m away hangs there without a whip.
  in the way what happened outside the log is refused and changes nothing.
"""

from embed.cloths import ClothPin, ClothSpec
from embed.undo import EditLog, SnapshotUndo, UndoLog
from embed.world import EmbedWorld, unpack_body
from geometry.quat import Quat
from geometry.vec import Real, Vec3, length
from harness.runner import Suite
from physics.cloth import grid_mesh
from physics.serialize import BinWriter
from scheduler.rng import range_i, SplitMix64

comptime DT = 1.0 / 60.0
comptime G = Vec3(0, -9.81, 0, 0)


def v(x: Real, y: Real, z: Real) -> Vec3:
    return Vec3(x, y, z, 0)


def flag(mut w: EmbedWorld, at: Vec3, pins: List[ClothPin], strength: Real = 0) raises -> Int:
    var m = grid_mesh(4, 4, 1, 1, at)
    var verts = List[Vec3]()
    for i in range(25):
        verts.append(v(m[0][3 * i], m[0][3 * i + 1], m[0][3 * i + 2]))
    return w.add_cloth(verts, m[1], pins, ClothSpec(0.2, drag=0.1, break_force=strength))


def stage(mut w: EmbedWorld) raises -> List[Int64]:
    """Poles, crates below them, and a cloth on each pole, some also on the crate, some weak."""
    var hs = List[Int64]()
    _ = w.add_box(v(0, -0.5, 0), v(30, 0.5, 30), 0, True)
    for i in range(5):
        var x = Real(i) * 2
        hs.append(w.add_box(v(x, 3, 0), v(0.1, 0.1, 0.1), 0, True))
        hs.append(w.add_box(v(x + 1, 2.5, 0), v(0.2, 0.2, 0.2), 1, False))
        var pins: List[ClothPin] = [w.cloth_pin(0, hs[2 * i])]
        if i % 2 == 0:
            pins.append(w.cloth_pin(4, hs[2 * i + 1]))
        _ = flag(w, v(x, 3, 0), pins, 0.3 if i == 3 else Real(0))
    _ = flag(w, v(-4, 4, 0), [ClothPin.point(0), ClothPin.point(20)])
    return hs^


def cloths(w: EmbedWorld, vertices: Bool) raises -> List[UInt8]:
    """The cloths that are there."""
    var out = BinWriter()
    for k in range(len(w.cloths)):
        if not w.cloths[k].alive:
            continue
        out.wi(k)
        var c = w.cloths[k].copy()
        c.settle(w.scene)
        if not vertices:
            for i in range(len(c.cloth.x)):
                c.cloth.x[i] = v(0, 0, 0)
                c.cloth.v[i] = v(0, 0, 0)
            for i in range(len(c.last)):
                c.last[i] = c.made[i]
            for e in range(len(c.cloth.torn)):  # the weak one tears in the ticks between, which is no edit
                c.cloth.torn[e] = False
        c.write(out)
    return out.b.copy()


def edit[L: EditLog](mut w: EmbedWorld, mut log: L, hs: List[Int64], mut rng: SplitMix64) raises:
    var live = List[Int]()
    var there = List[Int]()
    for k in range(len(w.cloths)):
        if w.cloths[k].alive:
            live.append(k)
    for k in range(len(hs)):
        if w.is_alive(hs[k]):
            there.append(k)
    var what = range_i(rng, 0, 6)
    if len(there) == 0 or len(live) == 0:
        raise Error("nothing left")
    var h = hs[there[range_i(rng, 0, len(there))]]
    var c = live[range_i(rng, 0, len(live))]
    if what == 0:
        log.created_cloth(w, flag(w, w.scene.bset.bodies[unpack_body(h).index()].pos, [w.cloth_pin(range_i(rng, 0, 25), h)]))
    elif what == 1:
        log.touch_cloth(w, c)
        w.remove_cloth(c)
    elif what == 2:
        var now = w.cloths[c].copy()
        now.settle(w.scene)
        if len(now.pins) == 0:
            raise Error("nothing left")
        log.touch_cloth(w, c)
        w.release_cloth(c, now.pins[range_i(rng, 0, len(now.pins))].vertex)
    elif what == 3:
        log.touch(w, h)
        w.remove(h)
    elif what == 4:
        log.touch_cloth(w, c)
        w.set_cloth_wind(c, v(Real(range_i(rng, 1, 9)), 0, 0))
    else:
        log.touch(w, h)
        w.teleport(h, w.scene.bset.bodies[unpack_body(h).index()].pos + v(Real(range_i(rng, -5, 5)) * 0.1, 0.1, 0.2), Quat.identity())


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
        var hs = stage(w)
        for _ in range(20):
            w.physics_tick()
        var log = make()
        var rng = SplitMix64(UInt64(seed + 1))
        var before = List[List[UInt8]]()
        var after = List[List[UInt8]]()
        for _ in range(12):
            var was = cloths(w, ticks == 0)
            var n = log.steps()
            log.begin(w, "edit")
            try:
                edit(w, log, hs, rng)
            except e:
                log.abort(w)
                if "nothing left" not in String(e):
                    print("  ", String(e))
                    errors += 1
                continue
            log.commit(w)
            if log.steps() == n + 1:
                before.append(was^)
                after.append(cloths(w, ticks == 0))
                steps += 1
            for _ in range(ticks):
                w.physics_tick()
        for _ in range(2):
            for k in reversed(range(len(before))):
                wrong += Int(not log.undo(w) or cloths(w, ticks == 0) != before[k])
                for _ in range(ticks):
                    w.physics_tick()
            for k in range(len(after)):
                wrong += Int(not log.redo(w) or cloths(w, ticks == 0) != after[k])
                for _ in range(ticks):
                    w.physics_tick()
        if w.error != "":
            print("  ", w.error)
            errors += 1
    print("  ", name, "edits", steps, " wrong", wrong)
    s.check(steps > 300 and wrong == 0 and errors == 0, name + ": every state on the way back and forth is the recorded one")


def refuses(mut log: UndoLog, mut w: EmbedWorld, undo: Bool) -> Bool:
    var h = w.hash()
    try:
        _ = log.undo(w) if undo else log.redo(w)
    except:
        return w.hash() == h
    return False


def main() raises:
    var s = Suite("undo_cloths")
    scripts[new_log](0, s, "UndoLog, at once")
    scripts[new_snapshots](0, s, "SnapshotUndo, at once")
    scripts[new_log](5, s, "UndoLog, later")

    # ---- far ---------------------------------------------------------------------------------------------
    var w = EmbedWorld(DT, G)
    var hs = stage(w)
    var log = UndoLog()
    for _ in range(30):
        w.physics_tick()
    log.begin(w, "remove")
    log.touch_cloth(w, 1)
    w.remove_cloth(1)
    log.commit(w)
    w.teleport(hs[2], v(20, 5, 5), Quat.identity())
    w.physics_tick()
    _ = log.undo(w)
    var top = Real(0)
    for _ in range(60):
        w.physics_tick()
        for u in w.cloths[1].cloth.v:
            top = max(top, length(u))
    print("  fastest vertex after the undo", top, "m/s")
    s.check(length(w.cloth_points(1)[0] - v(20, 5, 5)) < 1 and top < 12, "a cloth put back far from where it was hangs there")

    # ---- a drag of a pole is one step, and no cloth in it --------------------------------------------------
    w = EmbedWorld(DT, G)
    hs = stage(w)
    log = UndoLog()
    for k in range(5):
        log.begin(w, "drag", 7)
        log.touch(w, hs[0])
        w.teleport(hs[0], v(0, 3 + Real(k) * 0.05, 0), Quat.identity())
        log.commit(w)
    s.check(log.steps() == 1, "dragging a pole with a cloth stays one step")

    # ---- in the way -----------------------------------------------------------------------------------------
    w = EmbedWorld(DT, G)
    hs = stage(w)
    log = UndoLog()
    log.begin(w, "box")
    var h = w.add_box(v(0, 1, 5), v(0.2, 0.2, 0.2), 1, False)
    log.created(w, h)
    log.commit(w)
    var c = flag(w, v(0, 1, 5), [w.cloth_pin(0, h)])
    var n = Int(refuses(log, w, True))
    w.remove_cloth(c)
    _ = log.undo(w)
    log.begin(w, "wind")
    log.touch_cloth(w, 5)
    w.set_cloth_wind(5, v(1, 0, 0))
    log.commit(w)
    w.remove_cloth(5)
    n += Int(refuses(log, w, True))
    log = UndoLog()
    log.begin(w, "drop")
    log.touch_cloth(w, 1)
    w.remove_cloth(1)
    log.commit(w)
    w.remove(hs[2])
    n += Int(refuses(log, w, True))
    s.eqi(n, 3, "a cloth or body changed outside the log is refused, with nothing changed")

    n = 0
    log.begin(w, "names")
    for k in [1, 99]:
        try:
            log.touch_cloth(w, k)
        except:
            n += 1
    log.touch_cloth(w, 0)
    try:
        log.created_cloth(w, 0)
    except:
        n += 1
    log.commit(w)
    s.eqi(n, 3, "names of cloths that are not there, or not new, are refused")
    s.finish()
