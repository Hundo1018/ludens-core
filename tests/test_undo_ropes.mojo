# tier: integration
"""Undo of ropes (ROADMAP 17.97 slice 7), with `UndoLog` and with `SnapshotUndo`.

  at once    random scripts of making, cutting and removing ropes, removing their bodies and joints, dragging a body:
             back and forth without a tick, each state is the recorded one, particles included.
  later      the same with ticks between and after the edits (`UndoLog`): each rope has the ends, cuts and joint it had, every
             joint of a rope belongs to a rope. A rope put back far from where its beam is now does not whip.
  in the way what happened outside the log is refused and changes nothing.
"""

from embed.ropes import RopeEnd, RopeSpec, WorldRope
from embed.undo import EditLog, SnapshotUndo, UndoLog
from embed.world import EmbedWorld, unpack_body
from geometry.quat import Quat
from geometry.vec import Real, Vec3, length
from harness.runner import Suite
from physics.joints6 import JointKind
from physics.serialize import BinWriter
from scheduler.rng import range_i, SplitMix64

comptime DT = 1.0 / 60.0
comptime G = Vec3(0, -9.81, 0, 0)


def v(x: Real, y: Real, z: Real) -> Vec3:
    return Vec3(x, y, z, 0)


def stage(mut w: EmbedWorld) raises -> List[Int64]:
    """Beams with crates under them, each on a rope; one crate also tied to the next."""
    var hs = List[Int64]()
    _ = w.add_box(v(0, -0.5, 0), v(30, 0.5, 30), 0, True)
    for i in range(5):
        var x = Real(i) * 2
        hs.append(w.add_box(v(x, 5, 0), v(0.3, 0.1, 0.3), 0, True))
        hs.append(w.add_box(v(x + 0.6, 3.5, 0), v(0.2, 0.2, 0.2), 1, False))
        _ = w.add_rope(w.rope_end(hs[2 * i], v(0, -0.1, 0)), w.rope_end(hs[2 * i + 1], v(0, 0.2, 0)), RopeSpec(1.8, 9, 0.2))
    _ = w.add_rope(w.rope_end(hs[1], v(0, 0, 0)), w.rope_end(hs[3], v(0, 0, 0)), RopeSpec(3, 12, 0.2, 0.03))
    _ = w.add_rope(RopeEnd.point(v(-3, 4, 0)), RopeEnd.free(v(-3, 2, 0)), RopeSpec(2, 8, 0.2))
    return hs^


def ropes(w: EmbedWorld, particles: Bool) -> List[UInt8]:
    """The ropes that are there."""
    var out = BinWriter()
    for k in range(len(w.ropes)):
        if not w.ropes[k].alive:
            continue
        out.wi(k)
        var r = w.ropes[k].copy()
        r.settle(w.scene)
        if not particles:
            for i in range(len(r.rope.x)):
                r.rope.x[i] = v(0, 0, 0)
                r.rope.v[i] = v(0, 0, 0)
        for e in range(2):
            if r.ends[e].id.slot < 0:
                r.ends[e].at = v(0, 0, 0)  # where a free end began
                r.rope.end_local[e] = v(0, 0, 0)
        r.write(out)
    return out.b.copy()


def pick(xs: List[Int], mut rng: SplitMix64) raises -> Int:
    if len(xs) == 0:
        raise Error("nothing left")
    return xs[range_i(rng, 0, len(xs))]


def edit[L: EditLog](mut w: EmbedWorld, mut log: L, hs: List[Int64], mut rng: SplitMix64) raises:
    var live = List[Int]()
    var tied = List[Int]()
    var there = List[Int]()
    for k in range(len(w.ropes)):
        if w.ropes[k].alive:
            live.append(k)
            var r = w.ropes[k].copy()
            r.settle(w.scene)
            if r.joint >= 0:
                tied.append(r.joint)
    for k in range(len(hs)):
        if w.is_alive(hs[k]):
            there.append(k)
    var what = range_i(rng, 0, 6)
    if what == 0:
        var a = hs[pick(there, rng)]
        var to = hs[pick(there, rng)]
        var b = w.rope_end(to, v(0.1, 0, 0))
        var apart = length(w.scene.bset.bodies[unpack_body(a).index()].pos - w.scene.bset.bodies[unpack_body(to).index()].pos)
        if apart > 1.9 or range_i(rng, 0, 3) == 0:
            b = RopeEnd.free(v(1, 1, 1))
        log.created_rope(w, w.add_rope(w.rope_end(a, v(0, 0, 0)), b, RopeSpec(2, 7, 0.1)))
    elif what == 1:
        var r = pick(live, rng)
        log.touch_rope(w, r)
        w.cut_rope(r, range_i(rng, 0, 7))
    elif what == 2:
        var r = pick(live, rng)
        log.touch_rope(w, r)
        w.remove_rope(r)
    elif what == 3:
        var h = hs[pick(there, rng)]
        log.touch(w, h)
        for j in range(len(w.scene.joints)):
            ref x = w.scene.joints[j]
            if x.kind != JointKind.broken and (x.a == unpack_body(h).index() or x.b == unpack_body(h).index()):
                w.remove_joint(j)
        w.remove(h)
    elif what == 4:
        var j = pick(tied, rng)
        log.touch_joint(w, j)
        w.remove_joint(j)
    else:
        var h = hs[pick(there, rng)]
        log.touch(w, h)
        w.teleport(h, w.scene.bset.bodies[unpack_body(h).index()].pos + v(Real(range_i(rng, -5, 5)) * 0.1, 0.1, 0.2), Quat.identity())


def owned(w: EmbedWorld) -> Bool:
    """Every rope joint is the joint of one rope, and every rope's joint is there."""
    var n = List[Int](length=len(w.scene.joints), fill=0)
    for x in w.ropes:
        var r = x.copy()
        r.settle(w.scene)
        if r.alive and r.joint >= 0:
            n[r.joint] += 1
    for j in range(len(n)):
        if n[j] != Int(w.scene.joints[j].kind == JointKind.rope):
            return False
    return True


def new_log() -> UndoLog:
    return UndoLog()


def new_snapshots() -> SnapshotUndo:
    return SnapshotUndo()


def scripts[L: EditLog, //, make: def() thin -> L](ticks: Int, mut s: Suite, name: String) raises:
    var wrong = 0
    var steps = 0
    var orphans = 0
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
            var was = ropes(w, ticks == 0)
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
                after.append(ropes(w, ticks == 0))
                steps += 1
            for _ in range(ticks):
                w.physics_tick()
        for _ in range(2):
            for k in reversed(range(len(before))):
                wrong += Int(not log.undo(w) or ropes(w, ticks == 0) != before[k])
                orphans += Int(not owned(w))
                for _ in range(ticks):
                    w.physics_tick()
            for k in range(len(after)):
                wrong += Int(not log.redo(w) or ropes(w, ticks == 0) != after[k])
                orphans += Int(not owned(w))
                for _ in range(ticks):
                    w.physics_tick()
        if w.error != "":
            print("  ", w.error)
            errors += 1
    print("  ", name, "edits", steps, " wrong", wrong, " joints without a rope", orphans)
    s.check(steps > 300 and wrong == 0 and errors == 0, name + ": every state on the way back and forth is the recorded one")
    s.eqi(orphans, 0, name + ": every rope joint has its rope")


def refuses(mut log: UndoLog, mut w: EmbedWorld, undo: Bool) -> Bool:
    var h = w.hash()
    try:
        _ = log.undo(w) if undo else log.redo(w)
    except:
        return w.hash() == h
    return False


def main() raises:
    var s = Suite("undo_ropes")
    scripts[new_log](0, s, "UndoLog, at once")
    scripts[new_snapshots](0, s, "SnapshotUndo, at once")
    scripts[new_log](5, s, "UndoLog, later")

    # ---- a rope whose crate was carried 20 m away since: laid anew, not dragged over ------------------
    var w = EmbedWorld(DT, G)
    var hs = stage(w)
    var log = UndoLog()
    log.begin(w, "cut")
    log.touch_rope(w, 4)
    w.cut_rope(4, 4)
    log.commit(w)
    w.teleport(hs[8], v(20, 5, 5), Quat.identity())
    w.teleport(hs[9], v(20.5, 4, 5), Quat.identity())
    w.physics_tick()
    _ = log.undo(w)
    var top = Real(0)
    for _ in range(60):
        w.physics_tick()
        for u in w.ropes[4].rope.v:
            top = max(top, length(u))
    print("  fastest particle after the undo", top, "m/s")
    s.check(not w.rope_is_cut(4) and top < 12, "a rope put back far from where it was cut hangs there")

    # ---- a drag of a body on a rope is one step, and no rope in it ---------------------------------------
    w = EmbedWorld(DT, G)
    hs = stage(w)
    log = UndoLog()
    for k in range(5):
        log.begin(w, "drag", 7)
        log.touch(w, hs[1])
        w.teleport(hs[1], v(0.5, 3.5 - Real(k) * 0.05, 0), Quat.identity())
        log.commit(w)
    s.check(log.steps() == 1, "dragging a crate on a rope stays one step")

    # ---- in the way ------------------------------------------------------------------
    w = EmbedWorld(DT, G)
    hs = stage(w)
    log = UndoLog()
    log.begin(w, "box")
    var h = w.add_box(v(0, 1, 5), v(0.2, 0.2, 0.2), 1, False)
    log.created(w, h)
    log.commit(w)
    var r = w.add_rope(w.rope_end(h, v(0, 0, 0)), RopeEnd.free(v(0, 2, 5)), RopeSpec(1, 4, 0.1))
    var n = Int(refuses(log, w, True))
    w.remove_rope(r)
    _ = log.undo(w)
    log.begin(w, "cut")
    log.touch_rope(w, 5)
    w.cut_rope(5, 2)
    log.commit(w)
    w.remove_rope(5)
    n += Int(refuses(log, w, True))
    log = UndoLog()
    log.begin(w, "drop")
    log.touch_rope(w, 1)
    w.remove_rope(1)
    log.commit(w)
    w.remove(hs[3])
    n += Int(refuses(log, w, True))
    s.eqi(n, 3, "a rope or body changed outside the log is refused, with nothing changed")

    n = 0
    log.begin(w, "names")
    try:
        log.touch_rope(w, 1)
    except:
        n += 1
    try:
        log.touch_rope(w, 99)
    except:
        n += 1
    log.touch_rope(w, 0)
    try:
        log.created_rope(w, 0)
    except:
        n += 1
    log.commit(w)
    s.eqi(n, 3, "names of ropes that are not there, or not new, are refused")
    s.finish()
