# tier: integration
"""Undo of terrain edits (ROADMAP 17.43): a step keeps the old and new heights of the 16 x 16 blocks an edit reached.

  places    digs in the middle, across blocks, at the border, past it, over the whole field: undone, redone, undone, the
            world's save is each time the recorded one.
  size      a small dig on a 1024 x 1024 field costs at most four blocks, not the field.
  strokes   overlapping dabs in one transaction; dabs with one merge key on two fields are one step; a dig filled up again
            leaves none.
  whole     `touch` keeps the whole field, so a dig after it needs no name of its own; dug, then deleted; made and dug.
  bodies    a crate asleep on the ground: exact in the same tick, woken when time has passed.
  outside   digs the log was not told of stay, also in the same block; another field under the handle is refused.
  nested    an inner dig taken back leaves the outer one.
  random    120 random digs, undos and redos against a list of snapshots.
"""

from embed.undo import UndoLog
from embed.world import EmbedWorld, pack_body, unpack_body
from geometry.vec import Real, Vec3
from harness.runner import Suite
from physics.rigid6 import Inertia3, QuatBody6

comptime DT = 1.0 / 60.0
comptime O = Vec3(0, 0, 0, 0)
comptime ONE = Vec3(0.5, 0.5, 0.5, 0)


def hills(nx: Int, nz: Int) -> List[Real]:
    var h = List[Real](capacity=nx * nz)
    for iz in range(nz):
        for ix in range(nx):
            h.append(Real((ix * 7 + iz * 13) % 11) * 0.05)
    return h^


def add_ground(mut w: EmbedWorld, heights: List[Real], nx: Int, nz: Int, cell: Real, x: Real, z: Real) raises -> Int64:
    return pack_body(w.scene.add_heightfield(QuatBody6.at_rest(O, Inertia3.box(1, 1, 1, 1)), heights, nx, nz, cell, x, z))


def world(nx: Int, nz: Int) raises -> Tuple[EmbedWorld, Int64]:
    """A field of nx x nz corners, one metre apart, from the origin on."""
    var w = EmbedWorld(DT, Vec3(0, -9.81, 0, 0))
    var h = add_ground(w, hills(nx, nz), nx, nz, 1, 0, 0)
    return (w^, h)


def bytes_of(mut w: EmbedWorld) raises -> List[UInt8]:
    """The save without what an undo cannot give back: how often each slot was used, and the impulses of the last step."""
    w.scene.bset.gen_hwm = w.scene.bset.generation.copy()
    w.scene.cache.clear()
    return w.save()


def dig(mut log: UndoLog, mut w: EmbedWorld, h: Int64, x: Real, z: Real, r: Real, by: Real) raises:
    log.touch_terrain(w, h, x, z, r)
    _ = w.scene.deform_heightfield(unpack_body(h), x, z, r, by)


def back_and_forth(mut log: UndoLog, mut w: EmbedWorld, before: List[UInt8], after: List[UInt8]) raises -> Bool:
    """Undo, redo and undo the latest step; the world is each time the one recorded there."""
    var good = log.undo(w) and bytes_of(w) == before
    good = log.redo(w) and bytes_of(w) == after and good
    return log.undo(w) and bytes_of(w) == before and good


def boxes_fit(w: EmbedWorld, h: Int64) -> Bool:
    """The field's bounds in the scene are those of its heights."""
    ref cs = w.scene.colliders
    var i = unpack_body(h).index()
    var bb = cs.fields[cs.mesh_id[i]].bounds()
    var half = bb.half_extents()
    ref have = cs.world_aabb[i]
    for a in range(3):
        if have.min[a] != bb.min[a] or have.max[a] != bb.max[a] or cs.half[i][a] != half[a]:
            return False
    return True


def test_places(mut s: Suite) raises:
    # 37 x 21 corners: the last block of a row has 5, the last row of blocks 5
    var at: List[Vec3] = [
        Vec3(8, 0, 8, 2), Vec3(16, 0, 16, 3), Vec3(36, 0, 20, 2), Vec3(-1, 0, -1, 3), Vec3(18, 0, 10, 12),
        Vec3(18, 0, 10, 100), Vec3(15.4, 0, 3, 0.7), Vec3(38, 0, 5, 3),
    ]
    var good = True
    var fit = True
    for p in at:
        var pair = world(37, 21)
        ref w = pair[0]
        var before = bytes_of(w)
        var log = UndoLog()
        log.begin(w, "dig")
        dig(log, w, pair[1], p[0], p[2], p[3], -1.5)
        log.commit(w)
        var after = bytes_of(w)
        good = good and before != after and log.steps() == 1 and back_and_forth(log, w, before, after)
        fit = fit and boxes_fit(w, pair[1])
        _ = log.redo(w)
        fit = fit and boxes_fit(w, pair[1])
    s.check(good, "eight digs from a corner to the whole field: undone, redone, undone")
    s.check(fit, "and the field's bounds follow")

    var pair = world(37, 21)
    ref w = pair[0]
    var box = w.add_box(Vec3(3, 5, 3, 0), ONE, 1, False)
    var log = UndoLog()
    log.begin(w, "miss")
    dig(log, w, pair[1], 500, 500, 2, -1)
    dig(log, w, pair[1], 5, 5, 0, -1)
    dig(log, w, pair[1], 5, 5, -3, -1)
    log.touch_terrain(w, pair[1], 5, 5, 4)
    log.commit(w)
    s.eqi(log.steps(), 0, "digs past the field, of no size, or named and not done: no step")
    var refused = 0
    for k in range(3):
        try:
            if k == 0:
                log.touch_terrain(w, pair[1], 5, 5, 1)
            else:
                log.begin(w, "wrong")
                log.touch_terrain(w, box if k == 1 else Int64(77), 5, 5, 1)
        except:
            refused += 1
    log.abort(w)
    log.abort(w)
    s.eqi(refused, 3, "refused outside a transaction, on a box and on no body")


def test_size(mut s: Suite) raises:
    var flat = List[Real](length=1024 * 1024, fill=0)
    var w = EmbedWorld(DT, Vec3(0, -9.81, 0, 0))
    var h = add_ground(w, flat, 1024, 1024, 1, 0, 0)
    var log = UndoLog()
    log.begin(w, "dig")
    dig(log, w, h, 512, 512, 5, -2)
    log.commit(w)
    print("  one small dig on 1024 x 1024 corners:", log.bytes(), "bytes")
    s.check(log.bytes() > 4 * 2048 and log.bytes() < 4 * 2048 + 1500, "four blocks, before and after, and little else")
    s.check(log.undo(w), "undone")
    ref f = w.scene.colliders.fields[0]
    var clean = True
    for y in f.h:
        clean = clean and y == 0
    s.check(clean, "the ground is flat again")


def test_strokes(mut s: Suite) raises:
    var pair = world(48, 48)
    ref w = pair[0]
    var h = pair[1]
    var east = add_ground(w, hills(48, 48), 48, 48, 1, 47, 0)
    var before = bytes_of(w)
    var log = UndoLog()
    log.begin(w, "three dabs")
    dig(log, w, h, 14, 14, 3, -1)
    dig(log, w, h, 17, 14, 3, -1)
    dig(log, w, h, 40, 30, 5, 2)
    log.commit(w)
    var after = bytes_of(w)
    s.check(log.steps() == 1 and back_and_forth(log, w, before, after), "overlapping dabs in one transaction")

    for i in range(12):
        log.begin(w, "stroke", 7)
        var x = Real(36 + 2 * i)
        dig(log, w, h, x, 20, 3, -0.5)
        dig(log, w, east, x, 20, 3, -0.5)
        log.commit(w)
    after = bytes_of(w)
    s.eqi(log.steps(), 1, "a stroke of twelve dabs across two fields is one step")
    s.check(back_and_forth(log, w, before, after), "...undone, redone, undone")

    # a stroke with a dig of the game between its dabs, in the same block: what each side did is told apart
    log.begin(w, "stroke", 8)
    dig(log, w, h, 4, 4, 2, -1)
    log.commit(w)
    _ = w.scene.deform_heightfield(unpack_body(h), 11, 11, 2, 1)
    log.begin(w, "stroke", 8)
    dig(log, w, h, 5, 4, 2, -1)
    log.commit(w)
    after = bytes_of(w)
    var other = EmbedWorld(DT, Vec3(0, -9.81, 0, 0))
    other.load(before)
    _ = other.scene.deform_heightfield(unpack_body(h), 11, 11, 2, 1)
    s.check(log.steps() == 1 and back_and_forth(log, w, bytes_of(other), after), "a dig of the game between two dabs stays")

    w.load(before)
    ref f = w.scene.colliders.fields[0]
    for i in range(len(f.h)):
        f.h[i] = 0  # so that adding and taking away is exact
    log = UndoLog()
    for by in [-1, 1]:
        log.begin(w, "stroke", 9)
        dig(log, w, h, 20, 20, 5, Real(by))
        log.commit(w)
    s.eqi(log.steps(), 0, "dug and filled up again: no step")


def test_whole(mut s: Suite) raises:
    var pair = world(40, 40)
    ref w = pair[0]
    var h = pair[1]
    var before = bytes_of(w)
    var log = UndoLog()
    log.begin(w, "touched")
    log.touch(w, h)
    _ = w.scene.deform_heightfield(unpack_body(h), 9, 30, 6, -1)
    log.commit(w)
    var after = bytes_of(w)
    s.check(back_and_forth(log, w, before, after), "a dig after `touch`")

    log.begin(w, "dug, named, dug again")
    dig(log, w, h, 9, 9, 4, -1)
    log.touch(w, h)
    dig(log, w, h, 11, 9, 4, -1)
    _ = w.scene.deform_heightfield(unpack_body(h), 30, 30, 3, 1)
    log.commit(w)
    after = bytes_of(w)
    s.check(back_and_forth(log, w, before, after), "`touch` after a dig keeps the heights from before the dig")

    log.begin(w, "dug, then deleted")
    dig(log, w, h, 9, 9, 4, -1)
    log.touch(w, h)
    w.remove(h)
    log.commit(w)
    s.check(log.undo(w) and w.is_alive(h) and bytes_of(w) == before, "dug and deleted in one transaction: back as it was")
    s.check(log.redo(w) and not w.is_alive(h) and log.undo(w) and bytes_of(w) == before, "...again")
    s.check(boxes_fit(w, h), "...with its bounds")

    log.begin(w, "made and dug")
    var made = add_ground(w, hills(20, 20), 20, 20, 1, 100, 0)
    log.created(w, made)
    dig(log, w, made, 105, 5, 3, -1)
    log.begin(w, "inner")
    dig(log, w, made, 110, 5, 3, -1)
    log.commit(w)
    log.commit(w)
    after = bytes_of(w)
    s.check(log.undo(w) and not w.is_alive(made), "a field made and dug in one transaction goes")
    s.check(log.redo(w) and w.is_alive(made), "and comes back dug")
    ref cs = w.scene.colliders
    ref f = cs.fields[cs.mesh_id[unpack_body(made).index()]]
    s.check(f.height_at(5, 5) < -0.5 and f.height_at(10, 5) < -0.5, "in both places")

    # the save is loaded in between: the tables of the scene are new, the handles are the same
    pair = world(40, 40)
    log = UndoLog()
    log.begin(w, "dig")
    dig(log, pair[0], pair[1], 9, 9, 4, -1)
    log.commit(pair[0])
    after = bytes_of(pair[0])
    pair[0].load(after)
    s.check(back_and_forth(log, pair[0], before, after), "after a save and a load")


def test_bodies(mut s: Suite) raises:
    var flat = List[Real](length=40 * 40, fill=0)
    var w = EmbedWorld(DT, Vec3(0, -9.81, 0, 0))
    var h = add_ground(w, flat, 40, 40, 1, 0, 0)
    var crate = w.add_box(Vec3(20.5, 0.5, 20.3, 0), ONE, 1, False)
    var far = w.add_box(Vec3(5.5, 0.5, 5.3, 0), ONE, 1, False)
    # a pole on its side: only its long half extent reaches the edited blocks
    var pole = w.add_box(Vec3(30.2, 0.1, 20.3, 0), Vec3(4, 0.1, 0.1, 0), 1, False)
    for _ in range(200):
        w.physics_tick()
    var asleep = True
    for b in [crate, far, pole]:
        asleep = asleep and w.scene.bset.sleeping[unpack_body(b).index()]
    s.check(asleep, "three bodies asleep on the ground")
    var before = bytes_of(w)
    var log = UndoLog()
    log.begin(w, "dig")
    dig(log, w, h, 20, 20, 3, -2)
    log.commit(w)
    s.check(not w.scene.bset.sleeping[unpack_body(crate).index()], "a dig under a crate wakes it")
    var after = bytes_of(w)
    s.check(back_and_forth(log, w, before, after), "in the same tick: undone, redone, undone, asleep as before")
    _ = log.redo(w)
    for _ in range(300):
        w.physics_tick()
    var y = w.scene.bset.bodies[unpack_body(crate).index()].pos[1]
    s.check(y < 0 and w.scene.bset.sleeping[unpack_body(crate).index()], "the crate fell into the hole and sleeps there")
    s.check(log.undo(w), "the hole is filled up 5 s later")
    s.check(not w.scene.bset.sleeping[unpack_body(crate).index()], "which wakes the crate in it")
    s.check(w.scene.bset.sleeping[unpack_body(far).index()], "and not one 20 m away")

    # the pole's middle is 4 m from the blocks that change
    log = UndoLog()
    log.begin(w, "dig")
    dig(log, w, h, 25, 20, 1.5, -1)
    log.commit(w)
    for _ in range(200):
        w.physics_tick()
    s.check(w.scene.bset.sleeping[unpack_body(pole).index()], "a pole asleep again beside a small hole")
    s.check(log.undo(w) and not w.scene.bset.sleeping[unpack_body(pole).index()], "wakes when the ground under its end changes")


def test_outside(mut s: Suite) raises:
    var pair = world(40, 40)
    ref w = pair[0]
    var h = pair[1]
    var other = EmbedWorld(DT, Vec3(0, -9.81, 0, 0))
    other.load(w.save())
    var log = UndoLog()
    log.begin(w, "dig")
    dig(log, w, h, 4, 4, 2, -1)
    log.commit(w)
    for x in [11, 30]:  # the same block, and another
        _ = w.scene.deform_heightfield(unpack_body(h), Real(x), 11, 2, 1)
        _ = other.scene.deform_heightfield(unpack_body(h), Real(x), 11, 2, 1)
    s.check(log.undo(w) and bytes_of(w) == bytes_of(other), "digs outside the log stay when the log's own is undone")

    # the handle names something else now
    _ = log.redo(w)
    var small = world(20, 20)
    var box = EmbedWorld(DT, Vec3(0, -9.81, 0, 0))
    _ = box.add_box(Vec3(0, 3, 0, 0), ONE, 1, False)
    var none = EmbedWorld(DT, Vec3(0, -9.81, 0, 0))
    var refused = 0
    for k in range(3):
        w.load(small[0].save() if k == 0 else (box.save() if k == 1 else none.save()))
        var now = bytes_of(w)
        try:
            _ = log.undo(w)
        except:
            refused += 1
        s.check(bytes_of(w) == now and log.can_undo(), "nothing changed")
    s.eqi(refused, 3, "refused on a field of another size, on a box and on no body")


def test_nested(mut s: Suite) raises:
    var pair = world(40, 40)
    ref w = pair[0]
    var h = pair[1]
    var before = bytes_of(w)
    var log = UndoLog()
    log.begin(w, "outer")
    dig(log, w, h, 10, 10, 4, -1)
    var middle = bytes_of(w)
    log.begin(w, "inner")
    dig(log, w, h, 12, 10, 4, -1)
    dig(log, w, h, 30, 30, 4, -1)
    log.abort(w)
    s.check(bytes_of(w) == middle, "the inner dig is taken back, the outer one stays")
    log.begin(w, "inner")
    dig(log, w, h, 12, 10, 4, 1)
    dig(log, w, h, 30, 30, 4, -1)
    log.commit(w)
    var after = bytes_of(w)
    log.commit(w)
    s.check(log.steps() == 1 and back_and_forth(log, w, before, after), "an inner dig becomes part of the outer step")
    log.begin(w, "outer")
    dig(log, w, h, 10, 10, 4, -1)
    log.abort(w)
    s.check(bytes_of(w) == before, "all taken back")


def test_random(mut s: Suite) raises:
    var pair = world(70, 50)
    ref w = pair[0]
    var h = pair[1]
    var states = List[List[UInt8]]()
    states.append(bytes_of(w))
    var log = UndoLog()
    var at = 0  # of the present in `states`
    var x = UInt64(12345)
    var good = True
    var undone = 0
    for _ in range(120):
        x = x * 6364136223846793005 + 1442695040888963407
        var r = Int(x >> 40) & 0xFFFF
        if r % 5 < 2 and at > 0:
            good = log.undo(w) and good
            at -= 1
            undone += 1
        elif r % 5 == 2 and at + 1 < len(states):
            good = log.redo(w) and good
            at += 1
        else:
            states.shrink(at + 1)
            log.begin(w, "dig")
            for k in range(1 + r % 3):
                var u = Int(x >> UInt64(8 + 9 * k)) & 0x3FFF
                dig(log, w, h, Real(u % 74) - 2, Real(u // 74 % 54) - 2, 0.6 + Real(u % 13), Real(u % 7) - 3.5)
            log.commit(w)
            states.append(bytes_of(w))
            at += 1
        good = good and bytes_of(w) == states[at] and boxes_fit(w, h)
    s.check(good and undone > 20, "120 random digs, undos and redos: the world is always the recorded one")


def main() raises:
    var s = Suite("undo_terrain")
    test_places(s)
    test_size(s)
    test_strokes(s)
    test_whole(s)
    test_bodies(s)
    test_outside(s)
    test_nested(s)
    test_random(s)
    s.finish()
