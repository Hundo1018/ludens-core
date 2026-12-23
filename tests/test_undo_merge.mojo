# tier: integration
"""Which transactions of an undo log merge into one step, and that the merged step does what the single steps would have
done one after the other (ROADMAP 17.43).

  apart     with one merge key, but not parts of one drag: a rule added each time, a shape replaced and then moved.
  drag      two bodies are dragged and only one of them has moved so far; a scene-wide switch goes on late; ticks run in
            between.
  between   what the game does between two parts of a drag is part of neither: digs, the target of a drive.
  other     with one merge key, but not on the same joint, entity or parent, or with a drive made: steps of their own.
  drives    the game poses a drive before or after the part that does.
  timer     a tool that sets how long a body has been still.
  thrown    the game throws a sleeping box that the first part of a drag woke: undone it flies on.
  random    60 runs of 10 random transactions on sleeping bodies, a mesh, terrain, a joint, a rule, surface materials, drives
            and entities, with edits of the game in between, half of the runs with ticks: one log merges, another one keeps
            the steps apart. All undone, and all redone, the two worlds are the same, byte for byte, without ticks also in
            who sleeps.
"""

from embed.scene_io import body_record, restore_body
from embed.undo import UndoLog
from embed.world import EmbedWorld, pack_body, unpack_body
from geometry.quat import Quat
from geometry.vec import Real, Vec3
from harness.runner import Suite
from physics.contact6 import ContactRule, RULE_CONVEYOR
from physics.joints6 import AngularDrive
from physics.rigid6 import Inertia3, QuatBody6
from scheduler.rng import range_i, SplitMix64

comptime DT = 1.0 / 60.0
comptime O = Vec3(0, 0, 0, 0)
comptime HALF = Vec3(0.5, 0.5, 0.5, 0)


def world() raises -> EmbedWorld:
    var w = EmbedWorld(DT, Vec3(0, -9.81, 0, 0))
    _ = w.add_box(Vec3(0, -0.5, 0, 0), Vec3(20, 0.5, 20, 0), 0, True)
    return w^


def turn(a: Real) -> Quat:
    return Quat.from_axis_angle(Vec3(0, 1, 0, 0), a)


def run(mut w: EmbedWorld, n: Int):
    for _ in range(n):
        w.physics_tick()


def bytes_of(mut w: EmbedWorld) raises -> List[UInt8]:
    """The save without what an undo cannot give back: how often each slot was used, and the impulses of the last step."""
    ref sc = w.scene
    var used = sc.bset.gen_hwm.copy()
    sc.bset.gen_hwm = sc.bset.generation.copy()
    sc.cache.clear()
    for c in range(len(sc.joints)):
        sc.joints[c].acc = O
        sc.joints[c].acc_ang = O
        sc.jext[c] = sc.jext[c].at_rest()
    for d in range(len(sc.drives)):
        sc.drives[d].acc = O
    var out = w.save()
    sc.bset.gen_hwm = used^
    return out^


def back_and_forth(mut log: UndoLog, mut w: EmbedWorld, before: List[UInt8], after: List[UInt8]) raises -> Bool:
    """Undo, redo and undo the latest step; the world is each time the one recorded there."""
    var good = log.undo(w) and bytes_of(w) == before
    good = log.redo(w) and bytes_of(w) == after and good
    return log.undo(w) and bytes_of(w) == before and good


def move(mut w: EmbedWorld, h: Int64, x: Real) raises:
    w.teleport(h, Vec3(x, 4, 0, 0), Quat.identity())


def tower(mut w: EmbedWorld, n: Int) raises -> List[Int64]:
    """`n` boxes on each other, asleep."""
    var out = List[Int64]()
    for i in range(n):
        out.append(w.add_box(Vec3(0, 0.5 + Real(i), 0, 0), HALF, 1, False))
    run(w, 200)
    return out^


def ground(mut w: EmbedWorld, x: Real) raises -> Int64:
    """20 x 20 corners, one metre apart: one block of 16 x 16 and the rest of three others."""
    var flat = List[Real](length=400, fill=0)
    return pack_body(w.scene.add_heightfield(QuatBody6.at_rest(O, Inertia3.box(1, 1, 1, 1)), flat, 20, 20, 1, x, 0))


def dig(mut log: UndoLog, mut w: EmbedWorld, h: Int64, x: Real, z: Real, r: Real, by: Real) raises:
    log.touch_terrain(w, h, x, z, r)
    _ = w.scene.deform_heightfield(unpack_body(h), x, z, r, by)


def test_apart(mut s: Suite) raises:
    var w = world()
    var a = w.add_box(Vec3(0, 2, 0, 0), HALF, 1, False)
    var before = bytes_of(w)
    var log = UndoLog()
    for k in range(2):
        log.begin(w, "belt", 1)
        _ = w.scene.add_contact_rule(ContactRule(RULE_CONVEYOR, k, Vec3(1, 0, 0, 0), 0))
        log.commit(w)
    s.eqi(log.steps(), 2, "two rules added with one key are two steps")
    s.check(log.undo(w) and len(w.scene.rules) == 1 and log.undo(w) and bytes_of(w) == before, "undone one by one")

    log.begin(w, "edit", 2)
    log.touch(w, a)
    w.remove(a)
    w.reserve_slot(a)
    var corners: List[Vec3] = [Vec3(1, 1, 1, 0), Vec3(-1, -1, 1, 0), Vec3(-1, 1, -1, 0), Vec3(1, -1, -1, 0)]
    s.check(w.add_hull(Vec3(0, 2, 0, 0), corners, 1, False) == a, "a hull takes the place of a box")
    log.commit(w)
    var hull = bytes_of(w)
    log.begin(w, "edit", 2)
    log.touch(w, a)
    move(w, a, 3)
    log.commit(w)
    var moved = bytes_of(w)
    s.eqi(log.steps(), 2, "a shape replaced, then the body moved, with one key: two steps")
    s.check(back_and_forth(log, w, hull, moved) and back_and_forth(log, w, before, hull), "each undone, redone, undone")

    for k in range(2):
        log.begin(w, "drag", 3 + k)
        log.touch(w, a)
        move(w, a, Real(4 + k))
        log.commit(w)
    s.eqi(log.steps(), 2, "one body moved twice, with two keys: two steps")


def test_drag(mut s: Suite) raises:
    var w = world()
    var a = w.add_box(Vec3(0, 4, 0, 0), HALF, 1, False)
    var b = w.add_box(Vec3(5, 4, 0, 0), HALF, 1, False)
    var before = bytes_of(w)
    var log = UndoLog()
    for k in range(3):
        log.begin(w, "drag", 1)
        log.touch(w, a)
        log.touch(w, b)
        move(w, a, Real(k + 1))
        if k > 0:
            move(w, b, Real(k + 6))
        log.commit(w)
    var after = bytes_of(w)
    s.eqi(log.steps(), 1, "two bodies are dragged, one of them moves from the second transaction on: one step")
    s.check(back_and_forth(log, w, before, after), "...undone, redone, undone")

    # the first damping anyone sets switches a solver pass on, and it stays on when that is taken back by hand
    for k in range(2):
        log.begin(w, "slider", 2)
        log.touch(w, a)
        move(w, a, Real(k + 1))
        if k == 1:
            w.scene.set_damping(unpack_body(a), 1, 1)
            w.scene.set_damping(unpack_body(a), 0, 0)
        log.commit(w)
    after = bytes_of(w)
    s.check(w.scene.bset.any_props and log.steps() == 1, "the second part of a drag switches a pass of the solver on")
    s.check(back_and_forth(log, w, before, after), "...undone, redone, undone")

    # who slept before the first part is not known to be right any more after a tick
    w = world()
    var pile = tower(w, 4)
    var asleep = w.is_sleeping(pile[0]) and w.is_sleeping(pile[3])
    log = UndoLog()
    for k in range(3):
        log.begin(w, "push", 3)
        log.touch(w, pile[1])
        w.set_velocity(pile[1], Vec3(0.1 + 0.1 * Real(k), 0, 0, 0), O)
        log.commit(w)
        if k == 0:
            s.eqi(len(log.past[0].rest), 4, "a push that wakes a pile keeps who slept")
        if k == 1:
            s.check(log.steps() == 1 and log.past[0].tick == w.tick and len(log.past[0].rest) == 4, "...and so in the same tick")
            run(w, 1)
    s.check(asleep and log.steps() == 1 and log.past[0].tick < 0 and len(log.past[0].rest) == 0, "but not over a tick")
    _ = log.undo(w)
    s.check(not w.is_sleeping(pile[0]) and w.state(pile[1]).vel[0] == 0, "undo stops the push and leaves the pile awake")


def test_between(mut s: Suite) raises:
    var w = world()
    var h = ground(w, 30)
    var i = unpack_body(h)
    # corners the first dab and the game reach, the game and the second dab, and all three; the four places are in one block
    var before = bytes_of(w)
    var log = UndoLog()
    var apart = UndoLog()
    var twin = world()
    _ = ground(twin, 30)
    for side in range(2):
        ref v = w if side == 0 else twin
        ref l = log if side == 0 else apart
        for k in range(3):
            l.begin(v, "stroke", 1 - side)
            dig(l, v, h, 34 + 3 * Real(k), 5, 2.2, -1)
            l.commit(v)
            _ = v.scene.deform_heightfield(i, 35.5 + 3 * Real(k), 5, 1.6, 0.25)
    s.check(log.steps() == 1 and apart.steps() == 3, "a stroke of three dabs with digs of the game in between")
    var good = log.undo(w)
    for _ in range(3):
        good = apart.undo(twin) and good
    s.check(good and bytes_of(w) == bytes_of(twin) and bytes_of(w) != before, "undone as one it is as undone one by one")
    good = log.redo(w)
    for _ in range(3):
        good = apart.redo(twin) and good
    s.check(good and bytes_of(w) == bytes_of(twin), "and redone")

    w = world()
    for k in range(3):
        _ = w.add_box(Vec3(Real(k) * 2, 4, 0, 0), HALF, 1, False)
    _ = w.scene.add_drive(AngularDrive.make(1, 2, Quat.identity(), 4, 0.7, 50))
    _ = w.scene.add_drive(AngularDrive.make(2, 3, Quat.identity(), 4, 0.7, 50))
    log = UndoLog()
    for k in range(2):
        log.begin(w, "pose", 2)
        w.scene.drives[0].target = turn(0.1 * Real(k + 1))
        log.commit(w)
        w.scene.drives[1].target = turn(0.3 * Real(k + 1))  # the game
    s.eqi(log.steps(), 1, "a drive is posed in two parts while the game poses another one")
    _ = log.undo(w)
    s.check(w.scene.drives[0].target.y == 0 and w.scene.drives[1].target.y == turn(0.6).y, "undo leaves the other one alone")
    w.scene.drives[1].target = turn(0.9)
    _ = log.redo(w)
    s.check(w.scene.drives[0].target.y == turn(0.2).y and w.scene.drives[1].target.y == turn(0.9).y, "and so does redo")


def test_other(mut s: Suite) raises:
    """With one merge key, but not on the same things, or with something made: each transaction is a step."""
    var w = world()
    var hs = List[Int64]()
    for k in range(4):
        hs.append(w.add_box(Vec3(1.2 * Real(k), 3, 0, 0), HALF, 1, False))
    var js = List[Int]()
    for k in range(2):
        js.append(w.add_hinge_joint(hs[2 * k], hs[2 * k + 1], Vec3(0.6, 0, 0, 0), Vec3(-0.6, 0, 0, 0), Vec3(0, 0, 1, 0)))
    var one = w.spawn_entity(-1, O, Quat.identity())
    var two = w.spawn_entity(-1, O, Quat.identity())
    var labels: List[String] = ["the limits of two joints", "two entities without a body", "a new parent twice", "two drives added"]
    for kind in range(4):
        var log = UndoLog()
        var worlds: List[List[UInt8]] = [bytes_of(w)]
        for k in range(2):
            log.begin(w, "edit", 1)
            if kind == 0:
                log.touch_joint(w, js[k])
                w.set_joint_limits(js[k], -0.1 * Real(k + 1), 0.2)
            elif kind == 1:
                var e = one if k == 0 else two
                log.touch_entity(w, e)
                w.set_entity_tags(e, UInt64(k + 1))
            elif kind == 2:
                log.touch_entity(w, one)
                w.set_entity_parent(one, two if k == 0 else w.entity_of(hs[0]))
            else:
                _ = w.scene.add_drive(AngularDrive.make(1, 2 + k, Quat.identity(), 4, 0.7, 50))
            log.commit(w)
            worlds.append(bytes_of(w))
        s.eqi(log.steps(), 2, labels[kind] + " with one key are two steps")
        var good = log.undo(w) and bytes_of(w) == worlds[1] and log.undo(w) and bytes_of(w) == worlds[0]
        good = good and log.redo(w) and bytes_of(w) == worlds[1] and log.redo(w) and bytes_of(w) == worlds[2]
        s.check(good and log.undo(w) and log.undo(w), "...undone and redone one by one")


def test_drives(mut s: Suite) raises:
    var w = world()
    for k in range(3):
        _ = w.add_box(Vec3(Real(k) * 2, 4, 0, 0), HALF, 1, False)
    for k in range(2):
        _ = w.scene.add_drive(AngularDrive.make(1 + k, 2 + k, Quat.identity(), 4, 0.7, 50))
    var log = UndoLog()
    for k in range(2):
        log.begin(w, "pose", 1)
        w.scene.drives[k].target = turn(0.5)
        log.commit(w)
        if k == 0:
            w.scene.drives[1].target = turn(0.3)  # the game
    s.check(log.steps() == 1 and log.undo(w), "the second drive is posed by the game and then by the second part")
    s.check(w.scene.drives[0].target.y == 0 and w.scene.drives[1].target.y == turn(0.3).y, "undo gives it the pose of the game")

    w.scene.drives[1].target = Quat.identity()
    log = UndoLog()
    for k in range(2):
        log.begin(w, "pose", 1)
        w.scene.drives[k].target = turn(0.1 + 0.1 * Real(k))
        log.commit(w)
        if k == 0:
            w.scene.drives[0].target = turn(0.9)  # the game
    s.check(log.steps() == 1 and log.undo(w) and log.redo(w), "the first drive is posed by the first part and then by the game")
    s.check(
        w.scene.drives[0].target.y == turn(0.1).y and w.scene.drives[1].target.y == turn(0.2).y,
        "redo gives it the pose of the first part, as that step alone does",
    )


def test_timer(mut s: Suite) raises:
    var w = world()
    var a = w.add_box(Vec3(0, 4, 0, 0), HALF, 1, False)
    var log = UndoLog()
    for k in range(2):
        log.begin(w, "drag", 1)
        log.touch(w, a)
        move(w, a, Real(k + 1))
        w.scene.bset.sleep_timer[1] = 0.1 * Real(k + 1)
        log.commit(w)
    s.check(log.steps() == 1 and log.undo(w) and w.scene.bset.sleep_timer[1] == 0, "a tool that sets how long a body was still")
    s.check(log.redo(w) and w.scene.bset.sleep_timer[1] == Real(0.1) * 2, "redone it is what the last part set")


def test_thrown(mut s: Suite) raises:
    """A drag of two parts on two boxes. The first part wakes the tower on one of them and gives the other a speed without
    waking it, the second one wakes that too. With `k` 1 the game throws the top box of the tower between them."""
    for k in range(2):
        var w = world()
        var q = w.add_box(Vec3(8, 0.5, 0, 0), HALF, 1, False)
        var hs = tower(w, 3)
        var asleep = w.is_sleeping(hs[0]) and w.is_sleeping(hs[2]) and w.is_sleeping(q)
        var before = bytes_of(w)
        var log = UndoLog()
        for part in range(2):
            log.begin(w, "push", 1)
            log.touch(w, hs[0])
            log.touch(w, q)
            w.set_velocity(hs[0], Vec3(0.1 * Real(part + 1), 0, 0, 0), O)
            w.scene.set_velocity(unpack_body(q), Vec3(0.1 * Real(part + 1), 0, 0, 0), O)
            if part == 1:
                w.scene.wake(unpack_body(q))
            asleep = asleep and w.is_sleeping(q) == (part == 0)
            log.commit(w)
            if k == 1 and part == 0:
                w.set_velocity(hs[2], Vec3(0, 5, 0, 0), O)
        s.check(asleep and log.steps() == 1 and log.undo(w), "a box below others is pushed in two parts")
        if k == 0:
            s.check(bytes_of(w) == before and w.is_sleeping(q) and w.is_sleeping(hs[2]), "undone all sleep again")
            continue
        var y = w.state(hs[2]).pos[1]
        run(w, 20)
        s.check(w.state(hs[2]).pos[1] - y > 0.3, "the top one was thrown between them: undone it flies on")


# ------------------------------------------------------------------ random


@fieldwise_init
struct Edit(Copyable, ImplicitlyCopyable, Movable):
    var kind: Int
    var n: Int  # new for every edit, so that no value comes back
    var x: Real
    var y: Real
    var z: Real


comptime PLACES = 13  # the edits from this one on move what follows the deck
comptime EDITS = 15


struct Stage(Movable):
    """A world and its log."""

    var w: EmbedWorld
    var log: UndoLog
    var a: Int64
    var b: Int64
    var mesh: Int64
    var field: Int64
    var deck: Int64
    var crate: Int64
    var mark: Int64
    var joint: Int

    def __init__(out self) raises:
        self.w = world()
        self.log = UndoLog()
        self.a = self.w.add_box(Vec3(0, 2, 0, 0), HALF, 1, False)
        self.b = self.w.add_box(Vec3(1.2, 2, 0, 0), HALF, 1, False)
        self.joint = self.w.add_hinge_joint(self.a, self.b, Vec3(0.6, 0, 0, 0), Vec3(-0.6, 0, 0, 0), Vec3(0, 0, 1, 0))
        var v: List[Real] = [6, 1, -2, 10, 1, -2, 10, 1, 2, 6, 1, 2]
        self.mesh = pack_body(self.w.scene.add_trimesh(QuatBody6.at_rest(O, Inertia3.box(1, 1, 1, 1)), v, [0, 2, 1, 0, 3, 2]))
        self.field = ground(self.w, 30)
        self.deck = self.w.entity_of(self.w.add_box(Vec3(-8, 3, 0, 0), HALF, 0, True))
        self.crate = self.w.entity_of(self.w.add_box(Vec3(-8, 4, 0, 0), HALF, 0, True))
        self.w.set_entity_parent(self.crate, self.deck)
        self.mark = self.w.spawn_entity(self.deck, Vec3(0, 1, 0, 0), Quat.identity())
        run(self.w, 200)
        _ = self.w.scene.add_contact_rule(ContactRule(RULE_CONVEYOR, 0, Vec3(1, 0, 0, 0), 0))
        _ = self.w.scene.add_drive(AngularDrive.make(1, 2, Quat.identity(), 4, 0.7, 5))
        _ = self.w.scene.add_drive(AngularDrive.make(2, 1, Quat.identity(), 4, 0.7, 5))

    def do(mut self, e: Edit, named: Bool) raises:
        ref w = self.w
        var at = Vec3(e.x, 2 + e.y, e.z, 0)
        var small = 0.001 * Real(e.n)
        if e.kind == 0:
            w.teleport(self.a, at, turn(small))
        elif e.kind == 1:
            w.set_velocity(self.b, Vec3(e.x, e.y, small, 0), O)
        elif e.kind == 2:
            w.scene.set_friction(1 + e.n % 2, small)
        elif e.kind == 3:
            w.set_user(self.a, UInt64(e.n))
            w.set_material(self.b, UInt32(e.n))
        elif e.kind == 4:
            w.scene.colliders.move_trimesh(3, [6 + e.x, 1, -2, 10 + e.x, 1, -2, 10 + e.x, 1 + small, 2, 6 + e.x, 1, 2])
        elif e.kind == 5:
            w.scene.set_triangle_materials(unpack_body(self.mesh), [e.n, 1])
        elif e.kind == 6:
            if named:
                self.log.touch_terrain(w, self.field, 36 + e.x, 6 + e.z, 1 + e.y)
            _ = w.scene.deform_heightfield(unpack_body(self.field), 36 + e.x, 6 + e.z, 1 + e.y, small)
        elif e.kind == 7:
            w.set_joint_motor(self.joint, 1, small, 10 + e.x)
        elif e.kind == 8:
            w.scene.set_contact_rule(0, ContactRule(RULE_CONVEYOR, 0, Vec3(small, 0, e.x, 0), 0))
        elif e.kind == 9:
            w.set_material_friction(e.n % 3, small)
        elif e.kind == 10:
            w.scene.drives[e.n % 2].target = turn(small)
        elif e.kind == 11:
            w.set_entity_tags(self.crate, UInt64(e.n))
        elif e.kind == 12:
            w.set_material_softness(e.n % 3, 20 + small, 1)
        elif e.kind == 13:
            w.set_entity_local_pose(self.crate if e.n % 2 == 0 else self.mark, Vec3(e.x, e.y, small, 0), turn(small))
        else:
            w.teleport_entity(self.deck, Vec3(e.x - 8, 3 + e.y, small, 0), turn(small))

    def transaction(mut self, key: Int, few: Bool, edits: List[Edit]) raises:
        """`few`: only body `a` is named, and moved."""
        self.log.begin(self.w, "drag", key)
        self.log.touch(self.w, self.a)
        if not few:
            for h in [self.b, self.mesh]:
                self.log.touch(self.w, h)
            self.log.touch_joint(self.w, self.joint)
            self.log.touch_entity(self.w, self.deck)
        for e in edits:
            self.do(Edit(0, e.n, e.x, e.y, e.z) if few else e, True)
        self.log.commit(self.w)

    def state(mut self, ticks: Bool, moved: Bool) raises -> List[UInt8]:
        """The save. If the game moved the deck or gave something another place on it (`moved`), or if ticks ran, with what
        follows the deck in its place: one of the two can take it there at once and the other in the next tick. If ticks ran,
        also without who sleeps: the merged step wakes bodies that a single one can put back to sleep."""
        if ticks or moved:
            var at = self.w.entity_pose(self.deck)
            self.w.teleport_entity(self.deck, at.pos, at.rot)
        if ticks:
            ref b = self.w.scene.bset
            for i in range(len(b)):
                b.sleeping[i] = False
                b.sleep_timer[i] = 0
                b.island[i] = -1
        var out = bytes_of(self.w)
        for h in [self.a, self.b]:
            out.append(UInt8(self.w.get_material(h) & 0xFF))
        return out^


def random_run(seed: Int) raises -> Tuple[Bool, Int, Int]:
    """Are the two worlds the same, and the steps of each log."""
    var rng = SplitMix64(UInt64(seed))
    var ticks = seed % 2 == 1
    var one = Stage()
    var many = Stage()
    var slept = one.w.is_sleeping(one.a) and one.w.is_sleeping(one.b)
    var moved = False
    var n = 0

    def draw(mut rng: SplitMix64, n: Int) -> Edit:
        return Edit(
            range_i(rng, 0, EDITS), n, Real(range_i(rng, -30, 30)) * 0.1, Real(range_i(rng, 0, 20)) * 0.1,
            Real(range_i(rng, -30, 30)) * 0.1,
        )

    for _ in range(10):
        var edits = List[Edit]()
        for _ in range(range_i(rng, 1, 4)):
            n += 1
            edits.append(draw(rng, n))
        var few = range_i(rng, 0, 8) == 0
        one.transaction(1, few, edits)
        many.transaction(0, few, edits)
        for _ in range(range_i(rng, 0, 3)):
            n += 1
            var e = draw(rng, n)
            moved = moved or e.kind >= PLACES
            one.do(e, False)
            many.do(e, False)
        if ticks and range_i(rng, 0, 3) == 0:
            run(one.w, 1)
            run(many.w, 1)
    var steps = (one.log.steps(), many.log.steps())
    while one.log.undo(one.w):
        pass
    while many.log.undo(many.w):
        pass
    var good = one.state(ticks, moved) == many.state(ticks, moved)
    while one.log.redo(one.w):
        pass
    while many.log.redo(many.w):
        pass
    good = good and one.state(ticks, moved) == many.state(ticks, moved)
    return (good and slept and one.log.steps() == steps[0], steps[0], steps[1])


def test_random(mut s: Suite) raises:
    var bad = String()
    var one = 0
    var many = 0
    for seed in range(60):
        var r = random_run(seed)
        if not r[0]:
            bad += " " + String(seed)
        one += r[1]
        many += r[2]
    print("  60 random runs:", many, "steps, merged into", one)
    s.check(bad == "", "merged steps do what the single ones do" + ("" if bad == "" else ", not for seeds" + bad))
    s.check(many > 550 and one * 3 < many, "most of the steps are merged")


def main() raises:
    var s = Suite("undo_merge")
    test_apart(s)
    test_drag(s)
    test_between(s)
    test_other(s)
    test_drives(s)
    test_timer(s)
    test_thrown(s)
    test_random(s)
    s.finish()
