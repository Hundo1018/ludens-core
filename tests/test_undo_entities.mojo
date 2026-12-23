# tier: integration
"""Undo of what an edit does to entities (ROADMAP 17.43): parents and children, groups, tags, local poses, bodies that
follow a parent, everything below an entity that is deleted.

`Seen` is the reference: everything the entity functions of `EmbedWorld` say, every live body and every joint. After an undo
it is the one from before the edit, after a redo the one from after it."""

from ecs.field_diff import FieldDiffs
from ecs.schema import schema_of
from embed.entities import BodyLocal, EntityPersistent, EntityPose, NO_ENTITY
from embed.undo import UndoLog
from embed.undo_rows import Fields, joint_at_rest, slot_row, SlotRow
from embed.world import EmbedWorld, pack_body, unpack_body
from geometry.quat import Quat
from geometry.vec import Real, Vec3
from harness.runner import Suite
from physics.joint_ext import JointRow
from physics.joints6 import JointKind
from physics.rigid6 import Inertia3, QuatBody6
from scheduler.rng import range_i, SplitMix64

comptime DT = 1.0 / 60.0
comptime O = Vec3(0, 0, 0, 0)
comptime ONE = Vec3(0.5, 0.5, 0.5, 0)
comptime ID = Quat(0, 0, 0, 1)
comptime END = UInt64.max


def world() raises -> EmbedWorld:
    var w = EmbedWorld(DT, Vec3(0, -9.81, 0, 0))
    _ = w.add_box(Vec3(0, -0.5, 0, 0), Vec3(50, 0.5, 50, 0), 0, True)
    return w^


def turn(a: Real) -> Quat:
    return Quat.from_axis_angle(Vec3(0, 1, 0, 0), a)


def run(mut w: EmbedWorld, n: Int):
    for _ in range(n):
        w.physics_tick()


def add_words(mut out: List[UInt64], p: EntityPose):
    for v in [p.pos[0], p.pos[1], p.pos[2], p.rot.x, p.rot.y, p.rot.z, p.rot.w]:
        out.append(UInt64(v.to_bits()))


def add_words(mut out: List[UInt64], es: List[Int64]):
    for e in es:
        out.append(UInt64(e))
    out.append(END)


def tree_of(mut w: EmbedWorld, poses: Bool = True) raises -> List[UInt64]:
    var out = List[UInt64]()
    for e in w.entities():
        var x = w.ents.unpack(e)
        out.append(UInt64(e))
        out.append(UInt64(w.body_of(e)))
        out.append(UInt64(w.entity_dim(e)))
        out.append(UInt64(w.entity_plane(e)))
        out.append(w.entity_tags(e))
        out.append(UInt64(Int(w.ents.ecs.has[EntityPersistent](x))))
        out.append(UInt64(w.entity_parent(e)))
        out.append(UInt64(Int(w.ents.follows(x, w.scene.bset))))
        add_words(out, w.entity_children(e))
        add_words(out, w.entity_groups(e))
        add_words(out, w.group_members(e))
        if not poses:
            continue
        add_words(out, w.entity_pose(e))
        add_words(out, w.entity_local_pose(e))
        if w.ents.follows(x, w.scene.bset):
            var b = w.ents.ecs.get[BodyLocal](x)
            out.append(1 + UInt64(Int(b.fixed)))
            add_words(out, b.at)
    return out^


struct Seen(Movable):
    """The world without what an undo cannot give back: how often each slot and id was used, and the impulses of the last
    step."""

    var tree: List[UInt64]
    var slots: List[Int]
    var rows: List[SlotRow]
    var asleep: List[Bool]
    var joints: List[Int]
    var jrows: List[JointRow]

    def __init__(out self, mut w: EmbedWorld) raises:
        self.tree = tree_of(w)
        self.slots = List[Int]()
        self.rows = List[SlotRow]()
        self.asleep = List[Bool]()
        self.joints = List[Int]()
        self.jrows = List[JointRow]()
        for i in range(len(w.scene.bset)):
            if not w.scene.bset.is_removed(i):
                self.slots.append(i)
                self.rows.append(slot_row(w, i))
                self.asleep.append(w.scene.bset.sleeping[i])
        for j in range(len(w.scene.joints)):
            if w.scene.joints[j].kind != JointKind.broken:
                self.joints.append(j)
                self.jrows.append(joint_at_rest(w, j))

    def differs(self, o: Self) raises -> String:
        """What is not the same, in words; nothing when all is."""
        var f = Fields()
        if self.slots != o.slots:
            return "the bodies: " + String(len(self.slots)) + " / " + String(len(o.slots))
        for k in range(len(self.slots)):
            var d = FieldDiffs()
            if d.record(f.slot, self.rows[k], o.rows[k]).n > 0:
                return "slot " + String(self.slots[k]) + ": " + f.slot.path[Int(d.field[0])]
            if self.asleep[k] != o.asleep[k]:
                return "slot " + String(self.slots[k]) + ": asleep"
        if self.joints != o.joints:
            return "the joints: " + String(len(self.joints)) + " / " + String(len(o.joints))
        for k in range(len(self.joints)):
            var d = FieldDiffs()
            if d.record(f.joint, self.jrows[k], o.jrows[k]).n > 0:
                return "joint " + String(self.joints[k]) + ": " + f.joint.path[Int(d.field[0])]
        if len(self.tree) != len(o.tree):
            return "the tree: " + String(len(self.tree)) + " / " + String(len(o.tree)) + " words"
        for k in range(len(self.tree)):
            if self.tree[k] != o.tree[k]:
                return "the tree: word " + String(k) + ": " + String(self.tree[k]) + " / " + String(o.tree[k])
        return String()


def is_seen(mut s: Suite, mut w: EmbedWorld, want: Seen, label: String) raises:
    var d = Seen(w).differs(want)
    s.check(d == "", label + (String() if d == "" else " [" + d + "]"))


def there_and_back(mut s: Suite, mut log: UndoLog, mut w: EmbedWorld, before: Seen, after: Seen, label: String) raises:
    """Undo, redo and undo the latest step."""
    s.check(log.undo(w), label + ": undo")
    is_seen(s, w, before, label + ": as before")
    s.check(log.redo(w), label + ": redo")
    is_seen(s, w, after, label + ": as after")
    s.check(log.undo(w), label + ": undo again")
    is_seen(s, w, before, label + ": as before again")


def refused(mut log: UndoLog, mut w: EmbedWorld, redo: Bool = False) raises -> Bool:
    """An undo (or redo) raises, with nothing changed and the step still there."""
    var was = Seen(w)
    var n = log.steps()
    try:
        _ = log.redo(w) if redo else log.undo(w)
    except:
        return Seen(w).differs(was) == "" and log.steps() == n
    return False


struct Level(Movable):
    """A small level: an entity with two others beside it, and below it a shelf with a lamp, a lift with a crate on it, joints,
    and groups on both sides of its border."""

    var top: Int64
    var root: Int64
    var beside: List[Int64]
    var shelf: Int64  # body
    var lift: Int64  # body
    var crate: Int64  # body
    var anchor: Int64  # body, outside
    var lamp: Int64
    var bulb: Int64  # body
    var inside: Int64  # a group below `root`
    var outside: Int64

    def __init__(out self, mut w: EmbedWorld) raises:
        self.top = w.spawn_entity(NO_ENTITY, Vec3(1, 0, 0, 0), turn(0.3))
        self.beside = List[Int64]()
        self.beside.append(w.spawn_entity(self.top, Vec3(2, 0, 0, 0), ID))
        self.root = w.spawn_entity(self.top, Vec3(0, 0, 3, 0), turn(-0.4))
        self.beside.append(w.spawn_entity(self.top, Vec3(4, 0, 0, 0), ID))
        self.shelf = w.add_box(Vec3(3, 3, 0, 0), Vec3(1, 0.1, 1, 0), 0, True)
        self.lift = w.add_box(Vec3(-3, 1, 0, 0), Vec3(1, 0.1, 1, 0), 1, False)
        w.set_kinematic(self.lift)
        w.set_velocity(self.lift, Vec3(0, 0.5, 0, 0), O)
        self.crate = w.add_box(Vec3(-3, 1.6, 0, 0), ONE, 2, False)
        self.anchor = w.add_box(Vec3(-5, 0.5, 0, 0), ONE, 3, False)
        self.bulb = w.add_sphere(Vec3(3, 4, 0, 0), 0.2, 0, True)
        w.set_user(self.bulb, 77)
        w.set_entity_parent(w.entity_of(self.shelf), self.root)
        w.set_entity_parent(w.entity_of(self.lift), self.root)
        w.set_entity_parent(w.entity_of(self.crate), w.entity_of(self.lift))
        self.lamp = w.spawn_entity(w.entity_of(self.shelf), Vec3(0.2, 1, 0.1, 0), turn(1))
        w.set_entity_parent(w.entity_of(self.bulb), self.lamp)
        self.inside = w.spawn_entity(self.root, O, ID)
        self.outside = w.spawn_entity(NO_ENTITY, O, ID)
        _ = w.add_ball_joint(self.crate, self.anchor, Vec3(-1, 0, 0, 0), Vec3(1, 0, 0, 0))
        _ = w.add_distance_joint(self.lift, self.crate, O, O, 0.6)
        w.set_entity_tags(self.root, 5)
        w.set_entity_tags(self.lamp, 1 << 63)
        w.set_persistent(self.root, True)
        w.set_persistent(w.entity_of(self.bulb), True)
        for e in [self.beside[0], self.lamp, w.entity_of(self.anchor), w.entity_of(self.crate), self.beside[1]]:
            w.add_to_group(e, self.outside)
        for e in [w.entity_of(self.anchor), self.lamp, self.beside[0]]:
            w.add_to_group(e, self.inside)


def despawn(mut log: UndoLog, mut w: EmbedWorld, e: Int64) raises:
    log.begin(w, "delete")
    log.touch_entity(w, e)
    w.despawn_entity(e)
    log.commit(w)


def test_delete(mut s: Suite) raises:
    var w = world()
    var l = Level(w)
    run(w, 20)
    var before = Seen(w)
    var n = w.entity_count()
    var log = UndoLog()
    despawn(log, w, l.root)
    var after = Seen(w)
    s.check(w.entity_count() == n - 7 and not w.is_alive(l.bulb), "a tree of 7 entities deleted")
    there_and_back(s, log, w, before, after, "a tree with bodies, joints and groups")
    s.check(w.entity_alive(l.lamp) and w.is_alive(l.crate) and w.get_user(l.bulb) == 77, "the handles are the old ones")

    # from here on it goes on like a world that was never edited
    var twin = EmbedWorld(DT, Vec3(0, -9.81, 0, 0))
    twin.load(w.save())
    w.scene.cache.clear()
    twin.scene.cache.clear()
    var good = 0
    for _ in range(120):
        run(w, 1)
        run(twin, 1)
        good += Int(Seen(w).differs(Seen(twin)) == "")
    s.eqi(good, 120, "120 ticks later as if it had never been deleted")

    # by its body: what is below goes and comes with it
    var w2 = world()
    var l2 = Level(w2)
    var was = Seen(w2)
    log.begin(w2, "delete the shelf")
    log.touch(w2, l2.shelf)
    w2.remove(l2.shelf)
    log.commit(w2)
    s.check(not w2.entity_alive(l2.lamp) and not w2.is_alive(l2.bulb), "a body deleted takes along what is below it")
    var gone = Seen(w2)
    there_and_back(s, log, w2, was, gone, "a body with something below it")

    # a body that went without its entity: what is below goes with the next look at the entities
    log.begin(w2, "through the scene")
    log.touch(w2, l2.shelf)
    w2.scene.remove_body(unpack_body(l2.shelf))
    log.commit(w2)
    s.check(not w2.entity_alive(l2.lamp), "removed through the scene, its entity goes too")
    var gone2 = Seen(w2)
    there_and_back(s, log, w2, was, gone2, "a body removed through the scene")


def test_fields(mut s: Suite) raises:
    """Only what the edit changed goes back; the rest is the game's."""
    var w = world()
    var l = Level(w)
    var log = UndoLog()
    var before = Seen(w)
    log.begin(w, "tags")
    log.touch_entity(w, l.lamp, below=False)
    w.set_entity_tags(l.lamp, 6)
    log.commit(w)
    s.check(log.steps() == 1 and log.bytes() < 700, "one field of one entity: a small step (" + String(log.bytes()) + " bytes)")
    var after = Seen(w)
    there_and_back(s, log, w, before, after, "tags")
    _ = log.redo(w)
    w.set_persistent(l.lamp, True)
    w.set_entity_local_pose(l.lamp, Vec3(9, 9, 9, 0), ID)
    w.set_entity_parent(l.lamp, l.top)
    w.remove_from_group(l.lamp, l.inside)
    s.check(log.undo(w) and w.entity_tags(l.lamp) == 1 << 63, "the tags are back")
    s.check(w.is_persistent(l.lamp) and w.entity_local_pose(l.lamp).pos[0] == 9, "a mark and a pose the game set since stay")
    s.check(w.entity_parent(l.lamp) == l.top and len(w.entity_groups(l.lamp)) == 1, "and so do its new parent and groups")

    log.begin(w, "pose, mark")
    log.touch_entity(w, l.root)
    w.set_entity_local_pose(l.root, Vec3(0, 5, 0, 0), turn(2))
    w.set_persistent(l.root, False)
    log.commit(w)
    w.set_entity_tags(l.root, 1)
    s.check(log.undo(w), "undo")
    s.check(w.entity_local_pose(l.root).same(EntityPose(Vec3(0, 0, 3, 0), turn(-0.4))), "the local pose is back")
    s.check(w.is_persistent(l.root) and w.entity_tags(l.root) == 1, "the mark too, and the new tags stay")

    var n = log.steps()
    log.begin(w, "nothing")
    log.touch_entity(w, l.top)
    w.set_entity_tags(l.top, 3)
    w.set_entity_tags(l.top, 0)
    w.set_entity_parent(l.lamp, l.root)
    w.set_entity_parent(l.lamp, l.top)
    log.commit(w)
    s.eqi(log.steps(), n, "changed and changed back: no step")
    # a body's own edit, with an entity that has a parent
    var was = Seen(w)
    log.begin(w, "friction")
    log.touch(w, l.lift, below=False)
    w.scene.set_friction(unpack_body(l.lift).index(), 0.9)
    log.commit(w)
    var now = Seen(w)
    there_and_back(s, log, w, was, now, "a property of a body that follows a parent")


def reparent(mut log: UndoLog, mut w: EmbedWorld, child: Int64, parent: Int64) raises:
    log.begin(w, "parent")
    log.touch_entity(w, child)
    w.set_entity_parent(child, parent)
    log.commit(w)


def test_parents(mut s: Suite) raises:
    var w = world()
    var a = w.spawn_entity(NO_ENTITY, Vec3(5, 0, 0, 0), turn(0.5))
    var b = w.spawn_entity(NO_ENTITY, Vec3(-5, 0, 0, 0), turn(-0.5))
    var kids = List[Int64]()
    for i in range(4):
        kids.append(w.spawn_entity(a, Vec3(Real(i), 1, 0, 0), ID))
    var z = w.spawn_entity(b, O, ID)
    var log = UndoLog()
    var before = Seen(w)
    reparent(log, w, kids[1], b)
    var after = Seen(w)
    s.check(w.entity_children(b) == [z, kids[1]] and w.entity_children(a) == [kids[0], kids[2], kids[3]], "the second of four goes to another parent")
    there_and_back(s, log, w, before, after, "another parent")
    reparent(log, w, kids[2], NO_ENTITY)
    after = Seen(w)
    there_and_back(s, log, w, before, after, "made a root")
    reparent(log, w, b, kids[3])
    after = Seen(w)
    there_and_back(s, log, w, before, after, "a root given a parent")
    # all four at once, in another order
    log.begin(w, "sort")
    for k in [3, 1, 0, 2]:
        log.touch_entity(w, kids[k])
        w.set_entity_parent(kids[k], NO_ENTITY)
        w.set_entity_parent(kids[k], a)
    log.commit(w)
    after = Seen(w)
    s.check(w.entity_children(a) == [kids[3], kids[1], kids[0], kids[2]], "children in another order")
    there_and_back(s, log, w, before, after, "another order")
    # the game's own changes to the same lists stay
    reparent(log, w, kids[1], b)
    var late = w.spawn_entity(a, O, ID)
    w.despawn_entity(kids[0])
    s.check(log.undo(w) and w.entity_children(a) == [kids[1], kids[2], kids[3], late] or w.entity_children(a) == [kids[2], kids[1], kids[3], late], "one came and one went since: the others keep their order")


def test_followers(mut s: Suite) raises:
    """Bodies that begin or stop to follow a parent."""
    var w = world()
    var truck = w.add_box(Vec3(0, 5, 10, 0), Vec3(2, 0.5, 1, 0), 1, False)
    w.set_kinematic(truck)
    w.set_velocity(truck, Vec3(3, 0, 0, 0), O)
    var et = w.entity_of(truck)
    var sign = w.add_box(Vec3(0, 6, 10, 0), Vec3(0.1, 0.5, 0.1, 0), 0, True)
    var es = w.entity_of(sign)
    var door = w.add_box(Vec3(5, 6, 10, 0), Vec3(0.1, 0.5, 0.5, 0), 1, False)
    w.set_kinematic(door)
    w.set_velocity(door, Vec3(0, 0, 0, 0), Vec3(0, 2, 0, 0))
    var ed = w.entity_of(door)
    var log = UndoLog()
    var before = Seen(w)
    log.begin(w, "on the truck")
    log.touch(w, sign)
    log.touch(w, door)
    w.set_entity_parent(es, et)
    w.set_entity_parent(ed, et)
    log.commit(w)
    var after = Seen(w)
    there_and_back(s, log, w, before, after, "a static and a kinematic body attached")
    _ = log.redo(w)
    run(w, 60)
    s.check(w.state(sign).pos[0] > 2.9 and w.scene.bset.is_kinematic(unpack_body(sign).index()), "a second later it has moved along")
    s.check(log.undo(w), "undo")
    var x = w.state(sign)
    s.check(w.scene.bset.is_static(unpack_body(sign).index()) and x.pos[0] == 0, "static again, where it was")
    s.check(w.state(door).omega[1] == 2 and w.state(door).pos[0] == 5, "the door turns as before")
    s.check(w.entity_parent(es) == NO_ENTITY and not w.ents.ecs.has[BodyLocal](w.ents.unpack(es)), "and nothing is followed")
    var at = w.state(truck).pos[0]
    run(w, 10)
    s.check(w.state(sign).pos[0] == 0 and w.state(truck).pos[0] > at, "it stays while the truck goes on")
    s.check(log.redo(w), "redo")
    run(w, 1)
    var p = w.entity_pose(et).then(w.entity_local_pose(es))
    s.check(p.same(w.entity_pose(es)), "redone: it is where its local pose says")

    # let go: a static one that had been carried
    before = Seen(w)
    reparent(log, w, es, NO_ENTITY)
    after = Seen(w)
    s.check(w.scene.bset.is_static(unpack_body(sign).index()), "let go it is static")
    there_and_back(s, log, w, before, after, "a carried body let go")
    # made dynamic through the scene, which the world takes note of in the next tick
    var at_truck = w.entity_local_pose(es)
    for ticks in [0, 1, 20]:
        var when = " (" + String(ticks) + " ticks)"
        before = Seen(w)
        log.begin(w, "dynamic")
        log.touch(w, sign)
        w.scene.set_dynamic(unpack_body(sign))
        log.commit(w)
        if ticks == 0:
            there_and_back(s, log, w, before, Seen(w), "a carried body made dynamic")
        else:
            run(w, ticks)
            s.check(log.undo(w), "undo" + when)
        for k in range(2):
            s.check(w.ents.follows(w.ents.unpack(es), w.scene.bset) and w.scene.bset.is_kinematic(unpack_body(sign).index()), "it follows again" + when)
            w.teleport(truck, Vec3(Real(k), 7, 9, 0), turn(0.2))
            s.check(w.entity_pose(et).then(at_truck).same(w.entity_pose(es)), "and goes along with the truck" + when)
            run(w, 5)
    # to another parent, and the first one is moved meanwhile
    var pole = w.spawn_entity(NO_ENTITY, Vec3(0, 5, 0, 0), turn(1))
    reparent(log, w, es, pole)
    w.teleport(truck, Vec3(0, 8, 0, 0), turn(0.7))
    s.check(log.undo(w), "undo")
    p = w.entity_pose(et).then(w.entity_local_pose(es))
    s.check(w.entity_parent(es) == et and p.same(w.entity_pose(es)), "back on the truck, where that is now")
    run(w, 1)
    p = w.entity_pose(et).then(w.entity_local_pose(es))
    s.check(p.same(w.entity_pose(es)), "and a tick later too")


def on_place(mut w: EmbedWorld, e: Int64) raises -> Bool:
    """Is a body that follows its parent where its local pose says?"""
    return w.entity_pose(w.entity_parent(e)).then(w.entity_local_pose(e)).same(w.entity_pose(e))


def test_same_tick(mut s: Suite) raises:
    """An undo with no tick since the edit: what follows a parent is where it was, byte for byte, also when it was on its
    way to another place then. What was changed about that since, outside the log, is seen at once."""
    var w = world()
    var truck = w.add_box(Vec3(0, 5, 10, 0), Vec3(2, 0.5, 1, 0), 1, False)
    w.set_kinematic(truck)
    var et = w.entity_of(truck)
    var lamp = List[Int64]()
    for k in range(4):
        lamp.append(w.entity_of(w.add_box(Vec3(Real(k), 6, 10, 0), Vec3(0.1, 0.1, 0.1, 0), 0, True)))
    for k in range(3):
        w.set_entity_parent(lamp[k], et)
    run(w, 3)
    var log = UndoLog()

    def move(mut log: UndoLog, mut w: EmbedWorld, truck: Int64, to: Vec3, below: Bool) raises:
        log.begin(w, "move the truck")
        log.touch(w, truck, below)
        w.teleport(truck, to, turn(0.7))
        log.commit(w)

    var before = Seen(w)
    move(log, w, truck, Vec3(7, 5, 0, 0), False)
    var after = Seen(w)
    s.check(on_place(w, lamp[0]) and w.entity_pose(lamp[0]).pos[0] == 7, "the lamps came along")
    there_and_back(s, log, w, before, after, "lamps that were not named")

    w.set_entity_local_pose(lamp[0], Vec3(0, 2, 0, 0), ID)
    before = Seen(w)
    s.check(not on_place(w, lamp[0]), "lamp 0 gets to its new place in the next tick")
    move(log, w, truck, Vec3(0, 9, 0, 0), True)
    after = Seen(w)
    there_and_back(s, log, w, before, after, "a lamp on its way")

    var was = w.entity_pose(lamp[0])
    _ = log.redo(w)
    w.set_entity_local_pose(lamp[1], Vec3(1, 3, 0, 0), ID)
    w.set_entity_parent(lamp[3], et)
    s.check(log.undo(w) and w.state(truck).pos[1] == 5, "the truck is back")
    s.check(w.entity_pose(lamp[0]).same(was), "lamp 0 is still on its way")
    s.check(on_place(w, lamp[1]) and w.entity_pose(lamp[1]).pos[1] == 8, "lamp 1 was given another place since: it is there")
    s.check(on_place(w, lamp[2]), "lamp 2 is where it was")
    s.check(on_place(w, lamp[3]), "lamp 3 was put on the truck since: it came along")
    w.set_entity_local_pose(lamp[2], Vec3(2, 4, 0, 0), ID)
    s.check(log.redo(w) and w.state(truck).pos[1] == 9, "redo")
    s.check(on_place(w, lamp[1]) and on_place(w, lamp[2]) and on_place(w, lamp[3]), "all lamps are where they belong now")
    s.check(w.entity_pose(lamp[2]).pos[1] == 13, "lamp 2 too, which was given another place after the undo")


def test_moved(mut s: Suite) raises:
    """Poses: what follows a parent goes back with it, at once, wherever the parent is by then."""
    var w = world()
    var truck = w.add_box(Vec3(0, 5, 10, 0), Vec3(2, 0.5, 1, 0), 1, False)
    w.set_kinematic(truck)
    w.set_velocity(truck, Vec3(3, 0, 0, 0), O)
    var et = w.entity_of(truck)
    var frame = w.spawn_entity(et, Vec3(0, 1, 0, 0), turn(0.2))
    var lamp = w.add_box(Vec3(0, 7, 10, 0), Vec3(0.1, 0.1, 0.1, 0), 0, True)
    var el = w.entity_of(lamp)
    w.set_entity_parent(el, frame)
    run(w, 5)
    var log = UndoLog()
    var before = Seen(w)
    var local = w.entity_local_pose(el)
    log.begin(w, "move the lamp")
    log.touch_entity(w, el)
    w.set_entity_local_pose(el, Vec3(0, 1, 1.5, 0), ID)
    log.commit(w)
    var after = Seen(w)
    there_and_back(s, log, w, before, after, "a local pose, before the next tick")
    _ = log.redo(w)
    var crate = w.add_box(Vec3(1.6, 7.0, 10.7, 0), Vec3(0.1, 0.1, 0.1, 0), 1, False)
    w.scene.set_gravity_scale(unpack_body(crate), 0)
    run(w, 30)
    s.check(w.entity_pose(el).pos[2] > 11, "half a second later the lamp is at its new place on the truck")
    var stood = w.state(crate)
    s.check(log.undo(w), "undo")
    s.check(w.entity_local_pose(el).same(local) and w.entity_pose(el).same(w.entity_pose(frame).then(local)), "it is back at its old place on the truck, at once")
    run(w, 1)
    s.check(w.entity_pose(el).same(w.entity_pose(frame).then(local)), "and stays there")
    s.check(w.state(crate).vel[0] == stood.vel[0], "nothing was pushed on the way")

    # the frame between them, without a body
    log.begin(w, "move the frame")
    log.touch_entity(w, frame)
    w.teleport_entity(frame, Vec3(0, 9, 0, 0), turn(1))
    log.commit(w)
    run(w, 20)
    s.check(log.undo(w), "undo")
    s.check(w.entity_pose(el).same(w.entity_pose(frame).then(local)) and w.entity_local_pose(frame).pos[1] == 1, "an entity without a body goes back, with the body below it")
    # the truck itself, teleported
    before = Seen(w)
    log.begin(w, "move the truck")
    log.touch(w, truck)
    w.teleport(truck, Vec3(-20, 6, 3, 0), turn(2))
    log.commit(w)
    after = Seen(w)
    there_and_back(s, log, w, before, after, "a body with what follows it")
    _ = log.redo(w)
    run(w, 20)
    s.check(log.undo(w) and w.entity_pose(el).same(w.entity_pose(frame).then(local)), "also after 20 ticks")

    # one drag is one step
    var n = log.steps()
    before = Seen(w)
    for i in range(20):
        log.begin(w, "drag", 5)
        log.touch_entity(w, frame)
        w.teleport_entity(frame, Vec3(Real(i) * 0.1, 6, 3, 0), turn(Real(i) * 0.05))
        log.commit(w)
    after = Seen(w)
    s.eqi(log.steps(), n + 1, "20 moves of a drag: one step")
    there_and_back(s, log, w, before, after, "a drag")
    for i in range(3):
        log.begin(w, "drag", 5)
        log.touch_entity(w, frame)
        w.set_entity_local_pose(frame, Vec3(0, Real(1 + i % 2), 0, 0), turn(0.2))
        log.commit(w)
    s.eqi(log.steps(), n, "dragged back to where it started: no step")


def test_groups(mut s: Suite) raises:
    var w = world()
    var g = w.spawn_entity(NO_ENTITY, O, ID)
    var h = w.spawn_entity(NO_ENTITY, O, ID)
    var es = List[Int64]()
    for _ in range(6):
        es.append(w.spawn_entity(NO_ENTITY, O, ID))
        w.add_to_group(es[len(es) - 1], g)
        w.add_to_group(es[len(es) - 1], h)
    var log = UndoLog()
    var before = Seen(w)
    log.begin(w, "leave")
    log.touch_entity(w, es[2])
    w.remove_from_group(es[2], g)
    log.commit(w)
    var after = Seen(w)
    there_and_back(s, log, w, before, after, "a member leaves")
    _ = log.redo(w)
    var late = w.spawn_entity(NO_ENTITY, O, ID)
    w.add_to_group(late, g)
    w.remove_from_group(es[0], g)
    s.check(log.undo(w) and w.group_members(g) == [es[1], es[3], es[2], es[4], es[5], late] or w.group_members(g) == [es[1], es[2], es[3], es[4], es[5], late], "who joined and left since stays so")
    s.check(w.entity_groups(es[2]) == [g, h], "its groups are in the old order")

    # the group itself: named, its members are not
    before = Seen(w)
    log.begin(w, "delete the group")
    log.touch_entity(w, g)
    w.despawn_entity(g)
    log.commit(w)
    after = Seen(w)
    there_and_back(s, log, w, before, after, "a group deleted")
    _ = log.redo(w)
    w.despawn_entity(es[3])
    s.check(log.undo(w), "undo, with a member gone since")
    s.check(w.group_members(g) == [es[1], es[2], es[4], es[5], late] or w.group_members(g) == [es[1], es[4], es[2], es[5], late], "the others are in the group again")
    s.check(w.entity_groups(es[1]) == [g, h], "the group is the first of a member's groups again")

    # the game deletes a group after a member left it: the first of the two, so the place of the other one changes
    log.begin(w, "leave both")
    log.touch_entity(w, es[4])
    w.remove_from_group(es[4], g)
    w.remove_from_group(es[4], h)
    log.commit(w)
    w.despawn_entity(g)
    s.check(log.undo(w) and w.entity_groups(es[4]) == [h] and es[4] in w.group_members(h), "undone it is in the group that is still there")
    var copy = world()
    copy.load(w.save())
    s.check(copy.entity_groups(es[4]) == [h] and copy.hash() == w.hash(), "a copy from its save says the same")
    # the next entity gets the number of the group that is gone: it is another one, with no members
    var k = w.spawn_entity(NO_ENTITY, O, ID)
    s.check(k != g and k & 0xFFFFFFFF == g & 0xFFFFFFFF, "a new entity in the place of the group")
    s.check(len(w.group_members(k)) == 0 and w.entity_groups(es[4]) == [h], "nobody is in it")
    w.add_to_group(es[4], k)
    s.check(w.group_members(k) == [es[4]] and w.entity_groups(es[4]) == [h, k], "and it can be joined")


def test_created(mut s: Suite) raises:
    var w = world()
    var home = w.spawn_entity(NO_ENTITY, Vec3(1, 0, 1, 0), turn(0.3))
    var log = UndoLog()
    var before = Seen(w)
    log.begin(w, "paste")
    var top = w.spawn_entity(home, Vec3(0, 0, 0, 0), ID)
    var a = w.add_box(Vec3(3, 2, 0, 0), ONE, 1, False)
    var b = w.add_box(Vec3(3, 4, 0, 0), ONE, 0, True)
    var c = w.add_sphere(Vec3(3, 5, 0, 0), 0.3, 1, False)
    w.set_entity_parent(w.entity_of(a), top)
    w.set_entity_parent(w.entity_of(b), top)
    w.set_entity_parent(w.entity_of(c), w.entity_of(b))
    var mark = w.spawn_entity(w.entity_of(c), Vec3(0, 1, 0, 0), ID)
    var j = w.add_ball_joint(a, b, Vec3(0, 1, 0, 0), Vec3(0, -1, 0, 0))
    w.set_entity_tags(mark, 9)
    w.add_to_group(home, mark)
    log.created_entity(w, top)
    log.commit(w)
    var after = Seen(w)
    var ec = w.entity_of(c)
    there_and_back(s, log, w, before, after, "a small tree added")
    s.check(not w.entity_alive(top) and not w.entity_alive(mark) and not w.is_alive(c), "the handles are dead")
    s.check(log.redo(w) and w.entity_alive(mark) and w.is_alive(c) and w.entity_of(c) == ec and w.joint_count() == j + 1, "and alive again")

    var guest = w.spawn_entity(NO_ENTITY, O, ID)
    # a body added and its entity, which the world makes by itself: before it is named, after the commit, and in between,
    # where the entity is named too
    for k in range(4):
        var was = Seen(w)
        log.begin(w, "add a box")
        var d = w.add_box(Vec3(8, 2, Real(3 * k), 0), ONE, 1, False)
        if k == 0:
            w.set_entity_tags(w.entity_of(d), 3)
        if k != 1:
            w.set_entity_parent(w.entity_of(d), home)
            w.add_to_group(w.entity_of(d), guest)
        log.created(w, d)
        if k == 3:
            log.begin(w, "inner")
        if k >= 2:
            log.touch_entity(w, w.entity_of(d))
            w.set_entity_tags(w.entity_of(d), 3)
        if k == 3:
            log.commit(w)
        log.commit(w)
        var ed = w.entity_of(d)
        var now = Seen(w)
        there_and_back(s, log, w, was, now, "a body and its entity")
        _ = log.redo(w)
        s.check(w.entity_of(d) == ed, "the same entity again")
        _ = log.undo(w)

    # below it something the log does not know
    w.set_entity_parent(guest, w.entity_of(b))
    s.check(refused(log, w), "something attached below since, outside the log: refused")
    w.set_entity_parent(guest, NO_ENTITY)
    s.check(log.undo(w) and w.entity_alive(guest), "taken away from there: undone")
    # its number is taken by another entity
    var thief = w.spawn_entity(NO_ENTITY, O, ID)
    var more = w.spawn_entity(NO_ENTITY, O, ID)
    s.check(refused(log, w, True), "another entity has the number of one that would come back: refused")
    w.despawn_entity(more)
    w.despawn_entity(thief)
    s.check(log.redo(w) and w.entity_alive(top) and w.entity_alive(mark), "that one gone: redone")
    s.check(not w.entity_alive(thief) and not w.entity_alive(more), "its handle stays dead")

    # two bodies of a level without entities until now
    var x = EmbedWorld(DT, Vec3(0, -10, 0, 0))
    var lid = x.add_box(Vec3(1, 3, 0, 0), ONE, 0, True)
    var box = x.add_box(Vec3(1, 1, 0, 0), ONE, 1, False)
    var other = UndoLog()
    other.begin(x, "put the lid on")
    other.touch(x, lid)
    x.set_entity_parent(x.entity_of(lid), x.entity_of(box))
    other.commit(x)
    _ = other.undo(x)
    var el = x.entity_of(lid)
    s.check(x.entity_parent(el) == NO_ENTITY and not x.ents.ecs.has[BodyLocal](x.ents.unpack(el)), "the first parent taken back")
    _ = other.redo(x)
    x.teleport(box, Vec3(5, 1, 0, 0), ID)
    s.check(x.entity_parent(el) == x.entity_of(box) and x.state(lid).pos[0] == 5, "and given again: the lid follows")


def test_reuse(mut s: Suite) raises:
    """Acceptance 11: what an edit held by handle works again after the edits that took the handle's number are undone."""
    var w = world()
    var log = UndoLog()
    var a = w.spawn_entity(NO_ENTITY, Vec3(1, 2, 3, 0), ID)
    var friend = w.spawn_entity(NO_ENTITY, O, ID)
    w.add_to_group(friend, a)
    var box = w.add_box(Vec3(3, 2, 0, 0), ONE, 1, False)
    var ea = w.entity_of(box)
    var s0 = Seen(w)
    log.begin(w, "delete both")
    log.touch_entity(w, a)
    log.touch(w, box)
    w.despawn_entity(a)
    w.remove(box)
    log.commit(w)
    var s1 = Seen(w)
    log.begin(w, "add two")
    var ball = w.add_sphere(Vec3(3, 2, 0, 0), 0.4, 1, False)
    var eb = w.entity_of(ball)
    var b = w.spawn_entity(eb, O, ID)
    log.created(w, ball)
    log.created_entity(w, b)
    log.commit(w)
    var s2 = Seen(w)
    s.check((eb & 0xFFFFFFFF) in [a & 0xFFFFFFFF, ea & 0xFFFFFFFF] and unpack_body(ball).index() == unpack_body(box).index(), "two new ones on the old numbers")
    for k in range(3):
        s.check(log.undo(w), "undo")
        is_seen(s, w, s1, "undone: the new ones are gone")
        s.check(log.undo(w), "undo")
        is_seen(s, w, s0, "undone: the old ones are back")
        s.check(w.entity_alive(a) and w.entity_of(box) == ea and w.entity_groups(friend) == [a], "under their old handles")
        s.check(not w.entity_alive(b) and not w.entity_alive(eb) and not w.is_alive(ball), "those of the new ones are dead")
        if k == 1:
            var data = w.save()
            w.load(data)
        s.check(log.redo(w), "redo")
        is_seen(s, w, s1, "redone: the old ones are gone")
        if k == 2:
            var data = w.save()
            w.load(data)
        s.check(log.redo(w), "redo")
        is_seen(s, w, s2, "redone: the new ones are back")
    # numbers given out by the edits that were undone are not given out again
    _ = log.undo(w)
    _ = log.undo(w)
    w.load(w.save())
    w.despawn_entity(a)
    var c = w.spawn_entity(NO_ENTITY, O, ID)
    var d = w.spawn_entity(NO_ENTITY, O, ID)
    s.check(not w.entity_alive(b) and not w.entity_alive(eb) and not w.entity_alive(a) and w.entity_alive(c) and w.entity_alive(d), "no old handle names a new entity")


def test_reshaped(mut s: Suite) raises:
    """A body that is made again under its own handle, which gives it another shape, gets another entity: in the edit, or
    when the world is asked for it later."""
    for later in range(2):
        var name = "another shape under the same handle" + (", its entity made later" if later == 1 else "")
        var w = world()
        var log = UndoLog()
        var lv = Level(w)
        run(w, 5)
        var old = w.entity_of(lv.crate)
        var before = Seen(w)
        log.begin(w, "another shape")
        log.touch(w, lv.crate)
        w.remove_joint(0)
        w.remove_joint(1)
        w.remove(lv.crate)
        w.reserve_slot(lv.crate)
        var ball = w.add_sphere(Vec3(-3, 1.6, 0, 0), 0.4, 1, False)
        if later == 0:
            w.set_entity_parent(w.entity_of(ball), lv.root)
            w.set_entity_tags(w.entity_of(ball), 9)
        log.commit(w)
        s.check(ball == lv.crate and w.entity_of(ball) != old, name + ": the body handle stays, the entity is another")
        there_and_back(s, log, w, before, Seen(w), name)
        s.check(w.entity_of(lv.crate) == old and w.entity_alive(old), name + ": the entity from before is the body's again")


def test_refused(mut s: Suite) raises:
    var w = world()
    var a = w.spawn_entity(NO_ENTITY, O, ID)
    var b = w.spawn_entity(NO_ENTITY, O, ID)
    var c = w.spawn_entity(a, O, ID)
    var log = UndoLog()
    reparent(log, w, c, b)
    w.set_entity_parent(c, NO_ENTITY)
    s.check(refused(log, w), "made a root since, outside the log: refused")
    w.set_entity_parent(c, b)
    w.set_entity_parent(a, c)
    s.check(refused(log, w), "the old parent is below it now: refused, no circle")
    w.set_entity_parent(a, NO_ENTITY)
    w.despawn_entity(a)
    s.check(refused(log, w), "the old parent is gone: refused")

    var w2 = world()
    var log2 = UndoLog()
    var p = w2.spawn_entity(NO_ENTITY, O, ID)
    var q = w2.spawn_entity(p, O, ID)
    despawn(log2, w2, q)
    w2.despawn_entity(p)
    s.check(refused(log2, w2), "the parent of a deleted entity is gone: refused")

    # a kinematic body follows its parent, which lets it go outside the log
    var w3 = world()
    var log3 = UndoLog()
    var r = w3.spawn_entity(NO_ENTITY, O, ID)
    var box = w3.add_box(Vec3(0, 3, 0, 0), ONE, 1, False)
    var eb = w3.entity_of(box)
    w3.set_entity_parent(eb, r)
    log3.begin(w3, "kinematic")
    log3.touch(w3, box)
    w3.set_kinematic(box)
    log3.commit(w3)
    s.check(w3.ents.ecs.has[BodyLocal](w3.ents.unpack(eb)), "made kinematic it follows its parent")
    var after = Seen(w3)
    s.check(log3.undo(w3) and w3.scene.bset.is_dynamic(1) and not w3.ents.ecs.has[BodyLocal](w3.ents.unpack(eb)), "undone it does not")
    s.check(log3.redo(w3), "redo")
    is_seen(s, w3, after, "redone it does")
    _ = log3.undo(w3)
    w3.set_entity_parent(eb, NO_ENTITY)
    s.check(refused(log3, w3, True), "no parent to follow any more: refused")

    # calls that make no sense
    var bad = 0
    var log4 = UndoLog()
    for k in range(8):
        try:
            if k == 0:
                log4.touch_entity(w3, r)
            elif k == 1:
                log4.created_entity(w3, r)
            elif k == 2:
                log4.begin(w3, "x")
                log4.touch_entity(w3, NO_ENTITY)
            elif k == 3:
                log4.created_entity(w3, r + (1 << 32))
            elif k == 4:
                log4.created_entity(w3, r)
                log4.created_entity(w3, r)
            elif k == 5:
                log4.abort(w3)
                bad -= 1
                log4.begin(w3, "outer")
                log4.touch_entity(w3, eb)
                log4.begin(w3, "inner")
                log4.created_entity(w3, eb)
            elif k == 6:
                log4.commit(w3)
                log4.commit(w3)
                _ = w3.spawn_entity(eb, O, ID)
                log4.begin(w3, "half")
                log4.touch_entity(w3, eb, below=False)
                w3.despawn_entity(eb)
                log4.commit(w3)
            else:
                log4.touch(w3, box)
        except:
            bad += 1
    s.eqi(bad, 7, "calls that make no sense raise")
    s.check(log4.depth == 0 and log4.steps() == 0, "and leave no step")


def test_nested(mut s: Suite) raises:
    var w = world()
    var l = Level(w)
    var log = UndoLog()
    var before = Seen(w)
    log.begin(w, "outer")
    log.touch_entity(w, l.lamp)
    w.set_entity_tags(l.lamp, 2)
    var mid = Seen(w)
    log.begin(w, "inner")
    log.touch_entity(w, l.root)
    w.set_entity_parent(l.lamp, l.outside)
    w.add_to_group(l.lamp, l.root)
    w.despawn_entity(l.root)
    var extra = w.spawn_entity(l.lamp, O, ID)
    log.created_entity(w, extra)
    log.abort(w)
    is_seen(s, w, mid, "an inner abort takes back what the inner one did")
    s.check(not w.entity_alive(extra), "what it added is gone")
    log.commit(w)
    var after = Seen(w)
    s.eqi(log.steps(), 1, "the outer one is a step")
    there_and_back(s, log, w, before, after, "with what it did itself")

    log.begin(w, "outer")
    log.begin(w, "inner")
    var tmp = w.spawn_entity(l.root, O, ID)
    log.created_entity(w, tmp)
    log.commit(w)
    log.begin(w, "inner")
    log.touch_entity(w, tmp)
    w.despawn_entity(tmp)
    log.commit(w)
    log.commit(w)
    s.eqi(log.steps(), 0, "made in one inner transaction and deleted in the next: no step")
    log.begin(w, "outer")
    log.begin(w, "inner")
    log.touch_entity(w, w.entity_of(l.lift))
    w.despawn_entity(w.entity_of(l.lift))
    log.commit(w)
    log.begin(w, "inner")
    log.touch_entity(w, l.lamp)
    w.set_entity_parent(l.lamp, NO_ENTITY)
    log.commit(w)
    log.commit(w)
    after = Seen(w)
    there_and_back(s, log, w, before, after, "two inner ones, one step")
    log.begin(w, "outer")
    log.touch_entity(w, l.top)
    log.begin(w, "inner")
    log.touch_entity(w, l.lamp)
    w.despawn_entity(l.lamp)
    log.commit(w)
    w.despawn_entity(l.top)
    log.abort(w)
    is_seen(s, w, before, "the outer abort takes back all")
    s.check(len(w.ents.ecs.rels.watches) == 0, "no transaction is left watching")


def test_layer(mut s: Suite) raises:
    """The entities of a world exist from the first call that needs them."""
    var w = world()
    var a = w.add_box(Vec3(0, 2, 0, 0), ONE, 1, False)
    var b = w.add_box(Vec3(3, 2, 0, 0), ONE, 1, False)
    var before = w.save()
    var log = UndoLog()
    log.begin(w, "tags")
    log.touch(w, a)
    w.set_entity_tags(w.entity_of(a), 4)
    log.commit(w)
    s.check(log.steps() == 1 and log.undo(w) and w.save() == before, "the first tag of a world undone: the save is the one from before")
    s.check(log.redo(w) and w.entity_tags(w.entity_of(a)) == 4 and log.undo(w) and w.save() == before, "redone, undone")

    var v = world()
    a = v.add_box(Vec3(0, 2, 0, 0), ONE, 1, False)
    b = v.add_box(Vec3(3, 2, 0, 0), ONE, 1, False)
    var vlog = UndoLog()
    vlog.begin(v, "delete a")
    vlog.touch(v, a)
    v.remove(a)
    vlog.commit(v)
    vlog.begin(v, "add c")
    var c = v.add_sphere(Vec3(6, 2, 0, 0), 0.5, 1, False)
    vlog.created(v, c)
    vlog.commit(v)
    s.check(not v.ents.on, "two edits without entities")
    var eb = v.entity_of(b)
    v.set_entity_tags(eb, 1)
    var ec = v.entity_of(c)
    for _ in range(2):
        s.check(vlog.undo(v) and not v.is_alive(c) and not v.entity_alive(ec), "undone with entities: the ball and its entity are gone")
        s.check(vlog.undo(v) and v.is_alive(a) and v.entity_of(b) == eb, "the box is back")
        var ea = v.entity_of(a)
        s.check(vlog.redo(v) and not v.entity_alive(ea) and vlog.redo(v) and v.entity_of(c) == ec, "redone: the ball has its entity again")
        s.eqi(v.entity_count(), 3, "one per body")


def test_large(mut s: Suite) raises:
    """20000 members, 20000 children, a chain of 3000: a delete and its undo walk each list once."""
    var w = world()
    var g = w.spawn_entity(NO_ENTITY, O, ID)
    var p = w.spawn_entity(NO_ENTITY, O, ID)
    for _ in range(20000):
        w.add_to_group(w.spawn_entity(p, O, ID), g)
    var x = p
    for _ in range(3000):
        x = w.spawn_entity(x, Vec3(0, 0.001, 0, 0), ID)
    var kids = w.entity_children(p)
    var log = UndoLog()
    despawn(log, w, p)
    s.check(w.entity_count() == 2 and len(w.group_members(g)) == 0, "all gone")
    s.check(log.undo(w) and w.entity_children(p) == kids and w.entity_alive(x), "all back, in order")
    s.check(w.group_members(g) == List(kids[:20000]), "the members too")
    s.check(log.redo(w) and w.entity_count() == 2 and log.undo(w) and w.entity_count() == 23003, "again")


def pick(mut rng: SplitMix64, es: List[Int64]) -> Int64:
    return es[range_i(rng, 0, len(es))]


def random_edit(mut w: EmbedWorld, mut log: UndoLog, mut rng: SplitMix64) raises:
    var es = w.entities()
    var e = pick(rng, es)
    var o = pick(rng, es)
    var body = w.body_of(e)
    var k = range_i(rng, 0, 13)
    var place = Vec3(Real(range_i(rng, -40, 40)) * 0.25, Real(range_i(rng, 4, 40)) * 0.25, Real(range_i(rng, -40, 40)) * 0.25, 0)
    var rot = turn(Real(range_i(rng, 0, 60)) * 0.1)
    if k <= 1:
        var h = w.add_box(place, Vec3(0.2, 0.3, 0.4, 0), 1, range_i(rng, 0, 2) == 0)
        if range_i(rng, 0, 2) == 0 and w.scene.bset.is_dynamic(unpack_body(h).index()):
            w.set_kinematic(h)
        log.created(w, h)
        if range_i(rng, 0, 2) == 0:
            w.set_entity_parent(w.entity_of(h), e)
    elif k == 2:
        log.created_entity(w, w.spawn_entity(e if range_i(rng, 0, 3) > 0 else NO_ENTITY, place, rot))
    elif k == 3:
        if len(es) > 6:
            log.touch_entity(w, e)
            w.despawn_entity(e)
            if len(w.entities()) == 0:
                log.created_entity(w, w.spawn_entity(NO_ENTITY, place, rot))
    elif k <= 5:
        log.touch_entity(w, e)
        try:
            w.set_entity_parent(e, o)
        except:
            w.set_entity_parent(e, NO_ENTITY)
    elif k == 6:
        log.touch_entity(w, e)
        w.set_entity_tags(e, UInt64(range_i(rng, 0, 4)))
        w.set_persistent(e, range_i(rng, 0, 2) == 0)
    elif k <= 8:
        log.touch_entity(w, e, below=False)
        if e != o and k == 7:
            w.add_to_group(e, o)
        for g in w.entity_groups(e):
            if k == 8 and range_i(rng, 0, 2) == 0:
                w.remove_from_group(e, g)
    elif k <= 10:
        log.touch_entity(w, e)
        w.teleport_entity(e, place, rot)
    elif body < 0 or w.ents.ecs.has[BodyLocal](w.ents.unpack(e)):
        log.touch_entity(w, e)
        w.set_entity_local_pose(e, place, rot)
    else:
        log.touch(w, body)
        w.scene.set_friction(unpack_body(body).index(), Real(range_i(rng, 1, 9)) * 0.1)
        if range_i(rng, 0, 2) == 0 and w.scene.bset.is_dynamic(unpack_body(body).index()):
            w.set_kinematic(body)


def test_random(mut s: Suite) raises:
    """Random edits, some of them nested and taken back at once; every state on the way back and forth is the one that was
    recorded there."""
    var bad = 0
    var first = String()
    var steps = 0
    for seed in range(40):
        var rng = SplitMix64(UInt64(1000 + seed))
        var w = world()
        var log = UndoLog()
        for _ in range(4):
            _ = w.spawn_entity(NO_ENTITY, O, ID)
        var seen = List[Seen]()
        seen.append(Seen(w))
        for i in range(30):
            log.begin(w, String(i))
            for _ in range(range_i(rng, 1, 4)):
                random_edit(w, log, rng)
            if range_i(rng, 0, 3) == 0:
                var mid = Seen(w)
                log.begin(w, "inner")
                for _ in range(3):
                    random_edit(w, log, rng)
                log.abort(w)
                var d = Seen(w).differs(mid)
                if d != "":
                    bad += 1
                    if first == "":
                        first = "abort, seed " + String(seed) + ", edit " + String(i) + ": " + d
            log.commit(w)
            while len(seen) > log.steps():
                _ = seen.pop()
            seen.append(Seen(w))
            steps += 1
        var at = log.steps()
        for _ in range(3 * at):
            var back = range_i(rng, 0, 5) > 1
            if (back and at == 0) or (not back and at == len(seen) - 1):
                continue
            _ = log.undo(w) if back else log.redo(w)
            at += -1 if back else 1
            var d = Seen(w).differs(seen[at])
            if d != "":
                bad += 1
                if first == "":
                    first = "seed " + String(seed) + ", to state " + String(at) + ": " + d
    s.check(bad == 0, String(steps) + " random transactions back and forth" + (String() if bad == 0 else " [" + String(bad) + " wrong; " + first + "]"))


def test_behind(mut s: Suite) raises:
    """A body removed through the scene: its entity, and what is below that, goes when the world looks at them next."""
    var w = world()
    var h = w.add_box(Vec3(0, 2, 0, 0), ONE, 1, False)
    var log = UndoLog()
    log.begin(w, "swap")
    log.touch(w, h)  # named before the world has any entity
    var mark = w.spawn_entity(w.entity_of(h), O, ID)
    log.created_entity(w, mark)
    w.scene.remove_body(unpack_body(h))
    log.commit(w)
    s.check(not w.entity_alive(mark) and w.entity_count() == 1, "a mark made below a body goes with it, in one transaction")
    s.check(log.undo(w) and w.is_alive(h) and w.entity_count() == 2, "undone: the body is back, without the mark")
    s.check(log.redo(w) and not w.is_alive(h) and w.entity_count() == 1, "redone: it is gone")

    # the same after the commit
    w = world()
    var a = w.add_box(Vec3(0, 2, 0, 0), ONE, 1, False)
    var b = w.spawn_entity(NO_ENTITY, O, ID)
    var c = w.spawn_entity(w.entity_of(a), O, ID)
    log = UndoLog()
    reparent(log, w, c, b)
    w.scene.remove_body(unpack_body(a))
    var raised = False
    try:
        _ = log.undo(w)
    except:
        raised = True
    s.check(raised and w.entity_alive(c) and w.entity_parent(c) == b, "the body of the old parent is gone: refused")

    w = world()
    log = UndoLog()
    log.begin(w, "add")
    a = w.add_box(Vec3(0, 2, 0, 0), ONE, 1, False)
    log.created(w, a)
    log.commit(w)
    var on = w.add_box(Vec3(0, 4, 0, 0), ONE, 1, False)
    w.set_entity_parent(w.entity_of(on), w.entity_of(a))
    w.scene.remove_body(unpack_body(on))
    s.check(log.undo(w) and not w.is_alive(a), "a body put below an added one and removed again is not in the way")


def test_frames(mut s: Suite) raises:
    """Two parents at one place: the numbers of a child stay the same when it goes from one to the other."""
    var w = world()
    var a = w.spawn_entity(NO_ENTITY, O, ID)
    var b = w.spawn_entity(NO_ENTITY, O, ID)
    var sign = w.add_box(Vec3(0, 2, 0, 0), ONE, 0, True)
    var e = w.entity_of(sign)
    w.set_entity_parent(e, a)
    var log = UndoLog()
    reparent(log, w, e, b)
    w.teleport_entity(b, Vec3(10, 0, 0, 0), ID)
    run(w, 2)
    s.check(w.state(sign).pos[0] == 10, "the new parent moves on")
    s.check(log.undo(w) and w.state(sign).pos[0] == 0 and on_place(w, e), "undone the child is where the old one is, at once")

    # attached before the world had entities
    var x = EmbedWorld(DT, O)
    var lid = x.add_box(Vec3(1, 3, 0, 0), ONE, 0, True)
    var box = x.add_box(Vec3(1, 1, 0, 0), ONE, 1, False)
    log = UndoLog()
    log.begin(x, "put the lid on")
    log.touch(x, lid)
    x.set_entity_parent(x.entity_of(lid), x.entity_of(box))
    log.commit(x)
    x.set_velocity(box, Vec3(60, 0, 0, 0), O)
    run(x, 3)
    s.check(abs(x.state(lid).pos[0] - 4) < 0.01, "the lid goes along with the box")
    s.check(log.undo(x) and x.state(lid).pos[0] == 1 and x.scene.bset.is_static(0), "undone it is where it was, and static")


def test_numbers(mut s: Suite) raises:
    """The numbers of the entities: which are free and in which order, and which were given out."""
    var w = world()
    var es = List[Int64]()
    for _ in range(3):
        es.append(w.spawn_entity(NO_ENTITY, O, ID))
    var log = UndoLog()
    log.begin(w, "delete three")
    for e in es:
        log.touch_entity(w, e)
    for k in [1, 2, 0]:
        w.despawn_entity(es[k])
    log.commit(w)
    var free = w.ents.ecs.backend.free_ids.copy()
    s.check(log.undo(w) and log.redo(w), "three entities named in one order and deleted in another")
    s.check(len(free) == 3 and w.ents.ecs.backend.free_ids == free, "redone, the next ones get the numbers in the same order")

    w = world()
    _ = w.entities()
    var early = w.save()
    var late = w.spawn_entity(NO_ENTITY, O, ID)
    log = UndoLog()
    despawn(log, w, late)
    w.load(early)
    s.check(refused(log, w), "a world in which the entity has not been made yet: refused")

    w = world()
    var a = w.spawn_entity(NO_ENTITY, O, ID)
    log = UndoLog()
    despawn(log, w, a)
    var b = w.spawn_entity(NO_ENTITY, O, ID)
    w.despawn_entity(b)
    s.check(log.undo(w) and (a & 0xFFFFFFFF) == (b & 0xFFFFFFFF), "an entity is back, a later one had its number")
    w.set_persistent(a, True)
    _ = w.clear_level()
    for _ in range(4):
        _ = w.spawn_entity(NO_ENTITY, O, ID)
    s.check(not w.entity_alive(a) and not w.entity_alive(b), "in the next level neither handle names an entity")

    w = world()
    var old = w.add_box(Vec3(0, 2, 0, 0), ONE, 1, False)
    _ = w.entity_of(old)
    w.remove(old)
    var new = w.add_box(Vec3(0, 2, 0, 0), ONE, 1, False)
    _ = w.entity_of(new)
    s.check(unpack_body(old).slot == unpack_body(new).slot, "a body in the slot of an older one")
    s.check(w.ents.entity_of(unpack_body(old)).id < 0 and w.ents.entity_of(unpack_body(new)).id > 0, "the entity there is not the older one's")


def test_members(mut s: Suite) raises:
    var w = world()
    var g = w.spawn_entity(NO_ENTITY, O, ID)
    var es = List[Int64]()
    for k in range(3):
        es.append(w.spawn_entity(NO_ENTITY, O, ID))
        w.add_to_group(es[k], g)
    var log = UndoLog()
    log.begin(w, "to the end")
    log.touch_entity(w, es[0])
    w.remove_from_group(es[0], g)
    w.add_to_group(es[0], g)
    log.commit(w)
    s.check(w.group_members(g) == [es[1], es[2], es[0]], "a member moved to the end of its group")
    w.remove_from_group(es[0], g)
    s.check(log.undo(w) and w.group_members(g) == [es[1], es[2]] and len(w.entity_groups(es[0])) == 0, "the game took it out since: undone it stays out")

    log.begin(w, "leave")
    log.touch_entity(w, es[1])
    w.remove_from_group(es[1], g)
    log.commit(w)
    w.despawn_entity(g)
    s.check(log.undo(w) and len(w.entity_groups(es[1])) == 0, "the group itself is gone since: undone without it")


def test_hold(mut s: Suite) raises:
    """What the game does to the body of a child meanwhile."""
    for ticks in [0, 2]:
        var when = " (" + String(ticks) + " ticks)"
        var w = world()
        var p = w.spawn_entity(NO_ENTITY, O, ID)
        var box = w.add_box(Vec3(0, 3, 0, 0), ONE, 1, False)
        var e = w.entity_of(box)
        w.set_entity_parent(e, p)
        var log = UndoLog()
        reparent(log, w, e, NO_ENTITY)
        w.set_kinematic(box)
        run(w, ticks)
        s.check(log.undo(w) and w.entity_parent(e) == p, "a dynamic child let go, made kinematic by the game, and back" + when)
        w.teleport_entity(p, Vec3(4, 0, 0, 0), ID)
        run(w, 1)
        s.check(w.state(box).pos[0] == 4, "...follows its parent, as a kinematic child does" + when)

    var w = world()
    var truck = w.add_box(Vec3(0, 5, 10, 0), Vec3(2, 0.5, 1, 0), 1, False)
    w.set_kinematic(truck)
    w.set_velocity(truck, Vec3(3, 0, 0, 0), O)
    var et = w.entity_of(truck)
    var v: List[Real] = [-1, 1, -1, 1, 1, -1, 1, 1, 1, -1, 1, 1]
    var still = QuatBody6(Vec3(0, 5, 10, 0), ID, O, O, Inertia3.box(1, 1, 1, 1))
    for k in range(4):
        v[3 * k + 2] += 10
        v[3 * k + 1] += 5
    var deck = pack_body(w.scene.add_trimesh(still^, v, [0, 2, 1, 0, 3, 2]))
    var sign = w.add_box(Vec3(0, 6, 10, 0), Vec3(0.1, 0.1, 0.1, 0), 0, True)
    var lamp = w.add_box(Vec3(1, 6, 10, 0), Vec3(0.1, 0.1, 0.1, 0), 0, True)
    for h in [deck, sign, lamp]:
        w.set_entity_parent(w.entity_of(h), et)
    run(w, 3)
    var was = w.scene.colliders.meshes[0].v.copy()
    var log = UndoLog()
    log.begin(w, "move the truck")
    log.touch(w, truck, below=False)
    w.teleport(truck, Vec3(0, 9, 0, 0), turn(0.7))
    log.commit(w)
    w.scene.freeze(unpack_body(lamp))
    var moved = w.scene.colliders.meshes[0].v != was
    s.check(moved and log.undo(w) and w.scene.colliders.meshes[0].v == was, "a mesh on the truck: its vertices go back with it, at once")
    s.check(on_place(w, w.entity_of(sign)) and w.state(lamp).pos[1] == 10, "a lamp that the game froze meanwhile stays where it is")
    w.scene.unfreeze(unpack_body(lamp))
    run(w, 1)
    s.check(on_place(w, w.entity_of(lamp)), "and goes to its place when it is let go")

    # thrown off the truck and caught elsewhere, all in one tick
    w.scene.set_dynamic(unpack_body(sign))
    w.teleport(sign, Vec3(9, 7, 10, 0), ID)
    w.set_kinematic(sign)
    var x = w.state(truck).pos[0]
    run(w, 1)
    s.check(on_place(w, w.entity_of(sign)) and abs(w.state(sign).pos[0] - 9 - (w.state(truck).pos[0] - x)) < 1e-4, "made kinematic it follows from where it is")

    # its slot is given to another body
    despawn(log, w, w.entity_of(lamp))
    _ = log.undo(w)
    run(w, 1)
    _ = log.redo(w)
    var post = w.add_box(Vec3(-20, 1, 0, 0), ONE, 0, True)
    run(w, 5)
    s.check(unpack_body(post).slot == unpack_body(lamp).slot and w.state(post).pos[0] == -20, "a post in the slot of a lamp whose deletion was redone stands still")


def test_same_tick_more(mut s: Suite) raises:
    var labels: List[String] = ["its place on the truck changed", "a tick ran", "its new parent moved"]
    for k in range(3):
        var w = world()
        var truck = w.add_box(Vec3(0, 5, 10, 0), Vec3(2, 0.5, 1, 0), 1, False)
        w.set_kinematic(truck)
        var et = w.entity_of(truck)
        var lamp = w.entity_of(w.add_box(Vec3(0, 6, 10, 0), Vec3(0.1, 0.1, 0.1, 0), 0, True))
        w.set_entity_parent(lamp, et)
        var pole = w.spawn_entity(NO_ENTITY, Vec3(0, 5, 0, 0), turn(1))
        run(w, 3)
        var log = UndoLog()
        if k < 2:
            w.set_entity_local_pose(lamp, Vec3(0, 2, 0, 0), ID)  # it gets there in the next tick
            log.begin(w, "move the truck")
            log.touch(w, truck)
            w.teleport(truck, Vec3(0, 9, 0, 0), turn(0.7))
            log.commit(w)
        else:
            reparent(log, w, lamp, pole)
        if k == 0:
            w.set_entity_local_pose(lamp, Vec3(0, 3, 0, 0), ID)
        elif k == 1:
            run(w, 1)
        else:
            w.teleport_entity(pole, Vec3(7, 5, 0, 0), turn(2))
        s.check(log.undo(w) and w.entity_parent(lamp) == et and on_place(w, lamp), "a lamp, " + labels[k] + " since: undone it is on the truck, at once")


def main() raises:
    var s = Suite("undo_entities")
    test_delete(s)
    test_fields(s)
    test_parents(s)
    test_followers(s)
    test_same_tick(s)
    test_moved(s)
    test_groups(s)
    test_created(s)
    test_reuse(s)
    test_reshaped(s)
    test_refused(s)
    test_nested(s)
    test_layer(s)
    test_large(s)
    test_behind(s)
    test_frames(s)
    test_numbers(s)
    test_members(s)
    test_hold(s)
    test_same_tick_more(s)
    test_random(s)
    s.finish()
