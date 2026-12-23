# tier: integration
"""Events that climb the hierarchy, tags and groups (ROADMAP 17.97, slice 4; docs/design/17.97-hierarchy-levels.md
"切片 4 的做法").

An event goes to its target, then to each ancestor up to the root, then to the world (`NO_ENTITY`), until a handler
stops it. The expected deliveries are worked out here from `entity_parent` and the tick's contact list, never stored."""

from harness.runner import Suite
from geometry.vec import Real, Vec3
from geometry.quat import Quat
from scheduler.rng import XorShift64
from embed.entities import NO_ENTITY, EV_SENT
from embed.world import EmbedWorld, EVENT_BEGAN, EVENT_STAY, EVENT_ENDED

comptime ID = Quat(0, 0, 0, 1)
comptime ZERO = Vec3(0, 0, 0, 0)
comptime ALL_KINDS = 7


@fieldwise_init
struct Got(Copyable, ImplicitlyCopyable, Movable):
    var target: Int64
    var at: Int64
    var other: Int64
    var kind: Int
    var code: Int64
    var value: Int64

    def same(self, o: Self) -> Bool:
        return (
            self.target == o.target and self.at == o.at and self.other == o.other and self.kind == o.kind
            and self.code == o.code and self.value == o.value
        )


def _world() raises -> EmbedWorld:
    var w = EmbedWorld(1.0 / 60.0, Vec3(0, -9.81, 0, 0))
    _ = w.add_box(Vec3(0, -0.5, 0, 0), Vec3(50, 0.5, 50, 0), 0.0, True)
    return w^


def _tick(mut w: EmbedWorld) raises:
    _ = w.ticks_due(0.0)
    w.physics_tick()


def _drain(mut w: EmbedWorld, kinds: Int = ALL_KINDS, stop_at: Int64 = -2) raises -> List[Got]:
    """Every delivery of this tick; the handler of `stop_at` stops what reaches it."""
    var out = List[Got]()
    var walk = w.entity_events(kinds)
    while w.next_event(walk):
        out.append(Got(walk.ev.target, walk.at, walk.ev.other, walk.ev.kind, walk.ev.code, walk.ev.value))
        if walk.at == stop_at:
            walk.stop()
    return out^


def _path(w: EmbedWorld, e: Int64) raises -> List[Int64]:
    var out = List[Int64]()
    var x = e
    while x != NO_ENTITY:
        out.append(x)
        x = w.entity_parent(x)
    out.append(NO_ENTITY)
    return out^


def _expected(mut w: EmbedWorld, kinds: Int = ALL_KINDS) raises -> List[Got]:
    """The deliveries of this tick's contacts, from the public contact list and `entity_parent`."""
    var out = List[Got]()
    var first = len(w.frame_events) - len(w.tick_events)
    for k in range(len(w.tick_events)):
        var c = w.tick_events[k]
        if (kinds >> Int(c.kind)) & 1 == 0:
            continue
        var a = w.entity_of(c.a) if w.is_alive(c.a) else Int64(-1)
        var b = w.entity_of(c.b) if w.is_alive(c.b) else Int64(-1)
        for side in range(2):
            var t = a if side == 0 else b
            var o = b if side == 0 else a
            if t < 0:
                continue
            for at in _path(w, t):
                out.append(Got(t, at, o, Int(c.kind), c.feat, Int64(first + k)))
    return out^


def _equal(a: List[Got], b: List[Got]) -> Bool:
    if len(a) != len(b):
        return False
    for i in range(len(a)):
        if not a[i].same(b[i]):
            return False
    return True


def _ats(g: List[Got], target: Int64) -> List[Int64]:
    var out = List[Int64]()
    for x in g:
        if x.target == target:
            out.append(x.at)
    return out^


def _is(a: List[Int64], b: List[Int64]) -> Bool:
    if len(a) != len(b):
        return False
    for i in range(len(a)):
        if a[i] != b[i]:
            return False
    return True


def _contacts(mut s: Suite) raises:
    """root > arm > hand (a falling ball): its landing climbs all three."""
    var w = _world()
    var root = w.spawn_entity(NO_ENTITY, ZERO, ID)
    var arm = w.spawn_entity(root, ZERO, ID)
    var ball = w.add_sphere(Vec3(0, 0.3, 0, 0), 0.25, 1.0, False)
    var hand = w.entity_of(ball)
    w.set_entity_parent(hand, arm)
    var floor = w.entity_of(w.bodies()[0])
    var landed = -1
    var right = True
    for t in range(60):
        _tick(w)
        var want = _expected(w)
        var got = _drain(w)
        right = right and _equal(got, want)
        if landed < 0 and len(got) > 0:
            landed = t
            s.check(_is(_ats(got, hand), [hand, arm, root, NO_ENTITY]), "a landing goes hand, arm, root, world")
            s.check(_is(_ats(got, floor), [floor, NO_ENTITY]), "the floor has its own delivery")
            s.check(got[0].kind == EVENT_BEGAN, "the first one is BEGAN")
    s.check(landed >= 0, "the ball lands")
    s.check(right, "60 ticks: deliveries are the contacts in order, side a then b, child to root")

    w.set_velocity(ball, Vec3(0, 5, 0, 0), ZERO)
    var ended = List[Got]()
    for _ in range(5):
        _tick(w)
        for g in _drain(w, 1 << EVENT_ENDED, stop_at=arm):
            ended.append(g)
    s.check(_is(_ats(ended, hand), [hand, arm]), "stopped in the middle: root and world do not get it")
    s.check(_is(_ats(ended, floor), [floor, NO_ENTITY]), "stopping one side leaves the other side alone")

    # kinds left out are not delivered
    for _ in range(90):
        _tick(w)
        for g in _drain(w, 1 << EVENT_BEGAN):
            right = right and g.kind == EVENT_BEGAN
    s.check(right, "only the kinds asked for")


def _shared_ancestor(mut s: Suite) raises:
    var w = _world()
    var car = w.spawn_entity(NO_ENTITY, ZERO, ID)
    var a = w.entity_of(w.add_box(Vec3(0, 0.5, 0, 0), Vec3(0.5, 0.5, 0.5, 0), 1.0, False))
    var b = w.entity_of(w.add_box(Vec3(0, 1.5, 0, 0), Vec3(0.5, 0.5, 0.5, 0), 1.0, False))
    w.set_entity_parent(a, car)
    w.set_entity_parent(b, car)
    _tick(w)
    var from_a = 0
    var from_b = 0
    for g in _drain(w, 1 << EVENT_BEGAN):
        if g.at == car and g.target == a and g.other == b:
            from_a += 1
        if g.at == car and g.target == b and g.other == a:
            from_b += 1
    s.check(from_a == 1 and from_b == 1, "two parts of one car touch: the car hears each side once")


def _sent(mut s: Suite) raises:
    var w = _world()
    var root = w.spawn_entity(NO_ENTITY, ZERO, ID)
    var kid = w.spawn_entity(root, ZERO, ID)
    w.send_event(kid, 7, 70)
    w.send_event(root, 8, -80)
    _tick(w)
    var got = _drain(w)
    s.check(
        _equal(
            got,
            [
                Got(kid, kid, -1, EV_SENT, 7, 70), Got(kid, root, -1, EV_SENT, 7, 70), Got(kid, NO_ENTITY, -1, EV_SENT, 7, 70),
                Got(root, root, -1, EV_SENT, 8, -80), Got(root, NO_ENTITY, -1, EV_SENT, 8, -80),
            ],
        ),
        "sent events arrive in the order sent, each from child to world",
    )
    s.check(len(_drain(w)) == 0, "an event is delivered once")

    # a handler that answers every event: the answer waits for the next tick, so a tick always ends
    w.send_event(kid, 1, 0)
    var per_tick = List[Int]()
    for _ in range(5):
        _tick(w)
        var n = 0
        var walk = w.entity_events(0)
        while w.next_event(walk):
            n += 1
            if walk.at == walk.ev.target:
                w.send_event(root if walk.at == kid else kid, 1, walk.ev.value + 1)
        per_tick.append(n)
    s.check(per_tick[0] == 3 and per_tick[1] == 2 and per_tick[2] == 3 and per_tick[4] == 3, "answers arrive one tick later")

    var gone = w.spawn_entity(NO_ENTITY, ZERO, ID)
    _ = _drain(w)
    w.send_event(gone, 3, 0)
    w.despawn_entity(gone)
    var reused = w.spawn_entity(NO_ENTITY, ZERO, ID)
    s.check(len(_drain(w)) == 0 and reused != gone, "an event to an entity that is gone is dropped, also when its id is used again")
    var refused = 0
    for bad in [gone, Int64(-1), Int64(1 << 40)]:
        try:
            w.send_event(bad, 1, 0)
        except:
            refused += 1
    s.check(refused == 3, "sending to a dead or unknown handle is refused")


def _changes_while_delivering(mut s: Suite) raises:
    """The path is the one at the start of the event."""
    for what in range(4):
        var w = _world()
        var root = w.spawn_entity(NO_ENTITY, ZERO, ID)
        var mid = w.spawn_entity(root, ZERO, ID)
        var leaf = w.spawn_entity(mid, ZERO, ID)
        var spare = w.spawn_entity(NO_ENTITY, ZERO, ID)
        w.send_event(leaf, 1, 0)
        w.send_event(leaf, 2, 0)
        var got = List[Got]()
        var walk = w.entity_events(0)
        while w.next_event(walk):
            got.append(Got(walk.ev.target, walk.at, walk.ev.other, walk.ev.kind, walk.ev.code, walk.ev.value))
            if walk.ev.code == 1 and walk.at == leaf:
                if what == 0:
                    w.despawn_entity(leaf)
                elif what == 1:
                    w.despawn_entity(mid)
                elif what == 2:
                    w.despawn_entity(root)
                else:
                    w.set_entity_parent(leaf, spare)
        var one = List[Int64]()
        var two = List[Int64]()
        for g in got:
            (one if g.code == 1 else two).append(g.at)
        if what == 0:
            s.check(_is(one, [leaf, mid, root, NO_ENTITY]) and len(two) == 0, "the target removes itself: its ancestors still hear that event, and no later one")
        elif what == 1:
            s.check(_is(one, [leaf, root, NO_ENTITY]) and len(two) == 0, "a removed ancestor is skipped")
        elif what == 2:
            s.check(_is(one, [leaf, NO_ENTITY]) and len(two) == 0, "the whole tree removed: only the world is left")
        else:
            s.check(_is(one, [leaf, mid, root, NO_ENTITY]) and _is(two, [leaf, spare, NO_ENTITY]), "a new parent counts from the next event on")


def _removed_bodies(mut s: Suite) raises:
    var w = _world()
    var squad = w.spawn_entity(NO_ENTITY, ZERO, ID)
    var arrow = w.add_box(Vec3(0, 0.2, 0, 0), Vec3(0.2, 0.2, 0.2, 0), 1.0, False)
    var ea = w.entity_of(arrow)
    w.set_entity_parent(ea, squad)
    _tick(w)
    var got = List[Got]()
    var walk = w.entity_events(1 << EVENT_BEGAN)
    while w.next_event(walk):
        got.append(Got(walk.ev.target, walk.at, walk.ev.other, walk.ev.kind, walk.ev.code, walk.ev.value))
        if walk.at == ea:
            w.remove(arrow)
    s.check(_is(_ats(got, ea), [ea, squad, NO_ENTITY]), "a body removed by its own handler does not end the event")
    _tick(w)
    var bad = False
    for g in _drain(w):
        bad = bad or g.target == ea or g.other == ea
    s.check(not bad, "the tick after, nothing names the removed body")
    s.check(w.entity_alive(squad), "its parent stays")


def _tags(mut s: Suite) raises:
    var w = _world()
    var top = UInt64(1) << 63
    var a = w.spawn_entity(NO_ENTITY, ZERO, ID)
    var b = w.entity_of(w.add_sphere(Vec3(0, 3, 0, 0), 0.5, 1.0, False))
    var c = w.spawn_entity(a, ZERO, ID)
    s.check(w.entity_tags(a) == 0, "no tags at first")
    w.set_entity_tags(a, 5)
    w.set_entity_tags(b, 4 | top)
    w.set_entity_tags(c, 1)
    s.check(w.entity_tags(b) == (4 | top), "all 64 bits are kept")
    var want4 = List[Int64]()
    for e in w.entities():
        if e == a or e == b:
            want4.append(e)
    s.check(_is(w.entities_tagged(4), want4), "entities with a tag, in id order")
    s.check(_is(w.entities_tagged(5), [a]) and _is(w.entities_tagged(top), [b]), "several tags: all of them")
    s.check(len(w.entities_tagged(2)) == 0, "a tag nobody has")
    var refused = False
    try:
        _ = w.entities_tagged(0)
    except:
        refused = True
    s.check(refused, "no tag at all is refused")
    w.remove(w.body_of(b))
    s.check(len(w.entities_tagged(top)) == 0, "a removed body is not listed, before any tick")
    w.set_entity_tags(a, 0)
    s.check(len(w.entities_tagged(4)) == 0, "tags can be taken off")
    w.despawn_entity(a)
    var again = w.spawn_entity(NO_ENTITY, ZERO, ID)
    s.check(w.entity_tags(again) == 0 and len(w.entities_tagged(1)) == 0, "a reused id starts without tags")


def _groups(mut s: Suite) raises:
    var w = _world()
    var g = w.spawn_entity(NO_ENTITY, ZERO, ID)
    var h = w.spawn_entity(NO_ENTITY, ZERO, ID)
    var m = List[Int64]()
    for i in range(4):
        m.append(w.entity_of(w.add_sphere(Vec3(Real(3 * i), 3, 0, 0), 0.5, 1.0, False)))
    for k in [2, 0, 3, 1]:
        w.add_to_group(m[k], g)
    w.add_to_group(m[0], g)
    w.add_to_group(m[0], h)
    s.check(_is(w.group_members(g), [m[2], m[0], m[3], m[1]]), "members in the order they joined, each once")
    s.check(_is(w.entity_groups(m[0]), [g, h]) and len(w.entity_groups(g)) == 0, "an entity can be in several groups")
    s.check(w.entity_parent(m[0]) == NO_ENTITY and len(w.entity_children(g)) == 0, "a group is not a parent")
    w.remove_from_group(m[0], g)
    w.remove_from_group(m[0], g)
    s.check(_is(w.group_members(g), [m[2], m[3], m[1]]) and _is(w.entity_groups(m[0]), [h]), "leaving one group")
    w.remove(w.body_of(m[3]))
    s.check(_is(w.group_members(g), [m[2], m[1]]), "a member whose body was removed is not listed, before any tick")
    w.despawn_entity(m[2])
    s.check(_is(w.group_members(g), [m[1]]), "a despawned member is gone")
    w.despawn_entity(g)
    s.check(w.entity_alive(m[1]) and len(w.entity_groups(m[1])) == 0, "removing a group keeps its members")
    var refused = 0
    try:
        w.add_to_group(h, h)
    except:
        refused += 1
    try:
        w.add_to_group(m[1], g)
    except:
        refused += 1
    try:
        w.add_to_group(m[2], h)
    except:
        refused += 1
    try:
        _ = w.group_members(g)
    except:
        refused += 1
    s.check(refused == 4, "itself, a dead group, a dead member are refused")


def _saved(mut s: Suite) raises:
    var w = _world()
    _ = w.entities()
    var plain = w.hash()
    var floor = w.entity_of(w.bodies()[0])
    w.set_entity_tags(floor, 9)
    var tagged = w.hash()
    s.check(tagged != plain, "the hash sees a tag")
    w.set_entity_tags(floor, 0)
    s.check(w.hash() == plain, "and not a tag taken off")
    w.send_event(floor, 5, -6)
    s.check(w.hash() != plain, "the hash sees an event on its way")
    _ = _drain(w)
    s.check(w.hash() == plain, "and not a delivered one")

    var g = w.spawn_entity(NO_ENTITY, ZERO, ID)
    var kid = w.spawn_entity(g, ZERO, ID)
    w.add_to_group(floor, g)
    w.add_to_group(kid, g)
    w.set_entity_tags(kid, UInt64(1) << 63)
    w.send_event(kid, Int64.min, Int64.max)
    w.send_event(floor, 2, 3)
    var bytes = w.save()
    var c = EmbedWorld(1.0 / 60.0, Vec3(0, -9.81, 0, 0))
    c.load(bytes)
    s.check(c.hash() == w.hash(), "a loaded world hashes the same")
    s.check(_is(c.group_members(g), [floor, kid]) and c.entity_tags(kid) == UInt64(1) << 63, "groups and tags come back")
    var a = _drain(w)
    s.check(len(a) == 5 and _equal(a, _drain(c)), "events on their way come back in order")
    var refused = 0
    var tried = 0
    for cut in range(1, 40):
        var short = List[UInt8]()
        for i in range(len(bytes) - 8 * cut):
            short.append(bytes[i])
        tried += 1
        var before = c.hash()
        try:
            c.load(short)
        except:
            if c.hash() == before:
                refused += 1
    s.check(refused == tried, "a file cut anywhere in the entity part is refused, the world unchanged")

    var t = w.spawn_entity(NO_ENTITY, ZERO, ID)
    w.send_event(t, 1, 1)
    w.send_event(kid, 2, 2)
    w.despawn_entity(t)
    c.load(w.save())
    s.check(c.hash() == w.hash() and len(c.ents.sent) == 1, "an event on its way to an entity that is gone by then does not stop a load")
    s.check(_equal(_drain(w), _drain(c)), "and is delivered to nobody in both")


def _random(mut s: Suite) raises:
    """300 ticks of a pile whose hierarchy changes all the time, handlers included."""
    var rng = XorShift64.seeded(9)
    var w = _world()
    var live = List[Int64]()
    for i in range(40):
        live.append(w.entity_of(w.add_box(Vec3(Real(i % 5), 0.6 + Real(i // 5), Real(i % 3), 0), Vec3(0.4, 0.4, 0.4, 0), 1.0, False)))
    for _ in range(10):
        live.append(w.spawn_entity(NO_ENTITY, ZERO, ID))
    var right = True
    var total = 0
    var changed = 0
    for t in range(300):
        for _ in range(3):
            var a = live[Int(rng.next_u64() % UInt64(len(live)))]
            var b = live[Int(rng.next_u64() % UInt64(len(live)))]
            if w.entity_alive(a) and w.entity_alive(b):
                try:
                    w.set_entity_parent(a, b if rng.next_u64() % 4 != 0 else NO_ENTITY)
                    changed += 1
                except:
                    pass  # a cycle
        _tick(w)
        var want = _expected(w)
        var got = _drain(w)
        right = right and _equal(want, got)
        total += len(got)
        if t % 50 == 49:
            var x = live[Int(rng.next_u64() % UInt64(len(live)))]
            if w.entity_alive(x):
                w.despawn_entity(x)
                live = w.entities()
    s.check(right and total > 10000 and changed > 300, "a changing pile: every delivery as expected")
    print("  random pile:", total, "deliveries,", changed, "parent changes,", w.entity_count(), "entities left")


def main() raises:
    var s = Suite("entity_events")
    _contacts(s)
    _shared_ancestor(s)
    _sent(s)
    _changes_while_delivering(s)
    _removed_bodies(s)
    _tags(s)
    _groups(s)
    _saved(s)
    _random(s)
    s.finish()
