# tier: component
"""Undo of relation edits (ROADMAP 17.43): `RelationStore.watch`, `changes`, `take` and `put`."""
from ecs.entity import Entity
from ecs.relations import CHILD_OF, ListEntry, MEMBER_OF, RelationStore
from harness.runner import Suite
from scheduler.rng import range_i, SplitMix64

comptime LIKES = 2


def exchange(mut r: RelationStore, gone: List[ListEntry], back: List[ListEntry]) raises:
    var missing = r.take(gone)
    r.put(back, missing)


def text(r: RelationStore) raises -> String:
    """Every edge with its places in both lists and the generations."""
    var out = String()
    for e in r.edges():
        out += String(e.rel) + ":" + String(e.src.id) + "." + String(e.src.gen) + ">" + String(e.dst.id) + "." + String(e.dst.gen)
        out += "@" + String(e.fwd_at) + "," + String(e.rev_at) + " "
    return out^


def edit(mut r: RelationStore, mut gens: List[Int], mut rng: SplitMix64) raises:
    """One random edit; an entity that is cleared comes back with its id and another generation."""
    var n = len(gens)
    var a = Entity(range_i(rng, 0, n), 0)
    var b = Entity(range_i(rng, 0, n), 0)
    a.gen = gens[a.id]
    b.gen = gens[b.id]
    var what = range_i(rng, 0, 12)
    if what < 5:
        r.relate(MEMBER_OF if what < 3 else LIKES, a, b)
    elif what < 8:
        try:
            r.relate(CHILD_OF, a, b)
        except:
            pass  # a cycle
    elif what < 10:
        var rel = range_i(rng, 0, 3)
        for t in r.targets(rel, a):
            r.unrelate(rel, a, t)
            if what == 9:
                r.relate(rel, a, t)  # to the end of the list
            break
    elif what == 10:
        r.clear_entity(a)
        gens[a.id] += 1
    else:
        var gone = List[Entity]()
        for id in range(n):
            if range_i(rng, 0, 3) == 0:
                gone.append(Entity(id, gens[id]))
                gens[id] += 1
        r.clear_entities(gone)


def main() raises:
    var s = Suite("relations_watch")
    test_random(s)
    test_nested(s)
    test_order(s)
    test_others(s)
    test_other_owner(s)
    test_restored(s)
    test_many(s)
    s.finish()


def test_random(mut s: Suite) raises:
    var rng = SplitMix64.seeded(1743)
    var back = 0
    var again = 0
    var same_index = 0
    var touched = 0
    for _ in range(300):
        var n = 2 + range_i(rng, 0, 12)
        var gens = List[Int](length=n, fill=1)
        var r = RelationStore()
        for _ in range(range_i(rng, 0, 50)):
            edit(r, gens, rng)
        var before = text(r)
        var w = r.watch()
        for _ in range(1 + range_i(rng, 0, 20)):
            edit(r, gens, rng)
        var after = text(r)
        var c = r.changes(w)
        r.unwatch(w)
        touched += len(c.before) + len(c.after)
        exchange(r, c.after, c.before)
        if text(r) == before:
            back += 1
        exchange(r, c.before, c.after)
        if text(r) == after:
            again += 1
        # the touch index is right: clearing everyone leaves nothing
        exchange(r, c.after, c.before)
        var all = List[Entity]()
        for id in range(n):
            all.append(Entity(id, 1))
        for e in all:
            r.clear_entity(e)
        if r.is_empty() and len(r.edges()) == 0 and len(r.fwd) == 0 and len(r.rev) == 0:
            same_index += 1
    s.eqi(back, 300, "300 random stretches of edits taken back: every list as it was, from both sides")
    s.eqi(again, 300, "...and done again")
    s.eqi(same_index, 300, "...and no entry is left out of the index that `clear_entity` uses")
    s.check(touched > 3000, "with something to take back")


def test_nested(mut s: Suite) raises:
    var r = RelationStore()
    var group = Entity(0, 0)
    r.relate(MEMBER_OF, Entity(1, 0), group)
    var one = r.watch()
    r.relate(MEMBER_OF, Entity(2, 0), group)
    var two = r.watch()
    r.relate(MEMBER_OF, Entity(3, 0), group)
    r.unrelate(MEMBER_OF, Entity(1, 0), group)
    var inner = r.changes(two)
    s.check(len(inner.before) == 2 and len(inner.after) == 2, "the inner watch has the two edges changed since it began")
    r.unwatch(two)
    var outer = r.changes(one)
    s.check(len(outer.before) == 2 and len(outer.after) == 4, "the outer one has all three")
    exchange(r, inner.after, inner.before)
    var ids = r.sources(MEMBER_OF, group)
    s.check(len(ids) == 2 and ids[0].id == 1 and ids[1].id == 2, "the inner part is taken back alone")
    var rest = r.changes(one)
    s.check(len(rest.before) == 0 and len(rest.after) == 2, "what was taken back is no change for the outer one")
    r.unwatch(one)
    r.relate(MEMBER_OF, Entity(4, 0), group)
    s.eqi(len(r.watches), 0, "nothing is remembered without a watch")
    # taking an edit back is an edit too: a watch that began after it sees it
    var three = r.watch()
    exchange(r, inner.before, inner.after)
    var redone = r.changes(three)
    s.check(len(redone.before) == len(inner.before) and len(redone.after) == len(inner.after), "a watch sees what `take` and `put` change")
    exchange(r, redone.after, redone.before)
    s.check(len(r.changes(three).after) == 0 and len(r.changes(three).before) == 0, "...and can take that back")
    r.unwatch(three)


def test_order(mut s: Suite) raises:
    var r = RelationStore()
    var up = Entity(9, 0)
    for id in range(5):
        r.relate(CHILD_OF, Entity(id, 0), up)
    var w = r.watch()
    r.unrelate(CHILD_OF, Entity(1, 0), up)
    r.relate(CHILD_OF, Entity(1, 0), up)
    var c = r.changes(w)
    r.unwatch(w)
    s.check(len(c.before) == 1 and len(c.after) == 1 and c.before[0].at == 1 and c.after[0].at == 4, "a child attached again moved to the end")
    exchange(r, c.after, c.before)
    var kids = r.sources(CHILD_OF, up)
    s.check(kids[1].id == 1 and kids[4].id == 4 and len(kids) == 5, "it goes back to its place")
    w = r.watch()
    r.unrelate(CHILD_OF, Entity(4, 0), up)
    r.relate(CHILD_OF, Entity(4, 0), up)
    c = r.changes(w)
    r.unwatch(w)
    s.check(len(c.before) == 0 and len(c.after) == 0, "the last one attached again: no change")


def test_others(mut s: Suite) raises:
    var r = RelationStore()
    var group = Entity(100, 0)
    for id in range(6):
        r.relate(MEMBER_OF, Entity(id, 0), group)
    var w = r.watch()
    r.unrelate(MEMBER_OF, Entity(2, 0), group)
    r.unrelate(MEMBER_OF, Entity(4, 0), group)
    r.relate(MEMBER_OF, Entity(4, 0), group)  # moved to the end
    r.relate(MEMBER_OF, Entity(7, 0), group)
    var c = r.changes(w)
    r.unwatch(w)
    # the game, afterwards
    r.relate(MEMBER_OF, Entity(8, 0), group)
    r.relate(MEMBER_OF, Entity(2, 0), group)
    r.unrelate(MEMBER_OF, Entity(4, 0), group)
    r.unrelate(MEMBER_OF, Entity(0, 0), group)
    exchange(r, c.after, c.before)
    var out = String()
    for e in r.sources(MEMBER_OF, group):
        out += String(e.id) + " "
    s.check(out == "1 3 5 8 2 ", "what others joined stays, what they took out stays out, nobody is in twice: " + out)
    var twice = 0
    for id in range(9):
        twice += max(len(r.targets(MEMBER_OF, Entity(id, 0))) - 1, 0)
    s.eqi(twice, 0, "...from the members' side too")


def test_other_owner(mut s: Suite) raises:
    """The group is deleted since and its id given to another one: that list is not the one that was recorded."""
    var r = RelationStore()
    var member = Entity(1, 0)
    var w = r.watch()
    r.relate(MEMBER_OF, member, Entity(5, 0))
    r.relate(MEMBER_OF, Entity(2, 0), Entity(5, 0))
    var c = r.changes(w)
    r.unwatch(w)
    r.clear_entity(Entity(5, 0))
    r.relate(MEMBER_OF, member, Entity(5, 1))
    var now = text(r)
    exchange(r, c.after, c.before)
    var of = r.targets(MEMBER_OF, member)
    var in_it = r.sources(MEMBER_OF, Entity(5, 1))
    s.check(len(of) == 1 and of[0] == Entity(5, 1), "a member of a deleted group joined another one with its id: it stays in that one")
    s.check(len(in_it) == 1 and in_it[0] == member and text(r) == now, "...from the group's side too, and nothing else changed")


def test_restored(mut s: Suite) raises:
    """Taken back in a store that was read from a save, where the relation is not in use any more."""
    var r = RelationStore()
    var member = Entity(1, 0)
    var group = Entity(5, 0)
    r.relate(CHILD_OF, member, Entity(0, 0))
    r.relate(MEMBER_OF, member, group)
    var before = text(r)
    var w = r.watch()
    r.unrelate(MEMBER_OF, member, group)
    var c = r.changes(w)
    var read = RelationStore()
    read.restore(r.edges())
    exchange(read, c.after, c.before)
    s.check(text(read) == before, "the member is back in its group, in a store that did not know the relation")
    read.clear_entity(member)
    s.check(read.is_empty() and len(read.edges()) == 0, "and when it is deleted it leaves the group")


def test_many(mut s: Suite) raises:
    """Everyone leaves and comes back in one pass over the list, not one pass each (20000 members: 4e8 steps)."""
    var r = RelationStore()
    var group = Entity(50000, 0)
    var other = Entity(50001, 0)
    var gone = List[Entity]()
    for id in range(20000):
        r.relate(MEMBER_OF, Entity(id, 0), group)
        r.relate(MEMBER_OF, Entity(id, 0), other)
        if id % 2 == 1:
            gone.append(Entity(id, 0))
    var before = r.edges()
    var w = r.watch()
    r.clear_entities(gone)
    var c = r.changes(w)
    r.unwatch(w)
    exchange(r, c.after, c.before)
    var now = r.edges()
    var same = len(now) == len(before)
    for k in range(len(before)):
        if same:
            same = now[k].src == before[k].src and now[k].dst == before[k].dst and now[k].rev_at == before[k].rev_at and now[k].fwd_at == before[k].fwd_at
    s.check(same, "10000 of the 20000 members of two groups deleted and brought back, every other one")
    s.eqi(len(c.before), 40000, "two entries for each edge")
