# tier: component
"""Undo and redo of component edits and of transactions (ROADMAP 17.43, #83), identical on all six backends.

  1. change: set a component, undo puts the earlier value back, redo the later one; a component the entity did not
     have is absent again after undo.
  2. remove: the component is gone, undo brings back its value, redo removes it again.
  3. merge: three merged changes of one component are one step, and undo returns to the value before the first.
     A change to another component, or to another entity, does not merge.
  4. A transaction is one step: deleting a child and its parent and changing a bystander undo together and redo
     together; nested begins close only at the outermost commit; an empty transaction leaves no step.
  5. A new edit ends the redo chain and releases what the dropped steps held in the graveyard.
  6. Refusals leave the world as it was: undo with a transaction open, undo of a transaction whose deleted entity's
     id was reused (the change in the same transaction is not undone either), change / remove on a dead entity,
     commit with nothing open.
  7. The depth cap counts transactions and releases the graveyard of the dropped ones.
  8. Change tracking sees undo and redo as writes.
  9. Fields: a step holds only the fields the change touched, so undo leaves what something else wrote to the others
     since. Setting the value a component already has records nothing; a merged drag that ends where it began leaves
     no step. A component that is not plain data (it holds a String) is kept as a typed copy, as before.
 10. abort puts back everything since the matching begin and leaves the redo chain; inside another transaction it
     takes back only the inner part.
 11. spawned: undo of a spawn, redo of it with the same handle; "delete a, spawn b on a's id" back and forth.
 12. bytes() is 0 when nothing is held, max_bytes drops the oldest steps and always keeps the last one.
 13. For a history that has another part elsewhere (`embed.history`): two steps made one, a transaction closed without
     a record, the redo chain dropped.
"""

from harness.runner import Suite
from ecs.world import World
from ecs.storage import StorageBackend
from ecs.sparse_backend import SparseSetBackend
from ecs.archetype import ArchetypeBackend
from ecs.bitset_backend import BitsetBackend
from ecs.reactive_backend import ReactiveBackend
from ecs.naive_backend import NaiveBackend
from ecs.chunked_backend import ChunkedBackend
from ecs.component import ComponentType
from ecs.entity import Entity
from ecs.entity_undo import EntityUndo


@fieldwise_init
struct Pos(ComponentType):
    comptime ID: Int = 0
    var x: Int
    var y: Int


@fieldwise_init
struct Link(ComponentType):
    comptime ID: Int = 1
    var parent: Entity


@fieldwise_init
struct Tag(ComponentType):
    comptime ID: Int = 2
    var n: Int


@fieldwise_init
struct Note(ComponentType):
    comptime ID: Int = 3
    var text: String


def b2i(v: Bool) -> Int:
    return 1 if v else 0


def scenario[B: StorageBackend]() raises -> List[Int]:
    var o = List[Int]()
    var w = World[B]()
    var eu = EntityUndo[B, Pos, Link, Tag]()
    var a = w.spawn1(Pos(1, 1))
    var b = w.spawn2(Pos(2, 2), Tag(5))

    # 1. change
    eu.change(w, a, Pos(10, 11))
    o.append(w.get[Pos](a).x)  # 0: 10
    eu.change(w, a, Tag(9))  # a had no Tag
    o.append(b2i(w.has[Tag](a) and w.get[Tag](a).n == 9))  # 1
    o.append(eu.steps())  # 2: 2
    o.append(b2i(eu.undo(w) and not w.has[Tag](a)))  # 3: absent again
    o.append(b2i(eu.undo(w)))  # 4
    o.append(w.get[Pos](a).x * 100 + w.get[Pos](a).y)  # 5: 101
    o.append(b2i(not eu.undo(w)))  # 6: nothing left
    o.append(b2i(eu.redo(w) and eu.redo(w)))  # 7
    o.append(w.get[Pos](a).x * 100 + w.get[Tag](a).n)  # 8: 1009
    o.append(b2i(not eu.redo(w)))  # 9

    # 2. remove
    eu.remove[Tag](w, b)
    o.append(b2i(not w.has[Tag](b)))  # 10
    eu.remove[Tag](w, b)  # not there: records nothing
    o.append(eu.steps())  # 11: 3
    o.append(b2i(eu.undo(w) and w.get[Tag](b).n == 5))  # 12
    o.append(b2i(eu.redo(w) and not w.has[Tag](b)))  # 13
    _ = eu.undo(w)

    # 3. merge
    var before = eu.steps()
    eu.change(w, b, Pos(20, 20), True)  # the top step is the Tag removal of b: another component, a new step
    eu.change(w, b, Pos(21, 20), True)
    eu.change(w, b, Pos(22, 20), True)
    o.append(eu.steps() - before)  # 14: 1
    eu.change(w, a, Pos(30, 30), True)  # another entity: a new step
    o.append(eu.steps() - before)  # 15: 2
    _ = eu.undo(w)
    o.append(b2i(eu.undo(w)))  # 16
    o.append(w.get[Pos](b).x)  # 17: 2, the value before the first merged change
    o.append(b2i(eu.redo(w)))  # 18
    o.append(w.get[Pos](b).x)  # 19: 22, the last merged value
    return o^


def transactions[B: StorageBackend]() raises -> List[Int]:
    var o = List[Int]()
    var w = World[B]()
    var eu = EntityUndo[B, Pos, Link, Tag]()
    var root = w.spawn2(Pos(1, 1), Tag(7))
    var child = w.spawn2(Pos(2, 2), Link(root))
    var other = w.spawn1(Pos(3, 3))

    # 4. one transaction, three edits
    eu.begin()
    eu.begin()  # nested
    eu.delete(w, child)
    eu.commit()
    o.append(eu.depth)  # 0: 1, still open
    eu.delete(w, root)
    eu.change(w, other, Pos(33, 33))
    o.append(b2i(not eu.undo(w)))  # 1: refused while open
    eu.commit()
    o.append(eu.steps())  # 2: 1
    o.append(w.entity_count())  # 3: 1
    o.append(b2i(eu.undo(w)))  # 4
    o.append(b2i(w.is_alive(root) and w.is_alive(child) and w.get[Pos](other).x == 3))  # 5: all three back
    var lk = w.get[Link](child).parent
    o.append(b2i(lk == root and w.get[Tag](root).n == 7))  # 6
    o.append(b2i(eu.redo(w)))  # 7
    o.append(b2i(not w.is_alive(root) and not w.is_alive(child) and w.get[Pos](other).x == 33))  # 8
    _ = eu.undo(w)
    eu.begin()
    eu.commit()  # empty
    o.append(eu.steps())  # 9: 0 (the undone transaction is in the redo chain, the empty one left nothing)
    o.append(b2i(eu.redo(w)))  # 10: an empty transaction does not end the redo chain
    _ = eu.undo(w)

    # 5. a new edit ends the redo chain and releases its graveyard
    eu.change(w, other, Pos(4, 4))
    o.append(b2i(not eu.redo(w)))  # 11
    o.append(eu.grave.entity_count())  # 12: 0 (the change holds bytes, the dropped deletes released theirs)

    # 6. refusals
    eu.begin()
    eu.change(w, other, Pos(5, 5))
    eu.delete(w, child)
    eu.commit()
    var fresh = w.spawn1(Pos(50, 50))  # takes child's id
    o.append(b2i(fresh.id == child.id))  # 13
    o.append(b2i(not eu.undo(w)))  # 14: the delete cannot be undone
    o.append(b2i(w.get[Pos](other).x == 5 and w.is_alive(fresh) and w.get[Pos](fresh).x == 50))  # 15: nothing moved
    o.append(eu.steps())  # 16: 2, the refused step stays
    var raised = 0
    try:
        eu.change(w, child, Pos(0, 0))
    except:
        raised += 1
    try:
        eu.remove[Pos](w, child)
    except:
        raised += 1
    try:
        eu.commit()
    except:
        raised += 1
    o.append(raised)  # 17: 3
    return o^


def cap_and_tracking[B: StorageBackend]() raises -> List[Int]:
    var o = List[Int]()
    var w = World[B]()
    var eu = EntityUndo[B, Pos, Link, Tag, Note](2)
    var e = w.spawn1(Pos(0, 0))
    # 7. three transactions of three changes each, cap 2
    for k in range(3):
        eu.begin()
        eu.change(w, e, Pos(k + 1, 0))
        eu.change(w, e, Tag(k + 1))
        eu.change(w, e, Note(String(k)))
        eu.commit()
    o.append(eu.steps())  # 0: 2
    o.append(len(eu.past))  # 1: 6 records
    o.append(eu.grave.entity_count())  # 2: 4 (before and after of 2 notes; what the first transaction held is released)
    o.append(b2i(eu.undo(w) and eu.undo(w) and not eu.undo(w)))  # 3
    o.append(w.get[Pos](e).x * 10 + w.get[Tag](e).n)  # 4: 11, the state after the dropped first transaction

    # 8. change tracking
    w.track_changes()
    var t0 = w.advance_tick()
    _ = eu.redo(w)
    o.append(len(w.changed[Pos](t0)))  # 5: 1, redo is a write
    var t1 = w.advance_tick()
    o.append(len(w.changed[Pos](t1)))  # 6: 0, nothing since
    _ = eu.undo(w)
    o.append(len(w.changed[Pos](t1)))  # 7: 1, undo is a write
    return o^


def fields[B: StorageBackend]() raises -> List[Int]:
    var o = List[Int]()
    var w = World[B]()
    var eu = EntityUndo[B, Pos, Link, Tag, Note]()
    var a = w.spawn2(Pos(1, 2), Note("first"))

    # 9. fields
    eu.change(w, a, Pos(10, 2))
    w.set(a, Pos(10, 77))  # the game moves y
    o.append(b2i(eu.undo(w)))  # 0
    o.append(w.get[Pos](a).x * 100 + w.get[Pos](a).y)  # 1: 177, x is back and y is where the game put it
    o.append(b2i(eu.redo(w)))  # 2
    o.append(w.get[Pos](a).x * 100 + w.get[Pos](a).y)  # 3: 1077
    o.append(eu.grave.entity_count())  # 4: 0, plain data needs no graveyard
    eu.change(w, a, Pos(10, 77))
    o.append(eu.steps())  # 5: 1, nothing changed
    eu.change(w, a, Tag(1))
    eu.change(w, a, Tag(2), True)
    o.append(eu.steps())  # 6: 2, merged into the step that added the component
    _ = eu.undo(w)
    o.append(b2i(not w.has[Tag](a)))  # 7
    _ = eu.redo(w)
    o.append(w.get[Tag](a).n)  # 8: 2
    eu.change(w, a, Pos(11, 77))
    eu.change(w, a, Pos(12, 78), True)
    o.append(eu.steps())  # 9: 3
    eu.change(w, a, Pos(10, 77), True)
    o.append(eu.steps())  # 10: 2, back where the drag began
    eu.change(w, a, Note("second"))
    o.append(b2i(eu.undo(w) and w.get[Note](a).text == "first"))  # 11
    o.append(b2i(eu.redo(w) and w.get[Note](a).text == "second"))  # 12
    w.remove[Pos](a)  # outside the history
    _ = eu.undo(w)
    _ = eu.undo(w)
    o.append(b2i(not eu.undo(w)))  # 13: the first change has nothing to write to
    o.append(eu.steps())  # 14: 1, it stays

    # 10. abort
    w = World[B]()
    eu = EntityUndo[B, Pos, Link, Tag, Note]()
    var p = w.spawn2(Pos(1, 1), Tag(1))
    var c = w.spawn2(Pos(2, 2), Note("child"))
    w.set_parent(c, p)
    eu.change(w, p, Pos(3, 3))
    _ = eu.undo(w)  # something to redo
    eu.begin()
    eu.change(w, p, Pos(9, 9))
    eu.delete(w, p)
    o.append(w.entity_count())  # 15: 0
    eu.abort(w)
    o.append(b2i(w.is_alive(p) and w.is_alive(c) and w.parent_of(c) == p))  # 16
    o.append(w.get[Pos](p).x * 10 + b2i(w.get[Note](c).text == "child"))  # 17: 11
    o.append(eu.steps() * 10 + eu.depth)  # 18: 0
    o.append(b2i(eu.redo(w) and w.get[Pos](p).x == 3))  # 19: the redo chain is still there
    eu.begin()
    eu.change(w, p, Pos(4, 3))
    eu.begin()
    eu.change(w, p, Pos(5, 3), True)  # does not merge into the outer transaction's change
    eu.delete(w, c)
    eu.abort(w)
    o.append(b2i(w.is_alive(c)) * 10 + w.get[Pos](p).x)  # 20: 14, the outer change stays
    o.append(eu.depth)  # 21: 1
    eu.commit()
    o.append(eu.steps())  # 22: 2
    _ = eu.undo(w)
    o.append(w.get[Pos](p).x)  # 23: 3
    var raised = 0
    try:
        eu.abort(w)
    except:
        raised = 1
    o.append(raised)  # 24: nothing is open

    # 11. spawned
    w = World[B]()
    eu = EntityUndo[B, Pos, Link, Tag, Note]()
    a = w.spawn2(Pos(1, 1), Tag(1))
    eu.delete(w, a)
    var b = w.spawn2(Pos(2, 2), Note("b"))
    eu.spawned(w, b)
    o.append(b2i(b.id == a.id))  # 25
    o.append(b2i(eu.undo(w) and not w.is_alive(b) and w.entity_count() == 0))  # 26
    o.append(b2i(eu.undo(w) and w.is_alive(a) and w.get[Tag](a).n == 1))  # 27
    o.append(b2i(eu.redo(w) and not w.is_alive(a)))  # 28
    o.append(b2i(eu.redo(w) and w.is_alive(b) and w.get[Note](b).text == "b"))  # 29
    eu.begin()  # the same in one step
    eu.delete(w, b)
    var d = w.spawn1(Pos(3, 3))
    eu.spawned(w, d)
    eu.commit()
    o.append(b2i(eu.undo(w) and w.is_alive(b) and not w.is_alive(d)))  # 30
    o.append(b2i(eu.redo(w) and w.is_alive(d) and not w.is_alive(b)))  # 31

    # 12. bytes
    w = World[B]()
    eu = EntityUndo[B, Pos, Link, Tag, Note]()
    o.append(eu.bytes())  # 32: 0
    a = w.spawn1(Pos(0, 0))
    for k in range(10):
        eu.change(w, a, Pos(k + 1, 0))
    var each = eu.bytes() // 10
    o.append(b2i(each > 0 and eu.bytes() == 10 * each))  # 33
    eu.max_bytes = 3 * each
    eu.change(w, a, Pos(11, 0))
    o.append(eu.steps())  # 34: 3
    eu.max_bytes = 0
    eu.change(w, a, Pos(12, 0))
    o.append(eu.steps())  # 35: 1, the last step is always kept
    _ = eu.undo(w)
    o.append(w.get[Pos](a).x)  # 36: 11
    eu.max_steps = 0
    eu.change(w, a, Tag(4))  # typed copies count too
    _ = eu.undo(w)
    eu.change(w, a, Pos(13, 0))
    o.append(b2i(eu.bytes() == each))  # 37: what the cut redo chain held is released
    return o^


def shared[B: StorageBackend]() raises -> List[Int]:
    var o = List[Int]()
    var w = World[B]()
    var eu = EntityUndo[B, Pos, Link, Tag, Note]()
    var a = w.spawn2(Pos(1, 1), Tag(7))
    var b = w.spawn1(Note("b"))
    var c = w.spawn1(Pos(4, 4))
    eu.begin()
    eu.change(w, a, Pos(2, 1))
    eu.change(w, b, Note("bb"))
    eu.commit()
    eu.begin()
    eu.change(w, a, Pos(3, 5))
    eu.change(w, b, Note("bbb"))
    eu.change(w, a, Tag(8))
    eu.commit()
    o.append(b2i(eu.join_last()))  # 0
    o.append(eu.steps() * 10 + len(eu.past))  # 1: 13, one step of three records
    o.append(eu.grave.entity_count())  # 2: 2, the note before and after both
    _ = eu.undo(w)
    o.append(w.get[Pos](a).x * 100 + w.get[Pos](a).y * 10 + w.get[Tag](a).n)  # 3: 117
    o.append(w.get[Note](b).text.byte_length())  # 4: 1
    _ = eu.redo(w)
    o.append(w.get[Pos](a).x * 100 + w.get[Pos](a).y * 10 + w.get[Tag](a).n)  # 5: 358
    o.append(w.get[Note](b).text.byte_length())  # 6: 3
    # the second step takes back the first: nothing is left
    var held = eu.bytes()
    eu.change(w, a, Pos(9, 9))
    eu.change(w, a, Pos(3, 5))
    o.append(b2i(not eu.join_last() and eu.steps() == 1 and eu.bytes() == held))  # 7
    # a component taken away and given back is not one change of its fields
    eu.remove[Tag](w, a)
    eu.change(w, a, Tag(9))
    eu.change(w, a, Tag(10))
    o.append(b2i(eu.join_last() and eu.join_last()) * 10 + eu.steps())  # 8: 12
    _ = eu.undo(w)
    o.append(w.get[Tag](a).n)  # 9: 8
    _ = eu.redo(w)
    o.append(w.get[Tag](a).n)  # 10: 10
    # what comes and goes: changed, then deleted; made, then changed
    eu.change(w, c, Pos(5, 5))
    eu.delete(w, c)
    var d = w.spawn1(Pos(6, 6))
    o.append(b2i(eu.join_last() and d.id == c.id))  # 11
    eu.spawned(w, d)
    eu.change(w, d, Pos(7, 7))
    o.append(b2i(eu.join_last()) * 10 + eu.steps())  # 12: 14
    _ = eu.undo(w)
    o.append(b2i(not w.is_alive(d) and not w.is_alive(c)))  # 13
    _ = eu.undo(w)
    o.append(w.get[Pos](c).x)  # 14: 4
    _ = eu.redo(w)
    _ = eu.redo(w)
    o.append(b2i(not w.is_alive(c)) * 10 + w.get[Pos](d).x)  # 15: 17
    # a transaction closed without a record, inside another one and alone
    held = eu.bytes()
    var graves = eu.grave.entity_count()
    eu.begin()
    eu.change(w, a, Tag(1))
    eu.begin()
    eu.change(w, a, Pos(0, 0))
    eu.change(w, b, Note(""))
    eu.forget()
    o.append(eu.depth)  # 16: 1
    eu.abort(w)
    o.append(w.get[Pos](a).x * 100 + w.get[Tag](a).n)  # 17: 10
    eu.begin()
    eu.change(w, b, Note("x"))
    eu.forget()
    o.append(b2i(eu.steps() == 4 and eu.bytes() == held and eu.grave.entity_count() == graves))  # 18
    # the redo chain dropped
    _ = eu.undo(w)
    _ = eu.undo(w)
    eu.drop_redo()
    o.append(b2i(not eu.redo(w)) * 10 + eu.steps())  # 19: 12
    var refused = 0
    try:
        eu.forget()
    except:
        refused += 1
    eu.begin()
    try:
        _ = eu.join_last()
    except:
        refused += 1
    eu.commit()
    _ = eu.undo(w)
    try:
        _ = eu.join_last()
    except:
        refused += 1
    o.append(refused)  # 20: 3, nothing open; one open; one step only
    return o^


def compare(mut s: Suite, name: String, got: List[Int], want: List[Int]):
    var same = len(got) == len(want)
    var bad = -1
    if same:
        for i in range(len(want)):
            if got[i] != want[i] and bad < 0:
                bad = i
                same = False
    var shown = String(got[bad]) + " instead of " + String(want[bad]) if bad >= 0 else String("-")
    s.check(same, name + " matches the reference; first mismatch at " + String(bad) + " (" + shown + ")")


def main() raises:
    var s = Suite("entity_change_undo")
    var ref1 = scenario[SparseSetBackend[Pos, Link, Tag]]()
    var want1 = List[Int]()
    for v in [10, 1, 2, 1, 1, 101, 1, 1, 1009, 1, 1, 3, 1, 1, 1, 2, 1, 2, 1, 22]:
        want1.append(v)
    compare(s, "change, remove, merge: sparse set (reference vs the expected values)", ref1, want1)
    var ref2 = transactions[SparseSetBackend[Pos, Link, Tag]]()
    var want2 = List[Int]()
    for v in [1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 1, 1, 0, 1, 1, 1, 2, 3]:
        want2.append(v)
    compare(s, "transactions and refusals: sparse set (reference vs the expected values)", ref2, want2)
    var ref3 = cap_and_tracking[SparseSetBackend[Pos, Link, Tag, Note]]()
    var want3 = List[Int]()
    for v in [2, 6, 4, 1, 11, 1, 0, 1]:
        want3.append(v)
    compare(s, "depth cap and change tracking: sparse set (reference vs the expected values)", ref3, want3)
    var ref4 = fields[SparseSetBackend[Pos, Link, Tag, Note]]()
    var want4 = List[Int]()
    for v in [
        1, 177, 1, 1077, 0, 1, 2, 1, 2, 3, 2, 1, 1, 1, 1,
        0, 1, 11, 0, 1, 14, 1, 2, 3, 1,
        1, 1, 1, 1, 1, 1, 1,
        0, 1, 3, 1, 11, 1,
    ]:
        want4.append(v)
    compare(s, "fields, abort, spawn, bytes: sparse set (reference vs the expected values)", ref4, want4)
    var ref5 = shared[SparseSetBackend[Pos, Link, Tag, Note]]()
    var want5 = List[Int]()
    for v in [1, 13, 2, 117, 1, 358, 3, 1, 12, 8, 10, 1, 14, 1, 4, 17, 1, 10, 1, 12, 3]:
        want5.append(v)
    compare(s, "joined, forgotten: sparse set (reference vs the expected values)", ref5, want5)
    compare(s, "joined, forgotten: archetype", shared[ArchetypeBackend[Pos, Link, Tag, Note]](), want5)
    compare(s, "joined, forgotten: bitset", shared[BitsetBackend[Pos, Link, Tag, Note]](), want5)
    compare(s, "joined, forgotten: reactive", shared[ReactiveBackend[Pos, Link, Tag, Note]](), want5)
    compare(s, "joined, forgotten: naive", shared[NaiveBackend[Pos, Link, Tag, Note]](), want5)
    compare(s, "joined, forgotten: chunked", shared[ChunkedBackend[Pos, Link, Tag, Note]](), want5)
    compare(s, "fields, abort, spawn, bytes: archetype", fields[ArchetypeBackend[Pos, Link, Tag, Note]](), want4)
    compare(s, "fields, abort, spawn, bytes: bitset", fields[BitsetBackend[Pos, Link, Tag, Note]](), want4)
    compare(s, "fields, abort, spawn, bytes: reactive", fields[ReactiveBackend[Pos, Link, Tag, Note]](), want4)
    compare(s, "fields, abort, spawn, bytes: naive", fields[NaiveBackend[Pos, Link, Tag, Note]](), want4)
    compare(s, "fields, abort, spawn, bytes: chunked", fields[ChunkedBackend[Pos, Link, Tag, Note]](), want4)
    compare(s, "change, remove, merge: archetype", scenario[ArchetypeBackend[Pos, Link, Tag]](), ref1)
    compare(s, "change, remove, merge: bitset", scenario[BitsetBackend[Pos, Link, Tag]](), ref1)
    compare(s, "change, remove, merge: reactive", scenario[ReactiveBackend[Pos, Link, Tag]](), ref1)
    compare(s, "change, remove, merge: naive", scenario[NaiveBackend[Pos, Link, Tag]](), ref1)
    compare(s, "change, remove, merge: chunked", scenario[ChunkedBackend[Pos, Link, Tag]](), ref1)
    compare(s, "transactions and refusals: archetype", transactions[ArchetypeBackend[Pos, Link, Tag]](), ref2)
    compare(s, "transactions and refusals: bitset", transactions[BitsetBackend[Pos, Link, Tag]](), ref2)
    compare(s, "transactions and refusals: reactive", transactions[ReactiveBackend[Pos, Link, Tag]](), ref2)
    compare(s, "transactions and refusals: naive", transactions[NaiveBackend[Pos, Link, Tag]](), ref2)
    compare(s, "transactions and refusals: chunked", transactions[ChunkedBackend[Pos, Link, Tag]](), ref2)
    compare(s, "depth cap and change tracking: archetype", cap_and_tracking[ArchetypeBackend[Pos, Link, Tag, Note]](), ref3)
    compare(s, "depth cap and change tracking: chunked", cap_and_tracking[ChunkedBackend[Pos, Link, Tag, Note]](), ref3)
    s.finish()
