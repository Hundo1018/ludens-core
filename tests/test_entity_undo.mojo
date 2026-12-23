# tier: component
"""Undo and redo of entity deletion (ROADMAP 17.43, #83), identical on all six backends.

A root with a child whose `Link` component holds the root's handle, plus a bystander:
  1. Delete child then root; undo twice brings root then child back under the same ids and generations with the same
     components, and the child's Link still names a live root. Redo twice removes them again. A new delete ends the
     redo chain.
  2. If a spawn took the freed id after the delete, undo returns False, the newcomer is untouched and the step stays.
  3. Delete of a dead entity raises; undo and redo on empty stacks return False.
  4. Deleting the middle of a tree (ROADMAP 17.97) is one step: undo brings back its descendants, every parent link and
     every other edge, siblings in their old order; redo takes the whole subtree again.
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
from ecs.relations import CHILD_OF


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


def b2i(v: Bool) -> Int:
    return 1 if v else 0


def scenario[B: StorageBackend]() raises -> List[Int]:
    var o = List[Int]()
    var w = World[B]()
    var eu = EntityUndo[B, Pos, Link, Tag]()
    var root = w.spawn2(Pos(1, 1), Tag(7))
    var child = w.spawn2(Pos(2, 2), Link(root))
    var other = w.spawn1(Pos(3, 3))
    eu.delete(w, child)
    eu.delete(w, root)
    o.append(b2i(not w.is_alive(root) and not w.is_alive(child) and w.is_alive(other)))  # 0
    o.append(w.entity_count())  # 1: 1
    o.append(b2i(eu.undo(w)))  # 2: root back
    o.append(b2i(w.is_alive(root) and w.get[Pos](root).x == 1 and w.get[Tag](root).n == 7))  # 3
    o.append(b2i(not w.has[Link](root)))  # 4: a component it never had stays absent
    o.append(b2i(eu.undo(w)))  # 5: child back
    o.append(b2i(w.is_alive(child) and w.get[Pos](child).y == 2))  # 6
    var lk = w.get[Link](child).parent
    o.append(b2i(lk == root and w.is_alive(lk)))  # 7: the link names the live root
    o.append(w.entity_count())  # 8: 3
    o.append(b2i(not eu.undo(w)))  # 9: nothing left
    o.append(b2i(eu.redo(w) and eu.redo(w)))  # 10
    o.append(b2i(not w.is_alive(root) and not w.is_alive(child)))  # 11
    o.append(b2i(not eu.redo(w)))  # 12
    _ = eu.undo(w)
    o.append(b2i(w.is_alive(root) and not w.is_alive(child)))  # 13: undo after redo brings the root back first
    # a new delete ends the redo chain
    eu.delete(w, other)
    o.append(b2i(not eu.redo(w)))  # 14
    # id reuse
    var fresh = w.spawn1(Pos(50, 50))
    o.append(b2i(fresh.id == other.id))  # 15: the freed id was taken (all backends recycle)
    o.append(b2i(not eu.undo(w)))  # 16: refused
    o.append(b2i(w.is_alive(fresh) and w.get[Pos](fresh).x == 50))  # 17
    o.append(len(eu.past))  # 18: the refused step stays
    var raised = 0
    try:
        eu.delete(w, other)
    except:
        raised = 1
    o.append(raised)  # 19
    return o^


def tree_state[B: StorageBackend](w: World[B], es: List[Entity]) raises -> List[Int]:
    """Alive flag and value of every entity, then every edge list in its order."""
    var o = List[Int]()
    for e in es:
        o.append(w.get[Pos](e).x if w.is_alive(e) else -1)
    for rel in [CHILD_OF, 5]:
        for e in es:
            for x in w.rels.targets(rel, e):
                o.append(1000 * rel + 100 + x.id)
            for x in w.rels.sources(rel, e):
                o.append(1000 * rel + 200 + x.id)
            o.append(-2)
    return o^


def tree_check[B: StorageBackend](mut s: Suite, tag: String) raises:
    var w = World[B]()
    var eu = EntityUndo[B, Pos, Link, Tag]()
    var es = List[Entity]()
    for i in range(8):
        es.append(w.spawn1(Pos(i, i)))
    # 0 -> (1, 2 -> (4, 5 -> 6), 3); 7 alone
    for p in [(1, 0), (2, 0), (3, 0), (4, 2), (5, 2), (6, 5)]:
        w.set_parent(es[p[0]], es[p[1]])
    for p in [(7, 4), (7, 6), (7, 1), (6, 7), (4, 4), (1, 6), (3, 6)]:
        w.relate(5, es[p[0]], es[p[1]])
    var before = tree_state(w, es)
    eu.delete(w, es[2])
    var after = tree_state(w, es)
    s.eqi(w.entity_count(), 4, tag + ": the subtree of 4 is deleted")
    s.eqi(eu.steps(), 1, tag + ": as one step")
    s.check(eu.undo(w) and tree_state(w, es) == before, tag + ": undo restores entities, parents, edges and their order")
    s.check(eu.redo(w) and tree_state(w, es) == after, tag + ": redo takes the same subtree")
    s.check(eu.undo(w) and tree_state(w, es) == before, tag + ": and undo again")
    eu.delete(w, es[0])
    s.eqi(w.entity_count(), 1, tag + ": deleting the root leaves the lone entity")
    s.check(eu.undo(w) and tree_state(w, es) == before, tag + ": and comes back whole")
    eu.delete(w, es[2])
    var thief = w.spawn1(Pos(9, 9))
    var held = tree_state(w, es)
    s.check(not eu.undo(w) and tree_state(w, es) == held and w.is_alive(thief), tag + ": a reused id refuses the whole step")


def cap_check[B: StorageBackend]() raises -> List[Int]:
    """Depth cap: with max_steps 2, four deletes keep two undoable steps and release the two dropped graveyard entities."""
    var o = List[Int]()
    var w = World[B]()
    var eu = EntityUndo[B, Pos, Link, Tag](2)
    var es = List[Entity]()
    for i in range(4):
        es.append(w.spawn1(Pos(i, i)))
    for i in range(4):
        eu.delete(w, es[i])
    o.append(len(eu.past))  # 0: 2 steps kept
    o.append(eu.grave.entity_count())  # 1: 2 graveyard entities (the two dropped ones were released)
    o.append(b2i(eu.undo(w)))  # 2
    o.append(b2i(eu.undo(w)))  # 3
    o.append(b2i(not eu.undo(w)))  # 4: nothing older than the cap
    o.append(b2i(w.is_alive(es[2]) and w.is_alive(es[3]) and not w.is_alive(es[0]) and not w.is_alive(es[1])))  # 5
    return o^


def compare(mut s: Suite, name: String, got: List[Int], want: List[Int]):
    var same = len(got) == len(want)
    var bad = -1
    if same:
        for i in range(len(want)):
            if got[i] != want[i] and bad < 0:
                bad = i
                same = False
    s.check(same, name + " matches the reference; first mismatch at " + String(bad))


def main() raises:
    var s = Suite("entity_undo")
    var reference = scenario[SparseSetBackend[Pos, Link, Tag]]()
    var want = List[Int]()
    for v in [1, 1, 1, 1, 1, 1, 1, 1, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 1]:
        want.append(v)
    compare(s, "sparse set (reference vs the expected values)", reference, want)
    var cap_ref = cap_check[SparseSetBackend[Pos, Link, Tag]]()
    var cap_want = List[Int]()
    for v in [2, 2, 1, 1, 1, 1]:
        cap_want.append(v)
    compare(s, "depth cap: sparse set (2 steps kept, 2 graveyard entities, oldest released)", cap_ref, cap_want)
    compare(s, "depth cap: archetype", cap_check[ArchetypeBackend[Pos, Link, Tag]](), cap_ref)
    compare(s, "depth cap: chunked", cap_check[ChunkedBackend[Pos, Link, Tag]](), cap_ref)
    compare(s, "archetype", scenario[ArchetypeBackend[Pos, Link, Tag]](), reference)
    compare(s, "bitset", scenario[BitsetBackend[Pos, Link, Tag]](), reference)
    compare(s, "reactive", scenario[ReactiveBackend[Pos, Link, Tag]](), reference)
    compare(s, "naive", scenario[NaiveBackend[Pos, Link, Tag]](), reference)
    compare(s, "chunked", scenario[ChunkedBackend[Pos, Link, Tag]](), reference)
    tree_check[SparseSetBackend[Pos, Link, Tag]](s, "tree, sparse")
    tree_check[ArchetypeBackend[Pos, Link, Tag]](s, "tree, archetype")
    s.finish()
