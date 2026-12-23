# tier: component
from harness.runner import Suite
from ecs.entity import Entity
from ecs.world import World
from ecs.sparse_backend import SparseSetBackend
from ecs.component import ComponentType
from ecs.relations import RelationStore, CHILD_OF
from ecs.commands import CommandBuffer
from scheduler.rng import SplitMix64, range_i

comptime LIKES = 1


@fieldwise_init
struct Tag(ComponentType, Copyable, ImplicitlyCopyable, Movable):
    comptime ID: Int = 0
    var v: Int


def _same_store(a: RelationStore, b: RelationStore, n: Int) raises -> Bool:
    """Same edges in the same order, from both sides and in the wildcard lists."""
    for rel in range(3):
        var pa = a.pairs(rel)
        var pb = b.pairs(rel)
        if len(pa) != len(pb):
            return False
        for i in range(len(pa)):
            if pa[i].src != pb[i].src or pa[i].dst != pb[i].dst:
                return False
        for id in range(n):
            var e = Entity(id, 1)
            var ta = a.targets(rel, e)
            var tb = b.targets(rel, e)
            var sa = a.sources(rel, e)
            var sb = b.sources(rel, e)
            if len(ta) != len(tb) or len(sa) != len(sb):
                return False
            for i in range(len(ta)):
                if ta[i] != tb[i]:
                    return False
            for i in range(len(sa)):
                if sa[i] != sb[i]:
                    return False
    return True


def main() raises:
    var s = Suite("relations")
    var w = World[SparseSetBackend[Tag]]()

    var parent = w.spawn()
    var kid1 = w.spawn()
    var kid2 = w.spawn()
    var toy = w.spawn()

    # basic edges + idempotence
    w.relate(CHILD_OF, kid1, parent)
    w.relate(CHILD_OF, kid2, parent)
    w.relate(CHILD_OF, kid1, parent)  # duplicate: no-op
    w.relate(LIKES, kid1, toy)
    w.relate(LIKES, kid2, toy)
    s.check(w.rels.has(CHILD_OF, kid1, parent), "has (kid1 child-of parent)")
    s.check(not w.rels.has(CHILD_OF, parent, kid1), "direction matters")

    # forward / reverse queries, insertion order
    var kids = w.rels.sources(CHILD_OF, parent)
    s.check(len(kids) == 2, "parent has 2 children")
    s.check(kids[0] == kid1 and kids[1] == kid2, "deterministic order")
    var of1 = w.rels.targets(CHILD_OF, kid1)
    s.check(len(of1) == 1 and of1[0] == parent, "kid1's parent")

    # wildcard (rel, *, *)
    var all_child = w.rels.pairs(CHILD_OF)
    var all_likes = w.rels.pairs(LIKES)
    s.check(len(all_child) == 2, "wildcard child-of count")
    s.check(len(all_likes) == 2, "wildcard likes count")
    var gen_ok = True
    for i in range(len(all_child)):
        if all_child[i].dst != parent:
            gen_ok = False
    s.check(gen_ok, "wildcard preserves full entities (gen intact)")

    # unrelate
    w.unrelate(LIKES, kid1, toy)
    s.check(not w.rels.has(LIKES, kid1, toy), "unrelate removes the edge")
    s.check(w.rels.has(LIKES, kid2, toy), "other edges untouched")
    s.check(len(w.rels.sources(LIKES, toy)) == 1, "reverse index updated")

    # despawn cleanup: clearing the toy removes edges from BOTH directions
    w.rels.clear_entity(toy)
    s.check(len(w.rels.targets(LIKES, kid2)) == 0, "clear_entity scrubs reverse edges")
    s.check(len(w.rels.pairs(LIKES)) == 0, "likes fully gone")
    s.check(len(w.rels.pairs(CHILD_OF)) == 2, "child-of untouched by toy cleanup")

    # command buffer: defer structural changes while "iterating"
    var cmd = CommandBuffer()
    var kids_now = w.rels.sources(CHILD_OF, parent)
    for i in range(len(kids_now)):
        cmd.despawn(kids_now[i])  # orphan the family during iteration
    cmd.relate(LIKES, parent, parent)  # and record a new edge
    s.check(w.is_alive(kid1), "despawn deferred until apply")
    cmd.apply(w)
    s.check(not w.is_alive(kid1) and not w.is_alive(kid2), "applied despawns")
    s.check(len(w.rels.sources(CHILD_OF, parent)) == 0, "relations scrubbed on despawn")
    s.check(w.rels.has(LIKES, parent, parent), "deferred relate applied")

    # determinism: two identical scripted runs give identical wildcard order
    var ra = RelationStore()
    var rb = RelationStore()
    for i in range(10):
        var a = Entity(100 + i, 1)
        var b = Entity(200 + (i * 3) % 7, 1)
        ra.relate(LIKES, a, b)
        rb.relate(LIKES, a, b)
    var pa = ra.pairs(LIKES)
    var pb = rb.pairs(LIKES)
    var same = len(pa) == len(pb)
    if same:
        for i in range(len(pa)):
            if pa[i].src != pb[i].src or pa[i].dst != pb[i].dst:
                same = False
    s.check(same, "identical runs enumerate identically")

    # clearing many at once is clearing them one by one: random graphs with self edges, none / some / all removed
    var rng = SplitMix64.seeded(97)
    var rounds_same = 0
    var left = 0
    for round in range(200):
        var one = RelationStore()
        var many = RelationStore()
        var n = 2 + range_i(rng, 0, 14)
        for _ in range(range_i(rng, 0, 60)):
            var rel = 1 + range_i(rng, 0, 2)
            var a = Entity(range_i(rng, 0, n), 1)
            var b = Entity(range_i(rng, 0, n), 1)
            one.relate(rel, a, b)
            many.relate(rel, a, b)
        for id in range(1, n):
            if range_i(rng, 0, 2) == 0:
                var up = Entity(range_i(rng, 0, id), 1)
                one.relate(CHILD_OF, Entity(id, 1), up)
                many.relate(CHILD_OF, Entity(id, 1), up)
        var gone = List[Entity]()
        for id in range(n):
            if round % 10 == 0 or range_i(rng, 0, 4) == 0:
                gone.append(Entity(id, 1))
        for e in gone:
            one.clear_entity(e)
        many.clear_entities(gone)
        # an edge added afterwards and removed again finds consistent indexes in both
        var x = Entity(range_i(rng, 0, n), 1)
        var y = Entity(range_i(rng, 0, n), 1)
        one.relate(LIKES, x, y)
        many.relate(LIKES, x, y)
        var ok = _same_store(one, many, n)
        one.clear_entity(x)
        many.clear_entities([x])
        if ok and _same_store(one, many, n):
            rounds_same += 1
        left += len(many.pairs(LIKES))
    s.check(rounds_same == 200 and left > 200, "clear_entities is clear_entity for each, on 200 random graphs")

    s.finish()
