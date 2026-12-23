# tier: component
"""ROADMAP 3.3 gate: relationship queries equal a hand-written join. A seeded script of relate / unrelate / despawn (with
`clear_entity`) / respawn over 3 relations and up to 60 live entities drives `RelationStore` and a plain list of
(rel, src, dst) triples side by side. After every operation batch, every query is compared with the same question
answered by nested loops over the list:
  - `has` for every (rel, src, dst) of live entities;
  - `targets` / `sources` for every (rel, entity), in insertion order (the list keeps insertion order too);
  - `pairs(rel)` as a set (the store groups it by source, the list does not);
  - two joins: "x and z with x PART_OF y and y LIKES z" and "x with x PART_OF p and x LIKES t" (siblings sharing a
    toy), built from `sources` / `targets` against the same joins over the list.
Despawned entities must leave no edge in either direction; a respawned id (new generation) starts with none."""
from harness.runner import Suite
from ecs.entity import Entity
from ecs.world import World
from ecs.sparse_backend import SparseSetBackend
from ecs.component import ComponentType
from ecs.relations import RelationStore, RelPair
from scheduler.rng import SplitMix64, Rng

# not `CHILD_OF` (0), which takes one target only: tests/test_hierarchy.mojo
comptime PART_OF = 1
comptime LIKES = 2
comptime OWNS = 3
comptime RELS = 3
comptime N = 60
comptime BATCHES = 40
comptime OPS = 120


@fieldwise_init
struct Tag(ComponentType, Copyable, ImplicitlyCopyable, Movable):
    comptime ID: Int = 0
    var v: Int


@fieldwise_init
struct Edge(Copyable, ImplicitlyCopyable, Movable):
    var rel: Int
    var src: Entity
    var dst: Entity


def naive_has(edges: List[Edge], rel: Int, a: Entity, b: Entity) -> Bool:
    for e in edges:
        if e.rel == rel and e.src == a and e.dst == b:
            return True
    return False


def naive_targets(edges: List[Edge], rel: Int, a: Entity) -> List[Entity]:
    var out = List[Entity]()
    for e in edges:
        if e.rel == rel and e.src == a:
            out.append(e.dst)
    return out^


def naive_sources(edges: List[Edge], rel: Int, b: Entity) -> List[Entity]:
    var out = List[Entity]()
    for e in edges:
        if e.rel == rel and e.dst == b:
            out.append(e.src)
    return out^


def key(a: Entity, b: Entity) -> Int:
    return (a.id * 1000 + a.gen) * 1000000 + b.id * 1000 + b.gen


def same_list(a: List[Entity], b: List[Entity]) -> Bool:
    if len(a) != len(b):
        return False
    for i in range(len(a)):
        if a[i] != b[i]:
            return False
    return True


def same_set(var a: List[Int], var b: List[Int]) -> Bool:
    if len(a) != len(b):
        return False
    sort(a)
    sort(b)
    for i in range(len(a)):
        if a[i] != b[i]:
            return False
    return True


def main() raises:
    var s = Suite("relations_join")
    var w = World[SparseSetBackend[Tag]]()
    var rels = RelationStore()
    var edges = List[Edge]()
    var live = List[Entity]()
    for _ in range(N):
        live.append(w.spawn())
    var rng = SplitMix64.seeded(33)
    var bad_has = 0
    var bad_order = 0
    var bad_pairs = 0
    var bad_join1 = 0
    var bad_join2 = 0
    var bad_dead = 0
    var checked_has = 0
    var join_rows = 0
    var despawns = 0
    for _ in range(BATCHES):
        for _ in range(OPS):
            var op = Int(rng.next_u64() % 100)
            var r = 1 + Int(rng.next_u64() % RELS)
            var a = live[Int(rng.next_u64() % UInt64(len(live)))]
            var b = live[Int(rng.next_u64() % UInt64(len(live)))]
            if op < 60:
                rels.relate(r, a, b)
                if not naive_has(edges, r, a, b):
                    edges.append(Edge(r, a, b))
            elif op < 90:
                rels.unrelate(r, a, b)
                var kept = List[Edge]()
                for e in edges:
                    if not (e.rel == r and e.src == a and e.dst == b):
                        kept.append(e)
                edges = kept^
            else:
                # despawn a, clear its edges, spawn a replacement (the id may come back with a new generation)
                rels.clear_entity(a)
                w.despawn(a)
                despawns += 1
                var kept = List[Edge]()
                for e in edges:
                    if not (e.src == a or e.dst == a):
                        kept.append(e)
                edges = kept^
                for i in range(len(live)):
                    if live[i] == a:
                        live[i] = w.spawn()
                        for rr in range(1, RELS + 1):
                            if len(rels.targets(rr, live[i])) + len(rels.sources(rr, live[i])) != 0:
                                bad_dead += 1
                        break
                for rr in range(1, RELS + 1):
                    for x in live:
                        if rels.has(rr, x, a) or rels.has(rr, a, x):
                            bad_dead += 1
        # every query against the list
        for r in range(1, RELS + 1):
            for x in live:
                if not same_list(rels.targets(r, x), naive_targets(edges, r, x)):
                    bad_order += 1
                if not same_list(rels.sources(r, x), naive_sources(edges, r, x)):
                    bad_order += 1
                for y in live:
                    checked_has += 1
                    if rels.has(r, x, y) != naive_has(edges, r, x, y):
                        bad_has += 1
            var got = List[Int]()
            for p in rels.pairs(r):
                got.append(key(p.src, p.dst))
            var want = List[Int]()
            for e in edges:
                if e.rel == r:
                    want.append(key(e.src, e.dst))
            if not same_set(got^, want^):
                bad_pairs += 1
        # join 1: (x, z) with x PART_OF y and y LIKES z
        var j1 = List[Int]()
        for x in live:
            for y in rels.targets(PART_OF, x):
                for z in rels.targets(LIKES, y):
                    j1.append(key(x, z))
        var n1 = List[Int]()
        for e1 in edges:
            if e1.rel != PART_OF:
                continue
            for e2 in edges:
                if e2.rel == LIKES and e2.src == e1.dst:
                    n1.append(key(e1.src, e2.dst))
        join_rows += len(n1)
        if not same_set(j1^, n1^):
            bad_join1 += 1
        # join 2: x with x PART_OF p and x LIKES t, for every (p, t), from the reverse indexes
        var j2 = List[Int]()
        for p in live:
            for t in live:
                for x in rels.sources(PART_OF, p):
                    if rels.has(LIKES, x, t):
                        j2.append((x.id * 1000 + x.gen) * 1000000007 + key(p, t))
        var n2 = List[Int]()
        for e1 in edges:
            if e1.rel != PART_OF:
                continue
            for e2 in edges:
                if e2.rel == LIKES and e2.src == e1.src:
                    n2.append((e1.src.id * 1000 + e1.src.gen) * 1000000007 + key(e1.dst, e2.dst))
        join_rows += len(n2)
        if not same_set(j2^, n2^):
            bad_join2 += 1
    print("relations_join: edges at the end", len(edges), "despawns", despawns, "has checks", checked_has, "join rows", join_rows)
    s.check(despawns > 100 and len(edges) > 100, "the script despawns often and still keeps over 100 edges")
    s.eqi(bad_has, 0, "has == list for every (rel, src, dst)")
    s.eqi(bad_order, 0, "targets / sources == list, insertion order")
    s.eqi(bad_pairs, 0, "pairs(rel) == list, as a set")
    s.eqi(bad_join1, 0, "join PART_OF . LIKES == nested loops")
    s.eqi(bad_join2, 0, "join PART_OF x LIKES on the same source == nested loops")
    s.eqi(bad_dead, 0, "a despawned entity keeps no edge; a respawned id starts with none")
    s.finish()
