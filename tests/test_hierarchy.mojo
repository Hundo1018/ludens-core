# tier: integration
"""`ChildOf` is the only parent link (ROADMAP 17.97, slice 1).

1. Rules: one parent per entity (a second `set_parent` replaces the first), a cycle is refused with the world unchanged
   (self, two nodes, the end of a 1000-node chain), a dead or stale handle is refused, `relate(CHILD_OF, ..)` obeys the
   same rules.
2. Deletion: `World.despawn` takes the whole subtree on every backend, leaves no edge in either direction (edges from
   outside into the subtree included), and a recycled id starts with none. A command buffer goes the same way.
3. 6000 random operations (attach, detach, delete, spawn) against a plain parent array, sparse and archetype.
4. World matrices bit for bit equal to the former `Parent`-component path (its builder is kept here as the reference):
   a random forest of 3000 nodes with parents spawned after their children, before and after 300 reparentings, through
   `propagate_full`, `propagate_dirty` and `propagate_motor`.
5. Size: a root with 20000 children and a chain of 20000 are ordered parents first and deleted whole.
6. An entity released to a pool keeps no parent and no children into its next life."""
from harness.runner import Suite
from scheduler.rng import SplitMix64, Rng
from ecs.entity import Entity
from ecs.world import World
from ecs.storage import StorageBackend
from ecs.component import ComponentType
from ecs.sparse_backend import SparseSetBackend
from ecs.archetype import ArchetypeBackend
from ecs.bitset_backend import BitsetBackend
from ecs.reactive_backend import ReactiveBackend
from ecs.naive_backend import NaiveBackend
from ecs.chunked_backend import ChunkedBackend
from ecs.relations import CHILD_OF
from ecs.commands import CommandBuffer
from ecs.hierarchy import Hierarchy, reparent
from ecs.transform import Transform
from ecs.transform_systems import propagate_full, propagate_dirty
from ecs.motor_transform import MotorTransform, propagate_motor
from ecs.pool import Pool, Disabled
from geometry.vec import Real, Vec3, normalize
from geometry.quat import Quat

comptime LIKES = 7


@fieldwise_init
struct OldParent(ComponentType):
    """The parent component that `CHILD_OF` edges replaced: the parent's id in a component."""

    comptime ID: Int = 1
    var entity: Int


def old_build[T: ComponentType, B: StorageBackend](w: World[B]) -> Hierarchy:
    """The former `Hierarchy.build_for`, from `OldParent` components."""
    var h = Hierarchy()
    var tes = w.query1[T]()
    var max_id = 0
    for e in tes:
        max_id = max(max_id, e.id)
    var present = List[Bool](length=max_id + 1, fill=False)
    var emitted = List[Bool](length=max_id + 1, fill=False)
    var parent_of = List[Int](length=max_id + 1, fill=-1)
    for e in tes:
        present[e.id] = True
    for e in w.query1[OldParent]():
        parent_of[e.id] = w.get[OldParent](e).entity
    var remaining = len(tes)
    while remaining > 0:
        for e in tes:
            if emitted[e.id]:
                continue
            var p = parent_of[e.id]
            if p < 0 or p > max_id or not present[p] or emitted[p]:
                h.order.append(e)
                emitted[e.id] = True
                remaining -= 1
    h.parent_of = parent_of^
    return h^


def refused[B: StorageBackend](mut w: World[B], c: Entity, p: Entity) -> Bool:
    try:
        w.set_parent(c, p)
    except:
        return True
    return False


# ---------------------------------------------------------------------------------------------- 1, 2


def rules(mut s: Suite) raises:
    var w = World[SparseSetBackend[Transform]]()
    var a = w.spawn()
    var b = w.spawn()
    var c = w.spawn()
    w.set_parent(b, a)
    w.set_parent(c, a)
    s.check(w.parent_of(b) == a and len(w.children(a)) == 2, "two children of a")
    w.set_parent(c, b)
    s.check(w.parent_of(c) == b, "a second set_parent replaces the first")
    s.check(len(w.rels.targets(CHILD_OF, c)) == 1 and len(w.children(a)) == 1, "one parent only, and a lost the child")
    s.check(refused(w, a, a), "own parent refused")
    s.check(refused(w, a, c), "grandchild as parent refused")
    s.check(w.parent_of(a).id == -1 and w.parent_of(b) == a and w.parent_of(c) == b, "refusal leaves the tree as it was")
    var via_relate = False
    try:
        w.relate(CHILD_OF, a, c)
    except:
        via_relate = True
    s.check(via_relate, "relate(CHILD_OF) refuses the same cycle")
    w.relate(CHILD_OF, c, a)
    s.check(w.parent_of(c) == a and len(w.children(b)) == 0, "relate(CHILD_OF) replaces the parent too")
    w.clear_parent(c)
    s.check(w.parent_of(c).id == -1 and len(w.children(a)) == 1, "clear_parent makes a root")
    var chain = List[Entity]()
    chain.append(w.spawn())
    for i in range(999):
        var e = w.spawn()
        w.set_parent(e, chain[i])
        chain.append(e)
    s.check(refused(w, chain[0], chain[999]), "root under the end of its 1000-node chain refused")
    s.check(not refused(w, chain[999], chain[0]), "the end of the chain directly under the root is fine")
    var dead = w.spawn()
    w.despawn(dead)
    s.check(refused(w, a, dead) and refused(w, dead, a), "a dead handle is refused on either side")
    var reused = w.spawn()
    s.check(reused.id == dead.id and refused(w, a, dead), "a stale handle whose id came back is refused")


def cascade[B: StorageBackend](mut s: Suite, tag: String) raises:
    var w = World[B]()
    var es = List[Entity]()
    for _ in range(9):
        es.append(w.spawn())
    # 0 -> (1 -> (3, 4), 2 -> 5);  6 -> 7;  8 alone
    var par = [-1, 0, 0, 1, 1, 2, -1, 6, -1]
    for i in range(9):
        w.set(es[i], Transform.at(Vec3(Real(i), 0, 0, 0)))
        if par[i] >= 0:
            w.set_parent(es[i], es[par[i]])
    w.relate(LIKES, es[7], es[4])  # from outside into the subtree
    w.relate(LIKES, es[4], es[8])  # and out of it
    w.relate(LIKES, es[3], es[3])  # and to itself
    w.relate(LIKES, es[7], es[8])  # not touching it
    w.despawn(es[1])
    var ok = not w.is_alive(es[1]) and not w.is_alive(es[3]) and not w.is_alive(es[4])
    s.check(ok and w.entity_count() == 6, tag + ": the subtree is gone, the rest lives")
    s.check(len(w.children(es[0])) == 1 and w.children(es[0])[0] == es[2], tag + ": the parent keeps its other child")
    s.eqi(len(w.rels.pairs(CHILD_OF)) + 10 * len(w.rels.pairs(LIKES)), 13, tag + ": only edges between live entities")
    s.eqi(len(w.query1[Transform]()), 6, tag + ": components of the subtree are gone")
    var clean = True
    for _ in range(3):
        var e = w.spawn()
        clean = clean and w.parent_of(e).id == -1 and len(w.children(e)) == 0
        clean = clean and len(w.rels.targets(LIKES, e)) + len(w.rels.sources(LIKES, e)) == 0
    s.check(clean, tag + ": recycled ids start with no edge")


def commands(mut s: Suite) raises:
    var w = World[SparseSetBackend[Transform]]()
    var a = w.spawn()
    var b = w.spawn()
    var c = w.spawn()
    var d = w.spawn()
    w.set_parent(b, a)
    var cmd = CommandBuffer()
    cmd.relate(CHILD_OF, c, b)
    cmd.despawn(a)
    cmd.despawn(b)  # already taken by a
    cmd.apply(w)
    s.check(w.entity_count() == 1 and w.is_alive(d), "command buffer: relate, then the subtree goes once")
    cmd.relate(CHILD_OF, d, a)
    cmd.relate(LIKES, a, d)
    cmd.apply(w)
    s.check(w.parent_of(d).id == -1 and len(w.rels.pairs(LIKES)) == 0, "command buffer: edges to dead entities dropped")


# ---------------------------------------------------------------------------------------------- 3


def under(par: List[Int], x: Int, root: Int) -> Bool:
    var k = x
    while k >= 0:
        if k == root:
            return True
        k = par[k]
    return False


def script[B: StorageBackend](mut s: Suite, tag: String, seed: UInt64) raises:
    """`es[k]` / `par[k]` / `live[k]`: every entity ever spawned, and its parent as an index into the same lists."""
    var w = World[B]()
    var rng = SplitMix64.seeded(seed)
    var es = List[Entity]()
    var par = List[Int]()
    var live = List[Bool]()
    for _ in range(200):
        es.append(w.spawn())
        par.append(-1)
        live.append(True)
    var bad = 0
    var cycles = 0
    var removed = 0
    for step in range(6000):
        var op = Int(rng.next_u64() % 100)
        var x = Int(rng.next_u64() % UInt64(len(es)))
        var y = Int(rng.next_u64() % UInt64(len(es)))
        if op < 10:
            # an ancestor under its own descendant: a random pair seldom is one
            x = y
            for _ in range(1 + Int(rng.next_u64() % 4)):
                x = par[x] if par[x] >= 0 else x
        if op < 70:
            var want_no = not live[x] or not live[y] or under(par, y, x)
            if live[x] and live[y] and want_no:
                cycles += 1
            if refused(w, es[x], es[y]) != want_no:
                bad += 1
            if not want_no:
                par[x] = y
        elif op < 80:
            if live[x]:
                w.clear_parent(es[x])
                par[x] = -1
        elif op < 83:
            w.despawn(es[x])  # a dead one is a no-op
            if live[x]:
                var gone = List[Int]()
                for k in range(len(es)):
                    if live[k] and under(par, k, x):
                        gone.append(k)
                for k in gone:
                    live[k] = False
                removed += len(gone)
        else:
            es.append(w.spawn())
            par.append(-1)
            live.append(True)
        if step % 50 == 49:
            var n = 0
            var edges = 0
            for k in range(len(es)):
                if w.is_alive(es[k]) != live[k]:
                    bad += 1
                if not live[k]:
                    continue
                n += 1
                var p = w.parent_of(es[k])
                if par[k] < 0:
                    bad += Int(p.id != -1)
                else:
                    edges += 1
                    bad += Int(p != es[par[k]])
            bad += Int(n != w.entity_count()) + Int(edges != len(w.rels.pairs(CHILD_OF)))
    print("hierarchy script", tag, "cycles refused", cycles, "entities removed", removed)
    s.eqi(bad, 0, tag + ": 6000 random operations match a parent array")
    s.check(cycles > 200 and removed > 300, tag + ": the script meets cycles and deletes subtrees")


# ---------------------------------------------------------------------------------------------- 4


def world_diffs[A: StorageBackend, C: StorageBackend](wo: World[A], eo: List[Entity], wn: World[C], en: List[Entity]) -> Int:
    var bad = 0
    for i in range(len(eo)):
        var a = wo.get[Transform](eo[i]).world
        var b = wn.get[Transform](en[i]).world
        comptime for r in range(4):
            comptime for c in range(4):
                bad += Int(a.get(r, c) != b.get(r, c))
    return bad


def parity[B1: StorageBackend, B2: StorageBackend, M1: StorageBackend, M2: StorageBackend](mut s: Suite, tag: String) raises:
    comptime N = 3000
    var rng = SplitMix64.seeded(1797)
    var wo = World[B1]()
    var wf = World[B2]()
    var wd = World[B2]()
    var mo = World[M1]()
    var mn = World[M2]()
    var eo = List[Entity]()
    var ef = List[Entity]()
    var ed = List[Entity]()
    var go = List[Entity]()
    var gn = List[Entity]()
    for _ in range(N):
        var axis = normalize(Vec3(Real(rng.next_f32()) + 0.1, Real(rng.next_f32()) - 0.5, Real(rng.next_f32()) - 0.5, 0))
        var q = Quat.from_axis_angle(axis, Real(rng.next_f32()) * 6 - 3)
        var t = Vec3(Real(rng.next_f32()) * 2 - 1, Real(rng.next_f32()) * 2 - 1, Real(rng.next_f32()) * 2 - 1, 0)
        var tr = Transform.at(t).with_rotation(q)
        var mt = MotorTransform.from_quat_translation(q, t)
        eo.append(wo.spawn1(tr))
        ef.append(wf.spawn1(tr))
        ed.append(wd.spawn1(tr))
        go.append(mo.spawn1(mt))
        gn.append(mn.spawn1(mt))
    # a random forest whose parents are mostly spawned after their children
    var par = List[Int](length=N, fill=-1)
    for i in range(N - 1):
        if rng.next_u64() % 20 != 0:
            par[i] = i + 1 + Int(rng.next_u64() % UInt64(min(N - 1 - i, 40)))
    for i in range(N):
        if par[i] >= 0:
            wo.set(eo[i], OldParent(eo[par[i]].id))
            mo.set(go[i], OldParent(go[par[i]].id))
            wf.set_parent(ef[i], ef[par[i]])
            reparent(wd, ed[i], ed[par[i]])
            mn.set_parent(gn[i], gn[par[i]])
    for phase in range(2):
        if phase == 1:
            for _ in range(300):
                var i = Int(rng.next_u64() % UInt64(N))
                var p = Int(rng.next_u64() % UInt64(N))
                if under(par, p, i):
                    continue
                par[i] = p
                wo.set(eo[i], OldParent(eo[p].id))
                mo.set(go[i], OldParent(go[p].id))
                wf.set_parent(ef[i], ef[p])
                reparent(wd, ed[i], ed[p])
                mn.set_parent(gn[i], gn[p])
        propagate_full(wo, old_build[Transform](wo))
        propagate_full(wf, Hierarchy.build(wf))
        propagate_dirty(wd, Hierarchy.build(wd))
        propagate_motor(mo, old_build[MotorTransform](mo))
        propagate_motor(mn, Hierarchy.build_for[MotorTransform](mn))
        var where = tag + (": forest" if phase == 0 else ": after 300 reparentings")
        s.eqi(world_diffs(wo, eo, wf, ef), 0, where + ", full == Parent path, bit for bit")
        s.eqi(world_diffs(wo, eo, wd, ed), 0, where + ", dirty == Parent path, bit for bit")
        var bad = 0
        for i in range(N):
            var a = mo.get[MotorTransform](go[i]).world.apply_point(Vec3(1, 2, 3, 0))
            var b = mn.get[MotorTransform](gn[i]).world.apply_point(Vec3(1, 2, 3, 0))
            bad += Int(a[0] != b[0] or a[1] != b[1] or a[2] != b[2])
        s.eqi(bad, 0, where + ", motor == Parent path, bit for bit")


# ---------------------------------------------------------------------------------------------- 5, 6


def sizes(mut s: Suite) raises:
    comptime N = 20000
    for shape in range(2):
        var w = World[SparseSetBackend[Transform]]()
        var es = List[Entity]()
        for _ in range(N + 1):
            es.append(w.spawn1(Transform.at(Vec3(1, 0, 0, 0))))
        # the chain is built from its far end, so every parent is spawned after its child
        for i in range(N):
            w.set_parent(es[i], es[N] if shape == 0 else es[i + 1])
        var h = Hierarchy.build(w)
        var seen = List[Bool](length=N + 1, fill=False)
        var bad = 0
        for e in h.order:
            var p = h.parent_of[e.id]
            bad += Int(p >= 0 and not seen[p])
            seen[e.id] = True
        var name = String("20000 children") if shape == 0 else String("a chain of 20000")
        s.check(len(h.order) == N + 1 and bad == 0, name + ": parents first")
        w.despawn(es[N])
        s.check(w.entity_count() == 0 and len(w.rels.pairs(CHILD_OF)) == 0, name + ": deleted whole")


def pooled(mut s: Suite) raises:
    var w = World[SparseSetBackend[Transform, Disabled[1]]]()
    var pool = Pool[SparseSetBackend[Transform, Disabled[1]], 1]()

    def template(mut wt: World[SparseSetBackend[Transform, Disabled[1]]], e: Entity):
        wt.set(e, Transform.at(Vec3(0, 0, 0, 0)))

    var gun = w.spawn()
    var smoke = w.spawn()
    var h = pool.acquire(w, template).value()
    w.set_parent(h.entity, gun)
    w.set_parent(smoke, h.entity)
    pool.release(w, h)
    var again = pool.acquire(w, template).value()
    s.check(again.entity == h.entity, "the pool hands the same entity out again")
    s.check(w.parent_of(again.entity).id == -1 and len(w.children(again.entity)) == 0, "with no parent and no children")
    s.check(w.is_alive(smoke) and w.parent_of(smoke).id == -1, "a child of a released entity lives on as a root")


def main() raises:
    var s = Suite("hierarchy")
    rules(s)
    cascade[SparseSetBackend[Transform]](s, "sparse")
    cascade[ArchetypeBackend[Transform]](s, "archetype")
    cascade[BitsetBackend[Transform]](s, "bitset")
    cascade[ReactiveBackend[Transform]](s, "reactive")
    cascade[NaiveBackend[Transform]](s, "naive")
    cascade[ChunkedBackend[Transform]](s, "chunked")
    commands(s)
    script[SparseSetBackend[Transform]](s, "sparse", 1)
    script[ArchetypeBackend[Transform]](s, "archetype", 2)
    parity[
        SparseSetBackend[Transform, OldParent], SparseSetBackend[Transform], SparseSetBackend[MotorTransform, OldParent], SparseSetBackend[MotorTransform]
    ](s, "sparse")
    parity[
        ArchetypeBackend[Transform, OldParent], ArchetypeBackend[Transform], ArchetypeBackend[MotorTransform, OldParent], ArchetypeBackend[MotorTransform]
    ](s, "archetype")
    sizes(s)
    pooled(s)
    s.finish()
