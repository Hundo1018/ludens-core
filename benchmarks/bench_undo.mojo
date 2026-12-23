"""Undo and redo cost (ROADMAP 17.43).

Tables 1 to 5, an edit of an `EmbedWorld`: the same edit through both implementations of `EditLog`, `UndoLog` (the fields
that changed, whole rows only for what is added or removed) and `SnapshotUndo` (the whole world before and after). The
time of the edit with its transaction, of undo, of redo, and the bytes the step keeps:
  1. bodies of the scene x bodies edited; one field, or the pose
  2. one body of each shape deleted, in a scene of 10000 boxes
  3. a brush on a height field, by size of the field and of the brush
  4. entities: a tag, a parent, and a subtree deleted
  5. a chain of bodies: a field of one, a joint, a link deleted with its two joints
Table 6, how the cost of a step grows with the steps the log holds already: 1 to 100000 edits of one field, all undone, all
redone.
Every undo must bring back the world the edit began with (`state`), or the bench raises.

Table 7, ECS entities (`EntityUndo`), on each of the six storage backends: delete one entity and undo; change one
component and undo; change one component of 100 entities in one transaction and undo. There is one implementation, so
no ratio: the table shows whether the cost depends on the world size and how the backends differ.

Every number is the median of REPS runs of the same step on the same world (the undo puts it back, so a step repeats).
Wall-clock: run on an idle machine."""

from collision.collider_set import CompoundSpec
from ecs.archetype import ArchetypeBackend
from ecs.bitset_backend import BitsetBackend
from ecs.chunked_backend import ChunkedBackend
from ecs.component import ComponentType
from ecs.entity import Entity
from ecs.entity_undo import EntityUndo
from ecs.naive_backend import NaiveBackend
from ecs.reactive_backend import ReactiveBackend
from ecs.sparse_backend import SparseSetBackend
from ecs.storage import StorageBackend
from ecs.world import World
from embed.undo import EditLog, SnapshotUndo, UndoLog
from embed.world import EmbedWorld, pack_body, unpack_body
from geometry.quat import Quat
from geometry.sdf_grid import SdfGrid
from geometry.vec import Real, Vec3
from physics.rigid6 import Inertia3, QuatBody6
from std.math import cos, sin
from std.time import perf_counter_ns

comptime REPS = 7
comptime TXN = 100
comptime O = Vec3(0, 0, 0, 0)
comptime ANY = UInt32(0xFFFFFFFF)


def median(mut xs: List[Int]) -> Float64:
    """Median of nanosecond samples, in microseconds."""
    for i in range(1, len(xs)):
        var v = xs[i]
        var j = i
        while j > 0 and xs[j - 1] > v:
            xs[j] = xs[j - 1]
            j -= 1
        xs[j] = v
    return Float64(xs[len(xs) // 2]) / 1e3


def make(n: Int, mut hs: List[Int64]) raises -> EmbedWorld:
    """`n` boxes that do not touch, 100 x 100 to a layer."""
    var w = EmbedWorld(1.0 / 60.0, Vec3(0, -9.81, 0, 0))
    for i in range(n):
        var p = Vec3(Real(i % 100) * 1.2, Real(i // 10000) * 1.2, Real((i // 100) % 100) * 1.2, 0)
        hs.append(w.add_box(p, Vec3(0.5, 0.5, 0.5, 0), 1, False))
    return w^


# ---- one edit through both logs --------------------------------------------------------------------------------------


trait Edit:
    """What a tool does between `begin` and `commit`."""

    def run[L: EditLog](self, mut log: L, mut w: EmbedWorld) raises:
        ...


@fieldwise_init
struct Layers(Edit):
    """One field of each body."""

    var hs: List[Int64]

    def run[L: EditLog](self, mut log: L, mut w: EmbedWorld) raises:
        for h in self.hs:
            log.touch(w, h)
            w.set_layer(h, 2, ANY)


struct Moves(Edit):
    var hs: List[Int64]
    var pos: List[Vec3]
    var rot: List[Quat]

    def __init__(out self, var hs: List[Int64]):
        self.pos = [Vec3(5, 50 + Real(k), 5, 0) for k in range(len(hs))]
        self.rot = List[Quat](length=len(hs), fill=Quat(0, 0, 0, 1))
        self.hs = hs^

    def run[L: EditLog](self, mut log: L, mut w: EmbedWorld) raises:
        for h in self.hs:
            log.touch(w, h)
        w.teleport_many(self.hs, self.pos, self.rot)


@fieldwise_init
struct Delete(Edit):
    var h: Int64

    def run[L: EditLog](self, mut log: L, mut w: EmbedWorld) raises:
        log.touch(w, self.h)
        w.remove(self.h)


@fieldwise_init
struct Limit(Edit):
    """The angles between which a joint may turn."""

    var joint: Int

    def run[L: EditLog](self, mut log: L, mut w: EmbedWorld) raises:
        log.touch_joint(w, self.joint)
        w.set_joint_limits(self.joint, -0.5, 0.5)


@fieldwise_init
struct Unlink(Edit):
    """A body deleted with the joints that hold it."""

    var h: Int64
    var joints: List[Int]

    def run[L: EditLog](self, mut log: L, mut w: EmbedWorld) raises:
        log.touch(w, self.h)
        for j in self.joints:
            log.touch_joint(w, j)
            w.remove_joint(j)
        w.remove(self.h)


@fieldwise_init
struct Dig(Edit):
    var h: Int64
    var at: Real
    var radius: Real

    def run[L: EditLog](self, mut log: L, mut w: EmbedWorld) raises:
        log.touch_terrain(w, self.h, self.at, self.at, self.radius)
        _ = w.scene.deform_heightfield(unpack_body(self.h), self.at, self.at, self.radius, -0.5)


@fieldwise_init
struct Tag(Edit):
    var e: Int64

    def run[L: EditLog](self, mut log: L, mut w: EmbedWorld) raises:
        log.touch_entity(w, self.e, below=False)
        w.set_entity_tags(self.e, 5)


@fieldwise_init
struct Reparent(Edit):
    var e: Int64
    var to: Int64

    def run[L: EditLog](self, mut log: L, mut w: EmbedWorld) raises:
        log.touch_entity(w, self.e, below=False)
        w.set_entity_parent(self.e, self.to)


@fieldwise_init
struct Despawn(Edit):
    var e: Int64

    def run[L: EditLog](self, mut log: L, mut w: EmbedWorld) raises:
        log.touch_entity(w, self.e)
        w.despawn_entity(self.e)


@fieldwise_init
struct Cost(Copyable):
    var edit: Float64
    var undo: Float64
    var redo: Float64
    var bytes: Int


def state(mut w: EmbedWorld) -> UInt64:
    """The hash of the world without how often each body slot was used, which an undo cannot give back."""
    w.scene.bset.gen_hwm = w.scene.bset.generation.copy()
    return w.hash()


def cost[L: EditLog, E: Edit](var log: L, mut w: EmbedWorld, e: E) raises -> Cost:
    var was = state(w)
    var a = List[Int]()
    var b = List[Int]()
    var c = List[Int]()
    var bytes = 0
    for _ in range(REPS):
        var t0 = perf_counter_ns()
        log.begin(w, "edit")
        e.run(log, w)
        log.commit(w)
        var t1 = perf_counter_ns()
        bytes = log.bytes()
        if log.steps() != 1:
            raise Error("bench_undo: the edit left no step")
        var t2 = perf_counter_ns()
        var there = log.undo(w)
        var t3 = perf_counter_ns()
        var back = log.redo(w)
        var t4 = perf_counter_ns()
        if not there or not back or not log.undo(w):
            raise Error("bench_undo: undo or redo refused")
        a.append(Int(t1 - t0))
        b.append(Int(t3 - t2))
        c.append(Int(t4 - t3))
    if state(w) != was:
        raise Error("bench_undo: the undo did not bring the world back")
    return Cost(median(a), median(b), median(c), bytes)


def row[E: Edit](mut w: EmbedWorld, what: String, e: E) raises:
    var x = cost(UndoLog(), w, e)
    var y = cost(SnapshotUndo(), w, e)
    var ratio = (y.edit + y.undo) / (x.edit + x.undo)
    print("|", what, "|", x.edit, "|", x.undo, "|", x.redo, "|", x.bytes, "|", y.edit, "|", y.undo, "|", y.redo, "|", y.bytes, "|", ratio, "|")


def table(title: String, names: String, rule: String):
    print("\n### " + title + "\n")
    print("| " + names + " | UndoLog edit | undo | redo | bytes | SnapshotUndo edit | undo | redo | bytes | snapshot / log (edit + undo) |")
    print("|" + rule + "---:|---:|---:|---:|---:|---:|---:|---:|---:|")


def body_rows(n: Int) raises:
    var hs = List[Int64]()
    var w = make(n, hs)
    row(w, String(n) + " | one field of 1", Layers([hs[0]]))
    row(w, String(n) + " | 1 moved", Moves([hs[0]]))
    row(w, String(n) + " | 10 % moved", Moves([hs[k * 10] for k in range(n // 10)]))
    row(w, String(n) + " | all moved", Moves(hs.copy()))


# ---- shapes ----------------------------------------------------------------------------------------------------------


def ball(n: Int, r: Real) -> List[Real]:
    """`n` points spread over a sphere."""
    var v = List[Real]()
    for k in range(n):
        var y = 1 - 2 * (Real(k) + 0.5) / Real(n)
        var s = (1 - y * y) ** Real(0.5)
        v += [r * s * cos(Real(k) * 2.39996), r * y, r * s * sin(Real(k) * 2.39996)]
    return v^


def flat(n: Int) -> List[Real]:
    var h = List[Real]()
    for i in range(n * n):
        h.append(0.05 * Real(i % 4))
    return h^


def add_shape(mut w: EmbedWorld, name: String, p: Vec3) raises -> Int64:
    var b = QuatBody6.at_rest(p, Inertia3.box(1.5, 0.5, 0.5, 0.5))
    if name == "box":
        return w.add_box(p, Vec3(0.5, 0.5, 0.5, 0), 1, False)
    if name == "sphere":
        return w.add_sphere(p, 0.5, 1, False)
    if name == "capsule":
        return w.add_capsule(p, 0.3, 0.3, 1, False)
    if name == "ellipsoid":
        return pack_body(w.scene.add_ellipsoid(b^, Vec3(0.5, 0.3, 0.4, 0), False))
    if name == "cylinder":
        return pack_body(w.scene.add_cylinder(b^, 0.4, 0.5, False))
    if name == "hull, 64 points":
        return pack_body(w.scene.add_hull(b^, ball(64, 0.5), False))
    if name == "compound of 8":
        var spec = CompoundSpec()
        for k in range(8):
            spec.box(Vec3(0.2, 0.2, 0.2, 0), Vec3(Real(k % 2) - 0.5, Real((k // 2) % 2) - 0.5, Real(k // 4) - 0.5, 0), Quat(0, 0, 0, 1))
        return pack_body(w.scene.add_compound(b^, spec, 2, False))
    if name == "distance field 32^3":
        var g = SdfGrid(32, p, 0.1)
        for i in range(len(g.values)):
            g.values[i] = Real(i % 32) * 0.1 - 1
        return pack_body(w.scene.add_sdf(QuatBody6.at_rest(O, Inertia3.box(1, 1, 1, 1)), g^))
    if name == "height field 129 x 129":
        return w.add_heightfield(flat(129), 129, 129, 0.25, p[0], p[2])
    var v = List[Vec3]()  # a grid of 101 x 101 points, 20000 triangles
    var t = List[Int]()
    for z in range(101):
        for x in range(101):
            v.append(Vec3(p[0] + Real(x) * 0.25, 0.05 * Real((x * z) % 4), p[2] + Real(z) * 0.25, 0))
            if x < 100 and z < 100:
                var i = z * 101 + x
                t += [i, i + 101, i + 1, i + 1, i + 101, i + 102]
    return w.add_trimesh(O, v, t)


def shape_rows() raises:
    var hs = List[Int64]()
    var w = make(10000, hs)
    var at = 200
    for name in ["box", "sphere", "capsule", "ellipsoid", "cylinder", "hull, 64 points", "compound of 8", "distance field 32^3", "height field 129 x 129", "mesh, 20000 triangles"]:
        var h = add_shape(w, String(name), Vec3(Real(at), 5, 0, 0))
        at += 50
        row(w, String(name), Delete(h))


# ---- terrain ---------------------------------------------------------------------------------------------------------


def terrain_rows(n: Int) raises:
    var hs = List[Int64]()
    var w = make(1000, hs)
    var h = w.add_heightfield(flat(n), n, n, 1, -500, -500)
    for r in [2, 8, 32]:
        row(w, String(n) + " x " + String(n) + " | " + String(r) + " samples", Dig(h, Real(n // 2) - 500, Real(r)))


# ---- entities --------------------------------------------------------------------------------------------------------


def entity_rows(n: Int) raises:
    """Boxes that are entities: 1 % of them hang below the first, the rest are roots."""
    var hs = List[Int64]()
    var w = make(n, hs)
    var top = w.entity_of(hs[0])
    for k in range(1, n // 100 + 1):
        w.set_entity_parent(w.entity_of(hs[k]), top)
    row(w, String(n) + " | tag 1", Tag(top))
    row(w, String(n) + " | new parent for 1", Reparent(w.entity_of(hs[n - 1]), top))
    row(w, String(n) + " | delete " + String(n // 100 + 1) + " (a parent and what is below it)", Despawn(top))


# ---- depth -----------------------------------------------------------------------------------------------------------


def joint_rows(n: Int) raises:
    var hs = List[Int64]()
    var w = make(n, hs)
    for i in range(n - 1):
        _ = w.add_hinge_joint(hs[i], hs[i + 1], Vec3(0.6, 0, 0, 0), Vec3(-0.6, 0, 0, 0), Vec3(0, 1, 0, 0))
    row(w, String(n) + " | one field of 1", Layers([hs[n // 2]]))
    row(w, String(n) + " | limits of a joint", Limit(n // 2))
    row(w, String(n) + " | 1 deleted, 2 joints", Unlink(hs[n // 2], [n // 2 - 1, n // 2]))


def depth_row[L: EditLog](name: String, var log: L, steps: Int) raises:
    var hs = List[Int64]()
    var w = make(1000, hs)
    var was = w.hash()
    var t0 = perf_counter_ns()
    for k in range(steps):
        var h = hs[k % 1000]
        log.begin(w, "layer")
        log.touch(w, h)
        w.set_layer(h, UInt32(2 + k // 1000), ANY)
        log.commit(w)
    var t1 = perf_counter_ns()
    var bytes = log.bytes()
    if log.steps() != steps:
        raise Error("bench_undo: steps are missing")
    var t2 = perf_counter_ns()
    for _ in range(steps):
        _ = log.undo(w)
    var t3 = perf_counter_ns()
    if log.can_undo() or w.hash() != was:
        raise Error("bench_undo: the undo did not bring the world back")
    var t4 = perf_counter_ns()
    for _ in range(steps):
        _ = log.redo(w)
    var t5 = perf_counter_ns()
    var us = 1e-3 / Float64(steps)
    print("|", name, "|", steps, "|", Float64(t1 - t0) * us, "|", Float64(t3 - t2) * us, "|", Float64(t5 - t4) * us, "|", bytes // steps, "|", Float64(bytes) / 1e6, "|")


@fieldwise_init
struct Pos(ComponentType):
    comptime ID: Int = 0
    var x: Int
    var y: Int


@fieldwise_init
struct Vel(ComponentType):
    comptime ID: Int = 1
    var x: Int
    var y: Int


@fieldwise_init
struct Mark(ComponentType):
    comptime ID: Int = 2
    var n: Int


def ecs_row[B: StorageBackend](name: String, n: Int) raises:
    var w = World[B]()
    var es = List[Entity]()
    for i in range(n):
        es.append(w.spawn2(Pos(i, i), Vel(1, 2)))
    var eu = EntityUndo[B, Pos, Vel, Mark]()
    var mid = es[n // 2]
    var del_do = List[Int]()
    var del_undo = List[Int]()
    var ch_do = List[Int]()
    var ch_undo = List[Int]()
    var tx_do = List[Int]()
    var tx_undo = List[Int]()
    var stride = n // TXN
    for r in range(REPS):
        var t0 = perf_counter_ns()
        eu.delete(w, mid)
        var t1 = perf_counter_ns()
        if not eu.undo(w):
            raise Error("bench_undo: undo of a delete refused")
        var t2 = perf_counter_ns()
        eu.change(w, mid, Pos(-1 - r, 7))
        var t3 = perf_counter_ns()
        if not eu.undo(w):
            raise Error("bench_undo: undo of a change refused")
        var t4 = perf_counter_ns()
        eu.begin()
        for j in range(TXN):
            eu.change(w, es[j * stride], Pos(-j, r))
        eu.commit()
        var t5 = perf_counter_ns()
        if not eu.undo(w):
            raise Error("bench_undo: undo of a transaction refused")
        var t6 = perf_counter_ns()
        del_do.append(Int(t1 - t0))
        del_undo.append(Int(t2 - t1))
        ch_do.append(Int(t3 - t2))
        ch_undo.append(Int(t4 - t3))
        tx_do.append(Int(t5 - t4))
        tx_undo.append(Int(t6 - t5))
    var ok = w.is_alive(mid) and w.get[Pos](mid).x == n // 2 and w.get[Vel](mid).y == 2 and w.entity_count() == n
    for j in range(TXN):
        ok = ok and w.get[Pos](es[j * stride]).x == j * stride
    if not ok:
        raise Error("bench_undo: EntityUndo did not restore the world on " + name)
    print("|", name, "|", n, "|", median(del_do), "|", median(del_undo), "|", median(ch_do), "|", median(ch_undo), "|", median(tx_do), "|", median(tx_undo), "|")


def ecs_rows[B: StorageBackend](name: String) raises:
    for n in [1000, 10000, 100000]:
        ecs_row[B](name, n)


def main() raises:
    print("Microseconds, median of", REPS)
    table("Undo: bodies edited in one step", "bodies | edit", "---:|:--|")
    for n in [1000, 10000, 100000]:
        body_rows(n)
    table("Undo: one body deleted, scene of 10000 boxes", "shape", ":--|")
    shape_rows()
    table("Undo: a brush on a height field", "samples | radius", "---:|---:|")
    for n in [257, 1025]:
        terrain_rows(n)
    table("Undo: entities of the scene", "entities | edit", "---:|:--|")
    for n in [1000, 10000, 100000]:
        entity_rows(n)
    table("Undo: a chain, every body joined to the next", "bodies | edit", "---:|:--|")
    for n in [1000, 10000]:
        joint_rows(n)

    print("\n### Undo: steps in the log (one field of one of 1000 bodies each; microseconds per step)\n")
    print("| log | steps | edit | undo | redo | bytes per step | MB |")
    print("|:--|---:|---:|---:|---:|---:|---:|")
    for steps in [1, 10, 100, 1000, 10000, 100000]:
        depth_row("UndoLog", UndoLog(max_steps=steps), steps)
    for steps in [1, 10, 100]:
        depth_row("SnapshotUndo", SnapshotUndo(), steps)

    print("\n### Undo: ECS entities, `EntityUndo` on each storage backend (microseconds, median of", REPS, ")\n")
    print("| backend | entities | delete 1 | undo | change 1 component | undo | 100 changes in one transaction | undo |")
    print("|:--|---:|---:|---:|---:|---:|---:|---:|")
    ecs_rows[SparseSetBackend[Pos, Vel, Mark]]("sparse set")
    ecs_rows[ArchetypeBackend[Pos, Vel, Mark]]("archetype")
    ecs_rows[ChunkedBackend[Pos, Vel, Mark]]("chunked")
    ecs_rows[BitsetBackend[Pos, Vel, Mark]]("bitset")
    ecs_rows[ReactiveBackend[Pos, Vel, Mark]]("reactive")
    ecs_rows[NaiveBackend[Pos, Vel, Mark]]("naive")
