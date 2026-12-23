"""Stress and scale benchmark: the hard cases the per-feature benches leave out.

Physics scenes, each timed per tick (p50 / p99 / max, so a single slow tick shows), 4 substeps x 4 iterations,
broadphase on:
  * tower: 30 unit boxes stacked -- one deep Gauss-Seidel chain (every impulse reaches the floor through 30 contacts);
  * pyramid: 20 rows (210 boxes) -- a wide and deep island;
  * pit: N boxes dropped as a dense column into a walled pit, measured once they have piled up into one island
    (the island-parallel path cannot split it);
  * wake storm: N boxes resting in a layer until every one sleeps, then all woken in the same tick by an upward kick
    (the tick that pays for the whole set waking at once).
Scale, to see whether cost stays proportional to the entity count:
  * ECS movement system (query [Position, Velocity], integrate) over 1e4 / 1e5 / 1e6 entities, sparse-set and
    archetype (SoA views) backends;
  * physics: one layer of N resting boxes, awake (first ticks) and asleep (steady state), N up to 1e5.
The wake storm and the layer also run in `physics2d`'s `World[3]` and `World[2]` (the solver over the dimension,
17.107), which leaves bodies at rest alone (17.103). With D = 2 the layer is side rows on a floor each, so the
coordinates stay as small as in 3D. `MixedWorld`, where 3D and 2D bodies meet, gets N boxes in columns of 4, 3D and 2D
in turn, on 10 planes: every contact between boxes is one across the dimensions.

    pixi run mojo run -I build benchmarks/bench_stress.mojo [quick]

`quick` uses the smaller sizes only (for a smoke run).
"""

from std.sys import argv
from std.benchmark import keep
from harness.bench import now
from geometry.vec import Vec2, Vec3, Real
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from physics2d.dim_world import World as DimWorld, Shape3, VT, ShapeT, rot_identity
from physics2d.motion import Motion
from physics2d.dim_mixed import EntityId, MixedWorld, Plane3
from physics2d.shape2d import Poly2, Rot2
from ecs.world import World
from ecs.sparse_backend import SparseSetBackend
from ecs.archetype import ArchetypeBackend
from ecs.component import ComponentType

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.81, 0, 0)


@fieldwise_init
struct Pos2(ComponentType):
    comptime ID: Int = 0
    var p: Vec2


@fieldwise_init
struct Vel2(ComponentType):
    comptime ID: Int = 1
    var v: Vec2


def _v(x: Real, y: Real, z: Real) -> Vec3:
    return Vec3(x, y, z, 0)


def _floor(mut sc: ContactScene6[QuatBody6], half: Real):
    _ = sc.add(QuatBody6.at_rest(_v(0, -0.5, 0), Inertia3.box(1, half, 0.5, half)), _v(half, 0.5, half), True)


def _box(mut sc: ContactScene6[QuatBody6], p: Vec3) -> Int:
    return sc.add(QuatBody6.at_rest(p, Inertia3.box(1, 0.5, 0.5, 0.5)), _v(0.5, 0.5, 0.5), False).index()


def _pct(var xs: List[Int], q: Float64) -> Float64:
    """Nearest-rank percentile in ms."""
    if len(xs) == 0:
        return 0
    sort(xs)
    var k = min(len(xs) - 1, Int(Float64(len(xs)) * q))
    return Float64(xs[k]) / 1e6


def _ticks(mut sc: ContactScene6[QuatBody6], n: Int) -> List[Int]:
    var out = List[Int]()
    for _ in range(n):
        var t0 = now()
        sc.step_soft(DT, G, broadphase=True)
        out.append(now() - t0)
    return out^


def _row(name: String, bodies: Int, xs: List[Int], note: String):
    print("|", name, "|", bodies, "|", len(xs), "|", _pct(xs.copy(), 0.5), "|", _pct(xs.copy(), 0.99), "|",
          _pct(xs.copy(), 1.0), "|", note, "|")


def _awake(sc: ContactScene6[QuatBody6]) -> Int:
    var a = 0
    for i in range(len(sc.bset.bodies)):
        if sc.bset.is_dynamic(i) and not sc.bset.sleeping[i]:
            a += 1
    return a


def tower(h: Int):
    var sc = ContactScene6[QuatBody6]()
    _floor(sc, 20)
    for i in range(h):
        _ = _box(sc, _v(0, 0.5 + Real(i) * 1.0, 0))
    var xs = _ticks(sc, 120)
    var top = sc.bset.bodies[h].position()[1]
    _row("tower " + String(h), h, xs, "top y " + String(top) + " (rest " + String(Real(h) - 0.5) + "), islands " + String(sc.island_count()))


def pyramid(rows: Int):
    var sc = ContactScene6[QuatBody6]()
    _floor(sc, 40)
    var n = 0
    for r in range(rows):
        for c in range(rows - r):
            _ = _box(sc, _v(Real(c) * 1.02 - Real(rows - r) * 0.51, 0.5 + Real(r) * 1.0, 0))
            n += 1
    var xs = _ticks(sc, 120)
    _row("pyramid " + String(rows) + " rows", n, xs, "islands " + String(sc.island_count()) + ", awake " + String(_awake(sc)))


def pit(n: Int, settle: Int, measure: Int):
    """A dense column of boxes in a pit of side ~sqrt(n)/2: they fall, pile and touch, forming one island."""
    var sc = ContactScene6[QuatBody6]()
    _floor(sc, 200)
    var side = 1
    while side * side * 4 < n:
        side += 1
    var w = Real(side) * 1.1 * 0.5 + 0.5
    for s in range(4):  # walls
        var x = (w + 0.5) if s == 0 else (-(w + 0.5) if s == 1 else Real(0))
        var z = (w + 0.5) if s == 2 else (-(w + 0.5) if s == 3 else Real(0))
        var hx = Real(0.5) if s < 2 else w + 1
        var hz = Real(0.5) if s >= 2 else w + 1
        _ = sc.add(QuatBody6.at_rest(_v(x, 20, z), Inertia3.box(1, hx, 20, hz)), _v(hx, 20, hz), True)
    for i in range(n):  # brick pattern: odd layers shifted half a box, so each box rests on up to four below
        var layer = i // (side * side)
        var k = i % (side * side)
        var off = Real(0.5) if layer % 2 == 1 else Real(0)
        var x = Real(k % side) * 1.02 - w + 1 + off
        var z = Real(k // side) * 1.02 - w + 1 + off
        if off > 0 and (k % side == side - 1 or k // side == side - 1):
            x -= 0.5  # the shifted row would hit the wall; drop it back
            z -= 0.5
        _ = _box(sc, _v(x, 0.6 + Real(layer) * 1.05, z))
    _ = _ticks(sc, settle)
    var xs = _ticks(sc, measure)
    _row("pit " + String(n), n, xs, "after " + String(settle) + " ticks: islands " + String(sc.island_count()) + ", pairs " + String(len(sc.cache)) + ", awake " + String(_awake(sc)))


def wake_storm(n: Int) raises:
    var sc = ContactScene6[QuatBody6]()
    var side = 1
    while side * side < n:
        side += 1
    _floor(sc, Real(side) * 0.6 + 5)
    var ids = List[Int]()
    for i in range(n):
        ids.append(_box(sc, _v(Real(i % side) * 1.2 - Real(side) * 0.6, 0.5, Real(i // side) * 1.2 - Real(side) * 0.6)))
    var ticks = 0
    while _awake(sc) > 0 and ticks < 600:
        sc.step_soft(DT, G, broadphase=True)
        ticks += 1
    var asleep = _ticks(sc, 30)
    _row("wake storm " + String(n) + ": all asleep", n, asleep, "asleep after " + String(ticks) + " ticks")
    # every body kicked up in the same tick
    for k in range(len(ids)):
        sc.bset.bodies[ids[k]].vel = _v(0, 3, 0)
        sc.bset.sleeping[ids[k]] = False
        sc.bset.sleep_timer[ids[k]] = 0
    var t0 = now()
    sc.step_soft(DT, G, broadphase=True)
    var first = now() - t0
    var after = _ticks(sc, 30)
    var one = List[Int]()
    one.append(first)
    _row("wake storm " + String(n) + ": the waking tick", n, one, "awake " + String(_awake(sc)))
    _row("wake storm " + String(n) + ": next 30 ticks", n, after, "")


def layer(n: Int, awake_ticks: Int) raises:
    var sc = ContactScene6[QuatBody6]()
    var side = 1
    while side * side < n:
        side += 1
    _floor(sc, Real(side) * 0.6 + 5)
    for i in range(n):
        _ = _box(sc, _v(Real(i % side) * 1.2 - Real(side) * 0.6, 0.5, Real(i // side) * 1.2 - Real(side) * 0.6))
    var t0 = now()
    var xs = _ticks(sc, awake_ticks)
    _row("layer " + String(n) + ": awake", n, xs, "per body " + String(_pct(xs.copy(), 0.5) * 1e6 / Float64(n)) + " ns")
    var ticks = awake_ticks
    while _awake(sc) > 0 and ticks < 600:
        sc.step_soft(DT, G, broadphase=True)
        ticks += 1
    var ys = _ticks(sc, 10)
    _row("layer " + String(n) + ": asleep", n, ys, "asleep after " + String(ticks) + " ticks, per body " + String(_pct(ys.copy(), 0.5) * 1e6 / Float64(n)) + " ns")
    keep(now() - t0)


def _at[D: Int](x: Real, y: Real, z: Real) -> VT[D]:
    comptime if D == 2:
        return rebind[VT[D]](Vec2(x, y))
    else:
        return rebind[VT[D]](_v(x, y, z))


def _cube[D: Int](hx: Real, hy: Real, hz: Real) -> ShapeT[D]:
    comptime if D == 2:
        return rebind[ShapeT[D]](Poly2.box(hx, hy))
    else:
        return rebind[ShapeT[D]](Shape3.box(hx, hy, hz))


def _dim_layer[D: Int](n: Int, mut slots: List[Int]) raises -> DimWorld[D]:
    """The layer of `layer` and `wake_storm`: boxes 1.2 m apart in side rows, on one floor (D = 3) or on one each."""
    var side = 1
    while side * side < n:
        side += 1
    var half = Real(side) * 0.6 + 5
    var w = DimWorld[D](_at[D](0, -9.81, 0))
    for k in range(1 if D == 3 else side):
        _ = w.add_body(_cube[D](half, 0.5, half), _at[D](0, Real(k) * 3 - 0.5, 0), rot_identity[D](), Motion.static)
    for i in range(n):
        var row = i // side
        var y = Real(0.5) + (Real(0) if D == 3 else Real(row) * 3)
        var at = _at[D](Real(i % side) * 1.2 - Real(side) * 0.6, y, Real(row) * 1.2 - Real(side) * 0.6)
        slots.append(w.add_body(_cube[D](0.5, 0.5, 0.5), at, rot_identity[D](), Motion.dynamic).slot)
    return w^


def _dim_ticks[D: Int](mut w: DimWorld[D], n: Int) -> List[Int]:
    var out = List[Int]()
    for _ in range(n):
        var t0 = now()
        w.step(DT)
        out.append(now() - t0)
    return out^


def _dim_awake[D: Int](w: DimWorld[D], slots: List[Int]) -> Int:
    var a = 0
    for k in range(len(slots)):
        a += Int(w.awake[slots[k]])
    return a


def dim_wake_storm[D: Int](n: Int) raises:
    var slots = List[Int]()
    var w = _dim_layer[D](n, slots)
    var name = "`World[" + String(D) + "]` wake storm " + String(n)
    var ticks = 0
    while _dim_awake(w, slots) > 0 and ticks < 600:
        w.step(DT)
        ticks += 1
    _row(name + ": all asleep", n, _dim_ticks(w, 30), "asleep after " + String(ticks) + " ticks")
    for k in range(n):  # every body kicked up in the same tick
        w.v[slots[k]] = _at[D](0, 3, 0)
        w.awake[slots[k]] = True
        w.sleep_time[slots[k]] = 0
    var first = _dim_ticks(w, 1)
    _row(name + ": the waking tick", n, first, "awake " + String(_dim_awake(w, slots)))
    _row(name + ": next 30 ticks", n, _dim_ticks(w, 30), "")


def dim_layer[D: Int](n: Int, awake_ticks: Int) raises:
    var slots = List[Int]()
    var w = _dim_layer[D](n, slots)
    var name = "`World[" + String(D) + "]` layer " + String(n)
    var xs = _dim_ticks(w, awake_ticks)
    var up = _pct(xs.copy(), 0.5)
    _row(name + ": awake", n, xs, "per body " + String(up * 1e6 / Float64(n)) + " ns")
    var ticks = awake_ticks
    while _dim_awake(w, slots) > 0 and ticks < 600:
        w.step(DT)
        ticks += 1
    var ys = _dim_ticks(w, 10)
    var down = _pct(ys.copy(), 0.5)
    _row(name + ": asleep", n, ys, "asleep after " + String(ticks) + " ticks, per body " + String(down * 1e6 / Float64(n)) + " ns, "
         + String(100 * down / up) + " % of awake")


def mixed_columns(n: Int, awake_ticks: Int) raises:
    """Columns of 4 unit boxes, 3D and 2D in turn, `n // 40` of them on each of 10 planes."""
    var w = MixedWorld(_v(0, -9.81, 0))
    var per = n // 40
    var ids = List[EntityId]()
    for p in range(10):
        var z = Real(p) * 3
        if p > 0:
            _ = w.add_plane(Plane3.xy(z))
        _ = w.add_2d(Poly2.box(Real(per) * 0.75 + 2, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static, 1, p)
        for c in range(per):
            var x = (Real(c) - Real(per - 1) * 0.5) * 1.5
            for h in range(4):
                var y = 0.5 + Real(h)
                if (h + c) % 2 == 0:
                    ids.append(w.add_3d(Shape3.box(0.5, 0.5, 0.5), _v(x, y, z), rot_identity[3](), Motion.dynamic))
                else:
                    ids.append(w.add_2d(Poly2.box(0.5, 0.5), Vec2(x, y), Rot2.identity(), Motion.dynamic, 1, p))
    var xs = List[Int]()
    for _ in range(awake_ticks):
        var t = now()
        w.step(DT)
        xs.append(now() - t)
    var up = _pct(xs.copy(), 0.5)
    _row("`MixedWorld` columns " + String(n) + ": awake", n, xs, "per body " + String(up * 1e6 / Float64(n)) + " ns")
    var ticks = awake_ticks
    var awake = n
    while awake > 0 and ticks < 600:
        w.step(DT)
        ticks += 1
        awake = 0
        for k in range(len(ids)):
            awake += Int(not w.is_sleeping(ids[k]))
    var ys = List[Int]()
    for _ in range(10):
        var t = now()
        w.step(DT)
        ys.append(now() - t)
    var down = _pct(ys.copy(), 0.5)
    _row("`MixedWorld` columns " + String(n) + ": asleep", n, ys, String(awake) + " awake after " + String(ticks) + " ticks, per body "
         + String(down * 1e6 / Float64(n)) + " ns, " + String(100 * down / up) + " % of awake")


def ecs_sparse(n: Int, frames: Int):
    var w = World[SparseSetBackend[Pos2, Vel2]]()
    var t0 = now()
    for i in range(n):
        _ = w.spawn2(Pos2(Vec2(Real(i), 0)), Vel2(Vec2(1, 1)))
    var spawn = now() - t0
    var xs = List[Int]()
    for _ in range(frames):
        var t = now()
        var movers = w.query2[Pos2, Vel2]()
        for i in range(len(movers)):
            var e = movers[i]
            w.set(e, Pos2(w.get[Pos2](e).p + w.get[Vel2](e).v))
        xs.append(now() - t)
    print("| ecs sparse-set |", n, "|", frames, "|", _pct(xs.copy(), 0.5), "|", _pct(xs.copy(), 0.99), "|", _pct(xs.copy(), 1.0),
          "| spawn", Float64(spawn) / Float64(n), "ns / entity, update", _pct(xs.copy(), 0.5) * 1e6 / Float64(n), "ns / entity |")


def ecs_archetype(n: Int, frames: Int):
    var w = World[ArchetypeBackend[Pos2, Vel2]]()
    var t0 = now()
    for i in range(n):
        _ = w.spawn2(Pos2(Vec2(Real(i), 0)), Vel2(Vec2(1, 1)))
    var spawn = now() - t0
    var xs = List[Int]()
    for _ in range(frames):
        var t = now()
        var views = w.backend.query2_views[Pos2, Vel2]()
        for vi in range(len(views)):
            var view = views[vi]
            for i in range(view.len()):
                view.set_a(i, Pos2(view.get_a(i).p + view.get_b(i).v))
        xs.append(now() - t)
    print("| ecs archetype (SoA views) |", n, "|", frames, "|", _pct(xs.copy(), 0.5), "|", _pct(xs.copy(), 0.99), "|", _pct(xs.copy(), 1.0),
          "| spawn", Float64(spawn) / Float64(n), "ns / entity, update", _pct(xs.copy(), 0.5) * 1e6 / Float64(n), "ns / entity |")


def main() raises:
    var quick = len(argv()) > 1 and argv()[1] == "quick"
    print("### Physics stress (ms per tick; 4 substeps x 4 iterations, broadphase on)\n")
    print("| scene | dynamic bodies | ticks | p50 | p99 | max | notes |")
    print("|---|---:|---:|---:|---:|---:|---|")
    tower(30)
    pyramid(20)
    pit(1000 if quick else 10000, 60 if quick else 120, 20)
    wake_storm(500 if quick else 5000)
    dim_wake_storm[3](500 if quick else 5000)
    dim_wake_storm[2](500 if quick else 5000)
    print("\n### Scale (ms per tick / frame)\n")
    print("| case | entities | ticks | p50 | p99 | max | notes |")
    print("|---|---:|---:|---:|---:|---:|---|")
    var ecs_sizes: List[Int] = [10000, 100000] if quick else [10000, 100000, 1000000]
    for n in ecs_sizes:
        ecs_sparse(n, 20)
        ecs_archetype(n, 20)
    var phys_sizes: List[Int] = [10000] if quick else [10000, 30000, 100000]
    for n in phys_sizes:
        layer(n, 10)
        dim_layer[3](n, 10)
        dim_layer[2](n, 10)
    mixed_columns(10000, 10)
