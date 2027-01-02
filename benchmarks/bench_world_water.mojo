# bench-defines: -D LUDENS_TRACE
"""3-D water in an `EmbedWorld` (ROADMAP 17.97, slice 11; `embed.water_tanks`).

Tanks of 10 cm cells, half full, 8 particles to a cell:
  still      level water
  sloshing   all of it starts on one side
  n floats   level water that n spheres, boxes and capsules drop into and float on
Medians of the ticks from 60 to 180. `equation` sets the pressure equation up, `pressure` solves it, in `solves` iterations,
`most` in the worst tick; `x still` is `pressure` over that of still water in the same tank.
"""
from std.time import perf_counter_ns
from diag.trace import TraceBuffer
from embed.water_tanks import TankSpec, WaterFill
from embed.world import EmbedWorld
from geometry.vec import Real, Vec3

comptime DT: Float64 = 1.0 / 60.0
comptime TICKS = 180
comptime FROM = 60


def tank(nx: Int, ny: Int, nz: Int, sloshing: Bool, floats: Int, weight: Real = 1) raises -> EmbedWorld:
    """`weight` times the mass of a float: at 1 they have 0.2 to 0.5 times the density of water."""
    var w = EmbedWorld(DT, Vec3(0, -9.8, 0, 0))
    var x = Real(nx) * 0.1
    var z = Real(nz) * 0.1
    _ = w.add_box(Vec3(0.5 * x, -0.5, 0.5 * z, 0), Vec3(x, 0.5, z, 0), 0, True)
    for s in [Real(-0.5), Real(0.5)]:
        _ = w.add_box(Vec3(s if s < 0 else x + s, 1, 0.5 * z, 0), Vec3(0.5, 2, z, 0), 0, True)
        _ = w.add_box(Vec3(0.5 * x, 1, s if s < 0 else z + s, 0), Vec3(x, 2, 0.5, 0), 0, True)
    var fill = WaterFill(0, 0, 0, nx // 2, ny, nz) if sloshing else WaterFill(0, 0, 0, nx, ny // 2, nz)
    _ = w.add_water_tank(TankSpec(Vec3(0, 0, 0, 0), nx, ny, nz, 0.1, [fill]))
    # rows of 0.6 m by 0.75 m, as many layers as it takes
    var across = max(Int((x - 0.2) / 0.6), 1)
    var along = max(Int((z - 0.05) / 0.75), 1)
    for k in range(floats):
        var p = Vec3(
            0.4 + 0.6 * Real(k % across), Real(ny) * 0.05 + 0.3 + 0.6 * Real(k // (across * along)),
            0.4 + 0.75 * Real((k // across) % along), 0,
        )
        if k % 3 == 0:
            _ = w.add_sphere(p, 0.2, 15 * weight, False)
        elif k % 3 == 1:
            _ = w.add_box(p, Vec3(0.2, 0.15, 0.25, 0), 30 * weight, False)
        else:
            _ = w.add_capsule(p, 0.12, 0.15, 12 * weight, False)
    return w^


def middle(var t: List[Float64]) -> Float64:
    sort(t)
    return t[len(t) // 2]


def span(w: EmbedWorld, name: String) -> Float64:
    """Median ms per tick spent in the water's spans of that name."""
    var per = List[Float64](length=TICKS, fill=0)
    var n = 0
    for e in w.tanks[0].water.trace.events:
        if e.name == name:
            n += 1
    var steps = n // TICKS  # a tick of fast water takes more than one step, and then the spans do not divide evenly
    var k = 0
    for e in w.tanks[0].water.trace.events:
        if e.name == name:
            per[min(k // max(steps, 1), TICKS - 1)] += Float64(e.t_end_ns - e.t_begin_ns) * 1e-6
            k += 1
    var late = List[Float64]()
    for i in range(FROM, TICKS):
        late.append(per[i])
    return middle(late^)


def row(name: String, size: String, var w: EmbedWorld, still: Float64) raises -> Float64:
    var t = List[Float64]()
    var its = 0
    var most = 0
    w.tanks[0].water.trace = TraceBuffer(16 * TICKS)
    for i in range(TICKS):
        var a = perf_counter_ns()
        w.physics_tick()
        if i >= FROM:
            t.append(Float64(perf_counter_ns() - a) * 1e-6)
            its += w.tanks[0].water.last.iters
            most = max(most, w.tanks[0].water.last.iters)
    var ms = span(w, "pressure")
    print(
        "|", size, "|", name, "|", round(middle(t.copy()), 1), "|", round(span(w, "equation"), 2), "|", round(ms, 2), "|",
        round(Float64(its) / Float64(len(t)), 1), "|", most, "|", round(ms / still, 1) if still > 0 else 1.0, "|",
    )
    return ms


def main() raises:
    print("| cells | tank | ms per tick | equation ms | pressure ms | solves | most | x still |")
    print("|---|---|---:|---:|---:|---:|---:|---:|")
    for half in [16, 32, 64]:
        var ny = 8 if half == 16 else 16
        var size = String(half, " x ", ny, " x ", half)
        var still = row("still", size, tank(half, ny, half, False, 0), 0)
        _ = row("sloshing", size, tank(half, ny, half, True, 0), still)
        for n in [1, 5, 20, 50]:
            if half == 16 and n > 5:
                continue
            _ = row(String(n, " floats"), size, tank(half, ny, half, False, n), still)
        if half == 32:
            _ = row("20 floats, 1/100 of the mass", size, tank(half, ny, half, False, 20, 0.01), still)
