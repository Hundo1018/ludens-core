"""3-D water in an `EmbedWorld` (ROADMAP 17.97, slice 11; `embed.water_tanks`).

A tank of 32 x 16 x 32 cells of 10 cm, half full: 65,536 particles.
  still      level water
  sloshing   all of it starts on one side
  20 floats  level water that 20 spheres, boxes and capsules drop into and float on
Medians of the ticks from 60 to 180; `solves` is how many iterations the pressure takes.
"""
from std.time import perf_counter_ns
from embed.water_tanks import TankSpec, WaterFill
from embed.world import EmbedWorld
from geometry.vec import Real, Vec3

comptime DT: Float64 = 1.0 / 60.0


def tank(sloshing: Bool, floats: Int) raises -> EmbedWorld:
    var w = EmbedWorld(DT, Vec3(0, -9.8, 0, 0))
    _ = w.add_box(Vec3(1.6, -0.5, 1.6, 0), Vec3(3, 0.5, 3, 0), 0, True)
    for x in [Real(-0.5), Real(3.7)]:
        _ = w.add_box(Vec3(x, 1, 1.6, 0), Vec3(0.5, 1.5, 3, 0), 0, True)
        _ = w.add_box(Vec3(1.6, 1, x, 0), Vec3(3, 1.5, 0.5, 0), 0, True)
    var fill = WaterFill(0, 0, 0, 16, 16, 32) if sloshing else WaterFill(0, 0, 0, 32, 8, 32)
    _ = w.add_water_tank(TankSpec(Vec3(0, 0, 0, 0), 32, 16, 32, 0.1, [fill]))
    for k in range(floats):
        var p = Vec3(0.4 + 0.6 * Real(k % 5), 1.1, 0.4 + 0.75 * Real(k // 5), 0)
        if k % 3 == 0:
            _ = w.add_sphere(p, 0.2, 15, False)
        elif k % 3 == 1:
            _ = w.add_box(p, Vec3(0.2, 0.15, 0.25, 0), 30, False)
        else:
            _ = w.add_capsule(p, 0.12, 0.15, 12, False)
    return w^


def row(name: String, var w: EmbedWorld) raises:
    var t = List[Float64]()
    var its = 0
    for i in range(180):
        var a = perf_counter_ns()
        w.physics_tick()
        if i >= 60:
            t.append(Float64(perf_counter_ns() - a) * 1e-6)
            its += w.tanks[0].water.last.iters
    sort(t)
    print("|", name, "|", round(t[len(t) // 2], 1), "|", round(t[len(t) - 1], 1), "|", its // len(t), "|")


def main() raises:
    print("| tank | ms per tick | slowest | solves |")
    print("|---|---:|---:|---:|")
    row("still", tank(False, 0))
    row("sloshing", tank(True, 0))
    row("20 floats", tank(False, 20))
