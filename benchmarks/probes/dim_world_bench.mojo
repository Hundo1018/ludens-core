"""ROADMAP 17.107 probe: `World[D]` (`dim_world.mojo`) against `World2` and
`solver6`.

  1. D = 2 on the scene of `bench_world2d` (256 x 256 tile level, N boxes and
     circles): the hash after 600 ticks must equal `World2`'s, and the step
     time is compared (acceptance: at most 1.2 x `World2`).
  2. D = 3 on a 3D version of that level (the 90 static boxes of
     `bench_2d_axislock` made 32 m deep, two walls at z = +-16.5, N boxes and
     spheres dropped in 5 rows along z, no axis locks), next to
     `ContactScene6` on the same scene.
     Recorded, not gated: the two solvers are different algorithms.

Each timing is the best of `REPS` runs, the runs of the compared programs
interleaved. Run:

    pixi run mojo run --target-cpu x86-64 -I build -I benchmarks/probes benchmarks/probes/dim_world_main.mojo
"""

from std.time import perf_counter_ns
from geometry.vec import Real, Vec2, Vec3
from geometry.quat import Quat
from physics2d.world2d import World2
from physics2d.world2d import MOTION_DYNAMIC as M2_DYNAMIC
from physics2d.shape2d import Poly2, Rot2
from physics2d.tile2d import TileGrid2, TILE_SOLID
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig
from physics2d.dim_world import World, Shape3, MOTION_DYNAMIC, MOTION_STATIC

comptime DT: Real = 1.0 / 60.0
comptime W = 256
comptime H = 256
comptime REPS = 5
comptime COLS = 50
comptime HZ: Real = 16


def solid(x: Int, y: Int) -> Bool:
    var s = y < 8 or ((x < 2 or x >= W - 2) and y < 40)
    var step = x // 12
    if not s and y == 12 + 3 * (step % 6) and (x % 12) < 6 and x > 20 and x < 236:
        s = True
    return s


def tile_grid() raises -> TileGrid2:
    var g = TileGrid2(Vec2(0, 0), 1, W, H)
    for y in range(H):
        for x in range(W):
            if solid(x, y):
                g.set(x, y, TILE_SOLID)
    return g^


def spawn(i: Int) -> Vec2:
    return Vec2(3.0 + Real(i % COLS) * 1.0 + Real((i // COLS) % 2) * 0.25, 10.0 + Real(i // COLS) * 1.1)


def spawn3(i: Int) -> Vec3:
    """Columns of 10 along x, 5 rows along z, layers 1.1 m apart."""
    var layer = i // COLS
    var k = i % COLS
    return Vec3(3.0 + Real(k % 10) * 1.0 + Real(layer % 2) * 0.25, 10.0 + Real(layer) * 1.1, Real(k // 10 - 2) * 1.0 + Real(layer % 2) * 0.25, 0)


def scene_world2(mut w: World2, n: Int) raises:
    w.set_tiles(tile_grid())
    for i in range(n):
        if i % 2 == 0:
            _ = w.add_box(spawn(i), 0.4, 0.4, M2_DYNAMIC)
        else:
            _ = w.add_circle(spawn(i), 0.4, M2_DYNAMIC)


def scene_d2(mut w: World[2], n: Int) raises:
    w.set_tiles(tile_grid())
    for i in range(n):
        if i % 2 == 0:
            _ = w.add_body(Poly2.box(0.4, 0.4), spawn(i), Rot2.from_angle(0), MOTION_DYNAMIC)
        else:
            _ = w.add_body(Poly2.circle(Vec2(0, 0), 0.4), spawn(i), Rot2.identity(), MOTION_DYNAMIC)


def scene_d3(mut w: World[3], n: Int) raises -> Int:
    """The level as one static box per run of solid tiles in a row, 32 m deep,
    closed by two walls in z; bodies of mass 1 like `bench_2d_axislock`."""
    var boxes = 0
    for y in range(H):
        var x = 0
        while x < W:
            if not solid(x, y):
                x += 1
                continue
            var x0 = x
            while x < W and solid(x, y):
                x += 1
            var hx = Real(x - x0) * 0.5
            _ = w.add_body(Shape3.box(hx, 0.5, HZ), Vec3(Real(x0) + hx, Real(y) + 0.5, 0, 0), Quat.identity(), MOTION_STATIC)
            boxes += 1
    _ = w.add_body(Shape3.box(128, 20, 0.5), Vec3(128, 20, HZ + 0.5, 0), Quat.identity(), MOTION_STATIC)
    _ = w.add_body(Shape3.box(128, 20, 0.5), Vec3(128, 20, -HZ - 0.5, 0), Quat.identity(), MOTION_STATIC)
    boxes += 2
    for i in range(n):
        var p = spawn3(i)
        if i % 2 == 0:
            _ = w.add_body(Shape3.box(0.4, 0.4, 0.4), p, Quat.identity(), MOTION_DYNAMIC, 1.0 / 0.512)
        else:
            _ = w.add_body(Shape3.sphere(0.4), p, Quat.identity(), MOTION_DYNAMIC, 1.0 / 0.26808257)
    return boxes


def scene_solver6(mut sc: ContactScene6[QuatBody6], n: Int) raises:
    for y in range(H):
        var x = 0
        while x < W:
            if not solid(x, y):
                x += 1
                continue
            var x0 = x
            while x < W and solid(x, y):
                x += 1
            var hx = Real(x - x0) * 0.5
            var c = Vec3(Real(x0) + hx, Real(y) + 0.5, 0, 0)
            _ = sc.add(QuatBody6.at_rest(c, Inertia3.box(1, hx, 0.5, HZ)), Vec3(hx, 0.5, HZ, 0), True)
    _ = sc.add(QuatBody6.at_rest(Vec3(128, 20, HZ + 0.5, 0), Inertia3.box(1, 128, 20, 0.5)), Vec3(128, 20, 0.5, 0), True)
    _ = sc.add(QuatBody6.at_rest(Vec3(128, 20, -HZ - 0.5, 0), Inertia3.box(1, 128, 20, 0.5)), Vec3(128, 20, 0.5, 0), True)
    for i in range(n):
        var p = spawn3(i)
        if i % 2 == 0:
            _ = sc.add(QuatBody6.at_rest(p, Inertia3.box(1, 0.4, 0.4, 0.4)), Vec3(0.4, 0.4, 0.4, 0), False)
        else:
            _ = sc.add_sphere(QuatBody6.at_rest(p, Inertia3.sphere(1, 0.4)), 0.4, False)


def ms(ns: Int, ticks: Int) -> Float64:
    return Float64(ns) / Float64(ticks) / 1.0e6


def hex(h: UInt64) -> String:
    var digits = "0123456789abcdef"
    var s = String("")
    for k in range(16):
        var d = Int((h >> UInt64(60 - 4 * k)) & 0xF)
        s += String(digits[byte=d : d + 1])
    return s


def bench() raises:
    print("## 17.107 probe: World[D] against World2 and solver6")
    print()
    print("| N | program | fall (0-299) ms/tick | settled (300-599) ms/tick | awake | hash after 600 |")
    print("|---:|---|---:|---:|---:|---|")
    for n in [100, 500, 2000]:
        var best_a = [Int.max, Int.max]
        var best_b = [Int.max, Int.max]
        var ha: UInt64 = 0
        var hb: UInt64 = 0
        var awake_a = 0
        var awake_b = 0
        for rep in range(REPS):
            var a = World2(Vec2(0, -9.8))
            scene_world2(a, n)
            var b = World[2](Vec2(0, -9.8))
            scene_d2(b, n)
            for win in range(2):
                # alternate which program runs first
                var ta: Int
                var tb: Int
                if rep % 2 == 0:
                    var t0 = Int(perf_counter_ns())
                    for _ in range(300):
                        a.step(DT)
                    var t1 = Int(perf_counter_ns())
                    for _ in range(300):
                        b.step(DT)
                    ta = t1 - t0
                    tb = Int(perf_counter_ns()) - t1
                else:
                    var t0 = Int(perf_counter_ns())
                    for _ in range(300):
                        b.step(DT)
                    var t1 = Int(perf_counter_ns())
                    for _ in range(300):
                        a.step(DT)
                    tb = t1 - t0
                    ta = Int(perf_counter_ns()) - t1
                best_a[win] = min(best_a[win], ta)
                best_b[win] = min(best_b[win], tb)
            ha = a.hash()
            hb = b.hash()
            awake_a = a.awake_count()
            awake_b = b.awake_count()
        print("|", n, "| World2 |", ms(best_a[0], 300), "|", ms(best_a[1], 300), "|", awake_a, "|", hex(ha), "|")
        print("|", n, "| World[2] |", ms(best_b[0], 300), "|", ms(best_b[1], 300), "|", awake_b, "|", hex(hb), "|")
        print("|", n, "| World[2] / World2 |", Float64(best_b[0]) / Float64(best_a[0]), "|", Float64(best_b[1]) / Float64(best_a[1]), "| | ", "same" if ha == hb else "DIFFERENT", "|")
    for n in [100, 500, 2000]:
        var best_a = [Int.max, Int.max]
        var best_b = [Int.max, Int.max]
        var hb: UInt64 = 0
        var awake_b = 0
        var contacts_b = 0
        for _ in range(REPS):
            var sc = ContactScene6[QuatBody6]()
            scene_solver6(sc, n)
            var cfg = SolverConfig()
            cfg.broadphase = True
            var b = World[3](Vec3(0, -9.8, 0, 0))
            _ = scene_d3(b, n)
            for win in range(2):
                var t0 = Int(perf_counter_ns())
                for _ in range(300):
                    sc.step(DT, Vec3(0, -9.8, 0, 0), cfg)
                var t1 = Int(perf_counter_ns())
                for _ in range(300):
                    b.step(DT)
                var t2 = Int(perf_counter_ns())
                best_a[win] = min(best_a[win], t1 - t0)
                best_b[win] = min(best_b[win], t2 - t1)
            hb = b.hash()
            awake_b = b.awake_count()
            contacts_b = b.contact_count()
        print("|", n, "| solver6 |", ms(best_a[0], 300), "|", ms(best_a[1], 300), "| | |")
        print("|", n, "| World[3] (" + String(contacts_b) + " contacts) |", ms(best_b[0], 300), "|", ms(best_b[1], 300), "|", awake_b, "|", hex(hb), "|")
        print("|", n, "| World[3] / solver6 |", Float64(best_b[0]) / Float64(best_a[0]), "|", Float64(best_b[1]) / Float64(best_a[1]), "| | |")

