"""ROADMAP 17.106 (issue #173): the 2D world on the scene of
`bench_2d_axislock`.

Same level (256 x 256 tiles, 1 m: 8-row floor, side walls to row 40, a
staircase of 6-tile platforms), now loaded as a `TileGrid2` with no
conversion, and the same N dynamic bodies (half 0.8 m boxes, half 0.4 m
circles) dropped at the same places. Reported: mean step time over the
fall-and-pile window (ticks 0..299) and the settled window (300..599),
and the awake bodies at the end.
"""

from std.time import perf_counter_ns
from harness.bench import BenchTable
from geometry.vec import Real, Vec2
from physics2d.dim_world import World
from physics2d.shape2d import Poly2, Rot2
from physics2d.motion import Motion
from physics2d.tile2d import TileGrid2, Tile

comptime DT: Real = 1.0 / 60.0
comptime W = 256
comptime H = 256


def tile_grid() raises -> TileGrid2:
    var g = TileGrid2(Vec2(0, 0), 1, W, H)
    for y in range(H):
        for x in range(W):
            var solid = y < 8 or ((x < 2 or x >= W - 2) and y < 40)
            var step = x // 12
            if not solid and y == 12 + 3 * (step % 6) and (x % 12) < 6 and x > 20 and x < 236:
                solid = True
            if solid:
                g.set(x, y, Tile.solid)
    return g^


def scene(mut w: World[2], n: Int) raises:
    w.set_tiles(tile_grid())
    var cols = 50
    for i in range(n):
        var x = 3.0 + Real(i % cols) * 1.0 + Real((i // cols) % 2) * 0.25
        var y = 10.0 + Real(i // cols) * 1.1
        if i % 2 == 0:
            _ = w.add_body(Poly2.box(0.4, 0.4), Vec2(x, y), Rot2.identity(), Motion.dynamic)
        else:
            _ = w.add_body(Poly2.circle(Vec2(0, 0), 0.4), Vec2(x, y), Rot2.identity(), Motion.dynamic)


def run(mut w: World[2], ticks: Int) -> Int:
    var t0 = Int(perf_counter_ns())
    for _ in range(ticks):
        w.step(DT)
    return Int(perf_counter_ns()) - t0


def main() raises:
    var t = BenchTable("2D world on the same scene (17.106)")
    for n in [100, 500, 2000]:
        var w = World[2](Vec2(0, -9.8))
        scene(w, n)
        var fall = run(w, 300)
        var settle = run(w, 300)
        t.add("World[2], fall and pile (ticks 0-299), 65536-cell TileGrid2", n, "step", fall, 300)
        t.add("World[2], settled (ticks 300-599), " + String(w.awake_count()) + " awake", n, "step", settle, 300)
    t.print_report()
