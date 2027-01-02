"""Per-tick cost of `physics2d.dim_world.World[2]` native vs wasm64 (ROADMAP 17.106).

The scene of `benchmarks/bench_world2d.mojo` (256 x 256 tile level, N bodies
dropped into it). Native, `main` prints `n ticks ms_per_tick hash`; wasm64,
`w2_hash(n, ticks)` returns the hash and `w2_ms(n, ticks)` the ms per tick.

    LUDENS_WASM_ENTRY=tools/wasm/world2d_bench.mojo LUDENS_WASM_EXPORT='w2_*' bash scripts/wasm.sh build/w2bench.wasm
    LUDENS_WASM_ENTRY=tools/wasm/world2d_bench.mojo bash scripts/wasm.sh --native build/w2bench_ref
    python3 scripts/world2d_wasm_bench.py
"""

from std.time import perf_counter_ns
from geometry.vec import Real, Vec2
from physics2d.dim_world import World
from physics2d.shape2d import Poly2, Rot2
from physics2d.motion import Motion
from physics2d.tile2d import TileGrid2, Tile

comptime W = 256
comptime H = 256


def build(n: Int) raises -> World[2]:
    var w = World[2](Vec2(0, -9.8))
    var g = TileGrid2(Vec2(0, 0), 1, W, H)
    for y in range(H):
        for x in range(W):
            var solid = y < 8 or ((x < 2 or x >= W - 2) and y < 40)
            var step = x // 12
            if not solid and y == 12 + 3 * (step % 6) and (x % 12) < 6 and x > 20 and x < 236:
                solid = True
            if solid:
                g.set(x, y, Tile.solid)
    w.set_tiles(g^)
    var cols = 50
    for i in range(n):
        var x = 3.0 + Real(i % cols) * 1.0 + Real((i // cols) % 2) * 0.25
        var y = 10.0 + Real(i // cols) * 1.1
        if i % 2 == 0:
            _ = w.add_body(Poly2.box(0.4, 0.4), Vec2(x, y), Rot2.identity(), Motion.dynamic)
        else:
            _ = w.add_body(Poly2.circle(Vec2(0, 0), 0.4), Vec2(x, y), Rot2.identity(), Motion.dynamic)
    return w^


def run(n: Int, ticks: Int) raises -> Tuple[UInt64, Float64]:
    var w = build(n)
    var t0 = perf_counter_ns()
    for _ in range(ticks):
        w.step(Real(1.0 / 60.0))
    var ms = Float64(perf_counter_ns() - t0) / 1e6 / Float64(ticks)
    return (w.hash(), ms)


@export
def w2_hash(n: Int64, ticks: Int64) abi("C") -> UInt64:
    try:
        return run(Int(n), Int(ticks))[0]
    except:
        return 0


@export
def w2_ms(n: Int64, ticks: Int64) abi("C") -> Float64:
    """Milliseconds per tick (the module's clock import)."""
    try:
        return run(Int(n), Int(ticks))[1]
    except:
        return -1


def main() raises:
    for n in [500, 2000]:
        var r = run(n, 300)
        print(n, 300, r[1], hex(r[0]))
