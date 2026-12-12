"""ROADMAP 17.107 probe: the hashes of `dim_world_bench`'s scenes as wasm64
exports, and as `main` for the native reference build
(`scripts/dim_probe.py --wasm`).

    dw_hash(d, n, ticks): d = 2 -> World[2], d = 3 -> World[3], d = 0 -> World2
"""

from geometry.vec import Real, Vec2, Vec3
from physics2d.world2d import World2
from physics2d.dim_world import World
from dim_world_bench import scene_world2, scene_d2, scene_d3, hex, DT


def run(d: Int, n: Int, ticks: Int) raises -> UInt64:
    if d == 0:
        var w = World2(Vec2(0, -9.8))
        scene_world2(w, n)
        for _ in range(ticks):
            w.step(DT)
        return w.hash()
    if d == 2:
        var w = World[2](Vec2(0, -9.8))
        scene_d2(w, n)
        for _ in range(ticks):
            w.step(DT)
        return w.hash()
    var w = World[3](Vec3(0, -9.8, 0, 0))
    _ = scene_d3(w, n)
    for _ in range(ticks):
        w.step(DT)
    return w.hash()


@export
def dw_hash(d: Int64, n: Int64, ticks: Int64) abi("C") -> UInt64:
    try:
        return run(Int(d), Int(n), Int(ticks))
    except:
        return 0


def main() raises:
    for d in [0, 2, 3]:
        for n in [100, 500]:
            print(d, n, hex(run(d, n, 300)))
