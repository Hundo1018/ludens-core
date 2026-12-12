"""ROADMAP 17.107 probe: one program of `dim_world_bench` for an instruction
count (`scripts/dim_probe.py` runs it under cachegrind).

    dim_world_icount <w2 | d2 | d3 | s6> <bodies> <ticks>

`w2` is `World2`, `d2` / `d3` are `World[2]` / `World[3]`, `s6` is
`ContactScene6`. With 0 ticks only the scene is built, so the cost of the
steps is the difference of two runs. Prints the hash (`w2`, `d2`, `d3`).
"""

from std.sys import argv
from geometry.vec import Real, Vec2, Vec3
from physics2d.world2d import World2
from physics.rigid6 import QuatBody6
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig
from physics2d.dim_world import World
from dim_world_bench import scene_world2, scene_d2, scene_d3, scene_solver6, hex, DT


def main() raises:
    var args = argv()
    if len(args) < 4:
        raise Error("usage: dim_world_icount <w2|d2|d3|s6> <bodies> <ticks>")
    var which = String(args[1])
    var n = Int(String(args[2]))
    var ticks = Int(String(args[3]))
    if which == "w2":
        var w = World2(Vec2(0, -9.8))
        scene_world2(w, n)
        for _ in range(ticks):
            w.step(DT)
        print(hex(w.hash()))
    elif which == "d2":
        var w = World[2](Vec2(0, -9.8))
        scene_d2(w, n)
        for _ in range(ticks):
            w.step(DT)
        print(hex(w.hash()))
    elif which == "d3":
        var w = World[3](Vec3(0, -9.8, 0, 0))
        _ = scene_d3(w, n)
        for _ in range(ticks):
            w.step(DT)
        print(hex(w.hash()))
    elif which == "s6":
        var sc = ContactScene6[QuatBody6]()
        scene_solver6(sc, n)
        var cfg = SolverConfig()
        cfg.broadphase = True
        for _ in range(ticks):
            sc.step(DT, Vec3(0, -9.8, 0, 0), cfg)
        print("-")
    else:
        raise Error("unknown program " + which)
