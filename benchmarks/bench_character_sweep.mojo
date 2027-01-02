"""Character controller sweep seam (ROADMAP 17.1): exact shape sweep vs the
raycast approximation, one `update` each.

The same walk as `bench_character` (circles over a floor scattered with N
static boxes and steps) run with `CharacterController` (`ShapeSweep`) and
`CharacterControllerOf[3, RaySweep]`, plus one capsule sweep in isolation.
`RaySweep` casts up to 1 + 256 + 32 x 5 = 417 rays per sweep before the two
refinement squares (about half of them face the move); its rays go through
`ray_cast_batch`, one query index per sweep. "64 dirs" is the coarse
setting that fails the parity test on stairs.

Run: pixi run mojo run -I build benchmarks/bench_character_sweep.mojo
"""

from std.benchmark import keep
from std.math import sin, cos
from harness.bench import BenchTable, now
from geometry.vec import Real, Vec3
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from gameplay.character import CharacterControllerOf, CharacterConfig, CharacterSweep, ShapeSweep, RaySweep
from geometry.quat import Quat
from collision.walk_scene import WalkFilter, WalkShape

comptime STEPS = 120
comptime CASTS = 200


def _scene(n: Int) -> ContactScene6[QuatBody6]:
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 1, 1, 1)), Vec3(100, 1, 100, 0), True)
    for k in range(n):
        var a = Real(k) * 2.399963
        var r = Real(2) + Real(k) * 0.15
        var h = Real(0.1) if k % 2 == 0 else Real(0.6)
        _ = sc.add(QuatBody6.at_rest(Vec3(r * cos(a), h, r * sin(a), 0), Inertia3.box(1, 1, 1, 1)), Vec3(0.4, h, 0.4, 0), True)
    return sc^


def _walk[S: CharacterSweep](mut table: BenchTable, name: String, n: Int, sw: S = S()):
    var sc = _scene(n)
    var c = CharacterControllerOf[3, S](Vec3(0, 0.92, 0, 0), CharacterConfig.default(), -1, sw)
    var t0 = now()
    for i in range(STEPS):
        var a = Real(i) * 0.05
        c.update(sc, Vec3(2 * cos(a), 0, 2 * sin(a), 0), 0, 1.0 / 60.0, Vec3(0, -9.8, 0, 0))
    table.add(name, n, "update", now() - t0, STEPS)
    keep(c.position[0])


def _cast[S: CharacterSweep](mut table: BenchTable, name: String, n: Int, sw: S = S()):
    var sc = _scene(n)
    var f = WalkFilter.all()
    var capsule = WalkShape[3](Vec3(0, 1, 0, 0), 0.6, 0.3, -1, Quat.identity())
    var t0 = now()
    var acc = Real(0)
    for i in range(CASTS):
        var a = Real(i) * 0.031
        var d = Vec3(cos(a), Real(-0.2), sin(a), 0)
        var h = sw.cast(sc, capsule, Vec3(0, 0.92, 0, 0), d / 1.0198039, 3, f)
        acc += h.t
    table.add(name, n, "capsule sweep", now() - t0, CASTS)
    keep(acc)


def _coarse() -> RaySweep:
    """64 directions, 16 x 3 ring rays: about 4x fewer rays, and too
    coarse for steps (test_character_sweep: a staircase run ends 4 m short)."""
    var r = RaySweep()
    r.sphere_dirs = 64
    r.ring_dirs = 16
    r.rings = 3
    return r


def main():
    var table = BenchTable("Character sweep seam (17.1): shape sweep vs raycast approximation")
    for n in [0, 16, 64, 256]:
        _walk[ShapeSweep](table, "shape sweep", n)
        _walk[RaySweep](table, "ray sweep", n)
        _walk[RaySweep](table, "ray sweep, 64 dirs", n, _coarse())
    for n in [0, 64, 256]:
        _cast[ShapeSweep](table, "shape sweep", n)
        _cast[RaySweep](table, "ray sweep", n)
        _cast[RaySweep](table, "ray sweep, 64 dirs", n, _coarse())
    table.print_report()
