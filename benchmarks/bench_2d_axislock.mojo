"""ROADMAP 17.106 (issue #173): a 2D scene run on the 3D solver with axis locks.

The measurement the 2D-physics decision rests on. One side-view level:
a 256 x 256 tile map (1 m tiles; an 8-row floor, two side walls and
staircase platforms), merged per row into static boxes the way a game
would load it, and N dynamic bodies (half boxes, half circles drawn as
spheres) dropped into it. Every dynamic body gets the 2.5D locks of
17.48 (linear z, angular x and y). Reported: mean step time over the
fall-and-pile window (ticks 0..299) and the settled window (300..599),
the static box count, and the per-body bytes the 3D path stores.
"""

from std.time import perf_counter_ns
from harness.bench import BenchTable
from geometry.vec import Real, Vec3
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)
comptime W = 256
comptime H = 256


def tile_map() -> List[Bool]:
    """The level: row 0 is the bottom. Floor rows 0..7, walls at x 0..1 and
    254..255 up to row 40, and a staircase of 6-tile platforms."""
    var t = List[Bool](length=W * H, fill=False)
    for y in range(H):
        for x in range(W):
            var solid = y < 8 or ((x < 2 or x >= W - 2) and y < 40)
            # staircase: every 12 columns a 6-wide platform, 3 rows higher each
            var step = x // 12
            if not solid and y == 12 + 3 * (step % 6) and (x % 12) < 6 and x > 20 and x < 236:
                solid = True
            t[y * W + x] = solid
    return t^


def add_tiles(mut sc: ContactScene6[QuatBody6], tiles: List[Bool]) -> Int:
    """Merge each row's solid runs into one static box (the conversion code a
    game writes for the 3D path; 16 lines). Returns the box count."""
    var n = 0
    for y in range(H):
        var x = 0
        while x < W:
            if not tiles[y * W + x]:
                x += 1
                continue
            var x0 = x
            while x < W and tiles[y * W + x]:
                x += 1
            var hx = Real(x - x0) * 0.5
            var c = Vec3(Real(x0) + hx, Real(y) + 0.5, 0, 0)
            _ = sc.add(QuatBody6.at_rest(c, Inertia3.box(1, hx, 0.5, 0.5)), Vec3(hx, 0.5, 0.5, 0), True)
            n += 1
    return n


def scene(mut sc: ContactScene6[QuatBody6], n: Int, locks: Bool) raises -> Int:
    var boxes = add_tiles(sc, tile_map())
    var cols = 50
    for i in range(n):
        var x = 3.0 + Real(i % cols) * 1.0 + Real((i // cols) % 2) * 0.25
        var y = 10.0 + Real(i // cols) * 1.1
        var p = Vec3(x, y, 0, 0)
        var id = sc.add(QuatBody6.at_rest(p, Inertia3.box(1, 0.4, 0.4, 0.4)), Vec3(0.4, 0.4, 0.4, 0), False) if i % 2 == 0 else sc.add_sphere(
            QuatBody6.at_rest(p, Inertia3.sphere(1, 0.4)), 0.4, False
        )
        if locks:
            sc.set_axis_locks(id, False, False, True, True, True, False)
    return boxes


def run(mut sc: ContactScene6[QuatBody6], ticks: Int) -> Int:
    var cfg = SolverConfig()
    cfg.broadphase = True
    var t0 = Int(perf_counter_ns())
    for _ in range(ticks):
        sc.step(DT, G, cfg)
    return Int(perf_counter_ns()) - t0


def main() raises:
    var t = BenchTable("2D scene on the 3D solver with 2.5D axis locks (17.106)")
    for n in [100, 500, 2000]:
        var sc = ContactScene6[QuatBody6]()
        var nb = scene(sc, n, True)
        var fall = run(sc, 300)
        var settle = run(sc, 300)
        t.add("locked, fall and pile (ticks 0-299), " + String(nb) + " static boxes", n, "step", fall, 300)
        t.add("locked, settled (ticks 300-599)", n, "step", settle, 300)
    t.print_report()
