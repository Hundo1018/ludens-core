"""ROADMAP 17.25: sleep API wake storm.

`wake(id)` on a SLEEPING body scans every body in the scene once to find the
ones sharing `id`'s island label (`physics.islands.wake_island`) --
O(bodies), not O(island size): it walks the same flat `BodySet` index space
`refresh_islands` already scans every step. On an AWAKE body it returns in
O(1) while `BodySet.sleep_mixed` is clear (#180): its island is then wholly
awake, so the scan would wake nobody.

Rows: "wake 1 of N" builds a single N-body island (island size == scene
size), lets it sleep, and wakes ONE body in it repeatedly -- the first call
scans, the rest find the island awake. "wake 1 asleep of N" puts the island
back to sleep before every call (timed: the wake only), the scan's cost.
"wake awake, N-body world" is the #180 case: `EmbedWorld.set_velocity`
waking a body of an N-sphere world that is falling, every body awake.
"""

from std.time import perf_counter_ns
from harness.bench import BenchTable
from geometry.vec import Real, Vec3
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)
comptime REPS = 3000


def _one_island(n: Int) raises -> ContactScene6[QuatBody6]:
    """N boxes shoulder-to-shoulder on a wide floor: touching neighbours
    union into ONE dynamic island (`refresh_islands`'s contact-graph
    union-find), then settle to sleep so the wake actually has sleeping
    state to flip."""
    var sc = ContactScene6[QuatBody6]()
    var half_w = Real(n) * 0.3 + 2
    _ = sc.add(
        QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, half_w, 0.5, 2)),
        Vec3(half_w, 0.5, 2, 0),
        True,
    )
    var bi = Inertia3.box(1, 0.24, 0.24, 0.24)
    for i in range(n):
        var x = Real(i) * 0.48 - Real(n) * 0.24
        _ = sc.add(
            QuatBody6.at_rest(Vec3(x, 0.24, 0, 0), bi), Vec3(0.24, 0.24, 0.24, 0), False,
        )
    for _ in range(200):
        sc.step_soft(DT, G)
    return sc^


def _wake_storm(mut sc: ContactScene6[QuatBody6], mid: Int, reps: Int) raises -> Int:
    var id = sc.bset.id_of(mid)
    var t0 = Int(perf_counter_ns())
    for _ in range(reps):
        sc.wake(id)
    return Int(perf_counter_ns()) - t0


def _wake_asleep(mut sc: ContactScene6[QuatBody6], mid: Int, reps: Int) raises -> Int:
    var id = sc.bset.id_of(mid)
    var n = len(sc.bset.bodies)
    var total = 0
    for _ in range(reps):
        for j in range(1, n):
            sc.bset.sleeping[j] = True
        var t0 = Int(perf_counter_ns())
        sc.wake(id)
        total += Int(perf_counter_ns()) - t0
    return total


def _falling(n: Int) raises -> ContactScene6[QuatBody6]:
    """N spheres in the air, one step in: every body awake, each its own island."""
    var sc = ContactScene6[QuatBody6]()
    var si = Inertia3.sphere(1, 0.3)
    for k in range(n):
        _ = sc.add_sphere(QuatBody6.at_rest(Vec3(Real(k % 100) * 2, 5, Real(k // 100) * 2, 0), si), 0.3, False)
    sc.step_soft(DT, G)
    return sc^


def _wake_awake(mut sc: ContactScene6[QuatBody6], reps: Int) raises -> Int:
    var n = len(sc.bset.bodies)
    var t0 = Int(perf_counter_ns())
    for k in range(reps):
        sc.wake(sc.bset.id_of((k * 37) % n))
    return Int(perf_counter_ns()) - t0


def main() raises:
    var t = BenchTable("Sleep API: wake(1 body) cost vs island/scene size")
    var ns = [16, 64, 256, 1024]
    for i in range(len(ns)):
        var n = ns[i]
        var sc = _one_island(n)
        var mid = n // 2 + 1  # a body in the middle of the island (slot 0 is the floor)
        t.add("wake 1 of N", n, "wake", _wake_storm(sc, mid, REPS), REPS)
        t.add("wake 1 asleep of N", n, "wake", _wake_asleep(sc, mid, 300), 300)
    for n in [1000, 10000]:
        var sc = _falling(n)
        t.add("wake awake, N-body world", n, "wake", _wake_awake(sc, REPS), REPS)
    t.print_report()
