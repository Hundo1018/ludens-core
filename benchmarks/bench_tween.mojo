"""Easing dispatch cost (comptime vs runtime) and `Tween[T]` per-frame
update cost across `Real`, `Vec3` and PGA `Motor3` (screw interpolation).

Table 1: `ease[e](t)` (`e` a COMPTIME parameter, no branch) against
`ease_dyn(e, t)` (`e` a run-time `Ease`, picked by a `match` on the curve and
one on the side) for the SAME easing, so the delta is dispatch cost alone.
`Ease(.quad, .start)` and `Ease(.bounce, .both)` are an early and the last
case of the `match`.

Table 2 is `Tween[T].value()` per tween per frame, N = 1e3..1e5, across the
three interpolants the design note names: `lerp_real`, `lerp_vec3`, and
`geodesic3` (screw interpolation -- the whole point of a motor `Tween`
instead of lerp+slerp, see `procedural/tween.mojo`'s module docstring and
`docs/CATEGORY.md` §3). The gap between `lerp_vec3` and `geodesic3` is the
cost of that correctness: `geodesic3` does two `log`/`exp` motor operations
per call (`geometry/galie.mojo`) against `lerp_vec3`'s one FMA.

Run: `flock /tmp/claude-1000/bench.lock pixi run mojo run -I build
benchmarks/bench_tween.mojo` (single-lane machine, see 17.35 design note
preamble).
"""

from std.benchmark import keep
from harness.bench import BenchTable, now
from geometry.vec import Real, Vec3
from geometry.motor import Motor3
from geometry.quat import Quat
from geometry.galie import geodesic3
from procedural.tween import Tween, LerpReal, LerpVec3, GeodesicMotor3, ease, ease_dyn, lerp_real, lerp_vec3, Ease

comptime N_EASE = 2_000_000


def _bench_comptime_ease[e: Ease](mut table: BenchTable, tag: String):
    var acc = Real(0)
    var t0 = now()
    for i in range(N_EASE):
        var t = Real(i % 1000) * 0.001
        acc += ease[e](t)
    var t1 = now()
    keep(acc)
    table.add(tag, N_EASE, "comptime", t1 - t0, N_EASE)


def _bench_runtime_ease(mut table: BenchTable, tag: String, e_in: Ease):
    var e = e_in  # runtime variable, not a bracket literal at the call
    var acc = Real(0)
    var t0 = now()
    for i in range(N_EASE):
        var t = Real(i % 1000) * 0.001
        acc += ease_dyn(e, t)
    var t1 = now()
    keep(acc)
    table.add(tag, N_EASE, "runtime", t1 - t0, N_EASE)


def _sizes() -> List[Int]:
    return [1_000, 10_000, 100_000]


def _bench_tween_real(mut table: BenchTable, n: Int):
    var tws = List[Tween[LerpReal, Ease(.quad, .both)]]()
    for i in range(n):
        var d = 1.0 + Real(i % 7) * 0.1
        tws.append(
            Tween[LerpReal, Ease(.quad, .both)](0.0, 10.0, d, LerpReal())
        )
    for i in range(n):
        _ = tws[i].advance(0.05)
    var acc = Real(0)
    var t0 = now()
    for i in range(n):
        acc += tws[i].value()
    var t1 = now()
    keep(acc)
    table.add("real(lerp)", n, "value()", t1 - t0, n)


def _bench_tween_vec3(mut table: BenchTable, n: Int):
    var tws = List[Tween[LerpVec3, Ease(.quad, .both)]]()
    for i in range(n):
        var d = 1.0 + Real(i % 7) * 0.1
        tws.append(
            Tween[LerpVec3, Ease(.quad, .both)](
                Vec3(0, 0, 0, 0), Vec3(10, 20, 30, 0), d, LerpVec3()
            )
        )
    for i in range(n):
        _ = tws[i].advance(0.05)
    var acc = Vec3(0, 0, 0, 0)
    var t0 = now()
    for i in range(n):
        acc += tws[i].value()
    var t1 = now()
    keep(Int(acc[0]))
    table.add("vec3(lerp)", n, "value()", t1 - t0, n)


def _bench_tween_motor(mut table: BenchTable, n: Int):
    var qb = Quat.from_axis_angle(Vec3(0, 0, 1, 0), Real(1.0))
    var mb = Motor3.from_quat_translation(qb, Vec3(5, 0, 0, 0))
    var ma = Motor3.identity()
    var tws = List[Tween[GeodesicMotor3, Ease(.quad, .both)]]()
    for i in range(n):
        var d = 1.0 + Real(i % 7) * 0.1
        tws.append(
            Tween[GeodesicMotor3, Ease(.quad, .both)](ma, mb, d, GeodesicMotor3())
        )
    for i in range(n):
        _ = tws[i].advance(0.05)
    var acc = Real(0)
    var t0 = now()
    for i in range(n):
        acc += tws[i].value().s
    var t1 = now()
    keep(acc)
    table.add("motor3(geodesic)", n, "value()", t1 - t0, n)


def main() raises:
    var t1 = BenchTable("Easing dispatch -- comptime vs runtime (N=2e6 calls)")
    _bench_comptime_ease[Ease(.quad, .start)](t1, "quad_in")
    _bench_runtime_ease(t1, "quad_in", Ease(.quad, .start))
    _bench_comptime_ease[Ease(.bounce, .both)](t1, "bounce_inout")
    _bench_runtime_ease(t1, "bounce_inout", Ease(.bounce, .both))
    t1.print_report()

    var t2 = BenchTable("Tween[T].value() per tween per frame, N=1e3..1e5")
    var ns = _sizes()
    for i in range(len(ns)):
        _bench_tween_real(t2, ns[i])
        _bench_tween_vec3(t2, ns[i])
        _bench_tween_motor(t2, ns[i])
    t2.print_report()
