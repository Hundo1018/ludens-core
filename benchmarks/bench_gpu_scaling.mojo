"""ROADMAP 3.2 gate: GPU XPBD cloth particle-count scaling from 10^4 to 10^6, with CPU/GPU parity at every size.

Square sheets 100x100 (10^4), 256x256 (6.6e4), 512x512 (2.6e5), 724x724 (5.2e5) and 1000x1000 (10^6); 60 steps x 8
gather-Jacobi iterations (the `bench_gpu_cloth` setup). Each size runs once on the CPU (`cpu_cloth_run`) and three
times on the GPU on one shared `DeviceContext` (median kept); the GPU column is end to end (upload, 60 steps, one
readback). `max |cpu - gpu|` is the largest per-particle position difference after the run: the same arithmetic on
both sides, so it stays at float-scheduling noise. Hosts without an accelerator print only the CPU rows.
"""

from std.sys import has_accelerator
from std.time import perf_counter_ns
from max.gpu.host import DeviceContext
from harness.bench import BenchTable
from physics.gpu_cloth import cpu_cloth_run, gpu_cloth_run_ctx, ClothState

comptime STEPS = 60
comptime ITERS = 8
comptime DT: Float32 = 1.0 / 60.0
comptime REST: Float32 = 0.05


def _max_diff(a: ClothState, b: ClothState) -> Float64:
    var m = Float64(0)
    for i in range(len(a.x)):
        m = max(m, abs(Float64(a.x[i]) - Float64(b.x[i])))
        m = max(m, abs(Float64(a.y[i]) - Float64(b.y[i])))
        m = max(m, abs(Float64(a.z[i]) - Float64(b.z[i])))
    return m


def _cpu[W: Int, H: Int](mut t: BenchTable, label: String) -> ClothState:
    var c0 = Int(perf_counter_ns())
    var cpu = cpu_cloth_run[W, H](STEPS, ITERS, DT, REST)
    t.add("CPU " + label, W * H, "step", Int(perf_counter_ns()) - c0, STEPS)
    return cpu^


def _gpu[W: Int, H: Int](mut ctx: DeviceContext, mut t: BenchTable, mut p: BenchTable, cpu: ClothState, label: String) raises:
    var warm = gpu_cloth_run_ctx[W, H](ctx, 2, ITERS, DT, REST)
    _ = warm.x[0]
    var r = List[Int]()
    var last = ClothState()
    for _ in range(3):
        var g0 = Int(perf_counter_ns())
        last = gpu_cloth_run_ctx[W, H](ctx, STEPS, ITERS, DT, REST)
        r.append(Int(perf_counter_ns()) - g0)
    var med = max(min(r[0], r[1]), min(max(r[0], r[1]), r[2]))
    t.add("GPU " + label, W * H, "step", med, STEPS)
    p.add("max |cpu - gpu| " + label + ": " + String(_max_diff(cpu, last)), W * H, "particle", 0, 1)


def main() raises:
    var t = BenchTable("XPBD cloth scaling 10^4 -> 10^6 particles (60 steps x 8 Jacobi iters, GPU median of 3)")
    var p = BenchTable("CPU/GPU parity after 60 steps")
    var c1 = _cpu[100, 100](t, "100x100 (10k)")
    var c2 = _cpu[256, 256](t, "256x256 (66k)")
    var c3 = _cpu[512, 512](t, "512x512 (262k)")
    var c4 = _cpu[724, 724](t, "724x724 (524k)")
    var c5 = _cpu[1000, 1000](t, "1000x1000 (1M)")
    comptime if has_accelerator():
        # one DeviceContext per process: several hang (bench_gpu_cloth, 2026-07-13)
        var ctx = DeviceContext()
        _gpu[100, 100](ctx, t, p, c1, "100x100 (10k)")
        _gpu[256, 256](ctx, t, p, c2, "256x256 (66k)")
        _gpu[512, 512](ctx, t, p, c3, "512x512 (262k)")
        _gpu[724, 724](ctx, t, p, c4, "724x724 (524k)")
        _gpu[1000, 1000](ctx, t, p, c5, "1000x1000 (1M)")
        t.print_report()
        p.print_report()
    else:
        print("(no GPU: only CPU rows)")
        t.print_report()
