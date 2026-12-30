"""What handing a fan-out to each dispatcher costs per step (ROADMAP 17.75).

`test_dispatch` proves that every dispatcher gives the same bits; this prints
the time. The dispatchers:

  serial        the calling thread, in order: the work with nothing around it
  runtime pool  `Dispatch.parallel`, the default
  work stealing `Dispatch.work_stealing`
  host, inline  a C callback that runs the items on the calling thread: the
                price of the C boundary alone
  host pool     a C callback that hands the items to a thread pool (here the
                runtime's own), standing in for a host engine's job system

Four tables:
  1. One `dispatch_for` over n items that each do almost nothing, 1 us or
     10 us of arithmetic. With items that do almost nothing the time IS the
     cost of the dispatcher.
  2. One physics step (`cfg.parallel`, one fan-out over the islands per step)
     with 10 to 10,000 separate columns of 1 or 8 boxes.
  3. The same step at a pinned number of workers.
  4. Non-blocking stepping: a frame that steps the physics and does host work
     of about the same length, one after the other and side by side
     (`begin_advance` / `execute` on another thread / `finish`).

Times are medians. In tables 2 to 4 the variants take turns step by step in
identical worlds, so a busy moment of the machine meets all of them.

Run with: `mojo run -I build benchmarks/bench_dispatch.mojo`.
"""

from std.benchmark import keep
from std.sys import num_physical_cores
from max.algorithm import parallelize
from harness.bench import now
from geometry.vec import Real, Vec3
from ecs.sparse_backend import SparseSetBackend
from ecs.transform import Transform
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig
from gameplay.runtime import Runtime, RigidBodyRef
from scheduler.dispatch import Dispatch, HostPool, Opaque, Task, TaskFn, dispatch_for

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)
comptime Rt = Runtime[SparseSetBackend[Transform, RigidBodyRef], QuatBody6]


def host_inline(ctx: Optional[Opaque], n: Int64, task: TaskFn, data: Opaque) abi("C"):
    for i in range(Int(n)):
        task(data, Int64(i))


def host_pool(ctx: Optional[Opaque], n: Int64, task: TaskFn, data: Opaque) abi("C"):
    def item(i: Int) {imm task, imm data}:
        task(data, Int64(i))

    parallelize(item, Int(n))


def dispatchers() -> List[Dispatch]:
    return [
        Dispatch.serial(), Dispatch.parallel(), Dispatch.work_stealing(),
        Dispatch.host(HostPool(host_inline, None)), Dispatch.host(HostPool(host_pool, None)),
    ]


comptime HEAD = "serial | runtime pool | work stealing | host, inline | host pool |"


def median(var xs: List[Int]) -> Float64:
    sort(xs)
    return Float64(xs[len(xs) // 2])


def num(x: Float64) -> String:
    """Two decimals below 10, one below 100, none above."""
    var p = 100 if x < 10 else (10 if x < 100 else 1)
    var v = Int(x * Float64(p) + 0.5)
    if p == 1:
        return String(v)
    var f = v % p
    return String(v // p) + (".0" if p == 100 and f < 10 else ".") + String(f)


def churn(seed: Int, rounds: Int) -> Int:
    var h = seed
    for _ in range(rounds):
        h = (h * 1103515245 + 12345) & 0x7FFFFFFF
    return h


struct Churn(Task):
    """Item i writes slot i after `rounds` steps of arithmetic."""

    var out: List[Int]
    var rounds: Int

    def __init__(out self, n: Int, rounds: Int):
        self.out = List[Int](length=n, fill=0)
        self.rounds = rounds

    def run(self, i: Int):
        self.out.unsafe_ptr().unsafe_mut_cast[True]().unsafe_offset(i)[] = churn(i, self.rounds)


def rounds_per_us() -> Float64:
    var best = Int.max
    for k in range(20):
        var t0 = now()
        keep(churn(k, 200000))
        best = min(best, now() - t0)
    return 200000.0 * 1000.0 / Float64(best)


def fan_outs(per_us: Float64):
    print("### one fan-out: microseconds by dispatcher\n")
    print("| each item | items |", HEAD)
    print("|---|---:|---:|---:|---:|---:|---:|")
    var ds = dispatchers()
    for grain in range(3):
        var rounds = 0 if grain == 0 else Int(per_us * (1.0 if grain == 1 else 10.0))
        for n in [1, 10, 100, 1000, 10000]:
            if grain == 2 and n == 10000:
                continue
            var line = String("| ") + ("almost nothing" if grain == 0 else ("1 us" if grain == 1 else "10 us")) + " | " + String(n) + " |"
            var task = Churn(n, rounds)
            var times = List[List[Int]]()
            for _ in range(len(ds)):
                times.append(List[Int]())
            for r in range(101 if n < 1000 else 41):
                for k in range(len(ds)):
                    var t0 = now()
                    dispatch_for(ds[k], task, n)
                    if r > 0:
                        times[k].append(now() - t0)
            keep(task.out[n - 1])
            for k in range(len(ds)):
                line += " " + num(median(times[k].copy()) / 1000) + " |"
            print(line)
    print()


def columns(islands: Int, height: Int) raises -> ContactScene6[QuatBody6]:
    """`islands` separate columns of `height` boxes at rest on one floor."""
    var sc = ContactScene6[QuatBody6]()
    var side = 1
    while side * side < islands:
        side += 1
    var half = Real(side) + 2
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, half, 0.5, half)), Vec3(half, 0.5, half, 0), True)
    var inertia = Inertia3.box(1, 0.25, 0.25, 0.25)
    for c in range(islands):
        for j in range(height):
            var p = Vec3(Real(c % side) * 1.5 - half * 0.7, 0.25 + 0.5 * Real(j), Real(c // side) * 1.5 - half * 0.7, 0)
            var id = sc.add(QuatBody6.at_rest(p, inertia), Vec3(0.25, 0.25, 0.25, 0), False)
            sc.set_can_sleep(id, False)
    return sc^


def step_medians(islands: Int, height: Int, cfgs: List[SolverConfig], rounds: Int) raises -> List[Float64]:
    """Milliseconds per step under each config, in worlds that take turns."""
    var scenes = List[ContactScene6[QuatBody6]]()
    var times = List[List[Int]]()
    for _ in range(len(cfgs)):
        scenes.append(columns(islands, height))
        times.append(List[Int]())
    for r in range(rounds + 5):
        for k in range(len(cfgs)):
            var t0 = now()
            scenes[k].step(DT, G, cfgs[k])
            if r >= 5:
                times[k].append(now() - t0)
    var out = List[Float64]()
    for k in range(len(cfgs)):
        out.append(median(times[k].copy()) / 1.0e6)
    return out^


def config(d: Dispatch, workers: Int = 0) -> SolverConfig:
    var cfg = SolverConfig()
    cfg.broadphase = True
    cfg.parallel = True
    cfg.dispatch = d
    cfg.workers = workers
    return cfg


def steps() raises:
    print("### one physics step, islands through each dispatcher: milliseconds\n")
    print("| islands | boxes in each |", HEAD)
    print("|---:|---:|---:|---:|---:|---:|---:|")
    var cfgs = List[SolverConfig]()
    for d in dispatchers():
        cfgs.append(config(d))
    for height in [1, 8]:
        for islands in [10, 100, 1000, 10000]:
            if height == 8 and islands == 10000:
                continue
            var ms = step_medians(islands, height, cfgs, 200 if islands <= 100 else (60 if islands * height <= 1000 else 25))
            var line = "| " + String(islands) + " | " + String(height) + " |"
            for m in ms:
                line += " " + num(m) + " |"
            print(line)
    print()


def widths() raises:
    var cores = num_physical_cores()
    print("### workers: 1,000 islands of 8 boxes, milliseconds per step (" + String(cores) + " cores)\n")
    print("| workers | runtime pool | work stealing |")
    print("|---:|---:|---:|")
    var cfgs = List[SolverConfig]()
    for w in range(1, cores + 1):
        cfgs.append(config(Dispatch.parallel(), w))
        cfgs.append(config(Dispatch.work_stealing(), w))
    var ms = step_medians(1000, 8, cfgs, 25)
    for w in range(cores):
        print("| " + String(w + 1) + " | " + num(ms[2 * w]) + " | " + num(ms[2 * w + 1]) + " |")
    print()


def runtime_world(n: Int) raises -> Rt:
    var rt = Rt(DT, G)
    rt.cfg.broadphase = True
    rt.cfg.lin_sleep_tol = 0  # nothing falls asleep: every frame costs the same
    _ = rt.spawn_body(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 60, 0.5, 60)), Vec3(60, 0.5, 60, 0), True)
    for i in range(n):
        var p = Vec3(Real(i % 40) - 20, 0.25 + 0.5 * Real(i // 1600), Real((i // 40) % 40) - 20, 0)
        _ = rt.spawn_body(QuatBody6.at_rest(p, Inertia3.box(1, 0.25, 0.25, 0.25)), Vec3(0.25, 0.25, 0.25, 0), False)
    return rt^


def overlap(per_us: Float64) raises:
    print("### non-blocking stepping: milliseconds per frame\n")
    print("| boxes | physics alone | host work alone | one after the other | side by side | overlap |")
    print("|---:|---:|---:|---:|---:|---:|")
    for n in [100, 1000, 4000]:
        var a = runtime_world(n)
        var b = runtime_world(n)
        var c = runtime_world(n)
        var warm = List[Int]()
        for _ in range(12):
            var t0 = now()
            _ = c.advance(Float64(DT))
            warm.append(now() - t0)
        var rounds = Int(per_us * median(warm^) / 1000)
        var physics = List[Int]()
        var work = List[Int]()
        var serial = List[Int]()
        var split = List[Int]()
        for f in range(65):
            var t0 = now()
            _ = c.advance(Float64(DT))
            var t1 = now()
            keep(churn(f, rounds))
            var t2 = now()
            _ = a.advance(Float64(DT))
            keep(churn(f, rounds))
            var t3 = now()
            var h = b.begin_advance(Float64(DT))
            var p = Pointer(to=b).unsafe_origin_cast[MutUnsafeUntrackedOrigin]()

            def half(i: Int) {imm p, imm h, imm f, imm rounds}:
                if i == 0:
                    try:
                        p[].execute(h)
                    except:
                        pass  # `finish` raises when the step did not run
                else:
                    keep(churn(f, rounds))

            parallelize(half, 2, 2)
            _ = b.finish(h)
            var t4 = now()
            if f >= 5:
                physics.append(t1 - t0)
                work.append(t2 - t1)
                serial.append(t3 - t2)
                split.append(t4 - t3)
        var tp = median(physics^)
        var tw = median(work^)
        var ts = median(serial^)
        var tb = median(split^)
        # 100 %: the shorter of the two is hidden completely behind the other
        var share = Int((ts - tb) / min(tp, tw) * 100 + 0.5)
        print("| " + String(n) + " | " + num(tp / 1e6) + " | " + num(tw / 1e6) + " | " + num(ts / 1e6) + " | " + num(tb / 1e6) + " | " + String(share) + " % |")
    print()


def main() raises:
    # the first fan-out of a process also starts the pool's threads
    var warm = Churn(64, 1000)
    dispatch_for(Dispatch.parallel(), warm, 64)
    var per_us = rounds_per_us()
    fan_outs(per_us)
    steps()
    widths()
    overlap(per_us)
