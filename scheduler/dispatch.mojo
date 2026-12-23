"""Injectable parallel-for (ROADMAP 17.75): who runs the engine's fan-outs.

The engine's parallel loops (island solves, same-colour contact pairs,
batched differentiable worlds) are written as `Task`s -- a struct whose
`run(i)` handles item `i` -- and handed to `dispatch_for` with a `Dispatch`
value saying who runs them:

| case | runs `run(0..n)` |
|---|---|
| `Dispatch.parallel` (default) | `max.algorithm.parallelize` on the runtime's pool |
| `Dispatch.serial` | the calling thread, in order |
| `Dispatch.reverse` | the calling thread, last to first (a test of order independence) |
| `Dispatch.work_stealing` | `scheduler.workstealing.ws_parallel_for`: static split, idle workers steal the rest |
| `Dispatch.host` | a host function `host(ctx, n, task, data)` -- e.g. Godot's WorkerThreadPool or a Unity job -- which must call `task(data, i)` once for every i in [0, n) before returning, from any threads, in any order |

Contract for every fan-out site: items write disjoint state, so the result
does not depend on the dispatcher, the order, or the thread count (tested
bit-for-bit, `test_dispatch`). A host dispatcher may also run items inline
on the calling thread; `dispatch_for` does not hold any lock.

The host form crosses a C boundary: the task is passed as a thin C function
(`_task_trampoline[T]`, one per task type) plus a pointer to the task value,
which stays alive on the caller's stack for the duration of the call.
"""

from std.memory import alloc, Layout
from std.sys import num_physical_cores
from max.algorithm import parallelize
from .build_opts import SERIAL_ONLY
from .workstealing import ws_parallel_for

comptime Opaque = type_of(alloc[NoneType](Layout[NoneType](length=1)).unsafe_leak())
# void task(void* data, int64_t i)
comptime TaskFn = def(Opaque, Int64) thin abi("C") -> None
# void host_parallel_for(void* ctx, int64_t n, task_fn task, void* data)
comptime HostParallelFor = def(Optional[Opaque], Int64, TaskFn, Opaque) thin abi("C") -> None

trait Task:
    def run(self, i: Int): ...


@fieldwise_init
struct HostPool(ImplicitlyCopyable):
    """The host's parallel-for and the pointer it gets back as its first argument."""

    var run: HostParallelFor
    var ctx: Optional[Opaque]


union Dispatch(ImplicitlyCopyable):
    """Who runs the tasks of a `dispatch_for`; the table in the module docstring describes each case."""

    case parallel()
    case serial()
    case reverse()
    case work_stealing()
    case host(HostPool)


def _task_trampoline[T: Task](data: Opaque, i: Int64) abi("C"):
    data.unsafe_bitcast[T]()[].run(Int(i))


def _in_order[T: Task](mut task: T, n: Int):
    for i in range(n):
        task.run(i)


def _on_host[T: Task](host: HostPool, mut task: T, n: Int):
    var p = Pointer(to=task)
    host.run(host.ctx, Int64(n), _task_trampoline[T], p.unsafe_bitcast[NoneType]().unsafe_origin_cast[MutUnsafeUntrackedOrigin]())


def dispatch_for[T: Task](d: Dispatch, mut task: T, n: Int, workers: Int = 0):
    """Run `task.run(i)` for every i in [0, n) with dispatcher `d`;
    `workers > 0` caps the width of `Dispatch.parallel`."""
    if n <= 0:
        return
    match d:
        case .serial():
            _in_order(task, n)
        case .reverse():
            var i = n - 1
            while i >= 0:
                task.run(i)
                i -= 1
        case .host(host):
            _on_host(host, task, n)
        case .work_stealing():
            comptime if SERIAL_ONLY:
                _in_order(task, n)
            else:
                def steal_work(i: Int) {imm task}:
                    task.run(i)

                ws_parallel_for(steal_work, n, workers if workers > 0 else num_physical_cores())
        case .parallel():
            comptime if SERIAL_ONLY:
                _in_order(task, n)
            else:
                def work(i: Int) {imm task}:
                    task.run(i)

                if workers > 0:
                    parallelize(work, n, workers)
                else:
                    parallelize(work, n)
