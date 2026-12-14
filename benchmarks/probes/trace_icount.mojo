"""Fixed workload for the trace overhead instruction count (ROADMAP 17.10).

`N` resting boxes that never sleep (`-D N=`, default 256) stepped `-D STEPS=`
times (default 30) with the default solver configuration, the trace buffer
in ring mode and `TraceBuffer.enabled` set by `-D TRACE_ENABLED=0|1`.
`scripts/trace_icount.py` builds it with and without `-D LUDENS_TRACE`, runs
each under cachegrind and subtracts a `STEPS=0` build, so the counts are the
steps' alone.
"""

from std.sys import get_defined_int
from std.math import sqrt
from std.benchmark import keep
from diag.trace import TraceBuffer
from geometry.vec import Real, Vec3
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig


def main() raises:
    comptime n = get_defined_int["N", 256]()
    comptime steps = get_defined_int["STEPS", 30]()
    comptime enabled = get_defined_int["TRACE_ENABLED", 1]()
    var sc = ContactScene6[QuatBody6]()
    sc.trace = TraceBuffer(4096)
    sc.trace.ring = True
    sc.trace.enabled = enabled != 0
    var side = Int(sqrt(Float64(n))) + 1
    var hw = Real(side) * 0.4 + 2
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, hw, 0.5, hw)), Vec3(hw, 0.5, hw, 0), True)
    for i in range(n):
        var x = Real(i % side) * 0.6 - Real(side) * 0.3
        var z = Real(i // side) * 0.6 - Real(side) * 0.3
        var id = sc.add(QuatBody6.at_rest(Vec3(x, 0.2, z, 0), Inertia3.box(1, 0.2, 0.2, 0.2)), Vec3(0.2, 0.2, 0.2, 0), False)
        sc.set_can_sleep(id, False)
    var cfg = SolverConfig()
    cfg.broadphase = True
    for _ in range(steps):
        sc.step(1.0 / 60.0, Vec3(0, -9.8, 0, 0), cfg)
    keep(sc.bset.bodies[3].pos[1])
    keep(len(sc.trace.events) + sc.trace.dropped)
