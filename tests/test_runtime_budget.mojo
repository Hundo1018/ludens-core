# tier: system
# run: alone
"""`Runtime` under a step-time budget (ROADMAP 17.79,
`Runtime.advance_budgeted` with `physics.lod.SimBudget`).

  1. Ordinary: 200 boxes in piles; a budget of 1 ns (unreachable) walks the
     solver down to its minimum (1 iteration, 1 substep) and the runtime's
     config follows; a budget of 10 s keeps the maximum, `SolverConfig()`'s
     4 substeps x 2 iterations (17.100 item 4).
  2. Integration: with the huge budget `advance_budgeted` moves the bodies
     exactly as `advance` does (same config every tick); with the tiny one
     they move exactly as under `advance` with the budget's iterations and
     substeps written into `cfg` by hand each tick, and not as under the
     default: the reduced config is the one the solver ran. No check reads
     the clock (#277: 1691 against 1692 us on a shared macOS runner); what
     the reduction buys is an instruction count, in the ROADMAP.
  3. Extreme: `advance_budgeted` during an in-flight step raises.
"""

from harness.runner import Suite
from geometry.vec import Real, Vec3
from ecs.sparse_backend import SparseSetBackend
from ecs.transform import Transform
from physics.rigid6 import Inertia3, QuatBody6
from physics.lod import SimBudget
from gameplay.runtime import Runtime, RigidBodyRef

comptime DT: Real = 1.0 / 60.0
comptime Rt = Runtime[SparseSetBackend[Transform, RigidBodyRef], QuatBody6]


def _setup(mut rt: Rt):
    _ = rt.spawn_body(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 30, 0.5, 30)), Vec3(30, 0.5, 30, 0), True)
    for k in range(200):
        var x = Real(k % 20) * 0.6 - 6
        var z = Real((k // 20) % 5) * 0.6 - 1.5
        var y = 0.25 + 0.52 * Real(k // 100)
        _ = rt.spawn_body(QuatBody6.at_rest(Vec3(x, y, z, 0), Inertia3.box(1, 0.25, 0.25, 0.25)), Vec3(0.25, 0.25, 0.25, 0), False)


def _same(a: Rt, b: Rt) -> Bool:
    for i in range(len(a.scene.bset.bodies)):
        var p = a.scene.bset.bodies[i].pos
        var q = b.scene.bset.bodies[i].pos
        if p[0] != q[0] or p[1] != q[1] or p[2] != q[2]:
            return False
    return True


def main() raises:
    var s = Suite("runtime_budget")
    var tight = Rt(DT, Vec3(0, -9.8, 0, 0))
    _setup(tight)
    var tb = SimBudget(1)
    var by_hand = Rt(DT, Vec3(0, -9.8, 0, 0))
    _setup(by_hand)
    var full = Rt(DT, Vec3(0, -9.8, 0, 0))
    _setup(full)
    var follows = True
    var steps = 0
    var floor_at = -1
    for f in range(60):
        var it = tb.iters
        var sub = tb.substeps
        _ = tight.advance_budgeted(Float64(DT), tb)
        by_hand.cfg.iters = it
        by_hand.cfg.substeps = sub
        _ = by_hand.advance(Float64(DT))
        _ = full.advance(Float64(DT))
        follows = follows and _same(tight, by_hand)
        if tb.iters != it or tb.substeps != sub:
            steps += 1
        elif floor_at < 0:
            floor_at = f
    print("  1 ns budget: iters", tb.iters, "substeps", tb.substeps, " runtime cfg", tight.cfg.iters, "x", tight.cfg.substeps, " reductions", steps, " at the floor from tick", floor_at)
    s.check(tb.iters == 1 and tb.substeps == 1 and tight.cfg.iters == 1 and tight.cfg.substeps == 1, "an unreachable budget walks down to 1 iteration x 1 substep")
    s.check(follows, "every tick runs the config the budget chose, bit for bit")
    s.check(not _same(tight, full), "and that is not the default config's result")

    var loose = Rt(DT, Vec3(0, -9.8, 0, 0))
    _setup(loose)
    var plain = Rt(DT, Vec3(0, -9.8, 0, 0))
    _setup(plain)
    var lb = SimBudget(10_000_000_000)
    for _ in range(60):
        _ = loose.advance_budgeted(Float64(DT), lb)
        _ = plain.advance(Float64(DT))
    var same = _same(loose, plain)
    s.check(lb.iters == 2 and lb.substeps == 4 and same, "a generous budget keeps the 4 x 2 default and matches advance bit for bit")

    var h = plain.begin_advance(Float64(DT))
    var raised = False
    try:
        _ = plain.advance_budgeted(Float64(DT), lb)
    except:
        raised = True
    plain.execute(h)
    _ = plain.finish(h)
    s.check(raised, "advance_budgeted during an in-flight step raises")
    s.finish()
