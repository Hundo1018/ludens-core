"""Steady-state allocation probe (ROADMAP 17.79), driven by
`scripts/alloc_probe.py` under an LD_PRELOAD malloc counter.

Each scene is warmed up, then `MARKS` markers are dropped around a fixed
number of steps; a marker is a `sched_yield` call, which the counter shim
intercepts to print the number of allocations so far. The driver turns
consecutive marks into allocations per step.
"""

from scheduler.dispatch import Dispatch
from std.ffi import external_call
from geometry.vec import Real, Vec3
from geometry.quat import Quat
from physics.body_set import BodyId
from physics.joints6 import Joint6
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig
from ecs.sparse_backend import SparseSetBackend
from ecs.transform import Transform
from gameplay.runtime import Runtime, RigidBodyRef

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)
comptime WARM = 60
comptime STEPS = 30


def mark(name: StringLiteral):
    print("SCENE", name, flush=True)
    _ = external_call["sched_yield", Int32]()


def pile(n: Int) raises -> ContactScene6[QuatBody6]:
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 30, 0.5, 30)), Vec3(30, 0.5, 30, 0), True)
    for k in range(n):
        var id = sc.add(QuatBody6.at_rest(Vec3(Real(k % 10) * 1.2 - 6, 0.25 + 0.5 * Real(k // 100), Real((k // 10) % 10) * 1.2 - 6, 0), Inertia3.box(1, 0.25, 0.25, 0.25)), Vec3(0.25, 0.25, 0.25, 0), False)
        sc.set_can_sleep(id, False)
    return sc^


def run(name: StringLiteral, cfg: SolverConfig) raises:
    var sc = pile(200)
    for _ in range(WARM):
        sc.step(DT, G, cfg)
    mark(name)
    for _ in range(STEPS):
        sc.step(DT, G, cfg)
    mark(name)


def run_landing(name: StringLiteral) raises:
    """130 boxes at rest and 60 that land one after the other, one per step from step 45 on: the contact count reaches a new
    maximum in every measured step. Memory that grows by exactly what is missing allocates in each of them; memory that
    grows by a factor already has the room."""
    var sc = pile(130)
    sc.events_on = True
    for k in range(60):
        var t = DT * Real(45 + k)
        var id = sc.add_sphere(QuatBody6.at_rest(Vec3(Real(k % 10) * 1.2 - 6, 0.2 + 4.9 * t * t, 10 + Real(k // 10) * 1.2, 0), Inertia3.sphere(1, 0.2)), 0.2, False)
        sc.set_can_sleep(id, False)
    for _ in range(WARM):
        sc.step_soft(DT, G)
    var before = len(sc.cache)
    mark(name)
    for _ in range(STEPS):
        sc.step_soft(DT, G)
    mark(name)
    print("landing contacts", before, "->", len(sc.cache))


def run_hulls(name: StringLiteral, mesh: Bool) raises:
    """40 cube-shaped hulls at rest on a box floor or on a 2-triangle mesh floor: shapes whose contact code still builds lists."""
    var sc = ContactScene6[QuatBody6]()
    if mesh:
        var v: List[Real] = [-30, 0, -30, 30, 0, -30, 30, 0, 30, -30, 0, 30]
        var t: List[Int] = [0, 2, 1, 0, 3, 2]
        _ = sc.add_trimesh(QuatBody6.at_rest(Vec3(0, 0, 0, 0), Inertia3.box(1, 1, 1, 1)), v, t)
    else:
        _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 30, 0.5, 30)), Vec3(30, 0.5, 30, 0), True)
    for k in range(40):
        var h = List[Real]()
        for c in range(8):
            for a in range(3):
                h.append(Real(0.25) if (c >> a) & 1 == 1 else Real(-0.25))
        var id = sc.add_hull(
            QuatBody6.at_rest(Vec3(Real(k % 8) - 4, 0.25, Real(k // 8) - 2, 0), Inertia3.box(1, 0.25, 0.25, 0.25)), h^, False
        )
        sc.set_can_sleep(id, False)
    for _ in range(WARM):
        sc.step(DT, G, SolverConfig())
    mark(name)
    for _ in range(STEPS):
        sc.step(DT, G, SolverConfig())
    mark(name)


def run_runtime(name: StringLiteral, warm: Int) raises:
    """The game frame (`Runtime.advance`: physics, contact events, transform sync, pose history), 10 boxes stacked."""
    var rt = Runtime[SparseSetBackend[Transform, RigidBodyRef], QuatBody6](DT, G)
    _ = rt.spawn_body(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 30, 0.5, 30)), Vec3(30, 0.5, 30, 0), True)
    for k in range(10):
        _ = rt.spawn_body(
            QuatBody6.at_rest(Vec3(0, 0.5 + 1.0 * Real(k), 0, 0), Inertia3.box(1, 0.5, 0.5, 0.5)),
            Vec3(0.5, 0.5, 0.5, 0), False,
        )
        rt.scene.set_can_sleep(rt.scene.bset.id_of(k + 1), False)
    for _ in range(warm):
        _ = rt.advance(Float64(DT))
    mark(name)
    for _ in range(STEPS):
        _ = rt.advance(Float64(DT))
    mark(name)


def run_mixed(name: StringLiteral, warm: Int) raises:
    """`Runtime` with spheres, capsules and boxes rolling in a walled pit, a hanging chain of ball joints, a welded pair and
    a sensor. Contacts come and go, so the loads vary from tick to tick."""
    var rt = Runtime[SparseSetBackend[Transform, RigidBodyRef], QuatBody6](DT, G)
    ref sc = rt.scene
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 6, 0.5, 6)), Vec3(6, 0.5, 6, 0), True)
    for w in range(4):
        var x = Real(3) if w == 0 else (Real(-3) if w == 1 else Real(0))
        var z = Real(3) if w == 2 else (Real(-3) if w == 3 else Real(0))
        var h = Vec3(0.2, 2, 3, 0) if w < 2 else Vec3(3, 2, 0.2, 0)
        _ = sc.add(QuatBody6.at_rest(Vec3(x, 2, z, 0), Inertia3.box(1, 1, 1, 1)), h, True)
    for k in range(60):
        var p = Vec3(Real(k % 5) - 2, 1 + Real(k // 25), Real((k // 5) % 5) - 2, 0)
        var id: BodyId
        if k % 3 == 0:
            id = sc.add_sphere(QuatBody6.at_rest(p, Inertia3.sphere(1, 0.3)), 0.3, False)
        elif k % 3 == 1:
            id = sc.add_capsule(QuatBody6.at_rest(p, Inertia3.box(1, 0.2, 0.4, 0.2)), 0.2, 0.2, False)
        else:
            id = sc.add(QuatBody6.at_rest(p, Inertia3.box(1, 0.3, 0.2, 0.25)), Vec3(0.3, 0.2, 0.25, 0), False)
        sc.set_can_sleep(id, False)
        sc.bset.bodies[id.index()].set_velocity(Vec3(Real(k % 7) - 3, 0, Real(k % 4) - 2, 0), Vec3(0, 0, 0, 0))
    var prev = 1
    for k in range(8):
        var id = sc.add_sphere(QuatBody6.at_rest(Vec3(3, 3.7 - 0.4 * Real(k), 0, 0), Inertia3.sphere(1, 0.1)), 0.1, False)
        _ = sc.add_joint(Joint6.ball(prev, id.index(), Vec3(0, Real(2) if k == 0 else Real(-0.2), 0, 0), Vec3(0, 0.2, 0, 0)))
        prev = id.index()
    _ = sc.add_joint(Joint6.weld(5, 6, Vec3(0.5, 0, 0, 0), Vec3(-0.5, 0, 0, 0), Quat.identity()))
    var zone = sc.add_sphere(QuatBody6.at_rest(Vec3(0, 0.5, 0, 0), Inertia3.sphere(1, 1)), 1, True)
    sc.set_sensor(zone.index(), True)
    for _ in range(warm):
        _ = rt.advance(Float64(DT))
    mark(name)
    for _ in range(STEPS):
        _ = rt.advance(Float64(DT))
    mark(name)


def main() raises:
    print("STEPS", STEPS, flush=True)
    # what dropping the markers itself costs; the driver subtracts it from every scene. Twice: the first use also pays
    # for the C library's output buffer, and the driver takes the last one
    for _ in range(2):
        mark("empty")
        mark("empty")
    # control: one fresh List per step must count one allocation per step
    var kept = List[List[Int]](capacity=STEPS)
    mark("control")
    for k in range(STEPS):
        var l = List[Int](capacity=1000 + k)
        l.append(k)
        kept.append(l^)
    mark("control")
    print("kept", len(kept), kept[STEPS - 1][0])
    var base = SolverConfig()
    run("serial", base)
    var bp = base
    bp.broadphase = True
    run("broadphase", bp)
    var par = bp
    par.parallel = True
    run("island-parallel", par)
    # the same step with the islands run in order on this thread: what `parallelize` allocates for its tasks is left out
    par.dispatch = Dispatch.serial()
    run("islands-in-order", par)
    var col = bp
    col.colored = True
    run("colored", col)
    run_runtime("runtime-tower", 300)
    run_mixed("runtime-mixed", 300)
    run_landing("landing")
    run_hulls("hulls", False)
    run_hulls("hulls-on-mesh", True)
