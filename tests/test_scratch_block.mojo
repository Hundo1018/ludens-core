# tier: integration
"""ROADMAP 17.75 / 17.79: the solver's step temporaries come from a `FrameArena`, optionally on the host's memory. The
simulation is the same bit for bit whatever the block's size, and a block that is too small is counted, not fatal."""

from geometry.vec import Real, Vec3
from diag.counters import ARENA_OVERFLOW
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig
from physics.serialize import scene_to_bytes
from harness.runner import Suite

comptime G = Vec3(0, -9.8, 0, 0)


def scene() raises -> ContactScene6[QuatBody6]:
    """Spheres, capsules and boxes dropped on a floor, two layers fast enough to hit each other, one sensor."""
    var sc = ContactScene6[QuatBody6]()
    sc.events_on = True
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 9, 0.5, 9)), Vec3(9, 0.5, 9, 0), True)
    for k in range(60):
        var p = Vec3(Real(k % 5) * 0.8 - 2, 0.6 + Real(k // 25) * 0.7, Real((k // 5) % 5) * 0.8 - 2, 0)
        var b = QuatBody6.at_rest(p, Inertia3.box(1, 0.3, 0.2, 0.25))
        b.set_velocity(Vec3(Real(k % 7) - 3, 0, Real(k % 4) - 2, 0), Vec3(0, 0, 0, 0))
        if k % 3 == 0:
            _ = sc.add_sphere(b^, 0.3, False)
        elif k % 3 == 1:
            _ = sc.add_capsule(b^, 0.2, 0.2, False)
        else:
            _ = sc.add(b^, Vec3(0.3, 0.2, 0.25, 0), False)
    var zone = sc.add_sphere(QuatBody6.at_rest(Vec3(0, 0.5, 0, 0), Inertia3.sphere(1, 1)), 1, True)
    sc.set_sensor(zone.index(), True)
    return sc^


def config(k: Int) -> SolverConfig:
    var c = SolverConfig()
    c.broadphase = k > 0
    c.parallel = k == 2
    c.parallel_collision = k == 2
    c.reuse_still_pairs = k == 3
    return c


def main() raises:
    var s = Suite("scratch_block")
    var names = ["brute-force pairs", "broadphase", "parallel islands and collision", "reuse of still pairs"]
    # 0 and 1 bytes hold nothing, 4097 bytes from an odd address holds a part, 4 MB holds everything
    var sizes = [0, 1, 4097, 4 << 20]
    for k in range(4):
        var ref_sc = scene()
        for _ in range(120):
            ref_sc.step(1.0 / 60.0, G, config(k))
        var want = scene_to_bytes(ref_sc)
        s.eqi(Int(ref_sc.counters.get(ARENA_OVERFLOW)), 0, "the scene's own arena never counts an overflow (" + names[k] + ")")
        for z in range(len(sizes)):
            var host = List[UInt8](length=sizes[z] + 3, fill=0xAB)
            var sc = scene()
            sc.use_scratch_block(
                Span[UInt8, MutUnsafeUntrackedOrigin](
                    unsafe_ptr=host.unsafe_ptr().unsafe_offset(1).unsafe_origin_cast[MutUnsafeUntrackedOrigin](), length=sizes[z]
                )
            )
            for _ in range(120):
                sc.step(1.0 / 60.0, G, config(k))
            var got = scene_to_bytes(sc)
            var over = Int(sc.counters.get(ARENA_OVERFLOW))
            var tag = String(sizes[z]) + " byte host block, " + names[k]
            s.check(got == want, tag + ": same snapshot after 120 steps")
            s.check((over > 0) == (z < 3), tag + ": overflow counted only when the block is too small")
            _ = sc^
            s.check(
                host[0] == 0xAB and host[sizes[z] + 1] == 0xAB and host[sizes[z] + 2] == 0xAB,
                tag + ": nothing written outside the block",
            )
    s.finish()
