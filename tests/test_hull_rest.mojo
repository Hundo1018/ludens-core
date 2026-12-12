# tier: integration
"""Irregular hull debris comes to rest (ROADMAP 17.19, issue #92).

The 2026-10-26 minimal reproduction of "unslept convex hulls keep rocking":
24 Voronoi shards of a 0.5 m block (seed 11) dropped from 1.6 m beside a
soft cube, `debris_config()`, 600 steps. Then body 14 still moved at
0.06-0.16 m/s and 0.3-0.7 rad/s.

  1. Ordinary: with a static box in place of the soft cube, every shard is
     asleep at step 400 and at rest.
  2. Integration: with the soft cube, every shard that does not lie on the
     cube (|x + 4| > 0.35) moves slower than 1 mm/s at step 600; body 14
     below 1e-4 m/s. Shards lying on the cube ride its nodes, which never
     sleep, so they and the shards touching them stay awake: that is not
     rocking, and their speeds are printed.
"""

from harness.runner import Suite
from geometry.vec import Real, Vec3, length
from geometry.quat import Quat
from geometry.polytope import Polytope
from geometry.fracture_cut import FragmentSet, scatter_seeds, voronoi_fracture
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6
from physics.softbody import SoftBody
from physics.fracture import FractureSet, debris_config

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)
comptime ZERO = Vec3(0, 0, 0, 0)


def _run(with_soft: Bool, steps: Int) raises -> Tuple[ContactScene6[QuatBody6], FractureSet]:
    var block = Polytope.box(0, 0, 0, 0.5, 0.5, 0.5)
    var seeds = scatter_seeds(block.bounds(), 24, 11, 0.0, 0.0, 0.0, 0.0)
    var fs = FragmentSet(List[Polytope](), List[Int](), List[Int]())
    voronoi_fracture(block, seeds, 0, 1e-4, fs)
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 30, 1, 30)), Vec3(30, 1, 30, 0), True)
    if with_soft:
        _ = sc.add_soft(SoftBody.box_lattice(Vec3(-4.0, 0.3, 0, 0), Vec3(0.3, 0.3, 0.3, 0), 4, 2.0, 1e-4))
    else:
        _ = sc.add(QuatBody6.at_rest(Vec3(-4.0, 0.3, 0, 0), Inertia3.box(1, 0.3, 0.3, 0.3)), Vec3(0.3, 0.3, 0.3, 0), True)
    var set = FractureSet(60, 0)
    _ = set.spawn(sc, fs, Vec3(-4.0, 1.6, 0, 0), Quat.identity(), ZERO, ZERO)
    var cfg = debris_config()
    for _ in range(steps):
        sc.step(DT, G, cfg)
    return (sc^, set^)


def main() raises:
    var s = Suite("hull_rest")
    var r0 = _run(False, 400)
    var asleep = 0
    var vmax0 = Real(0)
    for i in range(r0[1].fragments()):
        var b = r0[1].body[i]
        if r0[0].bset.sleeping[b]:
            asleep += 1
        vmax0 = max(vmax0, length(r0[0].bset.bodies[b].vel))
    print("  static box: shards", r0[1].fragments(), " asleep at step 400", asleep, " max speed", vmax0)
    s.check(asleep == r0[1].fragments() and vmax0 == 0, "static box: every shard asleep at step 400")

    var r1 = _run(True, 600)
    var far_max = Real(0)
    var on_cube = 0
    var on_max = Real(0)
    var b14 = Real(-1)
    var w14 = Real(-1)
    for i in range(r1[1].fragments()):
        var b = r1[1].body[i]
        var p = r1[0].bset.bodies[b].position()
        var v = length(r1[0].bset.bodies[b].vel)
        if b == 14:
            b14 = v
            w14 = length(r1[0].bset.bodies[b].omega)
        if abs(p[0] + 4.0) <= 0.35:
            on_cube += 1
            on_max = max(on_max, v)
        else:
            far_max = max(far_max, v)
    print("  soft cube, step 600: shards off the cube max speed", far_max, "; body 14 speed", b14, "omega", w14,
          "; shards on the cube", on_cube, "max speed", on_max)
    s.check(far_max < 1e-3, "soft cube: shards off the cube move slower than 1 mm/s at step 600")
    s.check(b14 >= 0 and b14 < 1e-4 and w14 < 1e-3, "body 14 (the 2026-10-26 rocking shard) is at rest")
    s.finish()
