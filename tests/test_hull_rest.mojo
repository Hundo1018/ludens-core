# tier: integration
"""Irregular hull debris comes to rest (ROADMAP 17.19, issue #92, #229).

The 2026-10-26 minimal reproduction of "unslept convex hulls keep rocking":
24 Voronoi shards of a 0.5 m block (seed 11) dropped from 1.6 m beside a
soft cube, `debris_config()`. Then body 14 still moved at 0.06-0.16 m/s and
0.3-0.7 rad/s at step 600.

The pile is chaotic: a drop 10 um to the side, or a build with FMA
(macOS arm64, #229), leaves different shards in different places. So each
check holds for every drop offset tried, and names shards by what they
touch, not by slot or by position:

  1. Ordinary: with a static box in place of the soft cube, every shard is
     asleep and still at step 400 (offsets 0, 10, 20 um).
  2. Integration: with the soft cube, every shard is asleep and still at
     step 600 and the cube sleeps too. Until #231 the shards on the cube
     were woken by every push of its particles and never slept, creeping up
     to 50 mm in 100 steps (`physics.soft_sleep`).

The soft cube is also tried at the offsets where one shard rocked for ever
(issue #282; 0.02-0.18 m/s at steps 600 and 700): 33, 34, 46 (FMA builds),
50, 58, and 104, 115, which still did so when the first five no longer did.
An edge of one shard lay on a face of another, the contact had one point, and
that point went from one end of the edge to the other (`test_hull`, RIDGE).
Of 512 drops (offsets 0-255, x86-64 and skylake) none rocks at both steps now.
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


def _scene(with_soft: Bool, dx: Real) raises -> Tuple[ContactScene6[QuatBody6], FractureSet]:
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
    _ = set.spawn(sc, fs, Vec3(-4.0 + dx, 1.6, 0, 0), Quat.identity(), ZERO, ZERO)
    return (sc^, set^)


def main() raises:
    var s = Suite("hull_rest")
    var cfg = debris_config()
    for k in range(3):
        var dx = Real(k) * 1e-5
        var r0 = _scene(False, dx)
        for _ in range(400):
            r0[0].step(DT, G, cfg)
        var still = 0
        for i in range(r0[1].fragments()):
            var b = r0[1].body[i]
            if r0[0].bset.sleeping[b] and length(r0[0].bset.bodies[b].vel) == 0:
                still += 1
        s.check(still == r0[1].fragments(), String("static box, offset ", k * 10, " um: every shard asleep and still at step 400"))

    for k in [0, 1, 2, 33, 34, 46, 50, 58, 104, 115]:
        var r1 = _scene(True, Real(k) * 1e-5)
        for _ in range(600):
            r1[0].step(DT, G, cfg)
        var still = 0
        for b in r1[1].body:
            if r1[0].bset.sleeping[b] and length(r1[0].bset.bodies[b].vel) == 0:
                still += 1
        s.check(still == r1[1].fragments() and r1[0].softs[0].asleep,
                String("soft cube, offset ", k * 10, " um: every shard and the cube asleep and still at step 600"))
    s.finish()
