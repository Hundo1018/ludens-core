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
  2. Integration: with the soft cube, a shard is a rider when a soft
     particle or a triangle of the cube's outside touches it (the tests the
     coupling itself runs) or when it touches a rider through this step's
     rigid pairs. Every other shard is asleep and still at step 600.
     A shard that was a rider in the last `LEAVE` steps is not counted
     either: it needs `SolverConfig`'s sleep time (0.5 s, 30 steps) of rest
     after it leaves the chain, and at 128 offsets the awake shards had
     left it 1-63 steps before.
     Riders are pushed by the soft lattice every substep, which wakes them
     (`physics/soft_couple.mojo`), so they never sleep and creep with the
     lattice. That is issue #231, not hull rocking, and no bound on it is
     asserted here.

Measured (x86-64, offsets 0-15 x 10 um; skylake FMA build offsets 0-3):
every non-rider asleep with speed 0. Riders read up to 0.049 m/s at one
instant (about g x substep, 0.041 m/s) and moved 0.07 mm to 50 mm over
steps 600-700 (3 of 16 x86-64 offsets above 1 cm; linux-aarch64 above
1 cm at offsets 0 and 10 um).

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
from collision.world_query import shape_distance
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6
from physics.softbody import SoftBody
from physics.fracture import FractureSet, debris_config

comptime LEAVE = 90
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


def _riders(sc: ContactScene6[QuatBody6], set: FractureSet) raises -> List[Bool]:
    """Shards the soft cube touches with a particle or between them (#379), closed over this step's rigid pairs."""
    var n = set.fragments()
    var rider = List[Bool]()
    var r = sc.softs[0].radius + 0.005
    for i in range(n):
        var b = set.body[i]
        var touch = False
        for q in sc.softs[0].pts:
            if sc.colliders.soft_particle_contact(b, sc.bset.pose3(b), q.x, q.x, r)[0]:
                touch = True
                break
        for f in sc.softs[0].faces:
            if touch:
                break
            ref P = sc.softs[0].pts
            var tri: List[Vec3] = [P[f.a].x, P[f.b].x, P[f.c].x]
            touch = shape_distance(sc.colliders, b, sc.bset.pose3(b), tri, r)[0].dist <= 0
        rider.append(touch)
    var slot_of = Dict[Int, Int]()
    for i in range(n):
        slot_of[set.body[i]] = i
    var changed = True
    while changed:
        changed = False
        for c in range(len(sc.cache)):
            var pr = sc.cache[c]
            if pr.a in slot_of and pr.b in slot_of:
                var ia = slot_of[pr.a]
                var ib = slot_of[pr.b]
                if rider[ia] != rider[ib]:
                    rider[ia] = True
                    rider[ib] = True
                    changed = True
    return rider^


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
        var n = r1[1].fragments()
        var rider = List[Bool]()
        for _ in range(n):
            rider.append(False)
        for st in range(600):
            r1[0].step(DT, G, cfg)
            if st >= 600 - LEAVE:
                var now = _riders(r1[0], r1[1])
                for i in range(n):
                    rider[i] = rider[i] or now[i]
        var free = 0
        var free_still = 0
        for i in range(n):
            var b = r1[1].body[i]
            if not rider[i]:
                free += 1
                if r1[0].bset.sleeping[b] and length(r1[0].bset.bodies[b].vel) == 0:
                    free_still += 1
        s.check(free > 0 and free_still == free,
                String("soft cube, offset ", k * 10, " um: every shard off the soft cube's contact chain asleep and still at step 600"))
    s.finish()
