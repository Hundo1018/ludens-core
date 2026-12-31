"""Where the energy of the debris scene of tests/test_soft_surface.mojo goes (#511 review).

For each start offset: every 10 steps the elastic, kinetic and height energy, and at steps 400 and 1000 every particle
of the soft cube, every edge once, and every fragment. `probes/soft_energy.py` reads the output.
"""

from geometry.vec import Real, Vec3, length, dot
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
comptime SCENE = ContactScene6[QuatBody6]


def run(k: Int) raises:
    var block = Polytope.box(0, 0, 0, 0.5, 0.5, 0.5)
    var seeds = scatter_seeds(block.bounds(), 24, 11, 0.0, 0.0, 0.0, 0.0)
    var fs = FragmentSet(List[Polytope](), List[Int](), List[Int]())
    voronoi_fracture(block, seeds, 0, 1e-4, fs)
    var sc = SCENE()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 30, 1, 30)), Vec3(30, 1, 30, 0), True)
    _ = sc.add_soft(SoftBody.box_lattice(Vec3(-4.0, 0.3, 0, 0), Vec3(0.3, 0.3, 0.3, 0), 4, 2.0, 1e-4))
    var set = FractureSet(60, 0)
    _ = set.spawn(sc, fs, Vec3(-4.0 + Real(k) * 1e-5, 1.6, 0, 0), Quat.identity(), ZERO, ZERO)
    var cfg = debris_config()
    if k == 0:
        print("A", sc.softs[0].alpha, sc.softs[0].radius, len(sc.softs[0].edges))
        for e in sc.softs[0].edges:
            print("E", e.a, e.b, e.rest)
    for st in range(1001):
        if st > 0:
            sc.step(DT, G, cfg)
        if st % 10 != 0:
            continue
        var stored = Real(0)
        for e in sc.softs[0].edges:
            var c = length(sc.softs[0].pts[e.a].x - sc.softs[0].pts[e.b].x) - e.rest
            stored += c * c / (2 * sc.softs[0].alpha)
        var ks = Real(0)
        var ps = Real(0)
        for p in sc.softs[0].pts:
            ks += dot(p.v, p.v) / (2 * p.w)
            ps += 9.8 * p.x[1] / p.w
        var kr = Real(0)
        var pr = Real(0)
        for f in range(set.fragments()):
            ref b = sc.bset.bodies[set.body[f]]
            kr += b.kinetic_energy()
            pr += 9.8 * b.pos[1] / b.inv_mass()
        print("S", k, st, stored, ks, ps, kr, pr)
        if st == 400 or st == 1000:
            for i in range(len(sc.softs[0].pts)):
                var p = sc.softs[0].pts[i]
                print("P", k, st, i, p.x[0], p.x[1], p.x[2], 1 / p.w)
            for f in range(set.fragments()):
                var b = set.body[f]
                ref body = sc.bset.bodies[b]
                var w = sc.colliders.hull_world(b, sc.bset.pose3(b))
                var low = Real(9)
                for p in w.points.items():
                    low = min(low, p[1])
                print("F", k, st, f, 1 / body.inv_mass(), body.pos[0], body.pos[1], body.pos[2], low, Int(sc.bset.sleeping[b]))


def main() raises:
    for k in range(16):
        run(k)
    run(194)
