"""Per-triangle narrowphase cost of a convex body on a triangle mesh (ROADMAP 17.19, issue #92).

A flat 10 m x 10 m mesh with 0.5 / 0.25 / 0.1 m cells; a 0.5 m box, a 9-vertex hull and a 0.25 m
sphere resting on it. For each, the time of `mesh_candidates` alone (midphase) and of
`try_mesh_pair` (midphase + every candidate triangle), best of 5 x 4000 calls; the difference
divided by the candidate count is the per-triangle narrowphase cost. Prints a markdown table.

    pixi run mojo run --target-cpu x86-64 -I build experiments/exp_mesh_sat_cost.mojo
"""
from diag.arena import ScratchList
from std.time import perf_counter_ns
from geometry.vec import Real, Vec3
from geometry.quat import Quat
from geometry.aabb import AABB
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6
from collision.contact_gen import try_mesh_pair, RawContact
from collision.trimesh import Triangles
from collision.world_query import pose3_of

def main() raises:
    for cell in [Real(0.5), Real(0.25), Real(0.1)]:
        var n = Int(10.0 / cell)
        var mv = List[Real]()
        var mi = List[Int]()
        for z in range(n + 1):
            for x in range(n + 1):
                mv.append(-5 + cell * Real(x)); mv.append(0.0); mv.append(-5 + cell * Real(z))
        for z in range(n):
            for x in range(n):
                var a = z * (n + 1) + x
                mi.append(a); mi.append(a + n + 1); mi.append(a + 1)
                mi.append(a + 1); mi.append(a + n + 1); mi.append(a + n + 2)
        for shape in range(3):
            var sc = ContactScene6[QuatBody6]()
            var m = sc.add_trimesh(QuatBody6.at_rest(Vec3(0, 0, 0, 0), Inertia3.box(0, 1, 1, 1)), mv, mi).index()
            var p = Vec3(0.013, 0.249, 0.021, 0)
            var q = Quat.from_axis_angle(Vec3(0, 1, 0, 0), 0.3)
            var b: Int
            var name: String
            if shape == 0:
                b = sc.add(QuatBody6.at_rest(p, Inertia3.box(1, 0.25, 0.25, 0.25)), Vec3(0.25, 0.25, 0.25, 0), False).index()
                name = "box 0.5 m"
            elif shape == 1:
                var hv: List[Real] = [-0.25, -0.25, -0.25, 0.25, -0.25, -0.25, -0.25, 0.25, -0.25, 0.25, 0.25, -0.25, -0.25, -0.25, 0.25, 0.25, -0.25, 0.25, -0.25, 0.25, 0.25, 0.25, 0.25, 0.25, 0.0, -0.25, 0.3]
                b = sc.add_hull(QuatBody6.at_rest(p, Inertia3.box(1, 0.25, 0.25, 0.25)), hv^, False).index()
                name = "hull 9 verts"
            else:
                b = sc.add_sphere(QuatBody6.at_rest(p, Inertia3.sphere(1, 0.25)), 0.25, False).index()
                name = "sphere r 0.25"
            var pm = pose3_of(Vec3(0, 0, 0, 0), Quat.identity())
            var pb = pose3_of(p, q)
            var margin = Real(0.02)
            for reduce in [False, True]:
                sc.colliders.reduce_mesh = reduce
                var tris = Triangles()
                var kb = sc.colliders.kid_box(sc.colliders.desc(b), pb, 0)
                var wide = Vec3(margin, margin, margin, 0)
                sc.colliders.mesh_candidates(m, AABB[3](kb.min - wide, kb.max + wide), tris)
                var reps = 4000
                var best_mid = Int(1 << 62)
                var best_all = Int(1 << 62)
                var nout = 0
                for _ in range(5):
                    var t0 = perf_counter_ns()
                    for _ in range(reps):
                        var tt = Triangles()
                        sc.colliders.mesh_candidates(m, AABB[3](kb.min - wide, kb.max + wide), tt)
                    var t1 = perf_counter_ns()
                    for _ in range(reps):
                        var out = ScratchList[RawContact]()
                        try_mesh_pair(sc.colliders, b, m, pb, pm, margin, out)
                        nout = len(out)
                    var t2 = perf_counter_ns()
                    best_mid = min(best_mid, Int(t1 - t0))
                    best_all = min(best_all, Int(t2 - t1))
                var mid = Real(best_mid) / Real(reps)
                var all = Real(best_all) / Real(reps)
                print("| cell", cell, "|", name, "| reduce", reduce, "|", len(tris), "candidates |", nout, "manifolds | midphase", Int(mid), "ns | pair", Int(all), "ns | per triangle", Int((all - mid) / Real(len(tris))), "ns |")
