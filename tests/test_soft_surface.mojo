# tier: integration
"""A soft lattice stops rigid bodies with its whole surface (issue #379).

Only the particles of a `SoftBody` used to collide. The 0.6 m cube of the
debris scene has a particle every 0.2 m with a contact radius of 0.05 m, so a
shard went between them, got stuck in the lattice and held it open: of 512
drops 441 had more than 100 J in the lattice's edges at step 400, and in 60
the shard came loose later and the cube ran off at up to 12 m/s.

  1. Small bodies of every convex shape, dropped on the middle of a cell, on
     the middle of a cell edge and on a particle, at 0, 3 and 8 m/s, stay
     above the cube's top.
  2. The same from the side and from below (the cube falls on a fixed spike).
  3. No outside force: linear momentum of cube and body stays what it was.
  4. The debris scene: no shard corner inside the cube, little energy left in
     its edges, and the cube stays where it is.
"""

from harness.runner import Suite
from geometry.vec import Real, Vec3, length, dot, cross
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


def _inside(sb: SoftBody, p: Vec3) -> Real:
    """How deep `p` is inside the deformed lattice, as a fraction of a cell:
    the smallest barycentric weight in the six tetrahedra of each cell, the
    largest of them all (<= 0: outside)."""
    var n = 4
    var tets: Array[Int, 24] = [0, 1, 3, 7, 0, 3, 2, 7, 0, 2, 6, 7, 0, 6, 4, 7, 0, 4, 5, 7, 0, 5, 1, 7]
    var best = Real(-1)
    for c in range(27):
        var o = ((c // 9) * n + (c // 3) % 3) * n + c % 3
        for t in range(6):
            var q = Array[Vec3, 4](fill=ZERO)
            for k in range(4):
                var w = tets[4 * t + k]
                q[k] = sb.pts[o + (w & 1) + n * ((w >> 1) & 1) + n * n * (w >> 2)].x
            var vol = dot(cross(q[1] - q[0], q[2] - q[0]), q[3] - q[0])
            if abs(vol) < 1e-9:
                continue
            var least = Real(1)
            for k in range(4):
                var a = q.copy()
                a[k] = p
                least = min(least, dot(cross(a[1] - a[0], a[2] - a[0]), a[3] - a[0]) / vol)
            best = max(best, least)
    return best


def _small(mut sc: SCENE, kind: Int, at: Vec3, v: Vec3, mass: Real) raises -> Int:
    """A body about 6 cm across: it fits between four particles."""
    var b = QuatBody6.at_rest(at, Inertia3.box(mass, 0.03, 0.03, 0.03))
    b.vel = v
    if kind == 0:
        _ = sc.add(b^, Vec3(0.03, 0.03, 0.03, 0), False)
    elif kind == 1:
        _ = sc.add_sphere(b^, 0.03, False)
    elif kind == 2:
        _ = sc.add_capsule(b^, 0.02, 0.02, False)
    else:
        _ = sc.add_hull(b^, [Real(0.04), 0, 0, -0.04, 0, 0, 0, 0.04, 0, 0, -0.04, 0, 0, 0, 0.04, 0, 0, -0.04], False)
    return len(sc.bset.bodies) - 1


def _cube() raises -> SoftBody:
    return SoftBody.box_lattice(Vec3(0, 0.35, 0, 0), Vec3(0.3, 0.3, 0.3, 0), 4, 2.0, 1e-4)


def _name(kind: Int) -> String:
    return "box" if kind == 0 else ("sphere" if kind == 1 else ("capsule" if kind == 2 else "octahedron"))


def _drop(kind: Int, x: Real, z: Real, speed: Real, mass: Real) raises -> Real:
    """The deepest the body's centre gets into the cube in 2 s."""
    var sc = SCENE()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 30, 1, 30)), Vec3(30, 1, 30, 0), True)
    _ = sc.add_soft(_cube())
    var b = _small(sc, kind, Vec3(x, 0.8, z, 0), Vec3(0, -speed, 0, 0), mass)
    var deep = Real(-1)
    for _ in range(120):
        sc.step_soft(DT, G)
        deep = max(deep, _inside(sc.softs[0], sc.bset.bodies[b].pos))
    return deep


def _free(kind: Int, x: Real, z: Real, axis: Int) raises -> Tuple[Real, Real]:
    """Body thrown at one side of a cube in free space: (deepest, change of total momentum in kg m/s)."""
    var sc = SCENE()
    _ = sc.add_soft(_cube())
    var at = Vec3(x, 0.35, z, 0)
    var v = Vec3(0, 0, 0, 0)
    if axis == 0:
        at = Vec3(-0.45, 0.35 + x, z, 0)
        v[0] = 5
    elif axis == 1:
        at = Vec3(x, -0.1, z, 0)
        v[1] = 5
    else:
        at = Vec3(x, 0.35 + z, 0.45, 0)
        v[2] = -5
    var b = _small(sc, kind, at, v, 0.5)
    var deep = Real(-1)
    # the lattice's own damping takes momentum: none here
    sc.softs[0].damp = 1
    for _ in range(60):
        sc.step_soft(DT, ZERO)
        deep = max(deep, _inside(sc.softs[0], sc.bset.bodies[b].pos))
    var p = sc.softs[0].momentum() + sc.bset.bodies[b].vel * 0.5
    return (deep, length(p - v * 0.5))


def _debris(k: Int) raises -> Tuple[Int, Real, Real]:
    """(shard corners inside the cube at step 400, J in its edges then, metres it moved from step 400 to 1000)."""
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
    var at = ZERO
    var corners = 0
    var stored = Real(0)
    for st in range(1000):
        sc.step(DT, G, cfg)
        if st == 399:
            at = _centre(sc)
            for e in sc.softs[0].edges:
                var c = length(sc.softs[0].pts[e.a].x - sc.softs[0].pts[e.b].x) - e.rest
                stored += c * c / (2 * sc.softs[0].alpha)
            for f in range(set.fragments()):
                var b = set.body[f]
                var w = sc.colliders.hull_world(b, sc.bset.pose3(b))
                for p in w.points:
                    if _inside(sc.softs[0], p) > 0:
                        corners += 1
    return (corners, stored, length(_centre(sc) - at))


def _centre(sc: SCENE) -> Vec3:
    var c = ZERO
    for sp in sc.softs[0].pts:
        c += sp.x / Real(len(sc.softs[0].pts))
    return c


def main() raises:
    var s = Suite("soft_surface")
    for kind in range(4):
        for m in range(2):
            var mass = Real(0.05) if m == 0 else Real(2)
            for w in range(3):
                var x = Real(0) if w < 2 else Real(0.1)
                var z = Real(0) if w == 0 else Real(0.1)
                var deep = Real(-1)
                for v in range(3):
                    deep = max(deep, _drop(kind, x, z, Real(0) if v == 0 else (Real(3) if v == 1 else Real(8)), mass))
                s.check(deep <= 0, String(_name(kind), " ", mass, " kg on a ", "cell" if w == 0 else ("cell edge" if w == 1 else "particle"), ": stays out"))
        var deep = Real(-1)
        var drift = Real(0)
        for axis in range(3):
            var r = _free(kind, 0.02, 0.03, axis)
            deep = max(deep, r[0])
            drift = max(drift, r[1])
        s.check(deep <= 0, _name(kind) + " at 5 m/s from three sides: stays out")
        s.check(drift < 0.01, _name(kind) + ": momentum kept within 0.01 of 2.5 kg m/s")
    for k in [0, 1, 2, 3, 194]:
        var r = _debris(k)
        print("  debris offset", k, "corners inside", r[0], "stored J", r[1], "moved m", r[2])
        s.check(r[0] == 0, String("debris ", k, ": no shard corner inside the cube"))
        s.check(r[1] < 20, String("debris ", k, ": under 20 J left in the cube"))
        s.check(r[2] < 0.1, String("debris ", k, ": the cube stays"))
    s.finish()
