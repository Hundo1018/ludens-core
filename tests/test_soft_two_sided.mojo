# tier: integration
"""Triangle meshes block soft particles from both sides (ROADMAP 17.46, #273 item 4).

A particle is pushed out to the side it was on before the substep, whichever way the triangle is wound. Before, one
that reached a triangle from behind was moved through it to the front. Users: soft bodies (`soft_couple`), FEM nodes and
hair (`fem_scene.point_contact`).

  1. The query alone: both faces, a particle that just crossed, a convex edge (no push into the solid), on the surface.
  2. A soft cube falling on a sheet of either winding, from above and thrown up from below: 1, 5, 20 and 60 m/s with
     CCD, 1 and 5 m/s without. No particle ends a step on the other side.
  3. The same drop on a closed box mesh, normals out: as on a box collider, also hanging over its edge.
  4. The open edge of a sheet, half the cube over it: the same with both windings.
  5. A closed room, normals out, holds a soft cube inside while gravity turns.
  6. A platform mesh rising at 1 and 6 m/s lifts the cube; one falling onto it from above pushes it down.
  7. A heightfield stays solid below: a particle under its surface comes up.
  8. An FEM block rests on both windings.
"""

from geometry.trig import sin, cos
from harness.runner import Suite
from geometry.vec import Real, Vec3, length
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig
from physics.softbody import SoftBody
from physics.fem import FemBody, make_beam
from physics.continuum import FemContinuum
from physics.fem_scene import FemContactPort, fem_coupled_step
from diag.counters import Counters

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)
comptime ZERO = Vec3(0, 0, 0, 0)
comptime SCENE = ContactScene6[QuatBody6]


def _still(p: Vec3) -> QuatBody6:
    return QuatBody6.at_rest(p, Inertia3.box(1, 1, 1, 1))


def _cube_verts(h: Real) -> List[Real]:
    var v = List[Real]()
    for c in range(8):
        v.append(h if c & 1 else -h)
        v.append(h if c & 2 else -h)
        v.append(h if c & 4 else -h)
    return v^


def _sheet(mut sc: SCENE, up: Bool, n: Int = 10, size: Real = 10) raises:
    """n x n quads in y = 0, wound to face up or down."""
    var v = List[Real]()
    var ix = List[Int]()
    for j in range(n + 1):
        for i in range(n + 1):
            v.append(-size / 2 + size * Real(i) / Real(n))
            v.append(0)
            v.append(-size / 2 + size * Real(j) / Real(n))
    for j in range(n):
        for i in range(n):
            var a = j * (n + 1) + i
            var b = a + 1
            var c = a + n + 1
            var d = c + 1
            var t: List[Int] = [a, c, b, b, c, d]
            for k in range(2):
                ix.append(t[3 * k])
                ix.append(t[3 * k + (1 if up else 2)])
                ix.append(t[3 * k + (2 if up else 1)])
    _ = sc.add_trimesh(_still(ZERO), v, ix)


def _box_mesh(h: Real) -> Tuple[List[Real], List[Int]]:
    """A closed cube of 12 triangles, normals out."""
    var ix: List[Int] = [
        0, 2, 3, 0, 3, 1, 4, 5, 7, 4, 7, 6, 0, 1, 5, 0, 5, 4,
        2, 6, 7, 2, 7, 3, 0, 4, 6, 0, 6, 2, 1, 3, 7, 1, 7, 5,
    ]
    return (_cube_verts(h), ix^)


def _cube(c: Vec3, vel: Vec3 = ZERO) raises -> SoftBody:
    """0.4 m, 64 particles of radius 1/30 m, 2 kg."""
    var sb = SoftBody.box_lattice(c, Vec3(0.2, 0.2, 0.2, 0), 4, 2.0, 1e-4)
    for i in range(len(sb.pts)):
        sb.pts[i].v = vel
    return sb^


def _query(s: Suite, up: Bool) raises -> Bool:
    """Case 1 against the 10 x 10 sheet."""
    var sc = SCENE()
    _sheet(sc, up)
    var ps = sc.bset.pose3(0)
    var ok = True
    var r = Real(0.05)
    for side in [Real(1), Real(-1)]:
        for y in [Real(0.03), Real(0.001), Real(0), Real(-0.001), Real(-0.03)]:
            # was 0.05 out on `side`, now `y` out on it (negative: through)
            var c = sc.colliders.soft_particle_contact(0, ps, Vec3(0.13, side * y, 0.21, 0), Vec3(0.13, side * r, 0.21, 0), r)
            ok = ok and c[0] and abs(c[1][1] - side * r) < 1e-6 and abs(c[2][1] - side) < 1e-6
    return ok


def _drop(up: Bool, from_below: Bool, speed: Real, ccd: Bool) raises -> Tuple[Int, Real]:
    """(particle-steps on the wrong side, final gap of the nearest particle) after 1 s."""
    var d = Real(-1) if from_below else Real(1)
    var sc = SCENE()
    _sheet(sc, up)
    _ = sc.add_soft(_cube(Vec3(0.13, d * 0.35, 0.21, 0), Vec3(0, -d * speed, 0, 0)))
    var g = Vec3(0, -d * 9.8, 0, 0)
    var bad = 0
    for _ in range(60):
        sc.step_soft(DT, g, ccd=ccd)
        for q in sc.softs[0].pts:
            if d * q.x[1] < 0:
                bad += 1
    return (bad, sc.softs[0].bottom_y() if d > 0 else -sc.softs[0].top_y())


def _on_box(mesh: Bool, x: Real, steps: Int) raises -> Tuple[Int, Vec3]:
    """A cube dropped at offset `x` on a 1 m cube: (particle-steps deeper than 5 mm inside, final centre)."""
    var sc = SCENE()
    if mesh:
        var m = _box_mesh(0.5)
        _ = sc.add_trimesh(_still(ZERO), m[0], m[1])
    else:
        _ = sc.add(_still(ZERO), Vec3(0.5, 0.5, 0.5, 0), True)
    _ = sc.add_soft(_cube(Vec3(x, 0.8, 0.07, 0)))
    var bad = 0
    for _ in range(steps):
        sc.step_soft(DT, G)
        for q in sc.softs[0].pts:
            if max(max(abs(q.x[0]), abs(q.x[1])), abs(q.x[2])) < 0.495:
                bad += 1
    var c = ZERO
    for q in sc.softs[0].pts:
        c = c + q.x
    return (bad, c * (1 / Real(len(sc.softs[0].pts))))


def _rim(up: Bool) raises -> Tuple[Int, Vec3]:
    """A cube falling half over the open edge x = 5 of the sheet: (particle-steps under the sheet while its cube has
    not left the edge, final centre)."""
    var sc = SCENE()
    _sheet(sc, up)
    _ = sc.add_soft(_cube(Vec3(4.95, 0.35, 0.21, 0)))
    var bad = 0
    var c = ZERO
    for k in range(120):
        sc.step_soft(DT, G)
        c = ZERO
        for q in sc.softs[0].pts:
            c = c + q.x * (1 / Real(len(sc.softs[0].pts)))
            if k < 30 and q.x[0] < 4.9 and q.x[1] < 0:
                bad += 1
    return (bad, c)


def _platform(vy: Real, start: Real, steps: Int, g: Vec3) raises -> Tuple[Int, Real]:
    """A kinematic sheet moving at `vy`, the cube on the side it moves toward: (particle-steps on the wrong side, the
    gap between the sheet and the cube)."""
    var sc = SCENE()
    _sheet(sc, vy < 0)  # the face it pushes with is the back
    var id = sc.bset.id_of(0)
    sc.set_kinematic(id)
    sc.set_velocity(id, Vec3(0, vy, 0, 0), ZERO)
    var d = Real(1) if vy > 0 else Real(-1)
    _ = sc.add_soft(_cube(Vec3(0.13, d * start, 0.21, 0)))
    var bad = 0
    for _ in range(steps):
        sc.step_soft(DT, g)
        var y = sc.bset.bodies[0].pos[1]
        for q in sc.softs[0].pts:
            if d * (q.x[1] - y) < -0.02:
                bad += 1
    var gap = sc.softs[0].bottom_y() - sc.bset.bodies[0].pos[1] if d > 0 else sc.bset.bodies[0].pos[1] - sc.softs[0].top_y()
    return (bad, gap)


def main() raises:
    var s = Suite("soft_two_sided")
    s.check(_query(s, True) and _query(s, False), "query: pushed out to the side it was on, both faces, both windings")

    var m = _box_mesh(0.5)
    var bx = SCENE()
    _ = bx.add_trimesh(_still(ZERO), m[0], m[1])
    var ps = bx.bset.pose3(0)
    var c1 = bx.colliders.soft_particle_contact(0, ps, Vec3(0.51, 0.52, 0.1, 0), Vec3(0.45, 0.55, 0.1, 0), 0.05)
    s.check(c1[0] and c1[2][0] > 0 and c1[2][1] > 0, "convex edge: a particle rolling over it is pushed out, not into the solid")
    var c2 = bx.colliders.soft_particle_contact(0, ps, Vec3(0.48, 0.45, 0.1, 0), Vec3(0.45, 0.55, 0.1, 0), 0.06)
    s.check(c2[0] and c2[2][1] > 0.9 and c2[1][1] > 0.5, "a particle that sank through the top near a side wall goes back up")

    for up in [True, False]:
        for below in [False, True]:
            for v in [Real(1), Real(5), Real(20), Real(60)]:
                for ccd in [False, True]:
                    if not ccd and v > 5:
                        continue  # further than its radius per substep: only the sweep sees it
                    var r = _drop(up, below, v, ccd)
                    var what = String("sheet facing ", "up" if up else "down", ", cube from ", "below" if below else "above",
                                      " at ", v, " m/s", ", ccd" if ccd else "")
                    s.check(r[0] == 0 and r[1] > 0, what + ": no particle through")

    var a = _on_box(True, 0.05, 240)
    var b = _on_box(False, 0.05, 240)
    print("  cube on a box: mesh", a[1][1], " collider", b[1][1])
    s.check(a[0] == 0 and abs(a[1][1] - b[1][1]) < 0.01, "closed box mesh: rests as on a box collider, nothing inside")
    var e = _on_box(True, 0.55, 90)
    var f = _on_box(False, 0.55, 90)
    print("  cube over the edge: mesh y", e[1][1], " collider y", f[1][1])
    s.check(e[0] == 0 and e[1][1] < 0 and f[1][1] < 0, "closed box mesh: a cube over the edge falls past the side wall")

    var r1 = _rim(True)
    var r2 = _rim(False)
    print("  cube on the sheet's open edge: centre", r1[1][0], r1[1][1], " other winding", r2[1][0], r2[1][1])
    s.check(r1[0] == 0 and r2[0] == 0, "open edge of a sheet: no particle under it, both windings")
    s.check(length(r1[1] - r2[1]) < 0.01, "open edge of a sheet: the winding does not change where the cube ends")

    var room = SCENE()
    var rm = _box_mesh(0.6)
    _ = room.add_trimesh(_still(ZERO), rm[0], rm[1])
    _ = room.add_soft(_cube(ZERO))
    var out = 0
    for k in range(600):
        var t = Real(k) * 0.03
        room.step_soft(DT, Vec3(20 * sin(t), 20 * cos(t), 10 * sin(t * 0.7), 0))
        for q in room.softs[0].pts:
            if max(max(abs(q.x[0]), abs(q.x[1])), abs(q.x[2])) > 0.6:
                out += 1
    s.check(out == 0, "closed room with normals out: no particle leaves in 600 steps of turning gravity")

    for v in [Real(1), Real(6)]:
        var p = _platform(v, 0.24, 60, G)
        print("  platform rising at", v, "m/s: gap to the cube after 1 s", p[1])
        s.check(p[0] == 0 and p[1] < 0.1, String("a platform rising at ", v, " m/s carries the cube, not throwing it"))
        var q = _platform(-v, 0.3, 60, ZERO)
        s.check(q[0] == 0 and q[1] > 0, String("a sheet moving down at ", v, " m/s pushes the cube ahead of it"))

    var hf = SCENE()
    var hs = List[Real](length=9, fill=0)
    _ = hf.add_heightfield(_still(ZERO), hs, 3, 3, 1.0, -1.0, -1.0)
    var c3 = hf.colliders.soft_particle_contact(0, hf.bset.pose3(0), Vec3(0.1, -0.02, 0.1, 0), Vec3(0.1, -0.04, 0.1, 0), 0.05)
    s.check(c3[0] and c3[1][1] > 0.049, "heightfield: a particle under the surface comes up")

    for up in [True, False]:
        var sc = SCENE()
        _sheet(sc, up)
        var bl = FemBody(3.0e5, 0.3, 4.0)
        make_beam(bl, 3, 2, 3, 0.1, 0.3)
        for i in range(bl.node_count()):
            bl.y[i] += 0.05
        var fem = FemContinuum(bl^)
        var port = FemContactPort(0.02, 0.5)
        var counters = Counters()
        var low = Real(1)
        for _ in range(90):
            fem_coupled_step(sc, port, fem, DT, G, SolverConfig(), counters, 16)
            for i in range(fem.body.node_count()):
                low = min(low, fem.body.y[i])
        s.check(low > 0, String("FEM block on a sheet facing ", "up" if up else "down", ": no node through"))
    s.finish()
