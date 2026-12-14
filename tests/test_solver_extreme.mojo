# tier: integration
"""Degenerate contacts and zero / near-zero mass (ROADMAP 17.19 extreme row,
audit follow-up 2026-12-14). The third extreme case, one island of 1e4
bodies, is not here: a 25 x 25 x 16 block of touching boxes creeps and
collapses (core #256), so that row of 17.19 stays open.

Degenerate contacts, each on the floor under gravity with default settings:

  1. two spheres created at the same centre (no contact normal exists);
  2. a sphere created at the centre of a box (deepest possible overlap);
  3. a cube balanced exactly on an edge and exactly on a corner (unstable
     equilibria; contact manifolds of one segment and one point);
  4. the same cube on its edge tipped by 0.01 rad: it must fall over and
     come to rest on a face;
  5. a box with zero thickness (half extent 0 in y) on the floor with a
     box on top of it.

Mass:

  6. zero mass is rejected at every public boundary that sets a mass
     (`Inertia3.validated`, `set_mass`, `set_inertia` for mass and for a
     principal moment);
  7. a 1e-6 kg box under a 1 kg box (1:1e6) with the default
     `max_mass_ratio`: neither is pushed into the floor.

Every scene must stay finite. Scene construction is a function per case so
the same cases can run on `World[3]` (17.107).
"""

from std.math import isfinite, sqrt, pi
from harness.runner import Suite
from geometry.vec import Real, Vec3, length
from geometry.quat import Quat
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)


def _floor(mut sc: ContactScene6[QuatBody6]):
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 50, 0.5, 50)), Vec3(50, 0.5, 50, 0), True)


def finite(sc: ContactScene6[QuatBody6]) -> Bool:
    for b in range(len(sc.bset.bodies)):
        var p = sc.bset.bodies[b].pos
        var v = sc.bset.bodies[b].vel
        if not (isfinite(p[0]) and isfinite(p[1]) and isfinite(p[2]) and isfinite(v[0]) and isfinite(v[1]) and isfinite(v[2])):
            return False
    return True


def vmax(sc: ContactScene6[QuatBody6]) -> Real:
    var m = Real(0)
    for b in range(1, len(sc.bset.bodies)):
        m = max(m, length(sc.bset.bodies[b].vel))
    return m


def coincident_spheres() -> ContactScene6[QuatBody6]:
    var sc = ContactScene6[QuatBody6]()
    _floor(sc)
    _ = sc.add_sphere(QuatBody6.at_rest(Vec3(0, 1, 0, 0), Inertia3.sphere(1, 0.3)), 0.3, False)
    _ = sc.add_sphere(QuatBody6.at_rest(Vec3(0, 1, 0, 0), Inertia3.sphere(1, 0.3)), 0.3, False)
    return sc^


def sphere_in_box() -> ContactScene6[QuatBody6]:
    var sc = ContactScene6[QuatBody6]()
    _floor(sc)
    _ = sc.add(QuatBody6.at_rest(Vec3(0, 0.5, 0, 0), Inertia3.box(1, 0.5, 0.5, 0.5)), Vec3(0.5, 0.5, 0.5, 0), False)
    _ = sc.add_sphere(QuatBody6.at_rest(Vec3(0, 0.5, 0, 0), Inertia3.sphere(1, 0.2)), 0.2, False)
    return sc^


def cube_on_edge(tilt: Real) -> ContactScene6[QuatBody6]:
    """Unit cube resting on one edge (rotated pi/4 + tilt about z)."""
    var sc = ContactScene6[QuatBody6]()
    _floor(sc)
    var b = QuatBody6.at_rest(Vec3(0, 0.5 * sqrt(Real(2)), 0, 0), Inertia3.box(1, 0.5, 0.5, 0.5))
    b.q = Quat.from_axis_angle(Vec3(0, 0, 1, 0), pi / 4 + tilt)
    _ = sc.add(b^, Vec3(0.5, 0.5, 0.5, 0), False)
    return sc^


def cube_on_corner() -> ContactScene6[QuatBody6]:
    """Unit cube with its body diagonal vertical (one vertex down)."""
    var sc = ContactScene6[QuatBody6]()
    _floor(sc)
    var b = QuatBody6.at_rest(Vec3(0, 0.5 * sqrt(Real(3)), 0, 0), Inertia3.box(1, 0.5, 0.5, 0.5))
    # rotate (1, 1, 1) / sqrt 3 onto +y: axis (1, 0, -1) / sqrt 2, angle acos(1 / sqrt 3)
    b.q = Quat.from_axis_angle(Vec3(1, 0, -1, 0) * (1 / sqrt(Real(2))), Real(0.9553166))
    _ = sc.add(b^, Vec3(0.5, 0.5, 0.5, 0), False)
    return sc^


def flat_plate() -> ContactScene6[QuatBody6]:
    """A 1 x 0 x 1 m plate on the floor and a 0.4 m box on it."""
    var sc = ContactScene6[QuatBody6]()
    _floor(sc)
    _ = sc.add(QuatBody6.at_rest(Vec3(0, 0.3, 0, 0), Inertia3.box(1, 0.5, 0.01, 0.5)), Vec3(0.5, 0, 0.5, 0), False)
    _ = sc.add(QuatBody6.at_rest(Vec3(0, 0.8, 0, 0), Inertia3.box(1, 0.2, 0.2, 0.2)), Vec3(0.2, 0.2, 0.2, 0), False)
    return sc^


def feather_under_box() -> ContactScene6[QuatBody6]:
    """A 1e-6 kg box under a 1 kg box, both 0.5 m cubes."""
    var sc = ContactScene6[QuatBody6]()
    _floor(sc)
    _ = sc.add(QuatBody6.at_rest(Vec3(0, 0.25, 0, 0), Inertia3.box(1e-6, 0.25, 0.25, 0.25)), Vec3(0.25, 0.25, 0.25, 0), False)
    _ = sc.add(QuatBody6.at_rest(Vec3(0, 0.75, 0, 0), Inertia3.box(1, 0.25, 0.25, 0.25)), Vec3(0.25, 0.25, 0.25, 0), False)
    return sc^


def run(mut sc: ContactScene6[QuatBody6], steps: Int) raises:
    for _ in range(steps):
        sc.step_soft(DT, G)


def main() raises:
    var s = Suite("solver_extreme")
    # Measured on x86-64 (comments only; FMA moves the last digits).

    # 1. spheres at one centre: separated 0.5994 m (2 r = 0.6) after 2 s
    var a = coincident_spheres()
    run(a, 120)
    var sep_a = length(a.bset.bodies[1].pos - a.bset.bodies[2].pos)
    s.check(finite(a) and sep_a > 0.59, "spheres created at one centre: separate to touching, finite")

    # 2. sphere at the centre of a box: separated 1.003 m (0.5 + 0.2 needed)
    var b = sphere_in_box()
    run(b, 120)
    var sep_b = length(b.bset.bodies[1].pos - b.bset.bodies[2].pos)
    s.check(finite(b) and sep_b > 0.69 and b.bset.bodies[2].pos[1] > 0.19, "sphere created at a box's centre: pushed out, above the floor, finite")

    # 3. exact edge / corner: both stay balanced (0.7108 / 0.8730 m, the
    #    analytic 0.7071 / 0.8660 plus the soft contact's few mm) and sleep
    var c = cube_on_edge(0)
    run(c, 300)
    s.check(finite(c) and c.bset.bodies[1].pos[1] > 0.49 and vmax(c) < 0.01, "cube exactly on an edge: finite, not into the floor, at rest")
    var d = cube_on_corner()
    run(d, 300)
    s.check(finite(d) and d.bset.bodies[1].pos[1] > 0.49 and vmax(d) < 0.01, "cube exactly on a corner: finite, not into the floor, at rest")

    # 4. tipped by 0.01 rad: falls onto a face, centre 0.4997 m
    var e = cube_on_edge(0.01)
    run(e, 300)
    var ye = e.bset.bodies[1].pos[1]
    s.check(finite(e) and ye > 0.49 and ye < 0.51 and vmax(e) < 0.01, "cube tipped off its edge: falls onto a face and rests at 0.5 m")

    # 5. zero-thickness plate: plate -0.0005 m, box on it 0.1997 m
    var f = flat_plate()
    run(f, 300)
    s.check(finite(f) and f.bset.bodies[1].pos[1] > -0.01 and f.bset.bodies[2].pos[1] > 0.19, "zero-thickness plate: stays on the floor and holds a box, finite")

    # 6. zero mass is refused wherever a mass is set
    var rejected = 0
    try:
        _ = Inertia3.box(0, 0.25, 0.25, 0.25).validated()
    except:
        rejected += 1
    var g = feather_under_box()
    try:
        g.set_mass(g.bset.id_of(1), 0)
    except:
        rejected += 1
    try:
        g.set_inertia(g.bset.id_of(1), Inertia3(0, 1, 1, 1))
    except:
        rejected += 1
    try:
        g.set_inertia(g.bset.id_of(1), Inertia3(1, 0, 1, 1))
    except:
        rejected += 1
    s.check(rejected == 4, "zero mass or a zero principal moment is rejected by validated, set_mass and set_inertia")

    # 7. 1e-6 kg under 1 kg (default max_mass_ratio 10): light 0.2469 m,
    #    heavy 0.7438 m. With max_mass_ratio 0 the heavy box passes through
    #    the light one into the floor (the 1:1000 limit in test_solver_stress).
    run(g, 300)
    s.check(finite(g) and g.bset.bodies[1].pos[1] > 0.24 and g.bset.bodies[2].pos[1] > 0.74, "1e-6 kg under 1 kg: neither pushed into the floor, finite")
    s.finish()
