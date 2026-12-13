# tier: integration
"""Contacts between a 3D entity and a 2D entity (ROADMAP 17.107 step 2,
rows 7 and 8 of the case table in `docs/design/17.107-dimension-param.md`):
`physics2d.dim_mixed.MixedWorld.step`. The plane is z = 0, dt = 1/60.

  0. `section_of`: where the 3D shape cuts the plane. A sphere of radius
     0.5 at 0.4 from the plane gives a circle of radius 0.3, at 0.6 nothing;
     a box gives the polygon cut by the plane (a rectangle for an
     axis-aligned box, a triangle when only a corner is through, at most 6
     vertices), nothing when it does not reach the plane.
  1. Row 7: a sphere of radius 0.5 whose centre is 0.6 from the plane has
     no contact with a 2D floor under its shadow and falls past it; the
     same sphere 0.4 from the plane has a contact and comes to rest on the
     floor on its cross-section (centre 0.3 above it). Its z and its
     velocity along the normal do not change. A 2D box inside the sphere's
     shadow but outside its cross-section is not touched. Row 5: an entity
     is not lowered onto the cross-section of a 3D body that is passing
     through the plane (found by `tests/test_dim_crowd.mojo`).
  2. A 3D sphere crossing the plane hits a 2D box at rest (no gravity):
     the box moves, the in-plane momentum of the pair is kept, the sphere
     gets no velocity along the normal.
  3. Row 8: a sphere that starts across the plane with its cross-section
     inside a 2D box (it was put there; one that arrives along the normal is
     stopped at the face, `tests/test_dim_face.mojo`): the two separate in
     the plane, as displacement per tick and as velocity never faster than
     `max_push`, and the sphere gets no motion along the normal.
  4. Without a 3D entity crossing the plane, `MixedWorld.step` gives the
     hashes of stepping the two worlds on their own.
  5. Determinism: the same calls give the same hash twice.
"""

from std.math import sqrt
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3
from geometry.quat import Quat
from physics2d.shape2d import Poly2, Rot2
from physics2d.dim_world import Shape3, MOTION_DYNAMIC, MOTION_STATIC
from physics2d.dim_mixed import MixedWorld, section_of, shadow_of, DIM_OK, DIM_REFUSED_OVERLAP

comptime DT: Real = 1.0 / 60.0


def floor_and_ball(z: Real) raises -> MixedWorld:
    """A 2D floor whose top is y = 0 and a sphere of radius 0.5 whose cross-section at z = 0.4 (radius 0.3) dips 0.05 into it."""
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    _ = w.add_2d(Poly2.box(20, 0.5), Vec2(0, -0.5), Rot2.identity(), MOTION_STATIC)
    _ = w.add_3d(Shape3.sphere(0.5), Vec3(0, 0.25, z, 0), Quat.identity(), MOTION_DYNAMIC)
    return w^


def hit() raises -> MixedWorld:
    """No gravity: a sphere crossing the plane moves at 3 m/s toward a 2D
    box at rest."""
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    _ = w.add_2d(Poly2.box(0.5, 0.5), Vec2(0, 0), Rot2.identity(), MOTION_DYNAMIC)
    var b = w.add_3d(Shape3.sphere(0.5), Vec3(-2, 0.1, 0.2, 0), Quat.identity(), MOTION_DYNAMIC)
    w.w3.set_velocity(w.body(b), Vec3(3, 0, 0, 0), Vec3(0, 0, 0, 0))
    return w^


def apart() raises -> MixedWorld:
    """3D bodies that stay off the plane, a 3D floor, 2D bodies on a 2D floor."""
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    _ = w.add_2d(Poly2.box(20, 0.5), Vec2(0, -0.5), Rot2.identity(), MOTION_STATIC)
    _ = w.add_2d(Poly2.box(0.4, 0.3), Vec2(0.2, 1.5), Rot2.identity(), MOTION_DYNAMIC)
    _ = w.add_2d(Poly2.circle(Vec2(0, 0), 0.3), Vec2(0.3, 2.6), Rot2.identity(), MOTION_DYNAMIC)
    _ = w.add_3d(Shape3.box(20, 0.5, 2), Vec3(0, -0.5, 5, 0), Quat.identity(), MOTION_STATIC)
    var a = w.add_3d(Shape3.box(0.5, 0.3, 0.2), Vec3(0, 2, 5, 0), Quat.from_euler(0.3, 0.5, 0.2), MOTION_DYNAMIC, 2)
    w.w3.set_velocity(w.body(a), Vec3(1, 0.5, -0.2, 0), Vec3(0.4, -0.3, 0.9, 0))
    _ = w.add_3d(Shape3.sphere(0.4), Vec3(0.2, 3.2, 5.1, 0), Quat.identity(), MOTION_DYNAMIC)
    return w^


def main() raises:
    var s = Suite("dim_cross")

    # 0. cross-sections
    var cs = section_of(Shape3.sphere(0.5), Quat.identity(), 0.4)
    s.check(cs.count == 1, "sphere 0.4 from the plane: a circle")
    s.almost(Float64(cs.radius), Float64(0.3), "of radius sqrt(0.5^2 - 0.4^2) = 0.3", tol=1e-6)
    s.check(section_of(Shape3.sphere(0.5), Quat.identity(), 0.6).count == 0, "sphere 0.6 from the plane: nothing")
    s.check(section_of(Shape3.sphere(0.5), Quat.identity(), -0.5).count == 0, "a sphere that only touches the plane: nothing")
    var cb = section_of(Shape3.box(0.5, 0.3, 0.2), Quat.identity(), 0.1)
    var cbb = cb.bounds()
    s.check(cb.count == 4, "axis-aligned box through the plane: 4 vertices, got " + String(cb.count))
    s.almost(Float64(cbb[1][0] - cbb[0][0]), Float64(1.0), "section width", tol=1e-5)
    s.almost(Float64(cbb[1][1] - cbb[0][1]), Float64(0.6), "section height", tol=1e-5)
    s.check(section_of(Shape3.box(0.5, 0.3, 0.2), Quat.identity(), 0.25).count == 0, "box 0.25 from the plane, half depth 0.2: nothing")
    # a tilted cube with only its lowest corner 0.05 through the plane
    var tq = Quat.from_euler(0.6, 0.5, 0.2)
    var low: Real = 10
    for k in range(8):
        var sx = Real(0.5) if (k & 1) != 0 else Real(-0.5)
        var sy = Real(0.5) if (k & 2) != 0 else Real(-0.5)
        var sz = Real(0.5) if (k & 4) != 0 else Real(-0.5)
        low = min(low, tq.rotate(Vec3(sx, sy, sz, 0))[2])
    var tri = section_of(Shape3.box(0.5, 0.5, 0.5), tq, -low - Real(0.05))
    s.check(tri.count == 3, "a corner through the plane: a triangle, got " + String(tri.count))
    var mid = section_of(Shape3.box(0.5, 0.5, 0.5), tq, 0)
    s.check(mid.count >= 4 and mid.count <= 6, "the tilted cube cut through its centre: 4 to 6 vertices, got " + String(mid.count))
    var mb = mid.bounds()
    var sh = shadow_of(Shape3.box(0.5, 0.5, 0.5), tq).bounds()
    s.check(
        mb[0][0] >= sh[0][0] - 1e-5 and mb[1][0] <= sh[1][0] + 1e-5 and mb[0][1] >= sh[0][1] - 1e-5 and mb[1][1] <= sh[1][1] + 1e-5,
        "the cross-section lies inside the shadow",
    )
    s.check(section_of(Shape3.box(0.5, 0.5, 0.5), tq, -low + Real(0.001)).count == 0, "the cube 1 mm short of the plane: nothing")

    # inside the shadow, outside the cross-section: no contact
    var g = MixedWorld(Vec3(0, 0, 0, 0))
    _ = g.add_2d(Poly2.box(0.5, 0.5), Vec2(0.9, 0), Rot2.identity(), MOTION_DYNAMIC)
    _ = g.add_3d(Shape3.sphere(0.5), Vec3(0, 0, 0.4, 0), Quat.identity(), MOTION_DYNAMIC)
    var gc = 0
    for _ in range(10):
        g.step(DT)
        gc += g.cross_contact_count()
    s.check(gc == 0, "a 2D box 0.4 from the centre line: inside the shadow (0.5), outside the section (0.3): no contact")
    s.check(g.w2s[0].c[0][0] == Real(0.9) and g.w3.c[0][0] == 0, "neither body moved")

    # row 5 with a cross-section: the place on the plane is taken by a 3D
    # body passing through it
    var u = MixedWorld(Vec3(0, 0, 0, 0))
    _ = u.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 0, 0.1, 0), Quat.identity(), MOTION_DYNAMIC)
    var above = u.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0.2, 0, 3, 0), Quat.identity(), MOTION_DYNAMIC)
    var beside = u.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(1.2, 0, 3, 0), Quat.identity(), MOTION_DYNAMIC)
    var uh = u.hash()
    s.check(u.lower(above) == DIM_REFUSED_OVERLAP, "lowering onto the cross-section of a 3D body in the plane is refused")
    s.check(u.hash() == uh and u.refused == 1, "the refusal changes nothing and is counted")
    s.check(u.lower(beside) == DIM_OK, "0.2 clear of that cross-section the lowering succeeds")

    # 1. row 7
    var far = floor_and_ball(0.6)
    far.step(DT)
    s.check(far.cross_contact_count() == 0, "0.6 from the plane: no 3D-2D contact")
    for _ in range(59):
        far.step(DT)
    s.check(far.cross_contact_count() == 0, "still none after 1 s")
    s.check(far.w3.c[0][1] < -1.0, "it fell past the 2D floor")
    var near = floor_and_ball(0.4)
    near.step(DT)
    s.check(near.cross_contact_count() >= 1, "0.4 from the plane: a 3D-2D contact")
    for _ in range(119):
        near.step(DT)
    var y = near.w3.c[0][1]
    s.check(y > 0.29 and y < 0.31, "the sphere rests on the 2D floor on its cross-section (radius 0.3)")
    s.check(abs(near.w3.v[0][1]) < 0.05, "at rest")
    s.check(near.w3.c[0][2] == Real(0.4) and near.w3.v[0][2] == 0, "its z and normal velocity did not change")

    # 2. in-plane momentum
    var h = hit()
    var m3 = h.w3.mass[0]
    var m2 = h.w2s[0].mass[0]
    var px0 = m3 * h.w3.v[0][0] + m2 * h.w2s[0].v[0][0]
    var touched = False
    for _ in range(120):
        h.step(DT)
        if h.cross_contact_count() > 0:
            touched = True
    s.check(touched, "the sphere touched the 2D box")
    s.check(h.w2s[0].v[0][0] > 0.5, "the 2D box moves")
    s.check(h.w3.v[0][0] < 2.5, "the sphere slowed down")
    var px = m3 * h.w3.v[0][0] + m2 * h.w2s[0].v[0][0]
    var py = m3 * h.w3.v[0][1] + m2 * h.w2s[0].v[0][1]
    s.check(abs(px - px0) < 1e-3 * abs(px0), "in-plane momentum along x is kept")
    s.check(abs(py) < 1e-3 * abs(px0), "in-plane momentum along y is kept")
    s.check(h.w3.v[0][2] == 0 and h.w3.c[0][2] == Real(0.2), "no velocity along the normal from a 2D entity")

    # 3. row 8
    var r = MixedWorld(Vec3(0, 0, 0, 0))
    _ = r.add_2d(Poly2.box(0.5, 0.5), Vec2(0, 0), Rot2.identity(), MOTION_DYNAMIC)
    _ = r.add_3d(Shape3.sphere(0.5), Vec3(0.3, 0.1, 0.1, 0), Quat.identity(), MOTION_DYNAMIC)
    var crossed = False
    var vz_kept = True
    var worst: Real = 0  # in-plane relative speed after a tick
    var moved: Real = 0  # largest in-plane relative displacement of one tick / dt
    var px_prev = r.w3.c[0][0] - r.w2s[0].c[0][0]
    var py_prev = r.w3.c[0][1] - r.w2s[0].c[0][1]
    for _ in range(30):
        r.step(DT)
        if r.cross_contact_count() > 0:
            crossed = True
        if r.w3.v[0][2] != 0:
            vz_kept = False
        var dx = r.w3.v[0][0] - r.w2s[0].v[0][0]
        var dy = r.w3.v[0][1] - r.w2s[0].v[0][1]
        worst = max(worst, sqrt(dx * dx + dy * dy))
        var rx = r.w3.c[0][0] - r.w2s[0].c[0][0]
        var ry = r.w3.c[0][1] - r.w2s[0].c[0][1]
        var ex = rx - px_prev
        var ey = ry - py_prev
        moved = max(moved, sqrt(ex * ex + ey * ey) / DT)
        px_prev = rx
        py_prev = ry
    s.check(crossed, "the cross-section overlapped the 2D box")
    s.check(vz_kept, "the sphere got no velocity along the normal")
    s.check(moved > 0.5, "the pair was pushed apart in the plane")
    s.check(moved <= r.w2s[0].max_push + 0.01, "in-plane displacement of one tick within max_push * dt")
    s.check(worst <= r.w2s[0].max_push + 0.01, "in-plane separation speed within max_push")
    s.check(r.w3.c[0][2] == Real(0.1), "the sphere stayed at its height")

    # 4. no crossing: the same as the two worlds on their own
    var a = apart()
    var b = apart()
    var none = True
    for _ in range(90):
        a.step(DT)
        if a.cross_contact_count() != 0:
            none = False
        b.w3.step(DT)
        b.w2s[0].step(DT)
    s.check(none, "nothing crossed the plane")
    s.check(a.w3.hash() == b.w3.hash(), "3D world: same hash as its own step")
    s.check(a.w2s[0].hash() == b.w2s[0].hash(), "2D world: same hash as its own step")

    # 5. determinism
    var d1 = hit()
    var d2 = hit()
    for _ in range(90):
        d1.step(DT)
        d2.step(DT)
    s.check(d1.hash() == d2.hash(), "the same calls give the same hash")
    s.finish()
