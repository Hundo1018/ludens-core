# tier: integration
"""Contacts between a 3D entity and a 2D entity (ROADMAP 17.107 step 2,
rows 7 and 8 of the case table in `docs/design/17.107-dimension-param.md`):
`physics2d.dim_mixed.MixedWorld.step`. The plane is z = 0, dt = 1/60.

  1. Row 7: a sphere of radius 0.5 whose centre is 0.6 from the plane has
     no contact with a 2D floor under its shadow and falls past it; the
     same sphere 0.4 from the plane has a contact and comes to rest on the
     floor. Its z and its velocity along the normal do not change.
  2. A 3D sphere crossing the plane hits a 2D box at rest (no gravity):
     the box moves, the in-plane momentum of the pair is kept, the sphere
     gets no velocity along the normal.
  3. Row 8: a sphere at 20 m/s along the normal passes through the place
     of a 2D box: its normal velocity stays exactly 20 m/s and the in-plane
     separation of the two, as displacement per tick and as velocity, never
     exceeds `max_push`.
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
from physics2d.dim_mixed import MixedWorld

comptime DT: Real = 1.0 / 60.0


def floor_and_ball(z: Real) raises -> MixedWorld:
    """A 2D floor whose top is y = 0 and a sphere of radius 0.5 whose shadow dips 0.05 into it."""
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    _ = w.add_2d(Poly2.box(20, 0.5), Vec2(0, -0.5), Rot2.identity(), MOTION_STATIC)
    _ = w.add_3d(Shape3.sphere(0.5), Vec3(0, 0.45, z, 0), Quat.identity(), MOTION_DYNAMIC)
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
    s.check(y > 0.45 and y < 0.55, "the sphere rests on the 2D floor")
    s.check(abs(near.w3.v[0][1]) < 0.05, "at rest")
    s.check(near.w3.c[0][2] == Real(0.4) and near.w3.v[0][2] == 0, "its z and normal velocity did not change")

    # 2. in-plane momentum
    var h = hit()
    var m3 = h.w3.mass[0]
    var m2 = h.w2.mass[0]
    var px0 = m3 * h.w3.v[0][0] + m2 * h.w2.v[0][0]
    var touched = False
    for _ in range(120):
        h.step(DT)
        if h.cross_contact_count() > 0:
            touched = True
    s.check(touched, "the sphere touched the 2D box")
    s.check(h.w2.v[0][0] > 0.5, "the 2D box moves")
    s.check(h.w3.v[0][0] < 2.5, "the sphere slowed down")
    var px = m3 * h.w3.v[0][0] + m2 * h.w2.v[0][0]
    var py = m3 * h.w3.v[0][1] + m2 * h.w2.v[0][1]
    s.check(abs(px - px0) < 1e-3 * abs(px0), "in-plane momentum along x is kept")
    s.check(abs(py) < 1e-3 * abs(px0), "in-plane momentum along y is kept")
    s.check(h.w3.v[0][2] == 0 and h.w3.c[0][2] == Real(0.2), "no velocity along the normal from a 2D entity")

    # 3. row 8
    var r = MixedWorld(Vec3(0, 0, 0, 0))
    _ = r.add_2d(Poly2.box(0.5, 0.5), Vec2(0, 0), Rot2.identity(), MOTION_DYNAMIC)
    var rb = r.add_3d(Shape3.sphere(0.5), Vec3(0.3, 0.1, -3, 0), Quat.identity(), MOTION_DYNAMIC)
    r.w3.set_velocity(r.body(rb), Vec3(0, 0, 20, 0), Vec3(0, 0, 0, 0))
    var crossed = False
    var vz_kept = True
    var worst: Real = 0  # in-plane relative speed after a tick
    var moved: Real = 0  # largest in-plane relative displacement of one tick / dt
    var px_prev = r.w3.c[0][0] - r.w2.c[0][0]
    var py_prev = r.w3.c[0][1] - r.w2.c[0][1]
    for _ in range(30):
        r.step(DT)
        if r.cross_contact_count() > 0:
            crossed = True
        if r.w3.v[0][2] != 20:
            vz_kept = False
        var dx = r.w3.v[0][0] - r.w2.v[0][0]
        var dy = r.w3.v[0][1] - r.w2.v[0][1]
        worst = max(worst, sqrt(dx * dx + dy * dy))
        var rx = r.w3.c[0][0] - r.w2.c[0][0]
        var ry = r.w3.c[0][1] - r.w2.c[0][1]
        var ex = rx - px_prev
        var ey = ry - py_prev
        moved = max(moved, sqrt(ex * ex + ey * ey) / DT)
        px_prev = rx
        py_prev = ry
    s.check(crossed, "the shadows overlapped while the sphere crossed the plane")
    s.check(vz_kept, "the normal velocity stayed exactly 20 m/s")
    s.check(moved > 0.5, "the pair was pushed apart in the plane")
    s.check(moved <= r.w2.max_push + 0.01, "in-plane displacement of one tick within max_push * dt")
    s.check(worst <= r.w2.max_push + 0.01, "in-plane separation speed within max_push")
    s.check(r.w3.c[0][2] > 6.9, "the sphere went through")

    # 4. no crossing: the same as the two worlds on their own
    var a = apart()
    var b = apart()
    var none = True
    for _ in range(90):
        a.step(DT)
        if a.cross_contact_count() != 0:
            none = False
        b.w3.step(DT)
        b.w2.step(DT)
    s.check(none, "nothing crossed the plane")
    s.check(a.w3.hash() == b.w3.hash(), "3D world: same hash as its own step")
    s.check(a.w2.hash() == b.w2.hash(), "2D world: same hash as its own step")

    # 5. determinism
    var d1 = hit()
    var d2 = hit()
    for _ in range(90):
        d1.step(DT)
        d2.step(DT)
    s.check(d1.hash() == d2.hash(), "the same calls give the same hash")
    s.finish()
