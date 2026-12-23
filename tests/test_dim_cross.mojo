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
  7. Warm starting: a 3D cube of 4 kg on two 2D boxes of 1 kg on a 2D floor.
     The 3D-2D rows start each tick from last tick's impulses, so the cube
     overlaps the 2D box under it by less than 3 mm (7.3 mm when they
     started from zero) and holds still.
  8. Support out of the plane: a 2D entity holds a 3D body over the body's
     whole width along the normal, as a slab would. Two 3D cubes on two 2D
     boxes stand for 10 s (with forces in the plane only, the lower cube
     turned out of the plane and both fell after 4 s), and a small heavy
     cube set near the edge of a 3D cube's top does not tip it.
  6. Mass ratio across dimensions: a 3D box (1 kg, then 400 kg) that crosses
     the plane rests on a 1 cm 2D plate of 0.02 kg on a 2D floor, set down
     and dropped from 1.5 m. The plate keeps the box up (without the mass
     limit in the 3D-2D rows the box went through the plate to the floor)
     and the plate stays out of the floor. A light fast 3D sphere that hits
     a 2D box 100 times its mass is not made heavier: the in-plane momentum
     of the pair is kept.
  9. Stacks of 2 or 4 3D cubes on 0 to 2 2D boxes, cut by the plane at three
     heights and turned 0, 0.002, 0.3 or 0.785 rad about the vertical: in
     10 s no cube moves 8 mm along the normal and none sinks 3 cm. Before the
     contact's ends were taken from inside the section and each end had its
     own separation, they moved 5 mm to 14 cm or fell over.
 10. Columns of 4 and 8 boxes, 3D and 2D in turn, either kind at the bottom,
     on a 2D and on a 3D floor, none of which may sleep: after 10 s no body
     moves faster than 1 mm/s up or down (0.05 mm/s measured). When the
     points of a contact were matched with last tick's by feature id, the
     corners of the cross-section changed their numbers with the sign of a
     lean of 1e-7, the pair started from no load, and the top went up and
     down at 12 to 87 mm/s for good.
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


def on_plate(density: Real, drop: Real) raises -> MixedWorld:
    """2D floor (top y = 0), a 2D plate 2 m x 1 cm of 0.02 kg on it, and a
    3D cube of side 1 crossing the plane, its bottom `drop` above the floor."""
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    _ = w.add_2d(Poly2.box(20, 0.5), Vec2(0, -0.5), Rot2.identity(), MOTION_STATIC)
    _ = w.add_2d(Poly2.box(1.0, 0.005), Vec2(0, 0.005), Rot2.identity(), MOTION_DYNAMIC)
    _ = w.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 0.5 + drop, 0.1, 0), Quat.identity(), MOTION_DYNAMIC, density)
    return w^


def _stack_drift(z: Real, n2: Int, n3: Int, yaw: Real) raises -> Vec2:
    """n3 3D cubes on n2 2D boxes on a 2D floor for 10 s: the largest drift of
    a cube along the plane's normal, and the largest sink below its place."""
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    _ = w.add_2d(Poly2.box(20, 0.5), Vec2(0, -0.5), Rot2.identity(), MOTION_STATIC)
    for i in range(n2):
        _ = w.add_2d(Poly2.box(0.5, 0.5), Vec2(0, Real(i) + 0.5), Rot2.identity(), MOTION_DYNAMIC)
    for i in range(n3):
        _ = w.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0, Real(n2 + i) + 0.5, z, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), yaw), MOTION_DYNAMIC, 4)
    var drift: Real = 0
    var sink: Real = 0
    for _ in range(600):
        w.step(DT)
        for i in range(n3):
            drift = max(drift, abs(w.w3.c[i][2] - z))
            sink = max(sink, Real(n2 + i) + 0.5 - w.w3.c[i][1])
    return Vec2(drift, sink)


def _unrest(high: Int, first3: Bool, on3: Bool) raises -> Real:
    """The fastest vertical motion in a column between 10 s and 11 s."""
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    if on3:
        _ = w.add_3d(Shape3.box(5, 0.5, 5), Vec3(0, -0.5, 0, 0), Quat.identity(), MOTION_STATIC)
    else:
        _ = w.add_2d(Poly2.box(5, 0.5), Vec2(0, -0.5), Rot2.identity(), MOTION_STATIC)
    for h in range(high):
        var y = Real(h) + 0.5
        if (h % 2 == 0) == first3:
            var b = w.body(w.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0, y, 0, 0), Quat.identity(), MOTION_DYNAMIC))
            w.w3.set_can_sleep(b, False)
        else:
            var b = w.body(w.add_2d(Poly2.box(0.5, 0.5), Vec2(0, y), Rot2.identity(), MOTION_DYNAMIC))
            w.w2s[0].set_can_sleep(b, False)
    var worst: Real = 0
    for t in range(660):
        w.step(DT)
        if t < 600:
            continue
        for i in range(len(w.w3.v)):
            worst = max(worst, abs(w.w3.v[i][1]))
        for i in range(len(w.w2s[0].v)):
            worst = max(worst, abs(w.w2s[0].v[i][1]))
    return worst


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

    # 6. mass ratio across dimensions
    for density in [Real(1), Real(400)]:
        for drop in [Real(0.011), Real(1.5)]:
            var m = on_plate(density, drop)
            var plate_low: Real = 1
            var deep: Real = 0  # overlap of the box's bottom and the plate's top
            for _ in range(240):
                m.step(DT)
                plate_low = min(plate_low, m.w2s[0].c[1][1])
                deep = max(deep, (m.w2s[0].c[1][1] + Real(0.005)) - (m.w3.c[0][1] - Real(0.5)))
            var tag = " (" + String(Int(density)) + " kg on 0.02 kg, bottom " + String(drop) + " m up)"
            # the plate's top is y = 0.01; LINEAR_SLOP is 0.005
            # a contact at rest overlaps by up to LINEAR_SLOP (0.005): the plate's
            # centre is 0.005 and the box's 0.51 when nothing overlaps
            s.check(m.w3.c[0][1] > 0.503, "the box rests on the plate, not on the floor" + tag + ", y " + String(m.w3.c[0][1]))
            s.check(m.w2s[0].c[1][1] > 0.003, "the plate rests on the floor" + tag + ", centre " + String(m.w2s[0].c[1][1]))
            s.check(plate_low > 0, "the plate never went more than LINEAR_SLOP into the floor" + tag + ", lowest centre " + String(plate_low))
            # the plate is asleep when the dropped box arrives: it is woken in the
            # tick the box reaches it, with its floor contact
            s.check(deep < 0.0065, "the box never overlapped the plate by 6.5 mm" + tag + ", deepest " + String(deep))
            s.check(abs(m.w3.v[0][1]) < 0.05 and abs(m.w2s[0].v[1][1]) < 0.05, "both at rest" + tag)
            s.check(m.w3.c[0][2] == Real(0.1), "the box kept its place along the normal" + tag)

    # 7. warm starting
    var st = MixedWorld(Vec3(0, -10, 0, 0))
    _ = st.add_2d(Poly2.box(20, 0.5), Vec2(0, -0.5), Rot2.identity(), MOTION_STATIC)
    _ = st.add_2d(Poly2.box(0.5, 0.5), Vec2(0, 0.5), Rot2.identity(), MOTION_DYNAMIC)
    _ = st.add_2d(Poly2.box(0.5, 0.5), Vec2(0, 1.5), Rot2.identity(), MOTION_DYNAMIC)
    _ = st.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 2.5, 0.1, 0), Quat.identity(), MOTION_DYNAMIC, 4)
    var st_deep: Real = 0  # overlap of the cube's bottom and the upper 2D box's top
    var st_speed: Real = 0
    for t in range(240):
        st.step(DT)
        st_deep = max(st_deep, (st.w2s[0].c[2][1] + Real(0.5)) - (st.w3.c[0][1] - Real(0.5)))
        if t >= 120:
            st_speed = max(st_speed, abs(st.w3.v[0][1]), abs(st.w3.v[0][0]))
    s.check(st_deep < 0.003, "the 3D cube never overlapped the 2D box under it by 3 mm (7.3 mm from zero impulses), deepest " + String(st_deep))
    s.check(st.w3.c[0][1] > 2.49 and st.w3.c[0][1] < 2.501, "the stack rests within 1 cm of its nominal height 2.5, y " + String(st.w3.c[0][1]))
    s.check(st_speed < 0.01, "it holds still in the second half, fastest " + String(st_speed))
    s.check(abs(st.w3.c[0][0]) < 0.01 and st.w3.c[0][2] > 0.099 and st.w3.c[0][2] < 0.101, "it did not drift sideways or along the normal")

    # 8. support out of the plane
    var tw = MixedWorld(Vec3(0, -10, 0, 0))
    _ = tw.add_2d(Poly2.box(20, 0.5), Vec2(0, -0.5), Rot2.identity(), MOTION_STATIC)
    _ = tw.add_2d(Poly2.box(0.5, 0.5), Vec2(0, 0.5), Rot2.identity(), MOTION_DYNAMIC)
    _ = tw.add_2d(Poly2.box(0.5, 0.5), Vec2(0, 1.5), Rot2.identity(), MOTION_DYNAMIC)
    _ = tw.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 2.5, 0.1, 0), Quat.identity(), MOTION_DYNAMIC, 4)
    _ = tw.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 3.5, 0.1, 0), Quat.identity(), MOTION_DYNAMIC, 4)
    for _ in range(600):
        tw.step(DT)
    s.check(tw.w3.c[0][1] > 2.48 and tw.w3.c[1][1] > 3.47, "two 3D cubes on two 2D boxes still stand after 10 s, y " + String(tw.w3.c[0][1]) + " " + String(tw.w3.c[1][1]))
    s.check(abs(tw.w3.c[0][2] - Real(0.1)) < 0.01 and abs(tw.w3.c[1][2] - Real(0.1)) < 0.01, "neither drifted along the normal, z " + String(tw.w3.c[0][2]) + " " + String(tw.w3.c[1][2]))
    s.check(tw.w3.world_shape[0].a1[1] > 0.999 and tw.w3.world_shape[1].a1[1] > 0.999, "both stayed upright")

    var ow = MixedWorld(Vec3(0, -10, 0, 0))
    _ = ow.add_2d(Poly2.box(20, 0.5), Vec2(0, -0.5), Rot2.identity(), MOTION_STATIC)
    _ = ow.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 0.5, 0.1, 0), Quat.identity(), MOTION_DYNAMIC)
    _ = ow.add_3d(Shape3.box(0.1, 0.1, 0.1), Vec3(0, 1.1, 0.45, 0), Quat.identity(), MOTION_DYNAMIC, 20)
    for _ in range(300):
        ow.step(DT)
    s.check(ow.w3.world_shape[0].a1[1] > 0.999, "a load near the edge of the cube's top does not tip the cube, up axis y " + String(ow.w3.world_shape[0].a1[1]))
    s.check(ow.w3.c[1][1] > 1.05 and abs(ow.w3.c[0][2] - Real(0.1)) < 0.01, "the load is still on top and the cube in place")

    var bw = MixedWorld(Vec3(0, 0, 0, 0))
    _ = bw.add_2d(Poly2.box(0.5, 0.5), Vec2(0, 0), Rot2.identity(), MOTION_DYNAMIC, 10)
    var bullet = bw.add_3d(Shape3.sphere(0.1), Vec3(-2, 0.1, 0.02, 0), Quat.identity(), MOTION_DYNAMIC, 24)
    bw.w3.set_velocity(bw.body(bullet), Vec3(20, 0, 0, 0), Vec3(0, 0, 0, 0))
    var bm3 = bw.w3.mass[0]
    var bm2 = bw.w2s[0].mass[0]
    var bp0 = bm3 * bw.w3.v[0][0]
    var bullet_hit = False
    var bp_hit: Real = 0
    for _ in range(60):
        bw.step(DT)
        if bw.cross_contact_count() > 0 and not bullet_hit:
            bullet_hit = True
            bp_hit = bm3 * bw.w3.v[0][0] + bm2 * bw.w2s[0].v[0][0]
    var bp = bm3 * bw.w3.v[0][0] + bm2 * bw.w2s[0].v[0][0]
    s.check(bm2 > 99 * bm3, "the 2D box is about 100 times the sphere's mass")
    s.check(bullet_hit, "the fast light sphere hit the 2D box")
    s.check(abs(bp_hit - bp0) < 1e-3 * abs(bp0), "a light body in flight is not made heavier: the hit keeps the in-plane momentum")
    # after the hit the sphere stays against the box and is scaled; a scaled
    # row does not keep momentum exactly (measured 3e-5 of it per tick)
    s.check(abs(bp - bp0) < 1e-2 * abs(bp0), "in-plane momentum within 1 % one second later")
    s.check(bw.w2s[0].v[0][0] > 0 and bw.w2s[0].v[0][0] < 2 * bp0 / bm2 + 0.01, "the box gets at most the speed of an elastic hit")

    # 9. stacks do not shear apart along the normal, wherever the plane cuts
    # them and however they are turned about the vertical (worst measured
    # 6.5 mm, reached in the first seconds; the same stacks in `World[3]`
    # shift by up to 39 mm)
    for yaw in [Real(0), Real(0.002), Real(0.3), Real(0.7853982)]:
        for n2 in range(3):
            for n3 in [2, 4]:
                var worst: Real = 0
                var low: Real = 0
                for z in [Real(0), Real(0.1), Real(0.3)]:
                    var got = _stack_drift(z, n2, n3, yaw)
                    worst = max(worst, got[0])
                    low = max(low, got[1])
                var what = String(n3) + " 3D cubes on " + String(n2) + " 2D boxes, yaw " + String(yaw)
                s.check(worst < 0.008, what + ": no cube drifts 8 mm along the normal in 10 s, worst " + String(worst))
                s.check(low < 0.03, what + ": the stack stands, lowest by " + String(low))

    # 10. a column whose points keep their load comes to rest
    for kind in range(8):
        var high = 4 if kind < 4 else 8
        var first3 = kind % 2 == 0
        var on3 = kind % 4 >= 2
        var fast = _unrest(high, first3, on3)
        s.check(fast < 0.001, String(high) + " boxes, " + ("3D" if first3 else "2D") + " at the bottom, on a " + ("3D" if on3 else "2D") + " floor: at rest after 10 s awake, fastest " + String(fast) + " m/s")
    s.finish()
