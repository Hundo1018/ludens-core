# tier: integration
"""Entities with their own dimension (ROADMAP 17.107 step 2):
`physics2d.dim_mixed.MixedWorld`, lowering a 3D entity to the plane z = 0
and raising it back. Row numbers are the case table's in
`docs/design/17.107-dimension-param.md`. dt = 1/60, gravity (0, -10, 0).

  1. Shadows: a sphere gives a circle of its radius; an axis-aligned box a
     4-vertex rectangle; a box turned 45 deg about x and 30 deg about y a
     6-vertex hexagon that contains every projected corner.
  2. Row 12, mass and inertia of the shadow: the mass is the 3D mass; the
     inertia is n . I n (sphere 2/5 m r^2; box about z m (hx^2 + hy^2) / 3;
     a box turned 30 deg about x against the closed form).
  3. Round trip: lowering and at once raising a spinning, moving, tilted
     box and a sphere restores the 3D world's hash bit for bit.
  4. A lowered box falls on a 2D floor and rests on it; gravity acts in the
     plane and the stored z does not change (row 13); after raising it is
     at the stored z with the in-plane position it reached.
  5. Row 4: a lowered body that turned 90 deg on the plane comes back with
     its stored spin components turned 90 deg about the normal, and its
     orientation is the turn times the stored orientation.
  6. Row 5: two boxes 2 m apart along the normal with overlapping shadows:
     the second lowering is refused, both worlds' hashes unchanged, the
     refusal counted.
  7. Row 6: a 3D box put where a lowered entity came from refuses the
     raising (state unchanged); moved away, the raising succeeds.
  8. An entity made in 2D cannot be raised; asking for the dimension an
     entity already has changes nothing; an unknown id is refused.
  9. Determinism: the same calls give the same hash twice.
"""

from std.math import sqrt
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3
from geometry.quat import Quat
from physics2d.shape2d import Poly2, Rot2, dot2
from physics2d.dim_world import World, Shape3, MOTION_DYNAMIC, MOTION_STATIC
from physics2d.dim_mixed import (
    EntityId,
    MixedWorld,
    shadow_of,
    inertia_about_z,
    DIM_OK,
    DIM_ALREADY,
    DIM_REFUSED_OVERLAP,
    DIM_REFUSED_OCCUPIED,
    DIM_REFUSED_NATIVE_2D,
    DIM_REFUSED_INVALID,
)

comptime DT: Real = 1.0 / 60.0
comptime PI: Real = 3.14159265358979323846


def gravity() -> Vec3:
    return Vec3(0, -10, 0, 0)


def scene() raises -> MixedWorld:
    """A tilted spinning box, a sphere and a 2D floor on the plane."""
    var w = MixedWorld(gravity())
    _ = w.add_2d(Poly2.box(20, 0.5), Vec2(0, -0.5), Rot2.identity(), MOTION_STATIC)
    var q = Quat.from_euler(0.3, 0.5, 0.2)
    var a = w.add_3d(Shape3.box(0.5, 0.3, 0.2), Vec3(-2, 3, 1.5, 0), q, MOTION_DYNAMIC, 2)
    w.w3.set_velocity(w.body(a), Vec3(1, 0.5, -0.7, 0), Vec3(0.4, -0.3, 0.9, 0))
    var b = w.add_3d(Shape3.sphere(0.4), Vec3(2, 4, -0.8, 0), Quat.identity(), MOTION_DYNAMIC)
    w.w3.set_velocity(w.body(b), Vec3(-0.2, 0, 0.3, 0), Vec3(0.1, 0.2, 0.3, 0))
    return w^


def main() raises:
    var s = Suite("dim_change")

    # 1. shadows
    var circle = shadow_of(Shape3.sphere(0.7), Quat.from_euler(0.4, 0.2, 0.1))
    s.check(circle.count == 1, "sphere shadow is a circle")
    s.almost(Float64(circle.radius), Float64(0.7), "sphere shadow radius", tol=1e-6)
    var rect = shadow_of(Shape3.box(0.5, 0.3, 0.2), Quat.identity())
    s.check(rect.count == 4, "axis-aligned box shadow has 4 vertices")
    var b = rect.bounds()
    s.almost(Float64(b[1][0] - b[0][0]), Float64(1.0), "rectangle width", tol=1e-5)
    s.almost(Float64(b[1][1] - b[0][1]), Float64(0.6), "rectangle height", tol=1e-5)
    var qt = Quat.from_euler(PI / 4, PI / 6, 0)
    var box = Shape3.box(0.5, 0.5, 0.5)
    var hexa = shadow_of(box, qt)
    s.check(hexa.count == 6, "tilted box shadow has 6 vertices, got " + String(hexa.count))
    var inside = True
    for k in range(8):
        var c = Vec3(
            Real(0.5) if (k & 1) != 0 else Real(-0.5),
            Real(0.5) if (k & 2) != 0 else Real(-0.5),
            Real(0.5) if (k & 4) != 0 else Real(-0.5),
            0,
        )
        var p = qt.rotate(c)
        for e in range(hexa.count):
            if dot2(hexa.norm(e), Vec2(p[0], p[1]) - hexa.vert(e)) > 1e-4:
                inside = False
    s.check(inside, "the hexagon contains every projected corner")

    # 2. row 12: mass and inertia
    var w = MixedWorld(gravity())
    var ball = w.add_3d(Shape3.sphere(0.5), Vec3(0, 0, 0, 0), Quat.from_euler(0.3, 0.1, 0.7), MOTION_DYNAMIC, 3)
    var m3 = w.w3.mass[w.body(ball).slot]
    s.check(w.lower(ball) == DIM_OK, "lower a sphere")
    var i2 = w.body(ball).slot
    s.check(w.w2s[0].mass[i2] == m3, "the shadow keeps the 3D mass")
    s.almost(Float64(w.w2s[0].inertia[i2]), Float64(0.4 * m3 * 0.25), "sphere shadow inertia 2/5 m r^2", tol=1e-5)
    var bx = w.add_3d(Shape3.box(0.5, 0.3, 0.2), Vec3(5, 0, 0, 0), Quat.identity(), MOTION_DYNAMIC, 2)
    var mb = w.w3.mass[w.body(bx).slot]
    s.almost(Float64(mb), Float64(2.0 * 8.0 * 0.5 * 0.3 * 0.2), "box mass", tol=1e-6)
    s.check(w.lower(bx) == DIM_OK, "lower a box")
    s.almost(Float64(w.w2s[0].inertia[w.body(bx).slot]), Float64(mb * (0.25 + 0.09) / 3.0), "box shadow inertia m (hx^2 + hy^2) / 3", tol=1e-5)
    # turned 30 deg about x: Izz' = Iyy sin^2 + Izz cos^2
    var iyy = mb * (0.25 + 0.04) / 3.0
    var izz = mb * (0.25 + 0.09) / 3.0
    var got = inertia_about_z(Vec3(mb * (0.09 + 0.04) / 3.0, iyy, izz, 0), Quat.from_euler(PI / 6, 0, 0))
    s.almost(Float64(got), Float64(iyy * 0.25 + izz * 0.75), "inertia about the normal of a box turned 30 deg", tol=1e-5)

    # 3. round trip bit for bit
    var r = scene()
    var before = r.w3.hash()
    var total = r.hash()
    s.check(r.lower(EntityId(1)) == DIM_OK and r.lower(EntityId(2)) == DIM_OK, "lower the box and the sphere")
    s.check(r.dimension(EntityId(1)) == 2 and r.w3.hash() != before, "they left the 3D world")
    # raise in the reverse order so each gets its slot back
    s.check(r.raise_up(EntityId(2)) == DIM_OK and r.raise_up(EntityId(1)) == DIM_OK, "raise them")
    s.check(r.w3.hash() == before, "lower then raise restores the 3D hash")
    s.check(r.hash() == total, "and the whole world's hash")

    # 4. a lowered box on the 2D floor; row 13
    var f = scene()
    s.check(f.lower(EntityId(1)) == DIM_OK, "lower the box above the floor")
    var z0 = f.entities[1].z
    for _ in range(180):
        f.step(DT)
    var fb = f.body(EntityId(1)).slot
    var y = f.w2s[0].c[fb][1]
    s.check(y > 0.15 and y < 0.75, "the shadow rests on the floor, y = " + String(y))
    s.check(abs(f.w2s[0].v[fb][1]) < 0.05, "at rest")
    s.check(f.entities[1].z == z0, "the stored z did not change")
    var x = f.w2s[0].c[fb][0]
    s.check(f.raise_up(EntityId(1)) == DIM_OK, "raise it from the floor")
    var c3 = f.w3.c[f.body(EntityId(1)).slot]
    s.check(c3[0] == x and c3[1] == y and c3[2] == z0, "back in 3D at the stored z and the reached x, y")

    # 5. row 4: a 90 deg turn on the plane turns what was stored
    var t = MixedWorld(Vec3(0, 0, 0, 0))
    var q0 = Quat.from_euler(0.3, 0.5, 0.2)
    var te = t.add_3d(Shape3.box(0.5, 0.3, 0.2), Vec3(0, 0, 0.5, 0), q0, MOTION_DYNAMIC)
    t.w3.set_velocity(t.body(te), Vec3(0, 0, 0, 0), Vec3(1, 0, 0, 0))
    s.check(t.lower(te) == DIM_OK, "lower the spinning box")
    t.w2s[0].q[t.body(te).slot] = Rot2.from_angle(PI / 2)
    s.check(t.raise_up(te) == DIM_OK, "raise it after the turn")
    var tw = t.w3.w[t.body(te).slot]
    s.almost(Float64(tw[0]), Float64(0), "stored spin x after a 90 deg turn", tol=1e-5)
    s.almost(Float64(tw[1]), Float64(1), "stored spin y after a 90 deg turn", tol=1e-5)
    var want = Quat.from_axis_angle(Vec3(0, 0, 1, 0), PI / 2) * q0
    var gotq = t.w3.q[t.body(te).slot]
    var probe = Vec3(0.3, -0.7, 0.5, 0)
    var d = gotq.rotate(probe) - want.rotate(probe)
    s.check(sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) < 1e-5, "orientation = turn about the normal times the stored one")

    # 6. row 5: overlapping shadows refuse the lowering
    var o = MixedWorld(gravity())
    var front = o.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 0, 1, 0), Quat.identity(), MOTION_DYNAMIC)
    var back = o.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0.3, 0.2, -1, 0), Quat.identity(), MOTION_DYNAMIC)
    s.check(o.lower(front) == DIM_OK, "the first box lowers")
    var h3 = o.w3.hash()
    var h2 = o.w2s[0].hash()
    s.check(o.lower(back) == DIM_REFUSED_OVERLAP, "the second, behind it, is refused")
    s.check(o.w3.hash() == h3 and o.w2s[0].hash() == h2, "a refused lowering changes nothing")
    s.check(o.dimension(back) == 3 and o.refused == 1, "it stays 3D and the refusal is counted")

    # 7. row 6: an occupied place refuses the raising
    var p = MixedWorld(Vec3(0, 0, 0, 0))
    var pe = p.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 0, 0, 0), Quat.identity(), MOTION_DYNAMIC)
    s.check(p.lower(pe) == DIM_OK, "lower")
    var blocker = p.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0.2, 0.1, 0.3, 0), Quat.identity(), MOTION_DYNAMIC)
    var ph3 = p.w3.hash()
    var ph2 = p.w2s[0].hash()
    s.check(p.raise_up(pe) == DIM_REFUSED_OCCUPIED, "raising into the blocker is refused")
    s.check(p.w3.hash() == ph3 and p.w2s[0].hash() == ph2 and p.dimension(pe) == 2, "a refused raising changes nothing")
    p.w3.c[p.body(blocker).slot] = Vec3(5, 0, 0, 0)
    p.w3.step(DT)
    s.check(p.raise_up(pe) == DIM_OK and p.dimension(pe) == 3, "with the blocker moved away the raising succeeds")

    # 8. native 2D, same dimension, unknown id
    var n = MixedWorld(gravity())
    var flat = n.add_2d(Poly2.box(0.5, 0.5), Vec2(0, 0), Rot2.identity(), MOTION_DYNAMIC)
    var solid = n.add_3d(Shape3.sphere(0.5), Vec3(3, 0, 0, 0), Quat.identity(), MOTION_DYNAMIC)
    var nh = n.hash()
    s.check(n.raise_up(flat) == DIM_REFUSED_NATIVE_2D, "an entity made in 2D cannot be raised")
    s.check(n.lower(flat) == DIM_ALREADY and n.raise_up(solid) == DIM_ALREADY, "already in that dimension")
    s.check(n.lower(EntityId(99)) == DIM_REFUSED_INVALID, "unknown id")
    s.check(n.hash() == nh and n.refused == 2, "none of these changed the world; 2 refusals counted")

    # 9. determinism
    var ha: UInt64 = 0
    var hb: UInt64 = 0
    for rep in range(2):
        var g = scene()
        _ = g.lower(EntityId(1))
        for _ in range(60):
            g.step(DT)
        _ = g.raise_up(EntityId(1))
        _ = g.lower(EntityId(2))
        for _ in range(60):
            g.step(DT)
        if rep == 0:
            ha = g.hash()
        else:
            hb = g.hash()
    s.check(ha == hb, "the same calls give the same hash")
    s.finish()
