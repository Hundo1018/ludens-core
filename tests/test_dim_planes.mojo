# tier: integration
"""Several planes of any orientation, each with its own 2D world (ROADMAP
17.107 step 2; decided 2026-12-12: planes are independent, the default plane
is the one the camera looks at): `physics2d.dim_mixed.Plane3` and
`MixedWorld.add_plane`. dt = 1/60.

  1. Parallel layers: two boxes whose shadows overlap are lowered onto two
     parallel planes; on one plane the second would be refused. They do not
     touch: 30 ticks later neither has moved.
  2. Row 13: on a top-view plane (normal along gravity) a lowered sphere
     does not move in 600 ticks; on the side-view plane it falls as far as
     the same sphere in 3D (to 1e-4 after 30 ticks).
  3. Rule 6 on a tilted plane: lowering and at once raising a spinning,
     moving, tilted box and a sphere restores the 3D world's hash bit for
     bit.
  4. A tilted plane: a box whose axes are the plane's gives a rectangle of
     its two in-plane sizes; lowered, moved 30 ticks at constant velocity and
     raised, its height along the normal and its normal velocity are kept
     (1e-5) and it moved by velocity x time in the plane (1e-4).
  5. A 3D sphere crossing a tilted plane hits a 2D box on it: the box moves,
     the 3D momentum of the pair is kept (1e-3), the sphere gains no
     velocity along the plane's normal (1e-5).
  6. The default plane: `Plane3.from_view` builds the plane a camera looks
     at (u = right, v = up, normal toward the camera); after
     `set_default_plane`, `lower` and `request_lower` without a plane use
     it. A plane index that does not exist is refused.
  7. Randomised (fixed seed), 300 worlds with a random plane, shape, pose
     and velocity: lower then raise at once restores the hash every time;
     lower, 5 ticks, raise: everything finite, the height along the normal
     and the normal velocity kept, the mass unchanged.
"""

from std.math import isfinite, sqrt
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3, dot
from geometry.quat import Quat
from physics2d.shape2d import Poly2, Rot2
from physics2d.dim_world import Shape3
from physics2d.motion import Motion
from physics2d.dim_mixed import EntityId, MixedWorld, Plane3, DimChange

comptime DT: Real = 1.0 / 60.0


struct Rng(Copyable, ImplicitlyCopyable, Movable):
    var s: UInt64

    def __init__(out self, seed: UInt64):
        self.s = seed

    def next(mut self) -> UInt64:
        self.s = self.s * 6364136223846793005 + 1442695040888963407
        return self.s >> 33

    def span(mut self, lo: Real, hi: Real) -> Real:
        return lo + (hi - lo) * Real(Int(self.next() % 10000)) / Real(10000)


def tilted() -> Plane3:
    return Plane3.make(Vec3(1, 2, 3, 0), Quat.from_euler(0.4, -0.7, 0.2))


def main() raises:
    var s = Suite("dim_planes")

    # 1. parallel layers
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    var layer = w.add_plane(Plane3.xy(5))
    s.check(layer == 1 and w.plane_count() == 2, "a second plane, index 1")
    var a = w.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 0, 1, 0), Quat.identity(), Motion.dynamic)
    var b = w.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0.2, 0, 6, 0), Quat.identity(), Motion.dynamic)
    s.check(w.lower(a, 0) == DimChange.ok, "the first box onto plane 0")
    s.check(w.lower(b, 0) == DimChange.refused_overlap, "the second onto the same plane is refused")
    s.check(w.lower(b, 1) == DimChange.ok, "onto the parallel plane it is lowered")
    s.check(w.plane_of(a) == 0 and w.plane_of(b) == 1, "each knows its plane")
    for _ in range(30):
        w.step(DT)
    var ca = w.w2s[0].c[w.body(a).slot]
    var cb = w.w2s[1].c[w.body(b).slot]
    s.check(ca[0] == 0 and ca[1] == 0 and cb[0] == Real(0.2) and cb[1] == 0, "overlapping shadows on different planes do not touch")
    s.check(w.cross_contact_count() == 0, "and no 3D-2D contact exists")

    # 2. row 13
    var g = MixedWorld(Vec3(0, -10, 0, 0))
    var top = g.add_plane(Plane3.xz(2))
    var on_top = g.add_3d(Shape3.sphere(0.3), Vec3(3, 2.1, 4, 0), Quat.identity(), Motion.dynamic)
    var on_side = g.add_3d(Shape3.sphere(0.3), Vec3(-3, 8, 1, 0), Quat.identity(), Motion.dynamic)
    var free = g.add_3d(Shape3.sphere(0.3), Vec3(6, 8, 9, 0), Quat.identity(), Motion.dynamic)
    s.check(g.lower(on_top, top) == DimChange.ok and g.lower(on_side, 0) == DimChange.ok, "one sphere on the top view, one on the side view")
    var t0 = g.w2s[top].c[g.body(on_top).slot]
    s.check(t0[0] == 3 and t0[1] == -4, "top-view coordinates are (x, -z)")
    for _ in range(30):
        g.step(DT)
    var fall2 = g.w2s[0].c[g.body(on_side).slot][1]
    var fall3 = g.w3.c[g.body(free).slot][1]
    s.almost(Float64(fall2), Float64(fall3), "side view: falls as far as the 3D sphere in 30 ticks", tol=1e-4)
    for _ in range(570):
        g.step(DT)
    var t1 = g.w2s[top].c[g.body(on_top).slot]
    s.check(t1[0] == t0[0] and t1[1] == t0[1], "top view: gravity has no in-plane part, 600 ticks without moving")
    s.check(g.raise_up(on_top) == DimChange.ok, "raise it from the top view")
    var c_top = g.w3.c[g.body(on_top).slot]
    s.check(c_top[0] == 3 and c_top[1] == Real(2.1) and c_top[2] == 4, "back at its 3D place bit for bit")

    # 3. rule 6 on a tilted plane
    var r = MixedWorld(Vec3(0, -10, 0, 0))
    var tp = r.add_plane(tilted())
    var rb = r.add_3d(Shape3.box(0.5, 0.3, 0.2), Vec3(-2, 3, 1.5, 0), Quat.from_euler(0.3, 0.5, 0.2), Motion.dynamic, 2)
    r.w3.set_velocity(r.body(rb), Vec3(1, 0.5, -0.7, 0), Vec3(0.4, -0.3, 0.9, 0))
    var rs = r.add_3d(Shape3.sphere(0.4), Vec3(2, 4, -0.8, 0), Quat.identity(), Motion.dynamic)
    r.w3.set_velocity(r.body(rs), Vec3(-0.2, 0, 0.3, 0), Vec3(0.1, 0.2, 0.3, 0))
    var before = r.w3.hash()
    s.check(r.lower(rb, tp) == DimChange.ok and r.lower(rs, tp) == DimChange.ok, "lower both onto the tilted plane")
    s.check(r.w3.hash() != before, "they left the 3D world")
    s.check(r.raise_up(rs) == DimChange.ok and r.raise_up(rb) == DimChange.ok, "raise them")
    s.check(r.w3.hash() == before, "tilted plane: lower then raise restores the 3D hash")

    # 4. shapes and motion on a tilted plane
    var pl = tilted()
    var m = MixedWorld(Vec3(0, 0, 0, 0))
    var mp = m.add_plane(pl)
    var start = pl.from_plane(0.5, -1, 0.7)
    var mb = m.add_3d(Shape3.box(0.5, 0.3, 0.2), start, pl.q, Motion.dynamic)
    m.w3.set_velocity(m.body(mb), pl.dir_from_plane(1.2, -0.4, 0.9), Vec3(0, 0, 0, 0))
    s.check(m.lower(mb, mp) == DimChange.ok, "lower a box aligned with the plane")
    var ms = m.body(mb).slot
    var bb = m.w2s[mp].shape[ms].bounds()
    s.almost(Float64(bb[1][0] - bb[0][0]), Float64(1.0), "shadow width = the box's size along u", tol=1e-5)
    s.almost(Float64(bb[1][1] - bb[0][1]), Float64(0.6), "shadow height = the box's size along v", tol=1e-5)
    for _ in range(30):
        m.step(DT)
    s.check(m.raise_up(mb) == DimChange.ok, "raise it after 30 ticks")
    var pc = pl.to_plane(m.w3.c[m.body(mb).slot])
    var pv = pl.dir_to_plane(m.w3.v[m.body(mb).slot])
    s.almost(Float64(pc[2]), Float64(0.7), "height along the normal kept", tol=1e-5)
    s.almost(Float64(pv[2]), Float64(0.9), "normal velocity kept", tol=1e-5)
    s.almost(Float64(pc[0]), Float64(0.5 + 1.2 * 0.5), "moved by velocity x time along u", tol=1e-4)
    s.almost(Float64(pc[1]), Float64(-1.0 - 0.4 * 0.5), "moved by velocity x time along v", tol=1e-4)

    # 5. a 3D sphere crossing the tilted plane hits a 2D box on it
    var h = MixedWorld(Vec3(0, 0, 0, 0))
    var hp = h.add_plane(pl)
    var hb = h.add_2d(Poly2.box(0.5, 0.5), Vec2(0, 0), Rot2.identity(), Motion.dynamic, 1, hp)
    var hs = h.add_3d(Shape3.sphere(0.5), pl.from_plane(-2, 0.1, 0.2), Quat.identity(), Motion.dynamic)
    h.w3.set_velocity(h.body(hs), pl.u * Real(3), Vec3(0, 0, 0, 0))
    var m3 = h.w3.mass[h.body(hs).slot]
    var m2 = h.w2s[hp].mass[h.body(hb).slot]
    var p0 = h.w3.v[h.body(hs).slot] * m3
    var touched = False
    for _ in range(120):
        h.step(DT)
        if h.cross_contact_count() > 0:
            touched = True
    var v2 = h.w2s[hp].v[h.body(hb).slot]
    var v3 = h.w3.v[h.body(hs).slot]
    var p1 = v3 * m3 + pl.dir_from_plane(v2[0], v2[1], 0) * m2
    var dp = p1 - p0
    s.check(touched and v2[0] > 0.5, "the sphere hit the 2D box and the box moves")
    s.check(sqrt(dot(dp, dp)) < 1e-3 * sqrt(dot(p0, p0)), "3D momentum of the pair kept")
    s.check(abs(dot(v3, pl.n)) < 1e-5, "no velocity along the plane's normal")

    # 6. the default plane is the one the camera looks at
    var cam_target = Vec3(4, 1, -2, 0)
    var view = Plane3.from_view(cam_target, Vec3(0, 0, -1, 0), Vec3(0, 1, 0, 0))
    s.check(view.n[0] == 1 and view.n[1] == 0 and view.n[2] == 0, "normal = right x up, toward the camera")
    var vc = view.to_plane(Vec3(4.5, 3, -7, 0))
    s.check(vc[0] == 5 and vc[1] == 2 and vc[2] == 0.5, "plane coordinates: right, up, toward the camera")
    var d = MixedWorld(Vec3(0, -10, 0, 0))
    s.check(d.default_plane() == 0, "the default plane starts as plane 0 (z = 0)")
    var vp = d.add_plane(view)
    s.check(d.set_default_plane(vp) and d.default_plane() == vp, "set the camera's plane as the default")
    s.check(not d.set_default_plane(9) and d.default_plane() == vp, "an unknown plane is not accepted as default")
    var d1 = d.add_3d(Shape3.sphere(0.3), Vec3(7, 3, -7, 0), Quat.identity(), Motion.dynamic)
    var d2 = d.add_3d(Shape3.sphere(0.3), Vec3(7, 6, -9, 0), Quat.identity(), Motion.dynamic)
    s.check(d.lower(d1) == DimChange.ok and d.plane_of(d1) == vp, "lower without a plane uses the default")
    d.request_lower(d2)
    d.step(DT)
    s.check(d.plane_of(d2) == vp, "request_lower without a plane uses the default")
    var d3 = d.add_3d(Shape3.sphere(0.3), Vec3(0, 20, 0, 0), Quat.identity(), Motion.dynamic)
    s.check(d.lower(d3, 9) == DimChange.refused_invalid and d.dimension(d3) == 3, "a plane that does not exist is refused")

    # 7. randomised
    var rng = Rng(20261212)
    var bad_restore = 0
    var bad_finite = 0
    var bad_height = 0
    var bad_mass = 0
    var refused = 0
    for _ in range(300):
        var x = MixedWorld(Vec3(0, 0, 0, 0))
        var xpl = Plane3.make(
            Vec3(rng.span(-5, 5), rng.span(-5, 5), rng.span(-5, 5), 0),
            Quat.from_euler(rng.span(-3, 3), rng.span(-1.5, 1.5), rng.span(-3, 3)),
        )
        var xp = x.add_plane(xpl)
        var shape = Shape3.sphere(rng.span(0.05, 1.5))
        if rng.next() % 2 == 0:
            shape = Shape3.box(rng.span(0.001, 1.5), rng.span(0.05, 1.5), rng.span(0.05, 1.5))
        var e = x.add_3d(
            shape,
            Vec3(rng.span(-20, 20), rng.span(-20, 20), rng.span(-20, 20), 0),
            Quat.from_euler(rng.span(-3, 3), rng.span(-1.5, 1.5), rng.span(-3, 3)),
            Motion.dynamic,
            rng.span(0.1, 10),
        )
        x.w3.set_velocity(
            x.body(e),
            Vec3(rng.span(-60, 60), rng.span(-60, 60), rng.span(-60, 60), 0),
            Vec3(rng.span(-10, 10), rng.span(-10, 10), rng.span(-10, 10), 0),
        )
        var h0 = x.w3.hash()
        var mass0 = x.w3.mass[x.body(e).slot]
        var pc0 = xpl.to_plane(x.w3.c[x.body(e).slot])
        var pv0 = xpl.dir_to_plane(x.w3.v[x.body(e).slot])
        if x.lower(e, xp) != DimChange.ok:
            refused += 1
            continue
        _ = x.raise_up(e)
        if x.w3.hash() != h0:
            bad_restore += 1
        _ = x.lower(e, xp)
        for _ in range(5):
            x.step(DT)
        _ = x.raise_up(e)
        var i = x.body(e).slot
        var c = x.w3.c[i]
        var v = x.w3.v[i]
        var q = x.w3.q[i]
        if not (isfinite(c[0]) and isfinite(c[1]) and isfinite(c[2]) and isfinite(v[0]) and isfinite(v[1]) and isfinite(v[2]) and isfinite(q.w)):
            bad_finite += 1
        var pc1 = xpl.to_plane(c)
        var pv1 = xpl.dir_to_plane(v)
        if abs(pc1[2] - pc0[2]) > 1e-4 * (1 + abs(pc0[2])) or abs(pv1[2] - pv0[2]) > 1e-4 * (1 + abs(pv0[2])):
            bad_height += 1
        if x.w3.mass[i] != mass0:
            bad_mass += 1
    s.check(refused == 0, "300 random lowerings onto an empty plane: none refused")
    s.check(bad_restore == 0, "lower then raise restored the hash in all 300, failures: " + String(bad_restore))
    s.check(bad_finite == 0, "nothing NaN or infinite after 5 ticks in 2D, failures: " + String(bad_finite))
    s.check(bad_height == 0, "height and normal velocity kept in all 300, failures: " + String(bad_height))
    s.check(bad_mass == 0, "mass unchanged in all 300")
    s.finish()
