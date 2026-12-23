# tier: integration
"""Moving, turning and removing a plane of 2D entities (ROADMAP 17.107 step
2): `MixedWorld.move_plane` and `MixedWorld.remove_plane`. The entities stay
where they are in the world and are projected onto the plane's new place:
an entity lowered from 3D gets the shadow of its 3D shape on the new plane,
an entity made in 2D keeps its shape and angle and its centre is projected.
A move after which two entities would overlap is refused and nothing
changes. dt = 1/60, gravity (0, -10, 0).

  1. The plane's origin slides in the plane (a camera that pans): no entity
     moves in the world (under 1e-5), the 3D world's hash is unchanged, and
     600 pans of 0.1 m while three bodies fall and rest give world positions
     within 1 mm of the run without pans.
  2. The plane moves 1 m along its normal: plane coordinates are unchanged,
     an entity made in 2D is 1 m further along the normal in the world, and
     an entity lowered from 3D is raised to the place it came from (under
     1e-5): what moved is the plane, not the entity.
  3. A quarter turn about the plane's v axis (the turn of a game that
     rotates its 2D view): a box 0.4 x 0.6 x 2.0 lowered from 3D has a shadow
     0.4 wide before and 2.0 wide after, and is raised with the pose it had;
     two entities made in 2D side by side along u end up one behind the
     other, so that turn is refused: the plane, both worlds' hashes and
     every entity are unchanged and the refusal is counted.
  4. A 3D body crosses the plane's new place where a 2D entity would land:
     refused. A static 2D floor on a static 3D floor is not an overlap.
  5. 300 entities (200 lowered from 3D, 100 made in 2D), the plane turned
     by 0.5 deg about v every 10 ticks for 240 ticks while the world steps:
     every move is accepted or refused with nothing changed, nothing is NaN,
     no body is more than 0.1 under the floor, and two runs end with the
     same hash.
  6. Bad input: a plane index that does not exist, a plane with NaN in it:
     refused, nothing changes.
  7. `remove_plane`: the entities lowered from 3D are raised (to the places
     they came from when they did not move); a plane with an entity made in
     2D on it, the default plane and a plane removed before are refused;
     after the removal `lower` onto it and `add_2d` on it are refused; if
     one entity's place in 3D is taken the removal is refused and all
     entities stay 2D.
"""

from std.math import isfinite, nan
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3, dot
from geometry.quat import Quat
from diag.counters import DIM_REQUEST_REFUSED
from physics2d.shape2d import Poly2, Rot2
from physics2d.dim_world import Shape3, shape_bounds
from physics2d.motion import Motion
from physics2d.dim_mixed import EntityId, MixedWorld, Plane3, DimChange

comptime DT: Real = 1.0 / 60.0
comptime HALF_PI: Real = 1.5707963267948966


struct Rng(Movable):
    var s: UInt64

    def __init__(out self, seed: UInt64):
        self.s = seed

    def next(mut self) -> UInt64:
        self.s = self.s * 6364136223846793005 + 1442695040888963407
        return self.s >> 33

    def span(mut self, lo: Real, hi: Real) -> Real:
        return lo + (hi - lo) * Real(Int(self.next() % 10000)) / Real(10000)


def world_pos(w: MixedWorld, e: EntityId) -> Vec3:
    """Where the entity's centre is in the world, 2D or 3D."""
    var b = w.body(e).slot
    if w.dimension(e) == 3:
        return w.w3.c[b]
    var pk = w.plane_of(e)
    var c = w.w2s[pk].c[b]
    return w.planes[pk].from_plane(c[0], c[1], 0)


def dist(a: Vec3, b: Vec3) -> Real:
    var d = a - b
    return abs(d[0]) + abs(d[1]) + abs(d[2])


def falling(pans: Bool) raises -> List[Vec3]:
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    _ = w.add_2d(Poly2.box(200, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static)
    var ids = List[EntityId]()
    ids.append(w.add_2d(Poly2.box(0.3, 0.3), Vec2(0, 2), Rot2.identity(), Motion.dynamic))
    ids.append(w.add_2d(Poly2.circle(Vec2(0, 0), 0.3), Vec2(2, 3), Rot2.identity(), Motion.dynamic))
    var low = w.add_3d(Shape3.box(0.3, 0.2, 0.4), Vec3(4, 2.5, 1.5, 0), Quat.identity(), Motion.dynamic)
    _ = w.lower(low)
    ids.append(low)
    for k in range(600):
        if pans:
            var pl = w.planes[0]
            var dy: Real = 0.05 if k % 2 == 0 else -0.05
            _ = w.move_plane(0, Plane3.make(pl.origin + Vec3(0.1, dy, 0, 0), Quat.identity()))
        w.step(DT)
    var out = List[Vec3]()
    for k in range(3):
        out.append(world_pos(w, ids[k]))
    return out^


def crowd_turn() raises -> UInt64:
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    var rng = Rng(4242)
    _ = w.add_3d(Shape3.box(60, 0.5, 60), Vec3(0, -0.5, 0, 0), Quat.identity(), Motion.static)
    var ids = List[EntityId]()
    for k in range(200):
        var shape = Shape3.sphere(rng.span(0.1, 0.3))
        if k % 2 == 0:
            shape = Shape3.box(rng.span(0.1, 0.3), rng.span(0.1, 0.3), rng.span(0.1, 0.3))
        var e = w.add_3d(shape, Vec3(Real(k % 40) * Real(1.2) - Real(24), Real(0.5) + Real(k // 40) * Real(1.1), rng.span(-3, 3), 0), Quat.from_euler(rng.span(-3, 3), rng.span(-1, 1), rng.span(-3, 3)), Motion.dynamic, rng.span(0.5, 4))
        _ = w.lower(e)
        ids.append(e)
    for k in range(100):
        ids.append(w.add_2d(Poly2.box(rng.span(0.1, 0.3), rng.span(0.1, 0.3)), Vec2(Real(k % 40) * Real(1.2) - Real(23.4), Real(6.5) + Real(k // 40) * Real(1.1)), Rot2.from_angle(rng.span(-3, 3)), Motion.dynamic, rng.span(0.5, 4)))
    var angle: Real = 0
    var ok = True
    var lowest: Real = 10
    for t in range(240):
        if t % 10 == 5:
            var before2 = w.w2s[0].hash()
            var before3 = w.w3.hash()
            var r = w.move_plane(0, Plane3.make(Vec3(0, 0, 0, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), angle + Real(0.0087))))
            if r == DimChange.ok:
                angle += Real(0.0087)
            elif w.w2s[0].hash() != before2 or w.w3.hash() != before3:
                ok = False
        w.step(DT)
        for k in range(len(ids)):
            var p = world_pos(w, ids[k])
            if not (isfinite(p[0]) and isfinite(p[1]) and isfinite(p[2])):
                ok = False
            lowest = min(lowest, p[1])
    if not ok or lowest < -0.1:
        return 0
    return w.hash() | 1


def main() raises:
    var s = Suite("dim_plane_move")

    # 1. the origin slides in the plane
    var a = MixedWorld(Vec3(0, -10, 0, 0))
    var a_native = a.add_2d(Poly2.box(0.3, 0.2), Vec2(1, 2), Rot2.from_angle(0.4), Motion.dynamic)
    var a_low = a.add_3d(Shape3.box(0.3, 0.2, 0.4), Vec3(-2, 1, 1.5, 0), Quat.from_euler(0.2, 0.3, 0.1), Motion.dynamic)
    _ = a.add_3d(Shape3.sphere(0.5), Vec3(8, 1, 0.2, 0), Quat.identity(), Motion.dynamic)
    s.check(a.lower(a_low) == DimChange.ok, "slide: the 3D box is lowered")
    var pn = world_pos(a, a_native)
    var pl = world_pos(a, a_low)
    var h3 = a.w3.hash()
    s.check(a.move_plane(0, Plane3.make(Vec3(37.5, -12.25, 0, 0), Quat.identity())) == DimChange.ok, "slide: accepted")
    s.check(dist(world_pos(a, a_native), pn) < 1e-5 and dist(world_pos(a, a_low), pl) < 1e-5, "slide: no entity moved in the world")
    s.check(a.w3.hash() == h3, "slide: the 3D world is untouched")
    s.check(abs(a.w2s[0].c[a.body(a_native).slot][0] - (1 - 37.5)) < 1e-4, "slide: plane coordinates follow the new origin")
    var with_pans = falling(True)
    var without = falling(False)
    var worst: Real = 0
    for k in range(3):
        worst = max(worst, dist(with_pans[k], without[k]))
    s.check(worst < 0.001, "600 pans while bodies fall and rest: within 1 mm of the run without pans, worst " + String(worst))

    # 2. along the normal
    var b = MixedWorld(Vec3(0, 0, 0, 0))
    var b_native = b.add_2d(Poly2.box(0.3, 0.2), Vec2(1, 2), Rot2.identity(), Motion.dynamic)
    var b_low = b.add_3d(Shape3.box(0.3, 0.2, 0.4), Vec3(-2, 1, 1.5, 0), Quat.from_euler(0.2, 0.3, 0.1), Motion.dynamic)
    var q_before = b.w3.q[b.body(b_low).slot]
    _ = b.lower(b_low)
    var bc_native = b.w2s[0].c[b.body(b_native).slot]
    var bc_low = b.w2s[0].c[b.body(b_low).slot]
    s.check(b.move_plane(0, Plane3.xy(1)) == DimChange.ok, "normal: accepted")
    var d_native = b.w2s[0].c[b.body(b_native).slot] - bc_native
    var d_low = b.w2s[0].c[b.body(b_low).slot] - bc_low
    s.check(abs(d_native[0]) + abs(d_native[1]) + abs(d_low[0]) + abs(d_low[1]) < 1e-5, "normal: plane coordinates unchanged")
    s.check(abs(world_pos(b, b_native)[2] - 1) < 1e-6, "normal: the entity made in 2D is on the plane's new place")
    s.check(b.raise_up(b_low) == DimChange.ok, "normal: the lowered box is raised")
    var back = b.w3.c[b.body(b_low).slot]
    s.check(dist(back, Vec3(-2, 1, 1.5, 0)) < 1e-5, "normal: it is raised to where it came from, off by " + String(dist(back, Vec3(-2, 1, 1.5, 0))))
    var qb = b.w3.q[b.body(b_low).slot]
    s.check(abs(abs(qb.x * q_before.x + qb.y * q_before.y + qb.z * q_before.z + qb.w * q_before.w) - 1) < 1e-5, "normal: with the orientation it had")

    # 3. a quarter turn about v
    var quarter = Plane3.make(Vec3(0, 0, 0, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), HALF_PI))
    var c = MixedWorld(Vec3(0, 0, 0, 0))
    var c_low = c.add_3d(Shape3.box(0.2, 0.3, 1.0), Vec3(0.5, 1, -0.25, 0), Quat.identity(), Motion.dynamic)
    _ = c.lower(c_low)
    var w_before = shape_bounds[2](c.w2s[0].world_shape[c.body(c_low).slot])
    s.check(c.move_plane(0, quarter) == DimChange.ok, "quarter turn: accepted for one entity")
    var w_after = shape_bounds[2](c.w2s[0].world_shape[c.body(c_low).slot])
    s.check(abs((w_before[1][0] - w_before[0][0]) - 0.4) < 1e-4 and abs((w_after[1][0] - w_after[0][0]) - 2.0) < 1e-4, "quarter turn: the shadow is 0.4 wide before and 2.0 wide after")
    s.check(abs((w_after[1][1] - w_after[0][1]) - 0.6) < 1e-4, "quarter turn: and 0.6 high")
    s.check(c.raise_up(c_low) == DimChange.ok and dist(c.w3.c[c.body(c_low).slot], Vec3(0.5, 1, -0.25, 0)) < 1e-5, "quarter turn: raised to where it came from")
    var d = MixedWorld(Vec3(0, 0, 0, 0))
    var d1 = d.add_2d(Poly2.box(0.3, 0.3), Vec2(0, 1), Rot2.identity(), Motion.dynamic)
    var d2 = d.add_2d(Poly2.box(0.3, 0.3), Vec2(3, 1), Rot2.identity(), Motion.dynamic)
    var d_hash2 = d.w2s[0].hash()
    var d_hash3 = d.w3.hash()
    s.check(d.move_plane(0, quarter) == DimChange.refused_overlap, "quarter turn: two entities that end one behind the other are refused")
    s.check(d.w2s[0].hash() == d_hash2 and d.w3.hash() == d_hash3 and d.planes[0].n[2] == 1, "refused turn: plane and both worlds unchanged")
    s.check(d.refused == 1 and d.w3.counters.get(DIM_REQUEST_REFUSED) == 1, "refused turn: counted")
    s.check(abs(d.w2s[0].c[d.body(d2).slot][0] - 3) < 1e-6 and abs(d.w2s[0].c[d.body(d1).slot][0]) < 1e-6, "refused turn: the entities are where they were")

    # 4. a 3D body where a 2D entity would land; floors
    var f = MixedWorld(Vec3(0, -10, 0, 0))
    _ = f.add_2d(Poly2.box(20, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static)
    _ = f.add_3d(Shape3.box(20, 0.5, 20), Vec3(0, -0.5, 0, 0), Quat.identity(), Motion.static)
    _ = f.add_2d(Poly2.box(0.3, 0.3), Vec2(2, 0.3), Rot2.identity(), Motion.dynamic)
    _ = f.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(2, 0.5, 5, 0), Quat.identity(), Motion.dynamic)
    s.check(f.move_plane(0, Plane3.xy(2)) == DimChange.ok, "floors: a static 2D floor on a static 3D floor is not an overlap")
    s.check(f.move_plane(0, Plane3.xy(5)) == DimChange.refused_overlap, "a 3D box crosses the new place where the 2D box would be: refused")
    s.check(f.planes[0].origin[2] == 2, "refused: the plane stays at z = 2")

    # 5. a crowd on a turning plane
    var h1 = crowd_turn()
    var h2 = crowd_turn()
    s.check(h1 != 0, "crowd: every move accepted or refused cleanly, nothing NaN, nothing under the floor")
    s.check(h1 == h2, "crowd: two runs end with the same hash")

    # 6. bad input
    var g = MixedWorld(Vec3(0, -10, 0, 0))
    _ = g.add_2d(Poly2.box(0.3, 0.3), Vec2(0, 1), Rot2.identity(), Motion.dynamic)
    var g_hash = g.w2s[0].hash()
    s.check(g.move_plane(7, Plane3.xy(1)) == DimChange.refused_invalid and g.move_plane(-1, Plane3.xy(1)) == DimChange.refused_invalid, "a plane that does not exist is refused")
    s.check(g.move_plane(0, Plane3.xy(nan[DType.float32]())) == DimChange.refused_invalid, "a plane with NaN is refused")
    s.check(g.w2s[0].hash() == g_hash and g.planes[0].origin[2] == 0, "bad input changes nothing")

    # 7. remove_plane
    var r = MixedWorld(Vec3(0, 0, 0, 0))
    var side = r.add_plane(Plane3.xz(0))
    var solo = r.add_plane(Plane3.xy(-4))
    var busy = r.add_plane(Plane3.xy(9))
    var r1 = r.add_3d(Shape3.box(0.3, 0.2, 0.4), Vec3(1, 2, 3, 0), Quat.from_euler(0.2, 0.3, 0.1), Motion.dynamic)
    var r2 = r.add_3d(Shape3.sphere(0.3), Vec3(-3, 1, -2, 0), Quat.identity(), Motion.dynamic)
    s.check(r.lower(r1, side) == DimChange.ok and r.lower(r2, side) == DimChange.ok, "remove: two entities lowered onto the plane")
    _ = r.add_2d(Poly2.box(0.3, 0.3), Vec2(0, 0), Rot2.identity(), Motion.dynamic, 1, busy)
    s.check(r.remove_plane(busy) == DimChange.refused_in_use, "remove: a plane with an entity made in 2D is refused")
    s.check(r.remove_plane(0) == DimChange.refused_in_use, "remove: the default plane is refused")
    s.check(r.remove_plane(42) == DimChange.refused_invalid, "remove: a plane that does not exist is refused")
    s.check(r.remove_plane(side) == DimChange.ok, "remove: accepted")
    s.check(r.dimension(r1) == 3 and r.dimension(r2) == 3, "remove: its entities are 3D again")
    s.check(dist(r.w3.c[r.body(r1).slot], Vec3(1, 2, 3, 0)) < 1e-5 and dist(r.w3.c[r.body(r2).slot], Vec3(-3, 1, -2, 0)) < 1e-5, "remove: where they came from")
    s.check(r.remove_plane(side) == DimChange.refused_invalid, "remove: a removed plane is refused")
    s.check(r.lower(r1, side) == DimChange.refused_invalid and r.dimension(r1) == 3, "remove: lower onto a removed plane is refused")
    s.check(r.move_plane(side, Plane3.xy(3)) == DimChange.refused_invalid, "remove: moving a removed plane is refused")
    s.check(not r.set_default_plane(side), "remove: a removed plane cannot become the default")
    var threw = False
    try:
        _ = r.add_2d(Poly2.box(0.3, 0.3), Vec2(0, 0), Rot2.identity(), Motion.dynamic, 1, side)
    except:
        threw = True
    s.check(threw, "remove: add_2d on a removed plane is an error")
    # one place in 3D is taken: all stay 2D
    s.check(r.lower(r1, solo) == DimChange.ok and r.lower(r2, solo) == DimChange.ok, "remove: lowered onto another plane")
    _ = r.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(-3, 1, -2, 0), Quat.identity(), Motion.static)
    s.check(r.remove_plane(solo) == DimChange.refused_occupied, "remove: refused when one entity's place in 3D is taken")
    s.check(r.dimension(r1) == 2 and r.dimension(r2) == 2 and r.plane_of(r1) == solo, "remove refused: every entity stays 2D on that plane")
    for _ in range(30):
        r.step(DT)
    s.check(isfinite(world_pos(r, r1)[0]) and isfinite(world_pos(r, r2)[0]), "remove: the world still steps")
    s.finish()
