# tier: integration
"""Queued dimension changes and degenerate shadows (ROADMAP 17.107 step 2,
rows 9 and 10 of the case table in `docs/design/17.107-dimension-param.md`):
`physics2d.dim_mixed.MixedWorld.request_lower` / `request_raise`.
dt = 1/60.

  1. A request does nothing until the next `step` starts; then it is
     applied before the tick, and the result is that of calling `lower`
     just before `step`. A pending request is part of `hash()`.
  2. A queued request that cannot be done is refused at the tick start:
     the result code is kept, the refusal counted, the entity unchanged.
     Requests are applied in the order they were made: of two boxes whose
     shadows overlap, the first one asked is lowered.
  3. A queued raise brings a lowered entity back at the tick start.
  4. Row 9: a sleeping tower of 10 boxes; lowering the bottom one wakes
     the 9 others in the same tick.
  5. Row 9: a sphere at 60 m/s lowered at the tick start does not pass a
     2D wall 0.2 m thick.
  6. Row 10: a plate 1 mm thick with its side toward the plane has a
     capsule of radius `LINEAR_SLOP` as its shadow; lowered, its inverse
     mass and inverse inertia are finite and positive, it comes to rest on
     the 2D floor without passing it, and nothing is NaN.
"""

from std.math import isfinite
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3
from geometry.quat import Quat
from physics2d.shape2d import Poly2, Rot2
from physics2d.collide2d import LINEAR_SLOP
from physics2d.dim_world import Shape3, MOTION_DYNAMIC, MOTION_STATIC
from physics2d.dim_mixed import (
    EntityId,
    MixedWorld,
    shadow_of,
    DIM_OK,
    DIM_REFUSED_OVERLAP,
)

comptime DT: Real = 1.0 / 60.0


def one_box() raises -> MixedWorld:
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    _ = w.add_2d(Poly2.box(20, 0.5), Vec2(0, -0.5), Rot2.identity(), MOTION_STATIC)
    var a = w.add_3d(Shape3.box(0.5, 0.3, 0.2), Vec3(0, 2, 1.5, 0), Quat.from_euler(0.3, 0.5, 0.2), MOTION_DYNAMIC)
    w.w3.set_velocity(w.body(a), Vec3(1, 0.5, -0.7, 0), Vec3(0.4, -0.3, 0.9, 0))
    return w^


def main() raises:
    var s = Suite("dim_request")

    # 1. queued, applied at the tick start
    var a = one_box()
    var b = one_box()
    var e = EntityId(1)
    var h3 = a.w3.hash()
    var h0 = a.hash()
    a.request_lower(e)
    s.check(a.dimension(e) == 3 and a.w3.hash() == h3, "a request changes nothing by itself")
    s.check(a.pending_count() == 1 and a.hash() != h0, "it is pending and part of the hash")
    a.step(DT)
    s.check(a.dimension(e) == 2 and a.pending_count() == 0, "applied when the next tick starts")
    s.check(a.last_result(e) == DIM_OK, "its result code is kept")
    s.check(b.lower(e) == DIM_OK, "the same change made by hand before the step")
    b.step(DT)
    s.check(a.hash() == b.hash(), "queued = lowered just before the step")

    # 2. refused at the tick start; order of requests
    var o = MixedWorld(Vec3(0, 0, 0, 0))
    var front = o.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 0, 1, 0), Quat.identity(), MOTION_DYNAMIC)
    var back = o.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0.2, 0, 3, 0), Quat.identity(), MOTION_DYNAMIC)
    o.request_lower(back)
    o.request_lower(front)
    o.step(DT)
    s.check(o.dimension(back) == 2 and o.last_result(back) == DIM_OK, "the first one asked is lowered")
    s.check(o.dimension(front) == 3 and o.last_result(front) == DIM_REFUSED_OVERLAP, "the second is refused")
    s.check(o.refused == 1 and o.pending_count() == 0, "the refusal is counted and not retried")

    # 3. queued raise
    a.request_raise(e)
    s.check(a.dimension(e) == 2, "still 2D until the tick starts")
    a.step(DT)
    s.check(a.dimension(e) == 3 and a.last_result(e) == DIM_OK, "raised at the tick start")

    # 4. row 9: a sleeping tower
    var t = MixedWorld(Vec3(0, -10, 0, 0))
    _ = t.add_3d(Shape3.box(5, 0.5, 5), Vec3(0, -0.5, 3, 0), Quat.identity(), MOTION_STATIC)
    for k in range(10):
        _ = t.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0, Real(0.5) + Real(k), 3, 0), Quat.identity(), MOTION_DYNAMIC)
    var asleep = False
    for _ in range(900):
        t.step(DT)
        asleep = True
        for k in range(1, 11):
            if t.w3.awake[k]:
                asleep = False
        if asleep:
            break
    s.check(asleep, "the tower of 10 fell asleep")
    t.request_lower(EntityId(1))
    t.step(DT)
    s.check(t.dimension(EntityId(1)) == 2, "the bottom box was lowered")
    var woke = 0
    for k in range(2, 11):
        if t.w3.awake[t.body(EntityId(k)).slot]:
            woke += 1
    s.check(woke == 9, "the 9 other boxes woke in that tick, got " + String(woke))
    s.check(t.w2s[0].awake[t.body(EntityId(1)).slot], "the lowered box is awake")

    # 5. row 9: 60 m/s against a 0.2 m wall
    var f = MixedWorld(Vec3(0, 0, 0, 0))
    _ = f.add_2d(Poly2.box(0.1, 2), Vec2(0, 0), Rot2.identity(), MOTION_STATIC)
    var ball = f.add_3d(Shape3.sphere(0.25), Vec3(-1.6, 0, 1, 0), Quat.identity(), MOTION_DYNAMIC)
    f.w3.set_velocity(f.body(ball), Vec3(60, 0, 0, 0), Vec3(0, 0, 0, 0))
    f.request_lower(ball)
    var passed = False
    for _ in range(30):
        f.step(DT)
        if f.dimension(ball) != 2 or f.w2s[0].c[f.body(ball).slot][0] > -0.3:
            passed = True
    s.check(not passed, "the lowered sphere at 60 m/s stays in front of the wall")

    # 6. row 10: a thin plate, side toward the plane
    var plate = Shape3.box(0.0005, 0.5, 0.5)
    var thin = shadow_of(plate, Quat.identity())
    s.check(thin.count == 2, "the shadow of the plate's side is a capsule, count = " + String(thin.count))
    s.check(thin.radius == LINEAR_SLOP, "of radius LINEAR_SLOP")
    var wide = shadow_of(Shape3.box(0.5, 0.5, 0.0005), Quat.identity())
    s.check(wide.count == 4 and wide.radius == 0, "the plate's face still gives a rectangle")
    var p = MixedWorld(Vec3(0, -10, 0, 0))
    _ = p.add_2d(Poly2.box(20, 0.5), Vec2(0, -0.5), Rot2.identity(), MOTION_STATIC)
    var pe = p.add_3d(plate, Vec3(0, 1.5, 0.8, 0), Quat.from_euler(0, 0, 0.3), MOTION_DYNAMIC)
    s.check(p.lower(pe) == DIM_OK, "lower the plate")
    var ps = p.body(pe).slot
    s.check(isfinite(p.w2s[0].inv_m[ps]) and p.w2s[0].inv_m[ps] > 0, "inverse mass finite and positive")
    s.check(isfinite(p.w2s[0].inv_i[ps]) and p.w2s[0].inv_i[ps] > 0, "inverse inertia finite and positive")
    var ok = True
    var lowest: Real = 10
    for _ in range(300):
        p.step(DT)
        var c = p.w2s[0].c[ps]
        if not (isfinite(c[0]) and isfinite(c[1]) and isfinite(p.w2s[0].v[ps][0]) and isfinite(p.w2s[0].v[ps][1]) and isfinite(p.w2s[0].w[ps])):
            ok = False
        lowest = min(lowest, c[1])
    s.check(ok, "no NaN in 300 ticks")
    s.check(lowest > -0.01, "the plate did not pass the floor")
    s.check(abs(p.w2s[0].v[ps][1]) < 0.05 and p.w2s[0].c[ps][1] < 0.1, "it lies at rest on the floor")
    s.finish()
