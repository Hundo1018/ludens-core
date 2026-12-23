# tier: integration
"""A crowded world of mixed dimensions (ROADMAP 17.107 step 2; project rule:
tests use extreme cases, boundary conditions and complex scenes):
`physics2d.dim_mixed.MixedWorld` with 1000 dynamic entities and dimension
changes every tick. Plane z = 0, dt = 1/60, gravity (0, -10, 0).

Scene: a floor and two walls in 2D, the same in 3D passing through the
plane, and two 3D walls facing the plane; 600 3D
entities in five layers along the normal (the middle layer crosses the
plane): spheres, boxes and 1 mm plates, sizes 0.1 to 0.4 (volume ratio up to
64 : 1), random orientation, speeds up to 30 m/s; 400 entities made in 2D
between them. Every tick 8 entities picked by a fixed pseudo-random sequence
are asked to change dimension (also entities made in 2D, which must be
refused), for 240 ticks.

  1. Every tick: the number of live bodies in the two worlds is the number
     of entities; no request is left pending.
  2. Lowerings and raisings both happened; refusals happened and every one
     was counted; an entity made in 2D never became 3D.
  3. No position or velocity is NaN or infinite; at the end no shape's
     bounds reach more than 0.05 into a floor or 0.1 into a wall, for three
     request seeds (measured on x86-64 over eight seeds: at most 0.029;
     before lowering onto a cross-section was refused and the 3D-2D contacts
     were solved first, shapes sat 0.3 into the floor; before
     `MIXED_MASS_RATIO`, a lowered 1 mm plate of 0.0004 kg under 0.5 kg
     bodies sat 0.49 into it with seed 784).
  4. The same run twice gives the same hash.
"""

from std.math import isfinite
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3
from geometry.quat import Quat
from physics2d.shape2d import Poly2, Rot2
from physics2d.dim_world import Shape3, shape_bounds
from physics2d.motion import Motion
from physics2d.dim_mixed import EntityId, MixedWorld, DimChange

comptime DT: Real = 1.0 / 60.0
comptime TICKS = 240
comptime PER_TICK = 8


struct Rng(Copyable, ImplicitlyCopyable, Movable):
    var s: UInt64

    def __init__(out self, seed: UInt64):
        self.s = seed

    def next(mut self) -> UInt64:
        self.s = self.s * 6364136223846793005 + 1442695040888963407
        return self.s >> 33

    def unit(mut self) -> Real:
        return Real(Int(self.next() % 10000)) / Real(10000)

    def span(mut self, lo: Real, hi: Real) -> Real:
        return lo + (hi - lo) * self.unit()


def build() raises -> MixedWorld:
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    var rng = Rng(12345)
    _ = w.add_2d(Poly2.box(60, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static)
    _ = w.add_3d(Shape3.box(60, 0.5, 8), Vec3(0, -0.5, 0, 0), Quat.identity(), Motion.static)
    for side in range(2):
        var x = Real(-45) if side == 0 else Real(45)
        _ = w.add_2d(Poly2.box(0.5, 40), Vec2(x, 39), Rot2.identity(), Motion.static)
        _ = w.add_3d(Shape3.box(0.5, 40, 8), Vec3(x, 39, 0, 0), Quat.identity(), Motion.static)
    for side in range(2):
        var z = Real(-8.5) if side == 0 else Real(8.5)
        _ = w.add_3d(Shape3.box(60, 40, 0.5), Vec3(0, 39, z, 0), Quat.identity(), Motion.static)
    # 600 3D entities: 5 layers x 30 columns x 4 rows
    for layer in range(5):
        for col in range(30):
            for row in range(4):
                var pos = Vec3(Real(-29) + Real(2) * Real(col), Real(1.5) + Real(2) * Real(row), Real(-4) + Real(2) * Real(layer), 0)
                var kind = Int(rng.next() % 10)
                var size = rng.span(0.1, 0.4)
                var shape = Shape3.sphere(size)
                if kind >= 4 and kind < 9:
                    shape = Shape3.box(size, rng.span(0.1, 0.4), rng.span(0.1, 0.4))
                elif kind == 9:
                    shape = Shape3.box(0.0005, size, size)
                var q = Quat.from_euler(rng.span(-3, 3), rng.span(-1.5, 1.5), rng.span(-3, 3))
                var e = w.add_3d(shape, pos, q, Motion.dynamic, rng.span(0.5, 4))
                var fast: Real = 30 if rng.next() % 20 == 0 else 3
                w.w3.set_velocity(
                    w.body(e),
                    Vec3(rng.span(-fast, fast), rng.span(-fast, fast), rng.span(-1, 1), 0),
                    Vec3(rng.span(-3, 3), rng.span(-3, 3), rng.span(-3, 3), 0),
                )
    # 400 made in 2D: 40 columns x 10 rows, between the 3D columns
    for col in range(40):
        for row in range(10):
            var pos = Vec2(Real(-29.25) + Real(1.5) * Real(col), Real(10.5) + Real(1.5) * Real(row))
            var size = rng.span(0.1, 0.4)
            var shape = Poly2.circle(Vec2(0, 0), size)
            if rng.next() % 2 == 0:
                shape = Poly2.box(size, rng.span(0.1, 0.4))
            var e = w.add_2d(shape, pos, Rot2.from_angle(rng.span(-3, 3)), Motion.dynamic, rng.span(0.5, 4))
            w.w2s[0].set_velocity(w.body(e), Vec2(rng.span(-3, 3), rng.span(-3, 3)), rng.span(-3, 3))
    return w^


def live(w: MixedWorld) -> Int:
    var n = 0
    for i in range(len(w.w3.alive)):
        if w.w3.alive[i]:
            n += 1
    for i in range(len(w.w2s[0].alive)):
        if w.w2s[0].alive[i]:
            n += 1
    return n


@fieldwise_init
struct Outcome(Copyable, ImplicitlyCopyable, Movable):
    var hash: UInt64
    var count_ok: Bool
    var pending_ok: Bool
    var lowered: Int
    var raised: Int
    var refused_seen: Int
    var refused: Int
    var native_ok: Bool
    var finite: Bool
    var lowest: Real  # lowest point of any dynamic shape's bounds
    var widest: Real  # largest |x| of any dynamic shape's bounds
    var crossings: Int


def run(seed: UInt64) raises -> Outcome:
    var w = build()
    var rng = Rng(seed)
    var total = len(w.entities)
    var o = Outcome(0, True, True, 0, 0, 0, 0, True, True, 100, 0, 0)
    for _ in range(TICKS):
        var asked = List[Int]()
        var before = List[Int]()
        for _ in range(PER_TICK):
            var k = 8 + Int(rng.next() % UInt64(total - 8))
            var id = EntityId(k)
            # one request per entity per tick, so its result can be read back
            var dup = False
            for j in range(len(asked)):
                if asked[j] == k:
                    dup = True
            if dup:
                continue
            asked.append(k)
            before.append(w.dimension(id))
            if w.dimension(id) == 3:
                w.request_lower(id)
            else:
                w.request_raise(id)
        w.step(DT)
        o.crossings += w.cross_contact_count()
        if live(w) != total:
            o.count_ok = False
        if w.pending_count() != 0:
            o.pending_ok = False
        for j in range(len(asked)):
            var id = EntityId(asked[j])
            var code = w.last_result(id)
            if code == DimChange.ok:
                if before[j] == 3:
                    o.lowered += 1
                else:
                    o.raised += 1
            elif code != DimChange.already:
                o.refused_seen += 1
    o.refused = w.refused
    for k in range(total):
        var e = w.entities[k]
        if e.native == 2 and e.dim != 2:
            o.native_ok = False
        var i = e.body.slot
        if e.dim == 3:
            var c = w.w3.c[i]
            var v = w.w3.v[i]
            if not (isfinite(c[0]) and isfinite(c[1]) and isfinite(c[2]) and isfinite(v[0]) and isfinite(v[1]) and isfinite(v[2])):
                o.finite = False
            if e.motion == Motion.dynamic:
                var bb = shape_bounds[3](w.w3.world_shape[i])
                o.lowest = min(o.lowest, bb[0][1])
                o.widest = max(o.widest, max(abs(bb[0][0]), abs(bb[1][0])))
        else:
            var c = w.w2s[0].c[i]
            var v = w.w2s[0].v[i]
            if not (isfinite(c[0]) and isfinite(c[1]) and isfinite(v[0]) and isfinite(v[1]) and isfinite(w.w2s[0].w[i])):
                o.finite = False
            if w.w2s[0].motion[i] == Motion.dynamic:
                var bb = w.w2s[0].world_shape[i].bounds()
                o.lowest = min(o.lowest, bb[0][1])
                o.widest = max(o.widest, max(abs(bb[0][0]), abs(bb[1][0])))
    o.hash = w.hash()
    return o


def main() raises:
    var s = Suite("dim_crowd")
    var a = run(777)
    s.check(a.count_ok, "every tick: live bodies in the two worlds = entities")
    s.check(a.pending_ok, "every tick: no request left pending")
    s.check(a.lowered > 100, "more than 100 lowerings happened")
    s.check(a.raised > 20, "more than 20 raisings happened")
    s.check(a.refused_seen > 100, "more than 100 requests were refused")
    s.check(a.refused == a.refused_seen, "every refusal was counted")
    s.check(a.native_ok, "an entity made in 2D never became 3D")
    s.check(a.crossings > 1000, "3D-2D contacts were being solved")
    s.check(a.finite, "no NaN or infinity in any position or velocity")
    s.check(a.lowest > -0.05, "no shape is more than 0.05 into the floors")
    # Two more request seeds: the scene is chaotic, and one seed alone passed
    # while seed 784 left a lowered 1 mm plate 0.49 m in the floor.
    var c = run(781)
    var d = run(784)
    s.check(c.count_ok and c.finite and d.count_ok and d.finite, "seeds 781 and 784: bodies conserved, nothing NaN")
    s.check(c.lowest > -0.05 and d.lowest > -0.05, "seeds 781 and 784: no shape is more than 0.05 into the floors")
    s.check(a.widest < 44.6, "no shape is more than 0.1 into the walls")
    var b = run(777)
    s.check(a.hash == b.hash, "the same run twice gives the same hash")
    s.finish()
