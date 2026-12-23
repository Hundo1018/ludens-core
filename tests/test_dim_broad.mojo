# tier: integration
"""Broadphase for the contacts between a 3D body and the 2D entities of a
plane (ROADMAP 17.107 step 2): `MixedWorld.broadphase`. With it on, a 3D
body is tested only against the 2D bodies whose bounds overlap it along the
plane's first axis; with it off, against every 2D body of the plane (the
loop before this change). The 2D bodies are visited in slot order either
way, so the two give the same contacts in the same order.

  1. A crowded world: 400 3D bodies (spheres, boxes, plates 1 mm thick, one
     in twenty at up to 40 m/s), 500 2D bodies on three planes (z = 0, y = 0
     seen from above, and a plane turned 30 deg about x and 20 deg about y),
     static floors 120 m wide beside bodies 0.2 m wide, every 7th tick a
     batch of entities lowered and raised. 240 ticks with the broadphase
     and without: the world hash, the number of 3D-2D contacts and the
     number of face contacts are equal on every tick.
  2. The same world: with the broadphase a tick looks at fewer than a tenth
     of the 2D bodies that the full loop looks at (`MixedWorld.pair_tests`).
  3. Edges: a plane with no 2D body; one 2D body; every 2D body at the same
     x (nothing to cut along that axis); a 2D body that touches the 3D
     body's bounds exactly; a 3D body at 300 m/s whose speculative margin
     covers 5 m in a tick. Same hash on every tick, on and off.
"""

from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3
from geometry.quat import Quat
from physics2d.shape2d import Poly2, Rot2
from physics2d.dim_world import Shape3
from physics2d.motion import Motion
from physics2d.dim_mixed import EntityId, MixedWorld, Plane3

comptime DT: Real = 1.0 / 60.0


struct Rng(Movable):
    var s: UInt64

    def __init__(out self, seed: UInt64):
        self.s = seed

    def next(mut self) -> UInt64:
        self.s = self.s * 6364136223846793005 + 1442695040888963407
        return self.s >> 33

    def span(mut self, lo: Real, hi: Real) -> Real:
        return lo + (hi - lo) * Real(Int(self.next() % 10000)) / Real(10000)


def crowd(seed: UInt64, broad: Bool, mut ids: List[EntityId]) raises -> MixedWorld:
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    w.broadphase = broad
    var rng = Rng(seed)
    var top = w.add_plane(Plane3.xz(0))
    var tilt = w.add_plane(Plane3.make(Vec3(0, 6, 0, 0), Quat.from_euler(0.52, 0.35, 0)))
    _ = w.add_2d(Poly2.box(60, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static)
    _ = w.add_3d(Shape3.box(60, 0.5, 20), Vec3(0, -0.5, 0, 0), Quat.identity(), Motion.static)
    _ = w.add_2d(Poly2.box(60, 0.5), Vec2(0, -3), Rot2.identity(), Motion.static, 1, tilt)
    for _ in range(400):
        var pos = Vec3(rng.span(-28, 28), rng.span(0.5, 14), rng.span(-6, 6), 0)
        var kind = Int(rng.next() % 10)
        var size = rng.span(0.1, 0.4)
        var shape = Shape3.sphere(size)
        if kind >= 4 and kind < 9:
            shape = Shape3.box(size, rng.span(0.1, 0.4), rng.span(0.1, 0.4))
        elif kind == 9:
            shape = Shape3.box(0.0005, size, size)
        var e = w.add_3d(shape, pos, Quat.from_euler(rng.span(-3, 3), rng.span(-1.5, 1.5), rng.span(-3, 3)), Motion.dynamic, rng.span(0.5, 4))
        var fast: Real = 40 if rng.next() % 20 == 0 else 3
        w.w3.set_velocity(w.body(e), Vec3(rng.span(-fast, fast), rng.span(-fast, fast), rng.span(-fast, fast), 0), Vec3(rng.span(-3, 3), rng.span(-3, 3), rng.span(-3, 3), 0))
        ids.append(e)
    for k in range(500):
        var plane = k % 3
        var size = rng.span(0.1, 0.4)
        var shape = Poly2.circle(Vec2(0, 0), size)
        if rng.next() % 2 == 0:
            shape = Poly2.box(size, rng.span(0.1, 0.4))
        var pos = Vec2(rng.span(-28, 28), rng.span(0.5, 14))
        var motion = Motion.dynamic
        if plane == top:
            # seen from above nothing pulls a 2D body: islands the 3D bodies land on
            pos = Vec2(rng.span(-28, 28), rng.span(-6, 6))
            if rng.next() % 3 == 0:
                motion = Motion.static
        var e = w.add_2d(shape, pos, Rot2.from_angle(rng.span(-3, 3)), motion, rng.span(0.5, 4), plane)
        if motion == Motion.dynamic:
            w.w2s[plane].set_velocity(w.body(e), Vec2(rng.span(-3, 3), rng.span(-3, 3)), rng.span(-3, 3))
    return w^


@fieldwise_init
struct Trace(Copyable, Movable):
    var hashes: List[UInt64]
    var cross: List[Int]
    var faces: List[Int]
    var tests: Int


def run_crowd(seed: UInt64, broad: Bool, ticks: Int) raises -> Trace:
    var ids = List[EntityId]()
    var w = crowd(seed, broad, ids)
    var rng = Rng(seed + 99)
    var tr = Trace(List[UInt64](), List[Int](), List[Int](), 0)
    for t in range(ticks):
        if t % 7 == 3:
            for _ in range(12):
                var e = ids[Int(rng.next() % UInt64(len(ids)))]
                if w.dimension(e) == 3:
                    w.request_lower(e, Int(rng.next() % 3))
                else:
                    w.request_raise(e)
        w.step(DT)
        tr.hashes.append(w.hash())
        tr.cross.append(w.cross_contact_count())
        tr.faces.append(w.face_contact_count())
        tr.tests += w.pair_tests
    return tr^


def same(a: Trace, b: Trace) -> Int:
    """The first tick on which the two runs differ, -1 when none does."""
    for t in range(len(a.hashes)):
        if a.hashes[t] != b.hashes[t] or a.cross[t] != b.cross[t] or a.faces[t] != b.faces[t]:
            return t
    return -1


def edge(which: Int, broad: Bool) raises -> List[UInt64]:
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    w.broadphase = broad
    var top = w.add_plane(Plane3.xz(0))
    if which == 1:
        _ = w.add_2d(Poly2.box(1, 1), Vec2(0, 0), Rot2.identity(), Motion.static, 1, top)
    elif which == 2:
        for k in range(40):
            _ = w.add_2d(Poly2.box(0.3, 0.1), Vec2(0, Real(k) * Real(0.25) - Real(5)), Rot2.identity(), Motion.dynamic, 1, top)
            _ = w.add_2d(Poly2.box(0.3, 0.1), Vec2(0, Real(k) * Real(0.25)), Rot2.identity(), Motion.dynamic)
    elif which == 3:
        # the 2D box's bounds end exactly where the 3D box's begin: x = 0.25
        _ = w.add_2d(Poly2.box(0.25, 0.25), Vec2(0, 1), Rot2.identity(), Motion.dynamic)
        _ = w.add_2d(Poly2.box(0.25, 0.25), Vec2(1, 1), Rot2.identity(), Motion.dynamic)
        _ = w.add_2d(Poly2.box(5, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static)
    elif which == 4:
        for k in range(30):
            _ = w.add_2d(Poly2.box(0.2, 0.2), Vec2(Real(k) * Real(0.5), 1), Rot2.identity(), Motion.dynamic)
        _ = w.add_2d(Poly2.box(20, 0.5), Vec2(5, -0.5), Rot2.identity(), Motion.static)
    var a = w.add_3d(Shape3.box(0.25, 0.25, 0.25), Vec3(0.5, 1, 0, 0), Quat.identity(), Motion.dynamic)
    var b = w.add_3d(Shape3.sphere(0.3), Vec3(0.1, 2, 0.05, 0), Quat.identity(), Motion.dynamic)
    if which == 4:
        w.w3.set_velocity(w.body(a), Vec3(300, 0, 0, 0), Vec3(0, 0, 0, 0))
        w.w3.set_velocity(w.body(b), Vec3(-300, 0, 0, 0), Vec3(0, 0, 0, 0))
    var out = List[UInt64]()
    for _ in range(120):
        w.step(DT)
        out.append(w.hash())
    return out^


def main() raises:
    var s = Suite("dim_broad")

    # 1, 2. the crowded world, three seeds
    for seed in [UInt64(7), UInt64(784), UInt64(20261222)]:
        var on = run_crowd(seed, True, 240)
        var off = run_crowd(seed, False, 240)
        var at = same(on, off)
        var busy = 0
        for t in range(240):
            busy += on.cross[t] + on.faces[t]
        s.check(at == -1, "seed " + String(seed) + ": hash and contact counts equal on every tick (first difference at tick " + String(at) + ")")
        s.check(busy > 2000, "seed " + String(seed) + ": the run had 3D-2D contacts to find (" + String(busy) + " contact-ticks)")
        s.check(on.tests * 10 < off.tests, "seed " + String(seed) + ": the broadphase looks at under a tenth of the 2D bodies, " + String(on.tests) + " of " + String(off.tests))

    # 3. edges
    var names = ["no 2D body", "one 2D body", "all 2D bodies at one x", "bounds that touch exactly", "300 m/s"]
    for which in range(5):
        var on = edge(which, True)
        var off = edge(which, False)
        var eq = True
        for t in range(len(on)):
            if on[t] != off[t]:
                eq = False
        s.check(eq and len(on) == 120, "edge, " + names[which] + ": same hash on every tick")
    s.finish()
