# tier: integration
"""Ropes in an `EmbedWorld` (ROADMAP 17.97, slice 7).

  shape      3 m of rope between two points 2 m apart hangs as deep as the catenary of its length.
  load       a crate hangs a rope length below a static body, falls freely while the rope is slack, and drops when the
             rope parts, is cut, or is removed; a sleeping one wakes.
  handles    an end whose body went is free, and does not follow the next body in the slot.
  save       100 ropes and 100 crates, some parted, some with an end gone, some lying on boxes: saved and loaded at ticks
             0, 50 and 150, every later tick hashes like the world that was not.
  level      ropes between persistent bodies stay, the world is what `load(save())` gives, the others go.
  scene      a world with ropes just laid -> scene -> rows -> scene -> world runs like `load(save())`; an instance below
             a turned parent has its ropes there too; a rope that parted, and bad rows, are refused.
  refused    bad lengths, segments, bodies and blobs change nothing.
"""
from std.math import cosh, inf, isfinite, nan, sinh
from harness.runner import Suite
from geometry.quat import Quat
from geometry.vec import Real, Vec3, length
from embed.levels import instantiate
from embed.ropes import RopeEnd, RopeSpec
from embed.scene_io import SceneDoc, export_scene, import_scene, scene_from_fields, scene_to_fields
from embed.world import EmbedWorld, unpack_body

comptime DT: Float64 = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)


def v(x: Real, y: Real, z: Real) -> Vec3:
    return Vec3(x, y, z, 0)


def pos(w: EmbedWorld, h: Int64) -> Vec3:
    return w.scene.bset.bodies[unpack_body(h).index()].position()


def run(mut w: EmbedWorld, n: Int):
    for _ in range(n):
        w.physics_tick()


def sag(span: Float64, long: Float64) -> Float64:
    var lo = 0.01
    var hi = 100.0
    for _ in range(200):
        var a = (lo + hi) / 2
        if 2 * a * sinh(span / (2 * a)) > long:
            lo = a
        else:
            hi = a
    return lo * cosh(span / (2 * lo)) - lo


def lowest(w: EmbedWorld, r: Int) raises -> Real:
    var y = Real.max
    for p in w.rope_points(r):
        y = min(y, p[1])
    return y


def hanging(mut w: EmbedWorld, at: Vec3, crate: Vec3, spec: RopeSpec) raises -> Tuple[Int64, Int64, Int]:
    """A crate of 2 kg on a rope from a small static box."""
    var top = w.add_box(at, v(0.1, 0.1, 0.1), 0, True)
    var c = w.add_box(crate, v(0.2, 0.2, 0.2), 2, False)
    var r = w.add_rope(w.rope_end(top, v(0, 0, 0)), w.rope_end(c, v(0, 0.2, 0)), spec)
    return (top, c, r)


def yard() raises -> EmbedWorld:
    """100 crates on 100 ropes over a floor with boxes; every 5th rope is too weak, every 7th is free at the far end."""
    var w = EmbedWorld(DT, G)
    _ = w.add_box(v(0, -0.5, 0), v(60, 0.5, 60), 0, True)
    for i in range(100):
        var x = Real(i % 10) * 3
        var z = Real(i // 10) * 3
        var spec = RopeSpec(1.5 + 0.01 * Real(i), 6 + i % 9, 0.5, radius=0.05)
        if i % 5 == 0:
            spec.break_tension = 12
        var h = hanging(w, v(x, 4, z), v(x + 0.6, 3.2, z), spec)
        if i % 7 == 0:
            _ = w.add_rope(w.rope_end(h[1], v(0, -0.2, 0)), RopeEnd.free(v(x + 0.6, 1.5, z)), RopeSpec(1.5, 8, 0.2, radius=0.05))
        if i % 3 == 0:
            _ = w.add_box(v(x + 0.8, 0.4, z), v(0.3, 0.4, 0.3), 0, True)
    return w^


def shake(mut w: EmbedWorld, crates: List[Int64], tick: Int) raises:
    """What a game does to them in passing, the same in every world."""
    if tick == 40:
        for i in range(0, 100, 11):
            w.despawn_entity(w.entity_of(crates[i]))
            _ = w.add_box(v(-5, 1 + Real(i) * 0.5, -5), v(0.2, 0.2, 0.2), 1, False)
    if tick == 60:
        for i in range(3, 100, 13):
            w.cut_rope(i, 2)
    if tick == 80:
        for i in range(4, 100, 17):
            w.remove_rope(i)


def main() raises:
    var s = Suite("world_ropes")

    # ---- shape ------------------------------------------------------------------
    var w = EmbedWorld(DT, G)
    var line = w.add_rope(RopeEnd.point(v(-1, 0, 0)), RopeEnd.point(v(1, 0, 0)), RopeSpec(3, 40, 1))
    run(w, 1200)
    var want = sag(2, 3)
    print("  sag", -lowest(w, line), " catenary", want)
    s.almost(-Float64(lowest(w, line)), want, "3 m between points 2 m apart hangs like the catenary", 0.02 * want)
    s.eqi(len(w.rope_points(line)), 41, "a point more than segments")
    s.eqi(len(w.scene.joints), 0, "a rope between world points ties no body")

    # ---- load -------------------------------------------------------------------
    w = EmbedWorld(DT, G)
    var free = w.add_box(v(5, 3, 0), v(0.2, 0.2, 0.2), 2, False)
    var h = hanging(w, v(0, 4, 0), v(0, 3, 0), RopeSpec(3, 12, 0.2))
    var apart = Real(0)
    for _ in range(18):
        w.physics_tick()
        apart = max(apart, abs(pos(w, h[1])[1] - pos(w, free)[1]))
    s.check(apart < 1e-3, "on a slack rope a crate falls like one without (" + String(apart) + " m apart)")
    var far = Real(0)
    for _ in range(600):
        w.physics_tick()
        far = max(far, length(v(0, 4, 0) - (pos(w, h[1]) + v(0, 0.2, 0))))
    var rest = pos(w, h[1])[1]
    print("  farthest", far, " rests at", rest)
    s.almost(Float64(rest), 0.8, "it hangs a rope length below", 0.01)
    s.check(length(w.rope_points(h[2])[12] - (pos(w, h[1]) + v(0, 0.2, 0))) < 0.01, "the end of the rope is on the crate")
    s.check(w.is_sleeping(h[1]), "it sleeps there")
    w.cut_rope(h[2], 5)
    run(w, 30)
    s.check(w.rope_is_cut(h[2]) and pos(w, h[1])[1] < rest - 1, "cut, it falls")

    w = EmbedWorld(DT, G)
    h = hanging(w, v(0, 4, 0), v(0, 1.2, 0), RopeSpec(2.6, 12, 0.2, break_tension=15))
    var strong = hanging(w, v(4, 4, 0), v(4, 1.2, 0), RopeSpec(2.6, 12, 0.2, break_tension=60))
    var gone = hanging(w, v(8, 4, 0), v(8, 1.2, 0), RopeSpec(2.6, 12, 0.2))
    run(w, 300)
    s.check(w.rope_is_cut(h[2]) and pos(w, h[1])[1] < -5, "a rope of 15 N parts under 19.6 N")
    s.check(not w.rope_is_cut(strong[2]) and pos(w, strong[1])[1] > 1.1, "one of 60 N holds")
    w.remove_rope(gone[2])
    run(w, 60)
    s.check(pos(w, gone[1])[1] < -3 and w.rope_count() == 2, "removed, it lets go")

    # ---- handles ------------------------------------------------------------------
    w = EmbedWorld(DT, G)
    h = hanging(w, v(0, 4, 0), v(0, 1.2, 0), RopeSpec(2.6, 12, 0.2))
    run(w, 60)
    w.despawn_entity(w.entity_of(h[1]))
    var other = w.add_box(v(9, 9, 9), v(0.2, 0.2, 0.2), 0, True)
    s.eqi(unpack_body(other).index(), unpack_body(h[1]).index(), "another body takes the slot")
    run(w, 120)
    s.check(length(w.rope_points(h[2])[12] - v(0, 1.4, 0)) < 1, "the loose end does not follow it")
    s.check(not w.rope_is_cut(h[2]), "and the rope is whole")

    # ---- save ---------------------------------------------------------------------
    var one = yard()
    var crates = List[Int64]()
    for i in range(len(one.scene.bset)):
        if one.scene.bset.is_dynamic(i):
            crates.append(Int64(i) | (Int64(one.scene.bset.generation[i]) << 32))
    s.eqi(len(crates), 100, "100 crates")
    var copies = List[EmbedWorld]()
    var differ = 0
    for t in range(240):
        if t == 0 or t == 50 or t == 150:
            var c = EmbedWorld(DT, G)
            c.load(one.save())
            differ += Int(c.hash() != one.hash())
            copies.append(c^)
        shake(one, crates, t)
        one.physics_tick()
        var hash = one.hash()
        for k in range(len(copies)):
            shake(copies[k], crates, t)
            copies[k].physics_tick()
            differ += Int(copies[k].hash() != hash)
    var cuts = 0
    var bad = 0
    for r in range(len(one.ropes)):
        if one.ropes[r].alive:
            cuts += Int(one.rope_is_cut(r))
            for p in one.rope_points(r):
                bad += Int(not (isfinite(p[0]) and p[1] > -0.5 and isfinite(p[2])))
    print("  ropes", one.rope_count(), " parted", cuts, " points lost", bad, " differing hashes", differ)
    s.eqi(differ, 0, "loaded at ticks 0, 50 and 150, every tick hashes the same")
    s.check(cuts >= 20 and cuts < 60, "some parted, some hold")
    s.eqi(bad, 0, "no point is lost or under the floor")
    s.check(one.error == "", "no error: " + one.error)

    # ---- level --------------------------------------------------------------------
    w = EmbedWorld(DT, G)
    _ = w.add_box(v(0, -0.5, 0), v(20, 0.5, 20), 0, True)
    var a = hanging(w, v(5, 4, 0), v(5, 2, 0), RopeSpec(2.2, 8, 0.2))
    var k = hanging(w, v(0, 4, 0), v(0.5, 2, 0), RopeSpec(2.2, 8, 0.2, break_tension=2000))
    var half = w.add_rope(w.rope_end(k[1], v(0, -0.2, 0)), w.rope_end(a[1], v(0, 0, 0)), RopeSpec(8, 8, 0.2))
    run(w, 45)
    w.set_persistent(w.entity_of(k[0]), True)
    w.set_persistent(w.entity_of(k[1]), True)
    var before = w.rope_points(k[2])
    var m = w.clear_level()
    s.check(m.ropes[a[2]] == -1 and m.ropes[half] == -1 and m.ropes[k[2]] == 0 and w.rope_count() == 1, "only the rope between what stays, stays")
    var same = True
    var after = w.rope_points(0)
    for i in range(len(before)):
        same = same and before[i][0] == after[i][0] and before[i][1] == after[i][1]
    s.check(same, "where it was")
    var c = EmbedWorld(DT, G)
    c.load(w.save())
    var off = 0
    for _ in range(200):
        w.physics_tick()
        c.physics_tick()
        off += Int(w.hash() != c.hash())
    s.eqi(off, 0, "and is what a new world loads")
    var hung = length(pos(w, m.bodies[k[1]]) + v(0, 0.2, 0) - v(0, 4, 0))
    s.check(hung > 2.1 and hung < 2.21, "it still carries (" + String(hung) + " m from its body, 2.2 m long)")

    # ---- scene --------------------------------------------------------------------
    w = yard()
    _ = w.add_rope(RopeEnd.point(v(-3, 3, 0)), RopeEnd.free(v(-3, 1, 1)), RopeSpec(2.5, 7, 0.3, 0.02, 1e-6, 40))
    var doc = export_scene(w)
    var rows = scene_to_fields(doc)
    s.check(len(doc.ropes) == 116 and len(doc.joints) == 0, "116 ropes; their joints are not listed")
    var x = EmbedWorld(DT, G)
    import_scene(x, scene_from_fields(rows))
    var y = EmbedWorld(DT, G)
    y.load(w.save())
    y.set_solver(w.cfg.iters, w.cfg.substeps)
    off = 0
    for _ in range(200):
        off += Int(x.hash() != y.hash())
        x.physics_tick()
        y.physics_tick()
    s.eqi(off, 0, "through the rows, every tick hashes like the snapshot")
    var n = 0
    try:
        _ = export_scene(x)
    except err:
        n += Int("rope" in String(err) and "parted" in String(err))
    s.eqi(n, 1, "a rope that parted is refused by name")

    w = EmbedWorld(DT, G)
    _ = hanging(w, v(0, 4, 0), v(1, 3, 0), RopeSpec(2, 6, 0.2))
    _ = w.add_rope(RopeEnd.point(v(1, 0, 0)), RopeEnd.free(v(2, 0, 0)), RopeSpec(1, 4, 0.2))
    var part = export_scene(w)
    x = EmbedWorld(DT, G)
    var root = x.spawn_entity(-1, v(10, 0, 0), Quat(0, 0.6, 0, 0.8))
    _ = instantiate(x, part, root)
    var turned = v(10, 0, 0) + Quat(0, 0.6, 0, 0.8).rotate(v(2, 0, 0))
    s.check(x.rope_count() == 2 and length(x.rope_points(1)[4] - turned) < 1e-5, "an instance has its ropes where its parent puts them")
    run(x, 120)
    s.check(x.error == "" and pos(x, Int64(1) | (Int64(x.scene.bset.generation[1]) << 32))[1] > 1.7, "and they carry")

    var kept = x.hash()
    n = 0
    for bad in [("rope.0.a.hold", "nail"), ("rope.0.b.body", "9"), ("rope.0.length", "0"), ("rope.0.segments", "0"), ("rope.0.a.hold", "point")]:
        var f = scene_to_fields(part)
        for i in range(len(f)):
            if f[i].path == bad[0]:
                f[i].text = bad[1]
        try:
            _ = instantiate(x, scene_from_fields(f), root)
        except:
            n += 1
    s.check(n == 5 and x.hash() == kept, "bad rope rows are refused and change nothing")

    # ---- refused --------------------------------------------------------------------
    w = EmbedWorld(DT, G)
    var box = w.add_box(v(0, 0, 0), v(0.2, 0.2, 0.2), 1, False)
    var plain = w.hash()
    var specs = [
        RopeSpec(0, 4, 1), RopeSpec(inf[Real.dtype](), 4, 1), RopeSpec(1, 0, 1), RopeSpec(1, 5000, 1), RopeSpec(1, 4, 0),
        RopeSpec(1, 4, 1, radius=-1), RopeSpec(1, 4, 1, compliance=-1), RopeSpec(1, 4, 1, break_tension=-1),
    ]
    n = 0
    for q in specs:
        try:
            _ = w.add_rope(RopeEnd.point(v(0, 0, 0)), RopeEnd.point(v(1, 0, 0)), q)
        except:
            n += 1
    s.eqi(n, len(specs), "bad lengths, segments, masses, radii")
    n = 0
    try:
        _ = w.add_rope(RopeEnd.point(v(0, 0, 0)), w.rope_end(box, v(0, 0, 0)), RopeSpec(1, 4, 1))
    except err:
        n += Int("static" in String(err))
    try:
        _ = w.add_rope(RopeEnd.free(v(nan[Real.dtype](), 0, 0)), RopeEnd.free(v(0, 0, 0)), RopeSpec(1, 4, 1))
    except err:
        n += Int("finite" in String(err))
    try:
        _ = w.rope_points(0)
    except err:
        n += Int("no such rope" in String(err))
    s.eqi(n, 3, "a body on a world point, a point that is not finite, a rope that is not there")
    s.check(w.hash() == plain, "nothing changed")
    _ = w.add_rope(w.rope_end(box, v(0, 0, 0)), RopeEnd.free(v(1, 0, 0)), RopeSpec(1, 1, 1))
    var blob = w.save()
    c = EmbedWorld(DT, G)
    kept = c.hash()
    n = 0
    for cut in range(1, 60, 7):
        var short = List[UInt8]()
        for i in range(len(blob) - cut):
            short.append(blob[i])
        try:
            c.load(short)
        except:
            n += 1
    s.check(n == 9 and c.hash() == kept, "a blob cut inside the ropes is refused")
    w.remove_rope(0)
    run(w, 1)
    s.eqi(w.add_rope(RopeEnd.free(v(0, 0, 0)), RopeEnd.free(v(1, 0, 0)), RopeSpec(1, 1, 1)), 1, "numbers are not used again")

    s.finish()
