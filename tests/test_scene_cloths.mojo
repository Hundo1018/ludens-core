# tier: integration
"""Cloths in scene files (ROADMAP 17.97 slice 8).

  rows       40 cloths of two mesh assets, turned, on static and moving bodies, on two bodies, on the world and on nothing:
             scene -> rows -> scene -> world, then 200 ticks that hash like `load(save())`.
  moved      a pole that was moved takes its cloth along; the scene of the imported world is the same scene.
  instance   below a turned parent the cloth hangs where the parent puts it.
  refused    cloths of no asset or torn ones, and bad rows, by name and with nothing changed; an asset that a cloth uses keeps
             its contents.
"""
from embed.cloths import ClothPin, ClothSpec
from embed.levels import instantiate
from embed.scene_io import SceneDoc, export_scene, import_scene, scene_from_fields, scene_to_fields
from embed.world import EmbedWorld, unpack_body
from geometry.quat import Quat
from geometry.vec import Real, Vec3, length
from harness.runner import Suite
from physics.cloth import grid_mesh

comptime DT = 1.0 / 60.0
comptime G = Vec3(0, -9.81, 0, 0)
comptime SMALL = UInt64(0xA1)
comptime LARGE = UInt64(0xFFFF0000000000A2)
comptime HULL = UInt64(0xA3)


def v(x: Real, y: Real, z: Real) -> Vec3:
    return Vec3(x, y, z, 0)


def sheet(n: Int) -> List[Vec3]:
    var m = grid_mesh(n, n, 1, 1, v(0, 0, 0))
    var out = List[Vec3]()
    for i in range((n + 1) * (n + 1)):
        out.append(v(m[0][3 * i], m[0][3 * i + 1], m[0][3 * i + 2]))
    return out^


def empty() raises -> EmbedWorld:
    var w = EmbedWorld(DT, G)
    w.define_trimesh(SMALL, sheet(4), grid_mesh(4, 4, 1, 1, v(0, 0, 0))[1])
    w.define_trimesh(LARGE, sheet(9), grid_mesh(9, 9, 1, 1, v(0, 0, 0))[1])
    w.define_hull(HULL, [v(0, 0, 0), v(1, 0, 0), v(0, 1, 0), v(0, 0, 1)])
    return w^


def same_rows(a: SceneDoc, b: SceneDoc) -> Bool:
    var x = scene_to_fields(a)
    var y = scene_to_fields(b)
    if len(x) != len(y):
        return False
    for i in range(len(x)):
        if x[i].path != y[i].path or x[i].text != y[i].text:
            return False
    return True


def main() raises:
    var s = Suite("scene_cloths")

    # ---- rows -------------------------------------------------------------------
    var w = empty()
    _ = w.add_box(v(0, -0.5, 0), v(60, 0.5, 60), 0, True)
    for i in range(40):
        var p = v(Real(i % 8) * 3, 3, Real(i // 8) * 3)
        var q = Quat.from_axis_angle(v(0.3, 1, Real(i % 3)), Real(i))
        var a = w.add_box(p, v(0.1, 0.1, 0.1), 1, i % 2 == 0)
        var b = w.add_box(p + v(0.5, 0, 0), v(0.1, 0.1, 0.1), 1, i % 3 == 0)
        var pins = List[ClothPin]()
        if i % 4 > 0:
            pins.append(w.cloth_pin(0, a))
        if i % 4 == 2:
            pins.append(w.cloth_pin(3, b))
        if i % 4 == 3:
            pins.append(ClothPin.point(4))
        var spec = ClothSpec(
            0.1 + 0.01 * Real(i), thickness=0.02, friction=0.1 * Real(i % 5), stretch=1e-6 * Real(i % 2), bend=1e-4 * Real(i),
            max_stretch=1.1 if i % 5 == 0 else Real(0), self_radius=0.01 if i % 6 == 0 else Real(0), drag=0.1, wind=v(Real(i % 3), 0, 1),
            pushes=i % 2 == 1,
        )
        _ = w.add_cloth_asset(SMALL if i % 3 > 0 else LARGE, p, q, pins, spec)
    var doc = export_scene(w)
    var x = empty()
    import_scene(x, scene_from_fields(scene_to_fields(doc)))
    s.check(len(doc.cloths) == 40 and same_rows(doc, export_scene(x)), "40 cloths, and the scene of the imported world is the same")
    var y = empty()
    y.load(w.save())
    y.set_solver(w.cfg.iters, w.cfg.substeps)
    var off = 0
    for _ in range(200):
        off += Int(x.hash() != y.hash())
        x.physics_tick()
        y.physics_tick()
    s.eqi(off, 0, "through the rows, every tick hashes like the snapshot")

    # ---- moved ------------------------------------------------------------------
    w = empty()
    var pole = w.add_box(v(0, 3, 0), v(0.1, 0.1, 0.1), 0, True)
    var c = w.add_cloth_asset(LARGE, v(0, 3, 0), Quat.identity(), [w.cloth_pin(0, pole), w.cloth_pin(9, pole)], ClothSpec(0.2))
    w.teleport(pole, v(10, 5, 0), Quat.from_axis_angle(v(0, 1, 0), 1))
    for _ in range(60):
        w.physics_tick()
    doc = export_scene(w)
    x = empty()
    import_scene(x, doc)
    s.check(same_rows(doc, export_scene(x)), "a cloth that moved with its pole: the scene is stable")
    s.check(length(x.cloth_points(0)[0] - w.cloth_points(c)[0]) < 1e-4 and length(x.cloth_points(0)[9] - w.cloth_points(c)[9]) < 1e-4, "it is held where the pole is now")
    var top = Real(0)
    for _ in range(120):
        x.physics_tick()
        for u in x.cloths[0].cloth.v:
            top = max(top, length(u))
    print("  fastest vertex after the import m/s", top)
    s.check(top < 10, "and nothing pulls it over there")

    # ---- instance ---------------------------------------------------------------
    var part = export_scene(w)
    x = empty()
    var turn = Quat(0, 0.6, 0, 0.8)
    var root = x.spawn_entity(-1, v(-20, 0, 0), turn)
    _ = instantiate(x, part, root)
    var want = v(-20, 0, 0) + turn.rotate(w.cloth_points(c)[9])
    for _ in range(10):
        x.physics_tick()
    s.check(x.cloth_count() == 1 and length(x.cloth_points(0)[9] - want) < 1e-4, "an instance hangs where its parent puts it")

    # ---- refused ----------------------------------------------------------------
    var kept = x.hash()
    var n = 0
    var bad = [
        ("cloth.0.asset", "@00000000000000a3"), ("cloth.0.asset", "@00000000000000a9"), ("cloth.0.density", "0"), ("cloth.0.rot.w", "3"),
        ("cloth.0.pin.0.vertex", "100"), ("cloth.0.pin.0.vertex", "9"), ("cloth.0.pin.0.body", "7"), ("cloth.0.pins", "-1"),
        ("cloth.0.pushes", "maybe"),
    ]
    for b in bad:
        var f = scene_to_fields(part)
        for i in range(len(f)):
            if f[i].path == b[0]:
                f[i].text = b[1]
        try:
            _ = instantiate(x, scene_from_fields(f), root)
            print("  not refused:", b[0], b[1])
        except:
            n += 1
    s.check(n == len(bad) and x.hash() == kept, "bad cloth rows are refused and change nothing")
    n = 0
    try:
        w.define_trimesh(LARGE, sheet(4), grid_mesh(4, 4, 1, 1, v(0, 0, 0))[1])
    except err:
        n += Int("cloth" in String(err))
    _ = w.add_cloth(sheet(4), grid_mesh(4, 4, 1, 1, v(0, 0, 0))[1], List[ClothPin](), ClothSpec(1))
    try:
        _ = export_scene(w)
    except err:
        n += Int("cloth 1" in String(err) and "asset" in String(err))
    w.remove_cloth(1)
    w.cloths[0].cloth.torn[3] = True
    try:
        _ = export_scene(w)
    except err:
        n += Int("cloth 0" in String(err) and "torn" in String(err))
    s.eqi(n, 3, "an asset in use, a cloth of no asset and a torn one are refused by name")
    s.finish()
