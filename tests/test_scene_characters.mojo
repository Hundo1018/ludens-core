# tier: integration
"""Characters in scene files (ROADMAP 17.97 slice 9).

  rows       30 characters, no two alike, some of them children, persistent or in a group: scene -> rows -> scene -> world,
             then 200 ticks that hash like `load(save())`.
  instance   below a turned parent they stand upright and walk.
  refused    a character that rides, lies or has ladders, and bad rows, with nothing changed.
"""
from embed.characters import CharacterSpec
from embed.levels import instantiate
from embed.scene_io import SceneDoc, export_scene, import_scene, scene_from_fields, scene_to_fields
from embed.world import EmbedWorld
from gameplay.movement import Ladder, MoveModel
from geometry.quat import Quat
from geometry.vec import Real, Vec3
from harness.runner import Suite

comptime DT = 1.0 / 60.0
comptime G = Vec3(0, -9.81, 0, 0)


def v(x: Real, y: Real, z: Real) -> Vec3:
    return Vec3(x, y, z, 0)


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
    var s = Suite("scene_characters")
    var w = EmbedWorld(DT, G)
    var floor = w.add_box(v(0, -0.5, 0), v(60, 0.5, 60), 0, True)
    for i in range(30):
        var f = Real(i) / 30
        var sp = CharacterSpec()
        sp.cfg.radius = 0.2 + 0.2 * f
        sp.cfg.half_height = 0.3 + 0.5 * f
        sp.cfg.step_height = 0.1 + 0.3 * f
        sp.cfg.mask = 0xFFFFFFF0 + UInt32(i % 16)
        sp.cfg.max_slides = 2 + i % 5
        sp.move.model = MoveModel.from_code(i % 3).value()
        sp.move.jump_speed = 3 + 4 * f
        sp.move.max_jumps = 1 + i % 3
        sp.climb_height = 2 * f
        sp.slide_angle = 0.7 * Real(i % 2)
        sp.glide_sink = Real(i % 4)
        var h = w.add_character(v(Real(i % 6) * 3, 1.5, Real(i // 6) * 3), sp)
        if i % 5 == 1:
            w.set_persistent(w.entity_of(h), True)
        if i < 4:
            w.set_entity_parent(w.entity_of(h), w.entity_of(floor))
        _ = w.entity_of(h)  # a body gets its entity's number when first asked for, else at the next tick; an import asks for all
    var doc = export_scene(w)
    var x = EmbedWorld(DT, G)
    import_scene(x, scene_from_fields(scene_to_fields(doc)))
    s.check(len(doc.characters) == 30 and same_rows(doc, export_scene(x)), "30 characters, and the scene of the imported world is the same")
    var y = EmbedWorld(DT, G)
    y.load(w.save())
    y.set_solver(w.cfg.iters, w.cfg.substeps)
    var off = 0
    for t in range(200):
        off += Int(x.hash() != y.hash())
        for k in range(30):
            var wish = v(Real((t // 50 + k) % 3) - 1, 0, Real((t // 50 + k) % 5) - 2)
            x.characters[k].set_input(wish, t % 60 < 5)
            y.characters[k].set_input(wish, t % 60 < 5)
        x.physics_tick()
        y.physics_tick()
    s.eqi(off, 0, "through the rows, every tick hashes like the snapshot")

    # ---- instance ---------------------------------------------------------------
    var one = EmbedWorld(DT, G)
    _ = one.add_character(v(1, 0.95, 0))
    var part = export_scene(one)
    x = EmbedWorld(DT, G)
    _ = x.add_box(v(0, -0.5, 0), v(60, 0.5, 60), 0, True)
    var root = x.spawn_entity(-1, v(-20, 0.2, 0), Quat(0.1, 0, 0.1, 0.9899495))
    _ = instantiate(x, part, root)
    x.set_entity_parent(x.entity_of(w_handle(x, 0)), -1)
    x.characters[0].set_input(v(2, 0, 0), False)
    for _ in range(120):
        x.physics_tick()
    var h = w_handle(x, 0)
    s.check(x.character_on_ground(h) and abs(x.state(h).pos[1] - 0.91) < 0.03 and x.state(h).pos[0] > -17
            and abs(x.state(h).rot.rotate(v(0, 1, 0))[1]) > 0.9999, "an instance below a tilted parent stands upright and walks")

    # ---- refused ----------------------------------------------------------------
    var kept = x.hash()
    var n = 0
    var bad = [
        ("character.0.body", "5"), ("character.0.body", "-1"), ("character.0.radius", "0.4"), ("character.0.half_height", "0"),
        ("character.0.move_model", "3"), ("character.0.max_slides", "0"), ("character.0.mask", "-1"), ("character.0.jump_speed", "-2"),
        ("characters.count", "-1"), ("characters.count", "2"), ("body.0.kinematic", "false"),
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
    s.check(n == len(bad) and x.hash() == kept, "bad character rows are refused and change nothing")
    n = 0
    for k in range(3):
        var u = EmbedWorld(DT, G)
        var a = u.add_character(v(0, 2, 0))
        var car = u.add_box(v(5, 1, 0), v(1, 0.5, 1), 1, False)
        if k == 0:
            u.ride(a, car, v(0, 1.4, 0))
        elif k == 1:
            _ = u.characters[0].mover.cc.set_lying(u.scene, v(1, 0, 0))
        else:
            u.characters[0].mover.ladders.append(Ladder(v(0, 0, 0), v(1, 1, 1), v(1, 0, 0), 2))
        try:
            _ = export_scene(u)
        except err:
            n += Int("character of body 0" in String(err))
    s.eqi(n, 3, "one that rides, lies or has ladders is refused by name")
    s.finish()


def w_handle(w: EmbedWorld, k: Int) -> Int64:
    return Int64(w.characters[k].id.slot) | (Int64(w.characters[k].id.gen) << 32)
