# tier: integration
"""Hulls, meshes and height fields in a scene, by asset id (ROADMAP 17.97 slice 6, 17.12; design note, "切片 6").

  ordinary     one of each, a kinematic mesh too: world -> scene -> text -> scene -> world has the hash of
               `load(save())` at once and after each of 300 ticks.
  complex      200 hulls of 4 to 60 vertices from 12 assets, turned anyhow and moving, on a turned mesh and rough
               terrain: the same.
  after a run  a kinematic mesh that moved and turned for a second, and the hulls it carried, still are a scene.
  levels       a persistent hull keeps its asset; a scene is added below a turned parent; terrain below one is refused.
  undo         a removed, a moved and a replaced body of each kind come back with their asset.
  refused      an asset that is missing, of another kind, 0 or flat; other contents of one in use; a body that is not its
               asset any more. The world's hash does not change.
"""

from geometry.trig import cos, sin
from embed.levels import change_level, instantiate
from embed.scene_io import (
    body_record, export_scene, import_scene, restore_body, same_shape, SceneBody, SceneDoc, scene_diff,
    scene_from_fields, scene_to_fields,
)
from embed.undo import UndoLog
from embed.world import EmbedWorld, unpack_body
from geometry.quat import Quat
from geometry.vec import Real, Vec3, normalize
from harness.runner import Suite

comptime DT = 1.0 / 60.0
comptime G = Vec3(0, -9.81, 0, 0)
comptime ROCK: UInt64 = 0x9C1D22AA5E0B7F31
comptime RAMP: UInt64 = 0xFFFFFFFFFFFFFFFF
comptime HILLS: UInt64 = 1
comptime STONES: UInt64 = 0x100


struct Rand(Movable):
    var s: UInt64

    def __init__(out self, seed: Int):
        self.s = UInt64(seed) * 104729 + 77

    def next(mut self) -> Real:
        """-1 to 1."""
        self.s = self.s * 6364136223846793005 + 1442695040888963407
        return Real(Float64((self.s >> 33) % 20001) / 10000.0 - 1.0)

    def vec(mut self) -> Vec3:
        var x = self.next()
        var y = self.next()
        return Vec3(x, y, self.next(), 0)

    def turn(mut self) -> Quat:
        return Quat.from_axis_angle(normalize(self.vec() + Vec3(1e-3, 0, 0, 0)), 3.1 * self.next())


def stone(seed: Int, corners: Int) -> List[Vec3]:
    """Points on a stretched ball whose centre is not the origin, so the body's frame is not the asset's."""
    var r = Rand(seed)
    var out = List[Vec3]()
    for _ in range(corners):
        var p = normalize(r.vec() + Vec3(1e-3, 0, 0, 0)) * 0.3
        out.append(Vec3(p[0] * 1.4 + 0.2, p[1] * 0.7 - 0.1, p[2] + 0.05, 0))
    return out^


def sheet(n: Int, cell: Real, rough: Real) -> Tuple[List[Vec3], List[Int]]:
    var r = Rand(n)
    var v = List[Vec3]()
    var t = List[Int]()
    for z in range(n + 1):
        for x in range(n + 1):
            v.append(Vec3((Real(x) - Real(n) / 2) * cell, rough * r.next(), (Real(z) - Real(n) / 2) * cell, 0))
    for z in range(n):
        for x in range(n):
            var o = z * (n + 1) + x
            for k in [o, o + n + 1, o + 1, o + 1, o + n + 1, o + n + 2]:
                t.append(k)
    return (v^, t^)


def hills(n: Int) -> List[Real]:
    var r = Rand(5)
    var out = List[Real]()
    for z in range(n):
        for x in range(n):
            out.append(Real(0.3) * Real(sin(Float64(x) * 0.7) * cos(Float64(z) * 0.5)) + 0.03 * r.next())
    return out^


def define(mut w: EmbedWorld) raises:
    w.define_hull(ROCK, stone(1, 12))
    var m = sheet(8, 1, 0.1)
    w.define_trimesh(RAMP, m[0], m[1])
    w.define_heightfield(HILLS, hills(33), 33, 33, 1, -16, -16)
    for k in range(12):
        w.define_hull(STONES + UInt64(k), stone(100 + k, 4 + k * 5 + Int(k == 11)))


def fresh() raises -> EmbedWorld:
    var w = EmbedWorld(DT, G)
    w.set_solver(6, 4)
    define(w)
    return w^


def rebuilt(w: EmbedWorld) raises -> EmbedWorld:
    """Through the text of the scene."""
    var out = fresh()
    import_scene(out, scene_from_fields(scene_to_fields(export_scene(w))))
    return out^


def follow(mut s: Suite, w: EmbedWorld, ticks: Int, what: String) raises:
    var a = rebuilt(w)
    var b = fresh()
    b.load(w.save())
    s.check(a.hash() == b.hash(), what + ": the world from the scene is the one from the save")
    var first = -1
    for k in range(ticks):
        a.physics_tick()
        b.physics_tick()
        if first < 0 and a.hash() != b.hash():
            first = k
    s.eqi(first, -1, what + ": ...and after each of " + String(ticks) + " ticks")


def refused(mut w: EmbedWorld, doc: SceneDoc, word: String) raises -> Bool:
    var h = w.hash()
    try:
        import_scene(w, doc)
    except e:
        return word in String(e) and w.hash() == h
    return False


def not_a_scene(w: EmbedWorld, word: String) -> Bool:
    try:
        _ = export_scene(w)
    except e:
        return word in String(e)
    return False


def few(mut w: EmbedWorld) raises -> List[Int64]:
    var out = List[Int64]()
    out.append(w.add_asset(HILLS, Vec3(0.5, -1.25, 0.25, 0), Quat.identity(), 0, True))
    out.append(w.add_asset(RAMP, Vec3(3, 1, 0, 0), Quat.from_axis_angle(normalize(Vec3(0.2, 0.3, 1, 0)), 0.4), 0, True))
    out.append(w.add_asset(ROCK, Vec3(3, 4, 0, 0), Quat.from_axis_angle(normalize(Vec3(1, 2, 3, 0)), 1.1), 2.7, False))
    out.append(w.add_asset(ROCK, Vec3(-3, 0.6, 0, 0), Quat.from_axis_angle(normalize(Vec3(3, 1, 0, 0)), 0.6), 0, True))
    out.append(w.add_asset(RAMP, Vec3(-6, 2, 0, 0), Quat.from_axis_angle(normalize(Vec3(0, 1, 0.1, 0)), 0.8), 0, True))
    w.set_kinematic(out[4])
    w.set_velocity(out[4], Vec3(0.3, 0.1, 0, 0), Vec3(0.02, 0.3, 0.01, 0))
    out.append(w.add_asset(ROCK, Vec3(-6, 3.5, 0, 0), Quat.identity(), 1.0 / 3.0, False))
    w.set_velocity(out[2], Vec3(-1, 0, 0.4, 0), Vec3(1, 2, 3, 0))
    w.set_material(out[2], 7)
    w.set_user(out[5], 99)
    return out^


def main() raises:
    var s = Suite("scene_assets")

    # ---- ordinary
    var w = fresh()
    var hs = few(w)
    var rows = scene_to_fields(export_scene(w))
    var named = 0
    for r in rows:
        named += Int(r.path.endswith(".asset") and r.text == "@9c1d22aa5e0b7f31")
    s.eqi(named, 3, "the rock's id is in the rows of its three bodies")
    follow(s, w, 300, "one of each")
    s.check(Float64(w.scene.bset.bodies[unpack_body(hs[5]).index()].inertia.mass) == Float64(Real(1.0 / 3.0)), "the mass is the one given, to the bit")

    # ---- complex
    var c = fresh()
    _ = c.add_asset(HILLS, Vec3(0, 0, 0, 0), Quat.identity(), 0, True)
    _ = c.add_asset(RAMP, Vec3(1, 1.5, 1, 0), Quat.from_axis_angle(normalize(Vec3(1, 0.4, 0.3, 0)), 0.35), 0, True)
    var r = Rand(9)
    for k in range(200):
        var at = Vec3(r.next() * 6, 2.5 + Real(k) * 0.05, r.next() * 6, 0)
        var h = c.add_asset(STONES + UInt64(k % 12), at, r.turn(), 0.2 + 3 * abs(r.next()), False)
        c.set_velocity(h, r.vec() * 4, r.vec() * 6)
    follow(s, c, 300, "200 hulls")

    # ---- after a run: the pose of everything is new, the assets are not
    for _ in range(60):
        w.physics_tick()
    var a = scene_to_fields(export_scene(w))
    var again = rebuilt(w)
    s.eqi(len(scene_diff(a, scene_to_fields(export_scene(again)))), 0, "after 60 ticks: the scene of the scene's world is the same")
    var slot = unpack_body(hs[4]).index()
    ref was = w.scene.colliders.meshes[w.scene.colliders.mesh_id[slot]]
    ref now = again.scene.colliders.meshes[again.scene.colliders.mesh_id[slot]]
    s.check(was.v == now.v, "...and the mesh that moved is where it was, to the bit")

    # ---- levels
    var level = export_scene(w)
    var game = fresh()
    var hero = game.add_asset(ROCK, Vec3(0, 9, 0, 0), Quat.identity(), 5, False)
    var he = game.entity_of(hero)
    game.set_persistent(he, True)
    var change = change_level(game, level)
    s.eqi(len(change.spawned), 6, "a level of assets")
    s.check(game.get_asset(change.kept.bodies[hero]) == ROCK, "a persistent hull keeps its asset")
    var saved = game.save()
    var other = fresh()
    other.load(saved)
    s.check(other.hash() == game.hash() and other.get_asset(change.kept.bodies[hero]) == ROCK, "...and so does its save")
    var before = game.hash()
    var lost = level.copy()
    lost.bodies[2].asset = 0xABC
    var stayed = False
    try:
        _ = change_level(game, lost)
    except e:
        stayed = "@0000000000000abc" in String(e) and game.hash() == before
    s.check(stayed, "a level with an asset that is not there is refused, and the old one stays")
    var turned = game.spawn_entity(-1, Vec3(1, 2, 3, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), 0.5))
    before = game.hash()
    stayed = False
    try:
        _ = instantiate(game, level, turned)
    except e:
        stayed = "turned" in String(e) and game.hash() == before
    s.check(stayed, "terrain below a turned parent is refused")
    var parts = level.copy()
    parts.entities.clear()
    parts.members.clear()
    _ = parts.bodies.pop(0)
    var made = instantiate(game, parts, turned)
    s.eqi(len(made), 5, "the rest of the scene below it")
    s.eqi(len(export_scene(game).bodies), 12, "...is a scene again")
    var up = game.spawn_entity(-1, Vec3(1, 2, 3, 0), Quat.identity())
    var ground = SceneDoc()
    ground.bodies.append(level.bodies[0].copy())
    var g = instantiate(game, ground, up)
    s.eqi(len(g), 1, "terrain below a parent that is not turned")
    s.eqi(len(export_scene(game).bodies), 13, "...is in the scene, where the parent puts it")

    # ---- undo
    var e = fresh()
    var eh = few(e)
    var h0 = e.hash()
    for k in range(len(eh)):
        e = fresh()
        eh = few(e)
        var log = UndoLog()
        var rec = body_record(e, eh[k])
        log.begin(e, "delete")
        log.touch(e, eh[k])
        e.remove(eh[k])
        log.commit(e)
        var gone = e.hash()
        s.check(gone != h0, "body " + String(k) + " is gone")
        s.check(log.undo(e) and e.hash() == h0 and e.get_asset(eh[k]) == rec.asset, "...and back, with its asset")
        s.check(log.redo(e) and e.hash() == gone and log.undo(e) and e.hash() == h0, "...again")
        e.remove(eh[k])
        restore_body(e, eh[k], rec)
        s.eqi(len(scene_diff(rows, scene_to_fields(export_scene(e)))), 0, "...and back from its record")
    e = fresh()
    eh = few(e)
    var moved = body_record(e, eh[1])
    moved.pos[1] += 1
    s.check(not same_shape(moved, body_record(e, eh[1])), "a mesh elsewhere is another shape: its vertices are the world's")

    # ---- refused
    var x = fresh()
    var good = export_scene(w)
    var bad = good.copy()
    bad.bodies[2].asset = 0
    s.check(refused(x, bad, "needs the id"), "a hull with id 0")
    bad = good.copy()
    bad.bodies[2].asset = RAMP
    s.check(refused(x, bad, "is a mesh, not a hull"), "a hull whose asset is a mesh")
    bad = good.copy()
    bad.bodies[2].asset = 12345
    s.check(refused(x, bad, "@0000000000003039 is not defined"), "an asset that is not there, by name")
    bad = good.copy()
    bad.bodies[1].is_static = False
    bad.bodies[1].mass = 1
    s.check(refused(x, bad, "static or kinematic"), "a dynamic mesh")
    bad = good.copy()
    bad.bodies[0].rot = Quat.from_axis_angle(Vec3(0, 1, 0, 0), 0.1)
    s.check(refused(x, bad, "cannot be turned"), "turned terrain")
    bad = good.copy()
    bad.bodies[0].is_static = False
    bad.bodies[0].kinematic = True
    bad.bodies[0].mass = 1
    s.check(refused(x, bad, "must be static"), "terrain that moves")
    bad = SceneDoc()
    bad.bodies.append(SceneBody.empty())
    bad.bodies[0].asset = ROCK
    s.check(refused(x, bad, "has no asset"), "a box with an asset")
    for text in ["9c1d22aa5e0b7f31", "@9C1D22AA5E0B7F31", "@9c1d22aa5e0b7f3", "@9c1d22aa5e0b7f311", "@9c1d22aa5e0b7f3g", "@", ""]:
        var t = rows.copy()
        for k in range(len(t)):
            if t[k].path == "body.2.asset":
                t[k].text = String(text)
        var named_it = False
        try:
            _ = scene_from_fields(t)
        except err:
            named_it = "body.2.asset" in String(err)
        s.check(named_it, "the id `" + String(text) + "` is refused")

    var n = 0
    var flat: List[Vec3] = [Vec3(0, 0, 0, 0), Vec3(1, 0, 0, 0), Vec3(0, 0, 1, 0), Vec3(1, 0, 1, 0)]
    try:
        x.define_hull(7, flat)
    except err:
        n += Int("no volume" in String(err))
    try:
        x.define_hull(0, stone(1, 12))
    except err:
        n += Int("id 0" in String(err))
    try:
        _ = x.add_asset(7, Vec3(0), Quat.identity(), 1, False)
    except err:
        n += Int("not defined" in String(err))
    try:
        _ = x.add_asset(RAMP, Vec3(0), Quat.identity(), 1, False)
    except err:
        n += Int("must be static" in String(err))
    try:
        _ = x.add_asset(HILLS, Vec3(0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), 1), 1, True)
    except err:
        n += Int("turned" in String(err))
    s.eqi(n, 5, "a flat hull, id 0, an undefined id, a dynamic mesh and turned terrain")
    s.eqi(len(x.scene.bset), 0, "...made no body")
    w.define_hull(ROCK, stone(1, 12))
    var kept = False
    try:
        w.define_hull(ROCK, stone(2, 12))
    except err:
        kept = "a body is made of it" in String(err)
    s.check(kept, "an asset in use cannot get other contents, the same ones are fine")
    x.define_hull(ROCK, stone(2, 12))
    import_scene(x, good)
    s.eqi(len(x.scene.bset), 6, "one that is not in use can")

    var y = fresh()
    var yh = few(y)
    _ = y.scene.deform_heightfield(unpack_body(yh[0]), 0, 0, 3, -0.5)
    s.check(not_a_scene(y, "is not the shape in @0000000000000001"), "dug terrain is not its asset")
    y = fresh()
    yh = few(y)
    y.scene.set_triangle_materials(unpack_body(yh[1]), List[Int](length=128, fill=3))
    s.check(not_a_scene(y, "is not the shape in @ffffffffffffffff"), "nor is a mesh with triangle materials")
    y = fresh()
    yh = few(y)
    y.teleport(yh[1], Vec3(0, 5, 0, 0), Quat.identity())
    var z = fresh()
    import_scene(z, export_scene(y))
    s.check(z.scene.colliders.meshes[0].v == y.scene.colliders.meshes[0].v, "a static mesh that was put elsewhere is (#458)")
    y = EmbedWorld(DT, G)
    y.set_solver(6, 4)  # the host's, not in a save, like a material id
    y.load(w.save())
    y.set_material(hs[2], 7)
    s.check(not_a_scene(y, "no definition"), "nor anything in a world without the table")
    define(y)
    s.eqi(len(scene_diff(scene_to_fields(export_scene(y)), scene_to_fields(good))), 0, "...until it is defined")
    y = fresh()
    _ = y.add_hull(Vec3(0), stone(1, 12), 1, False)
    s.check(not_a_scene(y, "add_asset"), "a hull without an asset is refused, and the message says what to do")

    # a save cut or changed in the asset part
    var blob = w.save()
    var good_hash = w.hash()
    var caught = 0
    var tries = 0
    for cut in range(1, 17):
        var short = List[UInt8]()
        for k in range(len(blob) - cut):
            short.append(blob[k])
        var z = fresh()
        tries += 1
        try:
            z.load(short)
        except:
            caught += 1
    s.eqi(caught, tries, "a save that ends inside the asset part is refused")
    s.check(w.hash() == good_hash, "...and saving changes nothing")
    s.finish()
