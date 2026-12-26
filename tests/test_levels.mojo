# tier: integration
"""ROADMAP 17.97, slice 5: replacing the level of a world.

  1. A -> B -> A with a persistent player (capsule, welded convex hull, a sphere on a ball joint, a mount without a
     body): each world hashes like a new world that loads the same persistent part and gets the same scene, at the
     change and on every one of the 300 ticks after it.
  2. What the old level went through does not matter: another history, the same motion bit for bit.
  3. What stays keeps its data under new handles; every old handle is stale, also after a thousand new bodies.
  4. A persistent entity below something that goes; one asleep on a floor that goes.
  5. Scenes with entities: rows and back, export of an import, below a turned parent.
  6. Bad scenes change nothing.
  7. `LevelDirector`, soft state (fracture, water), and a random run of changes.
"""
from embed.entities import NO_ENTITY
from embed.levels import change_level, instantiate, load_level
from embed.scene_io import (
    BodyKind, SceneBody, SceneDoc, SceneEntity, SceneMember, export_scene, import_scene, scene_diff, scene_from_fields,
    scene_to_fields,
)
from embed.world import EmbedWorld, unpack_body
from gameplay.level_flow import LevelDirector
from gameplay.objectives import ObjectiveLog
from geometry.quat import Quat
from geometry.vec import Real, Vec3, length
from harness.runner import Suite
from physics.contact6 import ContactRule
from physics.joints6 import JointKind
from scheduler.rng import SplitMix64, range_f, range_i

comptime O = Vec3(0, 0, 0, 0)
comptime ONE = Quat(0, 0, 0, 1)


def _world() raises -> EmbedWorld:
    return EmbedWorld(1.0 / 60.0, Vec3(0, -9.81, 0, 0))


def _run(mut w: EmbedWorld, n: Int) raises:
    for _ in range(n):
        _ = w.ticks_due(0.0)
        w.physics_tick()


def _player(mut w: EmbedWorld) raises -> Int64:
    """A capsule with a hull welded on, a sphere hanging from it and a mount without a body; persistent."""
    var body = w.add_capsule(Vec3(0, 3, 0, 0), 0.3, 0.5, 60, False)
    var v = List[Vec3]()
    for p in [Vec3(0, 0, 0, 0), Vec3(0.4, 0, 0, 0), Vec3(0, 0.4, 0, 0), Vec3(0, 0, 0.4, 0), Vec3(0.3, 0.3, 0.3, 0)]:
        v.append(p)
    var pack = w.add_hull(Vec3(0.6, 3.2, 0, 0), v, 4, False)
    var ball = w.add_sphere(Vec3(-0.8, 3, 0, 0), 0.15, 1, False)
    _ = w.add_weld_joint(body, pack, Vec3(0.3, 0, 0, 0), Vec3(-0.4, -0.2, 0, 0))
    _ = w.add_ball_joint(body, ball, Vec3(-0.3, 0.2, 0, 0), Vec3(0.5, 0, 0, 0))
    var e = w.entity_of(body)
    w.set_entity_parent(w.entity_of(pack), e)
    var mount = w.spawn_entity(e, Vec3(0, 0.7, 0, 0), Quat(0, 0.6, 0, 0.8))
    w.set_entity_parent(w.entity_of(ball), mount)
    w.set_user(pack, 77)
    w.set_material(ball, 5)
    w.set_entity_tags(mount, 9)
    w.add_to_group(w.entity_of(ball), e)
    w.set_persistent(e, True)
    return e


def _level_a() raises -> SceneDoc:
    """Floor, a tower, a hinged door, a carousel with a wall that rides on it, a group."""
    var w = _world()
    var floor = w.add_box(Vec3(0, -0.5, 0, 0), Vec3(20, 0.5, 20, 0), 0, True)
    var set_ = w.spawn_entity(NO_ENTITY, Vec3(1, 0, 0, 0), ONE)
    for k in range(6):
        var b = w.add_box(Vec3(3, 0.5 + Real(k), 0, 0), Vec3(0.5, 0.5, 0.5, 0), 2, False)
        w.add_to_group(w.entity_of(b), set_)
        w.set_entity_parent(w.entity_of(b), set_)
    var post = w.add_box(Vec3(-4, 1, 0, 0), Vec3(0.1, 1, 0.1, 0), 0, True)
    var door = w.add_box(Vec3(-3.2, 1, 0, 0), Vec3(0.6, 0.9, 0.05, 0), 5, False)
    _ = w.add_hinge_joint(post, door, Vec3(0.1, 0, 0, 0), Vec3(-0.7, 0, 0, 0), Vec3(0, 1, 0, 0))
    w.set_velocity(door, O, Vec3(0, 2, 0, 0))
    var disc = w.add_box(Vec3(0, 0.6, 6, 0), Vec3(2, 0.1, 2, 0), 50, False)
    w.set_kinematic(disc)
    w.set_velocity(disc, O, Vec3(0, 1, 0, 0))
    var wall = w.add_box(Vec3(1.5, 1.2, 6, 0), Vec3(0.1, 0.5, 1, 0), 0, True)
    w.set_entity_parent(w.entity_of(wall), w.entity_of(disc))
    w.set_entity_tags(w.entity_of(floor), 1 << 63)
    return export_scene(w)


def _level_b() raises -> SceneDoc:
    """A tilted floor and 40 bodies thrown on it."""
    var w = _world()
    var floor = w.add_box(Vec3(0, -0.5, 0, 0), Vec3(20, 0.5, 20, 0), 0, True)
    w.teleport(floor, Vec3(0, -1, 0, 0), Quat(0, 0, 0.05, 0.99875))
    var r = SplitMix64.seeded(5)
    for k in range(40):
        var p = Vec3(range_f(r, -4, 4), range_f(r, 0.5, 9), range_f(r, -4, 4), 0)
        if k % 2 == 0:
            _ = w.add_sphere(p, range_f(r, 0.2, 0.5), 1, False)
        else:
            _ = w.add_box(p, Vec3(range_f(r, 0.2, 0.6), 0.3, 0.3, 0), 1, False)
    return export_scene(w)


def _twin(w: EmbedWorld) raises -> EmbedWorld:
    var out = _world()
    out.load(w.save())
    return out^


def _new_world(old: EmbedWorld, doc: SceneDoc) raises -> EmbedWorld:
    """A new world with the persistent part of `old` and the scene `doc`, made without `change_level`."""
    var part = _twin(old)
    _ = part.clear_level()
    var out = _world()
    out.load(part.save())
    var root = out.spawn_entity(NO_ENTITY, O, ONE)
    _ = instantiate(out, doc, root)
    return out^


def _same_motion(a: EmbedWorld, b: EmbedWorld) raises -> Bool:
    var ha = a.bodies()
    var hb = b.bodies()
    if len(ha) != len(hb):
        return False
    for i in range(len(ha)):
        var x = a.state(ha[i])
        var y = b.state(hb[i])
        for k in range(3):
            if x.pos[k] != y.pos[k] or x.vel[k] != y.vel[k] or x.omega[k] != y.omega[k]:
                return False
        if x.rot.x != y.rot.x or x.rot.y != y.rot.y or x.rot.z != y.rot.z or x.rot.w != y.rot.w:
            return False
    return True


def _rows_same(a: SceneDoc, b: SceneDoc) raises -> Bool:
    return len(scene_diff(scene_to_fields(a), scene_to_fields(b))) == 0


def _refused(mut w: EmbedWorld, doc: SceneDoc, word: String) raises -> Bool:
    """Both entry points raise with `word` in the message and leave the world as it was."""
    var before = w.hash()
    var ok = 0
    try:
        _ = change_level(w, doc)
    except e:
        ok += 1 if word in String(e) else 0
    try:
        _ = instantiate(w, doc)
    except e:
        ok += 1 if word in String(e) else 0
    return ok == 2 and w.hash() == before


def test_there_and_back(mut s: Suite) raises:
    var docs = List[SceneDoc]()
    docs.append(_level_b())
    docs.append(_level_a())
    docs.append(_level_b())
    var w = _world()
    var root = instantiate(w, _level_a())
    _ = root
    var me = _player(w)
    _run(w, 40)
    for k in range(len(docs)):
        var fresh = _new_world(w, docs[k])
        var got = change_level(w, docs[k])
        me = got.kept.entities[me]
        var step = "change " + String(k + 1) + ": "
        s.check(w.hash() == fresh.hash(), step + "the world is the one a new world would be")
        var same = 0
        for _ in range(300):
            _run(w, 1)
            _run(fresh, 1)
            if w.hash() == fresh.hash():
                same += 1
        s.check(same == 300, step + "and on each of the next 300 ticks")
        s.check(w.entity_alive(me) and w.is_persistent(me) and w.entity_alive(got.root), step + "player and level are there")
        s.check(len(w.bodies()) == 3 + len(docs[k].bodies), step + "only the player's bodies and the level's")
        s.check(w.joint_count() == 2 + len(docs[k].joints), step + "and their joints")


def test_history(mut s: Suite) raises:
    var a = _world()
    var b = _world()
    var pa = _player(a)
    var pb = _player(b)
    _ = instantiate(b, _level_a())
    for k in range(30):  # bodies that came and went, in slots before and after
        var h = b.add_box(Vec3(100 + Real(k) * 3, 0, 0, 0), Vec3(1, 1, 1, 0), 1, False)
        if k % 3 != 0:
            b.remove(h)
    _ = b.clear_level()
    var ga = change_level(a, _level_b())
    var gb = change_level(b, _level_b())
    s.check(_same_motion(a, b), "another history before the change, the same world after it")
    _run(a, 200)
    _run(b, 200)
    s.check(_same_motion(a, b), "and the same 200 ticks later")
    _ = pa
    _ = pb
    _ = ga.root
    _ = gb.root


def test_what_stays(mut s: Suite) raises:
    var w = _world()
    var level = instantiate(w, _level_a())
    var me = _player(w)
    var kids = w.entity_children(me)
    var pack = kids[0]
    var mount = kids[1]
    var ball = w.entity_children(mount)[0]
    _run(w, 25)
    w.add_to_group(ball, level[0])  # a group that goes
    w.send_event(ball, 3, 4)
    w.send_event(level[1], 5, 6)
    w.scene.rules.append(ContactRule(unpack_body(w.body_of(ball)).index(), .friction(0.25)))
    w.scene.rules.append(ContactRule(0, .friction(0.75)))  # the level's floor
    var olds = w.entities()
    var old_bodies = w.bodies()
    var before = w.state(w.body_of(pack))
    var tick = w.tick
    var map = w.clear_level()
    s.check(len(w.entities()) == 4 and len(w.bodies()) == 3 and w.joint_count() == 2, "nothing but the player is left")
    s.check(len(map.entities) == 4 and len(map.bodies) == 3, "the map covers everything that stayed")
    var kept = 0
    for j in map.joints:
        kept += 1 if j >= 0 else 0
    s.check(kept == 2 and map.joints[0] == -1 and map.joints[1] == 0 and map.joints[2] == 1, "and the joints")
    var stale = True
    for e in olds:
        stale = stale and not w.entity_alive(e)
    for h in old_bodies:
        stale = stale and not w.is_alive(h)
    s.check(stale, "every handle from before is stale")
    var p = map.entities[pack]
    var after = w.state(w.body_of(p))
    s.check(length(after.pos - before.pos) == 0 and length(after.vel - before.vel) == 0 and length(after.omega - before.omega) == 0, "pose and velocity stay")
    s.check(w.body_of(p) == map.bodies[w_body(olds, old_bodies, pack, map.bodies, w.body_of(p))], "body handles map to the entity's body")
    s.check(len(w.scene.rules) == 1 and w.scene.rules[0].body == unpack_body(w.body_of(map.entities[ball])).index() and w.scene.rules[0].effect == .friction(0.25),
            "a contact rule of a body that stays goes with it, one of the level goes")
    s.check(w.get_user(w.body_of(p)) == 77 and w.get_material(w.body_of(map.entities[ball])) == 5, "host data stays")
    s.check(w.entity_tags(map.entities[mount]) == 9 and w.entity_parent(map.entities[ball]) == map.entities[mount], "tags and parents stay")
    var g = w.entity_groups(map.entities[ball])
    s.check(len(g) == 1 and g[0] == map.entities[me], "the group that stayed, not the one that went")
    var walk = w.entity_events(0)
    var got = 0
    while w.next_event(walk):
        if walk.at == walk.ev.target:
            got += 1
            s.check(walk.ev.target == map.entities[ball] and walk.ev.code == 3 and walk.ev.value == 4, "an event on its way to what stayed arrives")
    s.check(got == 1 and w.tick == tick, "one to what went does not; the tick goes on")
    for _ in range(1000):
        _ = w.entity_of(w.add_sphere(Vec3(0, 50, 0, 0), 0.1, 1, False))
    var alias = 0
    for e in olds:
        alias += 1 if w.entity_alive(e) else 0
    for h in old_bodies:
        alias += 1 if w.is_alive(h) else 0
    s.check(alias == 0, "a thousand bodies later no old handle names a new one")
    var c = _twin(w)
    s.check(c.hash() == w.hash() and c.add_sphere(O, 1, 1, False) == w.add_sphere(O, 1, 1, False), "a loaded world gives out the same handles")

    var empty = _world()
    _ = instantiate(empty, _level_a())
    _ = empty.clear_level()
    s.check(len(empty.bodies()) == 0 and empty.joint_count() == 0 and empty.entity_count() == 0 and not empty.has_groups(), "without anything persistent the world is empty")
    _run(empty, 3)
    _ = empty.clear_level()
    s.check(empty.entity_count() == 0, "clearing an empty world")


def w_body(olds: List[Int64], bodies: List[Int64], e: Int64, map: Dict[Int64, Int64], now: Int64) raises -> Int64:
    """The old handle that maps to `now`."""
    for h in bodies:
        if h in map and map[h] == now:
            return h
    raise Error("no old handle")


def test_below_something_that_goes(mut s: Suite) raises:
    var w = _world()
    var disc = w.add_box(Vec3(0, 0, 0, 0), Vec3(3, 0.1, 3, 0), 50, False)
    w.set_kinematic(disc)
    w.set_velocity(disc, Vec3(1, 0, 0, 0), Vec3(0, 1, 0, 0))
    var chest = w.add_box(Vec3(2, 0.6, 0, 0), Vec3(0.5, 0.5, 0.5, 0), 0, True)
    w.set_entity_parent(w.entity_of(chest), w.entity_of(disc))
    var flag = w.spawn_entity(w.entity_of(disc), Vec3(0, 2, 1, 0), ONE)
    w.set_persistent(w.entity_of(chest), True)
    w.set_persistent(flag, True)
    _run(w, 30)
    var at = w.state(chest).pos
    var up = w.entity_pose(flag).pos
    var map = w.clear_level()
    var c = map.bodies[chest]
    var f = map.entities[flag]
    s.check(length(w.state(c).pos - at) == 0 and length(w.entity_pose(f).pos - up) == 0, "both stay where they were")
    s.check(w.entity_parent(f) == NO_ENTITY and w.scene.bset.is_static(unpack_body(c).index()), "as roots, and the chest static again")
    _run(w, 30)
    s.check(length(w.state(c).pos - at) == 0, "and stay there")

    # inside another persistent one, a mark of its own changes nothing
    var v = _world()
    var a = v.spawn_entity(NO_ENTITY, O, ONE)
    var b = v.spawn_entity(a, Vec3(1, 0, 0, 0), ONE)
    v.set_persistent(a, True)
    v.set_persistent(b, True)
    var m = v.clear_level()
    s.check(v.entity_count() == 2 and v.entity_parent(m.entities[b]) == m.entities[a], "a mark below a mark")
    v.set_persistent(m.entities[a], False)
    var n = v.clear_level()
    s.check(v.entity_count() == 1 and v.entity_pose(n.entities[m.entities[b]]).pos[0] == 1, "the lower one alone")

    var z = _world()
    var ground = z.add_box(Vec3(0, -0.5, 0, 0), Vec3(5, 0.5, 5, 0), 0, True)
    var sleeper = z.add_box(Vec3(0, 0.5, 0, 0), Vec3(0.5, 0.5, 0.5, 0), 1, False)
    z.set_persistent(z.entity_of(sleeper), True)
    _run(z, 200)
    var slept = z.is_sleeping(sleeper)
    var k = z.clear_level().bodies[sleeper]
    _run(z, 30)
    s.check(slept and z.state(k).pos[1] < -0.5, "asleep on a floor that goes, it falls (y " + String(z.state(k).pos[1]) + ")")
    s.check(z.touching_count() == 0 and not z.is_alive(ground), "with no contact left")


def test_scenes(mut s: Suite) raises:
    var a = _level_a()
    var rows = scene_to_fields(a)
    s.check(len(a.entities) == len(a.bodies) + 1 and len(a.members) == 6, "the scene lists its entities and members")
    s.check(_rows_same(scene_from_fields(rows), a), "rows and back")
    var w = _world()
    import_scene(w, a)
    s.check(_rows_same(export_scene(w), a), "export of an import")
    w.remove_joint(0)  # a hinge that has turned cannot be exported (test_scene_joints)
    _run(w, 50)
    var moved = export_scene(w)
    var again = _world()
    import_scene(again, moved)
    s.check(_rows_same(export_scene(again), moved), "also of a world in motion, with a wall carried by a carousel")
    var plain = _level_b()
    s.check(len(plain.entities) == 0, "a scene of plain bodies lists no entities")

    # groups: any order of joining comes back, from both sides
    var r = SplitMix64.seeded(31)
    var ok = 0
    for _ in range(40):
        var g = _world()
        var es = List[Int64]()
        for _ in range(8):
            es.append(g.spawn_entity(NO_ENTITY if len(es) == 0 or range_i(r, 0, 2) == 0 else es[range_i(r, 0, len(es))], O, ONE))
        for _ in range(40):
            var x = es[range_i(r, 0, 8)]
            var y = es[range_i(r, 0, 8)]
            if x == y:
                continue
            if range_i(r, 0, 4) == 0:
                g.remove_from_group(x, y)
            else:
                g.add_to_group(x, y)
        var doc = export_scene(g)
        var h = _world()
        import_scene(h, doc)
        var back = export_scene(h)
        var same = _rows_same(doc, back) and len(doc.entities) == 8
        # doc.entities is the order of ids in `h`; the same walk over `g` gives its handles
        var hs = h.entities()
        var gs = List[Int64]()
        for e in g.entities():
            if g.entity_parent(e) != NO_ENTITY:
                continue
            var todo = List[Int64]()
            todo.append(e)
            while len(todo) > 0:
                var x = todo.pop()
                gs.append(x)
                for c in reversed(g.entity_children(x)):
                    todo.append(c)
        for k in range(8):
            var mg = g.group_members(gs[k])
            var mh = h.group_members(hs[k])
            var tg = g.entity_groups(gs[k])
            var th = h.entity_groups(hs[k])
            same = same and len(mg) == len(mh) and len(tg) == len(th)
            if same:
                for i in range(len(mg)):
                    same = same and gs.index(mg[i]) == hs.index(mh[i])
                for i in range(len(tg)):
                    same = same and gs.index(tg[i]) == hs.index(th[i])
        ok += 1 if same else 0
    s.check(ok == 40, "random groups keep the order of members and of memberships (" + String(ok) + " of 40)")

    # below a parent: at the origin bit for bit, turned within rounding
    var x = _world()
    var root = x.spawn_entity(NO_ENTITY, O, ONE)
    var got = instantiate(x, a, root)
    var y = _world()
    import_scene(y, a)
    s.check(_same_motion(x, y) and x.entity_parent(got[0]) == root, "below a root at the origin the numbers are the scene's")
    var t = _world()
    var turned = t.spawn_entity(NO_ENTITY, Vec3(10, 2, -3, 0), Quat(0, 0.6, 0, 0.8))
    var put = instantiate(t, a, turned)
    var off = Real(0)
    for k in range(len(put)):
        var local = t.entity_pose(turned).local_of(t.entity_pose(put[k]))
        off = max(off, length(local.pos - y.entity_pose(y.entities()[k]).pos))
    s.check(off < 1e-5 and len(put) == len(a.entities), "below a turned parent everything is at its place in the parent's frame")
    var two = instantiate(t, a, turned)
    s.check(len(two) == len(put) and t.joint_count() == 2 * len(a.joints) and two[0] != put[0], "the same scene twice")


def _empty_scene() raises -> SceneDoc:
    return SceneDoc()


def test_bad_scenes(mut s: Suite) raises:
    var w = _world()
    _ = instantiate(w, _level_a())
    _ = _player(w)
    _run(w, 10)
    var good = _level_a()
    var d = good.copy()
    d.entities[1].parent = 1
    s.check(_refused(w, d, "parent"), "its own parent")
    d.entities[1].parent = 5
    s.check(_refused(w, d, "parent"), "a parent that comes later")
    d = good.copy()
    d.entities[0].body = d.entities[2].body
    s.check(_refused(w, d, "another entity"), "two entities with one body")
    d = good.copy()
    _ = d.entities.pop()
    s.check(_refused(w, d, "no entity"), "a body without an entity")
    d = good.copy()
    d.entities[0].body = 99
    s.check(_refused(w, d, "out of range"), "a body that is not there")
    d = good.copy()
    d.entities[0].dim = 2
    d.entities[0].plane = 0
    s.check(_refused(w, d, "entity 0"), "dimension 2, until the 2D world is there")
    d = good.copy()
    d.members.append(d.members[0])
    s.check(_refused(w, d, "twice"), "a member twice")
    d.members[len(d.members) - 1] = SceneMember(0, 0)
    s.check(_refused(w, d, "different"), "a group in itself")
    d = good.copy()
    d.bodies[3].pos = Vec3(Real(0) / Real(0), 0, 0, 0)
    s.check(_refused(w, d, "finite"), "a body at NaN")
    d = good.copy()
    d.version = 2
    s.check(_refused(w, d, "version"), "another version")
    var rows = scene_to_fields(good)
    var refused = False
    for i in range(len(rows)):
        if rows[i].path == "entities.count":
            rows[i].path = "planes.count"
            rows[i].text = "1"
    try:
        _ = scene_from_fields(rows)
    except e:
        refused = "planes" in String(e)
    s.check(refused, "planes are refused, not dropped")
    var gone = w.spawn_entity(NO_ENTITY, O, ONE)
    w.despawn_entity(gone)
    var before = w.hash()
    refused = False
    try:
        _ = instantiate(w, good, gone)
    except:
        refused = True
    s.check(refused and w.hash() == before, "a parent that is gone")
    var got = change_level(w, _empty_scene())
    s.check(len(got.spawned) == 0 and w.entity_alive(got.root) and len(w.bodies()) == 3, "an empty level is a level")
    refused = False
    try:
        import_scene(w, good)
    except:
        refused = True
    s.check(refused, "import_scene still wants an empty world")


def test_director(mut s: Suite) raises:
    var w = _world()
    var me = _player(w)
    var known: List[Int] = [1, 2]
    var d = LevelDirector(known)
    var log = ObjectiveLog()
    d.request(1, Vec3(5, 4, 0, 0), w.tick)
    var cmd = d.take_commands()[0]
    var bad = _level_a()
    bad.bodies[0].mass = -1
    bad.bodies[0].is_static = False
    var before = w.hash()
    var refused = False
    try:
        _ = load_level(w, d, cmd, bad, log)
    except:
        refused = True
    s.check(refused and w.hash() == before and not d.can_save(), "a bad file: the old level stays, the director still loads")
    var got = load_level(w, d, cmd, _level_a(), log)
    me = got.kept.entities[me]
    w.teleport_entity(me, cmd.spawn, ONE)
    s.check(d.can_save() and d.current == 1 and w.entity_pose(me).pos[0] == 5, "a good one: loaded, the player at the spawn point")
    refused = False
    try:
        _ = load_level(w, d, cmd, _level_b(), log)
    except:
        refused = True
    s.check(refused and w.entity_alive(me), "a level nobody asked for")
    w.despawn_entity(got.root)
    var held = 0
    for j in w.scene.joints:
        held += 1 if j.kind != JointKind.broken else 0
    s.check(len(w.bodies()) == 3 and held == 2, "unloading by removing the level's root")


def test_soft_state(mut s: Suite) raises:
    var w = _world()
    var me = _player(w)
    _ = w.add_box(Vec3(0, -0.5, 0, 0), Vec3(20, 0.5, 20, 0), 0, True)
    _ = w.add_fracture_box(Vec3(5, 1, 0, 0), Vec3(0.5, 0.5, 0.5, 0), 8, 3, 1e6, 1000)
    var piece = w.fragment_handle(0)
    w.set_persistent(w.entity_of(piece), True)
    var before = w.hash()
    var refused = False
    try:
        _ = w.clear_level()
    except:
        refused = True
    s.check(refused and w.hash() == before, "a welded fragment cannot stay, and nothing changed")
    w.set_persistent(w.entity_of(piece), False)
    me = w.clear_level().entities[me]
    s.check(len(w.bodies()) == 3 and not w.fracture_on, "the fractured object goes with the level")
    var c = _twin(w)
    _run(w, 20)
    _run(c, 20)
    s.check(w.hash() == c.hash(), "and the world can be saved")
    _ = w.add_water(20, 12, 0.05, 0, 0, 0.5, 0.25, 5)
    _run(w, 3)
    me = w.clear_level().entities[me]
    s.check(not w.water_on and w.entity_alive(me), "so does water")


def test_random_run(mut s: Suite) raises:
    """Levels of random bodies; what is persistent changes at random between them."""
    var r = SplitMix64.seeded(2026)
    var w = _world()
    var ok = 0
    var most = 0
    for _ in range(12):
        var doc = SceneDoc()
        for k in range(range_i(r, 0, 25)):
            var b = SceneBody.empty()
            b.kind = [BodyKind.box, BodyKind.sphere, BodyKind.capsule][range_i(r, 0, 3)]
            b.size = Vec3(range_f(r, 0.2, 0.7), range_f(r, 0.2, 0.7), range_f(r, 0.2, 0.7) if b.kind == .box else 0, 0)
            b.pos = Vec3(range_f(r, -4, 4), range_f(r, 0, 8), range_f(r, -4, 4), 0)
            b.is_static = range_i(r, 0, 5) == 0
            b.mass = 0 if b.is_static else 1
            doc.bodies.append(b^)
            var e = SceneEntity.plain(range_i(r, -1, k), k)
            e.persistent = range_i(r, 0, 12) == 0
            e.tags = r.next_u64() if range_i(r, 0, 3) == 0 else 0
            doc.entities.append(e^)
            if k > 0:
                doc.members.append(SceneMember(k, range_i(r, 0, k)))
        var fresh = _new_world(w, doc)
        _ = change_level(w, doc)
        var same = w.hash() == fresh.hash()
        for _ in range(40):
            _run(w, 1)
            _run(fresh, 1)
            same = same and w.hash() == fresh.hash()
            for e in w.entities():
                if range_i(r, 0, 300) == 0:
                    w.set_persistent(e, not w.is_persistent(e))
                    fresh.set_persistent(e, not fresh.is_persistent(e))
        most = max(most, len(w.bodies()))
        ok += 1 if same else 0
    s.check(ok == 12 and most > 20, "12 random levels, each like a new world for 40 ticks (" + String(ok) + ", most bodies " + String(most) + ")")


def main() raises:
    var s = Suite("levels")
    test_there_and_back(s)
    test_history(s)
    test_what_stays(s)
    test_below_something_that_goes(s)
    test_scenes(s)
    test_bad_scenes(s)
    test_director(s)
    test_soft_state(s)
    test_random_run(s)
    s.finish()
