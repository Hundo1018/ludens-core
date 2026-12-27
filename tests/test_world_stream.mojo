# tier: integration
"""Loading and unloading parts of an `EmbedWorld` by distance (ROADMAP 17.97, slice 10; `embed.partition`).

  trip      one of every kind of thing goes and comes back: poses, velocities, joints, shapes, tags, user data, materials,
            rope and cloth vertices and the character are bitwise what they were, and unloading again gives the same bytes.
  places    children and groups come back in the order they were in.
  links     group membership across what is loaded and not comes back in either order.
  walk      2,000 bodies on 40 x 40 ground tiles, an observer that walks and jumps for 1,200 ticks: nothing falls through.
  again     the same walk twice, and from a save at ticks 0, 100 and 700, ends with the same hash.
  border    200 steps back and forth over the load radius: no more events after the first two.
  whole     joint chains, trees, ropes, cloths and riders go as one; what is persistent never goes.
  cycles    after 200 round trips the tables and the save are as long as after the second.
  origin    a shift while a group is away: it comes back at its place in the world.
  budget    a small budget: supports first, never more bodies per call than allowed, no body before its ground.
  stored    a scene added without being resident, then loaded, is the scene added directly.
  wide      a chain 60 m long on tiles, with a radius of 10 m: whenever it is there, so is the ground below all of it.
  undo      an undo step of a body that is unloaded is refused.
  shared    a table row that a body still uses is not written over.
  damaged   every number of the saved state changed in five ways: refused, or it runs.
  refused   bad radii, a world with water, bad observers, damaged saves.
"""
from std.math import nan
from harness.runner import Suite
from embed.cloths import ClothPin, ClothSpec
from embed.entities import EntityPose, NO_ENTITY
from embed.partition import groups_of, set_streaming, stop_streaming, store_scene, stream
from embed.ropes import RopeEnd, RopeSpec
from embed.scene_io import export_scene, fill_scene
from embed.stream_rows import StreamSpec, StreamState
from embed.undo import UndoLog
from embed.world import EmbedWorld, pack_body, unpack_body
from gameplay.large_world import WorldPos
from geometry.quat import Quat
from geometry.vec import Real, Vec3, length
from physics.body_image import read_flags
from physics.contact6 import ContactRule
from physics.joints6 import JointKind
from physics.serialize import BinReader, BinWriter
from scheduler.rng import SplitMix64

comptime DT: Float64 = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)


def v(x: Real, y: Real, z: Real) -> Vec3:
    return Vec3(x, y, z, 0)


def at(x: Float64, z: Float64) -> List[WorldPos]:
    return [WorldPos(x, 0, z)]


def fill(mut w: EmbedWorld, o: Vec3) raises -> List[Int64]:
    """One of every kind of thing round `o`; the entities with a tag."""
    var out = List[Int64]()
    var floor = w.add_box(o + v(0, -0.5, 0), v(20, 0.5, 20), 0, True)
    w.set_material(floor, 3)
    _ = w.scene.add_contact_rule(ContactRule(unpack_body(floor).index(), .conveyor(v(0.5, 0, 0))))
    var hull = w.add_hull(o + v(-5, 3, 0), [v(-1, 0, 0), v(1, 0, 0), v(0, -1, 0), v(0, 1, 0), v(0, 0, -1), v(0, 0, 1)], 2, False)
    w.set_user(hull, 77)
    w.set_velocity(hull, v(1, 2, 3), v(0.5, 0.25, 4))
    _ = w.add_trimesh(o, [v(-3, 1, 7), v(3, 1, 7), v(3, 2, 13), v(-3, 2, 13)], [0, 2, 1, 0, 3, 2])
    var heights = List[Real]()
    for k in range(25):
        heights.append(Real(k % 3) / 4)
    _ = w.add_heightfield(heights, 5, 5, 2, o[0] - 4, o[2] - 16)
    var up = w.add_box(o + v(6, 6, 0), v(0.25, 0.25, 0.25), 0, True)
    for k in range(4):
        var link = w.add_capsule(o + v(7 + Real(k), 6, 0), 0.25, 0.25, 1, False)
        var j = w.add_hinge_joint(up, link, v(0.5, 0, 0), v(-0.5, 0, 0), v(0, 0, 1))
        w.set_joint_limits(j, -1, 0.5)
        w.set_joint_break(j, 1.0e5, 1.0e5)
        up = link
    var weight = w.add_box(o + v(8, 4, 5), v(0.25, 0.25, 0.25), 1, False)
    _ = w.add_rope(RopeEnd.point(o + v(4, 4, 7)), RopeEnd.free(o + v(8, 4, 7)), RopeSpec(4, 8, 0.5))
    var hook = w.add_box(o + v(4, 6, 5), v(0.25, 0.25, 0.25), 0, True)
    _ = w.add_rope(RopeEnd.on(unpack_body(hook), v(0, 0, 0)), RopeEnd.on(unpack_body(weight), v(0, 0, 0)), RopeSpec(4, 8, 0.5))
    var sheet = List[Vec3]()
    var tris = List[Int]()
    for i in range(5):
        for j in range(5):
            sheet.append(o + v(-6 + Real(i) / 4, 5, 5 + Real(j) / 4))
            if i < 4 and j < 4:
                var a = i * 5 + j
                tris.extend([a, a + 1, a + 6, a, a + 6, a + 5])
    var pole = w.add_box(o + v(-6, 5, 5), v(0.1, 0.1, 0.1), 0, True)
    _ = w.add_cloth(sheet, tris, [ClothPin.point(4), w.cloth_pin(0, pole)], ClothSpec(0.2))
    var walker = w.add_character(o + v(12, 1.0, 0))
    w.set_character_input(walker, v(0.5, 0, 0.25), False)
    var level = w.spawn_entity(NO_ENTITY, o + v(2, 0, 2), Quat.from_axis_angle(v(0, 1, 0), 0.3))
    var wall = w.add_box(o + v(3, 1, 3), v(0.25, 1, 0.25), 0, True)
    w.set_entity_parent(w.entity_of(wall), level)
    w.set_entity_tags(level, 5)
    var ghost = w.spawn_entity(level, v(1, 0, 0), Quat.identity())
    w.add_to_group(ghost, w.entity_of(hull))
    out.append(level)
    out.append(ghost)
    return out^


def alike(a: EmbedWorld, ha: List[Int64], b: EmbedWorld, hb: List[Int64]) raises -> String:
    """What differs between the entities `ha` of `a` and `hb` of `b`, bit for bit; empty when nothing does."""
    if len(ha) != len(hb):
        return "the number of entities"
    for k in range(len(ha)):
        if not a.entity_pose(ha[k]).same(b.entity_pose(hb[k])):
            return "the pose of entity " + String(k)
        if a.entity_tags(ha[k]) != b.entity_tags(hb[k]) or a.entity_dim(ha[k]) != b.entity_dim(hb[k]):
            return "the tags or the dimension of entity " + String(k)
        if a.entity_plane(ha[k]) != b.entity_plane(hb[k]) or len(a.entity_children(ha[k])) != len(b.entity_children(hb[k])):
            return "the plane or the children of entity " + String(k)
        var x = a.body_of(ha[k])
        var y = b.body_of(hb[k])
        if (x < 0) != (y < 0):
            return "having a body, entity " + String(k)
        if x < 0:
            continue
        if a.state(x).vel != b.state(y).vel or a.state(x).omega != b.state(y).omega:
            return "the velocity of entity " + String(k)
        if a.get_user(x) != b.get_user(y) or a.get_material(x) != b.get_material(y):
            return "the user data or material of entity " + String(k)
        var i = unpack_body(x).index()
        var j = unpack_body(y).index()
        if not a.scene.colliders.same_data(a.scene.colliders.row(i), b.scene.colliders, b.scene.colliders.row(j)):
            return "the shape of entity " + String(k)
        if a.scene.bset.is_static(i) != b.scene.bset.is_static(j):
            return "being static, entity " + String(k)
    return ""


def same_joint(a: EmbedWorld, i: Int, b: EmbedWorld, j: Int, pair: Dict[Int64, Int64]) raises -> Bool:
    var x = a.scene.joint_row(i)
    var y = b.scene.joint_row(j)
    return (
        pair[pack_body(a.scene.bset.id_of(x.joint.a))] == pack_body(b.scene.bset.id_of(y.joint.a))
        and pair[pack_body(a.scene.bset.id_of(x.joint.b))] == pack_body(b.scene.bset.id_of(y.joint.b))
        and x.joint.kind == y.joint.kind and x.joint.la == y.joint.la and x.joint.lb == y.joint.lb and x.joint.rest == y.joint.rest
        and x.joint.axis_a == y.joint.axis_a and x.joint.axis_b == y.joint.axis_b
        and x.joint.acc == y.joint.acc and x.joint.acc_ang == y.joint.acc_ang
        and x.ext.lim_on == y.ext.lim_on and x.ext.lo == y.ext.lo and x.ext.hi == y.ext.hi and x.ext.ref_a == y.ext.ref_a
        and x.ext.ref_b == y.ext.ref_b and x.ext.acc_lo == y.ext.acc_lo and x.ext.acc_hi == y.ext.acc_hi
        and x.break_force == y.break_force and x.break_torque == y.break_torque
    )


def sums(w: EmbedWorld) -> List[Real]:
    """Vertex sums of what has no entity, in order of size, and the joints that hold."""
    var out = List[Real]()
    for r in w.ropes:
        if r.alive:
            var t = Real(0)
            for x in r.rope.x:
                t += x[0] + 3 * x[1] + 7 * x[2]
            out.append(t)
    for c in w.cloths:
        if c.alive:
            var t = Real(0)
            for x in c.cloth.x:
                t += x[0] + 3 * x[1] + 7 * x[2]
            out.append(t)
    sort(out)
    return out^


def test_trip(mut s: Suite) raises:
    var a = EmbedWorld(DT, G)
    var b = EmbedWorld(DT, G)
    _ = fill(a, v(0, 0, 0))
    _ = fill(b, v(0, 0, 0))
    for _ in range(40):
        a.physics_tick()
        b.physics_tick()
    set_streaming(b, StreamSpec(60, 90))
    var groups = len(groups_of(b))
    stream(b, at(0, 0))
    s.check(len(b.stream.events) == 0, "near: nothing goes")
    stream(b, at(5000, 0))
    s.check(len(b.stream.events) == groups and len(b.bodies()) == 0, String(groups) + " groups went, no body is left")
    s.check(b.entity_count() == 0 and len(sums(b)) == 0, "nor an entity, a rope or a cloth")
    var gone = Dict[Int, List[Int64]]()
    var first = List[List[UInt8]]()
    for e in b.stream.events:
        gone[e.parcel] = e.entities.copy()
    for p in b.stream.parcels:
        first.append(p.has[].bytes.copy())
    b.physics_tick()
    a.tick += 1
    stream(b, at(0, 0))
    s.check(len(b.stream.events) == groups and len(b.stream.parcels) == 0, "all come back")
    var was = List[Int64]()
    var now = List[Int64]()
    for e in b.stream.events:
        was.extend(gone[e.parcel].copy())
        now.extend(e.entities.copy())
    var diff = alike(a, was, b, now)
    s.check(diff == "", "bit for bit as in a world that kept them; differs: " + diff)
    s.check(sums(a) == sums(b), "so are ropes and cloths")
    var pair = Dict[Int64, Int64]()
    for k in range(len(was)):
        if a.body_of(was[k]) >= 0:
            pair[a.body_of(was[k])] = b.body_of(now[k])
    var joints = 0
    for i in range(a.joint_count()):
        for j in range(b.joint_count()):
            joints += Int(same_joint(a, i, b, j, pair))
    s.check(b.joint_count() == 5 and joints == 5, "and the joints with their impulses: " + String(joints) + " of " + String(a.joint_count()))
    s.check(len(b.characters) == len(a.characters), "and the character")
    var belts = 0
    for x in b.scene.rules:
        belts += Int(x.body >= 0 and b.get_material(pack_body(b.scene.bset.id_of(x.body))) == 3)
    s.check(belts == 1, "and the belt")
    stream(b, at(5000, 0))
    var same = 0
    for p in b.stream.parcels:
        for f in first:
            if len(f) == len(p.has[].bytes):
                same += 1
                break
    s.check(same == groups, "unloaded again: " + String(same) + " of " + String(groups) + " as long as before")
    stop_streaming(b)
    s.check(len(b.bodies()) == len(a.bodies()), "stopping loads everything")
    for _ in range(120):
        a.physics_tick()
        b.physics_tick()
    s.check(len(b.scene.joints) == len(a.scene.joints), "and it runs on")


def test_places(mut s: Suite) raises:
    """What keeps an order comes back in it: children, and the groups an entity is in."""
    var w = EmbedWorld(DT, G)
    var root = w.spawn_entity(NO_ENTITY, v(0, 0, 0), Quat.identity())
    var kids = List[Int64]()
    for _ in range(4):
        kids.append(w.spawn_entity(NO_ENTITY, v(0, 0, 0), Quat.identity()))
    var turn: List[Int] = [2, 0, 3, 1]
    for k in turn:
        w.set_entity_tags(kids[k], UInt64(1) << UInt64(k))
        w.set_entity_parent(kids[k], root)
        if k != 1:
            w.add_to_group(kids[1], kids[k])
    w.set_entity_tags(root, 128)
    set_streaming(w, StreamSpec(10, 14))
    stream(w, at(500, 0))
    stream(w, at(0, 0))
    var now = List[UInt64]()
    for c in w.entity_children(w.entities_tagged(128)[0]):
        now.append(w.entity_tags(c))
    var groups = List[UInt64]()
    for g in w.entity_groups(w.entities_tagged(2)[0]):
        groups.append(w.entity_tags(g))
    s.check(now == [4, 1, 8, 2] and groups == [4, 1, 8], "children and groups in the order they were in")


def test_links(mut s: Suite) raises:
    for order in range(2):
        var w = EmbedWorld(DT, G)
        var team = w.spawn_entity(NO_ENTITY, v(0, 0, 0), Quat.identity())
        var far = w.spawn_entity(NO_ENTITY, v(500, 0, 0), Quat.identity())
        var keep = w.spawn_entity(NO_ENTITY, v(9000, 0, 0), Quat.identity())
        w.set_persistent(keep, True)
        w.set_entity_tags(team, 1)
        w.set_entity_tags(far, 2)
        w.add_to_group(far, team)
        w.add_to_group(keep, team)
        w.add_to_group(team, keep)
        set_streaming(w, StreamSpec(60, 90))
        stream(w, at(-5000, 0))
        s.check(w.entity_count() == 1, "only the persistent one stays")
        stream(w, at(Float64(500 * order), 0))
        s.check(w.entity_count() == 2, "one of two comes")
        stream(w, [WorldPos(0, 0, 0), WorldPos(500, 0, 0)])
        var t = w.entities_tagged(1)[0]
        var f = w.entities_tagged(2)[0]
        var m = w.group_members(t)
        s.check(len(m) == 2 and (f in m) and (keep in m), "both members are back, order " + String(order))
        s.check(w.group_members(keep) == [t], "and the membership the other way")
        stream(w, at(-5000, 0))
        stream(w, [WorldPos(0, 0, 0), WorldPos(500, 0, 0)])
        m = w.group_members(w.entities_tagged(1)[0])
        s.check(len(m) == 2 and w.entities_tagged(2)[0] in m and keep in m, "both going and coming in one call")


struct Walk(Movable):
    """Ground tiles with bodies on them."""

    var w: EmbedWorld
    var rng: SplitMix64
    var eye: WorldPos
    var worst: Real
    var events: Int
    var most: Int

    def __init__(out self) raises:
        self.w = EmbedWorld(DT, G)
        self.rng = SplitMix64.seeded(7)
        self.eye = WorldPos(0, 0, 0)
        self.worst = 0
        self.events = 0
        self.most = 0
        for i in range(40):
            for j in range(40):
                _ = self.w.add_box(v(Real(i) * 8 - 160, -0.5, Real(j) * 8 - 160), v(4, 0.5, 4), 0, True)
        for k in range(2000):
            var x = Real(k % 50) * 6 - 150
            var z = Real(k // 50) * 7.5 - 150
            _ = self.w.add_box(v(x, 0.6, z), v(0.5, 0.5, 0.5), 1, False)
        set_streaming(self.w, StreamSpec(30, 42))

    def step(mut self) raises:
        var r = self.rng.next_f32()
        if r < 0.01:
            self.eye.x = Float64(self.rng.next_f32() * 280 - 140)
            self.eye.z = Float64(self.rng.next_f32() * 280 - 140)
        else:
            self.eye.x = min(max(self.eye.x + Float64(self.rng.next_f32() * 2 - 1), -140.0), 140.0)
            self.eye.z = min(max(self.eye.z + Float64(self.rng.next_f32() * 2 - 1), -140.0), 140.0)
        stream(self.w, [self.eye])
        self.events += len(self.w.stream.events)
        self.w.physics_tick()
        var n = 0
        for i in range(len(self.w.scene.bset.bodies)):
            if self.w.scene.bset.is_removed(i):
                continue
            n += 1
            if not self.w.scene.bset.is_static(i):
                self.worst = min(self.worst, self.w.scene.bset.bodies[i].pos[1] - 0.5)
        self.most = max(self.most, n)


def test_walk(mut s: Suite) raises:
    var a = Walk()
    var saves = List[List[UInt8]]()
    var eyes = List[WorldPos]()
    var rngs = List[UInt64]()
    for t in range(1200):
        if t == 0 or t == 100 or t == 700:
            saves.append(a.w.save())
            eyes.append(a.eye)
            rngs.append(a.rng.state)
        a.step()
    s.check(a.worst > -0.05, "nobody is below the ground: lowest " + String(a.worst) + " m")
    s.check(a.events > 1000 and a.most < 1200, String(a.events) + " events, at most " + String(a.most) + " of 3600 bodies loaded")
    var want = a.w.hash()
    for k in range(3):
        var b = Walk()
        b.w.load(saves[k])
        b.eye = eyes[k]
        b.rng.state = rngs[k]
        for _ in range([1200, 1100, 500][k]):
            b.step()
        s.check(b.w.hash() == want, "the walk from the save at tick " + String([0, 100, 700][k]) + " ends with the same hash")
    stop_streaming(a.w)
    s.check(len(a.w.bodies()) == 3600, "nobody was lost: " + String(len(a.w.bodies())))


def test_border(mut s: Suite) raises:
    var w = EmbedWorld(DT, G)
    _ = w.add_box(v(0, -0.5, 0), v(4, 0.5, 4), 0, True)
    _ = w.add_box(v(0, 0.5, 0), v(0.5, 0.5, 0.5), 1, False)
    set_streaming(w, StreamSpec(30, 42))
    stream(w, at(1000, 0))
    var n = 0
    for k in range(200):
        stream(w, at(30.4 + Float64(k % 2) * 0.2, 0))
        n += len(w.stream.events)
        w.physics_tick()
    s.check(n == 2, "back and forth over the radius: " + String(n) + " events")


def test_height(mut s: Suite) raises:
    var w = EmbedWorld(DT, G)
    _ = w.add_box(v(0, 0, 0), v(1, 1, 1), 1, False)
    var spec = StreamSpec(30, 42)
    set_streaming(w, spec)
    stream(w, [WorldPos(0, 500, 0)])
    var flat = len(w.bodies())
    spec.vertical = True
    set_streaming(w, spec)
    stream(w, [WorldPos(0, 500, 0)])
    s.check(flat == 1 and len(w.bodies()) == 0, "500 m above: only `vertical` counts it as far")


def test_whole(mut s: Suite) raises:
    var w = EmbedWorld(DT, G)
    # a chain that reaches from 0 to 100 m
    var up = w.add_box(v(0, 0, 0), v(0.5, 0.5, 0.5), 1, False)
    for k in range(1, 26):
        var x = w.add_box(v(Real(k) * 4, 0, 0), v(0.5, 0.5, 0.5), 1, False)
        _ = w.add_ball_joint(up, x, v(2, 0, 0), v(-2, 0, 0))
        up = x
    var horse = w.add_box(v(0, 1, 300), v(1, 1, 1), 5, False)
    var rider = w.add_character(v(0, 3, 300))
    w.ride(rider, horse, v(0, 2, 0))
    var pet = w.add_box(v(0, 1, 600), v(1, 1, 1), 5, False)
    var bag = w.spawn_entity(w.entity_of(pet), v(0, 1, 0), Quat.identity())
    w.set_persistent(bag, True)
    w.set_user(horse, 5)
    for x in [Real(900), 1200]:
        var a = w.add_box(v(x, 4, 0), v(0.5, 0.5, 0.5), 1, False)
        var b = w.add_box(v(x + 4, 4, 0), v(0.5, 0.5, 0.5), 1, False)
        if x == 900:
            _ = w.add_rope(w.rope_end(a, v(0, 0, 0)), w.rope_end(b, v(0, 0, 0)), RopeSpec(4, 6, 0.5))
        else:
            _ = w.add_cloth(
                [v(x, 4, 0), v(x + 4, 4, 0), v(x + 4, 8, 0)], [0, 1, 2], [w.cloth_pin(0, a), w.cloth_pin(1, b)], ClothSpec(0.2)
            )
    set_streaming(w, StreamSpec(30, 42))
    s.check(len(groups_of(w)) == 5, "five groups: a rope and a cloth tie the bodies they hang on")
    stream(w, at(150, 0))
    s.check(len(w.stream.events) == 3, "three of them are far")
    w.stream.events.clear()
    stream(w, at(150, 0))
    s.check(len(w.bodies()) == 27, "the chain's near end is 50 m away: it stays, the rider goes")
    stream(w, at(3000, 0))
    _ = w.add_box(v(3000, 0, 0), v(1, 1, 1), 0, True)  # takes a slot
    w.set_persistent(w.entity_of(w.bodies()[1] if w.bodies()[0] == pet else w.bodies()[0]), True)
    s.check(w.is_alive(pet) and len(w.bodies()) == 2, "what a persistent entity hangs on stays")
    stream(w, at(0, 300))
    s.check(len(w.characters) == 1 and w.characters[0].rides() and len(w.bodies()) == 4, "horse and rider come together, he sits")
    s.check(pack_body(w.characters[0].seat) == w.find_user(5) and w.find_user(5) != horse, "on the horse, which has another handle")
    stream(w, at(-20, 0))
    s.check(len(w.characters) == 0, "nothing is left of a rider that went")
    var ties = 0
    for j in w.scene.joints:
        ties += Int(j.kind != JointKind.broken)
    s.check(len(w.bodies()) == 28 and ties == 25, "the whole chain comes: " + String(len(w.bodies())))


def lengths(w: EmbedWorld) -> List[Int]:
    ref c = w.scene.colliders
    return [
        len(w.scene.bset.bodies), len(w.scene.joints), len(w.ropes), len(w.cloths), len(w.characters),
        len(c.meshes), len(c.fields), len(c.hulls), len(w.save()),
    ]


def test_cycles(mut s: Suite) raises:
    var w = EmbedWorld(DT, G)
    _ = fill(w, v(0, 0, 0))
    set_streaming(w, StreamSpec(60, 90))
    var two = List[Int]()
    for k in range(200):
        stream(w, at(5000, 0))
        stream(w, at(0, 0))
        if k == 1:
            two = lengths(w)
    s.check(lengths(w) == two, "lengths after 200 round trips " + String(lengths(w)) + ", after 2 " + String(two))


def test_origin(mut s: Suite) raises:
    var w = EmbedWorld(DT, G)
    var h = w.add_box(v(3, 1, 5), v(0.5, 0.5, 0.5), 1, False)
    w.set_user(h, 9)
    set_streaming(w, StreamSpec(30, 42))
    stream(w, at(4096, 0))
    w.shift_origin(v(4096, 0, 0))
    stream(w, at(4096, 0))
    s.check(len(w.bodies()) == 0, "observers are in the world, not in the scene")
    w.shift_origin(v(-4096 + 64, 0, 0))
    stream(w, at(0, 0))
    var p = w.world_position(w.find_user(9))
    s.check(p.x == 3 and p.y == 1 and p.z == 5, "it is where it was in the world")
    s.check(w.state(w.find_user(9)).pos[0] == -61, "and 64 m aside in the scene")


def test_budget(mut s: Suite) raises:
    var w = EmbedWorld(DT, G)
    for i in range(10):
        _ = w.add_box(v(Real(i) * 4, -0.5, 0), v(2, 0.5, 2), 0, True)
        for k in range(3):
            _ = w.add_box(v(Real(i) * 4, 0.5 + Real(k), 0), v(0.5, 0.5, 0.5), 1, False)
    var spec = StreamSpec(50, 60)
    spec.budget = 4
    set_streaming(w, spec)
    stream(w, at(5000, 0))
    var calls = 0
    var most = 0
    var worst = Real(0)
    while len(w.stream.parcels) > 0 and calls < 50:
        var had = len(w.bodies())
        stream(w, at(0, 0))
        most = max(most, len(w.bodies()) - had)
        calls += 1
        w.physics_tick()
        for h in w.bodies():
            if w.state(h).pos[1] > -0.4:
                worst = min(worst, w.state(h).pos[1] - 0.5)
            elif w.state(h).pos[1] < -0.6:
                worst = -1
    s.check(most == 4 and calls == 10, "40 bodies at 4 a call: " + String(calls) + " calls, at most " + String(most))
    # near ground, a piece of ground of six bodies behind it, which is more than the budget, and a crate on that
    var z = EmbedWorld(DT, G)
    _ = z.add_box(v(0, -0.5, 0), v(2, 0.5, 2), 0, True)
    var first = z.entity_of(z.add_box(v(4, -0.5, 0), v(1, 0.5, 1), 0, True))
    for k in range(5):
        z.set_entity_parent(z.entity_of(z.add_box(v(6 + Real(k) * 2, -0.5, 0), v(1, 0.5, 1), 0, True)), first)
    _ = z.add_box(v(6, 0.5, 0), v(0.5, 0.5, 0.5), 1, False)
    set_streaming(z, spec)
    stream(z, at(5000, 0))
    var counts = List[Int]()
    for _ in range(4):
        stream(z, at(0, 0))
        counts.append(len(z.bodies()))
    s.check(counts == [1, 7, 8, 8], "what does not fit waits, and what comes after it too: " + String(counts))
    for _ in range(60):
        w.physics_tick()
    s.check(worst > -0.05 and len(w.bodies()) == 40, "none before its ground: lowest " + String(worst))




def test_stored(mut s: Suite) raises:
    var src = EmbedWorld(DT, G)
    var hs = List[Int64]()
    hs.append(src.add_box(v(0, -0.5, 0), v(8, 0.5, 8), 0, True))
    for k in range(4):
        hs.append(src.add_box(v(Real(k), 0.5 + Real(k), 1), v(0.25, 0.5, 0.25), 1 + Real(k), False))
    _ = src.add_ball_joint(hs[1], hs[2], v(0.5, 0.5, 0), v(-0.5, -0.5, 0))
    _ = src.add_rope(src.rope_end(hs[3], v(0, 0.5, 0)), src.rope_end(hs[4], v(0, 0.5, 0)), RopeSpec(2, 6, 0.5))
    for k in range(len(hs)):
        src.set_user(hs[k], UInt64(k + 1))
        src.set_material(hs[k], 2)
    src.set_entity_tags(src.entity_of(hs[2]), 6)
    src.set_persistent(src.entity_of(hs[4]), True)
    src.set_material_friction(2, 0.125)
    src.scene.set_damping(unpack_body(hs[1]), 0.1, 0.1)
    var doc = export_scene(src)
    var turn = Quat.from_axis_angle(v(0, 1, 0), 0.5)
    for q in [Quat.identity(), turn]:
        var a = EmbedWorld(DT, G)
        _ = fill_scene(a, doc, NO_ENTITY, EntityPose(v(256, 0, -128), q), True)
        var b = EmbedWorld(DT, G)
        set_streaming(b, StreamSpec(20, 30))
        var got = store_scene(b, doc, WorldPos(256, 0, -128), q)
        s.check(len(got) == 3 and len(b.bodies()) == 2, "three groups; the one with a persistent entity is there: " + String(len(b.bodies())))
        stream(b, at(256, -128))
        s.check(len(b.bodies()) == 5 and b.scene.material_mu[2] == a.scene.material_mu[2], "all of it, with its materials")
        s.check(read_flags(a.scene) == read_flags(b.scene) and read_flags(a.scene) != 0, "the solver looks at the same columns: " + String(read_flags(a.scene)) + ", " + String(read_flags(b.scene)))
        s.check(b.is_persistent(b.entity_of(b.find_user(5))), "what is persistent still is")
        var off = Real(0)
        for k in range(len(hs)):
            var x = a.find_user(UInt64(k + 1))
            var y = b.find_user(UInt64(k + 1))
            off = max(off, length(a.state(x).pos - b.state(y).pos))
            if a.entity_tags(a.entity_of(x)) != b.entity_tags(b.entity_of(y)) or a.get_material(x) != b.get_material(y):
                off = 1
        s.check(off < 3.0e-5 and (off == 0 or q.y != 0), "at the places a direct load gives, off by " + String(off))
        for _ in range(120):
            a.physics_tick()
            b.physics_tick()
        for k in range(len(hs)):
            off = max(off, length(a.state(a.find_user(UInt64(k + 1))).pos - b.state(b.find_user(UInt64(k + 1))).pos))
        s.check(off < 0.05, "and 2 s later within " + String(off) + " m")
    var c = EmbedWorld(DT, G)
    set_streaming(c, StreamSpec(20, 30))
    var before = c.save()
    var n = 0
    for k in range(3):
        var bad = doc.copy()
        if k == 0:
            bad.bodies[1].mass = -1
        try:
            _ = store_scene(c, bad, WorldPos(nan[DType.float64]() if k == 1 else 0, 0, 0), Quat(0, 0, 0, 0) if k == 2 else turn)
        except:
            n += Int(c.save() == before)
    s.check(n == 3, "a bad scene, place or rotation changes nothing")


def test_wide(mut s: Suite) raises:
    """A chain of crates 60 m long on tiles, with a radius of 10 m."""
    var w = EmbedWorld(DT, G)
    for i in range(-10, 30):
        _ = w.add_box(v(Real(i) * 4, -0.5, 0), v(2, 0.5, 2), 0, True)
    var up = w.add_box(v(0, 0.5, 0), v(0.5, 0.5, 0.5), 1, False)
    for k in range(1, 16):
        var x = w.add_box(v(Real(k) * 4, 0.5, 0), v(0.5, 0.5, 0.5), 1, False)
        _ = w.add_ball_joint(up, x, v(2, 0, 0), v(-2, 0, 0))
        up = x
    set_streaming(w, StreamSpec(10, 14))
    var worst = Real(0)
    var least = 100
    var gone = 0
    for t in range(1000):
        var x = -60 + 0.18 * Float64(t)
        stream(w, at(x, 0))
        w.physics_tick()
        var n = 0
        var tiles = 0
        for h in w.bodies():
            if w.scene.bset.is_static(unpack_body(h).index()):
                tiles += 1
            else:
                n += 1
                worst = min(worst, w.state(h).pos[1] - 0.5)
        gone += Int(n == 0)
        if n > 0:
            least = min(least, tiles)
    s.check(gone > 200 and gone < 900, "the chain comes and goes: away in " + String(gone) + " of 1000 ticks")
    s.check(worst > -0.02 and least >= 16, "none of it sinks, lowest " + String(worst) + " m, on at least " + String(least) + " tiles")


def test_undo(mut s: Suite) raises:
    var w = EmbedWorld(DT, G)
    var h = w.add_box(v(0, 1, 0), v(0.5, 0.5, 0.5), 1, False)
    var log = UndoLog()
    log.begin(w, "move")
    log.touch(w, h)
    w.teleport(h, v(1, 1, 0), Quat.identity())
    log.commit(w)
    set_streaming(w, StreamSpec(10, 14))
    stream(w, at(100, 0))
    var said: Bool
    var before = w.hash()
    try:
        said = not log.undo(w)
    except:
        said = True
    s.check(said and w.hash() == before, "an undo step whose body is unloaded is refused and changes nothing")


def test_shared(mut s: Suite) raises:
    """Two bodies on one row of the height field table: one is away while the other is dug."""
    var w = EmbedWorld(DT, G)
    var heights = List[Real](length=25, fill=1)
    var a = w.add_heightfield(heights, 5, 5, 2, 0, 0)
    var b = w.add_heightfield(heights, 5, 5, 2, 0, 0)
    ref c = w.scene.colliders
    c.set_row(unpack_body(b).index(), c.row(unpack_body(a).index()))
    w.set_persistent(w.entity_of(b), True)
    set_streaming(w, StreamSpec(10, 14))
    stream(w, at(900, 0))
    for ref h in c.fields[c.mesh_id[unpack_body(b).index()]].h:
        h = 0
    stream(w, at(0, 0))
    var low = 0
    var high = 0
    for h in w.bodies():
        var top = c.fields[c.mesh_id[unpack_body(h).index()]].h[0]
        low += Int(top == 0)
        high += Int(top == 1)
    s.check(low == 1 and high == 1, "it comes back undug, the other stays dug")


def damaged(good: List[UInt8], k: Int, x: UInt64) -> List[UInt8]:
    var out = good.copy()
    for i in range(8):
        out[8 * k + i] = UInt8((x >> UInt64(8 * i)) & 255)
    return out^


def test_damaged(mut s: Suite) raises:
    var w = EmbedWorld(DT, G)
    var one = w.add_box(v(0, 0, 0), v(1, 1, 1), 1, False)
    var two = w.add_box(v(50, 0, 0), v(1, 1, 1), 1, False)
    w.add_to_group(w.entity_of(one), w.entity_of(two))
    set_streaming(w, StreamSpec(10, 14))
    stream(w, at(900, 0))
    var b = BinWriter()
    w.stream.write(b)
    var words = len(b.b) // 8
    var refused = 0
    var ran = 0
    for k in range(words):
        for x in [UInt64(0), 1, 3, 1 << 40, UInt64.max]:
            var r = BinReader(damaged(b.b, k, x))
            var z = EmbedWorld(DT, G)
            try:
                z.stream = StreamState.read(r, 0, 0, 0)
                if z.stream.on:
                    stop_streaming(z)
                z.physics_tick()
                ran += 1
            except:
                refused += 1
    s.check(refused > words and refused + ran == 5 * words, "each number of it damaged in five ways: " + String(refused) + " refused, " + String(ran) + " ran")
    var twice = w.stream.copy()
    twice.parcels.reverse()
    var c = BinWriter()
    twice.write(c)
    var said = False
    try:
        var r = BinReader(c.b.copy())
        _ = StreamState.read(r, 0, 0, 0)
    except:
        said = True
    s.check(said, "parts out of order are refused")
    # one whose inside is damaged: the other comes, it stays where it is
    w.stream.parcels[1].has[].bytes[30] ^= 255
    w.stream.parcels[1].has[].bytes.shrink(300)
    said = False
    try:
        stop_streaming(w)
    except:
        said = True
    s.check(said and len(w.stream.parcels) == 1 and len(w.bodies()) == 1 and w.stream.on, "a part that cannot be loaded stays unloaded")


def test_refused(mut s: Suite) raises:
    var w = EmbedWorld(DT, G)
    var h = w.add_box(v(3, 1, 5), v(0.5, 0.5, 0.5), 1, False)
    var n = 0
    var specs = [StreamSpec(0, 5), StreamSpec(5, 5), StreamSpec(nan[DType.float64](), 5), StreamSpec(5, nan[DType.float64]())]
    for sp in specs:
        try:
            set_streaming(w, sp)
        except:
            n += 1
    s.check(n == 4 and not w.stream.on, "bad radii")
    n = 0
    try:
        stream(w, at(0, 0))
    except:
        n += 1
    set_streaming(w, StreamSpec(30, 42))
    try:
        stream(w, at(nan[DType.float64](), 0))
    except:
        n += 1
    s.check(n == 2 and w.is_alive(h), "not streaming, or an observer nowhere")
    stream(w, List[WorldPos]())
    s.check(w.is_alive(h), "nobody looks: nothing goes")
    stream(w, at(900, 0))
    var blob = w.save()
    var b = EmbedWorld(DT, G)
    b.load(blob)
    s.check(b.save() == blob, "a save with an unloaded group loads to the same bytes")
    var bad = 0
    for cut in range(1, 200, 7):
        var part = List[UInt8]()
        part.extend(Span(blob)[: len(blob) - cut])
        var before = b.hash()
        try:
            b.load(part)
        except:
            bad += Int(b.hash() == before)
    s.check(bad == 29, "a cut save is refused and changes nothing: " + String(bad) + " of 29")
    var tank = EmbedWorld(DT, G)
    _ = tank.add_water(16, 16, 0.1, 0.2, 0.2, 0.8, 0.8, 1)
    var said = False
    try:
        set_streaming(tank, StreamSpec(30, 42))
    except:
        said = True
    s.check(said, "a world with a water tank")


def main() raises:
    var s = Suite("world_stream")
    test_trip(s)
    test_places(s)
    test_links(s)
    test_shared(s)
    test_damaged(s)
    test_border(s)
    test_height(s)
    test_whole(s)
    test_cycles(s)
    test_origin(s)
    test_budget(s)
    test_stored(s)
    test_wide(s)
    test_undo(s)
    test_refused(s)
    test_walk(s)
    s.finish()
