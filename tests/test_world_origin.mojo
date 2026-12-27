# tier: integration
"""The origin of an `EmbedWorld` (ROADMAP 17.97, slice 10): `shift_origin` moves everything that has a place.

  same      a scene with a crate stack, a hull, a mesh, a height field, a joint chain, a rope, a cloth, a character on a lift
            and carried bodies, made 8 km away and shifted back, runs like the one made at the origin, bit for bit.
  far       at world 1e6 m the run is that of the origin; `world_position` gives the f64 place.
  midway    a shift by 64 m in the middle of a run: one tick later nothing is further than 1 mm from the run without it.
            200 ticks later what rests is at rest and static bodies are static (a swinging rope and a cloth have by then
            made centimetres of the last bits).
  field     a box comes to rest on a height field 1.6e7 m from where the origin was, as it does at 0.
  saved     a world loaded from the save after a shift hashes like the original in each of the next 100 ticks; the origin
            is in the save, and a world whose origin is zero saves what it saved before.
  refused   non-finite shifts and a world with a water tank change nothing.
"""
from std.math import nan
from harness.runner import Suite
from collision.collider_set import ShapeKind
from embed.cloths import ClothPin, ClothSpec
from embed.entities import NO_ENTITY
from embed.ropes import RopeEnd, RopeSpec
from embed.world import EmbedWorld, unpack_body
from gameplay.large_world import WorldPos
from geometry.quat import Quat
from geometry.vec import Real, Vec3, length

comptime DT: Float64 = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)


def v(x: Real, y: Real, z: Real) -> Vec3:
    return Vec3(x, y, z, 0)


struct Stage(Movable):
    var w: EmbedWorld
    var walker: Int64
    var lift: Int64
    var on_lift: Int64
    var level: Int64  # an entity without a body, with a static wall below it

    def __init__(out self, o: Vec3) raises:
        """Around `o`, whose coordinates are whole. Everything lies on a grid of 1/64 m."""
        self.w = EmbedWorld(DT, G)
        ref w = self.w
        _ = w.add_box(o + v(0, -0.5, 0), v(20, 0.5, 20), 0, True)
        for k in range(5):
            _ = w.add_box(o + v(-8, 0.5 + Real(k), 0), v(0.5, 0.5, 0.5), 1, False)
        _ = w.add_hull(o + v(-5, 3, 0), [v(-1, 0, 0), v(1, 0, 0), v(0, -1, 0), v(0, 1, 0), v(0, 0, -1), v(0, 0, 1)], 2, False)
        var verts = List[Vec3]()
        for p in [v(-3, 1, -3), v(3, 1, -3), v(3, 2, 3), v(-3, 2, 3)]:
            verts.append(p + v(0, 0, 10))
        _ = w.add_trimesh(o, verts, [0, 2, 1, 0, 3, 2])
        _ = w.add_sphere(o + v(0, 4, 10), 0.5, 1, False)
        var heights = List[Real]()
        for k in range(25):
            heights.append(o[1] + Real(k % 3) / 4)
        _ = w.add_heightfield(heights, 5, 5, 2, o[0] - 4, o[2] - 16)
        _ = w.add_sphere(o + v(0, 4, -12), 0.5, 1, False)
        var up = w.add_box(o + v(6, 6, 0), v(0.25, 0.25, 0.25), 0, True)
        for k in range(4):
            var link = w.add_box(o + v(7 + Real(k), 6, 0), v(0.25, 0.25, 0.25), 1, False)
            _ = w.add_ball_joint(up, link, v(0.5, 0, 0), v(-0.5, 0, 0))
            up = link
        var weight = w.add_box(o + v(8, 4, 5), v(0.25, 0.25, 0.25), 1, False)
        _ = w.add_rope(RopeEnd.point(o + v(4, 4, 7)), RopeEnd.free(o + v(8, 4, 7)), RopeSpec(4, 8, 0.5))
        var post = w.add_box(o + v(4, 4, 5), v(0.25, 0.25, 0.25), 0, True)
        _ = w.add_rope(RopeEnd.on(unpack_body(post), v(0, 0, 0)), RopeEnd.on(unpack_body(weight), v(0, 0, 0)), RopeSpec(4, 8, 0.5))
        var sheet = List[Vec3]()
        var tris = List[Int]()
        for i in range(5):
            for j in range(5):
                sheet.append(o + v(-6 + Real(i) / 4, 5, 5 + Real(j) / 4))
                if i < 4 and j < 4:
                    var a = i * 5 + j
                    tris.extend([a, a + 1, a + 6, a, a + 6, a + 5])
        _ = w.add_cloth(sheet, tris, [ClothPin.point(0), ClothPin.point(4)], ClothSpec(0.2))
        self.lift = w.add_box(o + v(12, 0.25, 0), v(1, 0.25, 1), 0, True)
        w.set_kinematic(self.lift)
        w.set_velocity(self.lift, v(0, 0.5, 0), v(0, 0, 0))
        self.walker = w.add_character(o + v(12, 1.5, 0))
        w.set_character_input(self.walker, v(0, 0, 0.25), False)
        self.on_lift = w.add_box(o + v(12, 2.5, 3), v(0.25, 0.25, 0.25), 0, True)
        w.set_entity_parent(w.entity_of(self.on_lift), w.entity_of(self.lift))
        self.level = w.spawn_entity(NO_ENTITY, o + v(2, 0, 2), Quat.from_axis_angle(v(0, 1, 0), 0.3))
        var wall = w.add_box(o + v(3, 1, 3), v(0.25, 1, 0.25), 0, True)
        w.set_entity_parent(w.entity_of(wall), self.level)


def bodies_differ(a: EmbedWorld, b: EmbedWorld) -> Int:
    var n = 0
    for i in range(len(a.scene.bset.bodies)):
        ref p = a.scene.bset.bodies[i]
        ref q = b.scene.bset.bodies[i]
        n += Int(p.pos != q.pos or p.vel != q.vel or p.omega != q.omega or p.q.w != q.q.w or p.q.x != q.q.x)
    for k in range(len(a.ropes)):
        for i in range(len(a.ropes[k].rope.x)):
            n += Int(a.ropes[k].rope.x[i] != b.ropes[k].rope.x[i])
    for i in range(len(a.cloths[0].cloth.x)):
        n += Int(a.cloths[0].cloth.x[i] != b.cloths[0].cloth.x[i])
    return n


def farthest(a: EmbedWorld, b: EmbedWorld, d: Vec3) -> Real:
    """How far `b`, whose origin is `d` further, is from `a`."""
    var most = Real(0)
    for i in range(len(a.scene.bset.bodies)):
        if a.scene.colliders.shape[i] == ShapeKind.heightfield:
            continue  # its body stays at the scene's origin
        most = max(most, length(a.scene.bset.bodies[i].pos - d - b.scene.bset.bodies[i].pos))
    for k in range(len(a.ropes)):
        for i in range(len(a.ropes[k].rope.x)):
            most = max(most, length(a.ropes[k].rope.x[i] - d - b.ropes[k].rope.x[i]))
    for i in range(len(a.cloths[0].cloth.x)):
        most = max(most, length(a.cloths[0].cloth.x[i] - d - b.cloths[0].cloth.x[i]))
    return most


def test_same(mut s: Suite) raises:
    var a = Stage(v(0, 0, 0))
    var b = Stage(v(4096, 0, -8192))
    b.w.shift_origin(v(4096, 0, -8192))
    s.check(b.w.origin.x == 4096 and b.w.origin.z == -8192, "the origin is where it was put")
    var differ = 0
    for _ in range(300):
        a.w.physics_tick()
        b.w.physics_tick()
        differ += bodies_differ(a.w, b.w)
    s.check(differ == 0, "300 ticks after the shift: " + String(differ) + " bodies and vertices off")
    s.check(a.w.entity_pose(a.level).same(b.w.entity_pose(b.level)), "an entity without a body moved too")
    var pa = a.w.state(a.walker).pos
    s.check(pa == b.w.state(b.walker).pos and pa[1] > 1.9, "so did the character, up on the lift")


def test_far(mut s: Suite) raises:
    var a = Stage(v(0, 0, 0))
    var b = Stage(v(0, 0, 0))
    b.w.origin = WorldPos(1.0e6, 0, -3.0e6)
    for _ in range(200):
        a.w.physics_tick()
        b.w.physics_tick()
    s.check(bodies_differ(a.w, b.w) == 0, "at 1e6 m the run is the one at 0")
    var p = b.w.world_position(b.walker)
    var q = a.w.state(a.walker).pos
    s.check(p.x == 1.0e6 + Float64(q[0]) and p.z == -3.0e6 + Float64(q[2]), "places in the world are f64")
    s.check(b.w.local_of(p) == q, "and come back")


def test_midway(mut s: Suite) raises:
    var a = Stage(v(0, 0, 0))
    var b = Stage(v(0, 0, 0))
    for _ in range(100):
        a.w.physics_tick()
        b.w.physics_tick()
    var d = v(64, 0, -64)
    b.w.shift_origin(d)
    var fixed = 0
    for i in range(len(a.w.scene.bset.bodies)):
        fixed += Int(a.w.scene.bset.is_static(i))
    a.w.physics_tick()
    b.w.physics_tick()
    var off = farthest(a.w, b.w, d)
    s.check(off < 1.0e-3, "a tick later at most " + String(off) + " m from the run without a shift")
    var most = Real(0)
    for _ in range(200):
        b.w.physics_tick()
        for i in range(1, 6):  # the stack
            most = max(most, length(b.w.scene.bset.bodies[i].vel))
    var now = 0
    for i in range(len(b.w.scene.bset.bodies)):
        now += Int(b.w.scene.bset.is_static(i))
    s.check(now == fixed, "what was static still is")
    s.check(most < 0.01, "the stack stays at rest, fastest " + String(most) + " m/s")


def test_field(mut s: Suite) raises:
    var heights = List[Real]()
    for k in range(25):
        heights.append(Real(k % 3) / 4)
    var at = List[Vec3]()
    for far in [Real(0), 16777216]:
        var w = EmbedWorld(DT, G)
        _ = w.add_heightfield(heights, 5, 5, 2, far - 4, -4)
        w.shift_origin(v(far, 0, 0))
        var h = w.add_box(v(0, 2, 0), v(0.5, 0.5, 0.5), 1, False)
        for _ in range(500):
            w.physics_tick()
        at.append(w.state(h).pos)
        s.check(length(w.state(h).vel) == 0, "at rest on the field, origin at " + String(far))
    s.check(at[0] == at[1], "and at the same place")


def test_saved(mut s: Suite) raises:
    var a = Stage(v(0, 0, 0))
    for _ in range(50):
        a.w.physics_tick()
    var plain = len(a.w.save())
    a.w.shift_origin(v(32, 16, 0))
    s.check(len(a.w.save()) == plain + 32, "the origin takes 32 bytes, none when it is zero")
    a.w.physics_tick()
    var blob = a.w.save()
    var b = EmbedWorld(DT, G)
    b.load(blob)
    s.check(b.origin.x == 32 and b.origin.y == 16, "it is loaded")
    var off = 0
    for _ in range(100):
        a.w.physics_tick()
        b.physics_tick()
        off += Int(a.w.hash() != b.hash())
    s.check(off == 0, "a loaded world goes on alike, " + String(off) + " of 100 ticks off")
    var c = Stage(v(0, 0, 0))
    b.load(c.w.save())
    s.check(b.origin.x == 0 and b.hash() == c.w.hash(), "loading a world at zero sets the origin back")


def test_refused(mut s: Suite) raises:
    var a = Stage(v(0, 0, 0))
    a.w.physics_tick()
    var before = a.w.hash()
    for d in [v(nan[DType.float32](), 0, 0), v(0, Real(1) / Real(0), 0)]:
        var said = False
        try:
            a.w.shift_origin(d)
        except:
            said = True
        s.check(said, "a shift that is not finite is refused")
    s.check(a.w.hash() == before, "and nothing moved")
    var w = EmbedWorld(DT, G)
    _ = w.add_water(16, 16, 0.1, 0.2, 0.2, 0.8, 0.8, 1)
    var said = False
    try:
        w.shift_origin(v(1, 0, 0))
    except:
        said = True
    s.check(said and w.origin.x == 0, "a water tank cannot move")


def main() raises:
    var s = Suite("world_origin")
    test_same(s)
    test_far(s)
    test_midway(s)
    test_field(s)
    test_saved(s)
    test_refused(s)
    s.finish()
