# tier: integration
"""What EmbedWorld.save / load / hash carry (ludens-engine audit follow-up; ROADMAP 17.95).

For each piece of world state a host can change, two identical worlds are built and the state is changed in one:
  hash     does world.hash() differ from the untouched world's?
  restore  after save -> load into a fresh world, do 90 more ticks give the same body states (or, for host data, the
           same value read back) as the original?
State that is not carried is listed in embed.world.save_excludes() with the reason; this test fails both when an
excluded item starts being carried (so the list is shrunk) and when a carried item stops being carried.
"""

from harness.runner import Suite
from geometry.vec import Real, Vec3
from geometry.quat import Quat
from embed.entities import NO_ENTITY
from embed.cloths import ClothSpec
from embed.partition import set_streaming, stream
from embed.stream_rows import StreamSpec
from gameplay.large_world import WorldPos
from embed.ropes import RopeSpec
from embed.water_tanks import TankSpec, WaterFill
from embed.world import EmbedWorld, save_excludes, unpack_body
from physics.contact6 import ContactRule

comptime K_VELOCITY = 0
comptime K_GRAVITY = 1
comptime K_SOLVER = 2
comptime K_UNIT_SCALE = 3
comptime K_FRICTION = 4
comptime K_SOFTNESS = 5
comptime K_LAYER = 6
comptime K_KINEMATIC = 7
comptime K_HOST_MATERIAL = 8
comptime K_USER = 9
comptime K_JOINT = 10
comptime K_HULL = 11
comptime K_TRIMESH = 12
comptime K_HEIGHTFIELD = 13
comptime K_ENTITY = 14
comptime K_JLIMITS = 15  # from here on both worlds have the same hinge; only its ext differs
comptime K_JMOTOR = 16
comptime K_JSPRING = 17
comptime K_JBREAK = 18
comptime K_TAGS = 19
comptime K_GROUP = 20
comptime K_SENT = 21
comptime K_RULE = 22
comptime K_ROPE = 23
comptime K_CLOTH = 24
comptime K_CHARACTER = 25
comptime K_ORIGIN = 26
comptime K_UNLOADED = 27
comptime K_TANK = 28
comptime K_COUNT = 29


def _name(k: Int) -> String:
    var names: List[String] = ["velocity", "gravity", "solver", "unit_scale", "material_friction", "material_softness",
                               "layer", "kinematic", "host_material", "user", "joint", "hull", "trimesh", "heightfield",
                               "entity", "joint_limits", "joint_motor", "joint_spring", "joint_break",
                               "entity_tags", "entity_group", "entity_sent", "contact_rule", "rope", "cloth", "character", "origin", "unloaded", "tank"]
    return names[k]


def _base(k: Int) raises -> EmbedWorld:
    var w = EmbedWorld(1.0 / 60.0, Vec3(0, -9.81, 0, 0))
    _ = w.add_box(Vec3(0, -0.5, 0, 0), Vec3(20, 0.5, 20, 0), 0.0, True)
    _ = w.add_box(Vec3(0, 1.0, 0, 0), Vec3(0.5, 0.5, 0.5, 0), 1.0, False)
    _ = w.add_box(Vec3(0.3, 2.2, 0, 0), Vec3(0.5, 0.5, 0.5, 0), 1.0, False)
    _ = w.add_sphere(Vec3(1.0, 3.0, 0, 0), 0.3, 1.0, False)
    if K_JLIMITS <= k < K_ROPE:
        var hs = w.bodies()
        _ = w.add_hinge_joint(hs[1], hs[2], Vec3(0, 0.5, 0, 0), Vec3(0, -0.5, 0, 0), Vec3(0, 0, 1, 0))
    return w^


def _apply(k: Int, mut w: EmbedWorld) raises:
    var hs = w.bodies()
    if k == K_VELOCITY:
        w.set_velocity(hs[3], Vec3(2, 0, 0, 0), Vec3(0, 0, 0, 0))
    elif k == K_GRAVITY:
        w.set_gravity(Vec3(0, -3, 0, 0))
    elif k == K_SOLVER:
        w.set_solver(2, 1)
    elif k == K_UNIT_SCALE:
        w.set_unit_scale(100.0)
    elif k == K_FRICTION:
        w.set_material_friction(0, 0.05)
    elif k == K_SOFTNESS:
        w.set_material_softness(0, 5.0, 0.1)
    elif k == K_LAYER:
        w.set_layer(hs[2], 2, 0)  # the upper box collides with nothing: it falls through the lower one and the ground
    elif k == K_KINEMATIC:
        w.set_kinematic(hs[1])
    elif k == K_HOST_MATERIAL:
        w.set_material(hs[2], 7)
    elif k == K_USER:
        w.set_user(hs[2], 4242)
    elif k == K_JOINT:
        _ = w.add_ball_joint(hs[1], hs[2], Vec3(0, 0.5, 0, 0), Vec3(0, -0.5, 0, 0))
    elif k == K_HULL:
        var v = List[Vec3]()
        for p in [Vec3(0, 0, 0, 0), Vec3(1, 0, 0, 0), Vec3(0, 1, 0, 0), Vec3(0, 0, 1, 0)]:
            v.append(p)
        _ = w.add_hull(Vec3(-2, 3, 0, 0), v, 1.0, False)
    elif k == K_TRIMESH:
        var v = List[Vec3]()
        for p in [Vec3(-1, 0, -1, 0), Vec3(1, 0.5, -1, 0), Vec3(1, 0.5, 1, 0), Vec3(-1, 0, 1, 0)]:
            v.append(p)
        var tris: List[Int] = [0, 2, 1, 0, 3, 2]
        _ = w.add_trimesh(Vec3(1.0, 0.01, 0, 0), v, tris)  # a ramp under the sphere
    elif k == K_HEIGHTFIELD:
        var hts: List[Real] = [0.0, 0.2, 0.0, 0.2, 0.6, 0.2, 0.0, 0.2, 0.0]
        _ = w.add_heightfield(hts, 3, 3, 1.0, 0.0, -1.0)  # a bump under the sphere
    elif k == K_ENTITY:
        var group = w.spawn_entity(NO_ENTITY, Vec3(1, 2, 3, 0), Quat.identity())
        w.set_entity_parent(w.entity_of(hs[2]), group)
    elif k == K_ROPE:
        _ = w.add_rope(w.rope_end(hs[0], Vec3(0, 4, 0, 0)), w.rope_end(hs[2], Vec3(0, 0.5, 0, 0)), RopeSpec(1.5, 6, 0.2))
    elif k == K_CLOTH:
        var sheet: List[Vec3] = [Vec3(-1, 5, -1, 0), Vec3(1, 5, -1, 0), Vec3(1, 5, 1, 0), Vec3(-1, 5, 1, 0)]
        var faces: List[Int] = [0, 2, 1, 0, 3, 2]
        _ = w.add_cloth(sheet, faces, [w.cloth_pin(0, hs[2])], ClothSpec(0.2))
    elif k == K_CHARACTER:
        w.set_character_input(w.add_character(Vec3(3, 1.2, 0, 0)), Vec3(-2, 0, 0, 0), True)
    elif k == K_ORIGIN:
        w.shift_origin(Vec3(8, 0, 0, 0))
    elif k == K_UNLOADED:
        _ = w.add_box(Vec3(900, 0, 0, 0), Vec3(1, 1, 1, 0), 1, False)
        set_streaming(w, StreamSpec(200, 300))
        stream(w, [WorldPos(0, 0, 0)])
    elif k == K_TANK:
        _ = w.add_water_tank(TankSpec(Vec3(-2, 0, -1, 0), 20, 15, 10, 0.2, [WaterFill(0, 0, 0, 20, 8, 10)]))
    elif k == K_JLIMITS:
        w.set_joint_limits(0, -0.05, 0.05)
    elif k == K_JMOTOR:
        w.set_joint_motor(0, .velocity, 3.0, 50.0)
    elif k == K_JSPRING:
        w.set_joint_spring(0, 2.0, 0.5, 0.3)
    elif k == K_TAGS:
        w.set_entity_tags(w.entity_of(hs[2]), 1 << 63 | 5)
    elif k == K_GROUP:
        w.add_to_group(w.entity_of(hs[2]), w.entity_of(hs[1]))
        w.add_to_group(w.entity_of(hs[3]), w.entity_of(hs[1]))
    elif k == K_SENT:
        w.send_event(w.entity_of(hs[2]), 11, -7)
    elif k == K_RULE:
        _ = w.scene.add_contact_rule(ContactRule(unpack_body(hs[0]).index(), .conveyor(Vec3(1, 0, 0, 0))))  # the ground is a belt
    else:
        w.set_joint_break(0, 1.0, 1.0)  # low: the hinge breaks under the upper box's weight


def _same_states(a: EmbedWorld, b: EmbedWorld) raises -> Bool:
    var ha = a.bodies()
    var hb = b.bodies()
    if len(ha) != len(hb):
        return False
    for i in range(len(ha)):
        var sa = a.state(ha[i])
        var sb = b.state(hb[i])
        if sa.pos[0] != sb.pos[0] or sa.pos[1] != sb.pos[1] or sa.pos[2] != sb.pos[2] or sa.rot.w != sb.rot.w:
            return False
    return True


def _run(mut w: EmbedWorld, ticks: Int) raises:
    for _ in range(ticks):
        _ = w.ticks_due(0.0)
        w.physics_tick()


def _excluded(name: String) -> Bool:
    for e in save_excludes():
        if e == name:
            return True
    return False


def main() raises:
    var s = Suite("save_coverage")
    for k in range(K_COUNT):
        var a = _base(k)
        var b = _base(k)
        _run(a, 5)
        _run(b, 5)
        _apply(k, a)
        var hash_differs = a.hash() != b.hash()
        var c = EmbedWorld(1.0 / 60.0, Vec3(0, -9.81, 0, 0))
        c.load(a.save())
        var restored: Bool
        if k == K_HOST_MATERIAL:
            restored = c.get_material(c.bodies()[2]) == 7
        elif k == K_USER:
            restored = c.get_user(c.bodies()[2]) == 4242
        elif k == K_ENTITY:
            var up = c.entity_parent(c.entity_of(c.bodies()[2]))
            restored = up != NO_ENTITY and up == a.entity_parent(a.entity_of(a.bodies()[2])) and c.entity_pose(up).pos[2] == 3
        elif k == K_TAGS:
            restored = c.entity_tags(c.entity_of(c.bodies()[2])) == 1 << 63 | 5
        elif k == K_GROUP:
            var hs = c.bodies()
            var m = c.group_members(c.entity_of(hs[1]))
            restored = len(m) == 2 and m[0] == c.entity_of(hs[2]) and m[1] == c.entity_of(hs[3])
        elif k == K_SENT:
            var walk = c.entity_events(0)
            restored = c.next_event(walk) and walk.at == c.entity_of(c.bodies()[2]) and walk.ev.code == 11 and walk.ev.value == -7
        else:
            _run(a, 90)
            _run(c, 90)
            restored = _same_states(a, c)
        var carried = hash_differs and restored
        print(_name(k), ": hash", "differs" if hash_differs else "same", "| save -> load", "restores" if restored else "loses")
        if _excluded(_name(k)):
            s.check(not carried, _name(k) + " is listed in save_excludes() and is not carried")
        else:
            s.check(carried, _name(k) + " is carried by save / load and seen by hash")
    # a water tank: save marks it, load refuses the blob, hash covers its particles
    var wa = _base(0)
    _ = wa.add_water(40, 12, 0.025, 0.0, 0.0, 0.25, 0.25, 5)
    var wb = _base(0)
    _ = wb.add_water(40, 12, 0.025, 0.0, 0.0, 0.25, 0.25, 5)
    _run(wa, 10)
    _run(wb, 10)
    var h_before = wa.hash()
    s.check(h_before == wb.hash(), "two identical worlds with water hash the same")
    _run(wa, 1)
    var stepped = wa.hash() != h_before
    print("water : hash", "differs" if stepped else "same", "after one more tick")
    s.check(stepped, "hash sees the water move")
    var refused = False
    var dry = EmbedWorld(1.0 / 60.0, Vec3(0, -9.81, 0, 0))
    try:
        dry.load(wa.save())
    except e:
        refused = "water tank" in String(e)
    s.check(refused and len(dry.bodies()) == 0, "load refuses a blob saved with a water tank; the world is unchanged")
    s.finish()
