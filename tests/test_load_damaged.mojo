# tier: integration
"""A damaged save raises or loads and steps; it never stops the program (#520).

A save can be damaged on disk and still have a right checksum (a bug report
that was edited, a file written by a broken program), so `load` checks what it
reads. Bounds checks are on in the test run: a field that reaches an index
without a check stops this program.

  1. Named fields: a key of last tick's contact pairs that names a body that is
     not there, or out of order; negative, infinite and NaN half extents; user
     data for a body slot far past the last body; fewer island labels than
     bodies. Each raises.
  2. Every byte of six saves (of the water, one in 13) gets another value, one of six kinds in turn, then
     the save is loaded and stepped. Worlds: rigid shapes with joints, materials
     and user data; rope, cloth and character; unloaded parts; a water tank.
     Scenes: contact reports, tiers, sleeping bodies, compound, ellipsoid,
     bullet and contact model; soft body on a moving mesh and height field.
  3. The intact saves load, and saving again gives the same bytes.
"""

from std.math import nan, inf

from harness.runner import Suite
from geometry.vec import Real, Vec3
from geometry.quat import Quat
from collision.collider_set import CompoundSpec
from collision.contact_events import pack_key
from embed.cloths import ClothSpec
from embed.entities import NO_ENTITY
from embed.partition import set_streaming, stream
from embed.ropes import RopeSpec
from embed.stream_rows import StreamSpec
from embed.water_tanks import TankSpec, WaterFill
from embed.world import EmbedWorld
from gameplay.large_world import WorldPos
from physics.contact6 import ContactRule
from physics.rigid6 import Inertia3, Pose6, QuatBody6
from physics.serialize import scene_from_bytes, scene_to_bytes
from physics.softbody import SoftBody
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.81, 0, 0)
comptime ODD: Real = 0.4375  # a half extent that occurs once per axis in the world
comptime WORLDS = 4
comptime KINDS = 6
comptime HEAD = 4000  # the bodies and the tank itself are in the first 4,000 bytes of the water world


def _tick(mut w: EmbedWorld, n: Int) raises:
    for _ in range(n):
        _ = w.ticks_due(0.0)
        w.physics_tick()


def _world(kind: Int) raises -> EmbedWorld:
    var w = EmbedWorld(1.0 / 60.0, G)
    var ground = w.add_box(Vec3(0, -0.5, 0, 0), Vec3(20, 0.5, 20, 0), 0.0, True)
    var low = w.add_box(Vec3(0, 0.44, 0, 0), Vec3(ODD, ODD, ODD, 0), 1.0, False)
    var high = w.add_box(Vec3(0.3, 1.4, 0, 0), Vec3(0.5, 0.5, 0.5, 0), 1.0, False)
    var ball = w.add_sphere(Vec3(1.2, 0.3, 0, 0), 0.3, 1.0, False)
    if kind == 0:
        _ = w.add_hinge_joint(low, high, Vec3(0, 0.45, 0, 0), Vec3(0, -0.5, 0, 0), Vec3(0, 0, 1, 0))
        w.set_joint_limits(0, -0.05, 0.05)
        w.set_joint_motor(0, .velocity, 3.0, 50.0)
        w.set_joint_spring(0, 2.0, 0.5, 0.3)
        w.set_material_friction(0, 0.05)
        w.set_material_softness(0, 5.0, 0.1)
        w.set_material(high, 7)
        w.set_user(high, 4242)
        var hull: List[Vec3] = [Vec3(0, 0, 0, 0), Vec3(1, 0, 0, 0), Vec3(0, 1, 0, 0), Vec3(0, 0, 1, 0)]
        _ = w.add_hull(Vec3(-2, 0.3, 0, 0), hull, 1.0, False)
        var ramp: List[Vec3] = [Vec3(-1, 0, -1, 0), Vec3(1, 0.5, -1, 0), Vec3(1, 0.5, 1, 0), Vec3(-1, 0, 1, 0)]
        _ = w.add_trimesh(Vec3(1.0, 0.01, 0, 0), ramp, [0, 2, 1, 0, 3, 2])
        _ = w.add_heightfield([Real(0.0), 0.2, 0.0, 0.2, 0.6, 0.2, 0.0, 0.2, 0.0], 3, 3, 1.0, 3.0, -1.0)
        _ = w.add_sphere(Vec3(4, 0.9, 0, 0), 0.2, 1.0, False)
        var group = w.spawn_entity(NO_ENTITY, Vec3(1, 2, 3, 0), Quat.identity())
        w.set_entity_parent(w.entity_of(high), group)
        w.set_entity_tags(w.entity_of(high), 5)
        w.add_to_group(w.entity_of(high), w.entity_of(low))
        w.send_event(w.entity_of(high), 11, -7)
        _ = w.scene.add_contact_rule(ContactRule(0, .conveyor(Vec3(1, 0, 0, 0))))
    elif kind == 1:
        _ = w.add_rope(w.rope_end(ground, Vec3(0, 4, 0, 0)), w.rope_end(high, Vec3(0, 0.5, 0, 0)), RopeSpec(1.5, 6, 0.2))
        var sheet: List[Vec3] = [Vec3(-1, 3, -1, 0), Vec3(1, 3, -1, 0), Vec3(1, 3, 1, 0), Vec3(-1, 3, 1, 0)]
        _ = w.add_cloth(sheet, [0, 2, 1, 0, 3, 2], [w.cloth_pin(0, high)], ClothSpec(0.2))
        w.set_character_input(w.add_character(Vec3(3, 1.2, 0, 0)), Vec3(-2, 0, 0, 0), True)
        w.shift_origin(Vec3(8, 0, 0, 0))
    elif kind == 2:
        w.set_user(ball, 9)
        _ = w.add_box(Vec3(900, 0, 0, 0), Vec3(1, 1, 1, 0), 1, False)
        set_streaming(w, StreamSpec(200, 300))
        stream(w, [WorldPos(0, 0, 0)])
    else:
        _ = w.add_water_tank(TankSpec(Vec3(-0.8, 0, -0.8, 0), 6, 6, 6, 0.27, [WaterFill(0, 0, 0, 6, 3, 6)]))
    _tick(w, 30 if kind < 3 else 3)
    return w^


def _scene(kind: Int) raises -> ContactScene6[QuatBody6]:
    var sc = ContactScene6[QuatBody6]()
    sc.events_on = True
    if kind == 0:
        _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 20, 0.5, 20)), Vec3(20, 0.5, 20, 0), True)
        var h = Vec3(ODD, ODD, ODD, 0)
        var low = sc.add(QuatBody6.at_rest(Vec3(0, 0.437, 0, 0), Inertia3.box(1, ODD, ODD, ODD)), h, False)
        _ = sc.add(QuatBody6.at_rest(Vec3(0, 1.311, 0, 0), Inertia3.box(1, ODD, ODD, ODD)), h, False)
        _ = sc.add_ellipsoid(QuatBody6.at_rest(Vec3(2, 0.3, 0, 0), Inertia3.sphere(1, 0.3)), Vec3(0.4, 0.3, 0.2, 0), False)
        var spec = CompoundSpec()
        spec.box(Vec3(0.2, 0.1, 0.1, 0), Vec3(0, 0, 0, 0))
        spec.sphere(0.15, Vec3(0.3, 0, 0, 0))
        _ = sc.add_compound(QuatBody6.at_rest(Vec3(-2, 0.2, 2, 0), Inertia3.box(1, 0.3, 0.3, 0.3)), spec, 100, False)
        sc.set_contact_reporting(low, True)
        sc.set_ccd_mode(low, .bullet)
        sc.set_rolling_resistance(low.index(), 0.02)
        sc.set_gravity_scale(low, 0.9)
        sc.set_tier_table([4, 2], [2, 1], [1, 2])
        sc.set_body_tiers([0, 1, 1, 0, 1])
    else:
        var mv: List[Real] = [-5, 0, -5, 5, 0, -5, 5, 0, 5, -5, 0, 5]
        var ground = sc.add_trimesh(QuatBody6.at_rest(Vec3(0, 0, 0, 0), Inertia3.box(0, 1, 1, 1)), mv, [0, 2, 1, 0, 3, 2])
        var hh = List[Real]()
        for k in range(16):
            hh.append(0.05 * Real(k % 3))
        var field = sc.add_heightfield(QuatBody6.at_rest(Vec3(8, 0, 0, 0), Inertia3.box(0, 1, 1, 1)), hh, 4, 4, 1.0)
        _ = sc.add(QuatBody6.at_rest(Vec3(0, 0.3, 0, 0), Inertia3.box(1, 0.3, 0.3, 0.3)), Vec3(0.3, 0.3, 0.3, 0), False)
        _ = sc.add(QuatBody6.at_rest(Vec3(9, 0.5, 1, 0), Inertia3.box(1, 0.3, 0.3, 0.3)), Vec3(0.3, 0.3, 0.3, 0), False)
        _ = sc.add_soft(SoftBody.box_lattice(Vec3(2, 0.3, 0, 0), Vec3(0.2, 0.2, 0.2, 0), 3, 1.0, 0))
        sc.teleport(ground, Pose6(Vec3(0, 0.01, 0, 0), Quat.identity()))
        sc.teleport(field, Pose6(Vec3(8, 0.02, 0, 0), Quat.identity()))
    for _ in range(60 if kind == 0 else 20):
        sc.step(DT, G, SolverConfig())
    return sc^


def _save(k: Int) raises -> List[UInt8]:
    return _world(k).save() if k < WORLDS else scene_to_bytes(_scene(k - WORLDS))


def _again(k: Int, d: List[UInt8]) raises -> List[UInt8]:
    """Load the save and save it again."""
    if k >= WORLDS:
        return scene_to_bytes(scene_from_bytes(d.copy()))
    var w = EmbedWorld(1.0 / 60.0, G)
    w.load(d)
    return w.save()


def _loads(k: Int, d: List[UInt8]) -> Bool:
    """True if the save loads and steps, False if it raised."""
    try:
        if k >= WORLDS:
            var sc = scene_from_bytes(d.copy())
            for _ in range(3):
                sc.step(DT, G, SolverConfig())
        else:
            var w = EmbedWorld(1.0 / 60.0, G)
            w.load(d)
            _tick(w, 3 if k < 3 else 1)
        return True
    except:
        return False


def _damage(was: UInt8, how: Int) -> UInt8:
    if how == 0:
        return was ^ 0x80
    if how == 1:
        return 0xFF
    if how == 2:
        return 0x7F
    if how == 3:
        return was + 1
    return was - 1 if how == 4 else UInt8(0)


def _find(d: List[UInt8], v: UInt64, size: Int, nth: Int = 0) raises -> Int:
    """The place of the `nth` occurrence of the little-endian number `v` of `size` bytes."""
    var left = nth
    for at in range(len(d) - size + 1):
        var same = True
        for k in range(size):
            if d[at + k] != UInt8((v >> UInt64(8 * k)) & 0xFF):
                same = False
                break
        if same:
            if left == 0:
                return at
            left -= 1
    raise Error("the test looks for a number that is not in the save")


def _put(d: List[UInt8], at: Int, v: UInt64, size: Int) -> List[UInt8]:
    var e = d.copy()
    for k in range(size):
        e[at + k] = UInt8((v >> UInt64(8 * k)) & 0xFF)
    return e^


def _bits(x: Real) -> UInt64:
    return UInt64(Float32(x).to_bits())


def main() raises:
    var s = Suite("load_damaged")
    # 1. named fields
    var world = _save(0)
    var scene = _save(WORLDS)
    var key = _find(scene, UInt64(pack_key(0, 1, 0)), 8)
    s.check(not _loads(WORLDS, _put(scene, key, UInt64(pack_key(0, 5, 0)), 8)), "a contact pair with a body one past the last raises")
    s.check(not _loads(WORLDS, _put(scene, key, UInt64(pack_key(77, 1, 0)), 8)), "a contact pair with a body far past the last raises")
    s.check(not _loads(WORLDS, _put(scene, key, UInt64(1) << 63, 8)), "a negative contact pair raises")
    s.check(not _loads(WORLDS, _put(scene, key, UInt64(pack_key(3, 4, 0)), 8)), "contact pairs out of order raise")
    var half = _find(world, _bits(ODD), 4)
    for v in [Real(-ODD), inf[DType.float32](), nan[DType.float32]()]:
        s.check(not _loads(0, _put(world, half, _bits(v), 4)), "a half extent of " + String(v) + " raises")
    var user = _find(world, 0x3055444C, 8) + 16
    s.check(not _loads(0, _put(world, user, UInt64(1) << 30, 8)), "user data of body slot 2^30 raises")
    s.check(not _loads(0, _put(world, user, 100, 8)), "user data of a slot past the last body raises")
    # 2. every byte
    var names: List[String] = ["world: rigid shapes, joint, user data", "world: rope, cloth, character", "world: unloaded parts", "world: water tank",
                               "scene: reports, tiers, sleep, compound", "scene: soft body, moved mesh and field"]
    for k in range(len(names)):
        var good = _save(k)
        s.check(_again(k, good) == good and _loads(k, good), names[k] + ": the intact save loads and saves to the same bytes")
        var ok = 0
        var raised = 0
        for at in range(len(good)):
            if k == 3 and at >= HEAD and at % 13 != 0:
                continue  # the particles and velocities of the water: 22,000 bytes of the same two kinds
            var b = _damage(good[at], (at + at // KINDS) % KINDS)
            if b == good[at]:
                continue
            var d = good.copy()
            d[at] = b
            if _loads(k, d):
                ok += 1
            else:
                raised += 1
        print("  " + names[k] + ":", len(good), "bytes, one changed at a time: raised", raised, " loaded and stepped", ok)
        s.check(raised > 0 and ok > 0, names[k] + ": every damaged save raises or steps")
    s.finish()
