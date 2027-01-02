"""The wasm-gate scenes that need code inside the module (17.89 W2 / #74).

  * `gate_callback`: host callbacks through the C-ABI -- a system and a contact subscriber are
    function pointers into this module, and they change the world while it steps.
  * `gate_soft`: a soft cube dropped on a rigid ground (the C-ABI has no soft entry).
  * `gate_world2d`: 60 boxes, circles and capsules dropped on a tile floor with one-way tiles
    (`physics2d.dim_world.World[2]`, ROADMAP 17.106; the C-ABI has no 2D entry yet).
  * `gate_hurt`: three actors under 600 ticks of blows and burning, invulnerable for some ticks after a hit
    (`gameplay.rules`, #175; the C-ABI has no rules entry yet).
  * `gate_mixed`: a `MixedWorld` (ROADMAP 17.107) whose 3D bodies cross and lie on a plane with 2D bodies:
    spinning capsules, boxes and a hanging chain of joints with angle limits. Its angles come from
    `sin`, `cos`, `acos` and `atan2` (#468).

  * `gate_moves`: a character in 2D and one in 3D under 1200 ticks of random input with the wall slide, wall
    jump and dash on (`gameplay.movement`, #175).

Each returns one hash. Native, `main` prints them; wasm64, `gate_*` are exports:

  pixi run wasm-gate          # builds this entry for both targets and compares
"""

from std.memory import alloc, Layout, bitcast
from std.builtin.rebind import rebind
from geometry.vec import Real, Vec3
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from physics.softbody import SoftBody
from embed.world import fnv1a
from gameplay.rules import Actor, EffectDef, FX, Rules, actor_to_bytes
from collision.walk_scene import WalkScene, WalkV
from gameplay.character import CharacterControllerOf
from gameplay.movement import MoverOf
from gameplay.world_walk import WorldWalk
from geometry.vec import Vec2
from physics2d.dim_world import World
from physics2d.shape2d import Poly2, Rot2
from physics2d.motion import Motion
from physics2d.tile2d import TileGrid2, Tile
from physics2d.dim_joint import AxisDrive, JointDef
from physics2d.dim_mixed import EntityId, MixedWorld, Plane3
from physics2d.dim_world import Shape3
from geometry.quat import Quat
from embed.capi import (
    Handle,
    HandlePtr,
    I64Ptr,
    U64Ptr,
    ld_world_create,
    ld_world_destroy,
    ld_world_hash,
    ld_world_step_ticks,
    ld_world_set_gravity,
    ld_world_add_system,
    ld_world_subscribe_contacts,
    ld_body_add_box,
    ld_body_add_sphere,
)


def _sys(w: Optional[Handle], dt: Float64, tick: Int64, user: Optional[Handle]) abi("C") -> Int32:
    _ = ld_world_set_gravity(w, Float32(Int(tick % 3)) * 0.25, Float32(-9.81), 0)
    return 0


def _con(w: Optional[Handle], ev: I64Ptr, user: Optional[Handle]) abi("C") -> Int32:
    _ = ld_world_set_gravity(w, Float32(Int(ev.unsafe_offset(3)[])) * 0.01, Float32(-9.81), 0)
    return 0


def callback_hash() -> UInt64:
    var slot = alloc[Handle](Layout[Handle](length=1)).unsafe_leak()
    if ld_world_create(1.0 / 60.0, 0, -9.81, 0, rebind[HandlePtr](slot)) != 0:
        return 0
    var w: Optional[Handle] = slot[]
    _ = ld_body_add_box(w, 0, -0.5, 0, 20, 0.5, 20, 0, 1)
    for i in range(5):
        _ = ld_body_add_box(w, 0.1 * Float32(i), 0.5 + Float32(i), 0, 0.5, 0.5, 0.5, 1, 0)
    _ = ld_body_add_sphere(w, 0.3, 8, 0, 0.5, 2, 0)
    var token: Optional[Handle] = slot[]
    var sid = ld_world_add_system(w, 0, _sys, token)
    var cid = ld_world_subscribe_contacts(w, 7, _con, token)
    var rc = ld_world_step_ticks(w, 120)
    var out = alloc[UInt64](Layout[UInt64](length=1)).unsafe_leak()
    _ = ld_world_hash(w, rebind[U64Ptr](out))
    var h = out[] ^ UInt64(Int(rc) + 3 * Int(sid) + 7 * Int(cid))
    _ = ld_world_destroy(w)
    return h


def soft_hash() raises -> UInt64:
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 10, 1, 10)), Vec3(10, 1, 10, 0), True)
    _ = sc.add_soft(SoftBody.box_lattice(Vec3(0, 1.0, 0, 0), Vec3(0.3, 0.3, 0.3, 0), 4, 2.0, Real(1e-6)))
    for _ in range(200):
        sc.step_soft(Real(1.0 / 60.0), Vec3(0, -9.8, 0, 0))
    var bytes = List[UInt8]()
    for p in sc.softs[0].pts:
        for k in range(3):
            var b = bitcast[DType.uint32, 1](Float32(p.x[k]))
            for j in range(4):
                bytes.append(UInt8((b >> UInt32(8 * j)) & 0xFF))
    return fnv1a(bytes)


def world2d_hash() raises -> UInt64:
    var w = World[2](Vec2(0, -10))
    var g = TileGrid2(Vec2(0, 0), 1, 30, 8)
    for x in range(30):
        g.set(x, 0, Tile.solid)
    for x in range(8, 14):
        g.set(x, 4, Tile.one_way)
    w.set_tiles(g^)
    for i in range(60):
        var p = Vec2(2 + Real(i % 12) * 2.1, 6 + Real(i // 12) * 1.3)
        if i % 3 == 0:
            _ = w.add_body(Poly2.box(0.4, 0.3), p, Rot2.identity(), Motion.dynamic)
        elif i % 3 == 1:
            _ = w.add_body(Poly2.circle(Vec2(0, 0), 0.35), p, Rot2.identity(), Motion.dynamic)
        else:
            _ = w.add_body(Poly2.capsule(Vec2(-0.3, 0), Vec2(0.3, 0), 0.2), p, Rot2.identity(), Motion.dynamic)
    for _ in range(240):
        w.step(Real(1.0 / 60.0))
    return w.hash()


def hurt_hash() raises -> UInt64:
    var r = Rules(0)
    var hurt = r.define(EffectDef(.lasting(20), 0, .add, 0, 1, 0, .refresh()))
    var burn = r.define(EffectDef(.periodic(45, 9), 0, .add, -FX // 4, 2, 0, .refresh()))
    r.set_hit_rule(0, 1, hurt)
    var actors = List[Actor]()
    for i in range(3):
        var a = Actor(1, 2)
        a.attrs.set_base(0, 60 * FX)
        a.shield = i * 5 * FX
        a.resist[0] = 150 * i
        actors.append(a^)
    var seen = List[UInt8]()
    for t in range(600):
        r.step(actors)
        var who = (t * 7) % 3
        if t % 4 == 0:
            _ = r.hit(actors[who], who, (1 + t % 5) * FX, (t // 4) % 2, t % 2)
        if t % 50 == 0:
            _ = r.apply(actors[who], burn, 9)
        for i in range(3):
            seen.append(UInt8(r.ticks_left(actors[i], hurt)))
        if t % 100 == 99:
            for i in range(3):
                seen.extend(actor_to_bytes(actors[i]))
    return fnv1a(seen)


@export
def gate_hurt() abi("C") -> UInt64:
    try:
        return hurt_hash()
    except:
        return 0


def mixed_hash() raises -> UInt64:
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    _ = w.add_plane(Plane3.xy())
    _ = w.add_2d(Poly2.box(12, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static)
    for i in range(6):
        _ = w.add_2d(Poly2.box(0.4, 0.3), Vec2(Real(i) * 2 - 5, 0.4), Rot2.identity(), Motion.dynamic)
    for i in range(12):
        var turn = Quat.from_axis_angle(Vec3(0.6, 0, 0.8, 0), 0.25 * Real(i))
        var at = Vec3(Real(i) - 5.5, 1.5 + 0.7 * Real(i % 4), 0.05 * Real(i % 3), 0)
        var e: EntityId
        if i % 3 == 2:
            e = w.add_3d(Shape3.box(0.3, 0.2, 0.5), at, turn, Motion.dynamic)
        else:
            e = w.add_3d(Shape3.capsule(0.15, 0.5), at, turn, Motion.dynamic)
        w.w3.v[w.body(e).slot] = Vec3(0, -4, 0, 0)
        w.w3.w[w.body(e).slot] = Vec3(3, 7 * Real(i % 4), 2, 0)
    var last = w.add_3d(Shape3.box(0.1, 0.1, 0.1), Vec3(0, 6, 3, 0), Quat.identity(), Motion.static)
    for i in range(6):
        var x = 0.5 + Real(i)
        var next = w.add_3d(Shape3.capsule(0.1, 0.3), Vec3(x, 6, 3, 0), Quat.identity(), Motion.dynamic)
        var at = Vec3(x - 0.5, 6, 3, 0)
        var d = JointDef[3].cone_twist(at, Vec3(1, 0, 0, 0), 0.6, twist=AxisDrive(-0.3, 0.3))
        if i % 2 == 1:
            d = JointDef[3].by_axis(at)
            for k in range(3):
                d.axes[k] = AxisDrive(0, 0)
                d.axes[3 + k] = AxisDrive(-0.7, 0.4 + 0.1 * Real(k))
        _ = w.add_joint(last, next, d)
        last = next
    for _ in range(240):
        w.step(Real(1.0 / 60.0))
    return w.hash()


def wander[W: WalkScene](mut sc: W, mut bytes: List[UInt8]):
    """Random input for 1200 ticks; the position and mode of every tick go into `bytes`."""
    var at = WalkV[W.Dim](0)
    at[1] = 1
    var m = MoverOf[W.Dim](CharacterControllerOf[W.Dim](at))
    m.cfg.max_jumps = 2
    m.moves.slide_speed = 1.5
    m.moves.jump_out = 5
    m.moves.dash_speed = 15
    var g = WalkV[W.Dim](0)
    g[1] = -9.8
    var seed = UInt32(7)
    var wish = WalkV[W.Dim](0)
    for t in range(1200):
        seed = seed * 1664525 + 1013904223
        var k = Int(seed >> 24)
        if t % 20 == 0:
            wish[0] = Real(k % 7) - 3
            comptime if W.Dim == 3:
                wish[2] = Real(k % 5) - 2
        m.update(sc, wish, k % 16 == 0, k % 4 != 0, Real(1.0 / 60.0), g, [], False, k % 64 == 1)
        for j in range(W.Dim):
            var b = bitcast[DType.uint32, 1](m.cc.position[j])
            for i in range(4):
                bytes.append(UInt8((b >> UInt32(8 * i)) & 0xFF))
        bytes.append(UInt8(m.mode.code()))


def moves_hash() raises -> UInt64:
    var bytes = List[UInt8]()
    var w = World[2](Vec2(0, -9.8))
    var sc = ContactScene6[QuatBody6]()
    # a floor, two tall walls, a slab to dash and jump over
    var centre: List[Vec3] = [Vec3(0, -1, 0, 0), Vec3(-4, 10, 0, 0), Vec3(4, 10, 0, 0), Vec3(1, 0.5, 0, 0)]
    var half: List[Vec3] = [Vec3(30, 1, 30, 0), Vec3(1, 10, 30, 0), Vec3(1, 10, 30, 0), Vec3(0.2, 0.5, 1, 0)]
    for i in range(4):
        _ = w.add_body(Poly2.box(half[i][0], half[i][1]), Vec2(centre[i][0], centre[i][1]), Rot2.identity(), Motion.static)
        _ = sc.add(QuatBody6.at_rest(centre[i], Inertia3.box(1, 1, 1, 1)), half[i], True)
    var flat = WorldWalk(w)
    wander(flat, bytes)
    wander(sc, bytes)
    _ = w^
    return fnv1a(bytes)


@export
def gate_moves() abi("C") -> UInt64:
    try:
        return moves_hash()
    except:
        return 0


@export
def gate_mixed() abi("C") -> UInt64:
    try:
        return mixed_hash()
    except:
        return 0


@export
def gate_world2d() abi("C") -> UInt64:
    try:
        return world2d_hash()
    except:
        return 0


@export
def gate_callback() abi("C") -> UInt64:
    return callback_hash()


@export
def gate_soft() abi("C") -> UInt64:
    try:
        return soft_hash()
    except:
        return 0


def main() raises:
    print("callback", hex(callback_hash()))
    print("soft    ", hex(soft_hash()))
    print("world2d ", hex(world2d_hash()))
    print("hurt    ", hex(hurt_hash()))
    print("mixed   ", hex(mixed_hash()))
    print("moves   ", hex(moves_hash()))
