"""C-ABI shim (ROADMAP 12.1): every `ld_*` symbol of `embed/ludens.h`.

Built as a shared library, not imported: `pixi run capi` runs
`mojo build --emit shared-lib -I build embed/capi.mojo -o build/libludens.so`.

Rules every function follows (the v0.x contract, docs/design/12.1-embedding.md):
- Never raises across the boundary: a Mojo raise becomes a negative status
  (`LD_ERR_*`) and its message is kept for `ld_world_last_error`.
- A handle is checked for null and for the live magic before use; a
  destroyed handle is detected as long as its memory was not reused
  (best effort -- use after destroy is a host bug).
- Output buffers are host-owned. A buffer that is too small makes the call
  return `LD_ERR_BUFFER` without writing; the matching `*_count` / `*_size`
  call says how much is needed.
- Thread ownership (ABI 0.4, ROADMAP 17.78): after `ld_world_bind_thread(w,
  1)` every call on `w` from another thread returns `LD_ERR_THREAD` without
  touching the world (one `pthread_self` per call); unbound worlds keep the
  0.x contract "one thread at a time", unchecked. Different worlds are
  independent and may run on different threads at once.
- Host callbacks (systems, contact subscribers) run inside `ld_world_step`;
  they may call any `ld_*` function on the same world except
  `ld_world_destroy` and `ld_world_load` (refused with `LD_ERR_STATE`). The
  tick loop below holds no Mojo reference to the world across a callback:
  every access goes through the raw pointer again afterwards.
"""

from std.memory import alloc, Layout
from std.ffi import external_call
from scheduler.build_opts import SERIAL_ONLY
from geometry.vec import Real, Vec3
from geometry.quat import Quat
from nav.heightfield import NavBakeConfig
from embed.entities import EntityWalk, LevelMap, NO_ENTITY
from embed.levels import LevelChange, change_level, instantiate
from embed.cloths import ClothPin, ClothSpec
from embed.water_tanks import TankSpec, WaterFill
from embed.characters import CharacterSpec
from embed.partition import set_streaming, stop_streaming, store_scene, stream
from embed.stream_rows import StreamSpec
from gameplay.large_world import WorldPos
from embed.ropes import RopeEnd, RopeHold, RopeSpec
from embed.scene_io import SceneDoc, SceneField, check_assets, export_scene, scene_from_fields, scene_to_fields, validate_scene
from embed.world import (
    EmbedWorld,
    TickEvent,
    SweepResult,
    pack_body,
    ABI_MAJOR,
    ABI_MINOR,
    LD_OK,
    LD_ERR_HANDLE,
    LD_ERR_ARG,
    LD_ERR_STALE,
    LD_ERR_BUFFER,
    LD_ERR_FORMAT,
    LD_ERR_CALLBACK,
    LD_ERR_STATE,
    LD_ERR_THREAD,
    PHASE_PRE,
    PHASE_POST,
)
from ecs.schema import read_text
from embed.navigation import EmbedNav
from physics.body_set import BodyId
from physics.joint_ext import MotorMode
from embed.transfer import XFER_OK, transfer_check, transfer_load, transfer_save
from diag.counters import COUNT as COUNTER_COUNT, counter_name

comptime Handle = type_of(alloc[NoneType](Layout[NoneType](length=1)).unsafe_leak())
comptime F32Ptr = Pointer[Float32, MutAnyOrigin]
comptime I64Ptr = Pointer[Int64, MutAnyOrigin]
comptime F64Ptr = Pointer[Float64, MutAnyOrigin]
comptime I32Ptr = Pointer[Int32, MutAnyOrigin]
comptime U8Ptr = Pointer[UInt8, MutAnyOrigin]
comptime U64Ptr = Pointer[UInt64, MutAnyOrigin]
comptime HandlePtr = Pointer[Handle, MutAnyOrigin]

# int32_t (*)(ld_world* w, double dt, int64_t tick, void* user)
comptime SystemFn = def(Optional[Handle], Float64, Int64, Optional[Handle]) thin abi("C") -> Int32
# int32_t (*)(ld_world* w, const ld_contact_event* ev, void* user)
comptime ContactFn = def(Optional[Handle], I64Ptr, Optional[Handle]) thin abi("C") -> Int32

# int32_t (*)(ld_world* w, const ld_entity_event* ev, void* user)
comptime EntityEventFn = ContactFn  # the same C signature: a pointer to int64 words

comptime _WORLD_MAGIC = UInt64(0x4C44574F524C4431)  # "LDWORLD1"
comptime _NAV_MAGIC = UInt64(0x4C444E41564D4831)  # "LDNAVMH1"
comptime _DEAD = UInt64(0xDEADDEADDEADDEAD)
comptime _EVENT_WORDS = 5  # tick, a, b, kind, feat
comptime _ENTITY_EVENT_WORDS = 7  # tick, target, at, other, kind, code, value
comptime LD_EVENT_STOP = 1  # an entity subscriber returns it to keep the event from going further up


@fieldwise_init
struct _System(Copyable, ImplicitlyCopyable, Movable):
    var f: SystemFn
    var user: Optional[Handle]
    var phase: Int
    var active: Bool


@fieldwise_init
struct _Sub(Copyable, ImplicitlyCopyable, Movable):
    var f: ContactFn
    var user: Optional[Handle]
    var mask: Int
    var active: Bool


struct _CWorld(Movable):
    var magic: UInt64
    var owner: UInt  # bound thread (pthread_self), 0 = unbound
    var w: EmbedWorld
    var systems: List[_System]
    var subs: List[_Sub]
    var in_step: Bool
    var ev: List[Int64]  # one event, handed to subscribers by pointer
    # 0.10: subscribers on entities; `esub_at` finds those of one entity (NO_ENTITY: the world's own)
    var esubs: List[_Sub]
    var esub_at: Dict[Int64, List[Int]]
    var esub_sweep: Int  # entries of `esub_at` at which those of dead entities are dropped
    var walk: EntityWalk
    var eev: List[Int64]
    var kept: LevelMap  # old -> new handles of the last level change

    def __init__(out self, var w: EmbedWorld):
        self.magic = _WORLD_MAGIC
        self.owner = 0
        self.w = w^
        self.systems = List[_System]()
        self.subs = List[_Sub]()
        self.in_step = False
        self.ev = List[Int64](length=_EVENT_WORDS, fill=0)
        self.esubs = List[_Sub]()
        self.esub_at = Dict[Int64, List[Int]]()
        self.esub_sweep = 64
        self.walk = EntityWalk()
        self.eev = List[Int64](length=_ENTITY_EVENT_WORDS, fill=0)
        self.kept = LevelMap()


struct _CNav(Movable):
    var magic: UInt64
    var nav: EmbedNav
    var error: String

    def __init__(out self, var nav: EmbedNav):
        self.magic = _NAV_MAGIC
        self.nav = nav^
        self.error = String()


comptime WPtr = type_of(alloc[_CWorld](Layout[_CWorld](length=1)).unsafe_leak())
comptime NPtr = type_of(alloc[_CNav](Layout[_CNav](length=1)).unsafe_leak())


def _thread() -> UInt:
    comptime if SERIAL_ONLY:
        return 1  # the wasm build is single-threaded (17.89 W1)
    else:
        return external_call["pthread_self", UInt]()


def _world_any(h: Optional[Handle]) -> Optional[WPtr]:
    """The world behind `h` whatever thread asks; None for null / dead."""
    if not h:
        return None
    var p = h.value().unsafe_bitcast[_CWorld]()
    if p[].magic != _WORLD_MAGIC:
        return None
    return p


def _world(h: Optional[Handle]) -> Optional[WPtr]:
    """The world behind `h`; None for null / dead handles and for a call
    from a thread other than the bound one (`_why` tells which)."""
    var o = _world_any(h)
    if not o:
        return None
    var p = o.value()
    if p[].owner != 0 and p[].owner != _thread():
        return None
    return p


def _why(h: Optional[Handle]) -> Int:
    """Status for a handle `_world` refused."""
    return LD_ERR_THREAD if _world_any(h) else LD_ERR_HANDLE


def _nav(h: Optional[Handle]) -> Optional[NPtr]:
    if not h:
        return None
    var p = h.value().unsafe_bitcast[_CNav]()
    if p[].magic != _NAV_MAGIC:
        return None
    return p


def _v(x: Float32, y: Float32, z: Float32) -> Vec3:
    return Vec3(Real(x), Real(y), Real(z), 0)


def _fail(p: WPtr, code: Int, msg: String) -> Int:
    p[].w.error = msg
    return code


def _live_count(p: WPtr) -> Int:
    var n = 0
    for i in range(len(p[].w.scene.bset.bodies)):
        if not p[].w.scene.bset.is_removed(i):
            n += 1
    return n


def _copy_str(s: String, buf: Optional[U8Ptr], cap: Int64) -> Int64:
    var b = s.as_bytes()
    var n = len(b)
    if buf and cap > 0:
        var d = buf.value()
        var m = min(n, Int(cap) - 1)
        for i in range(m):
            d.unsafe_offset(i)[] = b[i]
        d.unsafe_offset(m)[] = 0
    return Int64(n)


# ------------------------------------------------------------------ version


@export
def ld_abi_version() abi("C") -> UInt32:
    return UInt32((ABI_MAJOR << 16) | ABI_MINOR)


# -------------------------------------------------------------------- world


@export
def ld_world_create(dt: Float64, gx: Float32, gy: Float32, gz: Float32, out_world: Optional[HandlePtr]) abi("C") -> Int32:
    if not out_world:
        return Int32(LD_ERR_ARG)
    try:
        var w = EmbedWorld(dt, _v(gx, gy, gz))
        var p = alloc[_CWorld](Layout[_CWorld](length=1)).unsafe_leak()
        p.unsafe_write(_CWorld(w^))
        out_world.value()[] = p.unsafe_bitcast[NoneType]()
        return Int32(LD_OK)
    except:
        return Int32(LD_ERR_ARG)


@export
def ld_world_destroy(h: Optional[Handle]) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if p[].in_step:
        return Int32(_fail(p, LD_ERR_STATE, "ld_world_destroy: called from a callback"))
    p[].magic = _DEAD
    p.unsafe_deinit_pointee()
    p.unsafe_free()
    return Int32(LD_OK)


@export
def ld_world_last_error(h: Optional[Handle], buf: Optional[U8Ptr], cap: Int64) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    return _copy_str(p[].w.error, buf, cap)


@export
def ld_world_set_solver(h: Optional[Handle], iterations: Int32, substeps: Int32) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.set_solver(Int(iterations), Int(substeps))
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_world_set_gravity(h: Optional[Handle], gx: Float32, gy: Float32, gz: Float32) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.set_gravity(_v(gx, gy, gz))
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_world_set_unit_scale(h: Optional[Handle], per_meter: Float32) abi("C") -> Int32:
    """ROADMAP 17.78 (0.5): host length units per meter."""
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.set_unit_scale(Real(per_meter))
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_world_tick(h: Optional[Handle]) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    return Int64(p[].w.tick)


# ------------------------------------------------------------------- bodies


@export
def ld_body_add_box(
    h: Optional[Handle], px: Float32, py: Float32, pz: Float32, hx: Float32, hy: Float32, hz: Float32, mass: Float32, is_static: Int32
) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    try:
        return p[].w.add_box(_v(px, py, pz), _v(hx, hy, hz), Real(mass), is_static != 0)
    except e:
        return Int64(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_body_add_sphere(
    h: Optional[Handle], px: Float32, py: Float32, pz: Float32, r: Float32, mass: Float32, is_static: Int32
) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    try:
        return p[].w.add_sphere(_v(px, py, pz), Real(r), Real(mass), is_static != 0)
    except e:
        return Int64(_fail(p, LD_ERR_ARG, String(e)))


def _body_err(p: WPtr, b: Int64, e: Error) -> Int:
    if not p[].w.is_alive(b):
        return _fail(p, LD_ERR_STALE, String(e))
    return _fail(p, LD_ERR_ARG, String(e))


@export
def ld_body_remove(h: Optional[Handle], b: Int64) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.remove(b)
        return Int32(LD_OK)
    except e:
        return Int32(_body_err(p, b, e))


@export
def ld_body_alive(h: Optional[Handle], b: Int64) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    return Int32(1) if p[].w.is_alive(b) else Int32(0)


@export
def ld_body_set_velocity(
    h: Optional[Handle], b: Int64, vx: Float32, vy: Float32, vz: Float32, wx: Float32, wy: Float32, wz: Float32
) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.set_velocity(b, _v(vx, vy, vz), _v(wx, wy, wz))
        return Int32(LD_OK)
    except e:
        return Int32(_body_err(p, b, e))


@export
def ld_body_apply_impulse(h: Optional[Handle], b: Int64, jx: Float32, jy: Float32, jz: Float32) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.apply_impulse(b, _v(jx, jy, jz))
        return Int32(LD_OK)
    except e:
        return Int32(_body_err(p, b, e))


@export
def ld_body_teleport(
    h: Optional[Handle], b: Int64, px: Float32, py: Float32, pz: Float32, qx: Float32, qy: Float32, qz: Float32, qw: Float32
) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.teleport(b, _v(px, py, pz), Quat(Real(qx), Real(qy), Real(qz), Real(qw)))
        return Int32(LD_OK)
    except e:
        return Int32(_body_err(p, b, e))


@export
def ld_body_get_state(h: Optional[Handle], b: Int64, out13: Optional[F32Ptr]) abi("C") -> Int32:
    """Output: out13 = position xyz, rotation xyzw, linear velocity xyz, angular velocity xyz."""
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if not out13:
        return Int32(_fail(p, LD_ERR_ARG, "ld_body_get_state: out is null"))
    try:
        var s = p[].w.state(b)
        for k in range(3):
            out13.value().unsafe_offset(k)[] = Float32(s.pos[k])
            out13.value().unsafe_offset(7 + k)[] = Float32(s.vel[k])
            out13.value().unsafe_offset(10 + k)[] = Float32(s.omega[k])
        out13.value().unsafe_offset(3)[] = Float32(s.rot.x)
        out13.value().unsafe_offset(4)[] = Float32(s.rot.y)
        out13.value().unsafe_offset(5)[] = Float32(s.rot.z)
        out13.value().unsafe_offset(6)[] = Float32(s.rot.w)
        return Int32(LD_OK)
    except e:
        return Int32(_body_err(p, b, e))


@export
def ld_world_body_count(h: Optional[Handle]) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    return Int64(_live_count(p))


@export
def ld_world_get_bodies(h: Optional[Handle], handles: Optional[I64Ptr], poses7: Optional[F32Ptr], cap: Int64) abi("C") -> Int64:
    """Live bodies in slot order: handles[i] and poses7[7 i .. 7 i + 6] =
    position xyz, rotation xyzw. Either array may be null."""
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    var n = _live_count(p)
    if Int(cap) < n:
        return Int64(_fail(p, LD_ERR_BUFFER, "ld_world_get_bodies: capacity below ld_world_body_count"))
    ref bset = p[].w.scene.bset
    var j = 0
    for i in range(len(bset.bodies)):
        if bset.is_removed(i):
            continue
        if case .some(hp) = handles:
            hp.unsafe_offset(j)[] = pack_body(bset.id_of(i))
        if case .some(d) = poses7:
            var pos = bset.bodies[i].position()
            var q = bset.bodies[i].rotation()
            d.unsafe_offset(7 * j)[] = Float32(pos[0])
            d.unsafe_offset(7 * j + 1)[] = Float32(pos[1])
            d.unsafe_offset(7 * j + 2)[] = Float32(pos[2])
            d.unsafe_offset(7 * j + 3)[] = Float32(q.x)
            d.unsafe_offset(7 * j + 4)[] = Float32(q.y)
            d.unsafe_offset(7 * j + 5)[] = Float32(q.z)
            d.unsafe_offset(7 * j + 6)[] = Float32(q.w)
        j += 1
    return Int64(n)


# 0.6 (ROADMAP 17.90): the frame export stream. One self-describing little-endian
# record set per call, for a renderer or a recorder that follows the world:
#   header 24 B: u32 magic 0x3146444C ("LDF1"), u32 version 1, i64 body count, i64 tick
#   per live body (slot order) 72 B: i64 handle, f32 pos[3], f32 rot[4] (xyzw),
#   f32 vel[3], f32 omega[3], u32 flags (bit 0 asleep, bit 1 static), u32 material,
#   u32 user_lo
# The buffer must be 8-byte aligned.
comptime _FRAME_MAGIC = 0x3146444C
comptime _FRAME_HEADER = 24
comptime _FRAME_RECORD = 72


@export
def ld_world_frame_size(h: Optional[Handle]) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    return Int64(_FRAME_HEADER + _FRAME_RECORD * _live_count(o.value()))


@export
def ld_world_export_frame(h: Optional[Handle], buf: Optional[U8Ptr], cap: Int64) abi("C") -> Int64:
    """Write the current frame (poses, velocities, flags, materials) to `buf`;
    returns the bytes written or LD_ERR_BUFFER below ld_world_frame_size."""
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    var n = _live_count(p)
    var need = _FRAME_HEADER + _FRAME_RECORD * n
    if Int(cap) < need or not buf:
        return Int64(_fail(p, LD_ERR_BUFFER, "ld_world_export_frame: capacity below ld_world_frame_size"))
    var w64 = buf.value().unsafe_bitcast[Int64]()
    var w32 = buf.value().unsafe_bitcast[UInt32]()
    var f32 = buf.value().unsafe_bitcast[Float32]()
    w32.unsafe_offset(0)[] = UInt32(_FRAME_MAGIC)
    w32.unsafe_offset(1)[] = 1
    w64.unsafe_offset(1)[] = Int64(n)
    w64.unsafe_offset(2)[] = Int64(p[].w.tick)
    ref bset = p[].w.scene.bset
    var j = 0
    for i in range(len(bset.bodies)):
        if bset.is_removed(i):
            continue
        var base = _FRAME_HEADER // 4 + (_FRAME_RECORD // 4) * j  # in 4-byte words
        var id = bset.id_of(i)
        w64.unsafe_offset((_FRAME_HEADER + _FRAME_RECORD * j) // 8)[] = pack_body(id)
        var pos = bset.bodies[i].position()
        var q = bset.bodies[i].rotation()
        var v = bset.bodies[i].linear_velocity()
        var om = bset.bodies[i].omega_world()
        for k in range(3):
            f32.unsafe_offset(base + 2 + k)[] = Float32(pos[k])
            f32.unsafe_offset(base + 9 + k)[] = Float32(v[k])
            f32.unsafe_offset(base + 12 + k)[] = Float32(om[k])
        f32.unsafe_offset(base + 5)[] = Float32(q.x)
        f32.unsafe_offset(base + 6)[] = Float32(q.y)
        f32.unsafe_offset(base + 7)[] = Float32(q.z)
        f32.unsafe_offset(base + 8)[] = Float32(q.w)
        var flags = UInt32(0)
        if bset.sleeping[i]:
            flags |= 1
        if bset.is_static(i):
            flags |= 2
        w32.unsafe_offset(base + 15)[] = flags
        w32.unsafe_offset(base + 16)[] = p[].w._material_of(i)
        var user = UInt64(0)
        try:
            user = p[].w.get_user(pack_body(id))
        except:
            pass
        w32.unsafe_offset(base + 17)[] = UInt32(user & 0xFFFFFFFF)
        j += 1
    return Int64(need)


# ------------------------------------------------------------------ queries


@export
def ld_world_raycast(
    h: Optional[Handle],
    ox: Float32, oy: Float32, oz: Float32,
    dx: Float32, dy: Float32, dz: Float32,
    max_t: Float32,
    out_body: Optional[I64Ptr],
    out_hit7: Optional[F32Ptr],
) abi("C") -> Int32:
    """1 = hit (out_body, out_hit7 = t, point xyz, normal xyz), 0 = miss."""
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        var r = p[].w.raycast(_v(ox, oy, oz), _v(dx, dy, dz), Real(max_t))
        if r.body < 0:
            return Int32(0)
        if case .some(ob) = out_body:
            ob[] = r.body
        if case .some(oh) = out_hit7:
            oh.unsafe_offset(0)[] = Float32(r.t)
            for k in range(3):
                oh.unsafe_offset(1 + k)[] = Float32(r.point[k])
                oh.unsafe_offset(4 + k)[] = Float32(r.normal[k])
        return Int32(1)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


# ------------------------------------------------------- systems and events


@export
def ld_world_add_system(h: Optional[Handle], phase: Int32, f: SystemFn, user: Optional[Handle]) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    if Int(phase) != PHASE_PRE and Int(phase) != PHASE_POST:
        return Int64(_fail(p, LD_ERR_ARG, "ld_world_add_system: phase must be LD_PHASE_PRE or LD_PHASE_POST"))
    p[].systems.append(_System(f, user, Int(phase), True))
    return Int64(len(p[].systems) - 1)


@export
def ld_world_remove_system(h: Optional[Handle], id: Int64) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if id < 0 or Int(id) >= len(p[].systems) or not p[].systems[Int(id)].active:
        return Int32(_fail(p, LD_ERR_ARG, "ld_world_remove_system: unknown system id"))
    p[].systems[Int(id)].active = False
    return Int32(LD_OK)


@export
def ld_world_subscribe_contacts(h: Optional[Handle], kind_mask: Int32, f: ContactFn, user: Optional[Handle]) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    if kind_mask <= 0 or kind_mask > 7:
        return Int64(_fail(p, LD_ERR_ARG, "ld_world_subscribe_contacts: kind_mask must be a non-empty subset of 1 << LD_EVENT_*"))
    p[].subs.append(_Sub(f, user, Int(kind_mask), True))
    return Int64(len(p[].subs) - 1)


@export
def ld_world_unsubscribe(h: Optional[Handle], id: Int64) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if id < 0 or Int(id) >= len(p[].subs) or not p[].subs[Int(id)].active:
        return Int32(_fail(p, LD_ERR_ARG, "ld_world_unsubscribe: unknown subscription id"))
    p[].subs[Int(id)].active = False
    return Int32(LD_OK)


def _run_phase(h: Optional[Handle], p: WPtr, phase: Int) -> Int:
    var i = 0
    while i < len(p[].systems):
        var s = p[].systems[i]
        if s.active and s.phase == phase:
            var rc = s.f(h, p[].w.dt, Int64(p[].w.tick), s.user)
            if rc != 0:
                return _fail(p, LD_ERR_CALLBACK, "system " + String(i) + " returned " + String(rc) + " at tick " + String(p[].w.tick))
        i += 1
    return LD_OK


def _publish(h: Optional[Handle], p: WPtr) -> Int:
    var e = 0
    while e < len(p[].w.tick_events):
        var ev = p[].w.tick_events[e]
        var i = 0
        while i < len(p[].subs):
            var s = p[].subs[i]
            if s.active and (s.mask >> Int(ev.kind)) & 1 == 1:
                p[].ev[0] = ev.tick
                p[].ev[1] = ev.a
                p[].ev[2] = ev.b
                p[].ev[3] = ev.kind
                p[].ev[4] = ev.feat
                var rc = s.f(h, p[].ev.unsafe_ptr().unsafe_origin_cast[MutAnyOrigin](), s.user)
                if rc != 0:
                    return _fail(p, LD_ERR_CALLBACK, "contact subscriber " + String(i) + " returned " + String(rc))
            i += 1
        e += 1
    return LD_OK


def _publish_entities(h: Optional[Handle], p: WPtr) -> Int:
    """Hand this tick's events to the subscribers on entities (`EmbedWorldOf.next_event` gives the order). With no
    subscriber a sent event is dropped."""
    var kinds = 0
    for i in range(len(p[].esubs)):
        if p[].esubs[i].active:
            kinds |= p[].esubs[i].mask
    if kinds == 0 and len(p[].w.ents.sent) == 0:
        return LD_OK
    p[].walk = p[].w.entity_events(kinds & 7)
    while p[].w.next_event(p[].walk):
        var at = p[].walk.at
        var ids = p[].esub_at.get(at, List[Int]())  # a copy: a subscriber may add or remove subscribers
        var stop = False
        for i in ids:
            var s = p[].esubs[i]
            var ev = p[].walk.ev
            if not s.active or (s.mask >> ev.kind) & 1 == 0:
                continue
            p[].eev[0] = Int64(p[].w.tick - 1)
            p[].eev[1] = ev.target
            p[].eev[2] = at
            p[].eev[3] = ev.other
            p[].eev[4] = Int64(ev.kind)
            p[].eev[5] = ev.code
            p[].eev[6] = ev.value
            var rc = s.f(h, p[].eev.unsafe_ptr().unsafe_origin_cast[MutAnyOrigin](), s.user)
            if rc == LD_EVENT_STOP:
                stop = True  # the others on this entity still get it
            elif rc != 0:
                return _fail(p, LD_ERR_CALLBACK, "entity subscriber " + String(i) + " returned " + String(rc))
        if stop:
            p[].walk.stop()
    return LD_OK


def _run_ticks(h: Optional[Handle], p: WPtr, n: Int) -> Int:
    p[].in_step = True
    for _ in range(n):
        var rc = _run_phase(h, p, PHASE_PRE)
        if rc == LD_OK:
            p[].w.physics_tick()
            rc = _publish(h, p)
        if rc == LD_OK:
            rc = _publish_entities(h, p)
        if rc == LD_OK:
            rc = _run_phase(h, p, PHASE_POST)
        if rc != LD_OK:
            p[].in_step = False
            return rc
    p[].in_step = False
    return n


@export
def ld_world_step(h: Optional[Handle], frame_dt: Float64) abi("C") -> Int32:
    """Advance by `frame_dt` seconds of host time; returns the fixed ticks run."""
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if p[].in_step:
        return Int32(_fail(p, LD_ERR_STATE, "ld_world_step: called from a callback"))
    try:
        var n = p[].w.ticks_due(frame_dt)
        return Int32(_run_ticks(h, p, n))
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_world_step_ticks(h: Optional[Handle], n: Int32) abi("C") -> Int32:
    """Run exactly `n` fixed ticks, bypassing the frame-time accumulator."""
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if p[].in_step:
        return Int32(_fail(p, LD_ERR_STATE, "ld_world_step_ticks: called from a callback"))
    if n < 0:
        return Int32(_fail(p, LD_ERR_ARG, "ld_world_step_ticks: n must be >= 0"))
    p[].w.frame_events.clear()
    p[].w.frame_fracture.clear()
    p[].w.frame_bubbles.clear()
    return Int32(_run_ticks(h, p, Int(n)))


@export
def ld_world_event_count(h: Optional[Handle]) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    return Int64(len(p[].w.frame_events))


@export
def ld_world_get_events(h: Optional[Handle], dst: Optional[I64Ptr], cap: Int64) abi("C") -> Int64:
    """Contact events of the last step call, as ld_contact_event records."""
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    var n = len(p[].w.frame_events)
    if Int(cap) < n or (n > 0 and not dst):
        return Int64(_fail(p, LD_ERR_BUFFER, "ld_world_get_events: capacity below ld_world_event_count"))
    for i in range(n):
        var e = p[].w.frame_events[i]
        dst.value().unsafe_offset(_EVENT_WORDS * i)[] = e.tick
        dst.value().unsafe_offset(_EVENT_WORDS * i + 1)[] = e.a
        dst.value().unsafe_offset(_EVENT_WORDS * i + 2)[] = e.b
        dst.value().unsafe_offset(_EVENT_WORDS * i + 3)[] = e.kind
        dst.value().unsafe_offset(_EVENT_WORDS * i + 4)[] = e.feat
    return Int64(n)


# 0.6 (ROADMAP 17.90): the richer contact record. 13 int64 words = 104 bytes:
# tick, a, b, kind, feature, then 16 four-byte words (floats unless noted):
#   [0] normal_impulse [1] force [2] approach [3] peak [4..6] point [7..9] normal
#   [10..12] tangent_vel [13] material_a (u32) [14] material_b (u32) [15] flags (u32)
comptime _EVENT_EX_WORDS = 13
comptime _EVENT_EX_TAIL = 10  # first 4-byte word after the five int64 header fields
comptime LD_EVENT_FLAG_PERSISTENT = 1


@export
def ld_world_get_events_ex(h: Optional[Handle], dst: Optional[I64Ptr], cap: Int64) abi("C") -> Int64:
    """Like ld_world_get_events, as ld_contact_event_ex records (0.6)."""
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    var n = len(p[].w.frame_events)
    if Int(cap) < n or (n > 0 and not dst):
        return Int64(_fail(p, LD_ERR_BUFFER, "ld_world_get_events_ex: capacity below ld_world_event_count"))
    for i in range(n):
        var e = p[].w.frame_events[i]
        var base = _EVENT_EX_WORDS * i
        dst.value().unsafe_offset(base)[] = e.tick
        dst.value().unsafe_offset(base + 1)[] = e.a
        dst.value().unsafe_offset(base + 2)[] = e.b
        dst.value().unsafe_offset(base + 3)[] = e.kind
        dst.value().unsafe_offset(base + 4)[] = e.feat
        var f = dst.value().unsafe_bitcast[Float32]()
        var u = dst.value().unsafe_bitcast[UInt32]()
        var t = 2 * base + _EVENT_EX_TAIL
        f.unsafe_offset(t)[] = e.impulse
        f.unsafe_offset(t + 1)[] = e.force
        f.unsafe_offset(t + 2)[] = e.approach
        f.unsafe_offset(t + 3)[] = e.peak
        for k in range(3):
            f.unsafe_offset(t + 4 + k)[] = Float32(e.point[k])
            f.unsafe_offset(t + 7 + k)[] = Float32(e.normal[k])
            f.unsafe_offset(t + 10 + k)[] = Float32(e.tvel[k])
        u.unsafe_offset(t + 13)[] = e.mat_a
        u.unsafe_offset(t + 14)[] = e.mat_b
        u.unsafe_offset(t + 15)[] = UInt32(LD_EVENT_FLAG_PERSISTENT) if e.kind == 1 else UInt32(0)
    return Int64(n)


@export
def ld_body_set_material(h: Optional[Handle], b: Int64, material: UInt32) abi("C") -> Int32:
    """Host material id (0 = none), reported as material_a / material_b on the
    body's contact events (0.6). Not saved with the world: set it again after a load."""
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.set_material(b, material)
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_STALE, String(e)))


@export
def ld_body_get_material(h: Optional[Handle], b: Int64, dst: Optional[Pointer[UInt32, MutAnyOrigin]]) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if not dst:
        return Int32(_fail(p, LD_ERR_ARG, "ld_body_get_material: out is null"))
    try:
        dst.value()[] = p[].w.get_material(b)
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_STALE, String(e)))


# 0.6 (ROADMAP 17.90): a destructible box. Fracture events are 5 int64 words:
# tick, kind (0 bond broken, 1 evicted), bond index, fragment a, fragment b
# (body handles; -1 = an external body or none).
comptime _FRACTURE_WORDS = 5


@export
def ld_world_add_fracture_box(
    h: Optional[Handle],
    px: Float32,
    py: Float32,
    pz: Float32,
    hx: Float32,
    hy: Float32,
    hz: Float32,
    pieces: Int32,
    seed: Int32,
    stress: Float32,
    density: Float32,
    first: Optional[I64Ptr],
) abi("C") -> Int64:
    """Add a box of `pieces` welded Voronoi fragments (one fractured object per
    world). Returns the fragment count; `first` receives the first fragment's
    handle. Each weld breaks at `stress` (Pa) times its seam area. Such a world
    cannot be saved or loaded (LD_ERR_STATE)."""
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    try:
        var f = p[].w.add_fracture_box(
            Vec3(Real(px), Real(py), Real(pz), 0),
            Vec3(Real(hx), Real(hy), Real(hz), 0),
            Int(pieces),
            Int(seed),
            Real(stress),
            Real(density),
        )
        if first:
            first.value()[] = f
        return Int64(p[].w.fracture.fragments())
    except e:
        return Int64(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_world_get_fragments(h: Optional[Handle], dst: Optional[I64Ptr], cap: Int64) abi("C") -> Int64:
    """Body handles of every fragment (index = the fragment ids used by fracture events)."""
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    var n = p[].w.fracture.fragments()
    if Int(cap) < n or (n > 0 and not dst):
        return Int64(_fail(p, LD_ERR_BUFFER, "ld_world_get_fragments: capacity below the fragment count"))
    for i in range(n):
        dst.value().unsafe_offset(i)[] = p[].w.fragment_handle(i)
    return Int64(n)


@export
def ld_world_fracture_event_count(h: Optional[Handle]) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    return Int64(len(o.value()[].w.frame_fracture))


@export
def ld_world_get_fracture_events(h: Optional[Handle], dst: Optional[I64Ptr], cap: Int64) abi("C") -> Int64:
    """Fracture events of the last step call, as ld_fracture_event records."""
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    var n = len(p[].w.frame_fracture)
    if Int(cap) < n or (n > 0 and not dst):
        return Int64(_fail(p, LD_ERR_BUFFER, "ld_world_get_fracture_events: capacity below ld_world_fracture_event_count"))
    for i in range(n):
        var e = p[].w.frame_fracture[i]
        var base = _FRACTURE_WORDS * i
        dst.value().unsafe_offset(base)[] = e.tick
        dst.value().unsafe_offset(base + 1)[] = e.kind
        dst.value().unsafe_offset(base + 2)[] = e.bond
        dst.value().unsafe_offset(base + 3)[] = e.a
        dst.value().unsafe_offset(base + 4)[] = e.b
    return Int64(n)


# 0.6 (ROADMAP 17.90): a 2D FLIP water tank and its bubble events. A bubble event is
# 4 int64 words (ld_bubble_event): tick, then x|y and u|v as float32 pairs, then 0.
comptime _BUBBLE_WORDS = 4


@export
def ld_world_add_water(
    h: Optional[Handle],
    nx: Int32,
    ny: Int32,
    cell: Float32,
    x0: Float32,
    y0: Float32,
    x1: Float32,
    y1: Float32,
    seed: Int32,
) abi("C") -> Int64:
    """Add a 2D FLIP tank (xy plane, nx x ny cells of `cell` metres, walls all
    round) filled over [x0, x1] x [y0, y1]; gravity is the world's -y. One tank
    per world; such a world cannot be saved or loaded (LD_ERR_STATE). Returns
    the water particle count."""
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    try:
        return Int64(p[].w.add_water(Int(nx), Int(ny), Real(cell), Real(x0), Real(y0), Real(x1), Real(y1), Int(seed)))
    except e:
        return Int64(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_world_bubble_event_count(h: Optional[Handle]) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    return Int64(len(o.value()[].w.frame_bubbles))


@export
def ld_world_get_bubble_events(h: Optional[Handle], dst: Optional[I64Ptr], cap: Int64) abi("C") -> Int64:
    """Particles that turned into air bubbles during the last step call, as
    ld_bubble_event records."""
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    var n = len(p[].w.frame_bubbles)
    if Int(cap) < n or (n > 0 and not dst):
        return Int64(_fail(p, LD_ERR_BUFFER, "ld_world_get_bubble_events: capacity below ld_world_bubble_event_count"))
    for i in range(n):
        var e = p[].w.frame_bubbles[i]
        var base = _BUBBLE_WORDS * i
        dst.value().unsafe_offset(base)[] = e.tick
        var f = dst.value().unsafe_bitcast[Float32]()
        f.unsafe_offset(2 * base + 2)[] = e.x
        f.unsafe_offset(2 * base + 3)[] = e.y
        f.unsafe_offset(2 * base + 4)[] = e.u
        f.unsafe_offset(2 * base + 5)[] = e.v
        dst.value().unsafe_offset(base + 3)[] = 0
    return Int64(n)


# ---------------------------------------------------------- save / restore


@export
def ld_world_save_size(h: Optional[Handle]) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    if p[].w.fracture_on or p[].w.water_on:
        return Int64(_fail(p, LD_ERR_STATE, "ld_world_save_size: a fractured object or water tank is not saveable yet"))
    return Int64(len(p[].w.save()))


@export
def ld_world_save(h: Optional[Handle], buf: Optional[U8Ptr], cap: Int64) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    if p[].w.fracture_on or p[].w.water_on:
        return Int64(_fail(p, LD_ERR_STATE, "ld_world_save: a fractured object or water tank is not saveable yet"))
    var blob = p[].w.save()
    if Int(cap) < len(blob) or not buf:
        return Int64(_fail(p, LD_ERR_BUFFER, "ld_world_save: capacity below ld_world_save_size"))
    var d = buf.value()
    var src = blob.unsafe_ptr()
    for i in range(len(blob)):
        d.unsafe_offset(i)[] = src.unsafe_offset(i)[]
    return Int64(len(blob))


@export
def ld_world_load(h: Optional[Handle], data: Optional[U8Ptr], n: Int64) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if p[].in_step:
        return Int32(_fail(p, LD_ERR_STATE, "ld_world_load: called from a callback"))
    if n < 0 or (n > 0 and not data):
        return Int32(_fail(p, LD_ERR_ARG, "ld_world_load: bad buffer"))
    var blob = List[UInt8](length=Int(n), fill=0)
    if n > 0:
        var src = data.value()
        var d = blob.unsafe_ptr()
        for i in range(Int(n)):
            d.unsafe_offset(i)[] = src.unsafe_offset(i)[]
    try:
        p[].w.load(blob)
        p[].kept = LevelMap()
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_FORMAT, String(e)))


def _text(bytes: List[UInt8]) raises -> String:
    var at = 0
    return read_text(bytes, at, len(bytes), "text from the host")


def _names(p: Optional[U8Ptr]) raises -> List[String]:
    """The registered names a host passes as one NUL-terminated string, names separated by '\n' (NULL or "" = none). Raises on one that is not UTF-8."""
    var out = List[String]()
    if not p:
        return out^
    var src = p.value()
    var cur = List[UInt8]()
    var i = 0
    while src.unsafe_offset(i)[] != 0:
        var c = src.unsafe_offset(i)[]
        if c == 10:
            if len(cur) > 0:
                out.append(_text(cur))
            cur = List[UInt8]()
        else:
            cur.append(c)
        i += 1
    if len(cur) > 0:
        out.append(_text(cur))
    return out^


@export
def ld_world_transfer_size(h: Optional[Handle], registered: Optional[U8Ptr]) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    try:
        return Int64(len(transfer_save(p[].w, _names(registered))))
    except e:
        return Int64(_fail(p, LD_ERR_STATE, String(e)))


@export
def ld_world_transfer_save(h: Optional[Handle], registered: Optional[U8Ptr], buf: Optional[U8Ptr], cap: Int64) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    try:
        var blob = transfer_save(p[].w, _names(registered))
        if Int(cap) < len(blob) or not buf:
            return Int64(_fail(p, LD_ERR_BUFFER, "ld_world_transfer_save: capacity below ld_world_transfer_size"))
        var d = buf.value()
        var src = blob.unsafe_ptr()
        for i in range(len(blob)):
            d.unsafe_offset(i)[] = src.unsafe_offset(i)[]
        return Int64(len(blob))
    except e:
        return Int64(_fail(p, LD_ERR_STATE, String(e)))


@export
def ld_world_transfer_load(h: Optional[Handle], registered: Optional[U8Ptr], data: Optional[U8Ptr], n: Int64) abi("C") -> Int32:
    """0 or a negative status: LD_ERR_XFER_* (-101 .. -107) say which transfer check failed and leave the world
    unchanged; the usual LD_ERR_* for a bad handle, buffer or state."""
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if p[].in_step:
        return Int32(_fail(p, LD_ERR_STATE, "ld_world_transfer_load: called from a callback"))
    if n < 0 or (n > 0 and not data):
        return Int32(_fail(p, LD_ERR_ARG, "ld_world_transfer_load: bad buffer"))
    var blob = List[UInt8](length=Int(n), fill=0)
    if n > 0:
        var src = data.value()
        var d = blob.unsafe_ptr()
        for i in range(Int(n)):
            d.unsafe_offset(i)[] = src.unsafe_offset(i)[]
    var names: List[String]
    try:
        names = _names(registered)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, "ld_world_transfer_load: " + String(e)))
    var status = transfer_check(p[].w, blob, names)
    if status != XFER_OK:
        return Int32(_fail(p, -100 + status, "ld_world_transfer_load: " + String(status)))
    try:
        transfer_load(p[].w, blob, names)
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_FORMAT, String(e)))


@export
def ld_world_hash(h: Optional[Handle], dst: Optional[U64Ptr]) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if not dst:
        return Int32(_fail(p, LD_ERR_ARG, "ld_world_hash: out is null"))
    dst.value()[] = p[].w.hash()
    return Int32(LD_OK)


@export
def ld_world_capture_begin(h: Optional[Handle], key_every: Int32) abi("C") -> Int32:
    """Start recording a physics capture of every tick (17.80); restarts a
    running one."""
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if key_every < 1:
        return Int32(_fail(p, LD_ERR_ARG, "ld_world_capture_begin: key_every must be >= 1"))
    try:
        p[].w.capture_begin(Int(key_every))
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))
    return Int32(LD_OK)


@export
def ld_world_capture_end(h: Optional[Handle]) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    o.value()[].w.capture_end()
    return Int32(LD_OK)


@export
def ld_world_capture_size(h: Optional[Handle]) abi("C") -> Int64:
    """Bytes of the capture's file image so far."""
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    return Int64(len(o.value()[].w.capture.to_bytes()))


@export
def ld_world_capture_read(h: Optional[Handle], buf: Optional[U8Ptr], cap: Int64) abi("C") -> Int64:
    """Copy the capture's file image (readable by `physics.capture.CaptureReader`)."""
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    var blob = p[].w.capture.to_bytes()
    if Int(cap) < len(blob) or not buf:
        return Int64(_fail(p, LD_ERR_BUFFER, "ld_world_capture_read: capacity below ld_world_capture_size"))
    var d = buf.value()
    var src = blob.unsafe_ptr()
    for i in range(len(blob)):
        d.unsafe_offset(i)[] = src.unsafe_offset(i)[]
    return Int64(len(blob))


# --------------------------------------------------------------- navigation


@export
def ld_nav_bake(verts_xyz: Optional[F32Ptr], nverts: Int64, tris: Optional[I32Ptr], nidx: Int64, cfg7: Optional[F32Ptr], out_nav: Optional[HandlePtr]) abi("C") -> Int32:
    """Config: cfg7 = cell_size, cell_height, agent_height, agent_radius, max_climb,
    max_slope_deg, tile_size (null = defaults)."""
    if not out_nav or nverts <= 0 or nidx <= 0 or not verts_xyz or not tris:
        return Int32(LD_ERR_ARG)
    var vs = List[Vec3](capacity=Int(nverts))
    for i in range(Int(nverts)):
        vs.append(_v(verts_xyz.value().unsafe_offset(3 * i)[], verts_xyz.value().unsafe_offset(3 * i + 1)[], verts_xyz.value().unsafe_offset(3 * i + 2)[]))
    var ts = List[Int](capacity=Int(nidx))
    for i in range(Int(nidx)):
        ts.append(Int(tris.value().unsafe_offset(i)[]))
    var cfg = NavBakeConfig.default()
    if case .some(c7) = cfg7:
        cfg = NavBakeConfig(Real(c7.unsafe_offset(0)[]), Real(c7.unsafe_offset(1)[]), Real(c7.unsafe_offset(2)[]), Real(c7.unsafe_offset(3)[]), Real(c7.unsafe_offset(4)[]), Real(c7.unsafe_offset(5)[]), Int(c7.unsafe_offset(6)[]))
    try:
        var nav = EmbedNav(vs, ts, cfg)
        var p = alloc[_CNav](Layout[_CNav](length=1)).unsafe_leak()
        p.unsafe_write(_CNav(nav^))
        out_nav.value()[] = p.unsafe_bitcast[NoneType]()
        return Int32(LD_OK)
    except:
        return Int32(LD_ERR_ARG)


@export
def ld_nav_destroy(h: Optional[Handle]) abi("C") -> Int32:
    var o = _nav(h)
    if not o:
        return Int32(LD_ERR_HANDLE)
    var p = o.value()
    p[].magic = _DEAD
    p.unsafe_deinit_pointee()
    p.unsafe_free()
    return Int32(LD_OK)


@export
def ld_nav_poly_count(h: Optional[Handle]) abi("C") -> Int64:
    var o = _nav(h)
    if not o:
        return Int64(LD_ERR_HANDLE)
    var p = o.value()
    return Int64(p[].nav.poly_count())


@export
def ld_nav_find_path(
    h: Optional[Handle], sx: Float32, sy: Float32, sz: Float32, gx: Float32, gy: Float32, gz: Float32, out_xyz: Optional[F32Ptr], cap: Int64
) abi("C") -> Int64:
    """Corner points start .. goal; 0 = no path."""
    var o = _nav(h)
    if not o:
        return Int64(LD_ERR_HANDLE)
    var p = o.value()
    try:
        var path = p[].nav.find_path(_v(sx, sy, sz), _v(gx, gy, gz))
        if not path.found:
            return 0
        var n = len(path.points)
        if Int(cap) < n or not out_xyz:
            p[].error = "ld_nav_find_path: capacity below the path's point count (" + String(n) + ")"
            return Int64(LD_ERR_BUFFER)
        for i in range(n):
            for k in range(3):
                out_xyz.value().unsafe_offset(3 * i + k)[] = Float32(path.points[i][k])
        return Int64(n)
    except e:
        p[].error = String(e)
        return Int64(LD_ERR_ARG)


@export
def ld_nav_last_error(h: Optional[Handle], buf: Optional[U8Ptr], cap: Int64) abi("C") -> Int64:
    var o = _nav(h)
    if not o:
        return Int64(LD_ERR_HANDLE)
    var p = o.value()
    return _copy_str(p[].error, buf, cap)


# ---------------------------------------------------------------- ABI 0.2 (17.78)


@export
def ld_world_set_poses(h: Optional[Handle], handles: Optional[I64Ptr], poses7: Optional[F32Ptr], n: Int64) abi("C") -> Int64:
    """Write the poses of `n` bodies in one call (handles[i], poses7[7 i ..
    7 i + 6] = position xyz, rotation xyzw); the result equals `n` calls of
    `ld_body_teleport`. Every entry is validated first: on a stale handle
    (LD_ERR_STALE) or a non-finite / zero quaternion pose (LD_ERR_ARG)
    nothing is moved. Returns n."""
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    if n < 0 or (n > 0 and (not handles or not poses7)):
        return Int64(_fail(p, LD_ERR_ARG, "ld_world_set_poses: null array or negative count"))
    var hs = List[Int64](capacity=Int(n))
    var ps = List[Vec3](capacity=Int(n))
    var rs = List[Quat](capacity=Int(n))
    if n == 0:
        return 0
    var d = poses7.value()
    for i in range(Int(n)):
        hs.append(handles.value().unsafe_offset(i)[])
        ps.append(_v(d.unsafe_offset(7 * i)[], d.unsafe_offset(7 * i + 1)[], d.unsafe_offset(7 * i + 2)[]))
        rs.append(Quat(Real(d.unsafe_offset(7 * i + 3)[]), Real(d.unsafe_offset(7 * i + 4)[]), Real(d.unsafe_offset(7 * i + 5)[]), Real(d.unsafe_offset(7 * i + 6)[])))
    try:
        p[].w.teleport_many(hs, ps, rs)
    except e:
        return Int64(_fail(p, LD_ERR_ARG if "finite" in String(e) or "quaternion" in String(e) else LD_ERR_STALE, String(e)))
    return n


@export
def ld_counter_count() abi("C") -> Int64:
    """Number of diagnostic counters (ids 0 .. count - 1)."""
    return Int64(COUNTER_COUNT)


@export
def ld_counter_name(id: Int32, buf: Optional[U8Ptr], cap: Int64) abi("C") -> Int64:
    """Name of counter `id` into buf (NUL-terminated); returns its length,
    or LD_ERR_ARG for an unknown id."""
    if id < 0 or Int(id) >= COUNTER_COUNT:
        return Int64(LD_ERR_ARG)
    return _copy_str(counter_name(Int(id)), buf, cap)


@export
def ld_world_get_counters(h: Optional[Handle], values: Optional[I64Ptr], cap: Int64) abi("C") -> Int64:
    """All counters of the world's scene, indexed by id; returns the count."""
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    if Int(cap) < COUNTER_COUNT or not values:
        return Int64(_fail(p, LD_ERR_BUFFER, "ld_world_get_counters: capacity below ld_counter_count"))
    for i in range(COUNTER_COUNT):
        values.value().unsafe_offset(i)[] = p[].w.scene.counters.get(i)
    return Int64(COUNTER_COUNT)


# ---------------------------------------------------------------- ABI 0.4 (17.78)


@export
def ld_world_bind_thread(h: Optional[Handle], on: Int32) abi("C") -> Int32:
    """Bind (on = 1) the world to the calling thread, so calls from any other
    thread return LD_ERR_THREAD; on = 0 unbinds. Re-binding from a new
    thread hands the world over (the host must make sure the old thread is
    done with it)."""
    var o = _world_any(h)
    if not o:
        return Int32(LD_ERR_HANDLE)
    var p = o.value()
    if on != 0 and on != 1:
        return Int32(LD_ERR_ARG)
    p[].owner = _thread() if on == 1 else 0
    return Int32(LD_OK)


@export
def ld_body_set_layer(h: Optional[Handle], b: Int64, category: UInt32, mask: UInt32) abi("C") -> Int32:
    """Collision layer: the body's category bits and the categories it
    collides with (two bodies touch when each one's mask has the other's
    category)."""
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.set_layer(b, category, mask)
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_STALE, String(e)))


@export
def ld_world_raycast_mask(
    h: Optional[Handle],
    ox: Float32, oy: Float32, oz: Float32,
    dx: Float32, dy: Float32, dz: Float32,
    max_t: Float32,
    mask: UInt32,
    out_body: Optional[I64Ptr],
    out_hit7: Optional[F32Ptr],
) abi("C") -> Int32:
    """`ld_world_raycast` that only sees bodies whose category is in `mask`."""
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        var r = p[].w.raycast(_v(ox, oy, oz), _v(dx, dy, dz), Real(max_t), mask)
        if r.body < 0:
            return Int32(0)
        if case .some(ob) = out_body:
            ob[] = r.body
        if case .some(oh) = out_hit7:
            oh.unsafe_offset(0)[] = Float32(r.t)
            for k in range(3):
                oh.unsafe_offset(1 + k)[] = Float32(r.point[k])
                oh.unsafe_offset(4 + k)[] = Float32(r.normal[k])
        return Int32(1)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_body_set_user(h: Optional[Handle], b: Int64, user: UInt64) abi("C") -> Int32:
    """Attach a host value (node id, pointer bits) to a body; 0 clears. It is
    saved with the world and dropped with the body."""
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.set_user(b, user)
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_STALE, String(e)))


@export
def ld_body_get_user(h: Optional[Handle], b: Int64, dst: Optional[U64Ptr]) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if not dst:
        return Int32(_fail(p, LD_ERR_ARG, "ld_body_get_user: null output"))
    try:
        dst.value()[] = p[].w.get_user(b)
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_STALE, String(e)))


@export
def ld_world_find_user(h: Optional[Handle], user: UInt64) abi("C") -> Int64:
    """The live body carrying host value `user` (lowest slot if several),
    or LD_ERR_STALE when none does (and for 0)."""
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    var r = p[].w.find_user(user)
    if r < 0:
        return Int64(_fail(p, LD_ERR_STALE, "ld_world_find_user: no body carries this value"))
    return r


# ------------------------------------------- 0.8: what EmbedWorld already had

# ROADMAP 17.97 (the capability table): capsules, kinematic bodies, surface materials and the four joint kinds were
# reachable from Mojo hosts through EmbedWorld but not from C. Each function below is one EmbedWorld call.


@export
def ld_body_add_capsule(
    h: Optional[Handle], px: Float32, py: Float32, pz: Float32, r: Float32, half_len: Float32, mass: Float32,
    is_static: Int32,
) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    try:
        return p[].w.add_capsule(_v(px, py, pz), Real(r), Real(half_len), Real(mass), is_static != 0)
    except e:
        return Int64(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_body_set_kinematic(h: Optional[Handle], b: Int64) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.set_kinematic(b)
        return Int32(LD_OK)
    except e:
        return Int32(_body_err(p, b, e))


@export
def ld_material_set_friction(h: Optional[Handle], material: Int32, mu: Float32) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.set_material_friction(Int(material), Real(mu))
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_material_set_softness(h: Optional[Handle], material: Int32, hertz: Float32, zeta: Float32) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.set_material_softness(Int(material), Real(hertz), Real(zeta))
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


def _joint_err(p: WPtr, a: Int64, b: Int64, e: Error) -> Int:
    if not p[].w.is_alive(a) or not p[].w.is_alive(b):
        return _fail(p, LD_ERR_STALE, String(e))
    return _fail(p, LD_ERR_ARG, String(e))


@export
def ld_joint_add_ball(
    h: Optional[Handle], a: Int64, b: Int64, lax: Float32, lay: Float32, laz: Float32, lbx: Float32, lby: Float32,
    lbz: Float32,
) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    try:
        return Int64(p[].w.add_ball_joint(a, b, _v(lax, lay, laz), _v(lbx, lby, lbz)))
    except e:
        return Int64(_joint_err(p, a, b, e))


@export
def ld_joint_add_distance(
    h: Optional[Handle], a: Int64, b: Int64, lax: Float32, lay: Float32, laz: Float32, lbx: Float32, lby: Float32,
    lbz: Float32, rest: Float32,
) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    try:
        return Int64(p[].w.add_distance_joint(a, b, _v(lax, lay, laz), _v(lbx, lby, lbz), Real(rest)))
    except e:
        return Int64(_joint_err(p, a, b, e))


@export
def ld_joint_add_hinge(
    h: Optional[Handle], a: Int64, b: Int64, lax: Float32, lay: Float32, laz: Float32, lbx: Float32, lby: Float32,
    lbz: Float32, ax: Float32, ay: Float32, az: Float32,
) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    try:
        return Int64(p[].w.add_hinge_joint(a, b, _v(lax, lay, laz), _v(lbx, lby, lbz), _v(ax, ay, az)))
    except e:
        return Int64(_joint_err(p, a, b, e))


@export
def ld_joint_add_weld(
    h: Optional[Handle], a: Int64, b: Int64, lax: Float32, lay: Float32, laz: Float32, lbx: Float32, lby: Float32,
    lbz: Float32,
) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    try:
        return Int64(p[].w.add_weld_joint(a, b, _v(lax, lay, laz), _v(lbx, lby, lbz)))
    except e:
        return Int64(_joint_err(p, a, b, e))


@export
def ld_joint_remove(h: Optional[Handle], j: Int64) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if j < 0 or j >= Int64(p[].w.joint_count()):
        return Int32(_fail(p, LD_ERR_ARG, "ld_joint_remove: no joint with this index"))
    try:
        p[].w.remove_joint(Int(j))
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_world_joint_count(h: Optional[Handle]) abi("C") -> Int64:
    """Joint slots ever added, removed ones included (indices never shift)."""
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    return Int64(o.value()[].w.joint_count())


# ------------------------------------------- 0.9: what the scene already had (17.97, step 2 batch A)


def _write_handles(p: WPtr, hs: List[Int64], dst: Optional[I64Ptr], cap: Int64, what: String) -> Int64:
    """Count only when `dst` is null; LD_ERR_BUFFER when `cap` is short."""
    if not dst:
        return Int64(len(hs))
    if Int(cap) < len(hs):
        return Int64(_fail(p, LD_ERR_BUFFER, what + ": capacity below the number of handles found"))
    for i in range(len(hs)):
        dst.value().unsafe_offset(i)[] = hs[i]
    return Int64(len(hs))


def _q(x: Float32, y: Float32, z: Float32, w: Float32) -> Quat:
    return Quat(Real(x), Real(y), Real(z), Real(w))


@export
def ld_world_overlap_sphere(
    h: Optional[Handle], cx: Float32, cy: Float32, cz: Float32, r: Float32, mask: UInt32, dst: Optional[I64Ptr], cap: Int64
) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    try:
        return _write_handles(p, p[].w.overlap_sphere(_v(cx, cy, cz), Real(r), mask), dst, cap, "ld_world_overlap_sphere")
    except e:
        return Int64(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_world_overlap_box(
    h: Optional[Handle], cx: Float32, cy: Float32, cz: Float32, hx: Float32, hy: Float32, hz: Float32,
    qx: Float32, qy: Float32, qz: Float32, qw: Float32, mask: UInt32, dst: Optional[I64Ptr], cap: Int64,
) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    try:
        var hs = p[].w.overlap_box(_v(cx, cy, cz), _v(hx, hy, hz), _q(qx, qy, qz, qw), mask)
        return _write_handles(p, hs, dst, cap, "ld_world_overlap_box")
    except e:
        return Int64(_fail(p, LD_ERR_ARG, String(e)))


def _write_sweep(r: SweepResult, out_body: Optional[I64Ptr], out_hit8: Optional[F32Ptr]) -> Int32:
    if r.body < 0:
        return Int32(0)
    if case .some(ob) = out_body:
        ob[] = r.body
    if case .some(oh) = out_hit8:
        oh.unsafe_offset(0)[] = Float32(r.t)
        for k in range(3):
            oh.unsafe_offset(1 + k)[] = Float32(r.point[k])
            oh.unsafe_offset(4 + k)[] = Float32(r.normal[k])
        oh.unsafe_offset(7)[] = Float32(1) if r.start_solid else Float32(0)
    return Int32(1)


@export
def ld_world_sweep_sphere(
    h: Optional[Handle], px: Float32, py: Float32, pz: Float32, r: Float32, dx: Float32, dy: Float32, dz: Float32,
    max_t: Float32, mask: UInt32, out_body: Optional[I64Ptr], out_hit8: Optional[F32Ptr],
) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        return _write_sweep(p[].w.sweep_sphere(_v(px, py, pz), Real(r), _v(dx, dy, dz), Real(max_t), mask), out_body, out_hit8)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_world_sweep_box(
    h: Optional[Handle], px: Float32, py: Float32, pz: Float32, hx: Float32, hy: Float32, hz: Float32,
    qx: Float32, qy: Float32, qz: Float32, qw: Float32, dx: Float32, dy: Float32, dz: Float32, max_t: Float32,
    mask: UInt32, out_body: Optional[I64Ptr], out_hit8: Optional[F32Ptr],
) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        var r = p[].w.sweep_box(_v(px, py, pz), _v(hx, hy, hz), _q(qx, qy, qz, qw), _v(dx, dy, dz), Real(max_t), mask)
        return _write_sweep(r, out_body, out_hit8)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


def _vec_list(xyz: Optional[F32Ptr], n: Int64) -> List[Vec3]:
    var out = List[Vec3](capacity=Int(n))
    if case .some(a) = xyz:
        for i in range(Int(n)):
            out.append(_v(a.unsafe_offset(3 * i)[], a.unsafe_offset(3 * i + 1)[], a.unsafe_offset(3 * i + 2)[]))
    return out^


@export
def ld_body_add_hull(
    h: Optional[Handle], px: Float32, py: Float32, pz: Float32, verts_xyz: Optional[F32Ptr], nverts: Int64,
    mass: Float32, is_static: Int32,
) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    if not verts_xyz or nverts < 0:
        return Int64(_fail(p, LD_ERR_ARG, "ld_body_add_hull: vertices are null"))
    try:
        return p[].w.add_hull(_v(px, py, pz), _vec_list(verts_xyz, nverts), Real(mass), is_static != 0)
    except e:
        return Int64(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_body_add_trimesh(
    h: Optional[Handle], px: Float32, py: Float32, pz: Float32, verts_xyz: Optional[F32Ptr], nverts: Int64,
    tris: Optional[I32Ptr], nidx: Int64,
) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    if not verts_xyz or not tris or nverts < 0 or nidx < 0:
        return Int64(_fail(p, LD_ERR_ARG, "ld_body_add_trimesh: vertices or indices are null"))
    var ts = List[Int](capacity=Int(nidx))
    for i in range(Int(nidx)):
        ts.append(Int(tris.value().unsafe_offset(i)[]))
    try:
        return p[].w.add_trimesh(_v(px, py, pz), _vec_list(verts_xyz, nverts), ts)
    except e:
        return Int64(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_body_add_heightfield(
    h: Optional[Handle], heights: Optional[F32Ptr], nx: Int32, nz: Int32, cell: Float32, ox: Float32, oz: Float32
) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    if not heights or nx < 2 or nz < 2:
        return Int64(_fail(p, LD_ERR_ARG, "ld_body_add_heightfield: need heights and nx, nz >= 2"))
    var hs = List[Real](capacity=Int(nx) * Int(nz))
    for i in range(Int(nx) * Int(nz)):
        hs.append(Real(heights.value().unsafe_offset(i)[]))
    try:
        return p[].w.add_heightfield(hs, Int(nx), Int(nz), Real(cell), Real(ox), Real(oz))
    except e:
        return Int64(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_joint_set_limits(h: Optional[Handle], j: Int64, lo: Float32, hi: Float32) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.set_joint_limits(Int(j), Real(lo), Real(hi))
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_joint_set_motor(
    h: Optional[Handle], j: Int64, mode: Int32, target: Float32, max_force: Float32, hertz: Float32, zeta: Float32
) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        guard case .some(m) = MotorMode.from_code(Int(mode)) else:
            raise Error("ContactScene6.set_joint_motor: unknown mode")
        p[].w.set_joint_motor(Int(j), m, Real(target), Real(max_force), Real(hertz), Real(zeta))
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_joint_set_spring(h: Optional[Handle], j: Int64, hertz: Float32, zeta: Float32, rest: Float32) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.set_joint_spring(Int(j), Real(hertz), Real(zeta), Real(rest))
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_joint_set_break(h: Optional[Handle], j: Int64, force: Float32, torque: Float32) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.set_joint_break(Int(j), Real(force), Real(torque))
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))

# ------------------------------------------- 0.11: shape assets (17.97, slice 6)


def _int_list(a: Optional[I32Ptr], n: Int64) -> List[Int]:
    var out = List[Int](capacity=Int(n))
    if case .some(p) = a:
        for i in range(Int(n)):
            out.append(Int(p.unsafe_offset(i)[]))
    return out^


@export
def ld_asset_define_hull(h: Optional[Handle], asset: UInt64, verts_xyz: Optional[F32Ptr], nverts: Int64) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if not verts_xyz or nverts < 0:
        return Int32(_fail(p, LD_ERR_ARG, "ld_asset_define_hull: vertices are null"))
    try:
        p[].w.define_hull(asset, _vec_list(verts_xyz, nverts))
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_asset_define_trimesh(
    h: Optional[Handle], asset: UInt64, verts_xyz: Optional[F32Ptr], nverts: Int64, tris: Optional[I32Ptr], nidx: Int64
) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if not verts_xyz or not tris or nverts < 0 or nidx < 0:
        return Int32(_fail(p, LD_ERR_ARG, "ld_asset_define_trimesh: vertices or indices are null"))
    try:
        p[].w.define_trimesh(asset, _vec_list(verts_xyz, nverts), _int_list(tris, nidx))
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_asset_define_heightfield(
    h: Optional[Handle], asset: UInt64, heights: Optional[F32Ptr], nx: Int32, nz: Int32, cell: Float32, ox: Float32, oz: Float32
) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if not heights or nx < 2 or nz < 2:
        return Int32(_fail(p, LD_ERR_ARG, "ld_asset_define_heightfield: need heights and nx, nz >= 2"))
    var hs = List[Real](capacity=Int(nx) * Int(nz))
    for i in range(Int(nx) * Int(nz)):
        hs.append(Real(heights.value().unsafe_offset(i)[]))
    try:
        p[].w.define_heightfield(asset, hs, Int(nx), Int(nz), Real(cell), Real(ox), Real(oz))
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_body_add_asset(
    h: Optional[Handle], asset: UInt64, px: Float32, py: Float32, pz: Float32, qx: Float32, qy: Float32, qz: Float32,
    qw: Float32, mass: Float32, is_static: Int32,
) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    try:
        return p[].w.add_asset(asset, _v(px, py, pz), Quat(Real(qx), Real(qy), Real(qz), Real(qw)), Real(mass), is_static != 0)
    except e:
        return Int64(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_body_get_asset(h: Optional[Handle], b: Int64, dst: Optional[U64Ptr]) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if not dst:
        return Int32(_fail(p, LD_ERR_ARG, "ld_body_get_asset: null output"))
    try:
        dst.value()[] = p[].w.get_asset(b)
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_STALE, String(e)))


# ------------------------------------------- 0.10: entities (17.97, step 2)


def _ent_err(p: WPtr, e: Int64, err: Error) -> Int:
    return _fail(p, LD_ERR_ARG if p[].w.entity_alive(e) else LD_ERR_STALE, String(err))


@export
def ld_body_entity(h: Optional[Handle], b: Int64) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    try:
        return p[].w.entity_of(b)
    except e:
        return Int64(_body_err(p, b, e))


@export
def ld_entity_spawn(
    h: Optional[Handle], parent: Int64, px: Float32, py: Float32, pz: Float32,
    qx: Float32, qy: Float32, qz: Float32, qw: Float32, dim: Int32, plane: Int32,
) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    try:
        return p[].w.spawn_entity(parent, _v(px, py, pz), _q(qx, qy, qz, qw), Int(dim), Int(plane))
    except e:
        if parent == NO_ENTITY:
            return Int64(_fail(p, LD_ERR_ARG, String(e)))
        return Int64(_ent_err(p, parent, e))


@export
def ld_entity_despawn(h: Optional[Handle], e: Int64) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.despawn_entity(e)
        return Int32(LD_OK)
    except err:
        return Int32(_fail(p, LD_ERR_STATE if p[].w.entity_alive(e) else LD_ERR_STALE, String(err)))


@export
def ld_entity_alive(h: Optional[Handle], e: Int64) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    return Int32(1) if o.value()[].w.entity_alive(e) else Int32(0)


@export
def ld_entity_set_parent(h: Optional[Handle], e: Int64, parent: Int64) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.set_entity_parent(e, parent)
        return Int32(LD_OK)
    except err:
        var stale_parent = parent != NO_ENTITY and not p[].w.entity_alive(parent)
        return Int32(_ent_err(p, parent if stale_parent else e, err))


@export
def ld_entity_get_parent(h: Optional[Handle], e: Int64, dst: Optional[I64Ptr]) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if not dst:
        return Int32(_fail(p, LD_ERR_ARG, "ld_entity_get_parent: out is null"))
    try:
        dst.value()[] = p[].w.entity_parent(e)
        return Int32(LD_OK)
    except err:
        return Int32(_ent_err(p, e, err))


@export
def ld_entity_children(h: Optional[Handle], e: Int64, dst: Optional[I64Ptr], cap: Int64) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    try:
        return _write_handles(p, p[].w.entity_children(e), dst, cap, "ld_entity_children")
    except err:
        return Int64(_ent_err(p, e, err))


@export
def ld_entity_get_body(h: Optional[Handle], e: Int64, dst: Optional[I64Ptr]) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if not dst:
        return Int32(_fail(p, LD_ERR_ARG, "ld_entity_get_body: out is null"))
    try:
        dst.value()[] = p[].w.body_of(e)
        return Int32(LD_OK)
    except err:
        return Int32(_ent_err(p, e, err))


@export
def ld_entity_get_pose(h: Optional[Handle], e: Int64, space: Int32, dst: Optional[F32Ptr]) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if not dst or space < 0 or space > 1:
        return Int32(_fail(p, LD_ERR_ARG, "ld_entity_get_pose: out is null, or space is not LD_SPACE_WORLD / LD_SPACE_LOCAL"))
    try:
        var t = p[].w.entity_pose(e) if space == 0 else p[].w.entity_local_pose(e)
        var d = dst.value()
        for k in range(3):
            d.unsafe_offset(k)[] = Float32(t.pos[k])
        d.unsafe_offset(3)[] = Float32(t.rot.x)
        d.unsafe_offset(4)[] = Float32(t.rot.y)
        d.unsafe_offset(5)[] = Float32(t.rot.z)
        d.unsafe_offset(6)[] = Float32(t.rot.w)
        return Int32(LD_OK)
    except err:
        return Int32(_ent_err(p, e, err))


@export
def ld_entity_set_local_pose(
    h: Optional[Handle], e: Int64, px: Float32, py: Float32, pz: Float32, qx: Float32, qy: Float32, qz: Float32, qw: Float32
) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.set_entity_local_pose(e, _v(px, py, pz), _q(qx, qy, qz, qw))
        return Int32(LD_OK)
    except err:
        return Int32(_ent_err(p, e, err))


@export
def ld_entity_teleport(
    h: Optional[Handle], e: Int64, px: Float32, py: Float32, pz: Float32, qx: Float32, qy: Float32, qz: Float32, qw: Float32
) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.teleport_entity(e, _v(px, py, pz), _q(qx, qy, qz, qw))
        return Int32(LD_OK)
    except err:
        return Int32(_ent_err(p, e, err))


@export
def ld_entity_get_dim(h: Optional[Handle], e: Int64, out_dim: Optional[I32Ptr], out_plane: Optional[I32Ptr]) abi("C") -> Int32:
    """Either output may be null."""
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        var dim = p[].w.entity_dim(e)
        var plane = p[].w.entity_plane(e)
        if case .some(d) = out_dim:
            d[] = Int32(dim)
        if case .some(d) = out_plane:
            d[] = Int32(plane)
        return Int32(LD_OK)
    except err:
        return Int32(_ent_err(p, e, err))


@export
def ld_entity_request_lower(h: Optional[Handle], e: Int64, plane: Int32) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    return Int32(o.value()[].w.request_lower(e, Int(plane)).code())


@export
def ld_entity_request_raise(h: Optional[Handle], e: Int64) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    return Int32(o.value()[].w.request_raise(e).code())


@export
def ld_world_entity_count(h: Optional[Handle]) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    return Int64(o.value()[].w.entity_count())


@export
def ld_world_get_entities(h: Optional[Handle], dst: Optional[I64Ptr], cap: Int64) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    return _write_handles(p, p[].w.entities(), dst, cap, "ld_world_get_entities")


# ------------------------------------------- 0.10: events, tags and groups (17.97, step 4)


@export
def ld_world_subscribe_entity(
    h: Optional[Handle], at: Int64, kind_mask: Int32, f: EntityEventFn, user: Optional[Handle]
) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    if kind_mask <= 0 or kind_mask > 15:
        return Int64(_fail(p, LD_ERR_ARG, "ld_world_subscribe_entity: kind_mask must be a non-empty subset of 1 << LD_EVENT_*"))
    if at != NO_ENTITY and not p[].w.entity_alive(at):
        return Int64(_fail(p, LD_ERR_STALE, "stale or unknown entity handle"))
    if len(p[].esub_at) >= p[].esub_sweep:
        var kept = Dict[Int64, List[Int]]()
        for item in p[].esub_at.items():
            if item.key == NO_ENTITY or p[].w.entity_alive(item.key):
                kept[item.key] = item.value.copy()
            else:
                for i in item.value:
                    p[].esubs[i].active = False
        p[].esub_at = kept^
        p[].esub_sweep = 2 * len(p[].esub_at) + 64
    var id = len(p[].esubs)
    p[].esubs.append(_Sub(f, user, Int(kind_mask), True))
    var there = p[].esub_at.get(at, List[Int]())
    there.append(id)
    p[].esub_at[at] = there^
    return Int64(id)


@export
def ld_world_unsubscribe_entity(h: Optional[Handle], id: Int64) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if id < 0 or Int(id) >= len(p[].esubs) or not p[].esubs[Int(id)].active:
        return Int32(_fail(p, LD_ERR_ARG, "ld_world_unsubscribe_entity: unknown subscription id"))
    p[].esubs[Int(id)].active = False
    return Int32(LD_OK)


@export
def ld_entity_send_event(h: Optional[Handle], e: Int64, code: Int64, value: Int64) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.send_event(e, code, value)
        return Int32(LD_OK)
    except err:
        return Int32(_ent_err(p, e, err))


@export
def ld_entity_set_tags(h: Optional[Handle], e: Int64, bits: UInt64) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.set_entity_tags(e, bits)
        return Int32(LD_OK)
    except err:
        return Int32(_ent_err(p, e, err))


@export
def ld_entity_get_tags(h: Optional[Handle], e: Int64, dst: Optional[U64Ptr]) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if not dst:
        return Int32(_fail(p, LD_ERR_ARG, "ld_entity_get_tags: out is null"))
    try:
        dst.value()[] = p[].w.entity_tags(e)
        return Int32(LD_OK)
    except err:
        return Int32(_ent_err(p, e, err))


@export
def ld_world_entities_tagged(h: Optional[Handle], all_of: UInt64, dst: Optional[I64Ptr], cap: Int64) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    try:
        return _write_handles(p, p[].w.entities_tagged(all_of), dst, cap, "ld_world_entities_tagged")
    except err:
        return Int64(_fail(p, LD_ERR_ARG, String(err)))


def _member_err(p: WPtr, e: Int64, group: Int64, err: Error) -> Int:
    return _ent_err(p, group if p[].w.entity_alive(e) else e, err)


@export
def ld_entity_join(h: Optional[Handle], e: Int64, group: Int64) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.add_to_group(e, group)
        return Int32(LD_OK)
    except err:
        return Int32(_member_err(p, e, group, err))


@export
def ld_entity_leave(h: Optional[Handle], e: Int64, group: Int64) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.remove_from_group(e, group)
        return Int32(LD_OK)
    except err:
        return Int32(_member_err(p, e, group, err))


@export
def ld_entity_members(h: Optional[Handle], group: Int64, dst: Optional[I64Ptr], cap: Int64) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    try:
        return _write_handles(p, p[].w.group_members(group), dst, cap, "ld_entity_members")
    except err:
        return Int64(_ent_err(p, group, err))


@export
def ld_entity_groups(h: Optional[Handle], e: Int64, dst: Optional[I64Ptr], cap: Int64) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    try:
        return _write_handles(p, p[].w.entity_groups(e), dst, cap, "ld_entity_groups")
    except err:
        return Int64(_ent_err(p, e, err))


# ------------------------------------------- 0.10: levels (17.97, step 5)


@export
def ld_entity_set_persistent(h: Optional[Handle], e: Int64, on: Int32) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.set_persistent(e, on != 0)
        return Int32(LD_OK)
    except err:
        return Int32(_ent_err(p, e, err))


@export
def ld_entity_get_persistent(h: Optional[Handle], e: Int64) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        return Int32(1 if p[].w.is_persistent(e) else 0)
    except err:
        return Int32(_ent_err(p, e, err))


def _scene_bytes(p: WPtr) raises -> List[UInt8]:
    """The scene of a world as rows: path, NUL, text, NUL, ..."""
    var out = List[UInt8]()
    for f in scene_to_fields(export_scene(p[].w)):
        for s in [f.path, f.text]:
            for c in s.as_bytes():
                out.append(c)
            out.append(0)
    return out^


def _scene_doc(rows: Optional[U8Ptr], n: Int64) raises -> SceneDoc:
    if n < 0 or (n > 0 and not rows):
        raise Error("scene: bad buffer")
    var parts = List[String]()
    var cur = List[UInt8]()
    for i in range(Int(n)):
        var c = rows.value().unsafe_offset(i)[]
        if c == 0:
            parts.append(_text(cur))
            cur = List[UInt8]()
        else:
            cur.append(c)
    if len(cur) > 0 or len(parts) % 2 != 0:
        raise Error("scene: the rows end in the middle of one")
    var fields = List[SceneField]()
    for i in range(0, len(parts), 2):
        fields.append(SceneField(parts[i], parts[i + 1]))
    var doc = scene_from_fields(fields)
    validate_scene(doc)
    return doc^


def _put_spawned(hs: List[Int64], dst: Optional[I64Ptr]) -> Int64:
    if dst:
        for i in range(len(hs)):
            dst.value().unsafe_offset(i)[] = hs[i]
    return Int64(len(hs))


def _spawn_count(doc: SceneDoc) -> Int:
    return len(doc.entities) if len(doc.entities) > 0 else len(doc.bodies)


def _take_kept(p: WPtr, var kept: LevelMap):
    """After a level change: subscriptions go along with the entities that stayed, the others end."""
    var at = Dict[Int64, List[Int]]()
    for item in p[].esub_at.items():
        if item.key == NO_ENTITY:
            at[NO_ENTITY] = item.value.copy()
            continue
        var to = kept.entities.get(item.key, NO_ENTITY)
        if to != NO_ENTITY:
            at[to] = item.value.copy()
        else:
            for i in item.value:
                p[].esubs[i].active = False
    p[].esub_at = at^
    p[].kept = kept^


@export
def ld_world_scene_size(h: Optional[Handle]) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    try:
        return Int64(len(_scene_bytes(p)))
    except e:
        return Int64(_fail(p, LD_ERR_STATE, String(e)))


@export
def ld_world_export_scene(h: Optional[Handle], buf: Optional[U8Ptr], cap: Int64) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    try:
        var b = _scene_bytes(p)
        if not buf or Int(cap) < len(b):
            return Int64(_fail(p, LD_ERR_BUFFER, "ld_world_export_scene: capacity below ld_world_scene_size"))
        for i in range(len(b)):
            buf.value().unsafe_offset(i)[] = b[i]
        return Int64(len(b))
    except e:
        return Int64(_fail(p, LD_ERR_STATE, String(e)))


@export
def ld_world_instantiate(
    h: Optional[Handle], rows: Optional[U8Ptr], n: Int64, parent: Int64, dst: Optional[I64Ptr], cap: Int64
) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    if parent != NO_ENTITY and not p[].w.entity_alive(parent):
        return Int64(_fail(p, LD_ERR_STALE, "stale or unknown entity handle"))
    try:
        var doc = _scene_doc(rows, n)
        if dst and Int(cap) < _spawn_count(doc):
            return Int64(_fail(p, LD_ERR_BUFFER, "ld_world_instantiate: capacity below the number of entities in the scene"))
        return _put_spawned(instantiate(p[].w, doc, parent), dst)
    except e:
        return Int64(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_world_change_level(
    h: Optional[Handle], rows: Optional[U8Ptr], n: Int64, out_root: Optional[I64Ptr], dst: Optional[I64Ptr], cap: Int64
) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    if p[].in_step:
        return Int64(_fail(p, LD_ERR_STATE, "ld_world_change_level: called from a callback"))
    var code = LD_ERR_ARG
    try:
        var doc = _scene_doc(rows, n)
        if dst and Int(cap) < _spawn_count(doc):
            return Int64(_fail(p, LD_ERR_BUFFER, "ld_world_change_level: capacity below the number of entities in the scene"))
        check_assets(p[].w, doc)
        code = LD_ERR_STATE
        var got = change_level(p[].w, doc)
        if out_root:
            out_root.value()[] = got.root
        var count = _put_spawned(got.spawned, dst)
        _take_kept(p, got.kept.copy())
        return count
    except e:
        return Int64(_fail(p, code, String(e)))


@export
def ld_world_clear_level(h: Optional[Handle]) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if p[].in_step:
        return Int32(_fail(p, LD_ERR_STATE, "ld_world_clear_level: called from a callback"))
    try:
        _take_kept(p, p[].w.clear_level())
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_STATE, String(e)))


@export
def ld_world_kept_entity(h: Optional[Handle], old: Int64) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    var to = p[].kept.entities.get(old, NO_ENTITY)
    return to if to != NO_ENTITY else Int64(_fail(p, LD_ERR_STALE, "ld_world_kept_entity: it did not stay in the last level change"))


@export
def ld_world_kept_body(h: Optional[Handle], old: Int64) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    var to = p[].kept.bodies.get(old, Int64(-1))
    return to if to >= 0 else Int64(_fail(p, LD_ERR_STALE, "ld_world_kept_body: it did not stay in the last level change"))


@export
def ld_world_kept_joint(h: Optional[Handle], old: Int64) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    if old < 0 or Int(old) >= len(p[].kept.joints) or p[].kept.joints[Int(old)] < 0:
        return Int64(_fail(p, LD_ERR_STALE, "ld_world_kept_joint: it did not stay in the last level change"))
    return Int64(p[].kept.joints[Int(old)])


# ------------------------------------------- 0.12: ropes (17.97, slice 7)
def _rope_end(p: WPtr, hold: Int32, b: Int64, at: Vec3) raises -> RopeEnd:
    var h = RopeHold.from_code(Int(hold))
    return p[].w.rope_end(b, at) if h == RopeHold.body else RopeEnd(h, BodyId(-1, 0), at)


def _rope_there(p: WPtr, rope: Int64, who: String) -> Int32:
    if rope >= 0 and Int(rope) < len(p[].w.ropes) and p[].w.ropes[Int(rope)].alive:
        return Int32(LD_OK)
    return Int32(_fail(p, LD_ERR_STALE, who + ": unknown or removed rope"))


@export
def ld_rope_add(
    h: Optional[Handle], hold_a: Int32, a: Int64, ax: Float32, ay: Float32, az: Float32, hold_b: Int32, b: Int64, bx: Float32,
    by: Float32, bz: Float32, length: Float32, segments: Int32, mass: Float32, radius: Float32, compliance: Float32,
    break_tension: Float32,
) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    for e in [(hold_a, a), (hold_b, b)]:
        if Int(e[0]) == RopeHold.body.code() and not p[].w.is_alive(e[1]):
            return Int64(_fail(p, LD_ERR_STALE, "ld_rope_add: stale or unknown body handle"))
    try:
        var spec = RopeSpec(Real(length), Int(segments), Real(mass), Real(radius), Real(compliance), Real(break_tension))
        return Int64(p[].w.add_rope(_rope_end(p, hold_a, a, _v(ax, ay, az)), _rope_end(p, hold_b, b, _v(bx, by, bz)), spec))
    except e:
        return Int64(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_rope_remove(h: Optional[Handle], rope: Int64) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    var there = _rope_there(p, rope, "ld_rope_remove")
    if there != LD_OK:
        return there
    try:
        p[].w.remove_rope(Int(rope))
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_rope_cut(h: Optional[Handle], rope: Int64, segment: Int32) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    var there = _rope_there(p, rope, "ld_rope_cut")
    if there != LD_OK:
        return there
    try:
        p[].w.cut_rope(Int(rope), Int(segment))
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_rope_is_cut(h: Optional[Handle], rope: Int64) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    var there = _rope_there(p, rope, "ld_rope_is_cut")
    if there != LD_OK:
        return there
    return Int32(Int(p[].w.ropes[Int(rope)].is_cut()))


@export
def ld_rope_get_points(h: Optional[Handle], rope: Int64, out_xyz: Optional[F32Ptr], cap: Int64) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    var there = _rope_there(p, rope, "ld_rope_get_points")
    if there != LD_OK:
        return Int64(there)
    ref x = p[].w.ropes[Int(rope)].rope.x
    if not out_xyz and cap == 0:
        return Int64(len(x))
    if not out_xyz or cap < 0:
        return Int64(_fail(p, LD_ERR_ARG, "ld_rope_get_points: null output"))
    if Int(cap) < len(x):
        return Int64(_fail(p, LD_ERR_BUFFER, "ld_rope_get_points: need room for " + String(len(x)) + " points"))
    for i in range(len(x)):
        for k in range(3):
            out_xyz.value().unsafe_offset(3 * i + k)[] = Float32(x[i][k])
    return Int64(len(x))


@export
def ld_world_rope_count(h: Optional[Handle]) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    return Int64(o.value()[].w.rope_count())


@export
def ld_world_kept_rope(h: Optional[Handle], old: Int64) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    if old < 0 or Int(old) >= len(p[].kept.ropes) or p[].kept.ropes[Int(old)] < 0:
        return Int64(_fail(p, LD_ERR_STALE, "ld_world_kept_rope: it did not stay in the last level change"))
    return Int64(p[].kept.ropes[Int(old)])


# ------------------------------------------- 0.13: cloths (17.97, slice 8)
def _cloth_there(p: WPtr, cloth: Int64, who: String) -> Int32:
    if cloth >= 0 and Int(cloth) < len(p[].w.cloths) and p[].w.cloths[Int(cloth)].alive:
        return Int32(LD_OK)
    return Int32(_fail(p, LD_ERR_STALE, who + ": unknown or removed cloth"))


def _cloth_spec(at: F32Ptr) -> ClothSpec:
    """`ld_cloth_spec`: 12 floats and an int32."""
    var n = List[Real](capacity=9)
    for i in range(9):
        n.append(Real(at.unsafe_offset(i)[]))
    var wind = _v(at.unsafe_offset(9)[], at.unsafe_offset(10)[], at.unsafe_offset(11)[])
    return ClothSpec.of(n, wind, at.unsafe_offset(12).unsafe_bitcast[Int32]()[] != 0)


def _cloth_pins(
    p: WPtr, who: String, verts: Optional[I32Ptr], bodies: Optional[I64Ptr], n: Int64, mut out_pins: List[ClothPin]
) raises -> Int:
    """The pins a host names; LD_OK, or why not."""
    if n < 0 or (n > 0 and not verts):
        return _fail(p, LD_ERR_ARG, who + ": pin vertices are null")
    for i in range(Int(n)):
        var v = Int(verts.value().unsafe_offset(i)[])
        var b = bodies.value().unsafe_offset(i)[] if bodies else Int64(-1)
        if b < 0:
            out_pins.append(ClothPin.point(v))
        elif p[].w.is_alive(b):
            out_pins.append(p[].w.cloth_pin(v, b))
        else:
            return _fail(p, LD_ERR_STALE, who + ": stale or unknown body handle")
    return LD_OK


@export
def ld_cloth_add(
    h: Optional[Handle], verts_xyz: Optional[F32Ptr], nverts: Int64, tris: Optional[I32Ptr], nidx: Int64, pin_verts: Optional[I32Ptr],
    pin_bodies: Optional[I64Ptr], npins: Int64, spec: Optional[F32Ptr],
) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    if not verts_xyz or not tris or not spec or nverts < 0 or nidx < 0:
        return Int64(_fail(p, LD_ERR_ARG, "ld_cloth_add: vertices, indices or spec are null"))
    try:
        var pins = List[ClothPin]()
        var ok = _cloth_pins(p, "ld_cloth_add", pin_verts, pin_bodies, npins, pins)
        if ok != LD_OK:
            return Int64(ok)
        return Int64(p[].w.add_cloth(_vec_list(verts_xyz, nverts), _int_list(tris, nidx), pins, _cloth_spec(spec.value())))
    except e:
        return Int64(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_cloth_add_asset(
    h: Optional[Handle], asset: UInt64, px: Float32, py: Float32, pz: Float32, qx: Float32, qy: Float32, qz: Float32, qw: Float32,
    pin_verts: Optional[I32Ptr], pin_bodies: Optional[I64Ptr], npins: Int64, spec: Optional[F32Ptr],
) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    if not spec:
        return Int64(_fail(p, LD_ERR_ARG, "ld_cloth_add_asset: spec is null"))
    try:
        var pins = List[ClothPin]()
        var ok = _cloth_pins(p, "ld_cloth_add_asset", pin_verts, pin_bodies, npins, pins)
        if ok != LD_OK:
            return Int64(ok)
        var rot = Quat(Real(qx), Real(qy), Real(qz), Real(qw))
        return Int64(p[].w.add_cloth_asset(asset, _v(px, py, pz), rot, pins, _cloth_spec(spec.value())))
    except e:
        return Int64(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_cloth_remove(h: Optional[Handle], cloth: Int64) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    var there = _cloth_there(p, cloth, "ld_cloth_remove")
    if there != LD_OK:
        return there
    try:
        p[].w.remove_cloth(Int(cloth))
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_cloth_release(h: Optional[Handle], cloth: Int64, vertex: Int32) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    var there = _cloth_there(p, cloth, "ld_cloth_release")
    if there != LD_OK:
        return there
    try:
        p[].w.release_cloth(Int(cloth), Int(vertex))
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_cloth_set_wind(h: Optional[Handle], cloth: Int64, x: Float32, y: Float32, z: Float32) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    var there = _cloth_there(p, cloth, "ld_cloth_set_wind")
    if there != LD_OK:
        return there
    try:
        p[].w.set_cloth_wind(Int(cloth), _v(x, y, z))
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_cloth_torn_count(h: Optional[Handle], cloth: Int64) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    var there = _cloth_there(p, cloth, "ld_cloth_torn_count")
    if there != LD_OK:
        return Int64(there)
    return Int64(p[].w.cloths[Int(cloth)].cloth.torn_count())


@export
def ld_cloth_get_points(h: Optional[Handle], cloth: Int64, out_xyz: Optional[F32Ptr], cap: Int64) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    var there = _cloth_there(p, cloth, "ld_cloth_get_points")
    if there != LD_OK:
        return Int64(there)
    ref x = p[].w.cloths[Int(cloth)].cloth.x
    if not out_xyz and cap == 0:
        return Int64(len(x))
    if not out_xyz or cap < 0:
        return Int64(_fail(p, LD_ERR_ARG, "ld_cloth_get_points: null output"))
    if Int(cap) < len(x):
        return Int64(_fail(p, LD_ERR_BUFFER, "ld_cloth_get_points: need room for " + String(len(x)) + " points"))
    for i in range(len(x)):
        for k in range(3):
            out_xyz.value().unsafe_offset(3 * i + k)[] = Float32(x[i][k])
    return Int64(len(x))


@export
def ld_world_cloth_count(h: Optional[Handle]) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    return Int64(o.value()[].w.cloth_count())


@export
def ld_world_kept_cloth(h: Optional[Handle], old: Int64) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    if old < 0 or Int(old) >= len(p[].kept.cloths) or p[].kept.cloths[Int(old)] < 0:
        return Int64(_fail(p, LD_ERR_STALE, "ld_world_kept_cloth: it did not stay in the last level change"))
    return Int64(p[].kept.cloths[Int(old)])


# ------------------------------------------------------------- characters (0.14)

@export
def ld_character_spec_default(out_spec: Optional[F32Ptr]) abi("C") -> Int32:
    if not out_spec:
        return Int32(LD_ERR_ARG)
    var spec = CharacterSpec()
    var at = out_spec.value()
    var n = spec.numbers()
    for i in range(len(n)):
        at.unsafe_offset(i)[] = Float32(n[i])
    var c = spec.counts()
    var ints = at.unsafe_offset(len(n)).unsafe_bitcast[UInt32]()
    for i in range(len(c)):
        ints.unsafe_offset(i)[] = UInt32(c[i])
    return Int32(LD_OK)


def _character_spec(at: F32Ptr) raises -> CharacterSpec:
    """`ld_character_spec`: 24 floats and six 32-bit integers, of which only the mask has no sign."""
    var n = List[Real](capacity=24)
    for i in range(24):
        n.append(Real(at.unsafe_offset(i)[]))
    var ints = at.unsafe_offset(24).unsafe_bitcast[Int32]()
    var c = List[Int](capacity=6)
    for i in range(6):
        c.append(Int(ints.unsafe_offset(i)[]))
    c[1] = Int(at.unsafe_offset(25).unsafe_bitcast[UInt32]()[])
    return CharacterSpec.of(n, c)


@export
def ld_character_add(h: Optional[Handle], px: Float32, py: Float32, pz: Float32, spec: Optional[F32Ptr]) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    try:
        return p[].w.add_character(_v(px, py, pz), _character_spec(spec.value()) if spec else CharacterSpec())
    except e:
        return Int64(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_character_set_input(h: Optional[Handle], c: Int64, vx: Float32, vy: Float32, vz: Float32, jump: Int32) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.set_character_input(c, _v(vx, vy, vz), jump != 0)
        return Int32(LD_OK)
    except e:
        return Int32(_body_err(p, c, e))


@export
def ld_character_crouch(h: Optional[Handle], c: Int64, half_height: Float32) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        return Int32(1 if p[].w.crouch(c, Real(half_height)) else 0)
    except e:
        return Int32(_body_err(p, c, e))


@export
def ld_character_ride(h: Optional[Handle], c: Int64, vehicle: Int64, sx: Float32, sy: Float32, sz: Float32) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        if p[].w.is_alive(c) and not p[].w.is_alive(vehicle):
            return Int32(_fail(p, LD_ERR_STALE, "ld_character_ride: the vehicle is not a body"))
        p[].w.ride(c, vehicle, _v(sx, sy, sz))
        return Int32(LD_OK)
    except e:
        return Int32(_body_err(p, c, e))


@export
def ld_character_get_off(h: Optional[Handle], c: Int64, x: Float32, y: Float32, z: Float32) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        p[].w.get_off(c, _v(x, y, z))
        return Int32(LD_OK)
    except e:
        return Int32(_body_err(p, c, e))


@export
def ld_character_get_state(
    h: Optional[Handle], c: Int64, out_mode: Optional[I32Ptr], out_on_ground: Optional[I32Ptr], out_ground: Optional[I64Ptr]
) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    try:
        var mode = p[].w.character_mode(c).code()
        if out_mode:
            out_mode.value()[] = Int32(mode)
        if out_on_ground:
            out_on_ground.value()[] = Int32(1 if p[].w.character_on_ground(c) else 0)
        if out_ground:
            out_ground.value()[] = p[].w.character_ground(c)
        return Int32(LD_OK)
    except e:
        return Int32(_body_err(p, c, e))


@export
def ld_world_character_count(h: Optional[Handle]) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    return Int64(len(o.value()[].w.characters))


# ------------------------------------------- origin and partition (0.15)

def _put_place(at: F64Ptr, p: WorldPos):
    at.unsafe_offset(0)[] = p.x
    at.unsafe_offset(1)[] = p.y
    at.unsafe_offset(2)[] = p.z


def _place(at: F64Ptr) -> WorldPos:
    return WorldPos(at.unsafe_offset(0)[], at.unsafe_offset(1)[], at.unsafe_offset(2)[])


@export
def ld_world_shift_origin(h: Optional[Handle], dx: Float32, dy: Float32, dz: Float32) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if p[].in_step or p[].w.water_on:
        return Int32(_fail(p, LD_ERR_STATE, "ld_world_shift_origin: called from a callback, or the world has a water tank"))
    try:
        p[].w.shift_origin(_v(dx, dy, dz))
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_world_get_origin(h: Optional[Handle], dst: Optional[F64Ptr]) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if not dst:
        return Int32(_fail(p, LD_ERR_ARG, "ld_world_get_origin: out is null"))
    _put_place(dst.value(), p[].w.origin)
    return Int32(LD_OK)


@export
def ld_body_get_world_position(h: Optional[Handle], b: Int64, dst: Optional[F64Ptr]) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if not dst:
        return Int32(_fail(p, LD_ERR_ARG, "ld_body_get_world_position: out is null"))
    try:
        _put_place(dst.value(), p[].w.world_position(b))
        return Int32(LD_OK)
    except e:
        return Int32(_body_err(p, b, e))


@export
def ld_world_set_streaming(h: Optional[Handle], spec: Optional[F64Ptr]) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if p[].in_step or (spec and p[].w.water_on):
        return Int32(_fail(p, LD_ERR_STATE, "ld_world_set_streaming: called from a callback, or the world has a water tank"))
    try:
        if not spec:
            if p[].w.stream.on:
                stop_streaming(p[].w)
            return Int32(LD_OK)
        var at = spec.value()
        var flags = at.unsafe_offset(3).unsafe_bitcast[Int32]()
        var budget = Int(at.unsafe_offset(2).unsafe_bitcast[Int64]()[])
        set_streaming(p[].w, StreamSpec(at.unsafe_offset(0)[], at.unsafe_offset(1)[], budget, flags[] != 0))
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_world_stream(h: Optional[Handle], at: Optional[F64Ptr], n: Int64) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    if p[].in_step or not p[].w.stream.on:
        return Int64(_fail(p, LD_ERR_STATE, "ld_world_stream: called from a callback, or before ld_world_set_streaming"))
    if n < 0 or (n > 0 and not at):
        return Int64(_fail(p, LD_ERR_ARG, "ld_world_stream: no observers"))
    var eyes = List[WorldPos](capacity=Int(n))
    for k in range(Int(n)):
        eyes.append(_place(at.value().unsafe_offset(3 * k)))
    try:
        stream(p[].w, eyes)
        return Int64(len(p[].w.stream.events))
    except e:
        return Int64(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_world_store_scene(
    h: Optional[Handle], rows: Optional[U8Ptr], n: Int64, at: Optional[F64Ptr], rot: Optional[F32Ptr]
) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    if p[].in_step or not p[].w.stream.on:
        return Int64(_fail(p, LD_ERR_STATE, "ld_world_store_scene: called from a callback, or before ld_world_set_streaming"))
    if not at:
        return Int64(_fail(p, LD_ERR_ARG, "ld_world_store_scene: at is null"))
    try:
        var turn = Quat.identity()
        if rot:
            var q = rot.value()
            turn = _q(q.unsafe_offset(0)[], q.unsafe_offset(1)[], q.unsafe_offset(2)[], q.unsafe_offset(3)[])
        return Int64(len(store_scene(p[].w, _scene_doc(rows, n), _place(at.value()), turn)))
    except e:
        return Int64(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_world_unloaded_count(h: Optional[Handle]) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    return Int64(len(p[].w.stream.parcels))


@export
def ld_stream_event_get(h: Optional[Handle], i: Int64, out_parcel: Optional[I64Ptr], out_loaded: Optional[I32Ptr]) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    if i < 0 or Int(i) >= len(p[].w.stream.events):
        return Int32(_fail(p, LD_ERR_ARG, "ld_stream_event_get: no such event"))
    ref e = p[].w.stream.events[Int(i)]
    if out_parcel:
        out_parcel.value()[] = Int64(e.parcel)
    if out_loaded:
        out_loaded.value()[] = Int32(1 if e.loaded else 0)
    return Int32(LD_OK)


@export
def ld_stream_event_list(h: Optional[Handle], i: Int64, what: Int32, dst: Optional[I64Ptr], cap: Int64) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    if i < 0 or Int(i) >= len(p[].w.stream.events) or what < 0 or what > 3:
        return Int64(_fail(p, LD_ERR_ARG, "ld_stream_event_list: no such event or list"))
    ref e = p[].w.stream.events[Int(i)]
    if what == 0:
        return _write_handles(p, e.entities, dst, cap, "ld_stream_event_list")
    var out = List[Int64]()
    for x in [e.joints.copy(), e.ropes.copy(), e.cloths.copy()][Int(what) - 1]:
        out.append(Int64(x))
    return _write_handles(p, out, dst, cap, "ld_stream_event_list")


# ------------------------------------------- 3-D water (0.16)
def _tank_there(p: WPtr, tank: Int64, who: String) -> Int32:
    if tank >= 0 and Int(tank) < len(p[].w.tanks) and p[].w.tanks[Int(tank)].alive:
        return Int32(LD_OK)
    return Int32(_fail(p, LD_ERR_STALE, who + ": unknown or removed water tank"))


@export
def ld_water_tank_add(h: Optional[Handle], spec: Optional[F32Ptr], fills: Optional[I32Ptr], nfills: Int64) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    if not spec or nfills < 0 or (nfills > 0 and not fills):
        return Int64(_fail(p, LD_ERR_ARG, "ld_water_tank_add: spec or fills are null"))
    var f = spec.value()  # `ld_water_tank_spec`: 5 floats and 3 int32
    var n = f.unsafe_offset(5).unsafe_bitcast[Int32]()
    var boxes = List[WaterFill]()
    for i in range(Int(nfills)):
        var b = fills.value().unsafe_offset(6 * i)
        boxes.append(WaterFill(
            Int(b[]), Int(b.unsafe_offset(1)[]), Int(b.unsafe_offset(2)[]),
            Int(b.unsafe_offset(3)[]), Int(b.unsafe_offset(4)[]), Int(b.unsafe_offset(5)[]),
        ))
    try:
        return Int64(p[].w.add_water_tank(TankSpec(
            _v(f[], f.unsafe_offset(1)[], f.unsafe_offset(2)[]), Int(n[]), Int(n.unsafe_offset(1)[]), Int(n.unsafe_offset(2)[]),
            Real(f.unsafe_offset(3)[]), boxes^, Real(f.unsafe_offset(4)[]),
        )))
    except e:
        return Int64(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_water_tank_remove(h: Optional[Handle], tank: Int64) abi("C") -> Int32:
    var o = _world(h)
    if not o:
        return Int32(_why(h))
    var p = o.value()
    var there = _tank_there(p, tank, "ld_water_tank_remove")
    if there != LD_OK:
        return there
    try:
        p[].w.remove_water_tank(Int(tank))
        return Int32(LD_OK)
    except e:
        return Int32(_fail(p, LD_ERR_ARG, String(e)))


@export
def ld_water_tank_get_points(h: Optional[Handle], tank: Int64, out_xyz: Optional[F32Ptr], cap: Int64) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    var p = o.value()
    var there = _tank_there(p, tank, "ld_water_tank_get_points")
    if there != LD_OK:
        return Int64(there)
    var n = p[].w.tanks[Int(tank)].water.count()
    if not out_xyz and cap == 0:
        return Int64(n)
    if not out_xyz or cap < 0:
        return Int64(_fail(p, LD_ERR_ARG, "ld_water_tank_get_points: null output"))
    if Int(cap) < n:
        return Int64(_fail(p, LD_ERR_BUFFER, "ld_water_tank_get_points: need room for " + String(n) + " points"))
    var x = p[].w.tanks[Int(tank)].points()
    for i in range(n):
        for k in range(3):
            out_xyz.value().unsafe_offset(3 * i + k)[] = Float32(x[i][k])
    return Int64(n)


@export
def ld_world_water_tank_count(h: Optional[Handle]) abi("C") -> Int64:
    var o = _world(h)
    if not o:
        return Int64(_why(h))
    return Int64(o.value()[].w.water_tank_count())
