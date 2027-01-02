"""The embedding world (ROADMAP 12.1): the value-semantics API that
`embed/capi.mojo` exports one-to-one as C functions.

A host sees a world as an opaque handle plus plain numbers: bodies are
`Int64` handles (`slot | generation << 32`, so a handle to a removed body
stays detectably stale after its slot is reused), poses and velocities are
`Float32` triples / `x, y, z, w` quaternions, contact events are five
`Int64`s. Everything that can fail on caller input raises here (one
validation at the boundary); the C layer turns the raise into a status code
plus `ld_world_last_error`.

Stepping is fixed-step: `ticks_due(frame_dt)` runs the same accumulator as
`scheduler.gameloop.FixedLoop` (at most `max_steps` ticks per frame, excess
debt dropped), and each tick is `pre systems -> physics_tick -> post
systems`. Systems are host callbacks; the loop that calls them lives in the
C layer (`capi.mojo`), because a callback re-enters the API through the
handle and must not run while a Mojo reference to the world is held.

`save` / `load` round-trip the whole simulation state (tick, accumulator,
scene via `physics.serialize.scene_to_bytes`, entities) exactly; `hash` is FNV-1a over
that blob, so two hosts that agree on `hash` agree on every body bit.
"""

from std.math import isfinite
from diag.counters import GAMELOOP_DEBT_DROPPED
from geometry.vec import Real, Vec3, length
from geometry.quat import Quat
from physics.body_set import BodyId
from physics.rigid6 import Inertia3, Pose6, QuatBody6, turns_field
from physics.joints6 import JointKind, Joint6
from physics.solver6 import ContactScene6, StatePick
from collision.broadphase import BroadPhase
from collision.bp_dbvh import DbvhBroadPhase
from physics.solver_config import SolverConfig, UnitScale
from physics.rope import bodies_near
from physics.serialize import BinReader, BinWriter, keep_bodies, scene_to_bytes, scene_from_bytes
from physics.capture import Capture
from physics.fracture import FractureSet
from physics.flip import FlipWater2
from physics.flip_diffuse import DiffuseParticles
from geometry.polytope import Polytope
from geometry.fracture_cut import FragmentSet, scatter_seeds, voronoi_fracture
from collision.world_query import QueryFilter, QueryShape, pose3_of
from collision.collider_set import CompoundSpec, ShapeKind
from physics.joint_ext import MotorMode
from collision.contact_events import ContactEvent
from ecs.entity import Entity
from ecs.relations import MEMBER_OF
from ecs.transform import Transform
from physics2d.dim_mixed import DimChange
from gameplay.large_world import WorldPos
from gameplay.movement import MoveMode
from .characters import CharacterSpec, WorldCharacter
from .cloths import ClothFrame, ClothPin, ClothSpec, WorldCloth
from .water_tanks import TankSpec, WorldTank
from .ropes import RopeEnd, RopeHold, RopeSpec, WorldRope
from embed.stream_rows import StreamState
from .assets import AssetKind, ShapeAsset, field_asset, hull_asset, mesh_asset, place_asset
from .entities import (
    BodyLocal, EntityDim, EntityEvent, EntityLayer, EntityPersistent, EntityPose, EntityTags, EntityWalk, EV_SENT, LevelMap, NOWHERE,
    NO_ENTITY, check_dim, pack_entity,
)
from embed.world_error import WorldError

comptime ABI_MAJOR = 0
comptime ABI_MINOR = 16

# Status codes (negative = error). Frozen for v0.x: values never change.
comptime LD_OK = 0
comptime LD_ERR_HANDLE = -1  # null / destroyed world or nav handle
comptime LD_ERR_ARG = -2  # invalid argument (NaN, non-positive size, ...)
comptime LD_ERR_STALE = -3  # body handle removed or never issued
comptime LD_ERR_BUFFER = -4  # output buffer too small (call reports the size needed)
comptime LD_ERR_FORMAT = -5  # save blob truncated or from another format
comptime LD_ERR_CALLBACK = -6  # a host system returned non-zero; the step stopped there
comptime LD_ERR_STATE = -7  # operation refused in the current state
comptime LD_ERR_THREAD = -8  # called from a thread other than the one bound by ld_world_bind_thread

comptime PHASE_PRE = 0  # before the physics tick
comptime PHASE_POST = 1  # after the physics tick (this tick's contact events visible)

# Contact event kinds (same values as collision.contact_events.ContactPhase).
comptime EVENT_BEGAN = 0
comptime EVENT_STAY = 1
comptime EVENT_ENDED = 2

comptime _SAVE_MAGIC = 0x3057444C  # "LDW0" little-endian
comptime _USER_MAGIC = 0x3055444C  # "LDU0": optional host user-data trailer
comptime _ASSET_MAGIC = 0x3041444C  # "LDA0": optional asset ids of bodies (ROADMAP 17.97)
comptime _ROPE_MAGIC = 0x3052444C  # "LDR0": optional rope trailer (ROADMAP 17.97)
comptime _CHAR_INDEX = 4  # from so many characters, one index per tick costs less than a pass over the bodies per query
comptime _CHAR_MAGIC = 0x3048434C  # "LCH0": optional character trailer (ROADMAP 17.97)
comptime _CLOTH_MAGIC = 0x3043444C  # "LDC0": optional cloth trailer (ROADMAP 17.97)
comptime _STREAM_MAGIC = 0x3053444C  # "LDS0": optional unloaded parts (ROADMAP 17.97)
comptime _TANK_MAGIC = 0x3054444C  # "LDT0": optional 3-D water tanks (ROADMAP 17.97)
comptime _ORIGIN_MAGIC = 0x304F444C  # "LDO0": optional world origin (ROADMAP 17.97)
comptime _ENT_MAGIC = 0x3045444C  # "LDE0": optional entity trailer (ROADMAP 17.97)
comptime _FRAC_MAGIC = 0x3046444C  # "LDF0": optional fractured-object trailer (ROADMAP 17.93)
comptime _WATER_MAGIC = 0x3048444C  # "LDH0": the world had a 2-D water tank, which save does not carry (17.95)
comptime _FNV_OFFSET = UInt64(0xCBF29CE484222325)
comptime _FNV_PRIME = UInt64(0x100000001B3)


@no_inline
def teleport_rotation(rot: Quat) -> Quat:
    """The rotation `teleport` stores for `rot`: scaled by 1 / |rot| with exactly the arithmetic `teleport` and
    `teleport_many` use (they call this), so a host can predict what `state()` returns after a teleport.
    `rot` must be non-zero (teleport raises otherwise). Not inlined: one compiled body for every caller, so the
    compiler cannot contract the sum of squares into fused multiply-adds at one call site and not at another (inlined,
    11 % of 10 000 random rotations came out different in the last bits)."""
    var n2 = rot.x * rot.x + rot.y * rot.y + rot.z * rot.z + rot.w * rot.w
    var s = 1 / n2 ** 0.5
    return Quat(rot.x * s, rot.y * s, rot.z * s, rot.w * s)


def _round_rot(q: Quat, scale: Real) -> List[Int]:
    var r = List[Int]()
    r.append(Int(round(q.x * scale)))
    r.append(Int(round(q.y * scale)))
    r.append(Int(round(q.z * scale)))
    r.append(Int(round(q.w * scale)))
    return r^


def dequantize_rotation(r: List[Int], scale: Real = 1000000.0) -> Quat:
    """Four integers back to a quaternion (each divided by `scale`)."""
    return Quat(Real(r[0]) / scale, Real(r[1]) / scale, Real(r[2]) / scale, Real(r[3]) / scale)


def quantize_rotation(rot: Quat, scale: Real = 1000000.0) -> List[Int]:
    """A rotation as four integers (times `scale`, rounded) that survive a network round trip unchanged: on the
    receiving side dequantize_rotation, teleport, state().rot and rounding again give the same integers (ludens-engine
    #75: a plain rounding came back off by one on 2 of 160 integers). Found by iterating that map, which settles in one
    or two steps; when it cycles instead (one integer flipping by 1 forever: 4 of 10 000 random rotations), the
    integers within 1 of the last step are searched for a fixed point, the one nearest to it first."""
    var r = _round_rot(rot, scale)
    for _ in range(8):
        var n = _round_rot(teleport_rotation(dequantize_rotation(r, scale)), scale)
        if _same4(n, r):
            return r^
        r = n^
    var best = r.copy()
    var best_d = 5
    for code in range(81):
        var c = code
        var cand = List[Int]()
        var d = 0
        for k in range(4):
            var off = c % 3 - 1
            c //= 3
            cand.append(r[k] + off)
            d += abs(off)
        if d < best_d and _same4(_round_rot(teleport_rotation(dequantize_rotation(cand, scale)), scale), cand):
            best = cand^
            best_d = d
    return best^


def _same4(a: List[Int], b: List[Int]) -> Bool:
    return a[0] == b[0] and a[1] == b[1] and a[2] == b[2] and a[3] == b[3]


def pack_body(id: BodyId) -> Int64:
    return Int64(id.slot) | (Int64(id.gen) << 32)


def unpack_body(h: Int64) -> BodyId:
    return BodyId(Int(h & 0xFFFFFFFF), UInt32(h >> 32))


def asset_text(asset: UInt64) -> String:
    """How a scene names an asset: `@` and 16 hexadecimal digits."""
    var digits = "0123456789abcdef".as_bytes()
    var out = String("@")
    for k in range(16):
        out += chr(Int(digits[Int((asset >> UInt64(60 - 4 * k)) & 15)]))
    return out^


def fnv1a(data: List[UInt8]) -> UInt64:
    var h = _FNV_OFFSET
    for b in data:
        h = (h ^ UInt64(b)) * _FNV_PRIME
    return h


def _still(v: Vec3, w: Vec3) -> Bool:
    return v[0] == 0 and v[1] == 0 and v[2] == 0 and w[0] == 0 and w[1] == 0 and w[2] == 0


def _finite3(v: Vec3) -> Bool:
    return isfinite(v[0]) and isfinite(v[1]) and isfinite(v[2])


@fieldwise_init
struct BodyState(Copyable, ImplicitlyCopyable, Movable):
    var pos: Vec3
    var rot: Quat
    var vel: Vec3
    var omega: Vec3


@fieldwise_init
struct RayResult(Copyable, ImplicitlyCopyable, Movable):
    var body: Int64  # -1 = no hit
    var t: Real
    var point: Vec3
    var normal: Vec3


@fieldwise_init
struct SweepResult(Copyable, ImplicitlyCopyable, Movable):
    """A shape swept along a direction (17.97): the first body it touches. `start_solid`: it already overlapped at t 0."""

    var body: Int64  # -1 = no hit
    var t: Real
    var point: Vec3
    var normal: Vec3
    var start_solid: Bool


@fieldwise_init
struct TickEvent(Copyable, ImplicitlyCopyable, Movable):
    """One contact event as the host sees it: body handles, not slots."""

    var tick: Int64
    var a: Int64
    var b: Int64
    var kind: Int64
    var feat: Int64
    # 17.90 payload (`ld_contact_event_ex`); zero for sensors / ENDED events
    var impulse: Float32
    var force: Float32
    var approach: Float32
    var peak: Float32
    var point: Vec3
    var normal: Vec3
    var tvel: Vec3
    var mat_a: UInt32
    var mat_b: UInt32


@fieldwise_init
struct FractureRec(Copyable, ImplicitlyCopyable, Movable):
    """One fracture event as the host sees it (17.90): body handles of the
    fragments, -1 where the other side is an external body (or none)."""

    var tick: Int64
    var kind: Int64  # LD_FRACTURE_BOND_BROKEN / LD_FRACTURE_EVICTED
    var bond: Int64
    var a: Int64
    var b: Int64


@fieldwise_init
struct BubbleRec(Copyable, ImplicitlyCopyable, Movable):
    """A particle that turned into an air bubble in the world's FLIP water (17.90)."""

    var tick: Int64
    var x: Float32
    var y: Float32
    var u: Float32
    var v: Float32


struct EmbedWorldOf[BP: BroadPhase = DbvhBroadPhase[3]](Movable):
    """The host-facing world (12.1) over a broad phase `BP` (`collision.bp_*`; `test_solver_bp_seam` checks that every
    backend yields the same pair sequence). `EmbedWorld` below is the default instance, the one the C ABI, Python, wasm
    and the `embed` helpers (`scene_io`, `undo`, `transfer`, `ragdoll`) take. The body type stays `QuatBody6`:
    fracture (`physics.fracture`) builds `QuatBody6` fragments and `embed.scene_io` writes its fields."""

    var scene: ContactScene6[QuatBody6, Self.BP]
    var cfg: SolverConfig
    var per_meter: Real  # host length units per meter (17.78; `set_unit_scale`)
    var gravity: Vec3
    var origin: WorldPos  # 17.97: where the scene's (0, 0, 0) is in the world; `shift_origin` moves it
    var dt: Float64
    var acc: Float64
    var max_steps: Int
    var tick: Int
    var fracture: FractureSet  # 17.90: fragments + bonds added by `add_fracture_box`
    var fracture_on: Bool
    var frac_params: List[Float64]  # add_fracture_box's pos (3), half (3), stress, density, pieces, seed: to rebuild on load
    var frame_fracture: List[FractureRec]
    var water: FlipWater2  # 17.90: a 2D FLIP tank (xy plane) added by `add_water`
    var diffuse: DiffuseParticles
    var water_on: Bool
    var frame_bubbles: List[BubbleRec]
    var frame_events: List[TickEvent]  # every event of the ticks run by the current / last frame
    var tick_events: List[TickEvent]  # events of the latest tick only
    var error: String
    # ROADMAP 17.80: a physics capture of the ticks run while `capturing`
    var capturing: Bool
    var capture: Capture
    # ROADMAP 17.78: host user data per body slot (0 = none), valid while
    # the slot's generation matches `user_gen`
    var user: List[UInt64]
    var user_gen: List[UInt32]
    var material: List[UInt32]  # 17.90 host material id per body slot (0 = none)
    var material_gen: List[UInt32]
    var assets: Dict[UInt64, ShapeAsset]  # 17.97: what the shape asset ids stand for; the host's, `load` leaves it
    var asset: List[UInt64]  # the asset each body slot was made from (0 = none)
    var asset_gen: List[UInt32]
    var ropes: List[WorldRope]  # 17.97, by rope number
    var cloths: List[WorldCloth]  # 17.97, by cloth number
    var tanks: List[WorldTank]  # 17.97, by tank number
    var characters: List[WorldCharacter]  # 17.97, by the slot of their capsule
    var stream: StreamState  # 17.97: what is not loaded (`embed.partition`)
    var ents: EntityLayer  # 17.97: entities, off until the host's first entity call
    var loads: Int  # 17.43: how often `load` or `clear_level` replaced the scene

    def __init__(out self, dt: Float64, gravity: Vec3, max_steps: Int = 8) raises WorldError:
        if not (dt > 0) or not isfinite(dt):
            raise Error("world: dt must be finite and > 0")
        if not _finite3(gravity):
            raise Error("world: gravity must be finite")
        if max_steps < 1:
            raise Error("world: max_steps must be >= 1")
        self.scene = ContactScene6[QuatBody6, Self.BP]()
        self.scene.events_on = True
        self.capturing = False
        self.capture = Capture(60)
        self.cfg = SolverConfig()
        self.per_meter = 1
        self.origin = WorldPos(0, 0, 0)
        self.cfg.broadphase = True
        self.gravity = gravity
        self.dt = dt
        self.acc = 0
        self.max_steps = max_steps
        self.tick = 0
        self.fracture = FractureSet(Real(1000), 0)
        self.fracture_on = False
        self.frac_params = List[Float64]()
        self.frame_fracture = List[FractureRec]()
        self.water = FlipWater2(2, 2, Real(1))
        self.diffuse = DiffuseParticles(UInt64(1), 1)
        self.water_on = False
        self.frame_bubbles = List[BubbleRec]()
        self.frame_events = List[TickEvent]()
        self.tick_events = List[TickEvent]()
        self.error = String()
        self.user = List[UInt64]()
        self.user_gen = List[UInt32]()
        self.assets = Dict[UInt64, ShapeAsset]()
        self.asset = List[UInt64]()
        self.asset_gen = List[UInt32]()
        self.stream = StreamState()
        self.material = List[UInt32]()
        self.material_gen = List[UInt32]()
        self.ropes = List[WorldRope]()
        self.cloths = List[WorldCloth]()
        self.tanks = List[WorldTank]()
        self.characters = List[WorldCharacter]()
        self.ents = EntityLayer()
        self.loads = 0

    # ------------------------------------------------------------ settings

    def set_solver(mut self, iters: Int, substeps: Int) raises WorldError:
        if iters < 1 or substeps < 1:
            raise Error("set_solver: iterations and substeps must be >= 1")
        self.cfg.iters = iters
        self.cfg.substeps = substeps

    def set_unit_scale(mut self, per_meter: Real) raises WorldError:
        """The host's length unit (ROADMAP 17.78 / 17.75): `per_meter` host
        units make one meter (100 for centimetres). Every position, size,
        velocity and the gravity the host passes is in its own unit; this
        rescales the solver's absolute length tolerances to match
        (`UnitScale`). Calls compose: the tolerances are rescaled by the
        ratio to the previous value. A setting, not saved with the world."""
        if not (per_meter > 0) or not isfinite(per_meter):
            raise Error("set_unit_scale: per_meter must be finite and > 0")
        self.cfg = UnitScale(per_meter / self.per_meter).apply(self.cfg)
        self.per_meter = per_meter

    def set_gravity(mut self, g: Vec3) raises WorldError:
        if not _finite3(g):
            raise Error("set_gravity: gravity must be finite")
        self.gravity = g

    # -------------------------------------------------------------- bodies

    def _check_new(self, pos: Vec3, mass: Real, is_static: Bool) raises WorldError:
        if not _finite3(pos):
            raise Error("add body: position must be finite")
        if not is_static and (not (mass > 0) or not isfinite(mass)):
            raise Error("add body: dynamic body mass must be finite and > 0")

    def add_box(mut self, pos: Vec3, half: Vec3, mass: Real, is_static: Bool) raises WorldError -> Int64:
        self._check_new(pos, mass, is_static)
        if not _finite3(half) or not (half[0] > 0 and half[1] > 0 and half[2] > 0):
            raise Error("add_box: half extents must be finite and > 0")
        var m = mass if not is_static else Real(1)
        var id = self.scene.add(QuatBody6.at_rest(pos, Inertia3.box(m, half[0], half[1], half[2])), half, is_static)
        return pack_body(id)

    def add_sphere(mut self, pos: Vec3, r: Real, mass: Real, is_static: Bool) raises WorldError -> Int64:
        self._check_new(pos, mass, is_static)
        if not (r > 0) or not isfinite(r):
            raise Error("add_sphere: radius must be finite and > 0")
        var m = mass if not is_static else Real(1)
        var id = self.scene.add_sphere(QuatBody6.at_rest(pos, Inertia3.sphere(m, r)), r, is_static)
        return pack_body(id)

    def add_capsule(mut self, pos: Vec3, r: Real, half_len: Real, mass: Real, is_static: Bool) raises WorldError -> Int64:
        """A capsule whose axis is the body's local y; `half_len` is half the length of the cylinder part."""
        self._check_new(pos, mass, is_static)
        if not (r > 0) or not isfinite(r) or not (half_len > 0) or not isfinite(half_len):
            raise Error("add_capsule: radius and half length must be finite and > 0")
        var m = mass if not is_static else Real(1)
        var id = self.scene.add_capsule(QuatBody6.at_rest(pos, Inertia3.capsule(m, r, half_len)), r, half_len, is_static)
        return pack_body(id)

    def add_hull(mut self, pos: Vec3, verts: List[Vec3], mass: Real, is_static: Bool) raises WorldError -> Int64:
        """A convex body from the hull of `verts` (body frame, around `pos`). Its centre of mass and principal axes come
        from the hull at uniform density, so the body's origin moves to the centre of mass; `state(h).pos` is that
        centre (17.97). 4..4096 vertices."""
        self._check_new(pos, mass, is_static)
        var a = hull_asset("add_hull", verts)
        var spec = CompoundSpec()
        spec.hull(a.values, Vec3(0), Quat.identity())
        var density = (mass if not is_static else Real(1)) / a.volume
        var id = self.scene.add_compound(QuatBody6.at_rest(pos, Inertia3.box(Real(1), 1, 1, 1)), spec, density, is_static)
        return pack_body(id)

    def add_trimesh(mut self, pos: Vec3, verts: List[Vec3], tris: List[Int]) raises WorldError -> Int64:
        """A static triangle mesh; `verts` in the body frame at `pos`, `tris` three vertex indices per triangle."""
        self._check_new(pos, 1, True)
        var a = mesh_asset("add_trimesh", verts, tris)
        var id = self.scene.add_trimesh(QuatBody6.at_rest(pos, Inertia3.box(Real(1), 1, 1, 1)), a.values, tris, List[UInt8](), True)
        return pack_body(id)

    def add_heightfield(mut self, heights: List[Real], nx: Int, nz: Int, cell: Real, ox: Real, oz: Real) raises WorldError -> Int64:
        """A static heightfield: nx x nz samples `cell` apart, row-major by z, sample (i, k) at (ox + i cell, h, oz + k cell)."""
        _ = field_asset("add_heightfield", heights, nx, nz, cell, ox, oz)
        var id = self.scene.add_heightfield(QuatBody6.at_rest(Vec3(0), Inertia3.box(Real(1), 1, 1, 1)), heights, nx, nz, cell, ox, oz)
        return pack_body(id)

    # -- bodies made from assets (17.97 slice 6)

    def define_hull(mut self, asset: UInt64, verts: List[Vec3]) raises WorldError:
        """Say what asset id `asset` is: the convex hull of `verts` (4..4096), as for `add_hull`. The same contents again
        are fine; others are, too, while no body is made of it, and raise otherwise."""
        self._define(asset, hull_asset("define_hull", verts))

    def define_trimesh(mut self, asset: UInt64, verts: List[Vec3], tris: List[Int]) raises WorldError:
        """`define_hull` for a triangle mesh, as for `add_trimesh`."""
        self._define(asset, mesh_asset("define_trimesh", verts, tris))

    def define_heightfield(mut self, asset: UInt64, heights: List[Real], nx: Int, nz: Int, cell: Real, ox: Real, oz: Real) raises WorldError:
        """`define_hull` for a height field, as for `add_heightfield`."""
        self._define(asset, field_asset("define_heightfield", heights, nx, nz, cell, ox, oz))

    def _define(mut self, asset: UInt64, var a: ShapeAsset) raises WorldError:
        if asset == 0:
            raise Error("define asset: id 0 means no asset")
        if asset in self.assets:
            if self.assets[asset].same(a):
                return
            for i in range(len(self.asset)):
                if self.asset[i] == asset and not self.scene.bset.is_removed(i) and self.asset_of(i) == asset:
                    raise Error("define asset: " + asset_text(asset) + " has other contents and a body is made of it")
            for c in self.cloths:
                if c.alive and c.asset == asset:
                    raise Error("define asset: " + asset_text(asset) + " has other contents and a cloth is made of it")
        self.assets[asset] = a^

    def add_asset(mut self, asset: UInt64, pos: Vec3, rot: Quat, mass: Real, is_static: Bool) raises WorldError -> Int64:
        """A body made of a defined asset, whose frame goes to `pos`, `rot` (unit). For a hull `state(h)` is its centre of
        mass and principal axes, not the frame, as with `add_hull`. A mesh or height field must be static, and a height
        field cannot be turned. A scene can hold such a body; one made with `add_hull` and the like it cannot."""
        self._check_new(pos, mass, is_static)
        var n2 = rot.x * rot.x + rot.y * rot.y + rot.z * rot.z + rot.w * rot.w
        if not isfinite(n2) or n2 < Real(0.99) or n2 > Real(1.01):
            raise Error("add_asset: rotation must be a unit quaternion")
        if asset not in self.assets:
            raise Error("add_asset: " + asset_text(asset) + " is not defined")
        if not is_static and self.assets[asset].kind != AssetKind.hull:
            raise Error("add_asset: a " + self.assets[asset].kind.word() + " must be static")
        var id = place_asset(self.scene, self.assets[asset], pos, rot, mass, is_static)
        self._set_asset(id, asset)
        return pack_body(id)

    def _set_asset(mut self, id: BodyId, asset: UInt64):
        var i = id.index()
        while len(self.asset) <= i:
            self.asset.append(0)
            self.asset_gen.append(0)
        self.asset[i] = asset
        self.asset_gen[i] = id.gen

    def asset_of(self, slot: Int) -> UInt64:
        """The asset the live body in `slot` was made from (0 if none)."""
        if slot < len(self.asset) and self.asset_gen[slot] == self.scene.bset.id_of(slot).gen:
            return self.asset[slot]
        return 0

    def get_asset(self, h: Int64) raises WorldError -> UInt64:
        """The asset a body was made from (0 if none)."""
        return self.asset_of(self._id(h).index())

    def set_asset(mut self, h: Int64, asset: UInt64) raises WorldError:
        """Say what a body was made from, for one that is put back as it was (`embed.undo`). 0 for nothing."""
        self._set_asset(self._id(h), asset)

    def _make_kinematic(mut self, id: BodyId) raises WorldError:
        self._hold_asset(id.index())
        self.scene.set_kinematic(id)

    def _hold_asset(mut self, i: Int) raises WorldError:
        """Before body `i` moves for the first time: a mesh or height field made of an asset is the asset in its own frame,
        without a rounding, so a scene can still hold it (`hold_local`)."""
        var k = self.scene.colliders.shape[i]
        if k != ShapeKind.trimesh and k != ShapeKind.heightfield:
            return
        var asset = self.asset_of(i)
        if asset == 0 or asset not in self.assets:
            return
        ref a = self.assets[asset]
        if a.kind == AssetKind.mesh:
            self.scene.hold_local(i, a.values)
        elif a.kind == AssetKind.heightfield:
            self.scene.hold_local(i, [a.ox, -self.scene.bset.bodies[i].position()[1], a.oz])

    def set_kinematic(mut self, h: Int64) raises WorldError:
        """Make a live body kinematic (ROADMAP 17.24): moved by its velocity, unaffected by forces."""
        var id = unpack_body(h)
        if not self.scene.bset.is_valid(id):
            raise WorldError(.stale, "set_kinematic: the handle is not a live body")
        var e = self._carried_slot(id)
        self._make_kinematic(id)
        if e.id >= 0:  # its own choice now, so it stays kinematic when let go
            var b = self.ents.ecs.get[BodyLocal](e)
            b.fixed = False
            self.ents.set_carried(e, b)
        else:
            e = self.ents.entity_of(id)
            if e.id >= 0:
                if self.ents.ecs.has[BodyLocal](e):  # from before it was made dynamic
                    self.ents.ecs.remove[BodyLocal](e)
                self._hold(e)

    def set_material_friction(mut self, material: Int, mu: Real) raises WorldError:
        """Friction of surface material `material` (ids 0..65535), used for mesh / heightfield triangles and
        `surface_friction`. The table is part of the snapshot."""
        self.scene.set_material_friction(material, mu)

    def set_material_softness(mut self, material: Int, hertz: Real, zeta: Real) raises WorldError:
        """Contact stiffness of surface material `material` (hertz > 0, zeta >= 0)."""
        self.scene.set_material_softness(material, hertz, zeta)

    def track_joint_loads(mut self, on: Bool):
        """Measure the load of every joint each step (see `joint_load`). Does not change the simulation."""
        self.scene.set_track_joint_loads(on)

    def joint_load(self, j: Int) raises WorldError -> Tuple[Real, Real]:
        """(force N, torque N m): the peak constraint load of joint `j` in the last tick; (0, 0) when not tracking."""
        return self.scene.joint_load(j)

    def released_joints(self) -> List[Int]:
        """Joints whose break threshold was exceeded in the last tick (they are now inert)."""
        return self.scene.broken_joints.copy()

    def _joint_bodies(self, a: Int64, b: Int64) raises WorldError -> Tuple[Int, Int]:
        var ia = self._id(a).index()
        var ib = self._id(b).index()
        if ia == ib:
            raise Error("joint: the two bodies must differ")
        return (ia, ib)

    def add_ball_joint(mut self, a: Int64, b: Int64, la: Vec3, lb: Vec3) raises WorldError -> Int:
        """Anchors `la` (body a's frame) and `lb` (body b's frame) are held together. Returns the joint index."""
        var ab = self._joint_bodies(a, b)
        return self.scene.add_joint(Joint6.ball(ab[0], ab[1], la, lb))

    def add_distance_joint(mut self, a: Int64, b: Int64, la: Vec3, lb: Vec3, rest: Real) raises WorldError -> Int:
        if not (rest >= 0) or not isfinite(rest):
            raise Error("add_distance_joint: rest length must be finite and >= 0")
        var ab = self._joint_bodies(a, b)
        return self.scene.add_joint(Joint6.distance(ab[0], ab[1], la, lb, rest))

    def add_hinge_joint(mut self, a: Int64, b: Int64, la: Vec3, lb: Vec3, axis: Vec3) raises WorldError -> Int:
        """Anchors held together and `axis` (a unit vector in each body's frame) kept aligned."""
        if not _finite3(axis) or not (length(axis) > 1e-6):
            raise Error("add_hinge_joint: the axis must be finite and non-zero")
        var ab = self._joint_bodies(a, b)
        return self.scene.add_joint(Joint6.hinge(ab[0], ab[1], la, lb, axis))

    def add_weld_joint(mut self, a: Int64, b: Int64, la: Vec3, lb: Vec3) raises WorldError -> Int:
        """A rigid bond: anchors together and the current relative rotation held."""
        var ab = self._joint_bodies(a, b)
        var rel = self.scene.bset.bodies[ab[0]].rotation().conjugate() * self.scene.bset.bodies[ab[1]].rotation()
        return self.scene.add_joint(Joint6.weld(ab[0], ab[1], la, lb, rel))

    def remove_joint(mut self, j: Int) raises WorldError:
        self.scene.remove_joint(j)

    def joint_record(self, j: Int) raises WorldError -> Joint6:
        """The raw state of joint slot `j` (kind, bodies by slot, anchors, axes), for an undo log to keep."""
        if j < 0 or j >= len(self.scene.joints):
            raise Error("joint_record: joint index out of range")
        return self.scene.joints[j]

    def restore_joint(mut self, j: Int, rec: Joint6) raises WorldError:
        """Put joint slot `j` back to `rec` (accumulated impulses start at zero, as for a new joint). A live record
        needs both of its bodies alive."""
        self.scene.restore_joint(j, rec)

    # 17.97: limits, motor, spring and break threshold of a joint (ContactScene6's joint ext; saved with the scene).

    def _joint_ok(self, j: Int, what: String) raises WorldError:
        if j < 0 or j >= len(self.scene.joints):
            raise Error(what + ": no joint with this index")

    def _wake_joint(mut self, j: Int) raises WorldError:
        """A changed limit, motor or spring must act now: wake both bodies' islands (static ones are a no-op)."""
        var a = self.scene.joints[j].a
        var b = self.scene.joints[j].b
        if a >= 0:
            self.scene.wake(self.scene.bset.id_of(a))
        if b >= 0:
            self.scene.wake(self.scene.bset.id_of(b))

    def set_joint_limits(mut self, j: Int, lo: Real, hi: Real) raises WorldError:
        """Hinge angle (rad, 0 where the joint was made) kept in [lo, hi]."""
        self._joint_ok(j, "set_joint_limits")
        if not isfinite(lo) or not isfinite(hi):
            raise Error("set_joint_limits: lo and hi must be finite")
        self.scene.set_joint_limits(j, lo, hi)
        self._wake_joint(j)

    def set_joint_motor(mut self, j: Int, mode: MotorMode, target: Real, max_force: Real, hertz: Real = 5, zeta: Real = 1) raises WorldError:
        """Mode 0 off, 1 velocity (target in rad/s), 2 position (target in rad, a spring of hertz / zeta);
        max_force caps the motor's force or torque."""
        self._joint_ok(j, "set_joint_motor")
        if not isfinite(target) or not (max_force >= 0) or not isfinite(max_force):
            raise Error("set_joint_motor: target must be finite and max_force >= 0")
        self.scene.set_joint_motor(j, mode, target, max_force, hertz, zeta)
        self._wake_joint(j)

    def set_joint_spring(mut self, j: Int, hertz: Real, zeta: Real, rest: Real) raises WorldError:
        self._joint_ok(j, "set_joint_spring")
        if not (hertz > 0) or not (zeta >= 0) or not isfinite(rest) or not isfinite(hertz) or not isfinite(zeta):
            raise Error("set_joint_spring: need hertz > 0, zeta >= 0 and a finite rest")
        self.scene.set_joint_spring(j, hertz, zeta, rest)
        self._wake_joint(j)

    def set_joint_break(mut self, j: Int, force: Real, torque: Real) raises WorldError:
        """Release the joint when its force exceeds `force` (N) or its torque `torque` (N m); see `released_joints`."""
        self._joint_ok(j, "set_joint_break")
        self.scene.set_joint_break(j, force, torque)

    def joint_count(self) -> Int:
        """Joint slots ever added, removed ones included (indices never shift)."""
        return len(self.scene.joints)

    def reserve_slot(mut self, h: Int64) raises WorldError:
        """One-shot: the next body added gets exactly the identity `h` had (its slot and generation). The slot must be
        free and `h` from an earlier life of it. Undo of a remove uses this; bodies added and removed in between
        (and undone before it) have moved the slot's generation on, which is why `BodySet.gen_hwm` keeps handing out
        fresh ones afterwards."""
        var id = unpack_body(h)
        if id.slot < 0 or id.slot >= len(self.scene.bset.generation):
            raise Error("reserve_slot: no such slot")
        if not self.scene.bset.is_removed(id.slot) or not (id.gen < self.scene.bset.generation[id.slot]):
            raise Error("reserve_slot: the slot is occupied, or the handle is not from an earlier life of it")
        if self.scene.bset.free_index(id.slot) < 0:
            raise Error("reserve_slot: the slot is not free")
        self.scene.bset.reuse_slot = id.slot
        self.scene.bset.reuse_gen = id.gen

    def is_alive(self, h: Int64) -> Bool:
        if h < 0:
            return False
        var id = unpack_body(h)
        if id.slot >= len(self.scene.bset.bodies):
            return False
        return self.scene.bset.is_valid(id)

    def _id(self, h: Int64) raises WorldError -> BodyId:
        if not self.is_alive(h):
            raise WorldError.stale("body")
        return unpack_body(h)

    def remove(mut self, h: Int64) raises WorldError:
        """Remove a body, and its entity with everything below it (`despawn_entity`). Raises, with nothing changed, while
        a joint or a drive holds the body."""
        var id = self._id(h)
        var e = self.ents.entity_of(id)
        if e.id < 0:
            self.scene.check_removable(id)
            self._unseat(id)
            self.scene.remove_body(id)
            return
        self.scene.check_removable(id)
        self._despawn_tree(e)

    # ------------------------------------------------------ entities (17.97)

    def _sync_entities(mut self):
        """One entity per live body: entities whose body is gone go (with what is below them), bodies without an entity
        get one, in slot order. Turns the layer on."""
        self.ents.on = True
        for slot in range(len(self.ents.of_slot)):
            var e = self.ents.of_slot[slot]
            if e.id < 0 or self.scene.bset.is_valid(self.ents.body(e)):
                continue
            try:
                self._despawn_tree(e)
            except err:
                # something below holds a body that cannot be removed: only this entity goes, its children become roots
                self.error = String(err)
                self.ents.unlink(slot)
                try:
                    for c in self.ents.ecs.children(e):
                        self.ents.ecs.clear_parent(c)
                        self._let_go(c)
                except:
                    debug_assert(False, "EmbedWorld: the relation indexes disagree")
                self.ents.ecs.despawn(e)
                self.ents.plan.ok = False
        for slot in range(len(self.scene.bset.bodies)):
            if not self.scene.bset.is_removed(slot) and self.ents.slot_entity(slot).id < 0:
                self.ents.adopt(self.scene.bset.id_of(slot))

    def _despawn_tree(mut self, e: Entity) raises WorldError:
        """`_despawn_trees` for one."""
        self._despawn_trees([e])

    def _despawn_trees(mut self, tops: List[Entity], wake: Bool = True) raises WorldError:
        """Remove `tops`, none below another, and their descendants with their bodies and every joint of those bodies.
        Raises before the first change when a drive or the fractured object holds one of the bodies. What touched the
        bodies wakes, unless `wake` is False (unloading: `ContactScene6.remove_body`)."""
        var gone = List[Entity]()
        for e in tops:
            gone.extend(self.ents.ecs.rels.subtree(e))
        var ids = List[BodyId]()
        var hit = List[Bool](length=len(self.scene.bset.bodies), fill=False)
        for x in gone:
            var id = self.ents.body(x)
            if id.slot >= 0 and self.scene.bset.is_valid(id):
                ids.append(id)
                hit[id.index()] = True
        if len(ids) > 0:
            for d in self.scene.drives:
                if hit[d.a] or hit[d.b]:
                    raise Error("despawn: a body below this entity is held by a drive; remove the drive first")
            if self.fracture_on:
                for f in range(len(self.fracture.bid)):
                    if self.fracture.alive[f] and self.fracture.nbond[f] > 0 and hit[self.fracture.bid[f].index()]:
                        raise Error("despawn: a body below this entity is a welded fragment of the fractured object")
            for j in range(len(self.scene.joints)):
                ref jt = self.scene.joints[j]
                if jt.kind != JointKind.broken and ((jt.a >= 0 and hit[jt.a]) or (jt.b >= 0 and hit[jt.b])):
                    self.scene.remove_joint(j, wake)
            for id in ids:
                self._unseat(id)
                self.scene.remove_body(id, wake)
        for x in gone:
            var id = self.ents.body(x)
            if id.slot >= 0:
                self.ents.unlink(id.index())
        for e in tops:
            self.ents.ecs.despawn(e)
        self.ents.plan.ok = False

    def _ent(self, h: Int64) raises WorldError -> Entity:
        if not self.entity_alive(h):
            raise WorldError.stale("entity")
        return self.ents.unpack(h)

    def entity_alive(self, h: Int64) -> Bool:
        """False for a despawned entity, and as soon as its body or that of an ancestor was removed."""
        var e = self.ents.unpack(h)
        if not self.ents.ecs.is_alive(e):
            return False
        try:
            while e.id >= 0:
                var id = self.ents.body(e)
                if id.slot >= 0 and not self.scene.bset.is_valid(id):
                    return False
                e = self.ents.ecs.parent_of(e)
        except:
            debug_assert(False, "EmbedWorld: the relation indexes disagree")
        return True

    def entity_of(mut self, h: Int64) raises WorldError -> Int64:
        """The entity of body `h`. Every body is one; the first call makes them."""
        var id = self._id(h)
        if self.ents.entity_of(id).id < 0:
            self._sync_entities()
        return pack_entity(self.ents.entity_of(id))

    def body_of(self, e: Int64) raises WorldError -> Int64:
        """The body of entity `e`, or -1 for one without a body."""
        var id = self.ents.body(self._ent(e))
        return pack_body(id) if id.slot >= 0 else Int64(-1)

    def spawn_entity(mut self, parent: Int64, pos: Vec3, rot: Quat, dim: Int = 3, plane: Int = -1) raises WorldError -> Int64:
        """An entity without a body (a group, a mount point, a level root) at `pos`, `rot` in `parent`'s frame, or in the
        world for `NO_ENTITY`. `dim` 2 raises until the 2D world is behind EmbedWorld (ROADMAP 17.107 step 5)."""
        check_dim(dim, plane, "spawn_entity")
        var p = self._local("spawn_entity", pos, rot)
        if parent != NO_ENTITY:
            _ = self._ent(parent)
        self._sync_entities()
        var up = self._ent(parent) if parent != NO_ENTITY else Entity(-1, -1)
        var e = self.ents.spawn(dim, plane)
        self.ents.set_local(e, p)
        if up.id >= 0:
            self.ents.ecs.set_parent(e, up)
        return pack_entity(e)

    def _local(self, what: String, pos: Vec3, rot: Quat) raises WorldError -> EntityPose:
        if not _finite3(pos) or not isfinite(rot.x) or not isfinite(rot.y) or not isfinite(rot.z) or not isfinite(rot.w):
            raise Error(what + ": the pose must be finite")
        return EntityPose(Vec3(pos[0], pos[1], pos[2], 0), self._unit(rot, what))

    def despawn_entity(mut self, e: Int64) raises WorldError:
        """Remove an entity and everything below it, with their bodies and the joints of those bodies. Raises, with
        nothing changed, when a drive or an unbroken weld of the fractured object holds one of the bodies."""
        self._despawn_tree(self._ent(e))

    def set_entity_parent(mut self, child: Int64, parent: Int64) raises WorldError:
        """Attach `child` under `parent`, or make it a root (`NO_ENTITY`). An entity without a body keeps its local pose
        and so moves in the world; a body keeps its world pose. From then on a static or kinematic body follows its
        parent (`_follow`), and a dynamic one is moved by the solver only. Made a root, a body stands still where it is.
        Raises, with nothing changed, for a cycle."""
        var c = self._ent(child)
        if parent == NO_ENTITY:
            self.ents.ecs.clear_parent(c)
            self._let_go(c)
        else:
            self.ents.ecs.set_parent(c, self._ent(parent))
            self._hold(c)
        self.ents.plan.ok = False

    def entity_parent(self, e: Int64) raises WorldError -> Int64:
        var p = self.ents.ecs.parent_of(self._ent(e))
        return pack_entity(p) if p.id >= 0 else NO_ENTITY

    def entity_children(self, e: Int64) raises WorldError -> List[Int64]:
        """In the order they were attached."""
        var out = List[Int64]()
        for c in self.ents.ecs.children(self._ent(e)):
            var h = pack_entity(c)
            if self.entity_alive(h):
                out.append(h)
        return out^

    def entities(mut self) -> List[Int64]:
        """Every entity, in id order."""
        self._sync_entities()
        var out = List[Int64]()
        ref be = self.ents.ecs.backend
        for id in range(len(be.gens)):
            var e = Entity(id, be.gens[id])
            if be.is_alive(e):
                out.append(pack_entity(e))
        return out^

    def entity_count(mut self) -> Int:
        self._sync_entities()
        return self.ents.ecs.entity_count()

    def has_groups(self) -> Bool:
        """Is there anything beyond "one entity per body": an entity without a body, an edge, a tag or a persistent mark?"""
        if not self.ents.ecs.rels.is_empty() or len(self.ents.ecs.query1[EntityTags]()) > 0:
            return True
        if len(self.ents.ecs.query1[EntityPersistent]()) > 0:
            return True
        return len(self.ents.ecs.query1[Transform]()) > 0

    def entity_linked(self, h: Int64) raises WorldError -> Bool:
        """Has the entity of body `h` a parent, children, a group, a tag or a persistent mark?"""
        var e = self.ents.entity_of(self._id(h))
        return e.id >= 0 and (
            e.id in self.ents.ecs.rels.touch or self.ents.tags(e) != 0 or self.ents.ecs.has[EntityPersistent](e)
        )

    # ------------------------------------------------------------ levels

    def set_persistent(mut self, e: Int64, on: Bool) raises WorldError:
        """Mark `e` to stay, with everything below it, when the level is cleared or replaced."""
        var x = self._ent(e)
        if on:
            self.ents.ecs.set(x, EntityPersistent())
        elif self.ents.ecs.has[EntityPersistent](x):
            self.ents.ecs.remove[EntityPersistent](x)

    def is_persistent(self, e: Int64) raises WorldError -> Bool:
        """Is `e` or something above it marked?"""
        var x = self._ent(e)
        while x.id >= 0:
            if self.ents.ecs.has[EntityPersistent](x):
                return True
            x = self.ents.ecs.parent_of(x)
        return False

    def part(self, keep: List[Entity], ropes: List[Int], cloths: List[Int], loose: Bool, mut out: LevelMap) raises WorldError -> Self:
        """A world of only the entities `keep` (parents before their children) with their bodies, what ties those to each
        other, and what of `ropes` and `cloths` hangs on nothing else; with `loose`, a rope end or a cloth may be free or
        at a point of the world. `keep[k]` is entity k there, bodies are numbered in the same order, everything is awake
        and has no contacts. `out` gets the new handles."""
        var slots = List[Int]()
        var olds = List[BodyId]()
        for e in keep:
            olds.append(self.ents.body(e))
            if olds[len(olds) - 1].slot >= 0:
                slots.append(olds[len(olds) - 1].slot)
        var pick = StatePick(self.scene, slots.copy())
        var w = Self(self.dt, self.gravity)
        w.origin = self.origin
        w.scene = keep_bodies(self.scene, slots.copy())
        out.joints = List[Int](length=len(self.scene.joints), fill=-1)
        for k in range(len(pick.joints)):
            out.joints[pick.joints[k]] = k
        var ids = List[BodyId]()
        w.user = List[UInt64](length=len(slots), fill=0)
        w.material = List[UInt32](length=len(slots), fill=0)
        w.asset = List[UInt64](length=len(slots), fill=0)
        w.user_gen = List[UInt32](length=len(slots), fill=w.scene.bset.gen_new)
        w.material_gen = w.user_gen.copy()
        w.asset_gen = w.user_gen.copy()
        for old in olds:
            if old.slot < 0:
                ids.append(old)
                continue
            var k = pick.to[old.index()]
            var now = w.scene.bset.id_of(k)
            ids.append(now)
            out.bodies[pack_body(old)] = pack_body(now)
            w.user[k] = self.get_user(pack_body(old))
            w.asset[k] = self.asset_of(old.index())
            w.material[k] = self._material_of(old.index())
        w.ents = self.ents.kept(keep, ids)
        for k in range(len(keep)):
            out.entities[pack_entity(keep[k])] = pack_entity(Entity(k, w.ents.ecs.backend.gens[k]))
        out.ropes = List[Int](length=len(self.ropes), fill=-1)
        for k in ropes:
            var kept = self.ropes[k].kept(out, loose)
            if kept:
                out.ropes[k] = len(w.ropes)
                w.ropes.append(kept.take())
        out.cloths = List[Int](length=len(self.cloths), fill=-1)
        for k in cloths:
            var kept = self.cloths[k].kept(out, loose)
            if kept:
                out.cloths[k] = len(w.cloths)
                w.cloths.append(kept.take())
        for c in self.characters:
            var kept = c.kept(out)
            if kept:
                w._put_character(kept.take())
        return w^

    def clear_level(mut self) raises WorldError -> LevelMap:
        """Remove everything that is not persistent: entities, bodies, joints, relations, soft bodies, the fractured
        object, water. What stays is renumbered from 0 in a fixed order (marked entities in id order, each followed by
        what is below it), wakes up and has no contacts, so the world is the one a new world gets from `load` of this
        one's `save`. The tick, the clock and the host's settings stay. Every earlier handle is stale; the map gives the
        new ones of what stayed. A marked entity below one that goes becomes a root where it is. Raises, with nothing
        changed, when a welded fragment of the fractured object is to stay."""
        self._sync_entities()
        var tops = List[Entity]()
        for e in self.ents.ecs.query1[EntityPersistent]():
            var up = self.ents.ecs.parent_of(e)
            if up.id < 0 or not self.is_persistent(pack_entity(up)):
                tops.append(e)
        var order = List[Int]()
        for e in tops:
            order.append(e.id)
        sort(order)
        var keep = List[Entity]()
        for id in order:
            keep.extend(self.ents.ecs.rels.subtree(Entity(id, self.ents.ecs.backend.gens[id])))
        for e in keep:
            var id = self.ents.body(e)
            if id.slot < 0:
                continue
            if self.fracture_on:
                for f in range(len(self.fracture.bid)):
                    if self.fracture.alive[f] and self.fracture.nbond[f] > 0 and self.fracture.bid[f] == id:
                        raise Error("clear_level: a persistent body is a welded fragment of the fractured object")
        for e in tops:
            if self.ents.ecs.parent_of(e).id < 0:
                continue
            var p = self._pose(e)
            self.ents.ecs.clear_parent(e)
            if self.ents.body(e).slot < 0:
                self.ents.set_local(e, p)
            self._let_go(e)

        var out = LevelMap()
        var all_ropes = List[Int]()
        for k in range(len(self.ropes)):
            all_ropes.append(k)
        var all_cloths = List[Int]()
        for k in range(len(self.cloths)):
            all_cloths.append(k)
        var part = self.part(keep, all_ropes, all_cloths, False, out)
        # a snapshot does not hold these, and they are not the level's
        part.scene.events_on = self.scene.events_on
        part.scene.track_loads = self.scene.track_loads
        swap(part.scene.counters, self.scene.counters)
        swap(part.scene.log, self.scene.log)
        swap(self.scene, part.scene)
        swap(self.ropes, part.ropes)
        swap(self.cloths, part.cloths)
        swap(self.tanks, part.tanks)
        swap(self.characters, part.characters)
        swap(self.ents, part.ents)
        swap(self.user, part.user)
        swap(self.user_gen, part.user_gen)
        swap(self.asset, part.asset)
        swap(self.asset_gen, part.asset_gen)
        swap(self.material, part.material)
        swap(self.material_gen, part.material_gen)
        self.stream = StreamState()
        self.fracture = FractureSet(Real(1000), 0)
        self.frac_params = List[Float64]()
        self.fracture_on = False
        self.water = FlipWater2(2, 2, Real(1))
        self.diffuse = DiffuseParticles(UInt64(1), 1)
        self.water_on = False
        self.frame_events.clear()
        self.frame_fracture.clear()
        self.frame_bubbles.clear()
        self.tick_events.clear()
        self.loads += 1
        return out^

    # ------------------------------------------------------------ tags and groups

    def entity_tags(self, e: Int64) raises WorldError -> UInt64:
        return self.ents.tags(self._ent(e))

    def set_entity_tags(mut self, e: Int64, bits: UInt64) raises WorldError:
        """Replace the 64 tag bits of `e`. What each bit means is the host's."""
        self.ents.set_tags(self._ent(e), bits)

    def entities_tagged(self, all_of: UInt64) raises WorldError -> List[Int64]:
        """The entities that have every tag in `all_of`, in id order."""
        if all_of == 0:
            raise Error("entities_tagged: name at least one tag")
        var ids = List[Int]()
        for e in self.ents.ecs.query1[EntityTags]():
            if self.ents.tags(e) & all_of == all_of and self.entity_alive(pack_entity(e)):
                ids.append(e.id)
        sort(ids)
        var out = List[Int64](capacity=len(ids))
        for id in ids:
            out.append(pack_entity(Entity(id, self.ents.ecs.backend.gens[id])))
        return out^

    def add_to_group(mut self, e: Int64, group: Int64) raises WorldError:
        """Make `e` a member of `group`, any entity. Membership is not ownership: removing the group leaves its members,
        and a member keeps its parent. Being in it already changes nothing."""
        var m = self._ent(e)
        var g = self._ent(group)
        if m == g:
            raise Error("add_to_group: an entity cannot be a member of itself")
        self.ents.ecs.relate(MEMBER_OF, m, g)

    def remove_from_group(mut self, e: Int64, group: Int64) raises WorldError:
        """Not being in it changes nothing."""
        self.ents.ecs.unrelate(MEMBER_OF, self._ent(e), self._ent(group))

    def group_members(self, group: Int64) raises WorldError -> List[Int64]:
        """In the order they joined."""
        return self._alive(self.ents.ecs.rels.sources(MEMBER_OF, self._ent(group)))

    def entity_groups(self, e: Int64) raises WorldError -> List[Int64]:
        """The groups `e` is in, in the order it joined them."""
        return self._alive(self.ents.ecs.rels.targets(MEMBER_OF, self._ent(e)))

    def _alive(self, es: List[Entity]) -> List[Int64]:
        var out = List[Int64](capacity=len(es))
        for x in es:
            var h = pack_entity(x)
            if self.entity_alive(h):
                out.append(h)
        return out^

    # ------------------------------------------------------------ events of entities

    def send_event(mut self, target: Int64, code: Int64, value: Int64) raises WorldError:
        """Send `target` an event of the host's own. The next `entity_events` hands it out, so an event sent while events
        are being delivered waits for the next tick, and a tick always ends."""
        _ = self._ent(target)
        self.ents.sent.append(EntityEvent(target, NO_ENTITY, EV_SENT, code, value))

    def entity_events(mut self, kinds: Int) -> EntityWalk:
        """The latest tick's events for entities, to be read with `next_event`: those sent, in the order sent, then the
        contacts whose kind is in `kinds` (bits `1 << EVENT_BEGAN` ..), in contact order, side a before side b. Sent
        events are taken: what is not read from the walk is lost."""
        self._sync_entities()
        var out = EntityWalk()
        swap(out.queue, self.ents.sent)
        var first = len(self.frame_events) - len(self.tick_events)
        for k in range(len(self.tick_events)):
            ref c = self.tick_events[k]
            if (kinds >> Int(c.kind)) & 1 == 0:
                continue
            var a = self._entity_at(c.a)
            var b = self._entity_at(c.b)
            if a != NO_ENTITY:
                out.queue.append(EntityEvent(a, b, Int(c.kind), c.feat, Int64(first + k)))
            if b != NO_ENTITY:
                out.queue.append(EntityEvent(b, a, Int(c.kind), c.feat, Int64(first + k)))
        return out^

    def _entity_at(self, h: Int64) -> Int64:
        """The entity of a body handle, `NO_ENTITY` when the body is gone."""
        var id = unpack_body(h)
        if not self.scene.bset.is_valid(id):
            return NO_ENTITY
        return pack_entity(self.ents.entity_of(id))

    def next_event(self, mut walk: EntityWalk) -> Bool:
        """Move to the next delivery; False when there is none. An event starts at its target and climbs to the root, then
        to the world (`at` is `NO_ENTITY`), unless `walk.stop()` is called. The path is the one when the event starts: an
        entity removed since is skipped, a new parent counts from the next event on. An event whose target is gone when
        its turn comes is dropped."""
        while True:
            while walk.next_at < len(walk.path):
                walk.at = walk.path[walk.next_at]
                walk.next_at += 1
                if walk.at == NO_ENTITY or self.entity_alive(walk.at):
                    return True
            if walk.next_ev >= len(walk.queue):
                return False
            walk.ev = walk.queue[walk.next_ev]
            walk.next_ev += 1
            walk.path.clear()
            walk.next_at = 0
            if not self.entity_alive(walk.ev.target):
                continue
            var e = self.ents.unpack(walk.ev.target)
            try:
                while e.id >= 0:
                    walk.path.append(pack_entity(e))
                    e = self.ents.ecs.parent_of(e)
            except:
                debug_assert(False, "EmbedWorld: the relation indexes disagree")
            walk.path.append(NO_ENTITY)

    def _pose(self, e: Entity) raises WorldError -> EntityPose:
        """World pose: from the nearest ancestor with a body, or the root, down to `e`."""
        var chain = List[EntityPose]()
        var at = e
        while at.id >= 0:
            var id = self.ents.body(at)
            if id.slot >= 0:
                ref b = self.scene.bset.bodies[id.index()]
                chain.append(EntityPose(b.position(), b.rotation()))
                break
            var t = self.ents.ecs.get[Transform](at)
            chain.append(EntityPose(t.translation, t.rotation))
            at = self.ents.ecs.parent_of(at)
        var p = chain[len(chain) - 1]
        for i in reversed(range(len(chain) - 1)):
            p = p.then(chain[i])
        return p

    def entity_pose(self, e: Int64) raises WorldError -> EntityPose:
        """The pose in the world. A body's is the solver's."""
        return self._pose(self._ent(e))

    def entity_local_pose(self, e: Int64) raises WorldError -> EntityPose:
        """The pose in the parent's frame: as set for an entity without a body and for a body that follows its parent,
        derived for a dynamic body."""
        var x = self._ent(e)
        if self.ents.body(x).slot < 0:
            var t = self.ents.ecs.get[Transform](x)
            return EntityPose(t.translation, t.rotation)
        if self.ents.follows(x, self.scene.bset):
            return self.ents.ecs.get[BodyLocal](x).local
        var p = self.ents.ecs.parent_of(x)
        return self._pose(p).local_of(self._pose(x)) if p.id >= 0 else self._pose(x)

    def set_entity_local_pose(mut self, e: Int64, pos: Vec3, rot: Quat) raises WorldError:
        """Place an entity without a body, or a body that follows its parent, in the parent's frame. Bodies get there in
        the next tick, moving, so they push what is in the way; `teleport_entity` puts them there at once. A dynamic
        body, or one without a parent, is placed with `teleport`."""
        var x = self._ent(e)
        if self.ents.body(x).slot >= 0:
            if not self.ents.follows(x, self.scene.bset):
                raise Error("set_entity_local_pose: the entity has a body, whose pose is the solver's; use teleport")
            var b = self.ents.ecs.get[BodyLocal](x)
            b.local = self._local("set_entity_local_pose", pos, rot)
            self.ents.set_carried(x, b)
            return
        self.ents.set_local(x, self._local("set_entity_local_pose", pos, rot))

    def teleport_entity(mut self, e: Int64, pos: Vec3, rot: Quat) raises WorldError:
        """Put an entity at a pose in the world, with the static and kinematic bodies below it, at once: nothing is
        pushed on the way. Dynamic bodies below it, and what is below those, stay. For an entity with a body it is
        `teleport`."""
        var x = self._ent(e)
        var id = self.ents.body(x)
        if id.slot >= 0:
            self.teleport(pack_body(id), pos, rot)
            return
        var to = self._local("teleport_entity", pos, rot)
        var up = self.ents.ecs.parent_of(x)
        self.ents.set_local(x, self._pose(up).local_of(to) if up.id >= 0 else to)
        self._carry_below(x)

    # -- bodies that follow their parent (17.97 slice 3)

    def _carried_slot(self, id: BodyId) -> Entity:
        """The entity of body `id` if it follows a parent, else `Entity(-1, -1)`."""
        var e = self.ents.entity_of(id)
        return e if e.id >= 0 and self.ents.follows(e, self.scene.bset) else Entity(-1, -1)

    def _hold(mut self, e: Entity) raises WorldError:
        """Remember where the body of `e` is in its parent's frame, if it has a parent and is not dynamic."""
        var id = self.ents.body(e)
        var up = self.ents.ecs.parent_of(e)
        if id.slot < 0 or up.id < 0 or self.scene.bset.is_dynamic(id.index()):
            return
        var fixed = self.scene.bset.is_static(id.index())
        if self.ents.ecs.has[BodyLocal](e):
            fixed = self.ents.ecs.get[BodyLocal](e).fixed
        var b = BodyLocal(self._pose(up).local_of(self._pose(e)), NOWHERE, fixed)
        self.ents.ecs.set(e, b)
        b.at = self.ents.world_pose(e, self.scene.bset)
        self.ents.set_carried(e, b)

    def _let_go(mut self, e: Entity) raises WorldError:
        """The body of `e` follows nothing any more: it stands where it is, static if it was static before."""
        if not self.ents.ecs.has[BodyLocal](e):
            return
        var fixed = self.ents.ecs.get[BodyLocal](e).fixed
        self.ents.ecs.remove[BodyLocal](e)
        self.ents.plan.ok = False
        var id = self.ents.body(e)
        if self.scene.bset.is_valid(id) and self.scene.bset.is_kinematic(id.index()):
            if fixed:
                self.scene.set_static(id)
            else:
                self.scene.set_velocity(id, Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0))

    def _can_move(mut self, slot: Int, rot: Quat) raises WorldError -> Bool:
        """Distance fields are in world coordinates and cannot follow anything, and a heightfield not to where it would be
        turned (`rot`); the world's error says so. A triangle mesh and a heightfield can once they are kinematic."""
        var k = self.scene.colliders.shape[slot]
        if k == ShapeKind.sdf or (k == ShapeKind.heightfield and turns_field(rot)):
            var what = "a distance field cannot follow" if k == ShapeKind.sdf else "a heightfield cannot turn with"
            self.error = what + " its parent: body slot " + String(slot) + " stays where it is"
            return False
        if self.scene.bset.is_static(slot):
            self._make_kinematic(self.scene.bset.id_of(slot))
        return True

    def _carry_below(mut self, e: Entity) raises WorldError:
        """Teleport the static and kinematic bodies below `e` to their places, down to the first dynamic body."""
        var todo = List[Entity]()
        var pose = List[EntityPose]()
        todo.append(e)
        pose.append(self._pose(e))
        var ids = List[BodyId]()
        var to = List[Pose6]()
        var mesh = False
        while len(todo) > 0:
            var x = todo.pop()
            var p = pose.pop()
            for c in self.ents.ecs.children(x):
                var id = self.ents.body(c)
                var q: EntityPose
                if id.slot < 0:
                    var t = self.ents.ecs.get[Transform](c)
                    q = p.then(EntityPose(t.translation, t.rotation))
                elif not self.ents.follows(c, self.scene.bset) or not self.scene.bset.is_valid(id):
                    continue
                else:
                    var b = self.ents.ecs.get[BodyLocal](c)
                    q = p.then(b.local)
                    if not q.same(b.at):
                        var k = self.scene.colliders.shape[id.index()]
                        if k == ShapeKind.trimesh or k == ShapeKind.heightfield or k == ShapeKind.sdf:
                            if not self._can_move(id.index(), q.rot):
                                continue
                            mesh = True
                        ids.append(id)
                        to.append(Pose6(q.pos, q.rot))
                        b.at = q
                        self.ents.set_carried(c, b)
                todo.append(c)
                pose.append(q)
        if len(ids) > 0:
            self.scene.teleport_many(ids, to)
        if mesh:
            self.scene._refresh_kinematic_meshes()

    def _teleported(mut self, id: BodyId) raises WorldError:
        """After the host put body `id` somewhere: that is its new place in its parent's frame, and what follows it goes
        along."""
        if not self.ents.on:
            return
        var e = self.ents.entity_of(id)
        if e.id < 0 or e.id not in self.ents.ecs.rels.touch:
            return
        if self.ents.ecs.has[BodyLocal](e):
            self._hold(e)
        self._carry_below(e)

    def _place(mut self, ahead: Bool):
        """Fill `plan.pose` with where everything in the plan belongs. With `ahead`, a body the solver moves is taken
        where its velocity brings it by the end of the tick."""
        ref p = self.ents.plan
        for k in range(len(p.ent)):
            if p.slot[k] >= 0 and not p.carried[k]:
                var b = self.scene.bset.bodies[p.slot[k]].copy()
                if ahead and not self.scene.bset.inactive(p.slot[k]):
                    b.integrate_pose(Real(self.dt))
                p.pose[k] = EntityPose(b.position(), b.rotation())
            else:
                p.pose[k] = p.pose[p.up[k]].then(p.local[k]) if p.up[k] >= 0 else p.local[k]

    def _make_plan(mut self) raises WorldError:
        for e in self.ents.ecs.query1[BodyLocal]():
            if self.scene.bset.is_dynamic(self.ents.body(e).index()):
                self.ents.ecs.remove[BodyLocal](e)  # made dynamic through the scene: the solver's from now on
        self.ents.make_plan()

    def _put_carried(mut self, moved: List[Int], stay: Dict[Int, Bool]) raises WorldError:
        """Put the carried bodies that are, or are below, the entities with the ids `moved` where they belong, at once
        (undo). Those in `stay` are left where they are."""
        if len(moved) == 0 or len(self.ents.ecs.query1[BodyLocal]()) == 0:
            return
        self._make_plan()
        self._place(False)
        var here = Dict[Int, Bool]()
        for id in moved:
            here[id] = True
        var hit = List[Bool](length=len(self.ents.plan.ent), fill=False)
        var ids = List[BodyId]()
        var to = List[Pose6]()
        for k in range(len(hit)):
            var up = self.ents.plan.up[k]
            hit[k] = self.ents.plan.ent[k].id in here or (up >= 0 and hit[up])
            var i = self.ents.plan.slot[k]
            if not hit[k] or not self.ents.plan.carried[k] or self.scene.bset.frozen_motion[i]:
                continue
            if self.ents.plan.ent[k].id in stay:
                continue
            var q = self.ents.plan.pose[k]
            ref b = self.scene.bset.bodies[i]
            if not EntityPose(b.position(), b.rotation()).same(q):
                var s = self.scene.colliders.shape[i]
                if not q.finite() or ((s == ShapeKind.trimesh or s == ShapeKind.heightfield or s == ShapeKind.sdf) and not self._can_move(i, q.rot)):
                    continue
                ids.append(self.scene.bset.id_of(i))
                to.append(Pose6(q.pos, q.rot))
            var e = self.ents.plan.ent[k]
            var h = self.ents.ecs.get[BodyLocal](e)
            h.at = q
            self.ents.set_carried(e, h)
        if len(ids) > 0:
            self.scene.teleport_many(ids, to)
            self.scene._refresh_kinematic_meshes()

    def _follow(mut self) raises WorldError:
        """Before the solver step: give every carried body the velocity that takes it, within this tick, to where its
        parent is going (a kinematic target: contacts see the motion). A static one becomes kinematic when it first has
        to move, so a level that stands still stays static; one whose parents all stand still costs a look at its
        motion type."""
        if not self.ents.plan.ok:
            self._make_plan()
        var n = len(self.ents.plan.ent)
        var still = self.ents.plan.quiet
        for k in range(n):
            var i = self.ents.plan.slot[k]
            if i < 0:
                continue
            if self.ents.plan.carried[k]:
                if self.scene.bset.is_dynamic(i):
                    self.ents.plan.ok = False
                    return self._follow()
            elif not self.scene.bset.is_static(i):
                still = False
        self.ents.plan.quiet = still
        if still:
            return
        self._place(True)
        var carriers = List[Int]()
        for k in range(n):
            if not self.ents.plan.carried[k]:
                continue
            var i = self.ents.plan.slot[k]
            if self.scene.bset.frozen_motion[i]:
                continue
            var base = self.ents.plan.base[k]
            if base >= 0 and self.scene.bset.is_dynamic(base):
                if len(carriers) == 0:
                    carriers = List[Int](length=len(self.scene.bset.bodies), fill=-1)
                carriers[i] = base
            var to = self.ents.plan.pose[k]
            var id = self.scene.bset.id_of(i)
            if to.same(self.ents.plan.at[k]):
                if self.scene.bset.is_kinematic(i):
                    self.scene.set_velocity(id, Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0))
            elif to.finite():
                if self._can_move(i, to.rot):
                    self.scene.move_to(id, Pose6(to.pos, to.rot), Real(self.dt))
                elif self.scene.bset.is_kinematic(i):  # it followed until now
                    self.scene.set_velocity(id, Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0))
        self.scene.colliders.set_carriers(carriers^)

    def _settle(mut self) raises WorldError:
        """After the solver step: put every carried body exactly where its parent ended up. The difference from where
        `_follow` sent it is what the tick did to the parent's velocity."""
        if self.ents.plan.quiet or not self.ents.plan.ok:
            return
        self._place(False)
        var mesh = False
        var quiet = True
        for k in range(len(self.ents.plan.ent)):
            if not self.ents.plan.carried[k]:
                continue
            var i = self.ents.plan.slot[k]
            if self.scene.bset.frozen_motion[i]:
                quiet = False  # it catches up when it is unfrozen
                continue
            ref b = self.scene.bset.bodies[i]
            var here = EntityPose(b.position(), b.rotation())
            var to = self.ents.plan.pose[k]
            if to.same(self.ents.plan.at[k]) and (self.scene.bset.is_static(i) or _still(b.linear_velocity(), b.omega_world())):
                continue  # not moved since it was placed (just attached: the last bits of its pose are its own)
            quiet = False
            if not to.finite() or not (here.same(to) or self._can_move(i, to.rot)):
                continue
            self.scene.bset.bodies[i].set_pose(self.scene._fit(i, Pose6(to.pos, to.rot)))
            var h = self.ents.ecs.get[BodyLocal](self.ents.plan.ent[k])
            h.at = to
            self.ents.ecs.set(self.ents.plan.ent[k], h)
            self.ents.plan.at[k] = to
            mesh = mesh or self.scene.colliders.shape[i] == ShapeKind.trimesh or self.scene.colliders.shape[i] == ShapeKind.heightfield
        self.ents.plan.quiet = quiet
        if mesh:
            self.scene._refresh_kinematic_meshes()

    def entity_dim(self, e: Int64) raises WorldError -> Int:
        return self.ents.ecs.get[EntityDim](self._ent(e)).dim

    def entity_plane(self, e: Int64) raises WorldError -> Int:
        """The plane a 2D entity is on, -1 for a 3D one."""
        return self.ents.ecs.get[EntityDim](self._ent(e)).plane

    def request_lower(self, e: Int64, plane: Int = -1) -> DimChange:
        """Ask for the entity's shadow on a plane (`MixedWorld.request_lower`; -1: the default plane). This
        world has no planes yet, so always `DimChange.refused_invalid` (ROADMAP 17.107 step 5)."""
        return DimChange.refused_invalid

    def request_raise(self, e: Int64) -> DimChange:
        """Ask for the entity's 3D shape back (`MixedWorld.request_raise`)."""
        return DimChange.already if self.entity_alive(e) else DimChange.refused_invalid

    # ------------------------------------------------- host mapping (17.78)

    def set_layer(mut self, h: Int64, category: UInt32, mask: UInt32) raises WorldError:
        """Collision layer of a body (host layer -> category bits, and the
        categories it collides with)."""
        self.scene.set_filter(self._id(h).index(), category, mask)

    def _frag_handle(self, frag: Int) -> Int64:
        if frag < 0 or frag >= len(self.fracture.bid):
            return -1
        return pack_body(self.fracture.bid[frag])

    def add_water(
        mut self, nx: Int, ny: Int, cell: Real, x0: Real, y0: Real, x1: Real, y1: Real, seed: Int
    ) raises WorldError -> Int:
        """A 2D FLIP tank of nx x ny cells (xy plane, walls all round) filled in
        [x0, x1] x [y0, y1], with foam / spray / bubble particles on top. Bubble
        spawns come back as events. One tank per world; gravity is the world's
        -y component. Returns the water particle count."""
        if self.water_on:
            raise Error("add_water: this world already has a water tank")
        if nx < 2 or ny < 2 or nx * ny > 1000000 or not (cell > 0) or not isfinite(cell):
            raise Error("add_water: need 2..1e6 cells and a finite cell size > 0")
        if not (x1 > x0) or not (y1 > y0) or not isfinite(x0 + y0 + x1 + y1):
            raise Error("add_water: the fill box must be finite and non-empty")
        var g = -self.gravity[1]
        self.water = FlipWater2(nx, ny, cell, g if g > 0 else Real(0))
        self.water.fill_box(x0, y0, x1, y1)
        self.diffuse = DiffuseParticles(UInt64(seed))
        self.water_on = True
        return self.water.count()

    # ------------------------------------------------------------ ropes (17.97)

    def rope_end(self, h: Int64, local: Vec3) raises WorldError -> RopeEnd:
        """The end of a rope at a point of a body, in the body's frame. `RopeEnd.point` and `RopeEnd.free` make the others."""
        return RopeEnd.on(self._id(h), local)

    def add_rope(mut self, a: RopeEnd, b: RopeEnd, spec: RopeSpec) raises WorldError -> Int:
        """A rope laid from `a` to `b`, slack hanging down (`embed.ropes`). Returns its number. Between two bodies it keeps their two
        points at most its length apart, and parts when that takes more than its break tension."""
        self.ropes.append(WorldRope(self.scene, a, b, spec, self.gravity))
        return len(self.ropes) - 1

    def _rope(self, r: Int) raises WorldError -> Int:
        if r < 0 or r >= len(self.ropes) or not self.ropes[r].alive:
            raise Error("rope: no such rope")
        return r

    def remove_rope(mut self, r: Int) raises WorldError:
        """Its number is not used again."""
        self.ropes[self._rope(r)].unload(self.scene)
        self.ropes[r] = WorldRope(gone=True)

    def cut_rope(mut self, r: Int, segment: Int) raises WorldError:
        """Part a rope in one of its segments (0 is the one at end a). It stops carrying."""
        self.ropes[self._rope(r)].cut(self.scene, segment)

    def rope_count(self) -> Int:
        var n = 0
        for r in self.ropes:
            n += Int(r.alive)
        return n

    def rope_is_cut(self, r: Int) raises WorldError -> Bool:
        return self.ropes[self._rope(r)].is_cut()

    def rope_points(self, r: Int) raises WorldError -> List[Vec3]:
        """Where its particles are, one more than its segments."""
        return self.ropes[self._rope(r)].rope.x.copy()

    def _step_ropes_and_cloths(mut self):
        var solid = False
        for r in self.ropes:
            solid = solid or (r.alive and r.spec.radius > 0)
        for c in self.cloths:
            solid = solid or c.alive
        var near = bodies_near(self.scene, solid)
        for k in range(len(self.ropes)):
            if self.ropes[k].alive:
                try:
                    self.ropes[k].step(self.scene, near, Real(self.dt), self.gravity)
                except e:
                    self.error = String(e)
        for k in range(len(self.cloths)):
            if self.cloths[k].alive:
                self.cloths[k].step(self.scene, near, Real(self.dt), self.gravity)

    # ------------------------------------------------------- characters (17.97)

    def add_character(mut self, pos: Vec3, spec: CharacterSpec = CharacterSpec()) raises WorldError -> Int64:
        """A character whose capsule has its centre at `pos` (`embed.characters`). Returns the handle of that capsule, which
        names the character too."""
        spec.check()
        var h = self.add_capsule(pos, spec.cfg.radius, spec.cfg.half_height, 1, False)
        self._make_kinematic(self._id(h))
        self._put_character(WorldCharacter.made(self._id(h), pos, spec))
        return h

    def _place_of(self, slot: Int) -> Int:
        """Where the character with its capsule in `slot` is in `characters`, or would be."""
        var lo = 0
        var hi = len(self.characters)
        while lo < hi:
            var mid = (lo + hi) // 2
            if self.characters[mid].id.slot < slot:
                lo = mid + 1
            else:
                hi = mid
        return lo

    def _put_character(mut self, var c: WorldCharacter):
        """The list stays in the order of the slots, so it does not depend on the order in which they came."""
        var k = self._place_of(c.id.slot)
        if k < len(self.characters) and self.characters[k].id.slot == c.id.slot:
            self.characters[k] = c^
        else:
            self.characters.insert(k, c^)

    def find_character(self, h: Int64) -> Int:
        """Its place in `characters`, -1 when the body is none or is gone."""
        if not self.is_alive(h):
            return -1
        var id = unpack_body(h)
        var k = self._place_of(id.slot)
        return k if k < len(self.characters) and self.characters[k].id == id else -1

    def _character(self, h: Int64) raises WorldError -> Int:
        _ = self._id(h)
        var k = self.find_character(h)
        if k < 0:
            raise Error("character: this body is not one")
        return k

    def set_character_input(mut self, h: Int64, wish: Vec3, jump: Bool) raises WorldError:
        """The velocity the character is to walk with and whether jump is down, until the next call."""
        self.characters[self._character(h)].set_input(wish, jump)

    def character_mode(self, h: Int64) raises WorldError -> MoveMode:
        return self.characters[self._character(h)].mover.mode

    def character_ground(self, h: Int64) raises WorldError -> Int64:
        """The body it stands on, -1 for none."""
        ref c = self.characters[self._character(h)]
        return pack_body(c.ground) if self.scene.bset.is_valid(c.ground) else Int64(-1)

    def character_on_ground(self, h: Int64) raises WorldError -> Bool:
        return self.characters[self._character(h)].mover.cc.on_ground

    def crouch(mut self, h: Int64, half_height: Real) raises WorldError -> Bool:
        """Give the character another height, its feet where they are. False when there is no room to stand up."""
        var k = self._character(h)
        if not self.characters[k].crouch(self.scene, half_height):
            return False
        self._teleported(self._id(h))
        return True

    def ride(mut self, h: Int64, body: Int64, seat: Vec3) raises WorldError:
        """Put the character on a seat, in the body's frame. It goes where the body goes until `get_off`."""
        var k = self._character(h)
        self.characters[k].ride(self.scene, self._id(body), seat)
        self._teleported(self._id(h))

    def get_off(mut self, h: Int64, at: Vec3) raises WorldError:
        """Leave the seat for `at`, in the frame of the body it was on."""
        var k = self._character(h)
        self.characters[k].get_off(self.scene, at)
        self._teleported(self._id(h))

    def _unseat(mut self, id: BodyId) raises WorldError:
        """Body `id` is about to go: who rides it is on their own from here, with its speed."""
        for k in range(len(self.characters)):
            ref c = self.characters[k]
            if c.rides() and c.seat == id and self.scene.bset.is_valid(c.id):
                c.get_off(self.scene, c.mover.drive_seat)

    def _is_carried(self, id: BodyId) -> Bool:
        if not self.ents.on:
            return False
        var e = self.ents.entity_of(id)
        return e.id >= 0 and self.ents.ecs.has[BodyLocal](e)

    def _step_characters(mut self):
        var gone = 0
        if len(self.characters) >= _CHAR_INDEX:
            self.scene.hold_queries()  # characters move no body before the scene's tick
        for k in range(len(self.characters)):
            var id = self.characters[k].id
            if not self.scene.bset.is_valid(id):
                gone += 1
                continue
            if self._is_carried(id):
                continue
            try:
                self.characters[k].step(self.scene, Real(self.dt), self.gravity)
            except e:
                self.error = String(e)
        self.scene.release_queries()
        if gone > 0:
            self._drop_characters()

    def _drop_characters(mut self):
        """Forget those whose body is gone."""
        var stay = List[WorldCharacter](capacity=len(self.characters))
        for c in self.characters:
            if self.scene.bset.is_valid(c.id):
                stay.append(c.copy())
        self.characters = stay^

    def _settle_characters(mut self):
        for k in range(len(self.characters)):
            if self._is_carried(self.characters[k].id):
                self.characters[k].carried(self.scene)
            else:
                self.characters[k].settle(self.scene)

    # ----------------------------------------------------------- cloths (17.97)

    def cloth_pin(self, vertex: Int, h: Int64) raises WorldError -> ClothPin:
        """Vertex `vertex` held by a body, at the place the vertex is made at. `ClothPin.point` holds it in the world."""
        return ClothPin.on(vertex, self._id(h))

    def add_cloth(mut self, verts: List[Vec3], tris: List[Int], pins: List[ClothPin], spec: ClothSpec) raises WorldError -> Int:
        """A cloth with its vertices at `verts` in the world, three indices per triangle (`embed.cloths`). Returns its
        number. That shape is the one it has when nothing pulls. A scene cannot hold it; one of `add_cloth_asset` it can."""
        self.cloths.append(WorldCloth(self.scene, verts, tris, pins, spec))
        return len(self.cloths) - 1

    def add_cloth_asset(mut self, asset: UInt64, pos: Vec3, rot: Quat, pins: List[ClothPin], spec: ClothSpec) raises WorldError -> Int:
        """`add_cloth` of a defined triangle mesh, whose frame goes to `pos`, `rot` (unit)."""
        var n2 = rot.x * rot.x + rot.y * rot.y + rot.z * rot.z + rot.w * rot.w
        if not isfinite(n2) or n2 < Real(0.99) or n2 > Real(1.01):
            raise Error("add_cloth_asset: rotation must be a unit quaternion")
        if asset not in self.assets:
            raise Error("add_cloth_asset: " + asset_text(asset) + " is not defined")
        if self.assets[asset].kind != AssetKind.mesh:
            raise Error("add_cloth_asset: a cloth is made of a mesh, not a " + self.assets[asset].kind.word())
        var verts = List[Vec3]()
        ref a = self.assets[asset]
        for i in range(len(a.values) // 3):
            verts.append(pos + rot.rotate(Vec3(a.values[3 * i], a.values[3 * i + 1], a.values[3 * i + 2], 0)))
        var c = WorldCloth(self.scene, verts, a.tris, pins, spec)
        c.asset = asset
        c.mesh = ClothFrame(Vec3(pos[0], pos[1], pos[2], 0), rot)
        self.cloths.append(c^)
        return len(self.cloths) - 1

    def _cloth(self, c: Int) raises WorldError -> Int:
        if c < 0 or c >= len(self.cloths) or not self.cloths[c].alive:
            raise Error("cloth: no such cloth")
        return c

    def remove_cloth(mut self, c: Int) raises WorldError:
        """Its number is not used again."""
        self.cloths[self._cloth(c)] = WorldCloth.gone()

    def release_cloth(mut self, c: Int, vertex: Int) raises WorldError:
        """Let go of a pinned vertex."""
        self.cloths[self._cloth(c)].release(vertex)

    def set_cloth_wind(mut self, c: Int, wind: Vec3) raises WorldError:
        self.cloths[self._cloth(c)].set_wind(wind)

    def cloth_count(self) -> Int:
        var n = 0
        for c in self.cloths:
            n += Int(c.alive)
        return n

    def cloth_torn(self, c: Int) raises WorldError -> Int:
        """How many of its edges are torn."""
        return self.cloths[self._cloth(c)].cloth.torn_count()

    def cloth_points(self, c: Int) raises WorldError -> List[Vec3]:
        """Where its vertices are, in the order they were given."""
        return self.cloths[self._cloth(c)].cloth.x.copy()

    # ------------------------------------------------------- 3-D water (17.97)

    def add_water_tank(mut self, var spec: TankSpec) raises WorldError -> Int:
        """A tank of water that the bodies in it push and are pushed by (`embed.water_tanks`). Returns its number."""
        self.tanks.append(WorldTank(spec^))
        return len(self.tanks) - 1

    def _tank(self, t: Int) raises WorldError -> Int:
        if t < 0 or t >= len(self.tanks) or not self.tanks[t].alive:
            raise Error("water tank: no such tank")
        return t

    def remove_water_tank(mut self, t: Int) raises WorldError:
        """What slept in its water wakes. Its number is not used again."""
        self._put_tank(self._tank(t), WorldTank.gone())

    def _put_tank(mut self, t: Int, var tank: WorldTank) raises WorldError:
        for r in self.tanks[t].rest:
            if self.scene.bset.is_valid(r.id):
                self.scene.wake(r.id)
        self.tanks[t] = tank^

    def water_tank_count(self) -> Int:
        var n = 0
        for t in self.tanks:
            n += 1 if t.alive else 0
        return n

    def water_points(self, t: Int) raises WorldError -> List[Vec3]:
        """Where the particles of tank `t` are."""
        return self.tanks[self._tank(t)].points()

    def _step_tanks(mut self):
        for k in range(len(self.tanks)):
            if self.tanks[k].alive:
                try:
                    self.tanks[k].step(self.scene, Real(self.dt), self.gravity)
                except e:
                    self.error = String(e)

    def _step_water(mut self) raises WorldError:
        var left = Real(self.dt)
        var substeps = 0
        while left > 0 and substeps < 64:
            var h = min(left, self.water.max_dt())
            self.water.step(h)
            self.diffuse.update(self.water, h)
            left -= h
            substeps += 1

    def add_fracture_box(
        mut self, pos: Vec3, half: Vec3, pieces: Int, seed: Int, stress: Real, density: Real
    ) raises WorldError -> Int64:
        """A box of Voronoi fragments welded along their shared faces (17.90).
        Each weld breaks at `stress` (Pa) times its seam area and reports a
        fracture event. Returns the handle of the first fragment; the others
        are handles `fragment_handle(1..)`. At most one fractured object per
        world; the world cannot be saved or loaded while it exists."""
        if self.fracture_on:
            raise Error("add_fracture_box: this world already has a fractured object")
        if pieces < 1 or pieces > 4096:
            raise Error("add_fracture_box: pieces must be in [1, 4096]")
        if not (half[0] > 0 and half[1] > 0 and half[2] > 0) or not (stress > 0) or not (density > 0):
            raise Error("add_fracture_box: half extents, stress and density must be > 0")
        var first = _build_fracture(self.scene, self.fracture, pos, half, pieces, seed, stress, density)
        self.frac_params = List[Float64]()
        for v in [Float64(pos[0]), Float64(pos[1]), Float64(pos[2]), Float64(half[0]), Float64(half[1]), Float64(half[2]),
                  Float64(stress), Float64(density), Float64(pieces), Float64(seed)]:
            self.frac_params.append(v)
        self.fracture_on = True
        return pack_body(self.fracture.bid[first])

    def fragment_handle(self, i: Int) -> Int64:
        return self._frag_handle(i)

    def set_material(mut self, h: Int64, m: UInt32) raises WorldError:
        """Host material id of a body (17.90; 0 = none), reported on its contact events."""
        var id = self._id(h)
        var i = id.index()
        while len(self.material) <= i:
            self.material.append(0)
            self.material_gen.append(0)
        self.material[i] = m
        self.material_gen[i] = id.gen

    def get_material(self, h: Int64) raises WorldError -> UInt32:
        var id = self._id(h)
        return self._material_of(id.index()) if self._material_gen_ok(id) else UInt32(0)

    def _material_gen_ok(self, id: BodyId) -> Bool:
        var i = id.index()
        return i < len(self.material) and self.material_gen[i] == id.gen

    def _material_of(self, slot: Int) -> UInt32:
        """Material of the live body in `slot` (0 if none was set)."""
        if slot < len(self.material) and self.material_gen[slot] == self.scene.bset.id_of(slot).gen:
            return self.material[slot]
        return 0

    def set_user(mut self, h: Int64, u: UInt64) raises WorldError:
        """Attach a host value (node id, pointer) to a body; 0 clears."""
        var id = self._id(h)
        var i = id.index()
        while len(self.user) <= i:
            self.user.append(0)
            self.user_gen.append(0)
        self.user[i] = u
        self.user_gen[i] = id.gen

    def get_user(self, h: Int64) raises WorldError -> UInt64:
        var id = self._id(h)
        var i = id.index()
        if i < len(self.user) and self.user_gen[i] == id.gen:
            return self.user[i]
        return 0

    def find_user(self, u: UInt64) -> Int64:
        """Handle of the live body carrying host value `u` (the lowest slot
        if several do), or -1."""
        if u == 0:
            return -1
        for i in range(len(self.user)):
            if self.user[i] != u or self.scene.bset.is_removed(i):
                continue
            var id = self.scene.bset.id_of(i)
            if id.gen == self.user_gen[i]:
                return pack_body(id)
        return -1

    def set_velocity(mut self, h: Int64, v: Vec3, w: Vec3) raises WorldError:
        if not _finite3(v) or not _finite3(w):
            raise Error("set_velocity: velocities must be finite")
        var id = self._id(h)
        self.scene.set_velocity(id, v, w)
        self.scene.wake(id)

    def apply_impulse(mut self, h: Int64, j: Vec3) raises WorldError:
        """Linear impulse through the centre of mass (kg m/s); wakes the island."""
        if not _finite3(j):
            raise Error("apply_impulse: impulse must be finite")
        var id = self._id(h)
        var i = id.index()
        if not self.scene.bset.is_dynamic(i):
            raise Error("apply_impulse: body is not dynamic")
        self.scene.apply_impulse(id, j, self.scene.pose(id).pos)

    def teleport(mut self, h: Int64, pos: Vec3, rot: Quat) raises WorldError:
        if not _finite3(pos) or not (isfinite(rot.x) and isfinite(rot.y) and isfinite(rot.z) and isfinite(rot.w)):
            raise Error("teleport: pose must be finite")
        var n2 = rot.x * rot.x + rot.y * rot.y + rot.z * rot.z + rot.w * rot.w
        if n2 < 1e-12:
            raise Error("teleport: quaternion must be non-zero")
        var id = self._id(h)
        var to = Pose6(pos, teleport_rotation(rot))
        self.scene._check_place(id.index(), to, "teleport")
        if self.scene._moves(id.index(), to):
            self._hold_asset(id.index())
        self.scene.teleport(id, to)
        self._teleported(id)

    def teleport_many(mut self, hs: List[Int64], pos: List[Vec3], rot: List[Quat]) raises WorldError:
        """`teleport` for many bodies at once (ROADMAP 17.78): every input
        is validated first, then one `ContactScene6.teleport_many`. Bodies
        that follow a parent end where the list puts them, in its order."""
        var ids = List[BodyId]()
        var poses = List[Pose6]()
        for k in range(len(hs)):
            var r = rot[k]
            if not _finite3(pos[k]) or not (isfinite(r.x) and isfinite(r.y) and isfinite(r.z) and isfinite(r.w)):
                raise Error("teleport_many: pose must be finite")
            var n2 = r.x * r.x + r.y * r.y + r.z * r.z + r.w * r.w
            if n2 < 1e-12:
                raise Error("teleport_many: quaternion must be non-zero")
            ids.append(self._id(hs[k]))
            poses.append(Pose6(pos[k], teleport_rotation(r)))
        for k in range(len(ids)):
            self.scene._check_place(ids[k].index(), poses[k], "teleport_many")
        for k in range(len(ids)):
            if self.scene._moves(ids[k].index(), poses[k]):
                self._hold_asset(ids[k].index())
        self.scene.teleport_many(ids, poses)
        if not self.ents.on or self.ents.ecs.rels.is_empty():
            return
        for k in range(len(ids)):
            var e = self.ents.entity_of(ids[k])
            if e.id >= 0 and e.id in self.ents.ecs.rels.touch:
                self.scene.teleport(ids[k], poses[k].copy())  # an earlier one may have carried it along
                self._teleported(ids[k])

    def state(self, h: Int64) raises WorldError -> BodyState:
        var i = self._id(h).index()
        ref b = self.scene.bset.bodies[i]
        return BodyState(b.position(), b.rotation(), b.linear_velocity(), b.omega_world())

    def is_sleeping(self, h: Int64) raises WorldError -> Bool:
        return self.scene.is_sleeping(self._id(h))

    def bodies(self) -> List[Int64]:
        """Handles of every live body, in slot order."""
        var out = List[Int64]()
        for i in range(len(self.scene.bset.bodies)):
            if not self.scene.bset.is_removed(i):
                out.append(pack_body(self.scene.bset.id_of(i)))
        return out^

    # ------------------------------------------------------------- queries

    def raycast(self, origin: Vec3, dir: Vec3, max_t: Real, mask: UInt32 = 0xFFFFFFFF) raises WorldError -> RayResult:
        if not _finite3(origin) or not _finite3(dir) or not (max_t >= 0):
            raise Error("raycast: origin, direction and max_t must be finite, max_t >= 0")
        var l2 = dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]
        if l2 < 1e-12:
            raise Error("raycast: direction must be non-zero")
        var f = QueryFilter.all()
        f.mask = mask
        var hit = self.scene.ray_cast(origin, dir / l2 ** 0.5, max_t, f)
        if not hit.hit:
            return RayResult(-1, 0, Vec3(0), Vec3(0))
        return RayResult(pack_body(self.scene.bset.id_of(hit.body)), hit.t, hit.point, hit.normal)

    # 17.97: overlap and sweep queries (stateless; the scene's world_query). `mask` filters by collision category.

    def _unit(self, rot: Quat, what: String) raises WorldError -> Quat:
        if rot.x * rot.x + rot.y * rot.y + rot.z * rot.z + rot.w * rot.w < 1e-12:
            raise Error(what + ": quaternion must be non-zero")
        return teleport_rotation(rot)

    def _handles(self, slots: List[Int]) -> List[Int64]:
        var out = List[Int64]()
        for i in slots:
            out.append(pack_body(self.scene.bset.id_of(i)))
        return out^

    def overlap_sphere(self, c: Vec3, r: Real, mask: UInt32 = 0xFFFFFFFF) raises WorldError -> List[Int64]:
        """Bodies whose collider overlaps the sphere, in slot order."""
        if not _finite3(c) or not (r > 0) or not isfinite(r):
            raise Error("overlap_sphere: centre must be finite and radius > 0")
        var f = QueryFilter.all()
        f.mask = mask
        return self._handles(self.scene.overlap_sphere(c, r, f))

    def overlap_box(self, c: Vec3, half: Vec3, rot: Quat, mask: UInt32 = 0xFFFFFFFF) raises WorldError -> List[Int64]:
        """Bodies whose collider overlaps the oriented box, in slot order."""
        if not _finite3(c) or not _finite3(half) or not (half[0] > 0 and half[1] > 0 and half[2] > 0):
            raise Error("overlap_box: centre must be finite and half extents > 0")
        var f = QueryFilter.all()
        f.mask = mask
        return self._handles(self.scene.overlap_shape(QueryShape.box(half), pose3_of(c, self._unit(rot, "overlap_box")), f))

    def _sweep(self, shape: QueryShape, pos: Vec3, rot: Quat, dir: Vec3, max_t: Real, mask: UInt32) raises WorldError -> SweepResult:
        if not _finite3(pos) or not _finite3(dir) or not (max_t >= 0) or not isfinite(max_t):
            raise Error("sweep: start, direction and max_t must be finite, max_t >= 0")
        var l2 = dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]
        if l2 < 1e-12:
            raise Error("sweep: direction must be non-zero")
        var f = QueryFilter.all()
        f.mask = mask
        var hit = self.scene.shape_cast(shape, pose3_of(pos, self._unit(rot, "sweep")), dir / l2 ** 0.5, max_t, f)
        if not hit.hit:
            return SweepResult(-1, 0, Vec3(0), Vec3(0), False)
        return SweepResult(pack_body(self.scene.bset.id_of(hit.body)), hit.t, hit.point, hit.normal, hit.start_solid)

    def sweep_sphere(self, pos: Vec3, r: Real, dir: Vec3, max_t: Real, mask: UInt32 = 0xFFFFFFFF) raises WorldError -> SweepResult:
        if not (r > 0) or not isfinite(r):
            raise Error("sweep_sphere: radius must be > 0")
        return self._sweep(QueryShape.sphere(r), pos, Quat.identity(), dir, max_t, mask)

    def sweep_box(self, pos: Vec3, half: Vec3, rot: Quat, dir: Vec3, max_t: Real, mask: UInt32 = 0xFFFFFFFF) raises WorldError -> SweepResult:
        if not _finite3(half) or not (half[0] > 0 and half[1] > 0 and half[2] > 0):
            raise Error("sweep_box: half extents must be finite and > 0")
        return self._sweep(QueryShape.box(half), pos, rot, dir, max_t, mask)

    # ------------------------------------------------------------ stepping

    def ticks_due(mut self, frame_dt: Float64) raises WorldError -> Int:
        """Accumulate `frame_dt` and return how many fixed ticks to run now;
        also starts a new frame's event list."""
        if not (frame_dt >= 0) or not isfinite(frame_dt):
            raise Error("step: frame_dt must be finite and >= 0")
        self.frame_events.clear()
        self.frame_fracture.clear()
        self.frame_bubbles.clear()
        self.acc += frame_dt
        var n = 0
        while self.acc >= self.dt and n < self.max_steps:
            self.acc -= self.dt
            n += 1
        if self.acc >= self.dt:
            self.acc = 0
            self.scene.counters.incr(GAMELOOP_DEBT_DROPPED)  # the same counter FixedLoop bumps (E22); ld_world_get_counters reads it
        return n

    def touching(self, a: Int64, b: Int64) -> Bool:
        """True when bodies `a` and `b` are in contact after the latest physics tick: the tick reported a BEGAN or STAY
        event for the pair, in either order. Read-only (the world hash does not change). A removed body, a == b or a
        handle that was never valid gives False. The same events `ld_world_subscribe_contacts` delivers (17.12)."""
        if a == b:
            return False
        for e in self.tick_events:
            if e.kind == Int64(EVENT_ENDED):
                continue
            if (e.a == a and e.b == b) or (e.a == b and e.b == a):
                return True
        return False

    def touching_count(self) -> Int:
        """Number of body pairs in contact after the latest physics tick (ENDED events are not counted)."""
        var n = 0
        for e in self.tick_events:
            if e.kind != Int64(EVENT_ENDED):
                n += 1
        return n

    def physics_tick(mut self):
        """One fixed tick of the scene; collects its contact events."""
        if self.ents.on:
            self._sync_entities()
        if len(self.characters) > 0:
            self._step_characters()  # before what they carry
        if self.ents.on:
            try:
                self._follow()
            except e:
                self.error = String(e)
        if len(self.tanks) > 0:
            self._step_tanks()
        self.scene.step(Real(self.dt), self.gravity, self.cfg)
        if len(self.characters) > 0:
            self._settle_characters()
        if len(self.ropes) + len(self.cloths) > 0:
            self._step_ropes_and_cloths()
        if self.ents.on:
            try:
                self._settle()
            except e:
                self.error = String(e)
        self.tick_events.clear()
        for e in self.scene.events:
            var ev = TickEvent(
                Int64(self.tick),
                pack_body(self.scene.bset.id_of(e.a)),
                pack_body(self.scene.bset.id_of(e.b)),
                Int64(e.kind.code()),
                Int64(e.feat),
                Float32(e.impulse),
                Float32(e.force),
                Float32(e.approach),
                Float32(e.peak),
                e.point,
                e.normal,
                e.tvel,
                self._material_of(e.a),
                self._material_of(e.b),
            )
            self.tick_events.append(ev)
            self.frame_events.append(ev)
        if self.fracture_on:
            _ = self.fracture.poll(self.scene)
            for k in range(len(self.fracture.events)):
                var fe = self.fracture.events[k].row()
                self.frame_fracture.append(
                    FractureRec(
                        Int64(self.tick),
                        Int64(fe[0]),
                        Int64(fe[1]),
                        self._frag_handle(fe[2]),
                        self._frag_handle(fe[3]),
                    )
                )
        if self.water_on:
            try:
                self._step_water()
            except e:
                self.error = String(e)
            var nb = len(self.diffuse.bubble_ev) // 4
            for k in range(nb):
                self.frame_bubbles.append(
                    BubbleRec(
                        Int64(self.tick),
                        Float32(self.diffuse.bubble_ev[4 * k]),
                        Float32(self.diffuse.bubble_ev[4 * k + 1]),
                        Float32(self.diffuse.bubble_ev[4 * k + 2]),
                        Float32(self.diffuse.bubble_ev[4 * k + 3]),
                    )
                )
            self.diffuse.clear_bubble_events()
        if self.capturing:
            self.capture.record(self.scene)
        self.tick += 1

    def capture_begin(mut self, key_every: Int) raises WorldError:
        """Start a new capture (17.80); the previous one is discarded."""
        self.capture = Capture(key_every)
        self.capturing = True

    def capture_end(mut self):
        """Stop recording; the capture stays readable until the next begin."""
        self.capturing = False

    # ------------------------------------------------------------ origin (17.97)

    def shift_origin(mut self, d: Vec3) raises WorldError:
        """Move the origin by `d`: every place becomes `p - d` and nothing else changes. Exact where the places and `d` are
        multiples of a common power of two (`ContactScene6.shift_origin`), so take `d` from a grid
        (`gameplay.large_world.RebasedF32`). Raises, with nothing changed, for a `d` that is not finite and while the
        world has a 2-D water tank (`add_water`), whose cells are where they are."""
        if not _finite3(d):
            raise Error("shift_origin: the shift must be finite")
        if self.water_on:
            raise Error("shift_origin: the world has a 2-D water tank")
        var by = Vec3(d[0], d[1], d[2], 0)
        self.scene.shift_origin(by)
        for i in range(len(self.scene.bset.bodies)):
            if self.scene.colliders.shape[i] == ShapeKind.heightfield and not self.scene.bset.is_removed(i) and self.asset_of(i) == 0 and self._stays(i):
                # made from coordinates (`add_heightfield`), its body is at the scene's origin and stays there until the
                # field is moved or has a parent: contacts are
                # measured from the body, and after 1.6e7 m of shifts a box on such a field did not come to rest
                self.scene.bset.bodies[i].set_pose(Pose6(self.scene.bset.bodies[i].position() + by, self.scene.bset.bodies[i].rotation()))
        for k in range(len(self.ropes)):
            self.ropes[k].shift(by)
        for k in range(len(self.cloths)):
            self.cloths[k].shift(by)
        for k in range(len(self.tanks)):
            self.tanks[k].shift(by)
        for k in range(len(self.characters)):
            self.characters[k].shift(by)
        self.ents.shift(by, self.scene.bset)
        self.origin = WorldPos.from_local(by, self.origin)

    def _stays(self, i: Int) -> Bool:
        """Body `i` was never moved and has no parent."""
        if self.scene._kin_index(i) >= 0:
            return False
        var e = self.ents.entity_of(self.scene.bset.id_of(i)) if self.ents.on else Entity(-1, -1)
        return e.id < 0 or not self.ents.ecs.has[BodyLocal](e)

    def world_position(self, h: Int64) raises WorldError -> WorldPos:
        """Where the body is in the world."""
        return WorldPos.from_local(self.scene.bset.bodies[self._id(h).index()].position(), self.origin)

    def local_of(self, p: WorldPos) -> Vec3:
        """A place in the world as the scene has it."""
        return p.to_local(self.origin)

    # -------------------------------------------------------- save / load

    def save(self) -> List[UInt8]:
        var out = List[UInt8]()
        _put(out, UInt64(_SAVE_MAGIC))
        _put(out, UInt64(self.tick))
        _put(out, UInt64(self.acc.to_bits()))
        var body = scene_to_bytes(self.scene)
        _put(out, UInt64(len(body)))
        out.extend(body^)
        # 17.78: host user data, only when some is set (so a world without
        # it saves -- and hashes -- exactly as before)
        var live = List[Int]()
        for i in range(len(self.user)):
            if self.user[i] != 0 and not self.scene.bset.is_removed(i) and self.scene.bset.id_of(i).gen == self.user_gen[i]:
                live.append(i)
        if len(live) > 0:
            _put(out, UInt64(_USER_MAGIC))
            _put(out, UInt64(len(live)))
            for i in live:
                _put(out, UInt64(i))
                _put(out, UInt64(self.user_gen[i]))
                _put(out, self.user[i])
        # 17.97: which asset each body was made from, only when some was
        live.clear()
        for i in range(len(self.asset)):
            if self.asset[i] != 0 and not self.scene.bset.is_removed(i) and self.asset_of(i) != 0:
                live.append(i)
        if len(live) > 0:
            _put(out, UInt64(_ASSET_MAGIC))
            _put(out, UInt64(len(live)))
            for i in live:
                _put(out, UInt64(i))
                _put(out, self.asset[i])
        # 17.97: entities, unless one per body in slot order is all there is
        if not self.ents.is_plain(self.scene.bset):
            var words = self.ents.to_words(self.scene.bset)
            _put(out, UInt64(_ENT_MAGIC))
            _put(out, UInt64(len(words)))
            for w in words:
                _put(out, w)
        if len(self.ropes) > 0:
            var w = BinWriter()
            for r in self.ropes:
                r.write(w)
            _put(out, UInt64(_ROPE_MAGIC))
            _put(out, UInt64(len(self.ropes)))
            _put(out, UInt64(len(w.b)))
            out.extend(w.b.copy())
        if len(self.cloths) > 0:
            var w = BinWriter()
            for c in self.cloths:
                c.write(w)
            _put(out, UInt64(_CLOTH_MAGIC))
            _put(out, UInt64(len(self.cloths)))
            _put(out, UInt64(len(w.b)))
            out.extend(w.b.copy())
        if len(self.characters) > 0:
            var w = BinWriter()
            var there = 0
            for c in self.characters:
                if self.scene.bset.is_valid(c.id):
                    c.write(self.scene, w)
                    there += 1
            if there > 0:
                _put(out, UInt64(_CHAR_MAGIC))
                _put(out, UInt64(there))
                _put(out, UInt64(len(w.b)))
                out.extend(w.b.copy())
        if self.origin.x != 0 or self.origin.y != 0 or self.origin.z != 0:
            _put(out, UInt64(_ORIGIN_MAGIC))
            for c in [self.origin.x, self.origin.y, self.origin.z]:
                _put(out, UInt64(c.to_bits()))
        if not self.stream.is_empty():
            var w = BinWriter()
            self.stream.write(w)
            _put(out, UInt64(_STREAM_MAGIC))
            _put(out, UInt64(len(w.b)))
            out.extend(w.b.copy())
        if len(self.tanks) > 0:
            var w = BinWriter()
            for t in self.tanks:
                t.write(w)
            _put(out, UInt64(_TANK_MAGIC))
            _put(out, UInt64(len(self.tanks)))
            _put(out, UInt64(len(w.b)))
            out.extend(w.b.copy())
        # 17.95: a 2-D water tank is not carried; the marker makes `load` refuse the blob instead of dropping the water
        if self.water_on:
            _put(out, UInt64(_WATER_MAGIC))
        # 17.93: the fractured object, when there is one: what rebuilds it (add_fracture_box's arguments) and what has
        # changed since (which welds are live, how many each fragment still has), plus the body and joint indices that tie
        # it to the scene above. A world without one saves -- and hashes -- exactly as before.
        if self.fracture_on:
            ref f = self.fracture
            _put(out, UInt64(_FRAC_MAGIC))
            for v in self.frac_params:
                _put(out, UInt64(v.to_bits()))
            _put(out, UInt64(f.fragments()))
            _put(out, UInt64(len(f.bond_live)))
            for i in range(f.fragments()):
                _put(out, UInt64(f.body[i]))
                _put(out, UInt64(f.bid[i].slot))
                _put(out, UInt64(f.bid[i].gen))
                _put(out, UInt64(f.nbond[i] + 1))  # nbond can be set to 1 by the budget; +1 keeps it unsigned
                _put(out, UInt64(1 if f.alive[i] else 0))
            for b in range(len(f.bond_live)):
                _put(out, UInt64(f.bond_body_a[b] + 1))
                _put(out, UInt64(f.bond_body_b[b] + 1))
                _put(out, UInt64(f.bond_joint[b]))
                _put(out, UInt64(1 if f.bond_live[b] else 0))
        return out^

    def load(mut self, data: List[UInt8]) raises WorldError:
        """Replace the simulation state with a `save` blob. Settings (dt,
        gravity, solver, systems) are the host's and stay as they are."""
        if self.water_on:
            raise Error("load: refused while the world has a 2-D water tank")
        var pos = 0
        if _get(data, pos) != UInt64(_SAVE_MAGIC):
            raise Error("load: not a ludens world blob")
        var tick = Int(_get(data, pos))
        var acc_bits = _get(data, pos)
        var acc = Pointer(to=acc_bits).unsafe_bitcast[Float64]()[]
        var n = Int(_get(data, pos))
        if n < 0 or pos + n > len(data):
            raise Error("load: blob length mismatch")
        var body = List[UInt8](capacity=n)
        for i in range(n):
            body.append(data[pos + i])
        pos += n
        var user_rows = List[Tuple[Int, UInt32, UInt64]]()
        var frac_at = -1
        # trailers, each optional, in the order save writes them: user data, assets, entities, ropes, cloths,
        # characters, origin, unloaded parts, 3-D water, 2-D water marker, fracture
        var stage = 0
        var assets = List[Tuple[Int, UInt64]]()
        var ent_words = List[UInt64]()
        var nropes = 0
        var rope_bytes = List[UInt8]()
        var ncloths = 0
        var cloth_bytes = List[UInt8]()
        var nchars = 0
        var origin = WorldPos(0, 0, 0)
        var stream_bytes = List[UInt8]()
        var char_bytes = List[UInt8]()
        var ntanks = 0
        var tank_bytes = List[UInt8]()
        while pos < len(data) and frac_at < 0:
            var magic = _get(data, pos)
            if magic == UInt64(_USER_MAGIC) and stage < 1:
                stage = 1
                var m = Int(_get(data, pos))
                if m < 0 or pos + 24 * m > len(data):
                    raise Error("load: user-data length mismatch")
                for _ in range(m):
                    var i = Int(_get(data, pos))
                    var g = UInt32(_get(data, pos))
                    var u = _get(data, pos)
                    user_rows.append((i, g, u))
            elif magic == UInt64(_ASSET_MAGIC) and stage < 2:
                stage = 2
                var m = _get(data, pos)
                if m == 0 or m > UInt64((len(data) - pos) // 16):
                    raise Error("load: asset part length mismatch")
                for _ in range(Int(m)):
                    var i = _get(data, pos)
                    var a = _get(data, pos)
                    if a == 0 or i > UInt64(1 << 31) or (len(assets) > 0 and Int(i) <= assets[len(assets) - 1][0]):
                        raise Error("load: bad asset row")
                    assets.append((Int(i), a))
            elif magic == UInt64(_ENT_MAGIC) and stage < 3:
                stage = 3
                var m = _get(data, pos)
                if m == 0 or m > UInt64((len(data) - pos) // 8):
                    raise Error("load: entity part length mismatch")
                for _ in range(Int(m)):
                    ent_words.append(_get(data, pos))
            elif magic == UInt64(_ROPE_MAGIC) and stage < 4:
                stage = 4
                var m = _get(data, pos)
                var size = _get(data, pos)
                if size > UInt64(len(data) - pos) or m == 0 or m > size // 8:
                    raise Error("load: rope part length mismatch")
                nropes = Int(m)
                rope_bytes.extend(Span(data)[pos : pos + Int(size)])
                pos += Int(size)
            elif magic == UInt64(_CLOTH_MAGIC) and stage < 5:
                stage = 5
                var m = _get(data, pos)
                var size = _get(data, pos)
                if size > UInt64(len(data) - pos) or m == 0 or m > size // 8:
                    raise Error("load: cloth part length mismatch")
                ncloths = Int(m)
                cloth_bytes.extend(Span(data)[pos : pos + Int(size)])
                pos += Int(size)
            elif magic == UInt64(_CHAR_MAGIC) and stage < 6:
                stage = 6
                var m = _get(data, pos)
                var size = _get(data, pos)
                if size > UInt64(len(data) - pos) or m == 0 or m > size // 8:
                    raise Error("load: character part length mismatch")
                nchars = Int(m)
                char_bytes.extend(Span(data)[pos : pos + Int(size)])
                pos += Int(size)
            elif magic == UInt64(_ORIGIN_MAGIC) and stage < 7:
                stage = 7
                var at = List[Float64]()
                for _ in range(3):
                    var bits = _get(data, pos)
                    at.append(Pointer(to=bits).unsafe_bitcast[Float64]()[])
                    if not isfinite(at[len(at) - 1]):
                        raise Error("load: bad origin")
                origin = WorldPos(at[0], at[1], at[2])
            elif magic == UInt64(_STREAM_MAGIC) and stage < 8:
                stage = 8
                var size = _get(data, pos)
                if size > UInt64(len(data) - pos) or size == 0:
                    raise Error("load: length mismatch of the unloaded parts")
                stream_bytes.extend(Span(data)[pos : pos + Int(size)])
                pos += Int(size)
            elif magic == UInt64(_TANK_MAGIC) and stage < 9:
                stage = 9
                var m = _get(data, pos)
                var size = _get(data, pos)
                if size > UInt64(len(data) - pos) or m == 0 or m > size // 8:
                    raise Error("load: water tank part length mismatch")
                ntanks = Int(m)
                tank_bytes.extend(Span(data)[pos : pos + Int(size)])
                pos += Int(size)
            elif magic == UInt64(_WATER_MAGIC):
                raise Error("load: the blob was saved from a world with a 2-D water tank, which save does not carry (ROADMAP 17.95)")
            elif magic == UInt64(_FRAC_MAGIC):
                frac_at = pos - 8
            else:
                raise Error("load: unknown trailer")
        var sc = scene_from_bytes[Self.BP](body^)
        sc.events_on = True
        var user = List[UInt64]()
        var user_gen = List[UInt32]()
        for row in user_rows:
            if row[0] < 0 or row[0] >= len(sc.bset):
                raise Error("load: user data names a body that is not there")
            while len(user) <= row[0]:
                user.append(0)
                user_gen.append(0)
            user[row[0]] = row[2]
            user_gen[row[0]] = row[1]
        for a in assets:
            if a[0] >= len(sc.bset) or sc.bset.is_removed(a[0]):
                raise Error("load: an asset row names a body that is not there")
        var ropes = List[WorldRope](capacity=nropes)
        var rr = BinReader(rope_bytes^)
        for _ in range(nropes):
            ropes.append(WorldRope.read(sc, rr))
        if rr.at != len(rr.d):
            raise Error("load: rope part length mismatch")
        var cloths = List[WorldCloth](capacity=ncloths)
        var cr = BinReader(cloth_bytes^)
        for _ in range(ncloths):
            cloths.append(WorldCloth.read(sc, cr))
        if cr.at != len(cr.d):
            raise Error("load: cloth part length mismatch")
        var tanks = List[WorldTank](capacity=ntanks)
        var tr = BinReader(tank_bytes^)
        for _ in range(ntanks):
            tanks.append(WorldTank.read(sc, tr))
        if tr.at != len(tr.d):
            raise Error("load: water tank part length mismatch")
        var chars = List[WorldCharacter](capacity=nchars)
        var hr = BinReader(char_bytes^)
        for _ in range(nchars):
            var c = WorldCharacter.read(sc, hr)
            if len(chars) > 0 and chars[len(chars) - 1].id.slot >= c.id.slot:
                raise Error("load: characters out of order")
            chars.append(c^)
        if hr.at != len(hr.d):
            raise Error("load: character part length mismatch")
        var stream = StreamState()
        if len(stream_bytes) > 0:
            var sr = BinReader(stream_bytes^)
            stream = StreamState.read(sr, len(sc.joints), nropes, ncloths)
            if sr.at != len(sr.d):
                raise Error("load: length mismatch of the unloaded parts")
        var ents = EntityLayer.from_words(ent_words, sc.bset) if len(ent_words) > 0 else EntityLayer()
        if frac_at >= 0:
            var fp = frac_at + 8
            var params = List[Float64]()
            for _ in range(10):
                var bits = _get(data, fp)
                params.append(Pointer(to=bits).unsafe_bitcast[Float64]()[])
            var nfrag = Int(_get(data, fp))
            var nbonds = Int(_get(data, fp))
            if nfrag < 0 or nbonds < 0 or fp + 40 * nfrag + 32 * nbonds != len(data):
                raise Error("load: fracture trailer length mismatch")
            # rebuild the fragments and welds (shapes, volumes, bond topology) from the same arguments in a scratch
            # scene, then point them at the loaded scene's bodies and joints and restore what changed since
            var scratch = ContactScene6[QuatBody6, Self.BP]()
            var pos3 = Vec3(Real(params[0]), Real(params[1]), Real(params[2]), 0)
            var half3 = Vec3(Real(params[3]), Real(params[4]), Real(params[5]), 0)
            var f = FractureSet(Real(params[7]), 0)
            _ = _build_fracture(scratch, f, pos3, half3, Int(params[8]), Int(params[9]), Real(params[6]), Real(params[7]))
            if f.fragments() != nfrag or len(f.bond_live) != nbonds:
                raise Error("load: the fractured object rebuilt to a different shape")
            for i in range(nfrag):
                f.body[i] = Int(_get(data, fp))
                var slot = Int(_get(data, fp))
                var gen = UInt32(_get(data, fp))
                f.bid[i] = BodyId(slot, gen)
                f.nbond[i] = Int(_get(data, fp)) - 1
                f.alive[i] = _get(data, fp) != 0
            for b in range(nbonds):
                f.bond_body_a[b] = Int(_get(data, fp)) - 1
                f.bond_body_b[b] = Int(_get(data, fp)) - 1
                f.bond_joint[b] = Int(_get(data, fp))
                f.bond_live[b] = _get(data, fp) != 0
            f.events.clear()
            self.fracture = f^
            self.frac_params = params^
            self.fracture_on = True
        else:
            self.fracture = FractureSet(Real(1000), 0)
            self.frac_params = List[Float64]()
            self.fracture_on = False
        self.scene = sc^
        self.ropes = ropes^
        self.cloths = cloths^
        self.tanks = tanks^
        self.characters = chars^
        self.ents = ents^
        self.tick = tick
        self.acc = acc
        self.origin = origin
        self.stream = stream^
        self.user = user^
        self.user_gen = user_gen^
        self.asset.clear()
        self.asset_gen.clear()
        for a in assets:
            self._set_asset(self.scene.bset.id_of(a[0]), a[1])
        self.frame_events.clear()
        self.frame_fracture.clear()
        self.frame_bubbles.clear()
        self.tick_events.clear()
        self.loads += 1

    def hash(self) -> UInt64:
        """FNV-1a of `save()`, plus, while a water tank is on, its particles and diffuse particles (which save does not
        carry). Host settings (`save_excludes`) are not in it."""
        var b = self.save()
        if self.water_on:
            for v in self.water.px:
                _put(b, UInt64(Float64(v).to_bits()))
            for v in self.water.py:
                _put(b, UInt64(Float64(v).to_bits()))
            for v in self.water.pu:
                _put(b, UInt64(Float64(v).to_bits()))
            for v in self.water.pv:
                _put(b, UInt64(Float64(v).to_bits()))
            for v in self.diffuse.x:
                _put(b, UInt64(Float64(v).to_bits()))
            for v in self.diffuse.y:
                _put(b, UInt64(Float64(v).to_bits()))
        return fnv1a(b)


comptime EmbedWorld = EmbedWorldOf[]
"""The world with the default broad phase (`DbvhBroadPhase[3]`, ROADMAP 17.100 item 5)."""


def save_excludes() -> List[String]:
    """World state that save / load and hash do not carry (tests/test_save_coverage.mojo checks this list, ROADMAP 17.95).

    gravity, solver, unit_scale: host settings. `load` keeps the host's (see its docstring), so a host that changes them
    at run time sets them again after a load; two worlds that differ only in them hash the same.
    host_material: host data, kept by the world across an in-place `load` and carried between modules by
    `embed/transfer.mojo` (ROADMAP 17.91), not by `save`.
    A 2-D water tank (`add_water`) is not in the list: `save` marks it and `load` refuses the blob, and `hash` covers its particles."""
    var out: List[String] = ["gravity", "solver", "unit_scale", "host_material"]
    return out^




def _build_fracture[BP: BroadPhase](
    mut sc: ContactScene6[QuatBody6, BP], mut f: FractureSet, pos: Vec3, half: Vec3, pieces: Int, seed: Int, stress: Real,
    density: Real,
) raises WorldError -> Int:
    """add_fracture_box's construction into `f`: Voronoi fragments of the box, welded along shared faces. Returns the
    first fragment's index. Deterministic in its arguments, so load rebuilds the same fragments and welds."""
    var src = Polytope.box(0, 0, 0, Float64(half[0]), Float64(half[1]), Float64(half[2]))
    var seeds = scatter_seeds(src.bounds(), pieces, seed, 0.0, 0.0, 0.0, 0.0)
    var fs = FragmentSet(List[Polytope](), List[Int](), List[Int]())
    voronoi_fracture(src, seeds, 0, 1e-9, fs)
    f = FractureSet(density, 0)
    var first = f.spawn(sc, fs, pos, Quat.identity(), Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0))
    if f.fragments() == 0:
        raise Error("add_fracture_box: no fragments produced")
    _ = f.bond_neighbors(sc, first, stress)
    return first


def _put(mut out: List[UInt8], v: UInt64):
    for k in range(8):
        out.append(UInt8((v >> UInt64(8 * k)) & 0xFF))


def _get(data: List[UInt8], mut pos: Int) raises WorldError -> UInt64:
    if pos + 8 > len(data):
        raise Error("load: blob truncated")
    var v = UInt64(0)
    for k in range(8):
        v |= UInt64(data[pos + k]) << UInt64(8 * k)
    pos += 8
    return v
