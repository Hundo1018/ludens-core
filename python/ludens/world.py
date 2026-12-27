"""Pythonic layer over the C-ABI (ROADMAP 17.21).

Status codes become exceptions; handles become `World`, `Body` and `NavMesh`
objects; Python callables become systems and contact subscribers. Everything
still runs through the same frozen C functions a C host would call, so a
world driven from Python is bit-identical to one driven from C or Mojo.
"""

from collections import namedtuple
import ctypes
import struct
from ctypes import POINTER, byref, c_double, c_float, c_int32, c_int64, c_uint8, c_uint32, c_uint64, c_void_p

from . import _capi as C

Vec = tuple
BodyState = namedtuple("BodyState", "pos rot vel omega")
Hit = namedtuple("Hit", "body t point normal")
ContactEvent = namedtuple("ContactEvent", "tick a b kind feature")
EntityEvent = namedtuple("EntityEvent", "tick target at other kind code value")
StreamEvent = namedtuple("StreamEvent", "parcel loaded entities joints ropes cloths")

PRE = C.LD_PHASE_PRE
ROPE_FREE = C.LD_ROPE_FREE  # what holds an end of a rope, where no body does
ROPE_POINT = C.LD_ROPE_POINT
POST = C.LD_PHASE_POST
BEGAN = C.LD_EVENT_BEGAN
STAY = C.LD_EVENT_STAY
ENDED = C.LD_EVENT_ENDED
SENT = C.LD_EVENT_SENT
STOP = C.LD_EVENT_STOP  # an entity subscriber returns it to keep the event from going further up

DIM_OK = C.LD_DIM_OK
DIM_ALREADY = C.LD_DIM_ALREADY
DIM_REFUSED_OVERLAP = C.LD_DIM_REFUSED_OVERLAP
DIM_REFUSED_OCCUPIED = C.LD_DIM_REFUSED_OCCUPIED
DIM_REFUSED_NATIVE = C.LD_DIM_REFUSED_NATIVE
DIM_REFUSED_INVALID = C.LD_DIM_REFUSED_INVALID


class LudensError(Exception):
    code = 0


class HandleError(LudensError):
    code = C.LD_ERR_HANDLE


class ArgumentError(LudensError, ValueError):
    code = C.LD_ERR_ARG


class StaleBodyError(LudensError):
    code = C.LD_ERR_STALE


class BufferTooSmallError(LudensError):
    code = C.LD_ERR_BUFFER


class FormatError(LudensError, ValueError):
    code = C.LD_ERR_FORMAT


class TransferError(LudensError, ValueError):
    """`World.transfer_load` refused a blob (ABI 0.7). `code` is the specific `LD_ERR_XFER_*` status; the world is
    unchanged. `reason` names the failed check."""

    reasons = {
        C.LD_ERR_XFER_TRUNCATED: "truncated", C.LD_ERR_XFER_MAGIC: "not a transfer blob",
        C.LD_ERR_XFER_VERSION: "format version differs", C.LD_ERR_XFER_SCALAR: "scalar width differs",
        C.LD_ERR_XFER_SETTINGS: "world settings differ", C.LD_ERR_XFER_REGISTRATION: "registered names differ",
        C.LD_ERR_XFER_CORRUPT: "checksum mismatch",
    }

    @property
    def reason(self):
        return self.reasons.get(self.code, "unknown")


class CallbackError(LudensError):
    code = C.LD_ERR_CALLBACK


class StateError(LudensError):
    code = C.LD_ERR_STATE


class ThreadError(LudensError):
    """Called from a thread other than the one bound by `World.bind_thread`."""
    code = C.LD_ERR_THREAD


_BY_CODE = {e.code: e for e in (HandleError, ArgumentError, StaleBodyError, BufferTooSmallError, FormatError, CallbackError, StateError, ThreadError)}
_BY_CODE.update({rc: TransferError for rc in TransferError.reasons})


def abi_version():
    v = C.lib.ld_abi_version()
    return (v >> 16, v & 0xFFFF)


def _bh(b):
    """A Body or a raw handle."""
    return int(b.handle) if isinstance(b, Body) else int(b)


def _quat(r):
    if len(r) != 4:
        raise ArgumentError("rot must be a quaternion x, y, z, w")
    return tuple(map(float, r))


def _f3(v, name):
    try:
        x, y, z = v
        return float(x), float(y), float(z)
    except (TypeError, ValueError):
        raise ArgumentError("%s must be a 3-sequence of numbers, got %r" % (name, v)) from None


_get_state = C.lib.ld_body_get_state
_STATE13 = struct.Struct("13f")


class Entity:
    """An entity of a world (ABI 0.10): a body (`Body.entity`) or a place without one (`World.spawn_entity`): a group, a
    mount point, a level root. A child is placed in its parent's frame and follows it."""

    __slots__ = ("world", "handle")

    def __init__(self, world, handle):
        self.world = world
        self.handle = handle

    def __eq__(self, other):
        return isinstance(other, Entity) and other.world is self.world and other.handle == self.handle

    def __hash__(self):
        return hash(self.handle)

    def __repr__(self):
        return "Entity(id=%d, gen=%d)" % (self.handle & 0xFFFFFFFF, self.handle >> 32)

    def _get(self, fn, ctype):
        out = ctype(0)
        self.world._check(fn(self.world._h, self.handle, byref(out)))
        return out.value

    @property
    def alive(self):
        return self.world._check(C.lib.ld_entity_alive(self.world._h, self.handle)) == 1

    def despawn(self):
        """Remove the entity and everything below it, with their bodies."""
        self.world._check(C.lib.ld_entity_despawn(self.world._h, self.handle))

    @property
    def parent(self):
        """The parent `Entity`, or None. Set it to move the entity: one without a body keeps its local pose, a body its
        world pose."""
        h = self._get(C.lib.ld_entity_get_parent, c_int64)
        return None if h == C.LD_NO_ENTITY else Entity(self.world, h)

    @parent.setter
    def parent(self, other):
        h = C.LD_NO_ENTITY if other is None else other.handle
        self.world._check(C.lib.ld_entity_set_parent(self.world._h, self.handle, h))

    def children(self):
        """In the order they were attached."""
        return self.world._entity_list(C.lib.ld_entity_children, self.handle)

    @property
    def body(self):
        h = self._get(C.lib.ld_entity_get_body, c_int64)
        return None if h < 0 else Body(self.world, h)

    def _pose(self, space):
        out = (c_float * 7)()
        self.world._check(C.lib.ld_entity_get_pose(self.world._h, self.handle, space, out))
        return tuple(out[:3]), tuple(out[3:])

    def pose(self):
        """(position xyz, rotation xyzw) in the world."""
        return self._pose(C.LD_SPACE_WORLD)

    def local_pose(self):
        """(position xyz, rotation xyzw) in the parent's frame."""
        return self._pose(C.LD_SPACE_LOCAL)

    def set_local_pose(self, pos, rot=(0.0, 0.0, 0.0, 1.0)):
        """Place an entity without a body, or a static or kinematic body with a parent, in the parent's frame. Bodies
        get there in the next tick, moving. A dynamic body is placed with `Body.teleport`."""
        self.world._check(C.lib.ld_entity_set_local_pose(self.world._h, self.handle, *_f3(pos, "pos"), *_quat(rot)))

    def teleport(self, pos, rot=(0.0, 0.0, 0.0, 1.0)):
        """Put it at a world pose at once, with the static and kinematic bodies below it."""
        self.world._check(C.lib.ld_entity_teleport(self.world._h, self.handle, *_f3(pos, "pos"), *_quat(rot)))

    @property
    def dim(self):
        """2 or 3."""
        out = c_int32(0)
        self.world._check(C.lib.ld_entity_get_dim(self.world._h, self.handle, byref(out), None))
        return out.value

    @property
    def plane(self):
        """Index of the plane a 2D entity is on, None for a 3D one."""
        out = c_int32(0)
        self.world._check(C.lib.ld_entity_get_dim(self.world._h, self.handle, None, byref(out)))
        return None if out.value < 0 else out.value

    def request_lower(self, plane=-1):
        """Ask for the entity's shadow on a plane (-1: the default one). A `DIM_*` code; refused until the 2D world is
        behind `World`."""
        return self.world._check(C.lib.ld_entity_request_lower(self.world._h, self.handle, int(plane)))

    def request_raise(self):
        """Ask for the entity's 3D shape back. A `DIM_*` code."""
        return self.world._check(C.lib.ld_entity_request_raise(self.world._h, self.handle))

    # -- events, tags, groups

    def subscribe(self, fn, kinds=(BEGAN, ENDED, SENT)):
        """Register `fn(world, EntityEvent)` for events of this entity and of everything below it; returns its id
        (`World.unsubscribe_entity`)."""
        return self.world._subscribe_entity(self.handle, fn, kinds)

    def send(self, code, value=0):
        """Send it an event with two integers of your own. It is delivered in the next tick."""
        self.world._check(C.lib.ld_entity_send_event(self.world._h, self.handle, int(code), int(value)))

    @property
    def tags(self):
        """64 bits whose meaning is yours."""
        return self._get(C.lib.ld_entity_get_tags, c_uint64)

    @tags.setter
    def tags(self, bits):
        if not 0 <= int(bits) < 1 << 64:
            raise ArgumentError("tags: 64 bits")
        self.world._check(C.lib.ld_entity_set_tags(self.world._h, self.handle, int(bits)))

    def join(self, group):
        """Become a member of `group`, an `Entity`. A member keeps its parent, and stays when the group is removed."""
        self.world._check(C.lib.ld_entity_join(self.world._h, self.handle, group.handle))

    def leave(self, group):
        self.world._check(C.lib.ld_entity_leave(self.world._h, self.handle, group.handle))

    def members(self):
        """The members of this group, in the order they joined."""
        return self.world._entity_list(C.lib.ld_entity_members, self.handle)

    def groups(self):
        """The groups it is in, in the order it joined them."""
        return self.world._entity_list(C.lib.ld_entity_groups, self.handle)

    @property
    def persistent(self):
        """Stays, with everything below it, when the level changes (`World.change_level`)."""
        return self.world._check(C.lib.ld_entity_get_persistent(self.world._h, self.handle)) == 1

    @persistent.setter
    def persistent(self, on):
        self.world._check(C.lib.ld_entity_set_persistent(self.world._h, self.handle, int(bool(on))))


class Body:
    """A body handle. Comparable and hashable by handle value."""

    __slots__ = ("world", "handle")

    def __init__(self, world, handle):
        self.world = world
        self.handle = handle

    def __eq__(self, other):
        return isinstance(other, Body) and other.world is self.world and other.handle == self.handle

    def __hash__(self):
        return hash(self.handle)

    def __repr__(self):
        return "Body(slot=%d, gen=%d)" % (self.handle & 0xFFFFFFFF, self.handle >> 32)

    @property
    def alive(self):
        return self.world._check(C.lib.ld_body_alive(self.world._h, self.handle)) == 1

    @property
    def entity(self):
        """The `Entity` this body is (ABI 0.10)."""
        return Entity(self.world, self.world._check(C.lib.ld_body_entity(self.world._h, self.handle)))

    def state(self):
        w = self.world
        out = w._st
        rc = _get_state(w._h, self.handle, out)
        if rc < 0:
            w._check(rc)
        v = _STATE13.unpack_from(out)
        return BodyState((v[0], v[1], v[2]), (v[3], v[4], v[5], v[6]), (v[7], v[8], v[9]), (v[10], v[11], v[12]))

    def set_velocity(self, v, w=(0.0, 0.0, 0.0)):
        self.world._check(C.lib.ld_body_set_velocity(self.world._h, self.handle, *_f3(v, "v"), *_f3(w, "w")))

    def apply_impulse(self, j):
        self.world._check(C.lib.ld_body_apply_impulse(self.world._h, self.handle, *_f3(j, "impulse")))

    def teleport(self, pos, rot=(0.0, 0.0, 0.0, 1.0)):
        self.world._check(C.lib.ld_body_teleport(self.world._h, self.handle, *_f3(pos, "pos"), *_quat(rot)))

    def remove(self):
        self.world._check(C.lib.ld_body_remove(self.world._h, self.handle))

    def set_layer(self, category, mask=0xFFFFFFFF):
        """Collision layer: category bits and the categories it collides with."""
        self.world._check(C.lib.ld_body_set_layer(self.world._h, self.handle, int(category), int(mask)))

    def set_kinematic(self):
        """Moved by its velocity, unaffected by forces (ABI 0.8)."""
        self.world._check(C.lib.ld_body_set_kinematic(self.world._h, self.handle))

    @property
    def user(self):
        """Host value attached to the body (0 = none); saved with the world."""
        out = c_uint64(0)
        self.world._check(C.lib.ld_body_get_user(self.world._h, self.handle, byref(out)))
        return out.value

    @user.setter
    def user(self, value):
        self.world._check(C.lib.ld_body_set_user(self.world._h, self.handle, int(value)))

    @property
    def asset(self):
        """The shape asset the body is made of, 0 for none (ABI 0.11)."""
        out = c_uint64(0)
        self.world._check(C.lib.ld_body_get_asset(self.world._h, self.handle, byref(out)))
        return out.value

    @property
    def material(self):
        """Host material id (0 = none), reported on contact events (ABI 0.6); not saved."""
        out = c_uint32(0)
        self.world._check(C.lib.ld_body_get_material(self.world._h, self.handle, byref(out)))
        return out.value

    @material.setter
    def material(self, value):
        self.world._check(C.lib.ld_body_set_material(self.world._h, self.handle, int(value)))


MOVE_MODES = ("walk", "fall", "swim", "fly", "climb", "drive", "ladder", "slide", "glide")


class Character(Body):
    """The capsule of a character that walks by itself (ABI 0.14): a `Body` with input."""

    __slots__ = ()

    def set_input(self, wish, jump=False):
        """The velocity it is to walk with and whether jump is down, until the next call."""
        w = self.world
        w._check(C.lib.ld_character_set_input(w._h, self.handle, *_f3(wish, "wish"), int(bool(jump))))

    def crouch(self, half_height):
        """Another half height with the feet where they are; False when there is no room to stand up."""
        return self.world._check(C.lib.ld_character_crouch(self.world._h, self.handle, float(half_height))) == 1

    def ride(self, vehicle, seat):
        """Sit at seat, in the vehicle's frame, until `get_off`."""
        self.world._check(C.lib.ld_character_ride(self.world._h, self.handle, _bh(vehicle), *_f3(seat, "seat")))

    def get_off(self, at):
        """Leave the seat for at, in the vehicle's frame."""
        self.world._check(C.lib.ld_character_get_off(self.world._h, self.handle, *_f3(at, "at")))

    def _state(self):
        mode, stands, on = c_int32(), c_int32(), c_int64(-1)
        self.world._check(C.lib.ld_character_get_state(self.world._h, self.handle, byref(mode), byref(stands), byref(on)))
        return mode.value, stands.value == 1, on.value

    @property
    def mode(self):
        """One of `MOVE_MODES`."""
        return MOVE_MODES[self._state()[0]]

    @property
    def on_ground(self):
        return self._state()[1]

    @property
    def ground(self):
        """The body it stands on, or None."""
        b = self._state()[2]
        return None if b < 0 else Body(self.world, b)


class World:
    """One simulation. Use as a context manager or call `close()`.

    Systems are Python callables `fn(world, dt, tick)`; contact subscribers
    are `fn(world, event)`. A Python exception raised inside one stops the
    step and is re-raised from `step` / `step_ticks` (chained to a
    `CallbackError`)."""

    def __init__(self, dt=1.0 / 60.0, gravity=(0.0, -9.8, 0.0)):
        h = c_void_p()
        rc = C.lib.ld_world_create(float(dt), *_f3(gravity, "gravity"), byref(h))
        if rc != C.LD_OK:
            raise ArgumentError("World: dt must be finite and > 0, gravity finite (got dt=%r, gravity=%r)" % (dt, gravity))
        self._h = h
        self._st = (c_float * 13)()  # reused by Body.state (one world = one thread, see ludens.h)
        self._callbacks = {}  # id -> ctypes thunk (kept alive while registered)
        self._subs = {}
        self._entity_subs = {}
        self._pending = None
        self.dt = float(dt)

    # -- lifecycle

    def close(self):
        if self._h is not None:
            self._check(C.lib.ld_world_destroy(self._h))
            self._h = None
            self._callbacks.clear()
            self._subs.clear()
            self._entity_subs.clear()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def __del__(self):
        try:
            if getattr(self, "_h", None) is not None:
                C.lib.ld_world_destroy(self._h)
        except Exception:  # noqa: BLE001 -- __del__ runs during interpreter shutdown; it must not raise
            pass

    # -- errors

    def _message(self):
        if self._h is None:
            return "world is closed"
        buf = ctypes.create_string_buffer(512)
        C.lib.ld_world_last_error(self._h, buf, 512)
        return buf.value.decode("utf-8", "replace")

    def _check(self, rc):
        if rc >= 0:
            return rc
        if self._h is None:
            raise HandleError("world is closed")
        exc = _BY_CODE.get(rc, LudensError)(self._message())
        if isinstance(exc, TransferError):
            exc.code = rc
        if rc == C.LD_ERR_CALLBACK and self._pending is not None:
            cause, self._pending = self._pending, None
            raise cause from exc
        raise exc

    # -- settings

    def set_solver(self, iterations, substeps):
        self._check(C.lib.ld_world_set_solver(self._h, int(iterations), int(substeps)))

    def set_gravity(self, g):
        self._check(C.lib.ld_world_set_gravity(self._h, *_f3(g, "gravity")))

    def set_unit_scale(self, per_meter):
        """Host length units per meter (ABI 0.5): 100 for centimetres. All
        lengths, velocities and gravity are then given in host units."""
        self._check(C.lib.ld_world_set_unit_scale(self._h, float(per_meter)))

    @property
    def tick(self):
        return self._check(C.lib.ld_world_tick(self._h))

    # -- bodies

    def add_box(self, pos, half, mass=1.0, static=False):
        return Body(self, self._check(C.lib.ld_body_add_box(self._h, *_f3(pos, "pos"), *_f3(half, "half"), float(mass), int(bool(static)))))

    def add_sphere(self, pos, radius, mass=1.0, static=False):
        return Body(self, self._check(C.lib.ld_body_add_sphere(self._h, *_f3(pos, "pos"), float(radius), float(mass), int(bool(static)))))

    def add_capsule(self, pos, radius, half_length, mass=1.0, static=False):
        """A capsule whose axis is the body's local y; half_length is half the cylinder part (ABI 0.8)."""
        return Body(self, self._check(C.lib.ld_body_add_capsule(self._h, *_f3(pos, "pos"), float(radius), float(half_length),
                                                                float(mass), int(bool(static)))))

    def set_material_friction(self, material, mu):
        """Friction of surface material `material` (ids 0..65535) for mesh / heightfield triangles (ABI 0.8)."""
        self._check(C.lib.ld_material_set_friction(self._h, int(material), float(mu)))

    def set_material_softness(self, material, hertz, zeta):
        """Contact stiffness of surface material `material` (hertz > 0, zeta >= 0; ABI 0.8)."""
        self._check(C.lib.ld_material_set_softness(self._h, int(material), float(hertz), float(zeta)))

    def add_ball_joint(self, a, b, anchor_a, anchor_b):
        """Anchors (each in its body's frame) held together. Returns the joint index (ABI 0.8)."""
        return self._check(C.lib.ld_joint_add_ball(self._h, _bh(a), _bh(b), *_f3(anchor_a, "anchor_a"), *_f3(anchor_b, "anchor_b")))

    def add_distance_joint(self, a, b, anchor_a, anchor_b, rest):
        return self._check(C.lib.ld_joint_add_distance(self._h, _bh(a), _bh(b), *_f3(anchor_a, "anchor_a"),
                                                       *_f3(anchor_b, "anchor_b"), float(rest)))

    def add_hinge_joint(self, a, b, anchor_a, anchor_b, axis):
        return self._check(C.lib.ld_joint_add_hinge(self._h, _bh(a), _bh(b), *_f3(anchor_a, "anchor_a"),
                                                    *_f3(anchor_b, "anchor_b"), *_f3(axis, "axis")))

    def add_weld_joint(self, a, b, anchor_a, anchor_b):
        return self._check(C.lib.ld_joint_add_weld(self._h, _bh(a), _bh(b), *_f3(anchor_a, "anchor_a"), *_f3(anchor_b, "anchor_b")))

    def remove_joint(self, joint):
        self._check(C.lib.ld_joint_remove(self._h, int(joint)))

    def set_joint_limits(self, joint, lo, hi):
        """Hinge angle kept in [lo, hi] rad (ABI 0.9)."""
        self._check(C.lib.ld_joint_set_limits(self._h, int(joint), float(lo), float(hi)))

    def set_joint_motor(self, joint, mode, target, max_force, hertz=5.0, zeta=1.0):
        """mode 0 off, 1 velocity, 2 position (ABI 0.9)."""
        self._check(C.lib.ld_joint_set_motor(self._h, int(joint), int(mode), float(target), float(max_force), float(hertz), float(zeta)))

    def set_joint_spring(self, joint, hertz, zeta, rest):
        self._check(C.lib.ld_joint_set_spring(self._h, int(joint), float(hertz), float(zeta), float(rest)))

    def set_joint_break(self, joint, force, torque):
        self._check(C.lib.ld_joint_set_break(self._h, int(joint), float(force), float(torque)))

    def spawn_entity(self, pos=(0.0, 0.0, 0.0), rot=(0.0, 0.0, 0.0, 1.0), parent=None, dim=3, plane=None):
        """An `Entity` without a body, placed in the frame of `parent` (an `Entity`) or in the world (ABI 0.10)."""
        ph = C.LD_NO_ENTITY if parent is None else parent.handle
        h = C.lib.ld_entity_spawn(self._h, ph, *_f3(pos, "pos"), *_quat(rot), int(dim), -1 if plane is None else int(plane))
        return Entity(self, self._check(h))

    def entities(self):
        """Every entity, bodies included, in id order (ABI 0.10)."""
        n = self._check(C.lib.ld_world_entity_count(self._h))
        out = (c_int64 * max(n, 1))()
        n = self._check(C.lib.ld_world_get_entities(self._h, out, n))
        return [Entity(self, out[i]) for i in range(n)]

    def add_hull(self, pos, verts, mass=1.0, static=False):
        """A convex body from the hull of verts (around pos); its origin is the hull's centre of mass (ABI 0.9)."""
        flat = [float(c) for v in verts for c in _f3(v, "vertex")]
        arr = (c_float * len(flat))(*flat)
        return Body(self, self._check(C.lib.ld_body_add_hull(self._h, *_f3(pos, "pos"), arr, len(flat) // 3, float(mass), int(bool(static)))))

    def add_trimesh(self, pos, verts, tris):
        """A static triangle mesh: verts around pos, tris three indices per triangle (ABI 0.9)."""
        flat = [float(c) for v in verts for c in _f3(v, "vertex")]
        va = (c_float * len(flat))(*flat)
        ta = (c_int32 * len(tris))(*[int(i) for i in tris])
        return Body(self, self._check(C.lib.ld_body_add_trimesh(self._h, *_f3(pos, "pos"), va, len(flat) // 3, ta, len(tris))))

    def add_heightfield(self, heights, nx, nz, cell, origin=(0.0, 0.0)):
        """A static heightfield, heights row-major by z (ABI 0.9)."""
        ha = (c_float * len(heights))(*[float(h) for h in heights])
        return Body(self, self._check(C.lib.ld_body_add_heightfield(self._h, ha, int(nx), int(nz), float(cell), float(origin[0]), float(origin[1]))))

    def define_hull(self, asset, verts):
        """Say what shape asset id `asset` (1 to 2^64 - 1) is: the hull of verts. A scene names assets by id (ABI 0.11)."""
        flat = [float(c) for v in verts for c in _f3(v, "vertex")]
        self._check(C.lib.ld_asset_define_hull(self._h, int(asset), (c_float * len(flat))(*flat), len(flat) // 3))

    def define_trimesh(self, asset, verts, tris):
        """`define_hull` for a triangle mesh, as for `add_trimesh` (ABI 0.11)."""
        flat = [float(c) for v in verts for c in _f3(v, "vertex")]
        ta = (c_int32 * len(tris))(*[int(i) for i in tris])
        self._check(C.lib.ld_asset_define_trimesh(self._h, int(asset), (c_float * len(flat))(*flat), len(flat) // 3, ta, len(tris)))

    def define_heightfield(self, asset, heights, nx, nz, cell, origin=(0.0, 0.0)):
        """`define_hull` for a heightfield, as for `add_heightfield` (ABI 0.11)."""
        if len(heights) != int(nx) * int(nz):
            raise ArgumentError("define_heightfield: need nx * nz heights")
        ha = (c_float * len(heights))(*[float(h) for h in heights])
        self._check(C.lib.ld_asset_define_heightfield(self._h, int(asset), ha, int(nx), int(nz), float(cell), float(origin[0]), float(origin[1])))

    def add_asset(self, asset, pos, rot=(0.0, 0.0, 0.0, 1.0), mass=1.0, static=False):
        """A body made of a defined asset, whose frame goes to pos, rot. A mesh or heightfield must be static (ABI 0.11)."""
        return Body(self, self._check(C.lib.ld_body_add_asset(self._h, int(asset), *_f3(pos, "pos"), *_quat(rot), float(mass), int(bool(static)))))

    def add_rope(self, a, b, length, segments, mass, radius=0.0, compliance=0.0, break_tension=0.0):
        """A rope between two ends, each (body, point in its frame), (ROPE_POINT, world point) or (ROPE_FREE, where it
        starts). Returns its number (ABI 0.12). Between two bodies it keeps the points at most length apart. A dynamic body
        cannot hang from a world point, only from another body. break_tension in N, 0 = never parts."""
        ends = []
        for hold, at in (a, b):
            body = isinstance(hold, Body)
            ends += [C.LD_ROPE_BODY if body else int(hold), _bh(hold) if body else 0, *_f3(at, "at")]
        return self._check(C.lib.ld_rope_add(self._h, *ends, float(length), int(segments), float(mass), float(radius), float(compliance), float(break_tension)))

    def remove_rope(self, rope):
        self._check(C.lib.ld_rope_remove(self._h, int(rope)))

    def cut_rope(self, rope, segment):
        """Part a rope in one of its segments, 0 at end a. It stops carrying."""
        self._check(C.lib.ld_rope_cut(self._h, int(rope), int(segment)))

    def rope_is_cut(self, rope):
        return self._check(C.lib.ld_rope_is_cut(self._h, int(rope))) != 0

    def rope_points(self, rope):
        """Where the rope is: segments + 1 points."""
        n = self._check(C.lib.ld_rope_get_points(self._h, int(rope), None, 0))
        out = (c_float * (3 * n))()
        self._check(C.lib.ld_rope_get_points(self._h, int(rope), out, n))
        return [(out[3 * i], out[3 * i + 1], out[3 * i + 2]) for i in range(n)]

    def kept_rope(self, old):
        """`kept` for the number of a rope."""
        to = C.lib.ld_world_kept_rope(self._h, int(old))
        return None if to == C.LD_ERR_STALE else self._check(to)

    @property
    def rope_count(self):
        return self._check(C.lib.ld_world_rope_count(self._h))

    def _cloth_pins(self, pins):
        held = [(p, None) if isinstance(p, int) else p for p in pins]
        n = len(held)
        return (c_int32 * n)(*[int(v) for v, _ in held]), (c_int64 * n)(*[-1 if b is None else _bh(b) for _, b in held]), n

    def _cloth_spec(self, density, thickness, friction, stretch, bend, max_stretch, break_force, self_radius, drag, wind, pushes):
        n = [density, thickness, friction, stretch, bend, max_stretch, break_force, self_radius, drag, *_f3(wind, "wind")]
        return byref(C.ClothSpecC(*[float(v) for v in n], int(bool(pushes))))

    def add_cloth(
        self, verts, tris, pins=(), *, density, thickness=0.01, friction=0.3, stretch=0.0, bend=1e-3, max_stretch=0.0, break_force=0.0,
        self_radius=0.0, drag=0.0, wind=(0.0, 0.0, 0.0), pushes=False,
    ):
        """A cloth with vertices at verts in the world and a flat list of indices, three per triangle; returns its number
        (ABI 0.13). A pin is (vertex, body), or a vertex the world holds. density in kg / m^2; stretch and bend are
        compliances; max_stretch caps an edge at that times its length; break_force (N) tears it, 0 = never; self_radius
        > 0 keeps it from going through itself; pushes: it moves dynamic bodies. A scene holds only cloths of an asset."""
        flat = [float(c) for v in verts for c in _f3(v, "vertex")]
        ta = (c_int32 * len(tris))(*[int(i) for i in tris])
        spec = self._cloth_spec(density, thickness, friction, stretch, bend, max_stretch, break_force, self_radius, drag, wind, pushes)
        return self._check(C.lib.ld_cloth_add(self._h, (c_float * len(flat))(*flat), len(flat) // 3, ta, len(tris), *self._cloth_pins(pins), spec))

    def add_cloth_asset(
        self, asset, pos, rot=(0.0, 0.0, 0.0, 1.0), pins=(), *, density, thickness=0.01, friction=0.3, stretch=0.0, bend=1e-3,
        max_stretch=0.0, break_force=0.0, self_radius=0.0, drag=0.0, wind=(0.0, 0.0, 0.0), pushes=False,
    ):
        """`add_cloth` of a mesh from `define_trimesh`, whose frame goes to pos, rot (ABI 0.13)."""
        spec = self._cloth_spec(density, thickness, friction, stretch, bend, max_stretch, break_force, self_radius, drag, wind, pushes)
        pose = (*_f3(pos, "pos"), *[float(c) for c in rot])
        return self._check(C.lib.ld_cloth_add_asset(self._h, int(asset), *pose, *self._cloth_pins(pins), spec))

    def remove_cloth(self, cloth):
        self._check(C.lib.ld_cloth_remove(self._h, int(cloth)))

    def release_cloth(self, cloth, vertex):
        """Let go of a pinned vertex."""
        self._check(C.lib.ld_cloth_release(self._h, int(cloth), int(vertex)))

    def set_cloth_wind(self, cloth, wind):
        self._check(C.lib.ld_cloth_set_wind(self._h, int(cloth), *_f3(wind, "wind")))

    def cloth_torn(self, cloth):
        """How many of its edges are torn."""
        return self._check(C.lib.ld_cloth_torn_count(self._h, int(cloth)))

    def cloth_points(self, cloth):
        """Where its vertices are, in the order they were given."""
        n = self._check(C.lib.ld_cloth_get_points(self._h, int(cloth), None, 0))
        out = (c_float * (3 * n))()
        self._check(C.lib.ld_cloth_get_points(self._h, int(cloth), out, n))
        return [(out[3 * i], out[3 * i + 1], out[3 * i + 2]) for i in range(n)]

    def kept_cloth(self, old):
        """`kept` for the number of a cloth."""
        to = C.lib.ld_world_kept_cloth(self._h, int(old))
        return None if to == C.LD_ERR_STALE else self._check(to)

    @property
    def cloth_count(self):
        return self._check(C.lib.ld_world_cloth_count(self._h))

    def add_water_tank(self, lo, cells, cell, fills, density=1000.0):
        """A box of cells = (nx, ny, nz) cells of size cell with its lowest corner at lo, holding water that pushes the
        bodies in it and is pushed by them (ABI 0.16). fills: boxes ((x0, y0, z0), (x1, y1, z1)) in cells that are full
        at the start, up to and not with the second corner. The tank holds water only: add static bodies to hold bodies.
        Returns its number."""
        if len(cells) != 3 or any(len(c) != 3 for box in fills for c in box) or any(len(box) != 2 for box in fills):
            raise ValueError("add_water_tank: cells is (nx, ny, nz) and a fill is two corners of three")
        flat = [int(v) for box in fills for corner in box for v in corner]
        spec = C.WaterTankSpecC(*_f3(lo, "lo"), float(cell), float(density), *[int(n) for n in cells])
        return self._check(C.lib.ld_water_tank_add(self._h, byref(spec), (c_int32 * max(len(flat), 1))(*flat), len(fills)))

    def remove_water_tank(self, tank):
        self._check(C.lib.ld_water_tank_remove(self._h, int(tank)))

    def water_points(self, tank):
        """Positions of the water's particles."""
        n = self._check(C.lib.ld_water_tank_get_points(self._h, int(tank), None, 0))
        out = (c_float * max(3 * n, 1))()
        self._check(C.lib.ld_water_tank_get_points(self._h, int(tank), out, n))
        return [(out[3 * i], out[3 * i + 1], out[3 * i + 2]) for i in range(n)]

    @property
    def water_tank_count(self):
        return self._check(C.lib.ld_world_water_tank_count(self._h))

    def add_character(self, pos, **spec):
        """A `Character` whose capsule has its centre at pos (ABI 0.14). The keywords are the fields of ld_character_spec
        in ludens.h (radius, half_height, jump_speed, max_jumps, ...); one that is not given has its usual value."""
        c = C.CharacterSpecC()
        self._check(C.lib.ld_character_spec_default(byref(c)))
        names = {n: t for n, t in C.CharacterSpecC._fields_}
        for k, v in spec.items():
            if k not in names:
                raise ArgumentError("add_character: no field %r" % k)
            setattr(c, k, float(v) if names[k] is c_float else int(v))
        return Character(self, self._check(C.lib.ld_character_add(self._h, *_f3(pos, "pos"), byref(c))))

    def character(self, body):
        """The `Character` a body is; `ArgumentError` when it is none."""
        out = Character(self, _bh(body))
        _ = out.mode
        return out

    @property
    def character_count(self):
        return self._check(C.lib.ld_world_character_count(self._h))

    # -- places in a large world, and loading by distance (ABI 0.15)

    @property
    def origin(self):
        """Where the scene's origin is in the world (doubles)."""
        out = (c_double * 3)()
        self._check(C.lib.ld_world_get_origin(self._h, out))
        return tuple(out)

    def shift_origin(self, d):
        """Move the scene's origin by d: every position is less by d from then on. Use whole numbers."""
        self._check(C.lib.ld_world_shift_origin(self._h, *_f3(d, "d")))

    def world_position(self, body):
        """Where a body is in the world (doubles)."""
        out = (c_double * 3)()
        self._check(C.lib.ld_body_get_world_position(self._h, _bh(body), out))
        return tuple(out)

    def set_streaming(self, load_radius, unload_radius, budget=0, vertical=False):
        """Let `stream` unload what is far from every observer and load it again (ld_world_set_streaming in ludens.h)."""
        spec = C.StreamSpecC(float(load_radius), float(unload_radius), int(budget), int(bool(vertical)), 0)
        self._check(C.lib.ld_world_set_streaming(self._h, byref(spec)))

    def stop_streaming(self):
        """Load everything."""
        self._check(C.lib.ld_world_set_streaming(self._h, None))

    def stream(self, observers):
        """Unload and load for observers, a list of places in the world. Once per tick. Returns a `StreamEvent` for every
        group that went (with what it had: stale now) or came (with what it has now, in the same order)."""
        flat = [x for o in observers for x in _f3(o, "observer")]
        n = self._check(C.lib.ld_world_stream(self._h, (c_double * max(1, len(flat)))(*flat), len(observers)))
        out = []
        for i in range(n):
            parcel, loaded, lists = c_int64(), c_int32(), []
            self._check(C.lib.ld_stream_event_get(self._h, i, byref(parcel), byref(loaded)))
            for what in range(4):
                k = self._check(C.lib.ld_stream_event_list(self._h, i, what, None, 0))
                buf = (c_int64 * max(1, k))()
                self._check(C.lib.ld_stream_event_list(self._h, i, what, buf, k))
                lists.append(list(buf[:k]))
            out.append(StreamEvent(parcel.value, loaded.value == 1, [Entity(self, h) for h in lists[0]], *lists[1:]))
        return out

    def store_scene(self, rows, at, rot=(0.0, 0.0, 0.0, 1.0)):
        """Add a scene with its frame at `at` in the world without loading it. Returns the number of groups."""
        data, _ = self._scene(rows)
        return self._check(C.lib.ld_world_store_scene(self._h, data, len(data), (c_double * 3)(*_f3(at, "at")), (c_float * 4)(*_quat(rot))))

    @property
    def unloaded_count(self):
        return self._check(C.lib.ld_world_unloaded_count(self._h))

    def _overlap(self, fn, args):
        n = self._check(fn(self._h, *args, None, 0))
        out = (c_int64 * max(n, 1))()
        n = self._check(fn(self._h, *args, out, n))
        return [Body(self, out[i]) for i in range(n)]

    def overlap_sphere(self, center, radius, mask=0xFFFFFFFF):
        """Bodies overlapping the sphere, in slot order (ABI 0.9)."""
        return self._overlap(C.lib.ld_world_overlap_sphere, (*_f3(center, "center"), float(radius), int(mask)))

    def overlap_box(self, center, half, rotation=(0.0, 0.0, 0.0, 1.0), mask=0xFFFFFFFF):
        return self._overlap(C.lib.ld_world_overlap_box, (*_f3(center, "center"), *_f3(half, "half"), *[float(c) for c in rotation], int(mask)))

    def _sweep(self, rc, body, hit):
        if rc == 0:
            return None
        return Body(self, body.value), hit[0], (hit[1], hit[2], hit[3]), (hit[4], hit[5], hit[6]), hit[7] != 0

    def sweep_sphere(self, pos, radius, direction, max_t, mask=0xFFFFFFFF):
        """None, or (body, t, point, normal, start_solid) for the first body the moving sphere touches (ABI 0.9)."""
        body, hit = c_int64(-1), (c_float * 8)()
        rc = self._check(C.lib.ld_world_sweep_sphere(self._h, *_f3(pos, "pos"), float(radius), *_f3(direction, "direction"), float(max_t), int(mask), byref(body), hit))
        return self._sweep(rc, body, hit)

    def sweep_box(self, pos, half, rotation, direction, max_t, mask=0xFFFFFFFF):
        body, hit = c_int64(-1), (c_float * 8)()
        rc = self._check(C.lib.ld_world_sweep_box(self._h, *_f3(pos, "pos"), *_f3(half, "half"), *[float(c) for c in rotation],
                                                  *_f3(direction, "direction"), float(max_t), int(mask), byref(body), hit))
        return self._sweep(rc, body, hit)

    @property
    def joint_count(self):
        """Joint slots ever added, removed ones included (indices never shift)."""
        return self._check(C.lib.ld_world_joint_count(self._h))

    def body(self, handle):
        return Body(self, int(handle))

    def bodies(self):
        """(bodies, poses): live bodies in slot order and their poses as
        7-tuples (position xyz, rotation xyzw), from one C call."""
        n = self._check(C.lib.ld_world_body_count(self._h))
        hs = (c_int64 * max(n, 1))()
        ps = (c_float * (7 * max(n, 1)))()
        n = self._check(C.lib.ld_world_get_bodies(self._h, hs, ps, n))
        return [Body(self, hs[i]) for i in range(n)], [tuple(ps[7 * i : 7 * i + 7]) for i in range(n)]

    def poses_into(self, buf):
        """Fill a caller-owned ctypes float array (7 floats per body); returns the count.
        No per-body Python objects: the cheap path for per-frame rendering sync."""
        cap = len(buf) // 7
        return self._check(C.lib.ld_world_get_bodies(self._h, None, buf, cap))

    def set_poses(self, bodies, poses):
        """Write many poses in one C call: `bodies` a list of Body (or
        handles), `poses` matching 7-tuples (position xyz, rotation xyzw)."""
        n = len(bodies)
        if len(poses) != n:
            raise ValueError("set_poses: bodies and poses differ in length")
        hs = (c_int64 * max(n, 1))(*[int(b.handle) if isinstance(b, Body) else int(b) for b in bodies])
        ps = (c_float * (7 * max(n, 1)))(*[float(x) for p in poses for x in p])
        return self._check(C.lib.ld_world_set_poses(self._h, hs, ps, n))

    def set_poses_from(self, handles, buf, n):
        """Bulk write from caller-owned ctypes arrays (no per-body Python
        objects): handles c_int64[n], buf c_float[7 n]."""
        return self._check(C.lib.ld_world_set_poses(self._h, handles, buf, int(n)))

    def counters(self):
        """{name: value} of the scene's diagnostic counters."""
        n = C.lib.ld_counter_count()
        out = (c_int64 * n)()
        self._check(C.lib.ld_world_get_counters(self._h, out, n))
        names = []
        for i in range(n):
            buf = ctypes.create_string_buffer(64)
            C.lib.ld_counter_name(i, buf, 64)
            names.append(buf.value.decode())
        return dict(zip(names, list(out)))  # noqa: B905 -- both have length n; strict= needs Python 3.10, the wheel supports 3.8

    # -- queries

    def raycast(self, origin, direction, max_t=1e30, mask=None):
        b = c_int64(-1)
        out = (c_float * 7)()
        if mask is None:
            r = self._check(C.lib.ld_world_raycast(self._h, *_f3(origin, "origin"), *_f3(direction, "direction"), float(max_t), byref(b), out))
        else:
            r = self._check(C.lib.ld_world_raycast_mask(self._h, *_f3(origin, "origin"), *_f3(direction, "direction"), float(max_t), int(mask), byref(b), out))
        if r == 0:
            return None
        return Hit(Body(self, b.value), out[0], tuple(out[1:4]), tuple(out[4:7]))

    def find_user(self, value):
        """The live body carrying host value `value`, or None."""
        r = C.lib.ld_world_find_user(self._h, int(value))
        if r == C.LD_ERR_STALE:
            return None
        return Body(self, self._check(r))

    def bind_thread(self, on=True):
        """Bind the world to the calling thread: calls from other threads
        raise ThreadError (ABI 0.4). `on=False` unbinds."""
        self._check(C.lib.ld_world_bind_thread(self._h, 1 if on else 0))

    # -- systems and events

    def add_system(self, fn, phase=PRE):
        """Register `fn(world, dt, tick)`; returns its id."""

        def thunk(_w, dt, tick, _user):
            try:
                rc = fn(self, dt, tick)
                return int(rc or 0)
            except BaseException as e:  # noqa: BLE001 -- re-raised from step
                self._pending = e
                return 1

        cb = C.SYSTEM_FN(thunk)
        sid = self._check(C.lib.ld_world_add_system(self._h, int(phase), cb, None))
        self._callbacks[sid] = cb
        return sid

    def system(self, phase=PRE):
        """Decorator form of `add_system`."""

        def deco(fn):
            fn.system_id = self.add_system(fn, phase)
            return fn

        return deco

    def remove_system(self, sid):
        self._check(C.lib.ld_world_remove_system(self._h, int(sid)))
        self._callbacks.pop(sid, None)

    def subscribe_contacts(self, fn, kinds=(BEGAN, ENDED)):
        """Register `fn(world, ContactEvent)` for the given event kinds; returns its id."""
        mask = 0
        for k in kinds:
            mask |= 1 << int(k)

        def thunk(_w, ev, _user):
            e = ev.contents
            try:
                rc = fn(self, ContactEvent(e.tick, Body(self, e.a), Body(self, e.b), e.kind, e.feature))
                return int(rc or 0)
            except BaseException as ex:  # noqa: BLE001
                self._pending = ex
                return 1

        cb = C.CONTACT_FN(thunk)
        sid = self._check(C.lib.ld_world_subscribe_contacts(self._h, mask, cb, None))
        self._subs[sid] = cb
        return sid

    def unsubscribe(self, sid):
        self._check(C.lib.ld_world_unsubscribe(self._h, int(sid)))
        self._subs.pop(sid, None)

    def subscribe_world(self, fn, kinds=(BEGAN, ENDED, SENT)):
        """Register `fn(world, EntityEvent)` for the events of every entity that no subscriber on the way up stopped
        (ABI 0.10)."""
        return self._subscribe_entity(C.LD_NO_ENTITY, fn, kinds)

    def _subscribe_entity(self, at, fn, kinds):
        mask = 0
        for k in kinds:
            mask |= 1 << int(k)

        def thunk(_w, ev, _user):
            e = ev.contents
            try:
                who = [None if h == C.LD_NO_ENTITY else Entity(self, h) for h in (e.target, e.at, e.other)]
                return int(fn(self, EntityEvent(e.tick, *who, e.kind, e.code, e.value)) or 0)
            except BaseException as ex:  # noqa: BLE001
                self._pending = ex
                return -1

        cb = C.ENTITY_EVENT_FN(thunk)
        sid = self._check(C.lib.ld_world_subscribe_entity(self._h, at, mask, cb, None))
        self._entity_subs[sid] = cb
        return sid

    def unsubscribe_entity(self, sid):
        self._check(C.lib.ld_world_unsubscribe_entity(self._h, int(sid)))
        self._entity_subs.pop(sid, None)

    def entities_tagged(self, all_of):
        """The entities with every bit of `all_of` in their tags, in id order (ABI 0.10)."""
        return self._entity_list(C.lib.ld_world_entities_tagged, int(all_of))

    def export_scene(self):
        """The world as scene rows, a list of (path, text) (ABI 0.10). Raises `StateError` when it holds something a
        scene cannot describe."""
        n = self._check(C.lib.ld_world_scene_size(self._h))
        buf = (c_uint8 * max(n, 1))()
        n = self._check(C.lib.ld_world_export_scene(self._h, buf, n))
        parts = bytes(buf[:n]).decode().split("\0")[:-1]
        return [(parts[i], parts[i + 1]) for i in range(0, len(parts), 2)]

    @staticmethod
    def _scene(rows):
        flat = [str(x) for row in rows for x in row]
        if any("\0" in x for x in flat):
            raise ArgumentError("scene rows must not contain NULs")
        data = "".join(x + "\0" for x in flat).encode()
        count = {k: int(v) for k, v in rows if k in ("entities.count", "bodies.count")}
        return data, (c_int64 * max(1, *count.values()))() if count else (c_int64 * 1)()

    def instantiate(self, rows, parent=None):
        """Add a scene below `parent` (an `Entity`), in its frame. Returns its entities in the scene's order."""
        data, out = self._scene(rows)
        ph = C.LD_NO_ENTITY if parent is None else parent.handle
        n = self._check(C.lib.ld_world_instantiate(self._h, data, len(data), ph, out, len(out)))
        return [Entity(self, out[i]) for i in range(n)]

    def change_level(self, rows):
        """Remove everything that is not persistent and add the scene below a new root. Returns (root, entities).
        Every `Entity`, `Body` and joint from before is stale: `kept` gives the new one."""
        data, out = self._scene(rows)
        root = c_int64(0)
        n = self._check(C.lib.ld_world_change_level(self._h, data, len(data), byref(root), out, len(out)))
        return Entity(self, root.value), [Entity(self, out[i]) for i in range(n)]

    def clear_level(self):
        """Remove everything that is not persistent."""
        self._check(C.lib.ld_world_clear_level(self._h))

    def kept(self, old):
        """What an `Entity`, `Body` or joint index from before the last level change is now, or None if it went."""
        if isinstance(old, Entity):
            fn, h, make = C.lib.ld_world_kept_entity, old.handle, lambda x: Entity(self, x)
        elif isinstance(old, Body):
            fn, h, make = C.lib.ld_world_kept_body, old.handle, lambda x: Body(self, x)
        else:
            fn, h, make = C.lib.ld_world_kept_joint, int(old), int
        to = fn(self._h, h)
        return None if to == C.LD_ERR_STALE else make(self._check(to))

    def _entity_list(self, fn, arg):
        n = self._check(fn(self._h, arg, None, 0))
        out = (c_int64 * max(n, 1))()
        n = self._check(fn(self._h, arg, out, n))
        return [Entity(self, out[i]) for i in range(n)]

    def step(self, frame_dt=None):
        """Advance by frame_dt seconds (default: one dt); returns ticks run."""
        self._pending = None
        return self._check(C.lib.ld_world_step(self._h, float(self.dt if frame_dt is None else frame_dt)))

    def step_ticks(self, n):
        self._pending = None
        return self._check(C.lib.ld_world_step_ticks(self._h, int(n)))

    def events(self):
        """Contact events of the last step call."""
        n = self._check(C.lib.ld_world_event_count(self._h))
        buf = (C.ContactEventC * max(n, 1))()
        n = self._check(C.lib.ld_world_get_events(self._h, buf, n))
        return [ContactEvent(e.tick, Body(self, e.a), Body(self, e.b), e.kind, e.feature) for e in buf[:n]]

    def events_ex(self):
        """Contact events of the last step call with impulse, tangential velocity and
        material ids (ABI 0.6): a list of `_capi.ContactEventExC` records."""
        n = self._check(C.lib.ld_world_event_count(self._h))
        buf = (C.ContactEventExC * max(n, 1))()
        n = self._check(C.lib.ld_world_get_events_ex(self._h, buf, n))
        return list(buf[:n])

    def add_fracture_box(self, pos, half, pieces, seed=0, stress=2.0e4, density=1000.0):
        """A box of `pieces` welded Voronoi fragments (ABI 0.6). Returns the fragment handles.
        A world with a fractured object cannot be saved or loaded."""
        first = c_int64(-1)
        n = self._check(
            C.lib.ld_world_add_fracture_box(
                self._h, pos[0], pos[1], pos[2], half[0], half[1], half[2], int(pieces), int(seed), stress, density, byref(first)
            )
        )
        buf = (c_int64 * max(n, 1))()
        self._check(C.lib.ld_world_get_fragments(self._h, buf, n))
        return list(buf[:n])

    def fracture_events(self):
        """Fracture events of the last step call: `_capi.FractureEventC` records."""
        n = self._check(C.lib.ld_world_fracture_event_count(self._h))
        buf = (C.FractureEventC * max(n, 1))()
        n = self._check(C.lib.ld_world_get_fracture_events(self._h, buf, n))
        return list(buf[:n])

    def add_water(self, nx, ny, cell, fill, seed=1):
        """A 2D FLIP tank (xy plane, walls all round) of nx x ny cells of `cell` metres, filled over
        fill = (x0, y0, x1, y1) (ABI 0.6). Returns the particle count. A world with a tank cannot be
        saved or loaded."""
        return self._check(C.lib.ld_world_add_water(self._h, int(nx), int(ny), cell, *fill, int(seed)))

    def bubble_events(self):
        """Particles that turned into air bubbles in the last step call: `_capi.BubbleEventC` records."""
        n = self._check(C.lib.ld_world_bubble_event_count(self._h))
        buf = (C.BubbleEventC * max(n, 1))()
        n = self._check(C.lib.ld_world_get_bubble_events(self._h, buf, n))
        return list(buf[:n])

    def export_frame(self):
        """The current frame as bytes in the ABI 0.6 frame stream layout (see ludens.h)."""
        n = self._check(C.lib.ld_world_frame_size(self._h))
        buf = (c_uint64 * ((n + 7) // 8))()
        n = self._check(C.lib.ld_world_export_frame(self._h, ctypes.cast(buf, POINTER(c_uint8)), n))
        return bytes(ctypes.string_at(buf, n))

    # -- save / restore

    def capture_begin(self, key_every=60):
        """Record every following tick into a physics capture (ABI 0.3)."""
        self._check(C.lib.ld_world_capture_begin(self._h, int(key_every)))

    def capture_end(self):
        self._check(C.lib.ld_world_capture_end(self._h))

    def capture_bytes(self):
        """The capture's file image (`physics.capture` format)."""
        n = self._check(C.lib.ld_world_capture_size(self._h))
        buf = (c_uint8 * n)()
        self._check(C.lib.ld_world_capture_read(self._h, buf, n))
        return bytes(buf)

    def save(self):
        n = self._check(C.lib.ld_world_save_size(self._h))
        buf = (c_uint8 * n)()
        self._check(C.lib.ld_world_save(self._h, buf, n))
        return bytes(buf)

    def load(self, blob):
        data = (c_uint8 * len(blob)).from_buffer_copy(blob)
        self._check(C.lib.ld_world_load(self._h, data, len(blob)))

    @staticmethod
    def _names(registered):
        names = [str(n) for n in (registered or [])]
        if any("\n" in n or "\0" in n for n in names):
            raise ArgumentError("registered names must not contain newlines or NULs")
        return "\n".join(names).encode()

    def transfer_save(self, registered=()):
        """A blob to hand this world to a new module instance (ABI 0.7). `registered` names what the host has
        registered (systems, subscriptions); the receiving side must pass the same set."""
        names = self._names(registered)
        n = self._check(C.lib.ld_world_transfer_size(self._h, names))
        buf = (c_uint8 * n)()
        self._check(C.lib.ld_world_transfer_save(self._h, names, buf, n))
        return bytes(buf)

    def transfer_load(self, blob, registered=()):
        """Load a `transfer_save` blob. Raises `TransferError` (`.reason`) and leaves the world unchanged if the
        version, scalar width, settings, registered names or checksum do not match."""
        data = (c_uint8 * len(blob)).from_buffer_copy(blob)
        self._check(C.lib.ld_world_transfer_load(self._h, self._names(registered), data, len(blob)))

    def hash(self):
        out = c_uint64()
        self._check(C.lib.ld_world_hash(self._h, byref(out)))
        return out.value


class NavMesh:
    """Navmesh baked from a triangle soup (vertices as xyz triples, triangles as index triples)."""

    def __init__(self, vertices, triangles, cell_size=0.25, cell_height=0.1, agent_height=1.8,
                 agent_radius=0.3, max_climb=0.4, max_slope_deg=45.0, tile_size=32):
        flat_v = [float(c) for v in vertices for c in _f3(v, "vertex")]
        flat_t = [int(i) for t in triangles for i in t]
        vs = (c_float * len(flat_v))(*flat_v)
        ts = (c_int32 * len(flat_t))(*flat_t)
        cfg = (c_float * 7)(cell_size, cell_height, agent_height, agent_radius, max_climb, max_slope_deg, tile_size)
        h = c_void_p()
        rc = C.lib.ld_nav_bake(vs, len(flat_v) // 3, ts, len(flat_t), cfg, byref(h))
        if rc != C.LD_OK:
            raise ArgumentError("NavMesh: bake failed (empty input, index out of range, non-finite vertex or bad config)")
        self._h = h

    def close(self):
        if self._h is not None:
            C.lib.ld_nav_destroy(self._h)
            self._h = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def __del__(self):
        try:
            self.close()
        except Exception:  # noqa: BLE001 -- __del__ runs during interpreter shutdown; it must not raise
            pass

    @property
    def poly_count(self):
        return C.lib.ld_nav_poly_count(self._h)

    def find_path(self, start, goal, max_points=256):
        """Corner points start .. goal, or [] when unreachable."""
        while True:
            out = (c_float * (3 * max_points))()
            n = C.lib.ld_nav_find_path(self._h, *_f3(start, "start"), *_f3(goal, "goal"), out, max_points)
            if n == C.LD_ERR_BUFFER:
                max_points *= 4
                continue
            if n < 0:
                buf = ctypes.create_string_buffer(512)
                C.lib.ld_nav_last_error(self._h, buf, 512)
                raise _BY_CODE.get(n, LudensError)(buf.value.decode())
            return [tuple(out[3 * i : 3 * i + 3]) for i in range(n)]
