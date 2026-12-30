"""ctypes declarations for embed/ludens.h (ABI v0.6).

Every prototype here mirrors one line of embed/abi_v0.txt; the binding test
checks the two lists name the same functions.
"""

import ctypes
import os
from ctypes import (
    CFUNCTYPE,
    POINTER,
    Structure,
    c_char_p,
    c_double,
    c_float,
    c_int32,
    c_int64,
    c_uint8,
    c_uint32,
    c_uint64,
    c_void_p,
)

ABI_MAJOR = 0
ABI_MINOR = 16

LD_OK = 0
LD_ERR_HANDLE = -1
LD_ERR_ARG = -2
LD_ERR_STALE = -3
LD_ERR_BUFFER = -4
LD_ERR_FORMAT = -5
LD_ERR_CALLBACK = -6
LD_ERR_STATE = -7
LD_ERR_THREAD = -8
LD_ERR_XFER_TRUNCATED = -101
LD_ERR_XFER_MAGIC = -102
LD_ERR_XFER_VERSION = -103
LD_ERR_XFER_SCALAR = -104
LD_ERR_XFER_SETTINGS = -105
LD_ERR_XFER_REGISTRATION = -106
LD_ERR_XFER_CORRUPT = -107

LD_PHASE_PRE = 0
LD_PHASE_POST = 1

LD_EVENT_BEGAN = 0
LD_EVENT_STAY = 1
LD_EVENT_ENDED = 2
LD_EVENT_SENT = 3
LD_EVENT_STOP = 1

LD_NO_ENTITY = -1
LD_ROPE_FREE = 0
LD_ROPE_POINT = 1
LD_ROPE_BODY = 2
LD_SPACE_WORLD = 0
LD_SPACE_LOCAL = 1

LD_DIM_OK = 0
LD_DIM_ALREADY = 1
LD_DIM_REFUSED_OVERLAP = 2
LD_DIM_REFUSED_OCCUPIED = 3
LD_DIM_REFUSED_NATIVE = 4
LD_DIM_REFUSED_INVALID = 5


class ContactEventC(Structure):
    _fields_ = [
        ("tick", c_int64),
        ("a", c_int64),
        ("b", c_int64),
        ("kind", c_int64),
        ("feature", c_int64),
    ]


class ContactEventExC(Structure):
    """ld_contact_event_ex (ABI 0.6), 104 bytes."""

    _fields_ = [
        ("tick", c_int64),
        ("a", c_int64),
        ("b", c_int64),
        ("kind", c_int64),
        ("feature", c_int64),
        ("normal_impulse", c_float),
        ("force", c_float),
        ("approach", c_float),
        ("peak", c_float),
        ("point_x", c_float),
        ("point_y", c_float),
        ("point_z", c_float),
        ("normal_x", c_float),
        ("normal_y", c_float),
        ("normal_z", c_float),
        ("tangent_vel_x", c_float),
        ("tangent_vel_y", c_float),
        ("tangent_vel_z", c_float),
        ("material_a", c_uint32),
        ("material_b", c_uint32),
        ("flags", c_uint32),
    ]


class FractureEventC(Structure):
    """ld_fracture_event (ABI 0.6)."""

    _fields_ = [("tick", c_int64), ("kind", c_int64), ("bond", c_int64), ("a", c_int64), ("b", c_int64)]


class ClothSpecC(Structure):
    """ld_cloth_spec (ABI 0.13)."""

    _fields_ = [
        *[(n, c_float) for n in ("density", "thickness", "friction", "stretch", "bend", "max_stretch", "break_force", "self_radius", "drag")],
        *[(n, c_float) for n in ("wind_x", "wind_y", "wind_z")],
        ("pushes", c_int32),
    ]


class CharacterSpecC(Structure):
    """ld_character_spec (ABI 0.14)."""

    _fields_ = [
        *[(n, c_float) for n in (
            "radius", "half_height", "max_slope_cos", "step_height", "skin", "snap_distance", "push_strength", "accel", "decel",
            "friction", "air_control", "jump_speed", "jump_cut", "swim_enter", "swim_exit", "buoyancy", "water_drag", "ext_decay",
            "climb_height", "climb_time", "vault_depth", "slide_angle", "slide_friction", "glide_sink")],
        ("max_slides", c_int32), ("mask", c_uint32),
        *[(n, c_int32) for n in ("move_model", "coyote_ticks", "buffer_ticks", "max_jumps")],
    ]


class StreamSpecC(Structure):
    """ld_stream_spec (ABI 0.15)."""

    _fields_ = [("load_radius", c_double), ("unload_radius", c_double), ("budget", c_int64), ("vertical", c_int32), ("reserved", c_int32)]


class WaterTankSpecC(Structure):
    """ld_water_tank_spec (ABI 0.16)."""

    _fields_ = [*[(n, c_float) for n in ("lo_x", "lo_y", "lo_z", "cell", "density")], *[(n, c_int32) for n in ("nx", "ny", "nz")]]


class BubbleEventC(Structure):
    """ld_bubble_event (ABI 0.6): a water particle that turned into an air bubble."""

    _fields_ = [("tick", c_int64), ("x", c_float), ("y", c_float), ("u", c_float), ("v", c_float), ("reserved", c_int64)]


SYSTEM_FN = CFUNCTYPE(c_int32, c_void_p, c_double, c_int64, c_void_p)
CONTACT_FN = CFUNCTYPE(c_int32, c_void_p, POINTER(ContactEventC), c_void_p)


class EntityEventC(Structure):
    """ld_entity_event (ABI 0.10), 56 bytes."""

    _fields_ = [(n, c_int64) for n in ("tick", "target", "at", "other", "kind", "code", "value")]


ENTITY_EVENT_FN = CFUNCTYPE(c_int32, c_void_p, POINTER(EntityEventC), c_void_p)

_F = c_float
_W = c_void_p  # ld_world* / ld_nav*

PROTOTYPES = {
    "ld_abi_version": (c_uint32, []),
    "ld_world_create": (c_int32, [c_double, _F, _F, _F, POINTER(c_void_p)]),
    "ld_world_destroy": (c_int32, [_W]),
    "ld_world_last_error": (c_int64, [_W, c_char_p, c_int64]),
    "ld_world_set_solver": (c_int32, [_W, c_int32, c_int32]),
    "ld_world_set_gravity": (c_int32, [_W, _F, _F, _F]),
    "ld_world_tick": (c_int64, [_W]),
    "ld_body_add_box": (c_int64, [_W, _F, _F, _F, _F, _F, _F, _F, c_int32]),
    "ld_body_add_sphere": (c_int64, [_W, _F, _F, _F, _F, _F, c_int32]),
    "ld_body_remove": (c_int32, [_W, c_int64]),
    "ld_body_alive": (c_int32, [_W, c_int64]),
    "ld_body_set_velocity": (c_int32, [_W, c_int64, _F, _F, _F, _F, _F, _F]),
    "ld_body_apply_impulse": (c_int32, [_W, c_int64, _F, _F, _F]),
    "ld_body_teleport": (c_int32, [_W, c_int64, _F, _F, _F, _F, _F, _F, _F]),
    "ld_body_get_state": (c_int32, [_W, c_int64, POINTER(c_float)]),
    "ld_world_body_count": (c_int64, [_W]),
    "ld_world_get_bodies": (c_int64, [_W, POINTER(c_int64), POINTER(c_float), c_int64]),
    "ld_world_raycast": (c_int32, [_W, _F, _F, _F, _F, _F, _F, _F, POINTER(c_int64), POINTER(c_float)]),
    "ld_world_add_system": (c_int64, [_W, c_int32, SYSTEM_FN, c_void_p]),
    "ld_world_remove_system": (c_int32, [_W, c_int64]),
    "ld_world_subscribe_contacts": (c_int64, [_W, c_int32, CONTACT_FN, c_void_p]),
    "ld_world_unsubscribe": (c_int32, [_W, c_int64]),
    "ld_world_step": (c_int32, [_W, c_double]),
    "ld_world_step_ticks": (c_int32, [_W, c_int32]),
    "ld_world_event_count": (c_int64, [_W]),
    "ld_world_get_events": (c_int64, [_W, POINTER(ContactEventC), c_int64]),
    "ld_world_save_size": (c_int64, [_W]),
    "ld_world_save": (c_int64, [_W, POINTER(c_uint8), c_int64]),
    "ld_world_load": (c_int32, [_W, POINTER(c_uint8), c_int64]),
    "ld_world_hash": (c_int32, [_W, POINTER(c_uint64)]),
    "ld_world_transfer_size": (c_int64, [_W, c_char_p]),
    "ld_world_transfer_save": (c_int64, [_W, c_char_p, POINTER(c_uint8), c_int64]),
    "ld_world_transfer_load": (c_int32, [_W, c_char_p, POINTER(c_uint8), c_int64]),
    "ld_nav_bake": (c_int32, [POINTER(c_float), c_int64, POINTER(c_int32), c_int64, POINTER(c_float), POINTER(c_void_p)]),
    "ld_nav_destroy": (c_int32, [_W]),
    "ld_nav_poly_count": (c_int64, [_W]),
    "ld_nav_find_path": (c_int64, [_W, _F, _F, _F, _F, _F, _F, POINTER(c_float), c_int64]),
    "ld_nav_last_error": (c_int64, [_W, c_char_p, c_int64]),
    # ABI 0.2 (17.78)
    "ld_world_set_poses": (c_int64, [_W, POINTER(c_int64), POINTER(c_float), c_int64]),
    "ld_counter_count": (c_int64, []),
    "ld_counter_name": (c_int64, [c_int32, c_char_p, c_int64]),
    "ld_world_get_counters": (c_int64, [_W, POINTER(c_int64), c_int64]),
    # 0.3 (17.80): physics capture
    "ld_world_capture_begin": (c_int32, [_W, c_int32]),
    "ld_world_capture_end": (c_int32, [_W]),
    "ld_world_capture_size": (c_int64, [_W]),
    "ld_world_capture_read": (c_int64, [_W, POINTER(c_uint8), c_int64]),
    # 0.4 (17.78): host mapping
    "ld_world_bind_thread": (c_int32, [_W, c_int32]),
    "ld_body_set_layer": (c_int32, [_W, c_int64, c_uint32, c_uint32]),
    # 0.8 (17.97)
    "ld_body_add_capsule": (c_int64, [_W, _F, _F, _F, _F, _F, _F, c_int32]),
    "ld_body_set_kinematic": (c_int32, [_W, c_int64]),
    "ld_material_set_friction": (c_int32, [_W, c_int32, _F]),
    "ld_material_set_softness": (c_int32, [_W, c_int32, _F, _F]),
    "ld_joint_add_ball": (c_int64, [_W, c_int64, c_int64, _F, _F, _F, _F, _F, _F]),
    "ld_joint_add_distance": (c_int64, [_W, c_int64, c_int64, _F, _F, _F, _F, _F, _F, _F]),
    "ld_joint_add_hinge": (c_int64, [_W, c_int64, c_int64, _F, _F, _F, _F, _F, _F, _F, _F, _F]),
    "ld_joint_add_weld": (c_int64, [_W, c_int64, c_int64, _F, _F, _F, _F, _F, _F]),
    "ld_joint_remove": (c_int32, [_W, c_int64]),
    "ld_world_joint_count": (c_int64, [_W]),
    # 0.9 (17.97)
    "ld_world_overlap_sphere": (c_int64, [_W, _F, _F, _F, _F, c_uint32, POINTER(c_int64), c_int64]),
    "ld_world_overlap_box": (c_int64, [_W, _F, _F, _F, _F, _F, _F, _F, _F, _F, _F, c_uint32, POINTER(c_int64), c_int64]),
    "ld_world_sweep_sphere": (c_int32, [_W, _F, _F, _F, _F, _F, _F, _F, _F, c_uint32, POINTER(c_int64), POINTER(_F)]),
    "ld_world_sweep_box": (c_int32, [_W, _F, _F, _F, _F, _F, _F, _F, _F, _F, _F, _F, _F, _F, _F, c_uint32, POINTER(c_int64), POINTER(_F)]),
    "ld_body_add_hull": (c_int64, [_W, _F, _F, _F, POINTER(_F), c_int64, _F, c_int32]),
    "ld_body_add_trimesh": (c_int64, [_W, _F, _F, _F, POINTER(_F), c_int64, POINTER(c_int32), c_int64]),
    "ld_body_add_heightfield": (c_int64, [_W, POINTER(_F), c_int32, c_int32, _F, _F, _F]),
    "ld_joint_set_limits": (c_int32, [_W, c_int64, _F, _F]),
    "ld_joint_set_motor": (c_int32, [_W, c_int64, c_int32, _F, _F, _F, _F]),
    "ld_joint_set_spring": (c_int32, [_W, c_int64, _F, _F, _F]),
    "ld_joint_set_break": (c_int32, [_W, c_int64, _F, _F]),
    # 0.12 (17.97 slice 7)
    "ld_rope_add": (c_int64, [_W, c_int32, c_int64, _F, _F, _F, c_int32, c_int64, _F, _F, _F, _F, c_int32, _F, _F, _F, _F]),
    "ld_rope_remove": (c_int32, [_W, c_int64]),
    "ld_rope_cut": (c_int32, [_W, c_int64, c_int32]),
    "ld_rope_is_cut": (c_int32, [_W, c_int64]),
    "ld_rope_get_points": (c_int64, [_W, c_int64, POINTER(_F), c_int64]),
    "ld_world_rope_count": (c_int64, [_W]),
    "ld_world_kept_rope": (c_int64, [_W, c_int64]),
    "ld_cloth_add": (c_int64, [_W, POINTER(_F), c_int64, POINTER(c_int32), c_int64, POINTER(c_int32), POINTER(c_int64), c_int64, POINTER(ClothSpecC)]),
    "ld_cloth_add_asset": (c_int64, [_W, c_uint64, _F, _F, _F, _F, _F, _F, _F, POINTER(c_int32), POINTER(c_int64), c_int64, POINTER(ClothSpecC)]),
    "ld_cloth_remove": (c_int32, [_W, c_int64]),
    "ld_cloth_release": (c_int32, [_W, c_int64, c_int32]),
    "ld_cloth_set_wind": (c_int32, [_W, c_int64, _F, _F, _F]),
    "ld_cloth_torn_count": (c_int64, [_W, c_int64]),
    "ld_cloth_get_points": (c_int64, [_W, c_int64, POINTER(_F), c_int64]),
    "ld_world_cloth_count": (c_int64, [_W]),
    "ld_world_kept_cloth": (c_int64, [_W, c_int64]),
    "ld_water_tank_add": (c_int64, [_W, POINTER(WaterTankSpecC), POINTER(c_int32), c_int64]),
    "ld_water_tank_remove": (c_int32, [_W, c_int64]),
    "ld_water_tank_get_points": (c_int64, [_W, c_int64, POINTER(_F), c_int64]),
    "ld_world_water_tank_count": (c_int64, [_W]),
    "ld_character_spec_default": (c_int32, [POINTER(CharacterSpecC)]),
    "ld_character_add": (c_int64, [_W, _F, _F, _F, POINTER(CharacterSpecC)]),
    "ld_character_set_input": (c_int32, [_W, c_int64, _F, _F, _F, c_int32]),
    "ld_character_crouch": (c_int32, [_W, c_int64, _F]),
    "ld_character_ride": (c_int32, [_W, c_int64, c_int64, _F, _F, _F]),
    "ld_character_get_off": (c_int32, [_W, c_int64, _F, _F, _F]),
    "ld_character_get_state": (c_int32, [_W, c_int64, POINTER(c_int32), POINTER(c_int32), POINTER(c_int64)]),
    "ld_world_character_count": (c_int64, [_W]),
    "ld_world_shift_origin": (c_int32, [_W, _F, _F, _F]),
    "ld_world_get_origin": (c_int32, [_W, POINTER(c_double)]),
    "ld_body_get_world_position": (c_int32, [_W, c_int64, POINTER(c_double)]),
    "ld_world_set_streaming": (c_int32, [_W, POINTER(StreamSpecC)]),
    "ld_world_stream": (c_int64, [_W, POINTER(c_double), c_int64]),
    "ld_world_store_scene": (c_int64, [_W, c_char_p, c_int64, POINTER(c_double), POINTER(_F)]),
    "ld_world_unloaded_count": (c_int64, [_W]),
    "ld_stream_event_get": (c_int32, [_W, c_int64, POINTER(c_int64), POINTER(c_int32)]),
    "ld_stream_event_list": (c_int64, [_W, c_int64, c_int32, POINTER(c_int64), c_int64]),
    # 0.11 (17.97 slice 6)
    "ld_asset_define_hull": (c_int32, [_W, c_uint64, POINTER(_F), c_int64]),
    "ld_asset_define_trimesh": (c_int32, [_W, c_uint64, POINTER(_F), c_int64, POINTER(c_int32), c_int64]),
    "ld_asset_define_heightfield": (c_int32, [_W, c_uint64, POINTER(_F), c_int32, c_int32, _F, _F, _F]),
    "ld_body_add_asset": (c_int64, [_W, c_uint64, _F, _F, _F, _F, _F, _F, _F, _F, c_int32]),
    "ld_body_get_asset": (c_int32, [_W, c_int64, POINTER(c_uint64)]),
    # 0.10 (17.97)
    "ld_body_entity": (c_int64, [_W, c_int64]),
    "ld_entity_spawn": (c_int64, [_W, c_int64, _F, _F, _F, _F, _F, _F, _F, c_int32, c_int32]),
    "ld_entity_despawn": (c_int32, [_W, c_int64]),
    "ld_entity_alive": (c_int32, [_W, c_int64]),
    "ld_entity_set_parent": (c_int32, [_W, c_int64, c_int64]),
    "ld_entity_get_parent": (c_int32, [_W, c_int64, POINTER(c_int64)]),
    "ld_entity_children": (c_int64, [_W, c_int64, POINTER(c_int64), c_int64]),
    "ld_entity_get_body": (c_int32, [_W, c_int64, POINTER(c_int64)]),
    "ld_entity_get_pose": (c_int32, [_W, c_int64, c_int32, POINTER(_F)]),
    "ld_entity_set_local_pose": (c_int32, [_W, c_int64, _F, _F, _F, _F, _F, _F, _F]),
    "ld_entity_teleport": (c_int32, [_W, c_int64, _F, _F, _F, _F, _F, _F, _F]),
    "ld_entity_get_dim": (c_int32, [_W, c_int64, POINTER(c_int32), POINTER(c_int32)]),
    "ld_entity_request_lower": (c_int32, [_W, c_int64, c_int32]),
    "ld_entity_request_raise": (c_int32, [_W, c_int64]),
    "ld_world_entity_count": (c_int64, [_W]),
    "ld_world_get_entities": (c_int64, [_W, POINTER(c_int64), c_int64]),
    "ld_world_subscribe_entity": (c_int64, [_W, c_int64, c_int32, ENTITY_EVENT_FN, c_void_p]),
    "ld_world_unsubscribe_entity": (c_int32, [_W, c_int64]),
    "ld_entity_send_event": (c_int32, [_W, c_int64, c_int64, c_int64]),
    "ld_entity_set_tags": (c_int32, [_W, c_int64, c_uint64]),
    "ld_entity_get_tags": (c_int32, [_W, c_int64, POINTER(c_uint64)]),
    "ld_world_entities_tagged": (c_int64, [_W, c_uint64, POINTER(c_int64), c_int64]),
    "ld_entity_join": (c_int32, [_W, c_int64, c_int64]),
    "ld_entity_leave": (c_int32, [_W, c_int64, c_int64]),
    "ld_entity_members": (c_int64, [_W, c_int64, POINTER(c_int64), c_int64]),
    "ld_entity_groups": (c_int64, [_W, c_int64, POINTER(c_int64), c_int64]),
    "ld_entity_set_persistent": (c_int32, [_W, c_int64, c_int32]),
    "ld_entity_get_persistent": (c_int32, [_W, c_int64]),
    "ld_world_scene_size": (c_int64, [_W]),
    "ld_world_export_scene": (c_int64, [_W, c_void_p, c_int64]),
    "ld_world_instantiate": (c_int64, [_W, c_char_p, c_int64, c_int64, POINTER(c_int64), c_int64]),
    "ld_world_change_level": (c_int64, [_W, c_char_p, c_int64, POINTER(c_int64), POINTER(c_int64), c_int64]),
    "ld_world_clear_level": (c_int32, [_W]),
    "ld_world_kept_entity": (c_int64, [_W, c_int64]),
    "ld_world_kept_body": (c_int64, [_W, c_int64]),
    "ld_world_kept_joint": (c_int64, [_W, c_int64]),
    "ld_world_raycast_mask": (c_int32, [_W, _F, _F, _F, _F, _F, _F, _F, c_uint32, POINTER(c_int64), POINTER(c_float)]),
    "ld_body_set_user": (c_int32, [_W, c_int64, c_uint64]),
    "ld_body_get_user": (c_int32, [_W, c_int64, POINTER(c_uint64)]),
    "ld_world_find_user": (c_int64, [_W, c_uint64]),
    "ld_world_set_unit_scale": (c_int32, [_W, _F]),
    # 0.6 (17.90): richer events, a destructible box, the frame export stream
    "ld_world_get_events_ex": (c_int64, [_W, POINTER(ContactEventExC), c_int64]),
    "ld_body_set_material": (c_int32, [_W, c_int64, c_uint32]),
    "ld_body_get_material": (c_int32, [_W, c_int64, POINTER(c_uint32)]),
    "ld_world_add_fracture_box": (c_int64, [_W, _F, _F, _F, _F, _F, _F, c_int32, c_int32, _F, _F, POINTER(c_int64)]),
    "ld_world_get_fragments": (c_int64, [_W, POINTER(c_int64), c_int64]),
    "ld_world_fracture_event_count": (c_int64, [_W]),
    "ld_world_get_fracture_events": (c_int64, [_W, POINTER(FractureEventC), c_int64]),
    "ld_world_add_water": (c_int64, [_W, c_int32, c_int32, _F, _F, _F, _F, _F, c_int32]),
    "ld_world_bubble_event_count": (c_int64, [_W]),
    "ld_world_get_bubble_events": (c_int64, [_W, POINTER(BubbleEventC), c_int64]),
    "ld_world_frame_size": (c_int64, [_W]),
    "ld_world_export_frame": (c_int64, [_W, POINTER(c_uint8), c_int64]),
}


def _load():
    path = os.environ.get("LUDENS_LIBRARY") or os.path.join(os.path.dirname(os.path.abspath(__file__)), "libludens.so")
    lib = ctypes.CDLL(path)
    for name, (res, args) in PROTOTYPES.items():
        fn = getattr(lib, name)
        fn.restype = res
        fn.argtypes = args
    got = lib.ld_abi_version()
    if got >> 16 != ABI_MAJOR or (got & 0xFFFF) < ABI_MINOR:
        raise ImportError("ludens: library ABI %d.%d, binding needs %d.>=%d" % (got >> 16, got & 0xFFFF, ABI_MAJOR, ABI_MINOR))
    return lib, path


lib, library_path = _load()
