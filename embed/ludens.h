/* ludens-core embedding API (ROADMAP 12.1), ABI v0.12.
 *
 * Build the library with `pixi run capi` -> build/libludens.so.
 * Contract (docs/design/12.1-embedding.md):
 *   - v0.x freeze: a declaration below never changes its name, parameter
 *     list, return type or meaning; new functions and new status codes may
 *     be added (minor version bump). `tests/test_capi.mojo` checks every
 *     line of embed/abi_v0.txt is still present here verbatim.
 *   - Units: SI (m, kg, s, rad) unless ld_world_set_unit_scale (0.5) names
 *     another length unit. Right-handed, +Y up for the default gravity the
 *     host passes. Quaternions are x, y, z, w.
 *   - Status: >= 0 success (or a count / handle), < 0 an LD_ERR_* code;
 *     ld_world_last_error() gives the message of the latest failure.
 *   - Threads: a world (and a navmesh) is used from one thread at a time;
 *     different worlds are independent and may step on different threads
 *     at once. ld_world_bind_thread (0.4) makes the rule checked: calls on
 *     a bound world from any other thread return LD_ERR_THREAD.
 *     GPU paths use one device context per process (docs/ARCHITECTURE.md);
 *     the C-ABI worlds are CPU only.
 *   - Callbacks run inside ld_world_step / ld_world_step_ticks and may call
 *     any function on the same world except ld_world_destroy and
 *     ld_world_load (refused with LD_ERR_STATE); a non-zero return stops
 *     the step with LD_ERR_CALLBACK.
 *   - Output buffers are caller-owned; too small -> LD_ERR_BUFFER, nothing
 *     written; the *_count / *_size call gives the size needed.
 */
#ifndef LUDENS_H
#define LUDENS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LD_ABI_MAJOR 0
#define LD_ABI_MINOR 16

#define LD_OK 0
#define LD_ERR_HANDLE (-1)   /* null or destroyed world / navmesh handle */
#define LD_ERR_ARG (-2)      /* invalid argument */
#define LD_ERR_STALE (-3)    /* body handle removed or never issued */
#define LD_ERR_BUFFER (-4)   /* output buffer too small */
#define LD_ERR_FORMAT (-5)   /* save blob truncated or not a world blob */
#define LD_ERR_CALLBACK (-6) /* a host callback returned non-zero */
#define LD_ERR_STATE (-7)    /* refused in the current state */
#define LD_ERR_THREAD (-8)   /* called from a thread other than the bound one (0.4) */

#define LD_PHASE_PRE 0  /* systems run before the physics tick */
#define LD_PHASE_POST 1 /* systems run after it (and after contact subscribers) */

#define LD_EVENT_BEGAN 0
#define LD_EVENT_STAY 1
#define LD_EVENT_ENDED 2

typedef struct ld_world ld_world;
typedef struct ld_nav ld_nav;
typedef int64_t ld_body; /* slot | generation << 32; never negative */

typedef struct ld_contact_event {
    int64_t tick;
    ld_body a;
    ld_body b;
    int64_t kind; /* LD_EVENT_* */
    int64_t feature;
} ld_contact_event;

typedef int32_t (*ld_system_fn)(ld_world* w, double dt, int64_t tick, void* user);
typedef int32_t (*ld_contact_fn)(ld_world* w, const ld_contact_event* ev, void* user);

uint32_t ld_abi_version(void);

int32_t ld_world_create(double dt, float gx, float gy, float gz, ld_world** out_world);
int32_t ld_world_destroy(ld_world* w);
int64_t ld_world_last_error(ld_world* w, char* buf, int64_t cap);
int32_t ld_world_set_solver(ld_world* w, int32_t iterations, int32_t substeps);
int32_t ld_world_set_gravity(ld_world* w, float gx, float gy, float gz);
int64_t ld_world_tick(ld_world* w);

ld_body ld_body_add_box(ld_world* w, float px, float py, float pz, float hx, float hy, float hz, float mass, int32_t is_static);
ld_body ld_body_add_sphere(ld_world* w, float px, float py, float pz, float r, float mass, int32_t is_static);
int32_t ld_body_remove(ld_world* w, ld_body b);
int32_t ld_body_alive(ld_world* w, ld_body b);
int32_t ld_body_set_velocity(ld_world* w, ld_body b, float vx, float vy, float vz, float wx, float wy, float wz);
int32_t ld_body_apply_impulse(ld_world* w, ld_body b, float jx, float jy, float jz);
int32_t ld_body_teleport(ld_world* w, ld_body b, float px, float py, float pz, float qx, float qy, float qz, float qw);
int32_t ld_body_get_state(ld_world* w, ld_body b, float* out13);
int64_t ld_world_body_count(ld_world* w);
int64_t ld_world_get_bodies(ld_world* w, ld_body* handles, float* poses7, int64_t cap);

int32_t ld_world_raycast(ld_world* w, float ox, float oy, float oz, float dx, float dy, float dz, float max_t, ld_body* out_body, float* out_hit7);

int64_t ld_world_add_system(ld_world* w, int32_t phase, ld_system_fn fn, void* user);
int32_t ld_world_remove_system(ld_world* w, int64_t id);
int64_t ld_world_subscribe_contacts(ld_world* w, int32_t kind_mask, ld_contact_fn fn, void* user);
int32_t ld_world_unsubscribe(ld_world* w, int64_t id);
int32_t ld_world_step(ld_world* w, double frame_dt);
int32_t ld_world_step_ticks(ld_world* w, int32_t n);
int64_t ld_world_event_count(ld_world* w);
int64_t ld_world_get_events(ld_world* w, ld_contact_event* out, int64_t cap);

int64_t ld_world_save_size(ld_world* w);
int64_t ld_world_save(ld_world* w, uint8_t* buf, int64_t cap);
int32_t ld_world_load(ld_world* w, const uint8_t* data, int64_t n);
int32_t ld_world_hash(ld_world* w, uint64_t* out);

int32_t ld_nav_bake(const float* verts_xyz, int64_t nverts, const int32_t* tris, int64_t nidx, const float* cfg7, ld_nav** out_nav);
int32_t ld_nav_destroy(ld_nav* n);
int64_t ld_nav_poly_count(ld_nav* n);
int64_t ld_nav_find_path(ld_nav* n, float sx, float sy, float sz, float gx, float gy, float gz, float* out_xyz, int64_t cap);
int64_t ld_nav_last_error(ld_nav* n, char* buf, int64_t cap);

/* ---- 0.2 (ROADMAP 17.78): bulk pose write, diagnostic counters */
int64_t ld_world_set_poses(ld_world* w, const ld_body* handles, const float* poses7, int64_t n);
int64_t ld_counter_count(void);
int64_t ld_counter_name(int32_t id, char* buf, int64_t cap);
int64_t ld_world_get_counters(ld_world* w, int64_t* out, int64_t cap);

/* ---- 0.3 (ROADMAP 17.80): physics capture (physics/capture.mojo file image) */
int32_t ld_world_capture_begin(ld_world* w, int32_t key_every);
int32_t ld_world_capture_end(ld_world* w);
int64_t ld_world_capture_size(ld_world* w);
int64_t ld_world_capture_read(ld_world* w, uint8_t* buf, int64_t cap);

/* ---- 0.4 (ROADMAP 17.78): host mapping -- layers, user data, thread binding */
int32_t ld_world_bind_thread(ld_world* w, int32_t on);
int32_t ld_body_set_layer(ld_world* w, ld_body b, uint32_t category, uint32_t mask);
int32_t ld_world_raycast_mask(ld_world* w, float ox, float oy, float oz, float dx, float dy, float dz, float max_t, uint32_t mask, ld_body* out_body, float* out_hit7);
int32_t ld_body_set_user(ld_world* w, ld_body b, uint64_t user);
int32_t ld_body_get_user(ld_world* w, ld_body b, uint64_t* out);
int64_t ld_world_find_user(ld_world* w, uint64_t user);

/* ---- 0.5 (ROADMAP 17.78): units at the boundary. per_meter host length
 * units make one meter (100: centimetres); positions, sizes, velocities and
 * gravity are then all given in host units, and the solver's absolute
 * length tolerances are rescaled to match. A setting, not saved. */
int32_t ld_world_set_unit_scale(ld_world* w, float per_meter);

/* ---- 0.6 (ROADMAP 17.90): richer contact events. ld_contact_event_ex is 104 bytes:
 * the five ld_contact_event fields, then impulse and kinematics at the contact. */
typedef struct ld_contact_event_ex {
    int64_t tick;
    ld_body a;
    ld_body b;
    int64_t kind;     /* LD_EVENT_* */
    int64_t feature;
    float normal_impulse; /* N s this tick, restitution included; 0 for sensors / ENDED */
    float force;          /* normal_impulse over the time it covers (N) */
    float approach;       /* normal approach speed at contact prep (m/s) */
    float peak;           /* largest normal_impulse since the contact began */
    float point_x; /* contact point carrying most of the impulse */
    float point_y;
    float point_z;
    float normal_x; /* from a to b */
    float normal_y;
    float normal_z;
    float tangent_vel_x; /* velocity of b relative to a at the point, normal part removed (m/s) */
    float tangent_vel_y;
    float tangent_vel_z;
    uint32_t material_a;  /* ld_body_set_material, 0 = none */
    uint32_t material_b;
    uint32_t flags;       /* LD_EVENT_FLAG_* */
} ld_contact_event_ex;
#define LD_EVENT_FLAG_PERSISTENT 1 /* the contact existed on the previous tick (kind == LD_EVENT_STAY) */
int64_t ld_world_get_events_ex(ld_world* w, ld_contact_event_ex* out, int64_t cap);
int32_t ld_body_set_material(ld_world* w, ld_body b, uint32_t material);
int32_t ld_body_get_material(ld_world* w, ld_body b, uint32_t* out);

/* ---- 0.6 (ROADMAP 17.90): a destructible box. pieces welded Voronoi fragments; each weld
 * breaks at stress (Pa) times its seam area and reports a fracture event. One fractured
 * object per world; such a world cannot be saved or loaded (LD_ERR_STATE). Returns the
 * fragment count; first gets the first fragment's handle. */
typedef struct ld_fracture_event {
    int64_t tick;
    int64_t kind; /* LD_FRACTURE_* */
    int64_t bond;
    ld_body a;    /* fragment handle */
    ld_body b;    /* fragment handle, -1 = external body or none */
} ld_fracture_event;
#define LD_FRACTURE_BOND_BROKEN 0
#define LD_FRACTURE_EVICTED 1
int64_t ld_world_add_fracture_box(ld_world* w, float px, float py, float pz, float hx, float hy, float hz, int32_t pieces, int32_t seed, float stress, float density, ld_body* first);
int64_t ld_world_get_fragments(ld_world* w, ld_body* out, int64_t cap);
int64_t ld_world_fracture_event_count(ld_world* w);
int64_t ld_world_get_fracture_events(ld_world* w, ld_fracture_event* out, int64_t cap);

/* ---- 0.6 (ROADMAP 17.90): a 2D FLIP water tank. nx x ny cells of `cell` metres in the xy
 * plane (walls all round), filled over [x0, x1] x [y0, y1]; gravity is the world's -y; one tank
 * per world, and such a world cannot be saved or loaded (LD_ERR_STATE). Particles that turn
 * into air bubbles during a step call come back as events. Returns the water particle count. */
typedef struct ld_bubble_event {
    int64_t tick;
    float x;
    float y;
    float u; /* particle velocity at that moment (m/s) */
    float v;
    int64_t reserved;
} ld_bubble_event;
int64_t ld_world_add_water(ld_world* w, int32_t nx, int32_t ny, float cell, float x0, float y0, float x1, float y1, int32_t seed);
int64_t ld_world_bubble_event_count(ld_world* w);
int64_t ld_world_get_bubble_events(ld_world* w, ld_bubble_event* out, int64_t cap);

/* ---- 0.6 (ROADMAP 17.90): the frame export stream. ld_world_export_frame writes a
 * little-endian record set to an 8-byte aligned buffer: header 24 B (u32 magic 0x3146444C
 * "LDF1", u32 version 1, i64 body count, i64 tick), then per live body in slot order 72 B:
 * i64 handle, f32 pos[3], f32 rot[4] xyzw, f32 vel[3], f32 omega[3], u32 flags
 * (LD_FRAME_ASLEEP | LD_FRAME_STATIC), u32 material, u32 user (low 32 bits). */
#define LD_FRAME_ASLEEP 1
#define LD_FRAME_STATIC 2
int64_t ld_world_frame_size(ld_world* w);
int64_t ld_world_export_frame(ld_world* w, uint8_t* buf, int64_t cap);

/* ---- 0.7 (ROADMAP 17.91): hand a world to a new module instance (editor code hot reload). `registered` is what
 * the host has registered again (systems, contact subscriptions): names separated by '\n' in one NUL-terminated
 * string, NULL = none. The blob adds to ld_world_save a format version, the scalar width, a hash of the settings
 * that change results (dt, gravity, solver), the host material ids and a checksum. ld_world_transfer_load checks
 * all of it before it touches the world and returns which check failed (the world is unchanged then). Order of
 * checks: truncated / magic, version, scalar width, checksum, settings, registered names. */
#define LD_ERR_XFER_TRUNCATED (-101)
#define LD_ERR_XFER_MAGIC (-102)
#define LD_ERR_XFER_VERSION (-103)
#define LD_ERR_XFER_SCALAR (-104)
#define LD_ERR_XFER_SETTINGS (-105)
#define LD_ERR_XFER_REGISTRATION (-106)
#define LD_ERR_XFER_CORRUPT (-107)
int64_t ld_world_transfer_size(ld_world* w, const uint8_t* registered);
int64_t ld_world_transfer_save(ld_world* w, const uint8_t* registered, uint8_t* buf, int64_t cap);
int32_t ld_world_transfer_load(ld_world* w, const uint8_t* registered, const uint8_t* data, int64_t n);

/* ---- 0.8 (ROADMAP 17.97): what EmbedWorld already had. A capsule's axis is the body's local y; half_len is half the
 * cylinder part. A kinematic body moves by its velocity and ignores forces. Surface materials (ids 0..65535) set the
 * friction and contact stiffness of mesh / heightfield triangles. Joints: anchors la (body a's frame) and lb (body b's
 * frame) held together; hinge keeps axis (a unit vector in each body's frame) aligned; distance keeps |anchors| = rest;
 * weld holds the current relative rotation. They return the joint index (>= 0), which never shifts; a removed or
 * never-issued body -> LD_ERR_STALE, a bad value -> LD_ERR_ARG. ld_world_joint_count counts every slot ever added. */
ld_body ld_body_add_capsule(ld_world* w, float px, float py, float pz, float r, float half_len, float mass, int32_t is_static);
int32_t ld_body_set_kinematic(ld_world* w, ld_body b);
int32_t ld_material_set_friction(ld_world* w, int32_t material, float mu);
int32_t ld_material_set_softness(ld_world* w, int32_t material, float hertz, float zeta);
int64_t ld_joint_add_ball(ld_world* w, ld_body a, ld_body b, float lax, float lay, float laz, float lbx, float lby, float lbz);
int64_t ld_joint_add_distance(ld_world* w, ld_body a, ld_body b, float lax, float lay, float laz, float lbx, float lby, float lbz, float rest);
int64_t ld_joint_add_hinge(ld_world* w, ld_body a, ld_body b, float lax, float lay, float laz, float lbx, float lby, float lbz, float ax, float ay, float az);
int64_t ld_joint_add_weld(ld_world* w, ld_body a, ld_body b, float lax, float lay, float laz, float lbx, float lby, float lbz);
int32_t ld_joint_remove(ld_world* w, int64_t joint);
int64_t ld_world_joint_count(ld_world* w);

/* ---- 0.9 (ROADMAP 17.97): what the scene already had. Overlap queries write the bodies found into `out` (slot
 * order) and return how many; with out == NULL they only count, and a cap below the count -> LD_ERR_BUFFER. Sweeps
 * return 1 on a hit (out_hit8 = t, point xyz, normal xyz, start_solid 0 / 1), 0 on none. A hull's body origin is the
 * centre of mass of the hull of verts_xyz (given around px, py, pz). Triangle meshes and heightfields are static;
 * heightfield sample (i, k) is heights[k * nx + i] at (ox + i cell, h, oz + k cell); it reads nx * nz floats. Joint limits keep a hinge angle in
 * [lo, hi] (rad); motor mode 0 off, 1 velocity, 2 position; a spring of hertz / zeta toward rest; a break threshold
 * releases the joint (force N, torque N m). Setting a limit, motor or spring wakes the joint's bodies. */
int64_t ld_world_overlap_sphere(ld_world* w, float cx, float cy, float cz, float r, uint32_t mask, ld_body* out, int64_t cap);
int64_t ld_world_overlap_box(ld_world* w, float cx, float cy, float cz, float hx, float hy, float hz, float qx, float qy, float qz, float qw, uint32_t mask, ld_body* out, int64_t cap);
int32_t ld_world_sweep_sphere(ld_world* w, float px, float py, float pz, float r, float dx, float dy, float dz, float max_t, uint32_t mask, ld_body* out_body, float* out_hit8);
int32_t ld_world_sweep_box(ld_world* w, float px, float py, float pz, float hx, float hy, float hz, float qx, float qy, float qz, float qw, float dx, float dy, float dz, float max_t, uint32_t mask, ld_body* out_body, float* out_hit8);
ld_body ld_body_add_hull(ld_world* w, float px, float py, float pz, const float* verts_xyz, int64_t nverts, float mass, int32_t is_static);
ld_body ld_body_add_trimesh(ld_world* w, float px, float py, float pz, const float* verts_xyz, int64_t nverts, const int32_t* tris, int64_t nidx);
ld_body ld_body_add_heightfield(ld_world* w, const float* heights, int32_t nx, int32_t nz, float cell, float ox, float oz);
int32_t ld_joint_set_limits(ld_world* w, int64_t joint, float lo, float hi);
int32_t ld_joint_set_motor(ld_world* w, int64_t joint, int32_t mode, float target, float max_force, float hertz, float zeta);
int32_t ld_joint_set_spring(ld_world* w, int64_t joint, float hertz, float zeta, float rest);
int32_t ld_joint_set_break(ld_world* w, int64_t joint, float force, float torque);

/* ---- 0.10 (ROADMAP 17.97): entities. Every body is an entity (ld_body_entity); ld_entity_spawn adds one without a body
 * (a group, a mount point, a level root). A child is placed in its parent's frame and follows it; despawning an entity
 * or removing its body takes everything below it, with the bodies. An entity without a body keeps its local pose when
 * its parent changes; a body keeps its world pose. From then on a static or kinematic body follows its parent: each tick
 * it moves to its place in the parent's frame, and the two do not collide. ld_entity_set_local_pose changes that place
 * (reached in the next tick, pushing what is in the way) and refuses dynamic bodies, which the solver moves;
 * ld_entity_teleport puts an entity and the static and kinematic bodies below it at a world pose at once. dim is 3 with
 * plane -1, or 2 with the index of a plane; until the 2D world is behind ld_world, dim 2 -> LD_ERR_ARG and ld_entity_request_lower refuses. The two requests return an LD_DIM_* code. Handles are not
 * ld_body handles; they survive save and load. ld_entity_children and ld_world_get_entities only count with out ==
 * NULL; a cap below the count -> LD_ERR_BUFFER. out_pose7 = position xyz, rotation xyzw. */
typedef int64_t ld_entity; /* id | generation << 32; never negative */
#define LD_NO_ENTITY (-1)
#define LD_SPACE_WORLD 0
#define LD_SPACE_LOCAL 1
#define LD_DIM_OK 0
#define LD_DIM_ALREADY 1          /* already in that dimension */
#define LD_DIM_REFUSED_OVERLAP 2  /* lower: the shadow overlaps something on the plane */
#define LD_DIM_REFUSED_OCCUPIED 3 /* raise: the place in 3D is taken */
#define LD_DIM_REFUSED_NATIVE 4   /* raise: made in 2D, there is no 3D shape to go back to */
#define LD_DIM_REFUSED_INVALID 5  /* no such entity or plane */
ld_entity ld_body_entity(ld_world* w, ld_body b);
ld_entity ld_entity_spawn(ld_world* w, ld_entity parent, float px, float py, float pz, float qx, float qy, float qz, float qw, int32_t dim, int32_t plane);
int32_t ld_entity_despawn(ld_world* w, ld_entity e);
int32_t ld_entity_alive(ld_world* w, ld_entity e);
int32_t ld_entity_set_parent(ld_world* w, ld_entity e, ld_entity parent);
int32_t ld_entity_get_parent(ld_world* w, ld_entity e, ld_entity* out);
int64_t ld_entity_children(ld_world* w, ld_entity e, ld_entity* out, int64_t cap);
int32_t ld_entity_get_body(ld_world* w, ld_entity e, ld_body* out);
int32_t ld_entity_get_pose(ld_world* w, ld_entity e, int32_t space, float* out_pose7);
int32_t ld_entity_set_local_pose(ld_world* w, ld_entity e, float px, float py, float pz, float qx, float qy, float qz, float qw);
int32_t ld_entity_teleport(ld_world* w, ld_entity e, float px, float py, float pz, float qx, float qy, float qz, float qw);
int32_t ld_entity_get_dim(ld_world* w, ld_entity e, int32_t* out_dim, int32_t* out_plane);
int32_t ld_entity_request_lower(ld_world* w, ld_entity e, int32_t plane);
int32_t ld_entity_request_raise(ld_world* w, ld_entity e);
int64_t ld_world_entity_count(ld_world* w);
int64_t ld_world_get_entities(ld_world* w, ld_entity* out, int64_t cap);

/* Events of entities. After the contact subscribers of a tick, each event goes to its target, then to each ancestor up
 * to the root, then to the subscribers on LD_NO_ENTITY, the world. A contact is two events, one for each side. Events sent
 * with ld_entity_send_event come first, in the order sent; one sent by an entity subscriber or later waits for the next
 * tick. A subscriber returns 0, or LD_EVENT_STOP to keep the event from going further up (the other subscribers on that
 * entity still get it); anything else fails the step. An entity removed on the way is skipped; an event whose target is
 * gone when its turn comes is dropped. Subscriptions belong to the host (not saved) and end with their entity.
 * Tags are 64 bits whose meaning is the host's; ld_world_entities_tagged lists, in id order, those with every bit of
 * all_of. A group is any entity: members keep their parent, and stay when the group is removed; the order is the one
 * they joined in. Tags, groups and events not delivered yet are saved. */
#define LD_EVENT_SENT 3 /* ld_entity_event.kind of a sent event; contacts use LD_EVENT_BEGAN .. LD_EVENT_ENDED */
#define LD_EVENT_STOP 1
typedef struct ld_entity_event {
    int64_t tick;
    ld_entity target; /* whom it happened to */
    ld_entity at;     /* whom it reaches now; LD_NO_ENTITY for the world */
    ld_entity other;  /* contact: the other side; LD_NO_ENTITY when sent, or when that body is gone */
    int64_t kind;
    int64_t code;  /* contact: the feature id; sent: the host's */
    int64_t value; /* contact: its index in ld_world_get_events; sent: the host's */
} ld_entity_event;
typedef int32_t (*ld_entity_event_fn)(ld_world* w, const ld_entity_event* ev, void* user);
int64_t ld_world_subscribe_entity(ld_world* w, ld_entity at, int32_t kind_mask, ld_entity_event_fn fn, void* user);
int32_t ld_world_unsubscribe_entity(ld_world* w, int64_t id);
int32_t ld_entity_send_event(ld_world* w, ld_entity e, int64_t code, int64_t value);
int32_t ld_entity_set_tags(ld_world* w, ld_entity e, uint64_t bits);
int32_t ld_entity_get_tags(ld_world* w, ld_entity e, uint64_t* out);
int64_t ld_world_entities_tagged(ld_world* w, uint64_t all_of, ld_entity* out, int64_t cap);
int32_t ld_entity_join(ld_world* w, ld_entity e, ld_entity group);
int32_t ld_entity_leave(ld_world* w, ld_entity e, ld_entity group);
int64_t ld_entity_members(ld_world* w, ld_entity group, ld_entity* out, int64_t cap);
int64_t ld_entity_groups(ld_world* w, ld_entity e, ld_entity* out, int64_t cap);

/* Levels. A scene is rows of text, path NUL value NUL ..., as ld_world_export_scene writes them (LD_ERR_STATE when the
 * world holds something a scene cannot describe; ld_world_last_error says what). ld_world_instantiate adds a scene below
 * `parent` (or LD_NO_ENTITY), in its frame; ld_world_change_level removes everything that is not persistent and adds the
 * scene below a new root. Both return the number of entities added and, unless `out` is NULL, their handles in the
 * scene's order. A bad scene is LD_ERR_ARG; any error leaves the world as it was.
 * An entity marked persistent stays, with everything below it, through ld_world_change_level and ld_world_clear_level.
 * Afterwards EVERY earlier handle and joint index is stale: ld_world_kept_* give the new one, or LD_ERR_STALE for what
 * went, until the next change or load. Entity subscriptions go along with entities that stay. The world's gravity, step
 * and solver settings are kept; the scene's material rows are applied. Not from a callback. */
int32_t ld_entity_set_persistent(ld_world* w, ld_entity e, int32_t on);
int32_t ld_entity_get_persistent(ld_world* w, ld_entity e);
int64_t ld_world_scene_size(ld_world* w);
int64_t ld_world_export_scene(ld_world* w, char* out, int64_t cap);
int64_t ld_world_instantiate(ld_world* w, const char* rows, int64_t n, ld_entity parent, ld_entity* out, int64_t cap);
int64_t ld_world_change_level(ld_world* w, const char* rows, int64_t n, ld_entity* out_root, ld_entity* out, int64_t cap);
int32_t ld_world_clear_level(ld_world* w);
int64_t ld_world_kept_entity(ld_world* w, ld_entity old);
int64_t ld_world_kept_body(ld_world* w, ld_body old);
int64_t ld_world_kept_joint(ld_world* w, int64_t old);

/* ---- 0.11 (ROADMAP 17.97): shape assets. A scene names the asset of a hull, mesh or heightfield (`asset` row, "@" and 16
 * hexadecimal digits) and holds no vertices. Define the ids a scene uses before adding it, in any world: an id that is not
 * defined, or is of another kind, is LD_ERR_ARG and changes nothing. The table is the host's: it is not in
 * ld_world_save, and ld_world_load leaves it. Defining an id again with the same contents is fine, with others only while
 * no body is made of it. 0 is no asset. The arguments are those of ld_body_add_hull, _trimesh and _heightfield.
 * ld_body_add_asset puts the asset's frame at the pose (unit quaternion): a hull's body is at its centre of mass, a mesh
 * and a heightfield must be static, a heightfield cannot be turned. Bodies made without an asset cannot go in a scene. */
int32_t ld_asset_define_hull(ld_world* w, uint64_t asset, const float* verts_xyz, int64_t nverts);
int32_t ld_asset_define_trimesh(ld_world* w, uint64_t asset, const float* verts_xyz, int64_t nverts, const int32_t* tris, int64_t nidx);
int32_t ld_asset_define_heightfield(ld_world* w, uint64_t asset, const float* heights, int32_t nx, int32_t nz, float cell, float ox, float oz);
ld_body ld_body_add_asset(ld_world* w, uint64_t asset, float px, float py, float pz, float qx, float qy, float qz, float qw, float mass, int32_t is_static);
int32_t ld_body_get_asset(ld_world* w, ld_body b, uint64_t* out);

/* ---- 0.12 (ROADMAP 17.97): ropes. ld_rope_add returns the rope's number, 0, 1, ...; numbers are not used again until the
 * world is cleared. Each end is held by a body (a or b, the point in its frame), by a world point, or by nothing (the point
 * is where it starts; a or b is not read then). Slack hangs in an arc. Between two bodies the rope keeps the two points at
 * most `length` apart and wakes them; it pushes nothing with its particles. A dynamic body on a rope whose other end is a
 * world point is LD_ERR_ARG: hang the rope from a static body. radius 0: the rope goes through everything; break_tension
 * (N) 0: it never parts. When the body at an end is removed, that end is free. ld_rope_is_cut is 1 once the rope has parted
 * or was cut (segment 0 is the one at end a). ld_rope_get_points writes segments + 1 points and returns how many there are;
 * a cap (in points) that is too small is LD_ERR_BUFFER, NULL with cap 0 only asks. Ropes are in ld_world_save, the hash and
 * scenes; an uncut rope between persistent bodies survives a level change under the number ld_world_kept_rope gives. */
#define LD_ROPE_FREE 0
#define LD_ROPE_POINT 1
#define LD_ROPE_BODY 2
int64_t ld_rope_add(ld_world* w, int32_t hold_a, ld_body a, float ax, float ay, float az, int32_t hold_b, ld_body b, float bx, float by, float bz, float length, int32_t segments, float mass, float radius, float compliance, float break_tension);
int32_t ld_rope_remove(ld_world* w, int64_t rope);
int32_t ld_rope_cut(ld_world* w, int64_t rope, int32_t segment);
int32_t ld_rope_is_cut(ld_world* w, int64_t rope);
int64_t ld_rope_get_points(ld_world* w, int64_t rope, float* out_xyz, int64_t cap);
int64_t ld_world_rope_count(ld_world* w);
int64_t ld_world_kept_rope(ld_world* w, int64_t old);

/* ---- 0.13 (ROADMAP 17.97): cloths. ld_cloth_add makes one of a triangle mesh whose vertices are in the world, and
 * ld_cloth_add_asset of a defined mesh whose frame goes to the pose (unit quaternion); both return the cloth's number, 0,
 * 1, ...; numbers are not used again until the world is cleared. The mesh as made is the shape in which nothing pulls.
 * pin_verts are the vertices that are held, where they are made: by the body in pin_bodies (its place in the body's frame),
 * or by the world where that is -1 or pin_bodies is NULL. A pin takes no force to its body: hang loads from ropes and
 * joints. When the body is removed the vertex is free. density and thickness must be > 0, the other numbers >= 0; a cap of
 * ld_cloth_get_points is in points, and one that is too small is LD_ERR_BUFFER, NULL with cap 0 only asks. Cloths collide
 * with bodies, not with each other or ropes. They are in ld_world_save and the hash; a scene holds those made of an asset,
 * and refuses the others. A cloth held by persistent bodies only survives a level change under the number
 * ld_world_kept_cloth gives. */
typedef struct ld_cloth_spec {
    float density;     /* kg / m^2 */
    float thickness;   /* m its vertices stay from colliders */
    float friction;
    float stretch;     /* compliance along the edges, 0: does not stretch */
    float bend;        /* compliance across them */
    float max_stretch; /* edge length over its length at rest that is never passed, >= 1; 0: no cap */
    float break_force; /* N along an edge that tears it, 0: never */
    float self_radius; /* m its vertices stay from its own triangles, 0: goes through itself */
    float drag;        /* of the air */
    float wind_x;      /* m/s */
    float wind_y;
    float wind_z;
    int32_t pushes; /* 1: its vertices push dynamic bodies */
} ld_cloth_spec;
int64_t ld_cloth_add(ld_world* w, const float* verts_xyz, int64_t nverts, const int32_t* tris, int64_t nidx, const int32_t* pin_verts, const ld_body* pin_bodies, int64_t npins, const ld_cloth_spec* spec);
int64_t ld_cloth_add_asset(ld_world* w, uint64_t asset, float px, float py, float pz, float qx, float qy, float qz, float qw, const int32_t* pin_verts, const ld_body* pin_bodies, int64_t npins, const ld_cloth_spec* spec);
int32_t ld_cloth_remove(ld_world* w, int64_t cloth);
int32_t ld_cloth_release(ld_world* w, int64_t cloth, int32_t vertex);
int32_t ld_cloth_set_wind(ld_world* w, int64_t cloth, float x, float y, float z);
int64_t ld_cloth_torn_count(ld_world* w, int64_t cloth);
int64_t ld_cloth_get_points(ld_world* w, int64_t cloth, float* out_xyz, int64_t cap);
int64_t ld_world_cloth_count(ld_world* w);
int64_t ld_world_kept_cloth(ld_world* w, int64_t old);

/* ---- 0.14 (ROADMAP 17.97): characters. ld_character_add makes a kinematic capsule that walks by itself: its body handle
 * is the character, for every ld_body_* call, for entities, rays, sensors and events, and ld_body_remove removes it. spec
 * NULL is what ld_character_spec_default writes. The wish is a velocity; it and jump stay as they are until the next
 * ld_character_set_input. ld_character_crouch gives another half height with the feet where they are: 1, or 0 when there is
 * no room to stand up. A character that rides goes with the seat (a point in the vehicle's frame) and touches nothing until
 * ld_character_get_off, or until the vehicle is removed. One whose entity has a parent goes with the parent and does not
 * walk. ld_body_teleport puts one elsewhere, at rest. A handle that is no character is LD_ERR_ARG. */
#define LD_MOVE_WALK 0
#define LD_MOVE_FALL 1
#define LD_MOVE_SWIM 2
#define LD_MOVE_FLY 3
#define LD_MOVE_CLIMB 4
#define LD_MOVE_DRIVE 5
#define LD_MOVE_LADDER 6
#define LD_MOVE_SLIDE 7
#define LD_MOVE_GLIDE 8
typedef struct ld_character_spec {
    float radius;         /* of the capsule, > 0 */
    float half_height;    /* half its axis, > 0; the whole is 2 (half_height + radius) */
    float max_slope_cos;  /* cosine of the steepest slope it walks on, <= 1 */
    float step_height;    /* m it steps up */
    float skin;           /* m kept from surfaces */
    float snap_distance;  /* m down it follows the ground */
    float push_strength;  /* of the speed it gives to dynamic bodies it walks into, 0: none */
    float accel;          /* the seven below are for move_model 1 and 2, m/s^2 and 1/s */
    float decel;
    float friction;
    float air_control;    /* share of accel in the air */
    float jump_speed;     /* m/s */
    float jump_cut;       /* what is left of the speed when jump is let go early */
    float swim_enter;
    float swim_exit;
    float buoyancy;
    float water_drag;
    float ext_decay;      /* 1/s, of speed given from outside */
    float climb_height;   /* m of ledges it pulls itself up, 0: never */
    float climb_time;     /* s, > 0 */
    float vault_depth;    /* m of walls it vaults */
    float slide_angle;    /* rad from which it slides down, 0: never */
    float slide_friction;
    float glide_sink;     /* m/s it falls with jump held, 0: does not glide */
    int32_t max_slides;   /* 1 to 64 */
    uint32_t mask;        /* categories it collides with */
    int32_t move_model;   /* 0: takes the wish at once, 1: accelerates, 2: Quake's */
    int32_t coyote_ticks; /* after leaving the ground in which it still jumps */
    int32_t buffer_ticks; /* before landing in which a jump counts */
    int32_t max_jumps;    /* 2: a second one in the air */
} ld_character_spec;
int32_t ld_character_spec_default(ld_character_spec* out);
ld_body ld_character_add(ld_world* w, float px, float py, float pz, const ld_character_spec* spec);
int32_t ld_character_set_input(ld_world* w, ld_body c, float vx, float vy, float vz, int32_t jump);
int32_t ld_character_crouch(ld_world* w, ld_body c, float half_height);
int32_t ld_character_ride(ld_world* w, ld_body c, ld_body vehicle, float sx, float sy, float sz);
int32_t ld_character_get_off(ld_world* w, ld_body c, float x, float y, float z);
int32_t ld_character_get_state(ld_world* w, ld_body c, int32_t* out_mode, int32_t* out_on_ground, ld_body* out_ground);
int64_t ld_world_character_count(ld_world* w);

/* ---- 0.15 (ROADMAP 17.97): worlds larger than float positions and memory. The scene's origin has a double place in the
 * world. ld_world_shift_origin moves the origin by (dx, dy, dz) of the scene: every position that the other calls give or
 * take is less by that from then on, and the simulation goes on alike. Shift by whole numbers, best by powers of two.
 * LD_ERR_STATE with the 2-D water of ld_world_add_water.
 *
 * With ld_world_set_streaming, ld_world_stream (once per tick, between steps) takes out what every observer has left and
 * brings back what one has come near; observers are x y z triples in the world, not in the scene. It works on groups:
 * what is tied by entity parents, joints, ropes, cloth pins and seats comes and goes as one, and never goes when one of it
 * is persistent. A small group of dynamic bodies loads within load_radius and goes beyond unload_radius; with gap = the
 * difference, all others, which may be what it stands on, load within unload_radius + gap and go beyond unload_radius +
 * 2 gap. ld_world_save keeps what is unloaded. spec NULL loads everything and stops. No observer: nothing changes.
 * ld_world_stream returns how many groups came or went; ld_stream_event_get says which (a parcel number is given when a
 * group goes, and is the same when it comes back) and ld_stream_event_list gives, in the same order both times, the
 * handles or numbers the group had until then or has now: every one is new after a return. They last until the next call.
 * ld_world_store_scene adds a scene with its frame at `at` (rot NULL: not turned) as unloaded groups and returns their
 * number; those with a persistent entity are loaded at once. ld_world_export_scene is LD_ERR_STATE while something is
 * unloaded. Not from a callback. */
typedef struct ld_stream_spec {
    double load_radius;   /* m, > 0 */
    double unload_radius; /* m, > load_radius */
    int64_t budget;       /* bodies loaded per call at most (a group is never split), 0: no limit */
    int32_t vertical;     /* 1: distances count height, 0: only x and z */
    int32_t reserved;     /* 0 */
} ld_stream_spec;
#define LD_STREAM_ENTITIES 0
#define LD_STREAM_JOINTS 1
#define LD_STREAM_ROPES 2
#define LD_STREAM_CLOTHS 3
int32_t ld_world_shift_origin(ld_world* w, float dx, float dy, float dz);
int32_t ld_world_get_origin(ld_world* w, double* out_xyz);
int32_t ld_body_get_world_position(ld_world* w, ld_body b, double* out_xyz);
int32_t ld_world_set_streaming(ld_world* w, const ld_stream_spec* spec);
int64_t ld_world_stream(ld_world* w, const double* observers_xyz, int64_t n);
int64_t ld_world_store_scene(ld_world* w, const char* rows, int64_t n, const double* at_xyz, const float* rot_xyzw);
int64_t ld_world_unloaded_count(ld_world* w);
int32_t ld_stream_event_get(ld_world* w, int64_t i, int64_t* out_parcel, int32_t* out_loaded);
int64_t ld_stream_event_list(ld_world* w, int64_t i, int32_t what, int64_t* out, int64_t cap);

/* ---- 0.16 (ROADMAP 17.97): 3-D water that pushes the bodies in it and is pushed by them: they float, sink, splash and
 * carry load by their mass and shape. A tank is a box of nx * ny * nz cells with its lowest corner at lo; its sides and
 * floor hold the water, not the bodies (add static ones for that), and water that a splash throws over the top falls back
 * in. fills holds nfills boxes of 6 cells each, x0 y0 z0 x1 y1 z1, filled from the first corner up to, not with, the
 * second; they may not overlap. ld_water_tank_add returns the tank's number, 0, 1, ..., not used again after a removal.
 * ld_water_tank_get_points is in points (x y z of the water's particles), and one that is too small is LD_ERR_BUFFER,
 * NULL with cap 0 only asks. Tanks are in ld_world_save and the hash with their moving water; a scene holds them as they
 * were filled. They do not survive a level change, and are never unloaded by ld_world_stream. Ropes, cloths, soft bodies
 * and characters do not feel the water. */
typedef struct ld_water_tank_spec {
    float lo_x; /* m */
    float lo_y;
    float lo_z;
    float cell;    /* m, a body narrower than two is felt poorly */
    float density; /* kg / m^3, water: 1000 */
    int32_t nx;    /* cells */
    int32_t ny;
    int32_t nz;
} ld_water_tank_spec;
int64_t ld_water_tank_add(ld_world* w, const ld_water_tank_spec* spec, const int32_t* fills, int64_t nfills);
int32_t ld_water_tank_remove(ld_world* w, int64_t tank);
int64_t ld_water_tank_get_points(ld_world* w, int64_t tank, float* out_xyz, int64_t cap);
int64_t ld_world_water_tank_count(ld_world* w);

#ifdef __cplusplus
}
#endif

#endif /* LUDENS_H */
