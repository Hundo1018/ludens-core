# tier: integration
"""The seam of ROADMAP 17.43: `UndoLog` holds what an edit changed, `SnapshotUndo` the whole world before and after it.

The two worlds of a script start equal and get the same edits, one with each log: every kind in `KINDS`, in a random order,
on random bodies, joints and entities; those in `DRAGS` as three transactions that merge. After each edit, and at each place
on the way back and forth, both worlds are the one that was recorded there (`View`). Each script ends at another place of its
history. There every kind of edit is begun once more and aborted, which must leave nothing, and then both worlds run 120
ticks beside one that was loaded from the save recorded there."""

from collision.collider_set import CompoundSpec, SHAPE_TRIMESH
from embed.entities import NO_ENTITY
from embed.undo import EditLog, SnapshotUndo, UndoLog
from embed.undo_rows import due_of
from embed.world import EmbedWorld, pack_body, unpack_body
from geometry.quat import Quat
from geometry.sdf_grid import SdfGrid
from geometry.vec import Real, Vec3
from harness.runner import Suite
from physics.body_set import MOTION_DYNAMIC, MOTION_KINEMATIC, MOTION_STATIC
from physics.ccd6 import CCD_BULLET
from physics.contact6 import ContactRule, RULE_CONVEYOR, RULE_FRICTION
from physics.joint_ext import D6_LIMITED
from physics.joints6 import AngularDrive, Joint6, JOINT_BROKEN, JOINT_CONE_TWIST, JOINT_D6, JOINT_HINGE
from physics.rigid6 import Inertia3, Pose6, QuatBody6
from physics.serialize import scene_to_bytes
from scheduler.rng import range_i, SplitMix64

comptime DT = 1.0 / 60.0
comptime G = Vec3(0, -9.81, 0, 0)
comptime O = Vec3(0, 0, 0, 0)
comptime X = Vec3(1, 0, 0, 0)
comptime SCRIPTS = 24
comptime SHAPES = "box sphere capsule cylinder hull ellipsoid compound mesh ground sdf"
comptime DRAGS = (
    "place push layer host friction bounce rolling soft damping mass inertia limits motor spring break axis cone rule-change"
    " surface drive-target mesh-shift dig local carry"
)
comptime KINDS = (
    SHAPES + " " + DRAGS + " kick force locks ccd report sensor restless tier kinematic dynamic static freeze move-to delete"
    " delete-arm reshape mesh-edges mesh-paint mesh-carried hills collide join unjoin rule rule-drop drive drive-drop tags keep"
    " parent orphan member leave spawn despawn"
)


def words(text: String) -> List[String]:
    var out = List[String]()
    for x in text.split(" "):
        out.append(String(x))
    return out^


def turn(a: Real) -> Quat:
    return Quat.from_axis_angle(Vec3(0, 1, 0, 0), a)


def run(mut w: EmbedWorld, n: Int):
    for _ in range(n):
        w.physics_tick()


def quad(p: Vec3) -> List[Real]:
    """Four corners; one is higher, so there is an edge between the two triangles."""
    return [p[0] - 2, p[1], p[2] - 2, p[0] + 2, p[1], p[2] - 2, p[0] + 2, p[1], p[2] + 2, p[0] - 2, p[1] + 0.6, p[2] + 2]


def add_shape(mut w: EmbedWorld, kind: String, p: Vec3, r: Real) raises -> Int64:
    """A body of that shape at `p`, about `r` in radius (a mesh, a ground and an SDF are 4 m wide and static)."""
    var b = QuatBody6.at_rest(p, Inertia3.box(1.5, r, r, r))
    var fixed = QuatBody6.at_rest(O, Inertia3.box(1, 1, 1, 1))
    if kind == "box":
        return pack_body(w.scene.add(b^, Vec3(r, r * 0.5, r, 0), False))
    if kind == "sphere":
        return pack_body(w.scene.add_sphere(b^, r, False))
    if kind == "capsule":
        return pack_body(w.scene.add_capsule(b^, r * 0.5, r, False))
    if kind == "cylinder":
        return pack_body(w.scene.add_cylinder(b^, r, r * 0.5, False))
    if kind == "hull":
        return pack_body(w.scene.add_hull(b^, [r, r, r, -r, -r, r, -r, r, -r, r, -r, -r], False))
    if kind == "ellipsoid":
        return pack_body(w.scene.add_ellipsoid(b^, Vec3(r, r * 0.6, r * 0.8, 0), False))
    if kind == "compound":
        var spec = CompoundSpec()
        spec.box(Vec3(r, r * 0.4, r, 0), Vec3(r, 0, 0, 0), turn(0.3))
        spec.sphere(r, Vec3(-r, 0, 0, 0))
        return pack_body(w.scene.add_compound(b^, spec, 2, False))
    if kind == "mesh":
        return pack_body(w.scene.add_trimesh(fixed^, quad(p), [0, 2, 1, 0, 3, 2]))
    if kind == "ground":
        var h = List[Real]()
        for i in range(20 * 18):
            h.append(p[1] - 1 + 0.05 * Real(i % 4))
        return pack_body(w.scene.add_heightfield(fixed^, h, 20, 18, 0.25, p[0] - 2, p[2] - 2))
    var g = SdfGrid(8, Vec3(p[0] - 2, p[1] - 3, p[2] - 2, 0), 0.5)
    for i in range(512):
        g.values[i] = Real((i // 8) % 8) * 0.5 - 2
    return pack_body(w.scene.add_sdf(fixed^, g^))


struct Cast(Movable):
    """What the edits need to find: the handles of a stage, the same in every world made by it."""

    var crates: List[Int64]  # bodies that may be deleted
    var arms: List[Int64]  # so too, with joints and drives
    var ground: Int64
    var root: Int64  # entity with a shelf, a lift and a box that follow it
    var shed: Int64  # entity that may be deleted with what is below it
    var group: Int64
    var fixtures: Int  # slots below this one are the floor, the ground, the SDF and the meshes
    var stays: List[Int64]  # entities that get no other parent, so that no edit deletes them

    def __init__(out self, mut w: EmbedWorld) raises:
        _ = w.add_box(Vec3(0, -0.5, 0, 0), Vec3(40, 0.5, 40, 0), 0, True)
        self.ground = add_shape(w, "ground", Vec3(12, 1.2, 0, 0), 1)
        _ = add_shape(w, "sdf", Vec3(18, 1, 0, 0), 1)
        for i in range(3):
            _ = add_shape(w, "mesh", Vec3(Real(i) * 5, 0.3, 9, 0), 1)
        self.fixtures = len(w.bodies())
        w.set_kinematic(w.bodies()[self.fixtures - 1])

        self.crates = List[Int64]()
        for i in range(6):
            self.crates.append(w.add_box(Vec3(Real(i // 3) * 3, 0.5 + Real(i % 3), -6, 0), Vec3(0.5, 0.5, 0.5, 0), 2, False))
        for k, name in enumerate(words("sphere capsule hull ellipsoid compound sphere capsule hull")):
            var x = 12 + Real(k % 3) if k >= 5 else Real(k) * 3 - 6
            self.crates.append(add_shape(w, name, Vec3(x, 1.5 + Real(k) * 0.1, 0, 0), 0.5))

        # two chains of four with a joint and a drive between neighbours: only the second one is ever cut
        self.arms = List[Int64]()
        self.stays = List[Int64]()
        for c in range(2):
            var hs = List[Int64]()
            for i in range(4):
                hs.append(w.add_box(Vec3(Real(i) - 12, 1 + Real(i % 2) * 0.05, Real(c) * 3, 0), Vec3(0.4, 0.2, 0.2, 0), 1, False))
            var i = unpack_body(hs[0]).index()
            var at = Vec3(0.5, 0, 0, 0)
            _ = w.scene.add_joint(Joint6.hinge(i, i + 1, at, -at, Vec3(0, 1, 0, 0)))
            _ = w.scene.add_joint(Joint6.cone_twist(i + 1, i + 2, at, -at, X, X))
            _ = w.scene.add_joint(Joint6.d6(i + 2, i + 3, at, -at))
            _ = w.scene.add_drive(AngularDrive.make(i, i + 1, turn(0.1), 4, 0.7, 50))
            _ = w.scene.add_drive(AngularDrive.make(i + 1, i + 2, turn(0.2), 4, 0.7, 50))
            if c == 1:
                self.arms = hs.copy()
            else:
                for h in hs:
                    self.stays.append(w.entity_of(h))
        for i in range(3):
            var h = w.add_box(Vec3(Real(i) * 2 - 4, 3, 5, 0), Vec3(0.5, 0.1, 0.5, 0), 1, False)
            w.set_kinematic(h)
            w.set_velocity(h, Vec3(0, 0, 0.1, 0), O)
            self.stays.append(w.entity_of(h))

        # entities: `root` and `shed` with a static shelf, a lift and a box on it that follow, a mark below the shelf
        self.root = w.spawn_entity(NO_ENTITY, Vec3(-8, 0, 8, 0), turn(0.3))
        self.shed = w.spawn_entity(NO_ENTITY, Vec3(-16, 0, 8, 0), turn(-0.4))
        self.group = w.spawn_entity(NO_ENTITY, O, turn(0))
        self.stays.append(self.root)
        self.stays.append(self.group)
        for top in [self.root, self.shed]:
            var at = w.entity_pose(top).pos
            var shelf = w.add_box(at + Vec3(2, 2, 0, 0), Vec3(1, 0.1, 1, 0), 0, True)
            w.set_entity_parent(w.entity_of(shelf), top)
            _ = w.spawn_entity(w.entity_of(shelf), Vec3(0, 1, 0, 0), turn(0.1))
            for k in range(2):
                var lift = w.add_box(at + Vec3(-2, 1 + Real(k), 2 * Real(k), 0), Vec3(1, 0.1, 1, 0), 1, False)
                w.set_kinematic(lift)
                w.set_velocity(lift, Vec3(0, 0.1, 0, 0), O)
                w.set_entity_parent(w.entity_of(lift), top)
                var load = w.add_sphere(at + Vec3(-2, 1.4 + Real(k), 2 * Real(k), 0), 0.3, 1, False)
                if k == 0:
                    w.set_entity_parent(w.entity_of(load), w.entity_of(lift))
                w.add_to_group(w.entity_of(load), self.group)
            w.add_to_group(top, self.group)

        _ = w.scene.add_contact_rule(ContactRule(RULE_CONVEYOR, 0, Vec3(0, 0, 0.1, 0), 0))
        _ = w.scene.add_contact_rule(ContactRule(RULE_FRICTION, self.fixtures, O, 0.9))
        _ = w.scene.add_contact_rule(ContactRule(RULE_FRICTION, 0, O, 0.8))
        w.scene.set_tier_table([4, 2], [4, 2], [1, 2])
        w.scene.set_body_tiers(List[Int](length=len(w.scene.bset), fill=0))
        # free slots, so that an edit that adds a body does not make the table longer
        var spare = List[Int64]()
        for i in range(20):
            spare.append(w.add_sphere(Vec3(Real(i), 30, 0, 0), 0.1, 1, False))
        for h in spare:
            w.remove(h)

    def loose(self, w: EmbedWorld, hs: List[Int64], mut rng: SplitMix64) raises -> Int64:
        """One of `hs` that is still there and moves by itself."""
        var left = List[Int64]()
        for h in hs:
            if w.is_alive(h) and w.scene.bset.is_dynamic(unpack_body(h).index()):
                left.append(h)
        return one(left, rng)

    def things(self, mut w: EmbedWorld) raises -> List[Int64]:
        """The entities without the fixtures'."""
        var out = List[Int64]()
        for e in w.entities():
            var h = w.body_of(e)
            if h < 0 or unpack_body(h).index() >= self.fixtures:
                out.append(e)
        return out^


def one[T: ImplicitlyCopyable](xs: List[T], mut rng: SplitMix64) raises -> T:
    if len(xs) == 0:
        raise Error("nothing left for this edit")
    return xs[range_i(rng, 0, len(xs))]


def body(w: EmbedWorld, mut rng: SplitMix64, motion: Int, mesh: Bool = False) raises -> Int64:
    """A body that moves as `motion` says; with `mesh` a triangle mesh, else one that is not a fixture."""
    var found = List[Int64]()
    for h in w.bodies():
        var i = unpack_body(h).index()
        if w.scene.bset.motion[i] == motion and (w.scene.colliders.shape[i] == SHAPE_TRIMESH) == mesh:
            found.append(h)
    return one(found, rng)


def joint(w: EmbedWorld, mut rng: SplitMix64, kind: Int, first: Int = 0) raises -> Int:
    """A joint of that kind, or with -1 of any, from slot `first` on."""
    var found = List[Int]()
    for j in range(first, len(w.scene.joints)):
        var k = w.scene.joints[j].kind
        if k != JOINT_BROKEN and (k == kind or kind < 0):
            found.append(j)
    return one(found, rng)


def undrive(mut w: EmbedWorld, h: Int64):
    var i = unpack_body(h).index()
    var kept = List[AngularDrive]()
    for d in w.scene.drives:
        if d.a != i and d.b != i:
            kept.append(d)
    w.scene.drives = kept^


def cut(mut w: EmbedWorld, h: Int64) raises:
    """Remove a body with the joints and drives that hold it."""
    var i = unpack_body(h).index()
    for j in range(len(w.scene.joints)):
        var x = w.scene.joints[j]
        if x.kind != JOINT_BROKEN and (x.a == i or x.b == i):
            w.remove_joint(j)
    undrive(w, h)
    w.remove(h)


def rule(w: EmbedWorld, mut rng: SplitMix64) raises -> Int:
    var found = List[Int]()
    for k in range(len(w.scene.rules)):
        if w.scene.rules[k].body >= 0:
            found.append(k)
    return one(found, rng)


def edit[L: EditLog](kind: String, mut w: EmbedWorld, mut log: L, cast: Cast, seed: UInt64, x: Real) raises:
    """One edit of that kind, named to `log` the way an editor does. The seed picks what it is done to, `x` in 0 .. 1 is
    the value it gives."""
    var rng = SplitMix64(seed)
    var at = Vec3(Real(range_i(rng, -60, 60)) * 0.1, 0.6 + x * 3, Real(range_i(rng, -60, 60)) * 0.1, 0)
    if kind in words(SHAPES):
        log.created(w, add_shape(w, kind, at, 0.2 + x * 0.3))
    elif kind in words("delete reshape"):
        var h = cast.loose(w, cast.crates, rng)
        log.touch(w, h)
        cut(w, h)
        if kind == "reshape":
            w.reserve_slot(h)
            _ = add_shape(w, one(words(SHAPES), rng), at, 0.4)
    elif kind == "delete-arm":
        var h = cast.loose(w, cast.arms, rng)
        log.touch(w, h)
        cut(w, h)
    elif kind in words("mesh-edges mesh-paint mesh-shift"):
        var h = body(w, rng, MOTION_STATIC, True)
        log.touch(w, h)
        if kind == "mesh-edges":
            w.scene.set_mesh_active_angle(unpack_body(h), 1)
        elif kind == "mesh-paint":
            w.scene.set_triangle_materials(unpack_body(h), [2, 3])
        else:
            w.scene.colliders.move_trimesh(unpack_body(h).index(), quad(at))
    elif kind == "mesh-carried":
        var h = body(w, rng, MOTION_STATIC, True)
        log.touch(w, h)
        w.set_kinematic(h)
        w.teleport(h, Vec3(x, 0.1, 0, 0), turn(x))
        w.scene._refresh_kinematic_meshes()
    elif kind == "dig":
        log.touch_terrain(w, cast.ground, 12 + x, 0, 0.8)
        _ = w.scene.deform_heightfield(unpack_body(cast.ground), 12 + x, 0, 0.8, -0.3)
    elif kind == "hills":
        log.touch(w, cast.ground)
        for k in range(3):
            _ = w.scene.deform_heightfield(unpack_body(cast.ground), 10.5 + Real(k) * 1.5, Real(k) - 1, 0.6, 0.2)
    elif kind in words("limits motor spring break axis cone collide unjoin"):
        var j: Int
        if kind == "unjoin":
            j = joint(w, rng, -1, 3)  # not of the first chain
        else:
            j = joint(w, rng, JOINT_D6 if kind == "axis" else JOINT_CONE_TWIST if kind == "cone" else JOINT_HINGE)
        log.touch_joint(w, j)
        edit_joint(kind, w, j, x)
    elif kind == "join":
        var a = unpack_body(body(w, rng, MOTION_DYNAMIC)).index()
        var b = unpack_body(cast.loose(w, cast.crates, rng)).index()
        if a == b:
            b = 0
        var made: List[Joint6] = [
            Joint6.ball(a, b, X, -X), Joint6.distance(a, b, O, O, 1 + x), Joint6.weld(a, b, X, O, turn(x)),
            Joint6.slider(a, b, O, O, X), Joint6.universal(a, b, X, O, X, Vec3(0, 1, 0, 0)), Joint6.gear(a, b, X, X, 2),
            Joint6.pulley(a, b, O, O, at, -at, 9, 2),
        ]
        log.created_joint(w, w.scene.add_joint(one(made, rng)))
    elif kind in words("rule rule-change rule-drop"):
        var r = ContactRule(RULE_CONVEYOR, unpack_body(body(w, rng, MOTION_DYNAMIC)).index(), Vec3(x, 0, 1, 0), 0)
        if kind == "rule":
            _ = w.scene.add_contact_rule(r)
        elif kind == "rule-change":
            w.scene.set_contact_rule(rule(w, rng), r)
        else:
            w.scene.remove_contact_rule(rule(w, rng))
    elif kind == "surface":
        w.set_material_friction(range_i(rng, 0, 4), x)
        w.set_material_softness(range_i(rng, 0, 4), 20 + x, 1)
    elif kind == "drive":
        var a = unpack_body(body(w, rng, MOTION_DYNAMIC)).index()
        _ = w.scene.add_drive(AngularDrive.make(0, a, turn(x), 3, 1, 5))
    elif kind == "drive-target":
        w.scene.drives[0].target = turn(x)
    elif kind == "drive-drop":
        w.scene.drives.shrink(len(w.scene.drives) - 1)
    elif kind in words("tags keep local carry parent orphan member leave spawn despawn"):
        edit_entity(kind, w, log, cast, rng, at, x)
    else:
        var other = kind in words("dynamic static move-to")
        var h = body(w, rng, MOTION_KINEMATIC if other else MOTION_DYNAMIC)
        log.touch(w, h)
        edit_body(kind, w, h, at, x)


def edit_body(kind: String, mut w: EmbedWorld, h: Int64, at: Vec3, x: Real) raises:
    var id = unpack_body(h)
    var i = id.index()
    if kind == "place":
        w.teleport(h, at, turn(x))
    elif kind == "push":
        w.set_velocity(h, Vec3(x, 0, -x, 0), Vec3(0, x, 0, 0))
    elif kind == "kick":
        w.apply_impulse(h, Vec3(x, 1, 0, 0))
    elif kind == "force":
        w.scene.add_force(id, Vec3(0, 20 * x, 0, 0))
        w.scene.add_torque(id, Vec3(x, 0, 0, 0))
    elif kind == "layer":
        w.set_layer(h, UInt32(Int(2 + 9 * x)), 0xFFFFFFFB)
    elif kind == "host":
        w.set_user(h, UInt64(Int(100 * x)))
        w.set_material(h, UInt32(Int(1 + 10 * x)))
    elif kind == "friction":
        w.scene.set_friction(i, x)
        w.scene.set_static_friction(i, x + 0.1)
        w.scene.set_friction_combine(i, 3)
    elif kind == "bounce":
        w.scene.set_restitution(i, x * 0.5)
        w.scene.set_restitution_combine(i, 2)
    elif kind == "rolling":
        w.scene.set_rolling_resistance(i, x * 0.01)
        w.scene.set_spinning_resistance(i, x * 0.02)
    elif kind == "soft":
        w.scene.set_contact_softness(i, 10 + x, 2)
        w.scene.set_adhesion(i, x)
    elif kind == "damping":
        w.scene.set_damping(id, x, x * 0.5)
        w.scene.set_gravity_scale(id, 1 - x)
        w.scene.set_max_velocity(id, 5 + x, 9)
    elif kind == "locks":
        w.scene.set_axis_locks(id, False, False, True, True, False, False)
    elif kind == "mass":
        w.scene.set_mass(id, 1 + x)
    elif kind == "inertia":
        w.scene.set_inertia(id, Inertia3.box(2 + x, 1, 1, 2))
    elif kind == "ccd":
        w.scene.set_ccd_mode(id, CCD_BULLET)
    elif kind == "report":
        w.scene.set_contact_reporting(id, True)
    elif kind == "sensor":
        w.scene.set_sensor(i, True)
    elif kind == "restless":
        w.scene.set_can_sleep(id, False)
        w.scene.set_sleep_thresholds(id, x, x)
    elif kind == "tier":
        var tiers = List[Int]()
        for k in range(len(w.scene.bset)):
            tiers.append(1 - w.scene.body_tier(k) if k == i else w.scene.body_tier(k))
        w.scene.set_body_tiers(tiers)
    elif kind == "kinematic":
        w.set_kinematic(h)
    elif kind == "dynamic":
        w.scene.set_dynamic(id)
    elif kind == "static":
        w.scene.set_static(id)
    elif kind == "freeze":
        w.scene.freeze(id)
    elif kind == "move-to":
        w.scene.move_to(id, Pose6(at, turn(x)), DT)
    else:
        raise Error("no such edit: " + kind)


def edit_joint(kind: String, mut w: EmbedWorld, j: Int, x: Real) raises:
    if kind == "limits":
        w.set_joint_limits(j, -x, x)
    elif kind == "motor":
        w.set_joint_motor(j, 1, x, 5)
    elif kind == "spring":
        w.set_joint_spring(j, 2 + x, 0.5, x)
    elif kind == "break":
        w.set_joint_break(j, 1000 + x, 2000)
    elif kind == "axis":
        w.scene.set_d6_axis(j, 4, D6_LIMITED, -x, x)
    elif kind == "cone":
        w.scene.set_cone_limit(j, x)
    elif kind == "collide":
        w.scene.set_collide_connected(j, x > 0.5)
    else:
        w.remove_joint(j)


def edit_entity[L: EditLog](
    kind: String, mut w: EmbedWorld, mut log: L, cast: Cast, mut rng: SplitMix64, at: Vec3, x: Real
) raises:
    var es = cast.things(w)
    var e = one(es, rng)
    if kind == "tags":
        log.touch_entity(w, e, below=False)
        w.set_entity_tags(e, w.entity_tags(e) ^ 9)
    elif kind == "keep":
        log.touch_entity(w, e, below=False)
        w.set_persistent(e, not w.is_persistent(e))
    elif kind == "local":
        log.touch_entity(w, cast.root)
        w.set_entity_local_pose(cast.root, at, turn(x))
    elif kind == "carry":
        log.touch_entity(w, cast.root)
        w.teleport_entity(cast.root, at, turn(x))
    elif kind == "parent":
        while True:
            e = one(es, rng)
            var to = one(es, rng)
            if w.entity_parent(e) == to or e in cast.stays:
                continue
            log.touch_entity(w, e)
            try:
                w.set_entity_parent(e, to)
                return
            except:
                pass  # `to` is `e`, or below it
    elif kind == "orphan":
        while w.entity_parent(e) == NO_ENTITY:
            e = one(es, rng)  # what is below `root` always has a parent
        log.touch_entity(w, e)
        w.set_entity_parent(e, NO_ENTITY)
    elif kind == "member":
        while e in w.group_members(cast.group) or e == cast.group:
            e = one(es, rng)
        log.touch_entity(w, e, below=False)
        w.add_to_group(e, cast.group)
    elif kind == "leave":
        e = one(w.group_members(cast.group), rng)
        log.touch_entity(w, e, below=False)
        w.remove_from_group(e, cast.group)
    elif kind == "spawn":
        var top = w.spawn_entity(e, at, turn(x))
        var h = w.add_box(at, Vec3(0.2, 0.2, 0.2, 0), 1, True)
        w.set_entity_parent(w.entity_of(h), top)
        log.created_entity(w, top)
    else:
        log.touch_entity(w, cast.shed)
        for h in w.bodies():
            if is_below(w, w.entity_of(h), cast.shed):
                undrive(w, h)
        w.despawn_entity(cast.shed)


def is_below(mut w: EmbedWorld, e: Int64, top: Int64) raises -> Bool:
    var at = e
    while at != NO_ENTITY and at != top:
        at = w.entity_parent(at)
    return at == top


struct View(Copyable, Equatable, Movable):
    """A world without what an undo cannot give back: how often each free slot was used, the slots of joints that were made
    after the last one that is there, the impulses of the last step."""

    var scene: List[UInt8]
    var rest: List[UInt64]  # entities, the host's values

    def __init__(out self, mut w: EmbedWorld) raises:
        var c = EmbedWorld(DT, G)
        c.load(w.save())
        ref sc = c.scene
        for i in range(len(sc.bset)):
            if sc.bset.is_removed(i):
                sc.bset.generation[i] = 0
        sc.bset.gen_hwm = sc.bset.generation.copy()
        sc.bset.gen_new = 0
        sc.cache.clear()
        var n = len(sc.joints)
        while n > 0 and sc.joints[n - 1].kind == JOINT_BROKEN:
            n -= 1
        sc.joints.shrink(n)
        sc.jext.shrink(n)
        sc.break_force.shrink(n)
        sc.break_torque.shrink(n)
        sc.peak_force.shrink(n)
        sc.peak_torque.shrink(n)
        for j in range(n):
            sc.joints[j].acc = O
            sc.joints[j].acc_ang = O
            sc.jext[j] = sc.jext[j].at_rest()
        for d in range(len(sc.drives)):
            sc.drives[d].acc = O
        self.scene = scene_to_bytes(sc)
        self.rest = List[UInt64]()
        for h in w.bodies():
            self.rest.append(w.get_user(h))
            self.rest.append(UInt64(w.get_material(h)))
        for e in w.entities():
            var p = w.entity_pose(e)
            var q = w.entity_local_pose(e)
            for v in [p.pos[0], p.pos[1], p.pos[2], p.rot.x, p.rot.y, p.rot.z, p.rot.w]:
                self.rest.append(UInt64(v.to_bits()))
            for v in [q.pos[0], q.pos[1], q.pos[2], q.rot.x, q.rot.y, q.rot.z, q.rot.w]:
                self.rest.append(UInt64(v.to_bits()))
            for v in [e, w.body_of(e), w.entity_parent(e), Int64(Int(w.is_persistent(e))), Int64(Int(w.ents.follows(w.ents.unpack(e), w.scene.bset)))]:
                self.rest.append(UInt64(v))
            self.rest.append(w.entity_tags(e))
            self.rest.append(due_of(w, w.ents.unpack(e)))
            for list in [w.entity_children(e), w.entity_groups(e), w.group_members(e)]:
                self.rest.append(UInt64(len(list)))
                for v in list:
                    self.rest.append(UInt64(v))


def cold(mut w: EmbedWorld):
    """Forget the impulses of the last step."""
    w.scene.cache.clear()
    for j in range(len(w.scene.joints)):
        w.scene.joints[j].acc = O
        w.scene.joints[j].acc_ang = O
        w.scene.jext[j] = w.scene.jext[j].at_rest()
    for d in range(len(w.scene.drives)):
        w.scene.drives[d].acc = O


struct Side[L: EditLog](Movable):
    """A world, its log and what is wrong with them so far."""

    var w: EmbedWorld
    var cast: Cast
    var log: Self.L
    var wrong: List[String]

    def __init__(out self, var log: Self.L) raises:
        self.w = EmbedWorld(DT, G)
        self.cast = Cast(self.w)
        self.log = log^
        self.wrong = List[String]()
        run(self.w, 70)

    def is_at(mut self, want: View, what: String) raises:
        if View(self.w) != want:
            self.wrong.append(what)

    def commit(mut self, x: Edit, key: Int) raises:
        """The edit, and whether it is one step more."""
        var n = self.log.steps()
        var drag = x.kind in words(DRAGS)
        for i in range(3 if drag else 1):
            self.log.begin(self.w, x.kind, key if drag else 0)
            edit(x.kind, self.w, self.log, self.cast, x.seed, Real(0.3) * Real(i + 1))
            self.log.commit(self.w)
        if self.log.steps() != n + 1:
            self.wrong.append(x.kind + ": " + String(self.log.steps() - n) + " steps")

    def abort(mut self, x: Edit) raises -> Bool:
        """Is there something to do the edit to?"""
        var done = True
        self.log.begin(self.w, x.kind)
        try:
            edit(x.kind, self.w, self.log, self.cast, x.seed, 0.5)
        except:
            done = False
        self.log.abort(self.w)
        return done


@fieldwise_init
struct Edit(Copyable, Movable):
    var kind: String
    var seed: UInt64


def every_kind(seed: Int) -> List[Edit]:
    """Each once, in random order."""
    var out = List[Edit]()
    for kind in words(KINDS):
        out.append(Edit(kind, UInt64(seed * 1000 + len(out))))
    var rng = SplitMix64(UInt64(seed))
    for i in range(len(out) - 1, 0, -1):
        out.swap_elements(i, range_i(rng, 0, i + 1))
    return out^


def script(edits: List[Edit], end: Int, mut aborted: Int) -> List[String]:
    """What goes wrong when both logs do these edits and go to place `end` at last."""
    var wrong = List[String]()
    var doing = String()
    try:
        play(edits, end, wrong, aborted, doing)
    except e:
        wrong.append(doing + " raised: " + String(e))
    return wrong^


def play(edits: List[Edit], end: Int, mut wrong: List[String], mut aborted: Int, mut doing: String) raises:
    var a = Side(UndoLog())
    var b = Side(SnapshotUndo())
    var views: List[View] = [View(a.w)]
    var saves: List[List[UInt8]] = [a.w.save()]
    var n = len(edits)
    for k in range(n):
        doing = edits[k].kind
        a.commit(edits[k], k + 1)
        b.commit(edits[k], k + 1)
        views.append(View(a.w))
        saves.append(a.w.save())
        b.is_at(views[k + 1], doing)
        if views[k + 1] == views[k]:
            wrong.append(doing + " changed nothing")

    var at = n
    for to in [0, n, end]:
        while at != to:
            var back = at > to
            doing = "undo of " + edits[at - 1].kind if back else "redo of " + edits[at].kind
            var ok = a.log.undo(a.w) and b.log.undo(b.w) if back else a.log.redo(a.w) and b.log.redo(b.w)
            at += -1 if back else 1
            a.is_at(views[at], doing)
            b.is_at(views[at], doing)
            if not ok:
                wrong.append(doing + ": refused")

    for x in edits:
        doing = "abort of " + x.kind
        var done = a.abort(x)
        if b.abort(x) != done:
            wrong.append(doing + ": only one world has something to do it to")
        aborted += Int(done)
        a.is_at(views[at], doing)
        b.is_at(views[at], doing)

    var c = EmbedWorld(DT, G)
    c.load(saves[at])
    for h in c.bodies():
        c.set_material(h, a.w.get_material(h))
    cold(a.w)
    cold(b.w)
    cold(c)
    for t in range(120):
        doing = "tick " + String(t + 1)
        run(a.w, 1)
        run(b.w, 1)
        run(c, 1)
        if t < 3 or t % 10 == 9:
            var want = View(c)
            a.is_at(want, doing)
            b.is_at(want, doing)
    for x in a.wrong:
        wrong.append("UndoLog, " + x)
    for x in b.wrong:
        wrong.append("SnapshotUndo, " + x)


def shrink(var edits: List[Edit], var end: Int) -> List[Edit]:
    """A shorter script that goes wrong too, for whoever has to find out why."""
    var k = 0
    var n = 0
    while k < len(edits):
        var less = edits.copy()
        _ = less.pop(k)
        if len(script(less, min(end, len(less)), n)) > 0:
            edits = less^
        else:
            k += 1
    return edits^


def main() raises:
    var s = Suite("undo_parity")
    var n = len(words(KINDS))
    var bad = 0
    var aborted = 0
    for seed in range(SCRIPTS):
        var edits = every_kind(seed)
        var end = seed * n // (SCRIPTS - 1)
        var wrong = script(edits, end, aborted)
        if len(wrong) == 0:
            continue
        bad += 1
        for x in wrong[: min(4, len(wrong))]:
            print("script", seed, x)
        if bad == 1:
            var least = shrink(edits^, end)
            var line = String("wrong with only")
            for x in least:
                line += " " + x.kind
            print(line + ":", script(least, min(end, len(least)), aborted)[0])
    s.eqi(bad, 0, String(SCRIPTS) + " scripts of " + String(n) + " kinds of edit: both logs give back every world that was recorded")
    s.check(aborted > SCRIPTS * n * 9 // 10, "nine in ten of the edits were possible once more, and aborted")
    s.finish()
