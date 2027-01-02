"""Scene read/write for an editor (ROADMAP 17.12, ludens-core #82).

A scene is the authored content of a world: settings plus its bodies. It is not the deterministic snapshot
(`EmbedWorld.save`, which also holds warm-start caches, sleep timers and the tick) and it carries no file
format. The file format is the host's: ludens-engine defines it (ludens-engine #9) and reads / writes the flat
`SceneField` list below, so a new body property is one new path here and no format change.

  `export_scene(world)`            -> `SceneDoc`        what an editor shows
  `import_scene(world, doc)`       fills an EMPTY world; bit-exact against the snapshot path (test_scene_io)
  `instantiate(world, doc, parent)` (embed/levels.mojo) adds the scene to a world that has something in it
  `scene_to_fields` / `scene_from_fields`   the doc as (path, canonical text) rows, and back
  `scene_diff` / `scene_apply`     the rows that differ between two scenes, and applying them (prefab overrides)

It holds box, sphere, capsule, hull, mesh and heightfield bodies (dynamic, static, kinematic) with pose, velocity,
collision layer, host material and host user data, the per-body physics properties (`BodyProps`: friction, restitution,
damping, gravity scale, speed caps, contact model, sleep, CCD, axis locks), the material table, joints, ropes, cloths, characters,
water tanks as they are filled at the start, entities, gravity, the step and the solver settings. Everything else a world can hold (softs, rules, fractured objects, the 2-D water tank,
custom inertia tensors, per-body gravity zones, frozen bodies, pending forces) is REFUSED by `export_scene` with a
message that names it, never dropped silently.

A hull, mesh or heightfield is written as the id of its shape asset (`asset = @<16 hexadecimal digits>`), without its
vertices: the host says what an id is with `EmbedWorld.define_hull` / `define_trimesh` / `define_heightfield` before it
imports, and an id that is not defined is refused by name before the world changes. A body made from vertices
directly (`EmbedWorld.add_hull`) has no id and is refused.

Entities (ROADMAP 17.97) are in the document when the world has more than one plain entity per body: `entities`, each
with its parent, its body or a local pose, dimension, tags and persistent mark, and `members`, who is in which group.

Real numbers are written as `Float64` text, which round-trips every `Real` bit for bit, so
document -> text -> document changes nothing.
"""
from std.math import isfinite
from collision.collider_set import ShapeKind
from ecs.entity import Entity
from ecs.relations import CHILD_OF, MEMBER_OF
from ecs.transform import Transform
from embed.entities import BodyLocal, EntityDim, EntityPersistent, EntityPose, NO_ENTITY, check_dim, pack_entity
from embed.characters import CharacterSpec, WorldCharacter
from embed.cloths import ClothPin, ClothSpec, cloth_mesh_error
from embed.water_tanks import TankSpec, WaterFill
from embed.ropes import RopeEnd, RopeHold, RopeSpec
from embed.assets import AssetKind, place_asset, turned
from embed.world import EmbedWorld, asset_text, pack_body, unpack_body
from geometry.quat import Quat
from geometry.vec import Real, Vec3
from physics.body_set import BodyId, CcdMode
from collision.material import Combine
from physics.joint_ext import MotorMode
from physics.joints6 import JointKind, Joint6
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from embed.world_error import WorldError

comptime SCENE_FORMAT_VERSION = 1
enum BodyKind(Equatable, ImplicitlyCopyable, Writable):
    """The shapes scene v1 can hold. A scene file names them by word."""

    case box
    case sphere
    case capsule  # size = (radius, half length of the cylinder part, 0)
    # the shape is in the asset `SceneBody.asset` (17.97 slice 6), `size` is not used
    case hull  # `pos` and `rot` are those of the centre of mass and the principal axes, as `EmbedWorld.state` has them
    case mesh  # static or kinematic
    case heightfield  # static, not turned

    def word(self) -> String:
        match self:
            case .box:
                return "box"
            case .sphere:
                return "sphere"
            case .capsule:
                return "capsule"
            case .hull:
                return "hull"
            case .mesh:
                return "mesh"
            case .heightfield:
                return "heightfield"

    def has_asset(self) -> Bool:
        return self == .hull or self == .mesh or self == .heightfield

enum ChangeKind(Equatable, ImplicitlyCopyable, Writable):
    case added
    case removed
    case changed


@fieldwise_init
struct BodyProps(Copyable, Movable):
    """The per-body physics properties the solver reads (ROADMAP 17.23, 17.46, 17.48, 17.50). Every default is
    the value a body has before any setter is called, so a scene that never sets one is bit-identical to before."""
    var friction: Real  # < 0 = unset (the step's default friction)
    var static_friction: Real  # < 0 = same as `friction`
    var restitution: Real
    var friction_combine: Combine
    var restitution_combine: Combine
    var lin_damping: Real
    var ang_damping: Real
    var gravity_scale: Real
    var max_lin: Real  # <= 0 = no cap
    var max_ang: Real
    var rolling: Real
    var spinning: Real
    var contact_hertz: Real  # 0 = the step's
    var contact_zeta: Real
    var adhesion: Real
    var can_sleep: Bool
    var ccd_mode: CcdMode
    var report: Bool
    var sleep_lin: Real  # < 0 = the config's
    var sleep_ang: Real
    var locks: Int  # bits 0..2 linear x/y/z, bits 3..5 angular x/y/z

    @staticmethod
    def defaults() -> Self:
        return Self(
            Real(-1), Real(-1), Real(0), Combine.average, Combine.maximum, Real(0), Real(0), Real(1), Real(0), Real(0),
            Real(0), Real(0), Real(0), Real(0), Real(0), True, CcdMode.auto, False, Real(-1), Real(-1), 0,
        )


@fieldwise_init
struct SceneBody(Copyable, Movable):
    var kind: BodyKind
    var size: Vec3  # box: half extents; sphere: radius in x
    var mass: Real  # dynamic bodies; 0 for a static body
    var is_static: Bool
    var pos: Vec3
    var rot: Quat
    var vel: Vec3
    var omega: Vec3
    var category: UInt32
    var mask: UInt32
    var material: UInt32
    var user: UInt64
    var props: BodyProps
    var kinematic: Bool  # moved by its velocity, unaffected by forces (17.24); `mass` is kept for inertia
    var asset: UInt64  # of a hull, mesh or height field; 0 for the others

    @staticmethod
    def empty() -> Self:
        """A placeholder record (a body that does not exist): a unit box at the origin with default properties."""
        return Self(
            BodyKind.box, Vec3(1, 1, 1, 0), Real(1), False, Vec3(0, 0, 0, 0), Quat.identity(), Vec3(0, 0, 0, 0),
            Vec3(0, 0, 0, 0), 1, 0xFFFFFFFF, 0, 0, BodyProps.defaults(), False, 0,
        )


@fieldwise_init
struct SceneMaterial(Copyable, Movable):
    """One entry of the surface material table (ROADMAP 17.50): friction and/or contact softness of material `id`.
    `mu < 0` = no friction set, `hertz <= 0` = no softness set."""
    var id: Int
    var mu: Real
    var hertz: Real
    var zeta: Real


struct SceneDoc(Copyable, Movable):
    var version: Int
    var dt: Float64
    var gravity: Vec3
    var iters: Int
    var substeps: Int
    var bodies: List[SceneBody]
    var materials: List[SceneMaterial]
    var joints: List[SceneJoint]
    var ropes: List[SceneRope]
    var cloths: List[SceneCloth]
    var tanks: List[TankSpec]  # as they start, not how the water runs
    var characters: List[SceneCharacter]
    var entities: List[SceneEntity]  # empty: one plain entity per body
    var members: List[SceneMember]

    def __init__(out self):
        self.version = SCENE_FORMAT_VERSION
        self.dt = 1.0 / 60.0
        self.gravity = Vec3(0, 0, 0, 0)
        self.iters = 1
        self.substeps = 1
        self.bodies = List[SceneBody]()
        self.materials = List[SceneMaterial]()
        self.joints = List[SceneJoint]()
        self.ropes = List[SceneRope]()
        self.cloths = List[SceneCloth]()
        self.tanks = List[TankSpec]()
        self.characters = List[SceneCharacter]()
        self.entities = List[SceneEntity]()
        self.members = List[SceneMember]()


@fieldwise_init
struct SceneEntity(Copyable, Movable):
    """An entity of the scene, named by its position in `SceneDoc.entities`. A parent comes before its children, and
    children are in the order they were attached. The pose of one with a body is the body's; the pose here is that of an
    entity without one, in its parent's frame."""

    var parent: Int  # position in `entities`, -1 for a root
    var body: Int  # position in `bodies`, -1 for none
    var pos: Vec3
    var rot: Quat
    var dim: Int
    var plane: Int
    var tags: UInt64
    var persistent: Bool

    @staticmethod
    def plain(parent: Int, body: Int) -> Self:
        return Self(parent, body, Vec3(0, 0, 0, 0), Quat.identity(), 3, -1, 0, False)


@fieldwise_init
struct SceneMember(Copyable, ImplicitlyCopyable, Movable):
    """`entity` is in the group `group`, both positions in `SceneDoc.entities`; listed in an order they can have joined."""

    var entity: Int
    var group: Int


def _combine_of(code: Int, p: String) raises WorldError -> Combine:
    guard case .some(mode) = Combine.from_code(code) else:
        raise Error("scene_from_fields: `" + p + "friction_combine` and `restitution_combine` must be -1 .. 3, got " + String(code))
    return mode


def _ccd_of(code: Int, at: String) raises WorldError -> CcdMode:
    guard case .some(mode) = CcdMode.from_code(code) else:
        raise Error(at + "ccd must be 0, 1 or 2")
    return mode


@fieldwise_init
struct SceneJoint(Copyable, Movable):
    """A joint between two bodies, named by their position in `SceneDoc.bodies`. `kind` is ball,
    distance, hinge or weld; `rest` is the distance of a distance joint; `axis_a` / `axis_b` are
    the hinge axes (a weld keeps its reference rotation in `axis_a` and `rest`, as `Joint6.weld` does).

    The rest are the settings `ContactScene6.set_joint_limits / set_joint_motor / set_joint_spring / set_joint_break`
    take, with a new joint's values by default (`SceneJoint.plain`): no limit, no motor, spring hertz 0, break
    thresholds Real.max. A group's rows are written only when one of its values differs from that default."""
    var kind: JointKind
    var a: Int
    var b: Int
    var la: Vec3
    var lb: Vec3
    var rest: Real
    var axis_a: Vec3
    var axis_b: Vec3
    var lim_on: Bool
    var lo: Real
    var hi: Real
    var motor: MotorMode
    var target: Real
    var max_force: Real
    var m_hertz: Real
    var m_zeta: Real
    var s_hertz: Real
    var s_zeta: Real
    var s_rest: Real
    var break_force: Real
    var break_torque: Real

    @staticmethod
    def plain(kind: JointKind, a: Int, b: Int, la: Vec3, lb: Vec3, rest: Real, axis_a: Vec3, axis_b: Vec3) -> Self:
        """A joint with no limit, motor, spring or break threshold."""
        return Self(kind, a, b, la, lb, rest, axis_a, axis_b, False, 0, 0, MotorMode.off, 0, 0, 0, 0, 0, 0, 0, Real.max, Real.max)

    def has_limit(self) -> Bool:
        return self.lim_on or self.lo != 0 or self.hi != 0

    def has_motor(self) -> Bool:
        return self.motor != MotorMode.off or self.target != 0 or self.max_force != 0 or self.m_hertz != 0 or self.m_zeta != 0

    def has_spring(self) -> Bool:
        return self.s_hertz != 0 or self.s_zeta != 0 or self.s_rest != 0

    def has_break(self) -> Bool:
        return self.break_force < Real.max or self.break_torque < Real.max


@fieldwise_init
struct SceneRopeEnd(Copyable, ImplicitlyCopyable, Movable):
    var hold: RopeHold
    var body: Int  # position in `SceneDoc.bodies`, -1 unless a body holds it
    var at: Vec3  # in the body's frame, else in the scene's


@fieldwise_init
struct SceneRope(Copyable, Movable):
    """A rope as it is laid: what it is made of and what holds its ends. Where its particles hang is not in a scene, an
    import lays it anew. Its joint is not in `SceneDoc.joints`; an import makes the joints first, then the ropes."""

    var a: SceneRopeEnd
    var b: SceneRopeEnd
    var spec: RopeSpec


@fieldwise_init
struct SceneCharacter(Copyable, Movable):
    """A character as it is made; its capsule is a kinematic body of the scene. What it was doing is not in a scene."""

    var body: Int  # position in `SceneDoc.bodies`
    var spec: CharacterSpec


@fieldwise_init
struct ScenePin(Copyable, ImplicitlyCopyable, Movable):
    var vertex: Int
    var body: Int  # position in `SceneDoc.bodies`, -1 for the world
    var at: Vec3  # in the body's frame, else in the scene's


@fieldwise_init
struct SceneCloth(Copyable, Movable):
    """A cloth as it is made: its mesh, by asset id, where that is put, and what holds it. How it hangs is not in a scene."""

    var asset: UInt64
    var pos: Vec3
    var rot: Quat
    var pins: List[ScenePin]
    var spec: ClothSpec


@fieldwise_init
struct SceneField(Copyable, Movable):
    """One row of a scene: a dotted path and the canonical text of its value."""
    var path: String
    var text: String


@fieldwise_init
struct SceneChange(Copyable, Movable):
    var kind: ChangeKind
    var path: String
    var before: String  # empty when added
    var after: String  # empty when removed


# ------------------------------------------------------------------ export


def _same_inertia(a: Inertia3, b: Inertia3) -> Bool:
    return a.mass == b.mass and a.ix == b.ix and a.iy == b.iy and a.iz == b.iz


def _kind_of(k: AssetKind) -> BodyKind:
    match k:
        case .hull:
            return BodyKind.hull
        case .mesh:
            return BodyKind.mesh
        case .heightfield:
            return BodyKind.heightfield


def _check_as_asset(world: EmbedWorld, i: Int, asset: UInt64) raises WorldError:
    """Is the body in slot `i` what its record will give: the asset, at its pose and with its mass? Raises when it is not:
    dug terrain, edited edge flags or triangle materials, a mesh put elsewhere without its vertices, another inertia."""
    var what = "export_scene: body " + String(i) + " "
    if asset not in world.assets:
        raise Error(what + "is made from " + asset_text(asset) + ", which this world has no definition of")
    ref a = world.assets[asset]
    ref bs = world.scene.bset
    ref b = bs.bodies[i]
    var is_static = a.kind != AssetKind.hull or bs.is_static(i)
    var made = ContactScene6[QuatBody6]()
    var id = place_asset(made, a, b.pos, b.q, b.inertia.mass, is_static)
    var row = world.scene.colliders.row(i)
    var moved = world.scene.kinematic_mesh(i)
    if a.kind == AssetKind.heightfield and len(moved) > 0:
        # its heights are still those of the place where it was made: compare it there (#458)
        var home = Vec3(b.pos[0], -moved[1], b.pos[2], 0)
        made = ContactScene6[QuatBody6]()
        id = place_asset(made, a, home, b.q, b.inertia.mass, is_static)
        if moved[0] == a.ox and moved[2] == a.oz:
            _ = made.colliders.place_heightfield(made.colliders.row(id.index()).mesh_id, world.scene.colliders.place_of(row))
    if not world.scene.colliders.same_data(row, made.colliders, made.colliders.row(id.index())):
        raise Error(what + "is not the shape in " + asset_text(asset) + " any more (not representable in scene v1)")
    if not bs.is_static(i) and not _same_inertia(made.bset.bodies[id.index()].inertia, b.inertia):
        raise Error(what + "has a custom inertia tensor (scene v1 derives it from mass and shape)")
    if a.kind == AssetKind.mesh and bs.is_kinematic(i) and world.scene.kinematic_mesh(i) != a.values:
        raise Error(what + "has other vertices in its own frame than " + asset_text(asset) + " (not representable in scene v1)")


def export_body(world: EmbedWorld, i: Int) raises WorldError -> SceneBody:
    """The scene record of live slot `i`. Raises, naming the feature, if the body is something scene v1 cannot represent."""
    var kin = world.scene.bset.is_kinematic(i)
    var shape = world.scene.colliders.shape[i]
    var asset = world.asset_of(i)
    if asset != 0:
        _check_as_asset(world, i, asset)
    elif shape == ShapeKind.compound or shape == ShapeKind.hull or shape == ShapeKind.trimesh or shape == ShapeKind.heightfield:
        raise Error("export_scene: body " + String(i) + " was not made from an asset (shape kind " + String(shape.code()) + "): a scene names the asset of a hull, mesh or height field; make it with add_asset")
    elif shape != ShapeKind.box and shape != ShapeKind.sphere and shape != ShapeKind.capsule:
        raise Error("export_scene: body " + String(i) + " has shape kind " + String(shape.code()) + " (scene v1 has box, sphere and capsule)")
    ref b = world.scene.bset.bodies[i]
    var half = world.scene.colliders.half[i]
    var is_static = world.scene.bset.is_static(i)
    var kind = BodyKind.box
    if shape == ShapeKind.sphere:
        kind = BodyKind.sphere
    elif shape == ShapeKind.capsule:
        kind = BodyKind.capsule
    elif asset != 0:
        kind = _kind_of(world.assets[asset].kind)
        half = Vec3(0, 0, 0, 0)
    var mass = Real(0)
    if not is_static:
        mass = b.inertia.mass
        var derived = Inertia3.box(mass, half[0], half[1], half[2])
        if kind == .sphere:
            derived = Inertia3.sphere(mass, half[0])
        elif kind == .capsule:
            derived = Inertia3.capsule(mass, half[0], half[1])
        if asset == 0 and not _same_inertia(derived, b.inertia):
            raise Error("export_scene: body " + String(i) + " has a custom inertia tensor (scene v1 derives it from mass and shape)")
    ref bs = world.scene.bset
    if bs.grav_on[i]:
        raise Error("export_scene: body " + String(i) + " has its own gravity (not representable in scene v1)")
    if bs.frozen_motion[i]:
        raise Error("export_scene: body " + String(i) + " is frozen (not representable in scene v1)")
    if bs.force[i] != Vec3(0, 0, 0, 0) or bs.torque[i] != Vec3(0, 0, 0, 0):
        raise Error("export_scene: body " + String(i) + " has a force or torque pending for the next step (not representable in scene v1)")
    var props = BodyProps(
        bs.friction[i], bs.static_friction[i], bs.restitution[i], bs.friction_combine[i], bs.restitution_combine[i],
        bs.lin_damping[i], bs.ang_damping[i], bs.gravity_scale[i], bs.max_lin[i], bs.max_ang[i],
        bs.rolling[i], bs.spinning[i], bs.contact_hertz[i], bs.contact_zeta[i], bs.adhesion[i],
        bs.can_sleep[i], bs.ccd_mode[i], bs.report[i], bs.sleep_lin[i], bs.sleep_ang[i], bs.locks[i],
    )
    var h = pack_body(world.scene.bset.id_of(i))
    return SceneBody(
            kind, half if kind != .capsule else Vec3(half[0], half[1], Real(0), 0), mass, is_static, b.pos, b.q, b.vel, b.omega,
            world.scene.colliders.category[i], world.scene.colliders.mask[i],
            world.get_material(h), world.get_user(h), props^, kin, asset,
    )


def export_scene(world: EmbedWorld) raises WorldError -> SceneDoc:
    """The authored content of `world`. Raises, naming the feature, if the world holds anything slice 1 cannot
    represent. Removed slots are skipped, so a world that removed bodies exports compacted."""
    if world.fracture_on:
        raise Error("export_scene: the world has a fractured object (not representable in scene v1)")
    if world.water_on:
        raise Error("export_scene: the world has a 2-D water tank (not representable in scene v1)")
    if len(world.scene.softs) > 0:
        raise Error("export_scene: the world has soft bodies (not representable in scene v1)")
    if len(world.stream.parcels) > 0:
        raise Error("export_scene: a part of the world is not loaded; stop_streaming loads it")
    if len(world.scene.rules) > 0:
        raise Error("export_scene: the world has contact rules (not representable in scene v1)")

    var doc = SceneDoc()
    doc.dt = world.dt
    doc.gravity = world.gravity
    doc.iters = world.cfg.iters
    doc.substeps = world.cfg.substeps
    for i in range(len(world.scene.bset.bodies)):
        if world.scene.bset.is_removed(i):
            continue
        var rec = export_body(world, i)
        var owner = world.ents.entity_of(world.scene.bset.id_of(i))
        if owner.id >= 0 and world.ents.ecs.has[BodyLocal](owner) and world.ents.ecs.get[BodyLocal](owner).fixed and rec.kinematic:
            # a static body that its parent moved: static is what was authored, moving along is what the parent does
            rec.kinematic = False
            rec.is_static = True
            rec.mass = 0
            rec.vel = Vec3(0, 0, 0, 0)
            rec.omega = Vec3(0, 0, 0, 0)
        doc.bodies.append(rec^)
    var doc_index = List[Int]()  # body slot -> position in doc.bodies, -1 for removed slots
    var pos = 0
    for i in range(len(world.scene.bset.bodies)):
        if world.scene.bset.is_removed(i):
            doc_index.append(-1)
        else:
            doc_index.append(pos)
            pos += 1
    var of_rope = _export_ropes(world, doc_index, doc)
    _export_cloths(world, doc_index, doc)
    for t in world.tanks:
        if t.alive:
            doc.tanks.append(t.spec.copy())
    _export_characters(world, doc_index, doc)
    for c in range(len(world.scene.joints)):
        ref j = world.scene.joints[c]
        if c in of_rope:
            continue
        if j.kind == JointKind.broken:
            continue  # removed or released: not authored content
        if j.kind != JointKind.ball and j.kind != JointKind.distance and j.kind != JointKind.hinge and j.kind != JointKind.weld:
            raise Error("export_scene: joint " + String(c) + " has kind " + String(j.kind.code()) + " (scene v1 has ball, distance, hinge and weld joints)")
        if not world.scene.joint_has_creation_frame(c):
            raise Error("export_scene: joint " + String(c) + " has a drive, a cone or D6 limit, or a zero-angle reference or collide flag that differs from where it was made (not representable in scene v1)")
        ref e = world.scene.jext[c]
        doc.joints.append(SceneJoint(
            j.kind, doc_index[j.a], doc_index[j.b], j.la, j.lb, j.rest, j.axis_a, j.axis_b,
            e.lim_on, e.lo, e.hi, e.motor, e.target, e.max_force, e.m_hertz, e.m_zeta, e.s_hertz, e.s_zeta, e.s_rest,
            world.scene.break_force[c], world.scene.break_torque[c],
        ))
    ref sc = world.scene
    var n_mat = len(sc.material_mu)
    if len(sc.material_hz) > n_mat:
        n_mat = len(sc.material_hz)
    for m in range(n_mat):
        var mu = sc.material_mu[m] if m < len(sc.material_mu) else Real(-1)
        var hz = sc.material_hz[m] if m < len(sc.material_hz) else Real(-1)
        var ze = sc.material_zeta[m] if m < len(sc.material_zeta) else Real(0)
        if mu >= 0 or hz > 0:
            doc.materials.append(SceneMaterial(m, mu, hz if hz > 0 else Real(-1), ze if hz > 0 else Real(0)))
    if world.has_groups():
        _export_entities(world, doc_index, doc)
    return doc^


def _export_ropes(world: EmbedWorld, doc_index: List[Int], mut doc: SceneDoc) raises WorldError -> Dict[Int, Bool]:
    """Returns the joints that belong to ropes."""
    var joints = Dict[Int, Bool]()
    for k in range(len(world.ropes)):
        ref r = world.ropes[k]
        if not r.alive:
            continue
        var at = "export_scene: rope " + String(k)
        if r.is_cut():
            raise Error(at + " has parted (a scene holds whole ropes; remove it first)")
        if r.joint >= 0:
            if (
                world.scene.joints[r.joint].kind != JointKind.rope
                or world.scene.jext[r.joint].hi != r.spec.length
                or world.scene.break_force[r.joint] != (r.spec.break_tension if r.spec.break_tension > 0 else Real.max)
            ):
                raise Error(at + " has a joint that was removed or changed (not representable in scene v1)")
            joints[r.joint] = True
        var ends = List[SceneRopeEnd]()
        for e in range(2):
            ref end = r.ends[e]
            if end.hold == RopeHold.body:
                if not world.scene.bset.is_valid(end.id):
                    raise Error(at + " has an end on a body that was removed")
                ends.append(SceneRopeEnd(end.hold, doc_index[end.id.index()], end.at))
            else:
                # a free end was laid at `at`; where it is now is what the editor sees
                ends.append(SceneRopeEnd(end.hold, -1, r.rope.x[0 if e == 0 else len(r.rope.x) - 1]))
        doc.ropes.append(SceneRope(ends[0], ends[1], r.spec))
    return joints^


def _export_characters(world: EmbedWorld, doc_index: List[Int], mut doc: SceneDoc) raises WorldError:
    for c in world.characters:
        if not world.scene.bset.is_valid(c.id):
            continue
        ref m = c.mover
        var at = "export_scene: the character of body " + String(c.id.index())
        if c.rides():
            raise Error(at + " rides another body (a scene holds characters on their feet; get it off first)")
        if len(m.ladders) > 0:
            raise Error(at + " has ladders (not representable in scene v1)")
        if m.cc._lying() or m.cc.is_box() or m.cc.up != Vec3(0, 1, 0, 0):
            raise Error(at + " lies, is a box or has another way up (not representable in scene v1)")
        doc.characters.append(SceneCharacter(doc_index[c.id.index()], c.spec()))


def _export_cloths(world: EmbedWorld, doc_index: List[Int], mut doc: SceneDoc) raises WorldError:
    for k in range(len(world.cloths)):
        ref c = world.cloths[k]
        if not c.alive:
            continue
        var at = "export_scene: cloth " + String(k)
        if c.asset == 0:
            raise Error(at + " was not made from an asset: a scene names the asset of its mesh (EmbedWorld.add_cloth_asset)")
        if c.is_torn():
            raise Error(at + " is torn (a scene holds whole cloths; remove it first)")
        var pins = List[ScenePin]()
        for p in c.pins:
            if p.on_body() and not world.scene.bset.is_valid(p.id):
                raise Error(at + " is pinned to a body that was removed")
            pins.append(ScenePin(p.vertex, doc_index[p.id.index()] if p.on_body() else -1, p.at))
        var mesh = c.mesh_now(world.scene)
        doc.cloths.append(SceneCloth(c.asset, mesh.pos, mesh.rot, pins^, c.spec))


def _export_entities(world: EmbedWorld, doc_index: List[Int], mut doc: SceneDoc) raises WorldError:
    ref ecs = world.ents.ecs
    var at = Dict[Int, Int]()  # entity id -> position in doc.entities
    var order = List[Entity]()
    var listed = List[Bool](length=len(doc.bodies), fill=False)
    for id in range(len(ecs.backend.gens)):
        var root = Entity(id, ecs.backend.gens[id])
        if not ecs.is_alive(root) or ecs.parent_of(root).id >= 0:
            continue
        for e in ecs.rels.subtree(root):
            if not world.entity_alive(pack_entity(e)):
                continue
            var up = ecs.parent_of(e)
            var r = SceneEntity.plain(at[up.id] if up.id >= 0 else -1, -1)
            var slot = world.ents.body(e).slot
            if slot >= 0:
                r.body = doc_index[slot]
                listed[r.body] = True
            else:
                var t = ecs.get[Transform](e)
                r.pos = t.translation
                r.rot = t.rotation
            var d = ecs.get[EntityDim](e)
            r.dim = d.dim
            r.plane = d.plane
            r.tags = world.ents.tags(e)
            r.persistent = ecs.has[EntityPersistent](e)
            at[e.id] = len(doc.entities)
            order.append(e)
            doc.entities.append(r^)
    for b in range(len(doc.bodies)):  # added since the last entity call: its entity is made when asked for
        if not listed[b]:
            doc.entities.append(SceneEntity.plain(-1, b))
    # who joined what, in an order that gives every group its members and every member its groups in the order they are
    # in now: an edge is written once the ones before it in both lists are
    var ids = List[Int]()
    for rel in ecs.rels.rel_ids:
        if rel != CHILD_OF and rel != MEMBER_OF and len(ecs.rels.pairs(rel)) > 0:
            raise Error("export_scene: the world has a relation of its own kind " + String(rel) + " (not representable in scene v1)")
    for g in order:  # by place in the document, not by id: the same scene gives the same rows in any world
        for m in ecs.rels.sources(MEMBER_OF, g):
            if m.id in at:
                ids.append(m.id)
                ids.append(g.id)
    var n = len(ids) // 2
    var chained = Dict[Int, Bool]()
    var next = List[List[Int]]()
    var waits = List[Int](length=n, fill=0)
    var of_edge = Dict[Int, Int]()  # source id << 32 | group id -> edge
    for k in range(n):
        next.append(List[Int]())
        of_edge[(ids[2 * k] << 32) | ids[2 * k + 1]] = k
    for k in range(n):
        var src = ids[2 * k]
        var dst = ids[2 * k + 1]
        if k + 1 < n and ids[2 * k + 3] == dst:  # the next member of the same group
            next[k].append(k + 1)
            waits[k + 1] += 1
        var last = -1
        if src in chained:
            continue
        chained[src] = True
        for g in ecs.rels.targets(MEMBER_OF, Entity(src, ecs.backend.gens[src])):
            var key = (src << 32) | g.id
            if key not in of_edge:
                continue
            var m = of_edge[key]
            if last >= 0:
                next[last].append(m)
                waits[m] += 1
            last = m
    var ready = List[Int]()
    for k in reversed(range(n)):
        if waits[k] == 0:
            ready.append(k)
    while len(ready) > 0:
        var k = ready.pop()
        doc.members.append(SceneMember(at[ids[2 * k]], at[ids[2 * k + 1]]))
        for m in next[k]:
            waits[m] -= 1
            if waits[m] == 0:
                ready.append(m)
    if len(doc.members) != n:
        raise Error("export_scene: the group lists disagree")


# ------------------------------------------------------------------ import


def _finite3(v: Vec3) -> Bool:
    return isfinite(v[0]) and isfinite(v[1]) and isfinite(v[2])


def _validate_props(p: BodyProps, at: String) raises WorldError:
    var d = BodyProps.defaults()
    if not isfinite(p.friction) or (p.friction < 0 and p.friction != d.friction):
        raise Error(at + "friction must be >= 0 (or -1 for unset)")
    if not isfinite(p.static_friction) or (p.static_friction < 0 and p.static_friction != d.static_friction):
        raise Error(at + "static friction must be >= 0 (or -1 for unset)")
    if not (isfinite(p.restitution) and p.restitution >= 0 and p.restitution <= 1):
        raise Error(at + "restitution must be in [0, 1]")
    if not (p.lin_damping >= 0 and p.ang_damping >= 0 and isfinite(p.lin_damping) and isfinite(p.ang_damping)):
        raise Error(at + "damping must be finite and >= 0")
    if not (isfinite(p.gravity_scale) and isfinite(p.max_lin) and isfinite(p.max_ang)):
        raise Error(at + "gravity scale and speed caps must be finite")
    if not (isfinite(p.rolling) and isfinite(p.spinning) and p.rolling >= 0 and p.spinning >= 0):
        raise Error(at + "rolling and spinning resistance must be finite and >= 0")
    if p.contact_hertz != 0 and not (isfinite(p.contact_hertz) and p.contact_hertz > 0 and isfinite(p.contact_zeta) and p.contact_zeta >= 0):
        raise Error(at + "contact hertz must be > 0 and zeta >= 0")
    if p.contact_hertz == 0 and p.contact_zeta != 0:
        raise Error(at + "contact zeta is set without contact hertz")
    if not (isfinite(p.adhesion) and p.adhesion >= 0):
        raise Error(at + "adhesion must be finite and >= 0")
    if not (isfinite(p.sleep_lin) and isfinite(p.sleep_ang)):
        raise Error(at + "sleep thresholds must be finite")
    if p.locks < 0 or p.locks > 63:
        raise Error(at + "locks must be a 6-bit mask")


def _validate_entities(doc: SceneDoc) raises WorldError:
    var used = List[Bool](length=len(doc.bodies), fill=False)
    for k in range(len(doc.entities)):
        ref e = doc.entities[k]
        var at = "import_scene: entity " + String(k) + ": "
        if e.parent < -1 or e.parent >= k:
            raise Error(at + "the parent must be an earlier entity, or -1")
        if e.body < -1 or e.body >= len(doc.bodies):
            raise Error(at + "body index out of range")
        check_dim(e.dim, e.plane, at + "dimension")
        if e.body >= 0:
            if used[e.body]:
                raise Error(at + "body " + String(e.body) + " belongs to another entity already")
            used[e.body] = True
            continue
        var n2 = e.rot.x * e.rot.x + e.rot.y * e.rot.y + e.rot.z * e.rot.z + e.rot.w * e.rot.w
        if not _finite3(e.pos) or not isfinite(n2) or n2 < Real(0.99) or n2 > Real(1.01):
            raise Error(at + "the pose must be finite with a unit quaternion")
    if len(doc.entities) > 0:
        for b in range(len(used)):
            if not used[b]:
                raise Error("import_scene: body " + String(b) + " has no entity (a scene lists none or all)")
    var seen = Dict[Int, Bool]()
    for k in range(len(doc.members)):
        var m = doc.members[k]
        var at = "import_scene: member " + String(k) + ": "
        if m.entity < 0 or m.entity >= len(doc.entities) or m.group < 0 or m.group >= len(doc.entities) or m.entity == m.group:
            raise Error(at + "must name two different entities")
        var key = m.entity * len(doc.entities) + m.group
        if key in seen:
            raise Error(at + "is listed twice")
        seen[key] = True


def validate_scene(doc: SceneDoc) raises WorldError:
    """Every check import needs, before it touches the world, so a bad document changes nothing."""
    _validate_entities(doc)
    _validate(doc)


def _validate(doc: SceneDoc) raises WorldError:
    if doc.version != SCENE_FORMAT_VERSION:
        raise Error("import_scene: scene version " + String(doc.version) + " (this build reads " + String(SCENE_FORMAT_VERSION) + ")")
    if not (doc.dt > 0) or not isfinite(doc.dt):
        raise Error("import_scene: dt must be finite and > 0")
    if not _finite3(doc.gravity):
        raise Error("import_scene: gravity must be finite")
    if doc.iters < 1 or doc.substeps < 1:
        raise Error("import_scene: solver iterations and substeps must be >= 1")
    for k in range(len(doc.joints)):
        ref j = doc.joints[k]
        var at = "import_scene: joint " + String(k) + ": "
        if j.kind != JointKind.ball and j.kind != JointKind.distance and j.kind != JointKind.hinge and j.kind != JointKind.weld:
            raise Error(at + "unknown kind " + String(j.kind.code()))
        if j.a < 0 or j.a >= len(doc.bodies) or j.b < 0 or j.b >= len(doc.bodies):
            raise Error(at + "body index out of range")
        if j.a == j.b:
            raise Error(at + "the two bodies must differ")
        if not (_finite3(j.la) and _finite3(j.lb) and _finite3(j.axis_a) and _finite3(j.axis_b) and isfinite(j.rest)):
            raise Error(at + "anchors, axes and rest length must be finite")
        if j.kind == JointKind.distance and j.rest < 0:
            raise Error(at + "rest length must be >= 0")
        if not (isfinite(j.lo) and isfinite(j.hi) and j.lo <= j.hi):
            raise Error(at + "limits must be finite with lo <= hi")
        if not (isfinite(j.target) and isfinite(j.max_force) and j.max_force >= 0 and isfinite(j.m_hertz) and isfinite(j.m_zeta)):
            raise Error(at + "motor values must be finite with max_force >= 0")
        if not (isfinite(j.s_hertz) and isfinite(j.s_zeta) and isfinite(j.s_rest)):
            raise Error(at + "spring values must be finite")
        if not (j.break_force > 0 and j.break_torque > 0):
            raise Error(at + "break thresholds must be > 0")
    for k in range(len(doc.ropes)):
        ref r = doc.ropes[k]
        var at = "import_scene: rope " + String(k) + ": "
        try:
            r.spec.check()
        except e:
            raise Error(at + String(e))
        var movable = False
        var point = False
        for e in [r.a, r.b]:
            if not _finite3(e.at):
                raise Error(at + "its ends must be finite")
            point = point or e.hold == RopeHold.point
            if e.hold != RopeHold.body:
                continue
            if e.body < 0 or e.body >= len(doc.bodies):
                raise Error(at + "body index out of range")
            movable = movable or not (doc.bodies[e.body].is_static or doc.bodies[e.body].kinematic)
        if movable and point:
            raise Error(at + "a world point cannot carry a body; hang the rope from a static one")
    var walks = Dict[Int, Bool]()
    for k in range(len(doc.characters)):
        ref c = doc.characters[k]
        var at = "import_scene: character " + String(k) + ": "
        try:
            c.spec.check()
        except e:
            raise Error(at + String(e))
        if c.body < 0 or c.body >= len(doc.bodies) or c.body in walks:
            raise Error(at + "body index out of range or used by another character")
        walks[c.body] = True
        ref b = doc.bodies[c.body]
        if b.kind != .capsule or not b.kinematic or b.size[0] != c.spec.cfg.radius or b.size[1] != c.spec.cfg.half_height:
            raise Error(at + "its body must be a kinematic capsule with its radius and half height")
    for k in range(len(doc.tanks)):
        try:
            doc.tanks[k].check()
        except e:
            raise Error("import_scene: tank " + String(k) + ": " + String(e))
    for k in range(len(doc.cloths)):
        ref c = doc.cloths[k]
        var at = "import_scene: cloth " + String(k) + ": "
        try:
            c.spec.check()
        except e:
            raise Error(at + String(e))
        if c.asset == 0:
            raise Error(at + "needs the id of its mesh, which is not 0")
        var n2 = c.rot.x * c.rot.x + c.rot.y * c.rot.y + c.rot.z * c.rot.z + c.rot.w * c.rot.w
        if not _finite3(c.pos) or not isfinite(n2) or n2 < Real(0.99) or n2 > Real(1.01):
            raise Error(at + "its place must be finite and its rotation a unit quaternion")
        var seen = Dict[Int, Bool]()
        for p in c.pins:
            if p.vertex < 0 or p.vertex in seen or not _finite3(p.at):
                raise Error(at + "a pin has no vertex, one that is pinned already, or no finite place")
            seen[p.vertex] = True
            if p.body < -1 or p.body >= len(doc.bodies):
                raise Error(at + "body index out of range")
    for k in range(len(doc.materials)):
        ref m = doc.materials[k]
        var at = "import_scene: material " + String(k) + ": "
        if m.id < 0 or m.id > 65535:
            raise Error(at + "id must be in 0 .. 65535")
        for j in range(k):
            if doc.materials[j].id == m.id:
                raise Error(at + "id " + String(m.id) + " appears twice")
        if not (m.mu < 0 or (isfinite(m.mu) and m.mu >= 0)):
            raise Error(at + "friction must be >= 0 (or -1 for unset)")
        if m.hertz > 0 and not (isfinite(m.hertz) and isfinite(m.zeta) and m.zeta >= 0):
            raise Error(at + "softness needs finite hertz > 0 and zeta >= 0")
        if m.mu < 0 and not (m.hertz > 0):
            raise Error(at + "sets neither friction nor softness")
    for i in range(len(doc.bodies)):
        ref b = doc.bodies[i]
        var at = "import_scene: body " + String(i) + ": "
        if b.kind == .capsule and not (isfinite(b.size[0]) and b.size[0] > 0 and isfinite(b.size[1]) and b.size[1] > 0):
            raise Error(at + "capsule radius and half length must be finite and > 0")
        if b.kind.has_asset() and b.asset == 0:
            raise Error(at + "a " + b.kind.word() + " needs the id of its asset, which is not 0")
        if not b.kind.has_asset() and b.asset != 0:
            raise Error(at + "a " + b.kind.word() + " has no asset")
        if b.kind == .mesh and not (b.is_static or b.kinematic):
            raise Error(at + "a mesh must be static or kinematic")
        if b.kind == .heightfield and not b.is_static:
            raise Error(at + "a heightfield must be static")
        if b.kind == .heightfield and turned(b.rot):
            raise Error(at + "a heightfield cannot be turned")
        if b.kinematic and b.is_static:
            raise Error(at + "a body cannot be both static and kinematic")
        if b.kind == .box and not (_finite3(b.size) and b.size[0] > 0 and b.size[1] > 0 and b.size[2] > 0):
            raise Error(at + "half extents must be finite and > 0")
        if b.kind == .sphere and not (isfinite(b.size[0]) and b.size[0] > 0):
            raise Error(at + "radius must be finite and > 0")
        if not b.is_static and not (isfinite(b.mass) and b.mass > 0):
            raise Error(at + "mass must be finite and > 0")
        if not (_finite3(b.pos) and _finite3(b.vel) and _finite3(b.omega)):
            raise Error(at + "pose and velocity must be finite")
        var n2 = b.rot.x * b.rot.x + b.rot.y * b.rot.y + b.rot.z * b.rot.z + b.rot.w * b.rot.w
        if not isfinite(n2) or n2 < Real(0.99) or n2 > Real(1.01):
            raise Error(at + "rotation must be a unit quaternion")
        _validate_props(b.props, at)


def check_assets(world: EmbedWorld, doc: SceneDoc, at: Quat = Quat.identity()) raises WorldError:
    """What `validate_scene` cannot know: that `world` has every asset `doc` names, as the kind the body says, and that no
    height field or water tank is to be turned by `at`, the rotation the scene is added with. Asked before the world changes."""
    for i in range(len(doc.bodies)):
        ref b = doc.bodies[i]
        if not b.kind.has_asset():
            continue
        var what = "import_scene: body " + String(i) + ": "
        if b.asset not in world.assets:
            raise Error(what + asset_text(b.asset) + " is not defined in this world")
        var kind = world.assets[b.asset].kind
        if _kind_of(kind) != b.kind:
            raise Error(what + asset_text(b.asset) + " is a " + kind.word() + ", not a " + b.kind.word())
        if b.kind == .heightfield and turned(at):
            raise Error(what + "a heightfield cannot be added below a turned parent")
    if len(doc.tanks) > 0 and turned(at):
        raise Error("import_scene: a water tank cannot be added below a turned parent")
    for k in range(len(doc.cloths)):
        ref c = doc.cloths[k]
        var what = "import_scene: cloth " + String(k) + ": "
        if c.asset not in world.assets:
            raise Error(what + asset_text(c.asset) + " is not defined in this world")
        ref a = world.assets[c.asset]
        if a.kind != AssetKind.mesh:
            raise Error(what + asset_text(c.asset) + " is a " + a.kind.word() + ", not a mesh")
        var why = cloth_mesh_error(a.values, a.tris)
        if why != "":
            raise Error(what + why)
        for p in c.pins:
            if 3 * p.vertex >= len(a.values):
                raise Error(what + "a pin names a vertex that is not there")


def _apply_props(mut world: EmbedWorld, slot: Int, p: BodyProps) raises WorldError:
    """Only what differs from the defaults is set, through the scene's own setters, so the `any_*` flags the
    solver gates on are raised exactly when a property is in use."""
    var d = BodyProps.defaults()
    var id = world.scene.bset.id_of(slot)
    if p.restitution != d.restitution:
        world.scene.set_restitution(slot, p.restitution)
    if p.restitution_combine != d.restitution_combine:
        world.scene.set_restitution_combine(slot, p.restitution_combine)
    if p.friction >= 0:
        world.scene.set_friction(slot, p.friction)
    if p.static_friction >= 0:
        world.scene.set_static_friction(slot, p.static_friction)
    if p.friction_combine != d.friction_combine:
        world.scene.set_friction_combine(slot, p.friction_combine)
    if p.lin_damping != 0 or p.ang_damping != 0:
        world.scene.set_damping(id, p.lin_damping, p.ang_damping)
    if p.gravity_scale != d.gravity_scale:
        world.scene.set_gravity_scale(id, p.gravity_scale)
    if p.max_lin != 0 or p.max_ang != 0:
        world.scene.set_max_velocity(id, p.max_lin, p.max_ang)
    if p.rolling != 0:
        world.scene.set_rolling_resistance(slot, p.rolling)
    if p.spinning != 0:
        world.scene.set_spinning_resistance(slot, p.spinning)
    if p.contact_hertz != 0:
        world.scene.set_contact_softness(slot, p.contact_hertz, p.contact_zeta)
    if p.adhesion != 0:
        world.scene.set_adhesion(slot, p.adhesion)
    if not p.can_sleep:
        world.scene.set_can_sleep(id, False)
    if p.ccd_mode != d.ccd_mode:
        world.scene.set_ccd_mode(id, p.ccd_mode)
    if p.report:
        world.scene.set_contact_reporting(id, True)
    if p.sleep_lin != d.sleep_lin or p.sleep_ang != d.sleep_ang:
        world.scene.set_sleep_thresholds(id, p.sleep_lin, p.sleep_ang)
    if p.locks != 0:
        world.scene.set_axis_locks(
            id, (p.locks & 1) != 0, (p.locks & 2) != 0, (p.locks & 4) != 0,
            (p.locks & 8) != 0, (p.locks & 16) != 0, (p.locks & 32) != 0,
        )


def add_body_record(mut world: EmbedWorld, s: SceneBody) raises WorldError -> Int64:
    """Add the body `s` describes and return its handle. The record must be valid (`import_scene` checks a whole
    document first; `restore_body` checks one record)."""
    var h: Int64
    if s.kind == .box:
        h = world.add_box(s.pos, s.size, s.mass, s.is_static)
    elif s.kind == .capsule:
        h = world.add_capsule(s.pos, s.size[0], s.size[1], s.mass, s.is_static)
    elif s.kind.has_asset():
        h = world.add_asset(s.asset, s.pos, s.rot, s.mass, s.is_static or s.kind != .hull)
    else:
        h = world.add_sphere(s.pos, s.size[0], s.mass, s.is_static)
    if s.kinematic:
        world.set_kinematic(h)
    var slot = unpack_body(h).index()
    world.scene.bset.bodies[slot].pos = s.pos  # a hull's is its centre, which is not where its asset's frame is
    world.scene.bset.bodies[slot].q = s.rot
    world.scene.bset.bodies[slot].vel = s.vel
    world.scene.bset.bodies[slot].omega = s.omega
    _apply_props(world, slot, s.props)
    world.set_layer(h, s.category, s.mask)
    if s.material != 0:
        world.set_material(h, s.material)
    if s.user != 0:
        world.set_user(h, s.user)
    return h


def import_scene(mut world: EmbedWorld, doc: SceneDoc) raises WorldError:
    """Fill an empty world with `doc`. The rotation is stored as it is, not renormalized, so a document made by
    `export_scene` gives back the exact state it came from."""
    validate_scene(doc)
    if len(world.scene.bset.bodies) != 0 or world.fracture_on or world.water_on:
        raise Error("import_scene: the world must be empty")
    if world.ents.on and world.ents.ecs.entity_count() > 0:
        raise Error("import_scene: the world must be empty (it has entities)")
    check_assets(world, doc)
    world.set_gravity(doc.gravity)
    world.set_solver(doc.iters, doc.substeps)
    world.dt = doc.dt
    var at = EntityPose(Vec3(0, 0, 0, 0), Quat.identity())
    _ = fill_scene(world, doc, NO_ENTITY, at, len(doc.entities) > 0)


def fill_scene(mut world: EmbedWorld, doc: SceneDoc, parent: Int64, at: EntityPose, entities: Bool) raises WorldError -> List[Int64]:
    """Add everything in a valid `doc` but its settings, seen from `at`, the world pose of `parent`. With `entities`, the
    roots go under `parent` and the result is the entity of each `doc.entities`, or of each body when it lists none."""
    var out = List[Int64]()
    if entities:
        world._sync_entities()
    var still = EntityPose(Vec3(0, 0, 0, 0), Quat.identity())
    var moved = not at.same(still)  # at the origin the numbers of the document are kept bit for bit
    var slot = List[Int](capacity=len(doc.bodies))
    for i in range(len(doc.bodies)):
        var rec = doc.bodies[i].copy()
        if moved:
            var p = at.then(EntityPose(rec.pos, rec.rot))
            rec.pos = p.pos
            rec.rot = p.rot
            rec.vel = at.rot.rotate(rec.vel)
            rec.omega = at.rot.rotate(rec.omega)
        slot.append(unpack_body(add_body_record(world, rec)).index())
    if entities:
        var es = List[Entity]()
        var up = world.ents.unpack(parent)
        for k in range(len(doc.entities) if len(doc.entities) > 0 else len(doc.bodies)):
            var r = doc.entities[k].copy() if len(doc.entities) > 0 else SceneEntity.plain(-1, k)
            var e = world.ents.spawn(r.dim, r.plane)
            es.append(e)
            out.append(pack_entity(e))
            if r.body >= 0:
                world.ents.link(e, world.scene.bset.id_of(slot[r.body]))
            else:
                world.ents.set_local(e, EntityPose(r.pos, r.rot))
            world.ents.set_tags(e, r.tags)
            if r.persistent:
                world.ents.ecs.set(e, EntityPersistent())
            var p = es[r.parent] if r.parent >= 0 else up
            if p.id >= 0:
                world.set_entity_parent(out[k], pack_entity(p))
        for m in doc.members:
            world.ents.ecs.relate(MEMBER_OF, es[m.entity], es[m.group])
    for k in range(len(doc.joints)):
        ref j = doc.joints[k]
        var zero = Vec3(0, 0, 0, 0)
        var c = world.scene.add_joint(Joint6(j.kind, slot[j.a], slot[j.b], j.la, j.lb, j.rest, j.axis_a, j.axis_b, zero, zero, 1))
        # the scene's own setters, not EmbedWorld's (those also wake the bodies), so this path equals load(save())
        if j.has_limit():
            world.scene.set_joint_limits(c, j.lo, j.hi)
            if not j.lim_on:
                world.scene.clear_joint_limits(c)
        if j.has_motor():
            world.scene.set_joint_motor(c, j.motor, j.target, j.max_force, j.m_hertz, j.m_zeta)
        if j.has_spring():
            world.scene.set_joint_spring(c, j.s_hertz, j.s_zeta, j.s_rest)
        if j.has_break():
            world.scene.set_joint_break(c, j.break_force, j.break_torque)
    for r in doc.ropes:
        var ends = List[RopeEnd]()
        for e in [r.a, r.b]:
            if e.hold == RopeHold.body:
                ends.append(RopeEnd.on(world.scene.bset.id_of(slot[e.body]), e.at))
            else:
                var p = at.then(EntityPose(e.at, Quat.identity())).pos if moved else e.at
                ends.append(RopeEnd(e.hold, BodyId(-1, 0), p))
        _ = world.add_rope(ends[0], ends[1], r.spec)
    for c in doc.characters:
        var id = world.scene.bset.id_of(slot[c.body])
        world._put_character(WorldCharacter.made(id, world.scene.bset.bodies[id.index()].position(), c.spec))
    for c in doc.cloths:
        var mesh = EntityPose(c.pos, c.rot)
        if moved:
            mesh = at.then(mesh)
        var pins = List[ClothPin]()
        for p in c.pins:
            if p.body >= 0:
                pins.append(ClothPin(p.vertex, world.scene.bset.id_of(slot[p.body]), p.at, True))
            else:
                pins.append(ClothPin(p.vertex, BodyId(-1, 0), at.then(EntityPose(p.at, Quat.identity())).pos if moved else p.at, True))
        _ = world.add_cloth_asset(c.asset, mesh.pos, mesh.rot, pins, c.spec)
    for t in doc.tanks:
        var spec = t.copy()
        if moved:
            spec.lo = at.then(EntityPose(spec.lo, Quat.identity())).pos
        _ = world.add_water_tank(spec^)
    for k in range(len(doc.materials)):
        ref m = doc.materials[k]
        if m.mu >= 0:
            world.set_material_friction(m.id, m.mu)
        if m.hertz > 0:
            world.set_material_softness(m.id, m.hertz, m.zeta)
    return out^


# ------------------------------------------------------------------ fields


def _t(r: Real) -> String:
    return String(Float64(r))


def _push(mut out: List[SceneField], path: String, text: String):
    out.append(SceneField(path, text))


def _push_vec(mut out: List[SceneField], path: String, v: Vec3):
    _push(out, path + ".x", _t(v[0]))
    _push(out, path + ".y", _t(v[1]))
    _push(out, path + ".z", _t(v[2]))


def _push_body(mut out: List[SceneField], i: Int, b: SceneBody):
    var p = "body." + String(i) + "."
    _push(out, p + "kind", b.kind.word())
    if b.kind.has_asset():
        _push(out, p + "asset", asset_text(b.asset))
    else:
        _push_vec(out, p + "size", b.size)
    _push(out, p + "static", "true" if b.is_static else "false")
    if b.kinematic:  # only written when set, so scenes without kinematic bodies keep their rows
        _push(out, p + "kinematic", "true")
    _push(out, p + "mass", _t(b.mass))
    _push_vec(out, p + "pos", b.pos)
    _push(out, p + "rot.x", _t(b.rot.x))
    _push(out, p + "rot.y", _t(b.rot.y))
    _push(out, p + "rot.z", _t(b.rot.z))
    _push(out, p + "rot.w", _t(b.rot.w))
    _push_vec(out, p + "vel", b.vel)
    _push_vec(out, p + "omega", b.omega)
    _push(out, p + "category", String(b.category))
    _push(out, p + "mask", String(b.mask))
    _push(out, p + "material", String(b.material))
    _push(out, p + "user", String(b.user))
    ref q = b.props
    _push(out, p + "friction", _t(q.friction))
    _push(out, p + "static_friction", _t(q.static_friction))
    _push(out, p + "restitution", _t(q.restitution))
    _push(out, p + "friction_combine", String(q.friction_combine.code()))
    _push(out, p + "restitution_combine", String(q.restitution_combine.code()))
    _push(out, p + "lin_damping", _t(q.lin_damping))
    _push(out, p + "ang_damping", _t(q.ang_damping))
    _push(out, p + "gravity_scale", _t(q.gravity_scale))
    _push(out, p + "max_lin", _t(q.max_lin))
    _push(out, p + "max_ang", _t(q.max_ang))
    _push(out, p + "rolling", _t(q.rolling))
    _push(out, p + "spinning", _t(q.spinning))
    _push(out, p + "contact_hertz", _t(q.contact_hertz))
    _push(out, p + "contact_zeta", _t(q.contact_zeta))
    _push(out, p + "adhesion", _t(q.adhesion))
    _push(out, p + "can_sleep", "true" if q.can_sleep else "false")
    _push(out, p + "ccd", String(q.ccd_mode.code()))
    _push(out, p + "report", "true" if q.report else "false")
    _push(out, p + "sleep_lin", _t(q.sleep_lin))
    _push(out, p + "sleep_ang", _t(q.sleep_ang))
    _push(out, p + "locks", String(q.locks))


def _character_numbers() -> List[String]:
    """The rows of `CharacterSpec.numbers`, in its order."""
    return [
        "radius", "half_height", "max_slope_cos", "step_height", "skin", "snap_distance", "push_strength", "accel", "decel",
        "friction", "air_control", "jump_speed", "jump_cut", "swim_enter", "swim_exit", "buoyancy", "water_drag", "ext_decay",
        "climb_height", "climb_time", "vault_depth", "slide_angle", "slide_friction", "glide_sink",
    ]


def _character_counts() -> List[String]:
    """The rows of `CharacterSpec.counts`, in its order."""
    return ["max_slides", "mask", "move_model", "coyote_ticks", "buffer_ticks", "max_jumps"]


def _fill_numbers() -> List[String]:
    return ["x0", "y0", "z0", "x1", "y1", "z1"]


def _cloth_numbers() -> List[String]:
    """The rows of `ClothSpec.numbers`, in its order."""
    return [
        "density", "thickness", "friction", "stretch", "bend", "max_stretch", "break_force", "self_radius", "drag",
    ]


def _push_rope_end(mut out: List[SceneField], p: String, e: SceneRopeEnd):
    _push(out, p + "hold", "body" if e.hold == RopeHold.body else ("point" if e.hold == RopeHold.point else "free"))
    if e.hold == RopeHold.body:
        _push(out, p + "body", String(e.body))
    _push_vec(out, p + "at", e.at)


def _rope_end(mut rows: _Rows, p: String) raises WorldError -> SceneRopeEnd:
    var t = rows.text(p + "hold")
    if t == "body":
        return SceneRopeEnd(.body, rows.int(p + "body"), rows.vec(p + "at"))
    if t != "point" and t != "free":
        raise Error("scene_from_fields: `" + p + "hold` must be body, point or free, got `" + t + "`")
    return SceneRopeEnd(.point if t == "point" else RopeHold.free, -1, rows.vec(p + "at"))


def scene_to_fields(doc: SceneDoc) -> List[SceneField]:
    """The scene as rows in a fixed order: settings, then each body's properties."""
    var out = List[SceneField]()
    _push(out, "version", String(doc.version))
    _push(out, "dt", String(doc.dt))
    _push_vec(out, "gravity", doc.gravity)
    _push(out, "solver.iters", String(doc.iters))
    _push(out, "solver.substeps", String(doc.substeps))
    _push(out, "bodies.count", String(len(doc.bodies)))
    for i in range(len(doc.bodies)):
        _push_body(out, i, doc.bodies[i])
    if len(doc.joints) > 0:  # only written when there are joints, so scenes without joints keep their rows
        _push(out, "joints.count", String(len(doc.joints)))
        for k in range(len(doc.joints)):
            var p = "joint." + String(k) + "."
            ref j = doc.joints[k]
            var kn = "ball"
            if j.kind == JointKind.distance:
                kn = "distance"
            elif j.kind == JointKind.hinge:
                kn = "hinge"
            elif j.kind == JointKind.weld:
                kn = "weld"
            _push(out, p + "kind", kn)
            _push(out, p + "a", String(j.a))
            _push(out, p + "b", String(j.b))
            _push_vec(out, p + "la", j.la)
            _push_vec(out, p + "lb", j.lb)
            _push(out, p + "rest", _t(j.rest))
            _push_vec(out, p + "axis_a", j.axis_a)
            _push_vec(out, p + "axis_b", j.axis_b)
            if j.has_limit():
                _push(out, p + "limit.on", "true" if j.lim_on else "false")
                _push(out, p + "limit.lo", _t(j.lo))
                _push(out, p + "limit.hi", _t(j.hi))
            if j.has_motor():
                var mn = "none"
                if j.motor == MotorMode.velocity:
                    mn = "velocity"
                elif j.motor == MotorMode.position:
                    mn = "position"
                _push(out, p + "motor.mode", mn)
                _push(out, p + "motor.target", _t(j.target))
                _push(out, p + "motor.max_force", _t(j.max_force))
                _push(out, p + "motor.hertz", _t(j.m_hertz))
                _push(out, p + "motor.zeta", _t(j.m_zeta))
            if j.has_spring():
                _push(out, p + "spring.hertz", _t(j.s_hertz))
                _push(out, p + "spring.zeta", _t(j.s_zeta))
                _push(out, p + "spring.rest", _t(j.s_rest))
            if j.has_break():
                _push(out, p + "break.force", _t(j.break_force))
                _push(out, p + "break.torque", _t(j.break_torque))
    if len(doc.ropes) > 0:  # the same for ropes
        _push(out, "ropes.count", String(len(doc.ropes)))
        for k in range(len(doc.ropes)):
            var p = "rope." + String(k) + "."
            ref r = doc.ropes[k]
            _push_rope_end(out, p + "a.", r.a)
            _push_rope_end(out, p + "b.", r.b)
            _push(out, p + "length", _t(r.spec.length))
            _push(out, p + "segments", String(r.spec.segments))
            _push(out, p + "mass", _t(r.spec.mass))
            _push(out, p + "radius", _t(r.spec.radius))
            _push(out, p + "compliance", _t(r.spec.compliance))
            _push(out, p + "break_tension", _t(r.spec.break_tension))
    if len(doc.characters) > 0:
        _push(out, "characters.count", String(len(doc.characters)))
        for k in range(len(doc.characters)):
            var p = "character." + String(k) + "."
            _push(out, p + "body", String(doc.characters[k].body))
            var n = doc.characters[k].spec.numbers()
            for i in range(len(n)):
                _push(out, p + _character_numbers()[i], _t(n[i]))
            var c = doc.characters[k].spec.counts()
            for i in range(len(c)):
                _push(out, p + _character_counts()[i], String(c[i]))
    if len(doc.cloths) > 0:
        _push(out, "cloths.count", String(len(doc.cloths)))
        for k in range(len(doc.cloths)):
            var p = "cloth." + String(k) + "."
            ref c = doc.cloths[k]
            _push(out, p + "asset", asset_text(c.asset))
            _push_vec(out, p + "pos", c.pos)
            _push(out, p + "rot.x", _t(c.rot.x))
            _push(out, p + "rot.y", _t(c.rot.y))
            _push(out, p + "rot.z", _t(c.rot.z))
            _push(out, p + "rot.w", _t(c.rot.w))
            var n = c.spec.numbers()
            for i in range(len(n)):
                _push(out, p + _cloth_numbers()[i], _t(n[i]))
            _push_vec(out, p + "wind", c.spec.wind)
            _push(out, p + "pushes", "true" if c.spec.pushes else "false")
            _push(out, p + "pins", String(len(c.pins)))
            for i in range(len(c.pins)):
                var q = p + "pin." + String(i) + "."
                _push(out, q + "vertex", String(c.pins[i].vertex))
                _push(out, q + "body", String(c.pins[i].body))
                _push_vec(out, q + "at", c.pins[i].at)
    if len(doc.tanks) > 0:
        _push(out, "tanks.count", String(len(doc.tanks)))
        for k in range(len(doc.tanks)):
            var p = "tank." + String(k) + "."
            ref t = doc.tanks[k]
            _push_vec(out, p + "lo", t.lo)
            _push(out, p + "nx", String(t.nx))
            _push(out, p + "ny", String(t.ny))
            _push(out, p + "nz", String(t.nz))
            _push(out, p + "cell", _t(t.cell))
            _push(out, p + "density", _t(t.density))
            _push(out, p + "fills", String(len(t.fills)))
            for i in range(len(t.fills)):
                ref f = t.fills[i]
                var n = [f.x0, f.y0, f.z0, f.x1, f.y1, f.z1]
                for a in range(6):
                    _push(out, p + "fill." + String(i) + "." + _fill_numbers()[a], String(n[a]))
    if len(doc.materials) > 0:  # only written when the table is not empty, so scenes without one keep their rows
        _push(out, "materials.count", String(len(doc.materials)))
        for k in range(len(doc.materials)):
            var p = "material." + String(k) + "."
            _push(out, p + "id", String(doc.materials[k].id))
            _push(out, p + "friction", _t(doc.materials[k].mu))
            _push(out, p + "hertz", _t(doc.materials[k].hertz))
            _push(out, p + "zeta", _t(doc.materials[k].zeta))
    if len(doc.entities) > 0:  # only written when the scene lists them, so scenes of plain bodies keep their rows
        _push(out, "entities.count", String(len(doc.entities)))
        for k in range(len(doc.entities)):
            var p = "entity." + String(k) + "."
            ref e = doc.entities[k]
            _push(out, p + "parent", String(e.parent))
            _push(out, p + "body", String(e.body))
            _push(out, p + "dim", String(e.dim))
            _push(out, p + "plane", String(e.plane))
            if e.body < 0:
                _push_vec(out, p + "pos", e.pos)
                _push(out, p + "rot.x", _t(e.rot.x))
                _push(out, p + "rot.y", _t(e.rot.y))
                _push(out, p + "rot.z", _t(e.rot.z))
                _push(out, p + "rot.w", _t(e.rot.w))
            if e.tags != 0:
                _push(out, p + "tags", String(e.tags))
            if e.persistent:
                _push(out, p + "persistent", "true")
    if len(doc.members) > 0:
        _push(out, "members.count", String(len(doc.members)))
        for k in range(len(doc.members)):
            var p = "member." + String(k) + "."
            _push(out, p + "entity", String(doc.members[k].entity))
            _push(out, p + "group", String(doc.members[k].group))
    return out^


struct _Rows:
    var d: Dict[String, String]

    def __init__(out self, fields: List[SceneField]):
        self.d = Dict[String, String]()
        for i in range(len(fields)):
            self.d[fields[i].path] = fields[i].text

    def has(self, path: String) -> Bool:
        return path in self.d

    def text(self, path: String) raises WorldError -> String:
        if path not in self.d:
            raise Error("scene_from_fields: missing field `" + path + "`")
        return self.d[path]

    def real(self, path: String) raises WorldError -> Real:
        return Real(Float64(self.text(path)))

    def int(self, path: String) raises WorldError -> Int:
        return Int(self.text(path))

    def uint(self, path: String) raises WorldError -> UInt64:
        """A non-negative integer up to 2^64 - 1, parsed digit by digit (`Int` stops at 2^63 - 1)."""
        var text = self.text(path)
        var bytes = text.as_bytes()
        if len(bytes) == 0:
            raise Error("scene_from_fields: `" + path + "` is empty")
        var v = UInt64(0)
        for i in range(len(bytes)):
            var d = Int(bytes[i]) - 48
            if d < 0 or d > 9:
                raise Error("scene_from_fields: `" + path + "` must be a non-negative integer, got `" + text + "`")
            if v > (UInt64(0xFFFFFFFFFFFFFFFF) - UInt64(d)) // 10:
                raise Error("scene_from_fields: `" + path + "` does not fit 64 bits: `" + text + "`")
            v = v * 10 + UInt64(d)
        return v

    def asset(self, path: String) raises WorldError -> UInt64:
        """`@` and exactly 16 hexadecimal digits in lower case, so an id has one text."""
        var text = self.text(path)
        var bytes = text.as_bytes()
        var v = UInt64(0)
        var good = len(bytes) == 17 and bytes[0] == 64
        if good:
            for i in range(1, 17):
                var c = Int(bytes[i])
                var d = c - 48 if c >= 48 and c <= 57 else (c - 87 if c >= 97 and c <= 102 else -1)
                if d < 0:
                    good = False
                    break
                v = v * 16 + UInt64(d)
        if not good:
            raise Error("scene_from_fields: `" + path + "` must be @ and 16 hexadecimal digits, got `" + text + "`")
        return v

    def vec(self, path: String) raises WorldError -> Vec3:
        return Vec3(self.real(path + ".x"), self.real(path + ".y"), self.real(path + ".z"), 0)

    def flag(self, path: String) raises WorldError -> Bool:
        var t = self.text(path)
        if t == "true":
            return True
        if t == "false":
            return False
        raise Error("scene_from_fields: `" + path + "` must be true or false, got `" + t + "`")


def scene_from_fields(fields: List[SceneField]) raises WorldError -> SceneDoc:
    """Rebuild a document from rows. Strict: a missing or malformed row raises with its path. Rows that this
    build does not know are ignored, so a newer file still opens (the version row says what it needs)."""
    var rows = _Rows(fields)
    var doc = SceneDoc()
    doc.version = rows.int("version")
    doc.dt = Float64(rows.text("dt"))
    doc.gravity = rows.vec("gravity")
    doc.iters = rows.int("solver.iters")
    doc.substeps = rows.int("solver.substeps")
    var n = rows.int("bodies.count")
    if n < 0:
        raise Error("scene_from_fields: bodies.count must be >= 0")
    for i in range(n):
        var p = "body." + String(i) + "."
        var kind_text = rows.text(p + "kind")
        var kind: BodyKind
        if kind_text == "box":
            kind = BodyKind.box
        elif kind_text == "sphere":
            kind = BodyKind.sphere
        elif kind_text == "capsule":
            kind = BodyKind.capsule
        elif kind_text == "hull":
            kind = BodyKind.hull
        elif kind_text == "mesh":
            kind = BodyKind.mesh
        elif kind_text == "heightfield":
            kind = BodyKind.heightfield
        else:
            raise Error("scene_from_fields: `" + p + "kind` must be box, sphere, capsule, hull, mesh or heightfield, got `" + kind_text + "`")
        doc.bodies.append(
            SceneBody(
                kind, Vec3(0, 0, 0, 0) if kind.has_asset() else rows.vec(p + "size"), rows.real(p + "mass"), rows.flag(p + "static"),
                rows.vec(p + "pos"),
                Quat(rows.real(p + "rot.x"), rows.real(p + "rot.y"), rows.real(p + "rot.z"), rows.real(p + "rot.w")),
                rows.vec(p + "vel"), rows.vec(p + "omega"),
                UInt32(rows.uint(p + "category")), UInt32(rows.uint(p + "mask")),
                UInt32(rows.uint(p + "material")), rows.uint(p + "user"),
                BodyProps(
                    rows.real(p + "friction"), rows.real(p + "static_friction"), rows.real(p + "restitution"),
                    _combine_of(rows.int(p + "friction_combine"), p), _combine_of(rows.int(p + "restitution_combine"), p),
                    rows.real(p + "lin_damping"), rows.real(p + "ang_damping"), rows.real(p + "gravity_scale"),
                    rows.real(p + "max_lin"), rows.real(p + "max_ang"), rows.real(p + "rolling"),
                    rows.real(p + "spinning"), rows.real(p + "contact_hertz"), rows.real(p + "contact_zeta"),
                    rows.real(p + "adhesion"), rows.flag(p + "can_sleep"), _ccd_of(rows.int(p + "ccd"), p),
                    rows.flag(p + "report"), rows.real(p + "sleep_lin"), rows.real(p + "sleep_ang"),
                    rows.int(p + "locks"),
                ),
                rows.has(p + "kinematic") and rows.flag(p + "kinematic"),
                rows.asset(p + "asset") if kind.has_asset() else UInt64(0),
            )
        )
    if rows.has("joints.count"):
        var nj = rows.int("joints.count")
        if nj < 0:
            raise Error("scene_from_fields: joints.count must be >= 0")
        for k in range(nj):
            var p = "joint." + String(k) + "."
            var kt = rows.text(p + "kind")
            var kind = JointKind.ball
            if kt == "distance":
                kind = JointKind.distance
            elif kt == "hinge":
                kind = JointKind.hinge
            elif kt == "weld":
                kind = JointKind.weld
            elif kt != "ball":
                raise Error("scene_from_fields: `" + p + "kind` must be ball, distance, hinge or weld, got `" + kt + "`")
            var sj = SceneJoint.plain(kind, rows.int(p + "a"), rows.int(p + "b"), rows.vec(p + "la"), rows.vec(p + "lb"), rows.real(p + "rest"), rows.vec(p + "axis_a"), rows.vec(p + "axis_b"))
            if rows.has(p + "limit.on"):
                sj.lim_on = rows.flag(p + "limit.on")
                sj.lo = rows.real(p + "limit.lo")
                sj.hi = rows.real(p + "limit.hi")
            if rows.has(p + "motor.mode"):
                var mt = rows.text(p + "motor.mode")
                if mt == "velocity":
                    sj.motor = MotorMode.velocity
                elif mt == "position":
                    sj.motor = MotorMode.position
                elif mt != "none":
                    raise Error("scene_from_fields: `" + p + "motor.mode` must be none, velocity or position, got `" + mt + "`")
                sj.target = rows.real(p + "motor.target")
                sj.max_force = rows.real(p + "motor.max_force")
                sj.m_hertz = rows.real(p + "motor.hertz")
                sj.m_zeta = rows.real(p + "motor.zeta")
            if rows.has(p + "spring.hertz"):
                sj.s_hertz = rows.real(p + "spring.hertz")
                sj.s_zeta = rows.real(p + "spring.zeta")
                sj.s_rest = rows.real(p + "spring.rest")
            if rows.has(p + "break.force"):
                sj.break_force = rows.real(p + "break.force")
                sj.break_torque = rows.real(p + "break.torque")
            doc.joints.append(sj^)
    if rows.has("ropes.count"):
        var nr = rows.int("ropes.count")
        if nr < 0:
            raise Error("scene_from_fields: ropes.count must be >= 0")
        for k in range(nr):
            var p = "rope." + String(k) + "."
            var a = _rope_end(rows, p + "a.")
            var b = _rope_end(rows, p + "b.")
            doc.ropes.append(SceneRope(a, b, RopeSpec(
                rows.real(p + "length"), rows.int(p + "segments"), rows.real(p + "mass"), rows.real(p + "radius"),
                rows.real(p + "compliance"), rows.real(p + "break_tension"),
            )))
    if rows.has("characters.count"):
        var nc = rows.int("characters.count")
        if nc < 0:
            raise Error("scene_from_fields: characters.count must be >= 0")
        for k in range(nc):
            var p = "character." + String(k) + "."
            var n = List[Real]()
            for name in _character_numbers():
                n.append(rows.real(p + name))
            var c = List[Int]()
            for name in _character_counts():
                c.append(rows.int(p + name))
            doc.characters.append(SceneCharacter(rows.int(p + "body"), CharacterSpec.of(n, c)))
    if rows.has("cloths.count"):
        var nc = rows.int("cloths.count")
        if nc < 0:
            raise Error("scene_from_fields: cloths.count must be >= 0")
        for k in range(nc):
            var p = "cloth." + String(k) + "."
            var n = List[Real]()
            for name in _cloth_numbers():
                n.append(rows.real(p + name))
            var spec = ClothSpec.of(n, rows.vec(p + "wind"), rows.flag(p + "pushes"))
            var pins = List[ScenePin]()
            var np = rows.int(p + "pins")
            if np < 0:
                raise Error("scene_from_fields: `" + p + "pins` must be >= 0")
            for i in range(np):
                var q = p + "pin." + String(i) + "."
                pins.append(ScenePin(rows.int(q + "vertex"), rows.int(q + "body"), rows.vec(q + "at")))
            doc.cloths.append(SceneCloth(
                rows.asset(p + "asset"), rows.vec(p + "pos"),
                Quat(rows.real(p + "rot.x"), rows.real(p + "rot.y"), rows.real(p + "rot.z"), rows.real(p + "rot.w")), pins^, spec,
            ))
    if rows.has("tanks.count"):
        var nt = rows.int("tanks.count")
        if nt < 0:
            raise Error("scene_from_fields: tanks.count must be >= 0")
        for k in range(nt):
            var p = "tank." + String(k) + "."
            var nf = rows.int(p + "fills")
            if nf < 0:
                raise Error("scene_from_fields: `" + p + "fills` must be >= 0")
            var fills = List[WaterFill]()
            for i in range(nf):
                var n = List[Int]()
                for name in _fill_numbers():
                    n.append(rows.int(p + "fill." + String(i) + "." + name))
                fills.append(WaterFill(n[0], n[1], n[2], n[3], n[4], n[5]))
            doc.tanks.append(TankSpec(
                rows.vec(p + "lo"), rows.int(p + "nx"), rows.int(p + "ny"), rows.int(p + "nz"), rows.real(p + "cell"), fills^,
                rows.real(p + "density"),
            ))
    if rows.has("materials.count"):
        var nm = rows.int("materials.count")
        if nm < 0:
            raise Error("scene_from_fields: materials.count must be >= 0")
        for k in range(nm):
            var p = "material." + String(k) + "."
            doc.materials.append(SceneMaterial(rows.int(p + "id"), rows.real(p + "friction"), rows.real(p + "hertz"), rows.real(p + "zeta")))
    if rows.has("planes.count") and rows.int("planes.count") != 0:
        raise Error("scene_from_fields: the scene has planes, which this world cannot hold yet (ROADMAP 17.107)")
    if rows.has("entities.count"):
        var ne = rows.int("entities.count")
        if ne < 0:
            raise Error("scene_from_fields: entities.count must be >= 0")
        for k in range(ne):
            var p = "entity." + String(k) + "."
            var e = SceneEntity.plain(rows.int(p + "parent"), rows.int(p + "body"))
            e.dim = rows.int(p + "dim")
            e.plane = rows.int(p + "plane")
            if e.body < 0:
                e.pos = rows.vec(p + "pos")
                e.rot = Quat(rows.real(p + "rot.x"), rows.real(p + "rot.y"), rows.real(p + "rot.z"), rows.real(p + "rot.w"))
            if rows.has(p + "tags"):
                e.tags = rows.uint(p + "tags")
            e.persistent = rows.has(p + "persistent") and rows.flag(p + "persistent")
            doc.entities.append(e^)
    if rows.has("members.count"):
        var nm = rows.int("members.count")
        if nm < 0:
            raise Error("scene_from_fields: members.count must be >= 0")
        for k in range(nm):
            var p = "member." + String(k) + "."
            doc.members.append(SceneMember(rows.int(p + "entity"), rows.int(p + "group")))
    return doc^


# -------------------------------------------------------------------- diff


def scene_diff(a: List[SceneField], b: List[SceneField]) -> List[SceneChange]:
    """What turns `a` into `b`, row by row: removed and changed rows in the order of `a`, then added rows in the
    order of `b`. Body rows are addressed by position (`body.3.pos.x`), so inserting a body in the middle shows
    up as the changes of every body after it."""
    var out = List[SceneChange]()
    var in_b = Dict[String, String]()
    for i in range(len(b)):
        in_b[b[i].path] = b[i].text
    var in_a = Dict[String, String]()
    for i in range(len(a)):
        in_a[a[i].path] = a[i].text
    for i in range(len(a)):
        var path = a[i].path
        var other = in_b.get(path)
        if not other:
            out.append(SceneChange(ChangeKind.removed, path, a[i].text, String()))
        elif other.value() != a[i].text:
            out.append(SceneChange(ChangeKind.changed, path, a[i].text, other.value()))
    for i in range(len(b)):
        if b[i].path not in in_a:
            out.append(SceneChange(ChangeKind.added, b[i].path, String(), b[i].text))
    return out^


def scene_apply(base: List[SceneField], changes: List[SceneChange]) raises WorldError -> List[SceneField]:
    """`base` with `changes` applied: a prefab instance is its prefab's rows plus the instance's changes. A change
    whose `before` does not match the row it touches raises, so an override never lands on the wrong base."""
    var removed = Dict[String, Bool]()
    var changed = Dict[String, String]()
    var before = Dict[String, String]()
    var added = List[SceneField]()
    for i in range(len(changes)):
        ref c = changes[i]
        if c.kind == ChangeKind.added:
            added.append(SceneField(c.path, c.after))
        elif c.kind == ChangeKind.removed:
            removed[c.path] = True
            before[c.path] = c.before
        else:
            changed[c.path] = c.after
            before[c.path] = c.before
    var out = List[SceneField]()
    for i in range(len(base)):
        var path = base[i].path
        if path in before and before[path] != base[i].text:
            raise Error("scene_apply: `" + path + "` is `" + base[i].text + "`, the change expects `" + before[path] + "`")
        if path in removed:
            continue
        if path in changed:
            out.append(SceneField(path, changed[path]))
        else:
            out.append(SceneField(path, base[i].text))
    for i in range(len(added)):
        out.append(added[i].copy())
    return out^


# --------------------------------------------------------- single-body records (undo / redo, ROADMAP 17.43)


def body_equal(a: SceneBody, b: SceneBody) -> Bool:
    """True when every row of the two records is equal."""
    var ra = List[SceneField]()
    var rb = List[SceneField]()
    _push_body(ra, 0, a)
    _push_body(rb, 0, b)
    if len(ra) != len(rb):
        return False
    for i in range(len(ra)):
        if ra[i].text != rb[i].text:
            return False
    return True


def same_shape(a: SceneBody, b: SceneBody) -> Bool:
    """Same kind, size, mass and motion type: the record can be written in place (a different shape needs the body
    removed and added again). So does a mesh or height field elsewhere: its vertices are in the world's frame."""
    if a.asset != b.asset:
        return False
    if (a.kind == .mesh or a.kind == .heightfield) and not (
        a.pos == b.pos and a.rot.x == b.rot.x and a.rot.y == b.rot.y and a.rot.z == b.rot.z and a.rot.w == b.rot.w
    ):
        return False
    return (
        a.kind == b.kind and a.size[0] == b.size[0] and a.size[1] == b.size[1] and a.size[2] == b.size[2]
        and a.mass == b.mass and a.is_static == b.is_static and a.kinematic == b.kinematic
    )


def body_record(world: EmbedWorld, h: Int64) raises WorldError -> SceneBody:
    if not world.is_alive(h):
        raise WorldError(.stale, "body_record: the handle is not a live body")
    return export_body(world, unpack_body(h).index())


def _check_record(s: SceneBody) raises WorldError:
    var doc = SceneDoc()
    doc.bodies.append(s.copy())
    _validate(doc)


def refresh_flags(mut world: EmbedWorld):
    """`any_report` and `any_bullet` mean "some live body is flagged"; recompute them so removing the last flagged
    body (or writing its flag off) switches the solver's special case off again, as the setters do."""
    world.scene.bset.refresh_flagged()


def _write_props(mut world: EmbedWorld, slot: Int, p: BodyProps, refresh: Bool = True):
    """Write every property of slot `slot`, defaults included (the setters cannot set "unset" again). The flags the
    solver gates on only go up here, except the two `refresh_flags` recomputes."""
    ref bs = world.scene.bset
    bs.friction[slot] = p.friction
    bs.static_friction[slot] = p.static_friction
    bs.restitution[slot] = p.restitution
    bs.friction_combine[slot] = p.friction_combine
    bs.restitution_combine[slot] = p.restitution_combine
    bs.lin_damping[slot] = p.lin_damping
    bs.ang_damping[slot] = p.ang_damping
    bs.gravity_scale[slot] = p.gravity_scale
    bs.max_lin[slot] = p.max_lin
    bs.max_ang[slot] = p.max_ang
    bs.rolling[slot] = p.rolling
    bs.spinning[slot] = p.spinning
    bs.contact_hertz[slot] = p.contact_hertz
    bs.contact_zeta[slot] = p.contact_zeta
    bs.adhesion[slot] = p.adhesion
    bs.can_sleep[slot] = p.can_sleep
    bs.ccd_mode[slot] = p.ccd_mode
    bs.report[slot] = p.report
    bs.sleep_lin[slot] = p.sleep_lin
    bs.sleep_ang[slot] = p.sleep_ang
    bs.locks[slot] = p.locks
    var d = BodyProps.defaults()
    if (
        p.lin_damping != 0 or p.ang_damping != 0 or p.gravity_scale != d.gravity_scale or p.max_lin != 0
        or p.max_ang != 0 or p.locks != 0 or p.sleep_lin != d.sleep_lin or p.sleep_ang != d.sleep_ang
    ):
        bs.any_props = True
    if p.static_friction >= 0 or p.rolling != 0 or p.spinning != 0 or p.contact_hertz != 0 or p.adhesion != 0:
        bs.any_contact_model = True
    if refresh:
        refresh_flags(world)


def write_body_record(mut world: EmbedWorld, h: Int64, s: SceneBody, refresh: Bool = True, wake: Bool = True) raises WorldError:
    """Overwrite the live body `h` with the record `s`, in place: pose, velocities, properties, collision layer, host
    material and user data. The shape and mass must be the body's own (`same_shape`); otherwise remove the body and
    `restore_body` it. Wakes the body, as the engine's own setters do. `refresh=False` leaves `any_report` / `any_bullet`
    to one `refresh_flags` call by the caller, and `wake=False` the waking to one `wake_islands` call, for a batch of
    writes (each refresh and each wake walks every body)."""
    _check_record(s)
    if not world.is_alive(h):
        raise WorldError(.stale, "write_body_record: the handle is not a live body")
    var slot = unpack_body(h).index()
    if not same_shape(export_body(world, slot), s):
        raise Error("write_body_record: the record has a different shape or mass than the body")
    world.scene.bset.bodies[slot].pos = s.pos
    world.scene.bset.bodies[slot].q = s.rot
    world.scene.bset.bodies[slot].vel = s.vel
    world.scene.bset.bodies[slot].omega = s.omega
    _write_props(world, slot, s.props, refresh)
    world.set_layer(h, s.category, s.mask)
    world.set_material(h, s.material)
    world.set_user(h, s.user)
    if wake:
        world.scene.wake(world.scene.bset.id_of(slot))


def restore_body(mut world: EmbedWorld, h: Int64, s: SceneBody) raises WorldError:
    """Add the body `s` describes back with the identity (slot and generation) `h` had before it was removed, so
    handles held by an editor (selection, references) are valid again."""
    _check_record(s)
    var alone = SceneDoc()
    alone.bodies.append(s.copy())
    check_assets(world, alone)
    world.reserve_slot(h)
    var got = add_body_record(world, s)
    if got != h:
        raise Error("restore_body: the engine gave a different handle than the one reserved")
