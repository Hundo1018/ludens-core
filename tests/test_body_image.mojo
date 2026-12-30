# tier: integration
"""What a body slot and a joint slot hold, taken out of a scene and put back (ROADMAP 17.43): the parts of an undo step.

  columns   every per-body list of `BodySet` is in `BodyRow`, or named below with the reason; every list of the scene is
            in `BodyImage`, in `JointRow` or named below. A row with a value of its own in every field comes back whole.
  bodies    for each of the nine kinds of shape: 30 ticks, take the image, remove the body, use the slot for another
            one, put the image back. The scene's snapshot is then the one from before, byte for byte, and stays equal to
            a scene nothing happened to for 120 more ticks. Again with the scene loaded from its snapshot in between,
            when only the copied geometry is left.
  meshes    a triangle mesh that moves with its body comes back where it was and goes on moving.
  joints    a joint comes back with its limits, motor, spring and break thresholds; its impulses start at zero.
  flags     each of 17 properties raises a scene-wide switch, which goes down again when nothing needs it any more.
  extreme   a taken slot, a handle never given out, a shape the scene has no data for and a joint on a dead body are
            refused with nothing changed; 100 removals and returns of a mesh do not make the scene larger.
"""

from collision.collider_set import ColliderSet, CompoundSpec
from ecs.field_diff import FieldDiffs, RowFields
from ecs.schema import schema_of
from geometry.quat import Quat
from geometry.sdf_grid import SdfGrid
from geometry.vec import Real, Vec3
from harness.columns import field_names, list_columns
from harness.runner import Suite
from physics.body_image import BodyImage, FLAG_CONTACT_MODEL, read_flags, read_image, settle_flags, write_image
from physics.body_set import BodyRow, BodySet
from physics.joint_ext import JointExt, JointRow
from physics.joints6 import Joint6, JointKind
from physics.rigid6 import QuatBody6, Inertia3, Pose6
from physics.serialize import scene_from_bytes, scene_to_bytes
from physics.solver6 import BodyId, ContactScene6

comptime Scene = ContactScene6[QuatBody6]
comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)
comptime O = Vec3(0, 0, 0, 0)
comptime KINDS = 9
comptime NAMES = "box sphere capsule hull trimesh heightfield sdf ellipsoid compound"


def at(p: Vec3, h: Vec3) -> QuatBody6:
    return QuatBody6.at_rest(p, Inertia3.box(1.5, h[0], h[1], h[2]))


def tetra(s: Real) -> List[Real]:
    return [s, s, s, -s, -s, s, -s, s, -s, s, -s, -s]


def quad(y: Real, x: Real, s: Real) -> List[Real]:
    return [x - s, y, -s, x + s, y, -s, x + s, y, s, x - s, y, s]


def add_kind(mut sc: Scene, k: Int) raises -> BodyId:
    """The body under test: slot 1, between the floor and what falls on it."""
    var c = Vec3(0, 1, 0, 0)
    if k == 0:
        return sc.add(at(c, Vec3(1, 0.5, 1, 0)), Vec3(1, 0.5, 1, 0), False)
    if k == 1:
        return sc.add_sphere(at(c, Vec3(0.6, 0.6, 0.6, 0)), 0.6, False)
    if k == 2:
        return sc.add_capsule(at(c, Vec3(0.4, 0.8, 0.4, 0)), 0.4, 0.5, False)
    if k == 3:
        return sc.add_hull(at(c, Vec3(0.7, 0.7, 0.7, 0)), tetra(0.7), False)
    if k == 4:
        return sc.add_trimesh(at(O, Vec3(1, 1, 1, 0)), quad(1, 0, 2), [0, 2, 1, 0, 3, 2])
    if k == 5:
        var h = List[Real]()
        for i in range(20 * 18):
            h.append(0.8 + 0.05 * Real(i % 4))
        return sc.add_heightfield(at(O, Vec3(1, 1, 1, 0)), h, 20, 18, 0.25, -2.4, -2.1)
    if k == 6:
        var g = SdfGrid(8, Vec3(-2, -1, -2, 0), 0.5)
        for z in range(8):
            for y in range(8):
                for x in range(8):
                    g.values[(z * 8 + y) * 8 + x] = Real(y) * 0.5 - 2
        return sc.add_sdf(at(O, Vec3(1, 1, 1, 0)), g^)
    if k == 7:
        return sc.add_ellipsoid(at(c, Vec3(0.8, 0.5, 0.6, 0)), Vec3(0.8, 0.5, 0.6, 0), False)
    var spec = CompoundSpec()
    spec.box(Vec3(0.5, 0.2, 0.5, 0), Vec3(0.4, 0, 0, 0), Quat.from_axis_angle(Vec3(0, 0, 1, 0), 0.3))
    spec.hull(tetra(0.4), Vec3(-0.5, 0, 0, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), 0.5))
    spec.sphere(0.3, Vec3(0, 0.3, 0, 0))
    return sc.add_compound(at(c, Vec3(1, 1, 1, 0)), spec, 2, False)


def stage(k: Int) raises -> Scene:
    """A floor, the body under test with every property set, and three bodies that land on it."""
    var sc = Scene()
    _ = sc.add(at(Vec3(0, -0.5, 0, 0), Vec3(20, 0.5, 20, 0)), Vec3(20, 0.5, 20, 0), True)
    var id = add_kind(sc, k)
    var i = id.index()
    sc.bset.restitution[i] = 0.1
    sc.bset.can_sleep[i] = False
    sc.set_friction(i, 0.7)
    sc.bset.friction_combine[i] = .minimum
    sc.set_damping(id, 0.05, 0.1)
    sc.set_gravity_scale(id, 0.9)
    sc.set_sleep_thresholds(id, 0.01, 0.02)
    sc.bset.max_lin[i] = 40
    sc.bset.max_ang[i] = 30
    sc.bset.contact_hertz[i] = 25
    sc.bset.contact_zeta[i] = 5
    sc.bset.static_friction[i] = 0.8
    sc.bset.rolling[i] = 0.01
    sc.bset.spinning[i] = 0.02
    sc.bset.any_contact_model = True
    sc.set_filter(i, 3, 0xFFFF)
    if k == 0:
        sc.set_tier_table([4, 2], [4, 2], [1, 2])
        sc.set_body_tiers([0, 1])
    if k == 4:
        sc.set_mesh_active_angle(id, 1.0)
        sc.set_triangle_materials(id, [2, 7])
    for n in range(3):
        var h = Vec3(0.2, 0.2, 0.2, 0)
        var b = sc.add(at(Vec3(Real(n) * 0.5 - 0.5, 2.5 + Real(n) * 0.6, 0.1, 0), h), h, False)
        sc.set_can_sleep(b, False)
    return sc^


def run(mut sc: Scene, n: Int):
    for _ in range(n):
        sc.step_soft(DT, G)


def bytes_of(mut sc: Scene) raises -> List[UInt8]:
    """The snapshot without what a return cannot give back: the last contact impulses."""
    sc.cache.clear()
    return scene_to_bytes(sc)


struct Rest(Movable):
    """The three columns that belong to a whole island: an undo step keeps them beside the images."""

    var sleeping: List[Bool]
    var timer: List[Real]
    var island: List[Int]

    def __init__(out self, sc: Scene):
        self.sleeping = sc.bset.sleeping.copy()
        self.timer = sc.bset.sleep_timer.copy()
        self.island = sc.bset.island.copy()

    def put(self, mut sc: Scene):
        sc.bset.sleeping = self.sleeping.copy()
        sc.bset.sleep_timer = self.timer.copy()
        sc.bset.island = self.island.copy()


def names(text: String) -> List[String]:
    var out = List[String]()
    for x in text.split(" "):
        out.append(String(x))
    return out^


def test_columns(mut s: Suite):
    # sleeping, sleep_timer, island: the solver's state of the whole island, kept beside the rows; generation and the two
    # after it are the slot's; every step sets cscale and struck, and the
    # spread pushes live from `set_push` to the end of the same step
    var out = names("sleeping sleep_timer island generation gen_hwm free cscale struck spread_force spread_torque")
    var row = field_names[BodyRow[QuatBody6]]()
    row[0] = "bodies"
    var missing = String()
    var lists = list_columns[BodySet[QuatBody6]]()
    for name in lists:
        if name not in row and name not in out:
            missing += " " + name
    s.check(missing == "", "every per-body list is in the row or listed as left out:" + missing)
    s.eqi(len(lists), len(row) + len(out), "the row and the exceptions are all there is")
    # of the scene: in the image or the joint row; put back once per step (material tables, drives, rules, tiers' table);
    # the last step's result, rebuilt by the next one; caches, the index of `hold_queries`, and lists that only keep their capacity (`_spare`, `_cur_*`)
    var held = names("kin_mesh kin_local kin_at tier_of joints jext break_force break_torque")
    var once = names("material_mu material_hz material_zeta drives rules softs tier_iters tier_substeps tier_period")
    var result = names("broken_joints peak_force peak_torque load_force load_torque jsum_f jsum_t jspan jexcess jexcess_up"
                       " sensor_pairs events _prev_keys _prev_peak _cur_keys _cur_peak")
    var caches = names("cache _held _spare _spare2 _clo _chi island_sweeps _np_lo _np_cnt _np_slo _np_scnt _np_raws _np_sraws _np_pose _np_vel _np_omega"
                       " spring_meet _spring_at")
    missing = String()
    var scene = list_columns[Scene]()
    for name in scene:
        if name not in held and name not in once and name not in result and name not in caches:
            missing += " " + name
    s.check(missing == "", "every list of the scene is held, put back once per step, a result or a cache:" + missing)
    s.eqi(len(scene), len(held) + len(once) + len(result) + len(caches), "and those are all there is")
    s.eqi(len(field_names[JointRow]()), 4, "a joint row is the joint, its ext and two thresholds")


def test_rows(mut s: Suite) raises:
    """Every field has a value of its own, so a column that is not read, not written or mixed up with another shows."""
    var d = FieldDiffs()
    var v = Vec3(1, 2, 3, 4)
    var q = Quat(0.1, 0.2, 0.3, 0.9)
    var body = QuatBody6.at_rest(v, Inertia3(2, 3, 4, 5))
    body.set_pose(Pose6(v, q))
    body.set_velocity(v * 2, v * 3)
    var b = BodyRow[QuatBody6](
        body.copy(), .kinematic, 0.1, False, 0.2, .multiply, .geometric, True, v * 4, 0, 0.3, 0.4, 0.5, 24, 0.6, 0.7, v * 5, v * 6,
        0.8, 0.9, True, .bullet, 1.1, 1.2, 1.3, 1.4, 1.5, 1.6,
    )
    var bs = BodySet[QuatBody6]()
    for _ in range(3):
        _ = bs.push(at(O, Vec3(1, 1, 1, 0)), .dynamic)
    var plain = bs.row(0)
    bs.set_row(1, b)
    var f = RowFields(schema_of[BodyRow[QuatBody6]]())
    s.eqi(d.record(f, plain, b).n, len(f.path), "the body row under test differs from a new body in every field")
    s.eqi(d.record(f, bs.row(1), b).n, 0, "a body row comes back whole")
    s.eqi(d.record(f, bs.row(0), plain).n + d.record(f, bs.row(2), plain).n, 0, "and its neighbours are unchanged")

    var sc = stage(0)
    var j = sc.add_joint(Joint6.hinge(2, 3, O, O, Vec3(0, 0, 1, 0)))
    var other = sc.add_joint(Joint6.hinge(3, 4, O, O, Vec3(0, 0, 1, 0)))
    var kept = sc.joint_row(other)
    var before = sc.joint_row(j)
    var r = JointRow(
        Joint6(.slider, 3, 4, v, v * 2, 0.1, v * 3, v * 4, v * 5, v * 6, 0.2),
        JointExt(
            True, 0.3, 0.4, 0.5, .position, 0.6, 0.7, 0.8, 0.9, 1.1, 1.2, 1.3, v * 7, v * 8, q, False, 1.4, 1.5, 1.6, 1.7, 1.8, 32,
            v * 9, v * 10, v * 11, v * 12, v * 13, v * 14,
        ),
        1.9, 2.1,
    )
    var all = RowFields(schema_of[JointRow]())
    s.eqi(d.record(all, before, r).n, len(all.path), "the joint row under test differs from a new joint in every field")
    sc.set_joint_row(j, r)
    var impulses = names("joint.acc joint.acc_ang ext.acc_lo ext.acc_hi ext.acc_motor ext.acc_spring ext.acc_cone"
                         " ext.d6_acc_lin ext.d6_acc_ang")
    var set_ = RowFields(schema_of[JointRow](), impulses)
    var now = sc.joint_row(j)
    s.eqi(d.record(set_, now, r).n, 0, "a joint row comes back whole except for its impulses")
    var zero = r
    zero.joint.acc = O
    zero.joint.acc_ang = O
    zero.ext = r.ext.at_rest()
    s.eqi(d.record(all, now, zero).n, 0, "which are 0")
    s.eqi(d.record(all, zero, r).n, len(impulses), "all of them")
    s.eqi(d.record(all, sc.joint_row(other), kept).n, 0, "and the next joint is unchanged")
    sc.any_ext = False
    sc.step_soft(1.0 / 60, O)  # which counts `any_ext` again
    s.check(sc.any_break and sc.any_ext, "the scene samples its loads and solves its limits again")


def test_bodies(mut s: Suite) raises:
    var labels = names(NAMES)
    for k in range(KINDS):
        var a = stage(k)
        var twin = stage(k)
        run(a, 30)
        run(twin, 30)
        var before = bytes_of(a)
        var rest = Rest(a)
        var id = a.bset.id_of(1)
        var im = read_image(a, 1)
        var shelf = ColliderSet()
        var kept = shelf.copy_geometry(a.colliders, im.shape)
        a.remove_body(id)
        var other = a.add_sphere(at(Vec3(0, 9, 0, 0), Vec3(0.1, 0.1, 0.1, 0)), 0.1, False)
        a.remove_body(other)
        write_image(a, id, im)
        rest.put(a)
        s.check(a.bset.is_valid(id) and not a.bset.is_valid(other), labels[k] + ": the old handle is valid again")
        # the one trace of the other body: the generation it had stays used
        s.check(other.slot == id.slot and a.bset.gen_hwm[1] == other.gen, labels[k] + ": the handle in between is not given out again")
        a.bset.gen_hwm[1] = id.gen
        s.check(bytes_of(a) == before and bytes_of(twin) == before, labels[k] + ": the scene is as it was")
        # the same with nothing left but the copy
        var b = scene_from_bytes(before.copy())
        b.remove_body(id)
        im.shape = b.colliders.copy_geometry(shelf, kept)
        write_image(b, id, im)
        rest.put(b)
        s.check(bytes_of(b) == before, labels[k] + ": from the copied geometry too")
        var equal = 0
        for _ in range(120):
            run(a, 1)
            run(b, 1)
            run(twin, 1)
            var want = scene_to_bytes(twin)
            equal += Int(scene_to_bytes(a) == want and scene_to_bytes(b) == want)
        s.eqi(equal, 120, labels[k] + ": ticks equal to a scene that was left alone")


def test_mesh(mut s: Suite) raises:
    var a = stage(4)
    var twin = stage(4)
    var id = a.bset.id_of(1)
    var turn = Vec3(0, 0, 0.3, 0)
    var still = read_image(a, 1)
    var before = bytes_of(a)
    a.set_kinematic(id)
    a.set_static(id)
    write_image(a, id, still)
    s.check(len(a.kin_mesh) == 0 and bytes_of(a) == before, "the image of a static mesh ends what set_kinematic began")

    var whole = read_image(a, 1, True)
    s.check(len(whole.placed) == 12 and len(still.placed) == 0, "its vertices are in the image only when asked for")
    var moving = stage(4)
    moving.set_kinematic(id)
    moving.set_velocity(id, Vec3(0, 0.5, 0, 0), turn)
    run(moving, 10)
    s.check(moving.colliders.meshes[whole.shape.mesh_id].v != whole.placed, "made kinematic, the mesh moved")
    write_image(moving, id, whole)
    s.check(
        moving.colliders.meshes[whole.shape.mesh_id].v == whole.placed and len(moving.kin_mesh) == 0,
        "and that image puts it back",
    )

    a.set_kinematic(id)
    a.set_velocity(id, Vec3(0, 0.5, 0, 0), turn)
    twin.set_kinematic(id)
    twin.set_velocity(id, Vec3(0, 0.5, 0, 0), turn)
    run(a, 25)
    run(twin, 25)
    # moved by the host since the last step: the vertices are not there yet
    var there = Pose6(a.bset.bodies[1].position() + Vec3(0.1, 0, 0, 0), a.bset.bodies[1].rotation())
    a.teleport(id, there)
    twin.teleport(id, there)
    var im = read_image(a, 1)
    s.eqi(len(im.kin), 12, "the image has the mesh's vertices in the body's frame")
    before = bytes_of(a)
    var rest = Rest(a)
    var rows = len(a.colliders.meshes)
    for _ in range(100):
        a.remove_body(id)
        write_image(a, id, im)
    rest.put(a)
    s.eqi(len(a.colliders.meshes), rows, "100 returns made no new mesh")
    s.eqi(len(a.kin_mesh), 1, "and the mesh is once on the kinematic list")
    s.check(bytes_of(a) == before and bytes_of(twin) == before, "a kinematic mesh: the scene is as it was")

    # two of them, the first one away and back: it is not the last on the list afterwards
    var away = stage(4)
    _ = away.add_trimesh(at(O, Vec3(1, 1, 1, 0)), quad(-3, 6, 1), [0, 2, 1, 0, 3, 2])
    away.set_kinematic(id)
    away.set_kinematic(away.bset.id_of(5))
    away.set_velocity(id, Vec3(0, 0.5, 0, 0), turn)
    before = bytes_of(away)
    rest = Rest(away)
    var first = read_image(away, 1)
    away.remove_body(id)
    write_image(away, id, first)
    rest.put(away)
    s.check(bytes_of(away) == before, "one of two kinematic meshes: the scene is as it was")

    # the image over the living body, after the mesh went on for 10 steps
    run(away, 10)
    write_image(away, id, first)
    s.check(away.colliders.meshes[first.shape.mesh_id].v == first.placed, "over the living body: the vertices are where they were")

    var equal = 0
    for _ in range(60):
        run(a, 1)
        run(twin, 1)
        equal += Int(scene_to_bytes(a) == scene_to_bytes(twin))
    s.eqi(equal, 60, "a kinematic mesh: ticks equal to a scene that was left alone")


def test_flags(mut s: Suite) raises:
    """The scene-wide switches: up when the state to go back to has them up, down only when nothing needs them."""
    var plain = Scene()
    for i in range(3):
        _ = plain.add(at(Vec3(Real(i), 1, 0, 0), Vec3(0.1, 0.1, 0.1, 0)), Vec3(0.1, 0.1, 0.1, 0), False)
    var j = plain.add_joint(Joint6.hinge(0, 1, Vec3(0.5, 0, 0, 0), Vec3(-0.5, 0, 0, 0), Vec3(0, 0, 1, 0)))
    s.eqi(read_flags(plain), 0, "a scene without properties has no flag up")
    var up = 0
    var stay = 0
    var down = 0
    var again = 0
    for k in range(17):
        var a = Scene()
        for i in range(3):
            _ = a.add(at(Vec3(Real(i), 1, 0, 0), Vec3(0.1, 0.1, 0.1, 0)), Vec3(0.1, 0.1, 0.1, 0), False)
        _ = a.add_joint(plain.joints[j])
        var id = a.bset.id_of(1)
        var none = a.bset.row(1)
        if k == 0:
            a.set_damping(id, 0.5, 0)
        elif k == 1:
            a.set_damping(id, 0, 0.5)
        elif k == 2:
            a.set_gravity_scale(id, 0)
        elif k == 3:
            a.set_axis_locks(id, True, False, False, False, False, False)
        elif k == 4:
            a.set_max_velocity(id, 3, 0)
        elif k == 5:
            a.set_max_velocity(id, 0, 3)
        elif k == 6:
            a.add_force(id, Vec3(1, 0, 0, 0))
        elif k == 7:
            a.add_torque(id, Vec3(1, 0, 0, 0))
        elif k == 8:
            a.set_sleep_thresholds(id, 0, -1)
        elif k == 9:
            a.set_static_friction(1, 0)
        elif k == 10:
            a.set_rolling_resistance(1, 0.1)
        elif k == 11:
            a.set_spinning_resistance(1, 0.1)
        elif k == 12:
            a.set_contact_softness(1, 20, 1)
        elif k == 13:
            a.set_adhesion(1, 5)
        elif k == 14:
            a.set_contact_reporting(id, True)
        elif k == 15:
            a.set_ccd_mode(id, .bullet)
        else:
            a.set_joint_break(0, 10, Real.max)
        var f = read_flags(a)
        up += Int(f != 0)
        settle_flags(a, 0)
        stay += Int(read_flags(a) == f)
        a.bset.set_row(1, none)
        a.break_force[0] = Real.max
        settle_flags(a, 0)
        down += Int(read_flags(a) == 0)
        settle_flags(a, f)
        again += Int(read_flags(a) == f)
    s.eqi(up, 17, "each property raises a flag")
    s.eqi(stay, 17, "which stays up while a body or joint needs it")
    s.eqi(down, 17, "goes down when none does")
    s.eqi(again, 17, "and up again when asked")
    plain.set_damping(plain.bset.id_of(2), 0.5, 0)
    plain.set_load_stiffness(True)
    plain.remove_body(plain.bset.id_of(2))
    settle_flags(plain, 0)
    s.eqi(read_flags(plain), FLAG_CONTACT_MODEL, "a removed body needs none; the load stiffness needs its own")


def test_joint_rows(mut s: Suite) raises:
    var a = stage(0)
    for i in range(3):
        _ = a.add_joint(Joint6.ball(0, 2 + i, Vec3(0, 1, 0, 0), Vec3(0, 0, 0, 0)))
    var slots = List[Int]()
    var rows = List[JointRow]()
    for c in range(len(a.joints)):
        slots.append(c)
        rows.append(a.joint_row(c))
    var before = bytes_of(a)
    for c in range(len(a.joints)):
        a.remove_joint(c)
    a.any_break = False
    a.set_joint_rows(slots, rows)
    s.check(bytes_of(a) == before, "all joints of a scene put back in one call")
    a.remove_joint(1)
    a.remove_body(a.bset.id_of(3))
    a.remove_joint(0)
    before = bytes_of(a)
    var refused = 0
    try:
        a.set_joint_rows(slots, rows)
    except:
        refused += 1
    try:
        a.set_joint_rows([0, 99], [rows[0], rows[0]])
    except:
        refused += 1
    s.check(refused == 2 and bytes_of(a) == before, "one that cannot be put back: none is")


def test_refused(mut s: Suite) raises:
    var a = stage(0)
    var j = a.add_joint(Joint6.hinge(2, 3, Vec3(0.2, 0.2, 0, 0), Vec3(-0.2, -0.2, 0, 0), Vec3(0, 0, 1, 0)))
    a.set_joint_limits(j, -0.5, 0.75)
    run(a, 60)
    var r = a.joint_row(j)
    var refused = 0
    var touching = 0
    for ref c in a.cache:
        touching += Int(c.a == 1 or c.b == 1)
    write_image(a, a.bset.id_of(1), read_image(a, 1))
    var kept = 0
    for ref c in a.cache:
        kept += Int(c.a == 1 or c.b == 1)
    s.check(touching > 0 and kept == 0, "the body's contacts of the last step are forgotten")
    var before = bytes_of(a)
    try:
        write_image(a, BodyId(2, a.bset.generation[2] + 5), read_image(a, 2))
    except:
        refused += 1
    a.remove_joint(j)
    try:
        write_image(a, a.bset.id_of(2), read_image(stage(3), 1))  # a hull, and this scene has none
    except:
        refused += 1
    var im = read_image(a, 2)
    var old = a.bset.id_of(2)
    a.remove_body(old)
    try:
        a.set_joint_row(j, r)
    except:
        refused += 1
    try:
        write_image(a, BodyId(2, a.bset.generation[2]), im)  # the slot is free, but no body had this handle
    except:
        refused += 1
    _ = a.add_sphere(at(O, Vec3(1, 1, 1, 0)), 1, False)
    var mid = bytes_of(a)
    try:
        write_image(a, old, im)
    except:
        refused += 1
    s.eqi(refused, 5, "a taken slot, a handle nobody had, a hull without vertices and a joint on a dead body are refused")
    s.check(bytes_of(a) == mid and mid != before, "with nothing changed")


def main() raises:
    var s = Suite("body_image")
    test_columns(s)
    test_rows(s)
    test_bodies(s)
    test_mesh(s)
    test_flags(s)
    test_joint_rows(s)
    test_refused(s)
    s.finish()
