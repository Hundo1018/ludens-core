"""One body taken out of a scene and put back exactly (ROADMAP 17.43): what an undo step keeps of a body.

`read_image` copies the body's rows of `BodySet` and `ColliderSet`, its tier, and for a kinematic triangle mesh the
vertices (for one that is fixed only when asked to: before it is made kinematic). `write_image` puts them on a body that
is alive, or gives the body its old slot and handle back when it was removed. The vertices, heights or children of any
other shape are not copied: `BodyImage.shape` names them by their row in the scene's tables, which keep the row after
`remove_body`. When the scene was replaced (loaded) since, or to keep the image longer than the scene, copy them with
`ColliderSet.copy_geometry` and put the row it returns into `shape`.

Not in the image, because it does not belong to the one body: `sleeping`, `sleep_timer` and `island` (the caller keeps
these columns for every body), contact rules, and the scene-wide switches (`any_props`, ...), which `read_flags` and
`settle_flags` handle once for all bodies and joints of a step.
"""

from collision.broadphase import BroadPhase
from collision.collider_set import ColliderRow, ShapeKind
from geometry.vec import Real, Vec3
from .body_set import BodyId, BodyRow
from .contact6 import ContactConstraint
from .rigid6 import Body6, Pose6
from .joints6 import JointKind
from .solver6 import ContactScene6

comptime FLAG_PROPS = 1
comptime FLAG_CONTACT_MODEL = 2
comptime FLAG_REPORT = 4
comptime FLAG_BULLET = 8
comptime FLAG_BREAK = 16


@fieldwise_init
struct BodyImage[B: Body6](Copyable, Movable):
    var row: BodyRow[Self.B]
    var shape: ColliderRow
    var tier: Int  # 17.85
    # a kinematic triangle mesh, else empty: the vertices in the body's frame, the pose they were last placed at, and
    # where that put them (`placed` alone: a fixed mesh read with `vertices`)
    var kin: List[Real]
    var kin_at: Pose6
    var placed: List[Real]


def read_image[B: Body6, BP: BroadPhase](sc: ContactScene6[B, BP], i: Int, vertices: Bool = False) -> BodyImage[B]:
    var out = BodyImage[B](
        sc.bset.row(i), sc.colliders.row(i), sc.body_tier(i), List[Real](),
        Pose6(sc.bset.bodies[i].position(), sc.bset.bodies[i].rotation()), List[Real](),
    )
    var k = sc._kin_index(i)
    if k >= 0:
        out.kin = sc.kin_local[k].copy()
        out.kin_at = sc.kin_at[k]
    if k >= 0 or (vertices and out.shape.shape == ShapeKind.trimesh):
        out.placed = sc.colliders.meshes[out.shape.mesh_id].v.copy()
    return out^


def write_image[B: Body6, BP: BroadPhase](mut sc: ContactScene6[B, BP], id: BodyId, im: BodyImage[B], fresh: Bool = False) raises:
    """Make body `id` what `im` says: over the living body, or in the free slot `id` was removed from, where `id` is valid
    again. The body's contacts of the last step are forgotten. Raises, with nothing changed, when the slot holds another
    body or never gave out `id`, or the scene does not have the shape's data. `fresh`: the body was added since the last
    step, so it has no contacts to look for."""
    var i = id.index()
    if not sc.colliders.holds(im.shape):
        raise Error("write_image: the scene does not have the shape's data")
    if not sc.bset.is_valid(id):
        if i < 0 or i >= len(sc.bset) or not sc.bset.is_removed(i) or id.gen >= sc.bset.generation[i]:
            raise Error("write_image: the slot is taken, or it never held this body")
        sc.bset.reuse_slot = i
        sc.bset.reuse_gen = id.gen
        _ = sc.bset.push(im.row.body.copy(), im.row.motion)
    sc.bset.set_row(i, im.row)
    sc.colliders.set_row(i, im.shape)
    if im.tier < len(sc.tier_period):
        sc._set_tier(i, im.tier)
    if len(im.kin) > 0:
        sc._put_kin(i, im.kin.copy(), im.kin_at)
    else:
        sc._drop_kin(i)
    if len(im.placed) > 0 and sc.colliders.meshes[im.shape.mesh_id].v != im.placed:
        sc.colliders.move_trimesh(i, im.placed)
    if fresh:
        return
    var kept = List[ContactConstraint]()
    for ref c in sc.cache:
        if c.a != i and c.b != i:
            kept.append(c)
    sc.cache = kept^


def read_flags[B: Body6, BP: BroadPhase](sc: ContactScene6[B, BP]) -> Int:
    """The scene-wide switches (`FLAG_*` bits): each makes the step read a group of per-body or per-joint columns that it
    skips while nobody has set them."""
    var out = 0
    if sc.bset.any_props:
        out |= FLAG_PROPS
    if sc.bset.any_contact_model:
        out |= FLAG_CONTACT_MODEL
    if sc.bset.any_report:
        out |= FLAG_REPORT
    if sc.bset.any_bullet:
        out |= FLAG_BULLET
    if sc.any_break:
        out |= FLAG_BREAK
    return out


def settle_flags[B: Body6, BP: BroadPhase](mut sc: ContactScene6[B, BP], target: Int):
    """Set the switches to `target`, except that one a live body or joint needs stays up."""
    var up = target
    if (read_flags(sc) & ~target) != 0:
        up |= _needed_flags(sc)
    sc.bset.any_props = (up & FLAG_PROPS) != 0
    sc.bset.any_contact_model = (up & FLAG_CONTACT_MODEL) != 0
    sc.bset.any_report = (up & FLAG_REPORT) != 0
    sc.bset.any_bullet = (up & FLAG_BULLET) != 0
    sc.any_break = (up & FLAG_BREAK) != 0


def body_flags[B: Body6, BP: BroadPhase](sc: ContactScene6[B, BP], i: Int) -> Int:
    """The switches body `i` needs: some of their columns differ from what `BodySet.push` writes for a new body."""
    var still = Vec3(0, 0, 0, 0)
    ref b = sc.bset
    var out = 0
    if (
        b.lin_damping[i] != 0 or b.ang_damping[i] != 0 or b.gravity_scale[i] != 1 or b.locks[i] != 0
        or b.max_lin[i] != 0 or b.max_ang[i] != 0 or b.force[i] != still or b.torque[i] != still
        or b.sleep_lin[i] >= 0 or b.sleep_ang[i] >= 0
    ):
        out |= FLAG_PROPS
    if (
        b.static_friction[i] >= 0 or b.rolling[i] != 0 or b.spinning[i] != 0 or b.contact_hertz[i] != 0
        or b.contact_zeta[i] != 0 or b.adhesion[i] != 0
    ):
        out |= FLAG_CONTACT_MODEL
    if b.report[i]:
        out |= FLAG_REPORT
    if b.ccd_mode[i] == .bullet:
        out |= FLAG_BULLET
    return out


def _needed_flags[B: Body6, BP: BroadPhase](sc: ContactScene6[B, BP]) -> Int:
    var out = FLAG_CONTACT_MODEL if sc.bset.load_stiffness else 0
    for i in range(len(sc.bset)):
        if not sc.bset.is_removed(i):
            out |= body_flags(sc, i)
    for c in range(len(sc.joints)):
        if sc.joints[c].kind != JointKind.broken and (sc.break_force[c] < Real.max or sc.break_torque[c] < Real.max):
            out |= FLAG_BREAK
    return out
