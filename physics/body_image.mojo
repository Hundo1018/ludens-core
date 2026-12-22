"""One body taken out of a scene and put back exactly (ROADMAP 17.43): what an undo step keeps of a body.

`read_image` copies the body's rows of `BodySet` and `ColliderSet`, its tier, and for a kinematic triangle mesh the
vertices. `write_image` puts them on a body that is alive, or gives the body its old slot and handle back when it was
removed. The vertices, heights or children of any other shape are not copied: `BodyImage.shape` names them by their row in
the scene's tables, which keep the row after `remove_body`. When the scene was replaced (loaded) since, or to keep the
image longer than the scene, copy them with `ColliderSet.copy_geometry` and put the row it returns into `shape`.

Not in the image, because it does not belong to the one body: `sleeping`, `sleep_timer` and `island` (the caller keeps
these columns for every body), contact rules, and the scene-wide flags `any_props`, `any_contact_model`, ...
"""

from collision.broadphase import BroadPhase
from collision.collider_set import ColliderRow
from geometry.vec import Real
from .body_set import BodyId, BodyRow
from .contact6 import ContactConstraint
from .rigid6 import Body6, Pose6
from .solver6 import ContactScene6


@fieldwise_init
struct BodyImage[B: Body6](Copyable, Movable):
    var row: BodyRow[Self.B]
    var shape: ColliderRow
    var tier: Int  # 17.85
    # a kinematic triangle mesh, else empty: the vertices in the body's frame, the pose they were last placed at, and
    # where that put them
    var kin: List[Real]
    var kin_at: Pose6
    var placed: List[Real]


def read_image[B: Body6, BP: BroadPhase](sc: ContactScene6[B, BP], i: Int) -> BodyImage[B]:
    var out = BodyImage[B](
        sc.bset.row(i), sc.colliders.row(i), sc.body_tier(i), List[Real](),
        Pose6(sc.bset.bodies[i].position(), sc.bset.bodies[i].rotation()), List[Real](),
    )
    var k = sc._kin_index(i)
    if k >= 0:
        out.kin = sc.kin_local[k].copy()
        out.kin_at = sc.kin_at[k]
        out.placed = sc.colliders.meshes[out.shape.mesh_id].v.copy()
    return out^


def write_image[B: Body6, BP: BroadPhase](mut sc: ContactScene6[B, BP], id: BodyId, im: BodyImage[B]) raises:
    """Make body `id` what `im` says: over the living body, or in the free slot `id` was removed from, where `id` is valid
    again. The body's contacts of the last step are forgotten. Raises, with nothing changed, when the slot holds another
    body or never gave out `id`, or the scene does not have the shape's data."""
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
    if i < len(sc.tier_of) and im.tier < len(sc.tier_period):
        sc.tier_of[i] = im.tier
    if len(im.kin) > 0:
        sc._put_kin(i, im.kin.copy(), im.kin_at)
        if sc.colliders.meshes[im.shape.mesh_id].v != im.placed:
            sc.colliders.move_trimesh(i, im.placed)
    else:
        sc._drop_kin(i)
    var kept = List[ContactConstraint]()
    for ref c in sc.cache:
        if c.a != i and c.b != i:
            kept.append(c)
    sc.cache = kept^
