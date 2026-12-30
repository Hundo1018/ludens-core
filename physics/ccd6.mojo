"""Second-stage continuous collision (audit F11, cluster 11): a pose advance that stops at the first touch, a free
function over a `BodySet` view and the `ColliderSet` (for shape kinds, filters and sensors), composed by
`ContactScene6`.
"""

from collision.trimesh import Triangles
from geometry.vec import Real, Vec3, cross, dot, length
from geometry.quat import Quat
from geometry.aabb import AABB
from geometry.gjk_distance import ConvexDistance, support_distance
from geometry.support import SupportCapsule
from collision.collider_set import Axes3, ColliderSet, Pose3, ShapeDesc, SPEC_BASE, ShapeKind
from collision.contact_gen import RawContact, pose_after, try_pair
from collision.manifold import StepMotion
from collision.world_query import desc_distance, kid_distance, shape_distance, QueryShape
from diag.arena import ScratchList
from spatial.bvh import BVH
from .rigid6 import Body6, Pose6
from .body_set import BodySet, CcdMode
from scheduler.dispatch import Dispatch, Task, dispatch_for

comptime CCD_PAR_MIN = 64
"""Fewest fast movers for which `ccd_advance` fans out (ROADMAP 17.54)."""


comptime _CORE_SHARE: Real = 0.25  # core sphere radius / radius of the ball inside the shape (Box2D's core fraction)
comptime _CORE_TOL: Real = 1e-4  # the core counts as touching this close (m)
comptime _CORE_BACKOFF: Real = 0.01  # the core stops this much of the substep before it touches
comptime _CORE_WALLS = 4  # so many walls may take a part of the core's velocity each; then it stands still
comptime _CA_ITERS = 32
# shares of the base margin (`SolverConfig.margin_base`, 2 cm by default)
comptime _TOUCH: Real = 0.05  # this close is touching (1 mm); within the 2 mm where the narrowphase keeps a contact
comptime _SLACK: Real = 0.25  # a pair that touches may close by this much more in a substep (5 mm)
comptime _MET: Real = 0.5  # a pair this close when the tick began is the contact solver's (1 cm)


def _is_static_mesh(k: ShapeKind) -> Bool:
    return k == ShapeKind.trimesh or k == ShapeKind.heightfield


def _placed(p: Pose6) -> Pose3:
    var ax = Array[Vec3, 3](fill=Vec3(0, 0, 0, 0))
    ax[0] = p.rot.rotate(Vec3(1, 0, 0, 0))
    ax[1] = p.rot.rotate(Vec3(0, 1, 0, 0))
    ax[2] = p.rot.rotate(Vec3(0, 0, 1, 0))
    return Pose3(p.pos, ax^)


struct TickStart(Movable):
    """The bodies' poses when the tick began, and the base margin its contacts were made with."""

    var pose: List[Pose6]
    var margin: Real

    def __init__(out self):
        self.pose = List[Pose6]()
        self.margin = SPEC_BASE

    def take[B: Body6](mut self, bset: BodySet[B], margin: Real):
        self.margin = margin
        self.pose.clear()
        for i in range(len(bset.bodies)):
            self.pose.append(Pose6(bset.bodies[i].position(), bset.bodies[i].rotation()))

    def met(self, cs: ColliderSet, i: Int, j: Int) -> Bool:
        """Whether `i` and `j` were so close then that they have a contact in this tick, made for where they touch."""
        var gap = self.margin * _MET
        var d = _dist_at(cs, i, j, _placed(self.pose[i]), _placed(self.pose[j]), gap)
        return d.overlap or d.dist <= gap


struct _Swept(Movable):
    """Body `id` in a substep, at its present velocity plus `dv`."""

    var id: Int
    var pose: Pose3
    var motion: StepMotion
    var r: Real  # how far from the centre a turn still moves the surface

    def __init__[B: Body6](out self, bset: BodySet[B], cs: ColliderSet, i: Int, h: Real, dv: Vec3 = Vec3(0, 0, 0, 0)):
        self.id = i
        self.pose = bset.pose3(i)
        self.motion = StepMotion(self.pose.position, Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0))
        if not bset.inactive(i):
            self.motion = StepMotion(
                self.pose.position, (bset.bodies[i].linear_velocity() + dv) * h, bset.bodies[i].omega_world() * h
            )
        self.r = _turn_radius(cs, i)

    def turn(self) -> Real:
        """The most a point of the surface moves by the rotation."""
        return length(self.motion.rot) * self.r

    def at(self, t: Real) -> Pose3:
        return pose_after(self.motion, self.pose, t)

    def travel(self, p: Vec3, centre: Vec3) -> Vec3:
        """What the point of the body at `p` travels in a whole substep, the body's centre being at `centre`."""
        return self.motion.disp + cross(self.motion.rot, p - centre)


def _turn_radius(cs: ColliderSet, i: Int) -> Real:
    """The radius of the part of collider `i` whose place a turn about the centre changes: none of a sphere, the core
    segment of a capsule."""
    var h = cs.half[i]
    if cs.shape[i] == ShapeKind.sphere:
        return 0
    if cs.shape[i] == ShapeKind.capsule:
        return h[1]
    if cs.shape[i] == ShapeKind.ellipsoid:
        return max(h[0], max(h[1], h[2]))
    return length(h)


def _thinnest(cs: ColliderSet, i: Int) -> Real:
    """Half the thickness of collider `i` where it is thinnest; of a compound, its thinnest child's."""
    var out = Real(1e30)
    for k in range(cs.kid_count(i)):
        var d = cs.kid(i, k)
        if d.kind == ShapeKind.sphere or d.kind == ShapeKind.capsule:
            out = min(out, d.half[0])
        elif d.kind == ShapeKind.hull:
            out = min(out, cs.hulls[d.hid].half_thickness())
        else:
            out = min(out, min(d.half[0], min(d.half[1], d.half[2])))
    return out


def _centre_depth(cs: ColliderSet, i: Int) -> Real:
    """The radius of a ball round the centre of collider `i` that lies inside it: in a compound, inside the child that
    holds the largest. Not positive when the centre is in none, as in a ring."""
    var axes: Axes3 = [Vec3(1, 0, 0, 0), Vec3(0, 1, 0, 0), Vec3(0, 0, 1, 0)]
    var body = Pose3(Vec3(0, 0, 0, 0), axes^)
    var out = Real(-1)
    for k in range(cs.kid_count(i)):
        var d = cs.kid(i, k)
        var kid = cs.kid_pose(i, k, body)
        var c = Vec3(-dot(kid.position, kid.axes[0]), -dot(kid.position, kid.axes[1]), -dot(kid.position, kid.axes[2]), 0)
        ref h = d.half
        if d.kind == ShapeKind.sphere:
            out = max(out, h[0] - length(c))
        elif d.kind == ShapeKind.capsule:
            c[1] -= min(max(c[1], -h[1]), h[1])
            out = max(out, h[0] - length(c))
        elif d.kind == ShapeKind.hull:
            out = max(out, cs.hulls[d.hid].depth_of(c))
        elif d.kind == ShapeKind.ellipsoid:
            out = max(out, min(h[0], min(h[1], h[2])) * (1 - length(Vec3(c[0] / h[0], c[1] / h[1], c[2] / h[2], 0))))
        else:
            out = max(out, min(h[0] - abs(c[0]), min(h[1] - abs(c[1]), h[2] - abs(c[2]))))
    return out


def _dist_at(cs: ColliderSet, i: Int, j: Int, pi: Pose3, pj: Pose3, reach: Real) -> ConvexDistance:
    """Distance from collider `i` at `pi` to `j` at `pj`: the nearest child pair, or the nearest of `i`'s children to
    the candidate triangles within `reach` when `j` is a static mesh."""
    var best = ConvexDistance(Real(1e30), pi.position, pi.position, Vec3(0, 1, 0, 0), False)
    if cs.shape[j] == ShapeKind.sdf:
        # 17.46: each child's core points (+ radius) sampled in the grid
        # (`world_query.shape_distance`): exact for a sphere / capsule core,
        # the vertex distance for a box or hull -- a convex shape meets a
        # locally flat surface first at a vertex
        for a in range(cs.kid_count(i)):
            var da = cs.kid(i, a)
            var pa = cs.kid_pose(i, a, pi)
            var pts = List[Vec3]()
            var rad = Real(0)
            if da.kind == ShapeKind.hull:
                var poly = cs.hull_world_d(da, pa)
                for v in range(len(poly.points)):
                    pts.append(poly.points[v])
            elif da.kind == ShapeKind.sphere or da.kind == ShapeKind.capsule:
                var core = QueryShape(da.kind, da.half, List[Vec3]()).core(pa)
                pts = core[0].copy()
                rad = core[1]
            else:  # box; an ellipsoid by its box
                pts = QueryShape.box(da.half).core(pa)[0].copy()
            var r = shape_distance(cs, j, pj, pts, rad)[0]
            if r.dist < best.dist:
                best = r
        return best
    if _is_static_mesh(cs.shape[j]):
        for a in range(cs.kid_count(i)):
            var da = cs.kid(i, a)
            var pa = cs.kid_pose(i, a, pi)
            var tris = Triangles()
            cs.mesh_candidates(j, cs.kid_box(da, pa, reach), tris)
            for c in range(len(tris)):
                var r = kid_distance(cs, cs.mesh_tri(j, tris[c]), 0, da, pa)
                if r.dist < best.dist:  # (its normal runs triangle -> child)
                    best = ConvexDistance(r.dist, r.pb, r.pa, -r.normal, r.overlap)
        return best
    for a in range(cs.kid_count(i)):
        var da = cs.kid(i, a)
        var pa = cs.kid_pose(i, a, pi)
        for b in range(cs.kid_count(j)):
            var r = desc_distance(cs, da, pa, cs.kid(j, b), cs.kid_pose(j, b, pj))
            if r.dist < best.dist:
                best = r
    return best


def _closes(cs: ColliderSet, a: _Swept, b: _Swept, t: Real, touch: Real, slack: Real) -> Bool:
    """Whether bodies that touch at `t` go on into each other by more than `slack` in what is left of the substep, at
    any point of the contact that the narrowphase makes for them there. A body that its contact has already slowed
    down, one that slides or rolls and one that leaves do not. True when there is no contact to ask."""
    var raws = ScratchList[RawContact]()
    var sensors = ScratchList[RawContact]()
    var pa = a.at(t)
    var pb = b.at(t)
    var still = Vec3(0, 0, 0, 0)
    try_pair(cs, a.id, b.id, pa, pb, still, still, 1, raws, sensors, 2 * touch)
    for c in range(len(raws)):
        ref m = raws[c].m
        var side = Real(1 if raws[c].a == a.id else -1)
        for q in range(m.count):
            var p = m.points[q]
            if dot(a.travel(p, pa.position) - b.travel(p, pb.position), m.normal) * side * (1 - t) > slack:
                return True
    return len(raws) == 0


def ca_fraction[B: Body6](
    bset: BodySet[B], cs: ColliderSet, start: TickStart, i: Int, j: Int, h: Real, dv: Vec3 = Vec3(0, 0, 0, 0),
) -> Real:
    """Where in the substep bodies `i` (its velocity changed by `dv`) and `j` have to stop (1 = nowhere): conservative
    advancement (Mirtich 1996) on the exact convex distance (ROADMAP 17.46) for any convex kinds, compound children and
    the triangles of a static mesh. Each step advances by the distance over the largest closing speed along the separating normal (Mirtich's
    bound, `StepMotion.closing`), which never passes the first touch at constant velocities.

    A touch stops the pair only if it would close on by more than `_SLACK` (`_closes`), so what passes an edge, lands
    after its contact slowed it down, slides or rolls keeps its motion. And only if the pair came together during this
    tick: when it already touches at the start of the substep and was as close when the tick began, a contact made for
    it holds it. A pair that is stopped has such a contact in the next tick, so none is stopped for good (Box2D v3
    leaves a pair that touches at the start of its sweep, the start of the step, to the contacts too)."""
    var a = _Swept(bset, cs, i, h, dv)
    var b = _Swept(bset, cs, j, h)
    var touch = start.margin * _TOUCH
    var reach = length(a.motion.disp - b.motion.disp) + a.turn() + b.turn() + touch
    var t = Real(0)
    for it in range(_CA_ITERS):
        var d = _dist_at(cs, i, j, a.at(t), b.at(t), reach * (1 - t))
        if d.overlap or d.dist <= touch:
            if it == 0 and start.met(cs, i, j):
                return 1
            return t if _closes(cs, a, b, t, touch, start.margin * _SLACK) else 1
        var closing = a.motion.closing(d.normal, a.r) + b.motion.closing(-d.normal, b.r)
        if closing <= 1e-12:
            return 1
        t += (d.dist - touch * 0.5) / closing
        if t >= 1:
            return 1
    return t


def _core_touch[B: Body6](
    bset: BodySet[B], cs: ColliderSet, i: Int, j: Int, r: Real, v: Vec3, h: Real,
) -> Tuple[Real, Vec3]:
    """Where in the substep a ball of radius `r` at the centre of body `i`, moving at `v`, first touches static `j`
    (1 = nowhere), and the direction to `j` there."""
    var c = bset.bodies[i].position()
    var disp = v * h
    var reach = length(disp) + r
    var none = Vec3(0, 0, 0, 0)
    if cs.shape[j] == ShapeKind.box:
        var d = c - bset.bodies[j].position()
        var ax = bset.axes(j)
        for a in range(3):
            if abs(dot(d, ax[a])) - cs.half[j][a] > reach:
                return (Real(1), none)
    var best = Real(1)
    var way = none
    var tris = Triangles()
    var mesh = _is_static_mesh(cs.shape[j])
    var pj = bset.pose3(j)
    if mesh:
        var g = Vec3(reach, reach, reach, 0)
        cs.mesh_candidates(j, AABB[3](c - g, c + g), tris)
    for q in range(len(tris) if mesh else cs.kid_count(j)):
        var t = Real(0)
        for _ in range(_CA_ITERS):
            var p = SupportCapsule(c + disp * t, Vec3(0, 1, 0, 0), 0, 0)
            var dn: ConvexDistance
            if mesh:
                dn = support_distance(p, 0, cs.mesh_tri(j, tris[q]), 0)
            else:
                dn = kid_distance(cs, p, 0, cs.kid(j, q), cs.kid_pose(j, q, pj))
            if dn.overlap:
                break  # the centre is already inside: no side to hold it on
            var closing = dot(disp, dn.normal)
            if closing <= max(1e-5 * length(disp), 1e-12):
                break
            # (the radius stays out of the query: its `overlap` counts it)
            if dn.dist - r <= _CORE_TOL:
                if t < best:
                    best = t
                    way = dn.normal
                break
            t += (dn.dist - r) / closing
            if t >= best:
                break
    return (best, way)


def _core_held[B: Body6](bset: BodySet[B], cs: ColliderSet, i: Int, statics: List[Int], h: Real) -> Vec3:
    """The velocity change that keeps the CORE of body `i` -- a ball round its centre, `_CORE_SHARE` of the largest one
    inside the shape -- out of the static bodies `statics` in this substep: it takes away what carries the core into
    them, like a contact without friction. The body still turns and slides, and what its contacts push it out with
    stays.

    The shape-level sweep leaves a pair that already touches to the contact solver, and in a pile-up the solver can be
    pushed back a little every substep until the centre is through the wall; the core still has a clear path then, so
    this bound holds however deep the shape is pressed in (Box2D v3 sweeps the same core circle when a shape starts in
    contact; ROADMAP 17.46). A body at rest on a static one has its core clear of it. (Until 2026-12-23 the whole pose
    was held and the velocity kept: a plate that had landed too deep hung in the floor for good while it gained speed.)
    """
    var deep = _centre_depth(cs, i)
    if not (deep > 0):
        return Vec3(0, 0, 0, 0)
    var v0 = bset.bodies[i].linear_velocity()
    var v = v0
    for _ in range(_CORE_WALLS):
        var first = Real(1)
        var way = Vec3(0, 0, 0, 0)
        for j in statics:
            var hit = _core_touch(bset, cs, i, j, deep * _CORE_SHARE, v, h)
            if hit[0] < first:
                first = hit[0]
                way = hit[1]
        if first >= 1:
            return v - v0
        var cut = dot(v, way) * (1 - max(first - _CORE_BACKOFF, 0))
        if bset.locks[i] == 0:
            v -= way * cut
        else:
            # along the free axes only (#438), as much more as it takes to lose the same speed into the wall
            var free = bset.free_part(i, way)
            v -= free * (cut / dot(free, free))
    return -v0  # walls on every side


def ccd_advance[B: Body6](
    mut bset: BodySet[B], colliders: ColliderSet, start: TickStart, h: Real, all_bodies: Bool = True,
    par: Bool = False, workers: Int = 0, dispatch: Dispatch = Dispatch.parallel(),
):
    """Swept/TOI pose advance (second-stage CCD, Jolt LinearCast
    direction): a body whose motion relative to another this substep could
    jump the thinnest feature of the pair advances only to where they touch
    (`ca_fraction`) -- the next tick's contact then removes the approach
    velocity with the pair already AT the surface, so the midplane can
    never be crossed. Slow bodies take the plain pose step, bit-identical
    to the non-CCD path (zero-regression guarantee). Clamp fractions are
    decided against the substep-start snapshot before any pose moves, so
    mutually-approaching fast pairs resolve symmetrically.

    Every kind is swept with its real shape and its rotation. Until 17.46's
    correction (2026-12-23) boxes, spheres and capsules were swept as boxes
    that do not turn: a ball that passed a block's edge with 39 mm to spare
    stopped in mid-air for good, and so did a cube rolling over its edge.

    An SDF collider (static) is met through the grid distance of the mover's
    core points (17.46, `_dist_at`). Candidates come from a BVH over every
    body's swept box (its box at the start and at the end of the substep,
    grown by its rotation radius) instead of the all-pairs loop.
    `should_collide` / sensors are consulted, so a filtered or sensor pair
    is never clamped (17.0f / F4c).

    Per-body modes (17.46, `BodySet.ccd_mode`): CcdMode.off bodies are never
    clamped; CcdMode.bullet bodies are swept even when `all_bodies` is False
    (the step's cfg.ccd off) and against every candidate, without the
    "cannot jump the thinnest feature" shortcut.

    `par` (ROADMAP 17.54, `SolverConfig.parallel_collision`): with at least
    `CCD_PAR_MIN` fast movers their clamp fractions are computed through
    `dispatch`, bit-identical to the serial loop."""
    var n = len(bset.bodies)
    var all = List[Int](capacity=n)
    for i in range(n):
        all.append(i)
    _ccd_core(bset, colliders, start, h, all_bodies, all, all, par, workers, dispatch)


def ccd_advance_island[B: Body6](
    mut bset: BodySet[B], colliders: ColliderSet, start: TickStart, h: Real, all_bodies: Bool,
    members: List[Int], mlo: Int, mhi: Int,
):
    """`ccd_advance` for one island of the island-parallel step (17.46):
    only the island's members move, and their candidates are the island's
    members plus the static bodies -- static poses never change during the
    step, so islands running in parallel read nothing another island
    writes. A pair from two islands has no contact this step (a speculative
    contact would have joined the islands), so it is not swept. For a body
    against static geometry the result is the serial `ccd_advance`'s."""
    var movers = List[Int](capacity=mhi - mlo)
    for m in range(mlo, mhi):
        movers.append(members[m])
    var pool = movers.copy()
    for j in range(len(bset.bodies)):
        if bset.is_static(j) and not bset.is_removed(j):
            pool.append(j)
    sort(pool)
    _ccd_core(bset, colliders, start, h, all_bodies, movers, pool)


def _ccd_core[B: Body6](
    mut bset: BodySet[B], colliders: ColliderSet, start: TickStart, h: Real, all_bodies: Bool,
    movers: List[Int], pool: List[Int],
    par: Bool = False, workers: Int = 0, dispatch: Dispatch = Dispatch.parallel(),
):
    """The body of `ccd_advance`: clamp fractions for `movers` against the
    candidates in `pool` (ascending), then advance the movers' poses."""
    var n = len(bset.bodies)
    if bset.any_props:
        for i in movers:
            if bset.locks[i] != 0 and not bset.inactive(i):
                bset.apply_locks(i)
    var frac = List[Real](length=n, fill=1)
    var held = List[Vec3](length=n, fill=Vec3(0, 0, 0, 0))
    var fast = List[Bool](length=n, fill=False)
    var any_fast = False
    for i in movers:
        var f = False
        var mode = bset.ccd_mode[i]
        var wanted = mode == CcdMode.bullet or (all_bodies and mode != CcdMode.off)
        if wanted and not bset.inactive(i) and colliders.shape[i] != ShapeKind.sdf and not _is_static_mesh(colliders.shape[i]):
            var vi = bset.bodies[i].linear_velocity()
            var spin = length(bset.bodies[i].omega_world()) * length(colliders.half[i]) * h
            f = dot(vi, vi) * h * h >= 1e-12 or spin * spin >= 1e-12
        fast[i] = f
        any_fast = any_fast or f
    if any_fast:
        var boxes = List[AABB[3]](capacity=len(pool))
        var ids = List[Int](capacity=len(pool))
        var box_of = List[Int](length=n, fill=-1)
        for j in pool:
            var b0 = colliders.fat_aabb(j, bset.pose3(j), Vec3(0, 0, 0, 0), 0)
            if not bset.inactive(j) and not _is_static_mesh(colliders.shape[j]) and colliders.shape[j] != ShapeKind.sdf:
                var hj = colliders.half[j]
                var rr = length(hj) + length(Vec3(0, hj[0], 0, 0))
                var grow = length(bset.bodies[j].omega_world()) * rr * h
                var d = bset.bodies[j].linear_velocity() * h
                var lo = Vec3(min(b0.min[0], b0.min[0] + d[0]), min(b0.min[1], b0.min[1] + d[1]), min(b0.min[2], b0.min[2] + d[2]), 0)
                var hi = Vec3(max(b0.max[0], b0.max[0] + d[0]), max(b0.max[1], b0.max[1] + d[1]), max(b0.max[2], b0.max[2] + d[2]), 0)
                b0 = AABB[3](lo - Vec3(grow, grow, grow, 0), hi + Vec3(grow, grow, grow, 0))
            box_of[j] = len(boxes)
            boxes.append(b0)
            ids.append(j)
        var bvh = BVH[3]()
        bvh.build_boxes(boxes, ids)
        var fl = List[Int]()
        for i in movers:
            if fast[i]:
                fl.append(i)
        if par and len(fl) >= CCD_PAR_MIN:
            var task = _FracTask[B](bset, colliders, start, bvh, boxes, box_of, fl, frac, held, h)
            dispatch_for(dispatch, task, len(fl), workers)
        else:
            for i in fl:
                frac[i] = _mover_frac(bset, colliders, start, h, bvh, boxes, box_of, i, held[i])
        # the task reads these through untracked pointers: keep them alive
        # past `dispatch_for` (their last tracked use is before it)
        _ = fl^
        _ = boxes^
        _ = box_of^
        _ = bvh^
    for i in movers:
        if not bset.inactive(i):
            if fast[i] and dot(held[i], held[i]) > 0:
                bset.bodies[i].add_velocity(held[i], Vec3(0, 0, 0, 0))
            bset.bodies[i].integrate_pose(h * frac[i])


def _mover_frac[B: Body6](
    bset: BodySet[B], colliders: ColliderSet, start: TickStart, h: Real, bvh: BVH[3],
    boxes: List[AABB[3]], box_of: List[Int], i: Int, mut held: Vec3,
) -> Real:
    """Clamp fraction of fast mover `i` against its swept-box candidates, and in `held` the velocity change that keeps
    its core out of the static ones (`_core_held`). Reads the bodies only; the serial loop and `_FracTask` both call
    it."""
    var best = Real(1)
    var bullet = bset.ccd_mode[i] == CcdMode.bullet
    var turn_i = length(bset.bodies[i].omega_world()) * _turn_radius(colliders, i)
    var thin_i = _thinnest(colliders, i)
    var cand = List[Int]()
    bvh.query_region(boxes[box_of[i]], cand)
    var others = List[Int](capacity=len(cand))
    var statics = List[Int]()
    for j in cand:
        if j == i or not colliders.should_collide(i, j) or colliders.is_sensor(i) or colliders.is_sensor(j):
            continue
        # ROADMAP 17.24: static-kinematic and kinematic-kinematic pairs
        # produce no DISCRETE contact either (`_collect_pairs`) -- CCD must
        # agree.
        if not bset.is_dynamic(i) and not bset.is_dynamic(j):
            continue
        others.append(j)
        if bset.inactive(j) and colliders.shape[j] != ShapeKind.sdf:
            statics.append(j)
    held = _core_held(bset, colliders, i, statics, h)
    var vi = bset.bodies[i].linear_velocity() + held
    for j in others:
        var rel = vi
        var turn = turn_i
        if not bset.inactive(j):
            rel = vi - bset.bodies[j].linear_velocity()
            turn += length(bset.bodies[j].omega_world()) * _turn_radius(colliders, j)
        var thin = thin_i
        if not _is_static_mesh(colliders.shape[j]):
            thin = min(thin, _thinnest(colliders, j))
        if not bullet and (dot(rel, rel) + turn * turn) * h * h <= (thin * 0.5) * (thin * 0.5):
            continue  # cannot jump the pair's thinnest feature
        best = min(best, ca_fraction(bset, colliders, start, i, j, h, held))
    return best


struct _FracTask[B: Body6](Task):
    """ROADMAP 17.54: one fast mover's clamp fraction per item; each item
    writes only its own slots of `frac` and `held`, so any schedule gives
    the serial result bit for bit."""

    var bset: Pointer[BodySet[Self.B], MutUnsafeUntrackedOrigin]
    var col: Pointer[ColliderSet, ImmUnsafeUntrackedOrigin]
    var start: Pointer[TickStart, ImmUnsafeUntrackedOrigin]
    var bvh: Pointer[BVH[3], ImmUnsafeUntrackedOrigin]
    var boxes: Pointer[List[AABB[3]], ImmUnsafeUntrackedOrigin]
    var box_of: Pointer[List[Int], ImmUnsafeUntrackedOrigin]
    var fl: Pointer[List[Int], ImmUnsafeUntrackedOrigin]
    var frac: Pointer[List[Real], MutUnsafeUntrackedOrigin]
    var held: Pointer[List[Vec3], MutUnsafeUntrackedOrigin]
    var h: Real

    def __init__(
        out self, mut bset: BodySet[Self.B], col: ColliderSet, start: TickStart, bvh: BVH[3], boxes: List[AABB[3]],
        box_of: List[Int], fl: List[Int], mut frac: List[Real], mut held: List[Vec3], h: Real,
    ):
        self.bset = Pointer(to=bset).unsafe_origin_cast[MutUnsafeUntrackedOrigin]()
        self.col = Pointer(to=col).unsafe_origin_cast[ImmUnsafeUntrackedOrigin]()
        self.start = Pointer(to=start).unsafe_origin_cast[ImmUnsafeUntrackedOrigin]()
        self.bvh = Pointer(to=bvh).unsafe_origin_cast[ImmUnsafeUntrackedOrigin]()
        self.boxes = Pointer(to=boxes).unsafe_origin_cast[ImmUnsafeUntrackedOrigin]()
        self.box_of = Pointer(to=box_of).unsafe_origin_cast[ImmUnsafeUntrackedOrigin]()
        self.fl = Pointer(to=fl).unsafe_origin_cast[ImmUnsafeUntrackedOrigin]()
        self.frac = Pointer(to=frac).unsafe_origin_cast[MutUnsafeUntrackedOrigin]()
        self.held = Pointer(to=held).unsafe_origin_cast[MutUnsafeUntrackedOrigin]()
        self.h = h

    def run(self, k: Int):
        var i = self.fl[][k]
        self.frac[][i] = _mover_frac(self.bset[], self.col[], self.start[], self.h, self.bvh[], self.boxes[], self.box_of[], i, self.held[][i])
