"""Soft bodies asleep (#231): the rule that puts a soft body, the rigid bodies it touches and those in contact with
them to sleep together, and the one that wakes them. Used by `ContactScene6.step_soft`; a sleeping soft body is not
stepped (`soft_couple.softbody_pass`).

Rest is judged by place, not by speed. A soft body pushes a rigid one at the end of a substep, so a body it carries
reports about g h while it stands still, and single particles tremble at some cm/s without going anywhere. A group is at
rest when for `sleep_time` nothing in it has been farther than `lin_sleep_tol * sleep_time` (turned more than
`ang_sleep_tol * sleep_time`) from where it was when the time began: the path of a body at the sleep speed (Jolt
Physics tests its bodies the same way)."""

from geometry.quat import Quat
from geometry.vec import Real, Vec3, dot
from collision.collider_set import ColliderSet
from .body_set import BodySet
from .islands import find_root, wake_island
from .rigid6 import Body6, Pose6
from .softbody import SoftBody
from .solver_config import SolverConfig
from diag.arena import FrameArena


def wake_soft_bodies[B: Body6](mut softs: List[SoftBody], mut bset: BodySet[B], colliders: ColliderSet, dt: Real):
    """Before the solve, after contacts have woken their islands: wake every sleeping soft body that was changed from
    outside, lost or lost sight of something it touched, or is about to be touched, and the bodies of its group."""
    var again = True
    while again:  # a woken body may lie on the next soft body
        again = False
        for s in range(len(softs)):
            if softs[s].asleep and (_changed(softs[s], bset) or _visited(softs[s], bset, colliders, dt)):
                wake_soft_body(softs[s], bset)
                again = True


def wake_soft_body[B: Body6](mut soft: SoftBody, mut bset: BodySet[B]):
    """Wake `soft` and the islands of the bodies in its group."""
    var near = soft.near.copy()
    soft.stir()
    for b in near:
        if b < len(bset.bodies) and not bset.is_removed(b):
            wake_island(bset, b)


def rest_soft_bodies[B: Body6](
    mut softs: List[SoftBody], mut bset: BodySet[B], colliders: ColliderSet, dt: Real, cfg: SolverConfig, mut scratch: FrameArena
):
    """At the end of a step: count how long each group has been at rest and put it to sleep. The bodies of an awake
    group get no still time of their own (`islands.update_sleep` would judge them by speed)."""
    var ns = len(softs)
    var n = len(bset.bodies)
    var some = False
    for s in range(ns):
        some = some or not softs[s].asleep
    if not some:
        return
    # soft bodies that touch the same island are one group
    var parent = scratch.scratch[Int](ns, 0)
    for s in range(ns):
        parent[s] = s
    var of = scratch.scratch[Int](n, -1)  # island label -> a soft body that touches it
    for s in range(ns):
        if softs[s].asleep:
            continue
        for b in softs[s].touched:
            if not bset.is_dynamic(b) or bset.island[b] < 0:
                continue
            var l = Int(bset.island[b])
            if of[l] < 0:
                of[l] = s
            else:
                parent[find_root(parent, s)] = find_root(parent, of[l])
    var group = List[List[Int]]()  # by root: its dynamic bodies
    for _ in range(ns):
        group.append(List[Int]())
    for b in range(n):
        if bset.is_dynamic(b) and bset.island[b] >= 0 and of[Int(bset.island[b])] >= 0:
            group[find_root(parent, of[Int(bset.island[b])])].append(b)
            bset.sleep_timer[b] = 0
    var ready = scratch.scratch[Bool](ns, True)  # by root
    for s in range(ns):
        if softs[s].asleep:
            continue
        var g = find_root(parent, s)
        var now = group[g].copy()
        for b in softs[s].touched:
            if not bset.is_dynamic(b) and not bset.is_removed(b):
                now.append(b)
        _count(softs[s], bset, now, dt, cfg)
        if softs[s].still < cfg.sleep_time:
            ready[g] = False
        for b in group[g]:
            if not bset.can_sleep[b]:
                ready[g] = False
    for s in range(ns):
        if not softs[s].asleep and ready[find_root(parent, s)] and _visited(softs[s], bset, colliders, dt):
            ready[find_root(parent, s)] = False
    for s in range(ns):
        if softs[s].asleep or not ready[find_root(parent, s)]:
            continue
        for b in group[find_root(parent, s)]:
            bset.sleeping[b] = True
            bset.bodies[b].halt()
        ref soft = softs[s]
        soft.asleep = True
        soft.near = group[find_root(parent, s)].copy()
        for b in soft.touched:
            if not bset.is_dynamic(b) and not bset.is_removed(b):
                soft.near.append(b)
        _mark(soft, bset)
        for i in range(len(soft.pts)):
            if soft.pts[i].w != 0:
                soft.pts[i].v = Vec3(0, 0, 0, 0)


def _count[B: Body6](mut soft: SoftBody, bset: BodySet[B], now: List[Int], dt: Real, cfg: SolverConfig):
    """Add `dt` to the time `soft` and the bodies `now` have been at rest, or start again from here. A body that joins
    starts it again; one that leaves for a moment is still watched."""
    var reach = cfg.lin_sleep_tol * cfg.sleep_time
    var rest = len(soft.mark) == len(soft.pts)
    for i in range(len(soft.pts)):
        if not rest:
            break
        var d = soft.pts[i].x - soft.mark[i]
        rest = dot(d, d) <= reach * reach
    for k in range(len(soft.near)):
        if not rest:
            break
        var b = soft.near[k]
        if bset.is_removed(b):
            rest = False
            break
        var lin = cfg.lin_sleep_tol
        var ang = cfg.ang_sleep_tol
        if bset.any_props:
            if bset.sleep_lin[b] >= 0:
                lin = bset.sleep_lin[b]
            if bset.sleep_ang[b] >= 0:
                ang = bset.sleep_ang[b]
        rest = _within(bset, b, soft.near_at[k], lin * cfg.sleep_time, ang * cfg.sleep_time)
    if not rest:
        soft.near = now.copy()
        _mark(soft, bset)
        soft.still = 0
        return
    var joined = False
    for b in now:
        if b not in soft.near:
            soft.near.append(b)
            soft.near_at.append(_pose(bset, b))
            joined = True
    soft.still = 0 if joined else soft.still + dt


def _mark[B: Body6](mut soft: SoftBody, bset: BodySet[B]):
    """Remember where the particles and the bodies `near` are."""
    soft.mark.clear()
    for i in range(len(soft.pts)):
        soft.mark.append(soft.pts[i].x)
    soft.near_at.clear()
    for b in soft.near:
        soft.near_at.append(_pose(bset, b))


@always_inline
def _pose[B: Body6](bset: BodySet[B], b: Int) -> Pose6:
    return Pose6(bset.bodies[b].position(), bset.bodies[b].rotation())


def _within[B: Body6](bset: BodySet[B], b: Int, at: Pose6, far: Real, turn: Real) -> Bool:
    """Whether body `b` is no farther than `far` and turned no more than `turn` (small) from `at`."""
    var d = bset.bodies[b].position() - at.pos
    var q = bset.bodies[b].rotation() * at.rot.conjugate()
    var w = Vec3(q.x, q.y, q.z, 0)
    return dot(d, d) <= far * far and 4 * dot(w, w) <= turn * turn


def _changed[B: Body6](soft: SoftBody, bset: BodySet[B]) -> Bool:
    """Whether anything of a sleeping group is not as it was left."""
    if len(soft.mark) != len(soft.pts):
        return True
    for i in range(len(soft.pts)):
        for k in range(3):
            if soft.pts[i].x[k] != soft.mark[i][k] or (soft.pts[i].w != 0 and soft.pts[i].v[k] != 0):
                return True
    for k in range(len(soft.near)):
        var b = soft.near[k]
        if bset.is_removed(b) or (bset.is_dynamic(b) and not bset.sleeping[b]):
            return True
        if bset.is_kinematic(b) and _speed2(bset, b) > 0:
            return True
        if not _within(bset, b, soft.near_at[k], 1e-6, 1e-5):
            return True
    return False


@always_inline
def _speed2[B: Body6](bset: BodySet[B], b: Int) -> Real:
    var v = bset.bodies[b].linear_velocity()
    var w = bset.bodies[b].omega_world()
    return dot(v, v) + dot(w, w)


def _visited[B: Body6](soft: SoftBody, bset: BodySet[B], colliders: ColliderSet, dt: Real) -> Bool:
    """Whether a moving body that is not of the group may reach `soft` in the next step."""
    if len(soft.pts) == 0:
        return False
    var lo = soft.pts[0].x
    var hi = lo
    for i in range(len(soft.pts)):
        lo = min(lo, soft.pts[i].x)
        hi = max(hi, soft.pts[i].x)
    var r = Vec3(soft.radius, soft.radius, soft.radius, 0)
    lo -= r
    hi += r
    for b in range(len(bset.bodies)):
        if bset.is_removed(b) or bset.is_static(b) or bset.sleeping[b] or b in soft.near:
            continue
        if bset.is_kinematic(b) and _speed2(bset, b) == 0:
            continue
        var box = colliders.fat_aabb(b, bset.pose3(b), bset.bodies[b].linear_velocity(), dt)
        var clear = False
        for k in range(3):
            clear = clear or box.min[k] > hi[k] or box.max[k] < lo[k]
        if not clear:
            return True
    return False
