"""Soft-body substep and its two-way coupling with rigid bodies (audit F11,
cluster 12): XPBD lattice predict / edge solve / velocity finalize, and the
particle-vs-collider pushout with sweep, Coulomb friction and the equal-and-
opposite impulse into dynamic bodies. Free functions over the soft bodies, a
`BodySet` view and the `ColliderSet`, composed by `ContactScene6`.
"""

from std.math import sqrt
from geometry.vec import Real, Vec3, dot, cross
from collision.collider_set import ColliderSet, Pose3, ShapeKind
from collision.world_query import ray_collider, shape_distance
from .rigid6 import Body6, Pose6
from .body_set import BodySet
from .softbody import SoftBody


# How many times as heavy, and as hard to turn, a body counts at most for the others that press on it (#507). Slabs of
# equal mass in stacks of up to 5, and 5 to 150 kg on a 1 kg plate, stay up and come to rest with 5 to 12 and 1.25 to 2.
comptime SOFT_LOAD_MASS: Real = 8
comptime SOFT_LOAD_TURN: Real = 1.5


def _push_body[B: Body6](mut bset: BodySet[B], held: List[Real], b: Int, x: Vec3, to: Vec3, w: Real, h: Real, most: Real) -> Vec3:
    """Where a particle (or a point of a triangle) of inverse mass `w` at `x` goes when the surface of body `b` asks it to
    go to `to`; `b` gets the opposite impulse and wakes. The two share the way by their inverse masses at the contact,
    as in XPBD (Müller et al. 2020, "Detailed Rigid Body Simulation with Extended Position Based Dynamics"), one
    after the other. `b`'s pose is where its velocity takes it by the end of the substep, and moves along; the scene
    puts it back before the rigid solve, so a body held by others is not pushed into them. A particle that went all the
    way shook a stack on a soft body until it fell (#507). `held` has two factors a body, on its mass and on its inertia,
    for what presses on it (`ContactScene6._soft_substep`): the push has to stop the load as well.

    At most `most` is left to the body: the particle's radius, so that its centre does not stay inside, and 0 for a
    swept hit, which has to end on the face (the next sweep starts there)."""
    if not bset.is_dynamic(b):
        return to
    var dx = to - x
    var l = sqrt(dot(dx, dx))
    if l <= Real(1e-12):
        return to
    var n = dx / l
    var kl = held[2 * b]
    var ka = held[2 * b + 1]
    # what an impulse of 1 N s against the body does to its velocity
    var ghost = bset.bodies[b].copy()
    ghost.halt()
    ghost.apply_impulse(-n, to)
    var u = ghost.linear_velocity()
    var o = ghost.omega_world()
    if bset.mass_ratio > 0:  # as heavy as in its contact rows (#515)
        u *= bset.cscale[b]
        o *= bset.cscale[b]
    if bset.any_props and bset.locks[b] != 0:
        u = bset.free_part(b, u)
        for k in range(3):
            if (bset.locks[b] >> (k + 3)) & 1:
                o[k] = 0
    var wb = -dot(u / kl + cross(o / ka, to - bset.bodies[b].position()), n)
    var left = min(l * (wb / (w + wb)), most)
    var j = (l - left) / (w * h)
    var v = bset.bodies[b].linear_velocity()
    var a = bset.bodies[b].omega_world()
    bset.bodies[b].set_velocity(u * (j / kl), o * (j / ka))
    bset.bodies[b].integrate_pose(h)
    bset.bodies[b].set_velocity(v + u * j, a + o * j)
    if bset.sleeping[b]:
        bset.sleeping[b] = False
        bset.sleep_mixed = True  # #180: one body's sleep state set
        bset.sleep_timer[b] = 0
    return to - n * left


def soft_fric[B: Body6](
    bset: BodySet[B], b: Int, x0: Vec3, pv: Vec3, nw: Vec3, nrm: Vec3,
    h: Real, mu: Real,
) -> Vec3:
    """Position-level Coulomb friction for a particle contact: clamp the
    tangential slide (relative to the body's contact-point motion) to
    mu times the normal correction — static grip inside the cone,
    sliding on it. Folded into the target point so the coupling impulse
    carries the tangential reaction automatically."""
    var nl = sqrt(max(dot(nrm, nrm), Real(1e-18)))
    var n = nrm * (1 / nl)
    var dn = abs(dot(nw - x0, n))
    var vb = bset.bodies[b].velocity_at(nw)
    var slide = (x0 - pv) - vb * h
    var st = slide - n * dot(slide, n)
    var stl = sqrt(max(dot(st, st), Real(1e-18)))
    if stl <= Real(1e-9):
        return nw
    var corr = stl
    if mu * dn < corr:
        corr = mu * dn
    return nw - st * (corr / stl)


def surface_pass[B: Body6](mut soft: SoftBody, mut bset: BodySet[B], colliders: ColliderSet, prev: List[Real], h: Real, back: Bool, held: List[Real]):
    """The triangles between the particles against every collider (#379).

    A triangle has the particles' radius. When a collider comes nearer than
    that to the inside of a triangle or of one of its sides, the point on the
    triangle moves out to the radius: with weights w_k of the three particles
    there, particle k moves by d * m_k^-1 w_k / sum(m_j^-1 w_j^2), and the body
    takes the opposite impulse, so momentum is kept. A nearest point at a
    particle is the particle's own contact, already resolved. Friction as for
    a particle. Meshes, heightfields and distance grids keep the particles'
    contact only: a sheet has no inside to be pushed out of."""
    var r = soft.radius
    var reach = 8 * r  # as far as a triangle may have passed a body in one substep
    var slop = r * Real(1e-3)
    if len(soft.faces) == 0:
        return
    var lo = soft.pts[0].x
    var hi = lo
    for i in range(len(soft.pts)):
        var x = soft.pts[i].x
        var x0 = Vec3(prev[i * 3], prev[i * 3 + 1], prev[i * 3 + 2], 0)
        lo = min(lo, min(x, x0))
        hi = max(hi, max(x, x0))
    var pad = Vec3(r, r, r, 0)
    lo -= pad
    hi += pad
    var tri: List[Vec3] = [lo, lo, lo]
    var old: Array[Vec3, 3] = [lo, lo, lo]
    var nrm = List[Vec3]()  # outward at each particle of the surface, not unit; made when a collider is near
    for b in range(len(bset.bodies)):
        if bset.is_removed(b):
            continue
        var kind = colliders.shape[b]
        if kind == ShapeKind.trimesh or kind == ShapeKind.heightfield or kind == ShapeKind.sdf:
            continue
        var pose = bset.pose3(b)
        var box = colliders.fat_aabb(b, pose, Vec3(0, 0, 0, 0), 0)
        if _apart(box.min, box.max, lo, hi):
            continue
        if len(nrm) == 0:
            nrm.resize(len(soft.pts), Vec3(0, 0, 0, 0))
            for fc in soft.faces:
                var a = soft.pts[fc.a].x
                var m = cross(soft.pts[fc.b].x - a, soft.pts[fc.c].x - a)
                nrm[fc.a] += m
                nrm[fc.b] += m
                nrm[fc.c] += m
        for f0 in range(len(soft.faces)):
            var f = len(soft.faces) - 1 - f0 if back else f0
            var fc = soft.faces[f]
            var id: Array[Int, 3] = [fc.a, fc.b, fc.c]
            for k in range(3):
                tri[k] = soft.pts[id[k]].x
            for k in range(3):
                old[k] = Vec3(prev[id[k] * 3], prev[id[k] * 3 + 1], prev[id[k] * 3 + 2], 0)
            var tlo = min(min(tri[0], min(tri[1], tri[2])), min(old[0], min(old[1], old[2])))
            var thi = max(max(tri[0], max(tri[1], tri[2])), max(old[0], max(old[1], old[2])))
            if _apart(box.min, box.max, tlo - pad, thi + pad):
                continue
            if _clear(colliders, b, pose, tri, old, r - slop):
                continue
            var c = cross(tri[1] - tri[0], tri[2] - tri[0])
            var cl = sqrt(dot(c, c))
            if cl <= Real(1e-12):
                continue
            var out = c / cl
            var d = shape_distance(colliders, b, pose, tri, 0, reach)[0]
            var n = d.normal
            var depth = r - d.dist
            var at = d.pa
            var through = d.overlap
            if not through and d.dist < r and dot(n, out) < 0:
                # On the inside, and not outside another face round a corner:
                # the outward direction at the nearest point is the weighted
                # one of the particles' own.
                var q = _weights(at, tri[0], tri[1], tri[2])
                through = dot(n, nrm[id[0]] * q[0] + nrm[id[1]] * q[1] + nrm[id[2]] * q[2]) < 0
            if not through and d.dist >= r and dot(n, out) < 0:
                # The edges can pull a triangle right through a small body in
                # one substep: was the body in front when it began?
                var was0 = d.pb - bset.bodies[b].velocity_at(d.pb) * h
                var m = cross(old[1] - old[0], old[2] - old[0])
                if dot(was0 - old[0], m) > 0 and _over(was0, old[0], old[1], old[2], m):
                    var q = _weights(at, tri[0], tri[1], tri[2])
                    through = dot(n, nrm[id[0]] * q[0] + nrm[id[1]] * q[1] + nrm[id[2]] * q[2]) < 0
            var near = d
            if through:
                # the collider is in or behind the triangle, but a solid keeps
                # it outside: ask again from a triangle moved inwards until it
                # is clear of the collider and the collider in front of it
                var inward = r + max(d.dist, 0)
                var far = 9 * inward
                while inward < far:
                    for k in range(3):
                        tri[k] = soft.pts[id[k]].x - out * inward
                    d = shape_distance(colliders, b, pose, tri, 0, 2 * far)[0]
                    if not d.overlap and dot(d.normal, out) > 0:
                        break
                    inward *= 2
                # No deeper than the two can have come in this substep: a body
                # that reaches over a corner is beside this face, not in it.
                var u = _weights(d.pa, tri[0], tri[1], tri[2])
                var rise = -bset.bodies[b].velocity_at(d.pb) * h
                for k in range(3):
                    rise += (soft.pts[id[k]].x - old[k]) * u[k]
                through = inward < far and r + inward - d.dist <= 2 * r + max(dot(rise, out), 0)
                if through:
                    n = out
                    depth = r + inward - d.dist
                    at = d.pa
                elif near.overlap:
                    continue
                else:
                    for k in range(3):
                        tri[k] = soft.pts[id[k]].x
            if depth <= slop:
                continue
            var w = _weights(at, tri[0], tri[1], tri[2])
            if not through and max(w[0], max(w[1], w[2])) > Real(1) - Real(1e-3):
                continue
            var den = Real(0)
            var was = Vec3(0, 0, 0, 0)
            var now = Vec3(0, 0, 0, 0)
            for k in range(3):
                den += soft.pts[id[k]].w * w[k] * w[k]
                was += Vec3(prev[id[k] * 3], prev[id[k] * 3 + 1], prev[id[k] * 3 + 2], 0) * w[k]
                now += soft.pts[id[k]].x * w[k]
            if den <= 0:
                continue
            var to = now - n * depth
            if soft.mu > 0:
                to = soft_fric(bset, b, now, was, to, n, h, soft.mu)
            soft.touch(b)
            var lam = (_push_body(bset, held, b, now, to, den, h, r) - now) / den
            for k in range(3):
                soft.pts[id[k]].x += lam * (soft.pts[id[k]].w * w[k])
            if bset.is_dynamic(b):
                pose = bset.pose3(b)


@always_inline
def _apart(alo: Vec3, ahi: Vec3, blo: Vec3, bhi: Vec3) -> Bool:
    for k in range(3):
        if alo[k] > bhi[k] or blo[k] > ahi[k]:
            return True
    return False


def _clear(cs: ColliderSet, b: Int, pose: Pose3, tri: List[Vec3], old: Array[Vec3, 3], r: Real) -> Bool:
    """Whether one face plane of a box or hull has the whole triangle `r` or
    more in front of it, now and before the substep (or it may have gone
    through), so that the distance need not be computed: a cube lying on the
    floor."""
    var box = cs.shape[b] == ShapeKind.box
    if not box and cs.shape[b] != ShapeKind.hull:
        return False
    var q: Array[Vec3, 6] = [tri[0], tri[1], tri[2], old[0], old[1], old[2]]
    for k in range(6):
        var d = q[k] - pose.position
        q[k] = Vec3(dot(d, pose.axes[0]), dot(d, pose.axes[1]), dot(d, pose.axes[2]), 0)
    if box:
        var lo = q[0]
        var hi = q[0]
        for k in range(1, 6):
            lo = min(lo, q[k])
            hi = max(hi, q[k])
        var out = max(lo, -hi) - cs.half[b]
        return max(out[0], max(out[1], out[2])) >= r
    ref hs = cs.hulls[cs.hull_id[b]]
    for f in range(hs.nf()):
        var n = hs.face(f)
        var least = dot(q[0], n)
        for k in range(1, 6):
            least = min(least, dot(q[k], n))
        if least - hs.face_offset(f) >= r:
            return True
    return False


def _over(p: Vec3, a: Vec3, b: Vec3, c: Vec3, m: Vec3) -> Bool:
    """Whether `p` is over the triangle, seen along its normal `m` (not unit),
    with 5 % of a height to spare on each side."""
    var mm = dot(m, m)
    if mm <= Real(1e-24):
        return False
    var least = Real(-0.05) * mm
    return (
        dot(cross(c - b, p - b), m) >= least
        and dot(cross(a - c, p - c), m) >= least
        and dot(cross(b - a, p - a), m) >= least
    )


def _weights(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Vec3:
    """Barycentric weights of `p`, a point of the triangle, none below 0."""
    var e = b - a
    var f = c - a
    var g = p - a
    var ee = dot(e, e)
    var ef = dot(e, f)
    var ff = dot(f, f)
    var ge = dot(g, e)
    var gf = dot(g, f)
    var den = max(ee * ff - ef * ef, Real(1e-30))
    var v = max((ff * ge - ef * gf) / den, 0)
    var w = max((ee * gf - ef * ge) / den, 0)
    var u = max(1 - v - w, 0)
    var s = u + v + w
    return Vec3(u / s, v / s, w / s, 0)


def softbody_pass[B: Body6](
    mut softs: List[SoftBody],
    mut bset: BodySet[B],
    colliders: ColliderSet,
    h_step: Real,
    gravity: Vec3,
    iters: Int,
    ccd: Bool,
    back: Bool,
    held: List[Real],
    step: Int = 0,
    mesh_lead: Real = 0,
    kin_mesh: List[Int] = List[Int](),
    kin_at: List[Pose6] = List[Pose6](),
    first: Bool = True,
):
    """One XPBD substep for every soft body: predict, solve the lattice
    distance constraints, collide particles against every box (pushing
    the equivalent impulse back into dynamic bodies), derive velocities.

    With `ccd` a particle that ends the substep OUTSIDE a box is also
    swept: its pre-substep-to-current segment (in the box's current local
    frame — first-order relative motion) is slab-tested against the
    inflated box, and a crossing snaps it back to the entry face. Slow
    paths never trigger the sweep, so ccd=False results are unchanged.

    `kin_mesh` / `kin_at`: the kinematic triangle meshes and heightfields and the pose their
    vertices were last placed at. The scene places them once per step while
    the bodies move every substep, so a particle is taken into the frame of
    the placed vertices for the query and the answer back: the mesh then
    moves with its body, a substep at a time, instead of a whole step at once
    (which gave the particles it touched `substeps` times its speed).
    `mesh_lead`: dt of the scene step in the first substep, 0 in the others;
    a body with a period missed (period - 1) such steps of the mesh's motion.

    `back`: go through the particles and triangles from the last to the
    first, every other substep: always the same way round, what is left over
    pushes a body the same way each time and it creeps off (#507). `held`:
    see `_push_body`.

    `first`: the first substep of a scene step, which starts `SoftBody.touched` anew. A sleeping soft body is
    left alone (`physics.soft_sleep`).

    ROADMAP 17.85 per-object period: a soft body with `period` p > 1 runs
    only on scene steps where (step + phase) % p == 0, with p times the
    substep (catch-up, no simulated time lost); p = 1 is the plain pass."""
    for s in range(len(softs)):
        if softs[s].asleep:
            continue
        var per = softs[s].period
        if per > 1 and (step + softs[s].phase) % per != 0:
            continue
        if first:
            softs[s].touched.clear()
        var h = h_step * Real(per) if per > 1 else h_step
        var np = len(softs[s].pts)
        var r = softs[s].radius
        var smu = softs[s].mu
        var prev = softs[s].predict(h, gravity)
        softs[s].solve_edges(h, iters)
        # particle vs every collider (bodies default to boxes in this
        # scene; hull/trimesh/heightfield route through `ColliderSet`
        # below, sphere/capsule keep their own exact closed forms here).
        for i0 in range(np):
            var i = np - 1 - i0 if back else i0
            var p = softs[s].pts[i]
            if p.w == 0:
                continue  # kinematic (17.65): colliders do not push it
            for b in range(len(bset.bodies)):
                var kind = colliders.shape[b]
                if (
                    kind == ShapeKind.hull
                    or kind == ShapeKind.trimesh
                    or kind == ShapeKind.heightfield
                    or kind == ShapeKind.sdf
                    or kind == ShapeKind.ellipsoid
                    or kind == ShapeKind.compound
                ):
                    # Point-vs-shape closest point through the collider
                    # registry (17.0f / F4b): a hull's SAT over its own
                    # faces, a mesh's triangle candidates + closest point
                    # on triangle -- see `ColliderSet.soft_particle_contact`.
                    # With `ccd` (17.46) the particle's swept segment is cast
                    # against the collider first: a particle that crossed a
                    # thin hull / mesh / heightfield within the substep is
                    # placed at the first surface hit (radius r outside it),
                    # which outranks the closest-point pushout (that one
                    # would push a particle past the midplane out the FAR
                    # side, the trap the box path below documents).
                    var pv = Vec3(prev[i * 3], prev[i * 3 + 1], prev[i * 3 + 2], 0)
                    var px = p.x
                    var placed = -1
                    if (kind == ShapeKind.trimesh or kind == ShapeKind.heightfield) and len(kin_mesh) > 0 and bset.is_kinematic(b):
                        for k in range(len(kin_mesh)):
                            if kin_mesh[k] == b:
                                placed = k
                    if placed >= 0:
                        ref at = kin_at[placed]
                        pv = pv + bset.bodies[b].velocity_at(pv) * (h_step + mesh_lead * Real(per - 1))
                        px = at.rot.rotate(bset.bodies[b].to_local(px)) + at.pos
                        pv = at.rot.rotate(bset.bodies[b].to_local(pv)) + at.pos
                    var res = colliders.soft_particle_contact(
                        b, bset.pose3(b), px, pv, r
                    )
                    var swept = False
                    if ccd:
                        var seg = px - pv
                        var sl = sqrt(dot(seg, seg))
                        if sl > r:
                            var hit = ray_collider(colliders, b, bset.pose3(b), pv, seg / sl, sl + r)
                            if hit.hit and not hit.start_solid and hit.t <= sl + r:
                                var along = max(hit.t - r, Real(0))
                                swept = True
                                res = (True, pv + seg * (along / sl) + hit.normal * Real(1e-4), hit.normal)
                    if res[0]:
                        if placed >= 0:
                            ref at = kin_at[placed]
                            var inv = at.rot.conjugate()
                            var n3 = bset.bodies[b].act(inv.rotate(res[2])) - bset.bodies[b].position()
                            res = (True, bset.bodies[b].act(inv.rotate(res[1] - at.pos)), n3)
                        var nw3 = res[1]
                        if smu > 0:
                            nw3 = soft_fric(bset,
                                b, p.x,
                                Vec3(
                                    prev[i * 3], prev[i * 3 + 1],
                                    prev[i * 3 + 2], 0,
                                ),
                                nw3, res[2], h, smu,
                            )
                        softs[s].touch(b)
                        p.x = _push_body(bset, held, b, p.x, nw3, p.w, h, Real(0) if swept else r)
                    continue
                if kind != ShapeKind.box:
                    # sphere / capsule: radial pushout from the closest
                    # interior point (capsule = sphere at the closest
                    # point of its world axis segment); same impulse
                    # coupling as the box path below
                    var hh2 = colliders.half[b]
                    var rad = hh2[0]
                    var cen = bset.bodies[b].position()
                    if colliders.shape[b] == .capsule:
                        var axw = bset.bodies[b].act(
                            Vec3(0, hh2[1], 0, 0)
                        ) - cen
                        var tt = dot(p.x - cen, axw) / max(
                            dot(axw, axw), Real(1e-12)
                        )
                        if tt > 1:
                            tt = 1
                        if tt < -1:
                            tt = -1
                        cen = cen + axw * tt
                    var rr = rad + r
                    var dvec = p.x - cen
                    var d2 = dot(dvec, dvec)
                    var nw2 = p.x
                    var hit = False
                    var swept = False
                    if ccd:
                        # swept segment vs the inflated sphere
                        # (quadratic, earliest root in [0,1]) — and it
                        # OUTRANKS the radial pushout, which would eject
                        # a particle that crossed the midplane within
                        # one substep out the FAR side (same trap as the
                        # box path). Capsule: the sphere sits at the
                        # closest axis point of the CURRENT position —
                        # first-order, same spirit as the box sweep.
                        var pv2 = Vec3(
                            prev[i * 3],
                            prev[i * 3 + 1],
                            prev[i * 3 + 2],
                            0,
                        )
                        var s0 = pv2 + bset.bodies[b].linear_velocity() * h
                        var seg = p.x - s0
                        var oc = s0 - cen
                        var cc2 = dot(oc, oc) - rr * rr
                        if dot(seg, seg) > r * r and cc2 > 0:
                            var aa = dot(seg, seg)
                            var bb2 = 2 * dot(oc, seg)
                            var disc = bb2 * bb2 - 4 * aa * cc2
                            if disc >= 0:
                                var tq = (-bb2 - sqrt(disc)) / (2 * aa)
                                if tq >= 0 and tq <= 1:
                                    var entry = s0 + seg * tq
                                    var ed = entry - cen
                                    var el = sqrt(
                                        max(dot(ed, ed), Real(1e-12))
                                    )
                                    nw2 = cen + ed * (rr / el)
                                    hit = True
                                    swept = True
                    if not hit and d2 < rr * rr:
                        var dist = sqrt(max(d2, Real(1e-12)))
                        nw2 = cen + dvec * (rr / dist)
                        hit = True
                    if hit and smu > 0:
                        nw2 = soft_fric(bset,
                            b,
                            p.x,
                            Vec3(
                                prev[i * 3],
                                prev[i * 3 + 1],
                                prev[i * 3 + 2],
                                0,
                            ),
                            nw2,
                            (nw2 - cen) * (1 / rr),
                            h,
                            smu,
                        )
                    if hit:
                        softs[s].touch(b)
                        p.x = _push_body(bset, held, b, p.x, nw2, p.w, h, Real(0) if swept else r)
                    continue
                var lp = bset.bodies[b].to_local(p.x)
                var hh = colliders.half[b]
                var pen = Real(1e30)
                var ax = -1
                var inside = True
                comptime for k in range(3):
                    var pk = (hh[k] + r) - abs(lp[k])
                    if pk <= 0:
                        inside = False
                    elif pk < pen:
                        pen = pk
                        ax = k
                var sgn = Real(0)
                var swept = False
                if ccd:
                    # Swept clamp, and it OUTRANKS the discrete pushout:
                    # a fast particle that crossed the box's midplane
                    # within one substep would be ejected out the FAR
                    # face by min-penetration — the entry face from the
                    # sweep is the truth. RELATIVE motion: shifting the
                    # particle's start by the box's own substep
                    # displacement (+v·h, exact for integrate_pose) lets
                    # one segment in the box's current frame carry both
                    # motions; the box's rotation change is ignored
                    # (first-order sweep). Gated on |dv| > r so slow
                    # scenes keep the discrete path bit-identically.
                    var pv = Vec3(
                        prev[i * 3], prev[i * 3 + 1], prev[i * 3 + 2]
                    , 0)
                    var lp0 = bset.bodies[b].to_local(
                        pv + bset.bodies[b].linear_velocity() * h
                    )
                    var dv = lp - lp0
                    if dot(dv, dv) > r * r:
                        # t_in >= 0 (not > 0): a particle clamped ONTO
                        # the face last substep re-enters with t_in == 0
                        var t_in = Real(-1e30)
                        var t_out = Real(1)
                        var ax_in = -1
                        var miss = False
                        for k in range(3):
                            var he = hh[k] + r
                            if abs(dv[k]) < Real(1e-12):
                                if abs(lp0[k]) > he:
                                    miss = True
                            else:
                                var t1 = (-he - lp0[k]) / dv[k]
                                var t2 = (he - lp0[k]) / dv[k]
                                if t1 > t2:
                                    var tmp = t1
                                    t1 = t2
                                    t2 = tmp
                                if t1 > t_in:
                                    t_in = t1
                                    ax_in = k
                                if t2 < t_out:
                                    t_out = t2
                        if (
                            not miss
                            and ax_in >= 0
                            and t_in >= 0
                            and t_in <= t_out
                            and t_in <= 1
                        ):
                            ax = ax_in
                            # entry side comes from the START point:
                            # after crossing the midplane lp[ax] is
                            # already on the far side
                            sgn = Real(1) if lp0[ax] >= 0 else Real(-1)
                            swept = True
                if not swept:
                    if inside and ax >= 0:
                        sgn = Real(1) if lp[ax] >= 0 else Real(-1)
                    else:
                        continue
                lp[ax] = sgn * (hh[ax] + r)
                var nw = bset.bodies[b].act(lp)
                if smu > 0:
                    # world face normal from a unit local offset
                    var lpo = lp
                    lpo[ax] = sgn * (hh[ax] + r + 1)
                    nw = soft_fric(bset,
                        b,
                        p.x,
                        Vec3(
                            prev[i * 3], prev[i * 3 + 1], prev[i * 3 + 2]
                        , 0),
                        nw,
                        bset.bodies[b].act(lpo) - nw,
                        h,
                        smu,
                    )
                softs[s].touch(b)
                p.x = _push_body(bset, held, b, p.x, nw, p.w, h, Real(0) if swept else r)
            softs[s].pts[i] = p
        surface_pass(softs[s], bset, colliders, prev, h, back, held)
        softs[s].finish(prev, h)
