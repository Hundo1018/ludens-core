"""Contact generation over the `BroadPhase` seam (audit cluster 7, finding F2).

Two responsibilities, both narrowphase-shaped and both collision's (not
physics's) job:

  * candidate-pair enumeration through a `BroadPhase` instance -- rebuild it
    from this frame's fat AABBs, read its pairs, and reduce them to the exact
    canonical order the reference nested double loop visits pairs in
    (`i < j`, ascending), because that is what makes any backend swapped in
    bit-identical to the brute reference (`collect_bp_pairs`);
  * the per-pair / per-triangle narrowphase test against a `ColliderSet`,
    producing raw contact geometry (`try_pair`, `try_mesh_pair`).

What stays in physics: matching a new contact against last frame's
warm-start cache and preparing body-frame anchors / approach-speed prep for
restitution, because both need a `Body6` (`to_local`, `velocity_at`). This
module returns geometry only -- one manifold per touched feature, plus which
pairs were sensor overlaps -- so 17.13 scene queries and the 17.1 character
controller can call it without ever importing physics.
"""

from diag.arena import ScratchList
from std.math import sqrt
from geometry.vec import Real, Vec3, dot, length, cross
from geometry.gjk import ConvexPoly
from geometry.quat import Quat
from geometry.gjk_distance import convex_distance
from geometry.aabb import AABB
from .collider_set import (
    ColliderSet, Pose3, SHAPE_TRIMESH, SHAPE_HEIGHTFIELD, SHAPE_SPHERE, SHAPE_CAPSULE, SHAPE_BOX, SHAPE_HULL,
    SHAPE_SDF, SHAPE_ELLIPSOID, SHAPE_COMPOUND, SPEC_BASE, support_manifold, ShapeDesc,
)
from .broadphase import BroadPhase, BoxProxy, Pair
from .manifold import ContactManifold, _seg_seg_closest, spread4
from .trimesh import closest_point_on_triangle
from .hull import hull_manifold, _face_patch, _support_edge, _SAME_DEPTH
from .world_query import desc_distance


@always_inline
def _is_mesh(k: Int) -> Bool:
    """Static triangle geometry (the `try_mesh_pair` kinds)."""
    return k == SHAPE_TRIMESH or k == SHAPE_HEIGHTFIELD


@fieldwise_init
struct RawContact(Copyable, ImplicitlyCopyable, Movable):
    """One manifold from the narrowphase: pair `(a, b)`, sub-feature `feat`
    (0 for shape-vs-shape, a triangle index for mesh contact), and the
    manifold itself -- geometry only, no accumulators, no anchors."""

    var a: Int
    var b: Int
    var feat: Int
    var m: ContactManifold[3]


def collect_bp_pairs[BP: BroadPhase](
    mut bp: BP, boxes: List[AABB[BP.dim]], statics: List[Bool], mut out: List[Pair],
    skip: List[Bool] = List[Bool](),
) raises:
    """Rebuild `bp` from `boxes` (proxy == index into `boxes`, i.e. the body
    index), read its candidate pairs, and reduce them to the canonical order
    the nested double loop below would visit: each pair canonicalised to
    `a < b` (a `BroadPhase` backend is free to emit either order -- see
    `bp_sap.mojo`'s docstring), static-static pairs dropped, sorted ascending
    by `(a, b)`. This is the ONLY thing that makes swapping in any backend
    bit-identical to the brute reference: the Gauss-Seidel solve is order-
    dependent, so the pair sequence has to match exactly, not just the set.

    `skip[i]` (when given) leaves box i out of the broadphase entirely: a
    removed body's slot keeps its last pose, and 10000 removed boxes still
    stacked where they were cost 12.5 ms a step in the tree and its
    candidate pairs (ROADMAP 17.79)."""
    var items = List[BoxProxy[BP.dim]](capacity=len(boxes))
    for i in range(len(boxes)):
        if i < len(skip) and skip[i]:
            continue
        items.append(BoxProxy[BP.dim](i, boxes[i]))
    bp.rebuild(items)
    var raw = List[Pair]()
    bp.pairs(raw)
    var keys = List[Int]()
    for c in range(len(raw)):
        var lo = min(raw[c].a, raw[c].b)
        var hi = max(raw[c].a, raw[c].b)
        if statics[lo] and statics[hi]:
            continue
        keys.append((lo << 32) | hi)
    sort(keys)
    for c in range(len(keys)):
        out.append(Pair(keys[c] >> 32, keys[c] & 0xFFFFFFFF))


def speculative_margin(
    vel_a: Vec3, vel_b: Vec3, spec_dt: Real, base: Real = SPEC_BASE
) -> Real:
    """The per-pair speculative margin (0 outside CCD): `base` (default
    `SPEC_BASE`; `SolverConfig.margin_base`, scaled by `UnitScale`, ROADMAP
    17.75) plus how far the pair could close together this step."""
    if spec_dt <= 0:
        return 0
    return base + (sqrt(dot(vel_a, vel_a)) + sqrt(dot(vel_b, vel_b))) * spec_dt


@always_inline
def reach_spin(omega: Vec3, half: Vec3) -> Real:
    """`|w| r`: how fast a point of the shape can move by rotation, `r` the
    length of its half extents."""
    return sqrt(dot(omega, omega)) * sqrt(dot(half, half))


def _linear_part(reach: Vec3, spin: Real) -> Vec3:
    """The linear velocity inside a light-cone reach velocity (`reach` has the
    linear direction and length |v| + spin, `physics.solver6._reach_vel`)."""
    var l = sqrt(dot(reach, reach))
    if l <= spin or l == 0:
        return Vec3(0, 0, 0, 0)
    return reach * ((l - spin) / l)


@fieldwise_init
struct StepMotion(Copyable, ImplicitlyCopyable, Movable):
    """What one body does in a step: moves by `disp` and turns by the rotation
    vector `rot` about its centre."""

    var disp: Vec3
    var rot: Vec3

    def turn(self, t: Real) -> Quat:
        """The rotation done after the fraction `t` of the step."""
        var a = length(self.rot)
        if a < 1e-9:
            return Quat.identity()
        return Quat.from_axis_angle(self.rot / a, a * t)

    def pose(self, p: Pose3, t: Real) -> Pose3:
        var out = p.copy()
        out.position = p.position + self.disp * t
        if dot(self.rot, self.rot) > 0:
            var q = self.turn(t)
            for k in range(3):
                out.axes[k] = q.rotate(p.axes[k])
        return out^

    def closing(self, n: Vec3, r: Real) -> Real:
        """The most any point within `r` of the centre moves along `n` (unit)
        in a whole step: a point at p turns with rot x p, and
        dot(rot x p, n) = dot(p, n x rot) (Mirtich's bound). A car yawing on
        a floor does not close on the floor at all."""
        return dot(self.disp, n) + length(cross(n, self.rot)) * r


comptime _TOUCH_SHARE: Real = 0.1  # paths that come this close (of the base margin, 2 mm by default) count as touching


def _sweep_reaches(a: List[Vec3], ra: Real, centre: Vec3, m: StepMotion, tri: ConvexPoly[3], gap: Real) -> Bool:
    """Whether the hull of points `a` grown by `ra` (a sphere: its centre; a
    capsule: its two ends), moving by `m` about `centre`, comes within `gap` of
    `tri` during the step (Mirtich's conservative advancement: each advance is
    the distance over the largest closing speed along the closest-point
    normal, so it never passes the first touch). True when unsure (iteration
    cap)."""
    var pts = a.copy()
    var r2 = Real(0)
    for k in range(len(pts)):
        var d = pts[k] - centre
        r2 = max(r2, dot(d, d))
    var r = sqrt(r2) + ra
    var t = Real(0)
    for _ in range(24):
        var cd = convex_distance(pts, ra, tri.points, 0)
        if cd.overlap or cd.dist <= gap:
            return True
        var close = m.closing(cd.normal, r)
        if close <= 0:
            return False
        t += (cd.dist - gap * 0.5) / close
        if t >= 1:
            return False
        var q = m.turn(t)
        for k in range(len(pts)):
            pts[k] = centre + m.disp * t + q.rotate(a[k] - centre)
    return True


def _pair_reaches(
    colliders: ColliderSet, i: Int, j: Int, pose_i: Pose3, pose_j: Pose3,
    mi: StepMotion, mj: StepMotion, gap: Real,
) -> Bool:
    """`_sweep_reaches` for two convex colliders that both move. A manifold's
    normal is a face axis and its plane goes on past the face: two bodies
    10 m apart whose paths miss each other were given contact points 10 m off
    a 0.1 m body, and the lever arms drove a 100-body pile-up from 600 m/s to
    9e10 m/s (ROADMAP 17.46). Shapes without an exact distance here count as
    reaching."""
    var di = colliders.desc(i)
    var dj = colliders.desc(j)
    if not (_has_distance(di.kind) and _has_distance(dj.kind)):
        return True
    var ri = length(colliders.half[i])
    var rj = length(colliders.half[j])
    var p = pose_i.copy()
    var q = pose_j.copy()
    var t = Real(0)
    for _ in range(24):
        var cd = desc_distance(colliders, di, p, dj, q)
        if cd.overlap or cd.dist <= gap:
            return True
        var close = mi.closing(cd.normal, ri) + mj.closing(-cd.normal, rj)
        if close <= 0:
            return False
        t += (cd.dist - gap * 0.5) / close
        if t >= 1:
            return False
        p = mi.pose(pose_i, t)
        q = mj.pose(pose_j, t)
    return True


def _has_distance(k: Int) -> Bool:
    return k == SHAPE_BOX or k == SHAPE_SPHERE or k == SHAPE_CAPSULE or k == SHAPE_HULL


def _face_axis_overlap(a: ConvexPoly[3], tri: ConvexPoly[3], face_n: Vec3) -> Real:
    """How far convex `a` reaches past triangle `tri` along -`face_n` (the
    triangle's outward normal): > 0 overlap, < 0 the gap along that axis."""
    var amax = dot(a.points[0], -face_n)
    for i in range(1, len(a.points)):
        amax = max(amax, dot(a.points[i], -face_n))
    var bmin = dot(tri.points[0], -face_n)
    for i in range(1, len(tri.points)):
        bmin = min(bmin, dot(tri.points[i], -face_n))
    return amax - bmin


def _near_segment(p: Vec3, a: Vec3, b: Vec3, tol: Real) -> Bool:
    var ab = b - a
    var l2 = dot(ab, ab)
    var t = Real(0)
    if l2 > 0:
        t = min(max(dot(p - a, ab) / l2, 0), 1)
    var d = p - (a + ab * t)
    return dot(d, d) <= tol * tol


def _corner_at(tri: ConvexPoly[3], p: Vec3) -> Int:
    """Which corner of `tri` lies at `p`, within 0.1 % of its longest edge (-1: none)."""
    var v0 = tri.points[0]
    var v1 = tri.points[1]
    var v2 = tri.points[2]
    var tol = max(length(v1 - v0), max(length(v2 - v1), length(v0 - v2))) * Real(1e-3)
    for k in range(3):
        if length(p - tri.points[k]) <= tol:
            return k
    return -1


def _goes_on(tri: ConvexPoly[3], p: Vec3, n: Vec3) -> Bool:
    """Whether `tri` has a corner at `p` and an edge from there that leads
    along `n` (by more than half a degree)."""
    var k = _corner_at(tri, p)
    if k < 0:
        return False
    for o in range(1, 3):
        var e = tri.points[(k + o) % 3] - tri.points[k]
        if dot(e, n) > length(e) * Real(0.0087):
            return True
    return False


def _surface_goes_on(colliders: ColliderSet, b: Int, t: Int, tris: List[Int], m: ContactManifold[3]) -> Bool:
    """Whether, at the deepest point of `m`, the mesh goes on past triangle
    `t` of mesh `b` towards the body: another of the triangles `tris` has that
    point and comes closer to the body from there, by more than half a degree.

    An edge's active bit speaks for the triangles that own the edge. Where two
    cuts meet on the mesh's border, the triangle between them has no active
    edge, and still the surface ends at its corner: a ball at 20 m/s that
    passed the corner at 9 mm was given that triangle's plane, 8 cm past its
    end, and lost its whole downward speed (`test_ccd6`, ROADMAP 17.46)."""
    var p = m.points[0]
    var d = m.depths[0]
    for k in range(1, m.count):
        if m.depths[k] > d:
            d = m.depths[k]
            p = m.points[k]
    # an ellipsoid's contact point lies halfway to the triangle
    var own = colliders.mesh_tri(b, t)
    p = closest_point_on_triangle(p, own.points[0], own.points[1], own.points[2])
    for c in range(len(tris)):
        if tris[c] == t:
            continue
        var u = colliders.mesh_tri(b, tris[c])
        var v0 = u.points[0]
        var v1 = u.points[1]
        var v2 = u.points[2]
        var size = max(length(v1 - v0), max(length(v2 - v1), length(v0 - v2)))
        var at = closest_point_on_triangle(p, v0, v1, v2)
        if length(at - p) > size * Real(1e-4):
            continue
        # where `u` leads, seen from one edge length out towards the body; the
        # angle and not the way counts, or a sliver would never go on
        var way = closest_point_on_triangle(p - m.normal * size, v0, v1, v2) - at
        var l = length(way)
        if l > size * Real(1e-5) and -dot(way, m.normal) > l * Real(0.0087):
            return True
    return False


def _fix_inactive_edge_normal(
    mut m: ContactManifold[3], colliders: ColliderSet, b: Int, t: Int, tris: List[Int],
    tri: ConvexPoly[3], face_n: Vec3, act: UInt8,
):
    """Ghost-collision guard for a round shape (ROADMAP 17.45, Jolt's active
    edges / Bullet's internal-edge utility): a body sliding over a flat seam
    between two coplanar triangles can be given the seam's EDGE normal (the
    narrowphase sees the triangle alone and does not know its neighbour
    continues the plane), which kicks the body upward and stops it. When the
    manifold normal is not the face normal and none of its points lies on an
    ACTIVE edge (a real crease or a boundary) of this triangle, the face
    normal replaces it and each depth becomes its component along the face
    normal, unless the surface ends there (`_surface_goes_on`). Boxes and
    hulls: `_over_flat_seam`."""
    var want = -face_n  # manifold normals point body -> mesh
    var c = dot(m.normal, want)
    if c >= Real(0.9999):
        return
    var v0 = tri.points[0]
    var v1 = tri.points[1]
    var v2 = tri.points[2]
    var scale = max(length(v1 - v0), max(length(v2 - v1), length(v0 - v2)))
    var tol = scale * Real(0.02)
    for k in range(m.count):
        var p = m.points[k]
        if (act & 1) and _near_segment(p, v0, v1, tol):
            return
        if (act & 2) and _near_segment(p, v1, v2, tol):
            return
        if (act & 4) and _near_segment(p, v2, v0, tol):
            return
    if not _surface_goes_on(colliders, b, t, tris, m):
        return
    m.normal = want
    var proj = max(c, Real(0))
    for k in range(m.count):
        m.depths[k] = m.depths[k] * proj


def _on_active_edge(m: ContactManifold[3], tri: ConvexPoly[3], face_n: Vec3, act: UInt8) -> Bool:
    """Whether the triangle of a box's or hull's contact `m` meets the body
    with an ACTIVE edge of its own (bits: edges 01, 12, 20): its deepest point
    lies on that edge and the normal leans over the edge's outer side, and not
    (within a tenth) over a cut that ends at the same point, for there the
    triangle across the cut is the one closer to the body.

    Both are needed. The point alone does not tell: a box at 8 m/s with its
    front parallel to the next floor triangle, 0.4 m ahead, is equally close to
    that cut all along; it had its point 1.75 m to the side, on the floor's
    border, kept the cut's edge normal and was thrown up at 0.85 m/s
    (`test_active_edges`, ROADMAP 17.46). Nor does the normal: a tilted box
    leans over a border it does not reach."""
    var p = m.points[0]
    var d = m.depths[0]
    for k in range(1, m.count):
        if m.depths[k] > d:
            d = m.depths[k]
            p = m.points[k]
    var v0 = tri.points[0]
    var v1 = tri.points[1]
    var v2 = tri.points[2]
    var tol = max(length(v1 - v0), max(length(v2 - v1), length(v0 - v2))) * Real(1e-3)
    var over_edge = Real(0)
    var over_cut = Real(0)
    for k in range(3):
        var v = tri.points[k]
        var w = tri.points[(k + 1) % 3]
        var out = cross(w - v, face_n)
        var l = length(out)
        if l < Real(1e-12) or not _near_segment(p, v, w, tol):
            continue
        var lean = -dot(m.normal, out) / l
        if dot(tri.points[(k + 2) % 3] - v, out) > 0:
            lean = -lean  # wound the other way round `face_n`
        if (act >> UInt8(k)) & 1 == 1:
            over_edge = max(over_edge, lean)
        else:
            over_cut = max(over_cut, lean)
    return over_edge > 0 and over_cut <= over_edge * Real(0.1)


def _over_flat_seam(
    mut m: ContactManifold[3], body: ConvexPoly[3], faces: List[Real], tri: ConvexPoly[3], tf: List[Real], margin: Real
) -> Bool:
    """Ghost-collision guard for a box or hull `body` (`_fix_inactive_edge_normal`
    for the round shapes) whose contact `m` with `tri` has the normal of an
    INACTIVE edge, a cut through a surface that goes on. The contact with the
    triangle's face takes its place, found afresh along the face normal, so
    that every point lies below the body and is as far from it as its depth
    says.

    A body beside the triangle has no such points; what is below it is the
    triangle across the cut. This one matters only when it rises towards the
    body (a cut may bend by up to the active angle) and the body may be over it
    before the step ends: then the closest point of the body and its height
    over the triangle's plane are the contact (Jolt does the same in
    ManifoldBetweenTwoFaces), and the result is True. Otherwise the contact is a miss.

    So it is when the triangle faces the body with a CORNER. Another triangle
    at that corner is closer to the body or as close, and whether the surface
    goes on below the body only that one can say: the border of a floor may run
    through a corner without following any edge of this triangle."""
    var want = Vec3(-tf[0], -tf[1], -tf[2], 0)
    var deepest = m.depths[0]
    for k in range(1, m.count):
        deepest = max(deepest, m.depths[k])
    var share = dot(m.normal, want)
    var edge = _support_edge(tri, -m.normal)
    if edge or deepest < 0 or share >= Real(0.7):
        var flat = _face_patch(body, tri, faces, tf, want, False, margin)
        if flat.hit:
            m = flat^
            return False
    if not edge or share <= 0:
        m = ContactManifold[3].miss()
        return False
    var out = ContactManifold[3].hit_along(want)
    for k in range(m.count):
        if m.depths[k] >= deepest - Real(1e-4):
            var d = m.depths[k] * share
            out.add(m.points[k] + m.normal * m.depths[k] - want * d, d)
    m = out^
    return True


def sphere_triangle_manifold(
    c: Vec3, r: Real, margin: Real, v0: Vec3, v1: Vec3, v2: Vec3, face_n: Vec3
) -> ContactManifold[3]:
    """Analytic sphere vs one mesh triangle (ROADMAP 17.45): the closest point
    on the triangle, normal from the centre toward it (body -> mesh), depth
    r - distance (negative within `margin`: speculative). A centre behind
    the plane is a miss; `_facing` turns a triangle hit from its back round
    before it gets here."""
    if dot(c - v0, face_n) < 0:
        return ContactManifold[3].miss()
    var q = closest_point_on_triangle(c, v0, v1, v2)
    var dv = q - c
    var d2 = dot(dv, dv)
    var reach = r + margin
    if d2 > reach * reach:
        return ContactManifold[3].miss()
    var d = sqrt(d2)
    var n = dv / d if d > 1e-9 else -face_n
    var m = ContactManifold[3].hit_along(n)
    m.add(q, r - d)
    return m


def capsule_triangle_manifold(
    p0: Vec3, p1: Vec3, r: Real, margin: Real, v0: Vec3, v1: Vec3, v2: Vec3, face_n: Vec3
) -> ContactManifold[3]:
    """Analytic capsule (segment p0-p1, radius r) vs one mesh triangle: up to
    two points -- the segment's endpoints when they reach the triangle (a
    capsule lying on a face rests on both), otherwise the closest segment /
    triangle pair (segment vs each edge, or the segment piercing the face).
    One normal for the manifold, from the deepest pair."""
    var reach = r + margin
    var ss = List[Vec3]()
    var qs = List[Vec3]()
    var ds = List[Real]()
    for e in range(2):
        var p = p0 if e == 0 else p1
        if dot(p - v0, face_n) < 0:
            continue
        var q = closest_point_on_triangle(p, v0, v1, v2)
        var dd = length(q - p)
        if dd <= reach:
            ss.append(p)
            qs.append(q)
            ds.append(dd)
    if len(ss) < 2:
        # the segment's own closest approach: vs the three edges, and the
        # point where it pierces the face (distance 0) if it does
        var best_s = p0
        var best_q = p0
        var best_d = Real(1e30)
        for k in range(3):
            var ea = v0 if k == 0 else (v1 if k == 1 else v2)
            var eb = v1 if k == 0 else (v2 if k == 1 else v0)
            var pr = _seg_seg_closest(p0, p1, ea, eb)
            var dd = length(pr[1] - pr[0])
            if dd < best_d:
                best_d = dd
                best_s = pr[0]
                best_q = pr[1]
        var s0 = dot(p0 - v0, face_n)
        var s1 = dot(p1 - v0, face_n)
        if s0 * s1 < 0:
            var x = p0 + (p1 - p0) * (s0 / (s0 - s1))
            var on = closest_point_on_triangle(x, v0, v1, v2)
            if length(on - x) < 1e-6:
                best_s = x
                best_q = x
                best_d = 0
        if best_d <= reach and dot(best_s - v0, face_n) >= -r:
            var dup = False
            for k in range(len(ss)):
                if length(ss[k] - best_s) < r * 0.2:
                    dup = True
            if not dup:
                ss.append(best_s)
                qs.append(best_q)
                ds.append(best_d)
    if len(ss) == 0:
        return ContactManifold[3].miss()
    var deep = 0
    for k in range(len(ds)):
        if ds[k] < ds[deep]:
            deep = k
    var dv = qs[deep] - ss[deep]
    var n = dv / ds[deep] if ds[deep] > 1e-9 else -face_n
    var m = ContactManifold[3].hit_along(n)
    m.add(qs[deep], r - ds[deep])
    for k in range(len(ss)):
        if k != deep and m.count < 2:
            m.add(qs[k], r - ds[k])
    return m


def _round_on_flat_seam(
    mut m: ContactManifold[3], colliders: ColliderSet, b: Int, t: Int, tris: List[Int],
    tri: ConvexPoly[3], face_n: Vec3, act: UInt8, c: Vec3, r: Real,
):
    """A sphere whose closest point on this triangle is an INACTIVE edge or
    vertex (a flat seam to a coplanar neighbour) gets the face normal and its
    height above the plane instead of the tilted centre-to-edge normal, unless
    the surface ends there (`_surface_goes_on`). With
    the tilted normal, the neighbour ahead of a rolling ball becomes a
    speculative contact the ball approaches along a forward-down direction,
    and the solver brakes it there (measured: a ball rolling at 3 m/s over a
    400-quad floor lost 1 m/s and hopped at 0.56 m/s)."""
    var want = -face_n
    if dot(m.normal, want) >= Real(0.9999):
        return
    var v0 = tri.points[0]
    var v1 = tri.points[1]
    var v2 = tri.points[2]
    var scale = max(length(v1 - v0), max(length(v2 - v1), length(v0 - v2)))
    var tol = scale * Real(0.02)
    var p = m.points[0]
    if (act & 1) and _near_segment(p, v0, v1, tol):
        return
    if (act & 2) and _near_segment(p, v1, v2, tol):
        return
    if (act & 4) and _near_segment(p, v2, v0, tol):
        return
    if not _surface_goes_on(colliders, b, t, tris, m):
        return
    var h = dot(c - v0, face_n)
    m.normal = want
    m.points[0] = c - face_n * h
    m.depths[0] = r - h


enum _MeshSide(Equatable, ImplicitlyCopyable, Writable):
    """Which side of a mesh triangle a body is on."""

    case front
    case back
    case edge  # over a convex edge: another triangle's top is what it meets


def _mesh_side(colliders: ColliderSet, b: Int, t: Int, tri: ConvexPoly[3], face_n: Vec3, c: Vec3) -> _MeshSide:
    """Which side of triangle `t` of mesh `b` a body centred at `c` is on (ROADMAP 17.46, #273: a mesh blocks from both sides, and the side the
    centre is on is the side the body is pushed to).

    Being behind the PLANE is not enough: a ball on top of a closed box is
    behind the plane of the side wall it is about to roll past. Its closest
    point on that wall is then the convex edge the wall shares with the top,
    so the top is what it meets (`_MeshSide.edge`). A heightfield is solid below:
    always the front."""
    if colliders.shape[b] != SHAPE_TRIMESH:
        return _MeshSide.front
    var v0 = tri.points[0]
    var v1 = tri.points[1]
    var v2 = tri.points[2]
    if dot(c - v0, face_n) >= 0:
        return _MeshSide.front
    var convex = colliders.mesh_convex(b, t)
    if convex == 0:
        return _MeshSide.back
    var q = closest_point_on_triangle(c, v0, v1, v2)
    var tol = max(length(v1 - v0), max(length(v2 - v1), length(v0 - v2))) * Real(1e-5)
    if (convex & 1) and _near_segment(q, v0, v1, tol):
        return _MeshSide.edge
    if (convex & 2) and _near_segment(q, v1, v2, tol):
        return _MeshSide.edge
    if (convex & 4) and _near_segment(q, v2, v0, tol):
        return _MeshSide.edge
    return _MeshSide.back


def _facing(
    colliders: ColliderSet, b: Int, t: Int, c: Vec3, mut tri: ConvexPoly[3], mut tf: List[Real]
) -> _MeshSide:
    """Turn triangle `t` (vertices, face normal) round when
    the body centred at `c` is behind it, so everything after sees its front. Returns the
    side the body was on."""
    var side = _mesh_side(colliders, b, t, tri, Vec3(tf[0], tf[1], tf[2], 0), c)
    if side != _MeshSide.back:
        return side
    var v1 = tri.points[1]
    tri.points[1] = tri.points[2]
    tri.points[2] = v1
    for k in range(3):
        tf[k] = -tf[k]
    return side


def _active_facing(colliders: ColliderSet, b: Int, t: Int, side: _MeshSide) -> UInt8:
    """Active-edge bits of triangle `t` as `_facing` left it. Asked for only
    after a hit: a heightfield searches its grid for them."""
    var act = colliders.mesh_active(b, t)
    if side == _MeshSide.back:
        # edges (01, 12, 20) of (v0, v2, v1) are the old (20, 12, 01)
        act = (act & 2) | ((act & 1) << 2) | ((act & 4) >> 2)
    return act


def _pushes_in(side: _MeshSide, normal: Vec3, tf: List[Real]) -> Bool:
    """A body over a convex edge (`_MeshSide.edge`) pushed back INTO this
    triangle's solid side (`normal` points body -> mesh): the front of a
    crate just past the edge of a closed box overlaps the side wall by
    millimetres, the narrowphase takes that as the shortest way out, and the
    crate lost 1 of 1.5 m/s and hopped (`test_mesh_two_sided`). The triangle
    across the edge carries it."""
    return side == _MeshSide.edge and normal[0] * tf[0] + normal[1] * tf[1] + normal[2] * tf[2] > Real(1e-3)


def try_mesh_pair(
    colliders: ColliderSet, i: Int, j: Int,
    pose_i: Pose3, pose_j: Pose3, margin: Real, mut out: ScratchList[RawContact],
    keep: Real = SPEC_BASE, move: Optional[StepMotion] = None,
):
    """Contact against static level geometry.

    Unlike every other pair, this emits MORE THAN ONE manifold: a crate
    landing in a valley rests on several triangles, and collapsing them into
    one contact would pick a single normal for a surface that has two. Each
    triangle therefore becomes its own `RawContact`, keyed by triangle index
    so physics's warm-start cache stays per-triangle across frames."""
    var a = i  # the dynamic body
    var b = j  # the static mesh
    var pa = pose_i.copy()
    if _is_mesh(colliders.shape[i]):
        a = j
        b = i
        pa = pose_j.copy()
    if _is_mesh(colliders.shape[a]) or colliders.shape[a] == SHAPE_SDF:
        return  # mesh vs mesh / SDF: two static bodies, nothing to resolve
    if colliders.shape[a] == SHAPE_COMPOUND:
        # 17.44: each child meets the triangles on its own; the child index
        # rides in feat's high bits (triangle index < 2^16 then)
        for k in range(colliders.kid_count(a)):
            _mesh_pair_kid(colliders, a, colliders.kid(a, k), colliders.kid_pose(a, k, pa), b, margin, k << 16, out, keep, move, pa.position)
        return
    _mesh_pair_kid(colliders, a, colliders.desc(a), pa, b, margin, 0, out, keep, move, pa.position)


def _mesh_pair_kid(
    colliders: ColliderSet, a: Int, da: ShapeDesc, pa: Pose3, b: Int,
    margin: Real, feat_hi: Int, mut out: ScratchList[RawContact], keep: Real = SPEC_BASE,
    move: Optional[StepMotion] = None, centre: Vec3 = Vec3(0, 0, 0, 0),
):
    """`try_mesh_pair` for one convex shape `da` at `pa` (a body's own shape,
    or one child of a compound body `a`) against static mesh `b`. `move` is
    `a`'s motion relative to `b` over the step, turning about `centre` (none:
    no sweep check)."""

    # the shapes keep their real size, `margin` is the distance up to which
    # they are in contact (`ColliderSet.shape_pair`)
    var wide = Vec3(margin, margin, margin, 0)

    var box = colliders.kid_box(da, pa, 0)
    var lo = box.min - wide
    var hi = box.max + wide
    var tris = List[Int]()
    colliders.mesh_candidates(b, AABB[3](lo, hi), tris)
    if len(tris) == 0:
        return

    # ROADMAP 17.52: an ellipsoid meets each triangle through its exact
    # support mapping (one point per triangle, like the sphere)
    var ka = da.kind
    if ka == SHAPE_ELLIPSOID:
        var se = colliders.support_ellipsoid_d(da, pa)
        for c in range(len(tris)):
            var t = tris[c]
            var tf = colliders.mesh_tri_faces(b, t)
            if len(tf) < 3:
                continue
            var tri = colliders.mesh_tri(b, t)
            var side = _facing(colliders, b, t, pa.position, tri, tf)
            var m = support_manifold(se, tri, margin)
            if not m.hit or _pushes_in(side, m.normal, tf):
                continue
            for k in range(m.count):
                m.depths[k] -= margin
            var act = _active_facing(colliders, b, t, side)
            if act != 7:
                _fix_inactive_edge_normal(m, colliders, b, t, tris, tri, Vec3(tf[0], tf[1], tf[2], 0), act)
            out.append(RawContact(a, b, feat_hi + t, m))
        return

    # ROADMAP 17.45: spheres and capsules meet triangles analytically (they
    # used to go through the hull path as a box, so a ball sat on a slope like a
    # cube instead of rolling down it).
    if ka == SHAPE_SPHERE or ka == SHAPE_CAPSULE:
        var r = da.half[0]
        var hl = da.half[1]
        var axis = pa.axes[1]
        var core: List[Vec3] = [pa.position]
        if ka == SHAPE_CAPSULE:
            core = [pa.position - axis * hl, pa.position + axis * hl]
        for c in range(len(tris)):
            var t = tris[c]
            var tf = colliders.mesh_tri_faces(b, t)
            if len(tf) < 3:
                continue
            var tri = colliders.mesh_tri(b, t)
            var side = _facing(colliders, b, t, pa.position, tri, tf)
            var fnrm = Vec3(tf[0], tf[1], tf[2], 0)
            var m: ContactManifold[3]
            if ka == SHAPE_SPHERE:
                m = sphere_triangle_manifold(pa.position, r, margin, tri.points[0], tri.points[1], tri.points[2], fnrm)
            else:
                m = capsule_triangle_manifold(
                    pa.position - axis * hl, pa.position + axis * hl, r, margin,
                    tri.points[0], tri.points[1], tri.points[2], fnrm,
                )
            if not m.hit or _pushes_in(side, m.normal, tf):
                continue
            # the plane at the closest point goes on past the triangle: a
            # ball at 50 m/s stopped dead beside a mesh it passed at 5 cm
            # (#294), so a far contact needs a path that touches
            var deepest = m.depths[0]
            for k in range(1, m.count):
                deepest = max(deepest, m.depths[k])
            if move and deepest < -keep and not _sweep_reaches(
                core, r, centre, move.value(), tri, keep * _TOUCH_SHARE
            ):
                continue
            var act = _active_facing(colliders, b, t, side)
            if act != 7:
                if ka == SHAPE_SPHERE:
                    _round_on_flat_seam(m, colliders, b, t, tris, tri, fnrm, act, pa.position, r)
                else:
                    _fix_inactive_edge_normal(m, colliders, b, t, tris, tri, fnrm, act)
            out.append(RawContact(a, b, feat_hi + t, m))
        return

    var thin_a = min(da.half[0], min(da.half[1], da.half[2]))
    var reduce = colliders.reduce_mesh
    var rts = List[Int]()
    var rms = List[ContactManifold[3]]()
    var rbeside = List[Bool]()
    var rcorner = List[Bool]()
    var poly_a = colliders.as_hull_d(da, pa)
    var faces_a = colliders.hull_faces_d(da, pa)
    # the shape's own middle: a hull's vertices need not surround its origin
    var mid = Vec3(0, 0, 0, 0)
    for k in range(len(poly_a.points)):
        mid = mid + poly_a.points[k]
    mid = mid / Real(max(len(poly_a.points), 1))
    for c in range(len(tris)):
        var t = tris[c]
        var tf = colliders.mesh_tri_faces(b, t)
        if len(tf) < 3:
            continue  # degenerate triangle: no normal, no contact
        var tri = colliders.mesh_tri(b, t)
        var side = _facing(colliders, b, t, mid, tri, tf)
        var m = hull_manifold(poly_a, tri, faces_a, tf, margin)
        if not m.hit or _pushes_in(side, m.normal, tf):
            continue
        # the gap as the narrowphase saw it: `_over_flat_seam` below may turn
        # the depth of a triangle still ahead into 0
        var deepest = m.depths[0]
        for k in range(1, m.count):
            deepest = max(deepest, m.depths[k])
        if move and deepest < -keep:
            # A speculative contact farther than the base margin is kept
            # only if this step's motion can reach the triangle. Its normal
            # is the separating axis, which for a body passing OVER a
            # feature can be a steep face's normal: a car at 52 m/s whose
            # chassis floor was 0.19 m above a 0.1 m crack met the crack's
            # wall face 0.3 m ahead and lost 45 m/s (`test_ccd_gate`,
            # ROADMAP 17.46) -- the plane of a face is not the face.
            if not _sweep_reaches(poly_a.points, 0, centre, move.value(), tri, keep * _TOUCH_SHARE):
                continue
        var act = _active_facing(colliders, b, t, side)
        var beside = False
        if act != 7:
            var face_n = Vec3(tf[0], tf[1], tf[2], 0)
            # The face takes the edge's place only where the body really lies
            # against it: along the face normal it may be no deeper than the
            # manifold says plus a fraction of its own thickness (a box on a
            # floor cut into triangles meets the next triangle edge-on, some
            # centimetres ahead: that one lies against it). A car chassis
            # 0.32 m above a 0.1 m crack met the top vertex of the crack's
            # steep wall with the correct -y normal; the wall's face normal
            # put in its place (with the -y depth) took 48 of 52 m/s in one
            # step (`test_ccd_gate`, ROADMAP 17.46).
            if (
                dot(m.normal, -face_n) < Real(0.9999)
                and not _on_active_edge(m, tri, face_n, act)
                and _face_axis_overlap(poly_a, tri, face_n) <= max(deepest, Real(0)) + keep + thin_a * 0.5
                and _surface_goes_on(colliders, b, t, tris, m)
            ):
                beside = _over_flat_seam(m, poly_a, faces_a, tri, tf, margin)
                if not m.hit:
                    continue
        rts.append(t)
        rbeside.append(beside)
        rcorner.append(m.count == 1 and _corner_at(tri, m.points[0]) >= 0)
        rms.append(m^)
    var kept = 0
    for k in range(len(rms)):
        var covered = False
        if rbeside[k]:
            # a triangle beside the body says nothing that one below it with
            # the same normal does not say better, and it may be made of
            # something else (17.100 item 7, `test_active_edges`)
            for j in range(len(rms)):
                if not rbeside[j] and dot(rms[j].normal, rms[k].normal) > 0.9995:
                    covered = True
        elif rcorner[k]:
            # Nor does one that meets the body with a corner from which an edge
            # of another triangle leads on towards the body: that one is
            # closer. A box sliding at 5 m/s along the outside of a platform's
            # edge lost 3 m/s to the corners ahead on that edge.
            for j in range(len(rms)):
                if j != k and _goes_on(colliders.mesh_tri(b, rts[j]), rms[k].points[0], -rms[k].normal):
                    covered = True
        if covered:
            continue
        if not reduce:
            out.append(RawContact(a, b, feat_hi + rts[k], rms[k]))
        elif kept < k:
            rts[kept] = rts[k]
            rms[kept] = rms[k].copy()
        kept += 1
    if reduce and kept > 0:
        rts.shrink(kept)
        rms.shrink(kept)
        _reduce_coplanar(colliders, a, b, feat_hi, rts, rms, out)


def _reduce_coplanar(
    colliders: ColliderSet, a: Int, b: Int, feat_hi: Int,
    ts: List[Int], ms: List[ContactManifold[3]],
    mut out: ScratchList[RawContact],
):
    """ROADMAP 17.19 contact reduction: the triangle manifolds of one convex
    shape against a mesh fall into groups of equal normal (dot > 0.9995) and
    equal triangle material; each group becomes one manifold of at most 4
    points -- the deepest corner, the farthest from it, the one spanning the
    largest triangle with those two, and the one spanning the largest area
    on the other side -- keyed by the group's lowest triangle index (stable
    while the body rests, so it keeps its warm start). A box on a flat
    0.25 m heightfield went from 32 manifolds to 1 (`test_mesh_reduce`).
    A crate in a valley still gets one manifold per slope."""
    var gn = List[Vec3]()
    var gmat = List[Int]()
    var gof = List[Int](length=len(ms), fill=-1)
    for k in range(len(ms)):
        var n = ms[k].normal
        var mat = colliders.material(b, ts[k])
        for g in range(len(gn)):
            if gmat[g] == mat and dot(gn[g], n) > 0.9995:
                gof[k] = g
                break
        if gof[k] < 0:
            gof[k] = len(gn)
            gn.append(n)
            gmat.append(mat)
    for g in range(len(gn)):
        var pts = List[Vec3]()
        var dep = List[Real]()
        var tmin = -1
        var first = -1
        var nsum = Vec3(0, 0, 0, 0)
        var fsum = Vec3(0, 0, 0, 0)
        for k in range(len(ms)):
            if gof[k] != g:
                continue
            if tmin < 0 or ts[k] < tmin:
                tmin = ts[k]
            if first < 0:
                first = k
            nsum = nsum + ms[k].normal * Real(ms[k].count)
            var tf = colliders.mesh_tri_faces(b, ts[k])
            var fk = Vec3(tf[0], tf[1], tf[2], 0)
            if dot(fk, ms[k].normal) > 0:
                fk = -fk  # met from behind (`_facing`)
            fsum = fsum - fk * Real(ms[k].count)
            for q in range(ms[k].count):
                pts.append(ms[k].points[q])
                dep.append(ms[k].depths[q])
        var m = ms[first].copy()
        # The group's normal. A face contact takes the triangles' own normal
        # (point-weighted mean of the members' faces) when it agrees with the
        # members' within the grouping tolerance: the members' come from the
        # body's face, which tilts with the body, and a box sliding over a
        # flat heightfield on a 0.01-degree tilt gained 2.6e-3 m/s in 90
        # steps. Otherwise (an edge or vertex contact) the point-weighted
        # mean of the members' normals.
        var nl = length(nsum)
        var fl = length(fsum)
        if nl > 0:
            var nn = nsum / nl
            if fl > 0 and dot(nn, fsum / fl) > 0.9995:
                nn = fsum / fl
            m.normal = nn
        if len(pts) > 4:
            # The deepest point of a flat patch is one of its corners. When it
            # lands flat all depths are the same up to rounding and the
            # largest may be a seam's point instead, and then a corner is
            # missing: of the points as deep as the deepest take the one
            # farthest from their middle.
            var n = gn[g]
            var sel = List[Int]()
            var deepest = dep[0]
            var mid = Vec3(0, 0, 0, 0)
            for q in range(len(pts)):
                deepest = max(deepest, dep[q])
                mid = mid + pts[q]
            mid = mid / Real(len(pts))
            var i0 = -1
            var far = Real(-1)
            for q in range(len(pts)):
                var dv = pts[q] - mid
                if dep[q] >= deepest - _SAME_DEPTH and dot(dv, dv) > far:
                    far = dot(dv, dv)
                    i0 = q
            sel.append(i0)
            var i1 = -1
            var best = Real(-1)
            for q in range(len(pts)):
                var dv = pts[q] - pts[i0]
                if dot(dv, dv) > best:
                    best = dot(dv, dv)
                    i1 = q
            sel.append(i1)
            var e = pts[i1] - pts[i0]
            var i2 = -1
            var a2 = Real(-1)
            for q in range(len(pts)):
                var ar = abs(dot(cross(e, pts[q] - pts[i0]), n))
                if ar > a2:
                    a2 = ar
                    i2 = q
            if a2 > 1e-12:  # not all on one line
                sel.append(i2)
                var side = dot(cross(e, pts[i2] - pts[i0]), n)
                var i3 = -1
                var a3 = Real(1e-12)
                for q in range(len(pts)):
                    var ar = -dot(cross(e, pts[q] - pts[i0]), n) * (Real(1) if side >= 0 else Real(-1))
                    if ar > a3:
                        a3 = ar
                        i3 = q
                if i3 >= 0:
                    sel.append(i3)
            m.count = len(sel)
            for q in range(len(sel)):
                m.points[q] = pts[sel[q]]
                m.depths[q] = dep[sel[q]]
        else:
            m.count = len(pts)
            for q in range(len(pts)):
                m.points[q] = pts[q]
                m.depths[q] = dep[q]
        out.append(RawContact(a, b, feat_hi + tmin, m))


def _sdf_samples(colliders: ColliderSet, d: ShapeDesc, pose: Pose3) -> Tuple[List[Vec3], Real]:
    """World sample points (and the radius around each) at which a convex
    collider meets an SDF (ROADMAP 17.52): a sphere's centre; five points
    along a capsule's segment; a box's 8 corners, 12 edge midpoints and 6
    face centres; a hull's vertices. Empty for static mesh kinds."""
    var k = d.kind
    var out = List[Vec3]()
    var h = d.half
    if k == SHAPE_SPHERE:
        out.append(pose.position)
        return (out^, h[0])
    if k == SHAPE_CAPSULE:
        for s in range(5):
            var t = Real(s) / 4 * 2 - 1
            out.append(pose.position + pose.axes[1] * (h[1] * t))
        return (out^, h[0])
    if k == SHAPE_BOX:
        for x in range(3):
            for y in range(3):
                for z in range(3):
                    if x == 1 and y == 1 and z == 1:
                        continue
                    var nz = Int(x != 1) + Int(y != 1) + Int(z != 1)
                    if nz < 1:
                        continue
                    var l = Vec3(Real(x - 1) * h[0], Real(y - 1) * h[1], Real(z - 1) * h[2], 0)
                    out.append(pose.position + pose.axes[0] * l[0] + pose.axes[1] * l[1] + pose.axes[2] * l[2])
        return (out^, Real(0))
    if k == SHAPE_HULL:
        ref hs = colliders.hulls[d.hid]
        for v in range(hs.nv()):
            var l = hs.vert(v)
            out.append(pose.position + pose.axes[0] * l[0] + pose.axes[1] * l[1] + pose.axes[2] * l[2])
        return (out^, Real(0))
    return (out^, Real(0))


def try_sdf_pair(
    colliders: ColliderSet, i: Int, j: Int, pose_i: Pose3, pose_j: Pose3,
    margin: Real, mut out: ScratchList[RawContact],
):
    """Convex collider vs static SDF (ROADMAP 17.52): every sample point of
    the convex side (`_sdf_samples`) closer to the grid's surface than its
    radius + `margin` is a candidate (depth = radius - distance, positive
    when penetrating); up to four are kept with the same spread rule as the
    hull path (`hull.spread4`), and the manifold normal is the depth-weighted
    mean of their grid gradients. So the patch follows the field: a box
    resting on a flat SDF gets four corner contacts whatever the grid's
    resolution. Two SDFs, or an SDF and a mesh, never pair (both static)."""
    var si = i if colliders.shape[i] == SHAPE_SDF else j
    var di = j if si == i else i
    var dk = colliders.shape[di]
    if _is_mesh(dk) or dk == SHAPE_SDF:
        return
    var dpose = pose_j.copy() if di == j else pose_i.copy()
    if dk == SHAPE_COMPOUND:
        for k in range(colliders.kid_count(di)):
            _sdf_pair_kid(colliders, i, j, si, colliders.kid(di, k), colliders.kid_pose(di, k, dpose), margin, 1 + k, out)
        return
    _sdf_pair_kid(colliders, i, j, si, colliders.desc(di), dpose, margin, 0, out)


def _sdf_pair_kid(
    colliders: ColliderSet, i: Int, j: Int, si: Int, dd: ShapeDesc, dpose: Pose3,
    margin: Real, feat: Int, mut out: ScratchList[RawContact],
):
    """`try_sdf_pair` for one convex shape `dd` at `dpose` (a body's own
    shape or a compound child) against SDF collider `si`."""
    ref g = colliders.sdfs[colliders.mesh_id[si]]
    var dk = dd.kind
    var smp = _sdf_samples(colliders, dd, dpose)
    var pts = smp[0].copy()
    if dk == SHAPE_ELLIPSOID:
        # one point: the ellipsoid's support against the field gradient,
        # refined once at the point it lands on (17.52)
        var se = colliders.support_ellipsoid_d(dd, dpose)
        var gc = g.gradient(dpose.position)
        var gl0 = sqrt(dot(gc, gc))
        var n0 = gc / gl0 if gl0 > 1e-12 else Vec3(0, 1, 0, 0)
        var q = se.support_point(-n0)
        var gq = g.gradient(q)
        var gl1 = sqrt(dot(gq, gq))
        if gl1 > 1e-12:
            q = se.support_point(-(gq / gl1))
        pts.append(q)
    var r = smp[1]
    var cand = List[Vec3]()
    var cdep = List[Real]()
    var nsum = Vec3(0, 0, 0, 0)
    for k in range(len(pts)):
        var p = pts[k]
        var d = g.distance(p)
        if d >= r + margin:
            continue
        var gr = g.gradient(p)
        var gl = sqrt(dot(gr, gr))
        if gl < 1e-12:
            continue
        var n = gr / gl  # out of the SDF, toward the convex body
        var depth = r - d
        cand.append(p - n * (r - depth * 0.5))  # midway between the two surfaces
        cdep.append(depth)
        nsum = nsum + n * max(depth + margin, Real(1e-6))
    if len(cand) == 0:
        return
    var nl = sqrt(dot(nsum, nsum))
    if nl < 1e-12:
        return
    var n_out = nsum / nl
    # manifold normal points from a to b: toward the SDF when a is the convex side
    var n_ab = n_out if si == i else -n_out
    var pick = spread4(cand, cdep, n_out)
    var m = ContactManifold[3].hit_along(n_ab)
    for k in range(len(pick)):
        m.add(cand[pick[k]], cdep[pick[k]])
    out.append(RawContact(i, j, feat, m))


def try_compound_pair(
    colliders: ColliderSet, i: Int, j: Int, pose_i: Pose3, pose_j: Pose3,
    margin: Real, mut out: ScratchList[RawContact],
):
    """A compound (ROADMAP 17.44) against a convex collider or another
    compound: every child pair whose child boxes (each grown by half the
    margin) overlap goes through `shape_pair`, the same dispatch a plain
    pair takes, with the same margin handling as `try_pair`. One manifold
    per touching child pair, feat = 1 + child_i * 1024 + child_j (a plain
    side counts as its own single child 0)."""
    var ni = colliders.kid_count(i)
    var nj = colliders.kid_count(j)
    for a in range(ni):
        var da = colliders.kid(i, a)
        var pa = colliders.kid_pose(i, a, pose_i)
        var ba = colliders.kid_box(da, pa, margin * 0.5)
        for b in range(nj):
            var db = colliders.kid(j, b)
            var pb = colliders.kid_pose(j, b, pose_j)
            if not ba.overlaps(colliders.kid_box(db, pb, margin * 0.5)):
                continue
            var m = colliders.shape_pair(da, pa, db, pb, margin)
            if not m.hit:
                continue
            if margin > 0:
                for k in range(m.count):
                    m.depths[k] -= margin
            out.append(RawContact(i, j, 1 + a * 1024 + b, m))


def try_pair(
    colliders: ColliderSet, i: Int, j: Int,
    pose_i: Pose3, pose_j: Pose3, vel_i: Vec3, vel_j: Vec3, spec_dt: Real,
    mut out: ScratchList[RawContact], mut sensors: ScratchList[RawContact],
    margin_base: Real = SPEC_BASE, omega_i: Vec3 = Vec3(0, 0, 0, 0), omega_j: Vec3 = Vec3(0, 0, 0, 0),
):
    """The per-pair body of the candidate enumeration: filtering, mesh vs
    non-mesh dispatch, sensor short-circuit, speculative manifold. Extracted
    so both the brute loop and the broadphase enumeration in physics feed the
    IDENTICAL logic (parity).

    The MESH check runs first, before the sensor short-circuit (17.0f / F4a):
    a sensor overlapping a static mesh/heightfield goes through the same
    triangle-candidate path (`try_mesh_pair`) as a solid body, just with zero
    margin and its raw contacts routed to `sensors` instead of `out` (no
    impulse, matching `set_sensor`'s contract) -- rather than reaching
    `pair_manifold` directly and falling into its capsule-capsule catch-all,
    which used to report overlap against the mesh's conservative bounding
    capsule instead of its real triangles."""
    if not colliders.should_collide(i, j):
        return
    var margin = speculative_margin(vel_i, vel_j, spec_dt, margin_base)
    # the rotational share of infl (the |w| r already folded into vel_* by
    # the light cone, 17.100); box pairs decide on the rest
    var spin_i = reach_spin(omega_i, colliders.half[i])
    var spin_j = reach_spin(omega_j, colliders.half[j])
    var spin_infl = Real(0)
    if spec_dt > 0:
        spin_infl = (spin_i + spin_j) * spec_dt * 0.5
    var is_sensor_pair = colliders.is_sensor(i) or colliders.is_sensor(j)

    if colliders.shape[i] == SHAPE_SDF or colliders.shape[j] == SHAPE_SDF:
        if is_sensor_pair:
            try_sdf_pair(colliders, i, j, pose_i, pose_j, 0, sensors)
        else:
            # linear margin only: with the light cone's |w| r the samples a
            # tumbling cube sends past the slab's kink sank it 0.017 m
            # deeper (`test_ccd_shapes` SDF slab, -0.199 -> -0.181); the
            # pair itself still comes from the light-cone fat AABB (17.100)
            try_sdf_pair(colliders, i, j, pose_i, pose_j, margin - 2 * spin_infl, out)
        return

    if _is_mesh(colliders.shape[i]) or _is_mesh(colliders.shape[j]):
        if is_sensor_pair:
            # No speculative margin, same reasoning as the non-mesh sensor
            # branch below: a trigger fires on actual overlap, not early.
            try_mesh_pair(colliders, i, j, pose_i, pose_j, 0, sensors)
        else:
            var lin = _linear_part(vel_i, spin_i) - _linear_part(vel_j, spin_j)
            var mesh_is_i = _is_mesh(colliders.shape[i])
            var move = StepMotion((-lin if mesh_is_i else lin) * spec_dt, (omega_j if mesh_is_i else omega_i) * spec_dt)
            var mesh_turns = (spin_i if mesh_is_i else spin_j) > 0  # then every triangle counts as reached
            try_mesh_pair(
                colliders, i, j, pose_i, pose_j, margin, out, margin_base,
                Optional[StepMotion](None) if mesh_turns else Optional(move),
            )
        return

    if colliders.shape[i] == SHAPE_COMPOUND or colliders.shape[j] == SHAPE_COMPOUND:
        if is_sensor_pair:
            try_compound_pair(colliders, i, j, pose_i, pose_j, 0, sensors)
        else:
            try_compound_pair(colliders, i, j, pose_i, pose_j, margin, out)
        return

    if is_sensor_pair:
        # No speculative margin: a trigger should fire when the shapes
        # actually overlap, not a margin early, and there is no impulse for
        # the margin to smooth out anyway.
        var sm = colliders.pair_manifold(i, j, pose_i, pose_j, 0)
        if sm.hit:
            sensors.append(RawContact(i, j, 0, sm))
        return

    var m = colliders.pair_manifold(i, j, pose_i, pose_j, margin)
    if m.hit and margin > 0:
        for k in range(m.count):
            m.depths[k] -= margin
    if m.hit and margin > margin_base:
        # A gap wider than the base margin is a contact of the motion alone:
        # keep it only if this step's motion can close it (`_pair_reaches`).
        var deepest = m.depths[0]
        for k in range(1, m.count):
            deepest = max(deepest, m.depths[k])
        if deepest < -margin_base and not _pair_reaches(
            colliders, i, j, pose_i, pose_j,
            StepMotion(_linear_part(vel_i, spin_i) * spec_dt, omega_i * spec_dt),
            StepMotion(_linear_part(vel_j, spin_j) * spec_dt, omega_j * spec_dt), margin_base * _TOUCH_SHARE,
        ):
            return
    if m.hit:
        out.append(RawContact(i, j, 0, m))
