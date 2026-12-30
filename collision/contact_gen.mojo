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

from diag.local_list import LocalList
from diag.arena import ScratchList
from std.math import sqrt
from geometry.vec import Real, Vec3, dot, length, cross
from geometry.gjk import ConvexPoly
from geometry.gjk_distance import convex_distance, support_distance
from geometry.aabb import AABB
from geometry.sdf_grid import SdfGrid
from .collider_set import ColliderSet, Pose3, SPEC_BASE, support_manifold, ShapeDesc, ShapeKind
from .broadphase import BroadPhase, BoxProxy, Pair
from .key_sort import sort_keys
from .manifold import Approach, ContactManifold, StepMotion, _seg_seg_closest, spread4
from .trimesh import closest_point_on_triangle, Triangles
from .hull import hull_patch, HullCorners, HullTouch, hull_touch, _face_patch, _support
from .world_query import desc_distance


@always_inline
def _is_mesh(k: ShapeKind) -> Bool:
    """Static triangle geometry (the `try_mesh_pair` kinds)."""
    return k == ShapeKind.trimesh or k == ShapeKind.heightfield


@fieldwise_init
struct RawContact(Copyable, ImplicitlyCopyable, Movable):
    """One manifold from the narrowphase: pair `(a, b)`, sub-feature `feat`
    (0 for shape-vs-shape, a triangle index for mesh contact), and the
    manifold itself -- geometry only, no accumulators, no anchors."""

    var a: Int
    var b: Int
    var feat: Int
    var m: ContactManifold[3]


struct PairWork[dim: Int](Movable):
    """The lists of a candidate search, kept by the caller so that a steady scene allocates nothing (#308): fill
    `boxes`, `statics` and `skip` (one entry per proxy), read `pairs`."""

    var boxes: List[AABB[Self.dim]]
    var statics: List[Bool]
    var skip: List[Bool]
    var pairs: List[Pair]
    var _items: List[BoxProxy[Self.dim]]
    var _raw: List[Pair]
    var _keys: List[Int]
    var _tmp: List[Int]

    def __init__(out self):
        self.boxes = List[AABB[Self.dim]]()
        self.statics = List[Bool]()
        self.skip = List[Bool]()
        self.pairs = List[Pair]()
        self._items = List[BoxProxy[Self.dim]]()
        self._raw = List[Pair]()
        self._keys = List[Int]()
        self._tmp = List[Int]()

    def clear(mut self):
        self.boxes.clear()
        self.statics.clear()
        self.skip.clear()
        self.pairs.clear()

    def proxies(mut self) -> ref[self._items] List[BoxProxy[Self.dim]]:
        """The boxes not skipped, each with its index as the proxy id."""
        self._items.clear()
        for i in range(len(self.boxes)):
            if not self.skip[i]:
                self._items.append(BoxProxy[Self.dim](i, self.boxes[i]))
        return self._items


def collect_bp_pairs[BP: BroadPhase](mut bp: BP, mut w: PairWork[BP.dim]) raises:
    """Rebuild `bp` from `w.boxes` (proxy == index into `boxes`, i.e. the body
    index), read its candidate pairs, and reduce them to the canonical order
    the nested double loop below would visit, in `w.pairs`: each pair canonicalised to
    `a < b` (a `BroadPhase` backend is free to emit either order -- see
    `bp_sap.mojo`'s docstring), static-static pairs dropped, sorted ascending
    by `(a, b)`. This is the ONLY thing that makes swapping in any backend
    bit-identical to the brute reference: the Gauss-Seidel solve is order-
    dependent, so the pair sequence has to match exactly, not just the set.

    `w.skip[i]` leaves box i out of the broadphase entirely: a
    removed body's slot keeps its last pose, and 10000 removed boxes still
    stacked where they were cost 12.5 ms a step in the tree and its
    candidate pairs (ROADMAP 17.79)."""
    bp.rebuild(w.proxies())
    w._raw.clear()
    bp.pairs(w._raw)
    w._keys.clear()
    for c in range(len(w._raw)):
        var lo = min(w._raw[c].a, w._raw[c].b)
        var hi = max(w._raw[c].a, w._raw[c].b)
        if w.statics[lo] and w.statics[hi]:
            continue
        w._keys.append((lo << 32) | hi)
    while len(w._tmp) < len(w._keys):
        w._tmp.append(0)
    sort_keys(w._keys, Span(w._tmp).unsafe_origin_cast[MutUnsafeUntrackedOrigin]())
    w.pairs.clear()
    for c in range(len(w._keys)):
        w.pairs.append(Pair(w._keys[c] >> 32, w._keys[c] & 0xFFFFFFFF))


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


def pose_after(m: StepMotion, p: Pose3, t: Real) -> Pose3:
    """The pose `p` of the body that moves by `m` after the fraction `t` of
    the step."""
    var out = p.copy()
    out.position = m.after(p.position, t)
    if dot(m.rot, m.rot) > 0:
        for k in range(3):
            out.axes[k] = m.turned(p.axes[k], t)
    return out^


comptime TOUCH_SHARE: Real = 0.1  # paths that come this close (of the base margin, 2 mm by default) count as touching


def _sweep_reaches(a: Span[Vec3, _], ra: Real, move: Approach, tri: ConvexPoly[3], gap: Real) -> Bool:
    """Whether the hull of points `a` grown by `ra` (a sphere: its centre; a
    capsule: its two ends), which moves by `move` relative to `tri`, comes
    within `gap` of it during the step (Mirtich's conservative advancement:
    each advance is the distance over the largest closing speed along the
    closest-point normal, so it never passes the first touch). True when
    unsure (iteration cap)."""
    var pts = LocalList[Vec3, 32]()
    for p in a:
        pts.append(p)
    ref m = move.own
    var by = move.other.disp  # `tri` moves by this and does not turn
    var r2 = Real(0)
    for k in range(len(pts)):
        var d = pts[k] - m.at
        r2 = max(r2, dot(d, d))
    var r = sqrt(r2) + ra
    var t = Real(0)
    for _ in range(24):
        var cd = convex_distance(pts.items(), ra, tri.points.items(), 0)
        if cd.overlap or cd.dist <= gap:
            return True
        var close = m.closing(cd.normal, r) - dot(by, cd.normal)
        if close <= 0:
            return False
        t += (cd.dist - gap * 0.5) / close
        if t >= 1:
            return False
        for k in range(len(pts)):
            pts[k] = move.after(a[k], t)
    return True


def _ellipsoid_reaches(colliders: ColliderSet, d: ShapeDesc, pose: Pose3, move: Approach, tri: ConvexPoly[3], gap: Real) -> Bool:
    """`_sweep_reaches` for an ellipsoid, which has no points to move."""
    ref m = move.own
    var by = move.other.disp
    var r = length(pose.position - m.at) + length(d.half)
    var t = Real(0)
    var p = pose.copy()
    for _ in range(24):
        var cd = support_distance(colliders.support_ellipsoid_d(d, p), 0, tri, 0)
        if cd.overlap or cd.dist <= gap:
            return True
        var close = m.closing(cd.normal, r) - dot(by, cd.normal)
        if close <= 0:
            return False
        t += (cd.dist - gap * 0.5) / close
        if t >= 1:
            return False
        p = pose_after(m, pose, t)
        p.position -= by * t
    return True


def _field_reaches(g: SdfGrid, p: Vec3, r: Real, move: Approach, gap: Real) -> Bool:
    """Whether the point `p`, which moves by `move`, comes within `r + gap`
    of the surface of `g` during the step. A field may bend any way, so the
    point advances by its distance over its whole speed. True when unsure
    (iteration cap)."""
    ref m = move.own
    var by = move.other.disp
    var speed = length(m.disp - by) + length(m.rot) * length(p - m.at)
    var t = Real(0)
    for _ in range(256):
        var d = g.distance(m.after(p, t) - by * t) - r
        if d <= gap:
            return True
        if speed <= 0:
            return False
        t += (d - gap * 0.5) / speed
        if t >= 1:
            return False
    return True


def _pair_reaches(
    colliders: ColliderSet, di: ShapeDesc, dj: ShapeDesc, pose_i: Pose3, pose_j: Pose3,
    mi: StepMotion, mj: StepMotion, gap: Real,
) -> Bool:
    """`_sweep_reaches` for two convex shapes that both move: colliders' own
    shapes or children of compounds. A manifold's
    normal is a face axis and its plane goes on past the face: two bodies
    10 m apart whose paths miss each other were given contact points 10 m off
    a 0.1 m body, and the lever arms drove a 100-body pile-up from 600 m/s to
    9e10 m/s (ROADMAP 17.46)."""
    # from the centre the body turns about
    return shapes_reach(
        colliders, di, dj, length(pose_i.position - mi.at) + length(di.half),
        length(pose_j.position - mj.at) + length(dj.half), pose_i, pose_j, mi, mj, gap,
    )


def shapes_reach(
    colliders: ColliderSet, di: ShapeDesc, dj: ShapeDesc, ri: Real, rj: Real, pose_i: Pose3, pose_j: Pose3,
    mi: StepMotion, mj: StepMotion, gap: Real,
) -> Bool:
    """`_pair_reaches` for two shapes no point of which is further than `ri`
    and `rj` from the centre its body turns about. `colliders` holds the
    vertices of hulls; boxes, spheres and capsules read nothing from it."""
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
        p = pose_after(mi, pose_i, t)
        q = pose_after(mj, pose_j, t)
    return True


def _extent(colliders: ColliderSet, d: ShapeDesc, pose: Pose3, n: Vec3) -> Real:
    """How far convex shape `d` at `pose` goes along `n` (unit), as a world
    coordinate."""
    var at = dot(pose.position, n)
    if d.kind == ShapeKind.sphere:
        return at + d.half[0]
    if d.kind == ShapeKind.capsule:
        return at + d.half[0] + abs(dot(pose.axes[1], n)) * d.half[1]
    if d.kind == ShapeKind.ellipsoid:
        return at + colliders.support_ellipsoid_d(d, pose).extent(n)
    if d.kind == ShapeKind.box:
        return at + abs(dot(pose.axes[0], n)) * d.half[0] + abs(dot(pose.axes[1], n)) * d.half[1] + abs(dot(pose.axes[2], n)) * d.half[2]
    return dot(colliders.hull_world_d(d, pose).support(n), n)


def _flush(
    colliders: ColliderSet, d: ShapeDesc, pose: Pose3, out_d: Vec3, e: ShapeDesc, pose_e: Pose3, out_e: Vec3, tol: Real
) -> Bool:
    """Whether child `d`, touched on the side `out_d` faces, and its sibling
    `e`, met on the side `out_e` faces, share a flat surface there: a face
    of `d` (or the plane of its contact) that looks both ways and that `e`
    reaches to within `tol`. The contact normals alone do not tell: over the
    rim of a floor tile the normal leans, and the tile is still floor."""

    def level(n: Vec3) {imm} -> Bool:
        return dot(n, out_d) > 1e-3 and dot(n, out_e) > 1e-3 and abs(
            _extent(colliders, d, pose, n) - _extent(colliders, e, pose_e, n)
        ) <= tol

    if level(out_d):
        return True
    if d.kind == ShapeKind.box:
        for a in range(3):
            var n = pose.axes[a]
            if level(n if dot(n, out_d) > 0 else -n):
                return True
    elif d.kind == ShapeKind.hull:
        var f = colliders.hull_faces_d(d, pose)
        for k in range(len(f) // 3):
            if level(Vec3(f[3 * k], f[3 * k + 1], f[3 * k + 2], 0)):
                return True
    return False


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


def _deepest(m: ContactManifold[3]) -> Int:
    var out = 0
    for k in range(1, m.count):
        if m.depths[k] > m.depths[out]:
            out = k
    return out


def _surface_goes_on(colliders: ColliderSet, b: Int, t: Int, tris: Triangles, at_t: Vec3, normal: Vec3) -> Bool:
    """Whether, at the point `at_t` where a body meets triangle `t` of mesh `b`
    along `normal`, the mesh goes on past the triangle towards the body: another
    of the triangles `tris` has that point and comes closer to the body from
    there, by more than half a degree.

    An edge's active bit speaks for the triangles that own the edge. Where two
    cuts meet on the mesh's border, the triangle between them has no active
    edge, and still the surface ends at its corner: a ball at 20 m/s that
    passed the corner at 9 mm was given that triangle's plane, 8 cm past its
    end, and lost its whole downward speed (`test_ccd6`, ROADMAP 17.46)."""
    # an ellipsoid's contact point lies halfway to the triangle
    var own = colliders.mesh_tri(b, t)
    var p = closest_point_on_triangle(at_t, own.points[0], own.points[1], own.points[2])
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
        var way = closest_point_on_triangle(p - normal * size, v0, v1, v2) - at
        var l = length(way)
        if l > size * Real(1e-5) and -dot(way, normal) > l * Real(0.0087):
            return True
    return False


def _fix_inactive_edge_normal(
    mut m: ContactManifold[3], colliders: ColliderSet, b: Int, t: Int, tris: Triangles,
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
    hulls: `_flat_contact`, from `_mesh_pair_kid`."""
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
    if not _surface_goes_on(colliders, b, t, tris, m.points[_deepest(m)], m.normal):
        return
    m.normal = want
    var proj = max(c, Real(0))
    for k in range(m.count):
        m.depths[k] = m.depths[k] * proj


def _on_active_edge(p: Vec3, normal: Vec3, tri: ConvexPoly[3], face_n: Vec3, act: UInt8) -> Bool:
    """Whether `tri`, which a box or hull meets at `p` along `normal`, meets it
    with an ACTIVE edge of its own (bits: edges 01, 12, 20): the point lies on
    that edge and the normal leans over the edge's outer side, and not (within a
    tenth) over a cut that ends at the same point, for there the triangle across
    the cut is the one closer to the body.

    Both are needed. The point alone does not tell: a box at 8 m/s with its
    front parallel to the next floor triangle, 0.4 m ahead, is equally close to
    that cut all along; it had its point 1.75 m to the side, on the floor's
    border, kept the cut's edge normal and was thrown up at 0.85 m/s
    (`test_active_edges`, ROADMAP 17.46). Nor does the normal: a tilted box
    leans over a border it does not reach."""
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
        var lean = -dot(normal, out) / l
        if dot(tri.points[(k + 2) % 3] - v, out) > 0:
            lean = -lean  # wound the other way round `face_n`
        if (act >> UInt8(k)) & 1 == 1:
            over_edge = max(over_edge, lean)
        else:
            over_cut = max(over_cut, lean)
    return over_edge > 0 and over_cut <= over_edge * Real(0.1)


def _flat_contact(
    colliders: ColliderSet, b: Int, tris: Triangles, tri: ConvexPoly[3], tf: Span[Real, _],
    body: ConvexPoly[3], faces: Span[Real, _], mid: Vec3, margin: Real, move: Approach, seams: UInt8,
) -> ContactManifold[3]:
    """What triangle `tri`, a piece of a flat surface that goes on across its
    `seams`, has of the contact between that surface and a `body`: the body's
    corners over it (`_face_patch`), along its face. There is no way out across
    a seam, whatever the narrowphase says of the triangle alone. (It gives one
    that ends 0.1 mm beside a box, 2 cm below it, a normal 0.3 degrees off, and
    one into which the corner of a thin plate has sunk 9 mm a normal that pushes
    the plate down.)

    A corner behind the triangle counts if the body was pressed through the
    surface and not if it reaches round an end of it (`_pressed_in`). Whether the
    body touches this triangle does not matter then: a plate that had come down
    on a 10 cm grid with a corner 5 mm deep had no contact there once the corner
    had passed under the next triangle, and turned 17 cm into the floor
    (`test_hull_irregular`)."""
    var n = Vec3(-tf[0], -tf[1], -tf[2], 0)
    var patch = _face_patch(body, tri, faces, tf, n, margin, move, seams)
    var kept = 0
    for k in range(len(patch.points)):
        var d = patch.depths[k]
        if d > Real(1e-4) and not _pressed_in(colliders, b, tris, tri, n, mid, patch.points[k] + n * d, d):
            continue
        patch.points[kept] = patch.points[k]
        patch.depths[kept] = d
        kept += 1
    patch.points.shrink(kept)
    patch.depths.shrink(kept)
    return patch.contact(n, move)


def _pressed_in(
    colliders: ColliderSet, b: Int, tris: Triangles, tri: ConvexPoly[3], n: Vec3, mid: Vec3, q: Vec3, depth: Real,
) -> Bool:
    """Whether the straight way from a body's middle `mid` to its corner `q`,
    `depth` behind the plane of `tri` (`n` points there), goes through one of the
    triangles `tris` of mesh `b`. It lies inside the body, which is convex."""
    if colliders.shape[b] == ShapeKind.heightfield:
        return True  # solid below
    var h = dot(tri.points[0] - mid, n)
    if h <= 0:
        return False
    var x = q + (mid - q) * (depth / (h + depth))
    if _on_triangle(x, tri):
        return True
    for t in tris.items():
        if _on_triangle(x, colliders.mesh_tri(b, t)):
            return True
    return False


def _on_triangle(p: Vec3, tri: ConvexPoly[3]) -> Bool:
    var a = tri.points[0]
    var b = tri.points[1]
    var c = tri.points[2]
    var far = max(abs(a), max(abs(b), abs(c))).reduce_max()
    var tol = max(length(b - a), max(length(c - b), length(a - c))) * Real(1e-4) + far * Real(3e-7)
    return length(closest_point_on_triangle(p, a, b, c) - p) <= tol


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
    var ss = LocalList[Vec3, 3]()
    var qs = LocalList[Vec3, 3]()
    var ds = LocalList[Real, 3]()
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
    mut m: ContactManifold[3], colliders: ColliderSet, b: Int, t: Int, tris: Triangles,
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
    if not _surface_goes_on(colliders, b, t, tris, m.points[_deepest(m)], m.normal):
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
    if colliders.shape[b] != ShapeKind.trimesh:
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
    colliders: ColliderSet, b: Int, t: Int, c: Vec3, mut tri: ConvexPoly[3], mut tf: LocalList[Real, 3]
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


def _as_facing(edges: UInt8, side: _MeshSide) -> UInt8:
    """Edge bits of a triangle as `_facing` left it."""
    if side == _MeshSide.back:
        # edges (01, 12, 20) of (v0, v2, v1) are the old (20, 12, 01)
        return (edges & 2) | ((edges & 1) << 2) | ((edges & 4) >> 2)
    return edges


def _active_facing(colliders: ColliderSet, b: Int, t: Int, side: _MeshSide) -> UInt8:
    """Active-edge bits of triangle `t` as `_facing` left it. Asked for only
    after a hit: a heightfield computes them from its grid."""
    return _as_facing(colliders.mesh_active(b, t), side)


def _pushes_in(side: _MeshSide, normal: Vec3, tf: LocalList[Real, 3]) -> Bool:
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
    keep: Real = SPEC_BASE, move: Approach = Approach(), sweep: Bool = False,
):
    """Contact against static level geometry. `move` is how i moves relative
    to j in the step; with `sweep`, a triangle farther than `keep` that it does
    not reach has no contact.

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
    var toward = move.reversed() if a == j else move
    if _is_mesh(colliders.shape[a]) or colliders.shape[a] == ShapeKind.sdf:
        return  # mesh vs mesh / SDF: two static bodies, nothing to resolve
    if colliders.shape[a] == ShapeKind.compound:
        # 17.44: each child meets the triangles on its own; the child index
        # rides in feat's high bits (triangle index < 2^16 then)
        for k in range(colliders.kid_count(a)):
            _mesh_pair_kid(colliders, a, colliders.kid(a, k), colliders.kid_pose(a, k, pa), b, margin, k << 16, out, keep, toward, sweep)
        return
    _mesh_pair_kid(colliders, a, colliders.desc(a), pa, b, margin, 0, out, keep, toward, sweep)


def _mesh_pair_kid(
    colliders: ColliderSet, a: Int, da: ShapeDesc, pa: Pose3, b: Int,
    margin: Real, feat_hi: Int, mut out: ScratchList[RawContact], keep: Real = SPEC_BASE,
    move: Approach = Approach(), sweep: Bool = False,
):
    """`try_mesh_pair` for one convex shape `da` at `pa` (a body's own shape,
    or one child of a compound body `a`) against static mesh `b`; `move` is
    how `a` moves relative to `b`."""

    # the shapes keep their real size, `margin` is the distance up to which
    # they are in contact (`ColliderSet.shape_pair`)
    var wide = Vec3(margin, margin, margin, 0)

    var box = colliders.kid_box(da, pa, 0)
    var lo = box.min - wide
    var hi = box.max + wide
    var tris = Triangles()
    colliders.mesh_candidates(b, AABB[3](lo, hi), tris)
    if len(tris) == 0:
        return

    # ROADMAP 17.52: an ellipsoid meets each triangle through its exact
    # support mapping (one point per triangle, like the sphere)
    var ka = da.kind
    if ka == ShapeKind.ellipsoid:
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
            if sweep and m.depths[_deepest(m)] < -keep and not _ellipsoid_reaches(colliders, da, pa, move, tri, keep * TOUCH_SHARE):
                continue
            var act = _active_facing(colliders, b, t, side)
            if act != 7:
                _fix_inactive_edge_normal(m, colliders, b, t, tris, tri, Vec3(tf[0], tf[1], tf[2], 0), act)
            out.append(RawContact(a, b, feat_hi + t, m))
        return

    # ROADMAP 17.45: spheres and capsules meet triangles analytically (they
    # used to go through the hull path as a box, so a ball sat on a slope like a
    # cube instead of rolling down it).
    if ka == ShapeKind.sphere or ka == ShapeKind.capsule:
        var r = da.half[0]
        var hl = da.half[1]
        var axis = pa.axes[1]
        var core = LocalList[Vec3, 2]()
        if ka == ShapeKind.capsule:
            core.append(pa.position - axis * hl)
            core.append(pa.position + axis * hl)
        else:
            core.append(pa.position)
        for c in range(len(tris)):
            var t = tris[c]
            var tf = colliders.mesh_tri_faces(b, t)
            if len(tf) < 3:
                continue
            var tri = colliders.mesh_tri(b, t)
            var side = _facing(colliders, b, t, pa.position, tri, tf)
            var fnrm = Vec3(tf[0], tf[1], tf[2], 0)
            var m: ContactManifold[3]
            if ka == ShapeKind.sphere:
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
            if sweep and deepest < -keep and not _sweep_reaches(core.items(), r, move, tri, keep * TOUCH_SHARE):
                continue
            var act = _active_facing(colliders, b, t, side)
            if act != 7:
                if ka == ShapeKind.sphere:
                    _round_on_flat_seam(m, colliders, b, t, tris, tri, fnrm, act, pa.position, r)
                else:
                    _fix_inactive_edge_normal(m, colliders, b, t, tris, tri, fnrm, act)
            out.append(RawContact(a, b, feat_hi + t, m))
        return

    var reduce = colliders.reduce_mesh
    var rts = LocalList[Int, 16]()
    var rms = LocalList[ContactManifold[3], 16]()
    var rahead = LocalList[Bool, 16]()
    var rcorner = LocalList[Bool, 16]()
    var poly_a = colliders.as_hull_d(da, pa)
    var faces_a = colliders.hull_faces_d(da, pa)
    # the shape's own middle: a hull's vertices need not surround its origin
    var mid = Vec3(0, 0, 0, 0)
    for k in range(len(poly_a.points)):
        mid = mid + poly_a.points[k]
    mid = mid / Real(max(len(poly_a.points), 1))
    var corners_a = HullCorners(poly_a^)
    corners_a.drop_twins()
    ref body = corners_a.poly
    for c in range(len(tris)):
        var t = tris[c]
        var tf = colliders.mesh_tri_faces(b, t)
        if len(tf) < 3:
            continue  # degenerate triangle: no normal, no contact
        var corners_t = HullCorners(colliders.mesh_tri(b, t))
        ref tri = corners_t.poly
        var side = _facing(colliders, b, t, mid, tri, tf)
        var seams = _as_facing(colliders.mesh_flat(b, t), side)
        var face_n = Vec3(tf[0], tf[1], tf[2], 0)
        # within a flat surface there is only the way out along the face
        var within = seams == 7
        var m = ContactManifold[3].miss()
        var touch = Optional[HullTouch]()
        if not within:
            touch = hull_touch(corners_a, corners_t, faces_a.items(), tf.items(), margin)
            within = Bool(touch) and touch.value().across(tri, seams)
            if touch and not within:
                m = hull_patch(body, tri, faces_a.items(), tf.items(), touch.value(), margin, move, seams)
            if not m.hit and not within:
                within = seams != 0 and _face_axis_overlap(body, tri, face_n) > margin
        if within:
            if side == _MeshSide.edge:
                continue
            m = _flat_contact(colliders, b, tris, tri, tf.items(), body, faces_a.items(), mid, margin, move, seams)
        if not m.hit or _pushes_in(side, m.normal, tf):
            continue
        # the gap as the narrowphase saw it: `_flat_contact` below may turn
        # the depth of a triangle still ahead into 0
        var deepest = m.depths[0]
        for k in range(1, m.count):
            deepest = max(deepest, m.depths[k])
        # A speculative contact farther than the base margin is kept
        # only if this step's motion can reach the triangle. Its normal
        # is the separating axis, which for a body passing OVER a
        # feature can be a steep face's normal: a car at 52 m/s whose
        # chassis floor was 0.19 m above a 0.1 m crack met the crack's
        # wall face 0.3 m ahead and lost 45 m/s (`test_ccd_gate`,
        # ROADMAP 17.46) -- the plane of a face is not the face.
        # Or if it goes on with the surface of one that is reached (below).
        var ahead = sweep and deepest < -keep and not _sweep_reaches(body.points.items(), 0, move, tri, keep * TOUCH_SHARE)
        if ahead and -dot(m.normal, face_n) < Real(0.9999):
            continue
        var corner = False
        if not within:
            var act = _active_facing(colliders, b, t, side)
            var upright = -dot(m.normal, face_n)
            # Whether the surface goes on past the edge is asked where the
            # triangle comes closest to the body along the contact's normal,
            # and not at the contact's own points: those may lie 0.1 mm inside
            # the triangle, on none of its edges. On ground that bends by 1
            # degree in 25 cm the next triangle then stayed a wall for a plank
            # that slid up to it, and took 20 to 118 % of its energy in a step
            # (`test_active_edges`).
            if (
                act != 7 and upright < Real(0.9999)
                and not _on_active_edge(touch.value().point, m.normal, tri, face_n, act)
                and _surface_goes_on(colliders, b, t, tris, _support(tri, -m.normal), m.normal)
            ):
                # The contact with the triangle's face takes its place, found
                # afresh, so that every point lies below the body and is as far
                # from it as its depth says. A body beside the triangle has
                # none: what is below it is the triangle across the cut.
                m = _flat_contact(colliders, b, tris, tri, tf.items(), body, faces_a.items(), mid, margin, move, seams)
                if not m.hit:
                    continue
            corner = m.count == 1 and -dot(m.normal, face_n) < Real(0.9999) and _corner_at(tri, m.points[0]) >= 0
        rts.append(t)
        rahead.append(ahead)
        rcorner.append(corner)
        rms.append(m^)
    var kept = 0
    for k in range(len(rms)):
        var covered = False
        if rahead[k]:
            # One corner lands and turns the body, and another comes down where
            # its own way would not have taken it: 3 cm deep in a floor of 10 cm
            # squares, which had no contact there. A floor in one piece has.
            covered = True
            for j in range(len(rms)):
                if (
                    not rahead[j] and dot(rms[j].normal, rms[k].normal) > 0.9995
                    and abs(dot(rms[j].points[0] - rms[k].points[0], rms[k].normal)) <= keep * TOUCH_SHARE
                ):
                    covered = False
                    break
        elif rcorner[k]:
            # A triangle says nothing that meets the body with a corner from
            # which an edge of another one leads on towards the body: that one
            # is closer, or the next one after it. A box sliding at 5 m/s along
            # the outside of a platform's edge lost 3 m/s to the corners ahead
            # on that edge.
            for t in tris.items():
                if t != rts[k] and _goes_on(colliders.mesh_tri(b, t), rms[k].points[0], -rms[k].normal):
                    covered = True
                    break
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
        _reduce_coplanar(colliders, a, b, feat_hi, rts.items(), rms.items(), out, move)


def _reduce_coplanar(
    colliders: ColliderSet, a: Int, b: Int, feat_hi: Int,
    ts: Span[Int, _], ms: Span[ContactManifold[3], _],
    mut out: ScratchList[RawContact], move: Approach,
):
    """ROADMAP 17.19 contact reduction: the triangle manifolds of one convex
    shape against a mesh fall into groups of equal normal (dot > 0.9995) and
    equal triangle material; each group becomes one manifold of at most 4
    points (`spread4`), keyed by the group's lowest triangle index (stable
    while the body rests, so it keeps its warm start). A box on a flat
    heightfield has 1 instead of one per corner (`test_mesh_reduce`), a
    crate in a valley one per slope."""
    var gn = LocalList[Vec3, 16]()
    var gmat = LocalList[Int, 16]()
    var gof = LocalList[Int, 16]()  # the group of each
    for k in range(len(ms)):
        var n = ms[k].normal
        var mat = colliders.material(b, ts[k])
        var of = len(gn)
        for g in range(len(gn)):
            if gmat[g] == mat and dot(gn[g], n) > 0.9995:
                of = g
                break
        gof.append(of)
        if of == len(gn):
            gn.append(n)
            gmat.append(mat)
    for g in range(len(gn)):
        var pts = LocalList[Vec3, 32]()
        var dep = LocalList[Real, 32]()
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
        m.count = 0
        for q in spread4(pts.items(), dep.items(), gn[g], move).items():
            m.add(pts[q], dep[q])
        out.append(RawContact(a, b, feat_hi + tmin, m))


def _sdf_samples(colliders: ColliderSet, d: ShapeDesc, pose: Pose3) -> Tuple[List[Vec3], Real]:
    """World sample points (and the radius around each) at which a convex
    collider meets an SDF (ROADMAP 17.52): a sphere's centre; five points
    along a capsule's segment; a box's 8 corners, 12 edge midpoints and 6
    face centres; a hull's vertices. Empty for static mesh kinds."""
    var k = d.kind
    var out = List[Vec3]()
    var h = d.half
    if k == ShapeKind.sphere:
        out.append(pose.position)
        return (out^, h[0])
    if k == ShapeKind.capsule:
        for s in range(5):
            var t = Real(s) / 4 * 2 - 1
            out.append(pose.position + pose.axes[1] * (h[1] * t))
        return (out^, h[0])
    if k == ShapeKind.box:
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
    if k == ShapeKind.hull:
        ref hs = colliders.hulls[d.hid]
        for v in range(hs.nv()):
            var l = hs.vert(v)
            out.append(pose.position + pose.axes[0] * l[0] + pose.axes[1] * l[1] + pose.axes[2] * l[2])
        return (out^, Real(0))
    return (out^, Real(0))


def try_sdf_pair(
    colliders: ColliderSet, i: Int, j: Int, pose_i: Pose3, pose_j: Pose3,
    margin: Real, mut out: ScratchList[RawContact], move: Approach = Approach(), keep: Real = SPEC_BASE,
):
    """Convex collider vs static SDF (ROADMAP 17.52): every sample point of
    the convex side (`_sdf_samples`) closer to the grid's surface than its
    radius + `margin` is a candidate (depth = radius - distance, positive
    when penetrating); up to four are kept with the same spread rule as the
    hull path (`manifold.spread4`), and the manifold normal is the depth-weighted
    mean of their grid gradients. So the patch follows the field: a box
    resting on a flat SDF gets four corner contacts whatever the grid's
    resolution. Two SDFs, or an SDF and a mesh, never pair (both static).
    A sample farther than `keep` that does not get there in this step is no
    candidate, unless it lies over the same plane as one that is: a ball at
    20 m/s was thrown off by a cube it passed at 5 cm (#294)."""
    var si = i if colliders.shape[i] == ShapeKind.sdf else j
    var di = j if si == i else i
    var dk = colliders.shape[di]
    if _is_mesh(dk) or dk == ShapeKind.sdf:
        return
    var dpose = pose_j.copy() if di == j else pose_i.copy()
    if dk == ShapeKind.compound:
        for k in range(colliders.kid_count(di)):
            _sdf_pair_kid(colliders, i, j, si, colliders.kid(di, k), colliders.kid_pose(di, k, dpose), margin, 1 + k, out, move, keep)
        return
    _sdf_pair_kid(colliders, i, j, si, colliders.desc(di), dpose, margin, 0, out, move, keep)


def _sdf_pair_kid(
    colliders: ColliderSet, i: Int, j: Int, si: Int, dd: ShapeDesc, dpose: Pose3,
    margin: Real, feat: Int, mut out: ScratchList[RawContact], move: Approach, keep: Real,
):
    """`try_sdf_pair` for one convex shape `dd` at `dpose` (a body's own
    shape or a compound child) against SDF collider `si`."""
    ref g = colliders.sdfs[colliders.mesh_id[si]]
    var dk = dd.kind
    var smp = _sdf_samples(colliders, dd, dpose)
    var pts = smp[0].copy()
    if dk == ShapeKind.ellipsoid:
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
    var cnrm = List[Vec3]()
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
        cnrm.append(n)
    var toward = move.reversed() if si == i else move
    if margin > keep:
        var ahead = List[Bool]()
        for k in range(len(cand)):
            var centre = cand[k] + cnrm[k] * (r - cdep[k] * 0.5)
            ahead.append(cdep[k] < -keep and not _field_reaches(g, centre, r, toward, keep * TOUCH_SHARE))
        var keepers = List[Int]()
        for k in range(len(cand)):
            var kept = not ahead[k]
            for q in range(len(cand)):
                if kept:
                    break
                # both surface points, half the gap below the candidates
                var apart = (cand[q] + cnrm[q] * (cdep[q] * 0.5)) - (cand[k] + cnrm[k] * (cdep[k] * 0.5))
                kept = not ahead[q] and dot(cnrm[q], cnrm[k]) > 0.9995 and abs(dot(apart, cnrm[k])) <= keep * TOUCH_SHARE
            if kept:
                keepers.append(k)
        for k in range(len(keepers)):
            cand[k] = cand[keepers[k]]
            cdep[k] = cdep[keepers[k]]
            cnrm[k] = cnrm[keepers[k]]
        cand.shrink(len(keepers))
        cdep.shrink(len(keepers))
        cnrm.shrink(len(keepers))
    if len(cand) == 0:
        return
    var nsum = Vec3(0, 0, 0, 0)
    for k in range(len(cand)):
        nsum = nsum + cnrm[k] * max(cdep[k] + margin, Real(1e-6))
    var nl = sqrt(dot(nsum, nsum))
    if nl < 1e-12:
        return
    var n_out = nsum / nl
    # manifold normal points from a to b: toward the SDF when a is the convex side
    var n_ab = n_out if si == i else -n_out
    var pick = spread4(cand, cdep, -n_out, toward)
    var m = ContactManifold[3].hit_along(n_ab)
    for k in range(len(pick)):
        m.add(cand[pick[k]], cdep[pick[k]])
    out.append(RawContact(i, j, feat, m))


def try_compound_pair(
    colliders: ColliderSet, i: Int, j: Int, pose_i: Pose3, pose_j: Pose3,
    margin: Real, mut out: ScratchList[RawContact], move: Approach = Approach(), keep: Real = SPEC_BASE,
):
    """A compound (ROADMAP 17.44) against a convex collider or another
    compound: every child pair whose child boxes (each grown by half the
    margin) overlap goes through `shape_pair`, the same dispatch a plain
    pair takes, with the same margin handling as `try_pair`. One manifold
    per touching child pair, feat = 1 + child_i * 1024 + child_j (a plain
    side counts as its own single child 0).

    A child pair farther apart than `keep` that this step's motion does not
    bring together has no contact (`_pair_reaches`, #294), unless its child
    is flush with one that the body runs into (`_flush`): a corner lands
    and turns the body, and another corner comes down on the next tile of
    the floor. A body that only slides along the tiles does not turn, and
    the leaning normals of the tiles ahead would hold it back."""
    var held = List[RawContact]()
    var ahead = List[Bool]()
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
            var m = colliders.shape_pair(da, pa, db, pb, margin, move)
            if not m.hit:
                continue
            if margin > 0:
                for k in range(m.count):
                    m.depths[k] -= margin
            var c = RawContact(i, j, 1 + a * 1024 + b, m)
            if margin <= keep:
                out.append(c)
                continue
            held.append(c)
            ahead.append(
                m.depths[_deepest(m)] < -keep
                and not _pair_reaches(colliders, da, db, pa, pb, move.own, move.other, keep * TOUCH_SHARE)
            )
    var any_ahead = False
    for k in range(len(held)):
        any_ahead = any_ahead or ahead[k]
    # met at speed: the hit changes how the body moves
    var struck = List[Bool]()
    if any_ahead:
        for k in range(len(held)):
            ref m = held[k].m
            var closing = Real(0)
            for c in range(m.count):
                closing = max(closing, dot(move.own.goes(m.points[c]) - move.other.goes(m.points[c]), m.normal))
            var a = (held[k].feat - 1) // 1024
            var b = (held[k].feat - 1) % 1024
            struck.append(
                not ahead[k] and closing > keep * TOUCH_SHARE and _pair_reaches(
                    colliders, colliders.kid(i, a), colliders.kid(j, b), colliders.kid_pose(i, a, pose_i),
                    colliders.kid_pose(j, b, pose_j), move.own, move.other, keep * TOUCH_SHARE,
                )
            )
    for k in range(len(held)):
        var kept = not ahead[k]
        for q in range(len(held)):
            if kept:
                break
            if not struck[q]:
                continue
            var nq = held[q].m.normal
            var nk = held[k].m.normal
            var aq = (held[q].feat - 1) // 1024
            var ak = (held[k].feat - 1) // 1024
            var bq = (held[q].feat - 1) % 1024
            var bk = (held[k].feat - 1) % 1024
            kept = _flush(
                colliders, colliders.kid(i, aq), colliders.kid_pose(i, aq, pose_i), nq,
                colliders.kid(i, ak), colliders.kid_pose(i, ak, pose_i), nk, keep * TOUCH_SHARE,
            ) if aq != ak else False
            if not kept and bq != bk:
                kept = _flush(
                    colliders, colliders.kid(j, bq), colliders.kid_pose(j, bq, pose_j), -nq,
                    colliders.kid(j, bk), colliders.kid_pose(j, bk, pose_j), -nk, keep * TOUCH_SHARE,
                )
        if kept:
            out.append(held[k])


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
    var step_i = StepMotion(pose_i.position, _linear_part(vel_i, spin_i) * spec_dt, omega_i * spec_dt)
    var step_j = StepMotion(pose_j.position, _linear_part(vel_j, spin_j) * spec_dt, omega_j * spec_dt)
    var move = Approach(step_i, step_j)

    if colliders.shape[i] == ShapeKind.sdf or colliders.shape[j] == ShapeKind.sdf:
        if is_sensor_pair:
            try_sdf_pair(colliders, i, j, pose_i, pose_j, 0, sensors)
        else:
            # linear margin only: with the light cone's |w| r the samples a
            # tumbling cube sends past the slab's kink sank it 0.017 m
            # deeper (`test_ccd_shapes` SDF slab, -0.199 -> -0.181); the
            # pair itself still comes from the light-cone fat AABB (17.100)
            try_sdf_pair(colliders, i, j, pose_i, pose_j, margin - 2 * spin_infl, out, move, margin_base)
        return

    if _is_mesh(colliders.shape[i]) or _is_mesh(colliders.shape[j]):
        if is_sensor_pair:
            # No speculative margin, same reasoning as the non-mesh sensor
            # branch below: a trigger fires on actual overlap, not early.
            try_mesh_pair(colliders, i, j, pose_i, pose_j, 0, sensors)
        else:
            # a mesh that turns: every triangle counts as reached
            var turns = (spin_i if _is_mesh(colliders.shape[i]) else spin_j) > 0
            try_mesh_pair(colliders, i, j, pose_i, pose_j, margin, out, margin_base, move, not turns)
        return

    if colliders.shape[i] == ShapeKind.compound or colliders.shape[j] == ShapeKind.compound:
        if is_sensor_pair:
            try_compound_pair(colliders, i, j, pose_i, pose_j, 0, sensors)
        else:
            try_compound_pair(colliders, i, j, pose_i, pose_j, margin, out, move, margin_base)
        return

    if is_sensor_pair:
        # No speculative margin: a trigger should fire when the shapes
        # actually overlap, not a margin early, and there is no impulse for
        # the margin to smooth out anyway.
        var sm = colliders.pair_manifold(i, j, pose_i, pose_j, 0)
        if sm.hit:
            sensors.append(RawContact(i, j, 0, sm))
        return

    var m = colliders.pair_manifold(i, j, pose_i, pose_j, margin, move)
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
            colliders, colliders.desc(i), colliders.desc(j), pose_i, pose_j, step_i, step_j, margin_base * TOUCH_SHARE,
        ):
            return
    if m.hit:
        out.append(RawContact(i, j, 0, m))
