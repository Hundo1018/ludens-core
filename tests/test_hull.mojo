# tier: integration
"""Convex hulls in the production solver (architecture law v3).

`geometry/quickhull.mojo` existed for months without ever being reachable from
collision — the engine's own named example of a capability that does not exist.
This gates the wiring, in the three classes law v3 requires.

ORDINARY    a box EXPRESSED AS A HULL must reproduce the dedicated box-box
            manifold: same normal, same depth, and a multi-point patch. That
            parity is the strongest check available, because the two paths
            share no code — one is SAT with face clipping, the other GJK plus
            face-normal SAT with support-face clipping.
INTEGRATION hulls fall, rest and settle inside `ContactScene6` beside boxes and
            spheres; the broadphase seam stays bit-identical; a hull rests at
            the same height as an identical real box.
EXTREME     degenerate hulls (single vertex, collinear, coplanar, duplicated
            vertices), exactly coincident hulls, and a near-flat hull — where a
            support-face builder returns garbage instead of failing.
EDGES       (#326, #328) an edge across an edge: the normal is that of no face.
            1000 random box pairs against `box_box_manifold`; which pairs are
            within the margin and how far apart, for boxes and for triangles,
            against the distance found from all their features one by one;
            random tetrahedra, boxes and triangles inside each other: the
            depth is the shortest way out.

Each standalone case runs in its OWN function. That started as a workaround:
several width-3 SIMD lists alive in one frame crashed the runtime of that time,
and a test that built a dozen hulls in one `main` reproduced it. `Vec3` is four
lanes now and the crash no longer reproduces (geometry/skinning.mojo records the
cause and the removal); the per-case functions stay because they keep each
case's lists out of the others' scope.
"""

from std.math import sqrt
from std.random import seed, random_float64
from harness.runner import Suite
from geometry.vec import Real, Vec3, length, dot, normalize, cross
from geometry.gjk import ConvexPoly, gjk_query
from geometry.gjk_distance import convex_distance
from collision.hull import HullShape, hull_manifold
from geometry.quat import Quat
from collision.manifold import Axes3, box_box_manifold, ContactManifold
from collision.trimesh import closest_point_on_triangle
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)


# Vertex lists are FLAT (x, y, z per vertex). A `List[Vec3]` loses its tail
# elements when passed between functions on this nightly; `collision/hull.mojo`
# carries the reduced probe.
def _box_verts(h: Real) -> List[Real]:
    var v = List[Real](capacity=24)
    for sx in range(2):
        for sy in range(2):
            for sz in range(2):
                v.append(h * (Real(1) if sx == 1 else Real(-1)))
                v.append(h * (Real(1) if sy == 1 else Real(-1)))
                v.append(h * (Real(1) if sz == 1 else Real(-1)))
    return v^


def _shifted(verts: List[Real], off: Vec3) -> List[Real]:
    var v = List[Real](capacity=len(verts))
    for i in range(len(verts)):
        v.append(verts[i] + off[i % 3])
    return v^


# ---------------------------------------------------------------- ORDINARY
def case_face_face() -> List[Real]:
    """Two unit boxes overlapping 0.2 along y, as hulls. Returns
    [hit, count, |n.y|, depth]."""
    var ha = HullShape(_box_verts(0.5))
    var hb = HullShape(_shifted(_box_verts(0.5), Vec3(0, 0.8, 0, 0)))
    var ex = Vec3(1, 0, 0, 0)
    var ey = Vec3(0, 1, 0, 0)
    var ez = Vec3(0, 0, 1, 0)
    var pa = ha.world(Vec3(0, 0, 0, 0), ex, ey, ez)
    var pb = hb.world(Vec3(0, 0, 0, 0), ex, ey, ez)
    var na = ha.world_normals(ex, ey, ez)
    var nb = hb.world_normals(ex, ey, ez)
    var m = hull_manifold(pa, pb, na, nb)
    var out = List[Real](capacity=4)
    out.append(Real(1) if m.hit else Real(0))
    out.append(Real(m.count))
    out.append(abs(m.normal[1]))
    out.append(m.depths[0])
    return out^


def case_box_parity() -> List[Real]:
    """The same configuration through the dedicated box-box manifold."""
    var ax = Array[Vec3, 3](fill=Vec3(0, 0, 0, 0))
    ax[0] = Vec3(1, 0, 0, 0)
    ax[1] = Vec3(0, 1, 0, 0)
    ax[2] = Vec3(0, 0, 1, 0)
    var m = box_box_manifold(
        Vec3(0, 0, 0, 0), ax, Vec3(0.5, 0.5, 0.5, 0),
        Vec3(0, 0.8, 0, 0), ax, Vec3(0.5, 0.5, 0.5, 0),
    )
    var out = List[Real](capacity=3)
    out.append(Real(1) if m.hit else Real(0))
    out.append(abs(m.normal[1]))
    out.append(m.depths[0])
    return out^


def case_separated() -> Real:
    var ha = HullShape(_box_verts(0.5))
    var hb = HullShape(_shifted(_box_verts(0.5), Vec3(0, 3.0, 0, 0)))
    var ex = Vec3(1, 0, 0, 0)
    var ey = Vec3(0, 1, 0, 0)
    var ez = Vec3(0, 0, 1, 0)
    var na = ha.world_normals(ex, ey, ez)
    var nb = hb.world_normals(ex, ey, ez)
    var m = hull_manifold(
        ha.world(Vec3(0, 0, 0, 0), ex, ey, ez),
        hb.world(Vec3(0, 0, 0, 0), ex, ey, ez),
        na, nb,
    )
    return Real(1) if m.hit else Real(0)


# ------------------------------------------------------------- INTEGRATION
def case_rest(use_hull: Bool, use_bp: Bool) -> List[Real]:
    """A 0.5-cube dropped on a static floor, as a hull or as a real box.
    Returns [rest y, speed, bit pattern of y]."""
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(
        QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 30, 1, 30)),
        Vec3(30, 1, 30, 0), True,
    )
    var b: Int
    if use_hull:
        b = sc.add_hull(
            QuatBody6.at_rest(Vec3(0, 0.6, 0, 0), Inertia3.box(2, 0.25, 0.25, 0.25)),
            _box_verts(0.25), False,
        ).index()
    else:
        b = sc.add(
            QuatBody6.at_rest(Vec3(0, 0.6, 0, 0), Inertia3.box(2, 0.25, 0.25, 0.25)),
            Vec3(0.25, 0.25, 0.25, 0), False,
        ).index()
    for _ in range(240):
        sc.step_soft(DT, G, broadphase=use_bp)
    var out = List[Real](capacity=2)
    out.append(sc.bset.bodies[b].position()[1])
    out.append(length(sc.bset.bodies[b].vel))
    return out^


def case_mixed() -> List[Real]:
    """Hull, box and sphere resting in one scene."""
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(
        QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 30, 1, 30)),
        Vec3(30, 1, 30, 0), True,
    )
    var h = sc.add_hull(
        QuatBody6.at_rest(Vec3(-1, 0.6, 0, 0), Inertia3.box(2, 0.25, 0.25, 0.25)),
        _box_verts(0.25), False,
    ).index()
    var bx = sc.add(
        QuatBody6.at_rest(Vec3(0, 0.6, 0, 0), Inertia3.box(2, 0.25, 0.25, 0.25)),
        Vec3(0.25, 0.25, 0.25, 0), False,
    ).index()
    var sp = sc.add_sphere(
        QuatBody6.at_rest(Vec3(1, 0.6, 0, 0), Inertia3.sphere(2, 0.25)), 0.25, False
    ).index()
    for _ in range(240):
        sc.step_soft(DT, G)
    var out = List[Real](capacity=3)
    out.append(sc.bset.bodies[h].position()[1])
    out.append(sc.bset.bodies[bx].position()[1])
    out.append(sc.bset.bodies[sp].position()[1])
    return out^


def case_tetra_rest() -> Real:
    """A genuinely non-box hull: a tetrahedron dropped on the floor. Boxes are
    the easy case for face clipping; a tet lands on a triangular face and has
    no opposing parallel face, so it exercises the path a box cannot."""
    var v = List[Real](capacity=12)
    v.append(0.3); v.append(-0.2); v.append(0.3)
    v.append(-0.3); v.append(-0.2); v.append(0.3)
    v.append(0.0); v.append(-0.2); v.append(-0.35)
    v.append(0.0); v.append(0.35); v.append(0.0)
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(
        QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 30, 1, 30)),
        Vec3(30, 1, 30, 0), True,
    )
    var t = sc.add_hull(
        QuatBody6.at_rest(Vec3(0, 0.6, 0, 0), Inertia3.box(2, 0.3, 0.3, 0.3)),
        v^, False,
    ).index()
    for _ in range(300):
        sc.step_soft(DT, G)
    return sc.bset.bodies[t].position()[1]


# ---------------------------------------------------------------- EXTREME
def case_point_point() -> Real:
    var a = ConvexPoly[3]()
    a.add(Vec3(0, 0, 0, 0))
    var b = ConvexPoly[3]()
    b.add(Vec3(0, 0, 0, 0))
    var none = List[Real](capacity=1)
    return Real(hull_manifold(a, b, none, none).count)


def case_collinear() -> Real:
    """A segment hull against a box: no face on the segment side."""
    var ha = HullShape(_box_verts(0.5))
    var ex = Vec3(1, 0, 0, 0)
    var ey = Vec3(0, 1, 0, 0)
    var ez = Vec3(0, 0, 1, 0)
    var seg = ConvexPoly[3]()
    seg.add(Vec3(-0.4, 0.45, 0, 0))
    seg.add(Vec3(0.4, 0.45, 0, 0))
    var na = ha.world_normals(ex, ey, ez)
    var none = List[Real](capacity=1)
    var m = hull_manifold(ha.world(Vec3(0, 0, 0, 0), ex, ey, ez), seg, na, none)
    return Real(m.count)


def case_duplicates() -> Real:
    """Every vertex listed twice must not change the normal."""
    var ha = HullShape(_box_verts(0.5))
    var raw = _shifted(_box_verts(0.5), Vec3(0, 0.8, 0, 0))
    var dbl = List[Real](capacity=48)
    for i in range(len(raw)):
        dbl.append(raw[i])
    for i in range(len(raw)):
        dbl.append(raw[i])
    var hb = HullShape(dbl)
    var ex = Vec3(1, 0, 0, 0)
    var ey = Vec3(0, 1, 0, 0)
    var ez = Vec3(0, 0, 1, 0)
    var na = ha.world_normals(ex, ey, ez)
    var nb = hb.world_normals(ex, ey, ez)
    var m = hull_manifold(
        ha.world(Vec3(0, 0, 0, 0), ex, ey, ez),
        hb.world(Vec3(0, 0, 0, 0), ex, ey, ez),
        na, nb,
    )
    return abs(m.normal[1]) if m.hit else Real(0)


def case_coincident() -> Real:
    """Exactly coincident hulls: the deepest direction is undefined, so the
    only requirement is termination with a finite depth."""
    var ha = HullShape(_box_verts(0.5))
    var hb = HullShape(_box_verts(0.5))
    var ex = Vec3(1, 0, 0, 0)
    var ey = Vec3(0, 1, 0, 0)
    var ez = Vec3(0, 0, 1, 0)
    var na = ha.world_normals(ex, ey, ez)
    var nb = hb.world_normals(ex, ey, ez)
    var m = hull_manifold(
        ha.world(Vec3(0, 0, 0, 0), ex, ey, ez),
        hb.world(Vec3(0, 0, 0, 0), ex, ey, ez),
        na, nb,
    )
    var worst = Real(0)
    for k in range(m.count):
        if abs(m.depths[k]) > worst:
            worst = abs(m.depths[k])
    return worst


def case_cloud() -> List[Real]:
    """A raw point cloud: the eight box corners plus interior points, some of
    them at the centre. The hull must be the box — the interior points dropped,
    the manifold identical to the clean box's. Returns [kept verts, count,
    |n.y|, depth]."""
    var cloud = List[Real](capacity=24 + 27)
    var clean = _box_verts(0.5)
    for i in range(len(clean)):
        cloud.append(clean[i])
    for gx in range(3):  # a 3x3x3 lattice strictly inside
        for gy in range(3):
            for gz in range(3):
                cloud.append(Real(gx - 1) * 0.3)
                cloud.append(Real(gy - 1) * 0.3)
                cloud.append(Real(gz - 1) * 0.3)
    var ha = HullShape(cloud)
    var hb = HullShape(_shifted(_box_verts(0.5), Vec3(0, 0.8, 0, 0)))
    var ex = Vec3(1, 0, 0, 0)
    var ey = Vec3(0, 1, 0, 0)
    var ez = Vec3(0, 0, 1, 0)
    var m = hull_manifold(
        ha.world(Vec3(0, 0, 0, 0), ex, ey, ez),
        hb.world(Vec3(0, 0, 0, 0), ex, ey, ez),
        ha.world_normals(ex, ey, ez),
        hb.world_normals(ex, ey, ez),
    )
    var out = List[Real](capacity=4)
    out.append(Real(ha.nv()))
    out.append(Real(m.count))
    out.append(abs(m.normal[1]))
    out.append(m.depths[0])
    return out^


def case_flat() -> List[Real]:
    """A hull 1e-4 thick — its support face is effectively the whole body."""
    var ha = HullShape(_box_verts(0.5))
    var thin = List[Real](capacity=24)
    for sx in range(2):
        for sy in range(2):
            for sz in range(2):
                thin.append(0.5 * (Real(1) if sx == 1 else Real(-1)))
                thin.append(0.5 + 0.00005 * (Real(1) if sy == 1 else Real(-1)))
                thin.append(0.5 * (Real(1) if sz == 1 else Real(-1)))
    var hb = HullShape(thin)
    var ex = Vec3(1, 0, 0, 0)
    var ey = Vec3(0, 1, 0, 0)
    var ez = Vec3(0, 0, 1, 0)
    var na = ha.world_normals(ex, ey, ez)
    var nb = hb.world_normals(ex, ey, ez)
    var m = hull_manifold(
        ha.world(Vec3(0, 0, 0, 0), ex, ey, ez),
        hb.world(Vec3(0, 0, 0, 0), ex, ey, ez),
        na, nb,
    )
    var worst = Real(0)
    for k in range(m.count):
        if abs(m.depths[k]) > worst:
            worst = abs(m.depths[k])
    var out = List[Real](capacity=2)
    out.append(Real(1) if m.hit else Real(0))
    out.append(worst)
    return out^


def case_box_fast() -> List[Int]:
    """`HullShape.box_world` / `box_world_normals` against the hull they replace, on 300 boxes with half
    extents from 2e-4 to 3 m (the ones under 1e-3 take the hull path) at random orientations and positions.
    Returns [values compared, values whose bits differ]."""
    var seed = UInt64(12345)
    var compared = 0
    var differ = 0
    for _ in range(300):
        var r = List[Real](capacity=10)
        for _ in range(10):
            seed = seed * 6364136223846793005 + 1442695040888963407
            r.append(Real(Float64(seed >> 11) / 9007199254740992.0))
        var half = Vec3(Real(2e-4) + r[0] * r[0] * 3, Real(2e-4) + r[1] * r[1] * 3, Real(2e-4) + r[2] * r[2] * 3, 0)
        var q = Quat.from_euler(r[3] * 6.28, r[4] * 6.28, r[5] * 6.28)
        var ax0 = q.rotate(Vec3(1, 0, 0, 0))
        var ax1 = q.rotate(Vec3(0, 1, 0, 0))
        var ax2 = q.rotate(Vec3(0, 0, 1, 0))
        var pos = Vec3(r[6] * 10 - 5, r[7] * 10 - 5, r[8] * 10 - 5, 0)
        var hull = HullShape.box(half)
        var want_n = hull.world_normals(ax0, ax1, ax2)
        var got_n = HullShape.box_world_normals(half, ax0, ax1, ax2)
        compared += len(want_n)
        if len(got_n) != len(want_n):
            differ += len(want_n)
        else:
            for k in range(len(want_n)):
                if got_n[k].to_bits() != want_n[k].to_bits():
                    differ += 1
        var want_p = hull.world(pos, ax0, ax1, ax2)
        var got_p = HullShape.box_world(half, pos, ax0, ax1, ax2)
        compared += 3 * len(want_p.points)
        if len(got_p.points) != len(want_p.points):
            differ += 3 * len(want_p.points)
        else:
            for k in range(len(want_p.points)):
                for c in range(3):
                    if got_p.points[k][c].to_bits() != want_p.points[k][c].to_bits():
                        differ += 1
    var out = List[Int](capacity=2)
    out.append(compared)
    out.append(differ)
    return out^


# ------------------------------------------------------------------- EDGES
def _rnd() -> Real:
    return Real(random_float64(-1, 1))


def _turned() -> Axes3:
    """Axes of a random orientation."""
    while True:
        var q = Quat(_rnd(), _rnd(), _rnd(), _rnd())
        var l2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
        if l2 > 0.01 and l2 < 1:
            var u = q.normalized()
            var out = Axes3(fill=Vec3(0, 0, 0, 0))
            out[0] = u.rotate(Vec3(1, 0, 0, 0))
            out[1] = u.rotate(Vec3(0, 1, 0, 0))
            out[2] = u.rotate(Vec3(0, 0, 1, 0))
            return out^


def _segments_apart(a0: Vec3, a1: Vec3, b0: Vec3, b1: Vec3) -> Real:
    """Distance of two segments: of the lines where that point lies on both, else of an end from the other one."""
    var u = a1 - a0
    var v = b1 - b0
    var w = a0 - b0
    var uu = dot(u, u)
    var vv = dot(v, v)
    var uv = dot(u, v)
    var den = uu * vv - uv * uv
    var best = Real(1e30)
    if den > Real(1e-6) * uu * vv:
        var s = (uv * dot(v, w) - vv * dot(u, w)) / den
        var t = (uu * dot(v, w) - uv * dot(u, w)) / den
        if s >= 0 and s <= 1 and t >= 0 and t <= 1:
            best = length(w + u * s - v * t)
    for p in [a0, a1]:
        var t = min(max(dot(p - b0, v) / vv, 0), 1)
        best = min(best, length(p - (b0 + v * t)))
    for p in [b0, b1]:
        var t = min(max(dot(p - a0, u) / uu, 0), 1)
        best = min(best, length(p - (a0 + u * t)))
    return best


def _box_edges(c: Vec3, ax: Axes3, h: Vec3) -> List[Vec3]:
    """The 12 edges of a box, two points each."""
    var out = List[Vec3](capacity=24)
    for j in range(3):
        var k = (j + 1) % 3
        var l = (j + 2) % 3
        for x in [Real(-1), Real(1)]:
            for y in [Real(-1), Real(1)]:
                var mid = c + ax[k] * (h[k] * x) + ax[l] * (h[l] * y)
                out.append(mid - ax[j] * h[j])
                out.append(mid + ax[j] * h[j])
    return out^


def _from_box(p: Vec3, c: Vec3, ax: Axes3, h: Vec3) -> Real:
    var d = Vec3(0, 0, 0, 0)
    comptime for k in range(3):
        d[k] = max(abs(dot(p - c, ax[k])) - h[k], 0)
    return length(d)


def _edges_apart(a: List[Vec3], b: List[Vec3]) -> Real:
    var best = Real(1e30)
    for i in range(0, len(a), 2):
        for j in range(0, len(b), 2):
            best = min(best, _segments_apart(a[i], a[i + 1], b[j], b[j + 1]))
    return best


def _hull_of(c: Vec3, ax: Axes3, h: Vec3) -> Tuple[ConvexPoly[3], List[Real]]:
    return (HullShape.box_world(h, c, ax[0], ax[1], ax[2]), HullShape.box_world_normals(h, ax[0], ax[1], ax[2]))


def _deepest(m: ContactManifold[3]) -> Real:
    var out = m.depths[0]
    for k in range(1, m.count):
        out = max(out, m.depths[k])
    return out


def case_edges_as_boxes() -> List[Float64]:
    """Random box pairs that touch edge across edge, from 3 cm apart to deep: [pairs, of which apart, contacts the hulls
    miss, worst angle between the normals (degrees), worst difference of depth, of the point]."""
    seed(326)
    var out: List[Float64] = [0, 0, 0, 0, 0, 0]
    var spec = Real(0.02)
    for _ in range(400000):
        if out[0] == 1000:
            break
        var a = _turned()
        var b = _turned()
        var ha = Vec3(0.55 + 0.45 * _rnd(), 0.55 + 0.45 * _rnd(), 0.4, 0)
        var hb = Vec3(0.3, 0.55 + 0.45 * _rnd(), 0.6, 0)
        var c = Vec3(_rnd(), _rnd(), _rnd(), 0) * 1.6
        var m = box_box_manifold(Vec3(0, 0, 0, 0), a, ha, c, b, hb, spec)
        if not m.hit or m.count != 1:
            continue
        if Int(out[0]) % 4 != 0:  # three of four pairs: moved apart to -3 cm .. 3 cm
            c = c + m.normal * (m.depths[0] - 2 * spec + Real(0.03) * _rnd())
            m = box_box_manifold(Vec3(0, 0, 0, 0), a, ha, c, b, hb, spec)
            if not m.hit or m.count != 1:
                continue
        var face = False
        for k in range(3):
            face = face or abs(dot(a[k], m.normal)) > 0.9999 or abs(dot(b[k], m.normal)) > 0.9999
        if face:
            continue
        var depth = m.depths[0] - 2 * spec
        if depth < 0:
            # a corner next to an edge: the gap along the common normal of two edges, all that the boxes ask about, is then
            # less than their distance
            var far = _edges_apart(_box_edges(Vec3(0, 0, 0, 0), a, ha), _box_edges(c, b, hb))
            if abs(far + depth) > 1e-5:
                continue
        out[0] += 1
        if depth < 0:
            out[1] += 1
        var pa = _hull_of(Vec3(0, 0, 0, 0), a, ha)
        var pb = _hull_of(c, b, hb)
        var g = hull_manifold(pa[0], pb[0], pa[1], pb[1], 2 * spec)
        if not g.hit:
            out[2] += 1
            continue
        out[3] = max(out[3], sqrt(Float64(max(2 - 2 * dot(g.normal, m.normal), 0))) * 57.29578)
        out[4] = max(out[4], abs(Float64(_deepest(g) - depth)))
        if g.count == 1:  # a hull's point is on b, a box's midway between the two edges
            out[5] = max(out[5], Float64(length(g.points[0] + g.normal * (depth / 2) - m.points[0])))
    return out^


def _least_overlap(a: List[Vec3], b: List[Vec3]) -> Real:
    """The shortest way out of two convex clouds: the least overlap over the normals of all vertex triples of either one
    and the cross products of all vertex pairs of both. More directions than a hull has faces and edges, but none of
    the others can be shorter."""
    var axes = List[Vec3]()
    var ea = List[Vec3]()
    var eb = List[Vec3]()
    for side in range(2):
        ref p = a if side == 0 else b
        for i in range(len(p)):
            for j in range(i + 1, len(p)):
                if side == 0:
                    ea.append(p[j] - p[i])
                else:
                    eb.append(p[j] - p[i])
                for k in range(j + 1, len(p)):
                    axes.append(cross(p[j] - p[i], p[k] - p[i]))
    for u in ea:
        for v in eb:
            axes.append(cross(u, v))
    var best = Real(1e30)
    for ax in axes:
        var l = length(ax)
        if l < 1e-3:
            continue
        var n = ax / l
        var lo_a = Real(1e30)
        var hi_a = Real(-1e30)
        var lo_b = Real(1e30)
        var hi_b = Real(-1e30)
        for p in a:
            lo_a = min(lo_a, dot(p, n))
            hi_a = max(hi_a, dot(p, n))
        for p in b:
            lo_b = min(lo_b, dot(p, n))
            hi_b = max(hi_b, dot(p, n))
        best = min(best, min(hi_a - lo_b, hi_b - lo_a))
    return best


def case_distance(triangle: Bool) -> List[Float64]:
    """Random pairs of boxes, or of a box and a triangle, that do not touch. [pairs, of which within the margin, wrong
    answers to that, worst difference between depth and distance over 1.05 x that distance]."""
    seed(328)
    var out: List[Float64] = [0, 0, 0, 0]
    var margin = Real(0.05)
    while out[0] < 4000:
        var a = _turned()
        var ha = Vec3(0.3 + 0.2 * _rnd(), 0.3 + 0.2 * _rnd(), 0.3, 0)
        var c = Vec3(_rnd(), _rnd(), _rnd(), 0)
        var far: Real
        var m: ContactManifold[3]
        var other = ConvexPoly[3]()
        var pa = _hull_of(c, a, ha)
        var ea = _box_edges(c, a, ha)
        if triangle:
            var t: List[Vec3] = [Vec3(_rnd(), _rnd(), _rnd(), 0), Vec3(_rnd(), _rnd(), _rnd(), 0), Vec3(_rnd(), _rnd(), _rnd(), 0)]
            var e: List[Vec3] = [t[0], t[1], t[1], t[2], t[2], t[0]]
            var n = cross(t[1] - t[0], t[2] - t[0])
            if length(n) < 0.05:
                continue
            n = normalize(n)
            if dot(c - t[0], n) < 0:
                n = -n  # as `contact_gen` turns it: the box is in front
            far = _edges_apart(ea, e)
            for p in t:
                far = min(far, _from_box(p, c, a, ha))
            for p in ea:
                far = min(far, length(p - closest_point_on_triangle(p, t[0], t[1], t[2])))
            for p in t:
                other.add(p)
            m = hull_manifold(pa[0], other, pa[1], [n[0], n[1], n[2]], margin)
        else:
            var b = _turned()
            var hb = Vec3(0.3, 0.3 + 0.2 * _rnd(), 0.2, 0)
            var eb = _box_edges(Vec3(0, 0, 0, 0), b, hb)
            far = _edges_apart(ea, eb)
            for p in eb:
                far = min(far, _from_box(p, c, a, ha))
            for p in ea:
                far = min(far, _from_box(p, Vec3(0, 0, 0, 0), b, hb))
            var pb = _hull_of(Vec3(0, 0, 0, 0), b, hb)
            m = hull_manifold(pa[0], pb[0], pa[1], pb[1], margin)
            other = pb[0].copy()
        if far < 1e-4 or far > 0.3 or abs(far - margin) < 1e-5 or _least_overlap(pa[0].points, other.points) >= 0:
            continue
        out[0] += 1
        if far < margin:
            out[1] += 1
        if m.hit != (far < margin):
            out[2] += 1
        elif m.hit:
            out[3] = max(out[3], Float64(abs(_deepest(m) + far) - 0.05 * far))
    return out^


def _random_hull(kind: Int) -> Tuple[ConvexPoly[3], List[Real]]:
    """A box (0), a tetrahedron (1) or a triangle (2) of random size, place and turn, with its face normals."""
    var c = Vec3(_rnd(), _rnd(), _rnd(), 0) * 0.5
    if kind == 0:
        return _hull_of(c, _turned(), Vec3(0.3 + 0.2 * _rnd(), 0.3 + 0.2 * _rnd(), 0.3 + 0.2 * _rnd(), 0))
    while True:
        var v = List[Real]()
        for _ in range(3 * (4 if kind == 1 else 3)):
            v.append(_rnd() * 0.7)
        var e1 = Vec3(v[3] - v[0], v[4] - v[1], v[5] - v[2], 0)
        var e2 = Vec3(v[6] - v[0], v[7] - v[1], v[8] - v[2], 0)
        var n = cross(e1, e2)
        if length(n) < 0.05:
            continue
        n = normalize(n)
        if kind == 2:
            var t = ConvexPoly[3]()
            for k in range(3):
                t.add(c + Vec3(v[3 * k], v[3 * k + 1], v[3 * k + 2], 0))
            return (t^, [n[0], n[1], n[2]])
        if abs(dot(n, Vec3(v[9] - v[0], v[10] - v[1], v[11] - v[2], 0))) < 0.1:
            continue
        var h = HullShape(v)
        var x = Vec3(1, 0, 0, 0)
        var y = Vec3(0, 1, 0, 0)
        var z = Vec3(0, 0, 1, 0)
        return (h.world(c, x, y, z), h.world_normals(x, y, z))


def case_inside(kind_a: Int, kind_b: Int) -> List[Float64]:
    """Random pairs that overlap: [pairs, misses, still overlapping after `b` moved out along the manifold's normal by
    1.11 x its depth (a face may be 5 % longer than the shortest way, and its patch 5 % less deep), largest and
    smallest depth over the shortest way out (ways longer than 5 mm)]."""
    seed(329)
    var out: List[Float64] = [0, 0, 0, 0, 9]
    while out[0] < 2000:
        var a = _random_hull(kind_a)
        var b = _random_hull(kind_b)
        if kind_b == 2:  # as `contact_gen` turns it: the body's middle is in front
            var mid = Vec3(0, 0, 0, 0)
            for p in a[0].points:
                mid = mid + p
            mid = mid / Real(len(a[0].points))
            if dot(mid - b[0].points[0], Vec3(b[1][0], b[1][1], b[1][2], 0)) < 0:
                for k in range(3):
                    b[1][k] = -b[1][k]
        if not gjk_query[3](a[0], b[0]).hit:
            continue
        var way = _least_overlap(a[0].points, b[0].points)
        if way < 1e-4:
            continue
        out[0] += 1
        var m = hull_manifold(a[0], b[0], a[1], b[1], 0.02)
        if not m.hit:
            out[1] += 1
            continue
        var deep = _deepest(m)
        var moved = List[Vec3]()
        for p in b[0].points:
            moved.append(p + m.normal * (deep * Real(1.11) + 1e-3))
        if convex_distance(a[0].points, 0, moved, 0).overlap:
            out[2] += 1
        if way > 5e-3:
            out[3] = max(out[3], Float64(deep / way))
            out[4] = min(out[4], Float64(deep / way))
    return out^


def _beam_scene(kind: String) raises -> Tuple[Real, Float64]:
    """A beam laid across another one, both 45 degrees about their length so that they meet edge on edge: (height of the
    upper one after 1 s above where it should lie, its fastest turn). `kind` is what the lower one is made of."""
    var on_edge = Quat.from_axis_angle(Vec3(1, 0, 0, 0), 0.78539816)
    var across = (Quat.from_axis_angle(Vec3(0, 1, 0, 0), 1.57079633) * on_edge).normalized()
    var h = Vec3(2, 0.1, 0.1, 0)
    var beam = List[Real]()
    for sx in [-1, 1]:
        for sy in [-1, 1]:
            for sz in [-1, 1]:
                beam.append(h[0] * Real(sx))
                beam.append(h[1] * Real(sy))
                beam.append(h[2] * Real(sz))
    var sc = ContactScene6[QuatBody6]()
    var lower = QuatBody6.at_rest(Vec3(0, 0, 0, 0), Inertia3.box(1, 2, 0.1, 0.1))
    if kind == "mesh":  # a ridge along x, its top edge where the beam's is
        var y = Real(0.14142136)
        _ = sc.add_trimesh(lower^, [-2, y, 0, 2, y, 0, 2, -1, 1, -2, -1, 1, 2, -1, -1, -2, -1, -1], [0, 2, 1, 0, 3, 2, 0, 1, 4, 0, 4, 5])
    else:
        lower.q = on_edge
        if kind == "hull":
            _ = sc.add_hull(lower^, beam.copy(), True)
        else:
            _ = sc.add(lower^, h, True)
    var upper = QuatBody6.at_rest(Vec3(0, 0.2828427 + 0.05, 0, 0), Inertia3.box(1, 2, 0.1, 0.1))
    upper.q = across
    var top = sc.add_hull(upper^, beam.copy(), False)
    sc.set_can_sleep(top, False)
    var spin = Float64(0)
    for _ in range(60):
        sc.step_soft(DT, G)
        spin = max(spin, Float64(length(sc.bset.bodies[1].omega_world())))
    return (sc.bset.bodies[1].position()[1] - Real(0.2828427), spin)


def _edges(mut s: Suite) raises:
    var e = case_edges_as_boxes()
    print("  edge across edge, hulls against boxes: pairs", e[0], "apart", e[1], "missed", e[2], "| worst normal", e[3], "deg, depth", e[4], "m, point", e[5], "m")
    s.check(e[0] == 1000 and e[1] > 200, "1000 random box pairs that touch edge across edge, some of them still apart")
    s.check(e[2] == 0, "the hulls of the same boxes touch as well")
    s.check(e[3] < 1, "with the same normal (1 degree)")
    s.check(e[4] < 1e-3 and e[5] < 1e-3, "the same depth and the same point (1 mm)")

    for triangle in [False, True]:
        var d = case_distance(triangle)
        var what = String("a box and a triangle" if triangle else "two boxes")
        print("  apart,", what, ": pairs", d[0], "within the margin", d[1], "wrong", d[2], "| depth off by", d[3])
        s.check(d[1] > 100 and d[2] == 0, what + " apart: in contact exactly when they are no farther apart than the margin")
        s.check(d[3] < 1e-4, what + " apart: the depth is minus the distance")

    var names: List[String] = ["box", "tetrahedron", "triangle"]
    for pair in [(0, 0), (0, 1), (1, 1), (0, 2), (1, 2)]:
        var c = case_inside(pair[0], pair[1])
        var what = names[pair[0]] + " in " + names[pair[1]]
        print("  overlapping,", what, ": pairs", c[0], "missed", c[1], "not apart after the move", c[2], "| depth", c[4], "to", c[3], "x the shortest way out")
        s.check(c[1] == 0 and c[2] == 0, what + ": moved by the depth along the normal they are apart")
        s.check(c[3] < 1.06 and c[4] > 0.94, what + ": the depth is the shortest way out (5 %)")

    # The corner of one box towards the corner of the next, both edges along
    # z: they meet along a line, so there are two points, alike on both sides.
    var ax = Axes3(fill=Vec3(0, 0, 0, 0))
    ax[0] = Vec3(1, 0, 0, 0)
    ax[1] = Vec3(0, 1, 0, 0)
    ax[2] = Vec3(0, 0, 1, 0)
    var h = Vec3(0.5, 0.5, 0.5, 0)
    var pa = _hull_of(Vec3(0, 0, 0, 0), ax, h)
    var pb = _hull_of(Vec3(1.01, 1.01, 0.2, 0), ax, h)
    var m = hull_manifold(pa[0], pb[0], pa[1], pb[1], 0.02)
    s.check(m.hit and m.count == 2 and abs(m.normal[0] - 0.70710678) < 1e-3 and abs(m.normal[1] - 0.70710678) < 1e-3, "edge along edge, 14 mm apart: two points, normal from one to the other")
    s.check(abs(min(m.points[0][2], m.points[1][2]) + 0.3) < 1e-3 and abs(max(m.points[0][2], m.points[1][2]) - 0.5) < 1e-3, "at the ends of the part they share")
    s.check(abs(m.depths[0] + 0.0141421) < 1e-5 and abs(m.depths[1] + 0.0141421) < 1e-5, "each as deep as the gap")

    for kind in ["box", "hull", "mesh"]:
        var b = _beam_scene(kind)
        s.almost(Float64(b[0]), 0, "a hull beam across a " + String(kind) + " edge rests on it", 5e-3)
        s.check(b[1] < 0.05, "a hull beam across a " + String(kind) + " edge does not turn")


def main() raises:
    var s = Suite("hull")

    # ---- ORDINARY ----
    var ff = case_face_face()
    print("  face-face: hit", ff[0], " count", ff[1], " |n.y|", ff[2], " depth", ff[3])
    s.check(ff[0] > 0, "overlapping hulls report a hit")
    s.check(ff[2] > 0.99, "normal is the y axis")
    s.check(ff[1] >= 3, "face-face contact yields a PATCH, not one point")
    s.check(abs(ff[3] - 0.2) < 0.02, "depth is the 0.2 overlap")

    var bp = case_box_parity()
    print("  box-box reference: |n.y|", bp[1], " depth", bp[2])
    s.check(bp[0] > 0, "box-box reference also hits")
    s.check(abs(ff[2] - bp[1]) < 0.01, "hull normal == box-box SAT normal")
    s.check(abs(ff[3] - bp[2]) < 0.02, "hull depth == box-box SAT depth")

    s.check(case_separated() == 0, "separated hulls miss")

    # ---- INTEGRATION ----
    var rh = case_rest(True, False)
    var rb = case_rest(False, False)
    print("  rest y — hull", rh[0], " real box", rb[0], "  hull speed", rh[1])
    s.check(abs(Float64(rh[0]) - 0.25) < 0.02, "a hull box rests at its half-height")
    s.check(
        abs(Float64(rh[0] - rb[0])) < 0.005,
        "a hull rests at the SAME height as an identical real box",
    )
    s.check(Float64(rh[1]) < 0.05, "the hull settles (the patch resists rotation)")

    var rbp = case_rest(True, True)
    s.check(
        rbp[0] == rh[0],
        "broadphase on/off is bit-identical with hulls present",
    )

    var mx = case_mixed()
    print("  mixed — hull", mx[0], " box", mx[1], " sphere", mx[2])
    var mixed_ok = True
    for k in range(3):
        if abs(Float64(mx[k]) - 0.25) > 0.05:
            mixed_ok = False
    s.check(mixed_ok, "hull, box and sphere all rest correctly in one scene")

    var ty = case_tetra_rest()
    print("  tetrahedron rest y:", ty, " (spawned at 0.6)")
    s.check(Float64(ty) > -0.1 and Float64(ty) < 0.6, "a tetrahedron lands and stays")

    # ---- EXTREME ----
    s.check(case_point_point() <= 1, "point-vs-point yields at most one contact")
    var cl = case_collinear()
    print("  collinear-hull contact count:", cl)
    s.check(cl <= Real(ContactManifold[3].MAX), "collinear hull: bounded count")
    var du = case_duplicates()
    print("  duplicated-vertex |n.y|:", du)
    s.check(du > 0.99, "duplicated vertices give the same normal")
    var co = case_coincident()
    print("  coincident-hull worst depth:", co)
    s.check(Float64(co) < 1e6, "coincident hulls terminate with a finite depth")
    var cd = case_cloud()
    print("  point cloud (35 in) -> kept", cd[0], " count", cd[1], " |n.y|", cd[2])
    s.check(cd[0] == 8, "interior points are pruned: 35 in, 8 hull vertices out")
    s.check(cd[1] == ff[1], "a cloud gives the same patch as the clean box")
    s.check(abs(cd[2] - ff[2]) < 1e-4, "a cloud gives the same normal")
    s.check(abs(cd[3] - ff[3]) < 1e-4, "a cloud gives the same depth")

    var fl = case_flat()
    print("  near-flat hull: hit", fl[0], " worst depth", fl[1])
    s.check(fl[0] > 0, "a near-flat hull still collides")
    s.check(Float64(fl[1]) < 1.0, "near-flat hull depths stay bounded")

    var bf = case_box_fast()
    print("  box fast path: values compared", bf[0], " bits differing", bf[1])
    s.check(bf[1] == 0, "box_world / box_world_normals give the hull's bits")

    _edges(s)

    s.finish()
