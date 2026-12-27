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
RIDGE       (#282) an edge that lies on a face, up to 3 degrees off: a contact
            point at each end of the stretch they share. With one point the
            two ends took turns, and a shard rocked for ever.
EDGES       (#326, #328) an edge across an edge: the normal is that of no face.
            1000 random box pairs against `box_box_manifold`; which pairs are
            within the margin and how far apart, for boxes and for triangles,
            against the distance found from all their features one by one;
            a corner 0.01 .. 20 mm from the edge of a triangle of 1 .. 34 m, of
            which the Float32 GJK says that they overlap; random tetrahedra, boxes and triangles inside each other: the
            depth is the shortest way out.
ACROSS      a plate that lies across the edge of a slab, or across a cut in the
            floor, with a slight lean: the contact with that slab or triangle
            holds every corner over it that touches, and at least three points.
COUNT       a cube on its side, an edge or a corner has exactly 4, 2 or 1
            points, at its corners. A plate over a small triangle with cuts on
            all sides has none there, and one if a corner of it is over the
            triangle.
FAST        bodies that move up to 800 times their own size in the step touch
            with the corners ahead: none of the points is at a corner that has
            another one in front of it.
FACES       every facet of random hulls is in the hull's face list, against
            facets found from the points one triple at a time; no corner is
            dropped; the volume is that of the facets.

Each standalone case runs in its OWN function. That started as a workaround:
several width-3 SIMD lists alive in one frame crashed the runtime of that time,
and a test that built a dozen hulls in one `main` reproduced it. `Vec3` is four
lanes now and the crash no longer reproduces (geometry/skinning.mojo records the
cause and the removal); the per-case functions stay because they keep each
case's lists out of the others' scope.
"""

from std.math import cos, sin, sqrt
from std.random import seed, random_float64
from harness.runner import Suite
from geometry.vec import Real, Vec3, length, dot, normalize, cross
from geometry.gjk import ConvexPoly
from geometry.gjk_distance import convex_distance
from collision.hull import HullShape, hull_manifold
from geometry.quat import Quat
from collision.manifold import Approach, Axes3, box_box_manifold, ContactManifold, StepMotion
from collision.trimesh import closest_point_on_triangle
from physics.mass_props import hull_mass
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
    var na = ha.world_normals(ex, ey, ez).to_list()
    var nb = hb.world_normals(ex, ey, ez).to_list()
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
    var na = ha.world_normals(ex, ey, ez).to_list()
    var nb = hb.world_normals(ex, ey, ez).to_list()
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
    var na = ha.world_normals(ex, ey, ez).to_list()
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
    var na = ha.world_normals(ex, ey, ez).to_list()
    var nb = hb.world_normals(ex, ey, ez).to_list()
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
    var na = ha.world_normals(ex, ey, ez).to_list()
    var nb = hb.world_normals(ex, ey, ez).to_list()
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
        ha.world_normals(ex, ey, ez).to_list(),
        hb.world_normals(ex, ey, ez).to_list(),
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
    var na = ha.world_normals(ex, ey, ez).to_list()
    var nb = hb.world_normals(ex, ey, ez).to_list()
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
    extents from 2e-4 to 3 m at random orientations and positions.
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
        var want_n = hull.world_normals(ax0, ax1, ax2).to_list()
        var got_n = HullShape.box_world_normals(ax0, ax1, ax2).to_list()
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
    return (HullShape.box_world(h, c, ax[0], ax[1], ax[2]), HullShape.box_world_normals(ax[0], ax[1], ax[2]).to_list())


def _deepest(m: ContactManifold[3]) -> Real:
    var out = m.depths[0]
    for k in range(1, m.count):
        out = max(out, m.depths[k])
    return out


def case_edges_as_boxes() -> List[Float64]:
    """Random box pairs that touch edge across edge, from 3 cm apart to deep: [pairs, of which apart, contacts the hulls
    miss, worst angle between the normals (degrees), worst difference of depth, of the point, contacts of more points
    between faces that nearly lie on each other]."""
    seed(326)
    var out: List[Float64] = [0, 0, 0, 0, 0, 0, 0]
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
        out[4] = max(out[4], abs(Float64(_deepest(g) - depth)))
        var lie_a = Real(0)
        var lie_b = Real(0)
        for k in range(3):
            lie_a = max(lie_a, abs(dot(a[k], m.normal)))
            lie_b = max(lie_b, abs(dot(b[k], m.normal)))
        if g.count > 1 and min(lie_a, lie_b) > 0.9961:
            out[6] += 1  # two faces within 5 degrees of the normal: a patch of them, along one of their normals
            continue
        out[3] = max(out[3], sqrt(Float64(max(2 - 2 * dot(g.normal, m.normal), 0))) * 57.29578)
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
        if far < 1e-4 or far > 0.3 or abs(far - margin) < 1e-5 or _least_overlap(pa[0].points.to_list(), other.points.to_list()) >= 0:
            continue
        out[0] += 1
        if far < margin:
            out[1] += 1
        if m.hit != (far < margin):
            out[2] += 1
        elif m.hit:
            out[3] = max(out[3], Float64(abs(_deepest(m) + far) - 0.05 * far))
    return out^


def case_near_edge(size: Real) -> List[Float64]:
    """Boxes with a corner straight across from a point on the edge of a triangle, 0.01 .. 20 mm apart: [pairs, missed,
    worst difference between depth and gap over 1.05 x that gap, the same for how far apart the two are along the
    contact's normal]. The planes square to the line between the two points keep the rest of both bodies farther apart,
    so the gap is known."""
    seed(330)
    var out: List[Float64] = [0, 0, 0, 0]
    for k in range(2000):
        var gap = Real(1e-5) * Real(2000) ** (Real(k % 100) / 99)
        var ax = _turned()
        var body = _hull_of(Vec3(0, 0, 0, 0), ax, Vec3(0.3 + 0.2 * _rnd(), 0.3 + 0.2 * _rnd(), 0.3, 0))
        var n = _turned()[0]
        var corner = body[0].points[0]
        for p in body[0].points.items():
            if dot(p, n) > dot(corner, n):
                corner = p
        var at = corner + n * gap
        var along = normalize(cross(n, _turned()[1]))
        var side = cross(n, along)
        var tri = ConvexPoly[3]()
        tri.add(at - along * (size * (0.55 + 0.45 * _rnd())))
        tri.add(at + along * (size * (0.55 + 0.45 * _rnd())))
        tri.add(at + (side + n * (0.5 + 0.5 * _rnd())) * (size * (0.55 + 0.45 * _rnd())))
        var face = normalize(cross(tri.points[1] - tri.points[0], tri.points[2] - tri.points[0]))
        if dot(face, at) > 0:
            face = -face  # as `contact_gen` turns it: the box is in front
        out[0] += 1
        var m = hull_manifold(body[0], tri, body[1], [face[0], face[1], face[2]], 0.03)
        if not m.hit:
            out[1] += 1
            continue
        out[2] = max(out[2], Float64(abs(_deepest(m) + gap) - 0.05 * gap))
        var top = Real.min
        var low = Real.max
        for p in body[0].points.items():
            top = max(top, dot(p, m.normal))
        for p in tri.points.items():
            low = min(low, dot(p, m.normal))
        out[3] = max(out[3], Float64(gap - (low - top) - 0.05 * gap))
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
        return (h.world(c, x, y, z), h.world_normals(x, y, z).to_list())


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
            for p in a[0].points.items():
                mid = mid + p
            mid = mid / Real(len(a[0].points))
            if dot(mid - b[0].points[0], Vec3(b[1][0], b[1][1], b[1][2], 0)) < 0:
                for k in range(3):
                    b[1][k] = -b[1][k]
        if not convex_distance(a[0].points.items(), 0, b[0].points.items(), 0).overlap:
            continue
        var way = _least_overlap(a[0].points.to_list(), b[0].points.to_list())
        if way < 1e-4:
            continue
        out[0] += 1
        var m = hull_manifold(a[0], b[0], a[1], b[1], 0.02)
        if not m.hit:
            out[1] += 1
            continue
        var deep = _deepest(m)
        var moved = List[Vec3]()
        for p in b[0].points.items():
            moved.append(p + m.normal * (deep * Real(1.11) + 1e-3))
        if convex_distance(a[0].points.items(), 0, moved, 0).overlap:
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


# ------------------------------------------------------------------- RIDGE
def case_ridge(ridge_first: Bool) -> List[Int]:
    """A slab dropped at random on the ridge of a roof, 0.5 to 3 mm in: how many poses, and in how many of them an end
    of the stretch of ridge under the slab has no contact point within 1 cm."""
    seed(282)
    var ridge = HullShape([-0.5, 0, 0, 0.5, 0, 0, -0.5, -0.4, -0.4, 0.5, -0.4, -0.4, -0.5, -0.4, 0.4, 0.5, -0.4, 0.4])
    var half = Vec3(0.3, 0.05, 0.2, 0)
    var slab = HullShape.box(half)
    var x = Vec3(1, 0, 0, 0)
    var y = Vec3(0, 1, 0, 0)
    var z = Vec3(0, 0, 1, 0)
    var roof = ridge.world(Vec3(0, 0, 0, 0), x, y, z)
    var roof_faces = ridge.world_normals(x, y, z).to_list()
    var tried = 0
    var short = 0
    for _ in range(2000):
        var q = Quat.from_axis_angle(y, _rnd() * 0.6) * Quat.from_axis_angle(x, _rnd() * 0.05) * Quat.from_axis_angle(z, _rnd() * 0.02)
        var ax = [q.rotate(x), q.rotate(y), q.rotate(z)]
        var at = Vec3(_rnd() * 0.6, 0, _rnd() * 0.1, 0)
        var lo = Real(-0.5)
        var hi = Real(0.5)
        for c in [0, 2]:
            var m = dot(at, ax[c])
            var u = (m - half[c]) / ax[c][0]
            var v = (m + half[c]) / ax[c][0]
            lo = max(lo, min(u, v))
            hi = min(hi, max(u, v))
        if hi - lo < 0.1:
            continue
        tried += 1
        var ya = (dot(x * lo - at, ax[1]) + half[1]) / ax[1][1]
        var yb = (dot(x * hi - at, ax[1]) + half[1]) / ax[1][1]
        at[1] = max(ya, yb) - (0.00175 + _rnd() * 0.00125)
        var body = slab.world(at, ax[0], ax[1], ax[2])
        var faces = slab.world_normals(ax[0], ax[1], ax[2]).to_list()
        var m = hull_manifold(roof, body, roof_faces, faces, 0.03) if ridge_first else hull_manifold(
            body, roof, faces, roof_faces, 0.03
        )
        var near_lo = Real.max
        var near_hi = Real.max
        for k in range(m.count):
            near_lo = min(near_lo, abs(m.points[k][0] - lo))
            near_hi = min(near_hi, abs(m.points[k][0] - hi))
        short += Int(max(near_lo, near_hi) > 0.01)
    return [tried, short]


def _ridge(mut s: Suite):
    for first in [False, True]:
        var r = case_ridge(first)
        var who = "ridge first" if first else "slab first"
        print("  slab on a ridge,", who, ":", r[1], "of", r[0], "without a point at an end")
        s.check(r[0] > 1000 and r[1] == 0, "a slab on a ridge has a point at both ends of it, " + who)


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

    for size in [Real(1), 8, 34]:
        var d = case_near_edge(size)
        print("  a corner 0.01 .. 20 mm from the edge of a triangle of", size, "m: pairs", d[0], "missed", d[1], "| depth off by", d[2], "apart along the normal, less by", d[3])
        s.check(d[1] == 0 and d[2] < 1e-4 and d[3] < 1e-4, "a corner near the edge of a triangle of " + String(Int(size)) + " m: the depth is minus the gap, and the normal keeps them that far apart")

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


# ------------------------------------------------------------------ ACROSS
def case_across(triangle: Bool, moved: Real) -> List[Float64]:
    """400 plates that lie across the edge of a floor (a slab, or one triangle of a floor cut in two), leaning by 0.01 to
    0.6 degrees, their lowest corner up to 1 mm deep, and that corner often beside the floor. The plates' corners are
    moved by up to `moved`, so that their lower side is two facets: [contacts, corners that touch the floor and are not
    in the contact, contacts of fewer than three points, worst error of a depth (m)]."""
    seed(17)
    var out: List[Float64] = [0, 0, 0, 0]
    var floor = _hull_of(Vec3(15, -0.5, 0, 0), [Vec3(1, 0, 0, 0), Vec3(0, 1, 0, 0), Vec3(0, 0, 1, 0)], Vec3(15, 0.5, 15, 0))
    if triangle:
        var half = ConvexPoly[3]()
        half.add(Vec3(0, 0, -30, 0))
        half.add(Vec3(0, 0, 30, 0))
        half.add(Vec3(30, 0, 0, 0))
        var up: List[Real] = [0, 1, 0]
        floor = (half^, up^)
    while out[0] < 400:
        var h = Vec3(0.3 + 0.1 * _rnd(), 0.02, 0.3 + 0.1 * _rnd(), 0)
        var flat = List[Real]()
        for k in [(-1, -1, -1), (1, -1, -1), (1, -1, 1), (-1, -1, 1), (-1, 1, -1), (1, 1, -1), (1, 1, 1), (-1, 1, 1)]:
            flat.append(h[0] * Real(k[0]) + moved * _rnd())
            flat.append(h[1] * Real(k[1]) + moved * _rnd())
            flat.append(h[2] * Real(k[2]) + moved * _rnd())
        var lean = normalize(Vec3(_rnd(), 0, _rnd(), 0))
        var q = Quat.from_axis_angle(lean, Real(1.75e-4) * Real(60) ** ((_rnd() + 1) / 2)) * Quat.from_axis_angle(Vec3(0, 1, 0, 0), Real(3.14159) * _rnd())
        var at = Vec3(0.2 * _rnd(), 0, 0.2 * _rnd(), 0)
        var face = List[Vec3]()  # the corners of the lower side
        for k in range(4):
            face.append(at + q.rotate(Vec3(flat[3 * k], flat[3 * k + 1], flat[3 * k + 2], 0)))
        var up = -min(face[0][1], min(face[1][1], min(face[2][1], face[3][1]))) - Real(1e-3) * (_rnd() + 1) / 2
        at[1] = up
        for k in range(4):
            face[k][1] += up
        # what of it is over the floor
        var over = List[Vec3]()
        for k in range(4):
            var a = face[k]
            var b = face[(k + 1) % 4]
            if a[0] >= 0:
                over.append(a)
            if (a[0] >= 0) != (b[0] >= 0):
                over.append(a + (b - a) * (a[0] / (a[0] - b[0])))
        var area = Real(0)
        for k in range(1, len(over) - 1):
            area += abs(cross(over[k] - over[0], over[k + 1] - over[0])[1]) / 2
        if area < 0.01 or min(face[0][0], min(face[1][0], min(face[2][0], face[3][0]))) >= 0:
            continue  # a sliver over the floor, or all of the plate
        out[0] += 1
        var hull = HullShape(flat)
        var ax: Axes3 = [q.rotate(Vec3(1, 0, 0, 0)), q.rotate(Vec3(0, 1, 0, 0)), q.rotate(Vec3(0, 0, 1, 0))]
        var plate = hull.world(at, ax[0], ax[1], ax[2])
        var faces = hull.world_normals(ax[0], ax[1], ax[2]).to_list()
        var m = hull_manifold(plate, floor[0], faces, floor[1], 0.02)
        out[2] += Float64(Int(not m.hit or m.count < 3))
        for k in range(m.count if m.hit else 0):
            # the height of the plate's lower side there: the highest of its facets' planes
            var low = Real(-1e30)
            for f in range(len(faces) // 3):
                var n = Vec3(faces[3 * f], faces[3 * f + 1], faces[3 * f + 2], 0)
                if n[1] > -0.5:
                    continue
                var level = dot(plate.points[0], n)
                for p in plate.points.items():
                    level = max(level, dot(p, n))
                low = max(low, m.points[k][1] + (level - dot(m.points[k], n)) / n[1])
            out[3] = max(out[3], abs(Float64(m.depths[k] + low)))
        for p in face:
            if p[0] < 1e-4 or p[1] > -1e-5:
                continue
            var found = False
            for k in range(m.count if m.hit else 0):
                found = found or length(m.points[k] - Vec3(p[0], 0, p[2], 0)) < 2e-3
            out[1] += Float64(Int(not found))
    return out^


def _across(mut s: Suite) raises:
    for moved in [0.0, 5e-4, 2e-3, 6e-3]:
        for triangle in [False, True]:
            var what = String("a triangle of a floor cut in two" if triangle else "a slab")
            if moved > 0:
                what += ", corners moved by up to " + String(moved * 1000) + " mm"
            var a = case_across(triangle, Real(moved))
            print("  plates across the edge of", what, ": contacts", a[0], "| corners that touch and are missing", a[1], "| fewer than three points", a[2], "| worst depth error", a[3])
            s.check(a[1] == 0, "every corner that touches is in the contact: " + what)
            s.check(a[2] == 0, "a plate across the edge is held at three points or more: " + what)
            # corners up to 0.2 mm off a facet's plane are on it (`collision/hull.mojo`)
            s.check(a[3] < (1e-5 if moved == 0 else 2.1e-4), "each depth is the height below the plate: " + what)


# ------------------------------------------------------------------- FACES
def case_count(corners: Int, gap: Real, floor_first: Bool) -> Int:
    """A cube on its side (4 `corners`), an edge (2) or a corner (1), `gap` above a slab, turned about the upright in 100
    ways: the contacts that do not have one point at each of those corners and no other."""
    seed(41)
    var h = Vec3(0.25, 0.25, 0.25, 0)
    var floor = _hull_of(Vec3(0.1, -0.5, 0.2, 0), [Vec3(1, 0, 0, 0), Vec3(0, 1, 0, 0), Vec3(0, 0, 1, 0)], Vec3(5, 0.5, 5, 0))
    var wrong = 0
    for _ in range(100):
        var q = Quat.from_axis_angle(Vec3(0, 1, 0, 0), Real(3.14159) * _rnd())
        if corners == 2:
            q = q * Quat.from_axis_angle(Vec3(0, 0, 1, 0), 0.7853982)
        elif corners == 1:
            q = q * Quat.from_axis_angle(normalize(Vec3(1, 0, -1, 0)), 2.1862760)
        var ax: Axes3 = [q.rotate(Vec3(1, 0, 0, 0)), q.rotate(Vec3(0, 1, 0, 0)), q.rotate(Vec3(0, 0, 1, 0))]
        var high = (abs(ax[0][1]) + abs(ax[1][1]) + abs(ax[2][1])) * 0.25
        var cube = _hull_of(Vec3(0, high + gap, 0, 0), ax, h)
        var m = hull_manifold(floor[0], cube[0], floor[1], cube[1], 0.02) if floor_first else hull_manifold(cube[0], floor[0], cube[1], floor[1], 0.02)
        var right = m.hit and m.count == corners
        for p in cube[0].points.items():
            if p[1] > gap + 1e-4:
                continue
            var at = 0
            for k in range(m.count if m.hit else 0):
                var d = m.points[k] - p
                at += Int(d[0] * d[0] + d[2] * d[2] < 1e-10 and abs(m.depths[k] + gap) < 1e-6)
            right = right and at == 1
        wrong += Int(not right)
    return wrong


def case_piece(gap: Real, corner: Bool) -> Int:
    """200 plates of 2 m, `gap` above a triangle of 0.2 m that is a piece of a flat floor (cuts on all three sides) and
    leaning by up to 0.06 degrees; over its middle is the plate's middle, or one of the plate's corners: the contacts
    that are not empty, or are not that corner alone."""
    seed(43)
    var wrong = 0
    for _ in range(200):
        var q = Quat.from_axis_angle(normalize(Vec3(_rnd(), 0, _rnd(), 0)), Real(1e-3) * _rnd()) * Quat.from_axis_angle(
            Vec3(0, 1, 0, 0), Real(3.14159) * _rnd()
        )
        var ax: Axes3 = [q.rotate(Vec3(1, 0, 0, 0)), q.rotate(Vec3(0, 1, 0, 0)), q.rotate(Vec3(0, 0, 1, 0))]
        var out = ax[0] + ax[2] if corner else Vec3(0, 0, 0, 0)
        var plate = _hull_of(Vec3(0, gap, 0, 0) + ax[1] * 0.05 - out, ax, Vec3(1, 0.05, 1, 0))
        var turn = Real(3.14159) * _rnd()
        var tri = ConvexPoly[3]()
        for k in range(3):
            var a = turn + Real(2.0943951) * Real(k)
            tri.add(Vec3(0.12 * cos(a), 0, 0.12 * sin(a), 0))
        var m = hull_manifold(plate[0], tri, plate[1], [0, 1, 0], 0.02, Approach(), 7)
        if corner:
            wrong += Int(not m.hit or m.count != 1 or length(m.points[0]) > 1e-5 or abs(m.depths[0] + gap) > 1e-6)
        else:
            wrong += Int(m.hit)
    return wrong


def _count(mut s: Suite) raises:
    for gap in [Real(-0.001), 0, 0.001, 0.015]:
        for corners in [4, 2, 1]:
            for floor_first in [False, True]:
                var what = String(corners) + " corners down, " + String(gap * 1000) + " mm up" + (", floor first" if floor_first else "")
                s.eqi(case_count(corners, gap, floor_first), 0, "one point per corner: a cube with " + what)
        s.eqi(case_piece(gap, False), 0, "no contact with a piece of floor inside the outline, " + String(gap * 1000) + " mm up")
        s.eqi(case_piece(gap, True), 0, "the corner alone over a piece of floor, " + String(gap * 1000) + " mm up")


def _random_points(corners: Int, moved: Real, size: Real) -> List[Real]:
    """The corners of a cube of half `size`, each coordinate moved by up to `moved`; or, for `corners` > 8, that many
    points on a ball of radius `size`."""
    var v = List[Real]()
    if corners == 8:
        for k in range(24):
            v.append((size if (k // 3 >> (k % 3)) & 1 == 1 else -size) + moved * _rnd())
        return v^
    while len(v) < 3 * corners:
        var p = Vec3(_rnd(), _rnd(), _rnd(), 0)
        if length(p) > 0.3 and length(p) < 1:
            p = p * (size / length(p))
            for k in range(3):
                v.append(p[k])
    return v^


def case_fast(kind: Int, triangle: Bool, body_first: Bool, far: Real) -> List[Float64]:
    """Bodies 0.2 m wide that fly at a slab or a triangle, `far` in the step, and meet it after 0.1 .. 0.9 of that: a cube
    with a face ahead (kind 0), a cube turned any way (1), a cube with its corners moved by up to 6 cm (2). [contacts,
    points where the body has one of its corners more ahead than beside, faces ahead without all their four corners]."""
    seed(17846)
    var out: List[Float64] = [0, 0, 0]
    var n = Vec3(0, -1, 0, 0)  # the way it flies
    for _ in range(200):
        var ax = _turned()
        if kind == 0:
            var a = _rnd() * 3
            ax[0] = Vec3(cos(a), 0, sin(a), 0)
            ax[1] = Vec3(0, 1, 0, 0)
            ax[2] = Vec3(-sin(a), 0, cos(a), 0)
        var shape = HullShape(_random_points(8, Real(0.06) if kind == 2 else 0, 0.1))
        var c = Vec3(_rnd(), 0, _rnd(), 0) * 0.3
        var low = Real.max
        for p in shape.world(c, ax[0], ax[1], ax[2]).points.items():
            low = min(low, p[1])
        c[1] = far * (0.5 + 0.4 * _rnd()) - low
        var body = shape.world(c, ax[0], ax[1], ax[2])
        var faces = shape.world_normals(ax[0], ax[1], ax[2]).to_list()
        var floor = ConvexPoly[3]()
        var up: List[Real] = [0, 1, 0]
        if triangle:
            floor.add(Vec3(-9, 0, -9, 0))
            floor.add(Vec3(0, 0, 9, 0))
            floor.add(Vec3(9, 0, -9, 0))
        else:
            var slab = HullShape.box(Vec3(2, 0.5, 2, 0))
            floor = slab.world(Vec3(0, -0.5, 0, 0), Vec3(1, 0, 0, 0), Vec3(0, 1, 0, 0), Vec3(0, 0, 1, 0))
            up = slab.world_normals(Vec3(1, 0, 0, 0), Vec3(0, 1, 0, 0), Vec3(0, 0, 1, 0)).to_list()
        var way = Approach(StepMotion(c, n * far, Vec3(0, 0, 0, 0)))
        var m = hull_manifold(body, floor, faces, up, far, way) if body_first else hull_manifold(floor, body, up, faces, far, way.reversed())
        out[0] += Float64(m.count)
        var ahead = 0
        for k in range(m.count):
            var x = m.points[k] + m.normal * m.depths[k] if body_first else m.points[k]
            var hidden = False
            for p in body.points.items():
                var e = p - x
                hidden = hidden or (dot(e, n) > 1e-3 and 2 * dot(e, n) * dot(e, n) > dot(e, e) * 1.001)
            out[1] += Float64(Int(hidden))
            if not hidden:
                ahead += 1
        if kind == 0:
            out[2] += Float64(Int(ahead != 4))
    return out^


def _fast(mut s: Suite) raises:
    var names: List[String] = ["cubes with a face ahead", "cubes turned any way", "cubes with their corners moved by up to 6 cm"]
    for kind in range(3):
        for far in [Real(0.1), 0.5, 2, 160]:
            var sum: List[Float64] = [0, 0, 0]
            for how in range(4):
                var c = case_fast(kind, how % 2 == 0, how < 2, far)
                for k in range(3):
                    sum[k] += c[k]
            print("  " + names[kind], "that move", far, "m in the step: contact points", sum[0], "behind another corner", sum[1], "faces that miss a corner", sum[2])
            s.check(sum[0] > 800 and sum[1] == 0 and sum[2] == 0, names[kind] + " that move " + String(far) + " m in the step touch with the corners ahead")


def case_faces(corners: Int, moved: Real, size: Real = 0.25) -> List[Float64]:
    """64 random hulls: [facets, facets with a corner more than 0.2 mm off every face in the hull's list, corners the
    hull no longer has, largest error of the volume in %]. The facets are found in Float64: three points with all the
    others on one side."""
    seed(326)
    var out: List[Float64] = [0, 0, 0, 0]
    for _ in range(64):
        var flat = _random_points(corners, moved, size)
        var p = List[SIMD[DType.float64, 4]]()
        var mid = SIMD[DType.float64, 4](0)
        for i in range(corners):
            p.append(SIMD[DType.float64, 4](Float64(flat[3 * i]), Float64(flat[3 * i + 1]), Float64(flat[3 * i + 2]), 0))
            mid += p[i] / Float64(corners)
        var h = HullShape(flat.copy())
        var volume = Float64(0)
        var is_corner = List[Bool](length=corners, fill=False)
        for i in range(corners):
            for j in range(i + 1, corners):
                for k in range(j + 1, corners):
                    var a = p[j] - p[i]
                    var b = p[k] - p[i]
                    var n = SIMD[DType.float64, 4](a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0], 0)
                    if (n * (p[i] - mid)).reduce_add() < 0:
                        n = -n
                    var outside = False
                    for q in range(corners):
                        if q != i and q != j and q != k and (n * (p[q] - p[i])).reduce_add() > 0:
                            outside = True
                            break
                    if outside:
                        continue
                    out[0] += 1
                    volume += (n * (p[i] - mid)).reduce_add() / 6
                    var on_a_face = False
                    for f in range(h.nf()):
                        var off = Real(0)
                        for q in [i, j, k]:
                            off = max(off, abs(h.face_offset(f) - dot(h.face(f), Vec3(flat[3 * q], flat[3 * q + 1], flat[3 * q + 2], 0))))
                        on_a_face = on_a_face or off < 2e-4
                    out[1] += Float64(Int(not on_a_face))
                    for q in [i, j, k]:
                        is_corner[q] = True
        for i in range(corners):
            var found = not is_corner[i]
            for q in range(h.nv()):
                found = found or length(h.vert(q) - Vec3(flat[3 * i], flat[3 * i + 1], flat[3 * i + 2], 0)) < 1e-6
            out[2] += Float64(Int(not found))
        out[3] = max(out[3], 100 * abs(Float64(hull_mass(flat, 1)[0]) / volume - 1))
    return out^


def _faces(mut s: Suite) raises:
    for c in [(8, 1e-5), (8, 1e-4), (8, 1e-3), (8, 3e-3), (8, 1e-2), (8, 3e-2), (8, 6e-2), (14, 0.0), (20, 0.0), (40, 0.0)]:
        var f = case_faces(c[0], Real(c[1]))
        var what = String("cubes with their corners moved by up to ") + String(c[1]) if c[0] == 8 else String("balls of ") + String(c[0]) + " corners"
        print("  64", what, ": facets", f[0], "not in the face list", f[1], "corners dropped", f[2], "| volume off by", f[3], "%")
        s.check(f[1] == 0 and f[2] == 0, what + ": every facet is in the face list, no corner is dropped")
        s.check(f[3] < 0.1, what + ": the volume is that of the facets (0.1 %)")
    var small = case_faces(8, Real(1e-3), Real(0.01))
    print("  64 cubes of 2 cm with their corners moved by up to 1 mm: facets", small[0], "not in the face list", small[1], "corners dropped", small[2], "| volume off by", small[3], "%")
    s.check(small[1] == 0 and small[2] == 0 and small[3] < 1, "cubes of 2 cm: every facet, no corner dropped, the volume (1 %)")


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
    _ridge(s)
    _across(s)
    _count(s)
    _fast(s)
    _faces(s)

    s.finish()
