"""Convex-hull contact: arbitrary convex shapes in the production solver.

Until now `ContactScene6` could only collide boxes, spheres and capsules: an
arbitrary convex shape had no way into the solver at all. This is that path.

It is not `geometry/quickhull.mojo` — that one is 2D, and it was the engine's
own example of an unwired capability. It now has a production entry point of
its own (`SATNarrowPhase.add_cloud`), and `_prune_interior` below is the
equivalent service on this 3D path: both let a caller hand over an unordered
point cloud instead of an already-correct convex shape.

A contact is a normal, a depth and a PATCH: a single-point manifold makes a
resting box jitter and topple, because there is no torque resisting rotation
about the contact. `hull_manifold` finds them in three steps:

  1. The face normal of either hull along which they overlap least, or are
     farthest apart (SAT over the faces). Farther than the margin: a miss.
  2. The shortest way out over ALL directions: EPA when they overlap
     (`geometry/epa.mojo`), the closest pair of points when they do not
     (`geometry/gjk_distance.mojo`). Two hulls may well meet edge across edge
     or corner to corner, and the normal is then that of no face (#326).
  3. If the face axis is as good, the two faces along it are clipped against
     each other (Sutherland-Hodgman) and the surviving polygon is the patch.
     If it is not, or the clip lost the point that touches, the contact is
     where step 2 found it: one point, or two where parallel edges meet.

Box3D (`b3CollideHulls`: face SAT, edge SAT, the edge contact when it is
clearly better than what the clip left), Jolt (ManifoldBetweenTwoFaces: the
GJK / EPA point when the clip is empty) and parry (GJK / EPA point beside the
clip) make the same choice.

Face extraction by support rather than by stored adjacency is what lets this
work on a bare vertex cloud: no face list, no winding, no half-edge structure —
which is also why it degrades gracefully on the degenerate hulls (coplanar,
collinear, single point) that `test_hull` exercises.
"""

from std.math import sqrt
from geometry.vec import WorldType, Real, Vec3, dot, length, normalize, cross
from geometry.gjk import ConvexPoly, gjk_query
from geometry.gjk_distance import convex_distance
from geometry.epa import epa3
from .manifold import ContactManifold, spread4

comptime _FACE_EPS: Real = 1e-3  # support-face membership tolerance
comptime _MAX_FACE = 16  # vertices kept per support face
comptime _SAME_DEPTH: Real = 1e-4  # depths this close are equal (EPA stops within it) ...
comptime _SAME_SHARE: Real = 0.05  # ... or this close as a share: a face beats an edge that is no better (more points)


struct HullShape(Copyable, Movable, Deinitable):
    """Convex hull: LOCAL-frame vertices plus its face normals, stored FLAT.

    Both lists are `List[Real]` with stride 3, and so is the CONSTRUCTOR
    ARGUMENT, because on this nightly a `List[Vec3]` silently loses data the
    moment it crosses a function boundary. Reduced to a probe: build eight
    vertices, return the list, pass it to another function, copy it out — the
    last two elements come back as copies of earlier ones. It reproduces with
    `for ref` and with indexing, borrowed and `var`-owned alike, at a
    pre-reserved capacity so no reallocation is involved; only reading the list
    inside the function that built it, or passing it as an unbound rvalue,
    gives the right answer. That is a miscompile, not a lifetime mistake.

    The visible damage was a box that reported 5 face normals instead of 6, a
    resting hull that sank through the floor, and a crash once several hulls
    were alive. The engine already had the rule that would have prevented it —
    "never put a width-3 vector in a reallocating slot" (`geometry/mat.mojo`) —
    and this module is the evidence that it has to extend to the API, not just
    to storage: struct-wrapping the element (the `SkinVert` mitigation) fixed
    the teardown crash but left the data corruption in place. So no `List[Vec3]`
    is passed, returned or stored anywhere on this path.

    The faces are the reason this is a hull and not just a point cloud. GJK
    needs only `support()`, so detection works on a bare cloud — but building a
    contact PATCH needs the plane the bodies are flat against, and EPA's normal
    carries only its polytope's resolution (~1.4 deg on a box-box face
    contact). Over a 60-unit floor that tilt moves the far vertices 0.74 off
    the extreme, no tolerance recovers the face, and the patch collapses to one
    point — under a resting box, that is what makes it sink and topple.

    Faces are therefore enumerated ONCE, at construction: every vertex triple
    whose plane has all other vertices on one side. O(V^3), which is why it
    lives here and not in `hull_manifold`."""

    var v: List[Real]  # vertices, stride 3
    var f: List[Real]  # outward face normals, stride 3
    # Per-face plane offset (max vertex projection along that face's own
    # normal), aligned 1:1 with `f`/`face(i)` -- the exact local-frame plane
    # equation `dot(p, face(i)) <= face_offset(i)` for a point inside the
    # hull. Captured for free in `_build_faces` (it already computes this
    # value to test face membership); used by 17.0f's soft-particle-vs-hull
    # SAT query (`ColliderSet.soft_particle_contact`, F4b) so that query
    # never has to re-scan every vertex per face per particle per step.
    var fo: List[Real]
    # ROADMAP 17.52: > 0 marks a tessellated cylinder of this radius about
    # local Y (half length = the hull's half extent in y). Its side contacts
    # use the capsule treatment (`ColliderSet.pair_manifold`, the round
    # anchors of `physics.contact6.round_core`), so it rolls like a cylinder
    # rather than like the polygon it is tessellated as.
    var round_r: Real

    def __init__(out self, verts: List[Real]):
        """`verts` is FLAT: x, y, z per vertex. Not `List[Vec3]` — see above."""
        self.v = List[Real](capacity=len(verts))
        for i in range(len(verts)):
            self.v.append(verts[i])
        self.f = List[Real](capacity=96)
        self.fo = List[Real](capacity=32)
        self.round_r = 0
        self._build_faces()
        self._prune_interior()

    def nv(self) -> Int:
        return len(self.v) // 3

    def vert(self, i: Int) -> Vec3:
        return Vec3(self.v[3 * i], self.v[3 * i + 1], self.v[3 * i + 2], 0)

    def nf(self) -> Int:
        return len(self.f) // 3

    def face(self, i: Int) -> Vec3:
        return Vec3(self.f[3 * i], self.f[3 * i + 1], self.f[3 * i + 2], 0)

    def face_offset(self, i: Int) -> Real:
        """`d` in the plane equation `dot(p, face(i)) <= d` (local frame)."""
        return self.fo[i]

    def _build_faces(mut self):
        var n = self.nv()
        if n < 4:
            return  # degenerate hull: no faces, the cloud path handles it
        var cen = Vec3(0, 0, 0, 0)
        for i in range(n):
            cen = cen + self.vert(i)
        cen = cen / Real(n)
        for i in range(n):
            for j in range(i + 1, n):
                for k in range(j + 1, n):
                    var e1 = self.vert(j) - self.vert(i)
                    var e2 = self.vert(k) - self.vert(i)
                    var c = Vec3(
                        e1[1] * e2[2] - e1[2] * e2[1],
                        e1[2] * e2[0] - e1[0] * e2[2],
                        e1[0] * e2[1] - e1[1] * e2[0],
                        0,
                    )
                    var cl = length(c)
                    if cl < 1e-9:
                        continue  # collinear triple
                    var nrm = c / cl
                    if dot(nrm, self.vert(i) - cen) < 0:
                        nrm = -nrm  # orient outward
                    var d = dot(nrm, self.vert(i))
                    var is_face = True
                    for m2 in range(n):
                        if dot(nrm, self.vert(m2)) > d + 1e-5:
                            is_face = False
                            break
                    if not is_face:
                        continue
                    var seen = False
                    for q in range(self.nf()):
                        if dot(self.face(q), nrm) > 0.999:
                            seen = True
                            break
                    if not seen and len(self.f) < 90:
                        self.f.append(nrm[0])
                        self.f.append(nrm[1])
                        self.f.append(nrm[2])
                        self.fo.append(d)

    def _prune_interior(mut self):
        """Drop vertices that lie strictly inside the hull.

        The input is allowed to be a raw point cloud — sampled, scanned, or a
        mesh's whole vertex list — and interior points cost real time later:
        every support query and every SAT axis scans all of them, once per pair
        per step, forever. They are found for free here, since a vertex is on
        the surface exactly when it touches at least one of the faces already
        enumerated. This is the 3D counterpart of what `convex_hull_2d` does
        for the 2D SAT path, done from the faces instead of by divide and
        conquer, because the faces are already in hand."""
        var nf = self.nf()
        var n = self.nv()
        if nf == 0 or n == 0:
            return  # degenerate: no surface to be inside of
        var kept = List[Real](capacity=len(self.v))
        for i in range(n):
            var on_surface = False
            for q in range(nf):
                var nq = self.face(q)
                var d = dot(nq, self.vert(0))
                for k in range(1, n):
                    var t = dot(nq, self.vert(k))
                    if t > d:
                        d = t
                if dot(nq, self.vert(i)) >= d - 1e-5:
                    on_surface = True
                    break
            if on_surface:
                kept.append(self.v[3 * i])
                kept.append(self.v[3 * i + 1])
                kept.append(self.v[3 * i + 2])
        self.v = kept^

    @staticmethod
    def box(half: Vec3) -> Self:
        var v = List[Real](capacity=24)
        for sx in range(2):
            for sy in range(2):
                for sz in range(2):
                    v.append(half[0] * (Real(1) if sx == 1 else Real(-1)))
                    v.append(half[1] * (Real(1) if sy == 1 else Real(-1)))
                    v.append(half[2] * (Real(1) if sz == 1 else Real(-1)))
        return Self(v)

    @staticmethod
    def box_world(half: Vec3, pos: Vec3, ax0: Vec3, ax1: Vec3, ax2: Vec3) -> ConvexPoly[3]:
        """`HullShape.box(half).world(pos, ax0, ax1, ax2)` without building the hull's faces: `world` reads only
        the vertices, and a box keeps all eight, in the order `box` lists them (sx, sy, sz). Same arithmetic,
        so the same bits; `test_hull` checks it against the hull for random boxes."""
        var p = ConvexPoly[3]()
        for sx in range(2):
            for sy in range(2):
                for sz in range(2):
                    var w = Vec3(
                        half[0] * (Real(1) if sx == 1 else Real(-1)),
                        half[1] * (Real(1) if sy == 1 else Real(-1)),
                        half[2] * (Real(1) if sz == 1 else Real(-1)),
                        0,
                    )
                    p.add(pos + ax0 * w[0] + ax1 * w[1] + ax2 * w[2])
        return p^

    @staticmethod
    def box_world_normals(half: Vec3, ax0: Vec3, ax1: Vec3, ax2: Vec3) -> List[Real]:
        """`HullShape.box(half).world_normals(ax0, ax1, ax2)` without the O(n^3) face search. For a box whose half
        extents are all >= 1e-3, `_build_faces` accepts exactly the six face planes, first from the vertex
        triples (0,1,2) -x, (0,1,4) -y, (0,2,4) -z, (1,3,5) +z, (2,3,6) +y, (4,5,6) +x (vertex index
        4 sx + 2 sy + sz); each normal is computed here from that triple with the same expressions. Smaller
        boxes take the hull path: there the absolute tolerances (1e-9, 1e-5) are within reach of the
        geometry. `test_hull` checks the two against each other."""
        if half[0] < 1e-3 or half[1] < 1e-3 or half[2] < 1e-3:
            return HullShape.box(half).world_normals(ax0, ax1, ax2)
        var v = List[Vec3](capacity=8)
        var cen = Vec3(0, 0, 0, 0)
        for sx in range(2):
            for sy in range(2):
                for sz in range(2):
                    var w = Vec3(
                        half[0] * (Real(1) if sx == 1 else Real(-1)),
                        half[1] * (Real(1) if sy == 1 else Real(-1)),
                        half[2] * (Real(1) if sz == 1 else Real(-1)),
                        0,
                    )
                    v.append(w)
                    cen = cen + w
        cen = cen / Real(8)
        var out = List[Real](capacity=18)
        comptime TRIPLES = (0, 1, 2, 0, 1, 4, 0, 2, 4, 1, 3, 5, 2, 3, 6, 4, 5, 6)
        comptime for f in range(6):
            var vi = v[TRIPLES[3 * f]]
            var e1 = v[TRIPLES[3 * f + 1]] - vi
            var e2 = v[TRIPLES[3 * f + 2]] - vi
            var c = Vec3(
                e1[1] * e2[2] - e1[2] * e2[1],
                e1[2] * e2[0] - e1[0] * e2[2],
                e1[0] * e2[1] - e1[1] * e2[0],
                0,
            )
            var nrm = c / length(c)
            if dot(nrm, vi - cen) < 0:
                nrm = -nrm
            var r = ax0 * nrm[0] + ax1 * nrm[1] + ax2 * nrm[2]
            out.append(r[0])
            out.append(r[1])
            out.append(r[2])
        return out^

    def world(self, pos: Vec3, ax0: Vec3, ax1: Vec3, ax2: Vec3) -> ConvexPoly[3]:
        var p = ConvexPoly[3]()
        for i in range(self.nv()):
            var w = self.vert(i)
            p.add(pos + ax0 * w[0] + ax1 * w[1] + ax2 * w[2])
        return p^

    def world_normals(self, ax0: Vec3, ax1: Vec3, ax2: Vec3) -> List[Real]:
        """World face normals, flat (stride 3)."""
        var out = List[Real](capacity=len(self.f))
        for i in range(self.nf()):
            var w = self.face(i)
            var r = ax0 * w[0] + ax1 * w[1] + ax2 * w[2]
            out.append(r[0])
            out.append(r[1])
            out.append(r[2])
        return out^


def _at(v: List[Real], i: Int) -> Vec3:
    return Vec3(v[3 * i], v[3 * i + 1], v[3 * i + 2], 0)


def _push(mut v: List[Real], p: Vec3):
    v.append(p[0])
    v.append(p[1])
    v.append(p[2])


def _basis(n: Vec3) -> Tuple[Vec3, Vec3]:
    """Any orthonormal pair spanning the plane perpendicular to `n`.

    A deliberately different variant from `geometry.vec.tangent_basis`: this
    one only needs *some* orthonormal pair (its callers don't care which),
    uses a different seed threshold (0.7, not 0.9) and cross operand order
    (`cross(n, x)`, not `cross(x, n)`), so unifying it with the canonical
    `tangent_basis` would flip signs / change the branch point for callers
    whose output is in the golden test log. Kept separate per audit F8's own
    resolution rule; built from the shared `cross` primitive instead of a
    third hand-inlined copy of the formula."""
    var a = Vec3(1, 0, 0, 0)
    if abs(n[0]) > 0.7:
        a = Vec3(0, 1, 0, 0)
    var t1 = normalize(cross(n, a))
    var t2 = cross(n, t1)
    return (t1, t2)


def _best_normal(faces: List[Real], n: Vec3) -> Vec3:
    """The unit face normal in `faces` (flat, stride 3) closest to `n`; `n`
    itself when there are none."""
    var nf = len(faces) // 3
    if nf == 0:
        return n
    var bi = 0
    var bd = dot(_at(faces, 0), n)
    for i in range(1, nf):
        var d = dot(_at(faces, i), n)
        if d > bd:
            bd = d
            bi = i
    var f = _at(faces, bi)
    var fl = length(f)
    if fl < 1e-9:
        return n
    return f / fl


def _face_by_normal(p: ConvexPoly[3], faces: List[Real], n: Vec3) -> List[Real]:
    """Vertices of the face whose normal is closest to `n`, flat.

    Membership is measured along THAT FACE's own normal, not along `n`, which
    makes it independent of how far the body has tilted. Measuring along `n`
    with an absolute tolerance was an earlier bug: a resting box settles a
    fraction of a degree off axis, only its lowest vertex then falls inside the
    tolerance, and the patch collapses to a single point."""
    var out = List[Real](capacity=3 * _MAX_FACE)
    var np = len(p.points)
    if np == 0:
        return out^
    var nf = len(faces) // 3
    var f = n
    if nf > 0:
        var bi = 0
        var bd = dot(_at(faces, 0), n)
        for i in range(1, nf):
            var d = dot(_at(faces, i), n)
            if d > bd:
                bd = d
                bi = i
        f = _at(faces, bi)
    var fl = length(f)
    if fl < 1e-9:
        return out^
    f = f / fl
    var hi = dot(p.points[0], f)
    for i in range(1, np):
        var d = dot(p.points[i], f)
        if d > hi:
            hi = d
    for i in range(np):
        if dot(p.points[i], f) >= hi - _FACE_EPS and len(out) < 3 * _MAX_FACE:
            _push(out, p.points[i])
    return out^


def _order_ccw(mut pts: List[Real], t1: Vec3, t2: Vec3):
    """Sort a coplanar set into convex-polygon order by angle about its
    centroid. Valid because a convex body's support face IS convex."""
    from std.math import atan2

    var n = len(pts) // 3
    if n < 3:
        return
    var cx = Real(0)
    var cy = Real(0)
    for i in range(n):
        cx += dot(_at(pts, i), t1)
        cy += dot(_at(pts, i), t2)
    cx /= Real(n)
    cy /= Real(n)
    var ang = List[Real](capacity=n)
    for i in range(n):
        ang.append(
            Real(atan2(
                Float64(dot(_at(pts, i), t2) - cy),
                Float64(dot(_at(pts, i), t1) - cx),
            ))
        )
    for i in range(1, n):
        var ka = ang[i]
        var px = pts[3 * i]
        var py = pts[3 * i + 1]
        var pz = pts[3 * i + 2]
        var j = i - 1
        while j >= 0 and ang[j] > ka:
            ang[j + 1] = ang[j]
            pts[3 * (j + 1)] = pts[3 * j]
            pts[3 * (j + 1) + 1] = pts[3 * j + 1]
            pts[3 * (j + 1) + 2] = pts[3 * j + 2]
            j -= 1
        ang[j + 1] = ka
        pts[3 * (j + 1)] = px
        pts[3 * (j + 1) + 1] = py
        pts[3 * (j + 1) + 2] = pz


def _clip_poly(
    subject: List[Real], clipper: List[Real], t1: Vec3, t2: Vec3
) -> List[Real]:
    """Sutherland-Hodgman clip of `subject` against `clipper`, both projected
    into the (t1, t2) plane."""
    var out = List[Real](capacity=6 * _MAX_FACE)
    for i in range(len(subject)):
        out.append(subject[i])
    var m = len(clipper) // 3
    if m < 3:
        return out^
    var cu = Real(0)
    var cv = Real(0)
    for i in range(m):
        cu += dot(_at(clipper, i), t1)
        cv += dot(_at(clipper, i), t2)
    cu /= Real(m)
    cv /= Real(m)
    for e in range(m):
        var k = len(out) // 3
        if k == 0:
            return out^
        var a = _at(clipper, e)
        var b = _at(clipper, (e + 1) % m)
        var eu = dot(b - a, t1)
        var ev = dot(b - a, t2)
        var nu = -ev
        var nv = eu
        var off = nu * dot(a, t1) + nv * dot(a, t2)
        if nu * cu + nv * cv < off:  # orient the clipper's interior positive
            nu = -nu
            nv = -nv
            off = -off
        var kept = List[Real](capacity=6 * _MAX_FACE)
        for i in range(k):
            var cur = _at(out, i)
            var nxt = _at(out, (i + 1) % k)
            var dc = nu * dot(cur, t1) + nv * dot(cur, t2) - off
            var dn = nu * dot(nxt, t1) + nv * dot(nxt, t2) - off
            if dc >= 0:
                _push(kept, cur)
            if (dc >= 0) != (dn >= 0):
                var den = dc - dn
                var t = dc / den if abs(den) > 1e-12 else Real(0)
                _push(kept, cur + (nxt - cur) * t)
        out = kept^
    return out^


def _dedup(p: ConvexPoly[3]) -> ConvexPoly[3]:
    """Drop coincident vertices: EPA expands a polytope by adding support
    points, and duplicated vertices produce zero-area faces whose normals are
    undefined — which crashed the runtime on a hull listing its vertices
    twice."""
    var out = ConvexPoly[3]()
    for i in range(len(p.points)):
        var v = p.points[i]
        var dup = False
        for j in range(len(out.points)):
            if length(v - out.points[j]) < 1e-6:
                dup = True
                break
        if not dup:
            out.add(v)
    return out^


@fieldwise_init
struct _Touch(Copyable, ImplicitlyCopyable, Movable):
    """Where two hulls meet, with whatever features they do: `normal` from a
    to b, `depth` along it (< 0: the gap) and the point, on b's surface."""

    var normal: Vec3
    var depth: Real
    var point: Vec3


def _support(p: ConvexPoly[3], n: Vec3) -> Vec3:
    var out = p.points[0]
    var hi = dot(out, n)
    for i in range(1, len(p.points)):
        var d = dot(p.points[i], n)
        if d > hi:
            hi = d
            out = p.points[i]
    return out


def _touch(a: ConvexPoly[3], b: ConvexPoly[3], margin: Real, apart: Bool) -> Optional[_Touch]:
    """The shortest way out of each other, or across the gap between them,
    over all directions; None when they are farther than `margin` apart.
    `apart`: a face is known to separate them. The depth of an overlap is
    measured along EPA's normal, not taken from EPA: after its 64 iterations
    a polytope with many small faces may still be short of the surface."""
    if apart or not gjk_query[3](a, b).hit:
        if margin <= 0:
            return None
        var d = convex_distance(a.points, 0, b.points, 0)
        if not d.overlap:
            if d.dist > margin:
                return None
            return _Touch(d.normal, -d.dist, d.pb)
    var w = epa3(a, b)
    return _Touch(w.normal, dot(_support(a, w.normal) - _support(b, -w.normal), w.normal), w.point_b)


def _support_edge(p: ConvexPoly[3], n: Vec3) -> Optional[Tuple[Vec3, Vec3]]:
    """The edge of `p` farthest along `n`, if it is square to `n` within 0.6
    degrees."""
    var v = _support(p, n)
    var best = Real(0.01)
    var other = v
    for i in range(len(p.points)):
        var e = p.points[i] - v
        var l = length(e)
        if l > 0 and -dot(e, n) < best * l:
            best = -dot(e, n) / l
            other = p.points[i]
    if best == Real(0.01):
        return None
    return (v, other)


def _touch_manifold(a: ConvexPoly[3], b: ConvexPoly[3], t: _Touch) -> ContactManifold[3]:
    """`t` as a manifold: one point, or two where parallel edges face each
    other across a gap, at the ends of the stretch they share (one point
    somewhere along it would turn the bodies). Edges that overlap never need
    it: between parallel edges a face is the shorter way out."""
    var m = ContactManifold[3].hit_along(t.normal)
    if t.depth < 0:
        var ea = _support_edge(a, t.normal)
        var eb = _support_edge(b, -t.normal)
        if ea and eb:
            var p = eb.value()[0]
            var u = ea.value()[1] - ea.value()[0]
            var v = eb.value()[1] - p
            var x = cross(u, v)
            if dot(x, x) <= Real(4e-4) * dot(u, u) * dot(v, v):  # parallel within 1.1 degrees
                var s0 = dot(ea.value()[0] - p, v) / dot(v, v)
                var s1 = dot(ea.value()[1] - p, v) / dot(v, v)
                var lo = max(min(s0, s1), 0)
                var hi = min(max(s0, s1), 1)
                if hi - lo > Real(1e-3):
                    for s in [lo, hi]:
                        var q = p + v * s
                        m.add(q, dot(ea.value()[0] - q, t.normal))
                    return m
    m.add(t.point, t.depth)
    return m


def _face_patch(
    a: ConvexPoly[3], b: ConvexPoly[3], faces_a: List[Real], faces_b: List[Real],
    n: Vec3, axis_from_a: Bool, margin: Real,
) -> ContactManifold[3]:
    """The two faces along `n`, clipped against each other: up to four points
    on b's face, none of them farther than `margin` from a's. A miss when
    nothing is left."""
    var m = ContactManifold[3].miss()
    var fa = _face_by_normal(a, faces_a, n)
    var fb = _face_by_normal(b, faces_b, -n)
    if len(fa) < 9 or len(fb) < 9:
        return m
    var tb = _basis(n)
    var t1 = tb[0]
    var t2 = tb[1]
    _order_ccw(fa, t1, t2)
    _order_ccw(fb, t1, t2)
    var clipped = _clip_poly(fb, fa, t1, t2)
    if len(clipped) == 0:
        return m

    # The clipped points lie on b's face; each one's depth is its distance to
    # a's face plane. Along `n` that is `plane_d - dot(p, n)` only when `n` IS
    # a's face normal. When the axis came from b (a tilted box on a mesh
    # triangle), measure along a's own face normal `fna` and convert to `n`:
    # one level for every point (the old formula) hid the tilt, and a box
    # resting across two triangles tipped off the one it was leaving with
    # every contact there reading "separated" (ROADMAP 17.45).
    var fna = n
    if not axis_from_a:
        fna = _best_normal(faces_a, n)
    var cosn = dot(n, fna)
    if cosn < Real(0.5):
        fna = n
        cosn = 1
    var plane_d = dot(_at(fa, 0), fna)
    var cand = List[Vec3]()
    var cdep = List[Real]()
    for i in range(len(clipped) // 3):
        var p = _at(clipped, i)
        var sep = plane_d - dot(p, n) if axis_from_a else (plane_d - dot(p, fna)) / cosn
        if sep < -(_FACE_EPS + margin):
            continue  # above the reference face: not in contact
        cand.append(p)
        cdep.append(sep if sep > -margin else -margin)
    var pick = spread4(cand, cdep, n)
    if len(pick) == 0:
        return m
    m.hit = True
    m.normal = n
    m.count = len(pick)
    for k in range(m.count):
        m.points[k] = cand[pick[k]]
        m.depths[k] = cdep[pick[k]]
    return m


def hull_manifold(
    a_in: ConvexPoly[3], b_in: ConvexPoly[3],
    faces_a: List[Real], faces_b: List[Real],
    margin: Real = 0,
) -> ContactManifold[3]:
    """Contact patch between two convex hulls. Normal points a -> b, matching
    every other manifold in `collision/manifold.mojo`; the points are on b.

    `faces_*` are world-frame face normals (flat, stride 3) from
    `HullShape.world_normals`; without them the contact is a single point.

    `margin` is the SPECULATIVE distance: hulls that do not overlap yet but
    are no farther than `margin` apart still produce a contact, with a
    NEGATIVE depth (minus the gap), so the solver can let them close exactly
    to touching. The hulls are NOT inflated to get this. (They used to be:
    every vertex was pushed out along its own octant, which
    keeps a box's faces flat but bends every other hull's -- a vertex of a
    sloped face moved up to `infl * (|nx| + |ny| + |nz|)` off its face plane,
    only one vertex then qualified as "on" the face, the patch collapsed to a
    point that hopped from frame to frame, and an irregular hull -- a fracture
    fragment -- rocked with growing amplitude and sank through the floor.)

    The deepest point is as deep as the shortest way out of each other, or
    minus the distance between them, within 5 % and 0.1 mm (`test_hull`,
    EDGES)."""
    var a = _dedup(a_in)
    var b = _dedup(b_in)
    var miss = ContactManifold[3].miss()
    if len(a.points) == 0 or len(b.points) == 0:
        return miss

    # The best of the FACE NORMALS. EPA's own normal carries its polytope's
    # resolution and is worst at shallow penetration -- exactly the resting
    # case; the hulls' face normals are exact.
    var na = len(faces_a) // 3
    var nb = len(faces_b) // 3
    var best_d = Real(1e30)
    var n = Vec3(0, 1, 0, 0)
    var axis_from_a = True
    for fi in range(na + nb):
        var ax = _at(faces_a, fi) if fi < na else -_at(faces_b, fi - na)
        var la = length(ax)
        if la < 1e-9:
            continue
        ax = ax / la
        var amax = dot(a.points[0], ax)
        for i in range(1, len(a.points)):
            var d = dot(a.points[i], ax)
            if d > amax:
                amax = d
        var bmin = dot(b.points[0], ax)
        for i in range(1, len(b.points)):
            var d = dot(b.points[i], ax)
            if d < bmin:
                bmin = d
        var overlap = amax - bmin
        if overlap < best_d:
            best_d = overlap
            n = ax
            axis_from_a = fi < na
    if best_d < -margin:
        return miss

    var found = _touch(a, b, margin, best_d < 0)
    if not found:
        return miss
    var t = found.value()
    if best_d >= 0 and best_d < t.depth:  # EPA stopped short of the face
        t = _Touch(n, best_d, _support(b, -n) if axis_from_a else _support(a, n) - n * best_d)
    var same = max(_SAME_DEPTH, _SAME_SHARE * abs(t.depth))
    if best_d <= t.depth + same:
        var m = _face_patch(a, b, faces_a, faces_b, n, axis_from_a, margin)
        for k in range(m.count if m.hit else 0):
            if m.depths[k] >= t.depth - same:
                return m
    return _touch_manifold(a, b, t)


# NOTE: a `hull_manifold_cloud(a, b)` convenience that rebuilt the hulls from
# the point clouds used to live here. It was removed rather than kept: on this
# nightly the callee saw its borrowed face lists as EMPTY when they were built
# inside that wrapper — the identical code inlined at the call site returned the
# full four-point patch, and neither binding the lists to locals nor binding the
# result before returning changed it. Rather than ship an API that silently
# degrades a contact patch to one point, callers build a `HullShape` and pass
# its `world_normals`, which is what `ContactScene6` does anyway.
