"""Convex-hull contact: arbitrary convex shapes in the production solver.

Until now `ContactScene6` could only collide boxes, spheres and capsules: an
arbitrary convex shape had no way into the solver at all. This is that path.

It is not `geometry/quickhull.mojo` — that one is 2D, and it was the engine's
own example of an unwired capability. It now has a production entry point of
its own (`SATNarrowPhase.add_cloud`), and `HullShape` below is the equivalent
service on this 3D path (from `geometry.polytope.hull_triangles`): both let a
caller hand over an unordered point cloud instead of an already-correct convex
shape.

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

from diag.local_list import LocalList
from std.math import sqrt
from geometry.vec import WorldType, Real, Vec3, dot, length, normalize, cross
from geometry.gjk import ConvexPoly
from geometry.gjk_distance import convex_distance
from geometry.epa import epa3
from geometry.polytope import hull_triangles
from .manifold import Approach, ContactManifold, spread4
from .trimesh import closest_point_on_triangle

comptime _COPLANAR = 1e-4  # triangles of a hull whose corners are this close to one plane are one face
comptime _ON_FACE: Real = 2e-4  # and so are corners found again on that plane after a turn
comptime _SAME_DEPTH: Real = 1e-4  # depths this close are equal (EPA stops within it) ...
comptime _SAME_SHARE: Real = 0.05  # ... or this close as a share: a face beats an edge that is no better (more points)
comptime _ALONG: Real = 0.9962  # faces within 5 degrees of the touch's normal lie on each other there
comptime _LEVEL: Real = 0.0872  # and an edge that rises less than 5 degrees from a face lies on it


comptime FaceNormals = LocalList[Real, 192]
"""World-frame face normals of a hull, flat (stride 3): 64 faces in place."""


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

    Faces are therefore found ONCE, at construction. EVERY face, with every
    corner of the hull on one of them: a corner that is on no face of the list
    gets no contact, sinks into the floor and rocks the body (until 2026-12-23
    a face within 2.6 degrees of an earlier one and every face after the 30th
    were left out: of 64 cubes with their corners moved by 3 mm, 26 were still
    moving after 20 s, up to 1.75 m/s)."""

    var v: List[Real]  # vertices, stride 3
    var f: List[Real]  # outward face normals, stride 3
    # Per-face plane offset (max vertex projection along that face's own
    # normal), aligned 1:1 with `f`/`face(i)` -- the exact local-frame plane
    # equation `dot(p, face(i)) <= face_offset(i)` for a point inside the
    # hull. Used by 17.0f's soft-particle-vs-hull SAT query
    # (`ColliderSet.soft_particle_contact`, F4b) so that query never has to
    # re-scan every vertex per face per particle per step.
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

    def depth_of(self, p: Vec3) -> Real:
        """How far the local point `p` is behind the nearest face: the radius of the largest ball round it inside the
        hull, negative for a point outside."""
        var d = Real(1e30)
        for i in range(self.nf()):
            d = min(d, self.fo[i] - dot(p, self.face(i)))
        return d

    def half_thickness(self) -> Real:
        """Half the thickness where the hull is thinnest, or less: the depth of the corners' mean. The box round a
        slanted plate is much thicker than the plate."""
        var mid = Vec3(0, 0, 0, 0)
        for i in range(self.nv()):
            mid += self.vert(i)
        return max(self.depth_of(mid / Real(max(self.nv(), 1))), 0)

    def _build_faces(mut self):
        """Keep the corners of the vertices' convex hull, in their order, and
        list its faces.

        The input may be a raw point cloud: sampled, scanned, or a mesh's
        whole vertex list. Points inside would cost time in every support
        query and along every SAT axis, for ever. A hull built from the
        corners that are kept is the same one to the bit: a snapshot stores
        only the vertices.

        Triangles whose normals are within 2.6 degrees and whose corners are
        within `_COPLANAR` of one plane are one face. The largest triangle
        gives the plane (the normal of a sliver is mostly rounding). The faces
        are in the order of their lowest corner numbers."""
        var tri: List[Int]
        while True:
            var pts = List[Float64](capacity=len(self.v))
            for x in self.v:
                pts.append(Float64(x))
            tri = hull_triangles(pts)
            if len(tri) == 0:
                self._flat_faces()
                return
            var corner = List[Bool](length=self.nv(), fill=False)
            for i in tri:
                corner[i] = True
            var kept = List[Real](capacity=len(self.v))
            for i in range(self.nv()):
                if corner[i]:
                    var q = self.vert(i)
                    for k in range(3):
                        kept.append(q[k])
            if len(kept) == len(self.v):
                break
            self.v = kept^

        var nt = len(tri) // 3
        var normal = List[SIMD[DType.float64, 4]](capacity=nt)
        var size = List[Float64](capacity=nt)  # twice the area; 0 once the triangle is on a face
        for t in range(nt):
            var a = self.vert(tri[3 * t]).cast[DType.float64]()
            var u = self.vert(tri[3 * t + 1]).cast[DType.float64]() - a
            var w = self.vert(tri[3 * t + 2]).cast[DType.float64]() - a
            var c = SIMD[DType.float64, 4](u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0], 0)
            var l = sqrt((c * c).reduce_add())
            normal.append(c / l if l > 0 else c)
            size.append(l)
        var plane = List[Int]()  # per face: the triangle that gives its plane ...
        var lowest = List[List[Int]]()  # ... and its three lowest corner numbers
        while True:
            var big = 0
            for t in range(1, nt):
                if size[t] > size[big]:
                    big = t
            if not (size[big] > 0):
                break
            var n = normal[big]
            var d = (n * self.vert(tri[3 * big]).cast[DType.float64]()).reduce_add()
            var low: List[Int] = [self.nv(), self.nv(), self.nv()]
            for t in range(nt):
                if not (size[t] > 0) or (normal[t] * n).reduce_add() <= 0.999:
                    continue
                var on = True
                for k in range(3):
                    on = on and abs((n * self.vert(tri[3 * t + k]).cast[DType.float64]()).reduce_add() - d) <= _COPLANAR
                if not on:
                    continue
                size[t] = 0
                for k in range(3):
                    var c = tri[3 * t + k]
                    for q in range(3):
                        if c == low[q]:
                            break
                        if c < low[q]:
                            swap(c, low[q])
            size[big] = 0
            plane.append(big)
            lowest.append(low^)
        for f in range(1, len(plane)):  # insertion sort
            var k = f
            while k > 0 and _before(lowest[k], lowest[k - 1]):
                lowest.swap_elements(k, k - 1)
                plane.swap_elements(k, k - 1)
                k -= 1
        for t in plane:
            self._add_face(normal[t].cast[WorldType]())

    def _add_face(mut self, n: Vec3):
        var d = dot(n, self.vert(0))
        for i in range(1, self.nv()):
            d = max(d, dot(n, self.vert(i)))
        for k in range(3):
            self.f.append(n[k] if n[k] != 0 else Real(0))  # no -0: `box_world_normals` has none
        self.fo.append(d)

    def _flat_faces(mut self):
        """A cloud without volume keeps all its points. A flat one has two
        faces, one on either side; points along a line have none."""
        if self.nv() < 3:
            return
        var a = self.vert(0)
        var b = a
        for i in range(self.nv()):
            if length(self.vert(i) - a) > length(b - a):
                b = self.vert(i)
        var n = Vec3(0, 0, 0, 0)
        for i in range(self.nv()):
            var c = cross(b - a, self.vert(i) - a)
            if length(c) > length(n):
                n = c
        if length(n) > 1e-6 * dot(b - a, b - a):
            self._add_face(n / length(n))
            self._add_face(-n / length(n))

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
    def box_world_normals(ax0: Vec3, ax1: Vec3, ax2: Vec3) -> FaceNormals:
        """`HullShape.box(half).world_normals(ax0, ax1, ax2)`, the same for every `half`, without building the hull:
        its faces are -x, -y, -z, +z, +y, +x, in the order of their lowest corners in `box`. Same arithmetic, so the
        same bits; `test_hull` checks the two against each other."""
        var out = FaceNormals()
        comptime AXIS = (0, 1, 2, 2, 1, 0)
        comptime for f in range(6):
            var n = Vec3(0, 0, 0, 0)
            n[AXIS[f]] = Real(-1) if f < 3 else Real(1)
            var r = ax0 * n[0] + ax1 * n[1] + ax2 * n[2]
            comptime for k in range(3):
                out.append(r[k])
        return out^

    def world(self, pos: Vec3, ax0: Vec3, ax1: Vec3, ax2: Vec3) -> ConvexPoly[3]:
        var p = ConvexPoly[3]()
        for i in range(self.nv()):
            var w = self.vert(i)
            p.add(pos + ax0 * w[0] + ax1 * w[1] + ax2 * w[2])
        return p^

    def world_normals(self, ax0: Vec3, ax1: Vec3, ax2: Vec3) -> FaceNormals:
        """World face normals, flat (stride 3)."""
        var out = FaceNormals()
        for i in range(self.nf()):
            var w = self.face(i)
            var r = ax0 * w[0] + ax1 * w[1] + ax2 * w[2]
            out.append(r[0])
            out.append(r[1])
            out.append(r[2])
        return out^


def _before(a: List[Int], b: List[Int]) -> Bool:
    """Whether `a` comes before `b`, number by number."""
    for k in range(len(a)):
        if a[k] != b[k]:
            return a[k] < b[k]
    return False


def _at(v: Span[Real, _], i: Int) -> Vec3:
    return Vec3(v[3 * i], v[3 * i + 1], v[3 * i + 2], 0)


def _push(mut v: LocalList[Real, _], p: Vec3):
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


def _best_normal(faces: Span[Real, _], n: Vec3) -> Vec3:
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


@fieldwise_init
struct _Face[o: ImmOrigin](Copyable, Movable):
    """A face of a hull: its normal, how far along it the face lies, its
    corners (flat, in order round the normal), which `_Faces` holds."""

    var normal: Vec3
    var level: Real
    var uneven: Real  # how far behind `level` its last corner lies
    var corners: Span[Real, Self.o]


struct _Faces(Movable, Sized):
    """Some faces of a hull, their corners one after another."""

    var normal: LocalList[Vec3, 8]
    var level: LocalList[Real, 8]
    var uneven: LocalList[Real, 8]
    var end: LocalList[Int, 8]  # where the corners of each end in `corners`
    var corners: LocalList[Real, 96]

    def __init__(out self):
        self.normal = LocalList[Vec3, 8]()
        self.level = LocalList[Real, 8]()
        self.uneven = LocalList[Real, 8]()
        self.end = LocalList[Int, 8]()
        self.corners = LocalList[Real, 96]()

    def __len__(self) -> Int:
        return len(self.end)

    def __getitem__(self, i: Int) -> _Face[origin_of(self.corners)]:
        var start = 0 if i == 0 else self.end[i - 1]
        return _Face(self.normal[i], self.level[i], self.uneven[i], self.corners.items()[start : self.end[i]])

    def add(mut self, p: ConvexPoly[3], normal: Vec3, t1: Vec3, t2: Vec3):
        """The corners of `p` on the face that looks along `normal`, seen in the
        plane of (`t1`, `t2`). Membership is measured along the face's own normal, which
        makes it independent of how far the body has tilted. (Along the contact's
        normal only the lowest corner of a box that rested a fraction of a degree
        off was on the face, and the patch was a single point.)"""
        var level = dot(p.points[0], normal)
        var uneven = Real(0)
        var far = Real(0)
        for q in p.points.items():
            level = max(level, dot(q, normal))
            far = max(far, max(abs(q[0]), max(abs(q[1]), abs(q[2]))))
        var start = len(self.corners)
        for q in p.points.items():
            # (3e-7: what Float32 leaves of a place far from the origin)
            var behind = level - dot(q, normal)
            if behind <= _ON_FACE + Real(3e-7) * far:
                uneven = max(uneven, behind)
                _push(self.corners, q)
        _order_ccw(self.corners.items()[start:], t1, t2)
        self.normal.append(normal)
        self.level.append(level)
        self.uneven.append(uneven)
        self.end.append(len(self.corners))


def _faces_along(p: ConvexPoly[3], faces: Span[Real, _], n: Vec3, t1: Vec3, t2: Vec3) -> _Faces:
    """The faces of `p` (normals `faces`) that look along `n`: all those within
    5 degrees of it, or the closest one. The corners of the lower side of an
    irregular hull are seldom in one plane: a cube whose corners were moved by
    a millimetre stands on two triangles."""
    var out = _Faces()
    var best = _best_normal(faces, n)
    if dot(best, n) < _ALONG:
        out.add(p, best, t1, t2)
        return out^
    for i in range(len(faces) // 3):
        var f = _at(faces, i)
        var l = length(f)
        if l > 1e-9 and dot(f, n) >= _ALONG * l:
            out.add(p, f / l, t1, t2)
    if len(out) == 0:  # `best` is within rounding of the 5 degrees, and the test above rounds the other way
        out.add(p, best, t1, t2)
    return out^


def _order_ccw[o: MutOrigin](pts: Span[Real, o], t1: Vec3, t2: Vec3):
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
    var ang = LocalList[Real, 32]()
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
    subject: Span[Real, _], clipper: Span[Real, _], t1: Vec3, t2: Vec3
) -> LocalList[Real, 96]:
    """Sutherland-Hodgman clip of `subject` against `clipper`, both projected
    into the (t1, t2) plane."""
    var out = LocalList[Real, 96]()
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
        var kept = LocalList[Real, 96]()
        for i in range(k):
            var cur = _at(out.items(), i)
            var nxt = _at(out.items(), (i + 1) % k)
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


struct HullCorners(Movable):
    """The corners of a hull, also by coordinate, eight at a time, to find how
    far they reach along an axis. Asked corner by corner for every face normal of
    both hulls, that was half of a step of 300 hulls of 32 corners."""

    var poly: ConvexPoly[3]
    var blocks: LocalList[SIMD[WorldType, 8], 12]  # x, y, z of corners 0-7, then of 8-15, ...; the last corner fills up the rest

    def __init__(out self, var poly: ConvexPoly[3]):
        self.blocks = Self._blocks(poly)
        self.poly = poly^

    @staticmethod
    def _blocks(poly: ConvexPoly[3]) -> LocalList[SIMD[WorldType, 8], 12]:
        var n = len(poly.points)
        var out = LocalList[SIMD[WorldType, 8], 12]()
        for at in range(0, n, 8):
            var x = SIMD[WorldType, 8]()
            var y = SIMD[WorldType, 8]()
            var z = SIMD[WorldType, 8]()
            comptime for k in range(8):
                var v = poly.points[min(at + k, n - 1)]
                x[k] = v[0]
                y[k] = v[1]
                z[k] = v[2]
            out.append(x)
            out.append(y)
            out.append(z)
        return out^

    def drop_twins(mut self):
        """Keep each corner once (`_dedup`)."""
        var n = len(self.poly.points)
        var near = 0
        for i in range(n):
            var v = self.poly.points[i]
            for k in range(0, len(self.blocks), 3):
                var x = abs(self.blocks[k] - v[0])
                var y = abs(self.blocks[k + 1] - v[1])
                var z = abs(self.blocks[k + 2] - v[2])
                near += Int(max(max(x, y), z).lt(1e-6).cast[DType.int32]().reduce_add())
        if near > n + (-n) % 8:  # each finds itself, and the last its copies
            self.poly = _dedup(self.poly)
            self.blocks = Self._blocks(self.poly)

    def middle(self) -> Vec3:
        """The mean of the corners."""
        var sum = Vec3(0, 0, 0, 0)
        for v in self.poly.points.items():
            sum += v
        return sum / Real(len(self.poly.points))

    def most(self, n: Vec3) -> Real:
        """The largest dot(p, `n`) of a corner p, added up in the order of `dot`."""
        var most = SIMD[WorldType, 8](Real.min)
        for k in range(0, len(self.blocks), 3):
            var d = (self.blocks[k] * n[0] + self.blocks[k + 2] * n[2]) + self.blocks[k + 1] * n[1]
            most = d.gt(most).select(d, most)
        return most.reduce_max()


@fieldwise_init
struct HullTouch(Copyable, ImplicitlyCopyable, Movable):
    """Where two hulls meet or come closest, with whatever features they do
    (`hull_touch`): `normal` from a to b, `depth` along it (< 0: the gap) and the
    point, on b's surface. And the face normal of either along which they
    overlap least, which may do as well."""

    var normal: Vec3
    var depth: Real
    var point: Vec3
    var face: Vec3
    var face_depth: Real

    def same(self) -> Real:
        """Depths this close to each other are equal here."""
        return max(_SAME_DEPTH, _SAME_SHARE * abs(self.depth))

    def across(self, tri: ConvexPoly[3], seams: UInt8) -> Bool:
        """Whether this touch with triangle `tri` leads across one of its
        `seams`: the point is on one, and if it is on other sides of the triangle
        too, the normal leans over the seam more than over any of them. Another
        triangle at that point is then as close to the body or closer: the one
        across the cut or, at a corner, one of those around it. (Of the two
        between which the surface ends there, one leans over its end more than
        over its cut whatever the direction.) A cube pressed 30 cm into the
        border of a sheet was pushed along it as well, away from the last
        triangle under its end.

        That holds for the point itself and not for the deepest one of a patch: a
        box 0.16 mm beside the corner of a sheet had the patch of a side that was
        no farther by 0.1 mm, its outline cut the sheet's corner off, and both
        triangles there left the contact, now on the cut between them, to each
        other."""
        if seams == 0:
            return False
        var s = _Seams(tri, seams, _size(tri) * Real(1e-4))
        var over_cut = Real.min
        var over_end = Real.min
        for k in range(3):
            if s.on(self.point, k):
                var lean = -dot(self.normal, s.past[k])
                if (seams >> UInt8(k)) & 1 == 1:
                    over_cut = max(over_cut, lean)
                else:
                    over_end = max(over_end, lean)
        return over_cut > over_end


def _support(p: ConvexPoly[3], n: Vec3) -> Vec3:
    var out = p.points[0]
    var hi = dot(out, n)
    for i in range(1, len(p.points)):
        var d = dot(p.points[i], n)
        if d > hi:
            hi = d
            out = p.points[i]
    return out


def _lowest(corners: Span[Vec3, _], up: Vec3) -> Vec3:
    var out = corners[0]
    for q in corners:
        if dot(q, up) < dot(out, up):
            out = q
    return out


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


def _touch_manifold(a: ConvexPoly[3], b: ConvexPoly[3], t: HullTouch) -> ContactManifold[3]:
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


def _inside(q: Vec3, corners: Span[Real, _], t1: Vec3, t2: Vec3) -> Bool:
    """Whether `q`, seen in the plane of (`t1`, `t2`), is inside the convex
    polygon `corners` (in order)."""
    var k = len(corners) // 3
    var turn = Real(0)
    for i in range(k):
        var a = _at(corners, i)
        var e = _at(corners, (i + 1) % k) - a
        var s = dot(e, t1) * dot(q - a, t2) - dot(e, t2) * dot(q - a, t1)
        if s * turn < 0:
            return False
        if s != 0:
            turn = s
    return True


def _part_inside(p: Vec3, e: Vec3, corners: Span[Real, _], t1: Vec3, t2: Vec3) -> Tuple[Real, Real]:
    """The part of the segment p + t e, t from 0 to 1, that is inside the convex polygon `corners` (in order), seen in
    the plane of (`t1`, `t2`); its end is before its start when there is none."""
    var k = len(corners) // 3
    var mid = Vec3(0, 0, 0, 0)
    for i in range(k):
        mid += _at(corners, i) / Real(k)
    var lo = Real(0)
    var hi = Real(1)
    for i in range(k):
        var a = _at(corners, i)
        var d = _at(corners, (i + 1) % k) - a
        var out = t1 * dot(d, t2) - t2 * dot(d, t1)  # square to the side
        if dot(mid - a, out) > 0:
            out = -out
        var from_side = dot(p - a, out)
        var rate = dot(e, out)
        if rate == 0:
            if from_side > 0:
                return (Real(1), Real(0))
        elif rate > 0:
            hi = min(hi, -from_side / rate)
        else:
            lo = max(lo, -from_side / rate)
    return (lo, hi)


def _corner_near(corners: Span[Real, _], q: Vec3, near: Real) -> Bool:
    """Whether one of `corners` is within `near` of `q`."""
    for i in range(len(corners) // 3):
        if length(_at(corners, i) - q) <= near:
            return True
    return False


struct _Patch(Movable):
    """The points two hulls may rest on, gathered face by face."""

    var points: LocalList[Vec3, 32]
    var depths: LocalList[Real, 32]
    var deepest: Real  # of all that were found, on a cut or not (`Real.min`: none)
    var uneven: Real  # how much less that may be than the hulls' depth, for faces that are not quite flat
    var same: Real  # points closer than this are one

    def __init__(out self, same: Real):
        self.points = LocalList[Vec3, 32]()
        self.depths = LocalList[Real, 32]()
        self.deepest = Real.min
        self.uneven = 0
        self.same = same

    def contact(self, n: Vec3, move: Approach) -> ContactManifold[3]:
        """The contact along `n` with up to four of the points."""
        if len(self.points) == 0:
            return ContactManifold[3].miss()
        var m = ContactManifold[3].hit_along(n)
        for k in spread4(self.points.items(), self.depths.items(), n, move).items():
            m.add(self.points[k], self.depths[k])
        return m^

    def add(mut self, p: Vec3, depth: Real):
        for k in range(len(self.points)):
            if length(self.points[k] - p) < self.same:  # faces share corners
                self.depths[k] = max(self.depths[k], depth)
                return
        self.points.append(p)
        self.depths.append(depth)

    def add_corners(
        mut self, corners: Span[Vec3, _], face: _Face[_], way: Approach, n: Vec3, margin: Real, of_b: Bool,
        t1: Vec3, t2: Vec3, seams: Optional[_Seams],
    ):
        """Add those `corners` of one hull that meet `face` of the other, now or
        before the step ends (`way`: how they move relative to it), whatever
        angle their own faces have to it, and the lowest one over it in any case.

        A corner belongs to the piece of a cut surface on which it lands, not to
        the one it is over now: a hull that turns at 25 rad/s puts its far end
        down 20 cm to the side, and the pieces of a grid it leaves are dropped
        because its way does not reach them (`contact_gen._sweep_reaches`).

        A corner behind another one of the same hull does not land, however far
        the hull flies in the step (`_ahead`)."""
        var cosn = abs(dot(n, face.normal))
        var when = _first_down(corners, way, face.normal, face.level)
        var low = -1
        var lowest = Real.min
        for i in range(len(corners)):
            var q = corners[i]
            var depth = (face.level - dot(q, face.normal)) / cosn
            if depth < -margin:
                continue
            var there = way.lands(q, face.normal, face.level)
            var lands = Bool(there) and _over(there.value(), n, face, t1, t2, seams, of_b)
            var above = depth > lowest and _over(q, n, face, t1, t2, seams, of_b)
            if not (lands or above) or not _ahead(corners, q, way, face.normal, self.same, when):
                continue
            if above:
                lowest = depth
                low = i
            if lands:
                self._add_corner(q, depth, n, of_b, seams)
        if low >= 0:
            var seen = False
            for d in self.depths.items():
                seen = seen or d >= lowest - Real(1e-6)
            if not seen:
                self._add_corner(corners[low], lowest, n, of_b, seams)
        self.deepest = max(self.deepest, lowest)

    def add_edges(
        mut self, corners: Span[Vec3, _], face: _Face[_], way: Approach, n: Vec3, margin: Real, of_b: Bool,
        t1: Vec3, t2: Vec3, seams: Optional[_Seams],
    ):
        """Add the ends of the stretch over `face` of each edge of the other hull that lies on it: from the hull's
        lowest one of `corners` to another that is hardly higher. An edge that runs out past the side of the face
        has no corner there, and with one contact point a shard rocked between the two ends for ever (#282).
        As in `add_corners`, an end that is behind a corner when the hull lands is none (`way`)."""
        var when = _first_down(corners, way, face.normal, face.level)
        var w = _lowest(corners, face.normal)
        var cosn = abs(dot(n, face.normal))
        for q in corners:
            var e = q - w
            var l = length(e)
            if l <= self.same or dot(e, face.normal) > _LEVEL * l:
                continue
            var part = _part_inside(w, e, face.corners, t1, t2)
            if part[1] <= part[0]:
                continue
            for t in [part[0], part[1]]:
                var p = w + e * t
                var depth = (face.level - dot(p, face.normal)) / cosn
                if depth < -margin or not _ahead(corners, p, way, face.normal, self.same, when):
                    continue
                self.deepest = max(self.deepest, depth)
                var on_b = p if of_b else p - n * depth
                if not seams or not seams.value().cut(on_b) or (not of_b and (t == 0 or t == 1)):
                    self.add(on_b, depth)

    def _add_corner(mut self, q: Vec3, depth: Real, n: Vec3, of_b: Bool, seams: Optional[_Seams]):
        if not of_b:
            self.add(q - n * depth, depth)
        elif not seams or not seams.value().cut(q):
            self.add(q, depth)


def _ahead(corners: Span[Vec3, _], place: Vec3, way: Approach, up: Vec3, near: Real, t: Real) -> Bool:
    """Whether the point at `place` of a hull with `corners`, which comes down
    against `up` by `way`, can be one that touches: no corner is more below it
    than beside it (and than `near`: it may be a corner itself, but for the
    rounding) after the fraction `t` of the step, when the first of them lands
    (`_first_down`). A cube that hit a wall at 60 m/s, 1 m in the step, had one
    of its four contact points at a corner of its back, which `way` alone takes
    to the wall as well, and left it with 90 rad/s (`test_hull`, FAST)."""
    var p = way.after(place, t)
    for q in corners:
        var e = way.after(q, t) - p
        var below = -dot(e, up)
        if below > near and 2 * below * below > dot(e, e):
            return False
    return True


def _first_down(corners: Span[Vec3, _], way: Approach, up: Vec3, level: Real) -> Real:
    """The part of the step after which the first of `corners` meets the plane
    dot(x, `up`) = `level`: 0 if one has met it or they hardly turn (less than
    6 degrees in the step), 1 if none does. What lies behind another corner
    then does not land, for the first one holds it up; before, it may still
    turn past it. (A plate that turned at 65 rad/s had two contacts at the
    upper side of the end that came down, which lands only once the plate
    has turned by 90 degrees, and none at its other end, 3 mm above the floor:
    that went through.)"""
    if way.turn() < Real(0.1):
        return 0
    var last = Real(0)
    for k in range(9):
        var t = Real(k) / 8
        var gap = Real.max
        for q in corners:
            gap = min(gap, dot(way.after(q, t), up) - level)
        if gap <= 0:
            return t if k == 0 else t - Real(0.125) * gap / (gap - last)
        last = gap
    return 1


def _over(q: Vec3, n: Vec3, face: _Face[_], t1: Vec3, t2: Vec3, seams: Optional[_Seams], of_b: Bool) -> Bool:
    """Whether `q`, seen along `n`, is on `face` or just past a cut of it."""
    if _inside(q, face.corners, t1, t2):
        return True
    if of_b or not seams:
        return False
    var depth = (dot(q, face.normal) - face.level) / dot(n, face.normal)
    return seams.value().under(q - n * depth, depth)


struct _Seams(Copyable, Movable):
    """The sides of a mesh triangle that are cuts through a flat surface
    (`TriMesh.flat`). For a body the surface goes on there: where a cut crosses
    its outline is no corner of what the two share, and a corner of the body
    that has just passed the cut is still over the surface."""

    var corners: Array[Vec3, 3]
    var past: Array[Vec3, 3]  # per side the way out of the triangle, in its plane
    var bits: UInt8  # bit k: the side from corner k to k + 1
    var near: Real  # points closer than this to a line are on it

    def __init__(out self, tri: ConvexPoly[3], bits: UInt8, same: Real):
        self.corners = [tri.points[0], tri.points[1], tri.points[2]]
        self.past = Array[Vec3, 3](fill=Vec3(0, 0, 0, 0))
        self.bits = bits
        self.near = same
        var n = cross(self.corners[1] - self.corners[0], self.corners[2] - self.corners[0])
        var far = Real(0)
        for k in range(3):
            var out = cross(self.corners[(k + 1) % 3] - self.corners[k], n)
            self.past[k] = out / max(length(out), Real(1e-30))
            for c in range(3):
                far = max(far, abs(self.corners[k][c]))
        self.near += Real(3e-7) * far

    def sides(self, p: Vec3) -> Tuple[Int, Int]:
        """On how many cuts and on how many other sides `p` lies, a point of
        the triangle."""
        var cuts = 0
        var ends = 0
        for k in range(3):
            if self.on(p, k):
                if (self.bits >> UInt8(k)) & 1 == 1:
                    cuts += 1
                else:
                    ends += 1
        return (cuts, ends)

    def on(self, p: Vec3, k: Int) -> Bool:
        """Whether `p`, a point of the triangle, is on side `k`."""
        return abs(dot(p - self.corners[k], self.past[k])) <= self.near

    def cut(self, p: Vec3) -> Bool:
        """Whether `p`, a point of the triangle, is on a cut and not where the
        surface ends or bends."""
        var on = self.sides(p)
        return on[0] > 0 and on[1] == 0

    def under(self, p: Vec3, gap: Real) -> Bool:
        """Whether `p`, the place under a corner of the body, is on the triangle
        or just past a side. How far past depends on the `gap`: the triangles
        beside a cut may look at the body along normals that differ by a degree,
        and one of them has to have the corner."""
        var q = closest_point_on_triangle(p, self.corners[0], self.corners[1], self.corners[2])
        return length(p - q) <= self.near + Real(0.02) * abs(gap)


def _size(p: ConvexPoly[3]) -> Real:
    """The distance from the first corner of `p` to the farthest."""
    var out = Real(0)
    for q in p.points.items():
        out = max(out, length(q - p.points[0]))
    return out


def _face_patch(
    a: ConvexPoly[3], b: ConvexPoly[3], faces_a: Span[Real, _], faces_b: Span[Real, _], n: Vec3, margin: Real,
    move: Approach, seams: UInt8 = 0,
) -> _Patch:
    """What two hulls that meet along `n` rest on: their faces along it, cut by
    each other, and the corners of one that touch such a face of the other or
    will by the end of the step (`move`). A hull that lands turning at 30 rad/s
    puts down another side within the step; without those corners it went up to
    10 cm through the floor (`test_hull_irregular`, TURNING). The points are on
    b's surface, none of them farther than `margin` from a's, each with its
    distance along `n` to a's surface. With `seams`, sides of `b` that are cuts
    through a flat surface (`hull_manifold`), none of them is on such a cut but
    the corners of a."""
    if len(faces_a) < 3 or len(faces_b) < 3:
        return _Patch(0)
    var tb = _basis(n)
    var t1 = tb[0]
    var t2 = tb[1]
    var over = _faces_along(a, faces_a, n, t1, t2)
    var under = _faces_along(b, faces_b, -n, t1, t2)
    var patch = _Patch(min(_size(a), _size(b)) * Real(1e-3))
    var cuts = Optional[_Seams]()
    if seams != 0 and len(b.points) == 3:
        cuts = _Seams(b, seams, patch.same * Real(0.1))
    for k in range(len(under)):
        patch.uneven = max(patch.uneven, under.uneven[k])
    var uneven = Real(0)
    for k in range(len(over)):
        uneven = max(uneven, over.uneven[k])
    patch.uneven += uneven
    for ka in range(len(over)):
        var fa = over[ka]
        var cosn = dot(n, fa.normal)
        if len(fa.corners) < 9 or cosn < Real(0.05):
            continue
        for kb in range(len(under)):
            var fb = under[kb]
            if len(fb.corners) < 9:
                continue
            var steep = -dot(n, fb.normal) < _ALONG
            var when_a = _first_down(a.points.items(), move, fb.normal, fb.level) if cosn < _ALONG else 0
            var when_b = _first_down(b.points.items(), move.reversed(), fa.normal, fa.level) if steep else 0
            var cut = _clip_poly(fb.corners, fa.corners, t1, t2)
            for i in range(len(cut) // 3):
                var p = _at(cut.items(), i)
                # one level for all the points would hide a tilt: a box resting
                # across two triangles tipped off the one it was leaving with
                # every contact there reading "separated" (ROADMAP 17.45)
                var depth = (fa.level - dot(p, fa.normal)) / cosn
                if cosn < _ALONG and not _ahead(a.points.items(), p + n * depth, move, -n, patch.same, when_a):
                    continue
                if steep and not _ahead(b.points.items(), p, move.reversed(), n, patch.same, when_b):
                    continue
                if depth >= -margin:
                    patch.deepest = max(patch.deepest, depth)
                    # (where a cut runs through a corner of a's face, that is still a corner)
                    if not cuts or not cuts.value().cut(p) or _corner_near(fa.corners, p + n * depth, cuts.value().near):
                        patch.add(p, depth)
        patch.add_corners(b.points.items(), fa, move.reversed(), n, margin, True, t1, t2, cuts)
    for kb in range(len(under)):
        var fb = under[kb]
        var cosn = -dot(n, fb.normal)
        if len(fb.corners) < 9 or cosn < Real(0.05):
            continue
        patch.add_corners(a.points.items(), fb, move, n, margin, False, t1, t2, cuts)
    # a face against an edge
    var flat_a = dot(n, over[0].normal) >= _ALONG
    var flat_b = -dot(n, under[0].normal) >= _ALONG
    if flat_a and not flat_b:
        for ka in range(len(over)):
            var fa = over[ka]
            if len(fa.corners) >= 9:
                patch.add_edges(b.points.items(), fa, move.reversed(), n, margin, True, t1, t2, cuts)
    elif flat_b and not flat_a:
        for kb in range(len(under)):
            var fb = under[kb]
            if len(fb.corners) >= 9:
                patch.add_edges(a.points.items(), fb, move, n, margin, False, t1, t2, cuts)
    return patch^


def hull_touch(
    a: HullCorners, b: HullCorners, faces_a: Span[Real, _], faces_b: Span[Real, _], margin: Real,
) -> Optional[HullTouch]:
    """The shortest way out of each other, or across the gap between them, over
    all directions; None when they are farther than `margin` apart (steps 1 and 2
    of `hull_manifold`). The depth of an overlap is measured along EPA's normal,
    not taken from EPA: after its 64 iterations a polytope with many small faces
    may still be short of the surface.

    Whether they overlap is a question for the Float64 distance. The Float32
    `gjk_query` took 3319 of 4000 boxes 1 mm from the edge of a triangle of
    34 m for overlapping it (#330), and EPA then gave the pair a normal that
    was off by 50 degrees."""
    # most hulls whose boxes overlap are apart along the line between their middles
    var line = b.middle() - a.middle()
    var way = length(line)
    if way > 1e-9 and a.most(line / way) + b.most(-line / way) < -margin:
        return None

    # The best of the FACE NORMALS. EPA's own normal carries its polytope's
    # resolution and is worst at shallow penetration -- exactly the resting
    # case; the hulls' face normals are exact.
    var na = len(faces_a) // 3
    var nb = len(faces_b) // 3
    var best_d = Real(1e30)
    var n = Vec3(0, 1, 0, 0)
    for fi in range(na + nb):
        var ax = _at(faces_a, fi) if fi < na else -_at(faces_b, fi - na)
        var la = length(ax)
        if la < 1e-9:
            continue
        ax = ax / la
        var overlap = a.most(ax) + b.most(-ax)
        if overlap < -margin:
            return None
        if overlap < best_d:
            best_d = overlap
            n = ax

    var gap = convex_distance(a.poly.points.items(), 0, b.poly.points.items(), 0)
    if not gap.overlap:
        if margin <= 0 or gap.dist > margin:
            return None
        return HullTouch(gap.normal, -gap.dist, gap.pb, n, best_d)
    var w = epa3(a.poly, b.poly)
    var deep = dot(_support(a.poly, w.normal) - _support(b.poly, -w.normal), w.normal)
    return HullTouch(w.normal, deep, w.point_b, n, best_d)


def hull_patch(
    a: ConvexPoly[3], b: ConvexPoly[3], faces_a: Span[Real, _], faces_b: Span[Real, _], t: HullTouch,
    margin: Real, move: Approach = Approach(), seams: UInt8 = 0,
) -> ContactManifold[3]:
    """The contact of two hulls that meet at `t` (step 3 of `hull_manifold`)."""
    var same = t.same()
    var n = t.face
    var edge = False
    if t.face_depth > t.depth + same:
        # An edge is a shorter way out than any face. Hulls whose faces lie on each other can still meet so: a plate
        # across the end of a floor, its lowest corner beside it, is as deep as that corner along the floor's normal,
        # and the way out past the floor's end is shorter. One point there lets the other corners sink. So can an edge
        # of one that lies on a face of the other.
        var of_a = _best_normal(faces_a, t.normal)
        var of_b = -_best_normal(faces_b, -t.normal)
        var along_a = dot(of_a, t.normal)
        var along_b = dot(of_b, t.normal)
        if len(faces_a) < 3 or len(faces_b) < 3 or max(along_a, along_b) < _ALONG:
            return _touch_manifold(a, b, t)
        edge = min(along_a, along_b) < _ALONG
        if edge:
            n = t.normal  # up to 5 degrees off the face; the depth and the way out stay those of the touch
        else:
            n = of_a if along_a > along_b else of_b
    if seams != 0:
        if _Seams(b, seams, _size(b) * Real(1e-4)).sides(t.point)[1] == 0:
            n = -_best_normal(faces_b, -n)  # it meets the surface, not its end
    var patch = _face_patch(a, b, faces_a, faces_b, n, margin, move, seams)
    if abs(patch.deepest - t.depth) <= same + patch.uneven and not (edge and len(patch.points) < 2):
        return patch.contact(n, move)
    return _touch_manifold(a, b, t)


def hull_manifold[oa: ImmOrigin, ob: ImmOrigin](
    a_in: ConvexPoly[3], b_in: ConvexPoly[3],
    faces_a: Span[Real, oa], faces_b: Span[Real, ob],
    margin: Real = 0, move: Approach = Approach(), seams: UInt8 = 0,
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

    `move` is how a moves relative to b in the step; it decides which points
    are kept when there are more than four (`spread4`).

    `seams`: the sides of b, a triangle of a mesh, that are cuts through a flat
    surface (`TriMesh.flat`; bit k for the side from corner k to k + 1). A
    contact of faces then has no points on a cut, and the triangle's normal
    unless it is with the end of the surface, so that a body has the same
    contact with a flat floor however it is cut: a triangle in which it has no
    corner gives a miss. (The points where cuts cross the body's
    outline could fill all four places while the corner that carried the load
    had none, and the body rocked for ever: `test_hull_irregular`.)

    The deepest point is as deep as the shortest way out of each other, or
    minus the distance between them, within 5 % and 0.1 mm (`test_hull`,
    EDGES)."""
    var a = HullCorners(a_in.copy())
    var b = HullCorners(b_in.copy())
    var miss = ContactManifold[3].miss()
    if len(a.poly.points) == 0 or len(b.poly.points) == 0:
        return miss
    a.drop_twins()
    b.drop_twins()
    var t = hull_touch(a, b, faces_a, faces_b, margin)
    if not t:
        return miss
    return hull_patch(a.poly, b.poly, faces_a, faces_b, t.value(), margin, move, seams)


# NOTE: a `hull_manifold_cloud(a, b)` convenience that rebuilt the hulls from
# the point clouds used to live here. It was removed rather than kept: on this
# nightly the callee saw its borrowed face lists as EMPTY when they were built
# inside that wrapper — the identical code inlined at the call site returned the
# full four-point patch, and neither binding the lists to locals nor binding the
# result before returning changed it. Rather than ship an API that silently
# degrades a contact patch to one point, callers build a `HullShape` and pass
# its `world_normals`, which is what `ContactScene6` does anyway.
