"""Convex polyhedra for `World[3]` (ROADMAP 17.107): vertices, flat faces and
edges, built once and shared by every body of that shape.

`Hull3` takes a cloud of points. The body frame of the result has its origin at
the centre of mass and its axes along the principal axes of inertia, since the
solver keeps a diagonal inertia tensor: `center` and `turn` say where that
frame is in the cloud's. Triangles of the hull that lie in one plane, within
1e-4 of the hull's size, are one face with a loop of vertices, so a contact
sees one face of a cube and not two triangles.

At most 64 vertices and 128 edges (Box3D's limit): edges are tested against
edges in pairs.
"""

from std.math import isfinite, sqrt
from geometry.vec import Real, Vec3, dot, cross
from geometry.quat import Quat
from geometry.mat3 import Mat3x3, sym_eigen3
from geometry.polytope import Polytope, convex_hull

comptime HULL_MAX_VERTICES = 64
comptime HULL_MAX_EDGES = 128
comptime HULL_INSET: Real = 0.25  # as `dim_world.SWEEP_INSET`
comptime _FLAT: Float64 = 1e-4  # of the hull's size: vertices this far off a plane are in it


@fieldwise_init
struct HullEdge(Copyable, ImplicitlyCopyable, Movable):
    """From vertex `a` to `b`, counterclockwise about the face `left`."""

    var a: Int
    var b: Int
    var left: Int
    var right: Int


struct Hull3(Copyable, Movable):
    var v: List[Vec3]  # body frame
    var normal: List[Vec3]  # of a face, outward
    var offset: List[Real]  # dot(normal, x) = offset on the face
    var start: List[Int]  # face k's vertices are loop[start[k] .. start[k + 1]], counterclockwise from outside
    var loop: List[Int]
    var edges: List[HullEdge]
    var volume: Real
    var inertia: Vec3  # about the origin, for a density of 1
    var core: List[Vec3]  # the vertices moved into the hull, `HULL_INSET * inner` behind every face
    var inner: Real  # radius of the ball about the origin that is inside
    var outer: Real  # and of the one it is inside of
    var center: Vec3  # the origin, in the cloud's frame
    var turn: Quat  # and the axes

    def __init__(out self, cloud: List[Vec3]) raises:
        # every field before the first nested loop (scripts/late_field_init.py)
        self.v = List[Vec3]()
        self.normal = List[Vec3]()
        self.offset = List[Real]()
        self.start = [0]
        self.loop = List[Int]()
        self.edges = List[HullEdge]()
        self.core = List[Vec3]()
        self.inner = 0
        self.outer = 0
        self.volume = 0
        self.inertia = Vec3(0, 0, 0, 0)
        self.center = Vec3(0, 0, 0, 0)
        self.turn = Quat.identity()
        var flat = List[Float64](capacity=3 * len(cloud))
        for p in cloud:
            if not (isfinite(p[0]) and isfinite(p[1]) and isfinite(p[2])):
                raise Error("Hull3: a point is not finite")
            for k in range(3):
                flat.append(Float64(p[k]))
        var h = convex_hull(flat)
        if h.is_empty():
            raise Error("Hull3: the points have no volume (fewer than 4, or all in one plane)")
        var size = _size(h)
        var vol = h.volume()
        if not (vol > size * size * size * 1e-9):
            raise Error("Hull3: the points have no volume (fewer than 4, or all in one plane)")
        var com = h.centroid()
        var t = h.inertia_tensor()
        var m = Mat3x3()
        # scaled to about 1: the eigenvalues of a 1 cm hull are 1e-10
        var most = max(t[0], max(t[1], t[2]))
        for k in range(3):
            m.m[4 * k] = Real(t[k] / most)
        m.m[1] = Real(t[3] / most)
        m.m[3] = m.m[1]
        m.m[2] = Real(t[4] / most)
        m.m[6] = m.m[2]
        m.m[5] = Real(t[5] / most)
        m.m[7] = m.m[5]
        # a cube's tensor is a multiple of the identity but for rounding: leave its axes
        var off = max(abs(m.m[1]), max(abs(m.m[2]), abs(m.m[5])))
        var axes = Mat3x3.identity()
        var lam = Vec3(m.m[0], m.m[4], m.m[8], 0)
        if off > 1e-6:
            var e = sym_eigen3(m)
            lam = e[0]
            axes = e[1].copy()
        self.turn = _quat_of(axes)
        self.center = Vec3(Real(com[0]), Real(com[1]), Real(com[2]), 0)
        self.volume = Real(vol)
        self.inertia = Vec3(lam[0], lam[1], lam[2], 0) * Real(most)
        var back = self.turn.conjugate()
        var body = List[Vec3](capacity=h.nv())
        for i in range(h.nv()):
            var p = Vec3(Real(h.v[3 * i] - com[0]), Real(h.v[3 * i + 1] - com[1]), Real(h.v[3 * i + 2] - com[2]), 0)
            body.append(back.rotate(p))
        if not self._faces(h, body, size * _FLAT):
            if not self._faces(h, body, 0):
                raise Error("Hull3: its faces do not close")
        if len(self.v) > HULL_MAX_VERTICES or len(self.edges) > HULL_MAX_EDGES:
            raise Error("Hull3: more than 64 vertices or 128 edges")
        self.inner = Real.max
        for k in range(len(self.offset)):
            self.inner = min(self.inner, self.offset[k])
        for p in self.v:
            self.outer = max(self.outer, sqrt(dot(p, p)))
        var by = HULL_INSET * self.inner
        for p in self.v:
            self.core.append(self._behind(p, by))

    def _behind(self, p: Vec3, by: Real) -> Vec3:
        """A point near `p` that is `by` behind every face: moved to the plane
        it is farthest over, again and again."""
        var x = p
        for _ in range(64):
            var worst = Real(1e-3) * by
            var over = -1
            for f in range(len(self.normal)):
                var d = dot(self.normal[f], x) - self.offset[f] + by
                if d > worst:
                    worst = d
                    over = f
            if over < 0:
                return x
            x = x - self.normal[over] * worst
        # sharp corners take long: the rest of the way straight to the middle
        var t: Real = 1
        for f in range(len(self.normal)):
            var d = dot(self.normal[f], x)
            if d > self.offset[f] - by:
                t = min(t, (self.offset[f] - by) / d)
        return x * t

    def _faces(mut self, h: Polytope, body: List[Vec3], tol: Float64) -> Bool:
        """Joins the triangles in one plane; False when a face's rim is not
        one loop, or an edge has not two faces."""
        self.v.clear()
        self.normal.clear()
        self.offset.clear()
        self.start = [0]
        self.loop.clear()
        self.edges.clear()
        var nt = h.nt()
        var normals = List[Float64](capacity=3 * nt)
        var area = List[Float64](capacity=nt)
        for f in range(nt):
            var a = 3 * h.t[3 * f]
            var b = 3 * h.t[3 * f + 1]
            var c = 3 * h.t[3 * f + 2]
            var x0 = h.v[b] - h.v[a]
            var x1 = h.v[b + 1] - h.v[a + 1]
            var x2 = h.v[b + 2] - h.v[a + 2]
            var y0 = h.v[c] - h.v[a]
            var y1 = h.v[c + 1] - h.v[a + 1]
            var y2 = h.v[c + 2] - h.v[a + 2]
            var n0 = x1 * y2 - x2 * y1
            var n1 = x2 * y0 - x0 * y2
            var n2 = x0 * y1 - x1 * y0
            normals.append(n0)
            normals.append(n1)
            normals.append(n2)
            area.append(sqrt(n0 * n0 + n1 * n1 + n2 * n2))
        var face_of = List[Int](length=nt, fill=-1)
        var nf = 0
        while True:
            # the largest triangle left has the most accurate plane
            var seed = -1
            for f in range(nt):
                if face_of[f] < 0 and (seed < 0 or area[f] > area[seed]):
                    seed = f
            if seed < 0:
                break
            face_of[seed] = nf
            if tol > 0 and area[seed] > 0:
                var s = 1 / area[seed]
                var p = 3 * h.t[3 * seed]
                var grown = True
                while grown:
                    grown = False
                    for f in range(nt):
                        if face_of[f] >= 0 or not _beside(h, f, face_of, nf):
                            continue
                        var fits = True
                        for k in range(3):
                            var q = 3 * h.t[3 * f + k]
                            var d = (
                                (h.v[q] - h.v[p]) * normals[3 * seed]
                                + (h.v[q + 1] - h.v[p + 1]) * normals[3 * seed + 1]
                                + (h.v[q + 2] - h.v[p + 2]) * normals[3 * seed + 2]
                            ) * s
                            fits = fits and abs(d) <= tol
                        if fits:
                            face_of[f] = nf
                            grown = True
            nf += 1
        var index = List[Int](length=len(body), fill=-1)
        var back = self.turn.conjugate()
        for g in range(nf):
            var sum0: Float64 = 0
            var sum1: Float64 = 0
            var sum2: Float64 = 0
            var rim_a = List[Int]()
            var rim_b = List[Int]()
            var rim_f = List[Int]()
            for f in range(nt):
                if face_of[f] != g:
                    continue
                sum0 += normals[3 * f]
                sum1 += normals[3 * f + 1]
                sum2 += normals[3 * f + 2]
                for k in range(3):
                    var a = h.t[3 * f + k]
                    var b = h.t[3 * f + (k + 1) % 3]
                    var other = _across(h, a, b, face_of)
                    if other < 0:
                        return False
                    if other != g:
                        rim_a.append(a)
                        rim_b.append(b)
                        rim_f.append(other)
            if len(rim_a) < 3:
                return False
            var at = 0
            for _ in range(len(rim_a)):
                var a = rim_a[at]
                var b = rim_b[at]
                if index[a] < 0:
                    index[a] = len(self.v)
                    self.v.append(body[a])
                if index[b] < 0:
                    index[b] = len(self.v)
                    self.v.append(body[b])
                self.loop.append(index[a])
                if g < rim_f[at]:
                    self.edges.append(HullEdge(index[a], index[b], g, rim_f[at]))
                var next = -1
                for j in range(len(rim_a)):
                    if rim_a[j] == b:
                        next = j if next < 0 else -2
                if next < 0:
                    return False
                at = next
            if at != 0 or len(self.loop) - self.start[g] != len(rim_a):
                return False
            self.start.append(len(self.loop))
            var l = sqrt(sum0 * sum0 + sum1 * sum1 + sum2 * sum2)
            if not (l > 0):
                return False
            self.normal.append(back.rotate(Vec3(Real(sum0 / l), Real(sum1 / l), Real(sum2 / l), 0)))
        for g in range(nf):
            var most = -Real.max
            for p in self.v:
                most = max(most, dot(self.normal[g], p))
            self.offset.append(most)
        return len(self.v) - len(self.edges) + nf == 2


def _size(h: Polytope) -> Float64:
    var b = h.bounds()
    return max(b[3] - b[0], max(b[4] - b[1], b[5] - b[2]))


def _across(h: Polytope, a: Int, b: Int, face_of: List[Int]) -> Int:
    """The face of the triangle with the edge b -> a."""
    for f in range(h.nt()):
        for k in range(3):
            if h.t[3 * f + k] == b and h.t[3 * f + (k + 1) % 3] == a:
                return face_of[f]
    return -1


def _beside(h: Polytope, f: Int, face_of: List[Int], g: Int) -> Bool:
    for k in range(3):
        if _across(h, h.t[3 * f + k], h.t[3 * f + (k + 1) % 3], face_of) == g:
            return True
    return False


def _quat_of(m: Mat3x3) -> Quat:
    """Of a rotation matrix whose columns are the axes."""
    var a = m.m[0]
    var b = m.m[4]
    var c = m.m[8]
    var q: Quat
    if a + b + c > 0:
        var s = sqrt(a + b + c + 1) * 2
        q = Quat((m.m[7] - m.m[5]) / s, (m.m[2] - m.m[6]) / s, (m.m[3] - m.m[1]) / s, s / 4)
    elif a > b and a > c:
        var s = sqrt(1 + a - b - c) * 2
        q = Quat(s / 4, (m.m[1] + m.m[3]) / s, (m.m[2] + m.m[6]) / s, (m.m[7] - m.m[5]) / s)
    elif b > c:
        var s = sqrt(1 + b - a - c) * 2
        q = Quat((m.m[1] + m.m[3]) / s, s / 4, (m.m[5] + m.m[7]) / s, (m.m[2] - m.m[6]) / s)
    else:
        var s = sqrt(1 + c - a - b) * 2
        q = Quat((m.m[2] + m.m[6]) / s, (m.m[5] + m.m[7]) / s, s / 4, (m.m[3] - m.m[1]) / s)
    return q.normalized()
