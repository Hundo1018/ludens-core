"""Static level geometry of `World[3]`: a triangle mesh or a height field, and
what lies across each edge of its triangles (ROADMAP 17.107).

The data and the search for the triangles near a box are those of
`collision.trimesh`. Added here is, per edge, the direction in which the
neighbour ends there (`away`). A contact normal at an edge is one that a body
over the whole surface can have only when it lies between the normals of the
two triangles; `collide_ground` leaves out the others, so a body that slides
over the seams of a flat floor does not catch on them.

Neighbours are found by the place of the corners, not by their index: many
files give every triangle corners of its own.

References: Jolt's active edges (https://jrouwe.github.io/JoltPhysics/);
Box2D's chain shapes, whose segments know the points before and after them.
"""

from std.collections import Dict
from std.math import isfinite, sqrt
from geometry.aabb import AABB
from geometry.vec import Real, Vec3, cross, dot
from collision.trimesh import HeightField, TriMesh

comptime _NO_AREA: Real = 1e-6  # of the longest side squared: a triangle this thin has no normal


@fieldwise_init
struct Tri3(Copyable, ImplicitlyCopyable, Movable):
    """Counterclockwise about `n`; `n` is 0 without an area."""

    var a: Vec3
    var b: Vec3
    var c: Vec3
    var n: Vec3

    @staticmethod
    def of(a: Vec3, b: Vec3, c: Vec3) -> Self:
        var u = b - a
        var v = c - a
        var w = c - b
        var n = cross(u, v)
        var l = sqrt(dot(n, n))
        var long = max(dot(u, u), max(dot(v, v), dot(w, w)))
        return Self(a, b, c, n / l if l > _NO_AREA * long else Vec3(0, 0, 0, 0))

    def flat(self) -> Bool:
        return dot(self.n, self.n) == 0


@fieldwise_init
struct _Corner(Copyable, ImplicitlyCopyable, Movable):
    var p: Vec3
    var i: Int


def _cmp_corner(a: _Corner, b: _Corner) -> Bool:
    for k in range(3):
        if a.p[k] != b.p[k]:
            return a.p[k] < b.p[k]
    return a.i < b.i


struct Ground3(Copyable, Movable):
    var is_field: Bool  # solid below; a mesh is a sheet that holds from both sides
    var mesh: TriMesh
    var grid: HeightField
    var far: List[Int32]  # mesh: 3 t + k -> the corner of the triangle across edge k that is not on it, -1 none
    var lo: Vec3
    var hi: Vec3

    def __init__(out self, var mesh: TriMesh) raises:
        self.is_field = False
        self.grid = HeightField(List[Real](), 0, 0, 1)
        self.far = List[Int32]()
        self.lo = Vec3(0, 0, 0, 0)
        self.hi = Vec3(0, 0, 0, 0)
        self.mesh = mesh^
        if self.mesh.ntri() == 0:
            raise Error("Ground3: a mesh without triangles")
        for x in self.mesh.v:
            if not isfinite(x):
                raise Error("Ground3: a corner of the mesh is not finite")
        var b = self.mesh.bounds()
        self.lo = b.min
        self.hi = b.max
        self._find_neighbours()

    def __init__(out self, var grid: HeightField) raises:
        self.is_field = True
        self.mesh = TriMesh(List[Real](), List[Int]())
        self.far = List[Int32]()
        self.lo = Vec3(0, 0, 0, 0)
        self.hi = Vec3(0, 0, 0, 0)
        self.grid = grid^
        if self.grid.nx < 2 or self.grid.nz < 2:
            raise Error("Ground3: a height field needs 2 x 2 heights")
        for x in self.grid.h:
            if not isfinite(x):
                raise Error("Ground3: a height is not finite")
        var b = self.grid.bounds()
        self.lo = b.min
        self.hi = b.max

    def _find_neighbours(mut self):
        var nv = len(self.mesh.v) // 3
        var by_place = List[_Corner](capacity=nv)
        for i in range(nv):
            by_place.append(_Corner(self._vert(i), i))
        sort(by_place, _cmp_corner)
        var first = List[Int](length=nv, fill=0)  # of the corners in one place
        for k in range(nv):
            var i = by_place[k].i
            var same = k > 0 and by_place[k].p == by_place[k - 1].p
            first[i] = first[by_place[k - 1].i] if same else i
        var nt = self.mesh.ntri()
        self.far = List[Int32](length=3 * nt, fill=-1)
        var seen = Dict[Int, Int]()  # edge -> 3 t + k of the first triangle on it, -1 when it had its second
        for t in range(nt):
            if self.tri(t).flat():
                continue
            for k in range(3):
                var i = first[self.mesh.idx[3 * t + k]]
                var j = first[self.mesh.idx[3 * t + (k + 1) % 3]]
                var key = min(i, j) * nv + max(i, j)
                var other = seen.get(key, -2)
                if other == -2:
                    seen[key] = 3 * t + k
                elif other >= 0:
                    self.far[3 * t + k] = Int32(self._opposite(other))
                    self.far[other] = Int32(self._opposite(3 * t + k))
                    seen[key] = -1

    def _opposite(self, side: Int) -> Int:
        return self.mesh.idx[side // 3 * 3 + (side % 3 + 2) % 3]

    @always_inline
    def _vert(self, i: Int) -> Vec3:
        return Vec3(self.mesh.v[3 * i], self.mesh.v[3 * i + 1], self.mesh.v[3 * i + 2], 0)

    @always_inline
    def _post(self, ix: Int, iz: Int) -> Vec3:
        return Vec3(self.grid.ox + Real(ix) * self.grid.cell, self.grid.h[iz * self.grid.nx + ix], self.grid.oz + Real(iz) * self.grid.cell, 0)

    @always_inline
    def _posts(self, t: Int) -> SIMD[DType.int32, 8]:
        """The corners (x, z) of triangle `t` of the field, as `HeightField.tri`."""
        var row = (self.grid.nx - 1) * 2
        var z = Int32(t // row)
        var x = Int32((t % row) // 2)
        if ((x + z) & 1) == 0:
            if t % 2 == 0:
                return SIMD[DType.int32, 8](x, z, x, z + 1, x + 1, z + 1, 0, 0)
            return SIMD[DType.int32, 8](x, z, x + 1, z + 1, x + 1, z, 0, 0)
        if t % 2 == 0:
            return SIMD[DType.int32, 8](x, z, x, z + 1, x + 1, z, 0, 0)
        return SIMD[DType.int32, 8](x + 1, z, x, z + 1, x + 1, z + 1, 0, 0)

    def tri(self, t: Int) -> Tri3:
        if self.is_field:
            var p = self._posts(t)
            return Tri3.of(self._post(Int(p[0]), Int(p[1])), self._post(Int(p[2]), Int(p[3])), self._post(Int(p[4]), Int(p[5])))
        return Tri3.of(self._vert(self.mesh.idx[3 * t]), self._vert(self.mesh.idx[3 * t + 1]), self._vert(self.mesh.idx[3 * t + 2]))

    def _across(self, t: Int, k: Int) -> Optional[Vec3]:
        """The corner of the triangle across edge `k` that is not on it."""
        if not self.is_field:
            var f = Int(self.far[3 * t + k])
            return None if f < 0 else Optional(self._vert(f))
        var p = self._posts(t)
        var j = (k + 1) % 3
        var o = (k + 2) % 3
        var ax = Int(p[2 * k])
        var az = Int(p[2 * k + 1])
        var bx = Int(p[2 * j])
        var bz = Int(p[2 * j + 1])
        var ox = Int(p[2 * o])
        var oz = Int(p[2 * o + 1])
        if ax != bx and az != bz:  # the cell's diagonal
            return self._post(ax + bx - ox, az + bz - oz)
        # the cell on the other side; its diagonal starts at one end of the edge
        var x = min(ax, bx)
        var z = min(az, bz)
        if ax == bx:
            x = ax if ox < ax else ax - 1
        else:
            z = az if oz < az else az - 1
        if x < 0 or z < 0 or x > self.grid.nx - 2 or z > self.grid.nz - 2:
            return None
        var at_a = ((ax - x) == (az - z)) == (((x + z) & 1) == 0)
        return self._post(2 * x + 1 - (ax if at_a else bx), 2 * z + 1 - (az if at_a else bz))

    def away(self, t: Int, k: Int) -> Optional[Vec3]:
        """In the plane of the triangle across edge `k` (from corner k to the
        next), square to the edge: out of that triangle. None when there is
        no other triangle, or more than one."""
        var f = self._across(t, k)
        if not f:
            return None
        var r = self.tri(t)
        var from_v = r.a if k == 0 else (r.b if k == 1 else r.c)
        var to_v = r.b if k == 0 else (r.c if k == 1 else r.a)
        var u = to_v - from_v
        var o = f.value() - from_v
        o = u * (dot(o, u) / dot(u, u)) - o
        var l = dot(o, o)
        return None if l == 0 else Optional(o / sqrt(l))

    def near(self, lo: Vec3, hi: Vec3, mut out: List[Int]):
        """The triangles whose boxes meet the box."""
        out.clear()
        if self.is_field:
            self.grid.candidates(AABB[3](lo, hi), out)
        else:
            self.mesh.candidates(AABB[3](lo, hi), out)
