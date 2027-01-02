"""Static level geometry: triangle meshes and heightfields.

Everything the solver could stand on until now was a closed convex body. A
level is not convex, so there was no way to express one — the gap that makes
this table stakes rather than a refinement.

The contact itself is not new work. A triangle IS a convex hull, just a
degenerate one with three vertices and a single face, so `collision/hull.mojo`
already knows how to clip a box or a hull against it. What static geometry adds
is the MIDPHASE: a level has thousands of triangles and a falling crate touches
three of them, so the question is which triangles to hand to the narrowphase.

Two answers are implemented, because they scale differently and the engine's
rule is that comparable methods get compared:

  `TriMesh`     — arbitrary soup, indexed by a BVH over triangle boxes. Handles
                  overhangs, walls, and anything an artist exports. Query cost
                  is O(log T) plus the overlap set.
  `HeightField` — a regular grid sampled as a height per cell corner, with the
                  triangulation left implicit. Cannot express an overhang, but
                  the candidate lookup is arithmetic: clamp the query box to
                  cell indices and read them off, no tree, no memory to touch
                  outside the footprint. O(1) in the terrain's size.

They expose the same two operations (`candidates`, `tri`), so the solver has
one code path and the benchmark can put them side by side on identical terrain.

Vertex storage is flat `List[Real]`, stride 3. On this nightly a `List[Vec3]`
silently loses its tail elements the moment it crosses a function boundary —
`collision/hull.mojo` carries the reduced probe.
"""

from diag.local_list import LocalList
from std.math import sqrt, floor
from geometry.trig import cos, sin
from std.collections import Dict
from geometry.vec import Real, Vec3, dot, cross, length, normalize
from geometry.aabb import AABB
from spatial.bvh import BVH
from geometry.ray import Ray
from geometry.gjk import ConvexPoly


def _tri_normal(a: Vec3, b: Vec3, c: Vec3) -> Vec3:
    """Outward normal from the winding, or zero for a degenerate triangle.

    Degenerate triangles are returned as zero rather than skipped so that
    triangle indices stay stable: a mesh's triangle 7 must be triangle 7 after
    any change here, because contact warm-starting keys on that index."""
    var e1 = b - a
    var e2 = c - a
    var n = Vec3(
        e1[1] * e2[2] - e1[2] * e2[1],
        e1[2] * e2[0] - e1[0] * e2[2],
        e1[0] * e2[1] - e1[1] * e2[0],
        0,
    )
    var l = length(n)
    if l < 1e-12:
        return Vec3(0, 0, 0, 0)
    return n / l


def _flat_seam(a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> Bool:
    """Whether the triangles (a, b, c) and (a, b, d) are one flat piece cut
    along `a`-`b`: on either side of it and bent by no more than 2e-4 radians
    there, or by 0.01 mm at the corners `c` and `d`."""
    var e = b - a
    var n1 = cross(e, c - a)
    var n2 = cross(d - a, e)
    if dot(n1, n2) <= 0:
        return False
    var l1 = length(n1)
    var l2 = length(n2)
    # six times the volume of the four corners: over l1 the height of d above (a, b, c), over l2 that of c
    var v = abs(dot(d - a, n1))
    return v <= max(Real(2e-4) * l1 * l2 / length(e), Real(1e-5) * min(l1, l2))


def closest_point_on_triangle(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Vec3:
    """Closest point on triangle (a, b, c) to `p` (Ericson, Real-Time
    Collision Detection 5.1.5): region tests via barycentric coordinates
    that degrade gracefully to an edge or a vertex, never dividing by a
    zero triangle area on the path actually taken. Used by 17.0f's
    soft-particle-vs-mesh query (F4b) so a lattice resting on a trimesh or
    heightfield gets an exact surface point instead of the level-sized fake
    sphere the old code substituted."""
    var ab = b - a
    var ac = c - a
    var ap = p - a
    var d1 = dot(ab, ap)
    var d2 = dot(ac, ap)
    if d1 <= 0 and d2 <= 0:
        return a
    var bp = p - b
    var d3 = dot(ab, bp)
    var d4 = dot(ac, bp)
    if d3 >= 0 and d4 <= d3:
        return b
    var vc = d1 * d4 - d3 * d2
    if vc <= 0 and d1 >= 0 and d3 <= 0:
        var v = d1 / (d1 - d3)
        return a + ab * v
    var cp = p - c
    var d5 = dot(ab, cp)
    var d6 = dot(ac, cp)
    if d6 >= 0 and d5 <= d6:
        return c
    var vb = d5 * d2 - d1 * d6
    if vb <= 0 and d2 >= 0 and d6 <= 0:
        var w = d2 / (d2 - d6)
        return a + ac * w
    var va = d3 * d6 - d5 * d4
    if va <= 0 and (d4 - d3) >= 0 and (d5 - d6) >= 0:
        var w2 = (d4 - d3) / ((d4 - d3) + (d5 - d6))
        return b + (c - b) * w2
    var denom = 1 / (va + vb + vc)
    var v2 = vb * denom
    var w3 = vc * denom
    return a + ab * v2 + ac * w3


def _material_ids(ids: List[Int], ntri: Int, who: String) raises -> List[UInt16]:
    var out = List[UInt16]()
    if len(ids) == 0:
        return out^
    if len(ids) != ntri:
        raise Error(who + ": one material id per triangle expected")
    out.reserve(ntri)
    for t in range(ntri):
        if ids[t] < 0 or ids[t] > 65535:
            raise Error(who + ": material id must be in 0 .. 65535")
        out.append(UInt16(ids[t]))
    return out^


comptime Triangles = LocalList[Int, 64]
"""The triangles of a mesh near a body, by number."""


struct TriMesh(Copyable, Movable, Deinitable):
    """A static triangle soup with a BVH midphase.

    Normals are stored per triangle rather than recomputed per query. They are
    the reason mesh contact works at all: the narrowphase picks its separating
    axis by minimum penetration over the two shapes' face normals, and a
    triangle contributes exactly one — its own. Without it a crate landing on a
    ramp would be pushed along whichever of ITS faces happened to overlap
    least, which is the box's axis, not the slope's.

    Contacts block from both sides (`contact_gen._facing`, ROADMAP 17.46):
    the winding only says which side is the front. A `HeightField` has one
    solid side."""

    var v: List[Real]  # vertices, stride 3
    var idx: List[Int]  # 3 vertex indices per triangle
    var nrm: List[Real]  # one outward normal per triangle, stride 3
    # ROADMAP 17.45: per triangle, bit k set = edge (v_k, v_{k+1}) is ACTIVE
    # (a crease or a boundary). A bare `TriMesh` has every edge active;
    # `ColliderSet.add_trimesh` computes flags with `ACTIVE_ANGLE_DEFAULT`
    # (17.19), `geometry.mesh_bake.active_edges` computes them from a baked
    # mesh, and `contact_gen.try_mesh_pair` then stops flat seams between
    # coplanar triangles from producing edge normals.
    var active: List[UInt8]
    # ROADMAP 17.46: per triangle, bit k set = edge (v_k, v_{k+1}) is CONVEX
    # seen from the front (the neighbour bends away behind this triangle by
    # more than `classify_edges`' angle). A body whose closest point is such an
    # edge is beside or above the neighbour, not behind this triangle.
    var convex: List[UInt8]
    # ROADMAP 17.19: per triangle, bit k set = edge (v_k, v_{k+1}) is a cut
    # through one flat piece (`_flat_seam`) of one material. A body feels no
    # such cut (`contact_gen._flat_contact`). Computed with `active`, for the
    # materials set at the time and again by `set_materials`.
    var flat: List[UInt8]
    # ROADMAP 17.53: per-triangle surface material id (empty = none set;
    # `ColliderSet.material` then reports -1)
    var material: List[UInt16]
    var bvh: BVH[3]
    # ROADMAP 17.19: True while `active` holds the flags `ColliderSet.add_trimesh`
    # computed with `ACTIVE_ANGLE_DEFAULT`; a snapshot then omits them (they
    # are recomputed on load). Cleared by `set_active_edges` / `set_active_angle`.
    var default_active: Bool

    def __init__(out self, verts: List[Real], indices: List[Int]) raises:
        """Audit E13: `indices` not a multiple of 3 leaves a partial trailing
        triangle whose missing vertex silently reads whatever `_vert`
        happens to compute from out-of-range `self.v` offsets; an index
        `>= len(verts) // 3` is a straight out-of-bounds read in `_vert`.
        Both are caught once here rather than left as UB the first time
        `tri()`/`_vert()` is called during BVH construction just below."""
        if len(indices) % 3 != 0:
            raise Error("TriMesh: len(indices) must be a multiple of 3")
        var nverts = len(verts) // 3
        for i in range(len(indices)):
            if indices[i] < 0 or indices[i] >= nverts:
                raise Error("TriMesh: vertex index out of range")
        self.v = List[Real](capacity=len(verts))
        for i in range(len(verts)):
            self.v.append(verts[i])
        self.idx = List[Int](capacity=len(indices))
        for i in range(len(indices)):
            self.idx.append(indices[i])
        var nt = len(self.idx) // 3
        self.nrm = List[Real](capacity=3 * nt)
        self.active = List[UInt8](capacity=nt)
        for _ in range(nt):
            self.active.append(7)
        self.convex = List[UInt8](length=nt, fill=0)
        self.flat = List[UInt8](length=nt, fill=0)
        self.material = List[UInt16]()
        self.default_active = False
        self.bvh = BVH[3]()  # before any self method call: all fields must be live
        var boxes = List[AABB[3]](capacity=nt)
        var proxies = List[Int](capacity=nt)
        for t in range(nt):
            var a = self._vert(self.idx[3 * t])
            var b = self._vert(self.idx[3 * t + 1])
            var c = self._vert(self.idx[3 * t + 2])
            var n = _tri_normal(a, b, c)
            self.nrm.append(n[0])
            self.nrm.append(n[1])
            self.nrm.append(n[2])
            var lo = Vec3(0, 0, 0, 0)
            var hi = Vec3(0, 0, 0, 0)
            comptime for k in range(3):
                lo[k] = min(a[k], min(b[k], c[k]))
                hi[k] = max(a[k], max(b[k], c[k]))
            boxes.append(AABB[3](lo, hi))
            proxies.append(t)
        if nt > 0:
            # SAH: a level is built once and queried every step of every frame,
            # so build time is the cheap side of the trade by a wide margin.
            self.bvh.build_boxes(boxes, proxies, sah=True)

    def _edge_neighbours(self) -> List[Int]:
        """Per triangle edge (3 t + k) the triangle across it: -1 a boundary,
        -2 an edge shared by more than two."""
        var nt = self.ntri()
        var first = Dict[Int, Int]()  # edge key -> first triangle * 3 + edge
        var other = List[Int](length=3 * nt, fill=-1)  # neighbour triangle per edge, -2 = shared by > 2
        var nv = len(self.v) // 3 + 1
        for t in range(nt):
            for k in range(3):
                var a = self.idx[3 * t + k]
                var b = self.idx[3 * t + (k + 1) % 3]
                var key = min(a, b) * nv + max(a, b)
                var f = first.get(key, -1)
                if f < 0:
                    first[key] = 3 * t + k
                else:
                    var t0 = f // 3
                    if other[f] == -1:
                        other[f] = t
                        other[3 * t + k] = t0
                    else:
                        other[f] = -2
                        other[3 * t + k] = -2
        return other^

    def classify_edges(mut self, angle: Real, active: Bool = True):
        """Fill `convex` and `flat`, and `active` unless the caller installs
        its own flags, from one pass over the edges (`ColliderSet.add_trimesh`)."""
        var other = self._edge_neighbours()
        self._find_convex(other, angle)
        self._find_flat(other)
        if active:
            self._find_active(other, angle)

    def _find_convex(mut self, other: List[Int], angle: Real):
        """The triangle across the edge lies behind this one's plane by more
        than `angle` radians."""
        var sa = sin(angle)
        for t in range(self.ntri()):
            var bits = UInt8(0)
            var n = Vec3(self.nrm[3 * t], self.nrm[3 * t + 1], self.nrm[3 * t + 2], 0)
            for k in range(3):
                var o = other[3 * t + k]
                if o < 0:
                    continue
                var a = self._vert(self.idx[3 * t + k])
                var e = self._vert(self.idx[3 * t + (k + 1) % 3]) - a
                var el = length(e)
                # the neighbour's vertex off the shared edge
                var far = Vec3(0, 0, 0, 0)
                for q in range(3):
                    var vi = self.idx[3 * o + q]
                    if vi != self.idx[3 * t + k] and vi != self.idx[3 * t + (k + 1) % 3]:
                        far = self._vert(vi) - a
                if el > 0 and dot(far, n) < -sa * length(cross(far, e)) / el:
                    bits |= UInt8(1) << UInt8(k)
            self.convex[t] = bits

    def _find_flat(mut self, other: List[Int]):
        for t in range(self.ntri()):
            var bits = UInt8(0)
            for k in range(3):
                var o = other[3 * t + k]
                if o < 0 or (len(self.material) > 0 and self.material[o] != self.material[t]):
                    continue
                var i = self.idx[3 * t + k]
                var j = self.idx[3 * t + (k + 1) % 3]
                var c = self._vert(self.idx[3 * t + (k + 2) % 3])
                for q in range(3):
                    var far = self.idx[3 * o + q]
                    if far != i and far != j and _flat_seam(self._vert(i), self._vert(j), c, self._vert(far)):
                        bits |= UInt8(1) << UInt8(k)
            self.flat[t] = bits

    def set_active_angle(mut self, angle: Real):
        """Compute the active-edge flags from the mesh itself (ROADMAP 17.19):
        an edge shared by exactly two triangles (same vertex indices) whose
        normals differ by at most `angle` radians is inactive; boundary
        edges, creases and edges shared by more than two stay active. A
        negative angle makes every edge active again. The same rule as
        `HeightField.set_active_angle`, for meshes whose seams share
        vertices."""
        var nt = self.ntri()
        self.default_active = False
        if angle < 0:
            for t in range(nt):
                self.active[t] = 7
            return
        var other = self._edge_neighbours()
        self._find_active(other, angle)
        self._find_flat(other)

    def _find_active(mut self, other: List[Int], angle: Real):
        var nt = self.ntri()
        var c = cos(angle)
        for t in range(nt):
            var bits = UInt8(0)
            var n0 = Vec3(self.nrm[3 * t], self.nrm[3 * t + 1], self.nrm[3 * t + 2], 0)
            for k in range(3):
                var o = other[3 * t + k]
                var act = True
                if o >= 0:
                    var n1 = Vec3(self.nrm[3 * o], self.nrm[3 * o + 1], self.nrm[3 * o + 2], 0)
                    act = dot(n0, n1) < c
                if act:
                    bits |= UInt8(1) << UInt8(k)
            self.active[t] = bits

    def set_active_edges(mut self, flags: List[UInt8]) raises:
        """Install per-triangle active-edge flags (see the field)."""
        if len(flags) != self.ntri():
            raise Error("TriMesh.set_active_edges: one flag byte per triangle expected")
        self.default_active = False
        for t in range(len(flags)):
            self.active[t] = flags[t] & 7

    def set_materials(mut self, ids: List[Int]) raises:
        """Per-triangle surface material ids (ROADMAP 17.53), 0..65535; an
        empty list clears them."""
        self.put_materials(_material_ids(ids, self.ntri(), "TriMesh.set_materials"))

    def put_materials(mut self, var ids: List[UInt16]):
        """`set_materials` with ids that are known to fit."""
        self.material = ids^
        self._find_flat(self._edge_neighbours())

    def _vert(self, i: Int) -> Vec3:
        return Vec3(self.v[3 * i], self.v[3 * i + 1], self.v[3 * i + 2], 0)

    def ntri(self) -> Int:
        return len(self.idx) // 3

    def tri(self, t: Int) -> ConvexPoly[3]:
        var p = ConvexPoly[3]()
        p.add(self._vert(self.idx[3 * t]))
        p.add(self._vert(self.idx[3 * t + 1]))
        p.add(self._vert(self.idx[3 * t + 2]))
        return p^

    def tri_faces(self, t: Int) -> LocalList[Real, 3]:
        """The triangle's single face normal, flat — the `faces_b` the hull
        narrowphase expects. EMPTY for a zero-area triangle, which is how the
        solver is told to skip it: such a triangle is still a perfectly valid
        convex object (a segment or a point), so GJK will happily report a hit
        against it and a crate will come to rest balanced on a mathematical
        line. Having no surface, it must contribute no contact."""
        var f = LocalList[Real, 3]()
        var n = Vec3(self.nrm[3 * t], self.nrm[3 * t + 1], self.nrm[3 * t + 2], 0)
        if length(n) < 0.5:  # stored normals are unit or exactly zero
            return f^
        f.append(n[0])
        f.append(n[1])
        f.append(n[2])
        return f^

    def candidates(self, box: AABB[3], mut out: List[Int]):
        """The same, added to a `List`."""
        var tris = Triangles()
        self.candidates(box, tris)
        for t in tris.items():
            out.append(t)

    def candidates(self, box: AABB[3], mut out: Triangles):
        self.bvh.query_region(box, out)

    def ray_candidates(self, o: Vec3, d: Vec3, max_t: Real, mut out: List[Int]):
        """Triangles whose BVH boxes the ray segment enters (ROADMAP 17.53),
        or passes nearer than rounding can move it (#505)."""
        if self.bvh.root < 0:
            return
        var box = self.bvh.nodes[self.bvh.root].box
        var big = Real(0)
        for k in range(3):
            big = max(big, max(abs(o[k]), max(abs(box.min[k]), abs(box.max[k]))))
        self.bvh.ray_leaves(Ray[3](o, d, max_t), out, SLACK * big)

    def bounds(self) -> AABB[3]:
        var n = len(self.v) // 3
        if n == 0:
            return AABB[3](Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0))
        var lo = self._vert(0)
        var hi = self._vert(0)
        for i in range(1, n):
            var p = self._vert(i)
            comptime for k in range(3):
                lo[k] = min(lo[k], p[k])
                hi[k] = max(hi[k], p[k])
        return AABB[3](lo, hi)


comptime SLACK: Real = 1e-6  # of the largest coordinate: some 8 roundings of a 32-bit position (#505)


@always_inline
def _within(o: Real, inv: Real, lo: Real, hi: Real, t0: Real, t1: Real) -> Tuple[Real, Real]:
    """The part of [t0, t1] in which o + t / inv is in [lo, hi] (`inv` 0: o itself); its end before its start when there is none."""
    if inv == 0:
        return (t0, t1) if o >= lo and o <= hi else (Real(1), Real(0))
    var a = (lo - o) * inv
    var b = (hi - o) * inv
    return (max(t0, min(a, b)), min(t1, max(a, b)))


comptime BLOCK_SIDE = 16  # corners along one side of a heightfield's block (bounds summary, undo)
comptime BLOCK_CORNERS = BLOCK_SIDE * BLOCK_SIDE


struct HeightField(Copyable, Movable, Deinitable):
    """A regular grid of heights, triangulated implicitly.

    `oy + h[iz * nx + ix]` is the height at grid corner (ix, iz); the cell between
    four corners is two triangles split along its (ix+iz) diagonal, alternating
    per cell so the tessellation has no directional bias — a ball rolled across
    a uniform slope should not drift sideways because every diagonal ran the
    same way.

    The triangles are never stored. `candidates` converts a query box straight
    into a range of cell indices, which is what makes this O(1) in the size of
    the terrain instead of O(log T): a 512x512 field is 522,242 triangles that
    a BVH would have to be built over, sorted, and traversed, and none of that
    memory is touched here."""

    var h: List[Real]
    var nx: Int
    var nz: Int
    var cell: Real
    var ox: Real  # world x of grid corner (0, 0)
    var oz: Real
    var oy: Real  # added to every height: a field is moved by its origin, `h` stays what it was made with or dug to (#458)
    # ROADMAP 17.30: min/max height of each BLOCK_SIDE x BLOCK_SIDE block of corners, so a
    # local edit re-derives the field's vertical bounds from the touched
    # blocks plus the block table instead of rescanning every height.
    var bmin: List[Real]
    var bmax: List[Real]
    var nbx: Int
    var nbz: Int
    # ROADMAP 17.45: cosine of the crease angle above which an edge is active;
    # 2 (the default) = every edge active, the old behaviour bit for bit.
    var active_cos: Real
    var material: List[UInt16]  # ROADMAP 17.53: per triangle; empty = none

    def __init__(
        out self, heights: List[Real], nx: Int, nz: Int,
        cell: Real, ox: Real = 0, oz: Real = 0,
    ) raises:
        """Audit E13: `len(heights) != nx * nz` misaligns every `h[iz * nx +
        ix]` lookup in `_corner` from the caller's grid intent (silent
        truncation or an out-of-bounds read, depending on direction);
        `cell <= 0` divides by zero/flips sign in `_coord` and every caller
        of it (`candidates`' cell-range clamp, `to_trimesh`'s corner-index
        recovery)."""
        if len(heights) != nx * nz:
            raise Error("HeightField: len(heights) must equal nx * nz")
        if cell <= 0:
            raise Error("HeightField: cell must be > 0")
        self.h = List[Real](capacity=len(heights))
        for i in range(len(heights)):
            self.h.append(heights[i])
        self.nx = nx
        self.nz = nz
        self.cell = cell
        self.ox = ox
        self.oz = oz
        self.oy = 0
        self.nbx = (nx + BLOCK_SIDE - 1) // BLOCK_SIDE
        self.nbz = (nz + BLOCK_SIDE - 1) // BLOCK_SIDE
        self.active_cos = 2
        self.material = List[UInt16]()
        self.bmin = List[Real](length=self.nbx * self.nbz, fill=0)
        self.bmax = List[Real](length=self.nbx * self.nbz, fill=0)
        for bz in range(self.nbz):
            for bx in range(self.nbx):
                self._refresh_block(bx, bz)

    def _refresh_block(mut self, bx: Int, bz: Int):
        var lo = Real.max
        var hi = -Real.max
        for iz in range(bz * BLOCK_SIDE, min((bz + 1) * BLOCK_SIDE, self.nz)):
            for ix in range(bx * BLOCK_SIDE, min((bx + 1) * BLOCK_SIDE, self.nx)):
                var y = self.h[iz * self.nx + ix]
                lo = min(lo, y)
                hi = max(hi, y)
        self.bmin[bz * self.nbx + bx] = lo
        self.bmax[bz * self.nbx + bx] = hi

    def height_at(self, ix: Int, iz: Int) -> Real:
        return self.oy + self.h[min(max(iz, 0), self.nz - 1) * self.nx + min(max(ix, 0), self.nx - 1)]

    def set_height(mut self, ix: Int, iz: Int, y: Real):
        """Set one corner to height `y` (ignored outside the grid)."""
        if ix < 0 or iz < 0 or ix >= self.nx or iz >= self.nz:
            return
        self.h[iz * self.nx + ix] = y - self.oy
        self._refresh_block(ix // BLOCK_SIDE, iz // BLOCK_SIDE)

    def _corners_in(self, cx: Real, cz: Real, radius: Real) -> Tuple[Int, Int, Int, Int]:
        """The first and last ix and iz a disc can reach; a last below its first when it misses the field."""
        return (
            max(Int((cx - radius - self.ox) / self.cell), 0),
            min(Int((cx + radius - self.ox) / self.cell) + 1, self.nx - 1),
            max(Int((cz - radius - self.oz) / self.cell), 0),
            min(Int((cz + radius - self.oz) / self.cell) + 1, self.nz - 1),
        )

    def blocks_in(self, cx: Real, cz: Real, radius: Real) -> List[Int]:
        """The blocks of 16 x 16 corners that `deform` with these arguments can change."""
        var out = List[Int]()
        if radius <= 0 or self.nx == 0 or self.nz == 0:
            return out^
        var ix0, ix1, iz0, iz1 = self._corners_in(cx, cz, radius)
        for bz in range(iz0 // BLOCK_SIDE, iz1 // BLOCK_SIDE + 1):
            for bx in range(ix0 // BLOCK_SIDE, ix1 // BLOCK_SIDE + 1):
                out.append(bz * self.nbx + bx)
        return out^

    def block_corners(self, b: Int) -> Tuple[Int, Int, Int, Int]:
        """Block `b`: its first ix and the one after its last, the same for iz."""
        var ix = b % self.nbx * BLOCK_SIDE
        var iz = b // self.nbx * BLOCK_SIDE
        return (ix, min(ix + BLOCK_SIDE, self.nx), iz, min(iz + BLOCK_SIDE, self.nz))

    def read_block(self, b: Int, mut out: List[Real]):
        """Append the `BLOCK_CORNERS` heights of block `b` as `h` has them (without `oy`), row by row; 0 where a block at the border has no corner."""
        var ix0, ix1, iz0, iz1 = self.block_corners(b)
        for iz in range(iz0, iz0 + BLOCK_SIDE):
            for ix in range(ix0, ix0 + BLOCK_SIDE):
                out.append(self.h[iz * self.nx + ix] if ix < ix1 and iz < iz1 else 0)

    def write_block(mut self, b: Int, h: List[Real], at: Int = 0):
        """Set the heights of block `b` from `h[at:]`, laid out as `read_block` does."""
        var ix0, ix1, iz0, iz1 = self.block_corners(b)
        for iz in range(iz0, iz1):
            for ix in range(ix0, ix1):
                self.h[iz * self.nx + ix] = h[at + (iz - iz0) * BLOCK_SIDE + ix - ix0]
        self._refresh_block(b % self.nbx, b // self.nbx)

    def deform(mut self, cx: Real, cz: Real, radius: Real, delta: Real) -> Int:
        """Raise (delta > 0) or dig (delta < 0) a smooth disc of `radius`
        around world (cx, cz): corner heights change by
        delta * (1 - (d / radius)^2). Returns the number of corners edited;
        only the blocks they sit in are re-summarised."""
        if radius <= 0 or self.nx == 0 or self.nz == 0:
            return 0
        var ix0, ix1, iz0, iz1 = self._corners_in(cx, cz, radius)
        var edited = 0
        for iz in range(iz0, iz1 + 1):
            for ix in range(ix0, ix1 + 1):
                var dx = self.ox + Real(ix) * self.cell - cx
                var dz = self.oz + Real(iz) * self.cell - cz
                var d2 = dx * dx + dz * dz
                if d2 < radius * radius:
                    self.h[iz * self.nx + ix] += delta * (1 - d2 / (radius * radius))
                    edited += 1
        if edited > 0:
            for bz in range(iz0 // BLOCK_SIDE, iz1 // BLOCK_SIDE + 1):
                for bx in range(ix0 // BLOCK_SIDE, ix1 // BLOCK_SIDE + 1):
                    self._refresh_block(bx, bz)
        return edited

    def bounds_blocks(self) -> AABB[3]:
        """`bounds()` from the block table (the incremental path)."""
        if len(self.h) == 0:
            return AABB[3](Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0))
        var lo = self.bmin[0]
        var hi = self.bmax[0]
        for i in range(1, len(self.bmin)):
            lo = min(lo, self.bmin[i])
            hi = max(hi, self.bmax[i])
        return AABB[3](
            Vec3(self.ox, self.oy + lo, self.oz, 0),
            Vec3(
                self.ox + Real(self.nx - 1) * self.cell,
                self.oy + hi,
                self.oz + Real(self.nz - 1) * self.cell,
                0,
            ),
        )

    def ntri(self) -> Int:
        if self.nx < 2 or self.nz < 2:
            return 0
        return (self.nx - 1) * (self.nz - 1) * 2

    def set_materials(mut self, ids: List[Int]) raises:
        """Per-triangle surface material ids (ROADMAP 17.53; triangle t as in
        `tri(t)`: cell (t // 2) row-major, two per cell); empty clears."""
        self.material = _material_ids(ids, self.ntri(), "HeightField.set_materials")

    def _corner(self, ix: Int, iz: Int) -> Vec3:
        var cx = min(max(ix, 0), self.nx - 1)
        var cz = min(max(iz, 0), self.nz - 1)
        return Vec3(
            self.ox + Real(cx) * self.cell,
            self.oy + self.h[cz * self.nx + cx],
            self.oz + Real(cz) * self.cell,
            0,
        )

    def _across(self, t: Int, k: Int) -> Int:
        """The triangle on the other side of edge `k` of triangle `t`, -1 at the
        border of the field."""
        var row = self.nx - 1
        var cell = t // 2
        var ix = cell % row
        var iz = cell // row
        var odd = (ix + iz) & 1
        # `tri`: the first half of a cell has the corners (00, 01, 11), of an
        # odd one (00, 01, 10); the second (00, 11, 10), of an odd one (10, 01, 11)
        if t & 1 == 0:
            if k == 0:
                return 2 * cell - 1 if ix > 0 else -1
            if k == 2 - odd:
                return t + 1
        else:
            if k == 0:
                return t - 1
            if k == 1 + odd:
                return 2 * cell + 2 if ix < row - 1 else -1
        if t & 1 == odd:  # the side at iz + 1
            return 2 * (cell + row) + odd if iz < self.nz - 2 else -1
        return 2 * (cell - row) + 1 - odd if iz > 0 else -1

    def set_active_angle(mut self, angle: Real):
        """Edges between triangles whose normals differ by at most `angle`
        radians become inactive (flat seams stop producing edge normals);
        computed per query from the current heights, so `deform` keeps them
        right. A negative angle restores every edge active."""
        self.active_cos = cos(angle) if angle >= 0 else Real(2)

    def active(self, t: Int) -> UInt8:
        """Active-edge bits of triangle t (bit k = edge (v_k, v_k+1))."""
        if self.active_cos > 1:
            return 7
        var n0 = self._tri_n(t)
        var bits = UInt8(0)
        for k in range(3):
            var o = self._across(t, k)
            if o < 0 or dot(n0, self._tri_n(o)) < self.active_cos:
                bits |= UInt8(1) << UInt8(k)
        return bits

    def flat(self, t: Int) -> UInt8:
        """`TriMesh.flat` of triangle `t`, from the current heights."""
        var bits = UInt8(0)
        for k in range(3):
            if self._cut(t, k):
                bits |= UInt8(1) << UInt8(k)
        return bits

    def _cut(self, t: Int, k: Int) -> Bool:
        """Whether edge `k` of triangle `t` is a cut through a flat piece of one
        material."""
        var o = self._across(t, k)
        if o < 0 or (len(self.material) > 0 and self.material[o] != self.material[t]):
            return False
        var me = self._corners(t)
        var a = me[k]
        var b = me[(k + 1) % 3]
        for far in self._corners(o):
            if far != a and far != b:
                return _flat_seam(a, b, me[(k + 2) % 3], far)
        return False

    def _tri_n(self, t: Int) -> Vec3:
        var p = self._corners(t)
        var n = _tri_normal(p[0], p[1], p[2])
        var l = length(n)
        if l <= 0:
            return Vec3(0, 1, 0, 0)
        return n / l if n[1] >= 0 else n / (-l)

    def tri(self, t: Int) -> ConvexPoly[3]:
        """Triangle `t` of the implicit tessellation. Two per cell, in
        row-major cell order, so the index is stable for warm-starting."""
        var p = ConvexPoly[3]()
        if self.nx < 2 or self.nz < 2:
            return p^
        for q in self._corners(t):
            p.add(q)
        return p^

    def _corners(self, t: Int) -> Array[Vec3, 3]:
        var per_row = (self.nx - 1) * 2
        var iz = t // per_row
        var rem = t - iz * per_row
        var ix = rem // 2
        var second = (rem & 1) == 1
        var v00 = self._corner(ix, iz)
        var v10 = self._corner(ix + 1, iz)
        var v01 = self._corner(ix, iz + 1)
        var v11 = self._corner(ix + 1, iz + 1)
        # Alternating diagonal, so the tessellation carries no net direction.
        if ((ix + iz) & 1) == 0:
            if not second:
                return [v00, v01, v11]
            return [v00, v11, v10]
        if not second:
            return [v00, v01, v10]
        return [v10, v01, v11]

    def tri_faces(self, t: Int) -> LocalList[Real, 3]:
        var p = self.tri(t)
        var f = LocalList[Real, 3]()
        if len(p.points) < 3:
            return f^
        var n = _tri_normal(p.points[0], p.points[1], p.points[2])
        if length(n) < 0.5:
            return f^  # degenerate cell: no surface, no contact
        if n[1] < 0:
            n = -n  # terrain faces up; winding is an implementation detail here
        f.append(n[0])
        f.append(n[1])
        f.append(n[2])
        return f^

    def ray_candidates(self, o: Vec3, d: Vec3, max_t: Real, mut out: List[Int]):
        """Triangles of the cells the ray's x/z projection touches, once each,
        in the order the ray meets them (ROADMAP 17.53). A cell is skipped when
        the ray's height over it stays above the cell's highest corner or below
        its lowest.

        A ray that passes a grid line or corner nearer than `slack`, more than
        rounding can move either, gets the cells on every side of it (#505)."""
        if self.nx < 2 or self.nz < 2:
            return
        var x_hi = self.ox + Real(self.nx - 1) * self.cell
        var z_hi = self.oz + Real(self.nz - 1) * self.cell
        var big = max(max(abs(self.ox), abs(x_hi)), max(abs(self.oz), abs(z_hi)))
        var slack = SLACK * max(big, max(abs(o[0]), abs(o[2])))
        # clip the segment to the grid's x / z slab
        var inv_x = 1 / d[0] if abs(d[0]) > 1e-12 else Real(0)
        var inv_z = 1 / d[2] if abs(d[2]) > 1e-12 else Real(0)
        var part = _within(o[0], inv_x, self.ox - slack, x_hi + slack, 0, max_t)
        part = _within(o[2], inv_z, self.oz - slack, z_hi + slack, part[0], part[1])
        if part[0] > part[1]:
            return
        var room = Real(1e-4) + SLACK * max(abs(o[1]), abs(o[1] + d[1] * part[1]))
        var before = len(out)
        if not self._walk(o, d, inv_x, inv_z, part[0], part[1], slack, room, out):
            out.resize(before, 0)
            self._walk_wide(o, d, inv_x, inv_z, part[0], part[1], slack, room, out)

    def _walk(
        self, o: Vec3, d: Vec3, inv_x: Real, inv_z: Real, t0: Real, t1: Real, slack: Real, room: Real, mut out: List[Int],
    ) -> Bool:
        """Cell after cell (a grid DDA, Amanatides-Woo 1987). False, with `out` unfinished, as soon as the ray is
        within `slack` of two lines or runs along one: the next cell would depend on rounding."""
        var rx = o[0] - self.ox
        var rz = o[2] - self.oz
        var x = rx + d[0] * t0
        var z = rz + d[2] * t0
        var ix = min(max(Int(floor(Float64(x / self.cell))), 0), self.nx - 2)
        var iz = min(max(Int(floor(Float64(z / self.cell))), 0), self.nz - 2)
        # coming in over the rim there is nothing on its other side
        var in_x = (ix == 0 and d[0] > 0 and x < slack) or (ix == self.nx - 2 and d[0] < 0 and x > Real(self.nx - 1) * self.cell - slack)
        var in_z = (iz == 0 and d[2] > 0 and z < slack) or (iz == self.nz - 2 and d[2] < 0 and z > Real(self.nz - 1) * self.cell - slack)
        if (not in_x and self._near(x, ix, slack)) or (not in_z and self._near(z, iz, slack)):
            return False
        var sx = 1 if d[0] > 0 else -1
        var sz = 1 if d[2] > 0 else -1
        var ex = 1 if sx > 0 else 0  # the corner of a cell the ray leaves it by
        var ez = 1 if sz > 0 else 0
        var tmx = (Real(ix + ex) * self.cell - rx) * inv_x if inv_x != 0 else Real(1e30)
        var tmz = (Real(iz + ez) * self.cell - rz) * inv_z if inv_z != 0 else Real(1e30)
        var t = t0
        while True:
            if t1 < tmx and t1 < tmz:
                if self._near(rx + d[0] * t1, ix, slack) or self._near(rz + d[2] * t1, iz, slack):
                    return False
                self._cell_if_high(o, d, ix, iz, t, t1, room, out)
                return True
            if tmx < tmz:
                if self._near(rz + d[2] * tmx, iz, slack):
                    return False
                self._cell_if_high(o, d, ix, iz, t, tmx, room, out)
                t = tmx
                ix += sx
                if ix < 0 or ix > self.nx - 2:
                    return True
                tmx = (Real(ix + ex) * self.cell - rx) * inv_x
            else:
                if self._near(rx + d[0] * tmz, ix, slack):
                    return False
                self._cell_if_high(o, d, ix, iz, t, tmz, room, out)
                t = tmz
                iz += sz
                if iz < 0 or iz > self.nz - 2:
                    return True
                tmz = (Real(iz + ez) * self.cell - rz) * inv_z

    @always_inline
    def _near(self, x: Real, i: Int, slack: Real) -> Bool:
        """Whether `x`, from the first corner, is within `slack` of either side of cell `i`, or past it."""
        var in_cell = x - Real(i) * self.cell
        return in_cell < slack or in_cell > self.cell - slack

    @always_inline
    def _cell_if_high(self, o: Vec3, d: Vec3, ix: Int, iz: Int, t0: Real, t1: Real, room: Real, mut out: List[Int]):
        var y_a = o[1] + d[1] * t0
        var y_b = o[1] + d[1] * t1
        var h00 = self.height_at(ix, iz)
        var h10 = self.height_at(ix + 1, iz)
        var h01 = self.height_at(ix, iz + 1)
        var h11 = self.height_at(ix + 1, iz + 1)
        var lo = min(min(h00, h10), min(h01, h11))
        var hi = max(max(h00, h10), max(h01, h11))
        if min(y_a, y_b) > hi + room or max(y_a, y_b) < lo - room:
            return
        var t = (iz * (self.nx - 1) + ix) * 2
        out.append(t)
        out.append(t + 1)

    def _walk_wide(
        self, o: Vec3, d: Vec3, inv_x: Real, inv_z: Real, t0: Real, t1: Real, slack: Real, room: Real, mut out: List[Int],
    ):
        """Every cell the ray comes within `slack` of. Row after row: the stretch of the ray inside the row gives the
        cells of that row. About twice the time of `_walk`."""
        var z_a = o[2] + d[2] * t0
        var z_b = o[2] + d[2] * t1
        var row = self._cells(min(z_a, z_b) - slack, max(z_a, z_b) + slack, self.oz, self.nz)
        var sx = 1 if d[0] >= 0 else -1
        var sz = 1 if d[2] >= 0 else -1
        for r in range(row[1] - row[0] + 1):
            var iz = row[0] + r if sz > 0 else row[1] - r
            var z0 = self.oz + Real(iz) * self.cell
            var in_row = _within(o[2], inv_z, z0 - slack, z0 + self.cell + slack, t0, t1)
            if in_row[0] > in_row[1]:
                continue
            var x_a = o[0] + d[0] * in_row[0]
            var x_b = o[0] + d[0] * in_row[1]
            var col = self._cells(min(x_a, x_b) - slack, max(x_a, x_b) + slack, self.ox, self.nx)
            for c in range(col[1] - col[0] + 1):
                var ix = col[0] + c if sx > 0 else col[1] - c
                var x0 = self.ox + Real(ix) * self.cell
                var t = _within(o[0], inv_x, x0 - slack, x0 + self.cell + slack, in_row[0], in_row[1])
                if t[0] > t[1]:
                    continue
                self._cell_if_high(o, d, ix, iz, t[0], t[1], room, out)

    @always_inline
    def _cells(self, lo: Real, hi: Real, start: Real, n: Int) -> Tuple[Int, Int]:
        """First and last cell of an axis with `n` corners from `start` that reach into [lo, hi], within the grid."""
        var a = Int(floor(Float64((lo - start) / self.cell)))
        var b = Int(floor(Float64((hi - start) / self.cell)))
        return (min(max(a, 0), n - 2), min(max(b, 0), n - 2))

    def candidates(self, box: AABB[3], mut out: List[Int]):
        """The same, added to a `List`."""
        var tris = Triangles()
        self.candidates(box, tris)
        for t in tris.items():
            out.append(t)

    def candidates(self, box: AABB[3], mut out: Triangles):
        """Cells overlapping the query box, as triangle indices. No tree: the
        box's x/z range maps directly onto cell indices."""
        if self.nx < 2 or self.nz < 2:
            return
        var per_row = (self.nx - 1) * 2
        var x0 = Int(floor(Float64((box.min[0] - self.ox) / self.cell)))
        var x1 = Int(floor(Float64((box.max[0] - self.ox) / self.cell)))
        var z0 = Int(floor(Float64((box.min[2] - self.oz) / self.cell)))
        var z1 = Int(floor(Float64((box.max[2] - self.oz) / self.cell)))
        x0 = min(max(x0, 0), self.nx - 2)
        x1 = min(max(x1, 0), self.nx - 2)
        z0 = min(max(z0, 0), self.nz - 2)
        z1 = min(max(z1, 0), self.nz - 2)
        if box.max[0] < self.ox or box.min[0] > self.ox + Real(self.nx - 1) * self.cell:
            return
        if box.max[2] < self.oz or box.min[2] > self.oz + Real(self.nz - 1) * self.cell:
            return
        for iz in range(z0, z1 + 1):
            for ix in range(x0, x1 + 1):
                # The y test is what keeps the candidate set honest: a box high
                # above the terrain overlaps the cell in x/z but touches
                # nothing, and reporting it would make this look cheaper than a
                # BVH while doing more narrowphase work.
                var lo = self._corner(ix, iz)[1]
                var hi = lo
                comptime for c in range(4):
                    var y = self._corner(ix + (c & 1), iz + (c >> 1))[1]
                    lo = min(lo, y)
                    hi = max(hi, y)
                if box.max[1] < lo or box.min[1] > hi:
                    continue
                out.append((iz * per_row) + ix * 2)
                out.append((iz * per_row) + ix * 2 + 1)

    def bounds(self) -> AABB[3]:
        if len(self.h) == 0:
            return AABB[3](Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0))
        var lo = self.h[0]
        var hi = self.h[0]
        for i in range(1, len(self.h)):
            lo = min(lo, self.h[i])
            hi = max(hi, self.h[i])
        return AABB[3](
            Vec3(self.ox, self.oy + lo, self.oz, 0),
            Vec3(
                self.ox + Real(self.nx - 1) * self.cell,
                self.oy + hi,
                self.oz + Real(self.nz - 1) * self.cell,
                0,
            ),
        )

    def to_trimesh(self) raises -> TriMesh:
        """The same surface as an explicit soup — the parity reference. If the
        two disagree on a resting height, one of the two candidate paths is
        wrong, and the test says which."""
        var verts = List[Real](capacity=3 * self.nx * self.nz)
        for iz in range(self.nz):
            for ix in range(self.nx):
                var c = self._corner(ix, iz)
                verts.append(c[0])
                verts.append(c[1])
                verts.append(c[2])
        var nt = self.ntri()
        var idx = List[Int](capacity=3 * nt)
        for t in range(nt):
            var p = self.tri(t)
            for k in range(3):
                # Recover the corner index from the position: the grid is
                # regular, so this is exact arithmetic, not a search.
                var q = p.points[k]
                var ix = Int(
                    floor(Float64((q[0] - self.ox) / self.cell + 0.5))
                )
                var iz = Int(
                    floor(Float64((q[2] - self.oz) / self.cell + 0.5))
                )
                idx.append(iz * self.nx + ix)
        return TriMesh(verts, idx)
