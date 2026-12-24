"""Collider registry + shape-pair dispatch (audit cluster 6, finding F1).

Moved out of `physics/solver6.mojo`: the collider side of a `ContactScene6`
(shape kind, half extents, hull/mesh/heightfield side tables, category/mask
filtering, sensor flag) plus the narrowphase dispatch that used to read them
straight off `self.bodies[i]`. `ColliderSet` never sees a `Body6` — every
method that needs a world transform takes a `Pose3` (position + orientation)
instead, so 17.13 scene queries and the 17.1 character controller can use the
real collider geometry without importing physics or reaching into
`ContactScene6` fields.

`ContactScene6` now *holds* a `ColliderSet` (same index space: collider `i` is
body `i`) and delegates its `add*`/`set_filter`/`set_sensor` API to it.
"""

from std.math import sqrt
from std.os import abort
from std.sys import size_of
from geometry.vec import Real, Vec3, dot
from geometry.quat import Quat
from geometry.aabb import AABB
from geometry.gjk import ConvexPoly, Support3
from geometry.gjk_distance import support_distance
from geometry.epa import epa3
from geometry.support import SupportEllipsoid, SupportCylinder, SupportCapsule, SupportBox
from .hull import HullShape, hull_manifold
from geometry.sdf_grid import SdfGrid
from .trimesh import BLOCK_CORNERS, closest_point_on_triangle, HeightField, TriMesh
from .manifold import (
    ContactManifold,
    Axes3,
    box_box_manifold,
    sphere_sphere_manifold,
    sphere_box_manifold,
    capsule_box_manifold,
    capsule_capsule_manifold,
    capsule_sphere_manifold,
)

# ROADMAP 17.19: the active-edge angle every mesh and heightfield collider
# gets unless the caller passes flags or calls `set_active_angle`: seams
# whose triangles differ by at most 5 degrees produce no edge normal. A box
# sliding at 2 m/s over a 0.25 m heightfield went 0.099 m with every edge
# active (the seams stopped it) and 0.404 m with this (analytic 0.408).
comptime ACTIVE_ANGLE_DEFAULT: Real = 0.0872664626


enum ShapeKind(Equatable, ImplicitlyCopyable, Writable):
    """What a collider is. `trimesh` and `heightfield` are static or kinematic only: they have no closed volume and no
    useful inertia tensor (`add_trimesh`, `add_heightfield`)."""

    case box
    case sphere
    case capsule
    case hull
    case trimesh
    case heightfield
    case sdf  # ROADMAP 17.52: a static signed distance grid (`geometry.sdf_grid.SdfGrid`), world coordinates like the meshes
    case ellipsoid  # ROADMAP 17.52: radii in `half` along the body axes; contacts through its support mapping, one point
    # ROADMAP 17.44: one body, several convex children (box / sphere / capsule / hull / ellipsoid), each at a local pose.
    # They live in the `kid_*` tables (rows `comp_first .. + comp_n` of compound `mesh_id[i]`); `half` is the box around
    # all of them. Pairs expand to child pairs (`contact_gen.try_compound_pair`), feat = 1 + child_a * 1024 + child_b.
    case compound

    def code(self) -> Int:
        """The number in snapshots and in the GPU records; pairs are put in this order."""
        match self:
            case .box:
                return 0
            case .sphere:
                return 1
            case .capsule:
                return 2
            case .hull:
                return 3
            case .trimesh:
                return 4
            case .heightfield:
                return 5
            case .sdf:
                return 6
            case .ellipsoid:
                return 7
            case .compound:
                return 8

    @staticmethod
    def from_code(code: Int) -> Optional[Self]:
        """None for a number no case has."""
        if code == 0:
            return Self.box
        if code == 1:
            return Self.sphere
        if code == 2:
            return Self.capsule
        if code == 3:
            return Self.hull
        if code == 4:
            return Self.trimesh
        if code == 5:
            return Self.heightfield
        if code == 6:
            return Self.sdf
        if code == 7:
            return Self.ellipsoid
        if code == 8:
            return Self.compound
        return None


comptime COMPOUND_MAX_CHILDREN = 1024


def _probe[A: Support3, B: Support3](pt: A, shape: B) -> Tuple[Real, Vec3, Vec3]:
    """Point `pt` (a zero-radius support) against convex `shape`: (signed
    distance, surface point, outward normal)."""
    var d = support_distance(pt, 0, shape, 0)
    if d.dist > 0:
        return (d.dist, d.pb, -d.normal)
    var w = epa3(pt, shape)
    return (-w.depth, w.point_b, -w.normal)


def support_manifold[A: Support3, B: Support3](a: A, b: B, margin: Real) -> ContactManifold[3]:
    """One-point contact between two `Support3` shapes (ROADMAP 17.52):
    apart by less than `margin` -> a speculative point midway between the
    GJK witnesses, depth `margin - distance`; overlapping -> EPA's witnesses,
    depth `penetration + margin` (the caller subtracts the margin, as for
    every other pair). Normal from `a` to `b`."""
    var d = support_distance(a, 0, b, 0)
    if d.dist > margin:
        return ContactManifold[3].miss()
    if d.dist > 0:
        var m = ContactManifold[3].hit_along(d.normal)
        m.add((d.pa + d.pb) * 0.5, margin - d.dist)
        return m
    var w = epa3(a, b)
    var m = ContactManifold[3].hit_along(w.normal)
    m.add((w.point_a + w.point_b) * 0.5, w.depth + margin)
    return m

# Speculative-contact margin base (audit F19): the ONE definition -- both
# `fat_aabb` below and `collision.contact_gen`'s per-pair margin import this
# instead of each carrying their own `0.02` literal, so the two can no
# longer drift apart (the fat-AABB/margin parity guarantee at `fat_aabb`'s
# docstring depends on them staying equal).
comptime SPEC_BASE: Real = 0.02


@fieldwise_init
struct Pose3(Copyable, Movable):
    """A rigid pose: world position + world-frame box axes (the columns of
    the rotation). The seam between physics and collision — every
    `ColliderSet` query takes one of these instead of a `Body6`.

    Not `ImplicitlyCopyable`: `Axes3` (`Array[Vec3, 3]`) is not implicitly
    copyable in Mojo 1.1, so neither is a struct holding one -- duplicate a
    `Pose3` with `.copy()`, or read its fields (`.position`, `.axes[k]`)
    without copying the whole value."""

    var position: Vec3
    var axes: Axes3

    def __init__(out self, *, copy: Self):
        self.position = copy.position
        self.axes = copy.axes.copy()


struct CompoundSpec(Movable, Sized):
    """Children of a compound body (ROADMAP 17.44), each a convex shape at a
    local pose: the builder `ContactScene6.add_compound` takes. Hull children
    keep their local vertices (flat, stride 3) in `hverts`, child k's from
    `hfirst[k]` (`hcount[k]` reals)."""

    var kind: List[ShapeKind]
    var half: List[Vec3]
    var pos: List[Vec3]
    var rot: List[Quat]
    var hverts: List[Real]
    var hfirst: List[Int]
    var hcount: List[Int]

    def __init__(out self):
        self.kind = List[ShapeKind]()
        self.half = List[Vec3]()
        self.pos = List[Vec3]()
        self.rot = List[Quat]()
        self.hverts = List[Real]()
        self.hfirst = List[Int]()
        self.hcount = List[Int]()

    def __len__(self) -> Int:
        return len(self.kind)

    def _push(mut self, kind: ShapeKind, half: Vec3, pos: Vec3, rot: Quat):
        self.kind.append(kind)
        self.half.append(half)
        self.pos.append(pos)
        self.rot.append(rot)
        self.hfirst.append(len(self.hverts))
        self.hcount.append(0)

    def box(mut self, half: Vec3, pos: Vec3, rot: Quat = Quat.identity()):
        self._push(ShapeKind.box, half, pos, rot)

    def sphere(mut self, r: Real, pos: Vec3):
        self._push(ShapeKind.sphere, Vec3(r, r, r, 0), pos, Quat.identity())

    def capsule(mut self, r: Real, half_len: Real, pos: Vec3, rot: Quat = Quat.identity()):
        self._push(ShapeKind.capsule, Vec3(r, half_len, r, 0), pos, rot)

    def ellipsoid(mut self, radii: Vec3, pos: Vec3, rot: Quat = Quat.identity()):
        self._push(ShapeKind.ellipsoid, radii, pos, rot)

    def hull(mut self, verts: List[Real], pos: Vec3, rot: Quat = Quat.identity()):
        """Local vertices (flat, stride 3) of a convex hull child."""
        var h = Vec3(0, 0, 0, 0)
        for k in range(len(verts) // 3):
            h = Vec3(max(h[0], abs(verts[3 * k])), max(h[1], abs(verts[3 * k + 1])), max(h[2], abs(verts[3 * k + 2])), 0)
        self._push(ShapeKind.hull, h, pos, rot)
        self.hcount[len(self.hcount) - 1] = len(verts)
        for k in range(len(verts)):
            self.hverts.append(verts[k])

    def child_verts(self, k: Int) -> List[Real]:
        var out = List[Real](capacity=self.hcount[k])
        for n in range(self.hcount[k]):
            out.append(self.hverts[self.hfirst[k] + n])
        return out^


@fieldwise_init
struct ShapeDesc(Copyable, ImplicitlyCopyable, Movable):
    """One convex shape as the pair dispatch sees it (ROADMAP 17.44): kind,
    `half` (the kind's parameters), and its row in `ColliderSet.hulls`
    (-1 when not a hull). A collider's own shape is `ColliderSet.desc(i)`;
    a compound's child is another `ShapeDesc` with its own local pose."""

    var kind: ShapeKind
    var half: Vec3
    var hid: Int


def _same_hull(a: HullShape, b: HullShape) -> Bool:
    return a.round_r == b.round_r and a.v == b.v


def _same_quat(a: Quat, b: Quat) -> Bool:
    return a.x == b.x and a.y == b.y and a.z == b.z and a.w == b.w


@fieldwise_init
struct ColliderRow(Copyable, ImplicitlyCopyable, Movable):
    """One collider: its place in every per-collider list of `ColliderSet` (ROADMAP 17.43). `hull_id` and `mesh_id` are
    rows of the set it was read from; `ColliderSet.copy_geometry` makes them rows of another one. `test_collider_row`
    fails when the set has a list that is not here."""

    var shape: ShapeKind
    var half: Vec3
    var hull_id: Int
    var mesh_id: Int
    var world_aabb: AABB[3]
    var category: UInt32
    var mask: UInt32
    var sensor: Bool

    def same_geometry(self, o: Self) -> Bool:
        """The same row of the same table (of one set); True for two shapes that have no data of their own."""
        if self.hull_id < 0 and self.mesh_id < 0:
            return o.hull_id < 0 and o.mesh_id < 0
        return self.shape == o.shape and self.hull_id == o.hull_id and self.mesh_id == o.mesh_id


struct Surface(Copyable, Defaultable, Equatable, Movable):
    """What can be edited in place on a mesh or heightfield (ROADMAP 17.43): edge flags and per-triangle materials.
    Empty for every other shape."""

    var active: List[UInt8]  # mesh: the flags
    var default_active: Bool
    var active_cos: Real  # heightfield: the angle they are computed with
    var material: List[UInt16]

    def __init__(out self):
        self.active = List[UInt8]()
        self.default_active = False
        self.active_cos = 0
        self.material = List[UInt16]()

    def __eq__(self, o: Self) -> Bool:
        return (
            self.active == o.active and self.default_active == o.default_active and self.active_cos == o.active_cos
            and self.material == o.material
        )

    def bytes(self) -> Int:
        return len(self.active) + 2 * len(self.material)


struct ColliderSet(Movable, Deinitable):
    """Per-collider shape data, indexed the same as the owning `ContactScene6`
    indexes its bodies (collider `i` <-> body `i`)."""

    var shape: List[ShapeKind]
    var half: List[Vec3]  # box half-extents (conservative for every kind)
    # ROADMAP 17.85: bumped by every mutating method, so a cached narrowphase
    # result is only reused while the shapes it was computed from are the
    # same. Code that writes the public fields directly must bump it too.
    var epoch: Int
    # Convex hulls, indexed by `hull_id[i]` (-1 when body i is not a hull). A
    # side table rather than a field on every body: hulls are rare and carry
    # a vertex list, so paying for one on every sphere would be wasteful.
    var hulls: List[HullShape]
    var hull_id: List[Int]
    # Static level geometry (kinds 4 and 5), same side-table scheme. Their
    # vertices are WORLD space and their body pose is ignored: a level does
    # not move, and keeping the triangles pre-transformed is the whole reason
    # the midphase query can be a plain AABB test.
    var meshes: List[TriMesh]
    var fields: List[HeightField]
    var mesh_id: List[Int]
    var sdfs: List[SdfGrid]  # ShapeKind.sdf payloads, indexed by mesh_id (17.52)
    # ShapeKind.compound children (17.44): compound c owns kid rows
    # comp_first[c] .. + comp_n[c]; c = mesh_id[i].
    var kid_desc: List[ShapeDesc]
    var kid_pos: List[Vec3]
    var kid_rot: List[Quat]
    var comp_first: List[Int]
    var comp_n: List[Int]
    # World AABB of collider `i`, valid only for ShapeKind.trimesh/ShapeKind.heightfield
    # (zero otherwise). Computed once at `add_trimesh`/`add_heightfield` time
    # from the mesh's own (already world-space) vertices, so `fat_aabb` never
    # has to consult -- and cannot be fooled by -- the owning body's pose
    # (17.0f / F3: a level's vertices are world space and its body pose is
    # documented as ignored, but the broadphase fattening used to centre the
    # box on that pose anyway, culling contacts for any mesh not centred on
    # its body).
    var world_aabb: List[AABB[3]]
    # Collision filtering, Box2D's scheme: two bodies collide when each one's
    # category is in the other's mask. Applied by `should_collide`, the
    # single point both the brute and the broadphase enumeration funnel
    # through -- so a filtered pair costs one AND on either seam, and the two
    # cannot disagree about what was filtered.
    var category: List[UInt32]
    var mask: List[UInt32]
    # ROADMAP 17.97: collider -> the one it is carried by (-1: none), empty when nothing is carried. The two do not
    # collide: a kinematic body placed relative to a dynamic one would push its own carrier.
    var carrier: List[Int]
    # A sensor reports overlap and never receives an impulse.
    var sensor: List[Bool]
    # ROADMAP 17.19: merge coplanar triangle manifolds of a convex body
    # against a mesh / heightfield (`contact_gen._reduce_coplanar`); set per
    # step from `SolverConfig.reduce_mesh_contacts`
    var reduce_mesh: Bool

    def __init__(out self):
        self.shape = List[ShapeKind]()
        self.epoch = 0
        self.half = List[Vec3]()
        self.hulls = List[HullShape]()
        self.hull_id = List[Int]()
        self.meshes = List[TriMesh]()
        self.fields = List[HeightField]()
        self.mesh_id = List[Int]()
        self.sdfs = List[SdfGrid]()
        self.kid_desc = List[ShapeDesc]()
        self.kid_pos = List[Vec3]()
        self.kid_rot = List[Quat]()
        self.comp_first = List[Int]()
        self.comp_n = List[Int]()
        self.world_aabb = List[AABB[3]]()
        self.category = List[UInt32]()
        self.mask = List[UInt32]()
        self.carrier = List[Int]()
        self.sensor = List[Bool]()
        self.reduce_mesh = False

    # ------------------------------------------------------------ registry

    def add(mut self, half: Vec3, at: Int = -1) -> Int:
        """Register a box collider (the default kind); returns its index.

        `at` (ROADMAP 17.0i, `physics.solver6.ContactScene6.remove_body`):
        when >= 0, write into that EXACT slot instead of appending -- lets a
        caller that owns a separate free-list-based index space (`BodySet`)
        keep `collider i == body i` in lockstep after a removed body's slot
        is reused by a later `add*`. `at == len(self.shape)` behaves exactly
        like appending; `at` below that overwrites an existing (tombstoned)
        row in place. Every field list is written by every branch below, the
        same "one method, every list grows/overwrites together" discipline
        `physics.body_set.BodySet.push` uses for the body side."""
        self.epoch += 1  # 17.85: invalidates the narrowphase reuse cache
        var i = at
        if i < 0 or i == len(self.shape):
            i = len(self.shape)
            self.shape.append(ShapeKind.box)
            self.half.append(half)
            self.hull_id.append(-1)
            self.mesh_id.append(-1)
            self.world_aabb.append(AABB[3](Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0)))
            self.category.append(1)
            self.mask.append(0xFFFFFFFF)
            self.sensor.append(False)
        else:
            debug_assert(
                i < len(self.shape),
                "ColliderSet.add: `at` must be an existing slot or the next index",
            )
            self.shape[i] = ShapeKind.box
            self.half[i] = half
            self.hull_id[i] = -1
            self.mesh_id[i] = -1
            self.world_aabb[i] = AABB[3](Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0))
            self.category[i] = 1
            self.mask[i] = 0xFFFFFFFF
            self.sensor[i] = False
        return i

    def clear_slot(mut self, i: Int):
        """The body in slot `i` is gone: nothing of its collider stays in the row. No `epoch` bump, because no pair of a
        removed body is looked up again before `add` takes the slot."""
        self.shape[i] = ShapeKind.box
        self.half[i] = Vec3(0, 0, 0, 0)
        self.hull_id[i] = -1
        self.mesh_id[i] = -1
        self.world_aabb[i] = AABB[3](Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0))
        self.category[i] = 1
        self.mask[i] = 0xFFFFFFFF
        self.sensor[i] = False

    def add_ground_slab(
        mut self, top: Real, thickness: Real = 0.25, extent: Real = 1000
    ) -> Tuple[Int, Pose3]:
        """Register a horizontal slab whose upper face is the plane `y = top`;
        returns its collider index and the world `Pose3` that places it.

        The ground for callers that have no body to hang a collider on (an
        articulated chain's feet, a particle test): the slab is `2*extent`
        wide in x and z and `thickness` deep, so a point that sinks up to
        `thickness` below the plane is still INSIDE it and gets a push-out
        normal of `+y`; deeper than that it is outside the bottom face, and a
        collider-based contact query reports nothing. Size it for the deepest
        penetration you expect to repair.

        Precision: the centre sits at `top - thickness`, so `top` is recovered
        exactly (distance to the plane == `p.y - top`, bit for bit) when that
        subtraction is exact -- true whenever `top - thickness` lies in the
        same binade as `top`, e.g. `thickness` a power of two no larger than
        about half of `|top|`. Otherwise the answer is off by an ulp of
        `top`, which no contact tolerance cares about."""
        self.epoch += 1  # 17.85: invalidates the narrowphase reuse cache
        var i = self.add(Vec3(extent, thickness, extent, 0))
        var axes = Axes3(fill=Vec3(0, 0, 0, 0))
        axes[0] = Vec3(1, 0, 0, 0)
        axes[1] = Vec3(0, 1, 0, 0)
        axes[2] = Vec3(0, 0, 1, 0)
        return (i, Pose3(Vec3(0, top - thickness, 0, 0), axes^))

    def add_sphere(mut self, r: Real, at: Int = -1) -> Int:
        self.epoch += 1  # 17.85: invalidates the narrowphase reuse cache
        var i = self.add(Vec3(r, r, r, 0), at)
        self.shape[i] = ShapeKind.sphere
        return i

    def add_capsule(mut self, r: Real, half_len: Real, at: Int = -1) -> Int:
        self.epoch += 1  # 17.85: invalidates the narrowphase reuse cache
        # `half` stores (r, half_len, r) -- readers take half[1] as the
        # segment half length; `fat_aabb` adds the cap radius to the box
        var i = self.add(Vec3(r, half_len, r, 0), at)
        self.shape[i] = ShapeKind.capsule
        return i

    def add_ellipsoid(mut self, radii: Vec3, at: Int = -1) -> Int:
        """Solid ellipsoid with semi-axes `radii` along the body's local
        x, y, z (ROADMAP 17.52). `half` = radii, so the AABB paths see its
        bounding box."""
        self.epoch += 1  # 17.85: invalidates the narrowphase reuse cache
        var i = self.add(radii, at)
        self.shape[i] = ShapeKind.ellipsoid
        return i

    def support_ellipsoid(self, i: Int, pose: Pose3) -> SupportEllipsoid:
        return self.support_ellipsoid_d(self.desc(i), pose)

    def support_ellipsoid_d(self, d: ShapeDesc, pose: Pose3) -> SupportEllipsoid:
        """World support mapping of ellipsoid collider `i`."""
        return SupportEllipsoid(pose.position, pose.axes[0], pose.axes[1], pose.axes[2], d.half)

    def ellipsoid_pair(self, e: Int, pe: Pose3, o: Int, po: Pose3, margin: Real) -> ContactManifold[3]:
        return self.ellipsoid_pair_d(self.desc(e), pe, self.desc(o), po, margin)

    def ellipsoid_pair_d(self, e: ShapeDesc, pe: Pose3, o: ShapeDesc, po: Pose3, margin: Real) -> ContactManifold[3]:
        """Ellipsoid `e` against convex collider `o` (box, sphere, capsule,
        hull -- a cylinder hull by its exact support -- or another
        ellipsoid), normal from `e` to `o`; see `support_manifold`."""
        var se = self.support_ellipsoid_d(e, pe)
        var k = o.kind
        if k == ShapeKind.ellipsoid:
            return support_manifold(se, self.support_ellipsoid_d(o, po), margin)
        if k == ShapeKind.box:
            return support_manifold(se, SupportBox(po.position, po.axes[0], po.axes[1], po.axes[2], o.half), margin)
        if k == ShapeKind.sphere:
            return support_manifold(se, SupportCapsule(po.position, po.axes[1], o.half[0], 0), margin)
        if k == ShapeKind.capsule:
            return support_manifold(se, SupportCapsule(po.position, po.axes[1], o.half[0], o.half[1]), margin)
        if self.round_radius_d(o) > 0:
            return support_manifold(se, SupportCylinder(po.position, po.axes[1], self.round_radius_d(o), o.half[1]), margin)
        return support_manifold(se, self.hull_world_d(o, po), margin)

    def add_compound(mut self, spec: CompoundSpec, at: Int = -1) -> Int:
        """Compound collider (ROADMAP 17.44) from children already at their
        final body-frame poses (`ContactScene6.add_compound` moves them to
        the centre of mass and principal axes first). `half` = the box
        around every child's own box in the body frame."""
        self.epoch += 1  # 17.85: invalidates the narrowphase reuse cache
        var lo = Vec3(1e30, 1e30, 1e30, 0)
        var hi = Vec3(-1e30, -1e30, -1e30, 0)
        var first = len(self.kid_desc)
        for k in range(len(spec)):
            var kind = spec.kind[k]
            var hid = -1
            if kind == ShapeKind.hull:
                hid = len(self.hulls)
                self.hulls.append(HullShape(spec.child_verts(k)))
            var d = ShapeDesc(kind, spec.half[k], hid)
            self.kid_desc.append(d)
            self.kid_pos.append(spec.pos[k])
            self.kid_rot.append(spec.rot[k])
            var e = self._child_extent(d, spec.rot[k])
            lo = Vec3(min(lo[0], spec.pos[k][0] - e[0]), min(lo[1], spec.pos[k][1] - e[1]), min(lo[2], spec.pos[k][2] - e[2]), 0)
            hi = Vec3(max(hi[0], spec.pos[k][0] + e[0]), max(hi[1], spec.pos[k][1] + e[1]), max(hi[2], spec.pos[k][2] + e[2]), 0)
        var half = Vec3(max(abs(lo[0]), abs(hi[0])), max(abs(lo[1]), abs(hi[1])), max(abs(lo[2]), abs(hi[2])), 0)
        var i = self.add(half, at)
        self.shape[i] = ShapeKind.compound
        self.mesh_id[i] = len(self.comp_first)
        self.comp_first.append(first)
        self.comp_n.append(len(spec))
        return i

    def _child_extent(self, d: ShapeDesc, rot: Quat) -> Vec3:
        """Half extents, in the parent frame, of child `d` turned by `rot`."""
        var h = d.half
        if d.kind == ShapeKind.capsule:
            h[1] += h[0]
        if d.kind == ShapeKind.sphere:
            return h
        if d.kind == ShapeKind.hull:
            ref hs = self.hulls[d.hid]
            var e = Vec3(0, 0, 0, 0)
            for v in range(hs.nv()):
                var w = rot.rotate(hs.vert(v))
                e = Vec3(max(e[0], abs(w[0])), max(e[1], abs(w[1])), max(e[2], abs(w[2])), 0)
            return e
        var c0 = rot.rotate(Vec3(1, 0, 0, 0))
        var c1 = rot.rotate(Vec3(0, 1, 0, 0))
        var c2 = rot.rotate(Vec3(0, 0, 1, 0))
        var e = Vec3(0, 0, 0, 0)
        comptime for r in range(3):
            e[r] = abs(c0[r]) * h[0] + abs(c1[r]) * h[1] + abs(c2[r]) * h[2]
        return e

    def kid_count(self, i: Int) -> Int:
        """Children of collider `i`: its compound's count, else 1 (itself)."""
        if self.shape[i] == ShapeKind.compound:
            return self.comp_n[self.mesh_id[i]]
        return 1

    def kid(self, i: Int, k: Int) -> ShapeDesc:
        if self.shape[i] == ShapeKind.compound:
            return self.kid_desc[self.comp_first[self.mesh_id[i]] + k]
        return self.desc(i)

    def kid_pose(self, i: Int, k: Int, pose: Pose3) -> Pose3:
        """World pose of child `k` of collider `i` (its own pose when `i` is
        not a compound)."""
        if self.shape[i] != ShapeKind.compound:
            return pose.copy()
        var r = self.comp_first[self.mesh_id[i]] + k
        ref ax = pose.axes
        var lp = self.kid_pos[r]
        var q = self.kid_rot[r]
        var out = pose.copy()
        out.position = pose.position + ax[0] * lp[0] + ax[1] * lp[1] + ax[2] * lp[2]
        comptime for c in range(3):
            var e = Vec3(0, 0, 0, 0)
            e[c] = 1
            var l = q.rotate(e)
            out.axes[c] = ax[0] * l[0] + ax[1] * l[1] + ax[2] * l[2]
        return out^

    def kid_box(self, d: ShapeDesc, pose: Pose3, grow: Real) -> AABB[3]:
        """World AABB of a child shape at `pose`, grown by `grow`."""
        var h = d.half
        if d.kind == ShapeKind.capsule:
            h[1] += h[0]
        ref ax = pose.axes
        var wh = Vec3(0, 0, 0, 0)
        comptime for k in range(3):
            wh[k] = abs(ax[0][k]) * h[0] + abs(ax[1][k]) * h[1] + abs(ax[2][k]) * h[2]
        return AABB[3].from_center(pose.position, wh + Vec3(grow, grow, grow, 0))

    def kid_probe(self, d: ShapeDesc, pose: Pose3, p: Vec3) -> Tuple[Real, Vec3, Vec3]:
        """(signed distance, closest surface point, outward normal) from
        world point `p` to convex shape `d` at `pose`, exact for every
        convex kind through its support mapping (GJK outside, EPA inside):
        the per-child probe of compound queries and soft particles (17.44)."""
        var pt = SupportCapsule(p, Vec3(0, 1, 0, 0), 0, 0)
        if d.kind == ShapeKind.box:
            return _probe(pt, SupportBox(pose.position, pose.axes[0], pose.axes[1], pose.axes[2], d.half))
        if d.kind == ShapeKind.sphere:
            return _probe(pt, SupportCapsule(pose.position, pose.axes[1], d.half[0], 0))
        if d.kind == ShapeKind.capsule:
            return _probe(pt, SupportCapsule(pose.position, pose.axes[1], d.half[0], d.half[1]))
        if d.kind == ShapeKind.ellipsoid:
            return _probe(pt, self.support_ellipsoid_d(d, pose))
        return _probe(pt, self.hull_world_d(d, pose))

    def compound_probe(self, i: Int, pose: Pose3, p: Vec3) -> Tuple[Real, Vec3, Vec3]:
        """`kid_probe` minimised over the children of compound `i`: the
        signed distance of the union (exact outside; inside, the deepest
        child's depth)."""
        var best = self.kid_probe(self.kid(i, 0), self.kid_pose(i, 0, pose), p)
        for k in range(1, self.kid_count(i)):
            var r = self.kid_probe(self.kid(i, k), self.kid_pose(i, k, pose), p)
            if r[0] < best[0]:
                best = r
        return best

    def add_hull(mut self, var verts: List[Real], at: Int = -1) -> Int:
        """A convex body given by its LOCAL-frame vertices, FLAT (x, y, z per
        vertex) -- see `collision/hull.mojo` for why flat, not `List[Vec3]`.

        The `half` extent recorded is the vertex cloud's bounding half-size,
        so every AABB-based path (broadphase fattening, sleeping, islands)
        keeps working unchanged and conservatively -- a hull is never
        smaller than the box the rest of the engine already reasons about."""
        self.epoch += 1  # 17.85: invalidates the narrowphase reuse cache
        var h = Vec3(0, 0, 0, 0)
        for vi in range(len(verts) // 3):
            comptime for k in range(3):
                if abs(verts[3 * vi + k]) > h[k]:
                    h[k] = abs(verts[3 * vi + k])
        var i = self.add(h, at)
        self.shape[i] = ShapeKind.hull
        self.hull_id[i] = len(self.hulls)
        self.hulls.append(HullShape(verts))
        return i

    def add_trimesh(
        mut self, verts: List[Real], indices: List[Int], at: Int = -1,
        active: List[UInt8] = List[UInt8](),
    ) raises -> Int:
        """Static triangle soup. `verts` is flat (x, y, z per vertex) in
        WORLD space, `indices` three per triangle. Always static (see
        `physics.solver6.ContactScene6.add_trimesh`).

        The owning body's pose is ignored, as documented: `world_aabb` is the
        mesh's own world-space bounds, computed once here, and `fat_aabb`
        returns it (grown by the usual speculative margin) instead of
        centring a box on the body's position (17.0f / F3)."""
        self.epoch += 1  # 17.85: invalidates the narrowphase reuse cache
        var m = TriMesh(verts, indices)
        m.classify_edges(ACTIVE_ANGLE_DEFAULT, active=len(active) == 0)
        if len(active) > 0:
            m.set_active_edges(active)
        else:
            m.default_active = True
        var bb = m.bounds()
        var i = self.add(bb.half_extents(), at)
        self.shape[i] = ShapeKind.trimesh
        self.mesh_id[i] = len(self.meshes)
        self.world_aabb[i] = bb
        self.meshes.append(m^)
        return i

    def move_trimesh(mut self, i: Int, world_verts: List[Real]) raises:
        """Replace mesh collider `i`'s vertices (same triangles, same
        active-edge flags) and its world AABB: a kinematic mesh re-placed
        at its body's pose (ROADMAP 17.45)."""
        self.world_aabb[i] = self.place_mesh(self.mesh_id[i], world_verts)

    def place_mesh(mut self, row: Int, world_verts: List[Real]) raises -> AABB[3]:
        """`move_trimesh` for row `row` of `meshes`, whether or not a collider has it: returns the new bounds."""
        self.epoch += 1
        var m = TriMesh(world_verts, self.meshes[row].idx)
        m.set_active_edges(self.meshes[row].active)
        m.default_active = self.meshes[row].default_active
        m.convex = self.meshes[row].convex.copy()
        m.material = self.meshes[row].material.copy()
        var bb = m.bounds()
        self.meshes[row] = m^
        return bb

    def add_heightfield(
        mut self, heights: List[Real], nx: Int, nz: Int,
        cell: Real, ox: Real = 0, oz: Real = 0, at: Int = -1,
    ) raises -> Int:
        """Static heightfield -- see `add_trimesh`; the same world-space
        `world_aabb` treatment (body pose ignored) applies here too."""
        self.epoch += 1  # 17.85: invalidates the narrowphase reuse cache
        var f = HeightField(heights, nx, nz, cell, ox, oz)
        f.set_active_angle(ACTIVE_ANGLE_DEFAULT)
        var bb = f.bounds()
        var i = self.add(bb.half_extents(), at)
        self.shape[i] = ShapeKind.heightfield
        self.mesh_id[i] = len(self.fields)
        self.world_aabb[i] = bb
        self.fields.append(f^)
        return i

    def add_sdf(mut self, var grid: SdfGrid, at: Int = -1) -> Int:
        """Static signed distance grid (ROADMAP 17.52), world coordinates like
        `add_trimesh` (the owning body's pose is ignored). Contacts sample
        the other shape against the grid (`contact_gen.try_sdf_pair`)."""
        self.epoch += 1  # 17.85: invalidates the narrowphase reuse cache
        var span = grid.cell * Real(max(grid.res - 1, 0))
        var bb = AABB[3](grid.origin, grid.origin + Vec3(span, span, span, 0))
        var i = self.add(bb.half_extents(), at)
        self.shape[i] = ShapeKind.sdf
        self.mesh_id[i] = len(self.sdfs)
        self.world_aabb[i] = bb
        self.sdfs.append(grid^)
        return i

    def shift_static(mut self, d: Vec3) raises:
        """Origin rebasing (ROADMAP 17.8): move every WORLD-space static shape
        by `-d` -- triangle meshes and heightfields store world coordinates
        (their owning body's pose is ignored, see `add_trimesh`). Each is
        rebuilt through its constructor from the shifted source data, so the
        BVH, normals and per-block bounds come out exactly as if it had been
        added at the new coordinates; `world_aabb` follows. Box, sphere,
        capsule and hull shapes are body-relative and need nothing."""
        self.epoch += 1  # 17.85: invalidates the narrowphase reuse cache
        for i in range(len(self.shape)):
            var k = self.shape[i]
            match k:
                case == ShapeKind.trimesh:
                    var mi = self.mesh_id[i]
                    var v = self.meshes[mi].v.copy()
                    for j in range(len(v) // 3):
                        v[3 * j] -= d[0]
                        v[3 * j + 1] -= d[1]
                        v[3 * j + 2] -= d[2]
                    var m = TriMesh(v, self.meshes[mi].idx)
                    # carry the surface data the constructor resets (17.19:
                    # active flags, now on by default, were lost here)
                    m.set_active_edges(self.meshes[mi].active)
                    m.default_active = self.meshes[mi].default_active
                    m.convex = self.meshes[mi].convex.copy()
                    m.material = self.meshes[mi].material.copy()
                    self.meshes[mi] = m^
                    self.world_aabb[i] = self.meshes[mi].bounds()
                case == ShapeKind.heightfield:
                    var fi = self.mesh_id[i]
                    ref f = self.fields[fi]
                    var h = f.h.copy()
                    for j in range(len(h)):
                        h[j] -= d[1]
                    var nf = HeightField(h, f.nx, f.nz, f.cell, f.ox - d[0], f.oz - d[2])
                    nf.active_cos = f.active_cos
                    nf.material = f.material.copy()
                    self.fields[fi] = nf^
                    self.world_aabb[i] = self.fields[fi].bounds()
                case == ShapeKind.sdf:
                    var si = self.mesh_id[i]
                    self.sdfs[si].origin = self.sdfs[si].origin - d
                    self.world_aabb[i] = AABB[3](self.world_aabb[i].min - d, self.world_aabb[i].max - d)
                case _:
                    pass

    def deform_heightfield(
        mut self, i: Int, cx: Real, cz: Real, radius: Real, delta: Real,
        incremental: Bool = True,
    ) raises -> Int:
        """Edit heightfield collider `i` (ROADMAP 17.30) and refresh its
        world AABB and conservative half extents -- from the field's block
        summary (`incremental`) or by rescanning every height; the two give
        the same box. Returns the number of corners edited."""
        self.epoch += 1  # 17.85: invalidates the narrowphase reuse cache
        if self.shape[i] != ShapeKind.heightfield:
            raise Error("ColliderSet.deform_heightfield: collider is not a heightfield")
        var k = self.mesh_id[i]
        var edited = self.fields[k].deform(cx, cz, radius, delta)
        var bb = self.fields[k].bounds_blocks() if incremental else self.fields[k].bounds()
        self.world_aabb[i] = bb
        self.half[i] = bb.half_extents()
        return edited

    def write_heights(mut self, i: Int, blocks: List[Int], was: List[Real], to: List[Real]):
        """Set the corners of heightfield collider `i` at which `to` differs from `was`, both as
        `HeightField.read_block` gives `blocks` one after the other, and refresh its box."""
        self.epoch += 1
        ref f = self.fields[self.mesh_id[i]]
        var h = List[Real](capacity=BLOCK_CORNERS)
        for k in range(len(blocks)):
            h.clear()
            f.read_block(blocks[k], h)
            for c in range(BLOCK_CORNERS):
                var x = k * BLOCK_CORNERS + c
                if was[x].to_bits() != to[x].to_bits():
                    h[c] = to[x]
            f.write_block(blocks[k], h)
        var bb = f.bounds_blocks()
        self.world_aabb[i] = bb
        self.half[i] = bb.half_extents()

    def set_filter(mut self, i: Int, category: UInt32, mask: UInt32):
        """Which layer collider `i` is on, and which layers it collides with.

        Symmetric by construction: both directions must agree, so "players do
        not hit players" is one bit cleared, not a rule that has to be
        repeated on every other body."""
        self.epoch += 1  # 17.85: invalidates the narrowphase reuse cache
        self.category[i] = category
        self.mask[i] = mask

    def set_sensor(mut self, i: Int, on: Bool):
        """A sensor overlaps but never pushes: it reports contact events and
        is skipped by every solve pass. Trigger volumes are the point."""
        self.epoch += 1  # 17.85: invalidates the narrowphase reuse cache
        self.sensor[i] = on

    # --------------------------------------------------------- predicates

    def set_carriers(mut self, var to: List[Int]):
        """Replace `carrier` (as long as the registry, or empty)."""
        if len(to) != len(self.carrier):
            self.epoch += 1
        else:
            for i in range(len(to)):
                if to[i] != self.carrier[i]:
                    self.epoch += 1
                    break
        self.carrier = to^

    def should_collide(self, i: Int, j: Int) -> Bool:
        var n = len(self.carrier)
        if n > 0 and ((i < n and self.carrier[i] == j) or (j < n and self.carrier[j] == i)):
            return False
        return (self.category[i] & self.mask[j]) != 0 and (
            self.category[j] & self.mask[i]
        ) != 0

    def is_sensor(self, i: Int) -> Bool:
        return self.sensor[i]

    # ------------------------------------------------------- rows (undo, ROADMAP 17.43)

    def row(self, i: Int) -> ColliderRow:
        return ColliderRow(
            self.shape[i], self.half[i], self.hull_id[i], self.mesh_id[i], self.world_aabb[i], self.category[i],
            self.mask[i], self.sensor[i],
        )

    def set_row(mut self, i: Int, r: ColliderRow):
        """Make collider `i` what `r` says. Its `hull_id` / `mesh_id` must be rows of this set."""
        self.epoch += 1  # 17.85: invalidates the narrowphase reuse cache
        self.shape[i] = r.shape
        self.half[i] = r.half
        self.hull_id[i] = r.hull_id
        self.mesh_id[i] = r.mesh_id
        self.world_aabb[i] = r.world_aabb
        self.category[i] = r.category
        self.mask[i] = r.mask
        self.sensor[i] = r.sensor

    def holds(self, r: ColliderRow) -> Bool:
        """The tables have the row that `r` names."""
        match r.shape:
            case == ShapeKind.hull:
                return 0 <= r.hull_id < len(self.hulls)
            case == ShapeKind.trimesh:
                return 0 <= r.mesh_id < len(self.meshes)
            case == ShapeKind.heightfield:
                return 0 <= r.mesh_id < len(self.fields)
            case == ShapeKind.sdf:
                return 0 <= r.mesh_id < len(self.sdfs)
            case == ShapeKind.compound:
                return 0 <= r.mesh_id < len(self.comp_first)
            case _:
                pass
        return True

    def copy_geometry(mut self, src: Self, r: ColliderRow) -> ColliderRow:
        """Copy the vertices, triangles, heights or children behind `r`, a row of `src`, into this set's tables, and
        return `r` naming the copy. Adds no collider. A shape that is all in its row is returned as it is."""
        var out = r
        match r.shape:
            case == ShapeKind.hull:
                out.hull_id = len(self.hulls)
                self.hulls.append(src.hulls[r.hull_id].copy())
            case == ShapeKind.trimesh:
                out.mesh_id = len(self.meshes)
                self.meshes.append(src.meshes[r.mesh_id].copy())
            case == ShapeKind.heightfield:
                out.mesh_id = len(self.fields)
                self.fields.append(src.fields[r.mesh_id].copy())
            case == ShapeKind.sdf:
                out.mesh_id = len(self.sdfs)
                self.sdfs.append(src.sdfs[r.mesh_id].copy())
            case == ShapeKind.compound:
                out.mesh_id = len(self.comp_first)
                self.comp_first.append(len(self.kid_desc))
                self.comp_n.append(src.comp_n[r.mesh_id])
                for k in range(src.comp_first[r.mesh_id], src.comp_first[r.mesh_id] + src.comp_n[r.mesh_id]):
                    var d = src.kid_desc[k]
                    if d.hid >= 0:
                        self.hulls.append(src.hulls[d.hid].copy())
                        d.hid = len(self.hulls) - 1
                    self.kid_desc.append(d)
                    self.kid_pos.append(src.kid_pos[k])
                    self.kid_rot.append(src.kid_rot[k])
            case _:
                pass
        return out

    def same_data(self, r: ColliderRow, src: Self, o: ColliderRow) -> Bool:
        """The vertices, triangles, heights or children behind `r` are the ones behind `o`, a row of `src`: a copy made by
        `copy_geometry` is still what this set has. False when a table lacks the row, True for two shapes that are all in
        their rows. What is computed from the rest (normals, trees, block bounds) is not compared."""
        if r.shape != o.shape or not self.holds(r) or not src.holds(o):
            return False
        match r.shape:
            case == ShapeKind.hull:
                return _same_hull(self.hulls[r.hull_id], src.hulls[o.hull_id])
            case == ShapeKind.trimesh:
                ref a = self.meshes[r.mesh_id]
                ref b = src.meshes[o.mesh_id]
                return (
                    a.v == b.v and a.idx == b.idx and a.active == b.active and a.default_active == b.default_active
                    and a.material == b.material
                )
            case == ShapeKind.heightfield:
                ref a = self.fields[r.mesh_id]
                ref b = src.fields[o.mesh_id]
                return (
                    a.nx == b.nx and a.nz == b.nz and a.cell == b.cell and a.ox == b.ox and a.oz == b.oz
                    and a.active_cos == b.active_cos and a.h == b.h and a.material == b.material
                )
            case == ShapeKind.sdf:
                ref a = self.sdfs[r.mesh_id]
                ref b = src.sdfs[o.mesh_id]
                return a.res == b.res and a.cell == b.cell and a.origin == b.origin and a.values == b.values
            case == ShapeKind.compound:
                var n = self.comp_n[r.mesh_id]
                if n != src.comp_n[o.mesh_id]:
                    return False
                for k in range(n):
                    var i = self.comp_first[r.mesh_id] + k
                    var j = src.comp_first[o.mesh_id] + k
                    var a = self.kid_desc[i]
                    var b = src.kid_desc[j]
                    if a.kind != b.kind or a.half != b.half or (a.hid < 0) != (b.hid < 0):
                        return False
                    if a.hid >= 0 and not _same_hull(self.hulls[a.hid], src.hulls[b.hid]):
                        return False
                    if self.kid_pos[i] != src.kid_pos[j] or not _same_quat(self.kid_rot[i], src.kid_rot[j]):
                        return False
            case _:
                pass
        return True

    def geometry_bytes(self) -> Int:
        """The size of the shapes' own tables, without the per-collider lists."""
        comptime R = size_of[Real]()
        var n = 0
        for h in self.hulls:
            n += size_of[HullShape]() + R * (len(h.v) + len(h.f) + len(h.fo))
        for m in self.meshes:
            n += size_of[TriMesh]() + R * (len(m.v) + len(m.nrm)) + size_of[Int]() * len(m.idx)
            n += len(m.active) + 2 * len(m.material) + m.bvh.bytes()
        for f in self.fields:
            n += size_of[HeightField]() + R * (len(f.h) + len(f.bmin) + len(f.bmax)) + 2 * len(f.material)
        for g in self.sdfs:
            n += size_of[SdfGrid]() + R * len(g.values)
        n += len(self.kid_desc) * (size_of[ShapeDesc]() + size_of[Vec3]() + size_of[Quat]())
        return n + 2 * size_of[Int]() * len(self.comp_first)

    def surface(self, i: Int) -> Surface:
        return self.surface_of(self.row(i))

    def surface_of(self, r: ColliderRow) -> Surface:
        """`surface` of the mesh or heightfield that `r` names, whether or not a collider still has it."""
        var out = Surface()
        if r.shape == ShapeKind.trimesh:
            ref m = self.meshes[r.mesh_id]
            out.active = m.active.copy()
            out.default_active = m.default_active
            out.material = m.material.copy()
        elif r.shape == ShapeKind.heightfield:
            ref f = self.fields[r.mesh_id]
            out.active_cos = f.active_cos
            out.material = f.material.copy()
        return out^

    def set_surface(mut self, i: Int, s: Surface):
        self.set_surface_of(self.row(i), s)

    def set_surface_of(mut self, r: ColliderRow, s: Surface):
        """Put back what `surface_of` gave for the same mesh or heightfield."""
        self.epoch += 1  # 17.85: invalidates the narrowphase reuse cache
        if r.shape == ShapeKind.trimesh:
            ref m = self.meshes[r.mesh_id]
            m.active = s.active.copy()
            m.default_active = s.default_active
            m.material = s.material.copy()
        elif r.shape == ShapeKind.heightfield:
            ref f = self.fields[r.mesh_id]
            f.active_cos = s.active_cos
            f.material = s.material.copy()

    # ------------------------------------------------------- mesh midphase

    def set_round_radius(mut self, i: Int, r: Real):
        """Collider `i`, a hull, is a cylinder of radius `r` about its local Y (`HullShape.round_r`)."""
        self.hulls[self.hull_id[i]].round_r = r

    def round_radius(self, i: Int) -> Real:
        return self.round_radius_d(self.desc(i))

    def round_radius_d(self, d: ShapeDesc) -> Real:
        """Cylinder radius of hull collider `i` (ROADMAP 17.52), else 0."""
        if d.kind == ShapeKind.hull:
            return self.hulls[d.hid].round_r
        return 0

    def mesh_ray_candidates(self, i: Int, o: Vec3, d: Vec3, max_t: Real, mut out: List[Int]):
        """Triangles of static collider `i` along a ray segment (ROADMAP
        17.53): BVH descent for a trimesh, a grid DDA for a heightfield."""
        if self.shape[i] == ShapeKind.trimesh:
            self.meshes[self.mesh_id[i]].ray_candidates(o, d, max_t, out)
        else:
            self.fields[self.mesh_id[i]].ray_candidates(o, d, max_t, out)

    def mesh_candidates(self, i: Int, box: AABB[3], mut out: List[Int]):
        """Triangles of static collider `i` that could touch `box`. The two
        static kinds answer this differently -- BVH descent vs cell
        arithmetic -- and that is the only place they differ; everything
        downstream is shared."""
        if self.shape[i] == ShapeKind.trimesh:
            self.meshes[self.mesh_id[i]].candidates(box, out)
        else:
            self.fields[self.mesh_id[i]].candidates(box, out)

    def mesh_tri(self, i: Int, t: Int) -> ConvexPoly[3]:
        if self.shape[i] == ShapeKind.trimesh:
            return self.meshes[self.mesh_id[i]].tri(t)
        return self.fields[self.mesh_id[i]].tri(t)

    def mesh_active(self, i: Int, t: Int) -> UInt8:
        """Active-edge flags of triangle `t` (ROADMAP 17.45); a heightfield
        computes them from its grid with its active angle
        (`ACTIVE_ANGLE_DEFAULT` unless `set_active_angle` changed it)."""
        if self.shape[i] == ShapeKind.trimesh:
            return self.meshes[self.mesh_id[i]].active[t]
        return self.fields[self.mesh_id[i]].active(t)

    def mesh_convex(self, i: Int, t: Int) -> UInt8:
        """Convex-edge flags of trimesh triangle `t` (`TriMesh.convex`)."""
        return self.meshes[self.mesh_id[i]].convex[t]

    def set_active_angle(mut self, i: Int, angle: Real) raises:
        """Active-edge guard of mesh / heightfield collider `i` (ROADMAP
        17.45 / 17.19): seams flatter than `angle` radians stop producing
        edge normals; negative = every edge active (the behaviour before
        17.19 made `ACTIVE_ANGLE_DEFAULT` the default)."""
        self.epoch += 1  # 17.85: invalidates the narrowphase reuse cache
        match self.shape[i]:
            case == ShapeKind.trimesh:
                self.meshes[self.mesh_id[i]].set_active_angle(angle)
            case == ShapeKind.heightfield:
                self.fields[self.mesh_id[i]].set_active_angle(angle)
            case _:
                raise Error("ColliderSet.set_active_angle: collider is not a mesh or heightfield")

    def set_materials(mut self, i: Int, ids: List[Int]) raises:
        """Per-triangle surface material ids of mesh / heightfield collider
        `i` (ROADMAP 17.53); raises for any other kind."""
        self.epoch += 1  # 17.85: invalidates the narrowphase reuse cache
        match self.shape[i]:
            case == ShapeKind.trimesh:
                self.meshes[self.mesh_id[i]].set_materials(ids)
            case == ShapeKind.heightfield:
                self.fields[self.mesh_id[i]].set_materials(ids)
            case _:
                raise Error("ColliderSet.set_materials: collider is not a mesh or heightfield")

    def material(self, i: Int, t: Int) -> Int:
        """Surface material id of triangle `t` of collider `i`; -1 when none
        is set, `t` is out of range, or `i` is not a mesh / heightfield."""
        if i < 0 or i >= len(self.shape) or t < 0:
            return -1
        if self.shape[i] == ShapeKind.trimesh:
            ref m = self.meshes[self.mesh_id[i]].material
            return Int(m[t]) if t < len(m) else -1
        if self.shape[i] == ShapeKind.heightfield:
            ref m = self.fields[self.mesh_id[i]].material
            return Int(m[t]) if t < len(m) else -1
        return -1

    def mesh_tri_faces(self, i: Int, t: Int) -> List[Real]:
        if self.shape[i] == ShapeKind.trimesh:
            return self.meshes[self.mesh_id[i]].tri_faces(t)
        return self.fields[self.mesh_id[i]].tri_faces(t)

    # ------------------------------------------------------- hull dispatch

    def hull_world(self, i: Int, pose: Pose3) -> ConvexPoly[3]:
        return self.hull_world_d(self.desc(i), pose)

    def hull_world_d(self, d: ShapeDesc, pose: Pose3) -> ConvexPoly[3]:
        """The real hull geometry (no shape substitution, no inflation) --
        for 17.13 scene queries that want the exact collider, not the
        contact-margin-inflated approximation `as_hull` builds."""
        return self.hulls[d.hid].world(
            pose.position, pose.axes[0], pose.axes[1], pose.axes[2]
        )

    def hull_faces(self, i: Int, pose: Pose3, infl: Vec3, mr: Real) -> List[Real]:
        return self.hull_faces_d(self.desc(i), pose, infl, mr)

    def hull_faces_d(self, d: ShapeDesc, pose: Pose3, infl: Vec3, mr: Real) -> List[Real]:
        """World-frame face normals for collider `i` under the same shape
        substitution `as_hull` makes. Needed because EPA's normal is only as
        good as its polytope, and the contact patch depends on snapping it to
        a real face (see `collision/hull.mojo`)."""
        ref ax = pose.axes
        var k = d.kind
        if k == ShapeKind.hull:
            return self.hulls[d.hid].world_normals(ax[0], ax[1], ax[2])
        var hs = d.half + infl
        if k == ShapeKind.sphere:
            hs = Vec3(d.half[0] + mr, d.half[0] + mr, d.half[0] + mr, 0)
        elif k == ShapeKind.capsule:
            hs = Vec3(d.half[0] + mr, d.half[1] + d.half[0] + mr, d.half[0] + mr, 0)
        return HullShape.box_world_normals(hs, ax[0], ax[1], ax[2])

    def as_hull(self, i: Int, pose: Pose3, infl: Vec3, mr: Real) -> ConvexPoly[3]:
        return self.as_hull_d(self.desc(i), pose, infl, mr)

    def as_hull_d(self, d: ShapeDesc, pose: Pose3, infl: Vec3, mr: Real) -> ConvexPoly[3]:
        """Any supported shape as a convex point cloud, so the hull path can
        meet box/sphere/capsule without a separate routine per pairing.

        Spheres and capsules are only APPROXIMATED here (a sphere has no
        vertices), so they keep their own exact routines in `pair_manifold`
        and this is used solely for hull-vs-* pairs, where an approximation
        of the round side is still better than no contact at all."""
        ref ax = pose.axes
        var k = d.kind
        if k == ShapeKind.hull:
            # Inflate the hull the same way the box path inflates its boxes,
            # by pushing each vertex out along its own octant. For a box hull
            # this reproduces `half + infl` exactly; for a general hull it is
            # the same conservative widening.
            var p = ConvexPoly[3]()
            for vi in range(self.hulls[d.hid].nv()):
                var v = self.hulls[d.hid].vert(vi)
                var o = Vec3(
                    infl[0] if v[0] >= 0 else -infl[0],
                    infl[1] if v[1] >= 0 else -infl[1],
                    infl[2] if v[2] >= 0 else -infl[2],
                    0,
                )
                var w = v + o
                p.add(pose.position + ax[0] * w[0] + ax[1] * w[1] + ax[2] * w[2])
            return p^
        var hs = d.half + infl
        if k == ShapeKind.sphere:
            hs = Vec3(d.half[0] + mr, d.half[0] + mr, d.half[0] + mr, 0)
        elif k == ShapeKind.capsule:
            hs = Vec3(d.half[0] + mr, d.half[1] + d.half[0] + mr, d.half[0] + mr, 0)
        return HullShape.box_world(hs, pose.position, ax[0], ax[1], ax[2])

    def hull_is_bent_by_inflation(self, i: Int) -> Bool:
        return self.hull_is_bent_by_inflation_d(self.desc(i))

    def hull_is_bent_by_inflation_d(self, d: ShapeDesc) -> Bool:
        """True for a HULL collider that is not a centred box: octant inflation
        would bend its faces, so the speculative margin goes to
        `hull_manifold` instead (see there)."""
        return d.kind == ShapeKind.hull and not self.hulls[d.hid].box_like

    def desc(self, i: Int) -> ShapeDesc:
        """Collider `i`'s own shape as the pair dispatch sees it."""
        return ShapeDesc(self.shape[i], self.half[i], self.hull_id[i])

    def pair_manifold(
        self, i: Int, j: Int, pose_i: Pose3, pose_j: Pose3, mr: Real, infl: Vec3,
        keep: Real = Real(1e30), spin: Real = 0,
    ) -> ContactManifold[3]:
        """`shape_pair` on colliders `i` and `j`'s own shapes."""
        return self.shape_pair(self.desc(i), pose_i, self.desc(j), pose_j, mr, infl, keep, spin)

    def shape_pair(
        self, di: ShapeDesc, pose_i: Pose3, dj: ShapeDesc, pose_j: Pose3, mr: Real, infl: Vec3,
        keep: Real = Real(1e30), spin: Real = 0,
    ) -> ContactManifold[3]:
        """Shape-pair dispatch (kinds normalised so a-kind <= b-kind; the
        manifold normal is flipped back when the pair had to be swapped).

        Callers must pre-filter out static-mesh kinds (ShapeKind.trimesh /
        ShapeKind.heightfield) -- `contact_gen.try_pair` routes those through
        `try_mesh_pair`'s triangle-candidate path before either shape can
        reach here (17.0f / F4a). What is left below is exhaustive over the
        remaining kinds {BOX, SPHERE, CAPSULE, HULL}: with ka <= kb, every
        pair through (0,0)-(2,3) is either an explicit branch or caught by
        `kb == ShapeKind.hull` (hull is the largest of the four, so that branch
        alone covers every hull combination), leaving exactly (CAPSULE,
        CAPSULE) for the explicit branch below -- an unrecognised pair past
        that point is a broken invariant upstream (a caller that let a mesh
        kind through), not a case this function can make sense of, so it
        aborts rather than guessing (docs/ARCHITECTURE.md error policy S2)."""
        var da = di
        var db = dj
        var pa = pose_i.copy()
        var pb = pose_j.copy()
        var flip = False
        if da.kind.code() > db.kind.code():
            da = dj
            db = di
            pa = pose_j.copy()
            pb = pose_i.copy()
            flip = True
        var ka = da.kind
        var kb = db.kind
        var m: ContactManifold[3]
        # A FAST pair (the box-box rule below, for every kind): inflating a
        # box or a box-like hull by the speculative margin moves its corners
        # out by up to the relative travel per step (33 m at 2000 m/s), so
        # the SAT axis and the contact points come from a body that is not
        # there -- a capsule and a cube hull 8 cm apart got a z normal and a
        # 0.21 m "depth" and never stopped closing (ROADMAP 17.46, #273).
        # A fast pair keeps the real box / hull and passes the margin as the
        # speculative distance; a round side may still grow by the whole
        # margin (a ball offset is exact).
        var thin_ab = min(min(da.half[0], min(da.half[1], da.half[2])), min(db.half[0], min(db.half[1], db.half[2])))
        # (unlike box-box, the rotational share counts here: a capsule
        # spinning at 2000 rad/s inflated a wall by 2.8 m and was pushed
        # through it)
        var fast = infl[0] > max(keep, keep * 0.5 + thin_ab * 0.25)
        if kb == ShapeKind.ellipsoid:
            # ROADMAP 17.52: the largest kind, so always `b` here; computed
            # from the ellipsoid's side (exact shapes, the whole margin)
            m = self.ellipsoid_pair_d(db, pb, da, pa, mr * 2)
            m.normal = -m.normal
        elif ka == ShapeKind.box and kb == ShapeKind.box:
            # Box-box (ROADMAP 17.19, 2026-11-25): a slow pair inflates the
            # extents as before (bit-identical to the earlier manifold). A
            # fast pair -- infl past `thr`, i.e. relative travel per step
            # beyond half the pair's thinnest half-extent (the CCD "could
            # jump the thinnest feature" test) and past `keep` (try_pair:
            # the base margin) -- keeps the real boxes and passes the
            # inflation as `box_box_manifold`'s `spec`, so the points stay
            # on the boxes instead of moving sideways by infl and spinning
            # a head-on bullet. `spin` is the part of infl that comes from
            # rotation (the light cone's |w| r, 17.100): only linear travel
            # decides, so a spinning body whose centre is slow is unchanged.
            # infl is uniform.
            var thin = min(min(da.half[0], min(da.half[1], da.half[2])), min(db.half[0], min(db.half[1], db.half[2])))
            var thr = max(keep, keep * 0.5 + thin * 0.25) + spin
            var k = infl[0] if infl[0] <= thr else Real(0)
            var kv = Vec3(k, k, k, 0)
            m = box_box_manifold(
                pa.position, pa.axes, da.half + kv,
                pb.position, pb.axes, db.half + kv, infl[0] - k,
            )
        elif ka == ShapeKind.box and kb == ShapeKind.sphere:
            # sphere_box normal is sphere->box == b->a: flip once more
            if fast:
                m = sphere_box_manifold(pb.position, db.half[0] + mr + infl[0], pa.position, pa.axes, da.half)
            else:
                m = sphere_box_manifold(
                    pb.position, db.half[0] + mr,
                    pa.position, pa.axes, da.half + infl,
                )
            m.normal = -m.normal
        elif ka == ShapeKind.box and kb == ShapeKind.capsule:
            if fast:
                m = capsule_box_manifold(
                    pb.position, pb.axes[1], db.half[1], db.half[0] + mr + infl[0], pa.position, pa.axes, da.half,
                )
            else:
                m = capsule_box_manifold(
                    pb.position, pb.axes[1],
                    db.half[1], db.half[0] + mr,
                    pa.position, pa.axes, da.half + infl,
                )
            m.normal = -m.normal
        elif ka == ShapeKind.sphere and kb == ShapeKind.sphere:
            m = sphere_sphere_manifold(
                pa.position, da.half[0] + mr,
                pb.position, db.half[0] + mr,
            )
        elif ka == ShapeKind.sphere and kb == ShapeKind.capsule:
            # capsule_sphere normal is capsule->sphere == b->a
            m = capsule_sphere_manifold(
                pb.position, pb.axes[1],
                db.half[1], db.half[0] + mr,
                pa.position, da.half[0] + mr,
            )
            m.normal = -m.normal
        elif kb == ShapeKind.hull:
            # any-vs-hull: both sides go through the convex point-cloud path.
            # Placed before capsule-capsule because the kinds are normalised
            # (ka <= kb) and hull is the highest kind BELOW the static mesh
            # kinds, so kb == ShapeKind.hull catches hull-box, hull-sphere,
            # hull-capsule and hull-hull alike.
            # A HULL side is not inflated by the speculative margin (inflation
            # bends the faces of any non-box hull -- see `hull_manifold`); its
            # share of the margin goes to `hull_manifold` as `spec` instead and
            # is added back to the depths, the convention `try_pair` expects.
            var zero = Vec3(0, 0, 0, 0)
            var spec = Real(0)
            var ia = infl
            var ma = mr
            var ib = infl
            var mb = mr
            if fast or self.hull_is_bent_by_inflation_d(da):
                ia = zero
                ma = Real(0)
                spec += infl[0]
            if fast or self.hull_is_bent_by_inflation_d(db):
                ib = zero
                mb = Real(0)
                spec += infl[0]
            m = hull_manifold(
                self.as_hull_d(da, pa, ia, ma), self.as_hull_d(db, pb, ib, mb),
                self.hull_faces_d(da, pa, ia, ma), self.hull_faces_d(db, pb, ib, mb),
                spec,
            )
            if spec > 0:
                for kk in range(m.count):
                    m.depths[kk] += spec
            # ROADMAP 17.52: a cylinder lying on a box touches it along its
            # curved side -- the capsule manifold of the same axis and radius
            # is exact there (the polygon hull would roll like a polygon).
            # Only when the hull normal is across the axis (|n . axis| < 0.5):
            # an end cap on the box stays on the hull path.
            if ka == ShapeKind.box and self.round_radius_d(db) > 0 and m.hit:
                if abs(dot(m.normal, pb.axes[1])) < 0.5:
                    var ri = self.round_radius_d(db) + mr
                    var bi = da.half + infl
                    if fast:
                        ri += infl[0]
                        bi = da.half
                    m = capsule_box_manifold(pb.position, pb.axes[1], db.half[1], ri, pa.position, pa.axes, bi)
                    m.normal = -m.normal
        elif ka == ShapeKind.capsule and kb == ShapeKind.capsule:
            m = capsule_capsule_manifold(
                pa.position, pa.axes[1], da.half[1], da.half[0] + mr,
                pb.position, pb.axes[1], db.half[1], db.half[0] + mr,
            )
        else:
            abort(
                "ColliderSet.pair_manifold: unsupported collider-kind pair ("
                + String(ka) + ", " + String(kb) + ") -- static mesh kinds"
                " must be routed through contact_gen.try_mesh_pair before"
                " reaching this exhaustive box/sphere/capsule/hull dispatch"
            )
        if flip and m.hit:
            m.normal = -m.normal
        return m

    def fat_aabb(
        self, i: Int, pose: Pose3, vel: Vec3, spec_dt: Real, margin_base: Real = SPEC_BASE
    ) -> AABB[3]:
        """World AABB of collider `i`'s oriented box (`half`, conservative for
        sphere/capsule too), grown by r_i = margin_base/2 + |v_i|*spec_dt.
        Chosen so r_i + r_j == the pair speculative margin exactly, hence
        fat-AABB overlap is a conservative superset of any inflated-OBB
        overlap (the broadphase parity guarantee).

        ShapeKind.trimesh/ShapeKind.heightfield are the exception: their `world_aabb`
        (set once at `add_trimesh`/`add_heightfield` time, world-space,
        ignoring the owning body's pose per the documented contract) is
        returned instead of a box centred on `pose.position` -- grown by the
        same r_i so the parity guarantee above still holds even though a
        static mesh never moves (17.0f / F3)."""
        var k = self.shape[i]
        if k == ShapeKind.trimesh or k == ShapeKind.heightfield or k == ShapeKind.sdf:
            var r0 = Real(0)
            if spec_dt > 0:
                r0 = margin_base * 0.5 + sqrt(dot(vel, vel)) * spec_dt
            var bb = self.world_aabb[i]
            return AABB[3](
                bb.min - Vec3(r0, r0, r0, 0), bb.max + Vec3(r0, r0, r0, 0)
            )
        ref ax = pose.axes
        var h = self.half[i]
        if k == ShapeKind.capsule:
            # `half` is (r, half_len, r): the segment's box. The end caps
            # reach r further along the axis (ROADMAP 17.53 found a ray
            # hitting a cap outside this box).
            h[1] += h[0]
        var wh = Vec3(0, 0, 0, 0)
        comptime for k in range(3):
            wh[k] = (
                abs(ax[0][k]) * h[0]
                + abs(ax[1][k]) * h[1]
                + abs(ax[2][k]) * h[2]
            )
        var r = Real(0)
        if spec_dt > 0:
            r = margin_base * 0.5 + sqrt(dot(vel, vel)) * spec_dt
        return AABB[3].from_center(pose.position, wh + Vec3(r, r, r, 0))

    def _mesh_crossing(self, i: Int, a: Vec3, b: Vec3) -> Tuple[Bool, Vec3, Vec3]:
        """The first triangle of mesh `i` that the segment from `a` to `b` goes through: (found, point on it, unit
        normal on the side of `a`). A segment that starts on a triangle does not cross that one."""
        var lo = Vec3(min(a[0], b[0]), min(a[1], b[1]), min(a[2], b[2]), 0)
        var hi = Vec3(max(a[0], b[0]), max(a[1], b[1]), max(a[2], b[2]), 0)
        var tris = List[Int]()
        self.mesh_candidates(i, AABB[3](lo, hi), tris)
        var best = Real(2)
        var at = a
        var n = Vec3(0, 1, 0, 0)
        for c in range(len(tris)):
            var tf = self.mesh_tri_faces(i, tris[c])
            if len(tf) < 3:
                continue
            var tri = self.mesh_tri(i, tris[c])
            if len(tri.points) < 3:
                continue
            var face_n = Vec3(tf[0], tf[1], tf[2], 0)
            var da = dot(a - tri.points[0], face_n)
            var db = dot(b - tri.points[0], face_n)
            if not (da > 0 and db <= 0) and not (da < 0 and db >= 0):
                continue
            var u = da / (da - db)
            if u >= best:
                continue
            var q = a + (b - a) * u
            var off = q - closest_point_on_triangle(q, tri.points[0], tri.points[1], tri.points[2])
            if dot(off, off) > 1e-8:
                continue
            best = u
            at = q
            n = face_n if da > 0 else -face_n
        return (best <= 1, at, n)

    def soft_particle_contact(
        self, i: Int, pose: Pose3, p: Vec3, prev: Vec3, r: Real
    ) -> Tuple[Bool, Vec3, Vec3]:
        """Point-vs-shape closest point / signed distance for a soft-body
        particle of radius `r` centred at world point `p` against collider
        `i`, restricted to HULL/TRIMESH/HEIGHTFIELD -- box/sphere/capsule
        keep their own exact closed forms inline in
        `physics.soft_couple.softbody_pass` (17.0f / F4b: those three kinds
        used to be substituted with a sphere of radius `half.x` at the
        body's position, which for a level mesh is a sphere the size of the
        level). Returns (hit, target, normal): if `hit`, `target` is where
        the particle should be moved so it just touches the surface and
        `normal` is the outward push direction (unit length).

        HULL: SAT over the hull's own face planes (`HullShape.face` /
        `face_offset`, built once at construction) -- the same
        exact-on-a-face, approximate-at-an-edge-or-corner tradeoff
        `hull_manifold` already makes for rigid hull contacts.

        TRIMESH / HEIGHTFIELD: triangle CANDIDATES from the shared midphase
        (`mesh_candidates`) -- a heightfield's candidate lookup is already
        O(1) grid arithmetic (see `collision.trimesh`'s docstring), so there
        is no separate cheaper 'sample the height' path worth having; this
        reuses the identical candidate/tri/tri_faces calls the rigid mesh
        path uses -- then closest-point-on-triangle over the candidates,
        nearest one wins. Degenerate (zero-area) triangles are skipped, the
        same rule `try_mesh_pair` uses. A TRIMESH blocks from both sides
        (17.46, #273): the particle goes back to the side of `prev`, its
        position before the substep (for a moving mesh: carried along with
        it), whichever way the triangle is wound. A heightfield is solid
        below. `prev` is not read for the other shapes.

        ELLIPSOID (17.52): GJK distance from the particle centre to the
        exact support mapping; EPA when the centre is inside."""
        var k = self.shape[i]
        if k == ShapeKind.compound:  # 17.44: nearest child, exact per child
            var pr = self.compound_probe(i, pose, p)
            if pr[0] >= r:
                return (False, p, Vec3(0, 1, 0, 0))
            return (True, pr[1] + pr[2] * r, pr[2])
        if k == ShapeKind.ellipsoid:
            var se = self.support_ellipsoid(i, pose)
            var pt = SupportCapsule(p, Vec3(0, 1, 0, 0), 0, 0)
            var d = support_distance(pt, 0, se, 0)
            if d.dist >= r:
                return (False, p, Vec3(0, 1, 0, 0))
            if d.dist > 0:
                var n_out = -d.normal
                return (True, d.pb + n_out * r, n_out)
            var w = epa3(pt, se)
            var n_in = -w.normal
            return (True, w.point_b + n_in * r, n_in)
        if k == ShapeKind.hull:
            ref hs = self.hulls[self.hull_id[i]]
            var nf = hs.nf()
            if nf == 0:
                return (False, p, Vec3(0, 1, 0, 0))
            ref ax = pose.axes
            var d = p - pose.position
            var lp = Vec3(dot(d, ax[0]), dot(d, ax[1]), dot(d, ax[2]), 0)
            var best = Real(-1e30)
            var best_f = -1
            for f in range(nf):
                var n = hs.face(f)
                var raw = dot(lp, n) - hs.face_offset(f)
                if raw > best:
                    best = raw
                    best_f = f
            if best_f < 0 or best > r:
                return (False, p, Vec3(0, 1, 0, 0))
            var n = hs.face(best_f)
            var lp2 = lp + n * (r - best)
            var wn = ax[0] * n[0] + ax[1] * n[1] + ax[2] * n[2]
            var target = (
                pose.position + ax[0] * lp2[0] + ax[1] * lp2[1] + ax[2] * lp2[2]
            )
            return (True, target, wn)
        if k == ShapeKind.sdf:
            ref g = self.sdfs[self.mesh_id[i]]
            var dd = g.distance(p)
            if dd >= r:
                return (False, p, Vec3(0, 1, 0, 0))
            var gn = g.gradient(p)
            var gl = sqrt(dot(gn, gn))
            var nn = gn / gl if gl > 1e-12 else Vec3(0, 1, 0, 0)
            return (True, p + nn * (r - dd), nn)
        if k == ShapeKind.trimesh or k == ShapeKind.heightfield:
            var wide = Vec3(r, r, r, 0)
            var box = AABB[3](p - wide, p + wide)
            var tris = List[Int]()
            self.mesh_candidates(i, box, tris)
            var best_d2 = r * r
            var best_pt = p
            var best_n = Vec3(0, 1, 0, 0)
            var hit = False
            for c in range(len(tris)):
                var t = tris[c]
                var tf = self.mesh_tri_faces(i, t)
                if len(tf) < 3:
                    continue  # degenerate triangle: no normal, no contact
                var tri = self.mesh_tri(i, t)
                if len(tri.points) < 3:
                    continue
                var cp = closest_point_on_triangle(
                    p, tri.points[0], tri.points[1], tri.points[2]
                )
                var dvec = p - cp
                var d2 = dot(dvec, dvec)
                if d2 < best_d2:
                    best_d2 = d2
                    best_pt = cp
                    best_n = Vec3(tf[0], tf[1], tf[2], 0)
                    hit = True
            if not hit:
                return (False, p, Vec3(0, 1, 0, 0))
            var dist = sqrt(best_d2)
            var n: Vec3
            if k == ShapeKind.trimesh:
                # through a triangle since `prev`? No, when the way was shorter than the distance left.
                var way = p - prev
                if dot(way, way) >= best_d2:
                    var x = self._mesh_crossing(i, prev, p)
                    if x[0]:
                        n = x[2]
                        # flat neighbours: the closest point as found; at an angle: the plane that was crossed
                        if abs(dot(n, best_n)) > 0.9999 and abs(dot(best_pt - x[1], n)) < 1e-4:
                            return (True, best_pt + n * r, n)
                        return (True, p + n * (r - dot(p - x[1], n)), n)
                if dist > 1e-9:
                    n = (p - best_pt) * (1 / dist)
                else:
                    n = best_n if dot(prev - best_pt, best_n) >= 0 else -best_n
                return (True, best_pt + n * r, n)
            if dist > 1e-9:
                n = (p - best_pt) * (1 / dist)
                # `p - cp` points the wrong way when the particle has already
                # sunk past the surface (cp is then roughly below p along the
                # triangle's own normal) -- fall back to the triangle's face
                # normal, the same disambiguation `try_mesh_pair` gets for
                # free from SAT over both shapes' faces.
                if dot(n, best_n) < 0:
                    n = best_n
            else:
                n = best_n
            var target = best_pt + n * r
            return (True, target, n)
        return (False, p, Vec3(0, 1, 0, 0))
