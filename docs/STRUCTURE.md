# Structure

Generated from `build/archindex.json` by `scripts/gen_structure.py`
(`pixi run structure`); do not edit by hand. The CI job and the `pre-push`
hook run `pixi run structure -- --check`.

Packages are in layer order (`scripts/arch_layers.toml`). For one name use
`pixi run arch -- def NAME`; for the import graph use `pixi run arch -- deps PKG`.
Underscore-prefixed names are package-private and are not listed. Methods are
counted, not listed. The line under each module heading is the first sentence
of its docstring.

## diag (layer 0) — 10 modules, 71 public declarations

### `diag/arena.mojo`
`FrameArena`: a bump allocator over one allocation, reset per frame (Phase 17.34).
- struct `FrameArena` — 5 methods
- struct `ScratchList` : Sized — 2 methods

### `diag/bytes.mojo`
Numbers as little-endian bytes, and the FNV-1a hash: the one place for both (ROADMAP 17.110).
- `def fnv1a(data: Span[UInt8], start: UInt64 = FNV_OFFSET) -> UInt64`
- `def fold(h: UInt64, v: UInt64) -> UInt64`
- `def peek[T: DType](data: Span[UInt8], pos: Int) -> Optional[Scalar[T]]`
- `def put[T: DType, //](mut out: List[UInt8], v: Scalar[T])`
- `def put_at[T: DType, //](mut out: List[UInt8], pos: Int, v: Scalar[T])`
- `def take[T: DType](data: Span[UInt8], mut pos: Int, truncated: StaticString) -> Scalar[T]`
- aliases: `FNV_OFFSET`

### `diag/counters.mojo`
Fixed-size counter bank indexed by comptime ids (Phase 17.10 support).
- struct `Counters` — 4 methods
- `def counter_name(id: Int) -> String`
- aliases: `ARENA_OVERFLOW`, `CCD_BUDGET_EXCEEDED`, `CG_NOT_CONVERGED`, `COLOR_OVERFLOW`, `CONTACT_DROPPED`, `CONTACT_MANIFOLDS`, `CONTACT_POINTS`, `CONTINUUM_ESCAPED`, `CONTINUUM_NAN`, `COUNT`, `COUPLING_REJECTED`, `DIM_REQUEST_REFUSED`, `DRAW_DROPPED`, `EVENT_DROPPED_UNREAD`, `FRAGMENT_EVICTED`, `GAMELOOP_DEBT_DROPPED`, `LOG_DROPPED`, `NAN_QUARANTINED`, `NARROWPHASE_PAIRS`, `OUTBOX_DROPPED`, `PARALLEL_FALLBACK_SERIAL`, `POOL_EXHAUSTED`, `POOL_GROWN`, `TIER_FALLBACK`, `TIMER_FIRES_DROPPED`, `TRACE_DROPPED`, `VEHICLE_FORCE_DROPPED`, `VELOCITY_CLAMPED`

### `diag/draw.mojo`
`DrawQueue[dtype]`: a fixed-capacity debug-draw command queue (Phase 17.9).
- struct `DrawCommand` — 0 methods
- struct `DrawQueue` — 9 methods
- struct `Kind` — 0 methods
- aliases: `ARROW`, `BOX`, `LINE`, `POINT`, `SPHERE`, `TEXT`

### `diag/invariant.mojo`
The engine's assertion convention (Phase 17.33) -- documentation plus one family of hot-path helpers, NOT a reimplementation of `debug_assert`.
- `def invariant_finite[dtype: DType, w: SIMDLength, //](x: SIMD[dtype, w], msg: String)`

### `diag/level.mojo`
Compile-time log level and trace switches (Phase 17.32 / 17.10 foundation).
- struct `Level` — 0 methods
- `def level_name(level: Int) -> String`
- aliases: `DEBUG`, `DEBUG_DRAW_ON`, `ERROR`, `INFO`, `LOG_LEVEL`, `OFF`, `TRACE`, `TRACE_ON`, `WARN`

### `diag/local_list.mojo`
`LocalList`: a list whose first N elements lie in the list itself (#308).
- struct `LocalList` : Sized — 6 methods

### `diag/log.mojo`
Leveled + categorized log ring, fixed capacity, drop counting (Phase 17.32).
- struct `LogRecord` : Writable — 1 methods
- struct `LogRing` — 4 methods
- `def log[cap: Int, //, level: Int](mut ring: LogRing[cap], tick: Int, category: String, message: String, a: Float64 = 0, b: Float64 = 0)`

### `diag/outbox.mojo`
Bounded outbox for operations data leaving the simulation (ROADMAP 17.73).
- struct `OutRecord` — 0 methods
- struct `Outbox` — 4 methods

### `diag/trace.mojo`
Scoped profiling spans + Chrome Trace / Perfetto JSON export (Phase 17.10).
- struct `CounterSample` — 0 methods
- struct `ScopedSpan` — 0 methods
- struct `SpanEvent` — 0 methods
- struct `SpanStat` — 0 methods
- struct `TraceBuffer` — 10 methods

## geometry (layer 1) — 49 modules, 315 public declarations

### `geometry/aabb.mojo`
Dimension-parametric axis-aligned bounding box.
- struct `AABB` — 9 methods
- aliases: `AABB2`, `AABB3`

### `geometry/abc_file.mojo`
Alembic (Ogawa) files: animated meshes, points and curves (ROADMAP 17.63).
- struct `AbcArchive` — 8 methods
- struct `AbcKind` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 2 methods
- struct `AbcObject` — 0 methods
- `def abc_read(d: List[UInt8]) -> List[AbcObject]`
- aliases: `curves`, `mesh`, `points`

### `geometry/blosc.mojo`
Blosc 1 chunk decoding for `.vdb` value streams (ROADMAP 17.63).
- `def blosc_decode(c: List[UInt8], n_out: Int) -> List[UInt8]`
- `def lz4_decode(src: List[UInt8], n_out: Int) -> List[UInt8]`

### `geometry/cga.mojo`
Conformal geometric algebra (CGA) geometry over Cl(4,1) — `CGA3`.
- struct `Circle3` — 1 methods
- struct `Plane3` — 0 methods
- `def apply_versor(v: CGA3, p: Vec3) -> Vec3`
- `def dilate_point(scale: Float32, p: Vec3) -> Vec3`
- `def dilate_point_with(d: CGA3, drev: CGA3, p: Vec3) -> Vec3`
- `def dilator(scale: Float32) -> CGA3`
- `def dilator_reverse(scale: Float32) -> CGA3`
- `def down(P: CGA3) -> Vec3`
- `def inner(a: CGA3, b: CGA3) -> Real`
- `def invert_point(center: Vec3, radius: Float32, p: Vec3) -> Vec3`
- `def invert_point_with(s: CGA3, p: Vec3) -> Vec3`
- `def n_inf() -> CGA3`
- `def n_o() -> CGA3`
- `def plane_dual(pl: Plane3) -> CGA3`
- `def point_circle_dist(c: Circle3, p: Vec3) -> Real`
- `def point_circle_dist_cga(c: Circle3, p: Vec3) -> Real`
- `def reflect_point(pl: Plane3, p: Vec3) -> Vec3`
- `def rotor(axis: Vec3, angle: Float32) -> CGA3`
- `def sphere_dist_sq(s1: CGA3, s2: CGA3, r1: Float32, r2: Float32) -> Real`
- `def sphere_dual(center: Vec3, radius: Float32) -> CGA3`
- `def spheres_intersect(s1: CGA3, s2: CGA3) -> Bool`
- `def translator(t: Vec3) -> CGA3`
- `def up(p: Vec3) -> CGA3`

### `geometry/checkpoint.mojo`
Checkpointed reverse-mode gradients (ROADMAP 17.84).
- trait `RevSystem` — 0 methods
- struct `RevGrad` — 0 methods
- `def grad_checkpointed[S: RevSystem](sys: S, x0: List[Float32], params: List[Float32], steps: Int, every: Int) -> RevGrad`
- `def grad_full[S: RevSystem](sys: S, x0: List[Float32], params: List[Float32], steps: Int) -> RevGrad`

### `geometry/convex_decomp.mojo`
Convex decomposition of a (possibly concave) closed triangle mesh (ROADMAP 17.5, "V-HACD class").
- trait `ConvexDecomposer` — 0 methods
- struct `ClusterDecomposer` : ConvexDecomposer — 1 methods
- struct `ConvexParts` — 5 methods
- struct `SplitDecomposer` : ConvexDecomposer — 1 methods
- struct `VoxelGrid` — 5 methods
- `def decompose_with[D: ConvexDecomposer](d: D, grid: VoxelGrid) -> ConvexParts`
- `def mesh_volume(verts: List[Float64], indices: List[Int]) -> Float64`
- `def voxelize(verts: List[Float64], indices: List[Int], res: Int) -> VoxelGrid`

### `geometry/dcga.mojo`
DCGA spike: quartic surfaces (the torus) as a LINEAR incidence test.
- struct `DcgaEntity` — 1 methods
- `def dcga_incidence(pt: Array[Float32, Int(15)], e: DcgaEntity) -> Real`
- `def dcga_plane(normal: Vec3, d: Float32) -> DcgaEntity`
- `def dcga_point(p: Vec3) -> Array[Float32, Int(15)]`
- `def dcga_sphere(center: Vec3, radius: Float32) -> DcgaEntity`
- `def dcga_torus(major: Float32, minor: Float32) -> DcgaEntity`
- `def torus_analytic(major: Float32, minor: Float32, p: Vec3) -> Real`
- aliases: `DCGA_DIM`

### `geometry/distance_field.mojo`
One interface for 3D signed distance fields (ROADMAP 17.52).
- trait `DistanceField3` — 0 methods
- struct `TraceHit` — 0 methods
- `def sphere_trace[F: DistanceField3](f: F, o: Vec3, d: Vec3, max_t: Float32, skin: Float32, scale: Float32 = 0.90000000000000002, max_steps: Int = Int(256)) -> TraceHit`

### `geometry/dualquat.mojo`
Dual quaternions — the classical 8-float rigid-transform representation.
- struct `DualQuat` — 7 methods

### `geometry/epa.mojo`
EPA (Expanding Polytope Algorithm) penetration for 2D convex shapes.
- struct `EpaResult` — 1 methods
- struct `Witness` — 1 methods
- `def epa3[A: Support3, B: Support3](a: A, b: B) -> Witness[Int(3)]`
- `def epa_witness3(a: ConvexPoly[Int(3)], b: ConvexPoly[Int(3)]) -> Witness[Int(3)]`
- `def gjk_collide[dim: Int](a: ConvexPoly[dim], b: ConvexPoly[dim]) -> EpaResult[dim]`

### `geometry/field.mojo`
Coefficient fields for the generic multivector (`geometry.gmv`).
- trait `Field` — 0 methods
- trait `SolverField` — 0 methods
- struct `BatchReal` : Field, SolverField — 11 methods
- struct `BatchTape` — 4 methods
- struct `BatchTapeNode` — 0 methods
- struct `BlockList` : Sized — 2 methods
- struct `DualBatch` : Field, SolverField — 12 methods
- struct `DualReal` : Field, SolverField — 12 methods
- struct `DualTape` — 4 methods
- struct `DualTapeNode` — 0 methods
- struct `RealF` : Field, SolverField — 11 methods
- struct `RevBatch` : Field, SolverField — 11 methods
- struct `RevDual` : Field, SolverField — 11 methods
- struct `RevReal` : Field, SolverField — 12 methods
- struct `Tape` — 5 methods
- struct `TapeNode` — 0 methods
- `def dcos(x: DualReal) -> DualReal`
- `def dsin(x: DualReal) -> DualReal`
- `def hvp_seed(mut t: DualTape, x: Float32, direction: Float32) -> RevDual`
- `def rev_batch_seed[W: Int](mut t: BatchTape[W], v: SIMD[.float32, W]) -> RevBatch[W]`
- `def rev_seed(mut t: Tape, v: Float32) -> RevReal`
- aliases: `BLOCK`, `BatchTapePtr`, `Block`, `DualTapePtr`, `LANES`, `TapePtr`, `V`

### `geometry/field3.mojo`
3-vectors and quaternions over any `SolverField` scalar.
- struct `QF` — 10 methods
- struct `V3` — 10 methods
- `def clamp01[F: SolverField](x: F) -> F`
- `def clamp_sym[F: SolverField](x: F, cap: F) -> F`
- `def clamp_sym_k[F: SolverField](x: F, cap: F, k: Float32) -> F`
- `def length[F: SolverField](v: V3[F]) -> F`
- `def relu[F: SolverField](x: F) -> F`
- `def relu_k[F: SolverField](x: F, k: Float32) -> F`
- `def tangent_basis_f[F: SolverField](n: V3[F]) -> Tuple[V3[F], V3[F]]`

### `geometry/fracture_cut.mojo`
Pre-fracture patterns and runtime cuts on convex solids (ROADMAP 17.5).
- struct `FragmentSet` — 2 methods
- `def cut_by_planes(src: Polytope, planes: List[Float64], min_volume: Float64) -> List[Polytope]`
- `def scatter_seeds(bounds: List[Float64], n: Int, rng_seed: Int, focus_x: Float64, focus_y: Float64, focus_z: Float64, focus: Float64) -> List[Float64]`
- `def voronoi_cell(src: Polytope, seeds: List[Float64], i: Int, min_volume: Float64) -> Polytope`
- `def voronoi_fracture(src: Polytope, seeds: List[Float64], part: Int, min_volume: Float64, mut out: FragmentSet)`
- `def voronoi_fracture_parts(parts: List[Polytope], seeds: List[Float64], min_volume: Float64) -> FragmentSet`

### `geometry/galie.mojo`
Lie-group layer on PGA motors: exp / log / geodesic (screw interpolation).
- struct `Screw2` — 2 methods
- struct `Screw3` — 2 methods
- `def exp_screw2(b: Screw2) -> Motor2`
- `def exp_screw3(b: Screw3) -> Motor3`
- `def geodesic2(a: Motor2, b: Motor2, t: Float32) -> Motor2`
- `def geodesic3(a: Motor3, b: Motor3, t: Float32) -> Motor3`
- `def log_motor2(m: Motor2) -> Screw2`
- `def log_motor3(m: Motor3) -> Screw3`

### `geometry/gjk.mojo`
GJK boolean intersection for convex shapes in 2D and 3D.
- trait `Support3` — 0 methods
- struct `ConvexPoly` : Support3 — 4 methods
- struct `GjkHit` — 0 methods
- struct `Simplex` — 4 methods
- `def gjk_intersect[dim: Int](a: ConvexPoly[dim], b: ConvexPoly[dim]) -> Bool`
- `def gjk_query[dim: Int](a: ConvexPoly[dim], b: ConvexPoly[dim]) -> GjkHit[dim]`

### `geometry/gjk_distance.mojo`
Separation distance and closest points of two convex shapes (ROADMAP 17.53).
- struct `ConvexDistance` — 0 methods
- `def convex_distance[oa: ImmOrigin, ob: ImmOrigin](a: Span[SIMD[.float32, 4], oa], ra: Float32, b: Span[SIMD[.float32, 4], ob], rb: Float32) -> ConvexDistance`
- `def support_distance[A: Support3, B: Support3](a: A, ra: Float32, b: B, rb: Float32) -> ConvexDistance`

### `geometry/gmv.mojo`
GMV: the signature-generic multivector, generic over the coefficient field.
- struct `GMV` — 4 methods
- aliases: `BLADES`, `DIM`

### `geometry/inflate.mojo`
DEFLATE (RFC 1951) and zlib (RFC 1950) decoding (ROADMAP 17.63).
- `def inflate(d: List[UInt8], max_out: Int = Int(1073741824)) -> List[UInt8]`
- `def zlib_inflate(d: List[UInt8], max_out: Int = Int(1073741824)) -> List[UInt8]`

### `geometry/isosurface.mojo`
Isosurfaces of sampled scalar fields, and particle fields (ROADMAP 17.60: particles -> surface, an output for the host to render).
- struct `ScalarGrid` — 2 methods
- struct `TriMesh` — 5 methods
- `def marching_tetrahedra(g: ScalarGrid, iso: Float32) -> TriMesh`
- `def sample_sdf(sdf: Sdf3, origin: Vec3, spacing: Float32, nx: Int, ny: Int, nz: Int) -> ScalarGrid`
- `def splat_particles(points: List[SIMD[.float32, 4]], radius: Float32, origin: Vec3, spacing: Float32, nx: Int, ny: Int, nz: Int) -> ScalarGrid`
- `def splat_particles_anisotropic(points: List[SIMD[.float32, 4]], radius: Float32, origin: Vec3, spacing: Float32, nx: Int, ny: Int, nz: Int, neighbor_radius: Float32, min_neighbors: Int = Int(25), k_r: Float32 = Float32("4"), smooth: Float32 = 0.90000000000000002) -> ScalarGrid`

### `geometry/mat.mojo`
Dimension-generic dense linear algebra: square matrices + affine helpers.
- struct `Mat` — 6 methods
- `def affine_inverse3(mt: Mat3) -> Mat3`
- `def affine_inverse4(mt: Mat4) -> Mat4`
- `def compose_trs3(t: Vec2, angle: Float32, s: Vec2) -> Mat3`
- `def transform_dir3(mt: Mat3, v: Vec2) -> Vec2`
- `def transform_dir4(mt: Mat4, v: Vec3) -> Vec3`
- `def transform_point3(mt: Mat3, p: Vec2) -> Vec2`
- `def transform_point4(mt: Mat4, p: Vec3) -> Vec3`
- `def transform_point4_simd(mt: Mat4, p: Vec3) -> Vec3`
- aliases: `Mat2`, `Mat3`, `Mat4`, `SIZE`

### `geometry/mat3.mojo`
Linear 3x3 matrix: the plain-algebra counterpart to `mat.mojo`'s affine `Mat3`.
- struct `Mat3x3` — 12 methods
- `def sym_eigen3(a: Mat3x3) -> Tuple[SIMD[.float32, 4], Mat3x3]`

### `geometry/mesh_bake.mojo`
Collision-mesh baking: weld, repair, simplify, active edges (ROADMAP 17.45).
- struct `BakeReport` — 0 methods
- struct `BakedMesh` — 1 methods
- struct `RepairResult` — 0 methods
- `def active_edges(verts: List[Float32], idx: List[Int], angle: Float32) -> List[UInt8]`
- `def bake_collision_mesh(verts: List[Float32], idx: List[Int], weld_tol: Float32, target_tris: Int = Int(-1), max_error: Float32 = Float32("0"), active_angle: Float32 = 0.087266462599999997) -> BakedMesh`
- `def cos_approx(x: Float32) -> Real`
- `def repair(verts: List[Float32], mut idx: List[Int]) -> RepairResult`
- `def simplify(mut verts: List[Float32], mut idx: List[Int], target_tris: Int, max_error: Float32) -> Tuple[Int, Float64]`
- `def weld(verts: List[Float32], idx: List[Int], tol: Float32) -> Tuple[List[Float32], List[Int], Int]`

### `geometry/morph.mojo`
Morph targets (blend shapes) as sparse deltas (ROADMAP 17.65).
- struct `InbetweenMorph` — 3 methods
- struct `MorphSet` — 6 methods

### `geometry/motor.mojo`
PGA motors: rigid transforms as even-subalgebra elements of Cl(2,0,1)/Cl(3,0,1).
- struct `Motor2` — 10 methods
- struct `Motor3` — 12 methods

### `geometry/multivector.mojo`
Signature-generic Clifford (geometric) algebra: `Multivector[p, q, r]`.
- struct `Multivector` : Defaultable — 12 methods
- `def gp_sign(a: Int, b: Int, p: Int, q: Int, dim: Int) -> Int`
- `def reverse_sign(a: Int) -> Int`
- `def swap_sign(a: Int, b: Int) -> Int`
- aliases: `BLADES`, `CGA3`, `DIM`, `PGA2`, `PGA3`, `PSS`

### `geometry/obb.mojo`
Oriented bounding boxes (2D) with a fast OBB-OBB separating-axis test.
- struct `OBB` — 4 methods
- `def obb_collide(a: OBB, b: OBB) -> SATResult`
- `def obb_overlaps(a: OBB, b: OBB) -> Bool`

### `geometry/pip.mojo`
Point-in-polygon tests for 2D polygons.
- `def point_in_polygon(p: Vec2, poly: Polygon) -> Bool`
- `def winding_number(p: Vec2, poly: Polygon) -> Int`

### `geometry/polytope.mojo`
Convex polytopes as closed triangle meshes: the geometry under destruction (ROADMAP 17.5).
- struct `Polytope` — 18 methods
- struct `SplitResult` — 3 methods
- `def convex_hull(pts: List[Float64]) -> Polytope`
- `def hull_triangles(pts: List[Float64]) -> List[Int]`
- `def polytope_split(p: Polytope, nx: Float64, ny: Float64, nz: Float64, d: Float64, cap_tag: Int, eps: Float64) -> SplitResult`

### `geometry/pose_space.mojo`
Pose-space deformation: RBF-driven corrective shapes (ROADMAP 17.65; Lewis, Cordner & Fong 2000).
- struct `PoseSpaceRbf` — 4 methods
- `def joint_angle(parent: Motor3, child: Motor3) -> Real`
- `def rotation_angle(m: Motor3) -> Real`
- `def twist_angle(m: Motor3, axis: Vec3) -> Real`

### `geometry/predicates.mojo`
Exact geometric predicates: robust sign tests for degenerate configurations.
- struct `Expansion` — 2 methods
- `def incircle(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> Int`
- `def insphere(a: Vec3, b: Vec3, c: Vec3, d: Vec3, e: Vec3) -> Int`
- `def orient2d(a: Vec2, b: Vec2, c: Vec2) -> Int`
- `def orient2d_naive(a: Vec2, b: Vec2, c: Vec2) -> Int`
- `def orient3d(a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> Int`
- `def orient3d_naive(a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> Int`

### `geometry/quat.mojo`
Quaternion rotations + 3D TRS composition.
- struct `Quat` — 9 methods
- `def compose_trs4(t: Vec3, q: Quat, s: Vec3) -> Mat4`
- `def quat_from_mat3(m: Mat3) -> Quat`
- `def slerp(a: Quat, b: Quat, t: Float32) -> Quat`

### `geometry/quickhull.mojo`
Quickhull convex hull in 2D.
- `def convex_hull_2d(points: List[SIMD[.float32, 2]], exact: Bool = True) -> Polygon`

### `geometry/ray.mojo`
Ray primitive + ray/AABB slab test — the basis of scene raycasts.
- struct `Ray` — 0 methods
- struct `RayHit` — 1 methods
- `def ray_aabb[dim: Int](ray: Ray[dim], box: AABB[dim]) -> RayHit[dim]`

### `geometry/ray_capsule.mojo`
Ray against sphere and capsule: the entry distance, or nothing on a miss.
- `def closest_on_segment(a: Vec3, b: Vec3, p: Vec3) -> Vec3`
- `def ray_capsule(o: Vec3, d: Vec3, a: Vec3, b: Vec3, r: Float32) -> Optional[Float32]`
- `def ray_sphere(o: Vec3, d: Vec3, c: Vec3, r: Float32) -> Optional[Float32]`

### `geometry/sat.mojo`
Separating Axis Theorem narrowphase for 2D convex polygons.
- struct `SATResult` — 1 methods
- `def sat_collide(a: Polygon, b: Polygon) -> SATResult`
- `def sat_intersect(a: Polygon, b: Polygon) -> Bool`

### `geometry/sdf.mojo`
Signed distance fields for 2D collision queries.
- struct `SdfShape` — 5 methods
- `def sdf_box(p: Vec2, c: Vec2, half: Vec2) -> Real`
- `def sdf_circle(p: Vec2, c: Vec2, r: Float32) -> Real`
- `def sdf_collide(a: SdfShape, b: SdfShape) -> SATResult`
- `def sdf_intersect(a: Float32, b: Float32) -> Real`
- `def sdf_obb(p: Vec2, c: Vec2, half: Vec2, angle: Float32) -> Real`
- `def sdf_subtract(a: Float32, b: Float32) -> Real`
- `def sdf_union(a: Float32, b: Float32) -> Real`

### `geometry/sdf3.mojo`
3D signed distance fields, and contact between them.
- struct `Csg` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `Sdf3` : DistanceField3 — 7 methods
- struct `SdfContact` — 0 methods
- struct `SdfKind` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- `def sdf_contact(a: Sdf3, b: Sdf3, seed: Vec3, iters: Int = Int(32)) -> SdfContact`
- aliases: `box`, `capsule`, `intersect`, `merge`, `none`, `plane`, `sphere`, `subtract`

### `geometry/sdf_grid.mojo`
Signed distance grid baked from a triangle mesh (ROADMAP 17.45).
- struct `SdfGrid` : DistanceField3 — 5 methods
- `def bake_sdf_grid(verts: List[Float32], idx: List[Int], res: Int, pad: Float32) -> SdfGrid`
- `def bake_sdf_grid_bvh(verts: List[Float32], idx: List[Int], res: Int, pad: Float32) -> SdfGrid`
- `def closest_on_triangle(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Vec3`
- `def winding_number(verts: List[Float32], idx: List[Int], p: Vec3) -> Float64`

### `geometry/shape.mojo`
Primitive shapes and the `Intersectable` cross-shape contract.
- trait `Intersectable` — 0 methods
- struct `Circle` : Intersectable — 1 methods
- struct `Polygon` : Sized — 2 methods
- struct `Sphere` : Intersectable — 1 methods

### `geometry/skinning.mojo`
Motor skinning: dual-quaternion-style vertex blending on PGA motors.
- `def bind_palette(world: List[Motor3], inverse_bind: List[Motor3]) -> List[Motor3]`
- `def blend2(a: Motor3, b: Motor3, wa: Float32, wb: Float32) -> Motor3`
- `def blend_k(bones: List[Motor3], idx: List[Int], w: List[Float32], base: Int, k: Int) -> Motor3`
- `def blend_k_iter(bones: List[Motor3], idx: List[Int], w: List[Float32], base: Int, k: Int, iters: Int) -> Motor3`
- `def inverse_bind(bind_pose: List[Motor3]) -> List[Motor3]`
- `def skin_dib_k(bones: List[Motor3], rest: List[SIMD[.float32, 4]], idx: List[Int], w: List[Float32], k: Int, iters: Int, mut out: List[SIMD[.float32, 4]])`
- `def skin_lbs(mats: List[Mat[Int(4)]], rest: List[SIMD[.float32, 4]], idx_a: List[Int], idx_b: List[Int], w_a: List[Float32], mut out: List[SIMD[.float32, 4]])`
- `def skin_lbs_k(mats: List[Mat[Int(4)]], rest: List[SIMD[.float32, 4]], idx: List[Int], w: List[Float32], k: Int, mut out: List[SIMD[.float32, 4]])`
- `def skin_motor(bones: List[Motor3], rest: List[SIMD[.float32, 4]], idx_a: List[Int], idx_b: List[Int], w_a: List[Float32], mut out: List[SIMD[.float32, 4]])`
- `def skin_motor_k(bones: List[Motor3], rest: List[SIMD[.float32, 4]], idx: List[Int], w: List[Float32], k: Int, mut out: List[SIMD[.float32, 4]])`
- `def skin_motor_k_scaled(bones: List[Motor3], scale: List[SIMD[.float32, 4]], centre: List[SIMD[.float32, 4]], rest: List[SIMD[.float32, 4]], idx: List[Int], w: List[Float32], k: Int, mut out: List[SIMD[.float32, 4]])`

### `geometry/sparse_sdf.mojo`
Sparse signed distance grid: only the narrow band around the surface is stored (ROADMAP 17.52 follow-up).
- struct `SparseSdfGrid` : DistanceField3 — 9 methods
- aliases: `BRICK`

### `geometry/sparse_volume.mojo`
Sparse volumes, VDB-style, and their byte format (ROADMAP 17.63).
- struct `SparseVolume` — 5 methods
- `def decode_volume(d: List[UInt8]) -> SparseVolume`
- `def from_dense(values: List[Float32], nx: Int, ny: Int, nz: Int, background: Float32) -> SparseVolume`
- `def to_dense(vol: SparseVolume, nx: Int, ny: Int, nz: Int) -> List[Float32]`
- aliases: `LEAF`

### `geometry/spin.mojo`
A rigid body that turns freely: its orientation and momentum after a step, by exact turns.
- `def free_turn(q: Quat, momentum: Vec3, inertia: Vec3, h: Float32) -> Tuple[Quat, SIMD[.float32, 4]]`
- `def over(l: Vec3, inertia: Vec3) -> Vec3`
- `def turn_by(f: Vec3) -> Quat`
- `def turns_fast(l: Vec3, inertia: Vec3, h: Float32) -> Bool`
- aliases: `FAST`, `FINEST`, `MOST_PARTS`

### `geometry/spline.mojo`
Parametric curves: piecewise cubic Bezier and Catmull-Rom (uniform / centripetal / chordal, selected by a comptime `alpha`), dimension-generic like `geometry.vec` (`SIMD[WorldType, PadW[dim]]`).
- struct `ArcLengthTable` — 2 methods
- struct `BezierPath` — 5 methods
- struct `CatmullRom` — 6 methods
- struct `CubicBezier` — 3 methods
- `def build_arc_length_table[dim: Int](path: BezierPath[dim], n_samples: Int) -> ArcLengthTable`
- `def build_rmf_frames(path: BezierPath[Int(3)], table: ArcLengthTable) -> List[Motor3]`
- `def closest_point[dim: Int](path: BezierPath[dim], query: SIMD[.float32, Int(4) if (dim == Int(3)) else dim], n_coarse: Int = Int(16), newton_iters: Int = Int(8)) -> Real`
- `def frame_at_distance(frames: List[Motor3], table: ArcLengthTable, s: Float32) -> Motor3`
- aliases: `W`

### `geometry/support.mojo`
Analytic convex shapes by support mapping (ROADMAP 17.52).
- struct `SupportBox` : Support3 — 2 methods
- struct `SupportCapsule` : Support3 — 2 methods
- struct `SupportCylinder` : Support3 — 2 methods
- struct `SupportEllipsoid` : Support3 — 3 methods

### `geometry/tetmesh.mojo`
Tetrahedral meshes from closed surfaces (ROADMAP 17.58).
- struct `Embedding` — 0 methods
- struct `TetMesh` — 3 methods
- `def embed(m: TetMesh, p: Vec3) -> Embedding`
- `def place(m: TetMesh, nodes: List[SIMD[.float32, 4]], e: Embedding) -> Vec3`
- `def tetrahedralize(verts: List[Float64], indices: List[Int], res: Int) -> TetMesh`

### `geometry/trig.mojo`
Trigonometry that gives the same bits on every target (ROADMAP 17.89 / #75).
- `def cos[dtype: DType, width: SIMDLength, //](x: SIMD[dtype, width]) -> SIMD[dtype, width] where dtype.is_floating_point()`
- `def cosf(x: Float32) -> Float32`
- `def sin[dtype: DType, width: SIMDLength, //](x: SIMD[dtype, width]) -> SIMD[dtype, width] where dtype.is_floating_point()`
- `def sincos[dtype: DType, width: SIMDLength, //](x: SIMD[dtype, width]) -> Tuple[SIMD[dtype, width], SIMD[dtype, width]] where dtype.is_floating_point()`
- `def sinf(x: Float32) -> Float32`

### `geometry/vdb_file.mojo`
OpenVDB `.vdb` files from a `SparseVolume` (ROADMAP 17.63).
- struct `VdbGrid` — 0 methods
- `def vdb_bytes(vol: SparseVolume, name: String, voxel_size: Float64, active_mask: Bool = True) -> List[UInt8]`
- `def vdb_grid(d: List[UInt8], keep_inactive: Bool = False) -> VdbGrid`

### `geometry/vec.mojo`
Dimension-generic vector math built on SIMD.
- `def cross(a: Vec3, b: Vec3) -> Vec3`
- `def cross[dim: Int](a: SIMD[.float32, Int(4) if (dim == Int(3)) else dim], b: SIMD[.float32, Int(4) if (dim == Int(3)) else dim]) -> SIMD[.float32, Int(4) if (dim == Int(3)) else dim]`
- `def distance_sq[w: SIMDLength, //](a: SIMD[.float32, w], b: SIMD[.float32, w]) -> Real`
- `def dot[w: SIMDLength, //](a: SIMD[.float32, w], b: SIMD[.float32, w]) -> Real`
- `def lane_max[w: SIMDLength, //](a: SIMD[.float32, w], b: SIMD[.float32, w]) -> SIMD[.float32, w]`
- `def lane_min[w: SIMDLength, //](a: SIMD[.float32, w], b: SIMD[.float32, w]) -> SIMD[.float32, w]`
- `def length[w: SIMDLength, //](a: SIMD[.float32, w]) -> Real`
- `def length_sq[w: SIMDLength, //](a: SIMD[.float32, w]) -> Real`
- `def normalize[w: SIMDLength, //](a: SIMD[.float32, w]) -> SIMD[.float32, w]`
- `def normalize_or[w: SIMDLength, //](a: SIMD[.float32, w], fallback: SIMD[.float32, w]) -> SIMD[.float32, w]`
- `def splat[d: Int](v: Float32) -> SIMD[.float32, Int(4) if (d == Int(3)) else d]`
- `def tangent_basis(n: Vec3) -> Tuple[SIMD[.float32, 4], SIMD[.float32, 4]]`
- `def vlanes(d: Int) -> Int`
- aliases: `PadW`, `Real`, `Vec2`, `Vec3`, `WorldType`

## ecs (layer 2) — 25 modules, 95 public declarations

### `ecs/archetype.mojo`
Archetype (table) ECS backend — the "ECS storage in pictures" model.
- struct `ArchView2` — 7 methods
- struct `Archetype` — 0 methods
- struct `ArchetypeBackend` : Defaultable, StorageBackend — 19 methods
- aliases: `MAX_ARCH`, `N`

### `ecs/bitset_backend.mojo`
Bitset ECS backend (EntityX / Specs style).
- struct `BitsetBackend` : Defaultable, StorageBackend — 16 methods
- aliases: `N`

### `ecs/chunked_backend.mojo`
Chunked (paged) column storage — the Unity DOTS / Unreal MassEntity shape.
- struct `ChunkedBackend` : Defaultable, StorageBackend — 19 methods
- aliases: `CHUNK_BYTES`, `CHUNK_ROWS`, `N`

### `ecs/commands.mojo`
Command buffer: deferred structural changes (the DOTS/Bevy sync-point idea).
- struct `CommandBuffer` — 4 methods
- struct `SetBuffer` — 6 methods
- aliases: `N`

### `ecs/component.mojo`
The component contract.
- trait `ComponentType` — 0 methods
- trait `SimdComponent` — 0 methods

### `ecs/entity.mojo`
Entity handle: a small value identifying an entity.
- struct `Entity` : Equatable, Writable — 1 methods

### `ecs/entity_undo.mojo`
Undo and redo of entity edits (ROADMAP 17.43, #83): spawning and deleting entities, changing and removing components.
- struct `DelStep` — 2 methods
- struct `EntityUndo` — 15 methods
- struct `UndoStep` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- aliases: `N`, `NO_LIMIT`, `changed`, `deleted`, `fields`, `spawned`

### `ecs/field_diff.mojo`
Byte differences of single fields (ROADMAP 17.43): what an undo step keeps of an edited row.
- struct `DiffSpan` — 0 methods
- struct `FieldDiffs` : Defaultable — 4 methods
- struct `RowFields` — 0 methods

### `ecs/heap.mojo`
Values on the heap behind type-erased pointers: the one place in `ecs/` that allocates and frees by hand (issue #370).
- struct `Heap` — 0 methods
- struct `HeapSlots` : Sized — 2 methods
- aliases: `HeapPtr`, `Slot`

### `ecs/hierarchy.mojo`
Derived parents-first ordering for transform propagation.
- struct `Hierarchy` — 2 methods
- `def reparent[B: StorageBackend](mut w: World[B], child: Entity, parent: Entity)`

### `ecs/host_components.mojo`
Host-defined components (ROADMAP 17.78).
- struct `HostComponents` — 13 methods
- `def query_host[B: StorageBackend, A: ComponentType](world: World[B], hc: HostComponents, host_ids: List[Int]) -> List[Entity]`

### `ecs/motor_transform.mojo`
Motor-based transform: the third propagation strategy on the transform seam.
- struct `MotorTransform` : ComponentType — 3 methods
- `def propagate_motor[B: StorageBackend](mut w: World[B], h: Hierarchy)`
- aliases: `ID`

### `ecs/naive_backend.mojo`
Naive array-of-structs ECS backend — the brute-force baseline.
- struct `NaiveBackend` : Defaultable, StorageBackend — 16 methods
- aliases: `N`

### `ecs/pool.mojo`
Entity pools (ROADMAP 17.37): reuse pre-built entities instead of paying full spawn/despawn + archetype migration on every churn cycle.
- struct `Disabled` : ComponentType — 0 methods
- struct `Pool` — 11 methods
- struct `PooledEntity` : Writable — 1 methods
- aliases: `ID`

### `ecs/reactive_backend.mojo`
Reactive ECS backend (Entitas-style groups).
- struct `ComponentEvent` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 1 methods
- struct `ObsEvent` — 0 methods
- struct `ReactiveBackend` : Defaultable, StorageBackend — 19 methods
- aliases: `N`, `added`, `removed`, `written`

### `ecs/relations.mojo`
Entity relationships as first-class data (the flecs-v4-style pair store).
- struct `EdgeAt` — 0 methods
- struct `ListEntry` — 1 methods
- struct `ListWas` — 0 methods
- struct `RelPair` — 0 methods
- struct `RelationStore` — 21 methods
- struct `Relinked` — 0 methods
- struct `Watch` — 0 methods
- aliases: `CHILD_OF`, `MEMBER_OF`

### `ecs/retired.mojo`
Generations of despawned entity ids, shared by the six storage backends (ROADMAP 17.43).
- struct `Retired` : Defaultable — 3 methods

### `ecs/schema.mojo`
Reflection and a type registry (ROADMAP 17.11).
- struct `FieldInfo` — 0 methods
- struct `ReadReport` — 0 methods
- struct `TypeRegistry` — 4 methods
- struct `TypeSchema` — 1 methods
- `def address_of[T: AnyType](ref v: T) -> Int`
- `def read_text(data: List[UInt8], mut pos: Int, n: Int, who: String) -> String`
- `def read_value[T: AnyType](mut v: T, schema: TypeSchema, data: List[UInt8], mut pos: Int) -> ReadReport`
- `def read_values[T: Copyable](mut out: List[T], template: T, schema: TypeSchema, data: List[UInt8], mut pos: Int) -> ReadReport`
- `def schema_of[T: AnyType](version: Int = Int(1)) -> TypeSchema`
- `def write_value[T: AnyType](v: T, schema: TypeSchema, mut out: List[UInt8])`
- `def write_values[T: Copyable](vals: List[T], schema: TypeSchema, mut out: List[UInt8])`

### `ecs/sparse_backend.mojo`
Sparse-set ECS backend (EnTT-style).
- struct `SparseSetBackend` : Defaultable, StorageBackend — 18 methods
- aliases: `N`

### `ecs/sparse_set.mojo`
A sparse set: O(1) add / contains / remove with dense, cache-friendly storage.
- struct `SparseSet` : Boolable, Defaultable, Iterable, Sized — 9 methods
- aliases: `IteratorType`

### `ecs/storage.mojo`
The swappable storage interface.
- trait `StorageBackend` — 0 methods
- struct `Filter` — 3 methods
- struct `Record` — 0 methods
- struct `SlotMask` — 1 methods
- `def check_pack[*CTs: ComponentType]()`
- `def resolve_filter[*CTs: ComponentType](f: Filter) -> SlotMask`

### `ecs/system.mojo`
Reusable fast-path systems over the archetype backend's SoA columns.
- `def integrate2_simd[A: SimdComponent, B: SimdComponent, *CTs: ComponentType](mut backend: ArchetypeBackend[*CTs], dt: Scalar[A.Dtype])`
- `def integrate_simd[A: SimdComponent, B: SimdComponent, *CTs: ComponentType](mut backend: ArchetypeBackend[*CTs], dt: Scalar[A.Dtype])`
- aliases: `F`

### `ecs/transform.mojo`
Transform components, built on the linear-algebra module.
- struct `Transform` : ComponentType — 5 methods
- struct `Transform2` : ComponentType — 3 methods
- aliases: `ID`

### `ecs/transform_systems.mojo`
Two interchangeable world-matrix propagation strategies — the swap seam.
- `def propagate_dirty[B: StorageBackend](mut w: World[B], h: Hierarchy)`
- `def propagate_full[B: StorageBackend](mut w: World[B], h: Hierarchy)`

### `ecs/world.mojo`
The world: entities + components over a swappable storage backend.
- struct `World` — 34 methods

## fluid (layer 2) — 5 modules, 32 public declarations

### `fluid/d3q19.mojo`
D3Q19 lattice Boltzmann: the velocity set, equilibrium, and the constants.
- `def cx(i: Int) -> Int`
- `def cy(i: Int) -> Int`
- `def cz(i: Int) -> Int`
- `def equilibrium(i: Int, rho: Float32, ux: Float32, uy: Float32, uz: Float32) -> Real`
- `def opposite(i: Int) -> Int`
- `def tau_from_viscosity(nu: Float32) -> Real`
- `def viscosity_from_tau(tau: Float32) -> Real`
- `def weight(i: Int) -> Real`
- aliases: `CS2`, `INV_2CS4`, `INV_CS2`, `Q`

### `fluid/lbm.mojo`
The LBM solver: collide, stream, and the boundaries that make it a tunnel.
- struct `Boundary` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `Cell` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 2 methods
- struct `Lbm` — 29 methods
- aliases: `LANES`, `fluid`, `inlet`, `outlet`, `periodic`, `solid`, `tunnel`

### `fluid/lbm_cumulant.mojo`
Cumulant collision on the D3Q27 lattice, periodic (ROADMAP 17.60; Geier, Schonherr, Pasquali & Krafczyk 2015, with every cumulant above second order relaxed at rate 1).
- struct `Lbm27` — 15 methods
- aliases: `Q27`

### `fluid/lbm_gpu.mojo`
The D3Q19 LBM on a GPU (ROADMAP 17.42 a).
- struct `LbmGpu` — 2 methods
- `def collide_kernel[LF: TensorLayout, LC: TensorLayout](f: TileTensor[.float32, LF, MutAnyOrigin], flag: TileTensor[.float32, LC, MutAnyOrigin], n: Int32, inv_tau: Float32, tau: Float32, force_x: Float32)`
- `def stream_kernel[LF: TensorLayout, LC: TensorLayout](f: TileTensor[.float32, LF, MutAnyOrigin], g: TileTensor[.float32, LF, MutAnyOrigin], flag: TileTensor[.float32, LC, MutAnyOrigin], nx: Int32, ny: Int32, nz: Int32, tunnel: Int32)`
- `def tunnel_kernel[LF: TensorLayout, LC: TensorLayout](f: TileTensor[.float32, LF, MutAnyOrigin], flag: TileTensor[.float32, LC, MutAnyOrigin], nx: Int32, ny: Int32, nz: Int32, inlet_u: Float32)`
- aliases: `dtype`

### `fluid/lbm_mrt.mojo`
Multiple-relaxation-time collision for the D3Q19 lattice (ROADMAP 17.60; d'Humieres et al.
- struct `Mrt` — 1 methods
- `def mrt_collide(mut l: Lbm, m: Mrt)`
- `def mrt_step(mut l: Lbm, m: Mrt)`

## numerics (layer 2) — 14 modules, 59 public declarations

### `numerics/bicgstab.mojo`
BiCGStab for non-symmetric systems (ROADMAP 17.84).
- `def bicgstab[Op: LinearOperator](a: Op, b: List[Float32], mut x: List[Float32], tol: Float32 = 9.9999999999999995E-7, max_iters: Int = Int(0), precondition: Bool = False) -> CgResult`

### `numerics/box_poisson.mojo`
The pressure equation of water in a box of cells, D = 2 or 3, solved by conjugate gradients with one multigrid cycle as preconditioner (ROADMAP 17.97; McAdams, Sifakis & Teran 2010, "A parallel multigrid Poisson solve...
- struct `BodyTerm` — 2 methods
- struct `BoxPoisson` : KrylovSystem — 10 methods
- struct `WrenchRows` — 6 methods
- aliases: `LAST`, `LEAK`, `V`, `W`, `Wrench`

### `numerics/cg.mojo`
Conjugate gradients, plain and preconditioned.
- trait `KrylovSystem` — 0 methods
- trait `Preconditioner` — 0 methods
- struct `CgResult` — 0 methods
- `def cg[Op: LinearOperator](a: Op, b: List[Float32], mut x: List[Float32], tol: Float32 = 9.9999999999999995E-7, max_iters: Int = Int(0)) -> CgResult`
- `def conjugate_gradients[S: KrylovSystem](mut s: S, tol: Float64, limit: Int) -> CgResult`
- `def jacobi_solve[Op: LinearOperator](a: Op, b: List[Float32], mut x: List[Float32], iters: Int) -> Real`
- `def pcg[Op: LinearOperator](a: Op, b: List[Float32], mut x: List[Float32], tol: Float32 = 9.9999999999999995E-7, max_iters: Int = Int(0)) -> CgResult`
- `def pcg_with[Op: LinearOperator, M: Preconditioner](a: Op, m: M, b: List[Float32], mut x: List[Float32], tol: Float32 = 9.9999999999999995E-7, max_iters: Int = Int(0)) -> CgResult`

### `numerics/cholesky.mojo`
Sparse Cholesky and incomplete Cholesky (ROADMAP 17.84).
- struct `IncompleteCholesky` — 1 methods
- struct `SparseCholesky` — 3 methods
- `def pcg_ic0[Op: LinearOperator](a: Op, ic: IncompleteCholesky, b: List[Float32], mut x: List[Float32], tol: Float32 = 9.9999999999999995E-7, max_iters: Int = Int(0)) -> CgResult`
- `def rcm_order(a: CsrMatrix) -> List[Int]`

### `numerics/dense.mojo`
Small dense linear solves (Gaussian elimination, partial pivoting).
- `def cholesky(a: List[Float32], n: Int) -> Tuple[List[Float32], Bool]`
- `def cholesky_solve(l: List[Float32], b: List[Float32], n: Int) -> List[Float32]`
- `def condition_1(a: List[Float32], n: Int) -> Float64`
- `def solve_dense(var a: List[Float32], var b: List[Float32], n: Int) -> List[Float32]`
- `def solve_dense_checked(var a: List[Float32], var b: List[Float32], n: Int, tol: Float32 = 9.9999999999999995E-7) -> List[Float32]`
- `def solve_dense_refined(a: List[Float32], b: List[Float32], n: Int, rounds: Int = Int(3)) -> Tuple[List[Float32], Float64, Float64]`

### `numerics/fft.mojo`
Complex FFT, radix 2, iterative (ROADMAP 17.60: the ocean spectrum's height field is one inverse 2-D transform per update).
- `def fft(mut re: List[Float32], mut im: List[Float32], inverse: Bool = False)`
- `def fft2(mut re: List[Float32], mut im: List[Float32], n: Int, inverse: Bool = False)`
- `def is_pow2(n: Int) -> Bool`

### `numerics/gmres.mojo`
Restarted GMRES for non-symmetric systems (ROADMAP 17.84).
- `def gmres[Op: LinearOperator](a: Op, b: List[Float32], mut x: List[Float32], tol: Float32 = 9.9999999999999995E-7, max_iters: Int = Int(0), restart: Int = Int(30), precondition: Bool = False) -> CgResult`

### `numerics/implicit.mojo`
Implicit differentiation through a symmetric linear solve (ROADMAP 17.84).
- trait `ParamDerivative` — 0 methods
- `def implicit_gradient[Op: LinearOperator, P: ParamDerivative](a: Op, p: P, x: List[Float32], dl_dx: List[Float32], mut grad: List[Float64], tol: Float32 = 9.9999999999999995E-7, spd: Bool = True) -> CgResult`

### `numerics/least_squares.mojo`
Nonlinear least squares with bounds: Levenberg-Marquardt (ROADMAP 17.84).
- trait `Residuals` — 0 methods
- struct `Fit` — 0 methods
- `def fit[P: Residuals](mut problem: P, start: List[Float32], lower: List[Float32], upper: List[Float32], max_evaluations: Int = Int(60), tol: Float32 = 1.0000000000000001E-5) -> Fit`

### `numerics/minres.mojo`
MINRES for symmetric indefinite systems (ROADMAP 17.84).
- `def minres[Op: LinearOperator](a: Op, b: List[Float32], mut x: List[Float32], tol: Float32 = 9.9999999999999995E-7, max_iters: Int = Int(0), precondition: Bool = False, floor: Float32 = 1.2E-4) -> CgResult`

### `numerics/multigrid.mojo`
Geometric multigrid for the periodic 2-D Poisson problem, as a CG preconditioner (ROADMAP 17.84).
- struct `PeriodicPoissonMG` — 1 methods
- `def pcg_mg[Op: LinearOperator](a: Op, mut mg: PeriodicPoissonMG, b: List[Float32], mut x: List[Float32], tol: Float32 = 9.9999999999999995E-7, max_iters: Int = Int(0)) -> CgResult`

### `numerics/multigrid3.mojo`
Geometric multigrid for the periodic 3-D Poisson problem, as a CG preconditioner (ROADMAP 17.60; 3-D counterpart of `numerics.multigrid`, 17.84).
- struct `PeriodicPoissonMG3` — 1 methods
- `def pcg_mg3[Op: LinearOperator](a: Op, mut mg: PeriodicPoissonMG3, b: List[Float32], mut x: List[Float32], tol: Float32 = 9.9999999999999995E-7, max_iters: Int = Int(0)) -> CgResult`

### `numerics/sparse.mojo`
Compressed-sparse-row matrices, and the operator interface that lets a solver avoid building one.
- trait `LinearOperator` — 0 methods
- struct `CsrMatrix` : LinearOperator — 5 methods
- struct `ParallelCsr` : LinearOperator — 3 methods
- `def poisson_1d(n: Int, h: Float32 = Float32("1")) -> CsrMatrix`

### `numerics/vecops.mojo`
Flat-vector primitives shared by the solvers.
- `def axpy(alpha: Float32, x: List[Float32], mut y: List[Float32])`
- `def axpy64(alpha: Float64, x: List[Float64], mut y: List[Float64])`
- `def copy_into(src: List[Float32], mut dst: List[Float32])`
- `def dot64(a: List[Float64], b: List[Float64]) -> Float64`
- `def dot_v(a: List[Float32], b: List[Float32]) -> Real`
- `def narrow(src: List[Float64], mut dst: List[Float32])`
- `def norm2(a: List[Float32]) -> Real`
- `def norm64(a: List[Float64]) -> Float64`
- `def scale(alpha: Float32, mut x: List[Float32])`
- `def scale_add(alpha: Float32, mut x: List[Float32], y: List[Float32])`
- `def scale_add64(alpha: Float64, mut x: List[Float64], y: List[Float64])`
- `def widen(src: List[Float32], mut dst: List[Float64])`
- `def zeros(n: Int) -> List[Float32]`
- `def zeros64(n: Int) -> List[Float64]`

## procedural (layer 2) — 21 modules, 161 public declarations

### `procedural/anim.mojo`
Animation runtime: clips and blend trees.
- struct `AnimClip` — 5 methods
- struct `AnimPlayer` — 3 methods
- struct `PoseBlend` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- `def blend_bone(p0: Vec3, q0: Quat, p1: Vec3, q1: Quat, w: Float32, mode: PoseBlend) -> Tuple[SIMD[.float32, 4], Quat]`
- `def blend_poses(pa: List[Float32], ra: List[Float32], pb: List[Float32], rb: List[Float32], bones: Int, w: Float32, mode: PoseBlend, mut out_pos: List[Float32], mut out_rot: List[Float32])`
- `def pose_to_motors(p: List[Float32], r: List[Float32], bones: Int, mut out: List[Motor3])`
- aliases: `dlb`, `geodesic`, `linear`

### `procedural/anim_compress.mojo`
Clip compression by key reduction (ROADMAP 17.64).
- struct `ReducedClip` — 4 methods
- `def clip_bytes(clip: AnimClip) -> Int`
- `def reduce_clip(clip: AnimClip, pos_tol: Float32, rot_tol: Float32) -> ReducedClip`

### `procedural/anim_events.mojo`
Clip events and sync markers (ROADMAP 17.64).
- struct `EventTrack` — 2 methods
- `def marker_phase(t: Float32, markers: List[Float32], length: Float32) -> Tuple[Int, Float32]`
- `def sync_time(t: Float32, src: List[Float32], src_len: Float32, dst: List[Float32], dst_len: Float32) -> Real`

### `procedural/anim_graph.mojo`
Animation graph nodes on top of `procedural.anim` (ROADMAP 17.6).
- struct `BlendSpace1D` — 3 methods
- struct `BlendSpace2D` — 3 methods
- struct `MotionDB` — 3 methods
- struct `Pose` — 5 methods
- struct `Skeleton` — 1 methods
- `def apply_additive(base: Pose, delta: Pose, weight: Float32) -> Pose`
- `def blend(a: Pose, b: Pose, w: Float32, mode: PoseBlend = PoseBlend.dlb) -> Pose`
- `def blend_n(poses: List[Pose], weights: List[Float32], mode: PoseBlend = PoseBlend.dlb) -> Pose`
- `def layer(base: Pose, over: Pose, mask: List[Float32], alpha: Float32, mode: PoseBlend = PoseBlend.dlb) -> Pose`
- `def make_additive(pose: Pose, reference: Pose) -> Pose`
- `def retarget(src_pose: Pose, src: Skeleton, dst: Skeleton) -> Pose`
- `def root_motion(clip: AnimClip, root: Int, t0: Float32, t1: Float32) -> Vec3`
- `def sample_phase(clip: AnimClip, phase: Float32) -> Pose`
- `def strip_root(mut pose: Pose, root: Int, keep_vertical: Bool = True)`
- `def to_world(local: Pose, parent: List[Int]) -> Pose`

### `procedural/anim_state.mojo`
Animator state graph (ROADMAP 17.64).
- struct `AnimGraph` — 6 methods
- struct `AnimStateDef` — 0 methods
- struct `AnimSwitch` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `AnimTransition` — 0 methods
- struct `Cond` : EnumLike, Writable, __Union — 0 methods
- aliases: `fade`, `inertial`

### `procedural/camera_math.mojo`
Camera math for the simulation side (ROADMAP 17.68).
- struct `CamSpring` — 2 methods
- struct `CameraPose` — 3 methods
- struct `DollyRail` — 3 methods
- struct `Frustum` — 3 methods
- struct `Plane` — 0 methods
- struct `Shake` — 3 methods
- `def frame_targets(centers: List[SIMD[.float32, 4]], radii: List[Float32], direction: Vec3, fov_y: Float32, aspect: Float32) -> Vec3`
- `def look_rotation(forward: Vec3, up_hint: Vec3) -> Quat`
- `def ortho(half_w: Float32, half_h: Float32, near: Float32, far: Float32) -> Mat4`
- `def perspective(fov_y: Float32, aspect: Float32, near: Float32, far: Float32) -> Mat4`
- `def spring_damp(x: Vec3, v: Vec3, target: Vec3, half_life: Float32, dt: Float32) -> Tuple[SIMD[.float32, 4], SIMD[.float32, 4]]`
- `def spring_damp_quat(q: Quat, target: Quat, half_life: Float32, dt: Float32) -> Quat`

### `procedural/delaunay.mojo`
2D Delaunay triangulation, Bowyer-Watson on exact predicates (ROADMAP 17.69).
- `def delaunay(pts: List[SIMD[.float32, 2]]) -> List[Int]`
- `def delaunay_walk(pts: List[SIMD[.float32, 2]]) -> List[Int]`
- `def is_delaunay(pts: List[SIMD[.float32, 2]], tri: List[Int]) -> Bool`

### `procedural/foot_lock.mojo`
Foot locking (ROADMAP 17.3): a foot the animation has on the ground stays where it came down.
- struct `FootLock` — 3 methods

### `procedural/fsm.mojo`
Hierarchical state machine (UML-statechart flavour), data-driven.
- struct `EventId` : Equatable — 0 methods
- struct `StateId` : Equatable — 0 methods
- struct `StateMachine` — 6 methods
- struct `Transition` — 0 methods

### `procedural/ik.mojo`
Character inverse kinematics (ROADMAP 17.3).
- struct `FootPlant` — 0 methods
- struct `TwoBone` — 0 methods
- `def chain_lengths(joints: List[SIMD[.float32, 4]]) -> List[Float32]`
- `def fabrik(mut joints: List[SIMD[.float32, 4]], target: Vec3, iters: Int = Int(16), tol: Float32 = 1.0E-4) -> Int`
- `def fabrik_multi(mut shared: Vec3, root_anchor: Vec3, root_len: Float32, mut chains: List[List[SIMD[.float32, 4]]], targets: List[SIMD[.float32, 4]], iters: Int = Int(16)) -> Real`
- `def foot_plant(ankle: Vec3, ankle_height: Float32, ground_y: Float32, ground_normal: Vec3, max_lift: Float32, max_tilt: Float32) -> FootPlant`
- `def look_at(forward: Vec3, desired: Vec3, max_angle: Float32) -> Tuple[SIMD[.float32, 4], Float32]`
- `def rotate(v: Vec3, axis: Vec3, angle: Float32) -> Vec3`
- `def two_bone(root: Vec3, mid: Vec3, end: Vec3, target: Vec3, pole: Vec3) -> TwoBone`

### `procedural/ik_ad.mojo`
Differentiable IK (ROADMAP 17.3): the gradients of `procedural.ik` and the solver built on them.
- struct `TwoBoneGrad` — 0 methods
- `def chain_end[F: SolverField](joints: List[SIMD[.float32, 4]], half: List[V3[F]]) -> V3[F]`
- `def chain_jacobian(joints: List[SIMD[.float32, 4]]) -> List[SIMD[.float32, 4]]`
- `def jacobian_ik(mut joints: List[SIMD[.float32, 4]], target: Vec3, iters: Int = Int(50), tol: Float32 = 1.0E-4) -> Int`
- `def two_bone_field[F: SolverField](l1: F, l2: F, root: V3[F], target: V3[F], pole: V3[F]) -> Tuple[V3[F], V3[F]]`
- `def two_bone_grad(l1: Float32, l2: Float32, root: Vec3, target: Vec3, pole: Vec3) -> TwoBoneGrad`

### `procedural/ik_pose.mojo`
IK results written back into a `Pose` as per-bone rotations (ROADMAP 17.3 leftover).
- `def in_subtree(parent: List[Int], b: Int, top: Int) -> Bool`
- `def rotate_subtree(mut pose: Pose, parent: List[Int], top: Int, pivot: Vec3, r: Quat)`
- `def shortest_arc(a: Vec3, b: Vec3) -> Quat`
- `def to_local(world: Pose, parent: List[Int]) -> Pose`
- `def two_bone_pose(mut pose: Pose, parent: List[Int], root: Int, mid: Int, end: Int, target: Vec3, pole: Vec3) -> TwoBone`

### `procedural/inertialize.mojo`
Inertialized transitions (ROADMAP 17.64; Bollinger, GDC 2018).
- struct `Inertializer` — 3 methods
- struct `PoseSpace` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- aliases: `motor`, `split`

### `procedural/levelgen.mojo`
Level structure generators (ROADMAP 17.69): maze, BSP rooms and corridors, L-system, Wave Function Collapse.
- struct `Grid` — 4 methods
- struct `Room` — 2 methods
- `def bsp_rooms(w: Int, h: Int, min_leaf: Int, seed: Int) -> Tuple[Grid, List[Room]]`
- `def lsystem(axiom: String, rules: Dict[String, String], iterations: Int) -> String`
- `def maze(w: Int, h: Int, seed: Int) -> Grid`
- `def turtle(s: String, step: Float32, angle: Float32) -> List[SIMD[.float32, 2]]`
- `def wfc(w: Int, h: Int, adj: List[Bool], n: Int, seed: Int, max_restarts: Int = Int(20)) -> Grid`

### `procedural/motion_match.mojo`
Motion matching on a character's clips: trajectory features, the per-column scale and a per-agent controller (ROADMAP 17.92).
- struct `MotionMatchDB` — 6 methods
- struct `MotionMatcher` — 8 methods
- struct `MotionSwitch` — 0 methods
- struct `MotionTrack` — 2 methods
- `def feature_dim(feet_count: Int, horizons: Int) -> Int`
- `def raw_feature(t: MotionTrack, f: Int, horizons: List[Float32]) -> List[Float32]`

### `procedural/noise.mojo`
Seedable coherent-noise family: value, Perlin (gradient), Worley (cellular), and fractal (fBm) sums, in 2D and 3D.
- `def fbm2(x: Float32, y: Float32, seed: Int = Int(0), octaves: Int = Int(5), lacunarity: Float32 = Float32("2"), gain: Float32 = 0.5) -> Real`
- `def fbm3(x: Float32, y: Float32, z: Float32, seed: Int = Int(0), octaves: Int = Int(5), lacunarity: Float32 = Float32("2"), gain: Float32 = 0.5) -> Real`
- `def perlin2(x: Float32, y: Float32, seed: Int = Int(0)) -> Real`
- `def perlin3(x: Float32, y: Float32, z: Float32, seed: Int = Int(0)) -> Real`
- `def value3(x: Float32, y: Float32, z: Float32, seed: Int = Int(0)) -> Real`
- `def worley3(x: Float32, y: Float32, z: Float32, seed: Int = Int(0)) -> Real`

### `procedural/scatter.mojo`
Point distributions (ROADMAP 17.69).
- `def dart_throwing(w: Float32, h: Float32, r: Float32, seed: Int, tries: Int) -> List[SIMD[.float32, 2]]`
- `def jittered_grid(w: Float32, h: Float32, cell: Float32, jitter: Float32, seed: Int) -> List[SIMD[.float32, 2]]`
- `def min_distance(pts: List[SIMD[.float32, 2]]) -> Real`
- `def poisson_disk(w: Float32, h: Float32, r: Float32, seed: Int, k: Int = Int(30)) -> List[SIMD[.float32, 2]]`
- `def thin(pts: List[SIMD[.float32, 2]], density: List[Float32], seed: Int) -> List[SIMD[.float32, 2]]`

### `procedural/sequence.mojo`
Sequences / timelines (ROADMAP 17.68).
- struct `ClipKey` — 0 methods
- struct `ClipSample` — 0 methods
- struct `ClipTrack` — 0 methods
- struct `QuatTrack` — 0 methods
- struct `ScalarTrack` — 0 methods
- struct `SeqCursor` — 4 methods
- struct `Sequence` — 15 methods
- struct `Vec3Track` — 0 methods

### `procedural/spring.mojo`
Damped springs with an exact step, and inertial blends that carry a velocity (ROADMAP 17.108, issue #171).
- struct `InertialBlend` — 6 methods
- struct `Spring` — 4 methods
- struct `SpringStep` — 0 methods
- aliases: `LN2`, `TWO_PI`, `V`

### `procedural/terrain_gen.mojo`
Height-field generation (ROADMAP 17.69).
- struct `TerrainParams` — 1 methods
- `def filter_by_slope(pts: List[SIMD[.float32, 2]], h: List[Float32], nx: Int, nz: Int, cell: Float32, max_slope: Float32) -> List[SIMD[.float32, 2]]`
- `def height_tile(tx: Int, tz: Int, nx: Int, nz: Int, cell: Float32, p: TerrainParams) -> List[Float32]`
- `def hydraulic_erosion(mut h: List[Float32], nx: Int, nz: Int, droplets: Int, seed: Int, inertia: Float32 = 0.050000000000000003, capacity: Float32 = Float32("4"), min_slope: Float32 = 0.01, erode: Float32 = 0.29999999999999999, deposit: Float32 = 0.29999999999999999, evaporate: Float32 = 0.01, gravity: Float32 = Float32("4"), lifetime: Int = Int(30))`
- `def max_slope(h: List[Float32], nx: Int, nz: Int, cell: Float32) -> Real`
- `def slope_at(h: List[Float32], nx: Int, nz: Int, cell: Float32, x: Float32, z: Float32) -> Real`
- `def terrain_height(x: Float32, z: Float32, p: TerrainParams) -> Real`
- `def thermal_erosion(mut h: List[Float32], nx: Int, nz: Int, cell: Float32, talus: Float32, rate: Float32, passes: Int)`

### `procedural/tween.mojo`
Easing curves and a generic value tween, screw-interpolated for motors.
- trait `Interpolator` — 0 methods
- struct `Ease` : Equatable, Writable — 0 methods
- struct `EaseCurve` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `EaseSide` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `GeodesicMotor2` : Interpolator — 1 methods
- struct `GeodesicMotor3` : Interpolator — 1 methods
- struct `LerpReal` : Interpolator — 1 methods
- struct `LerpVec3` : Interpolator — 1 methods
- struct `Tween` — 7 methods
- `def ease[e: Ease](t: Float32) -> Real`
- `def ease_dyn(e: Ease, t: Float32) -> Real`
- `def lerp_real(a: Float32, b: Float32, t: Float32) -> Real`
- `def lerp_vec3(a: Vec3, b: Vec3, t: Float32) -> Vec3`
- aliases: `PI`, `Value`, `back`, `both`, `bounce`, `circ`, `cubic`, `elastic`, `end`, `expo`, `linear`, `quad`, `quart`, `quint`, `sine`, `start`

## spatial (layer 2) — 8 modules, 16 public declarations

### `spatial/bvh.mojo`
A static bounding-volume hierarchy over `AABB[dim]`, dimension-generic.
- struct `BVH` : Defaultable — 11 methods
- `def morton_order[D: Int](boxes: List[AABB[D]]) -> List[Int]`
- aliases: `SAH_BINS`

### `spatial/cell_sort.mojo`
Points grouped by grid cell with a stable counting sort.
- struct `CellSort` — 1 methods

### `spatial/dyn_tree.mojo`
A bounding-volume tree whose boxes come and go one at a time.
- struct `DynNode` — 0 methods
- struct `DynTree` : Sized — 5 methods

### `spatial/gpu_lbvh.mojo`
GPU-side LBVH front half: Morton codes and the sort, on the device.
- `def bitonic_kernel[LT: TensorLayout](codes: TileTensor[.uint32, LT, MutAnyOrigin], idx: TileTensor[.uint32, LT, MutAnyOrigin], npad: Int32, k: Int32, j: Int32)`
- `def gpu_morton_order_ctx[N: Int, NPAD: Int](mut ctx: DeviceContext, boxes: List[AABB[Int(3)]], mut out_order: List[Int])`
- `def morton_kernel[LT: TensorLayout](cx: TileTensor[.float32, LT, MutAnyOrigin], cy: TileTensor[.float32, LT, MutAnyOrigin], cz: TileTensor[.float32, LT, MutAnyOrigin], codes: TileTensor[.uint32, LT, MutAnyOrigin], idx: TileTensor[.uint32, LT, MutAnyOrigin], n: Int32, npad: Int32, minx: Float32, miny: Float32, minz: Float32, invx: Float32, invy: Float32, invz: Float32)`
- aliases: `fdt`, `udt`

### `spatial/hash_grid.mojo`
Uniform spatial hash grid (dimension-generic).
- struct `SpatialHashGrid` — 3 methods

### `spatial/oct_tree.mojo`
Octree — the 3D specialisation of the loose region tree (8 children).
- aliases: `Octree`

### `spatial/quad_tree.mojo`
QuadTree — the 2D specialisation of the loose region tree.
- aliases: `QuadTree`

### `spatial/tree_core.mojo`
Dimension-generic loose region tree: the shared core of the quadtree (dim=2, 4 children) and octree (dim=3, 8 children).
- struct `LooseTree` — 4 methods
- aliases: `CHILDREN`

## collision (layer 3) — 27 modules, 238 public declarations

### `collision/bp_bvh.mojo`
BVH broadphase (dimension-generic): rebuilds a `BVH[dim]` from the frame's boxes and produces candidate pairs by region-querying each item's box.
- struct `BVHBroadPhase` : BroadPhase, Defaultable — 3 methods
- aliases: `dim`

### `collision/bp_dbvh.mojo`
Persistent (incremental) BVH broadphase: the frame-coherent path.
- struct `DbvhBroadPhase` : BroadPhase, Defaultable — 5 methods
- aliases: `dim`

### `collision/bp_gpu.mojo`
GPU broadphase: the all-pairs AABB test, run on the device.
- `def gpu_pairs_ctx[N: Int, CAP: Int](mut ctx: DeviceContext, items: List[BoxProxy[Int(3)]], mut out: List[Pair]) -> Bool`
- `def pair_kernel[LT: TensorLayout, ILT: TensorLayout, CLT: TensorLayout](lox: TileTensor[.float32, LT, MutAnyOrigin], loy: TileTensor[.float32, LT, MutAnyOrigin], loz: TileTensor[.float32, LT, MutAnyOrigin], hix: TileTensor[.float32, LT, MutAnyOrigin], hiy: TileTensor[.float32, LT, MutAnyOrigin], hiz: TileTensor[.float32, LT, MutAnyOrigin], out_a: TileTensor[.int32, ILT, MutAnyOrigin], out_b: TileTensor[.int32, ILT, MutAnyOrigin], cursor: TileTensor[.int32, CLT, MutAnyOrigin], n: Int32, cap: Int32)`
- aliases: `fdt`, `idt`

### `collision/bp_hashgrid.mojo`
Spatial-hash-grid broadphase (dimension-generic).
- struct `SpatialHashBroadPhase` : BroadPhase, Defaultable — 3 methods
- aliases: `dim`

### `collision/bp_sap.mojo`
Sweep and Prune: the sorted-endpoint broadphase (Box2D/Bullet lineage).
- struct `SapBroadPhase` : BroadPhase, Defaultable — 3 methods
- aliases: `dim`

### `collision/bp_tree.mojo`
Loose-tree broadphase: wraps the quadtree (2D) / octree (3D) as a `BroadPhase`.
- struct `TreeBroadPhase` : BroadPhase, Defaultable — 3 methods
- aliases: `OctreeBroadPhase`, `QuadTreeBroadPhase`, `dim`

### `collision/broadphase.mojo`
Broadphase: cheaply find candidate overlapping pairs so the (expensive) narrowphase only runs on pairs that might actually touch.
- trait `BroadPhase` — 0 methods
- struct `BoxProxy` — 0 methods
- struct `BruteForce` : BroadPhase, Defaultable — 3 methods
- struct `Pair` — 0 methods
- aliases: `dim`

### `collision/clip.mojo`
Reference/incident-edge contact clipping for 2D convex polygons.
- struct `ClipEdge` — 1 methods
- `def best_edge(p: Polygon, n: Vec2) -> ClipEdge`
- `def clip_manifold(a: Polygon, b: Polygon, normal: Vec2, mut pts: List[SIMD[.float32, 2]], mut depths: List[Float32]) -> Bool`

### `collision/collider_set.mojo`
Collider registry + shape-pair dispatch (audit cluster 6, finding F1).
- struct `ColliderRow` — 1 methods
- struct `ColliderSet` — 67 methods
- struct `CompoundSpec` : Sized — 6 methods
- struct `Pose3` — 0 methods
- struct `ShapeDesc` — 0 methods
- struct `ShapeKind` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 2 methods
- struct `Surface` : Defaultable, Equatable — 1 methods
- `def support_manifold[A: Support3, B: Support3](a: A, b: B, margin: Float32) -> ContactManifold[Int(3)]`
- aliases: `ACTIVE_ANGLE_DEFAULT`, `COMPOUND_MAX_CHILDREN`, `SPEC_BASE`, `box`, `capsule`, `compound`, `ellipsoid`, `heightfield`, `hull`, `sdf`, `sphere`, `trimesh`

### `collision/contact_events.mojo`
Contact events: began/stay/ended diff over two frames' contact sets (audit cluster 2).
- struct `ContactEvent` — 0 methods
- struct `ContactPhase` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 2 methods
- struct `Touch` — 4 methods
- struct `TouchLog` — 2 methods
- `def diff_events(cur: List[Int], prev: List[Int], mut out: List[ContactEvent])`
- `def impacts(events: List[ContactEvent], min_impulse: Float32) -> List[ContactEvent]`
- `def net_push(touches: List[Touch], body: Int) -> Vec3`
- `def pack_key(a: Int, b: Int, feat: Int) -> Int`
- `def take_out(mut touches: List[Touch], over: List[SIMD[.float32, 4]], gives: List[Bool], gravity: Vec3)`
- `def touches_of(touches: List[Touch], body: Int) -> List[Touch]`
- aliases: `began`, `ended`, `stay`

### `collision/contact_gen.mojo`
Contact generation over the `BroadPhase` seam (audit cluster 7, finding F2).
- struct `PairWork` — 2 methods
- struct `RawContact` — 0 methods
- `def capsule_triangle_manifold(p0: Vec3, p1: Vec3, r: Float32, margin: Float32, v0: Vec3, v1: Vec3, v2: Vec3, face_n: Vec3) -> ContactManifold[Int(3)]`
- `def collect_bp_pairs[BP: BroadPhase](mut bp: BP, mut w: PairWork[BP.dim])`
- `def pose_after(m: StepMotion, p: Pose3, t: Float32) -> Pose3`
- `def reach_spin(omega: Vec3, half: Vec3) -> Real`
- `def shapes_reach(colliders: ColliderSet, di: ShapeDesc, dj: ShapeDesc, ri: Float32, rj: Float32, pose_i: Pose3, pose_j: Pose3, mi: StepMotion, mj: StepMotion, gap: Float32) -> Bool`
- `def speculative_margin(vel_a: Vec3, vel_b: Vec3, spec_dt: Float32, base: Float32 = 0.02) -> Real`
- `def sphere_triangle_manifold(c: Vec3, r: Float32, margin: Float32, v0: Vec3, v1: Vec3, v2: Vec3, face_n: Vec3) -> ContactManifold[Int(3)]`
- `def try_compound_pair(colliders: ColliderSet, i: Int, j: Int, pose_i: Pose3, pose_j: Pose3, margin: Float32, mut out: ScratchList[RawContact], move: Approach = Approach(), keep: Float32 = 0.02)`
- `def try_mesh_pair(colliders: ColliderSet, i: Int, j: Int, pose_i: Pose3, pose_j: Pose3, margin: Float32, mut out: ScratchList[RawContact], keep: Float32 = 0.02, move: Approach = Approach(), sweep: Bool = False)`
- `def try_pair(colliders: ColliderSet, i: Int, j: Int, pose_i: Pose3, pose_j: Pose3, vel_i: Vec3, vel_j: Vec3, spec_dt: Float32, mut out: ScratchList[RawContact], mut sensors: ScratchList[RawContact], margin_base: Float32 = 0.02, omega_i: Vec3 = SIMD(Float32("0"), Float32("0"), Float32("0"), Float32("0")), omega_j: Vec3 = SIMD(Float32("0"), Float32("0"), Float32("0"), Float32("0")))`
- `def try_sdf_pair(colliders: ColliderSet, i: Int, j: Int, pose_i: Pose3, pose_j: Pose3, margin: Float32, mut out: ScratchList[RawContact], move: Approach = Approach(), keep: Float32 = 0.02)`
- aliases: `TOUCH_SHARE`

### `collision/gpu_narrow.mojo`
GPU narrowphase (ROADMAP 17.17): `NarrowBatch` pair records turned into manifolds on the device, one thread per pair.
- struct `GpuNarrow` — 1 methods
- `def narrow_kernel(inp: FPtr, res: FPtr, count: Int32)`

### `collision/gpu_raycast.mojo`
Batched GPU raycasting: one thread per ray, all boxes tested.
- `def gpu_raycast_ctx[NB: Int, NR: Int](mut ctx: DeviceContext, items: List[BoxProxy[Int(3)]], rays: List[Ray[Int(3)]], mut out_proxy: List[Int], mut out_t: List[Float32], max_t: Float32)`
- `def raycast_kernel[BLT: TensorLayout, RLT: TensorLayout](blox: TileTensor[.float32, BLT, MutAnyOrigin], bloy: TileTensor[.float32, BLT, MutAnyOrigin], bloz: TileTensor[.float32, BLT, MutAnyOrigin], bhix: TileTensor[.float32, BLT, MutAnyOrigin], bhiy: TileTensor[.float32, BLT, MutAnyOrigin], bhiz: TileTensor[.float32, BLT, MutAnyOrigin], rox: TileTensor[.float32, RLT, MutAnyOrigin], roy: TileTensor[.float32, RLT, MutAnyOrigin], roz: TileTensor[.float32, RLT, MutAnyOrigin], rdx: TileTensor[.float32, RLT, MutAnyOrigin], rdy: TileTensor[.float32, RLT, MutAnyOrigin], rdz: TileTensor[.float32, RLT, MutAnyOrigin], out_p: TileTensor[.int32, RLT, MutAnyOrigin], out_t: TileTensor[.float32, RLT, MutAnyOrigin], nb: Int32, nr: Int32, max_t: Float32)`
- aliases: `fdt`, `idt`

### `collision/hull.mojo`
Convex-hull contact: arbitrary convex shapes in the production solver.
- struct `HullCorners` — 3 methods
- struct `HullShape` — 12 methods
- struct `HullTouch` — 2 methods
- `def hull_manifold[oa: ImmOrigin, ob: ImmOrigin](a_in: ConvexPoly[Int(3)], b_in: ConvexPoly[Int(3)], faces_a: Span[Float32, oa], faces_b: Span[Float32, ob], margin: Float32 = Float32("0"), move: Approach = Approach(), seams: UInt8 = UInt8(0)) -> ContactManifold[Int(3)]`
- `def hull_patch(a: ConvexPoly[Int(3)], b: ConvexPoly[Int(3)], faces_a: Span[Float32], faces_b: Span[Float32], t: HullTouch, margin: Float32, move: Approach = Approach(), seams: UInt8 = UInt8(0)) -> ContactManifold[Int(3)]`
- `def hull_touch(a: HullCorners, b: HullCorners, faces_a: Span[Float32], faces_b: Span[Float32], margin: Float32) -> Optional[HullTouch]`
- aliases: `FaceNormals`

### `collision/key_sort.mojo`
`sort_keys`: an ascending sort of packed pair keys that allocates nothing (ROADMAP 17.79, #308).
- `def sort_keys(mut keys: List[Int], tmp: Span[Int, MutUnsafeUntrackedOrigin])`

### `collision/manifold.mojo`
Contact manifolds: multi-point contact geometry for angular dynamics.
- trait `ManifoldNarrowPhase` — 0 methods
- struct `AABBManifoldNarrowPhase` : ManifoldNarrowPhase — 2 methods
- struct `Approach` — 6 methods
- struct `AxisPoint` — 0 methods
- struct `BoxAxis` — 0 methods
- struct `ContactManifold` — 5 methods
- struct `GjkManifoldNarrowPhase` : ManifoldNarrowPhase — 2 methods
- struct `LastCorners` — 0 methods
- struct `OBBManifoldNarrowPhase` : ManifoldNarrowPhase — 2 methods
- struct `SATManifoldNarrowPhase` : ManifoldNarrowPhase — 3 methods
- struct `StepMotion` — 5 methods
- `def box_box_axis(ca: Vec3, axa: Axes3, ha: Vec3, cb: Vec3, axb: Axes3, hb: Vec3, spec: Float32 = Float32("0")) -> Optional[BoxAxis]`
- `def box_box_manifold(ca: Vec3, axa: Axes3, ha: Vec3, cb: Vec3, axb: Axes3, hb: Vec3, spec: Float32 = Float32("0"), move: Optional[Approach] = None, last: Optional[LastCorners] = None) -> ContactManifold[Int(3)]`
- `def capsule_box_manifold(cc: Vec3, cax: Vec3, hl: Float32, r: Float32, cb: Vec3, axb: Axes3, hb: Vec3) -> ContactManifold[Int(3)]`
- `def capsule_box_probed(cc: Vec3, cax: Vec3, hl: Float32, r: Float32, cb: Vec3, axb: Axes3, hb: Vec3) -> Tuple[ContactManifold[Int(3)], Array[AxisPoint, Int(2)]]`
- `def capsule_capsule_manifold(ca: Vec3, axa: Vec3, ha: Float32, ra: Float32, cb: Vec3, axb: Vec3, hb: Float32, rb: Float32) -> ContactManifold[Int(3)]`
- `def capsule_sphere_manifold(cc: Vec3, cax: Vec3, hl: Float32, r: Float32, cs: Vec3, rs: Float32) -> ContactManifold[Int(3)]`
- `def flat_on_edge(m: ContactManifold[Int(3)], ca: Vec3, axa: Axes3, ha: Vec3, cb: Vec3, axb: Axes3, hb: Vec3, spec: Float32, level: Float32, slop: Float32) -> ContactManifold[Int(3)]`
- `def incident_face(iax: Axes3, nf: Vec3) -> Tuple[Int, Float32]`
- `def side_room(gap: Float32, way: Vec3, nf: Vec3, side: Vec3) -> Tuple[Float32, Bool]`
- `def sphere_box_manifold(cs: Vec3, r: Float32, cb: Vec3, axb: Axes3, hb: Vec3) -> ContactManifold[Int(3)]`
- `def sphere_sphere_manifold(ca: Vec3, ra: Float32, cb: Vec3, rb: Float32) -> ContactManifold[Int(3)]`
- `def spread4(pts: Span[SIMD[.float32, 4]], dep: Span[Float32], n: Vec3, move: Approach = Approach()) -> LocalList[Int, Int(4)]`
- `def spread4_core(pts: Span[SIMD[.float32, 4]], dep: Span[Float32], c: Int, n: Vec3, touch: Bool = False) -> Tuple[Array[Int, Int(4)], Int]`
- aliases: `Axes3`, `MAX`, `SIDE_SLACK`, `STAY_AREA`, `STAY_DEPTH`, `STAY_MOVE`, `dim`

### `collision/manifold_field.mojo`
Contact manifolds over any `SolverField` scalar: the shape pairs of `collision.manifold`, with derivatives and in batches (ROADMAP 17.84).
- struct `ApproachF` — 2 methods
- struct `FieldManifold` — 2 methods
- struct `StepMotionF` — 2 methods
- `def axes_lane[F: SolverField](ax: AxesF[F], k: Int) -> Axes3`
- `def box_box_field[F: SolverField](ca: V3[F], axa: AxesF[F], ha: V3[F], cb: V3[F], axb: AxesF[F], hb: V3[F], spec: F, move: Optional[ApproachF[F]] = None) -> FieldManifold[F]`
- `def capsule_box_field[F: SolverField](cc: V3[F], cax: V3[F], hl: F, r: F, cb: V3[F], axb: AxesF[F], hb: V3[F]) -> FieldManifold[F]`
- `def capsule_capsule_field[F: SolverField](ca: V3[F], axa: V3[F], ha: F, ra: F, cb: V3[F], axb: V3[F], hb: F, rb: F) -> FieldManifold[F]`
- `def capsule_sphere_field[F: SolverField](cc: V3[F], cax: V3[F], hl: F, r: F, cs: V3[F], rs: F) -> FieldManifold[F]`
- `def sphere_box_field[F: SolverField](cs: V3[F], r: F, cb: V3[F], axb: AxesF[F], hb: V3[F]) -> FieldManifold[F]`
- `def sphere_sphere_field[F: SolverField](ca: V3[F], ra: F, cb: V3[F], rb: F) -> FieldManifold[F]`
- aliases: `AxesF`

### `collision/material.mojo`
Per-body physics materials: combine modes (ROADMAP 17.23).
- struct `Combine` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 2 methods
- `def combine(a: Float32, b: Float32, mode_a: Combine, mode_b: Combine) -> Real`
- aliases: `average`, `geometric`, `maximum`, `minimum`, `multiply`

### `collision/narrow_batch.mojo`
Batched narrowphase on flat arrays (ROADMAP 17.17): the per-thread body of the GPU narrowphase kernel, also run on the host.
- struct `NarrowBatch` — 4 methods
- `def is_batchable(kind: ShapeKind) -> Bool`
- `def narrow_pair(inp: FPtr, res: FPtr, k: Int)`
- aliases: `FPtr`, `OUT_STRIDE`, `O_COUNT`, `O_HIT`, `O_NORMAL`, `O_POINTS`, `PAIR_STRIDE`, `P_AX_A`, `P_AX_B`, `P_HALF_A`, `P_HALF_B`, `P_KA`, `P_KB`, `P_POS_A`, `P_POS_B`, `P_REACH`

### `collision/narrowphase.mojo`
Narrowphase: the exact contact test run on each broadphase candidate pair.
- trait `NarrowPhase` — 0 methods
- struct `AABBNarrowPhase` : NarrowPhase — 2 methods
- struct `CgaShapeNarrowPhase` : NarrowPhase — 3 methods
- struct `CgaSphereNarrowPhase` : NarrowPhase — 2 methods
- struct `CircleNarrowPhase` : NarrowPhase — 2 methods
- struct `Contact` — 1 methods
- struct `GJKNarrowPhase` : NarrowPhase — 2 methods
- struct `OBBNarrowPhase` : NarrowPhase — 2 methods
- struct `SATNarrowPhase` : NarrowPhase — 3 methods
- struct `SDFNarrowPhase` : NarrowPhase — 2 methods
- aliases: `dim`

### `collision/pipeline.mojo`
The collision pipeline: broadphase candidate pairs -> narrowphase contacts.
- struct `CollisionPipeline` — 1 methods
- struct `Manifold` — 0 methods

### `collision/queries.mojo`
Scene queries — the swap seam: raycast / overlap over interchangeable indexes.
- trait `SceneQuery` — 0 methods
- struct `BruteForceQuery` : Defaultable, SceneQuery — 4 methods
- struct `BvhQuery` : Defaultable, SceneQuery — 4 methods
- struct `DbvhQuery` : Defaultable, SceneQuery — 4 methods
- struct `GridQuery` : Defaultable, SceneQuery — 4 methods
- struct `TreeQuery` : Defaultable, SceneQuery — 4 methods
- aliases: `dim`

### `collision/round_hull.mojo`
Balls and capsules against convex hulls, by the nearest point of the centre or of the axis (#329).
- `def round_hull_manifold(c: Vec3, axis: Vec3, hl: Float32, r: Float32, h: HullShape, pos: Vec3, ax0: Vec3, ax1: Vec3, ax2: Vec3) -> ContactManifold[Int(3)]`

### `collision/toi.mojo`
Swept/TOI CCD: exact linear-cast time of impact between oriented boxes.
- struct `ToiResult` — 0 methods
- `def swept_box_toi(ca: Vec3, axa: Axes3, ha: Vec3, cb: Vec3, axb: Axes3, hb: Vec3, rel_disp: Vec3) -> ToiResult`

### `collision/trimesh.mojo`
Static level geometry: triangle meshes and heightfields.
- struct `HeightField` — 20 methods
- struct `TriMesh` — 12 methods
- `def closest_point_on_triangle(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Vec3`
- aliases: `BLOCK_CORNERS`, `BLOCK_SIDE`, `SLACK`, `Triangles`

### `collision/walk_scene.mojo`
What a kinematic character asks of the world it walks in, over the dimension (ROADMAP 17.107 step 4).
- trait `WalkScene` — 0 methods
- struct `WalkFilter` — 1 methods
- struct `WalkHit` — 0 methods
- struct `WalkPush` — 0 methods
- struct `WalkShape` — 1 methods
- aliases: `WalkV`

### `collision/world_query.mojo`
World queries against the REAL collider geometry (ROADMAP 17.13).
- struct `Hit` — 1 methods
- struct `Penetration` — 0 methods
- struct `Probe` — 0 methods
- struct `QueryFilter` — 3 methods
- struct `QueryIndexOf` — 2 methods
- struct `QueryShape` — 6 methods
- `def capsule_cast(cs: ColliderSet, poses: List[Pose3], a: Vec3, b: Vec3, r: Float32, dir: Vec3, max_t: Float32, f: QueryFilter) -> Hit`
- `def capsule_cast_indexed[S: SceneQuery](cs: ColliderSet, idx: QueryIndexOf[S], a: Vec3, b: Vec3, r: Float32, dir: Vec3, max_t: Float32, f: QueryFilter) -> Hit`
- `def capsule_penetrations(cs: ColliderSet, poses: List[Pose3], a: Vec3, b: Vec3, r: Float32, f: QueryFilter) -> List[Penetration]`
- `def capsule_penetrations_indexed[S: SceneQuery](cs: ColliderSet, idx: QueryIndexOf[S], a: Vec3, b: Vec3, r: Float32, f: QueryFilter) -> List[Penetration]`
- `def closest_points(cs: ColliderSet, poses: List[Pose3], i: Int, j: Int, search: Float32 = 1.0E+30) -> ConvexDistance`
- `def desc_distance(cs: ColliderSet, da: ShapeDesc, pa: Pose3, db: ShapeDesc, pb: Pose3) -> ConvexDistance`
- `def kid_distance[A: Support3](cs: ColliderSet, a: A, ra: Float32, d: ShapeDesc, pose: Pose3) -> ConvexDistance`
- `def nearest_surface(cs: ColliderSet, poses: List[Pose3], p: Vec3, f: QueryFilter, search: Float32 = 1) -> Tuple[Int, Probe]`
- `def overlap_capsule(cs: ColliderSet, poses: List[Pose3], a: Vec3, b: Vec3, r: Float32, f: QueryFilter) -> List[Int]`
- `def overlap_shape(cs: ColliderSet, poses: List[Pose3], shape: QueryShape, pose: Pose3, f: QueryFilter) -> List[Int]`
- `def overlap_sphere(cs: ColliderSet, poses: List[Pose3], c: Vec3, r: Float32, f: QueryFilter) -> List[Int]`
- `def overlap_sphere_indexed[S: SceneQuery](cs: ColliderSet, idx: QueryIndexOf[S], c: Vec3, r: Float32, f: QueryFilter) -> List[Int]`
- `def point_distance(cs: ColliderSet, i: Int, pose: Pose3, p: Vec3, search: Float32 = 1.0E+30) -> Probe`
- `def pose3_of(position: Vec3, q: Quat) -> Pose3`
- `def query_index(cs: ColliderSet, var poses: List[Pose3], sah: Bool = False, lbvh: Bool = True) -> QueryIndex`
- `def ray_cast(cs: ColliderSet, poses: List[Pose3], origin: Vec3, dir: Vec3, max_t: Float32, f: QueryFilter) -> Hit`
- `def ray_cast_all(cs: ColliderSet, poses: List[Pose3], origin: Vec3, dir: Vec3, max_t: Float32, f: QueryFilter, max_hits: Int = Int(64)) -> List[Hit]`
- `def ray_cast_any(cs: ColliderSet, poses: List[Pose3], origin: Vec3, dir: Vec3, max_t: Float32, f: QueryFilter) -> Bool`
- `def ray_cast_batch(cs: ColliderSet, poses: List[Pose3], origins: List[SIMD[.float32, 4]], dirs: List[SIMD[.float32, 4]], max_t: Float32, f: QueryFilter) -> List[Hit]`
- `def ray_cast_indexed[S: SceneQuery](cs: ColliderSet, idx: QueryIndexOf[S], origin: Vec3, dir: Vec3, max_t: Float32, f: QueryFilter) -> Hit`
- `def ray_collider(cs: ColliderSet, i: Int, pose: Pose3, origin: Vec3, dir: Vec3, max_t: Float32, backfaces: Bool = True) -> Hit`
- `def segment_distance(cs: ColliderSet, i: Int, pose: Pose3, a: Vec3, b: Vec3, search: Float32 = 1.0E+30) -> Tuple[Probe, SIMD[.float32, 4]]`
- `def shape_cast(cs: ColliderSet, poses: List[Pose3], shape: QueryShape, pose: Pose3, dir: Vec3, max_t: Float32, f: QueryFilter) -> Hit`
- `def shape_cast_indexed[S: SceneQuery](cs: ColliderSet, idx: QueryIndexOf[S], shape: QueryShape, pose: Pose3, dir: Vec3, max_t: Float32, f: QueryFilter) -> Hit`
- `def shape_distance(cs: ColliderSet, i: Int, pose: Pose3, pts: List[SIMD[.float32, 4]], r: Float32, search: Float32 = 1.0E+30) -> Tuple[ConvexDistance, Int]`
- `def shape_penetrations(cs: ColliderSet, poses: List[Pose3], shape: QueryShape, pose: Pose3, f: QueryFilter) -> List[Penetration]`
- `def shape_penetrations_indexed[S: SceneQuery](cs: ColliderSet, idx: QueryIndexOf[S], shape: QueryShape, pose: Pose3, f: QueryFilter) -> List[Penetration]`
- `def sphere_cast(cs: ColliderSet, poses: List[Pose3], c: Vec3, r: Float32, dir: Vec3, max_t: Float32, f: QueryFilter) -> Hit`
- aliases: `QueryIndex`

## nav (layer 3) — 9 modules, 65 public declarations

### `nav/crowd.mojo`
Crowd simulation on a navmesh with an avoidance seam (ROADMAP 17.14).
- trait `Avoidance` — 0 methods
- struct `Avoider` — 1 methods
- struct `Crowd` : Sized — 5 methods
- struct `CrowdParams` — 1 methods
- struct `Line` — 0 methods
- struct `Orca` : Avoidance — 1 methods
- struct `SampledRvo` : Avoidance — 1 methods
- struct `SocialForce` : Avoidance — 1 methods
- aliases: `WEIGHT_RVO`

### `nav/grid.mojo`
Grid tools over a dimension parameter `D` (2 or 3): A* and Jump Point Search, Dijkstra flow fields, line-of-sight field of view, occupancy and placement (ROADMAP 17.109, issue #174).
- struct `BucketQueue` : Sized — 3 methods
- struct `GridAStar` — 1 methods
- struct `GridFlow` — 2 methods
- struct `GridMap` — 12 methods
- struct `GridPath` — 0 methods
- struct `Moves` — 3 methods
- `def field_of_view[D: Int](g: GridMap[D], origin: Cell, radius: Float32) -> List[Bool]`
- `def field_of_view_walk[D: Int](g: GridMap[D], origin: Cell, radius: Float32) -> List[Bool]`
- `def find_many[D: Int](mut grid: GridMap[D], mut starts: List[SIMD[.int64, 4]], mut goals: List[SIMD[.int64, 4]], diagonal: Bool = True, workers: Int = Int(0), jump: Bool = False) -> List[GridPath]`
- `def flow_many[D: Int](mut grid: GridMap[D], mut goal_sets: List[List[SIMD[.int64, 4]]], diagonal: Bool = True, workers: Int = Int(0)) -> Tuple[List[GridFlow[D]], List[Int]]`
- `def heuristic[D: Int](a: Cell, b: Cell, diagonal: Bool) -> Real`
- `def line_clear[D: Int](g: GridMap[D], a: Cell, b: Cell) -> Bool`
- `def reachable[D: Int](g: GridMap[D], a: Cell, b: Cell, diagonal: Bool = False) -> Bool`
- aliases: `Cell`

### `nav/grid_jump.mojo`
Jump Point Search moves on a grid of D = 2 or 3 axes, without corner cutting (ROADMAP 17.109, issue #174).
- struct `JumpMap` — 5 methods
- aliases: `NOTHING`

### `nav/heightfield.mojo`
Voxel heightfield and compact walkable field for navmesh baking (ROADMAP 17.14).
- struct `CompactField` — 6 methods
- struct `Heightfield` — 2 methods
- struct `NavBakeConfig` — 5 methods
- `def dir_dx(d: Int) -> Int`
- `def dir_dz(d: Int) -> Int`
- `def erode(mut f: CompactField, radius_cells: Int)`
- `def erode_window(mut f: CompactField, radius_cells: Int, wx0: Int, wz0: Int, wx1: Int, wz1: Int)`
- `def filter_low_hanging(mut hf: Heightfield, cfg: NavBakeConfig)`
- `def filter_low_height(mut hf: Heightfield, cfg: NavBakeConfig)`
- `def rasterize(mut hf: Heightfield, verts: List[SIMD[.float32, 4]], tris: List[Int], cfg: NavBakeConfig)`
- aliases: `DIR_DX`, `DIR_DZ`

### `nav/hpa.mojo`
Hierarchical long-range pathfinding over navmesh tiles (ROADMAP 17.14).
- struct `HierFunnel` : PathFinder — 1 methods
- struct `HpaGraph` — 2 methods

### `nav/nav_input.mojo`
Navmesh bake input built from primitives (ROADMAP 17.14).
- `def nav_box(mut verts: List[SIMD[.float32, 4]], mut tris: List[Int], c: Vec3, h: Vec3)`
- `def nav_quad(mut verts: List[SIMD[.float32, 4]], mut tris: List[Int], x0: Float32, z0: Float32, x1: Float32, z1: Float32, y: Float32)`
- `def nav_tri(mut verts: List[SIMD[.float32, 4]], mut tris: List[Int], a: Vec3, b: Vec3, c: Vec3)`

### `nav/navmesh.mojo`
Navigation mesh: convex polygons + portals over a compact field (ROADMAP 17.14).
- struct `NavMesh` — 16 methods
- `def bake_navmesh(verts: List[SIMD[.float32, 4]], tris: List[Int], cfg: NavBakeConfig) -> NavMesh`
- `def dist3(a: Vec3, b: Vec3) -> Real`

### `nav/path.mojo`
Pathfinding over a `NavMesh` (ROADMAP 17.14).
- trait `PathFinder` — 0 methods
- struct `FlowField` — 3 methods
- struct `FlowFieldPath` : PathFinder — 1 methods
- struct `GridAStar` : PathFinder — 1 methods
- struct `NavPath` — 2 methods
- struct `PathLink` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `PolyFunnel` : PathFinder — 2 methods
- struct `SearchNode` : Comparable, Equatable — 0 methods
- `def smooth_path(mesh: NavMesh, path: NavPath) -> NavPath`
- `def string_pull(lefts: List[SIMD[.float32, 4]], rights: List[SIMD[.float32, 4]], mut out: NavPath, flag_last: PathLink)`
- aliases: `offmesh`, `walk`

### `nav/volume.mojo`
3D volume navigation for flying / swimming agents (ROADMAP 17.14).
- trait `VolumeFinder` — 0 methods
- struct `SmoothedVoxelAStar` : VolumeFinder — 1 methods
- struct `SvoAStar` : VolumeFinder — 1 methods
- struct `VolumeConfig` — 1 methods
- struct `VolumeNav` — 12 methods
- struct `VoxelAStar` : VolumeFinder — 1 methods
- `def portal(vol: VolumeNav, a: Int, b: Int) -> Vec3`
- `def smooth_volume(vol: VolumeNav, path: NavPath) -> NavPath`

## scheduler (layer 3) — 15 modules, 59 public declarations

### `scheduler/build_opts.mojo`
Build-time options of the scheduler package (ROADMAP 17.89 W1).
- aliases: `SERIAL_ONLY`

### `scheduler/dispatch.mojo`
Injectable parallel-for (ROADMAP 17.75): who runs the engine's fan-outs.
- trait `Task` — 0 methods
- struct `Dispatch` : EnumLike, __Union — 0 methods
- struct `HostPool` — 0 methods
- `def dispatch_for[T: Task](d: Dispatch, mut task: T, n: Int, workers: Int = Int(0))`
- aliases: `HostParallelFor`, `Opaque`, `TaskFn`

### `scheduler/entity_actor.mojo`
Entity-as-actor scheduler: every entity is an actor with a mailbox.
- trait `EntityHandler` — 0 methods
- struct `EntityActorScheduler` : Defaultable, Scheduler — 1 methods
- aliases: `B`, `MAX_ROUNDS`

### `scheduler/events.mojo`
Gameplay event bus (ROADMAP 17.38): decoupled many-to-many delivery of typed events (`OnPlayerDied`, contact began/ended, joint broke, ...) with a DETERMINISTIC delivery order -- the property 17.39 (input replay) and...
- trait `EventChannel` — 0 methods
- struct `Channel` : Defaultable, EventChannel — 5 methods
- struct `PushChannel` : Defaultable, EventChannel — 4 methods
- aliases: `EventPayload`, `Payload`

### `scheduler/gameloop.mojo`
Fixed-timestep driver: decouple simulation rate from frame rate.
- struct `FixedLoop` — 2 methods

### `scheduler/jobgraph.mojo`
Automatic dependency scheduling: systems declare what they touch, the scheduler works out what may run at the same time.
- trait `DeclaredSystem` — 0 methods
- struct `JobGraphScheduler` : Defaultable, Scheduler — 4 methods
- `def conflicts(rw_a: Tuple[UInt64, UInt64], rw_b: Tuple[UInt64, UInt64]) -> Bool`
- aliases: `B`

### `scheduler/message.mojo`
Messages and mailboxes for the actor schedulers.
- trait `MessageType` — 0 methods
- struct `Envelope` — 0 methods
- `def empty_envelopes[M: MessageType](n: Int) -> List[List[Envelope[M]]]`
- `def empty_inboxes[M: MessageType](n: Int) -> List[List[M]]`
- `def has_messages[M: MessageType](inboxes: List[List[M]]) -> Bool`

### `scheduler/policy.mojo`
The dispatch axis: how an actor scheduler drives its per-actor work loop.
- trait `DispatchPolicy` — 0 methods
- struct `Parallel` : DispatchPolicy — 1 methods
- struct `Serial` : DispatchPolicy — 1 methods
- aliases: `PARALLEL`

### `scheduler/rng.mojo`
Seeded, reproducible PRNGs — a swap seam over generator algorithms.
- trait `Rng` — 0 methods
- struct `Pcg32` : Defaultable, Rng — 4 methods
- struct `SplitMix64` : Defaultable, Rng — 3 methods
- struct `XorShift64` : Defaultable, Rng — 3 methods
- `def range_f[R: Rng](mut r: R, lo: Float32, hi: Float32) -> Float32`
- `def range_i[R: Rng](mut r: R, lo: Int, hi: Int) -> Int`
- `def unit_vec2[R: Rng](mut r: R) -> Vec2`
- `def unit_vec3[R: Rng](mut r: R) -> Vec3`

### `scheduler/scheduler.mojo`
The swappable scheduler interface — the sibling of `StorageBackend`.
- trait `Scheduler` — 0 methods
- trait `System` — 0 methods

### `scheduler/sequential.mojo`
The baseline scheduler: run each registered system once, in order.
- struct `SequentialScheduler` : Defaultable, Scheduler — 1 methods
- aliases: `B`

### `scheduler/system_actor.mojo`
System-as-actor scheduler: each system is an actor with an inbox (dataflow).
- trait `ActorSystem` — 0 methods
- struct `SystemActorScheduler` : Defaultable, Scheduler — 1 methods
- aliases: `B`, `K`, `M`, `MAX_ROUNDS`

### `scheduler/tiered.mojo`
Time resolution for a system pack (ROADMAP 17.85): `TieredScheduler`.
- struct `TieredScheduler` : Defaultable, Scheduler — 2 methods
- aliases: `B`

### `scheduler/timers.mojo`
Deterministic tick-based timers: schedule, cancel, advance.
- trait `TimerQueue` — 0 methods
- struct `TimerFire` — 0 methods
- struct `TimerHandle` : Equatable, Writable — 1 methods
- struct `TimerHeap` : Defaultable, TimerQueue — 4 methods
- struct `TimerWheel` : Defaultable, TimerQueue — 4 methods

### `scheduler/workstealing.mojo`
A work-stealing task pool, as an alternative to static fan-out.
- `def ws_parallel_for[BodyT: def(Int) -> None](body: BodyT, n: Int, workers: Int)`

## ai (layer 4) — 10 modules, 68 public declarations

### `ai/blackboard.mojo`
Blackboard: keyed agent memory shared by decision makers (ROADMAP 17.15).
- struct `Blackboard` : Sized — 9 methods
- struct `Cmp` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- aliases: `eq`, `ge`, `gt`, `is_false`, `is_set`, `is_true`, `is_unset`, `le`, `lt`, `ne`

### `ai/bt.mojo`
Behavior trees (ROADMAP 17.15).
- trait `BtHost` — 0 methods
- struct `BehaviorTree` : Sized — 16 methods
- struct `BtArity` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `BtNode` : EnumLike, __Union — 1 methods
- struct `BtState` — 0 methods
- struct `BtStatus` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- `def bt_tick[H: BtHost](tree: BehaviorTree, mut st: BtState, mut host: H, agent: Int, mut bb: Blackboard) -> BtStatus`
- aliases: `failure`, `many`, `none`, `one`, `running`, `success`

### `ai/decision.mojo`
Decision-making seam (ROADMAP 17.15): `Decider`.
- trait `Decider` — 0 methods
- struct `BtDecider` : Decider — 1 methods
- struct `Cond` — 0 methods
- struct `Fact` — 0 methods
- struct `FsmDecider` : Decider — 3 methods
- struct `Goal` — 0 methods
- struct `GoapDecider` : Decider — 3 methods
- struct `UtilityDecider` : Decider — 1 methods

### `ai/eqs.mojo`
Environment queries (EQS-style point scoring) (ROADMAP 17.15).
- struct `EnvQuery` : Sized — 10 methods

### `ai/influence.mojo`
Influence maps and team visibility / fog of war (ROADMAP 17.15).
- struct `InfluenceMap` — 11 methods
- struct `TeamVision` — 4 methods

### `ai/perception.mojo`
Perception: sight, hearing, memory (ROADMAP 17.15).
- struct `Memory` — 0 methods
- struct `Perception` — 12 methods
- struct `Sense` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 1 methods
- struct `SenseConfig` — 1 methods
- aliases: `hearing`, `sight`

### `ai/planner.mojo`
Planners: GOAP and HTN (ROADMAP 17.15).
- struct `Goap` — 2 methods
- struct `Htn` — 4 methods
- struct `HtnTask` : EnumLike, __Union — 0 methods
- struct `Op` — 2 methods

### `ai/smart_objects.mojo`
Smart objects: interaction slots with reservation (ROADMAP 17.15).
- struct `SlotState` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `SmartObjects` — 9 methods
- aliases: `free`, `occupied`, `reserved`

### `ai/steering.mojo`
Steering behaviours, flocking and formations (ROADMAP 17.15).
- struct `Flock` : Sized — 3 methods
- struct `FlockParams` — 0 methods
- struct `Formation` — 2 methods
- struct `FormationKind` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- `def arrive(pos: Vec3, vel: Vec3, target: Vec3, max_speed: Float32, slow_radius: Float32) -> Vec3`
- `def evade(pos: Vec3, vel: Vec3, threat: Vec3, threat_vel: Vec3, max_speed: Float32) -> Vec3`
- `def flee(pos: Vec3, vel: Vec3, threat: Vec3, max_speed: Float32) -> Vec3`
- `def follow_path(pos: Vec3, vel: Vec3, path: List[SIMD[.float32, 4]], look_ahead: Float32, max_speed: Float32) -> Vec3`
- `def pursue(pos: Vec3, vel: Vec3, quarry: Vec3, quarry_vel: Vec3, max_speed: Float32) -> Vec3`
- `def seek(pos: Vec3, vel: Vec3, target: Vec3, max_speed: Float32) -> Vec3`
- `def wander(pos: Vec3, vel: Vec3, mut angle: Float32, mut rng: UInt64, max_speed: Float32, dist: Float32, radius: Float32, jitter: Float32) -> Vec3`
- aliases: `column`, `line`, `wedge`

### `ai/utility.mojo`
Utility AI (ROADMAP 17.15).
- struct `Consideration` — 1 methods
- struct `Curve` : EnumLike, __Union — 1 methods
- struct `UtilityAI` — 4 methods

## physics (layer 4) — 95 modules, 564 public declarations

### `physics/actuator.mojo`
Actuators: transmission, force generation, internal dynamics.
- struct `ActDynamics` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `Actuator` — 7 methods
- struct `ActuatorBank` — 5 methods
- struct `HillParams` — 6 methods
- aliases: `direct`, `filter`, `muscle`

### `physics/adjoint.mojo`
Compile-time adjoint generation: the reverse pass emitted by `comptime`.
- `def adjoint_program[prog: List[Int], nreg: Int, nconst: Int = Int(6)](mut adj: Array[Float32, nreg], consts: Array[Float32, nconst], bits: List[Bool], bit_end: Int)`
- `def adjoint_program[prog: List[Int], nreg: Int, nconst: Int = Int(6)](mut adj: Array[Float32, nreg], consts: Array[Float32, nconst], bits: List[Bool], bit_end: Int, vals: List[Float32], val_end: Int)`
- `def concat(parts: List[List[Int]]) -> List[Int]`
- `def eval_program[prog: List[Int], nreg: Int, nconst: Int = Int(6)](mut reg: Array[Float32, nreg], consts: Array[Float32, nconst], mut bits: List[Bool])`
- `def eval_program[prog: List[Int], nreg: Int, nconst: Int = Int(6)](mut reg: Array[Float32, nreg], consts: Array[Float32, nconst], mut bits: List[Bool], mut vals: List[Float32])`
- `def marks_before(prog: List[Int], upto: Int) -> Int`
- `def op(code: Int, dst: Int, a: Int, b: Int) -> List[Int]`
- `def program_is_linear(prog: List[Int]) -> Bool`
- `def program_marks(prog: List[Int]) -> Int`
- `def program_values(prog: List[Int]) -> Int`
- `def rollout_generated(u: List[Float32], burst: Int, dt: Float32, mut grad: List[Float32], seed: Int = Int(0)) -> Tuple[Float32, Float32]`
- `def step_consts(dt: Float32) -> Array[Float32, Int(6)]`
- `def values_before(prog: List[Int], upto: Int) -> Int`
- aliases: `C_CDT1`, `C_DRAG1`, `C_DT`, `C_GDT`, `C_KDT`, `C_NEGKDT`, `NREG`, `OP_ADD`, `OP_ADDC`, `OP_MARK`, `OP_MOV`, `OP_MUL`, `OP_MULC`, `OP_SELECT`, `OP_SUB`, `R_VX`, `R_VY`, `R_X`, `R_Y`, `STEP_BITS`, `STEP_IS_LINEAR`, `STEP_PROGRAM`, `program_values_of`

### `physics/artic_batch.mojo`
Batched articulations on flat arrays (ROADMAP 17.17): the per-thread body of the GPU articulation kernel, also run on the host.
- struct `ArticBatch` — 7 methods
- `def aba_instance(model: FPtr, parent: IPtr, n: Int, state: FPtr, qdd: FPtr, ws: FPtr, gravity: Vec3)`
- `def artic_step_instance(model: FPtr, parent: IPtr, n: Int, state: FPtr, qdd: FPtr, ws: FPtr, gravity: Vec3, dt: Float32)`
- aliases: `FPtr`, `IPtr`, `MODEL_STRIDE`, `M_AXIS`, `M_COM`, `M_IDIAG`, `M_KIND`, `M_MASS`, `M_PIVOT`, `WS`, `W_AV`, `W_AW`, `W_CV`, `W_CW`, `W_D`, `W_IA`, `W_PV`, `W_PW`, `W_Q`, `W_U`, `W_UV`, `W_UW`, `W_V`, `W_W`

### `physics/body_image.mojo`
One body taken out of a scene and put back exactly (ROADMAP 17.43): what an undo step keeps of a body.
- struct `BodyImage` — 0 methods
- `def body_flags[B: Body6, BP: BroadPhase](sc: ContactScene6[B, BP], i: Int) -> Int`
- `def read_flags[B: Body6, BP: BroadPhase](sc: ContactScene6[B, BP]) -> Int`
- `def read_image[B: Body6, BP: BroadPhase](sc: ContactScene6[B, BP], i: Int, vertices: Bool = False) -> BodyImage[B]`
- `def settle_flags[B: Body6, BP: BroadPhase](mut sc: ContactScene6[B, BP], target: Int)`
- `def write_image[B: Body6, BP: BroadPhase](mut sc: ContactScene6[B, BP], id: BodyId, im: BodyImage[B], fresh: Bool = False)`
- aliases: `FLAG_BREAK`, `FLAG_BULLET`, `FLAG_CONTACT_MODEL`, `FLAG_PROPS`, `FLAG_REPORT`

### `physics/body_ref.mojo`
The component that links an ECS entity to a scene body, shared by `gameplay.runtime` and `embed.entities`.
- struct `RigidBodyRef` : ComponentType — 0 methods
- aliases: `ID`

### `physics/body_set.mojo`
Body identity (audit finding F5): `BodyId`, the `BodyMotion` constants, and `BodySet`.
- struct `BodyId` : Equatable, Writable — 2 methods
- struct `BodyMotion` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 2 methods
- struct `BodyRow` — 0 methods
- struct `BodySet` : Sized — 24 methods
- struct `CcdMode` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 2 methods
- aliases: `auto`, `bullet`, `dynamic`, `kinematic`, `off`, `removed`, `static`

### `physics/capture.mojo`
Physics capture: record what a scene did, read it back without simulating, and check a recording against a re-simulation (ROADMAP 17.80).
- struct `Capture` — 5 methods
- struct `CaptureFrame` — 1 methods
- struct `CaptureReader` — 3 methods
- `def draw_frame(f: CaptureFrame, mut q: DrawQueue[.float32], arrow: Float32 = 0.14999999999999999, life: Int = Int(0))`
- `def verify(rd: CaptureReader, start: Int, frames: Int, dt: Float32, gravity: Vec3, cfg: SolverConfig) -> Int`
- aliases: `CAPTURE_MAGIC`, `CAPTURE_VERSION`

### `physics/ccd6.mojo`
Second-stage continuous collision (audit F11, cluster 11): a pose advance that stops at the first touch, a free function over a `BodySet` view and the `ColliderSet` (for shape kinds, filters and sensors), composed by...
- struct `TickStart` — 2 methods
- `def ca_fraction[B: Body6](bset: BodySet[B], cs: ColliderSet, start: TickStart, i: Int, j: Int, h: Float32, dv: Vec3 = SIMD(Float32("0"), Float32("0"), Float32("0"), Float32("0"))) -> Real`
- `def ccd_advance[B: Body6](mut bset: BodySet[B], colliders: ColliderSet, start: TickStart, h: Float32, all_bodies: Bool = True, par: Bool = False, workers: Int = Int(0), dispatch: Dispatch = Dispatch.parallel())`
- `def ccd_advance_island[B: Body6](mut bset: BodySet[B], colliders: ColliderSet, start: TickStart, h: Float32, all_bodies: Bool, members: List[Int], mlo: Int, mhi: Int)`
- aliases: `CCD_PAR_MIN`

### `physics/chain.mojo`
Reduced-coordinate articulated chains (the Featherstone direction).
- struct `BallLimit` — 0 methods
- struct `Chain` — 34 methods
- struct `ChainLink` — 4 methods
- struct `LinkJoint` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 2 methods
- struct `SpInertia` — 2 methods
- `def read_chain[R: StateReader](mut r: R) -> Chain`
- `def write_chain[W: StateWriter](ch: Chain, mut out: W)`
- aliases: `prismatic`, `revolute`

### `physics/chain_scene.mojo`
Two-way contact between a reduced-coordinate `Chain` and the bodies of a `ContactScene6` (ROADMAP 17.51).
- `def couple_contacts[B: Body6](mut ch: Chain, mut sc: ContactScene6[B], contacts: List[Int], locals: List[SIMD[.float32, 4]], dt: Float32, mu: Float32 = Float32("0"), iters: Int = Int(8)) -> Tuple[Int, SIMD[.float32, 4]]`

### `physics/chain_shapes.mojo`
Link shapes for reduced-coordinate contact (ROADMAP 17.51).
- struct `LinkCapsule` — 0 methods
- `def resolve_shape_contacts(mut ch: Chain, world: ColliderSet, poses: List[Pose3], shapes: List[LinkCapsule], dt: Float32, self_collide: Bool = True, iters: Int = Int(8)) -> Int`

### `physics/cloth.mojo`
Cloth on an arbitrary triangle mesh (ROADMAP 17.56).
- struct `BendModel` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `ClothHit` — 0 methods
- struct `MeshCloth` : ContinuumSolver — 19 methods
- `def grid_mesh(nx: Int, nz: Int, size_x: Float32, size_z: Float32, origin: Vec3) -> Tuple[List[Float32], List[Int]]`
- aliases: `cross_edge`, `dihedral`

### `physics/cloth_air.mojo`
Cloth <-> lattice air, two-way (ROADMAP 17.61: "cloth's reaction on the LBM flow -- blocking, wake -- written back to the fluid").
- struct `ClothAir` — 3 methods
- `def lattice_corners(l: Lbm, origin: Vec3, dx: Float32, p: Vec3) -> Tuple[List[Int], List[Float32]]`
- `def lattice_momentum(l: Lbm, rho: Float32, dx: Float32, dt: Float32) -> Vec3`
- `def lattice_velocity(l: Lbm, origin: Vec3, dx: Float32, dt: Float32, p: Vec3) -> Vec3`

### `physics/cloth_air_parts.mojo`
Cloth and lattice air as `CoupledPart`s (ROADMAP 17.61).
- struct `AirPart` : CoupledPart — 8 methods
- struct `BallPart` : CoupledPart — 8 methods
- struct `ClothPart` : CoupledPart — 8 methods
- struct `GrainPart` : CoupledPart — 8 methods
- struct `SoftPart` : CoupledPart — 8 methods
- struct `StrandPart` : CoupledPart — 8 methods

### `physics/cloth_anchor.mojo`
Cloth attached to a rigid body, through `Coupler` (ROADMAP 17.61).
- struct `AnchorPart` : CoupledPart — 8 methods
- struct `ClothAnchorPart` : CoupledPart — 8 methods

### `physics/cloth_gas.mojo`
Cloth <-> 2-D grid gas, two-way (ROADMAP 17.61: cloth's reaction on the `MacFluid2` flow).
- struct `ClothGas2` — 2 methods

### `physics/collide_par.mojo`
Parallel narrowphase and contact prep (ROADMAP 17.54).
- `def narrow_parallel(mut colliders: ColliderSet, mut poses: List[Pose3], mut vels: List[SIMD[.float32, 4]], mut ci: ScratchList[Int], mut cj: ScratchList[Int], spec_dt: Float32, margin_base: Float32, mut raws: ScratchList[RawContact], mut sraws: ScratchList[RawContact], mut counts: List[Int], mut scounts: List[Int], workers: Int, dispatch: Dispatch, mut omegas: List[SIMD[.float32, 4]])`
- `def pairs_parallel[BP: BroadPhase](mut bp: BP, mut w: PairWork[BP.dim], workers: Int, dispatch: Dispatch)`
- `def prep_parallel[B: Body6](mut bset: BodySet[B], mut colliders: ColliderSet, mut cache: List[ContactConstraint], mut cidx: KeyIndex, mut raws: ScratchList[RawContact], warm: Bool, workers: Int, dispatch: Dispatch, match_scale: Float32, mut out: List[ContactConstraint])`
- aliases: `BP_PAR_MIN`, `NARROW_PAR_MIN`

### `physics/combustion.mojo`
Fire on a grid: fuel that ignites, burns and heats its neighbours (ROADMAP 17.61 fire / combustion, #95).
- struct `FireGrid` — 7 methods

### `physics/constraints.mojo`
One solver for every constraint the engine has: equality, joint limits, dry friction, and contact with friction.
- struct `ConKind` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `ConRow` — 0 methods
- struct `ConstraintSet` — 12 methods
- struct `LoopClosure` — 0 methods
- struct `RowSolver` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- `def resolve_loops(mut ch: Chain, loops: List[LoopClosure], dt: Float32, mode: RowSolver = RowSolver.direct, iters: Int = Int(20), pos_iters: Int = Int(2)) -> Real`
- aliases: `cg`, `contact`, `direct`, `equality`, `friction_loss`, `limit`, `pgs`, `tangent`

### `physics/contact6.mojo`
Contact constraints and their sequential-impulse solve (audit F11, cluster 1 + 8): the constraint record, its prep from raw collision geometry, warm starting, the soft (Box2D v3 / Solver2D) normal + Coulomb friction s...
- struct `ContactConstraint` — 0 methods
- struct `ContactEffect` : EnumLike, Equatable, __Union — 3 methods
- struct `ContactRule` : Equatable — 1 methods
- struct `KeyIndex` — 3 methods
- struct `SweepCache` — 0 methods
- `def accumulate_step_impulse[B: Body6](bset: BodySet[B], mut pairs: List[ContactConstraint], lo: Int, hi: Int, scale: Float32, h: Float32)`
- `def add_restitution_impulse[B: Body6](bset: BodySet[B], mut pairs: List[ContactConstraint], lo: Int, hi: Int)`
- `def anchor_world[B: Body6](bset: BodySet[B], i: Int, r: Vec3, o: Vec3, e: Vec3 = SIMD(Float32("0"), Float32("0"), Float32("0"), Float32("0")), toward: Vec3 = SIMD(Float32("0"), Float32("0"), Float32("0"), Float32("0"))) -> Vec3`
- `def apply_rules[B: Body6](bset: BodySet[B], rules: List[ContactRule], mut pairs: List[ContactConstraint])`
- `def cache_index(cache: List[ContactConstraint], mut idx: KeyIndex)`
- `def contact_features[B: Body6](bset: BodySet[B]) -> Int`
- `def contact_island[B: Body6](bset: BodySet[B], pr: ContactConstraint) -> Int`
- `def island_color(label: Int) -> SIMD[.float32, 4]`
- `def make_contact[B: Body6](bset: BodySet[B], colliders: ColliderSet, cache: List[ContactConstraint], cidx: KeyIndex, rc: RawContact, warm: Bool, match_scale: Float32 = Float32("1")) -> ContactConstraint`
- `def make_sensor_contact(rc: RawContact) -> ContactConstraint`
- `def prepare_into[B: Body6](mut sc: SweepCache, bset: BodySet[B], pairs: List[ContactConstraint], lo: Int, hi: Int)`
- `def prepare_sweep[B: Body6](bset: BodySet[B], pairs: List[ContactConstraint], lo: Int, hi: Int) -> SweepCache`
- `def restitution_pass[B: Body6](mut bset: BodySet[B], mut pairs: List[ContactConstraint], lo: Int, hi: Int, iters: Int, threshold: Float32 = 1)`
- `def round_core[B: Body6](bset: BodySet[B], colliders: ColliderSet, i: Int, p: Vec3, n: Vec3 = SIMD(Float32("0"), Float32("0"), Float32("0"), Float32("0")), child: Int = Int(-1)) -> Optional[SIMD[.float32, 4]]`
- `def round_reach[B: Body6](bset: BodySet[B], colliders: ColliderSet, i: Int, n: Vec3, child: Int = Int(-1)) -> Real`
- `def soft_sweep[B: Body6](mut bset: BodySet[B], mut pairs: List[ContactConstraint], lo: Int, hi: Int, h: Float32, bias_rate: Float32, mass_scale: Float32, impulse_scale: Float32, use_bias: Bool, iters: Int, mu: Float32, max_push: Float32 = Float32("4"))`
- `def soft_sweep_prepared[B: Body6](mut bset: BodySet[B], mut pairs: List[ContactConstraint], cache: SweepCache, lo: Int, hi: Int, h: Float32, bias_rate: Float32, mass_scale: Float32, impulse_scale: Float32, use_bias: Bool, iters: Int, mu: Float32, max_push: Float32 = Float32("4"))`
- `def solve_color_parallel[B: Body6, F: Int](mut bset: BodySet[B], mut pairs2: List[ContactConstraint], mut cache: SweepCache, lo: Int, hi: Int, h: Float32, bias_rate: Float32, mass_scale: Float32, impulse_scale: Float32, use_bias: Bool, mu: Float32, workers: Int = Int(0), dispatch: Dispatch = Dispatch.parallel(), max_push: Float32 = Float32("4"))`
- `def solve_contact[B: Body6, F: Int](mut bset: BodySet[B], mut pairs: List[ContactConstraint], cache: SweepCache, c: Int, h: Float32, bias_rate: Float32, mass_scale: Float32, impulse_scale: Float32, use_bias: Bool, mu: Float32, max_push: Float32 = Float32("4"))`
- `def sweep_colored[B: Body6](mut bset: BodySet[B], mut pairs: List[ContactConstraint], mut cache: SweepCache, clo: List[Int], chi: List[Int], h: Float32, bias_rate: Float32, mass_scale: Float32, impulse_scale: Float32, use_bias: Bool, iters: Int, mu: Float32, par: Bool, workers: Int = Int(0), dispatch: Dispatch = Dispatch.parallel(), max_push: Float32 = Float32("4"))`
- `def warm_start_contacts[B: Body6](mut bset: BodySet[B], pairs: List[ContactConstraint], lo: Int, hi: Int)`
- `def warm_start_prepared[B: Body6](mut bset: BodySet[B], pairs: List[ContactConstraint], cache: SweepCache, lo: Int, hi: Int)`
- aliases: `CF_BLOCK`, `CF_ELLIPTIC`, `CF_MODEL`

### `physics/continuum.mojo`
One stepping contract for continuum solvers (ROADMAP 17.55).
- trait `ContinuumSolver` — 0 methods
- struct `ContinuumHealth` — 0 methods
- struct `FemContinuum` : ContinuumSolver — 5 methods
- struct `LbmContinuum` : ContinuumSolver — 5 methods
- struct `MpmContinuum` : ContinuumSolver — 5 methods
- struct `PbfContinuum` : ContinuumSolver — 5 methods
- `def step_checked[S: ContinuumSolver](mut s: S, dt: Float32, gravity: Vec3, mut counters: Counters) -> ContinuumHealth`

### `physics/cosserat_rod.mojo`
Cosserat rods with twist: positions plus one orientation per segment (ROADMAP 17.57, the torsion degree of freedom `StrandSet` lacks; after Kugelstadt & Schoemer 2016, "Position and orientation based Cosserat rods").
- struct `CosseratRod` — 8 methods

### `physics/coupler.mojo`
Partitioned coupling of two solvers: schedule, substeps, conservation check (ROADMAP 17.61).
- trait `CoupledPart` — 0 methods
- struct `Both` : CoupledPart — 8 methods
- struct `Coupler` — 3 methods
- struct `Exchange` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 1 methods
- `def read_reals[R: StateReader](mut r: R) -> List[Float32]`
- `def write_reals[W: StateWriter](mut w: W, d: List[Float32])`
- aliases: `held`, `interpolated`, `iterated`

### `physics/coupling.mojo`
Continuum <-> rigid coupling ports and the coupled tick (ROADMAP 17.55).
- trait `CouplingPort` — 0 methods
- struct `Both` : ContinuumSolver — 5 methods
- struct `BothPorts` : CouplingPort — 2 methods
- struct `OneWay` : CouplingPort — 2 methods
- `def couple_step[P: CouplingPort, B: Body6](mut scene: ContactScene6[B], mut port: P, mut s: P.S, dt: Float32, gravity: Vec3, cfg: SolverConfig, mut counters: Counters) -> ContinuumHealth`
- aliases: `S`

### `physics/diffrigid.mojo`
Differentiable RIGID contact — the part of differentiable simulation that is actually hard.
- struct `RigidState` — 0 methods
- `def rollout_rigid[F: Field](vx0: F, vy0: F, y0: F, steps: Int, dt: Float32, restitution: Float32) -> RigidState[F]`
- `def rollout_soft[F: Field](vx0: F, vy0: F, y0: F, steps: Int, dt: Float32, k: Float32, c: Float32) -> RigidState[F]`

### `physics/diffsim.mojo`
Differentiable simulation: a Field-generic rollout you can take d/dθ of.
- struct `DiffState2` — 0 methods
- `def rollout2[F: Field](vx0: F, vy0: F, y0: Float32, steps: Int, dt: Float32) -> DiffState2[F]`
- `def rollout_ctrl[F: Field](u: List[F], burst: Int, dt: Float32) -> DiffState2[F]`
- `def rollout_ctrl_adjoint(u: List[Float32], burst: Int, dt: Float32, mut grad: List[Float32]) -> Real`

### `physics/diffsolver.mojo`
Differentiable, batchable rigid contact solver -- the differentiable subset of `ContactScene6` (ROADMAP 17.20) and its many-worlds layout (17.18).
- struct `DiffBody` — 12 methods
- struct `DiffContact` — 0 methods
- struct `DiffJoint` — 0 methods
- struct `DiffPlane` — 0 methods
- struct `DiffWorld` — 8 methods
- `def length3(v: Vec3) -> Real`
- `def step_worlds_parallel[W: Int](mut worlds: List[DiffWorld[BatchReal[W]]], dt: Float32, frames: Int, workers: Int = Int(0), dispatch: Dispatch = Dispatch.parallel())`
- aliases: `LANDING_SLOP`

### `physics/fem.mojo`
Co-rotational linear tetrahedral FEM — a continuum next to the mass-spring lattice.
- struct `FemBody` — 19 methods
- struct `FemImplicitOp` : LinearOperator — 5 methods
- struct `FemSolver` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `Tet` — 0 methods
- `def det3(m: Mat3) -> Real`
- `def fem_from_tetmesh(mut b: FemBody, m: TetMesh, density: Float32)`
- `def make_beam(mut b: FemBody, nx: Int, ny: Int, nz: Int, h: Float32, mass_per_node: Float32)`
- `def polar_rotation(f: Mat3) -> Mat3`
- aliases: `cg`, `cholesky`, `pcg_ic0`

### `physics/fem_material.mojo`
Constitutive models for tetrahedral FEM (ROADMAP 17.58).
- trait `Material` — 0 methods
- struct `Corotational` : Material — 2 methods
- struct `NhImplicitOp` : LinearOperator — 4 methods
- struct `StVK` : Material — 2 methods
- struct `StableNeoHookean` : Material — 2 methods
- `def cofactor(f: Mat3) -> Mat3`
- `def deformation_gradient(body: FemBody, t: Int) -> Mat3`
- `def inverted_count(body: FemBody) -> Int`
- `def material_forces[M: Material](body: FemBody, mut fx: List[Float32], mut fy: List[Float32], mut fz: List[Float32])`
- `def nh_dpk1(f: Mat3, df: Mat3, mu: Float32, lam: Float32) -> Mat3`
- `def nh_forces_averaged(body: FemBody, mut fx: List[Float32], mut fy: List[Float32], mut fz: List[Float32])`
- `def step_implicit_nh(mut body: FemBody, dt: Float32, gravity: Vec3, floor_y: Float32 = -1.0E+30, tol: Float32 = 1.0E-4, max_iters: Int = Int(0)) -> CgResult`
- `def step_material[M: Material](mut body: FemBody, dt: Float32, gravity: Vec3, floor_y: Float32 = -1.0E+30)`
- `def step_nh_averaged(mut body: FemBody, dt: Float32, gravity: Vec3, floor_y: Float32 = -1.0E+30)`
- `def step_vbd_nh(mut body: FemBody, dt: Float32, gravity: Vec3, iters: Int = Int(20), floor_y: Float32 = -1.0E+30)`

### `physics/fem_pd.mojo`
Projective dynamics for tetrahedral bodies (ROADMAP 17.58, a solver variant; Bouaziz et al.
- struct `FemPd` — 1 methods

### `physics/fem_scene.mojo`
FEM bodies in the rigid scene (ROADMAP 17.58): `FemContactPort` couples an `FemContinuum` to a `ContactScene6` through the 17.55 contract (`couple_step(scene, port, fem, ...)`).
- struct `FemContactPort` : CouplingPort — 2 methods
- `def fem_coupled_step[B: Body6](mut scene: ContactScene6[B], mut port: FemContactPort, mut fem: FemContinuum, dt: Float32, gravity: Vec3, cfg: SolverConfig, mut counters: Counters, substeps: Int = Int(16))`
- `def point_contact[B: Body6](scene: ContactScene6[B], b: Int, x: Vec3, x_prev: Vec3, r: Float32, dt: Float32) -> Tuple[Bool, SIMD[.float32, 4], SIMD[.float32, 4]]`
- aliases: `S`

### `physics/fem_visco.mojo`
Viscoelastic tetrahedral FEM: one Maxwell branch on the first Piola stress (ROADMAP 17.58, #93).
- struct `ViscoState` — 1 methods
- `def step_visco[M: Material](mut st: ViscoState, mut body: FemBody, dt: Float32, gravity: Vec3, floor_y: Float32 = -1.0E+30)`
- `def visco_forces[M: Material](mut st: ViscoState, body: FemBody, dt: Float32, mut fx: List[Float32], mut fy: List[Float32], mut fz: List[Float32])`

### `physics/fields.mojo`
Force fields and water volumes (ROADMAP 17.27 / 17.28).
- struct `ForceField` : EnumLike, __Union — 0 methods
- struct `WaterVolume` — 0 methods
- struct `WindGrid` — 3 methods
- `def apply_buoyancy[B: Body6](mut sc: ContactScene6[B], waters: List[WaterVolume], gravity: Vec3, dt: Float32, samples: Int = Int(8))`
- `def apply_fields[B: Body6](mut sc: ContactScene6[B], fields: List[ForceField], grids: List[WindGrid], gravity: Vec3, dt: Float32)`
- `def box_submerged_exact(c: Vec3, half: Vec3, surface: Float32) -> Tuple[Float32, SIMD[.float32, 4]]`
- `def box_submerged_sampled[B: Body6](body: B, half: Vec3, surface: Float32, samples: Int) -> Tuple[Float32, SIMD[.float32, 4]]`
- `def sphere_submerged(c: Vec3, r: Float32, surface: Float32) -> Tuple[Float32, SIMD[.float32, 4]]`

### `physics/flip.mojo`
FLIP free-surface water on a 2-D MAC grid with walls (ROADMAP 17.60; Zhu & Bridson 2005).
- struct `FlipWater2` — 6 methods

### `physics/flip_apic.mojo`
APIC transfers for `FlipWater2` (ROADMAP 17.60; Jiang et al.
- struct `ApicState` — 0 methods
- `def apic_step(mut w: FlipWater2, mut st: ApicState, dt: Float32)`

### `physics/flip_diffuse.mojo`
Spray, foam and bubbles for the FLIP water (ROADMAP 17.60; after Ihmsen et al.
- struct `DiffuseKind` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `DiffuseParticles` — 4 methods
- aliases: `bubble`, `foam`, `spray`

### `physics/flip_water.mojo`
FLIP free-surface water on a MAC grid with walls, in D = 2 or 3 dimensions, with rigid bodies in it (ROADMAP 17.60, 17.97; Zhu & Bridson 2005; Batty, Bertails & Bridson 2007).
- trait `FluidSolids` — 0 methods
- struct `FlipWater` — 7 methods
- struct `FluidBody` — 5 methods
- struct `NoSolids` : FluidSolids — 4 methods
- aliases: `FlipWater3`

### `physics/floating.mojo`
A floating base: six unconstrained degrees of freedom at the root.
- struct `FloatingChain` — 11 methods
- `def read_floating[R: StateReader](mut r: R) -> FloatingChain`
- `def write_floating[W: StateWriter](fc: FloatingChain, mut out: W)`

### `physics/fracture.mojo`
Destruction and fracture in the production solver (ROADMAP 17.5).
- struct `FractureEvent` : EnumLike, __Union — 4 methods
- struct `FractureSet` — 15 methods
- struct `ImpactRule` — 1 methods
- `def debris_config() -> SolverConfig`
- `def read_fracture[R: StateReader](mut r: R) -> FractureSet`
- `def write_fracture[W: StateWriter](fs: FractureSet, mut out: W)`

### `physics/fsi.mojo`
LBM <-> rigid body coupling (ROADMAP 17.59).
- struct `LbmCoupler` — 5 methods
- struct `LbmSpherePort` : CouplingPort — 4 methods
- `def lbm_continuum_read[R: StateReader](mut s: LbmContinuum, mut r: R)`
- `def lbm_continuum_write[W: StateWriter](s: LbmContinuum, mut w: W)`
- `def lbm_read[R: StateReader](mut l: Lbm, mut r: R)`
- `def lbm_write[W: StateWriter](l: Lbm, mut w: W)`
- `def sphere_drive(pos: Vec3, vel: Vec3, omega: Vec3, origin: Vec3, dx: Float32, dt: Float32) -> Tuple[SIMD[.float32, 4], SIMD[.float32, 4], SIMD[.float32, 4]]`
- `def sphere_load(obj_f: Vec3, obj_t: Vec3, rho: Float32, dx: Float32, dt: Float32, radius: Float32, gravity: Vec3) -> Tuple[SIMD[.float32, 4], SIMD[.float32, 4]]`
- `def sphere_port_read[R: StateReader](mut p: LbmSpherePort, mut r: R)`
- `def sphere_port_write[W: StateWriter](p: LbmSpherePort, mut w: W)`
- aliases: `S`

### `physics/gpu_artic.mojo`
GPU articulations (ROADMAP 17.17): `ArticBatch` instances stepped on the device, one thread per instance.
- struct `GpuArticBatch` — 3 methods
- `def artic_step_kernel(model: FPtr, parent: IPtr, n: Int32, state: FPtr, qdd: FPtr, ws: FPtr, count: Int32, gx: Float32, gy: Float32, gz: Float32, dt: Float32, steps: Int32)`

### `physics/gpu_cloth.mojo`
GPU XPBD cloth prototype: the engine's first GPU-resident physics.
- struct `ClothState` — 0 methods
- struct `GpuClothTiming` — 1 methods
- `def apply_kernel[LT: TensorLayout](px: TileTensor[.float32, LT, MutAnyOrigin], py: TileTensor[.float32, LT, MutAnyOrigin], pz: TileTensor[.float32, LT, MutAnyOrigin], dx: TileTensor[.float32, LT, MutAnyOrigin], dy: TileTensor[.float32, LT, MutAnyOrigin], dz: TileTensor[.float32, LT, MutAnyOrigin], n: Int32)`
- `def cpu_cloth_run[W: Int, H: Int](steps: Int, iters: Int, dt: Float32, rest: Float32, self_thickness: Float32 = Float32("0")) -> ClothState`
- `def finalize_kernel[LT: TensorLayout](x: TileTensor[.float32, LT, MutAnyOrigin], y: TileTensor[.float32, LT, MutAnyOrigin], z: TileTensor[.float32, LT, MutAnyOrigin], px: TileTensor[.float32, LT, MutAnyOrigin], py: TileTensor[.float32, LT, MutAnyOrigin], pz: TileTensor[.float32, LT, MutAnyOrigin], vx: TileTensor[.float32, LT, MutAnyOrigin], vy: TileTensor[.float32, LT, MutAnyOrigin], vz: TileTensor[.float32, LT, MutAnyOrigin], n: Int32, inv_dt: Float32)`
- `def gpu_cloth_run_ctx[W: Int, H: Int](mut ctx: DeviceContext, steps: Int, iters: Int, dt: Float32, rest: Float32) -> ClothState`
- `def gpu_cloth_run_ctx_timed[W: Int, H: Int](mut ctx: DeviceContext, steps: Int, iters: Int, dt: Float32, rest: Float32, readback_every: Int, mut timing: GpuClothTiming) -> ClothState`
- `def init_grid[W: Int, H: Int](mut s: ClothState, rest: Float32)`
- `def jacobi_kernel[LT: TensorLayout](px: TileTensor[.float32, LT, MutAnyOrigin], py: TileTensor[.float32, LT, MutAnyOrigin], pz: TileTensor[.float32, LT, MutAnyOrigin], w: TileTensor[.float32, LT, MutAnyOrigin], dx: TileTensor[.float32, LT, MutAnyOrigin], dy: TileTensor[.float32, LT, MutAnyOrigin], dz: TileTensor[.float32, LT, MutAnyOrigin], grid_w: Int32, grid_h: Int32, rest: Float32)`
- `def predict_kernel[LT: TensorLayout](x: TileTensor[.float32, LT, MutAnyOrigin], y: TileTensor[.float32, LT, MutAnyOrigin], z: TileTensor[.float32, LT, MutAnyOrigin], vy: TileTensor[.float32, LT, MutAnyOrigin], px: TileTensor[.float32, LT, MutAnyOrigin], py: TileTensor[.float32, LT, MutAnyOrigin], pz: TileTensor[.float32, LT, MutAnyOrigin], vx: TileTensor[.float32, LT, MutAnyOrigin], vz: TileTensor[.float32, LT, MutAnyOrigin], w: TileTensor[.float32, LT, MutAnyOrigin], n: Int32, dt: Float32)`
- aliases: `dtype`

### `physics/gpu_contact.mojo`
GPU contact solver: the graph-coloured sweep of `ContactScene6` on a device (ROADMAP 17.17).
- struct `GpuContactSolver` — 1 methods
- `def gravity_kernel[LT: TensorLayout](b: TileTensor[.float32, LT, MutAnyOrigin], n: Int32, h: Float32, gx: Float32, gy: Float32, gz: Float32)`
- `def integrate_kernel[LT: TensorLayout](b: TileTensor[.float32, LT, MutAnyOrigin], n: Int32, h: Float32)`
- `def solve_kernel[LT: TensorLayout, LC: TensorLayout](b: TileTensor[.float32, LT, MutAnyOrigin], c: TileTensor[.float32, LC, MutAnyOrigin], lo: Int32, count: Int32, h: Float32, bias_rate: Float32, mass_scale: Float32, impulse_scale: Float32, use_bias: Int32)`
- `def warm_kernel[LT: TensorLayout, LC: TensorLayout](b: TileTensor[.float32, LT, MutAnyOrigin], c: TileTensor[.float32, LC, MutAnyOrigin], lo: Int32, count: Int32)`
- aliases: `dtype`

### `physics/integrator6.mojo`
Free-rotation integrator seam: how to advance a tumbling rigid body.
- trait `SpinIntegrator` — 0 methods
- struct `EulerSpin` : SpinIntegrator — 1 methods
- struct `LgvciSpin` : SpinIntegrator — 1 methods
- struct `MidpointSpin` : SpinIntegrator — 1 methods
- struct `Rk2Spin` : SpinIntegrator — 1 methods
- `def run_spin[I: SpinIntegrator](var pose: Motor3, var wb: Vec3, inertia: Inertia3, dt: Float32, steps: Int) -> Tuple[Motor3, SIMD[.float32, 4]]`
- `def spin_energy(wb: Vec3, inertia: Inertia3) -> Real`
- `def spin_momentum_world(pose: Motor3, wb: Vec3, inertia: Inertia3) -> Vec3`

### `physics/island_work.mojo`
`IslandWork`: a step's contacts grouped by island, for the island-parallel and tiered solves (ROADMAP 17.100 item 6).
- struct `IslandWork` — 1 methods

### `physics/islands.mojo`
Islands, sleep and wake (audit F11, cluster 10): union-find over the constraint graph, the island-wide wake rule, the per-body still timers that put a whole island to sleep together.
- `def find_root(parent: Span[Int, MutUnsafeUntrackedOrigin], i: Int) -> Int`
- `def island_count[B: Body6](bset: BodySet[B]) -> Int`
- `def island_labels[B: Body6](bset: BodySet[B]) -> List[Int]`
- `def refresh_islands[B: Body6](mut bset: BodySet[B], edges: Span[Int, MutUnsafeUntrackedOrigin], n_contacts: Int, mut scratch: FrameArena)`
- `def update_sleep[B: Body6](mut bset: BodySet[B], dt: Float32, cfg: SolverConfig, mut scratch: FrameArena)`
- `def wake_if_kinematic_moving[B: Body6](mut bset: BodySet[B], ka: Int, kb: Int)`
- `def wake_island[B: Body6](mut bset: BodySet[B], i: Int)`
- `def wake_islands[B: Body6](mut bset: BodySet[B], idx: List[Int])`

### `physics/joint_ext.mojo`
Joint limits, motors and springs; the slider, cone-twist and rope kinds (ROADMAP 17.47).
- struct `D6Axis` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 2 methods
- struct `JointExt` — 4 methods
- struct `JointRow` — 0 methods
- struct `MotorMode` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 2 methods
- `def count_springs[B: Body6](bset: BodySet[B], joints: List[Joint6], ext: List[JointExt], mut at_body: List[Int], mut meet: List[Int])`
- `def d6_coords[B: Body6](bset: BodySet[B], jt: Joint6, ex: JointExt) -> Tuple[SIMD[.float32, 4], SIMD[.float32, 4]]`
- `def d6_solve[B: Body6](mut bset: BodySet[B], jt: Joint6, mut ex: JointExt, h: Float32, bias_rate: Float32, ms: Float32, isc: Float32, use_bias: Bool)`
- `def ext_impulse[B: Body6](bset: BodySet[B], jt: Joint6, ex: JointExt) -> Tuple[SIMD[.float32, 4], SIMD[.float32, 4]]`
- `def ext_sweep[B: Body6](mut bset: BodySet[B], mut joints: List[Joint6], mut ext: List[JointExt], meet: List[Int], h: Float32, bias_rate: Float32, ms: Float32, isc: Float32, use_bias: Bool, iters: Int, island_filter: Int)`
- `def joint_coordinate[B: Body6](bset: BodySet[B], jt: Joint6, ex: JointExt) -> Real`
- `def sample_ext_loads[B: Body6](bset: BodySet[B], joints: List[Joint6], ext: List[JointExt], h: Float32, mut peak_force: List[Float32], mut peak_torque: List[Float32])`
- `def slider_lock[B: Body6](mut bset: BodySet[B], mut jt: Joint6, ex: JointExt, h: Float32, bias_rate: Float32, ms: Float32, isc: Float32, use_bias: Bool)`
- `def warm_start_ext[B: Body6](mut bset: BodySet[B], joints: List[Joint6], ext: List[JointExt], island_filter: Int)`
- aliases: `D6_ALL_LOCKED`, `free`, `limited`, `locked`, `off`, `position`, `velocity`

### `physics/joints6.mojo`
Two-body joints for the soft substep solver (audit F11, cluster 4): `Joint6` (ball / distance / hinge equality constraints), the scalar axis solve, the sweep, and warm starting -- free functions over a `BodySet` view...
- struct `AngularDrive` — 1 methods
- struct `Joint6` — 12 methods
- struct `JointKind` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 2 methods
- `def check_breaks(mut joints: List[Joint6], break_force: List[Float32], break_torque: List[Float32], mut peak_force: List[Float32], mut peak_torque: List[Float32], mut broken: List[Int])`
- `def drive_error(qa: Quat, qb: Quat, target: Quat) -> Vec3`
- `def drive_sweep[B: Body6](mut bset: BodySet[B], mut drives: List[AngularDrive], h: Float32, iters: Int)`
- `def joint_axis[B: Body6](mut bset: BodySet[B], ia: Int, ib: Int, pwa: Vec3, pwb: Vec3, e: Vec3, c: Float32, h: Float32, bias_rate: Float32, ms: Float32, isc: Float32, use_bias: Bool, acc_e: Float32, scaled: Bool = False) -> Real`
- `def joint_island[B: Body6](bset: BodySet[B], jt: Joint6) -> Int`
- `def joint_sweep[B: Body6](mut bset: BodySet[B], mut joints: List[Joint6], h: Float32, bias_rate: Float32, ms: Float32, isc: Float32, use_bias: Bool, iters: Int, island_filter: Int)`
- `def sample_loads(joints: List[Joint6], h: Float32, mut peak_force: List[Float32], mut peak_torque: List[Float32])`
- `def warm_start_drives[B: Body6](mut bset: BodySet[B], drives: List[AngularDrive])`
- `def warm_start_joints[B: Body6](mut bset: BodySet[B], joints: List[Joint6], island_filter: Int)`
- aliases: `ball`, `broken`, `cone_twist`, `d6`, `distance`, `gear`, `hinge`, `pulley`, `rope`, `slider`, `universal`, `weld`

### `physics/lod.mojo`
Physics LOD and a simulation budget (ROADMAP 17.31).
- struct `DistanceLOD` — 1 methods
- struct `SimBudget` — 2 methods

### `physics/mac_body.mojo`
Two-way drag coupling of a rigid body to the 2-D grid gas (ROADMAP 17.61).
- struct `DragBody2` — 1 methods
- `def disk_samples(radius: Float32, dx: Float32) -> Tuple[List[Float32], List[Float32]]`
- `def square_samples(half_side: Float32, dx: Float32) -> Tuple[List[Float32], List[Float32]]`

### `physics/mac_fluid.mojo`
Incompressible grid fluid on a 2-D MAC grid (ROADMAP 17.60), periodic.
- struct `MacFluid` — 19 methods
- struct `Smoke2` — 3 methods
- `def warm_start_or_zero[Op: LinearOperator](op: Op, rhs: List[Float32], mut x: List[Float32])`
- aliases: `MG`, `MacFluid2`, `Vec`

### `physics/mac_fluid3.mojo`
Incompressible grid fluid on a 3-D MAC grid, periodic, and buoyant smoke on it (ROADMAP 17.60: 3-D single-phase MAC).
- struct `Smoke3` — 2 methods
- aliases: `MacFluid3`

### `physics/mac_levelset.mojo`
Free-surface water on a 2-D MAC grid with a level set (ROADMAP 17.60: the MAC level-set free surface; Enright / Foster & Fedkiw, Gibou's ghost fluid for the surface pressure).
- struct `LevelSetWater` — 10 methods
- aliases: `LevelSetWater2`

### `physics/mac_levelset3.mojo`
Free-surface water on a 3-D MAC grid with a level set (ROADMAP 17.60: the 3-D counterpart of `physics.mac_levelset.LevelSetWater2`; Enright / Foster & Fedkiw, Gibou's ghost fluid for the surface pressure).
- aliases: `LevelSetWater3`

### `physics/mac_levelset_particles.mojo`
Particle level set volume correction for `LevelSetWater2` (ROADMAP 17.60; Enright, Fedkiw, Ferziger & Mitchell 2002).
- struct `LevelSetParticles` — 5 methods

### `physics/mac_levelset_particles3.mojo`
Particle level set volume correction for `LevelSetWater3` (ROADMAP 17.60; 3-D version of `physics.mac_levelset_particles`, after Enright et al.
- struct `LevelSetParticles3` — 5 methods

### `physics/mass_props.mojo`
Mass properties of a compound body (ROADMAP 17.44).
- struct `CompoundMass` — 0 methods
- `def child_mass(spec: CompoundSpec, k: Int, density: Float32) -> Tuple[Float32, SIMD[.float32, 4], Mat3x3]`
- `def compound_mass(spec: CompoundSpec, density: Float32) -> CompoundMass`
- `def hull_mass(verts: List[Float32], density: Float32) -> Tuple[Float32, SIMD[.float32, 4], Mat3x3]`
- `def quat_from_mat(r: Mat3x3) -> Quat`

### `physics/mpm.mojo`
MLS-MPM — the hybrid particle/grid solver, for materials the others cannot do.
- struct `MpmParticle` — 0 methods
- struct `MpmRigid` — 0 methods
- struct `MpmSolver` — 10 methods

### `physics/mpm_melt.mojo`
Melting and freezing MPM material (ROADMAP 17.61: phase change, "wax melting").
- struct `MpmMelt` — 4 methods
- `def melt_state(h: Float64, c: Float32, latent: Float32, t_melt: Float32) -> Tuple[Float32, Float32]`

### `physics/mpm_rigid.mojo`
MPM <-> rigid body two-way coupling through the grid (ROADMAP 17.59).
- struct `MpmRigidCoupler` — 1 methods
- `def mpm_rigid_read[R: StateReader](mut mpm: MpmSolver, mut r: R)`
- `def mpm_rigid_step[B: Body6](mut mpm: MpmSolver, cp: MpmRigidCoupler, mut scene: ContactScene6[B], dt: Float32, gravity: Vec3, cfg: SolverConfig)`
- `def mpm_rigid_write[W: StateWriter](mpm: MpmSolver, mut w: W)`

### `physics/multiphase.mojo`
Two (or more) immiscible liquids of different density in one SPH (ROADMAP 17.61: multiphase, "oil and water layering").
- struct `MultiphaseSph` — 6 methods

### `physics/muscle_ad.mojo`
Differentiable muscle control (ROADMAP 17.57).
- struct `ArmParams` — 0 methods
- `def arm_rollout[F: SolverField](p: ArmParams, u: List[F], q0: Float32) -> F`
- `def hill_force_f[F: SolverField](h: HillParams, a: F, l: F, v: F) -> F`

### `physics/muscle_tendon.mojo`
Musculotendon unit: a Hill fiber in series with an elastic tendon, along any path (ROADMAP 17.57).
- struct `MuscleTendon` — 6 methods

### `physics/pbf.mojo`
Position-Based Fluids (Macklin & Müller 2013) — the engine's first fluid.
- struct `PbfFluid` — 5 methods
- `def poly6(r2: Float32) -> Real`
- `def spiky_grad(r: Float32) -> Real`
- aliases: `H`

### `physics/pbf_unified.mojo`
Fluid and rigid bodies in one position-based solve (ROADMAP 17.59: PBF two-way, Macklin et al.
- struct `UnifiedPbf` — 9 methods

### `physics/resources.mojo`
Resource accounting and limits for a `ContactScene6` (ROADMAP 17.79).
- struct `Limits` — 0 methods
- struct `ResourceReport` : Writable — 2 methods
- `def body_set_bytes[B: Body6](b: BodySet[B]) -> Int`
- `def bytes_per_body[B: Body6, BP: BroadPhase](sc: ContactScene6[B, BP]) -> Int`
- `def check_room[B: Body6, BP: BroadPhase](sc: ContactScene6[B, BP], limits: Limits, bodies: Int, joints: Int = Int(0))`
- `def collider_header_bytes(c: ColliderSet) -> Int`
- `def resource_report[B: Body6, BP: BroadPhase](sc: ContactScene6[B, BP]) -> ResourceReport`
- `def shape_payload_bytes(c: ColliderSet) -> Int`

### `physics/rigid6.mojo`
Six-DOF rigid-body dynamics: quat+inertia-tensor baseline vs motor/screw.
- trait `Body6` — 0 methods
- struct `Inertia3` — 8 methods
- struct `InvInertiaW` — 3 methods
- struct `Pose6` — 0 methods
- struct `QuatBody6` : Body6 — 26 methods
- struct `ScrewBody6` : Body6 — 28 methods
- `def lgvci_rate(wb: Vec3, inertia: Inertia3, h: Float32) -> Tuple[SIMD[.float32, 4], SIMD[.float32, 4]]`
- `def placed_shape[B: Body6](field: Bool, b: B, local: List[Float32]) -> List[Float32]`
- `def placed_vertices[B: Body6](b: B, local: List[Float32]) -> List[Float32]`
- `def turns_field(q: Quat) -> Bool`
- aliases: `FIELD_TURN`

### `physics/rigid_air_part.mojo`
A rigid body with torque as a `Coupler` part (ROADMAP 17.61).
- struct `RigidPart` : CoupledPart — 9 methods

### `physics/rope.mojo`
Ropes and cables (ROADMAP 17.41).
- struct `Rope` : ContinuumSolver — 11 methods
- `def bodies_near[B: Body6, BP: BroadPhase](sc: ContactScene6[B, BP], solid: Bool) -> QueryIndex`

### `physics/rope_twist.mojo`
Torsion along a rope (ROADMAP 17.86, #101).
- struct `RopeTwist` — 7 methods

### `physics/screw.mojo`
Screw dynamics: rigid-body state as a PGA motor + velocity bivector.
- struct `ScrewBody` : ComponentType — 2 methods
- `def integrate_screw[B: StorageBackend](mut w: World[B], dt: Float32)`
- `def screw_velocity(omega: Vec3, v: Vec3) -> Screw3`
- `def step_screw(pose: Motor3, vel: Screw3, dt: Float32) -> Motor3`
- aliases: `ID`

### `physics/sediment.mojo`
Sediment: grains suspended in lattice fluid, two-way (ROADMAP 17.61: particle-fluid, "silt in suspension").
- struct `Sediment` — 7 methods

### `physics/self_collide.mojo`
Cloth self-collision: the difference between a flag and a garment.
- struct `SelfCollider` — 1 methods
- `def resolve_self_collisions(mut px: List[Float32], mut py: List[Float32], mut pz: List[Float32], w: List[Float32], width: Int, thickness: Float32, mut grid: SelfCollider) -> Int`
- aliases: `SKIP`

### `physics/sensors.mojo`
Sensors: quantities derived from simulation state, evaluated per step.
- struct `ImuReading` — 0 methods
- `def read_imu(c: Chain, link: Int, local: Vec3, qdd: List[Float32], gravity: Vec3) -> ImuReading`
- `def read_imu_batch(c: Chain, links: List[Int], locals: List[SIMD[.float32, 4]], qdd: List[Float32], gravity: Vec3) -> List[ImuReading]`
- `def read_joint_pos(c: Chain) -> List[Float32]`
- `def read_joint_torque(c: Chain, qdd: List[Float32], gravity: Vec3) -> List[Float32]`
- `def read_joint_vel(c: Chain) -> List[Float32]`
- `def read_rangefinder(c: Chain, link: Int, local: Vec3, dir_local: Vec3, plane_y: Float32, max_range: Float32 = Float32("100")) -> Real`
- `def read_touch(c: Chain, link: Int, local: Vec3, floor_y: Float32) -> Real`

### `physics/serialize.mojo`
Scene serialization: exact save/load of a `ContactScene6[QuatBody6]`.
- struct `BinReader` : StateReader — 3 methods
- struct `BinWriter` : StateWriter — 3 methods
- `def keep_bodies[BP: BroadPhase](sc: ContactScene6[QuatBody6, BP], var slots: List[Int]) -> ContactScene6[QuatBody6, BP]`
- `def scene_from_bytes[BP: BroadPhase = DbvhBroadPhase[Int(3)]](var data: List[UInt8]) -> ContactScene6[QuatBody6, BP]`
- `def scene_from_string[BP: BroadPhase = DbvhBroadPhase[Int(3)]](data: String) -> ContactScene6[QuatBody6, BP]`
- `def scene_to_bytes[BP: BroadPhase](sc: ContactScene6[QuatBody6, BP]) -> List[UInt8]`
- `def scene_to_string[BP: BroadPhase](sc: ContactScene6[QuatBody6, BP]) -> String`

### `physics/sim_cache.mojo`
Point caches: lossy, seekable per-frame point arrays (ROADMAP 17.63).
- struct `CachePlayer` : ContinuumSolver — 5 methods
- struct `PointCacheReader` — 2 methods
- struct `PointCacheWriter` — 3 methods
- aliases: `CACHE_MAGIC`, `CACHE_VERSION`, `CACHE_VERSION_PACKED`

### `physics/soft_couple.mojo`
Soft-body substep and its two-way coupling with rigid bodies (audit F11, cluster 12): XPBD lattice predict / edge solve / velocity finalize, and the particle-vs-collider pushout with sweep, Coulomb friction and the eq...
- `def soft_fric[B: Body6](bset: BodySet[B], b: Int, x0: Vec3, pv: Vec3, nw: Vec3, nrm: Vec3, h: Float32, mu: Float32) -> Vec3`
- `def softbody_pass[B: Body6](mut softs: List[SoftBody], mut bset: BodySet[B], colliders: ColliderSet, h_step: Float32, gravity: Vec3, iters: Int, ccd: Bool, back: Bool, held: List[Float32], step: Int = Int(0), mesh_lead: Float32 = Float32("0"), kin_mesh: List[Int] = List(), kin_at: List[Pose6] = List(), first: Bool = True)`
- `def surface_pass[B: Body6](mut soft: SoftBody, mut bset: BodySet[B], colliders: ColliderSet, prev: List[Float32], h: Float32, back: Bool, held: List[Float32])`
- aliases: `SOFT_LOAD_MASS`, `SOFT_LOAD_TURN`

### `physics/soft_sleep.mojo`
Soft bodies asleep (#231): the rule that puts a soft body, the rigid bodies it touches and those in contact with them to sleep together, and the one that wakes them.
- `def rest_soft_bodies[B: Body6](mut softs: List[SoftBody], mut bset: BodySet[B], colliders: ColliderSet, dt: Float32, cfg: SolverConfig, mut scratch: FrameArena)`
- `def wake_soft_bodies[B: Body6](mut softs: List[SoftBody], mut bset: BodySet[B], colliders: ColliderSet, dt: Float32)`
- `def wake_soft_body[B: Body6](mut soft: SoftBody, mut bset: BodySet[B])`

### `physics/soft_water.mojo`
Soft bodies and cloth in still water (ROADMAP 17.59): the analytic `WaterVolume` of `physics.fields` (a horizontal surface, a footprint, a density), applied to particles instead of rigid shapes.
- `def cloth_water(mut c: MeshCloth, waters: List[WaterVolume], gravity: Vec3, dt: Float32, density: Float32, thickness: Float32, cd: Float32 = 1.2)`
- `def soft_water(mut sb: SoftBody, waters: List[WaterVolume], gravity: Vec3, dt: Float32, volume: Float32)`

### `physics/softbody.mojo`
Volumetric XPBD soft bodies for the 6-DOF scene (SOTA capability #9).
- struct `SEdge` — 0 methods
- struct `SFace` — 0 methods
- struct `SP` — 0 methods
- struct `SoftBody` : ContinuumSolver — 17 methods

### `physics/solver6.mojo`
6-DOF contact solving: `ContactManifold` points -> sequential impulses.
- struct `ContactReport` — 0 methods
- struct `ContactScene6` : WalkScene — 135 methods
- struct `ForceMode` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `StatePick` — 0 methods
- `def read_state[R: StateReader, BP: BroadPhase](mut sc: ContactScene6[QuatBody6, BP], mut r: R)`
- `def write_state[W: StateWriter, BP: BroadPhase](sc: ContactScene6[QuatBody6, BP], mut out: W)`
- `def write_state_of[W: StateWriter, BP: BroadPhase](sc: ContactScene6[QuatBody6, BP], pick: StatePick, mut out: W)`
- aliases: `Dim`, `acceleration`, `force`, `impulse`, `velocity_change`

### `physics/solver_config.mojo`
Solver tuning knobs, collected into one struct (audit finding F19).
- struct `ConeModel` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `ContactSolve` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `ImpulseEstimate` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `SolverConfig` — 1 methods
- struct `UnitScale` — 1 methods
- aliases: `MASS_RATIO_DEFAULT`, `block`, `elliptic`, `last_substep`, `per_point`, `pyramidal`, `substep_sum`

### `physics/sph.mojo`
Weakly-compressible SPH — the force-based fluid, next to PBF's projection.
- struct `BoundaryParticles` — 2 methods
- `def box_floor_boundary(lo: Vec3, hi: Vec3, spacing: Float32, rho0: Float32) -> BoundaryParticles`
- `def sph_step(mut f: PbfFluid, dt: Float32, gravity: Vec3)`
- `def sph_step_boundary(mut f: PbfFluid, bnd: BoundaryParticles, dt: Float32, gravity: Vec3)`
- `def visc_lap(r: Float32) -> Real`

### `physics/sph_rigid.mojo`
SPH <-> rigid body two-way coupling (ROADMAP 17.59), after Akinci et al.
- struct `SphRigidCoupler` — 4 methods
- `def sph_rigid_read[R: StateReader](mut f: PbfFluid, mut cp: SphRigidCoupler, mut r: R)`
- `def sph_rigid_step[B: Body6](mut f: PbfFluid, bnd: BoundaryParticles, mut cp: SphRigidCoupler, mut scene: ContactScene6[B], dt: Float32, gravity: Vec3, cfg: SolverConfig)`
- `def sph_rigid_write[W: StateWriter](f: PbfFluid, cp: SphRigidCoupler, mut w: W)`

### `physics/state_io.mojo`
Trait seam between a solver's snapshot (`physics.solver6.write_state`/ `read_state` -- audit F5/F20) and the on-disk format (`physics.serialize`).
- trait `StateReader` — 0 methods
- trait `StateWriter` — 0 methods
- `def f64_bits(x: Float64) -> Int`
- `def f64_from_bits(i: Int) -> Float64`

### `physics/strand.mojo`
Hair / fur strands: Follow-The-Leader with bending (ROADMAP 17.57).
- struct `StrandCapsule` — 0 methods
- struct `StrandSet` — 9 methods
- struct `StrandSphere` — 0 methods

### `physics/strand_air.mojo`
Hair strands <-> lattice air, two-way (ROADMAP 17.61: strands' reaction on the LBM flow).
- struct `StrandAir` — 3 methods

### `physics/strand_ext.mojo`
Strand extensions (ROADMAP 17.57): snapshots, scene collision, strand- strand interaction and guide-hair interpolation for a `StrandSet`.
- `def interpolate_strand(guides: List[List[SIMD[.float32, 4]]], weights: List[Float32], root: Vec3) -> List[SIMD[.float32, 4]]`
- `def strands_collide[B: Body6](mut s: StrandSet, scene: ContactScene6[B], dt: Float32, mu: Float32 = 0.29999999999999999) -> Int`
- `def strands_interact(mut s: StrandSet, cell: Float32, k: Float32)`
- `def strands_read[R: StateReader](mut s: StrandSet, mut r: R)`
- `def strands_write[W: StateWriter](s: StrandSet, mut w: W)`

### `physics/strand_gas.mojo`
Hair strands <-> 2-D grid gas, two-way (ROADMAP 17.61: strands' reaction on the `MacFluid2` flow).
- struct `StrandGas2` — 2 methods

### `physics/tendon.mojo`
Tendons: one tension acting on many joints at once.
- struct `FixedTendon` — 4 methods
- struct `SpatialTendon` — 6 methods
- struct `TendonSite` — 0 methods
- struct `WrapSphere` — 2 methods

### `physics/thermal.mojo`
Heat conduction on two discretisations, and thermal expansion (ROADMAP 17.61).
- struct `HeatGrid` — 5 methods
- struct `HeatParticles` — 5 methods
- struct `HeatTets` — 6 methods
- aliases: `T_MAX`

### `physics/thermal_float.mojo`
Water whose density follows its temperature (ROADMAP 17.61).
- struct `HeatedWater` — 3 methods

### `physics/thermal_smoke.mojo`
A heated plate under buoyant smoke, coupled through `Coupler` (ROADMAP 17.61: "smoke rising over a heated metal plate").
- struct `HeatPlate` : CoupledPart — 8 methods
- struct `SmokeGas` : CoupledPart — 8 methods

### `physics/vbd_cloth.mojo`
VBD cloth prototype: vertex block descent on the same cloth as `gpu_cloth`.
- `def cpu_vbd_run[W: Int, H: Int](steps: Int, iters: Int, dt: Float32, rest: Float32, self_thickness: Float32 = Float32("0")) -> ClothState`
- `def gpu_vbd_run_ctx[W: Int, H: Int](mut ctx: DeviceContext, steps: Int, iters: Int, dt: Float32, rest: Float32) -> ClothState`
- `def vbd_finalize_kernel[LT: TensorLayout](x: TileTensor[.float32, LT, MutAnyOrigin], y: TileTensor[.float32, LT, MutAnyOrigin], z: TileTensor[.float32, LT, MutAnyOrigin], ox: TileTensor[.float32, LT, MutAnyOrigin], oy: TileTensor[.float32, LT, MutAnyOrigin], oz: TileTensor[.float32, LT, MutAnyOrigin], vx: TileTensor[.float32, LT, MutAnyOrigin], vy: TileTensor[.float32, LT, MutAnyOrigin], vz: TileTensor[.float32, LT, MutAnyOrigin], n: Int32, inv_dt: Float32)`
- `def vbd_predict_kernel[LT: TensorLayout](x: TileTensor[.float32, LT, MutAnyOrigin], y: TileTensor[.float32, LT, MutAnyOrigin], z: TileTensor[.float32, LT, MutAnyOrigin], vx: TileTensor[.float32, LT, MutAnyOrigin], vy: TileTensor[.float32, LT, MutAnyOrigin], vz: TileTensor[.float32, LT, MutAnyOrigin], tx: TileTensor[.float32, LT, MutAnyOrigin], ty: TileTensor[.float32, LT, MutAnyOrigin], tz: TileTensor[.float32, LT, MutAnyOrigin], ox: TileTensor[.float32, LT, MutAnyOrigin], oy: TileTensor[.float32, LT, MutAnyOrigin], oz: TileTensor[.float32, LT, MutAnyOrigin], w: TileTensor[.float32, LT, MutAnyOrigin], n: Int32, dt: Float32)`
- `def vbd_solve_kernel[LT: TensorLayout](x: TileTensor[.float32, LT, MutAnyOrigin], y: TileTensor[.float32, LT, MutAnyOrigin], z: TileTensor[.float32, LT, MutAnyOrigin], tx: TileTensor[.float32, LT, MutAnyOrigin], ty: TileTensor[.float32, LT, MutAnyOrigin], tz: TileTensor[.float32, LT, MutAnyOrigin], w: TileTensor[.float32, LT, MutAnyOrigin], grid_w: Int32, grid_h: Int32, rest: Float32, mh2: Float32, color: Int32)`
- aliases: `dtype`

### `physics/water.mojo`
Water surfaces and floating bodies on them (ROADMAP 17.60).
- trait `WaterSurface` — 0 methods
- struct `FftOcean` : WaterSurface — 9 methods
- struct `FlatWater` : WaterSurface — 2 methods
- struct `GerstnerWater` : WaterSurface — 4 methods
- struct `GerstnerWave` — 0 methods
- struct `ShallowWaterFV` : WaterSurface — 6 methods
- struct `ShallowWaterGrid` : WaterSurface — 7 methods
- `def apply_buoyancy_surface[W: WaterSurface, B: Body6](mut sc: ContactScene6[B], waters: List[WaterVolume], water: W, t: Float32, gravity: Vec3, dt: Float32, samples: Int = Int(8))`
- `def float_body[W: WaterSurface, B: Body6](mut sc: ContactScene6[B], id: BodyId, half: Vec3, water: W, t: Float32, density: Float32, gravity: Vec3, drag: Float32 = 1, samples: Int = Int(4)) -> Real`

## physics2d (layer 4) — 25 modules, 320 public declarations

### `physics2d/capsule3.mojo`
A 3D capsule seen from a plane (ROADMAP 17.107): its shadow, its cross-section, and the part of a line that is inside it.
- `def capsule_chord(s: Shape3, x: Vec3, n: Vec3) -> Optional[SIMD[.float32, 2]]`
- `def capsule_section(s: Shape3, axis: Vec3, z: Float32) -> Poly2`
- `def capsule_shadow(s: Shape3, axis: Vec3) -> Poly2`

### `physics2d/collide2d.mojo`
2D contact manifolds (ROADMAP 17.106): circle, capsule and convex polygon pairs, all as rounded convex polygons (`shape2d.Poly2`).
- struct `CPoint2` — 0 methods
- struct `Manifold2` — 3 methods
- `def collide(a: Poly2, b: Poly2, speculative: Float32) -> Manifold2`
- `def collide_circles(a: Poly2, b: Poly2, speculative: Float32) -> Manifold2`
- `def collide_face(a: Vec2, b: Vec2, body: Poly2, speculative: Float32) -> Manifold2`
- `def collide_poly_circle(p: Poly2, c: Poly2, speculative: Float32) -> Manifold2`
- `def collide_polygons(a: Poly2, b: Poly2, speculative: Float32) -> Manifold2`
- aliases: `LINEAR_SLOP`, `SPECULATIVE`

### `physics2d/collide3d.mojo`
Contacts and casts of the 3D shapes (`shape3d`), the 3D side of `collide2d` and `distance2d` (ROADMAP 17.107).
- `def cast3(a: Shape3, d: Vec3, b: Shape3) -> Optional[Float32]`
- `def collide3(a: Shape3, b: Shape3, spec: Float32, last: Optional[LastCorners] = None) -> ContactManifold[Int(3)]`

### `physics2d/collide_ground.mojo`
Contacts and casts of a ball, box, capsule or hull with a triangle mesh or a height field (`ground3`, ROADMAP 17.107).
- struct `GroundTouch` — 0 methods
- `def cast_ground(s: Shape3, d: Vec3, ground: Shape3) -> Optional[Float32]`
- `def cast_onto[leaves: Bool](s: Shape3, d: Vec3, ground: Shape3) -> Optional[Cast3]`
- `def collide_ground(a: Shape3, b: Shape3, spec: Float32) -> ContactManifold[Int(3)]`
- `def over_ground(s: Shape3, ground: Shape3) -> Bool`
- `def touch_ground(s: Shape3, ground: Shape3, spec: Float32, mut w: GroundTouch)`
- aliases: `MAX_GROUPS`

### `physics2d/collide_hull.mojo`
Contacts and casts in which a convex polyhedron (`hull3`) takes part, with another one, a box, a capsule or a sphere (ROADMAP 17.107).
- struct `Cast3` — 0 methods
- `def against(d: Vec3) -> Vec3`
- `def cast_hull(a: Shape3, d: Vec3, b: Shape3) -> Optional[Float32]`
- `def cast_solid[leaves: Bool](a: Shape3, d: Vec3, b: Shape3) -> Optional[Cast3]`
- `def collide_hull(a: Shape3, b: Shape3, spec: Float32) -> ContactManifold[Int(3)]`
- `def gap3(a: Shape3, b: Shape3) -> ConvexDistance`
- `def hull_over(s: Shape3, p: Vec3) -> Real`
- `def hull_support(s: Shape3) -> _Cast`

### `physics2d/dim_joint.mojo`
Joints between two bodies, written over the dimension `D` (ROADMAP 17.107).
- struct `AxisDrive` — 8 methods
- struct `Joint` — 12 methods
- struct `JointBody` — 4 methods
- struct `JointDef` — 13 methods
- `def has_angle(turn: Int) -> Bool`
- `def has_travel(link: Int) -> Bool`
- `def joint_down(j: Joint[Int(3)], pa: Vec3, qa: Quat, pb: Vec3, qb: Quat, o: Vec3, u: Vec3, v: Vec3, n: Vec3) -> Tuple[Joint[Int(2)], Float32]`
- `def joint_up(full: Joint[Int(3)], start: Joint[Int(2)], now: Joint[Int(2)], sign: Float32, u: Vec3, v: Vec3, n: Vec3) -> Joint[Int(3)]`
- aliases: `B`, `Body`, `LINK_AXES`, `LINK_AXIS`, `LINK_FREE`, `LINK_LENGTH`, `LINK_POINT`, `LINK_PULLEY`, `LOCKED_ROW`, `MAX_TURN_BACK`, `NB`, `ON_PLANE`, `R`, `SHORTEST`, `TURN_AXES`, `TURN_AXIS`, `TURN_CONE`, `TURN_CROSS`, `TURN_FREE`, `TURN_GEAR`, `TURN_LOCKED`, `V`

### `physics2d/dim_math.mojo`
What depends on the dimension in the rigid-body code written over `D` (ROADMAP 17.107): the types of vectors, angular quantities and rotations, and the leaf functions on them, each a `comptime if D == 2 ...
- struct `Soft` — 1 methods
- struct `SolverAim` — 0 methods
- `def ang_accel[D: Int](ii: Float32 if (D == Int(2)) else Mat3x3, torque: BT[D], h: Float32) -> BT[D]`
- `def ang_cross[D: Int](w: BT[D], r: VT[D]) -> VT[D]`
- `def ang_finite[D: Int](w: BT[D]) -> Bool`
- `def ang_speed[D: Int](w: BT[D]) -> Real`
- `def as_vec3[D: Int](v: VT[D]) -> Vec3`
- `def bdot[D: Int](a: BT[D], b: BT[D]) -> Real`
- `def biv_recip[D: Int](inertia: BT[D]) -> BT[D]`
- `def inv_i_apply[D: Int](ii: Float32 if (D == Int(2)) else Mat3x3, b: BT[D]) -> BT[D]`
- `def inv_i_free[D: Int](ii: Float32 if (D == Int(2)) else Mat3x3, free: BT[D]) -> Float32 if (D == Int(2)) else Mat3x3`
- `def inv_i_quad[D: Int](ii: Float32 if (D == Int(2)) else Mat3x3, b: BT[D]) -> Real`
- `def inv_i_trace[D: Int](ii: Float32 if (D == Int(2)) else Mat3x3) -> Real`
- `def inv_i_zero[D: Int]() -> Float32 if (D == Int(2)) else Mat3x3`
- `def kinetic[D: Int](mass: Float32, inertia: BT[D], q: Rot2 if (D == Int(2)) else Quat, v: VT[D], w: BT[D]) -> Float64`
- `def push_both(k: Vec3, free: Vec2) -> Vec2`
- `def rebound_passes(points: Int) -> Int`
- `def rot_between[D: Int](a: Rot2 if (D == Int(2)) else Quat, b: Rot2 if (D == Int(2)) else Quat, t: Float32) -> Rot2 if (D == Int(2)) else Quat`
- `def rot_delta[D: Int](q: Rot2 if (D == Int(2)) else Quat, q0: Rot2 if (D == Int(2)) else Quat) -> Rot2 if (D == Int(2)) else Quat`
- `def rot_finite[D: Int](q: Rot2 if (D == Int(2)) else Quat) -> Bool`
- `def rot_identity[D: Int]() -> Rot2 if (D == Int(2)) else Quat`
- `def rot_integrate[D: Int](q: Rot2 if (D == Int(2)) else Quat, w: BT[D], h: Float32) -> Rot2 if (D == Int(2)) else Quat`
- `def rot_inv[D: Int](q: Rot2 if (D == Int(2)) else Quat) -> Rot2 if (D == Int(2)) else Quat`
- `def rot_log[D: Int](q: Rot2 if (D == Int(2)) else Quat) -> BT[D]`
- `def rot_mul[D: Int](a: Rot2 if (D == Int(2)) else Quat, b: Rot2 if (D == Int(2)) else Quat) -> Rot2 if (D == Int(2)) else Quat`
- `def rot_onto[D: Int](axis: VT[D]) -> Rot2 if (D == Int(2)) else Quat`
- `def rot_rotate[D: Int](q: Rot2 if (D == Int(2)) else Quat, v: VT[D]) -> VT[D]`
- `def rot_same[D: Int](a: Rot2 if (D == Int(2)) else Quat, b: Rot2 if (D == Int(2)) else Quat) -> Bool`
- `def rub_both(k: Vec3, slide: Vec2, was: Vec2, most: Vec2) -> Vec2`
- `def solve_symmetric[n: Int, W: Int](k: Array[SIMD[.float32, W], n], r: SIMD[.float32, W]) -> SIMD[.float32, W]`
- `def tangent[D: Int](n: VT[D], k: Int) -> VT[D]`
- `def turn_rate[D: Int](turn: BT[D], n: Int, h: Float32) -> BT[D]`
- `def unit_axis[D: Int](k: Int) -> VT[D]`
- `def vdot[D: Int](a: VT[D], b: VT[D]) -> Real`
- `def vfinite[D: Int](a: VT[D]) -> Bool`
- `def vlen[D: Int](a: VT[D]) -> Real`
- `def vsplat[D: Int](s: Float32) -> VT[D]`
- `def wedge[D: Int](r: VT[D], j: VT[D]) -> BT[D]`
- `def world_inv_i[D: Int](q: Rot2 if (D == Int(2)) else Quat, body: BT[D]) -> Float32 if (D == Int(2)) else Mat3x3`
- aliases: `BT`, `BivW`, `InvIT`, `PAIR_EVEN`, `PAIR_IMPACT`, `PAIR_ROUNDS`, `REBOUND_PASSES`, `RotT`, `TT`, `TanW`, `VT`

### `physics2d/dim_mixed.mojo`
Entities that each have their own dimension (ROADMAP 17.107, step 2).
- struct `DimChange` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 1 methods
- struct `EntityId` — 0 methods
- struct `Meets` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `MixedJointId` — 0 methods
- struct `MixedWorld` — 45 methods
- struct `Plane3` — 10 methods
- `def inertia_about_z(inertia_body: Vec3, q: Quat) -> Real`
- `def section_of(s: Shape3, q: Quat, z: Float32) -> Poly2`
- `def shadow_of(s: Shape3, q: Quat) -> Poly2`
- aliases: `ABOVE`, `BELOW`, `COS_QUARTER`, `EDGE_SPEED`, `MIXED_MASS_RATIO`, `RIM_GAP`, `STOOD`, `across`, `already`, `apart`, `face`, `ok`, `refused_in_use`, `refused_invalid`, `refused_joints`, `refused_locks`, `refused_native_2d`, `refused_occupied`, `refused_overlap`

### `physics2d/dim_over.mojo`
Where a 3D body lies over a 2D shape (ROADMAP 17.107).
- trait `Sheet` — 0 methods
- struct `Above` — 8 methods
- struct `OverPoint` — 0 methods
- struct `Plate` : Sheet, Support3 — 15 methods
- struct `PlateHit` — 1 methods
- `def farthest_on(s: Poly2, d: Vec2) -> Vec2`
- `def nearest_on(s: Poly2, p: Vec2) -> Vec2`
- `def plate_cast(s: Shape3, d: Vec3, ws: Poly2) -> PlateHit`
- `def plate_gap(s: Shape3, at: Vec3, ws: Poly2) -> Tuple[Float32, SIMD[.float32, 4]]`
- `def points_over[S: Sheet](s: Shape3, look: Above, sheet: S, mut out: List[OverPoint], deep: Float32 = 0.02) -> Bool`
- `def rim_count(s: Poly2) -> Int`
- `def rim_point(s: Poly2, k: Int) -> Vec2`
- `def rim_ways(s: Poly2, k: Int) -> Tuple[SIMD[.float32, 2], SIMD[.float32, 2]]`
- `def top_over(s: Shape3, look: Above, q: Vec2, height: Float32) -> Real`
- aliases: `FACE_DEPTH`, `OVER_MAX`, `RIM_SLACK`, `STEEPEST`, `one_piece`

### `physics2d/dim_query.mojo`
World queries over the dimension (ROADMAP 17.107 step 4): ray cast, shape cast, overlaps and pushes against the bodies, and in 2D the tile grid, of a `World[D]`.
- struct `Hit` — 1 methods
- struct `Push` — 0 methods
- `def cast_shape[D: Int](w: World[D], shape: Poly2 if (D == Int(2)) else Shape3, delta: VT[D], mask: UInt32 = UInt32(4294967295), ignore: Int = Int(-1), tiles: Bool = True, one_way: Bool = True) -> Hit[D]`
- `def overlap_aabb[D: Int](w: World[D], lo: VT[D], hi: VT[D], mask: UInt32 = UInt32(4294967295)) -> List[BodyId]`
- `def overlap_shape[D: Int](w: World[D], shape: Poly2 if (D == Int(2)) else Shape3, mask: UInt32 = UInt32(4294967295), ignore: Int = Int(-1)) -> List[BodyId]`
- `def overlap_tiles(w: World[Int(2)], shape: Poly2) -> List[Int]`
- `def push_out[D: Int](w: World[D], shape: Poly2 if (D == Int(2)) else Shape3, mask: UInt32 = UInt32(4294967295), ignore: Int = Int(-1), tiles: Bool = True) -> List[Push[D]]`
- `def raycast[D: Int](w: World[D], origin: VT[D], delta: VT[D], mask: UInt32 = UInt32(4294967295), ignore: Int = Int(-1), tiles: Bool = True, one_way: Bool = True) -> Hit[D]`

### `physics2d/dim_tiles.mojo`
The tile map of a plane under a 3D body, as one sheet (ROADMAP 17.107).
- struct `CellMark` — 0 methods
- struct `TileSheet` : Sheet — 15 methods
- `def fewest(pts: List[OverPoint], look: Above, most: Int) -> List[Int]`
- `def fewest_low(pts: List[OverPoint], look: Above, most: Int) -> List[Int]`
- `def near_cell(grid: TileGrid2, cell: Int, p: Vec2) -> Bool`
- aliases: `one_piece`

### `physics2d/dim_world.mojo`
One rigid-body world written over the dimension `D` (ROADMAP 17.107).
- trait `Anchored` — 0 methods
- struct `BodyId` : Equatable, Writable — 1 methods
- struct `Contact` — 0 methods
- struct `JointId` — 0 methods
- struct `Material` : Equatable — 2 methods
- struct `PairMaterial` — 0 methods
- struct `Place` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `Rebounds` — 3 methods
- struct `SolverPoint` : Anchored — 1 methods
- struct `World` — 60 methods
- `def ball_center_outside[D: Int](ball: Poly2 if (D == Int(2)) else Shape3, b: Poly2 if (D == Int(2)) else Shape3) -> Bool`
- `def ball_passes[D: Int](ball: Poly2 if (D == Int(2)) else Shape3, at: VT[D], v: VT[D], m: Manifold2 if (D == Int(2)) else ContactManifold[Int(3)], shape: Poly2 if (D == Int(2)) else Shape3, c: VT[D], vel: VT[D], spin: BT[D], dt: Float32) -> Bool`
- `def man_count[D: Int](m: Manifold2 if (D == Int(2)) else ContactManifold[Int(3)]) -> Int`
- `def man_id[D: Int](m: Manifold2 if (D == Int(2)) else ContactManifold[Int(3)], k: Int) -> UInt32`
- `def man_normal[D: Int](m: Manifold2 if (D == Int(2)) else ContactManifold[Int(3)]) -> VT[D]`
- `def man_point[D: Int](m: Manifold2 if (D == Int(2)) else ContactManifold[Int(3)], k: Int) -> VT[D]`
- `def man_sep[D: Int](m: Manifold2 if (D == Int(2)) else ContactManifold[Int(3)], k: Int) -> Real`
- `def match_points[T: Anchored, cap: Int = Int(8)](now: List[T], first: Int, count: Int, was: List[T], was_first: Int, was_count: Int) -> SIMD[.int32, cap]`
- `def rot_chord[D: Int](a: Rot2 if (D == Int(2)) else Quat, b: Rot2 if (D == Int(2)) else Quat) -> Real`
- `def shape_ball[D: Int](center: VT[D], r: Float32) -> Poly2 if (D == Int(2)) else Shape3`
- `def shape_bounds[D: Int](s: Poly2 if (D == Int(2)) else Shape3) -> Tuple[SIMD[.float32, Int(4) if (D == Int(3)) else D], SIMD[.float32, Int(4) if (D == Int(3)) else D]]`
- `def shape_cast[D: Int](a: Poly2 if (D == Int(2)) else Shape3, d: VT[D], b: Poly2 if (D == Int(2)) else Shape3) -> _SweepHit`
- `def shape_collide[D: Int](a: Poly2 if (D == Int(2)) else Shape3, b: Poly2 if (D == Int(2)) else Shape3, spec: Float32) -> Manifold2 if (D == Int(2)) else ContactManifold[Int(3)]`
- `def shape_core_arm[D: Int](s: Poly2 if (D == Int(2)) else Shape3, arm: VT[D], out_n: VT[D]) -> VT[D]`
- `def shape_core_reach[D: Int](s: Poly2 if (D == Int(2)) else Shape3, outer: Float32) -> Real`
- `def shape_inner_radius[D: Int](s: Poly2 if (D == Int(2)) else Shape3, center: VT[D]) -> Real`
- `def shape_inset[D: Int](s: Poly2 if (D == Int(2)) else Shape3, by: Float32) -> Poly2 if (D == Int(2)) else Shape3`
- `def shape_is_ground[D: Int](s: Poly2 if (D == Int(2)) else Shape3) -> Bool`
- `def shape_is_round[D: Int](s: Poly2 if (D == Int(2)) else Shape3) -> Bool`
- `def shape_mass[D: Int](s: Poly2 if (D == Int(2)) else Shape3, density: Float32) -> Tuple[Float32, SIMD[.float32, Int(4) if (D == Int(3)) else D], SIMD[.float32, Int(1) if identical(D, 2) else Int(4)]]`
- `def shape_place[D: Int](s: Poly2 if (D == Int(2)) else Shape3, origin: VT[D], q: Rot2 if (D == Int(2)) else Quat) -> Poly2 if (D == Int(2)) else Shape3`
- `def shape_turn_change[D: Int](s: Poly2 if (D == Int(2)) else Shape3, center: VT[D]) -> Real`
- `def way_along[D: Int](d: VT[D], touched: List[SIMD[.float32, Int(4) if (D == Int(3)) else D]]) -> VT[D]`
- aliases: `B`, `BRACE`, `FAR_HEAVIER`, `II`, `ISLAND_GAP`, `M`, `MANIFOLD_MAX`, `MATCH_DISTANCE`, `ManT`, `OUT_OF_REACH`, `R`, `REBOUND_SLACK`, `S`, `SAME_SIDE`, `STICK_SPEED`, `SWEEP_INSET`, `SWEEP_MIN_MOVE`, `SWEEP_MIN_TURN`, `ShapeT`, `TURN_ROUNDING`, `V`, `WAY_ROUNDING`, `move`, `nowhere`, `sleep`, `static`

### `physics2d/distance2d.mojo`
2D distance and shape cast (ROADMAP 17.106): GJK on the core polygons of two `Poly2`, then the radii; a translational cast by conservative advancement.
- struct `Cast2` — 1 methods
- struct `Distance2` — 0 methods
- `def cast(a: Poly2, delta: Vec2, b: Poly2) -> Cast2`
- `def distance(a: Poly2, b: Poly2) -> Distance2`
- aliases: `CAST_TOLERANCE`

### `physics2d/flyby.mojo`
Balls that pass a shape in the air within a tick (ROADMAP 17.107, #300).
- trait `Way` — 0 methods
- `def circle_passes(ball: Poly2, at: Vec2, v: Vec2, m: Manifold2, shape: Poly2, c: Vec2, vel: Vec2, spin: Float32, dt: Float32) -> Bool`
- `def circle_passes_tile(grid: TileGrid2, x: Int, y: Int, ball: Poly2, at: Vec2, v: Vec2, m: Manifold2, lo: Vec2, hi: Vec2, reach: Float32, one_way: Bool, dt: Float32) -> Bool`
- `def flies_past(shape: Poly2, c: Vec2, vel: Vec2, spin: Float32, at: Vec2, height: Float32, v: Vec2, comes: Float32, within: Float32, dt: Float32) -> Bool`
- `def outside(s: Poly2, p: Vec2) -> Real`
- `def stays_off[W: Way](way: W, fast: Float32, turns: Bool, within: Float32, dt: Float32) -> Bool`
- aliases: `GRAZE`, `PUSHES`

### `physics2d/gain.mojo`
A group of touching bodies ends a tick with no more kinetic energy than it had and gravity and forces gave it (ROADMAP 17.107, issue #354).
- `def join(mut parent: List[Int], a: Int, b: Int)`
- `def root(parent: List[Int], i: Int) -> Int`
- `def shrink_gain[D: Int](bodies: List[Int], given: List[Float64], parent: List[Int], mut touched: List[Bool], mut fixed: List[Bool], mut driven: List[Bool], tol: Float64, mass: List[Float32], inertia: List[SIMD[.float32, Int(1) if identical(D, 2) else Int(4)]], q0: List[Rot2 if (D == Int(2)) else Quat], mut v: List[SIMD[.float32, Int(4) if (D == Int(3)) else D]], mut w: List[SIMD[.float32, Int(1) if identical(D, 2) else Int(4)]])`
- aliases: `GAIN_SLACK`

### `physics2d/ground3.mojo`
Static level geometry of `World[3]`: a triangle mesh or a height field, and what lies across each edge of its triangles (ROADMAP 17.107).
- struct `Ground3` — 3 methods
- struct `Tri3` — 2 methods

### `physics2d/ground_section.mojo`
What a plane cuts from a triangle mesh or a height field, and the contacts of a 2D body with it (`dim_mixed`, ROADMAP 17.107).
- struct `CutPlane` — 2 methods
- struct `GroundSection` — 6 methods
- struct `Segment` — 1 methods
- `def covers(ground: Shape3, p: Vec3) -> Bool`
- `def side_left(ground: Shape3, pl: CutPlane, at: Vec3) -> Int`
- aliases: `MAX_ROWS`

### `physics2d/hull3.mojo`
Convex polyhedra for `World[3]` (ROADMAP 17.107): vertices, flat faces and edges, built once and shared by every body of that shape.
- struct `Hull3` — 0 methods
- struct `HullEdge` — 0 methods
- aliases: `HULL_INSET`, `HULL_MAX_EDGES`, `HULL_MAX_VERTICES`

### `physics2d/hull_plane.mojo`
A convex polyhedron seen from a plane (ROADMAP 17.107): the points whose hull is its shadow or its cross-section, a polygon of at most 8 corners for them, and the part of a line that is inside it.
- struct `HullChord` — 0 methods
- `def few_corners(outline: List[SIMD[.float32, 2]]) -> Poly2`
- `def hull_chord(s: Shape3, start: Vec3, along: Vec3) -> HullChord`
- `def hull_extent(s: Shape3, n: Vec3) -> Real`
- `def hull_section_points(h: Hull3, q: Quat, z: Float32) -> List[SIMD[.float32, 2]]`
- `def hull_shadow_points(h: Hull3, q: Quat) -> List[SIMD[.float32, 2]]`

### `physics2d/line3.mojo`
Two straight lines of limited length and their contact: what `collide3d` and `collide_hull` share.
- struct `Line3` — 0 methods
- `def line_line(a: Line3, b: Line3, spec: Float32) -> ContactManifold[Int(3)]`
- `def nearest_lines(a: Line3, b: Line3) -> Tuple[Float32, Float32]`
- aliases: `FACE_FIRST`

### `physics2d/motion.mojo`
How a body of `World[D]` moves.
- struct `Motion` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- aliases: `dynamic`, `kinematic`, `static`

### `physics2d/shape2d.mojo`
2D shapes for `physics2d` (ROADMAP 17.106): rotation, transform, and the three shape kinds every 2D body uses.
- struct `MassData2` — 0 methods
- struct `Poly2` — 8 methods
- struct `Rot2` — 7 methods
- struct `Xf2` — 2 methods
- `def core_arm(p: Poly2, arm: Vec2, out_n: Vec2) -> Vec2`
- `def core_reach(p: Poly2, outer: Float32) -> Real`
- `def cross2(a: Vec2, b: Vec2) -> Real`
- `def cross_sv(s: Float32, v: Vec2) -> Vec2`
- `def dot2(a: Vec2, b: Vec2) -> Real`
- `def left_perp(v: Vec2) -> Vec2`
- `def len2(v: Vec2) -> Real`
- `def mass_of(p: Poly2, density: Float32) -> MassData2`
- `def norm2(v: Vec2) -> Vec2`
- `def right_perp(v: Vec2) -> Vec2`
- aliases: `MAX_POLY`, `PI`

### `physics2d/shape3d.mojo`
The 3D shapes of `World[3]` (`dim_world`): sphere, box, capsule, convex polyhedron, and for bodies that do not fall a triangle mesh or height field (ROADMAP 17.107).
- struct `Shape3` — 14 methods
- aliases: `GroundRef`, `HullRef`

### `physics2d/spin3.mojo`
A 3D body that turns freely, for one step.
- `def rate_at(q: Quat, q0: Quat, w: Vec3, inertia: Vec3) -> Vec3`
- `def spin_on(q: Quat, q0: Quat, w: Vec3, inertia: Vec3, h: Float32) -> Quat`
- aliases: `SLACK`, `STILL`

### `physics2d/tile2d.mojo`
Tile grid collision for `physics2d` (ROADMAP 17.106).
- struct `Side` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `Tile` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 2 methods
- struct `TileGrid2` — 7 methods
- `def cells_under(grid: TileGrid2, x: Int, y: Int, body: Poly2, depth: Float32 = 0.02) -> Int`
- `def collide_tile(grid: TileGrid2, x: Int, y: Int, body: Poly2, speculative: Float32, allow_one_way: Bool, one_way_depth: Float32 = 0.02, middle: Optional[SIMD[.float32, 2]] = None, held: Int = Int(0)) -> Manifold2`
- `def covered(grid: TileGrid2, x: Int, y: Int, n: Vec2) -> Bool`
- `def flat_way(grid: TileGrid2, x: Int, y: Int, tile: Poly2, n: Vec2, under: Int) -> Int`
- `def floor_real(x: Float32) -> Real`
- `def holds(grid: TileGrid2, x: Int, y: Int, tile: Poly2, n: Vec2, under: Int) -> Bool`
- `def lowest_between(body: Poly2, left: Float32, right: Float32) -> Real`
- `def outer_corner(solid: Int) -> Optional[Tuple[SIMD[.float32, 2], SIMD[.float32, 2]]]`
- `def solid_around(right_up: Tile, left_up: Tile, left_down: Tile, right_down: Tile) -> Int`
- `def solid_for_cast(grid: TileGrid2, x: Int, y: Int, low: Float32, dy: Float32) -> Bool`
- aliases: `ALL_AROUND`, `ONE_WAY_TOLERANCE`, `down`, `empty`, `left`, `one_way`, `right`, `slope_up_left`, `slope_up_right`, `solid`, `up`

## gameplay (layer 5) — 51 modules, 364 public declarations

### `gameplay/abilities.mojo`
Abilities on top of `rules` (ROADMAP 17.70): activation conditions, cost, cooldown, targets, cancel, cues.
- struct `Abilities` — 6 methods
- struct `AbilityDef` — 0 methods
- struct `Cue` — 0 methods
- struct `CueEvent` : EnumLike, Equatable, Writable, __Union — 0 methods
- struct `Refusal` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- aliases: `blocked_tag`, `cooldown`, `cost`, `dead`, `missing_tag`, `no_target`

### `gameplay/achievements.mojo`
Achievements and stat counters as predicates on events (ROADMAP 17.73).
- struct `Achievements` — 3 methods
- aliases: `OUT_ACHIEVEMENT`

### `gameplay/aircraft.mojo`
Lifting surfaces (ROADMAP 17.74).
- struct `Wing` : ForceElement — 4 methods

### `gameplay/animator.mojo`
Animators in the runtime (ROADMAP 17.64): the `procedural.anim_state` graph assembled with the ECS world, the event channel and the physics body of an entity.
- struct `AnimEvent` — 0 methods
- struct `AnimLibrary` — 1 methods
- struct `AnimatorRef` : ComponentType — 0 methods
- struct `Animators` — 3 methods
- `def tick_animators[B: StorageBackend, Body: Body6, AID: Int](mut rt: Runtime[B, Body], mut anims: Animators, lib: AnimLibrary, dt: Float32, mut events: Channel[AnimEvent])`
- aliases: `ID`

### `gameplay/balance.mojo`
Balance quantities for physical characters (ROADMAP 17.66).
- `def balance_margin(poly: List[SIMD[.float32, 4]], p: Vec3) -> Real`
- `def capture_point(com: Vec3, vel: Vec3, ground_y: Float32, g: Float32) -> Vec3`
- `def center_of_mass[B: Body6](sc: ContactScene6[B], bodies: List[BodyId]) -> Tuple[SIMD[.float32, 4], SIMD[.float32, 4]]`
- `def is_balanced(poly: List[SIMD[.float32, 4]], com: Vec3, vel: Vec3, ground_y: Float32, g: Float32) -> Bool`
- `def support_polygon(points: List[SIMD[.float32, 4]]) -> List[SIMD[.float32, 4]]`

### `gameplay/bike.mojo`
A single-track vehicle as a force element (ROADMAP 17.74).
- struct `Bike` : ForceElement — 2 methods
- struct `BikeBalance` — 1 methods
- `def lean_angle(sc: ContactScene6[QuatBody6], id: BodyId) -> Real`

### `gameplay/blackbox.mojo`
Black-box blob for crash / invariant reports (ROADMAP 17.73).
- struct `BlackBox` — 0 methods
- `def pack(bb: BlackBox) -> List[UInt8]`
- `def unpack(b: List[UInt8]) -> BlackBox`
- aliases: `BB_MAGIC`, `BB_VERSION`

### `gameplay/camera_rig.mojo`
Camera rigs that need the scene (ROADMAP 17.68).
- struct `CameraBrain` — 1 methods
- struct `SpringArm` — 3 methods

### `gameplay/character.mojo`
Kinematic capsule character controller (ROADMAP 17.1), one program over the dimension (17.107): `CharacterControllerOf[D]`, D = 2 or 3.
- trait `CharacterSweep` — 0 methods
- struct `CharacterConfig` — 1 methods
- struct `CharacterControllerOf` — 8 methods
- struct `RaySweep` : CharacterSweep, Defaultable — 2 methods
- struct `ShapeSweep` : CharacterSweep, Defaultable — 1 methods
- aliases: `CharacterController`, `V`

### `gameplay/checkpoint.mojo`
Checkpoints and respawn (ROADMAP 17.72).
- struct `GameFlow` — 2 methods
- struct `Restored` — 0 methods
- `def load_save_checkpoint(data: List[UInt8], current: GameFlow, mut scene: ContactScene6[QuatBody6], keep: Int = Int(0), sections: Int = Int(3)) -> GameFlow`
- `def respawn(blob: List[UInt8], current: GameFlow, keep: Int) -> Restored`
- `def restore_checkpoint(blob: List[UInt8]) -> Restored`
- `def save_checkpoint(flow: GameFlow, scene: ContactScene6[QuatBody6]) -> List[UInt8]`
- `def take_checkpoint(flow: GameFlow, scene: ContactScene6[QuatBody6]) -> List[UInt8]`
- aliases: `CHECKPOINT_FORMAT`, `KEEP_FLAGS`, `KEEP_INVENTORY`, `KEEP_NONE`, `KEEP_OBJECTIVES`, `SECTION_ALL`, `SECTION_BODIES`, `SECTION_FLOW`

### `gameplay/combat.mojo`
Hit and hurt volumes, melee sweeps, hitscan, hit-stop (ROADMAP 17.71).
- struct `HitDetect` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `HitResult` — 0 methods
- struct `HitStop` — 3 methods
- struct `Hurtbox` — 0 methods
- struct `Swing` — 3 methods
- `def closest_segments(p1: Vec3, q1: Vec3, p2: Vec3, q2: Vec3) -> Tuple[SIMD[.float32, 4], SIMD[.float32, 4]]`
- `def hitscan(origin: Vec3, dir_in: Vec3, max_t: Float32, boxes: List[Hurtbox], team: Int) -> Optional[Tuple[Int, Float32]]`
- aliases: `arc`, `discrete`, `linear`

### `gameplay/dialogue.mojo`
Dialogue graphs (ROADMAP 17.72): traversal state, conditions, effects.
- struct `Choice` — 0 methods
- struct `DialogueGraph` — 7 methods
- struct `DialogueNode` — 0 methods
- struct `DialogueState` — 0 methods
- struct `FlagTest` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `FlagWrite` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- aliases: `add`, `always`, `eq`, `ge`, `lt`, `ne`, `none`, `set`

### `gameplay/explosion.mojo`
Explosions (ROADMAP 17.71).
- struct `BlastReport` — 0 methods
- struct `Shockwave` — 2 methods
- `def explode[B: Body6, BP: BroadPhase](mut sc: ContactScene6[B, BP], center: Vec3, radius: Float32, impulse: Float32, samples: Int = Int(9), filter: QueryFilter = QueryFilter.all(), only: List[Int] = List()) -> BlastReport`
- `def explode_preview[B: Body6, BP: BroadPhase](sc: ContactScene6[B, BP], center: Vec3, radius: Float32, filter: QueryFilter = QueryFilter.all()) -> List[Int]`

### `gameplay/flow.mojo`
Game flow: a state stack and world flags (ROADMAP 17.72).
- struct `FlagKind` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 2 methods
- struct `Flags` — 7 methods
- struct `FlowStack` — 5 methods
- struct `FlowState` — 0 methods
- aliases: `TICK_ALL`, `TICK_EVENTS`, `TICK_SIM`, `TICK_TIMERS`, `bool`, `fixed`, `int`

### `gameplay/force_element.mojo`
Force elements: vehicles as compositions (ROADMAP 17.74).
- trait `ForceElement` — 0 methods
- struct `Thruster` : ForceElement — 1 methods

### `gameplay/helicopter.mojo`
Single-rotor helicopter with a tail rotor (ROADMAP 17.74).
- struct `HeliController` — 1 methods
- struct `Helicopter` : ForceElement — 2 methods

### `gameplay/hit_pipeline.mojo`
Combat wiring (ROADMAP 17.71): animation events to hitboxes to damage and reactions.
- struct `DamageEvent` — 0 methods
- struct `HitWindow` — 2 methods
- `def deal_damage(hits: List[HitResult], mut rules: Rules, mut actors: List[Actor], base: Int, dtype: Int, source: Int, mut events: Channel[DamageEvent]) -> Int`
- `def explode_movers[B: Body6, BP: BroadPhase](sc: ContactScene6[B, BP], center: Vec3, radius: Float32, speed: Float32, mut movers: List[MoverOf[Int(3)]], filter: QueryFilter = QueryFilter.all()) -> Int`
- `def hits_through(hits: List[HitResult], rules: Rules, actors: List[Actor], dtype: Int) -> List[HitResult]`
- `def knockback(hits: List[HitResult], mut movers: List[MoverOf[Int(3)]], speed: Float32)`
- `def projectile_damage(hits: List[ProjectileHit], body_actor: List[Int], mut rules: Rules, mut actors: List[Actor], base: Int, near: Float32, far: Float32, far_frac: Float32, dtype: Int, source: Int, mut events: Channel[DamageEvent]) -> Int`
- `def targets_from_hits(hits: List[HitResult]) -> List[Int]`

### `gameplay/host_inbox.mojo`
Inbound host data as recorded input (ROADMAP 17.73).
- struct `ConfigEntry` — 0 methods
- struct `ConfigInbox` — 3 methods

### `gameplay/interpolation.mojo`
Fixed-step ↔ render-rate state interpolation (ROADMAP 17.7).
- trait `PoseInterpolator` — 0 methods
- struct `DqNlerp` : PoseInterpolator — 1 methods
- struct `LerpNlerp` : PoseInterpolator — 1 methods
- struct `MotorGeodesic` : PoseInterpolator — 1 methods
- struct `PoseHistory` — 4 methods
- struct `PoseQT` — 1 methods

### `gameplay/inventory.mojo`
Inventory slots and loot tables (ROADMAP 17.72).
- struct `Inventory` — 3 methods
- struct `LootEntry` — 0 methods
- struct `LootTable` — 2 methods

### `gameplay/large_world.mojo`
Large worlds: origin rebasing and world partition (ROADMAP 17.8).
- trait `CoordStrategy` — 0 methods
- struct `AbsoluteF32` : CoordStrategy — 1 methods
- struct `BodyShape` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `BodySpec` — 0 methods
- struct `CellChange` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `CellEvent` — 0 methods
- struct `RebaseEvent` — 0 methods
- struct `RebasedF32` : CoordStrategy — 1 methods
- struct `Rebaser` — 4 methods
- struct `WorldPartition` — 5 methods
- struct `WorldPos` — 2 methods
- `def load_large_world[S: CoordStrategy](data: List[UInt8], mut rb: Rebaser[S]) -> ContactScene6[QuatBody6]`
- `def save_large_world[S: CoordStrategy](scene: ContactScene6[QuatBody6], rb: Rebaser[S]) -> List[UInt8]`
- aliases: `box`, `loaded`, `sphere`, `unloaded`

### `gameplay/level_flow.mojo`
Level transitions (ROADMAP 17.72): the engine asks, the host loads.
- struct `LevelDirector` — 6 methods
- struct `LevelState` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `LoadLevel` — 0 methods
- `def checked_checkpoint(d: LevelDirector, flow: GameFlow, scene: ContactScene6[QuatBody6]) -> List[UInt8]`
- aliases: `idle`, `loading`

### `gameplay/loc_keys.mojo`
Localisation keys (ROADMAP 17.73).
- struct `LocKeys` — 2 methods
- `def loc_id(name: String) -> Int`

### `gameplay/movement.mojo`
Movement modes and velocity models for the kinematic character (ROADMAP 17.67).
- struct `LadderOf` — 0 methods
- struct `MoveConfig` — 1 methods
- struct `MoveMode` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 2 methods
- struct `MoveModel` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 2 methods
- struct `MoverOf` — 4 methods
- struct `WallDash` — 1 methods
- aliases: `Ladder`, `Mover`, `V`, `accel`, `climb`, `dash`, `direct`, `drive`, `fall`, `fly`, `glide`, `ladder`, `quake`, `slide`, `swim`, `walk`, `wall`

### `gameplay/netcode.mojo`
Rollback netcode core and prediction-strategy seam (ROADMAP 17.16).
- trait `NetPeer` — 0 methods
- trait `NetSim` — 0 methods
- struct `ArenaSim` : NetSim — 6 methods
- struct `ClockSync` — 2 methods
- struct `InputFault` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `InputLog` — 6 methods
- struct `InputValidator` — 1 methods
- struct `LockstepPeer` : NetPeer — 6 methods
- struct `PlayerInput` : Equatable — 4 methods
- struct `PoseRing` — 2 methods
- struct `RollbackPeer` : NetPeer — 7 methods
- struct `SimLink` — 2 methods
- struct `SnapshotClient` : NetPeer — 6 methods
- struct `SnapshotServer` : NetPeer — 6 methods
- `def decode_inputs(msg: List[UInt8]) -> _Decoded`
- `def delta_decode(data: List[UInt8], mut pos: Int, base: List[UInt8]) -> List[UInt8]`
- `def delta_encode(cur: List[UInt8], base: List[UInt8]) -> List[UInt8]`
- `def encode_inputs(from_node: Int, log: InputLog, player: Int, first: Int, last: Int, ack: Int, hash_tick: Int, hash: UInt64) -> List[UInt8]`
- `def fnv_bodies(sc: ContactScene6[QuatBody6], tick: Int) -> UInt64`
- `def get_int(data: List[UInt8], mut pos: Int) -> Int`
- `def get_u64(data: List[UInt8], mut pos: Int) -> UInt64`
- `def get_u8(data: List[UInt8], mut pos: Int) -> UInt8`
- `def motion_plausible(p0: Vec3, p1: Vec3, ticks: Int, dt: Float32, max_speed: Float32, slack: Float32 = 1.2) -> Bool`
- `def rewind_ray_cast(sc: ContactScene6[QuatBody6], ring: PoseRing, tick: Int, origin: Vec3, dir: Vec3, max_t: Float32, f: QueryFilter) -> Hit`
- `def run_offline[S: NetSim](mut sim: S, log: InputLog, until: Int)`
- aliases: `MSG_INPUTS`, `MSG_SNAPSHOT`, `bad_player`, `conflict`, `too_far_ahead`, `too_old`

### `gameplay/objectives.mojo`
Objectives driven by events (ROADMAP 17.72).
- struct `Objective` — 0 methods
- struct `ObjectiveDispatch` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 2 methods
- struct `ObjectiveLog` — 4 methods
- `def on_flag_changes(mut log: ObjectiveLog, mut flags: Flags, base: Int) -> Int`
- aliases: `indexed`, `linear`

### `gameplay/phys_character.mojo`
A dynamic character body: a floating capsule in the solver (ROADMAP 17.66).
- struct `DynamicCharacter` — 2 methods

### `gameplay/projectile.mojo`
Ballistic projectiles (ROADMAP 17.71).
- struct `Drag` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `ProjectileEnd` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `ProjectileHit` — 0 methods
- struct `ProjectileSet` — 6 methods
- `def lead_direction(shooter: Vec3, speed: Float32, target: Vec3, target_vel: Vec3) -> Vec3`
- aliases: `fuse`, `linear`, `penetrate`, `quadratic`, `ricochet`, `stop`

### `gameplay/ragdoll.mojo`
Active ragdoll: an animation pose as the drive target of a physical body (ROADMAP 17.2).
- trait `JointFeed` — 0 methods
- struct `FeedOut` — 0 methods
- struct `InverseDynamicsFeed` : JointFeed — 2 methods
- struct `NoFeed` : JointFeed — 1 methods
- struct `Ragdoll` — 7 methods
- `def blend_world(anim_world: Pose, phys_world: Pose, w: Float32) -> Pose`

### `gameplay/ragdoll_ctl.mojo`
Ragdoll control on top of `Ragdoll` (ROADMAP 17.66): segment masses, the mode state machine, balance assist with step recovery, grab / carry.
- struct `BalanceResult` — 0 methods
- struct `RagdollMode` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 2 methods
- struct `RagdollModes` — 4 methods
- `def balance_assist(mut sc: ContactScene6[QuatBody6], rd: Ragdoll, support: List[SIMD[.float32, 4]], ground_y: Float32, g: Float32, kp: Float32, kd: Float32, max_force: Float32) -> BalanceResult`
- `def grab(mut sc: ContactScene6[QuatBody6], hand: BodyId, obj: BodyId, break_force: Float32, break_torque: Float32) -> Int`
- `def release(mut sc: ContactScene6[QuatBody6], joint: Int)`
- `def segment_masses(total: Float32, halves: List[SIMD[.float32, 4]]) -> List[Float32]`
- aliases: `active`, `getup`, `limp`, `stumble`

### `gameplay/replay.mojo`
Input recording and deterministic replay (ROADMAP 17.39) -- QA regression runs, ghosts, kill-cams; single machine, no network.
- struct `InputFrame` — 0 methods
- struct `Recorder` — 1 methods
- struct `SimState` — 0 methods
- struct `Snapshot` — 0 methods
- `def checksum(st: SimState) -> UInt64`
- `def first_divergence(rec: Recorder, dt: Float32, gravity: Vec3) -> Optional[Int]`
- `def ghost(rec: Recorder, dt: Float32, gravity: Vec3) -> List[SIMD[.float32, 4]]`
- `def replay_from_start(rec: Recorder, until: Int, dt: Float32, gravity: Vec3) -> SimState`
- `def restore(snap: Snapshot) -> SimState`
- `def seek(rec: Recorder, until: Int, dt: Float32, gravity: Vec3) -> SimState`
- `def sim_tick(mut st: SimState, inp: InputFrame, dt: Float32, gravity: Vec3)`
- `def take(st: SimState) -> Snapshot`
- aliases: `EV_PICKUP`

### `gameplay/rules.mojo`
Gameplay rules: attributes, tags, effects, damage (ROADMAP 17.70).
- struct `Actor` — 1 methods
- struct `Attributes` — 6 methods
- struct `EffectDef` — 0 methods
- struct `EffectInst` — 0 methods
- struct `EffectKind` : EnumLike, Equatable, Writable, __Union — 0 methods
- struct `Evaluator` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 2 methods
- struct `HitRule` — 0 methods
- struct `ModOp` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 2 methods
- struct `Modifier` — 0 methods
- struct `Rules` — 9 methods
- struct `Stacking` : EnumLike, Equatable, Writable, __Union — 0 methods
- struct `TagRegistry` — 2 methods
- `def actor_from_bytes(b: List[UInt8]) -> Actor`
- `def actor_to_bytes(a: Actor) -> List[UInt8]`
- aliases: `FX`, `add`, `dirty`, `full`, `incremental`, `mul`, `override`

### `gameplay/rules_ecs.mojo`
Componentised rules subset (ROADMAP 17.70 (a)): the duration buff and the periodic damage of `gameplay/rules.mojo`, stored as ECS components on any `StorageBackend`.
- struct `Buff` : ComponentType — 0 methods
- struct `Dot` : ComponentType — 0 methods
- struct `Life` : ComponentType — 0 methods
- struct `Stat` : ComponentType — 0 methods
- `def health[B: StorageBackend](w: World[B], e: Entity) -> Int`
- `def is_dead[B: StorageBackend](w: World[B], e: Entity) -> Bool`
- `def spawn_actor[B: StorageBackend](mut w: World[B], base: Int, hp: Int, buff_mul: Int, buff_duration: Int, dot_amount: Int, dot_period: Int, dot_duration: Int) -> Entity`
- `def speed[B: StorageBackend](w: World[B], e: Entity) -> Int`
- `def tick_once[B: StorageBackend](mut w: World[B], tick: Int)`
- aliases: `ID`

### `gameplay/rules_table.mojo`
Effects and abilities from text tables (ROADMAP 17.70: data-driven definitions instead of code).
- `def load_abilities(text: String, mut ab: Abilities, mut reg: TagRegistry, attrs: List[String], dtypes: List[String], effects: Dict[String, Int], mut names: Dict[String, Int])`
- `def load_damage_types(text: String, mut rules: Rules, mut reg: TagRegistry, dtypes: List[String], effects: Dict[String, Int])`
- `def load_effects(text: String, mut rules: Rules, mut reg: TagRegistry, attrs: List[String], mut names: Dict[String, Int])`
- `def load_records[T: Copyable & Deinitable](text: String, template: T, schema: TypeSchema, enums: Dict[String, List[String]], tag_fields: List[String], mut reg: TagRegistry) -> List[Tuple[String, T]]`

### `gameplay/runtime.mojo`
ROADMAP 17.0i: the runtime that owns a world.
- struct `Runtime` — 34 methods
- struct `StepHandle` — 0 methods

### `gameplay/save.mojo`
Save games (ROADMAP 17.40), as opposed to deterministic snapshots.
- struct `BodyRecord` — 0 methods
- struct `SaveReader` — 3 methods
- struct `SaveWriter` — 3 methods
- `def load_bodies(mut sc: ContactScene6[QuatBody6], recs: List[BodyRecord]) -> Int`
- `def save_bodies(sc: ContactScene6[QuatBody6]) -> List[BodyRecord]`
- aliases: `SAVE_FORMAT`

### `gameplay/sequence_player.mojo`
Sequence playback into the simulation (ROADMAP 17.68).
- struct `BodyBinding` — 0 methods
- struct `SeqEvent` — 0 methods
- struct `SequencePlayer` — 2 methods

### `gameplay/skin_link.mojo`
Skinning wired to the runtime and the simulation (ROADMAP 17.65).
- `def animator_palette(anims: Animators, slot: Int, parent: List[Int], inverse_bind: List[Motor3]) -> List[Motor3]`
- `def fit_bone_boxes(bind: Pose, rest: List[SIMD[.float32, 4]], idx: List[Int], w: List[Float32], k: Int, threshold: Float32 = 0.5) -> Tuple[List[SIMD[.float32, 4]], List[SIMD[.float32, 4]]]`
- `def fit_bone_capsules(bind: Pose, rest: List[SIMD[.float32, 4]], idx: List[Int], w: List[Float32], k: Int, threshold: Float32 = 0.5) -> Tuple[List[SIMD[.float32, 4]], List[SIMD[.float32, 4]], List[Float32]]`
- `def fit_group_boxes(bind: Pose, rest: List[SIMD[.float32, 4]], idx: List[Int], w: List[Float32], k: Int, body_of: List[Int], frame_of: List[Int], threshold: Float32 = 0.5) -> Tuple[List[SIMD[.float32, 4]], List[SIMD[.float32, 4]]]`
- `def pin_cloth_to_skin(mut cloth: MeshCloth, cloth_vert: List[Int], skin_vert: List[Int], skinned: List[SIMD[.float32, 4]], dt: Float32)`
- `def pin_fem_to_skin(mut body: FemBody, nodes: List[Int], skin_vert: List[Int], skinned: List[SIMD[.float32, 4]])`
- `def pin_softbody_to_skin(mut body: SoftBody, pts: List[Int], skin_vert: List[Int], skinned: List[SIMD[.float32, 4]], dt: Float32)`

### `gameplay/terrain_stream.mojo`
Procedural terrain in the streamed world (ROADMAP 17.69: tiles in parallel, `WorldPartition` wiring).
- struct `TerrainStreamer` — 1 methods
- `def generate_tiles(txs: List[Int], tzs: List[Int], nx: Int, nz: Int, cell: Float32, p: TerrainParams, d: Dispatch, workers: Int = Int(0)) -> List[List[Float32]]`

### `gameplay/tiers.mojo`
Tiered simulation policies (ROADMAP 17.85).
- trait `TierPolicy` — 0 methods
- struct `AggregateTiers` : TierPolicy — 1 methods
- struct `BudgetTiers` : TierPolicy — 2 methods
- struct `CausalReach` : TierPolicy — 1 methods
- struct `ClusterProxy` — 0 methods
- struct `DistanceTiers` : TierPolicy — 2 methods
- struct `RoundRobin` : TierPolicy — 1 methods
- struct `Tier` : ComponentType — 0 methods
- aliases: `ID`

### `gameplay/vehicle.mojo`
Raycast-suspension vehicle on a real `ContactScene6` body (ROADMAP 17.4).
- struct `Aero` — 3 methods
- struct `SuspensionConfig` — 0 methods
- struct `Vehicle` — 12 methods
- struct `VehicleConfig` — 2 methods
- struct `VehicleInput` — 1 methods
- struct `VehicleSet` — 2 methods
- struct `WheelConfig` — 0 methods
- struct `WheelState` — 1 methods
- `def chassis_body(cfg: VehicleConfig, pos: Vec3, rot: Quat) -> QuatBody6`
- `def spawn_chassis(mut sc: ContactScene6[QuatBody6], cfg: VehicleConfig, pos: Vec3, rot: Quat = Quat.identity()) -> BodyId`

### `gameplay/vehicle_drive.mojo`
Engine, gearbox and differentials for the raycast vehicle (ROADMAP 17.4).
- struct `Differential` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `DriveConfig` — 3 methods
- struct `TorqueCurve` — 5 methods
- `def split_axle(kind: Differential, torque: Float32, w_left: Float32, w_right: Float32, preload: Float32, lock: Float32, max_bias: Float32) -> Tuple[Float32, Float32]`
- aliases: `RAD_S_TO_RPM`, `locked`, `lsd`, `open`

### `gameplay/vehicle_element.mojo`
A wheeled `Vehicle` as one `ForceElement` (ROADMAP 17.74).
- struct `VehicleElement` : ForceElement — 1 methods

### `gameplay/vehicle_kinds.mojo`
More vehicles as force elements (ROADMAP 17.74): quadrotor, tracked vehicle, trailer hitch.
- struct `QuadController` — 1 methods
- struct `QuadRotor` : ForceElement — 3 methods
- struct `TrackDrive` : ForceElement — 5 methods
- `def hitch(mut sc: ContactScene6[QuatBody6], tractor: BodyId, trailer: BodyId, point: Vec3) -> Int`

### `gameplay/vehicle_seat.mojo`
Getting in and out of vehicles (ROADMAP 17.74).
- struct `Seat` — 4 methods

### `gameplay/vehicle_tire.mojo`
Tire force model for the raycast vehicle (ROADMAP 17.4).
- struct `TireCurve` — 3 methods
- struct `TireModel` — 2 methods
- `def solve_axis(tire: TireModel, on_x: Bool, a: Float32, b: Float32, other_s: Float32, den: Float32, mu_eff: Float32, fz: Float32) -> Real`

### `gameplay/vehicle_truck.mojo`
A three-axle truck configuration (ROADMAP 17.74, #98, multi-axle trucks).
- `def fifth_wheel(mut sc: ContactScene6[QuatBody6], tractor: BodyId, trailer: BodyId, point: Vec3, max_pitch: Float32 = 0.14999999999999999, max_roll: Float32 = 0.10000000000000001) -> Int`
- `def semi_trailer_config(mass: Float32 = Float32("12000"), length: Float32 = 8, track: Float32 = 1.8999999999999999) -> VehicleConfig`
- `def truck_config(mass: Float32 = Float32("8000"), wheelbase: Float32 = 4.4000000000000004, axle_gap: Float32 = 1.3999999999999999, track: Float32 = 1.8999999999999999) -> VehicleConfig`

### `gameplay/vehicle_tunnel.mojo`
A coarse virtual wind tunnel for a car shape: LBM Cd -> vehicle drag (ROADMAP 17.4).
- struct `CarShape` — 2 methods
- struct `PolarPoint` — 0 methods
- struct `TunnelResult` — 0 methods
- `def car_cd(shape: CarShape, nx: Int = Int(48), ny: Int = Int(24), nz: Int = Int(24), u: Float32 = 0.050000000000000003, nu: Float32 = 0.02, steps: Int = Int(800), avg: Int = Int(200)) -> TunnelResult`
- `def plate_polar(alpha: Float32, chord: Int = Int(16), nx: Int = Int(112), ny: Int = Int(96), nz: Int = Int(4), u: Float32 = 0.050000000000000003, nu: Float32 = 0.02, steps: Int = Int(2400), avg: Int = Int(300)) -> PolarPoint`
- `def scaled_cd(measured: Float32, reference_measured: Float32, reference_real: Float32) -> Real`

### `gameplay/vehicle_wheel.mojo`
Wheel-to-road contact: the seam of the raycast vehicle (ROADMAP 17.4).
- trait `WheelCast` — 0 methods
- struct `CapsuleWheel` : WheelCast — 1 methods
- struct `RayWheel` : WheelCast — 1 methods
- struct `SphereWheel` : WheelCast — 1 methods
- struct `WheelHit` — 1 methods

### `gameplay/watercraft.mojo`
Exact hull buoyancy by convex cutting (ROADMAP 17.74).
- struct `HullBuoyancy` : ForceElement — 2 methods
- struct `Rudder` : ForceElement — 2 methods

### `gameplay/world_walk.mojo`
A `World[D]` as the world a character walks in (ROADMAP 17.107 step 4).
- struct `WorldWalk` : WalkScene — 12 methods
- `def body_of[D: Int]() -> CharacterConfig`
- `def move_of[D: Int]() -> MoveConfig`
- `def platformer_body() -> CharacterConfig`
- `def platformer_move() -> MoveConfig`
- `def walk[D: Int](mut m: MoverOf[D], mut w: World[D], wish: VT[D], jump_pressed: Bool, jump_held: Bool, down_held: Bool, dt: Float32)`
- `def walker[D: Int](mut w: World[D], at: VT[D], cfg: CharacterConfig = body_of[D](), move: MoveConfig = move_of[D]()) -> MoverOf[D]`
- aliases: `Dim`

## embed (layer 6) — 23 modules, 453 public declarations

### `embed/assets.mojo`
Shape assets: the hulls, triangle meshes and height fields a world makes bodies from by id (ROADMAP 17.12, 17.97).
- struct `AssetKind` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 1 methods
- struct `ShapeAsset` — 1 methods
- `def field_asset(who: String, heights: List[Float32], nx: Int, nz: Int, cell: Float32, ox: Float32, oz: Float32) -> ShapeAsset`
- `def hull_asset(who: String, verts: List[SIMD[.float32, 4]]) -> ShapeAsset`
- `def mesh_asset(who: String, verts: List[SIMD[.float32, 4]], tris: List[Int]) -> ShapeAsset`
- `def place_asset[BP: BroadPhase](mut sc: ContactScene6[QuatBody6, BP], a: ShapeAsset, pos: Vec3, rot: Quat, mass: Float32, is_static: Bool) -> BodyId`
- `def turned(q: Quat) -> Bool`
- aliases: `heightfield`, `hull`, `mesh`

### `embed/capi.mojo`
C-ABI shim (ROADMAP 12.1): every `ld_*` symbol of `embed/ludens.h`.
- `def ld_abi_version() -> UInt32`
- `def ld_asset_define_heightfield(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], asset: UInt64, heights: Optional[Pointer[Float32, MutAnyOrigin]], nx: Int32, nz: Int32, cell: Float32, ox: Float32, oz: Float32) -> Int32`
- `def ld_asset_define_hull(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], asset: UInt64, verts_xyz: Optional[Pointer[Float32, MutAnyOrigin]], nverts: Int64) -> Int32`
- `def ld_asset_define_trimesh(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], asset: UInt64, verts_xyz: Optional[Pointer[Float32, MutAnyOrigin]], nverts: Int64, tris: Optional[Pointer[Int32, MutAnyOrigin]], nidx: Int64) -> Int32`
- `def ld_body_add_asset(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], asset: UInt64, px: Float32, py: Float32, pz: Float32, qx: Float32, qy: Float32, qz: Float32, qw: Float32, mass: Float32, is_static: Int32) -> Int64`
- `def ld_body_add_box(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], px: Float32, py: Float32, pz: Float32, hx: Float32, hy: Float32, hz: Float32, mass: Float32, is_static: Int32) -> Int64`
- `def ld_body_add_capsule(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], px: Float32, py: Float32, pz: Float32, r: Float32, half_len: Float32, mass: Float32, is_static: Int32) -> Int64`
- `def ld_body_add_heightfield(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], heights: Optional[Pointer[Float32, MutAnyOrigin]], nx: Int32, nz: Int32, cell: Float32, ox: Float32, oz: Float32) -> Int64`
- `def ld_body_add_hull(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], px: Float32, py: Float32, pz: Float32, verts_xyz: Optional[Pointer[Float32, MutAnyOrigin]], nverts: Int64, mass: Float32, is_static: Int32) -> Int64`
- `def ld_body_add_sphere(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], px: Float32, py: Float32, pz: Float32, r: Float32, mass: Float32, is_static: Int32) -> Int64`
- `def ld_body_add_trimesh(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], px: Float32, py: Float32, pz: Float32, verts_xyz: Optional[Pointer[Float32, MutAnyOrigin]], nverts: Int64, tris: Optional[Pointer[Int32, MutAnyOrigin]], nidx: Int64) -> Int64`
- `def ld_body_alive(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], b: Int64) -> Int32`
- `def ld_body_apply_impulse(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], b: Int64, jx: Float32, jy: Float32, jz: Float32) -> Int32`
- `def ld_body_entity(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], b: Int64) -> Int64`
- `def ld_body_get_asset(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], b: Int64, dst: Optional[Pointer[UInt64, MutAnyOrigin]]) -> Int32`
- `def ld_body_get_material(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], b: Int64, dst: Optional[Pointer[UInt32, MutAnyOrigin]]) -> Int32`
- `def ld_body_get_state(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], b: Int64, out13: Optional[Pointer[Float32, MutAnyOrigin]]) -> Int32`
- `def ld_body_get_user(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], b: Int64, dst: Optional[Pointer[UInt64, MutAnyOrigin]]) -> Int32`
- `def ld_body_get_world_position(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], b: Int64, dst: Optional[Pointer[Float64, MutAnyOrigin]]) -> Int32`
- `def ld_body_remove(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], b: Int64) -> Int32`
- `def ld_body_set_kinematic(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], b: Int64) -> Int32`
- `def ld_body_set_layer(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], b: Int64, category: UInt32, mask: UInt32) -> Int32`
- `def ld_body_set_material(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], b: Int64, material: UInt32) -> Int32`
- `def ld_body_set_user(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], b: Int64, user: UInt64) -> Int32`
- `def ld_body_set_velocity(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], b: Int64, vx: Float32, vy: Float32, vz: Float32, wx: Float32, wy: Float32, wz: Float32) -> Int32`
- `def ld_body_teleport(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], b: Int64, px: Float32, py: Float32, pz: Float32, qx: Float32, qy: Float32, qz: Float32, qw: Float32) -> Int32`
- `def ld_character_add(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], px: Float32, py: Float32, pz: Float32, spec: Optional[Pointer[Float32, MutAnyOrigin]]) -> Int64`
- `def ld_character_crouch(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], c: Int64, half_height: Float32) -> Int32`
- `def ld_character_get_off(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], c: Int64, x: Float32, y: Float32, z: Float32) -> Int32`
- `def ld_character_get_state(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], c: Int64, out_mode: Optional[Pointer[Int32, MutAnyOrigin]], out_on_ground: Optional[Pointer[Int32, MutAnyOrigin]], out_ground: Optional[Pointer[Int64, MutAnyOrigin]]) -> Int32`
- `def ld_character_ride(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], c: Int64, vehicle: Int64, sx: Float32, sy: Float32, sz: Float32) -> Int32`
- `def ld_character_set_input(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], c: Int64, vx: Float32, vy: Float32, vz: Float32, jump: Int32) -> Int32`
- `def ld_character_spec_default(out_spec: Optional[Pointer[Float32, MutAnyOrigin]]) -> Int32`
- `def ld_cloth_add(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], verts_xyz: Optional[Pointer[Float32, MutAnyOrigin]], nverts: Int64, tris: Optional[Pointer[Int32, MutAnyOrigin]], nidx: Int64, pin_verts: Optional[Pointer[Int32, MutAnyOrigin]], pin_bodies: Optional[Pointer[Int64, MutAnyOrigin]], npins: Int64, spec: Optional[Pointer[Float32, MutAnyOrigin]]) -> Int64`
- `def ld_cloth_add_asset(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], asset: UInt64, px: Float32, py: Float32, pz: Float32, qx: Float32, qy: Float32, qz: Float32, qw: Float32, pin_verts: Optional[Pointer[Int32, MutAnyOrigin]], pin_bodies: Optional[Pointer[Int64, MutAnyOrigin]], npins: Int64, spec: Optional[Pointer[Float32, MutAnyOrigin]]) -> Int64`
- `def ld_cloth_get_points(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], cloth: Int64, out_xyz: Optional[Pointer[Float32, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_cloth_release(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], cloth: Int64, vertex: Int32) -> Int32`
- `def ld_cloth_remove(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], cloth: Int64) -> Int32`
- `def ld_cloth_set_wind(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], cloth: Int64, x: Float32, y: Float32, z: Float32) -> Int32`
- `def ld_cloth_torn_count(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], cloth: Int64) -> Int64`
- `def ld_counter_count() -> Int64`
- `def ld_counter_name(id: Int32, buf: Optional[Pointer[UInt8, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_entity_alive(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], e: Int64) -> Int32`
- `def ld_entity_children(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], e: Int64, dst: Optional[Pointer[Int64, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_entity_despawn(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], e: Int64) -> Int32`
- `def ld_entity_get_body(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], e: Int64, dst: Optional[Pointer[Int64, MutAnyOrigin]]) -> Int32`
- `def ld_entity_get_dim(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], e: Int64, out_dim: Optional[Pointer[Int32, MutAnyOrigin]], out_plane: Optional[Pointer[Int32, MutAnyOrigin]]) -> Int32`
- `def ld_entity_get_parent(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], e: Int64, dst: Optional[Pointer[Int64, MutAnyOrigin]]) -> Int32`
- `def ld_entity_get_persistent(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], e: Int64) -> Int32`
- `def ld_entity_get_pose(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], e: Int64, space: Int32, dst: Optional[Pointer[Float32, MutAnyOrigin]]) -> Int32`
- `def ld_entity_get_tags(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], e: Int64, dst: Optional[Pointer[UInt64, MutAnyOrigin]]) -> Int32`
- `def ld_entity_groups(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], e: Int64, dst: Optional[Pointer[Int64, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_entity_join(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], e: Int64, group: Int64) -> Int32`
- `def ld_entity_leave(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], e: Int64, group: Int64) -> Int32`
- `def ld_entity_members(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], group: Int64, dst: Optional[Pointer[Int64, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_entity_request_lower(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], e: Int64, plane: Int32) -> Int32`
- `def ld_entity_request_raise(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], e: Int64) -> Int32`
- `def ld_entity_send_event(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], e: Int64, code: Int64, value: Int64) -> Int32`
- `def ld_entity_set_local_pose(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], e: Int64, px: Float32, py: Float32, pz: Float32, qx: Float32, qy: Float32, qz: Float32, qw: Float32) -> Int32`
- `def ld_entity_set_parent(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], e: Int64, parent: Int64) -> Int32`
- `def ld_entity_set_persistent(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], e: Int64, on: Int32) -> Int32`
- `def ld_entity_set_tags(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], e: Int64, bits: UInt64) -> Int32`
- `def ld_entity_spawn(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], parent: Int64, px: Float32, py: Float32, pz: Float32, qx: Float32, qy: Float32, qz: Float32, qw: Float32, dim: Int32, plane: Int32) -> Int64`
- `def ld_entity_teleport(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], e: Int64, px: Float32, py: Float32, pz: Float32, qx: Float32, qy: Float32, qz: Float32, qw: Float32) -> Int32`
- `def ld_joint_add_ball(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], a: Int64, b: Int64, lax: Float32, lay: Float32, laz: Float32, lbx: Float32, lby: Float32, lbz: Float32) -> Int64`
- `def ld_joint_add_distance(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], a: Int64, b: Int64, lax: Float32, lay: Float32, laz: Float32, lbx: Float32, lby: Float32, lbz: Float32, rest: Float32) -> Int64`
- `def ld_joint_add_hinge(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], a: Int64, b: Int64, lax: Float32, lay: Float32, laz: Float32, lbx: Float32, lby: Float32, lbz: Float32, ax: Float32, ay: Float32, az: Float32) -> Int64`
- `def ld_joint_add_weld(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], a: Int64, b: Int64, lax: Float32, lay: Float32, laz: Float32, lbx: Float32, lby: Float32, lbz: Float32) -> Int64`
- `def ld_joint_remove(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], j: Int64) -> Int32`
- `def ld_joint_set_break(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], j: Int64, force: Float32, torque: Float32) -> Int32`
- `def ld_joint_set_limits(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], j: Int64, lo: Float32, hi: Float32) -> Int32`
- `def ld_joint_set_motor(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], j: Int64, mode: Int32, target: Float32, max_force: Float32, hertz: Float32, zeta: Float32) -> Int32`
- `def ld_joint_set_spring(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], j: Int64, hertz: Float32, zeta: Float32, rest: Float32) -> Int32`
- `def ld_material_set_friction(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], material: Int32, mu: Float32) -> Int32`
- `def ld_material_set_softness(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], material: Int32, hertz: Float32, zeta: Float32) -> Int32`
- `def ld_nav_bake(verts_xyz: Optional[Pointer[Float32, MutAnyOrigin]], nverts: Int64, tris: Optional[Pointer[Int32, MutAnyOrigin]], nidx: Int64, cfg7: Optional[Pointer[Float32, MutAnyOrigin]], out_nav: Optional[Pointer[Pointer[NoneType, MutUntrackedOrigin], MutAnyOrigin]]) -> Int32`
- `def ld_nav_destroy(h: Optional[Pointer[NoneType, MutUntrackedOrigin]]) -> Int32`
- `def ld_nav_find_path(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], sx: Float32, sy: Float32, sz: Float32, gx: Float32, gy: Float32, gz: Float32, out_xyz: Optional[Pointer[Float32, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_nav_last_error(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], buf: Optional[Pointer[UInt8, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_nav_poly_count(h: Optional[Pointer[NoneType, MutUntrackedOrigin]]) -> Int64`
- `def ld_rope_add(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], hold_a: Int32, a: Int64, ax: Float32, ay: Float32, az: Float32, hold_b: Int32, b: Int64, bx: Float32, by: Float32, bz: Float32, length: Float32, segments: Int32, mass: Float32, radius: Float32, compliance: Float32, break_tension: Float32) -> Int64`
- `def ld_rope_cut(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], rope: Int64, segment: Int32) -> Int32`
- `def ld_rope_get_points(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], rope: Int64, out_xyz: Optional[Pointer[Float32, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_rope_is_cut(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], rope: Int64) -> Int32`
- `def ld_rope_remove(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], rope: Int64) -> Int32`
- `def ld_stream_event_get(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], i: Int64, out_parcel: Optional[Pointer[Int64, MutAnyOrigin]], out_loaded: Optional[Pointer[Int32, MutAnyOrigin]]) -> Int32`
- `def ld_stream_event_list(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], i: Int64, what: Int32, dst: Optional[Pointer[Int64, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_water_tank_add(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], spec: Optional[Pointer[Float32, MutAnyOrigin]], fills: Optional[Pointer[Int32, MutAnyOrigin]], nfills: Int64) -> Int64`
- `def ld_water_tank_get_points(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], tank: Int64, out_xyz: Optional[Pointer[Float32, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_water_tank_remove(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], tank: Int64) -> Int32`
- `def ld_world_add_fracture_box(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], px: Float32, py: Float32, pz: Float32, hx: Float32, hy: Float32, hz: Float32, pieces: Int32, seed: Int32, stress: Float32, density: Float32, first: Optional[Pointer[Int64, MutAnyOrigin]]) -> Int64`
- `def ld_world_add_system(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], phase: Int32, f: def(Optional[Pointer[NoneType, MutUntrackedOrigin]], Float64, Int64, Optional[Pointer[NoneType, MutUntrackedOrigin]]) abi("C") thin -> Int32, user: Optional[Pointer[NoneType, MutUntrackedOrigin]]) -> Int64`
- `def ld_world_add_water(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], nx: Int32, ny: Int32, cell: Float32, x0: Float32, y0: Float32, x1: Float32, y1: Float32, seed: Int32) -> Int64`
- `def ld_world_bind_thread(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], on: Int32) -> Int32`
- `def ld_world_body_count(h: Optional[Pointer[NoneType, MutUntrackedOrigin]]) -> Int64`
- `def ld_world_bubble_event_count(h: Optional[Pointer[NoneType, MutUntrackedOrigin]]) -> Int64`
- `def ld_world_capture_begin(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], key_every: Int32) -> Int32`
- `def ld_world_capture_end(h: Optional[Pointer[NoneType, MutUntrackedOrigin]]) -> Int32`
- `def ld_world_capture_read(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], buf: Optional[Pointer[UInt8, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_world_capture_size(h: Optional[Pointer[NoneType, MutUntrackedOrigin]]) -> Int64`
- `def ld_world_change_level(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], rows: Optional[Pointer[UInt8, MutAnyOrigin]], n: Int64, out_root: Optional[Pointer[Int64, MutAnyOrigin]], dst: Optional[Pointer[Int64, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_world_character_count(h: Optional[Pointer[NoneType, MutUntrackedOrigin]]) -> Int64`
- `def ld_world_clear_level(h: Optional[Pointer[NoneType, MutUntrackedOrigin]]) -> Int32`
- `def ld_world_cloth_count(h: Optional[Pointer[NoneType, MutUntrackedOrigin]]) -> Int64`
- `def ld_world_create(dt: Float64, gx: Float32, gy: Float32, gz: Float32, out_world: Optional[Pointer[Pointer[NoneType, MutUntrackedOrigin], MutAnyOrigin]]) -> Int32`
- `def ld_world_destroy(h: Optional[Pointer[NoneType, MutUntrackedOrigin]]) -> Int32`
- `def ld_world_entities_tagged(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], all_of: UInt64, dst: Optional[Pointer[Int64, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_world_entity_count(h: Optional[Pointer[NoneType, MutUntrackedOrigin]]) -> Int64`
- `def ld_world_event_count(h: Optional[Pointer[NoneType, MutUntrackedOrigin]]) -> Int64`
- `def ld_world_export_frame(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], buf: Optional[Pointer[UInt8, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_world_export_scene(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], buf: Optional[Pointer[UInt8, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_world_find_user(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], user: UInt64) -> Int64`
- `def ld_world_fracture_event_count(h: Optional[Pointer[NoneType, MutUntrackedOrigin]]) -> Int64`
- `def ld_world_frame_size(h: Optional[Pointer[NoneType, MutUntrackedOrigin]]) -> Int64`
- `def ld_world_get_bodies(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], handles: Optional[Pointer[Int64, MutAnyOrigin]], poses7: Optional[Pointer[Float32, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_world_get_bubble_events(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], dst: Optional[Pointer[Int64, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_world_get_counters(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], values: Optional[Pointer[Int64, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_world_get_entities(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], dst: Optional[Pointer[Int64, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_world_get_events(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], dst: Optional[Pointer[Int64, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_world_get_events_ex(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], dst: Optional[Pointer[Int64, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_world_get_fracture_events(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], dst: Optional[Pointer[Int64, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_world_get_fragments(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], dst: Optional[Pointer[Int64, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_world_get_origin(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], dst: Optional[Pointer[Float64, MutAnyOrigin]]) -> Int32`
- `def ld_world_hash(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], dst: Optional[Pointer[UInt64, MutAnyOrigin]]) -> Int32`
- `def ld_world_instantiate(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], rows: Optional[Pointer[UInt8, MutAnyOrigin]], n: Int64, parent: Int64, dst: Optional[Pointer[Int64, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_world_joint_count(h: Optional[Pointer[NoneType, MutUntrackedOrigin]]) -> Int64`
- `def ld_world_kept_body(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], old: Int64) -> Int64`
- `def ld_world_kept_cloth(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], old: Int64) -> Int64`
- `def ld_world_kept_entity(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], old: Int64) -> Int64`
- `def ld_world_kept_joint(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], old: Int64) -> Int64`
- `def ld_world_kept_rope(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], old: Int64) -> Int64`
- `def ld_world_last_error(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], buf: Optional[Pointer[UInt8, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_world_load(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], data: Optional[Pointer[UInt8, MutAnyOrigin]], n: Int64) -> Int32`
- `def ld_world_overlap_box(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], cx: Float32, cy: Float32, cz: Float32, hx: Float32, hy: Float32, hz: Float32, qx: Float32, qy: Float32, qz: Float32, qw: Float32, mask: UInt32, dst: Optional[Pointer[Int64, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_world_overlap_sphere(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], cx: Float32, cy: Float32, cz: Float32, r: Float32, mask: UInt32, dst: Optional[Pointer[Int64, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_world_raycast(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], ox: Float32, oy: Float32, oz: Float32, dx: Float32, dy: Float32, dz: Float32, max_t: Float32, out_body: Optional[Pointer[Int64, MutAnyOrigin]], out_hit7: Optional[Pointer[Float32, MutAnyOrigin]]) -> Int32`
- `def ld_world_raycast_mask(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], ox: Float32, oy: Float32, oz: Float32, dx: Float32, dy: Float32, dz: Float32, max_t: Float32, mask: UInt32, out_body: Optional[Pointer[Int64, MutAnyOrigin]], out_hit7: Optional[Pointer[Float32, MutAnyOrigin]]) -> Int32`
- `def ld_world_remove_system(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], id: Int64) -> Int32`
- `def ld_world_rope_count(h: Optional[Pointer[NoneType, MutUntrackedOrigin]]) -> Int64`
- `def ld_world_save(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], buf: Optional[Pointer[UInt8, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_world_save_size(h: Optional[Pointer[NoneType, MutUntrackedOrigin]]) -> Int64`
- `def ld_world_scene_size(h: Optional[Pointer[NoneType, MutUntrackedOrigin]]) -> Int64`
- `def ld_world_set_gravity(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], gx: Float32, gy: Float32, gz: Float32) -> Int32`
- `def ld_world_set_poses(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], handles: Optional[Pointer[Int64, MutAnyOrigin]], poses7: Optional[Pointer[Float32, MutAnyOrigin]], n: Int64) -> Int64`
- `def ld_world_set_solver(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], iterations: Int32, substeps: Int32) -> Int32`
- `def ld_world_set_streaming(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], spec: Optional[Pointer[Float64, MutAnyOrigin]]) -> Int32`
- `def ld_world_set_unit_scale(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], per_meter: Float32) -> Int32`
- `def ld_world_shift_origin(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], dx: Float32, dy: Float32, dz: Float32) -> Int32`
- `def ld_world_step(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], frame_dt: Float64) -> Int32`
- `def ld_world_step_ticks(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], n: Int32) -> Int32`
- `def ld_world_store_scene(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], rows: Optional[Pointer[UInt8, MutAnyOrigin]], n: Int64, at: Optional[Pointer[Float64, MutAnyOrigin]], rot: Optional[Pointer[Float32, MutAnyOrigin]]) -> Int64`
- `def ld_world_stream(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], at: Optional[Pointer[Float64, MutAnyOrigin]], n: Int64) -> Int64`
- `def ld_world_subscribe_contacts(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], kind_mask: Int32, f: def(Optional[Pointer[NoneType, MutUntrackedOrigin]], I64Ptr, Optional[Pointer[NoneType, MutUntrackedOrigin]]) abi("C") thin -> Int32, user: Optional[Pointer[NoneType, MutUntrackedOrigin]]) -> Int64`
- `def ld_world_subscribe_entity(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], at: Int64, kind_mask: Int32, f: def(Optional[Pointer[NoneType, MutUntrackedOrigin]], I64Ptr, Optional[Pointer[NoneType, MutUntrackedOrigin]]) abi("C") thin -> Int32, user: Optional[Pointer[NoneType, MutUntrackedOrigin]]) -> Int64`
- `def ld_world_sweep_box(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], px: Float32, py: Float32, pz: Float32, hx: Float32, hy: Float32, hz: Float32, qx: Float32, qy: Float32, qz: Float32, qw: Float32, dx: Float32, dy: Float32, dz: Float32, max_t: Float32, mask: UInt32, out_body: Optional[Pointer[Int64, MutAnyOrigin]], out_hit8: Optional[Pointer[Float32, MutAnyOrigin]]) -> Int32`
- `def ld_world_sweep_sphere(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], px: Float32, py: Float32, pz: Float32, r: Float32, dx: Float32, dy: Float32, dz: Float32, max_t: Float32, mask: UInt32, out_body: Optional[Pointer[Int64, MutAnyOrigin]], out_hit8: Optional[Pointer[Float32, MutAnyOrigin]]) -> Int32`
- `def ld_world_tick(h: Optional[Pointer[NoneType, MutUntrackedOrigin]]) -> Int64`
- `def ld_world_transfer_load(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], registered: Optional[Pointer[UInt8, MutAnyOrigin]], data: Optional[Pointer[UInt8, MutAnyOrigin]], n: Int64) -> Int32`
- `def ld_world_transfer_save(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], registered: Optional[Pointer[UInt8, MutAnyOrigin]], buf: Optional[Pointer[UInt8, MutAnyOrigin]], cap: Int64) -> Int64`
- `def ld_world_transfer_size(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], registered: Optional[Pointer[UInt8, MutAnyOrigin]]) -> Int64`
- `def ld_world_unloaded_count(h: Optional[Pointer[NoneType, MutUntrackedOrigin]]) -> Int64`
- `def ld_world_unsubscribe(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], id: Int64) -> Int32`
- `def ld_world_unsubscribe_entity(h: Optional[Pointer[NoneType, MutUntrackedOrigin]], id: Int64) -> Int32`
- `def ld_world_water_tank_count(h: Optional[Pointer[NoneType, MutUntrackedOrigin]]) -> Int64`
- aliases: `ContactFn`, `EntityEventFn`, `F32Ptr`, `F64Ptr`, `Handle`, `HandlePtr`, `I32Ptr`, `I64Ptr`, `LD_EVENT_FLAG_PERSISTENT`, `LD_EVENT_STOP`, `NPtr`, `SystemFn`, `U64Ptr`, `U8Ptr`, `WPtr`

### `embed/characters.mojo`
Characters in an `EmbedWorld` (ROADMAP 17.97): a `gameplay.movement.Mover` and the kinematic capsule that stands for it.
- struct `CharacterSpec` — 4 methods
- struct `WorldCharacter` — 16 methods
- aliases: `MAX_LADDERS`, `MAX_TICKS`

### `embed/cloths.mojo`
Cloth in an `EmbedWorld` (ROADMAP 17.97): `physics.cloth.MeshCloth` held by the world, with its fixed vertices named by body handles.
- struct `ClothFrame` — 3 methods
- struct `ClothPin` — 3 methods
- struct `ClothSpec` — 3 methods
- struct `WorldCloth` — 14 methods
- `def cloth_mesh_error(values: List[Float32], tris: List[Int]) -> String`
- aliases: `CLOTH_WAKE_SPEED`, `MAX_CLOTH_VERTICES`

### `embed/entities.mojo`
The entities of an `EmbedWorld` (ROADMAP 17.97, slice 2; docs/design/17.97-hierarchy-levels.md).
- struct `BodyLocal` : ComponentType — 0 methods
- struct `EntityDim` : ComponentType — 0 methods
- struct `EntityEvent` — 0 methods
- struct `EntityLayer` — 20 methods
- struct `EntityPersistent` : ComponentType — 0 methods
- struct `EntityPose` — 4 methods
- struct `EntityTags` : ComponentType — 0 methods
- struct `EntityWalk` — 1 methods
- struct `FollowPlan` — 0 methods
- struct `LevelMap` — 0 methods
- `def check_dim(dim: Int, plane: Int, what: String)`
- `def pack_entity(e: Entity) -> Int64`
- aliases: `Backend`, `EV_SENT`, `ID`, `NOWHERE`, `NO_ENTITY`

### `embed/history.mojo`
One history for a level (`EmbedWorld`) and the game's own entities (`ecs.world.World`) (ROADMAP 17.43, #83).
- struct `History` — 13 methods
- struct `Part` — 0 methods

### `embed/levels.mojo`
Replacing the level of a world (ROADMAP 17.97, slice 5; docs/design/17.97-hierarchy-levels.md).
- struct `LevelChange` — 0 methods
- `def change_level(mut world: EmbedWorld, doc: SceneDoc) -> LevelChange`
- `def instantiate(mut world: EmbedWorld, doc: SceneDoc, parent: Int64 = Int64(-1)) -> List[Int64]`
- `def load_level(mut world: EmbedWorld, mut director: LevelDirector, cmd: LoadLevel, doc: SceneDoc, mut log: ObjectiveLog) -> LevelChange`

### `embed/navigation.mojo`
Navmesh for the embedding boundary (ROADMAP 12.1): bake from a triangle soup, find a smoothed path.
- struct `EmbedNav` — 2 methods

### `embed/partition.mojo`
World partition for `EmbedWorld` (ROADMAP 17.97, slice 10; docs/design/17.97-hierarchy-levels.md).
- struct `Group` — 4 methods
- `def groups_of(mut world: EmbedWorld) -> List[Group]`
- `def set_streaming(mut world: EmbedWorld, spec: StreamSpec)`
- `def stop_streaming(mut world: EmbedWorld)`
- `def store_scene(mut world: EmbedWorld, doc: SceneDoc, at: WorldPos, rot: Quat = Quat.identity()) -> List[Int]`
- `def stream(mut world: EmbedWorld, observers: List[WorldPos])`

### `embed/ragdoll.mojo`
A ragdoll built through an EmbedWorld (ludens-engine#74): `gameplay.ragdoll.Ragdoll` takes a raw ContactScene6, which an EmbedWorld owns, so a host world could not hold one.
- struct `EmbedRagdoll` — 2 methods
- struct `RagdollShape` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `RagdollSpec` — 4 methods
- aliases: `box`, `sphere`

### `embed/ropes.mojo`
Ropes in an `EmbedWorld` (ROADMAP 17.97): `physics.rope.Rope` held by the world, with ends named by body handles.
- struct `RopeEnd` — 3 methods
- struct `RopeHold` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 2 methods
- struct `RopeSpec` — 1 methods
- struct `WorldRope` — 12 methods
- `def laid(a: Vec3, b: Vec3, spec: RopeSpec, gravity: Vec3) -> List[SIMD[.float32, 4]]`
- aliases: `MAX_ROPE_SEGMENTS`, `body`, `free`, `point`

### `embed/scene_io.mojo`
Scene read/write for an editor (ROADMAP 17.12, ludens-core #82).
- struct `BodyKind` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 2 methods
- struct `BodyProps` — 1 methods
- struct `ChangeKind` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `SceneBody` — 1 methods
- struct `SceneChange` — 0 methods
- struct `SceneCharacter` — 0 methods
- struct `SceneCloth` — 0 methods
- struct `SceneDoc` — 0 methods
- struct `SceneEntity` — 1 methods
- struct `SceneField` — 0 methods
- struct `SceneJoint` — 5 methods
- struct `SceneMaterial` — 0 methods
- struct `SceneMember` — 0 methods
- struct `ScenePin` — 0 methods
- struct `SceneRope` — 0 methods
- struct `SceneRopeEnd` — 0 methods
- `def add_body_record(mut world: EmbedWorld, s: SceneBody) -> Int64`
- `def body_equal(a: SceneBody, b: SceneBody) -> Bool`
- `def body_record(world: EmbedWorld, h: Int64) -> SceneBody`
- `def check_assets(world: EmbedWorld, doc: SceneDoc, at: Quat = Quat.identity())`
- `def export_body(world: EmbedWorld, i: Int) -> SceneBody`
- `def export_scene(world: EmbedWorld) -> SceneDoc`
- `def fill_scene(mut world: EmbedWorld, doc: SceneDoc, parent: Int64, at: EntityPose, entities: Bool) -> List[Int64]`
- `def import_scene(mut world: EmbedWorld, doc: SceneDoc)`
- `def refresh_flags(mut world: EmbedWorld)`
- `def restore_body(mut world: EmbedWorld, h: Int64, s: SceneBody)`
- `def same_shape(a: SceneBody, b: SceneBody) -> Bool`
- `def scene_apply(base: List[SceneField], changes: List[SceneChange]) -> List[SceneField]`
- `def scene_diff(a: List[SceneField], b: List[SceneField]) -> List[SceneChange]`
- `def scene_from_fields(fields: List[SceneField]) -> SceneDoc`
- `def scene_to_fields(doc: SceneDoc) -> List[SceneField]`
- `def validate_scene(doc: SceneDoc)`
- `def write_body_record(mut world: EmbedWorld, h: Int64, s: SceneBody, refresh: Bool = True, wake: Bool = True)`
- aliases: `SCENE_FORMAT_VERSION`, `added`, `box`, `capsule`, `changed`, `heightfield`, `hull`, `mesh`, `removed`, `sphere`

### `embed/stream_rows.mojo`
What an `EmbedWorld` keeps of the parts of it that are not loaded (ROADMAP 17.97, slice 10).
- struct `GroupKind` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 2 methods
- struct `Parcel` — 0 methods
- struct `ParcelContents` — 0 methods
- struct `ParcelLink` — 0 methods
- struct `StreamEvent` — 1 methods
- struct `StreamSpec` — 2 methods
- struct `StreamState` — 6 methods
- struct `WorldBox` — 4 methods
- aliases: `fixed`, `small`, `wide`

### `embed/transfer.mojo`
Hand a world to a new module instance (ROADMAP 17.91, ludens-core #84).
- struct `TransferInfo` — 0 methods
- `def settings_hash(world: EmbedWorld) -> UInt64`
- `def transfer_check(world: EmbedWorld, blob: List[UInt8], registered: List[String]) -> Int`
- `def transfer_info(blob: List[UInt8]) -> TransferInfo`
- `def transfer_load(mut world: EmbedWorld, blob: List[UInt8], registered: List[String])`
- `def transfer_save(world: EmbedWorld, registered: List[String]) -> List[UInt8]`
- `def transfer_status_name(status: Int) -> String`
- aliases: `TRANSFER_MAGIC`, `TRANSFER_VERSION`, `XFER_CORRUPT`, `XFER_MAGIC`, `XFER_OK`, `XFER_REGISTRATION`, `XFER_SCALAR`, `XFER_SETTINGS`, `XFER_TRUNCATED`, `XFER_VERSION`

### `embed/undo.mojo`
Undo and redo for edits to a world (ROADMAP 17.43, ludens-core #83).
- trait `EditLog` — 0 methods
- struct `Outcome` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- struct `Snapshot` : Equatable — 2 methods
- struct `SnapshotStep` — 0 methods
- struct `SnapshotUndo` : EditLog — 24 methods
- struct `UndoLog` : EditLog — 27 methods
- aliases: `NAMED_BODY`, `NAMED_CLOTH`, `NAMED_ENTITY`, `NAMED_JOINT`, `NAMED_NEW`, `NAMED_ROPE`, `NAMED_TANK`, `NO_LIMIT`, `cancelled`, `joined`, `nothing`, `step`

### `embed/undo_apply.mojo`
Putting the world on one side of a step of `embed.undo.UndoLog` (ROADMAP 17.43).
- struct `Bodies` — 2 methods
- `def apply(mut st: Step, mut world: EmbedWorld, undo: Bool, f: Fields)`
- `def check(st: Step, world: EmbedWorld, undo: Bool, f: Fields)`
- `def look(st: Step, mut world: EmbedWorld)`

### `embed/undo_level.mojo`
An open transaction of `embed.undo.UndoLog` (ROADMAP 17.43): what was named to it, as it was before the edit, and the columns of the whole world that an edit of one body can change elsewhere, from when it was opened.
- struct `BodyBefore` — 0 methods
- struct `ClothBefore` — 0 methods
- struct `EntityBefore` — 0 methods
- struct `JointBefore` — 0 methods
- struct `Level` — 12 methods
- struct `RopeBefore` — 0 methods
- struct `TankBefore` — 0 methods

### `embed/undo_rows.mojo`
What `embed.undo.UndoLog` keeps of each kind of thing in the world, as it is at one time (ROADMAP 17.43): the row of a body, of a joint, of a contact rule, the heights of a piece of terrain.
- struct `DriveRow` — 1 methods
- struct `EntityRow` — 1 methods
- struct `Fields` — 1 methods
- struct `Ground` — 2 methods
- struct `MaterialRow` : Equatable — 1 methods
- struct `MeshPart` — 0 methods
- struct `Rest` — 2 methods
- struct `RuleRow` — 2 methods
- struct `SleepState` : Equatable — 0 methods
- struct `SlotRow` — 0 methods
- struct `Tables` — 0 methods
- `def drive_rows(world: EmbedWorld) -> List[DriveRow]`
- `def due_of(world: EmbedWorld, e: Entity) -> UInt64`
- `def entity_row(world: EmbedWorld, e: Entity) -> EntityRow`
- `def field_of(world: EmbedWorld, h: Int64) -> Int`
- `def has_part(shape: ShapeKind) -> Bool`
- `def is_field(world: EmbedWorld, h: Int64, nx: Int, nz: Int) -> Bool`
- `def joint_at_rest(world: EmbedWorld, c: Int) -> JointRow`
- `def rule_row(world: EmbedWorld, k: Int) -> RuleRow`
- `def same_drives(a: List[DriveRow], b: List[DriveRow], values: Bool) -> Bool`
- `def sleep_of(world: EmbedWorld, i: Int) -> SleepState`
- `def slot_row(world: EmbedWorld, i: Int) -> SlotRow`
- `def stand(r: BodyRow[QuatBody6]) -> UInt64`
- `def stand_of(world: EmbedWorld, i: Int) -> UInt64`
- aliases: `LOST`, `NOBODY`, `NO_SPAN`, `O`, `W_BODY`, `W_COLD`, `W_HOST`, `W_SHAPE`, `W_TIER`, `W_WAKE`

### `embed/undo_step.mojo`
One step of `embed.undo.UndoLog` (ROADMAP 17.43): what it holds and how it is made.
- struct `BodyEdit` — 3 methods
- struct `CharacterEdit` — 0 methods
- struct `ClothEdit` — 0 methods
- struct `Extra` — 4 methods
- struct `GroundEdit` — 1 methods
- struct `Image` — 0 methods
- struct `JointEdit` — 1 methods
- struct `MaterialEdit` — 0 methods
- struct `MeshEdit` — 0 methods
- struct `RopeEdit` — 1 methods
- struct `RuleEdit` — 0 methods
- struct `SleepEdit` — 0 methods
- struct `SoftEdits` — 1 methods
- struct `Step` — 6 methods
- struct `TankEdit` — 0 methods
- `def close(level: Level, world: EmbedWorld, f: Fields) -> Step`
- `def join(mut a: Step, b: Step, f: Fields) -> Bool`
- `def mark_rest(mut st: Step, world: EmbedWorld, f: Fields)`
- aliases: `REST_BLOCK`

### `embed/undo_tree.mojo`
The entities in a step of `embed.undo.UndoLog` (ROADMAP 17.43): which came and went, what changed about them, and the edges between them (parent and child, group and member).
- struct `EntityEdit` — 4 methods
- struct `Family` — 2 methods
- struct `TreeEdit` — 5 methods
- `def bare_ones(tree: List[TreeEdit]) -> List[Int64]`
- `def check_tree(t: TreeEdit, d: FieldDiffs, removed: List[Int64], world: EmbedWorld, undo: Bool, f: Fields)`
- `def close_tree(level: Level, world: EmbedWorld, f: Fields, mut d: FieldDiffs, mut turned: Dict[Int64, Bool]) -> TreeEdit`
- `def join_tree(mut a: TreeEdit, da: FieldDiffs, b: TreeEdit, db: FieldDiffs, mut all: FieldDiffs, f: Fields)`
- `def moved_by(t: TreeEdit, d: FieldDiffs, f: Fields) -> List[Int]`
- `def on_the_way(t: TreeEdit, world: EmbedWorld, undo: Bool) -> Dict[Int, Bool]`
- `def put_entities(t: TreeEdit, missing: List[ListEntry], mut world: EmbedWorld, undo: Bool)`
- `def put_fields(t: TreeEdit, d: FieldDiffs, mut world: EmbedWorld, undo: Bool, f: Fields)`
- `def take_entities(mut t: TreeEdit, removed: List[Int64], mut world: EmbedWorld, undo: Bool) -> List[ListEntry]`
- aliases: `NONE`

### `embed/water_tanks.mojo`
3-D water in an `EmbedWorld` (ROADMAP 17.97): `physics.flip_water` tanks that push the world's bodies and are pushed.
- struct `TankSpec` — 1 methods
- struct `WaterFill` — 2 methods
- struct `WorldTank` — 7 methods
- aliases: `MAX_TANK_CELLS`, `TANK_WAKE`

### `embed/world.mojo`
The embedding world (ROADMAP 12.1): the value-semantics API that `embed/capi.mojo` exports one-to-one as C functions.
- struct `BodyState` — 0 methods
- struct `BubbleRec` — 0 methods
- struct `EmbedWorldOf` — 133 methods
- struct `FractureRec` — 0 methods
- struct `RayResult` — 0 methods
- struct `SweepResult` — 0 methods
- struct `TickEvent` — 0 methods
- `def asset_text(asset: UInt64) -> String`
- `def dequantize_rotation(r: List[Int], scale: Float32 = 1.0E+6) -> Quat`
- `def pack_body(id: BodyId) -> Int64`
- `def quantize_rotation(rot: Quat, scale: Float32 = 1.0E+6) -> List[Int]`
- `def save_excludes() -> List[String]`
- `def teleport_rotation(rot: Quat) -> Quat`
- `def unpack_body(h: Int64) -> BodyId`
- aliases: `ABI_MAJOR`, `ABI_MINOR`, `EVENT_BEGAN`, `EVENT_ENDED`, `EVENT_STAY`, `EmbedWorld`, `LD_ERR_ARG`, `LD_ERR_BUFFER`, `LD_ERR_CALLBACK`, `LD_ERR_FORMAT`, `LD_ERR_HANDLE`, `LD_ERR_STALE`, `LD_ERR_STATE`, `LD_ERR_THREAD`, `LD_OK`, `PHASE_POST`, `PHASE_PRE`

### `embed/world_error.mojo`
The error of the embedding boundary (ROADMAP 12.1): what a call was refused for, and the text for the host.
- struct `WorldError` : Writable — 2 methods
- struct `WorldErrorKind` : EnumLike, Equatable, Hashable, RegisterPassable, TrivialRegisterPassable, Writable, __Enum — 0 methods
- aliases: `refused`, `stale`

## oop (layer 6) — 2 modules, 8 public declarations

### `oop/engine.mojo`
A plain object-oriented game engine — the non-ECS baseline.
- struct `FatObject` — 1 methods
- struct `FatScene` — 4 methods
- struct `GameObject` — 2 methods
- struct `Scene` — 6 methods
- aliases: `PAYLOAD_WORDS`

### `oop/rules_oop.mojo`
Object-oriented baseline for the duration-buff and periodic-damage subset of `gameplay/rules.mojo` (ROADMAP 17.70 (b), paradigm comparison).
- struct `OopCharacter` — 5 methods
- struct `OopEffect` — 0 methods
- aliases: `FX`

## harness (layer infra) — 6 modules, 28 public declarations

### `harness/adjoint_cases.mojo`
A program with products for the generated adjoint (`physics/adjoint.mojo`), and the same computation over any coefficient, for `test_adjoint` and `bench_diffsim` (ROADMAP 17.84).
- `def drag_consts(dt: Float32) -> Array[Float32, Int(3)]`
- `def drag_generated(start: Array[Float32, Int(5)], steps: Int, dt: Float32, mut grad: Array[Float32, Int(5)]) -> Real`
- `def drag_rollout[F: SolverField](start: List[F], steps: Int, dt: Float32) -> F`
- `def run_program[F: SolverField](prog: List[Int], consts: List[Float32], mut reg: List[F])`
- aliases: `DRAG_NCONST`, `DRAG_NREG`, `DRAG_PROGRAM`

### `harness/bench.mojo`
A tiny benchmarking harness: collect timed rows, render a Markdown table.
- struct `ABResult` — 3 methods
- struct `BenchRow` — 2 methods
- struct `BenchTable` — 3 methods
- `def measure[F: def() -> None](body: F, warmup: Int = Int(3), reps: Int = Int(20)) -> Int`
- `def measure_ab[FA: def() -> None, FB: def() -> None](a: FA, b: FB, rounds: Int = Int(15), warmup: Int = Int(3)) -> ABResult`
- `def now() -> Int`

### `harness/columns.mojo`
Field names of a struct by reflection, for tests that check a list written by hand against the struct it describes.
- `def field_names[T: AnyType]() -> List[String]`
- `def list_columns[T: AnyType]() -> List[String]`

### `harness/gradcheck.mojo`
Shared gradient check (ROADMAP 17.84).
- trait `GradProblem` — 0 methods
- struct `GradReport` — 1 methods
- `def default_steps() -> List[Float64]`
- `def gradcheck[P: GradProblem](p: P, x: List[Float64], steps: List[Float64]) -> GradReport`
- `def max_rel_diff(a: List[Float64], b: List[Float64]) -> Float64`

### `harness/meshes.mojo`
Closed triangle meshes used as fixtures by the fracture tests and bench (ROADMAP 17.5): flat Float64 vertices and Int indices, CCW from outside.
- struct `MeshData` — 2 methods
- `def box_mesh(hx: Float64, hy: Float64, hz: Float64) -> MeshData`
- `def l_prism(thick: Float64) -> MeshData`
- `def prism(outline: List[Float64], tris: List[Int], z0: Float64, z1: Float64) -> MeshData`
- `def u_prism(thick: Float64) -> MeshData`

### `harness/runner.mojo`
A tiny test harness for ludens-core.
- struct `Suite` — 7 methods
- `def fuzz_seed(default: UInt64) -> UInt64`
- aliases: `DEVICE_TAG`
