"""Contact constraints and their sequential-impulse solve (audit F11, cluster
1 + 8): the constraint record, its prep from raw collision geometry, warm
starting, the soft (Box2D v3 / Solver2D) normal + Coulomb friction solve, the
graph-coloured and colour-parallel sweeps, and the restitution pass.

Every function here is a free function over a `BodySet` view plus a slice of
`ContactConstraint`s -- nothing reads a `ContactScene6`. That is the shape the
Wave B items need: a GPU contact solver (17.17) and a batched world layout
(17.18) swap the body storage, and a differentiable solve (17.20) swaps the
scalar ring, without rewriting a 2 800-line scene. `ContactScene6` in
`physics/solver6.mojo` now only composes these calls; the arithmetic, and
therefore every result, is unchanged (the golden test output is the identity
gate for the move).
"""

from std.math import sqrt
from scheduler.dispatch import Dispatch, Task, dispatch_for
from geometry.vec import Real, Vec3, dot, cross, tangent_basis
from collision.manifold import ContactManifold
from collision.contact_gen import RawContact
from collision.contact_events import pack_key
from collision.collider_set import ColliderSet, ShapeKind
from .rigid6 import Body6, InvInertiaW
from .body_set import BodySet
from collision.material import combine

# ROADMAP 17.50: a contact point whose tangential speed at prep is below
# this grips with the static coefficient (m/s). Prep runs before the frame's
# gravity is integrated, so a resting point reads ~0 here.
comptime _STICK_V: Real = 0.01
# Adhesion (17.50) holds a point whose separation is within this gap (m).
comptime _ADH_GAP: Real = 0.01
comptime _BLOCK_EPS: Real = 1e-4  # 17.50 block solver diagonal regularisation (relative)

# Per-step contact features as a compile-time bit set (ROADMAP 17.98): the
# sweeps read `BodySet` once per call and run a kernel specialised for the set
# bits, so `solve_contact`'s per-pair, per-iteration body has no test for a
# feature that is off. Each bit only removes code that the run-time flag
# skipped anyway, so every flag combination is bit-identical to before.
comptime CF_MODEL = 1  # `bset.any_contact_model`: static friction, rolling, per-body softness, adhesion
comptime CF_ELLIPTIC = 2  # `bset.cone`: elliptic friction cone
comptime CF_BLOCK = 4  # `bset.block`: block normal solve of multi-point manifolds


def contact_features[B: Body6](bset: BodySet[B]) -> Int:
    """The `CF_*` bits of the run-time flags in `bset`."""
    var f = 0
    if bset.any_contact_model:
        f |= CF_MODEL
    if bset.cone == .elliptic:
        f |= CF_ELLIPTIC
    if bset.block:
        f |= CF_BLOCK
    return f


@fieldwise_init
struct ContactConstraint(Copyable, ImplicitlyCopyable, Movable):
    var a: Int
    var b: Int
    # Sub-key within the pair. Zero for shape-vs-shape, which produces one
    # manifold; for static mesh contact it is the triangle index, because one
    # crate resting on a level touches several triangles at once and each is a
    # separate manifold. Without it every one of them would inherit the first
    # cached entry's impulses and warm-starting would fight itself.
    var feat: Int
    var m: ContactManifold[3]
    var acc: Array[Real, 4]  # per-point accumulated normal impulse
    var acc_t1: Array[Real, 4]  # accumulated friction impulses
    var acc_t2: Array[Real, 4]
    # Body-frame contact anchors (Box2D scheme): both coincide with the
    # manifold point at prep; per-substep world separation is re-derived from
    # the CURRENT poses, so tilting a body deepens its near edge and the bias
    # produces a restoring torque (frozen depths cannot — towers slowly tip).
    var ra: Array[Vec3, 4]
    var rb: Array[Vec3, 4]
    # ROADMAP 17.19: round shapes (sphere, capsule). For them `ra` / `rb` is
    # the closest point on the shape's CORE (sphere centre, capsule segment)
    # in the body frame, and `oa` / `ob` the world-frame offset from that core
    # point to the contact point, which does NOT turn with the body. A rolling
    # ball's contact stays under its centre; with a body-frame anchor the
    # point rotated forward each substep, friction acted ahead of the true
    # contact and braked the roll, and the anchor's lift sank the ball. Zero
    # for every other shape, where the anchor is the body-frame point as before,
    # but for `oa` of two hulls with a gap between them: the gap (#401).
    var oa: Array[Vec3, 4]
    var ob: Array[Vec3, 4]
    # Restitution (Box2D v3 scheme): the approach speed captured at prep time
    # drives a dedicated post-substep pass toward v_target = -e·vn0. Neither
    # field is warm-start-inherited — both are per-frame.
    var vn0: Array[Real, 4]
    var racc: Array[Real, 4]
    # Contact modification (ROADMAP 17.26), set per frame by a
    # `ContactRule` and never inherited from the cache: the tangential
    # velocity of b's surface relative to a's that friction should match (a
    # conveyor belt), and a friction coefficient replacing the combined one
    # (< 0 = none).
    var vsurf: Vec3
    var mu_override: Real
    # ROADMAP 17.49 report: this step's normal impulse per point (restitution
    # included), the summed friction impulse vector, and the time they cover.
    # Built by `accumulate_step_impulse` / `add_restitution_impulse`, never
    # inherited from the cache.
    var jn: Array[Real, 4]
    var jf: Vec3
    var span: Real
    # ROADMAP 17.52: semi-axes of side a / b when it is an ellipsoid (zero
    # otherwise). Its anchor is then re-taken every substep as its support
    # point along the normal under the current orientation: on a rocking
    # ellipsoid the contact slides over the surface, and the sphere's fixed
    # world offset pumped energy in (+2.6 % in 4 s at 60 Hz).
    var ea: Vec3
    var eb: Vec3
    # ROADMAP 17.50, read only when `bset.any_contact_model`: the pair's
    # accumulated rolling (tangential) and spin (normal) angular impulses,
    # warm-started each substep like the friction accumulators but never
    # inherited across frames, and a bit per point set at prep when its
    # tangential speed is below `_STICK_V` (static friction applies then).
    var roll_acc: Vec3
    var spin_acc: Real
    var stick: Int
    # ROADMAP 17.50: contact softness from the touched mesh triangle's
    # material (`ContactScene6.set_material_softness`); hertz 0 = none.
    var soft_hz: Real
    var soft_zeta: Real
    # ROADMAP 17.19 (A2): the upward force this pair's report carries from a
    # scaled body's excess weight (`ContactScene6._report_excess`), set per
    # step when `max_mass_ratio` is on. `excess_up` is the body it supports
    # (-1 = none). Read by `contacts_of` only; the solver never reads it.
    var excess: Vec3
    var excess_up: Int
    # ROADMAP 17.19 (5): the held report load. `jn` / `jf` / `span` / `excess`
    # above are this step's live values, zero for a pair the solver skipped
    # because both sides are inert -- and the event stream must keep seeing
    # zero there. `hold_*` is the snapshot of the last step this pair was
    # solved (`ContactScene6._hold_loads`), carried by the warm-start match,
    # and read only by `contacts_of` while the pair is inert. Serialized with
    # the cache (snapshot format 6), so a loaded sleeping pair keeps reporting.
    var hold_jn: Array[Real, 4]
    var hold_jf: Vec3
    var hold_span: Real
    var hold_excess: Vec3
    var hold_excess_up: Int
    # #358: its points are solved together this step (`_flat_blow`).
    var hit: Bool

    def __init__(out self, *, copy: Self):
        """Explicit copy: `Array` is not `ImplicitlyCopyable` in
        Mojo 1.0, so a struct holding one gets no synthesised copy."""
        self.a = copy.a
        self.b = copy.b
        self.feat = copy.feat
        self.m = copy.m.copy()
        self.acc = copy.acc.copy()
        self.acc_t1 = copy.acc_t1.copy()
        self.acc_t2 = copy.acc_t2.copy()
        self.ra = copy.ra.copy()
        self.rb = copy.rb.copy()
        self.oa = copy.oa.copy()
        self.ob = copy.ob.copy()
        self.vn0 = copy.vn0.copy()
        self.racc = copy.racc.copy()
        self.vsurf = copy.vsurf
        self.mu_override = copy.mu_override
        self.jn = copy.jn.copy()
        self.jf = copy.jf
        self.span = copy.span
        self.ea = copy.ea
        self.eb = copy.eb
        self.roll_acc = copy.roll_acc
        self.spin_acc = copy.spin_acc
        self.stick = copy.stick
        self.soft_hz = copy.soft_hz
        self.soft_zeta = copy.soft_zeta
        self.excess = copy.excess
        self.excess_up = copy.excess_up
        self.hold_jn = copy.hold_jn.copy()
        self.hold_jf = copy.hold_jf
        self.hold_span = copy.hold_span
        self.hold_excess = copy.hold_excess
        self.hold_excess_up = copy.hold_excess_up
        self.hit = copy.hit


@always_inline
def _cs[B: Body6](bset: BodySet[B], i: Int) -> Real:
    """Contact mass scale of body i (`SolverConfig.max_mass_ratio`, 17.19):
    its inverse mass and inertia in contact rows are multiplied by this
    (<= 1). 1 when the option is off; x * 1 is exact, so an unscaled step
    is bit-identical to one without the option."""
    return bset.cscale[i] if bset.mass_ratio > 0 else Real(1)


def contact_island[B: Body6](bset: BodySet[B], pr: ContactConstraint) -> Int:
    """The island a contact belongs to: its dynamic side's label."""
    return bset.island[pr.a] if bset.is_dynamic(pr.a) else bset.island[pr.b]


def island_color(label: Int) -> SIMD[DType.float32, 4]:
    """Debug-draw colour of an island label: a 6-colour palette keyed by
    label mod 6 (white for -1). Shared by the scene's debug draw and
    `physics.capture.draw_frame`."""
    var lbl = label % 6 if label >= 0 else 5
    match lbl:
        case 0:
            return SIMD[DType.float32, 4](1, 0, 0, 1)
        case 1:
            return SIMD[DType.float32, 4](0, 1, 0, 1)
        case 2:
            return SIMD[DType.float32, 4](0, 0, 1, 1)
        case 3:
            return SIMD[DType.float32, 4](1, 1, 0, 1)
        case 4:
            return SIMD[DType.float32, 4](0, 1, 1, 1)
        case _:
            return SIMD[DType.float32, 4](1, 1, 1, 1)


def make_sensor_contact(rc: RawContact) -> ContactConstraint:
    """Wrap a sensor overlap: all-zero accumulators/anchors, matching the
    original inline construction exactly -- a sensor never receives an
    impulse, so it never needs an anchor or an approach-speed prep."""
    return ContactConstraint(
        rc.a, rc.b, rc.feat, rc.m,
        Array[Real, 4](fill=0),
        Array[Real, 4](fill=0),
        Array[Real, 4](fill=0),
        Array[Vec3, 4](fill=Vec3(0, 0, 0, 0)),
        Array[Vec3, 4](fill=Vec3(0, 0, 0, 0)),
        Array[Vec3, 4](fill=Vec3(0, 0, 0, 0)),
        Array[Vec3, 4](fill=Vec3(0, 0, 0, 0)),
        Array[Real, 4](fill=0),
        Array[Real, 4](fill=0),
        Vec3(0, 0, 0, 0),
        Real(-1),
        Array[Real, 4](fill=0),
        Vec3(0, 0, 0, 0),
        Real(0),
        Vec3(0, 0, 0, 0),
        Vec3(0, 0, 0, 0),
        Vec3(0, 0, 0, 0),
        Real(0),
        0,
        Real(0),
        Real(0),
        Vec3(0, 0, 0, 0),
        -1,
        Array[Real, 4](fill=0),
        Vec3(0, 0, 0, 0),
        Real(0),
        Vec3(0, 0, 0, 0),
        -1,
        False,
    )


struct KeyIndex(Movable):
    """Contact key -> list position, rebuilt every step in memory it keeps (ROADMAP 17.79). A `Dict` built per step
    allocates its table each time. Open addressing over a power-of-two table at most half full; `reset` empties it in
    O(1) by moving to a new stamp. Lookups write nothing, so workers may share it."""

    var _key: List[Int]
    var _val: List[Int]
    var _stamp: List[Int]
    var _now: Int

    def __init__(out self):
        self._key = List[Int]()
        self._val = List[Int]()
        self._stamp = List[Int]()
        self._now = 0

    def reset(mut self, n: Int):
        """Empty, with room for `n` different keys."""
        self._now += 1
        if len(self._key) >= 2 * n and len(self._key) > 0:
            return
        var cap = max(len(self._key), 16)
        while cap < 2 * n:
            cap *= 2
        self._key = List[Int](length=cap, fill=0)
        self._val = List[Int](length=cap, fill=0)
        self._stamp = List[Int](length=cap, fill=0)
        self._now = 1

    @always_inline
    def _slot(self, k: Int) -> Int:
        """The slot that holds `k`, or the free one where it would go."""
        var mask = len(self._key) - 1
        var h = UInt64(k) * 0x9E3779B97F4A7C15
        var s = Int(h ^ (h >> 32)) & mask
        while self._stamp[s] == self._now and self._key[s] != k:
            s = (s + 1) & mask
        return s

    def put(mut self, k: Int, v: Int):
        """Set `k` to `v`, replacing what it held."""
        var s = self._slot(k)
        self._stamp[s] = self._now
        self._key[s] = k
        self._val[s] = v

    def get(self, k: Int, default: Int) -> Int:
        if len(self._key) == 0:
            return default
        var s = self._slot(k)
        return self._val[s] if self._stamp[s] == self._now else default


def sort_keys(mut keys: List[Int], tmp: Span[Int, MutUnsafeUntrackedOrigin]):
    """Ascending sort by merging the runs already present, two at a time, through `tmp` (at least `len(keys)` long).
    A step's contact keys come out of the pair loop nearly sorted, so one or two passes do; the standard `sort`
    allocates (ROADMAP 17.79)."""
    var n = len(keys)
    while True:
        var i = 0
        var merges = 0
        while i < n:
            var mid = i + 1
            while mid < n and keys[mid - 1] <= keys[mid]:
                mid += 1
            if mid == n:
                break
            var end = mid + 1
            while end < n and keys[end - 1] <= keys[end]:
                end += 1
            # the first run moves to `tmp`; the write position never passes the second run's read position
            for k in range(i, mid):
                tmp[k - i] = keys[k]
            var x = 0
            var nx = mid - i
            var y = mid
            var w = i
            while x < nx:
                if y < end and keys[y] < tmp[x]:
                    keys[w] = keys[y]
                    y += 1
                else:
                    keys[w] = tmp[x]
                    x += 1
                w += 1
            merges += 1
            i = end
        if merges == 0:
            return


def cache_index(cache: List[ContactConstraint], mut idx: KeyIndex):
    """First cache position `c` of each (a, b, feat) key, as `2 c`, or
    `2 c + 1` when the key occurs again later -- built once per frame so the
    warm-start match is a lookup instead of a scan per new contact (audit
    F22: that scan made collection O(pairs x cache)). The low bit bounds the
    scan: a contact whose point count changed matches nothing, and used to
    walk to the end of the cache to find that out (400 bodies in a 600 m/s
    pile-up, 79519 cached contacts: one step took 19 s, ROADMAP 17.46)."""
    idx.reset(len(cache))
    for c in range(len(cache)):
        var k = pack_key(cache[c].a, cache[c].b, cache[c].feat)
        var first = idx.get(k, -1)
        idx.put(k, 2 * c if first < 0 else first | 1)


def round_core[B: Body6](
    bset: BodySet[B], colliders: ColliderSet, i: Int, p: Vec3, n: Vec3 = Vec3(0, 0, 0, 0),
    child: Int = -1,
) -> Optional[Vec3]:
    """Body-frame core point of a round collider nearest to world point
    `p` -- the sphere's centre, or the clamped point on a capsule's local-y
    segment -- or None for any other shape (ROADMAP 17.19). A cylinder
    (17.52) counts as round when the contact normal `n` is across its axis
    (a side contact), not on its flat end caps. For a compound (17.44)
    `child` names the child that touched: a sphere child's centre or the
    clamped point on a capsule child's axis, in the body frame."""
    var k = colliders.shape[i]
    if k == ShapeKind.compound:
        if child < 0 or child >= colliders.kid_count(i):
            return None
        var d = colliders.kid(i, child)
        var r = colliders.comp_first[colliders.mesh_id[i]] + child
        var lp = colliders.kid_pos[r]
        if d.kind == ShapeKind.sphere:
            return lp
        if d.kind == ShapeKind.capsule:
            var ax = colliders.kid_rot[r].rotate(Vec3(0, 1, 0, 0))
            var y = dot(bset.bodies[i].to_local(p) - lp, ax)
            return lp + ax * min(max(y, -d.half[1]), d.half[1])
        return None
    var rr = colliders.round_radius(i)
    if rr > 0:
        var o = bset.bodies[i].act(Vec3(0, 0, 0, 0))
        var axis = bset.bodies[i].act(Vec3(0, 1, 0, 0)) - o
        if abs(dot(n, axis)) >= 0.5:
            return None
        var hl = colliders.half[i][1]
        var y = bset.bodies[i].to_local(p)[1]
        return Vec3(0, min(max(y, -hl), hl), 0, 0)
    if k == ShapeKind.sphere or k == ShapeKind.ellipsoid:
        return Vec3(0, 0, 0, 0)
    if k == ShapeKind.capsule:
        var hl = colliders.half[i][1]
        var y = bset.bodies[i].to_local(p)[1]
        return Vec3(0, min(max(y, -hl), hl), 0, 0)
    return None


def round_reach[B: Body6](
    bset: BodySet[B], colliders: ColliderSet, i: Int, n: Vec3, child: Int = -1
) -> Real:
    """How far round collider `i`'s surface lies from its core point along
    unit world direction `n`: the radius, or for an ellipsoid (17.52) its
    support function |diag(radii) R^T n|."""
    if colliders.shape[i] == ShapeKind.compound and child >= 0:
        return colliders.kid(i, child).half[0]  # sphere / capsule child radius
    if colliders.shape[i] == ShapeKind.ellipsoid:
        var o = bset.bodies[i].act(Vec3(0, 0, 0, 0))
        var ln = bset.bodies[i].to_local(o + n)
        var h = colliders.half[i]
        return sqrt((h[0] * ln[0]) ** 2 + (h[1] * ln[1]) ** 2 + (h[2] * ln[2]) ** 2)
    var rr = colliders.round_radius(i)
    return rr if rr > 0 else colliders.half[i][0]


def anchor_world[B: Body6](
    bset: BodySet[B], i: Int, r: Vec3, o: Vec3,
    e: Vec3 = Vec3(0, 0, 0, 0), toward: Vec3 = Vec3(0, 0, 0, 0),
) -> Vec3:
    """World position of a contact anchor: body-frame point `r` under the
    current pose, plus the world-frame round-shape offset `o` (zero for
    non-round shapes, so this is `act(r)` exactly). An ellipsoid side (its
    semi-axes `e` nonzero) anchors at its current support point along unit
    `toward` instead (17.52)."""
    if e[0] > 0:
        var c = bset.bodies[i].act(Vec3(0, 0, 0, 0))
        var ln = bset.bodies[i].to_local(c + toward)
        var q = Vec3(e[0] * e[0] * ln[0], e[1] * e[1] * ln[1], e[2] * e[2] * ln[2], 0)
        var l = sqrt((e[0] * ln[0]) ** 2 + (e[1] * ln[1]) ** 2 + (e[2] * ln[2]) ** 2)
        if l > Real(1e-12):
            return bset.bodies[i].act(q / l)
    return bset.bodies[i].act(r) + o


def make_contact[B: Body6](
    bset: BodySet[B],
    colliders: ColliderSet,
    cache: List[ContactConstraint],
    cidx: KeyIndex,
    rc: RawContact,
    warm: Bool,
    match_scale: Real = 1,
) -> ContactConstraint:
    """Wrap raw contact geometry (`collision.contact_gen.RawContact`)
    into a solved `ContactConstraint`: body-frame anchors and approach-speed prep
    (need `Body6.to_local`/`velocity_at`), then a warm-start match
    against last frame's cache (need `cache`) -- the two things
    `contact_gen` cannot do without seeing physics.

    For a mesh contact `rc.b` is always static, so `vb0` below is always
    the zero it starts as -- the same value the old mesh-specific path
    got from `dot(-va0, normal)`, just via the shared formula."""
    var pr = ContactConstraint(
        rc.a, rc.b, rc.feat, rc.m,
        Array[Real, 4](fill=0),
        Array[Real, 4](fill=0),
        Array[Real, 4](fill=0),
        Array[Vec3, 4](fill=Vec3(0, 0, 0, 0)),
        Array[Vec3, 4](fill=Vec3(0, 0, 0, 0)),
        Array[Vec3, 4](fill=Vec3(0, 0, 0, 0)),
        Array[Vec3, 4](fill=Vec3(0, 0, 0, 0)),
        Array[Real, 4](fill=0),
        Array[Real, 4](fill=0),
        Vec3(0, 0, 0, 0),
        Real(-1),
        Array[Real, 4](fill=0),
        Vec3(0, 0, 0, 0),
        Real(0),
        Vec3(0, 0, 0, 0),
        Vec3(0, 0, 0, 0),
        Vec3(0, 0, 0, 0),
        Real(0),
        0,
        Real(0),
        Real(0),
        Vec3(0, 0, 0, 0),
        -1,
        Array[Real, 4](fill=0),
        Vec3(0, 0, 0, 0),
        Real(0),
        Vec3(0, 0, 0, 0),
        -1,
        False,
    )
    if colliders.shape[rc.a] == ShapeKind.ellipsoid:
        pr.ea = colliders.half[rc.a]
    if colliders.shape[rc.b] == ShapeKind.ellipsoid:
        pr.eb = colliders.half[rc.b]
    # 17.44: which child of a compound made this contact (the feat encodings
    # of `contact_gen.try_compound_pair` and `try_mesh_pair`)
    var kid_a = -1
    var kid_b = -1
    var sa = colliders.shape[rc.a]
    var sb0 = colliders.shape[rc.b]
    var on_mesh = sb0 == ShapeKind.trimesh or sb0 == ShapeKind.heightfield
    if sa == ShapeKind.compound or sb0 == ShapeKind.compound:
        if sb0 == ShapeKind.trimesh or sb0 == ShapeKind.heightfield:
            kid_a = rc.feat >> 16
        elif sa != ShapeKind.sdf and sb0 != ShapeKind.sdf and rc.feat >= 1:
            kid_a = (rc.feat - 1) // 1024
            kid_b = (rc.feat - 1) % 1024
    for k in range(rc.m.count):
        var p = rc.m.points[k]
        var ca = round_core(bset, colliders, rc.a, p, rc.m.normal, kid_a)
        var cb = round_core(bset, colliders, rc.b, p, rc.m.normal, kid_b)
        # A round side's lever arm must reach its real surface: the
        # narrowphase puts a point between two balls midway, a gap away from
        # both, and one between a ball and a box on the box; friction at a
        # distance r + gap makes a ball roll at omega * (r + gap) == v. Slide the
        # point along the normal (both anchors together, so separation is
        # unchanged) to the round surface, or midway between two of them.
        if ca or cb:
            var n = rc.m.normal
            var target = Real(0)
            if case .some(wa) = ca:
                target = dot(bset.bodies[rc.a].act(wa), n) + round_reach(bset, colliders, rc.a, n, kid_a)
            if case .some(wb) = cb:
                var sb = dot(bset.bodies[rc.b].act(wb), n) - round_reach(bset, colliders, rc.b, n, kid_b)
                target = (target + sb) * 0.5 if ca else sb
            p = p + n * (target - dot(p, n))
        elif rc.m.depths[k] < 0 and on_mesh:
            # A point on a mesh lies on the triangle; the corner that comes
            # down on it is still a gap away, up to 10 cm for a fast body.
            # That corner is the anchor: a body that turns by 0.4 rad in the
            # step brings it 9 mm lower than the turn of the point below it
            # would say, and that is how deep it ended up in the floor.
            p = p + rc.m.normal * rc.m.depths[k]
        if case .some(wa) = ca:
            pr.ra[k] = wa
            pr.oa[k] = p - bset.bodies[rc.a].act(wa)
        elif rc.m.depths[k] < 0 and not cb and not on_mesh and (sa == ShapeKind.hull or sb0 == ShapeKind.hull):
            # A point between two hulls lies on `b`. While there is a gap, the
            # point of `a` that comes to it is that far off, and what turns
            # with `a` is that point: with the one on `b` a cube that hit a
            # block at 8 m/s had an arm 16 % too long as `b`, 8 % as `a` (#401).
            # The rest of the way is along the normal, so it has no arm.
            # Not on a mesh: there `p` is on `a` already (above).
            var gap = rc.m.normal * rc.m.depths[k]
            pr.ra[k] = bset.bodies[rc.a].to_local(p + gap)
            pr.oa[k] = -gap
        else:
            pr.ra[k] = bset.bodies[rc.a].to_local(p)
        if case .some(wb) = cb:
            pr.rb[k] = wb
            pr.ob[k] = p - bset.bodies[rc.b].act(wb)
        else:
            pr.rb[k] = bset.bodies[rc.b].to_local(p)
        var va0 = Vec3(0, 0, 0, 0)
        var vb0 = Vec3(0, 0, 0, 0)
        if not bset.is_static(rc.a):
            va0 = bset.bodies[rc.a].velocity_at(p)
        if not bset.is_static(rc.b):
            vb0 = bset.bodies[rc.b].velocity_at(p)
        pr.vn0[k] = dot(vb0 - va0, rc.m.normal)
        if bset.any_contact_model:
            var vt0 = (vb0 - va0) - rc.m.normal * pr.vn0[k]
            if dot(vt0, vt0) < _STICK_V * _STICK_V:
                pr.stick |= 1 << k
    if warm:
        # Start at the first entry with this key (`cache_index`); the scan
        # from there keeps the old first-match rule exactly, count included.
        var at = cidx.get(pack_key(rc.a, rc.b, rc.feat), 2 * len(cache))
        var start = at >> 1
        var stop = len(cache) if at & 1 else min(start + 1, len(cache))
        for c in range(start, stop):
            var old = cache[c]
            if (
                old.a == rc.a
                and old.b == rc.b
                and old.feat == rc.feat
                and old.m.count == rc.m.count
            ):
                # Match each point to the nearest unused cached point, not
                # by index: `box_box_manifold` returns the same four corners
                # of a resting box in a different order from step to step,
                # and index matching handed every corner another corner's
                # friction -- a 3-box stack built up that torsion until it
                # kicked (1.24 N sideways on the top box, ARM runner).
                # Distance in body `a`'s frame (a sliding box's corners stay
                # put there), and only within 5 cm (times `match_scale`). A point with no cached
                # point that close keeps the old rule -- the cached point of
                # the same index, if not taken: points that moved further
                # (a box sliding over small triangles, a bullet in the step
                # after its impact) have no reliable partner either way, and
                # forcing the nearest one kicked the sliding box up at the
                # seams (|vy| 0.023) while starting cold raised the bullet's
                # rebound from 2.4 to 3.5 m/s.
                var used = Array[Bool, 4](fill=False)
                var src = Array[Int, 4](fill=-1)
                for k in range(rc.m.count):
                    var best = -1
                    # (5 cm)^2, scaled with the world's length unit
                    # (`match_scale` = margin_base / SPEC_BASE, so
                    # `UnitScale` scales it; ROADMAP 17.75)
                    var bd = Real(2.5e-3) * match_scale * match_scale
                    for q in range(old.m.count):
                        if used[q]:
                            continue
                        var dv = old.ra[q] - pr.ra[k]
                        var d2 = dot(dv, dv)
                        if d2 <= bd:
                            bd = d2
                            best = q
                    if best >= 0:
                        used[best] = True
                        src[k] = best
                for k in range(rc.m.count):
                    if src[k] < 0 and not used[k]:
                        used[k] = True
                        src[k] = k
                for k in range(rc.m.count):
                    if src[k] >= 0:
                        pr.acc[k] = old.acc[src[k]]
                        pr.acc_t1[k] = old.acc_t1[src[k]]
                        pr.acc_t2[k] = old.acc_t2[src[k]]
                # 17.19 (5): the held loads ride along with the warm start
                pr.hold_jn = old.hold_jn.copy()
                pr.hold_jf = old.hold_jf
                pr.hold_span = old.hold_span
                pr.hold_excess = old.hold_excess
                pr.hold_excess_up = old.hold_excess_up
                break
    return pr^


def accumulate_step_impulse[B: Body6](
    bset: BodySet[B], mut pairs: List[ContactConstraint], lo: Int, hi: Int, scale: Real, h: Real
):
    """After a substep's relax sweep: each point's `acc` is exactly the
    normal impulse that substep applied (the warm start applied the old
    `acc`, the sweeps applied the increments), likewise `acc_t1 / acc_t2`
    for friction. Add them (times `scale`) to the step totals. A pair the
    solver skipped (both sides impulse-inert: static or asleep) applied
    nothing -- its `acc` is only kept for the next warm start -- so it adds
    nothing."""
    for c in range(lo, hi):
        ref pr = pairs[c]
        if bset.impulse_inert(pr.a) and bset.impulse_inert(pr.b):
            continue
        var tb = tangent_basis(pr.m.normal)
        for k in range(pr.m.count):
            pr.jn[k] += pr.acc[k] * scale
            pr.jf = pr.jf + (tb[0] * pr.acc_t1[k] + tb[1] * pr.acc_t2[k]) * scale
        pr.span += h * scale


def add_restitution_impulse[B: Body6](
    bset: BodySet[B], mut pairs: List[ContactConstraint], lo: Int, hi: Int
):
    """Fold the restitution pass's normal impulses into the step totals."""
    for c in range(lo, hi):
        ref pr = pairs[c]
        if bset.impulse_inert(pr.a) and bset.impulse_inert(pr.b):
            continue
        for k in range(pr.m.count):
            pr.jn[k] += pr.racc[k]


def warm_start_contacts[B: Body6](
    mut bset: BodySet[B], pairs: List[ContactConstraint], lo: Int, hi: Int
):
    """Apply the accumulated impulses at each anchor (Box2D v3 scheme: the
    soft solve's `-impulseScale·acc` term is what balances this out)."""
    for c in range(lo, hi):
        ref pr = pairs[c]
        if bset.impulse_inert(pr.a) and bset.impulse_inert(pr.b):
            continue
        var n = pr.m.normal
        var tb = tangent_basis(n)
        # ROADMAP 17.100 item 1: the same world inverse inertia `prepare_into`
        # builds from the same pose, so this path and `warm_start_prepared`
        # give the same bits (serial vs island-parallel / coloured parity).
        var iwa = InvInertiaW.zero()
        var iwb = InvInertiaW.zero()
        if bset.is_dynamic(pr.a):
            iwa = InvInertiaW.of(bset.bodies[pr.a].rotation(), bset.bodies[pr.a].get_inertia())
        if bset.is_dynamic(pr.b):
            iwb = InvInertiaW.of(bset.bodies[pr.b].rotation(), bset.bodies[pr.b].get_inertia())
        for k in range(pr.m.count):
            var j = (
                n * pr.acc[k]
                + tb[0] * pr.acc_t1[k]
                + tb[1] * pr.acc_t2[k]
            )
            if bset.is_dynamic(pr.a):
                bset.bodies[pr.a].apply_impulse_iw(
                    -j * _cs(bset, pr.a), anchor_world(bset, pr.a, pr.ra[k], pr.oa[k], pr.ea, n), iwa
                )
            if bset.is_dynamic(pr.b):
                bset.bodies[pr.b].apply_impulse_iw(
                    j * _cs(bset, pr.b), anchor_world(bset, pr.b, pr.rb[k], pr.ob[k], pr.eb, -n), iwb
                )
        if bset.any_contact_model:
            var l = pr.roll_acc + n * pr.spin_acc
            if bset.is_dynamic(pr.a):
                bset.bodies[pr.a].apply_angular_impulse(-l)
            if bset.is_dynamic(pr.b):
                bset.bodies[pr.b].apply_angular_impulse(l)


def warm_start_prepared[B: Body6](
    mut bset: BodySet[B], pairs: List[ContactConstraint], cache: SweepCache, lo: Int, hi: Int
):
    """`warm_start_contacts` reading the anchors and the tangent basis from a
    `SweepCache` prepared at the current poses (ROADMAP 17.99): the same
    values `anchor_world` / `tangent_basis` give there, so bit-identical."""
    for c in range(lo, hi):
        ref pr = pairs[c]
        if bset.impulse_inert(pr.a) and bset.impulse_inert(pr.b):
            continue
        var n = pr.m.normal
        var co = c - cache.base
        var tb0 = cache.t1[co]
        var tb1 = cache.t2[co]
        for k in range(pr.m.count):
            var j = (
                n * pr.acc[k]
                + tb0 * pr.acc_t1[k]
                + tb1 * pr.acc_t2[k]
            )
            if bset.is_dynamic(pr.a):
                bset.bodies[pr.a].apply_impulse_iw(-j * _cs(bset, pr.a), cache.pwa[4 * co + k], cache.iwa[co])
            if bset.is_dynamic(pr.b):
                bset.bodies[pr.b].apply_impulse_iw(j * _cs(bset, pr.b), cache.pwb[4 * co + k], cache.iwb[co])
        if bset.any_contact_model:
            var l = pr.roll_acc + n * pr.spin_acc
            if bset.is_dynamic(pr.a):
                bset.bodies[pr.a].apply_angular_impulse(-l)
            if bset.is_dynamic(pr.b):
                bset.bodies[pr.b].apply_angular_impulse(l)


struct SweepCache(Movable):
    """ROADMAP 17.99: what the velocity sweeps of one `soft_sweep` /
    `sweep_colored` call do not change, computed once per call by
    `prepare_sweep`: per point the world anchors and the normal and tangent
    denominators (inverse masses plus `angular_factor`, scaled by `_cs`), per
    pair the tangent basis. A sweep changes velocities only; poses move
    between sweep calls (`integrate_pose`), so every call prepares afresh.
    The values come from the same functions on the same inputs as the
    per-iteration code they replace, so the solve is bit-identical."""

    var base: Int  # pair index of slot 0
    var pwa: List[Vec3]  # 4 per pair
    var pwb: List[Vec3]
    var dn: List[Real]
    var dt1: List[Real]
    var dt2: List[Real]
    var t1: List[Vec3]  # 1 per pair
    var t2: List[Vec3]
    var iwa: List[InvInertiaW]  # 1 per pair: world inverse inertia of `a` (17.100 item 1)
    var iwb: List[InvInertiaW]  # 1 per pair: of `b`
    # ROADMAP 17.100 item 2, 4 per pair (per point): r × axis for each end and
    # axis (n, t1, t2), and the angular velocity change per unit impulse
    # `Iw (r × axis) _cs`; `la` / `lb` (1 per pair) are `inv_mass _cs`.
    var xan: List[Vec3]
    var xbn: List[Vec3]
    var xat1: List[Vec3]
    var xbt1: List[Vec3]
    var xat2: List[Vec3]
    var xbt2: List[Vec3]
    var wan: List[Vec3]
    var wbn: List[Vec3]
    var wat1: List[Vec3]
    var wbt1: List[Vec3]
    var wat2: List[Vec3]
    var wbt2: List[Vec3]
    var la: List[Real]
    var lb: List[Real]

    def __init__(out self, lo: Int, hi: Int):
        var n = max(hi - lo, 0)
        self.base = lo
        self.pwa = List[Vec3](length=4 * n, fill=Vec3(0, 0, 0, 0))
        self.pwb = List[Vec3](length=4 * n, fill=Vec3(0, 0, 0, 0))
        self.dn = List[Real](length=4 * n, fill=0)
        self.dt1 = List[Real](length=4 * n, fill=0)
        self.dt2 = List[Real](length=4 * n, fill=0)
        self.t1 = List[Vec3](length=n, fill=Vec3(0, 0, 0, 0))
        self.t2 = List[Vec3](length=n, fill=Vec3(0, 0, 0, 0))
        self.iwa = List[InvInertiaW](length=n, fill=InvInertiaW.zero())
        self.iwb = List[InvInertiaW](length=n, fill=InvInertiaW.zero())
        self.xan = List[Vec3](length=4 * n, fill=Vec3(0, 0, 0, 0))
        self.xbn = List[Vec3](length=4 * n, fill=Vec3(0, 0, 0, 0))
        self.xat1 = List[Vec3](length=4 * n, fill=Vec3(0, 0, 0, 0))
        self.xbt1 = List[Vec3](length=4 * n, fill=Vec3(0, 0, 0, 0))
        self.xat2 = List[Vec3](length=4 * n, fill=Vec3(0, 0, 0, 0))
        self.xbt2 = List[Vec3](length=4 * n, fill=Vec3(0, 0, 0, 0))
        self.wan = List[Vec3](length=4 * n, fill=Vec3(0, 0, 0, 0))
        self.wbn = List[Vec3](length=4 * n, fill=Vec3(0, 0, 0, 0))
        self.wat1 = List[Vec3](length=4 * n, fill=Vec3(0, 0, 0, 0))
        self.wbt1 = List[Vec3](length=4 * n, fill=Vec3(0, 0, 0, 0))
        self.wat2 = List[Vec3](length=4 * n, fill=Vec3(0, 0, 0, 0))
        self.wbt2 = List[Vec3](length=4 * n, fill=Vec3(0, 0, 0, 0))
        self.la = List[Real](length=n, fill=0)
        self.lb = List[Real](length=n, fill=0)


@always_inline
def _denom[B: Body6](
    bset: BodySet[B], pr: ContactConstraint, pwa: Vec3, pwb: Vec3, axis: Vec3
) -> Real:
    """`ka + kb` along `axis`, written exactly as `solve_contact` wrote it."""
    var ka = Real(0)
    if bset.is_dynamic(pr.a):
        ka = bset.bodies[pr.a].inv_mass() + bset.bodies[
            pr.a
        ].angular_factor(pwa - bset.bodies[pr.a].position(), axis)
    var kb = Real(0)
    if bset.is_dynamic(pr.b):
        kb = bset.bodies[pr.b].inv_mass() + bset.bodies[
            pr.b
        ].angular_factor(pwb - bset.bodies[pr.b].position(), axis)
    ka *= _cs(bset, pr.a)
    kb *= _cs(bset, pr.b)
    return ka + kb


def prepare_sweep[B: Body6](
    bset: BodySet[B], pairs: List[ContactConstraint], lo: Int, hi: Int
) -> SweepCache:
    """A new `SweepCache` of pairs `lo ..< hi` at the current poses."""
    var sc = SweepCache(lo, hi)
    prepare_into(sc, bset, pairs, lo, hi)
    return sc^


def prepare_into[B: Body6](
    mut sc: SweepCache, bset: BodySet[B], pairs: List[ContactConstraint], lo: Int, hi: Int
):
    """Fill `sc` for pairs `lo ..< hi` at the current poses, reusing its
    storage (a step keeps one `SweepCache` and refills it after every pose
    change instead of allocating per sweep). Entries of an inert pair are
    left as they were: `solve_contact` and `warm_start_prepared` return
    before reading them."""
    var n = max(hi - lo, 0)
    sc.base = lo
    if len(sc.t1) < n:
        sc.pwa.resize(4 * n, Vec3(0, 0, 0, 0))
        sc.pwb.resize(4 * n, Vec3(0, 0, 0, 0))
        sc.dn.resize(4 * n, 0)
        sc.dt1.resize(4 * n, 0)
        sc.dt2.resize(4 * n, 0)
        sc.t1.resize(n, Vec3(0, 0, 0, 0))
        sc.t2.resize(n, Vec3(0, 0, 0, 0))
        sc.iwa.resize(n, InvInertiaW.zero())
        sc.iwb.resize(n, InvInertiaW.zero())
        sc.xan.resize(4 * n, Vec3(0, 0, 0, 0))
        sc.xbn.resize(4 * n, Vec3(0, 0, 0, 0))
        sc.xat1.resize(4 * n, Vec3(0, 0, 0, 0))
        sc.xbt1.resize(4 * n, Vec3(0, 0, 0, 0))
        sc.xat2.resize(4 * n, Vec3(0, 0, 0, 0))
        sc.xbt2.resize(4 * n, Vec3(0, 0, 0, 0))
        sc.wan.resize(4 * n, Vec3(0, 0, 0, 0))
        sc.wbn.resize(4 * n, Vec3(0, 0, 0, 0))
        sc.wat1.resize(4 * n, Vec3(0, 0, 0, 0))
        sc.wbt1.resize(4 * n, Vec3(0, 0, 0, 0))
        sc.wat2.resize(4 * n, Vec3(0, 0, 0, 0))
        sc.wbt2.resize(4 * n, Vec3(0, 0, 0, 0))
        sc.la.resize(n, 0)
        sc.lb.resize(n, 0)
    for c in range(lo, hi):
        ref pr = pairs[c]
        if bset.impulse_inert(pr.a) and bset.impulse_inert(pr.b):
            continue
        var n = pr.m.normal
        var tb = tangent_basis(n)
        var o = c - lo
        # ROADMAP 17.100 item 1: world inverse inertia of each dynamic end at
        # the current pose, per pair (a body in several pairs is rebuilt from
        # the same inputs, so every pair sees the same value).
        if bset.is_dynamic(pr.a):
            sc.iwa[o] = InvInertiaW.of(bset.bodies[pr.a].rotation(), bset.bodies[pr.a].get_inertia())
        if bset.is_dynamic(pr.b):
            sc.iwb[o] = InvInertiaW.of(bset.bodies[pr.b].rotation(), bset.bodies[pr.b].get_inertia())
        sc.la[o] = bset.bodies[pr.a].inv_mass() * _cs(bset, pr.a) if bset.is_dynamic(pr.a) else Real(0)
        sc.lb[o] = bset.bodies[pr.b].inv_mass() * _cs(bset, pr.b) if bset.is_dynamic(pr.b) else Real(0)
        sc.t1[o] = tb[0]
        sc.t2[o] = tb[1]
        for k in range(pr.m.count):
            var pwa = anchor_world(bset, pr.a, pr.ra[k], pr.oa[k], pr.ea, n)
            var pwb = anchor_world(bset, pr.b, pr.rb[k], pr.ob[k], pr.eb, -n)
            var i = 4 * o + k
            sc.pwa[i] = pwa
            sc.pwb[i] = pwb
            sc.dn[i] = _denom(bset, pr, pwa, pwb, n)
            sc.dt1[i] = _denom(bset, pr, pwa, pwb, tb[0])
            sc.dt2[i] = _denom(bset, pr, pwa, pwb, tb[1])
            # ROADMAP 17.100 item 2: per-point response along each axis
            if bset.moves(pr.a):
                var ra = pwa - bset.bodies[pr.a].position()
                sc.xan[i] = cross(ra, n)
                sc.xat1[i] = cross(ra, tb[0])
                sc.xat2[i] = cross(ra, tb[1])
                if bset.is_dynamic(pr.a):
                    var ca = _cs(bset, pr.a)
                    sc.wan[i] = sc.iwa[o].apply(sc.xan[i]) * ca
                    sc.wat1[i] = sc.iwa[o].apply(sc.xat1[i]) * ca
                    sc.wat2[i] = sc.iwa[o].apply(sc.xat2[i]) * ca
            if bset.moves(pr.b):
                var rb = pwb - bset.bodies[pr.b].position()
                sc.xbn[i] = cross(rb, n)
                sc.xbt1[i] = cross(rb, tb[0])
                sc.xbt2[i] = cross(rb, tb[1])
                if bset.is_dynamic(pr.b):
                    var cb = _cs(bset, pr.b)
                    sc.wbn[i] = sc.iwb[o].apply(sc.xbn[i]) * cb
                    sc.wbt1[i] = sc.iwb[o].apply(sc.xbt1[i]) * cb
                    sc.wbt2[i] = sc.iwb[o].apply(sc.xbt2[i]) * cb


def soft_sweep[B: Body6](
    mut bset: BodySet[B],
    mut pairs: List[ContactConstraint],
    lo: Int,
    hi: Int,
    h: Real,
    bias_rate: Real,
    mass_scale: Real,
    impulse_scale: Real,
    use_bias: Bool,
    iters: Int,
    mu: Real,
    max_push: Real = 4,
):
    """Gauss-Seidel sweeps with Solver2D soft coefficients. `max_push` caps
    the soft push-out speed (m/s, `SolverConfig.max_push_speed`). Separation is
    re-derived per point from the CURRENT poses via body-frame anchors, so
    rotation shows up as differential depth (restoring torque)."""
    var cache = prepare_sweep(bset, pairs, lo, hi)
    soft_sweep_prepared(
        bset, pairs, cache, lo, hi, h, bias_rate, mass_scale, impulse_scale, use_bias, iters, mu, max_push
    )


def soft_sweep_prepared[B: Body6](
    mut bset: BodySet[B],
    mut pairs: List[ContactConstraint],
    cache: SweepCache,
    lo: Int,
    hi: Int,
    h: Real,
    bias_rate: Real,
    mass_scale: Real,
    impulse_scale: Real,
    use_bias: Bool,
    iters: Int,
    mu: Real,
    max_push: Real = 4,
):
    """`soft_sweep` with a `SweepCache` the caller prepared at the current
    poses (ROADMAP 17.99), covering at least `lo ..< hi`. Contacts that take a
    blow get `BodySet.blow_iters` more sweeps, backwards and forwards in turn."""
    var f = contact_features(bset)
    comptime for F in range(8):
        if f == F:
            for _ in range(iters):
                for c in range(lo, hi):
                    solve_contact[F=F](bset,
                        pairs, cache, c, h, bias_rate, mass_scale, impulse_scale,
                        use_bias, mu, max_push,
                    )
            # a blow has to go through a whole stack in this step (#398)
            for k in range(bset.blow_iters if use_bias else 0):
                var struck = False
                for j in range(lo, hi):
                    var c = lo + hi - 1 - j if k % 2 == 0 else j
                    if pairs[c].hit:
                        struck = True
                        solve_contact[F=F](bset,
                            pairs, cache, c, h, bias_rate, mass_scale, impulse_scale,
                            use_bias, mu, max_push,
                        )
                if not struck:
                    break


def sweep_colored[B: Body6](
    mut bset: BodySet[B],
    mut pairs: List[ContactConstraint],
    clo: List[Int],
    chi: List[Int],
    h: Real,
    bias_rate: Real,
    mass_scale: Real,
    impulse_scale: Real,
    use_bias: Bool,
    iters: Int,
    mu: Real,
    par: Bool,
    workers: Int = 0,
    dispatch: Dispatch = Dispatch.parallel(),
    max_push: Real = 4,
):
    """Graph-colored sweeps: pairs in one color share no DYNAMIC body
    (statics are excluded from adjacency and never written), so a color
    solves in parallel — Jacobi within the color, Gauss-Seidel across
    colors. The schedule is fixed and same-color writes are disjoint, so
    par=True is bit-identical to par=False (and to any `workers` count)."""
    var f = contact_features(bset)
    var cache = prepare_sweep(bset, pairs, 0, len(pairs))
    comptime for F in range(8):
        if f == F:
            for _ in range(iters):
                for col in range(len(clo)):
                    if par and chi[col] - clo[col] >= 8:
                        solve_color_parallel[F=F](
                            bset, pairs, cache, clo[col], chi[col], h, bias_rate,
                            mass_scale, impulse_scale, use_bias, mu, workers, dispatch, max_push,
                        )
                    else:
                        for c in range(clo[col], chi[col]):
                            solve_contact[F=F](bset,
                                pairs, cache, c, h, bias_rate, mass_scale,
                                impulse_scale, use_bias, mu, max_push,
                            )
            for k in range(bset.blow_iters if use_bias else 0):
                var struck = False
                for j in range(len(clo)):
                    var col = len(clo) - 1 - j if k % 2 == 0 else j
                    for c in range(clo[col], chi[col]):
                        if pairs[c].hit:
                            struck = True
                            solve_contact[F=F](bset,
                                pairs, cache, c, h, bias_rate, mass_scale,
                                impulse_scale, use_bias, mu, max_push,
                            )
                if not struck:
                    break


@always_inline
def _vrel[B: Body6](bset: BodySet[B], a: Int, b: Int, ax: Vec3, xa: Vec3, xb: Vec3) -> Real:
    """ROADMAP 17.100 item 2: `dot(v_b(p_b) - v_a(p_a), ax)` written as
    `dot(v, ax) + dot(w, r × ax)` with the precomputed `r × ax`."""
    var v = Real(0)
    if bset.moves(b):
        v += dot(bset.bodies[b].linear_velocity(), ax) + dot(bset.bodies[b].omega_world(), xb)
    if bset.moves(a):
        v -= dot(bset.bodies[a].linear_velocity(), ax) + dot(bset.bodies[a].omega_world(), xa)
    return v


@always_inline
def _push[B: Body6](
    mut bset: BodySet[B], a: Int, b: Int, ax: Vec3, lam: Real, la: Real, lb: Real, wa: Vec3, wb: Vec3
):
    """ROADMAP 17.100 item 2: impulse `lam` along `ax` (+ on b, - on a) through
    the precomputed response: linear `ax inv_mass _cs`, angular `Iw (r × ax) _cs`."""
    if bset.is_dynamic(a):
        bset.bodies[a].add_velocity(ax * (-lam * la), wa * (-lam))
    if bset.is_dynamic(b):
        bset.bodies[b].add_velocity(ax * (lam * lb), wb * lam)


def solve_contact[B: Body6, F: Int](
    mut bset: BodySet[B],
    mut pairs: List[ContactConstraint],
    cache: SweepCache,
    c: Int,
    h: Real,
    bias_rate: Real,
    mass_scale: Real,
    impulse_scale: Real,
    use_bias: Bool,
    mu: Real,
    max_push: Real = 4,
):
    """One pair's normal + friction solve (the per-pair body that
    `soft_sweep`/`soft_sweep_prepared` loop over, kept separate so
    `sweep_colored` can schedule it per pair). `F` is
    `contact_features(bset)`, fixed by the caller (the `CF_*` bits)."""
    comptime MODEL = (F & CF_MODEL) != 0
    comptime ELL = (F & CF_ELLIPTIC) != 0
    comptime BLOCK = (F & CF_BLOCK) != 0
    ref pr = pairs[c]
    if bset.impulse_inert(pr.a) and bset.impulse_inert(pr.b):
        return
    var n = pr.m.normal
    # ROADMAP 17.23: the pair's combined friction, computed ONCE per pair
    # (not per point/substep) since it depends only on (a, b), not on the
    # contact geometry -- "cheap per contact" per the spec. `mu` here is
    # `cfg.default_friction`, substituted for either body's coefficient
    # when it never called `set_friction` (`eff_friction`'s docstring);
    # with both bodies unset and the default `Combine.average` mode,
    # `combine(mu, mu, AVERAGE, AVERAGE) == mu` bit-exactly, so an
    # all-default scene is unchanged from before this existed.
    var pair_mu = combine(
        bset.eff_friction(pr.a, mu),
        bset.eff_friction(pr.b, mu),
        bset.friction_combine[pr.a],
        bset.friction_combine[pr.b],
    )
    var pair_ms = pair_mu
    comptime if MODEL:
        pair_ms = combine(
            bset.eff_static(pr.a, mu),
            bset.eff_static(pr.b, mu),
            bset.friction_combine[pr.a],
            bset.friction_combine[pr.b],
        )
    if pr.mu_override >= 0:
        pair_mu = pr.mu_override
        pair_ms = pr.mu_override
    # ROADMAP 17.50 per-body contact softness: the softer side's (lower
    # hertz) hertz / zeta replace the step's for this pair; the same
    # formulas as `ContactScene6.step`, so equal values are bit-identical.
    var p_bias = bias_rate
    var p_ms = mass_scale
    var p_isc = impulse_scale
    var adh = Real(0)
    comptime if MODEL:
        var ha = bset.contact_hertz[pr.a]
        var hb = bset.contact_hertz[pr.b]
        if ha > 0 or hb > 0:
            var use_a = ha > 0 and (hb <= 0 or ha <= hb)
            var hz = ha if use_a else hb
            var zt = bset.contact_zeta[pr.a] if use_a else bset.contact_zeta[pr.b]
            var om_scale = Real(1)
            if bset.load_stiffness:
                var ia = bset.bodies[pr.a].inv_mass()
                var ib = bset.bodies[pr.b].inv_mass()
                if ia > 0 and ib > 0:
                    om_scale = sqrt(max(ia, ib) / min(ia, ib))  # heavier / lighter mass
            var om = Real(6.283185307179586) * hz * om_scale
            var cc = h * om * (2 * zt + h * om)
            p_bias = om / (2 * zt + h * om)
            p_ms = cc / (1 + cc)
            p_isc = 1 / (1 + cc)
        adh = max(bset.adhesion[pr.a], bset.adhesion[pr.b]) * h / Real(max(pr.m.count, 1))
    if pr.soft_hz > 0:
        # 17.50: the touched triangle's material softness wins over the
        # bodies' (same formulas as `ContactScene6.step`)
        var om = Real(6.283185307179586) * pr.soft_hz
        var cc = h * om * (2 * pr.soft_zeta + h * om)
        p_bias = om / (2 * pr.soft_zeta + h * om)
        p_ms = cc / (1 + cc)
        p_isc = 1 / (1 + cc)
    var conveyor = pr.vsurf[0] != 0 or pr.vsurf[1] != 0 or pr.vsurf[2] != 0
    # ROADMAP 17.50 block solver: all of a manifold's normal impulses at
    # once (a small LCP), then friction per point; one point, adhesion or
    # a singular block stays on the per-point Gauss-Seidel.
    # A manifold that takes a blow is always solved so (#358, `_flat_blow`),
    # and so are the other contacts of the bodies it strikes (#398): one of
    # them solved point by point turned the box, and a stack that landed fell.
    if not pr.hit and bset.block_hit_speed > 0 and (bset.struck[pr.a] or bset.struck[pr.b]):
        _strike(bset, pr)
    var blk = (BLOCK or pr.hit) and pr.m.count > 1 and adh == 0
    if blk:
        blk = _block_normal(bset, pr, cache, c - cache.base, n, h, p_bias, p_ms, use_bias, max_push)
    # ROADMAP 17.99: anchors, denominators and the tangent basis come from
    # `cache` (`prepare_sweep`, computed once per sweep call from the same
    # poses with the same functions, so the values are bit-identical).
    var co = c - cache.base
    var tb0 = cache.t1[co]
    var tb1 = cache.t2[co]
    for k in range(pr.m.count):
        var ci = 4 * co + k
        var pwa = cache.pwa[ci]
        var pwb = cache.pwb[ci]
        if not blk:
            # anchors coincided at prep with depth d0; separation since
            # then is the anchor drift along the normal
            var d = pr.m.depths[k] - dot(pwb - pwa, n)
            var denom = cache.dn[ci]
            if denom <= 0:
                continue
            var vn = _vrel(bset, pr.a, pr.b, n, cache.xan[ci], cache.xbn[ci])
            # Box2D sign convention: separation s = -d (negative when
            # penetrating), bias <= 0 pulls vn upward past zero.
            var bias = Real(0)
            var ms = Real(1)
            var isc = Real(0)
            if d < 0:
                bias = -d / h  # speculative: match approach speed
            elif use_bias:
                bias = max(-p_bias * d, -max_push)
                ms = p_ms
                isc = p_isc
            if k == 0 and not pr.hit and bset.block_hit_speed > 0 and pr.m.count > 1 and adh == 0:
                # closing by more than the gap allows, or about to give an
                # impulse back
                var fast = -vn > bset.block_hit_speed and vn + bias < 0
                fast = fast or (vn > bset.block_hit_speed and pr.acc[0] > 0)
                if fast and _flat_blow(bset, pr, cache, co, n):
                    _strike(bset, pr)
                    blk = _block_normal(bset, pr, cache, co, n, h, p_bias, p_ms, use_bias, max_push)
            if not blk:
                var raw = -ms * (vn + bias) / denom - isc * pr.acc[k]
                var lo = Real(0)
                if adh > 0 and d > -_ADH_GAP:
                    lo = -adh
                var new_acc = max(pr.acc[k] + raw, lo)
                var dl = new_acc - pr.acc[k]
                pr.acc[k] = new_acc
                if dl != 0:
                    _push(bset, pr.a, pr.b, n, dl, cache.la[co], cache.lb[co], cache.wan[ci], cache.wbn[ci])
        # Coulomb friction: tangent impulses clamped to pair_mu * lambda_n.
        # an adhesive point's normal impulse may be negative; it gives no grip
        var lam = pr.acc[k] if pr.acc[k] > 0 else Real(0)
        var cap = pair_mu * lam
        comptime if MODEL:
            if (pr.stick >> k) & 1 == 1:
                cap = pair_ms * lam
        # ROADMAP 17.50 elliptic cone: solve both axes unclamped, then
        # project the pair onto the disk |(t1, t2)| <= cap. Below the cap
        # it takes the pyramid's exact steps; cap 0 stays on the pyramid.
        var disk = False
        comptime if ELL:
            disk = cap > 0
        for ti in range(2):
            var t = tb0 if ti == 0 else tb1
            var dent = cache.dt1[ci] if ti == 0 else cache.dt2[ci]
            if dent <= 0:
                continue
            var xa = cache.xat1[ci] if ti == 0 else cache.xat2[ci]
            var xb = cache.xbt1[ci] if ti == 0 else cache.xbt2[ci]
            var vt = _vrel(bset, pr.a, pr.b, t, xa, xb)
            if conveyor:
                vt += dot(pr.vsurf, t)
            var acc_t = pr.acc_t1[k] if ti == 0 else pr.acc_t2[k]
            var new_t = acc_t - vt / dent
            if disk:
                pass
            elif new_t > cap:
                new_t = cap
            elif new_t < -cap:
                new_t = -cap
            var dtl = new_t - acc_t
            if ti == 0:
                pr.acc_t1[k] = new_t
            else:
                pr.acc_t2[k] = new_t
            if dtl != 0:
                var wa = cache.wat1[ci] if ti == 0 else cache.wat2[ci]
                var wb = cache.wbt1[ci] if ti == 0 else cache.wbt2[ci]
                _push(bset, pr.a, pr.b, t, dtl, cache.la[co], cache.lb[co], wa, wb)
        if disk:
            var t1 = pr.acc_t1[k]
            var t2 = pr.acc_t2[k]
            var m2 = t1 * t1 + t2 * t2
            if m2 > cap * cap:
                var sc = cap / sqrt(m2)
                pr.acc_t1[k] = t1 * sc
                pr.acc_t2[k] = t2 * sc
                _push(bset, pr.a, pr.b, tb0, t1 * sc - t1, cache.la[co], cache.lb[co], cache.wat1[ci], cache.wbt1[ci])
                _push(bset, pr.a, pr.b, tb1, t2 * sc - t2, cache.la[co], cache.lb[co], cache.wat2[ci], cache.wbt2[ci])
    comptime if MODEL:
        _solve_rolling(bset, pr, n)


def _strike[B: Body6](mut bset: BodySet[B], mut pr: ContactConstraint):
    """The manifold takes a blow: its points are solved together for the rest
    of the step, and so are those of the other contacts of its bodies."""
    pr.hit = True
    if bset.is_dynamic(pr.a):
        bset.struck[pr.a] = True
    if bset.is_dynamic(pr.b):
        bset.struck[pr.b] = True


def _flat_blow[B: Body6](
    bset: BodySet[B], pr: ContactConstraint, cache: SweepCache, co: Int, n: Vec3,
) -> Bool:
    """Whether a manifold takes a blow right now, and a flat one: all its
    points are to change their speed by about the same, for the size of the
    blow (#358). One point after
    the other gives the first most of the blow; the body turns, and the relax
    sweeps do not take that back: a cube that met a wall flat left it at up to
    2 % of its speed.

    Judged while solving, not at the start of the step: in a stack that lands
    only the lowest box meets something then; the blow comes to the next one
    when that box has stopped (#398). A blow also comes back: the step after it
    starts from its impulse, which throws the boxes apart until the points have
    given it back, and one by one they turn them as well. A pile at rest does
    neither, whatever it weighs.

    Not where a body turns into another: there the points' speeds change within
    the step, and the uneven share happens to stop it sooner: a 4 m plank at
    20 rad/s got 0.62 mm deep with its points together and 0.09 mm one by one
    (mean of 200)."""
    var most = -Real.max
    var least = Real.max
    var total = Real(0)
    for k in range(pr.m.count):
        var ck = 4 * co + k
        total += pr.acc[k]
        var speed = _vrel(bset, pr.a, pr.b, n, cache.xan[ck], cache.xbn[ck])
        most = max(most, speed)
        least = min(least, speed)
    # against the whole blow, not what is left of it in this sweep
    var blow = max(max(abs(most), abs(least)), total * max(cache.la[co], cache.lb[co]))
    return most - least <= 0.25 * max(blow, bset.block_hit_speed)


def _block_normal[B: Body6](
    mut bset: BodySet[B], mut pr: ContactConstraint, cache: SweepCache, co: Int, n: Vec3,
    h: Real, p_bias: Real, p_ms: Real, use_bias: Bool, max_push: Real,
) -> Bool:
    """`_block_points` for the manifold's number of points (2 to 4)."""
    comptime for cnt in range(2, 5):
        if pr.m.count == cnt:
            return _block_points[cnt](bset, pr, cache, co, n, h, p_bias, p_ms, use_bias, max_push)
    return False


def _block_points[B: Body6, //, cnt: Int](
    mut bset: BodySet[B], mut pr: ContactConstraint, cache: SweepCache, co: Int, n: Vec3,
    h: Real, p_bias: Real, p_ms: Real, use_bias: Bool, max_push: Real,
) -> Bool:
    """ROADMAP 17.50 block solver: the normal impulses of a manifold's
    points solved together. A_ij = n·(velocity change at point i per unit
    impulse at point j); the rigid problem x >= 0, w = A x + b >= 0,
    x·w = 0 (b = vn + bias - A·acc) is solved by enumerating active sets
    (largest first), and each point keeps ms_k·x_k -- the per-point soft
    update, which is ms·(acc - (vn + bias) / A_kk), with the full block in
    place of A_kk. False (nothing applied) when the block is singular or no
    active set fits; the caller then runs the per-point sweep. Anchors and
    `r × n` with its angular velocity change are those of `cache` (slot `co`),
    which carry the mass scale of each side (`_cs`, 17.19).

    The points share one softness, the soft one where any of them touches: at
    a depth of zero, rounding made two corners of a face soft and two rigid,
    and in a blow that share of the impulse turned the box (#398)."""
    var b = Array[Real, 4](fill=0)
    var ms = Array[Real, 4](fill=1)
    var A = Array[Real, 16](fill=0)
    var touches = False
    var im = cache.la[co] + cache.lb[co]
    var dyn_a = bset.is_dynamic(pr.a)
    var dyn_b = bset.is_dynamic(pr.b)
    for k in range(cnt):
        var ck = 4 * co + k
        var d = pr.m.depths[k] - dot(cache.pwb[ck] - cache.pwa[ck], n)
        var bias = Real(0)
        if d < 0:
            bias = -d / h
        elif use_bias:
            bias = max(-p_bias * d, -max_push)
            touches = True
        b[k] = _vrel(bset, pr.a, pr.b, n, cache.xan[ck], cache.xbn[ck]) + bias
        for j in range(k, cnt):
            var cj = 4 * co + j
            var v = im
            if dyn_a:  # the slot of a body that is not keeps what was there before
                v += dot(cache.xan[ck], cache.wan[cj])
            if dyn_b:
                v += dot(cache.xbn[ck], cache.wbn[cj])
            A[k * 4 + j] = v
            A[j * 4 + k] = v
    if touches:
        ms = Array[Real, 4](fill=p_ms)
    # b uses the unregularised A; then eps·I: four coplanar points give a
    # rank-3 A (three velocity DOFs), and the regularised solve picks the
    # least-norm split of the load (equal impulses under a uniform load)
    var tr = Real(0)
    for i in range(cnt):
        if not (A[i * 4 + i] > 1e-12):
            return False
        for j in range(cnt):
            b[i] -= A[i * 4 + j] * pr.acc[j]
        tr += A[i * 4 + i]
    for i in range(cnt):
        A[i * 4 + i] += _BLOCK_EPS * tr / Real(cnt)
    var x = Array[Real, 4](fill=0)
    if not _active_set[cnt](A, b, x):
        return False
    for k in range(cnt):
        var na = ms[k] * x[k]
        var dl = na - pr.acc[k]
        pr.acc[k] = na
        if dl != 0:
            var ck = 4 * co + k
            _push(bset, pr.a, pr.b, n, dl, cache.la[co], cache.lb[co], cache.wan[ck], cache.wbn[ck])
    return True


def _popcount(m: Int) -> Int:
    var c = 0
    var v = m
    while v > 0:
        c += v & 1
        v >>= 1
    return c


def _active_set[cnt: Int](A: Array[Real, 16], b: Array[Real, 4], mut x: Array[Real, 4]) -> Bool:
    """The first active set that fits, largest first (the full set is mask
    2^cnt - 1). The sets are fixed when compiling: the loops unroll and need
    no bounds checks."""
    comptime for less in range(cnt + 1):
        comptime for i in range(1 << cnt):
            comptime mask = (1 << cnt) - 1 - i
            comptime if _popcount(mask) == cnt - less:
                if _block_try[cnt, cnt - less, mask](A, b, x):
                    return True
    return False


def _block_try[cnt: Int, m: Int, mask: Int](A: Array[Real, 16], b: Array[Real, 4], mut x: Array[Real, 4]) -> Bool:
    """Solve A_SS x_S = -b_S for the active set `mask`, which has `m` points
    (Gaussian elimination with partial pivoting); True when x_S >= 0 and every
    inactive point's w = (A x + b) >= 0."""
    var idx = Array[Int, 4](fill=0)
    var at = 0
    for k in range(cnt):
        if (mask >> k) & 1 == 1:
            idx[at] = k
            at += 1
    var M = Array[Real, 20](fill=0)
    for r in range(m):
        for c in range(m):
            M[r * (m + 1) + c] = A[idx[r] * 4 + idx[c]]
        M[r * (m + 1) + m] = -b[idx[r]]
    for col in range(m):
        var piv = col
        for r in range(col + 1, m):
            if abs(M[r * (m + 1) + col]) > abs(M[piv * (m + 1) + col]):
                piv = r
        if abs(M[piv * (m + 1) + col]) < 1e-14:
            return False
        if piv != col:
            for c in range(m + 1):
                var t = M[col * (m + 1) + c]
                M[col * (m + 1) + c] = M[piv * (m + 1) + c]
                M[piv * (m + 1) + c] = t
        for r in range(col + 1, m):
            var f = M[r * (m + 1) + col] / M[col * (m + 1) + col]
            for c in range(col, m + 1):
                M[r * (m + 1) + c] -= f * M[col * (m + 1) + c]
    var xs = Array[Real, 4](fill=0)
    for r in range(m - 1, -1, -1):
        var s = M[r * (m + 1) + m]
        for c in range(r + 1, m):
            s -= M[r * (m + 1) + c] * xs[c]
        xs[r] = s / M[r * (m + 1) + r]
        if xs[r] < 0:
            return False
    for k in range(cnt):
        x[k] = 0
    for r in range(m):
        x[idx[r]] = xs[r]
    for k in range(cnt):
        if (mask >> k) & 1 == 0:
            var w = b[k]
            for r in range(m):
                w += A[k * 4 + idx[r]] * xs[r]
            if w < -1e-9 * (1 + abs(b[k])):
                return False
    return True


def _solve_rolling[B: Body6](mut bset: BodySet[B], mut pr: ContactConstraint, n: Vec3):
    """ROADMAP 17.50 rolling and spin resistance: angular impulses on the
    pair's relative angular velocity, its normal part capped at
    `spinning · Σλn` and its tangential part (a disk) at `rolling · Σλn`
    (both coefficients in metres, the larger of the two bodies')."""
    var cr = max(bset.rolling[pr.a], bset.rolling[pr.b])
    var cs = max(bset.spinning[pr.a], bset.spinning[pr.b])
    if cr <= 0 and cs <= 0:
        return
    var lam = Real(0)
    for k in range(pr.m.count):
        lam += max(pr.acc[k], 0)
    if cs > 0:
        var kk = Real(0)
        if bset.is_dynamic(pr.a):
            kk += bset.bodies[pr.a].angular_only_factor(n)
        if bset.is_dynamic(pr.b):
            kk += bset.bodies[pr.b].angular_only_factor(n)
        if kk > 0:
            var w = dot(_omega(bset, pr.b) - _omega(bset, pr.a), n)
            var cap = cs * lam
            var na = min(max(pr.spin_acc - w / kk, -cap), cap)
            var dl = na - pr.spin_acc
            pr.spin_acc = na
            if dl != 0:
                if bset.is_dynamic(pr.a):
                    bset.bodies[pr.a].apply_angular_impulse(n * -dl)
                if bset.is_dynamic(pr.b):
                    bset.bodies[pr.b].apply_angular_impulse(n * dl)
    if cr > 0:
        var tb = tangent_basis(n)
        var wr = _omega(bset, pr.b) - _omega(bset, pr.a)
        var nr = Vec3(0, 0, 0, 0)
        for ti in range(2):
            var t = tb[0] if ti == 0 else tb[1]
            var kk = Real(0)
            if bset.is_dynamic(pr.a):
                kk += bset.bodies[pr.a].angular_only_factor(t)
            if bset.is_dynamic(pr.b):
                kk += bset.bodies[pr.b].angular_only_factor(t)
            var cur = dot(pr.roll_acc, t)
            if kk > 0:
                cur -= dot(wr, t) / kk
            nr = nr + t * cur
        var cap = cr * lam
        var m2 = dot(nr, nr)
        if m2 > cap * cap:
            nr = nr * (cap / sqrt(m2)) if m2 > 0 else nr
        var dl = nr - pr.roll_acc
        pr.roll_acc = nr
        if bset.is_dynamic(pr.a):
            bset.bodies[pr.a].apply_angular_impulse(-dl)
        if bset.is_dynamic(pr.b):
            bset.bodies[pr.b].apply_angular_impulse(dl)


def _omega[B: Body6](bset: BodySet[B], i: Int) -> Vec3:
    if bset.moves(i):
        return bset.bodies[i].omega_world()
    return Vec3(0, 0, 0, 0)


def restitution_pass[B: Body6](
    mut bset: BodySet[B],
    mut pairs: List[ContactConstraint],
    lo: Int,
    hi: Int,
    iters: Int,
    threshold: Real = 1.0,  # m/s approach speed to trigger (SolverConfig
    # .restitution_threshold; default matches the old comptime REST_THRESH)
):
    """Box2D v3 restitution: after the substeps have resolved penetration,
    push each point that arrived faster than the threshold back toward
    `vn = -e·vn0` (its own clamped accumulator, so sweeps can correct)."""
    for _ in range(iters):
        for c in range(lo, hi):
            ref pr = pairs[c]
            # ROADMAP 17.23: combined via each body's own
            # `restitution_combine` (default `Combine.maximum` for every
            # body -- `combine`'s docstring), so an all-default scene's
            # `max(a, b)` is bit-identical to before this existed.
            var e = combine(
                bset.restitution[pr.a], bset.restitution[pr.b],
                bset.restitution_combine[pr.a],
                bset.restitution_combine[pr.b],
            )
            if e <= 0:
                continue
            var n = pr.m.normal
            for k in range(pr.m.count):
                if pr.vn0[k] >= -threshold:
                    continue
                var pwa = anchor_world(bset, pr.a, pr.ra[k], pr.oa[k], pr.ea, n)
                var pwb = anchor_world(bset, pr.b, pr.rb[k], pr.ob[k], pr.eb, -n)
                var va = Vec3(0, 0, 0, 0)
                var ka = Real(0)
                if bset.moves(pr.a):
                    va = bset.bodies[pr.a].velocity_at(pwa)
                if bset.is_dynamic(pr.a):
                    ka = bset.bodies[pr.a].inv_mass() + bset.bodies[
                        pr.a
                    ].angular_factor(pwa - bset.bodies[pr.a].position(), n)
                var vb = Vec3(0, 0, 0, 0)
                var kb = Real(0)
                if bset.moves(pr.b):
                    vb = bset.bodies[pr.b].velocity_at(pwb)
                if bset.is_dynamic(pr.b):
                    kb = bset.bodies[pr.b].inv_mass() + bset.bodies[
                        pr.b
                    ].angular_factor(pwb - bset.bodies[pr.b].position(), n)
                ka *= _cs(bset, pr.a)
                kb *= _cs(bset, pr.b)
                var denom = ka + kb
                if denom <= 0:
                    continue
                var vn = dot(vb - va, n)
                var target = -e * pr.vn0[k]
                var new_acc = max(pr.racc[k] + (target - vn) / denom, 0)
                var dl = new_acc - pr.racc[k]
                pr.racc[k] = new_acc
                if dl != 0:
                    var j = n * dl
                    if bset.is_dynamic(pr.a):
                        bset.bodies[pr.a].apply_impulse(-j * _cs(bset, pr.a), pwa)
                    if bset.is_dynamic(pr.b):
                        bset.bodies[pr.b].apply_impulse(j * _cs(bset, pr.b), pwb)


struct _ColorTask[B: Body6, F: Int](Task):
    """One same-colour pair per item: no two share a dynamic body."""

    var bset: Pointer[BodySet[Self.B], MutUnsafeUntrackedOrigin]
    var pairs2: Pointer[List[ContactConstraint], MutUnsafeUntrackedOrigin]
    var cache: Pointer[SweepCache, MutUnsafeUntrackedOrigin]
    var lo: Int
    var h: Real
    var bias_rate: Real
    var mass_scale: Real
    var impulse_scale: Real
    var use_bias: Bool
    var mu: Real
    var max_push: Real

    def __init__(
        out self, mut bset: BodySet[Self.B], mut pairs2: List[ContactConstraint], mut cache: SweepCache, lo: Int,
        h: Real, bias_rate: Real, mass_scale: Real, impulse_scale: Real, use_bias: Bool, mu: Real,
        max_push: Real,
    ):
        self.bset = Pointer(to=bset).unsafe_origin_cast[MutUnsafeUntrackedOrigin]()
        self.pairs2 = Pointer(to=pairs2).unsafe_origin_cast[MutUnsafeUntrackedOrigin]()
        self.cache = Pointer(to=cache).unsafe_origin_cast[MutUnsafeUntrackedOrigin]()
        self.lo = lo
        self.h = h
        self.bias_rate = bias_rate
        self.mass_scale = mass_scale
        self.impulse_scale = impulse_scale
        self.use_bias = use_bias
        self.mu = mu
        self.max_push = max_push

    def run(self, k: Int):
        solve_contact[F=Self.F](
            self.bset[], self.pairs2[], self.cache[], self.lo + k, self.h, self.bias_rate, self.mass_scale,
            self.impulse_scale, self.use_bias, self.mu, self.max_push,
        )


def solve_color_parallel[B: Body6, F: Int](
    mut bset: BodySet[B],
    mut pairs2: List[ContactConstraint],
    mut cache: SweepCache,
    lo: Int,
    hi: Int,
    h: Real,
    bias_rate: Real,
    mass_scale: Real,
    impulse_scale: Real,
    use_bias: Bool,
    mu: Real,
    workers: Int = 0,
    dispatch: Dispatch = Dispatch.parallel(),
    max_push: Real = 4,
):
    """Solve one color's pairs as `_ColorTask` items run by `dispatch`
    (ROADMAP 17.75). Same-color pairs share no dynamic body, so the writes
    are disjoint and the result is bit-identical to solving the color
    serially, whoever runs the items."""
    var task = _ColorTask[B, F](bset, pairs2, cache, lo, h, bias_rate, mass_scale, impulse_scale, use_bias, mu, max_push)
    dispatch_for(dispatch, task, hi - lo, workers)


# ------------------------------------------------------ contact modification

union ContactEffect(Equatable, ImplicitlyCopyable):
    """What a `ContactRule` does to the contacts of its body (ROADMAP 17.26)."""

    case one_way(Vec3, Real)
    """Direction, depth: a contact counts only when its normal toward the other body is within 60 degrees of the
    direction, the other body is not moving along it faster than 0.1 m/s, and it has not sunk deeper than the depth into
    the platform -- so a body passes up through it and lands on it from above."""
    case conveyor(Vec3)  # friction drags toward the body's surface moving at this velocity (m/s)
    case friction(Real)  # this coefficient instead of the combined one

    def parts(self) -> Tuple[Int, Vec3, Real]:
        """What a snapshot has: the number of the kind, its vector and its value, 0 where the kind has none."""
        match self:
            case .one_way(dir, depth):
                return (0, dir, depth)
            case .conveyor(vel):
                return (1, vel, Real(0))
            case .friction(mu):
                return (2, Vec3(0, 0, 0, 0), mu)

    @staticmethod
    def from_parts(kind: Int, v: Vec3, x: Real) -> Optional[Self]:
        """None for a number no kind has."""
        match kind:
            case 0:
                return Self.one_way(v, x)
            case 1:
                return Self.conveyor(v)
            case 2:
                return Self.friction(x)
            case _:
                return None


@fieldwise_init
struct ContactRule(Equatable, ImplicitlyCopyable):
    """A rule applied to one body's contacts of the frame, after collection."""

    var body: Int  # -1 in a free entry of `ContactScene6.rules`
    var effect: ContactEffect

    @staticmethod
    def free() -> Self:
        return Self(-1, .friction(0))


def apply_rules[B: Body6](
    bset: BodySet[B], rules: List[ContactRule], mut pairs: List[ContactConstraint]
):
    """Drop or modify this frame's contacts according to `rules`. With no
    rules nothing is touched (the parity with the unmodified solver)."""
    if len(rules) == 0:
        return
    var kept = List[ContactConstraint](capacity=len(pairs))
    for c in range(len(pairs)):
        ref pr = pairs[c]
        var keep = True
        for r in range(len(rules)):
            ref ru = rules[r]
            var on_a = pr.a == ru.body
            var on_b = pr.b == ru.body
            if not on_a and not on_b:
                continue
            match ru.effect:
                case .one_way(dir, depth):
                    # normal from the platform toward the other body
                    var n = pr.m.normal if on_a else -pr.m.normal
                    var other = pr.b if on_a else pr.a
                    var up_v = Real(0)
                    if bset.moves(other):
                        up_v = dot(bset.bodies[other].linear_velocity(), dir)
                    var deepest = Real(0)
                    for k in range(pr.m.count):
                        deepest = max(deepest, pr.m.depths[k])
                    if dot(n, dir) < 0.5 or up_v > 0.1 or deepest > depth:
                        keep = False
                case .conveyor(vel):
                    # relative surface velocity of b w.r.t. a, tangential part
                    var u = vel if on_b else -vel
                    var nn = pr.m.normal
                    pr.vsurf = pr.vsurf + (u - nn * dot(u, nn))
                case .friction(mu):
                    pr.mu_override = mu
        if keep:
            kept.append(pr)
    pairs = kept^
