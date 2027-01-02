"""Differentiable, batchable rigid contact solver -- the differentiable subset
of `ContactScene6` (ROADMAP 17.20) and its many-worlds layout (17.18).

`ContactScene6` is written in concrete `Vec3`/`Real`, over a `Body6` trait
whose every method returns those; threading a coefficient ring through it
would mean re-typing the body representations, the collider set and every
narrowphase routine. This module instead re-states the SAME per-frame
algorithm -- speculative contact collection with the warm-start cache rule,
then per substep: gravity, warm start, soft (Box2D v3 / Solver2D) normal +
Coulomb friction sweeps, pose integration, a bias-free relax sweep -- for
spheres, boxes and capsules, moving or fixed, and static planes, over any
`SolverField` scalar `F`:

  * `RealF`                 one world, the production arithmetic;
  * `DualReal`, `DualBatch` forward-mode gradient (1 or 4 directions);
  * `RevReal`               reverse mode (whole gradient in one sweep);
  * `BatchReal[W]`          W worlds stepped together, one per SIMD lane.

Differentiable subset boundary (stated here per testing law v3 §1):
  - constraints: contacts with Coulomb friction and restitution (of a pair the
    larger of the two bodies'; a plane has none), ball joints and hinges; no other joints, no limits, motors or
    breaking, no sleep, no CCD, no soft bodies, no scaling by mass ratio (`SolverConfig.max_mass_ratio`)
    and no solve of a blow's points together (`SolverConfig.block_hit_speed`).
    Contacts get stiffer with their load as in production (`stiffen_loaded`);
  - boxes and capsules: `collision/manifold_field.mojo`. The production
    narrowphase chooses the features (which face, edge, corner) from the
    numbers, and the points are computed again from those features over `F`;
    so a derivative is that of the features in use, and at a change of
    features it jumps. They turn by the exact exponential and the
    gyroscopic step of `QuatBody6`;
  - the orientation of a sphere without a joint integrates to first order
    (q += h/2 w q, renormalised): it agrees with `QuatBody6` to O(h^2) per substep and only
    enters through the rotating contact anchors;
  - a gap wider than `SPEC_BASE` is a contact only if this step's motion can
    close it (`contact_gen.shapes_reach`), as in production. Sphere against
    sphere, and anything against a plane, do not ask: there a body can be
    stopped one frame before it arrives;
  - a plane stands in for the top face of a static box (`tests/test_diffsolver.mojo`
    compares spheres, `tests/test_diff_boxes.mojo` the rest, with `ContactScene6`,
    and `tests/test_diff_joints.mojo` the joints).

Every branch of the solve is written branch-free with `SolverField.positive`
(1 where > 0, else 0, zero derivative): a contact's presence, the
speculative-vs-soft bias choice, the accumulated-impulse clamp and the
friction cone. So the derivative convention at a contact switch is the
subgradient that treats the switch as frozen -- the same "one contact
schedule" caveat `physics/diffrigid.mojo` measures -- and lanes of a batch
that take different branches still run the same instruction stream.
What moves a landing in time has no derivative that way: a ball that rolls as
soon as it lands travels mu per metre of drop, not (6/7) / v. `impact_time`
puts it right (`tests/test_impact_time.mojo`).

A pair of spheres, or a sphere and a plane, is carried every frame with an
activity indicator `on`; an inactive pair's impulses are multiplied by 0 and
its accumulators reset, which is exactly `ContactScene6`'s cache rule (a pair
absent last frame starts from zero). The other pairs have as many slots as
the world with the most points needs, and each world matches its own points
with those of the last frame.
"""

from std.math import sqrt
from scheduler.dispatch import Dispatch, Task, dispatch_for
from geometry.vec import Real, Vec3, dot
from geometry.spin import FINEST, MOST_PARTS, turns_fast
from geometry.field import SolverField, RealF, BatchReal
from geometry.field3 import V3, QF, relu, relu_k, clamp_sym, clamp_sym_k, length, tangent_basis_f
from collision.collider_set import SPEC_BASE, ColliderSet, Pose3, ShapeDesc, ShapeKind
from collision.contact_gen import TOUCH_SHARE, shapes_reach
from collision.manifold import StepMotion, incident_face
from collision.manifold_field import (
    ApproachF, AxesF, FieldManifold, StepMotionF, axes_lane, box_box_field, capsule_box_field, capsule_capsule_field, capsule_sphere_field,
    sphere_box_field,
)


# ---------------------------------------------------------------- bodies


@fieldwise_init
struct DiffBody[F: SolverField](Copyable, Movable):
    """A sphere, a box or a capsule (axis = its y). `half` holds a box's half
    extents, (radius, half length, 0) of a capsule, (radius, 0, 0) of a sphere.
    A `fixed` body takes no impulse, has no velocity and never moves."""

    var kind: ShapeKind
    var fixed: Bool
    var pos: V3[Self.F]
    var vel: V3[Self.F]
    var omega: V3[Self.F]
    var q: QF[Self.F]
    var mass: Self.F
    var half: V3[Self.F]
    var restitution: Self.F  # of a pair: the larger of the two
    var jointed: Bool  # a sphere on a joint turns exactly, as its anchor does
    # of the pose, refreshed whenever it moves (not used by a sphere)
    var ax: AxesF[Self.F]
    var iw: Array[V3[Self.F], 3]  # rows of the world inverse inertia

    def inv_mass(self) -> Self.F:
        return self.mass.recip()

    def is_sphere(self) -> Bool:
        return self.kind == ShapeKind.sphere

    def is_round(self) -> Bool:
        return self.kind != ShapeKind.box

    def moment(self) -> V3[Self.F]:
        """Principal moments, as `Inertia3.box` / `Inertia3.capsule`."""
        ref h = self.half
        if self.kind == ShapeKind.box:
            var k = self.mass * Self.F.const(1.0 / 3.0)
            var x = h.x * h.x
            var y = h.y * h.y
            var z = h.z * h.z
            return V3[Self.F](k * (y + z), k * (x + z), k * (x + y))
        var r2 = h.x * h.x
        var cyl_h = h.y * Self.F.const(2)
        var mcyl = self.mass * cyl_h * (cyl_h + h.x * Self.F.const(4.0 / 3.0)).recip()
        var msph = self.mass - mcyl
        var iy = r2 * (Self.F.const(0.5) * mcyl + Self.F.const(0.4) * msph)
        var hl2 = h.y * h.y
        var across = mcyl * (hl2 * Self.F.const(1.0 / 3.0) + r2 * Self.F.const(0.25)) + msph * (
            Self.F.const(0.4) * r2 + hl2 + Self.F.const(0.75) * h.y * h.x
        )
        return V3[Self.F](across, iy, across)

    def refresh(mut self, inv_moment: V3[Self.F]):
        """After the pose changed: the axes and R diag(1 / I) Rt."""
        self.ax = self.q.axes()
        if self.fixed:
            return
        var a = self.ax[0] * inv_moment.x
        var b = self.ax[1] * inv_moment.y
        var c = self.ax[2] * inv_moment.z
        self.iw[0] = self.ax[0] * a.x + self.ax[1] * b.x + self.ax[2] * c.x
        self.iw[1] = self.ax[0] * a.y + self.ax[1] * b.y + self.ax[2] * c.y
        self.iw[2] = self.ax[0] * a.z + self.ax[1] * b.z + self.ax[2] * c.z

    @always_inline
    def spin_response(self, l: V3[Self.F]) -> V3[Self.F]:
        """The change of the angular velocity by an angular impulse."""
        if self.is_sphere():
            # solid sphere: I = 2/5 m r^2
            return l * (Self.F.const(0.4) * self.mass * self.half.x * self.half.x).recip()
        return V3[Self.F](self.iw[0].dot(l), self.iw[1].dot(l), self.iw[2].dot(l))

    @always_inline
    def velocity_at(self, p: V3[Self.F]) -> V3[Self.F]:
        return self.vel + self.omega.cross(p - self.pos)

    @always_inline
    def factor(self, r: V3[Self.F], n: V3[Self.F]) -> Self.F:
        """Effective inverse mass inv_mass + n·((I⁻¹ (r×n)) × r) --
        `Body6.inv_mass() + angular_factor(r, n)`."""
        var u = self.spin_response(r.cross(n))
        return self.inv_mass() + n.dot(u.cross(r))

    @always_inline
    def apply_impulse(mut self, j: V3[Self.F], at: V3[Self.F]):
        self.vel = self.vel + j * self.inv_mass()
        self.omega = self.omega + self.spin_response((at - self.pos).cross(j))

    def gyrate(mut self, moment: V3[Self.F], inv_moment: V3[Self.F], h: Self.F):
        """The rate after `h` without a torque: `rigid6.lgvci_rate`, whose fixed
        point runs in each lane until that lane has converged; a lane that
        turns too far for it gets `_split_turns`."""
        comptime V = V3[Self.F]
        if self.is_sphere():
            return
        var half = Self.F.const(0.5)
        var jd = V(
            (moment.y + moment.z - moment.x) * half, (moment.x + moment.z - moment.y) * half,
            (moment.x + moment.y - moment.z) * half,
        )
        var wb = self.q.conjugate().rotate(self.omega)
        var pi = V(wb.x * moment.x, wb.y * moment.y, wb.z * moment.z)
        var g = pi * h
        var f = wb * h
        var open = List[Int](length=Self.F.LANES, fill=1)
        var fast = List[Int](length=Self.F.LANES, fill=0)
        for k in range(Self.F.LANES):
            if turns_fast(pi.lane(k), moment.lane(k), h.lane(k)):
                fast[k] = 1
                open[k] = 0
        for _ in range(5):
            var ab = _rotation_series(f)
            # the axial vector of F Jd - Jd Ft, F = 1 + a [f] + b [f]^2
            var a = ab[0]
            var b = ab[1]
            var x = a * f.x
            var y = a * f.y
            var z = a * f.z
            var yz = b * f.y * f.z
            var xz = b * f.x * f.z
            var xy = b * f.x * f.y
            var ax = V(
                (yz + x) * jd.y - (yz - x) * jd.z, (xz + y) * jd.z - (xz - y) * jd.x, (xy + z) * jd.x - (xy - z) * jd.y,
            )
            var e = g - ax
            var df = V(e.x * inv_moment.x, e.y * inv_moment.y, e.z * inv_moment.z)
            f = V.pick([f, f + df], open)
            var more = False
            for k in range(Self.F.LANES):
                var d = df.lane(k)
                var v = f.lane(k)
                if open[k] == 1 and dot(d, d) <= Real(1e-14) * dot(v, v):
                    open[k] = 0
                more = more or open[k] == 1
            if not more:
                break
        # the momentum in the turned frame: Ft pi
        var ab = _rotation_series(f)
        var c = f.cross(pi)
        var turned = pi - c * ab[0] + f.cross(c) * ab[1]
        if 1 in fast:
            turned = V.pick([turned, _split_turns(pi, moment, inv_moment, h)], fast)
        pi = turned
        self.omega = self.q.rotate(V(pi.x * inv_moment.x, pi.y * inv_moment.y, pi.z * inv_moment.z))

    def act(self, local: V3[Self.F]) -> V3[Self.F]:
        return self.q.rotate(local) + self.pos

    def to_local(self, p: V3[Self.F]) -> V3[Self.F]:
        return self.q.conjugate().rotate(p - self.pos)


def _split_turns[F: SolverField](momentum: V3[F], moment: V3[F], inv_moment: V3[F], h: F) -> V3[F]:
    """The momentum in body axes after `h`: `spin.free_turn` without the pose.
    The turns about the momentum leave it as it is. A part is also short enough
    for `_rotation_series`. What is chosen from the numbers (the middle axis,
    how many parts) has no derivative."""
    comptime V = V3[F]
    var middle = List[Int]()
    var first = List[Vec3]()
    var parts = List[Int]()
    var share = List[Real]()
    var most = 1
    for k in range(F.LANES):
        var free = inv_moment.lane(k)
        var l = momentum.lane(k)
        var per = max(min(free[0], free[1]), min(max(free[0], free[1]), free[2]))
        var top = max(free[0], max(free[1], free[2]))
        middle.append(0 if free[0] == per else (1 if free[1] == per else 2))
        var rest = abs(free - Vec3(per, per, per, 0))
        var one = Vec3(0, 0, 1, 0)
        if rest[0] >= rest[1] and rest[0] >= rest[2]:
            one = Vec3(1, 0, 0, 0)
        elif rest[1] >= rest[2]:
            one = Vec3(0, 1, 0, 0)
        first.append(one)
        # the fastest that this energy lets the body turn is sqrt(2 E / I_min)
        var step = h.lane(k)
        var turn = max(sqrt(dot(l, l)) * per / FINEST, sqrt(dot(l, l * free) * top)) * step
        var n = Int(min(turn, Real(MOST_PARTS - 1))) + 1 if turn == turn else 1
        parts.append(n)
        share.append(Real(1) / Real(n))
        most = max(most, n)
    var per = F.pick([inv_moment.x, inv_moment.y, inv_moment.z], middle)
    var dt = h * F.lanes(share)
    var rest = V((inv_moment.x - per) * dt, (inv_moment.y - per) * dt, (inv_moment.z - per) * dt)
    var one = V.lanes(first)
    var whole = V(rest.x * one.x, rest.y * one.y, rest.z * one.z)
    var half = (rest - whole) * F.const(0.5)
    var l = momentum
    for part in range(most):
        var now = l
        for by in [half, whole, half]:
            var f = V(by.x * now.x, by.y * now.y, by.z * now.z)
            var ab = _rotation_series(f)
            var c = f.cross(now)
            now = now - c * ab[0] + f.cross(c) * ab[1]
        var on = List[Int]()
        for k in range(F.LANES):
            on.append(Int(part < parts[k]))
        l = V.pick([l, now], on)
    return l


def _rotation_series[F: SolverField](f: V3[F]) -> Tuple[F, F]:
    """sin|f| / |f| and (1 - cos|f|) / |f|^2, by their series (no root)."""
    var u = f.dot(f)
    var a = F.const(1.0 / 6227020800.0)
    var b = F.const(1.0 / 87178291200.0)
    var ac: List[Real] = [-1.0 / 39916800.0, 1.0 / 362880.0, -1.0 / 5040.0, 1.0 / 120.0, -1.0 / 6.0, 1.0]
    var bc: List[Real] = [-1.0 / 479001600.0, 1.0 / 3628800.0, -1.0 / 40320.0, 1.0 / 720.0, -1.0 / 24.0, 0.5]
    for k in range(len(ac)):
        a = a * u + F.const(ac[k])
        b = b * u + F.const(bc[k])
    return (a, b)


@fieldwise_init
struct DiffPlane(Copyable, ImplicitlyCopyable, Movable):
    """Static half-space {x : n·x <= offset}; `n` (unit) points out of the
    solid. Stands in for a static box's top face (module docstring)."""

    var n: Vec3
    var offset: Real


@fieldwise_init
struct DiffContact[F: SolverField](Copyable, ImplicitlyCopyable, Movable):
    """One contact point. `b >= 0` is a body index; `b < 0` is plane `-b - 1`.
    Normal points a -> b."""

    var a: Int
    var b: Int
    var n: V3[Self.F]
    var t1: V3[Self.F]
    var t2: V3[Self.F]
    # Anchors: a part that turns with the body (`la`, `lb`; none on a sphere)
    # and a world-frame offset (ROADMAP 17.19: a round side's contact does not
    # turn with it; `contact6.ContactConstraint` documents the same scheme).
    # For a plane `rb` is the world point.
    var la: V3[Self.F]
    var lb: V3[Self.F]
    var ra: V3[Self.F]
    var rb: V3[Self.F]
    var depth: Self.F
    var on: Self.F  # 1 = in contact (incl. speculative margin), 0 = absent
    var acc: Self.F
    var acc_t1: Self.F
    var acc_t2: Self.F
    var vn0: Self.F  # normal speed when the step began (only where something bounces)


@fieldwise_init
struct DiffJoint[F: SolverField](Copyable, ImplicitlyCopyable, Movable):
    """`joints6.Joint6`, a ball joint or a hinge: the anchors `la` and `lb`
    coincide, and the two axes of a hinge stay aligned. All in body frames."""

    var hinge: Bool
    var a: Int
    var b: Int
    var la: V3[Self.F]
    var lb: V3[Self.F]
    var axis_a: V3[Self.F]
    var axis_b: V3[Self.F]
    var acc: V3[Self.F]
    var acc_ang: V3[Self.F]


@fieldwise_init
struct _Softness[F: SolverField](Copyable, ImplicitlyCopyable, Movable):
    """The three numbers a soft row is solved with."""

    var bias_rate: Self.F
    var mass_scale: Self.F
    var impulse_scale: Self.F


@fieldwise_init
struct _Patch(Copyable, Movable):
    """Where a pair's points are in the contact list, and what the next frame
    needs to find them again."""

    var first: Int
    var slots: Int
    var count: List[Int]
    """Points per lane."""
    var key: List[Vec3]
    """`slots` x lanes: the point in the frame of body a."""


comptime LANDING_SLOP: Real = 1e-5
"""`DiffWorld.impact_time`: a gap or an overlap (m) that may be rounding."""


def length3(v: Vec3) -> Real:
    return sqrt(dot(v, v))


def _round_box[F: SolverField](r: DiffBody[F], box: DiffBody[F], reach: F) -> FieldManifold[F]:
    """A sphere or a capsule against a box; the normal points to the box."""
    if r.is_sphere():
        return sphere_box_field(r.pos, r.half.x + reach, box.pos, box.ax, box.half)
    return capsule_box_field(r.pos, r.ax[1], r.half.y, r.half.x + reach, box.pos, box.ax, box.half)


def _core[F: SolverField](b: DiffBody[F], p: V3[F]) -> Tuple[V3[F], V3[F]]:
    """`contact6.round_core`: the point of a sphere's or a capsule's middle
    nearest to `p`, in the body frame and in the world."""
    if b.kind != ShapeKind.capsule:
        return (V3[F].zero(), b.pos)
    var y = clamp_sym((p - b.pos).dot(b.ax[1]), b.half.y)
    return (V3[F](F.zero(), y, F.zero()), b.pos + b.ax[1] * y)


# ----------------------------------------------------------------- world


struct DiffWorld[F: SolverField](Movable):
    """Spheres, boxes, capsules and planes under gravity, stepped with the
    `ContactScene6` soft-step contact solve (module docstring has the subset
    boundary)."""

    var bodies: List[DiffBody[Self.F]]
    var planes: List[DiffPlane]
    var contacts: List[DiffContact[Self.F]]
    var joints: List[DiffJoint[Self.F]]
    var patches: List[_Patch]
    """One per candidate pair, in the visiting order of `_pair`."""
    var _hulls: ColliderSet
    """Empty: `shapes_reach` reads hull vertices from it, and there are none."""
    var gravity: V3[Self.F]
    var mu: Self.F
    var substeps: Int
    var iters: Int
    var hertz: Real
    var zeta: Real
    var stiffen_loaded: Bool
    """`SolverConfig.stiffen_loaded` (#256): a contact that carries more than
    the weight of its lighter body is a stiffer spring. The derivative goes
    through the load."""
    var _soft: List[_Softness[Self.F]]
    """One per contact, for this step."""
    var contact_k: Real
    """ROADMAP 17.84: 0 (default) = the sharp contact switch `positive`;
    > 0 = `smooth_positive(contact_k)` for the presence (depth + margin) of a
    sphere on a plane or another sphere, so the gradient sees the contact onset.
    A box or a capsule always has the sharp switch: its points come and go with
    its features. The impulse clamps and the friction cone stay sharp unless
    `clamp_k` > 0."""
    var clamp_k: Real
    """ROADMAP 17.84: 0 (default) = sharp; > 0 = the normal-impulse clamp
    (accumulated impulse >= 0) and the friction cone (|tangent| <= mu
    lambda_n) use `relu_k(., clamp_k)`, so a gradient sees an impulse
    reaching its bound (`test_smooth_positive` measures the bias)."""
    # Arrivals faster than this (m/s) bounce (`SolverConfig.restitution_threshold`).
    var restitution_threshold: Real
    var _bounces: Bool  # some body has a restitution; without one no step pays for it
    var impact_time: Bool
    """ROADMAP 17.84: False (default) = as `ContactScene6`. True = a body that
    lands inside a substep keeps its old velocity until it lands and has the
    new one after that, so positions have the derivative by the moment of
    landing (DiffTaichi, https://arxiv.org/pdf/1910.00935). It moves a landing
    by less than a substep; a substep with a landing costs a second solve."""
    var _far: List[Self.F]
    """Per contact, while `impact_time` solves: 1 = apart when the substep began."""
    var _lands: List[List[Int]]
    """Per contact and lane: 1 = it closes in this substep."""
    var _leave: List[Self.F]
    """Per contact: the normal speed to leave a landing with."""

    def __init__(out self):
        self.bodies = List[DiffBody[Self.F]]()
        self.planes = List[DiffPlane]()
        self.contacts = List[DiffContact[Self.F]]()
        self.joints = List[DiffJoint[Self.F]]()
        self.patches = List[_Patch]()
        self._hulls = ColliderSet()
        self.gravity = V3[Self.F].const(Vec3(0, -9.8, 0, 0))
        self.mu = Self.F.const(0.5)
        self.substeps = 4
        self.iters = 4
        self.hertz = 30
        self.zeta = 10
        self.stiffen_loaded = True
        self._soft = List[_Softness[Self.F]]()
        self.contact_k = 0
        self.clamp_k = 0
        self.restitution_threshold = 1
        self._bounces = False
        self.impact_time = False
        self._far = List[Self.F]()
        self._lands = List[List[Int]]()
        self._leave = List[Self.F]()

    def _add(
        mut self, kind: ShapeKind, fixed: Bool, pos: V3[Self.F], vel: V3[Self.F], q: QF[Self.F], half: V3[Self.F],
        mass: Self.F,
    ) -> Int:
        var z = V3[Self.F].zero()
        self.bodies.append(DiffBody[Self.F](
            kind, fixed, pos, vel, z, q, mass, half, Self.F.zero(), False, AxesF[Self.F](fill=z), Array[V3[Self.F], 3](fill=z)
        ))
        self._forget()
        return len(self.bodies) - 1

    def add_sphere(
        mut self, pos: V3[Self.F], vel: V3[Self.F], radius: Self.F, mass: Self.F
    ) -> Int:
        var half = V3[Self.F](radius, Self.F.zero(), Self.F.zero())
        return self._add(ShapeKind.sphere, False, pos, vel, QF[Self.F].identity(), half, mass)

    def add_box(mut self, pos: V3[Self.F], vel: V3[Self.F], half: V3[Self.F], mass: Self.F) -> Int:
        """Turn it by setting `bodies[i].q`."""
        return self._add(ShapeKind.box, False, pos, vel, QF[Self.F].identity(), half, mass)

    def add_capsule(
        mut self, pos: V3[Self.F], vel: V3[Self.F], radius: Self.F, half_len: Self.F, mass: Self.F
    ) -> Int:
        """Its axis is the body's y; turn it by setting `bodies[i].q`."""
        var half = V3[Self.F](radius, half_len, Self.F.zero())
        return self._add(ShapeKind.capsule, False, pos, vel, QF[Self.F].identity(), half, mass)

    def add_fixed_box(mut self, pos: V3[Self.F], q: QF[Self.F], half: V3[Self.F]) -> Int:
        return self._add(ShapeKind.box, True, pos, V3[Self.F].zero(), q, half, Self.F.const(1))

    def add_plane(mut self, n: Vec3, offset: Real) -> Int:
        self.planes.append(DiffPlane(n, offset))
        self._forget()
        return len(self.planes) - 1

    def add_ball_joint(mut self, a: Int, b: Int, la: V3[Self.F], lb: V3[Self.F]) raises:
        """The point `la` of body a and the point `lb` of body b stay together
        (each in its body's frame). The two bodies still collide."""
        self._add_joint(a, b, la, lb, Vec3(0, 0, 1, 0), False)

    def add_hinge(mut self, a: Int, b: Int, la: V3[Self.F], lb: V3[Self.F], axis: Vec3) raises:
        """A ball joint that turns about `axis` only. As in `Joint6.hinge` the
        axis (unit) is the same in both body frames; set `joints[i].axis_b`
        where the bodies are not made parallel."""
        if not abs(length3(axis) - 1) < 1e-3:
            raise Error("DiffWorld.add_hinge: the axis must be a unit vector")
        self._add_joint(a, b, la, lb, axis, True)

    def _add_joint(mut self, a: Int, b: Int, la: V3[Self.F], lb: V3[Self.F], axis: Vec3, hinge: Bool) raises:
        var n = len(self.bodies)
        if a < 0 or a >= n or b < 0 or b >= n:
            raise Error("DiffWorld: a joint names a body that does not exist")
        if a == b:
            raise Error("DiffWorld: a joint needs two different bodies")
        if self.bodies[a].fixed and self.bodies[b].fixed:
            raise Error("DiffWorld: a joint between two fixed bodies")
        var z = V3[Self.F].zero()
        var u = V3[Self.F].const(axis)
        self.joints.append(DiffJoint[Self.F](hinge, a, b, la, lb, u, u, z, z))
        self.bodies[a].jointed = True
        self.bodies[b].jointed = True

    def _forget(mut self):
        """Another set of pairs: every contact starts from zero."""
        self.contacts = List[DiffContact[Self.F]]()
        self.patches = List[_Patch]()
        for _ in range(self._pairs()):
            self.patches.append(_Patch(0, 0, List[Int](length=Self.F.LANES, fill=0), List[Vec3]()))

    def _pairs(self) -> Int:
        var n = len(self.bodies)
        return n * len(self.planes) + n * (n - 1) // 2

    def _blank(self, a: Int, b: Int) -> DiffContact[Self.F]:
        var z = V3[Self.F].zero()
        var f0 = Self.F.zero()
        return DiffContact[Self.F](a, b, z, z, z, z, z, z, z, f0, f0, f0, f0, f0, f0)

    # ------------------------------------------------------------ collect

    def _reach(self, i: Int) -> Self.F:
        """How fast a point of the body can move (`solver6._reach_vel`; of a
        sphere, whose surface does not move by turning, the speed)."""
        ref b = self.bodies[i]
        if b.is_sphere():
            return length(b.vel)
        var half = b.half if b.kind == ShapeKind.box else V3[Self.F](b.half.x, b.half.y, b.half.x)
        return length(b.vel) + length(b.omega) * length(half)

    def _collect(mut self, dt: Real):
        """Every candidate pair in `ContactScene6`'s visiting order for a scene
        whose static ground comes first: each body against each plane, then
        body pairs (i, j), i < j."""
        var old = self.contacts.copy()
        self.contacts = List[DiffContact[Self.F]]()
        var p = 0
        for i in range(len(self.bodies)):
            for k in range(len(self.planes)):
                if self.bodies[i].fixed:
                    pass
                elif self.bodies[i].is_sphere():
                    self._spheres(p, i, -k - 1, dt, old)
                else:
                    self._on_plane(p, i, k, dt, old)
                p += 1
        for i in range(len(self.bodies)):
            for j in range(i + 1, len(self.bodies)):
                if self.bodies[i].fixed and self.bodies[j].fixed:
                    pass
                elif self.bodies[i].is_sphere() and self.bodies[j].is_sphere():
                    self._spheres(p, i, j, dt, old)
                else:
                    self._shapes(p, i, j, dt, old)
                p += 1

    def _spheres(mut self, p: Int, a: Int, b: Int, dt: Real, old: List[DiffContact[Self.F]]):
        """A sphere against a plane or another sphere: normal, depth, anchors,
        tangents, and the presence indicator `on` (depth > -speculative margin,
        the margin `collision.contact_gen.speculative_margin` uses with
        spec_dt = dt). The pair is carried every frame, and its accumulators
        survive only while it is present -- `acc *= on`."""
        var half = Self.F.const(0.5)
        var dtf = Self.F.const(dt)
        var ct = old[self.patches[p].first] if self.patches[p].slots > 0 else self._blank(a, b)
        ref A = self.bodies[ct.a]
        var n: V3[Self.F]
        var depth: Self.F
        var point: V3[Self.F]
        var margin: Self.F
        if ct.b < 0:
            var pl = self.planes[-ct.b - 1]
            var np = V3[Self.F].const(pl.n)
            margin = Self.F.const(SPEC_BASE) + length(A.vel) * dtf
            var dist = np.dot(A.pos) - Self.F.const(pl.offset)
            depth = A.half.x - dist
            n = V3[Self.F].zero() - np
            # the sphere's own surface point (ROADMAP 17.19: the lever
            # arm must reach the ball's surface, `contact6.make_contact`)
            point = A.pos - np * A.half.x
            ct.rb = point
        else:
            ref Bb = self.bodies[ct.b]
            margin = (
                Self.F.const(SPEC_BASE) + (length(A.vel) + length(Bb.vel)) * dtf
            )
            var d = Bb.pos - A.pos
            var d2 = d.dot(d)
            var floor = Self.F.const(1e-12)
            var dist = (d2 + relu(floor - d2)).root()
            n = d * dist.recip()
            var ra_i = A.half.x + margin * half
            var rsum = A.half.x + Bb.half.x + margin
            depth = A.half.x + Bb.half.x - dist
            point = A.pos + n * (ra_i - (rsum - dist) * half)
            ct.rb = point - Bb.pos
        ct.n = n
        var tb = tangent_basis_f(n)
        ct.t1 = tb[0]
        ct.t2 = tb[1]
        ct.ra = point - A.pos
        if self._bounces:
            ct.vn0 = (self._vel(b, point) - self._vel(a, point)).dot(n)
        ct.depth = depth
        ct.on = (depth + margin).positive() if self.contact_k <= 0 else (depth + margin).smooth_positive(self.contact_k)
        ct.acc = ct.acc * ct.on
        ct.acc_t1 = ct.acc_t1 * ct.on
        ct.acc_t2 = ct.acc_t2 * ct.on
        self.patches[p].first = len(self.contacts)
        self.patches[p].slots = 1
        self.contacts.append(ct)

    def _on_plane(mut self, p: Int, a: Int, plane: Int, dt: Real, old: List[DiffContact[Self.F]]):
        """A box or a capsule on a plane: the corners of the face that looks at
        it, or both ends."""
        comptime V = V3[Self.F]
        ref A = self.bodies[a]
        var pl = self.planes[plane]
        var up = V.const(pl.n)
        var offset = Self.F.const(pl.offset)
        var margin = Self.F.const(SPEC_BASE) + self._reach(a) * Self.F.const(dt)
        var m = FieldManifold[Self.F](V.zero() - up)
        var ends: List[V]
        if A.kind == ShapeKind.box:
            var signs = Array[List[Real], 3](fill=List[Real]())
            var ia = List[Int]()
            var ib = List[Int]()
            var ic = List[Int]()
            for k in range(Self.F.LANES):
                var inc = incident_face(axes_lane(A.ax, k), pl.n)
                ia.append(inc[0])
                ib.append((inc[0] + 1) % 3)
                ic.append((inc[0] + 2) % 3)
                signs[0].append(inc[1])
            var ax: List[V] = [A.ax[0] * A.half.x, A.ax[1] * A.half.y, A.ax[2] * A.half.z]
            var face = A.pos + V.pick(ax, ia) * Self.F.lanes(signs[0])
            var eu = V.pick(ax, ib)
            var ev = V.pick(ax, ic)
            ends = [face + eu + ev, face - eu + ev, face - eu - ev, face + eu - ev]
        else:
            var e = A.ax[1] * A.half.y
            ends = [A.pos + e - up * A.half.x, A.pos - e - up * A.half.x]
        # each lane keeps its own points, closed up from slot 0
        var depth = List[Self.F]()
        for e in ends:
            depth.append(offset - up.dot(e))
        var which = List[List[Int]]()
        for k in range(Self.F.LANES):
            var mine = List[Int]()
            for e in range(len(ends)):
                if depth[e].lane(k) + margin.lane(k) > 0:
                    mine.append(e)
            m.count[k] = len(mine)
            which.append(mine^)
        for s in range(m.slots()):
            var idx = List[Int]()
            for k in range(Self.F.LANES):
                idx.append(which[k][s] if s < m.count[k] else 0)
            m.points[s] = V.pick(ends, idx)
            m.depths[s] = Self.F.pick(depth, idx)
        self._add_patch(p, a, -plane - 1, m, old)

    def _shapes(mut self, p: Int, i: Int, j: Int, dt: Real, old: List[DiffContact[Self.F]]):
        """Two bodies, at least one of them a box or a capsule: the pair
        dispatch of `ColliderSet.shape_pair`."""
        ref A = self.bodies[i]
        ref B = self.bodies[j]
        var margin = Self.F.const(SPEC_BASE)
        if not A.fixed:
            margin = margin + self._reach(i) * Self.F.const(dt)
        if not B.fixed:
            margin = margin + self._reach(j) * Self.F.const(dt)
        # far apart in every lane: nothing to compute, nothing on the tape
        var near = False
        for k in range(Self.F.LANES):
            var ha = A.half.lane(k)
            var hb = B.half.lane(k)
            var ra = length3(ha) + (ha[0] if A.is_round() else Real(0))
            var rb = length3(hb) + (hb[0] if B.is_round() else Real(0))
            if not length3(B.pos.lane(k) - A.pos.lane(k)) > ra + rb + margin.lane(k):
                near = True
        if not near:
            self.patches[p] = _Patch(0, 0, List[Int](length=Self.F.LANES, fill=0), List[Vec3]())
            return
        var half = margin * Self.F.const(0.5)
        var m: FieldManifold[Self.F]
        if A.kind == ShapeKind.box and B.kind == ShapeKind.box:
            m = box_box_field(
                A.pos, A.ax, A.half, B.pos, B.ax, B.half, half, ApproachF(self._motion_f(i, dt), self._motion_f(j, dt))
            )
        elif A.kind == ShapeKind.box:
            m = _round_box(B, A, margin).flipped()
        elif B.kind == ShapeKind.box:
            m = _round_box(A, B, margin)
        elif A.is_sphere():
            m = capsule_sphere_field(B.pos, B.ax[1], B.half.y, B.half.x + half, A.pos, A.half.x + half).flipped()
        elif B.is_sphere():
            m = capsule_sphere_field(A.pos, A.ax[1], A.half.y, A.half.x + half, B.pos, B.half.x + half)
        else:
            m = capsule_capsule_field(
                A.pos, A.ax[1], A.half.y, A.half.x + half, B.pos, B.ax[1], B.half.y, B.half.x + half
            )
        for s in range(m.slots()):
            m.depths[s] = m.depths[s] - margin
        for k in range(Self.F.LANES):
            if m.count[k] > 0 and not self._arrives(i, j, k, dt, m):
                m.count[k] = 0
        self._add_patch(p, i, j, m, old)

    def _arrives(self, i: Int, j: Int, k: Int, dt: Real, m: FieldManifold[Self.F]) -> Bool:
        """`contact_gen.try_pair`: a gap wider than the base margin stays a
        contact only if this step's motion can close it. Without this a ball
        that arrives in the next frame already hit the box in this one."""
        var deepest = m.depths[0].lane(k)
        for s in range(1, m.count[k]):
            deepest = max(deepest, m.depths[s].lane(k))
        if deepest >= -SPEC_BASE:
            return True
        var di = self._shape(i, k)
        var dj = self._shape(j, k)
        return shapes_reach(
            self._hulls, di, dj, length3(di.half), length3(dj.half), self._pose(i, k), self._pose(j, k),
            self._motion(i, k, dt), self._motion(j, k, dt), SPEC_BASE * TOUCH_SHARE,
        )

    def _shape(self, i: Int, k: Int) -> ShapeDesc:
        """The shape of body `i` in world `k`, as `ColliderSet` stores it."""
        ref b = self.bodies[i]
        var h = b.half.lane(k)
        if b.is_sphere():
            h = Vec3(h[0], h[0], h[0], 0)
        elif b.kind == ShapeKind.capsule:
            h = Vec3(h[0], h[1], h[0], 0)
        return ShapeDesc(b.kind, h, -1)

    def _pose(self, i: Int, k: Int) -> Pose3:
        ref b = self.bodies[i]
        return Pose3(b.pos.lane(k), axes_lane(b.ax, k))

    def _motion_f(self, i: Int, dt: Real) -> StepMotionF[Self.F]:
        """What body `i` does in the step, over `F`."""
        ref b = self.bodies[i]
        if b.fixed:
            return StepMotionF(b.pos, V3[Self.F].zero(), V3[Self.F].zero())
        var h = Self.F.const(dt)
        return StepMotionF(b.pos, b.vel * h, b.omega * h)

    def _motion(self, i: Int, k: Int, dt: Real) -> StepMotion:
        ref b = self.bodies[i]
        if b.fixed:
            return StepMotion(b.pos.lane(k), Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0))
        return StepMotion(b.pos.lane(k), b.vel.lane(k) * dt, b.omega.lane(k) * dt)

    def _add_patch(mut self, p: Int, a: Int, b: Int, m: FieldManifold[Self.F], old: List[DiffContact[Self.F]]):
        """`contact6.make_contact`: anchors, and the impulses of the points of
        the last frame, each lane matched by itself."""
        comptime V = V3[Self.F]
        comptime L = Self.F.LANES
        var before = self.patches[p].copy()
        var slots = m.slots()
        var patch = _Patch(len(self.contacts), slots, m.count.copy(), List[Vec3]())
        if slots == 0:
            self.patches[p] = patch^
            return
        var n = m.normal
        var tb = tangent_basis_f(n)
        for s in range(slots):
            var ct = self._blank(a, b)
            var at = m.points[s]
            # the point of a round side lies on its surface, or between two
            var core_a = _core(self.bodies[a], at)
            var core_b = _core(self.bodies[b], at) if b >= 0 else core_a
            var round_a = self.bodies[a].is_round()
            var round_b = b >= 0 and self.bodies[b].is_round()
            if (round_a or round_b) and b >= 0:
                var target = Self.F.zero()
                if round_a:
                    target = core_a[1].dot(n) + self.bodies[a].half.x
                if round_b:
                    var sb = core_b[1].dot(n) - self.bodies[b].half.x
                    target = (target + sb) * Self.F.const(0.5) if round_a else sb
                at = at + n * (target - at.dot(n))
            ct.n = n
            ct.t1 = tb[0]
            ct.t2 = tb[1]
            if round_a:
                ct.la = core_a[0]
                ct.ra = at - core_a[1]
            else:
                ct.la = self.bodies[a].to_local(at)
            if b < 0:
                ct.rb = at
            elif round_b:
                ct.lb = core_b[0]
                ct.rb = at - core_b[1]
            else:
                ct.lb = self.bodies[b].to_local(at)
            if self._bounces:
                ct.vn0 = (self._vel(b, at) - self._vel(a, at)).dot(n)
            ct.depth = m.depths[s]
            ct.on = Self.F.lanes([Real(1) if s < c else Real(0) for c in m.count])
            var absent = List[Int]()
            var some = False
            for c in m.count:
                absent.append(1 if s >= c else 0)
                some = some or s >= c
            if some:
                # Where a world has no such point, a contact at the centres that
                # is at rest: 0 times an overflowed number would not be 0.
                var z = V.zero()
                ct.n = V.pick([ct.n, V.const(Vec3(0, 1, 0, 0))], absent)
                ct.t1 = V.pick([ct.t1, V.const(Vec3(1, 0, 0, 0))], absent)
                ct.t2 = V.pick([ct.t2, V.const(Vec3(0, 0, 1, 0))], absent)
                ct.la = V.pick([ct.la, z], absent)
                ct.ra = V.pick([ct.ra, z], absent)
                ct.lb = V.pick([ct.lb, z], absent)
                ct.rb = V.pick([ct.rb, z], absent)
                ct.depth = Self.F.pick([ct.depth, Self.F.zero()], absent)
            for k in range(L):
                patch.key.append(ct.la.lane(k))
            self.contacts.append(ct)
        # which old point goes on as which new one
        var src = List[List[Int]](length=slots, fill=List[Int](length=L, fill=before.slots))
        var any_old = False
        for k in range(L):
            var c = m.count[k]
            if c == 0 or before.count[k] != c:
                continue
            any_old = True
            var used = Array[Bool, 4](fill=False)
            for s in range(c):
                var best = -1
                var bd = Real(2.5e-3)
                for o in range(c):
                    var dv = before.key[o * L + k] - patch.key[s * L + k]
                    if not used[o] and dot(dv, dv) <= bd:
                        bd = dot(dv, dv)
                        best = o
                if best >= 0:
                    used[best] = True
                    src[s][k] = best
            for s in range(c):
                if src[s][k] == before.slots and not used[s]:
                    used[s] = True
                    src[s][k] = s
        if any_old:
            var acc = List[Self.F]()
            var acc1 = List[Self.F]()
            var acc2 = List[Self.F]()
            for o in range(before.slots):
                ref c = old[before.first + o]
                acc.append(c.acc)
                acc1.append(c.acc_t1)
                acc2.append(c.acc_t2)
            acc.append(Self.F.zero())
            acc1.append(Self.F.zero())
            acc2.append(Self.F.zero())
            for s in range(slots):
                ref c = self.contacts[patch.first + s]
                c.acc = Self.F.pick(acc, src[s])
                c.acc_t1 = Self.F.pick(acc1, src[s])
                c.acc_t2 = Self.F.pick(acc2, src[s])
        self.patches[p] = patch^

    # -------------------------------------------------------------- solve

    @always_inline
    def _anchor(self, i: Int, local: V3[Self.F], offset: V3[Self.F]) -> V3[Self.F]:
        if i < 0:
            return offset
        ref b = self.bodies[i]
        if b.is_sphere():
            return b.pos + offset
        if b.is_round():
            return b.act(local) + offset
        return b.act(local)

    @always_inline
    def _vel(self, i: Int, p: V3[Self.F]) -> V3[Self.F]:
        if i < 0 or self.bodies[i].fixed:
            return V3[Self.F].zero()
        return self.bodies[i].velocity_at(p)

    @always_inline
    def _k(self, i: Int, p: V3[Self.F], d: V3[Self.F]) -> Self.F:
        if i < 0 or self.bodies[i].fixed:
            return Self.F.zero()
        ref b = self.bodies[i]
        return b.factor(p - b.pos, d)

    @always_inline
    def _push(mut self, ct: DiffContact[Self.F], j: V3[Self.F], pa: V3[Self.F], pb: V3[Self.F]):
        if not self.bodies[ct.a].fixed:
            self.bodies[ct.a].apply_impulse(V3[Self.F].zero() - j, pa)
        if ct.b >= 0 and not self.bodies[ct.b].fixed:
            self.bodies[ct.b].apply_impulse(j, pb)

    def _warm_start(mut self):
        for c in range(len(self.contacts)):
            var ct = self.contacts[c]
            var j = ct.n * ct.acc + ct.t1 * ct.acc_t1 + ct.t2 * ct.acc_t2
            var pa = self._anchor(ct.a, ct.la, ct.ra)
            var pb = self._anchor(ct.b, ct.lb, ct.rb)
            self._push(ct, j, pa, pb)

    @always_inline
    def _twist(mut self, jt: DiffJoint[Self.F], l: V3[Self.F]):
        """An angular impulse `l` on b and its opposite on a."""
        ref a = self.bodies[jt.a]
        if not a.fixed:
            a.omega = a.omega - a.spin_response(l)
        ref b = self.bodies[jt.b]
        if not b.fixed:
            b.omega = b.omega + b.spin_response(l)

    @always_inline
    def _pull(mut self, jt: DiffJoint[Self.F], j: V3[Self.F], pa: V3[Self.F], pb: V3[Self.F]):
        """An impulse `j` on b at `pb` and its opposite on a at `pa`."""
        if not self.bodies[jt.a].fixed:
            self.bodies[jt.a].apply_impulse(V3[Self.F].zero() - j, pa)
        if not self.bodies[jt.b].fixed:
            self.bodies[jt.b].apply_impulse(j, pb)

    def _warm_start_joints(mut self):
        for c in range(len(self.joints)):
            var jt = self.joints[c]
            self._pull(jt, jt.acc, self.bodies[jt.a].act(jt.la), self.bodies[jt.b].act(jt.lb))
            if jt.hinge:
                self._twist(jt, jt.acc_ang)

    def _solve_joint(mut self, c: Int, bias_rate: Self.F, mass_scale: Self.F, impulse_scale: Self.F):
        """`joints6.joint_sweep`, one joint: the gap of the anchors along the
        three world axes, then the two directions across a hinge's axis.
        `bias_rate` 0 is the relax sweep."""
        comptime V = V3[Self.F]
        var jt = self.joints[c]
        var zero = Self.F.zero()
        var one = Self.F.const(1)
        var pa = self.bodies[jt.a].act(jt.la)
        var pb = self.bodies[jt.b].act(jt.lb)
        var gap = pb - pa
        for k in range(3):
            var e = V(one if k == 0 else zero, one if k == 1 else zero, one if k == 2 else zero)
            var vr = (self._vel(jt.b, pb) - self._vel(jt.a, pa)).dot(e)
            var denom = self._k(jt.a, pa, e) + self._k(jt.b, pb, e)
            var dl = zero - mass_scale * (vr + bias_rate * gap.dot(e)) * denom.recip() - impulse_scale * jt.acc.dot(e)
            jt.acc = jt.acc + e * dl
            self._pull(jt, e * dl, pa, pb)
        if jt.hinge:
            var oa = self.bodies[jt.a].q.rotate(jt.axis_a)
            var err = oa.cross(self.bodies[jt.b].q.rotate(jt.axis_b))
            var tb = tangent_basis_f(oa)
            for ti in range(2):
                var t = tb[0] if ti == 0 else tb[1]
                var denom = zero
                var vr = zero
                if not self.bodies[jt.a].fixed:
                    denom = denom + t.dot(self.bodies[jt.a].spin_response(t))
                    vr = vr - self.bodies[jt.a].omega.dot(t)
                if not self.bodies[jt.b].fixed:
                    denom = denom + t.dot(self.bodies[jt.b].spin_response(t))
                    vr = vr + self.bodies[jt.b].omega.dot(t)
                var dl = zero - mass_scale * (vr + bias_rate * err.dot(t)) * denom.recip() - impulse_scale * jt.acc_ang.dot(t)
                jt.acc_ang = jt.acc_ang + t * dl
                self._twist(jt, t * dl)
        self.joints[c] = jt

    def _stiffen_loaded(mut self, h: Real, plain: _Softness[Self.F]):
        """Fills `_soft` as `ContactScene6._stiffen_loaded`: the load of a pair
        is its normal impulse of the last substep over what holds the lighter
        body up for one, and its frequency is `hertz` times the root of that,
        up to a quarter of the substep rate. A lane with a load of at most 1
        keeps `plain`."""
        self._soft = List[_Softness[Self.F]](length=len(self.contacts), fill=plain)
        var cap = Real(0.25) / h
        if not self.stiffen_loaded or self.hertz >= cap:
            return
        var one = Self.F.const(1)
        var tau = Real(6.283185307179586) * h
        var g2 = self.gravity.dot(self.gravity)
        var c = 0
        while c < len(self.contacts):
            # the points of a pair stand together
            var a = self.contacts[c].a
            var b = self.contacts[c].b
            var end = c
            var total = Self.F.zero()
            while end < len(self.contacts) and self.contacts[end].a == a and self.contacts[end].b == b:
                total = total + self.contacts[end].acc
                end += 1
            var loaded = List[Int](length=Self.F.LANES, fill=0)
            var capped = List[Int](length=Self.F.LANES, fill=0)
            var mass = one
            if not self.bodies[a].fixed:
                mass = self.bodies[a].mass
            if b >= 0 and not self.bodies[b].fixed:
                var mb = self.bodies[b].mass
                mass = mb if self.bodies[a].fixed else Self.F.pick(
                    [mass, mb], [1 if mb.lane(k) < mass.lane(k) else 0 for k in range(Self.F.LANES)]
                )
            for k in range(Self.F.LANES):
                var carried = h * sqrt(g2.lane(k)) * mass.lane(k)
                if carried > 0 and total.lane(k) > carried:
                    loaded[k] = 1
                    if self.hertz * sqrt(total.lane(k) / carried) >= cap:
                        capped[k] = 1
            if 1 in loaded:
                # (a lane without a load takes the root of 1, so that its derivative stays a number)
                var weight = Self.F.pick([one, g2], loaded).root() * mass * Self.F.const(h)
                var load = Self.F.pick([one, total], loaded) * Self.F.pick([one, weight], loaded).recip()
                var turn = Self.F.pick([load.root() * Self.F.const(self.hertz * tau), Self.F.const(cap * tau)], capped)
                var sum = turn + Self.F.const(2 * self.zeta)
                var cc = turn * sum
                var less = (one + cc).recip()
                var stiff = _Softness[Self.F](
                    turn * Self.F.const(1 / h) * sum.recip(), cc * less, less
                )
                var soft = _Softness[Self.F](
                    Self.F.pick([plain.bias_rate, stiff.bias_rate], loaded),
                    Self.F.pick([plain.mass_scale, stiff.mass_scale], loaded),
                    Self.F.pick([plain.impulse_scale, stiff.impulse_scale], loaded),
                )
                for k in range(c, end):
                    self._soft[k] = soft
            c = end

    def _solve_contact[stage: Int = 0](
        mut self,
        c: Int,
        h: Self.F,
        use_bias: Self.F,  # 1 or 0
    ):
        """`physics.contact6.solve_contact`, one point, branch-free. Of the two
        solves of `_substep_with_landings`, stage 1 leaves out what is apart
        and stage 2 stops, or throws back, what lands."""
        var ct = self.contacts[c]
        var row = self._soft[c]
        var one = Self.F.const(1)
        var on = ct.on
        comptime if stage == 1:
            on = on * (one - self._far[c])
        var zero = Self.F.zero()
        var n = ct.n
        var pwa = self._anchor(ct.a, ct.la, ct.ra)
        var pwb = self._anchor(ct.b, ct.lb, ct.rb)
        var d = ct.depth - (pwb - pwa).dot(n)
        var va = self._vel(ct.a, pwa)
        var ka = self._k(ct.a, pwa, n)
        var vb = self._vel(ct.b, pwb)
        var kb = self._k(ct.b, pwb, n)
        var denom = ka + kb
        var vn = (vb - va).dot(n)
        # d < 0: speculative (bias = -d/h, ms = 1, isc = 0); else soft if
        # use_bias (bias = max(-rate·d, -4), ms, isc) else rigid relax.
        var spec = (zero - d).positive()
        var soft = (one - spec) * use_bias
        var bias = spec * (zero - d) * h.recip() + soft * (
            relu(Self.F.const(4) - row.bias_rate * d) - Self.F.const(4)
        )
        var ms = one + soft * (row.mass_scale - one)
        var isc = soft * row.impulse_scale
        comptime if stage == 2:
            ms = Self.F.pick([ms, one], self._lands[c])
            isc = Self.F.pick([isc, zero], self._lands[c])
            bias = Self.F.pick([bias, zero - self._leave[c]], self._lands[c])
        var raw = zero - ms * (vn + bias) * denom.recip() - isc * ct.acc
        var new_acc = ct.acc + on * (relu_k(ct.acc + raw, self.clamp_k) - ct.acc)
        var dl = new_acc - ct.acc
        ct.acc = new_acc
        self._push(ct, n * dl, pwa, pwb)
        # Coulomb friction, tangent impulses clamped to mu·lambda_n
        var cap = self.mu * ct.acc
        for ti in range(2):
            var t = ct.t1 if ti == 0 else ct.t2
            var vat = self._vel(ct.a, pwa)
            var kat = self._k(ct.a, pwa, t)
            var vbt = self._vel(ct.b, pwb)
            var kbt = self._k(ct.b, pwb, t)
            var vt = (vbt - vat).dot(t)
            var acc_t = ct.acc_t1 if ti == 0 else ct.acc_t2
            var new_t = clamp_sym_k(acc_t - vt * (kat + kbt).recip(), cap, self.clamp_k)
            new_t = acc_t + on * (new_t - acc_t)
            var dtl = new_t - acc_t
            if ti == 0:
                ct.acc_t1 = new_t
            else:
                ct.acc_t2 = new_t
            self._push(ct, t * dtl, pwa, pwb)
        self.contacts[c] = ct

    def _restitution(self, ct: DiffContact[Self.F]) -> Self.F:
        """The larger of the two bodies'; that of a plane is 0."""
        var e = self.bodies[ct.a].restitution
        if ct.b >= 0:
            var eb = self.bodies[ct.b].restitution
            e = Self.F.pick([e, eb], [1 if eb.lane(k) > e.lane(k) or eb.lane(k) != eb.lane(k) else 0 for k in range(Self.F.LANES)])
        return e

    def _bounce(mut self):
        """`physics.contact6.restitution_pass`: a point that arrived faster than the threshold leaves with `e` times that
        speed. A lane whose point did not is left as it is, bit for bit."""
        comptime V = V3[Self.F]
        var fast = List[List[Int]]()  # per contact and lane: 1 = it bounces
        var es = List[Self.F]()
        for ct in self.contacts:
            var e = self._restitution(ct)
            es.append(e)
            var row = List[Int]()
            for k in range(Self.F.LANES):
                # (a restitution that is not a number must show, not be read as 0)
                row.append(1 if ct.on.lane(k) > 0 and not e.lane(k) <= 0 and ct.vn0.lane(k) < -self.restitution_threshold else 0)
            fast.append(row^)
        var acc = List[Self.F](length=len(self.contacts), fill=Self.F.zero())
        for _ in range(4):
            for c in range(len(self.contacts)):
                var some = False
                var every = True
                for f in fast[c]:
                    some = some or f == 1
                    every = every and f == 1
                if not some:
                    continue
                var ct = self.contacts[c]
                var pa = self._anchor(ct.a, ct.la, ct.ra)
                var pb = self._anchor(ct.b, ct.lb, ct.rb)
                var vn = (self._vel(ct.b, pb) - self._vel(ct.a, pa)).dot(ct.n)
                var want = Self.F.zero() - es[c] * ct.vn0
                var k = self._k(ct.a, pa, ct.n) + self._k(ct.b, pb, ct.n)
                var new = relu(acc[c] + (want - vn) * k.recip())
                var j = ct.n * (new - acc[c])
                acc[c] = new
                if every:
                    self._push(ct, j, pa, pb)
                    continue
                var va = self.bodies[ct.a].vel
                var wa = self.bodies[ct.a].omega
                var other = ct.b if ct.b >= 0 else ct.a
                var vb = self.bodies[other].vel
                var wb = self.bodies[other].omega
                self._push(ct, j, pa, pb)
                self.bodies[ct.a].vel = V.pick([va, self.bodies[ct.a].vel], fast[c])
                self.bodies[ct.a].omega = V.pick([wa, self.bodies[ct.a].omega], fast[c])
                if ct.b >= 0:
                    self.bodies[ct.b].vel = V.pick([vb, self.bodies[ct.b].vel], fast[c])
                    self.bodies[ct.b].omega = V.pick([wb, self.bodies[ct.b].omega], fast[c])

    def _push_on(mut self, h: Self.F, moment: List[V3[Self.F]], inv_moment: List[V3[Self.F]]):
        """Gravity, the gyroscopic step, and the impulses of the last substep."""
        for i in range(len(self.bodies)):
            if self.bodies[i].fixed:
                continue
            self.bodies[i].gyrate(moment[i], inv_moment[i], h)
            self.bodies[i].vel = self.bodies[i].vel + self.gravity * h
        self._warm_start()
        self._warm_start_joints()

    def _solve[stage: Int](mut self, h: Self.F, bias_rate: Self.F, mass_scale: Self.F, impulse_scale: Self.F):
        var one = Self.F.const(1)
        for _ in range(self.iters):
            for c in range(len(self.joints)):
                self._solve_joint(c, bias_rate, mass_scale, impulse_scale)
        for _ in range(self.iters):
            for c in range(len(self.contacts)):
                self._solve_contact[stage](c, h, one)

    def _move(mut self, i: Int, h: Self.F, inv_moment: V3[Self.F]):
        ref b = self.bodies[i]
        if b.fixed:
            return
        b.pos = b.pos + b.vel * h
        if b.is_sphere() and not b.jointed:
            b.q = b.q.integrate(b.omega, h)
        else:
            b.q = b.q.turned(b.omega, h)
            if not b.is_sphere():
                b.refresh(inv_moment)

    def _approach(self, ct: DiffContact[Self.F]) -> Tuple[Self.F, Self.F]:
        """How deep the contact is (< 0: apart), and its normal speed."""
        var pa = self._anchor(ct.a, ct.la, ct.ra)
        var pb = self._anchor(ct.b, ct.lb, ct.rb)
        return (ct.depth - (pb - pa).dot(ct.n), (self._vel(ct.b, pb) - self._vel(ct.a, pa)).dot(ct.n))

    def _set_apart(mut self, mut depth: List[Self.F], mut speed: List[Self.F]) -> List[List[Int]]:
        """Per contact and lane, 1 = it is apart; such a contact forgets its
        impulses and stage 1 leaves it out. Also how deep and how fast."""
        var zero = Self.F.zero()
        var far = List[List[Int]]()
        self._far = List[Self.F]()
        for c in range(len(self.contacts)):
            var ct = self.contacts[c]
            var at = self._approach(ct)
            var row = List[Int]()
            for k in range(Self.F.LANES):
                # What rests on something is off it by rounding: that is not a
                # landing. What arrives at the end of a substep may be in by as
                # much: that is one, in the next substep.
                var d = at[0].lane(k)
                var rests = d > -LANDING_SLOP and at[1].lane(k) > Real(-0.05)
                row.append(1 if ct.on.lane(k) > 0 and d < LANDING_SLOP and not rests else 0)
            if 1 in row:
                ct.acc = Self.F.pick([ct.acc, zero], row)
                ct.acc_t1 = Self.F.pick([ct.acc_t1, zero], row)
                ct.acc_t2 = Self.F.pick([ct.acc_t2, zero], row)
                self.contacts[c] = ct
            depth.append(at[0])
            speed.append(at[1])
            self._far.append(Self.F.lanes([Real(f) for f in row]))
            far.append(row^)
        return far^

    def _substep_with_landings(
        mut self, h: Self.F, hr: Real, bias_rate: Self.F, mass_scale: Self.F, impulse_scale: Self.F,
        moment: List[V3[Self.F]], inv_moment: List[V3[Self.F]],
    ):
        """A substep up to the new poses with `impact_time`. Solve without the
        contacts that are apart: that is the motion before a landing. What
        closes under it lands after the share `s` of the substep; solve again
        with it, and move `s` of the substep the old way and the rest the new."""
        comptime V = V3[Self.F]
        comptime L = Self.F.LANES
        var zero = Self.F.zero()
        var one = Self.F.const(1)
        var n = len(self.contacts)
        var depth = List[Self.F]()
        var vn0 = List[Self.F]()
        var far = self._set_apart(depth, vn0)
        self._push_on(h, moment, inv_moment)
        self._solve[1](h, bias_rate, mass_scale, impulse_scale)
        # what lands, when, and how fast it leaves
        var world = List[Int](length=L, fill=0)  # 1 = something lands in it
        var share = List[Self.F](length=len(self.bodies), fill=zero)
        var has = List[List[Int]](length=len(self.bodies), fill=List[Int](length=L, fill=0))
        self._lands = List[List[Int]]()
        self._leave = List[Self.F]()
        for c in range(n):
            var ct = self.contacts[c]
            var row = List[Int](length=L, fill=0)
            var some = False
            if 1 in far[c]:
                var vn = self._approach(ct)[1]
                for k in range(L):
                    if far[c][k] == 1 and vn.lane(k) * hr < depth[c].lane(k):
                        row[k] = 1
                        world[k] = 1
                        some = True
            if not some:
                self._lands.append(row^)
                self._leave.append(zero)
                continue
            var vn = self._approach(ct)[1]
            # (a lane without a landing divides by 1, so that its derivative stays a number)
            var s = Self.F.pick([one, depth[c]], row) * Self.F.pick([one, vn * h], row).recip()
            var gain = vn - vn0[c]  # by gravity and by what already touches
            var hit = vn0[c] + gain * s
            var e = self._restitution(ct)
            var up = [0 for _ in range(L)]
            for k in range(L):
                up[k] = 1 if row[k] == 1 and not e.lane(k) <= 0 and hit.lane(k) < -self.restitution_threshold else 0
            self._leave.append(Self.F.pick([zero, relu(gain * (one - s) - e * hit)], up))
            for i in [ct.a, ct.b]:
                if i < 0 or self.bodies[i].fixed:
                    continue
                var first = List[Int]()
                for k in range(L):
                    var sooner = row[k] == 1 and (has[i][k] == 0 or s.lane(k) < share[i].lane(k))
                    first.append(1 if sooner else 0)
                    if sooner:
                        has[i][k] = 1
                share[i] = Self.F.pick([share[i], s], first)
            self._lands.append(row^)
        if 1 not in world:
            for i in range(len(self.bodies)):
                self._move(i, h, inv_moment[i])
            return
        var before = self.bodies.copy()
        var contacts = self.contacts.copy()
        var joints = self.joints.copy()
        self._solve[2](h, bias_rate, mass_scale, impulse_scale)
        # the blow goes on at once through what touches
        for _ in range(len(self.bodies)):
            var more = False
            for c in range(n + len(self.joints)):
                var a = self.contacts[c].a if c < n else self.joints[c - n].a
                var b = self.contacts[c].b if c < n else self.joints[c - n].b
                if b < 0 or self.bodies[a].fixed or self.bodies[b].fixed:
                    continue
                for k in range(L):
                    if has[a][k] == has[b][k]:
                        continue
                    if c < n and (not self.contacts[c].on.lane(k) > 0 or far[c][k] > self._lands[c][k]):
                        continue
                    var to = b if has[a][k] == 1 else a
                    var only = List[Int](length=L, fill=0)
                    only[k] = 1
                    share[to] = Self.F.pick([share[to], share[a + b - to]], only)
                    has[to][k] = 1
                    more = True
            if not more:
                break
        for i in range(len(self.bodies)):
            if self.bodies[i].fixed:
                continue
            ref b = self.bodies[i]
            ref old = before[i]
            b.vel = V.pick([old.vel, b.vel], world)
            b.omega = V.pick([old.omega, b.omega], world)
            if 1 not in has[i]:
                self._move(i, h, inv_moment[i])
                continue
            var first = h * share[i]
            var rest = h * (one - share[i])
            var pos = b.pos + old.vel * first + b.vel * rest
            var q = b.q.turned(old.omega, first).turned(b.omega, rest)
            self._move(i, h, inv_moment[i])
            ref moved = self.bodies[i]
            moved.pos = V.pick([moved.pos, pos], has[i])
            moved.q = QF[Self.F].pick([moved.q, q], has[i])
            if not moved.is_sphere():
                moved.refresh(inv_moment[i])
        for c in range(n):
            # A blow is over: what carries on into the next substep starts from nothing.
            var ct = self.contacts[c]
            ref old = contacts[c]
            ct.acc = Self.F.pick([old.acc, Self.F.pick([ct.acc, zero], self._lands[c])], world)
            ct.acc_t1 = Self.F.pick([old.acc_t1, Self.F.pick([ct.acc_t1, zero], self._lands[c])], world)
            ct.acc_t2 = Self.F.pick([old.acc_t2, Self.F.pick([ct.acc_t2, zero], self._lands[c])], world)
            self.contacts[c] = ct
        for c in range(len(self.joints)):
            self.joints[c].acc = V.pick([joints[c].acc, self.joints[c].acc], world)
            self.joints[c].acc_ang = V.pick([joints[c].acc_ang, self.joints[c].acc_ang], world)

    def step(mut self, dt: Real):
        """One frame: collect, then `substeps` soft substeps (the serial,
        uncoloured `ContactScene6.step` order), then what bounces."""
        self._bounces = False
        for b in self.bodies:
            for k in range(Self.F.LANES):
                if not b.restitution.lane(k) <= 0:
                    self._bounces = True
        var hr = dt / Real(self.substeps)
        var omega = Real(6.283185307179586) * self.hertz
        var cc = hr * omega * (2 * self.zeta + hr * omega)
        var h = Self.F.const(hr)
        var bias_rate = Self.F.const(omega / (2 * self.zeta + hr * omega))
        var mass_scale = Self.F.const(cc / (1 + cc))
        var impulse_scale = Self.F.const(1 / (1 + cc))
        var one = Self.F.const(1)
        var zero = Self.F.zero()
        var moment = List[V3[Self.F]]()
        var inv_moment = List[V3[Self.F]]()
        for i in range(len(self.bodies)):
            ref b = self.bodies[i]
            var m = V3[Self.F].zero()
            var inv = m
            if not b.is_sphere():
                if not b.fixed:
                    m = b.moment()
                    inv = V3[Self.F](m.x.recip(), m.y.recip(), m.z.recip())
                b.refresh(inv)
            moment.append(m)
            inv_moment.append(inv)
        self._collect(dt)
        self._stiffen_loaded(hr, _Softness[Self.F](bias_rate, mass_scale, impulse_scale))
        if self.impact_time and self._bounces:
            # what is apart now bounces when it lands, not at the end of the step
            for c in range(len(self.contacts)):
                var ct = self.contacts[c]
                ct.vn0 = Self.F.pick([ct.vn0, zero], [1 if ct.depth.lane(k) < LANDING_SLOP else 0 for k in range(Self.F.LANES)])
                self.contacts[c] = ct
        for _ in range(self.substeps):
            if self.impact_time:
                self._substep_with_landings(h, hr, bias_rate, mass_scale, impulse_scale, moment, inv_moment)
            else:
                self._push_on(h, moment, inv_moment)
                self._solve[0](h, bias_rate, mass_scale, impulse_scale)
                for i in range(len(self.bodies)):
                    self._move(i, h, inv_moment[i])
            if self.impact_time:
                # (what is still apart must not be slowed down before it lands)
                var depth = List[Self.F]()
                var speed = List[Self.F]()
                _ = self._set_apart(depth, speed)
            for _ in range(2):
                for c in range(len(self.joints)):
                    self._solve_joint(c, zero, one, zero)
            for _ in range(2):
                for c in range(len(self.contacts)):
                    if self.impact_time:
                        self._solve_contact[1](c, h, zero)
                    else:
                        self._solve_contact(c, h, zero)
        if self._bounces:
            self._bounce()


struct _WorldsTask[W: Int](Task):
    var worlds: Pointer[List[DiffWorld[BatchReal[Self.W]]], MutUnsafeUntrackedOrigin]
    var dt: Real
    var frames: Int

    def __init__(out self, mut worlds: List[DiffWorld[BatchReal[Self.W]]], dt: Real, frames: Int):
        self.worlds = Pointer(to=worlds).unsafe_origin_cast[MutUnsafeUntrackedOrigin]()
        self.dt = dt
        self.frames = frames

    def run(self, k: Int):
        for _ in range(self.frames):
            self.worlds[][k].step(self.dt)


def step_worlds_parallel[W: Int](
    mut worlds: List[DiffWorld[BatchReal[W]]], dt: Real, frames: Int, workers: Int = 0,
    dispatch: Dispatch = Dispatch.parallel(),
):
    """Step independent batched worlds (each `W` lanes wide) as tasks run by
    `dispatch` -- the outer env dimension over cores, the inner one over SIMD
    lanes (ROADMAP 17.18, 17.75). Worlds share nothing, so the result is
    dispatcher- and worker-count-invariant."""
    var task = _WorldsTask[W](worlds, dt, frames)
    dispatch_for(dispatch, task, len(worlds), workers)
