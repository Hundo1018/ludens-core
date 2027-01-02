"""One rigid-body world written over the dimension `D` (ROADMAP 17.107).

`World[D]` is a step like that of Box2D v3 (soft constraints in substeps,
sort-and-sweep, speculative contacts, warm start, union-find sleeping, NaN
guard) written once. What depends on the dimension is in the leaf functions
at the top of this file, each a `comptime if D == 2 ... else ...`:

  * the angular quantities: a bivector with D (D - 1) / 2 components (one
    number in 2D, three in 3D), `wedge` (r ^ j), `ang_cross` (w x r), the
    inverse inertia (a number / a 3 x 3 matrix);
  * the rotation: `Rot2` / `Quat` (the rotors of the two dimensions);
  * the shapes and their contact manifolds: `Poly2` + `collide2d.collide`
    in 2D, `Shape3` + `collide3d.collide3` in 3D.

Those that the joints need too are in `dim_math`; the joints are in
`dim_joint`.

Everything else (`World[D]` below) has no `2` or `3` in it except the tile
grid, which exists only in 2D so far.

A static body, a kinematic one whose velocity is 0 and a sleeping one are at
rest: they lie in a tree, and a step does not compute them (17.103). A
sleeping body wakes, with its whole island, when a moving body reaches it;
when something that it touches is removed, put elsewhere, added or set going;
when its own pose or velocity is written; by `wake`, a push or `set_filter`;
and when gravity or a tile it touches changes. Asleep, its contacts and joints
report the forces of the last step that it was awake in.

The sweep at the end of the tick (`_sweep`, off with `continuous = False`)
stops bodies that the substeps carried into or through static geometry.

`D = 2` took the place of a separate 2D world (17.106) that gave the same
`hash()`; `scripts/dim_probe.py` and `tests/test_dim_body_calls.mojo` keep
its recorded hashes. The 3D instance is not a replacement for `solver6` yet. A 3D body turns freely between impulses by
`spin3.spin_on`, which keeps its angular momentum and energy.
Its manifold points have no feature ids; warm starting matches them by
position (`match_points`).
"""

from std.math import sqrt, isfinite
from std.memory import ArcPointer
from diag.bytes import FNV_OFFSET, fnv1a
from geometry.vec import WorldType, Real, Vec2, Vec3, PadW, dot, cross, tangent_basis
from geometry.quat import Quat
from geometry.aabb import AABB
from geometry.mat3 import Mat3x3
from diag.counters import Counters, NAN_QUARANTINED
from collision.manifold import ContactManifold, LastCorners
from collision.collider_set import ShapeKind
from collision.contact_events import ContactEvent, Touch, TouchLog, take_out, touches_of, net_push
from spatial.dyn_tree import DynTree
from collision.material import combine, Combine
from collision.trimesh import HeightField, TriMesh
from .shape2d import (
    Poly2,
    core_arm,
    core_reach,
    Rot2,
    Xf2,
    mass_of,
    dot2,
    cross2,
    cross_sv,
    right_perp,
    len2,
    PI,
)
from .gain import join, root, shrink_gain
from .dim_math import (
    rebound_passes,
    BivW,
    TanW,
    VT,
    BT,
    TT,
    RotT,
    InvIT,
    vdot,
    vlen,
    vsplat,
    vfinite,
    wedge,
    ang_cross,
    inv_i_zero,
    inv_i_apply,
    inv_i_quad,
    ang_accel,
    world_inv_i,
    as_vec3,
    inv_i_free,
    kinetic,
    bdot,
    biv_recip,
    ang_speed,
    ang_finite,
    rot_identity,
    rot_rotate,
    rot_between,
    rot_delta,
    rot_integrate,
    rot_finite,
    rot_same,
    rot_log,
    tangent,
    turn_rate,
    Soft,
    SolverAim,
    PAIR_EVEN,
    PAIR_ROUNDS,
    PAIR_IMPACT,
)
from .dim_joint import (
    Joint,
    JointBody,
    JointDef,
    AxisDrive,
    has_travel,
    has_angle,
    LINK_LENGTH,
    LINK_PULLEY,
    TURN_AXIS,
    TURN_CROSS,
    TURN_CONE,
    SHORTEST,
)
from .distance2d import cast, distance
from .collide_ground import GroundTouch, touch_ground
from .collide_hull import hull_over
from .ground3 import Ground3
from .hull3 import Hull3
from .shape3d import Shape3
from .collide3d import cast3, collide3
from .collide2d import Manifold2, collide, SPECULATIVE, LINEAR_SLOP
from .flyby import GRAZE, PUSHES, Way, circle_passes, circle_passes_tile, stays_off
from .spin3 import rate_at, spin_on
from .motion import Motion
from .tile2d import TileGrid2, Tile, collide_tile, covered, solid_for_cast, ONE_WAY_TOLERANCE


comptime _TILE_BIT = 1 << 31

# A step ends this close to where `move_to` sends a body, per metre of its
# coordinates (0.4e-6 is 3 to 7 units in the last place) and in radians.
comptime WAY_ROUNDING: Real = 4e-7
comptime TURN_ROUNDING: Real = 1e-6

# ----------------------------------------------------------------------
# what depends on the dimension: types

comptime ShapeT[d: Int] = Poly2 if d == 2 else Shape3
comptime ManT[d: Int] = Manifold2 if d == 2 else ContactManifold[3]


# ----------------------------------------------------------------------
# what depends on the dimension: leaf functions


@always_inline
def shape_place[D: Int](s: ShapeT[D], origin: VT[D], q: RotT[D]) -> ShapeT[D]:
    comptime if D == 2:
        return rebind[ShapeT[D]](rebind[Poly2](s).transformed(Xf2(rebind[Vec2](origin), rebind[Rot2](q))))
    else:
        return rebind[ShapeT[D]](rebind[Shape3](s).placed(rebind[Vec3](origin), rebind[Quat](q)))


@always_inline
def shape_bounds[D: Int](s: ShapeT[D]) -> Tuple[VT[D], VT[D]]:
    comptime if D == 2:
        var b = rebind[Poly2](s).bounds()
        return (rebind[VT[D]](b[0]), rebind[VT[D]](b[1]))
    else:
        var b = rebind[Shape3](s).bounds()
        return (rebind[VT[D]](b[0]), rebind[VT[D]](b[1]))


def shape_mass[D: Int](s: ShapeT[D], density: Real) -> Tuple[Real, VT[D], BT[D]]:
    """Mass, centre of mass (body frame), inertia about it (body-frame
    diagonal). `density` is kg / m^D."""
    comptime if D == 2:
        var md = mass_of(rebind[Poly2](s), density)
        return (md.mass, rebind[VT[D]](md.center), rebind[BT[D]](md.inertia))
    else:
        var p = rebind[Shape3](s)
        if p.is_ground():  # never falls
            return (Real(1), rebind[VT[D]](Vec3(0, 0, 0, 0)), rebind[BT[D]](Vec3(1, 1, 1, 0)))
        if p.kind == ShapeKind.hull:
            ref h = p.poly()
            return (density * h.volume, rebind[VT[D]](Vec3(0, 0, 0, 0)), rebind[BT[D]](h.inertia * density))
        if p.kind == ShapeKind.capsule:
            var hl = p.h[1]
            var rr = p.r * p.r
            var tube = density * PI * rr * Real(2) * hl
            var ends = density * (Real(4) / Real(3)) * PI * rr * p.r
            var along = Real(0.5) * tube * rr + Real(0.4) * ends * rr
            var over = tube * (Real(0.25) * rr + hl * hl / Real(3)) + ends * (Real(0.4) * rr + hl * hl + Real(0.75) * hl * p.r)
            return (tube + ends, rebind[VT[D]](Vec3(0, 0, 0, 0)), rebind[BT[D]](Vec3(over, along, over, 0)))
        if p.kind == ShapeKind.sphere:
            var m = density * (Real(4) / Real(3)) * PI * p.r * p.r * p.r
            var i = Real(0.4) * m * p.r * p.r
            return (m, rebind[VT[D]](Vec3(0, 0, 0, 0)), rebind[BT[D]](Vec3(i, i, i, 0)))
        var m = density * Real(8) * p.h[0] * p.h[1] * p.h[2]
        var k = m / Real(3)
        var xx = p.h[0] * p.h[0]
        var yy = p.h[1] * p.h[1]
        var zz = p.h[2] * p.h[2]
        return (m, rebind[VT[D]](Vec3(0, 0, 0, 0)), rebind[BT[D]](Vec3(k * (yy + zz), k * (xx + zz), k * (xx + yy), 0)))


@always_inline
def shape_collide[D: Int](a: ShapeT[D], b: ShapeT[D], spec: Real) -> ManT[D]:
    comptime if D == 2:
        return rebind[ManT[D]](collide(rebind[Poly2](a), rebind[Poly2](b), spec))
    else:
        return rebind[ManT[D]](collide3(rebind[Shape3](a), rebind[Shape3](b), spec))


# How the end-of-tick sweep (`World._sweep`) shrinks a shape: a body is
# stopped when its core, the shape less this part of its inner radius, touches
# (Jolt's `mLinearCastMaxPenetration`). So a body that slides along a floor or
# over tile seams, touching it all the time, is not held.
comptime MATCH_DISTANCE: Real = 0.02  # metres (`match_points`)
comptime MANIFOLD_MAX = 8  # no manifold has more points than this
comptime OUT_OF_REACH: Real = 1e6  # separation of a contact point that `World._find_again` did not find
comptime SAME_SIDE: Real = 0.7  # least cosine between the normals of a contact in two substeps, on one side of a body
comptime REBOUND_SLACK: Float64 = 1e-5  # rounding of a clean bounce, relative (`Rebounds.scale`)
comptime SWEEP_INSET: Real = 0.25
comptime FAR_HEAVIER: Real = 10  # times the mass: `_sweep_moving` takes such a body for a wall
# Bodies that moved less than this part of their inner radius are not swept
# (Box2D v3's safety factor).
comptime SWEEP_MIN_MOVE: Real = 0.5
# A body that turned less than this in a tick (radians) keeps its turn
# (`World._limit_turn`).
comptime SWEEP_MIN_TURN: Real = 0.06
# Two bodies this close are one island, pushing or not. An awake body wakes a
# sleeping one within LINEAR_SLOP; twice that, so that a pair on the limit does
# not go in and out of one island.
comptime ISLAND_GAP: Real = 2 * LINEAR_SLOP


@fieldwise_init
struct _SweepHit(Copyable, ImplicitlyCopyable, Movable):
    var hit: Bool
    var t: Real  # fraction of the displacement
    var normal: Vec2  # 2D: of the surface, toward the moving shape

    @staticmethod
    def miss() -> Self:
        return Self(False, 1, Vec2(0, 0))


@fieldwise_init
struct _Past3(Way):
    """Past a sphere, a box, a capsule or a hull that turns about its centre."""

    var shape: Shape3
    var arm: Vec3  # from its centre to the ball's at the start
    var go: Vec3  # relative velocity
    var axis: Vec3
    var spin: Real

    def gap(self, t: Real) -> Real:
        var p = self.arm + self.go * t
        if self.shape.kind == ShapeKind.sphere:
            return sqrt(dot(p, p)) - self.shape.r
        if self.spin != 0:
            p = Quat.from_axis_angle(self.axis, -self.spin * t).rotate(p)
        if self.shape.kind == ShapeKind.hull:
            return hull_over(self.shape, p)
        var off = Vec3(0, 0, 0, 0)
        off[0] = max(abs(dot(p, self.shape.a0)) - self.shape.h[0], Real(0))
        off[1] = max(abs(dot(p, self.shape.a1)) - self.shape.h[1], Real(0))
        off[2] = max(abs(dot(p, self.shape.a2)) - self.shape.h[2], Real(0))
        return sqrt(dot(off, off)) - self.shape.round()


def ball_passes[D: Int](ball: ShapeT[D], at: VT[D], v: VT[D], m: ManT[D], shape: ShapeT[D], c: VT[D], vel: VT[D], spin: BT[D], dt: Real) -> Bool:
    """Is `ball` one that the contact `m` would push in this tick, though it
    goes by the other shape (`flyby.circle_passes`)?"""
    comptime if D == 2:
        return circle_passes(
            rebind[Poly2](ball), rebind[Vec2](at), rebind[Vec2](v), rebind[Manifold2](m), rebind[Poly2](shape), rebind[Vec2](c), rebind[Vec2](vel), rebind[Real](spin), dt
        )
    else:
        var b = rebind[Shape3](ball)
        if rebind[Shape3](shape).is_ground():
            return False
        if b.kind != ShapeKind.sphere or man_count[D](m) != 1 or man_sep[D](m, 0) <= 0:
            return False
        var p = rebind[Vec3](man_point[D](m, 0))
        var n = rebind[Vec3](man_normal[D](m))
        var turn = rebind[Vec3](spin)
        var closing = dot(n, rebind[Vec3](vel) + cross(turn, p - rebind[Vec3](c)) - rebind[Vec3](v))
        if (closing if dot(n, rebind[Vec3](at) - p) > 0 else -closing) * dt * PUSHES <= man_sep[D](m, 0):
            return False
        var s = rebind[Shape3](shape)
        var rate = sqrt(dot(turn, turn)) if s.kind != ShapeKind.sphere else Real(0)
        var arm = rebind[Vec3](at - c)
        var go = rebind[Vec3](v - vel)
        var fast = sqrt(dot(go, go))
        if rate > 0:
            fast += rate * (sqrt(dot(arm, arm)) + fast * dt * PUSHES)
        return stays_off(_Past3(s, arm, go, turn, rate), fast, rate > 0, b.r + GRAZE, dt * PUSHES)


def ball_center_outside[D: Int](ball: ShapeT[D], b: ShapeT[D]) -> Bool:
    comptime if D == 2:
        var p = rebind[Poly2](ball)
        return distance(p, rebind[Poly2](b)).distance + p.radius > 0
    else:
        var p = rebind[Shape3](ball).c
        var s = rebind[Shape3](b)
        var o = p - s.c
        if s.is_ground():
            return True  # `cast_ground` stops only what comes nearer to a triangle
        if s.kind == ShapeKind.sphere:
            return dot(o, o) > s.r * s.r
        if s.kind == ShapeKind.hull:
            return hull_over(s, o) > 0
        if s.kind == ShapeKind.capsule:
            var off = o - s.a1 * min(max(dot(o, s.a1), -s.h[1]), s.h[1])
            return dot(off, off) > s.r * s.r
        return abs(dot(o, s.a0)) > s.h[0] or abs(dot(o, s.a1)) > s.h[1] or abs(dot(o, s.a2)) > s.h[2]


@always_inline
def shape_inner_radius[D: Int](s: ShapeT[D], center: VT[D]) -> Real:
    """Distance from `center` (inside the shape) to the nearest point of the
    surface."""
    comptime if D == 2:
        var p = rebind[Poly2](s)
        if p.count < 3:
            return p.radius
        var c = rebind[Vec2](center)
        var r = Real.max
        for i in range(p.count):
            r = min(r, dot2(p.norm(i), p.vert(i) - c))
        return r + p.radius
    else:
        var b = rebind[Shape3](s)
        if b.kind == ShapeKind.hull:
            return b.poly().inner
        return b.r if b.kind != ShapeKind.box else min(b.h[0], min(b.h[1], b.h[2]))


def shape_turn_change[D: Int](s: ShapeT[D], center: VT[D]) -> Real:
    """At most how much nearer to something beside it the shape gets by turning
    about `center`: how far the farthest point of its core is, less how far the
    nearest side is."""
    comptime if D == 2:
        var p = rebind[Poly2](s)
        var c = rebind[Vec2](center)
        var far: Real = 0
        for i in range(p.count):
            far = max(far, len2(p.vert(i) - c))
        return far - (shape_inner_radius[D](s, center) - p.radius)
    else:
        var b = rebind[Shape3](s)
        if b.kind == ShapeKind.sphere:
            return 0
        if b.kind == ShapeKind.capsule:
            return b.h[1]
        if b.kind == ShapeKind.hull:
            return b.poly().outer - b.poly().inner
        return vlen[3](b.h) - shape_inner_radius[D](s, center)


@always_inline
def shape_is_round[D: Int](s: ShapeT[D]) -> Bool:
    """Whether the shape is what lies within a radius of a point, a line or a
    polygon."""
    comptime if D == 2:
        return rebind[Poly2](s).radius > 0
    else:
        var b = rebind[Shape3](s)
        return b.kind == ShapeKind.sphere or b.kind == ShapeKind.capsule


@always_inline
def shape_core_arm[D: Int](s: ShapeT[D], arm: VT[D], out_n: VT[D]) -> VT[D]:
    """The part of `arm`, a place on or near the surface seen from the centre
    of mass, that goes round when the body turns: up to the point, line or
    polygon inside a round shape. The rest, the radius along the contact's
    normal, stays where it is: a ball that rolls touches the floor below its
    centre however far it has turned. `out_n` points out of the shape."""
    comptime if D == 2:
        return rebind[VT[D]](core_arm(rebind[Poly2](s), rebind[Vec2](arm), rebind[Vec2](out_n)))
    else:
        var b = rebind[Shape3](s)
        if b.kind == ShapeKind.sphere:
            return VT[D](0)
        if b.kind == ShapeKind.capsule:
            return rebind[VT[D]](b.a1 * min(max(dot(rebind[Vec3](arm), b.a1), -b.h[1]), b.h[1]))
        return arm


@always_inline
def shape_core_reach[D: Int](s: ShapeT[D], outer: Real) -> Real:
    """How far from the centre of mass the farthest point is that goes round
    when the body turns (`shape_core_arm`), of a shape within `outer` of it."""
    comptime if D == 2:
        return core_reach(rebind[Poly2](s), outer)
    else:
        var b = rebind[Shape3](s)
        if b.kind == ShapeKind.sphere:
            return 0
        return b.h[1] if b.kind == ShapeKind.capsule else outer


def shape_inset[D: Int](s: ShapeT[D], by: Real) -> ShapeT[D]:
    """The shape with every face moved inward by `by` (less than its inner
    radius)."""
    comptime if D == 2:
        var p = rebind[Poly2](s)
        if by <= p.radius or p.count < 3:
            p.radius = max(p.radius - by, Real(0))
            return rebind[ShapeT[D]](p)
        var q = p
        var off = by - p.radius
        for i in range(p.count):
            var n0 = p.norm(i - 1 if i > 0 else p.count - 1)
            var n1 = p.norm(i)
            var v = p.vert(i) - (n0 + n1) * (off / (Real(1) + dot2(n0, n1)))
            q.vx[2 * i] = v[0]
            q.vx[2 * i + 1] = v[1]
        q.radius = 0
        return rebind[ShapeT[D]](q)
    else:
        var b = rebind[Shape3](s)
        if b.kind == ShapeKind.hull:
            return rebind[ShapeT[D]](Shape3._with(b, b.h, by))  # `Hull3.core`, whatever `by` is
        if b.kind != ShapeKind.box:
            return rebind[ShapeT[D]](Shape3._with(b, b.h, b.r - by))
        return rebind[ShapeT[D]](Shape3._with(b, b.h - Vec3(by, by, by, 0), 0))


@always_inline
def shape_ball[D: Int](center: VT[D], r: Real) -> ShapeT[D]:
    comptime if D == 2:
        return rebind[ShapeT[D]](Poly2.circle(rebind[Vec2](center), r))
    else:
        var b = Shape3.sphere(r)
        b.c = rebind[Vec3](center)
        return rebind[ShapeT[D]](b)


def way_along[D: Int](d: VT[D], touched: List[VT[D]]) -> VT[D]:
    """What is left of the way `d` of a body that touches surfaces with these
    normals, and may not go into any of them: the longest of `d`, its part
    along one of them and (D = 3) its part along the line in which two of them
    meet that they all allow, or none."""
    var most = Real(-5e-6) * sqrt(vdot[D](d, d))
    var best = VT[D](0)
    for a in range(-1, len(touched)):
        for b in range(-1, a if a > 0 and D == 3 else 0):
            var go = d
            if b >= 0:
                comptime if D == 3:
                    var line = cross(rebind[Vec3](touched[a]), rebind[Vec3](touched[b]))
                    var l2 = dot(line, line)
                    go = rebind[VT[D]](line * (dot(rebind[Vec3](d), line) / l2)) if l2 > 1e-6 else VT[D](0)
            elif a >= 0:
                go = d - touched[a] * vdot[D](d, touched[a])
            if vdot[D](go, go) <= vdot[D](best, best):
                continue
            var free = True
            for k in range(len(touched)):
                free = free and vdot[D](go, touched[k]) >= most
            if free:
                best = go
    return best


def shape_cast[D: Int](a: ShapeT[D], d: VT[D], b: ShapeT[D]) -> _SweepHit:
    """First fraction of `d` at which `a` touches `b`; no rotation."""
    comptime if D == 2:
        var c = cast(rebind[Poly2](a), rebind[Vec2](d), rebind[Poly2](b))
        return _SweepHit(c.hit, c.fraction, c.normal)
    else:
        var sa = rebind[Shape3](a)
        var sb = rebind[Shape3](b)
        var dd = rebind[Vec3](d)
        var t = cast3(sa, dd, sb)
        return _SweepHit(Bool(t), t.value() if t else Real(1), Vec2(0, 0))


@always_inline
def man_count[D: Int](m: ManT[D]) -> Int:
    comptime if D == 2:
        return rebind[Manifold2](m).count
    else:
        return rebind[ContactManifold[3]](m).count


@always_inline
def man_normal[D: Int](m: ManT[D]) -> VT[D]:
    comptime if D == 2:
        return rebind[VT[D]](rebind[Manifold2](m).normal)
    else:
        return rebind[VT[D]](rebind[ContactManifold[3]](m).normal)


@always_inline
def man_point[D: Int](m: ManT[D], k: Int) -> VT[D]:
    comptime if D == 2:
        return rebind[VT[D]](rebind[Manifold2](m).point(k).point)
    else:
        return rebind[VT[D]](rebind[ContactManifold[3]](m).points[k])


@always_inline
def man_sep[D: Int](m: ManT[D], k: Int) -> Real:
    comptime if D == 2:
        return rebind[Manifold2](m).point(k).separation
    else:
        return -rebind[ContactManifold[3]](m).depths[k]


@always_inline
def man_id[D: Int](m: ManT[D], k: Int) -> UInt32:
    comptime if D == 2:
        return rebind[Manifold2](m).point(k).id
    else:
        return UInt32(k)


@always_inline
def _mix(h: UInt64, x: Real) -> UInt64:
    return fnv1a(Float32(x).as_bytes[endian=.little](), h)


# ----------------------------------------------------------------------
# the world, written once


@fieldwise_init
struct BodyId(Copyable, Equatable, ImplicitlyCopyable, Movable, Writable):
    var slot: Int
    var gen: UInt32

    def __eq__(self, other: Self) -> Bool:
        return self.slot == other.slot and self.gen == other.gen

    def __ne__(self, other: Self) -> Bool:
        return not (self == other)

    def write_to[W: Writer](self, mut w: W):
        w.write("(slot ", self.slot, ", gen ", self.gen, ")")


comptime STICK_SPEED: Real = 0.01
"""A contact point that slides slower than this (m/s) has the static
friction of its pair, a faster one the kinetic (`ContactScene6`'s rule)."""


struct Material(Copyable, Equatable, ImplicitlyCopyable, Movable):
    """The surface of a body, the same numbers in every dimension: set with
    `World.set_material`, kept when an entity changes dimension.

    A pair's coefficients follow `collision.material.combine`: where the two
    bodies' modes differ the higher one is used. `rolling` and `spinning`
    are lengths in metres: a contact pressed with N resists turning about
    its tangents with at most `rolling` x N and about its normal with at
    most `spinning` x N (the larger value of the two bodies). In 2D there is
    no turn about the normal, so `spinning` does nothing there."""

    var friction: Real
    var static_friction: Real  # < 0: the same as `friction`
    var friction_combine: Combine
    var restitution: Real
    var restitution_combine: Combine
    var rolling: Real
    var spinning: Real

    def __init__(
        out self,
        *,
        friction: Real = 0.6,
        static_friction: Real = -1,
        friction_combine: Combine = Combine.geometric,
        restitution: Real = 0,
        restitution_combine: Combine = Combine.maximum,
        rolling: Real = 0,
        spinning: Real = 0,
    ):
        self.friction = friction
        self.static_friction = static_friction
        self.friction_combine = friction_combine
        self.restitution = restitution
        self.restitution_combine = restitution_combine
        self.rolling = rolling
        self.spinning = spinning

    def plain(self) -> Bool:
        """Nothing beyond the friction and restitution numbers is set."""
        return self == Material(friction=self.friction, restitution=self.restitution)

    def valid(self) -> Bool:
        var ok = isfinite(self.friction) and self.friction >= 0
        ok = ok and isfinite(self.static_friction)
        ok = ok and self.restitution >= 0 and self.restitution <= 1
        ok = ok and isfinite(self.rolling) and self.rolling >= 0
        ok = ok and isfinite(self.spinning) and self.spinning >= 0
        return ok


struct Rebounds(Movable):
    """The groups of bodies that touched in a tick, and what their rebounds
    may give back (`World._restitution`)."""

    var parent: List[Int]
    var e2: List[Float64]  # the largest restitution squared
    var driven: List[Bool]  # a body that nothing slows does work on it
    # energy of the group at rebound s: solved + s * lin + s^2 * quad
    var lost: List[Float64]
    var lin: List[Float64]
    var quad: List[Float64]

    def __init__(out self, n: Int):
        self.parent = List[Int](length=n, fill=0)
        self.e2 = List[Float64](length=n, fill=0)
        self.driven = List[Bool](length=n, fill=False)
        self.lost = List[Float64](length=n, fill=0)
        self.lin = List[Float64](length=n, fill=0)
        self.quad = List[Float64](length=n, fill=0)

    def bounce(mut self, i: Int, restitution: Real):
        self.e2[i] = max(self.e2[i], Float64(restitution) * Float64(restitution))

    def join(mut self, a: Int, b: Int):
        join(self.parent, a, b)

    def scale(self, r: Int) -> Optional[Real]:
        """By how much the rebound of group r is made smaller, if it is."""
        var allowed = self.e2[r] * max(self.lost[r], Float64(0))
        if self.driven[r] or not (self.quad[r] > 0) or self.lin[r] + self.quad[r] <= allowed * (1 + REBOUND_SLACK):
            return None
        var s = Real((sqrt(self.lin[r] * self.lin[r] + 4 * self.quad[r] * allowed) - self.lin[r]) / (2 * self.quad[r]))
        return min(max(s, Real(0)), Real(1))


struct PairMaterial(Copyable, ImplicitlyCopyable, Movable):
    """What a contact between two surfaces uses."""

    var friction: Real
    var static_friction: Real
    var restitution: Real
    var rolling: Real
    var spinning: Real

    def __init__(out self, a: Material, b: Material):
        self.friction = combine(a.friction, b.friction, a.friction_combine, b.friction_combine)
        self.static_friction = self.friction
        if a.static_friction >= 0 or b.static_friction >= 0:
            self.static_friction = combine(
                a.static_friction if a.static_friction >= 0 else a.friction,
                b.static_friction if b.static_friction >= 0 else b.friction,
                a.friction_combine,
                b.friction_combine,
            )
        self.restitution = combine(a.restitution, b.restitution, a.restitution_combine, b.restitution_combine)
        self.rolling = max(a.rolling, b.rolling)
        self.spinning = max(a.spinning, b.spinning)


trait Anchored(Copyable):
    """A contact point that `match_points` can find again in the next tick."""

    def anchor(self) -> Vec3:
        """Where it is on body A, in A's body frame."""
        ...


def match_points[T: Anchored, cap: Int = MANIFOLD_MAX](
    now: List[T], first: Int, count: Int, was: List[T], was_first: Int, was_count: Int
) -> SIMD[DType.int32, cap]:
    """For each of the points `now[first:first + count]` of a manifold, the
    index in `was` of last tick's point whose impulses it starts from, -1 for
    none: the nearest on body A within `MATCH_DISTANCE`, and for a point
    without one the nearest that no other point took. The second rule is for
    a manifold that keeps 4 of 8 corners (a box turned 45 degrees on another)
    and keeps the other 4 the next tick: without it the pair lost its whole
    load at every change and slid."""
    var out = SIMD[DType.int32, cap](-1)
    var taken = SIMD[DType.bool, cap](fill=False)
    for limit in [MATCH_DISTANCE * MATCH_DISTANCE, Real(1e30)]:
        for k in range(count):
            if out[k] >= 0:
                continue
            var near = limit
            for q in range(was_first, was_first + was_count):
                if taken[q - was_first]:
                    continue
                var d = was[q].anchor() - now[first + k].anchor()
                var d2 = dot(d, d)
                if d2 < near:
                    near = d2
                    out[k] = Int32(q)
            if out[k] >= 0:
                taken[Int(out[k]) - was_first] = True
    return out


struct SolverPoint[D: Int](Anchored, Copyable, ImplicitlyCopyable, Movable):
    var ra: VT[Self.D]  # anchor relative to A's centre (world orientation at prepare)
    var rb: VT[Self.D]
    var adjusted_sep: Real
    var normal_impulse: Real
    var tangent_impulse: TT[Self.D]
    var max_normal_impulse: Real
    var normal_mass: Real
    var tangent_mass: TT[Self.D]
    var rel_vel: Real
    var id: UInt32  # feature id, D = 2
    var stick: Bool  # it has the pair's static friction this tick
    var total: Real  # normal impulse of the tick so far, all substeps (events only)
    var total_t: TT[Self.D]
    var on_a: VT[Self.D]  # the anchor in A's body frame, D = 3 (`match_points`)
    var aim: SolverAim  # of this substep

    def __init__(out self, ra: VT[Self.D], rb: VT[Self.D], adjusted_sep: Real, id: UInt32):
        self.stick = False
        self.total = 0
        self.total_t = TT[Self.D](0)
        self.on_a = VT[Self.D](0)
        self.aim = SolverAim(0, 1, 0)
        self.ra = ra
        self.rb = rb
        self.adjusted_sep = adjusted_sep
        self.normal_impulse = 0
        self.tangent_impulse = TT[Self.D](0)
        self.max_normal_impulse = 0
        self.normal_mass = 0
        self.tangent_mass = TT[Self.D](0)
        self.rel_vel = 0
        self.id = id

    @always_inline
    def anchor(self) -> Vec3:
        return as_vec3[Self.D](self.on_a)


comptime BRACE: Real = 0.17
"""A body braces another when the cosine between their pushes on it is below minus this (10 degrees from square on)."""


struct Contact[D: Int](Copyable, ImplicitlyCopyable, Movable):
    """A touching (or speculative) pair. `a` / `b` are body slots, -1 for
    the tile grid. The normal points from A to B."""

    var a: Int
    var b: Int
    var cell: Int
    var key: Int
    var normal: VT[Self.D]
    var first: Int
    var count: Int
    var friction: Real
    var restitution: Real
    var static_pair: Bool
    var round: Bool  # A or B is round: its anchors do not all go round with it (`shape_core_arm`)
    # the rest is set only in a world with `_rich` surfaces
    var static_friction: Real
    var rolling: Real
    var spinning: Real
    var belt: VT[Self.D]  # surface velocity of B relative to A's
    var turn: BT[Self.D]  # accumulated impulses of the rolling and spin rows
    var again: Int  # index in `World._again`, -1 for a contact that is found once a tick

    def __init__(
        out self,
        a: Int,
        b: Int,
        cell: Int,
        key: Int,
        normal: VT[Self.D],
        first: Int,
        count: Int,
        friction: Real,
        restitution: Real,
        static_pair: Bool,
    ):
        self.a = a
        self.b = b
        self.cell = cell
        self.key = key
        self.normal = normal
        self.first = first
        self.count = count
        self.friction = friction
        self.static_friction = friction
        self.rolling = 0
        self.spinning = 0
        self.belt = VT[Self.D](0)
        self.turn = BT[Self.D](0)
        self.restitution = restitution
        self.static_pair = static_pair
        self.round = False
        self.again = -1


enum Place(Equatable, ImplicitlyCopyable, Writable):
    """Where `World._settle` has put a body."""

    case nowhere  # not yet, or its pose is not finite
    case static  # in the tree of the static bodies
    case sleep  # in the tree of the sleeping bodies
    case move  # in the sweep


@always_inline
def rot_chord[D: Int](a: RotT[D], b: RotT[D]) -> Real:
    """How far a point at distance 1 from the axis goes from turn `a` to `b`."""
    comptime if D == 2:
        var p = rebind[Rot2](a)
        var q = rebind[Rot2](b)
        return sqrt(max(2 - 2 * (p.c * q.c + p.s * q.s), Real(0)))
    else:
        var p = rebind[Quat](a)
        var q = rebind[Quat](b)
        var w = p.x * q.x + p.y * q.y + p.z * q.z + p.w * q.w
        return 2 * sqrt(max(1 - w * w, Real(0)))


@fieldwise_init
struct _Again[D: Int](Copyable, ImplicitlyCopyable, Movable):
    """A contact found again in every substep (`World._find_again`)."""

    var contact: Int
    var ca: VT[Self.D]  # the poses that its points count from
    var qa: RotT[Self.D]
    var cb: VT[Self.D]
    var qb: RotT[Self.D]
    var gap: Real  # at least this far apart in those poses
    var end_a: Real  # how far from the centre of A the farthest point that turns is
    var end_b: Real
    var jumped: Bool  # its normal was another one from one substep to the next
    var given: Real  # by the points it had before, in this tick (events only)
    var push: VT[Self.D]


@fieldwise_init
struct _Key(Copyable, ImplicitlyCopyable, Movable):
    """The place of a body in the sweep: low x, then slot."""

    var x: Real
    var slot: Int

    @always_inline
    def before(self, o: Self) -> Bool:
        return self.x < o.x or (self.x == o.x and self.slot < o.slot)


@fieldwise_init
struct _Link(Copyable, ImplicitlyCopyable, Movable):
    var partner: Int
    var next: Int


@fieldwise_init
struct _Place[D: Int](Copyable, ImplicitlyCopyable, Movable):
    """Where resting body `body` was, or is since the last step."""

    var body: Int
    var shape: ShapeT[Self.D]


@fieldwise_init
struct _KeyPair(Copyable, ImplicitlyCopyable, Movable):
    var first: _Key
    var second: _Key


def _cmp_key(a: _Key, b: _Key) -> Bool:
    return a.before(b)


def _cmp_pair(a: _KeyPair, b: _KeyPair) -> Bool:
    if a.first.slot != b.first.slot:
        return a.first.before(b.first)
    return a.second.before(b.second)


@fieldwise_init
struct JointId(Copyable, ImplicitlyCopyable, Movable):
    var slot: Int
    var gen: UInt32


def _address[T: Movable](h: ArcPointer[T]) -> Pointer[T, MutUnsafeUntrackedOrigin]:
    return Pointer(to=h[]).unsafe_origin_cast[MutUnsafeUntrackedOrigin]()


@always_inline
def shape_is_ground[D: Int](s: ShapeT[D]) -> Bool:
    """A triangle mesh or height field: a body touches it with several normals."""
    comptime if D == 2:
        return False
    else:
        return rebind[Shape3](s).is_ground()


struct World[D: Int](Movable):
    comptime V = VT[Self.D]
    comptime B = BT[Self.D]
    comptime R = RotT[Self.D]
    comptime II = InvIT[Self.D]
    comptime S = ShapeT[Self.D]
    comptime M = ManT[Self.D]

    var gravity: Self.V
    var substeps: Int
    var contact_hertz: Real
    var contact_zeta: Real
    var max_push: Real
    var restitution_threshold: Real
    # In contact rows every dynamic body acts with at least (heaviest body
    # of its group of resting contacts) / max_mass_ratio, as `physics`'s
    # `SolverConfig.max_mass_ratio` (17.19) and with the same default, 10.
    # 0 = off; else >= 1.
    var max_mass_ratio: Real
    var continuous: Bool  # stop fast bodies at static geometry at the end of a tick (`_sweep`), and find the contacts of fast turning ones in every substep (`_turns_through`)
    var _impact: Bool  # a contact of this tick will rebound (`_restitution`)
    var _lost: List[Float64]  # energy each body lost to contacts this tick
    var _given: List[Float64]  # kinetic energy at the start of the tick, and what gravity and forces added since (`_limit_gain`)
    var _pushed: List[Bool]  # per contact row: does it start the tick with an impulse
    var _worked_on: List[Bool]  # per body: `MixedWorld` pushes it, so what it gains is not known here
    var _energy: List[Float64]  # its kinetic energy when last booked
    var sweep_hits: Int  # bodies `_sweep` has stopped since the world was made
    var cscale: List[Real]
    var ext_held: List[Bool]  # per body: it touches a body outside this world (`MixedWorld`), which may hold it
    var over: List[Self.V]  # per body: the force up that its scaled mass adds to what holds it (`take_out`), kept while it sleeps; only with `events_on`
    var ext_mass: List[Real]  # per body: mass of a heavier body outside this world that rests on it (`MixedWorld`), 0 = none
    var lin_sleep_tol: Real
    var ang_sleep_tol: Real
    var time_to_sleep: Real
    var counters: Counters
    var tiles: TileGrid2  # 2D only so far

    # per body (slot)
    var alive: List[Bool]
    var gen: List[UInt32]
    var motion: List[Motion]
    var shape: List[Self.S]  # body frame
    var hulls: List[ArcPointer[Hull3]]  # what shapes of kind `hull` point to; never removed
    var grounds: List[ArcPointer[Ground3]]  # and those of a mesh or height field
    var _touch: GroundTouch
    var local_center: List[Self.V]
    var c: List[Self.V]  # world centre of mass
    var q: List[Self.R]
    var v: List[Self.V]
    var w: List[Self.B]
    var inv_m: List[Real]
    var inv_i_body: List[Self.B]
    var inv_i: List[Self.II]  # world axes
    var mass: List[Real]
    var inertia: List[Self.B]
    var friction: List[Real]
    var restitution: List[Real]
    var gravity_scale: List[Real]
    var lin_damp: List[Real]
    var ang_damp: List[Real]
    var fixed_rot: List[Bool]
    # contact events
    var events_on: Bool  # fill `events` every step
    var events: List[ContactEvent]  # of the last step; body numbers are slots, -1 the tile grid
    var sensor: List[Bool]  # overlaps are reported, nothing is pushed (`set_sensor`)
    var _sensors: Bool
    var _sensed: List[Touch]  # sensor overlaps found by `_collide`
    var _tally: Bool  # add up the impulses of the substeps
    var _last: List[Touch]  # what touched in the last step
    var _last_dt: Real
    var _log: TouchLog
    # joints (`dim_joint`)
    var joints: List[Joint[Self.D]]
    var joint_hertz: Real  # stiffness of locked parts and limits
    var joint_zeta: Real
    var joint_max_push: Real  # m/s: how fast a joint that is apart is pulled together
    var broken_joints: List[JointId]  # broken by the last step, removed
    var _free_joints: List[Int]
    var _apart: Dict[Int, Int]  # pairs (a << 32 | b, a < b) that joints keep from touching: how many
    var _last_joint_dt: Real
    var _hold: Soft
    # surfaces and axis locks beyond friction and restitution. The two flags
    # keep the plain step free of their cost
    var _rich: Bool  # a body has a `set_material` or a surface velocity
    var _locks: Bool  # a body has an axis lock
    var _stirred: List[Int]  # bodies whose surface or locks changed since the last step
    var _new_squares: List[AABB[2]]  # of the tile map: they changed since the last step
    var _new_map: Bool  # all of it did
    var _surface: List[Material]  # friction and restitution are read from their lists
    var surface: List[Self.V]  # velocity of the body's surface over the body, body frame
    var locked: List[Bool]
    var free_lin: List[Self.V]  # 1 on the world axes the body may move along, 0 on the locked ones
    var free_ang: List[Self.B]  # the same for turning about them
    var category: List[UInt32]
    var mask: List[UInt32]
    var force: List[Self.V]
    var torque: List[Self.B]
    var awake: List[Bool]
    var can_sleep: List[Bool]
    var sleep_lin: List[Real]  # its own `lin_sleep_tol`, below 0: the world's
    var sleep_ang: List[Real]
    var sleep_time: List[Real]
    var island: List[Int]
    var drop_ticks: List[Int]
    var one_way: List[Bool]
    var c0: List[Self.V]
    var q0: List[Self.R]
    var turn: List[Real]  # how far its turning can carry a corner in this tick
    var way: List[Self.V]  # how far its velocity would carry it, when the bounds were made
    var _fast_pairs: List[Tuple[Int, Int]]  # of two that move: the other, and the next of the same body
    var _fast_head: List[Int]  # the first of body i in it, -1 for none
    var lo: List[Self.V]
    var hi: List[Self.V]
    var free: List[Int]

    # Bodies at rest (17.103). Static and sleeping bodies wait in two trees,
    # with the shape and the bounds they had when they came to rest; a step
    # loops over the others.
    var broadphase: Bool  # False: loop over every resting body instead of asking the trees (for tests)
    var pair_tests: Int  # tree nodes and bodies the last step looked at to find pairs
    var _active: List[Int]  # the awake and the kinematic bodies of this step, by slot
    var _at: List[Place]
    var _leaf: List[Int]  # the body's leaf in its tree
    var _shape_c: List[Self.V]  # `c` and `q` that `world_shape` was made for
    var _shape_q: List[Self.R]
    var _statics: DynTree[Self.D]
    var _sleepers: DynTree[Self.D]
    var _next: List[Int]  # a sleeping island is a ring of its bodies
    var _prev: List[Int]
    var _zones: List[Int]  # sensors at rest
    var _places: List[_Place[Self.D]]  # what sleeps there has to wake in this step
    var _outside: Bool  # bodies of another world sleep: they may rest on one of this world (`MixedWorld`)
    var _nudged: List[Int]  # sleeping bodies whose pose or velocity was written from outside
    var _dozed: List[Int]  # bodies the last step put to sleep
    var _last_gravity: Self.V

    # step state
    var order: List[Int]  # the active bodies by (low x, slot)
    var _head: List[Int]  # first and last of a body's partners in `_links`, -1 for none
    var _tail: List[Int]
    var _links: List[_Link]
    var contacts: List[Contact[Self.D]]
    var points: List[SolverPoint[Self.D]]
    var prev_contacts: List[Contact[Self.D]]
    var prev_points: List[SolverPoint[Self.D]]
    var prev_index: Dict[Int, Int]
    var _again: List[_Again[Self.D]]
    var _again_at: Dict[Int, Int]  # by the key of the contact
    var _was: List[SolverPoint[Self.D]]  # of `_find_again`
    var world_shape: List[Self.S]
    var uf: List[Int]
    var step_count: Int

    def __init__(out self, gravity: Self.V):
        comptime assert Self.D == 2 or Self.D == 3, "World: D is 2 or 3"
        self.gravity = gravity
        self.substeps = 4
        self.contact_hertz = 30
        self.contact_zeta = 10
        self.max_push = 3
        self.restitution_threshold = 1
        self.max_mass_ratio = 10
        self.continuous = True
        self._impact = False
        self._lost = List[Float64]()
        self._given = List[Float64]()
        self._pushed = List[Bool]()
        self._worked_on = List[Bool]()
        self._energy = List[Float64]()
        self.sweep_hits = 0
        self.cscale = List[Real]()
        self.ext_held = List[Bool]()
        self.over = List[Self.V]()
        self.ext_mass = List[Real]()
        self.lin_sleep_tol = 0.05
        self.ang_sleep_tol = Real(2) * PI / Real(180)
        self.time_to_sleep = 0.5
        self.counters = Counters()
        self.tiles = TileGrid2()
        self.alive = List[Bool]()
        self.gen = List[UInt32]()
        self.motion = List[Motion]()
        self.shape = List[Self.S]()
        self.hulls = List[ArcPointer[Hull3]]()
        self.grounds = List[ArcPointer[Ground3]]()
        self._touch = GroundTouch()
        self.local_center = List[Self.V]()
        self.c = List[Self.V]()
        self.q = List[Self.R]()
        self.v = List[Self.V]()
        self.w = List[Self.B]()
        self.inv_m = List[Real]()
        self.inv_i_body = List[Self.B]()
        self.inv_i = List[Self.II]()
        self.mass = List[Real]()
        self.inertia = List[Self.B]()
        self.friction = List[Real]()
        self.restitution = List[Real]()
        self.gravity_scale = List[Real]()
        self.lin_damp = List[Real]()
        self.ang_damp = List[Real]()
        self.fixed_rot = List[Bool]()
        self.events_on = False
        self.events = List[ContactEvent]()
        self.sensor = List[Bool]()
        self._sensors = False
        self._sensed = List[Touch]()
        self._tally = False
        self._last = List[Touch]()
        self._last_dt = 1
        self._log = TouchLog()
        self.joints = List[Joint[Self.D]]()
        self.joint_hertz = 60
        self.joint_zeta = 2
        self.joint_max_push = 4
        self.broken_joints = List[JointId]()
        self._free_joints = List[Int]()
        self._apart = Dict[Int, Int]()
        self._last_joint_dt = 1
        self._hold = Soft(0, 1, 0)
        self._rich = False
        self._locks = False
        self._stirred = List[Int]()
        self._new_squares = List[AABB[2]]()
        self._new_map = False
        self._surface = List[Material]()
        self.surface = List[Self.V]()
        self.locked = List[Bool]()
        self.free_lin = List[Self.V]()
        self.free_ang = List[Self.B]()
        self.category = List[UInt32]()
        self.mask = List[UInt32]()
        self.force = List[Self.V]()
        self.torque = List[Self.B]()
        self.awake = List[Bool]()
        self.can_sleep = List[Bool]()
        self.sleep_lin = List[Real]()
        self.sleep_ang = List[Real]()
        self.sleep_time = List[Real]()
        self.island = List[Int]()
        self.drop_ticks = List[Int]()
        self.one_way = List[Bool]()
        self.c0 = List[Self.V]()
        self.q0 = List[Self.R]()
        self.turn = List[Real]()
        self.way = List[Self.V]()
        self._fast_pairs = List[Tuple[Int, Int]]()
        self._fast_head = List[Int]()
        self.lo = List[Self.V]()
        self.hi = List[Self.V]()
        self.free = List[Int]()
        self.broadphase = True
        self.pair_tests = 0
        self._active = List[Int]()
        self._at = List[Place]()
        self._leaf = List[Int]()
        self._shape_c = List[Self.V]()
        self._shape_q = List[Self.R]()
        self._statics = DynTree[Self.D]()
        self._sleepers = DynTree[Self.D]()
        self._next = List[Int]()
        self._prev = List[Int]()
        self._zones = List[Int]()
        self._places = List[_Place[Self.D]]()
        self._outside = False
        self._nudged = List[Int]()
        self._dozed = List[Int]()
        self._last_gravity = gravity
        self.order = List[Int]()
        self._head = List[Int]()
        self._tail = List[Int]()
        self._links = List[_Link]()
        self.contacts = List[Contact[Self.D]]()
        self.points = List[SolverPoint[Self.D]]()
        self.prev_contacts = List[Contact[Self.D]]()
        self.prev_points = List[SolverPoint[Self.D]]()
        self.prev_index = Dict[Int, Int]()
        self._again = List[_Again[Self.D]]()
        self._again_at = Dict[Int, Int]()
        self._was = List[SolverPoint[Self.D]]()
        self.world_shape = List[Self.S]()
        self.uf = List[Int]()
        self.step_count = 0

    # ------------------------------------------------------------------
    # bodies

    def hull(mut self, var h: Hull3) -> Shape3:
        """A shape for `add_body`, for as many bodies as wanted. Its vertices
        live as long as this world."""
        comptime assert Self.D == 3, "a hull is 3D; in 2D: Poly2.polygon"
        self.hulls.append(ArcPointer(h^))
        return Shape3._of(_address(self.hulls[len(self.hulls) - 1]))

    def mesh(mut self, var m: TriMesh) raises -> Shape3:
        """A triangle mesh as the shape of static and kinematic bodies: a
        sheet that holds from both sides. Its triangles live as long as this
        world. An edge that two triangles share, by the place of its ends, is
        no obstacle where the surface is flat; for a T-junction (a corner in
        the middle of a side) that is not found out."""
        comptime assert Self.D == 3, "a mesh is 3D; in 2D: static polygons or a tile grid"
        self.grounds.append(ArcPointer(Ground3(m^)))
        return Shape3._on(_address(self.grounds[len(self.grounds) - 1]))

    def field(mut self, var h: HeightField) raises -> Shape3:
        """A height field as the shape of static and kinematic bodies. It
        holds from above (its own y axis) and is solid below."""
        comptime assert Self.D == 3, "a height field is 3D; in 2D: static polygons or a tile grid"
        self.grounds.append(ArcPointer(Ground3(h^)))
        return Shape3._on(_address(self.grounds[len(self.grounds) - 1]))

    def _has(self, s: Shape3) -> Bool:
        if s.is_ground():
            for g in self.grounds:
                if _address(g) == s.ground_ref():
                    return True
            return False
        if s.kind != ShapeKind.hull:
            return True
        for h in self.hulls:
            if _address(h) == s.hull_ref():
                return True
        return False

    def add_body(mut self, shape: Self.S, pos: Self.V, rot: Self.R, motion: Motion, density: Real = 1) raises -> BodyId:
        """A body whose `shape` is in its own frame, origin at `pos`. Mass
        and inertia come from `density` (kg / m^D)."""
        if not (density > 0) or not isfinite(density):
            raise Error("World.add_body: density must be finite and > 0")
        if not vfinite[Self.D](pos):
            raise Error("World.add_body: position is not finite")
        comptime if Self.D == 3:
            if not self._has(rebind[Shape3](shape)):
                raise Error("World.add_body: a hull, mesh or height field of another world (World.hull, mesh, field)")
            if rebind[Shape3](shape).kind == ShapeKind.box and rebind[Shape3](shape).r != 0:
                raise Error("World.add_body: a rounded box is for queries; a body can be a hull")
        if motion == Motion.dynamic and shape_is_ground[Self.D](shape):
            raise Error("World.add_body: a mesh or height field is static or kinematic")
        var md = shape_mass[Self.D](shape, density)
        if motion == Motion.dynamic and not (md[0] > 0):
            raise Error("World.add_body: a dynamic body needs a shape with a volume (an area in 2D)")
        var zero = Self.V(0)
        var slot: Int
        if len(self.free) > 0:
            slot = self.free.pop()
            self.gen[slot] += 1
        else:
            slot = len(self.alive)
            self.alive.append(True)
            self.gen.append(0)
            self.motion.append(.static)
            self.shape.append(shape)
            self.local_center.append(zero)
            self.c.append(zero)
            self.q.append(rot_identity[Self.D]())
            self.v.append(zero)
            self.w.append(Self.B(0))
            self.inv_m.append(0)
            self.inv_i_body.append(Self.B(0))
            self.inv_i.append(inv_i_zero[Self.D]())
            self.mass.append(0)
            self.inertia.append(Self.B(0))
            self.friction.append(0)
            self.restitution.append(0)
            self.gravity_scale.append(0)
            self.lin_damp.append(0)
            self.ang_damp.append(0)
            self.fixed_rot.append(False)
            self.sensor.append(False)
            self._surface.append(Material())
            self.surface.append(zero)
            self.locked.append(False)
            self.free_lin.append(Self.V(1))
            self.free_ang.append(Self.B(1))
            self.category.append(0)
            self.mask.append(0)
            self.force.append(zero)
            self.over.append(zero)
            self.torque.append(Self.B(0))
            self.awake.append(True)
            self.can_sleep.append(True)
            self.sleep_lin.append(-1)
            self.sleep_ang.append(-1)
            self.sleep_time.append(0)
            self.island.append(-1)
            self.drop_ticks.append(0)
            self.one_way.append(False)
            self.c0.append(zero)
            self.q0.append(rot_identity[Self.D]())
            self.turn.append(0)
            self.way.append(zero)
            self._fast_head.append(-1)
            self.lo.append(zero)
            self.hi.append(zero)
            self.world_shape.append(shape)
            self.uf.append(slot)
            self._at.append(Place.nowhere)
            self._leaf.append(-1)
            self._shape_c.append(zero)
            self._shape_q.append(rot_identity[Self.D]())
            self._next.append(slot)
            self._prev.append(slot)
            self._head.append(-1)
            self._tail.append(-1)
        self.alive[slot] = True
        self.motion[slot] = motion
        self.shape[slot] = shape
        self.local_center[slot] = md[1]
        self.q[slot] = rot
        self.c[slot] = pos + rot_rotate[Self.D](rot, md[1])
        self.v[slot] = zero
        self.w[slot] = Self.B(0)
        self.mass[slot] = md[0]
        self.inertia[slot] = md[2]
        self.friction[slot] = 0.6
        self.restitution[slot] = 0
        self.gravity_scale[slot] = 1
        self.lin_damp[slot] = 0
        self.ang_damp[slot] = 0
        self.fixed_rot[slot] = False
        self.sensor[slot] = False
        self._surface[slot] = Material()
        self.surface[slot] = zero
        self.locked[slot] = False
        self.free_lin[slot] = Self.V(1)
        self.free_ang[slot] = Self.B(1)
        self.category[slot] = 1
        self.mask[slot] = 0xFFFFFFFF
        self.force[slot] = zero
        self.over[slot] = zero
        self.torque[slot] = Self.B(0)
        self.awake[slot] = motion != Motion.static
        self.can_sleep[slot] = True
        self.sleep_lin[slot] = -1
        self.sleep_ang[slot] = -1
        self.sleep_time[slot] = 0
        self.island[slot] = -1
        self.drop_ticks[slot] = 0
        self.one_way[slot] = False
        self._update_mass(slot)
        self._refresh_shape(slot)
        self.c0[slot] = self.c[slot]  # `_finalize` puts it back here if it goes NaN before its first step
        self.q0[slot] = rot
        return BodyId(slot, self.gen[slot])

    def _update_mass(mut self, i: Int):
        if self.motion[i] == Motion.dynamic:
            self.inv_m[i] = Real(1) / self.mass[i]
            self.inv_i_body[i] = Self.B(0) if self.fixed_rot[i] else biv_recip[Self.D](self.inertia[i])
        else:
            self.inv_m[i] = 0
            self.inv_i_body[i] = Self.B(0)
        self._place_inertia(i)

    def _place_inertia(mut self, i: Int):
        """The world inverse inertia at the body's present rotation; the rows
        and columns of locked axes are 0."""
        self.inv_i[i] = world_inv_i[Self.D](self.q[i], self.inv_i_body[i])
        if self._locks and self.locked[i]:
            self.inv_i[i] = inv_i_free[Self.D](self.inv_i[i], self.free_ang[i])

    def _checked(self, id: BodyId, what: String) raises -> Int:
        if not self.is_valid(id):
            raise Error("World." + what + ": invalid or removed body")
        return id.slot

    def _material(self, i: Int) -> Material:
        """The surface of body `i`, or of the tile grid for -1."""
        if i < 0:
            return Material(friction=self.tiles.friction, restitution=self.tiles.restitution)
        var m = self._surface[i]
        m.friction = self.friction[i]
        m.restitution = self.restitution[i]
        return m

    # ------------------------------------------------------------------
    # where a body is and how it is set up

    def body_count(self) -> Int:
        """Live bodies."""
        var n = 0
        for i in range(len(self.alive)):
            n += Int(self.alive[i])
        return n

    def id_of(self, slot: Int) -> BodyId:
        return BodyId(slot, self.gen[slot])

    def position(self, id: BodyId) raises -> Self.V:
        """The body's origin (where `add_body` put it), not its centre of mass."""
        return self._origin(self._checked(id, "position"))

    def center(self, id: BodyId) raises -> Self.V:
        return self.c[self._checked(id, "center")]

    def rotation(self, id: BodyId) raises -> Self.R:
        return self.q[self._checked(id, "rotation")]

    def velocity(self, id: BodyId) raises -> Self.V:
        """Of the centre of mass."""
        return self.v[self._checked(id, "velocity")]

    def angular_velocity(self, id: BodyId) raises -> Self.B:
        return self.w[self._checked(id, "angular_velocity")]

    def velocity_at(self, id: BodyId, at: Self.V) raises -> Self.V:
        """Of the point of the body that is at `at` of the world."""
        var i = self._checked(id, "velocity_at")
        return self.v[i] + ang_cross[Self.D](self.w[i], at - self.c[i])

    def body_mass(self, id: BodyId) raises -> Real:
        return self.mass[self._checked(id, "body_mass")]

    def set_friction(mut self, id: BodyId, mu: Real) raises:
        """Only the coefficient; `set_material` sets the rest too."""
        var i = self._checked(id, "set_friction")
        if not (mu >= 0) or not isfinite(mu):
            raise Error("World.set_friction: must be finite and >= 0")
        if self.friction[i] != mu:
            self.friction[i] = mu
            self._wake_near(i)

    def set_restitution(mut self, id: BodyId, e: Real) raises:
        var i = self._checked(id, "set_restitution")
        if not (e >= 0) or e > 1:
            raise Error("World.set_restitution: must be in [0, 1]")
        self.restitution[i] = e

    def set_damping(mut self, id: BodyId, linear: Real, angular: Real) raises:
        """The velocity lost per second, as a part of it."""
        var i = self._checked(id, "set_damping")
        if not (linear >= 0) or not (angular >= 0) or not isfinite(linear) or not isfinite(angular):
            raise Error("World.set_damping: must be finite and >= 0")
        self.lin_damp[i] = linear
        self.ang_damp[i] = angular

    def set_one_way(mut self, id: BodyId, on: Bool) raises:
        """A static or kinematic platform that other bodies pass from below
        and stand on from above (the body-shaped form of a one-way tile)."""
        var i = self._checked(id, "set_one_way")
        if on and self.motion[i] == Motion.dynamic:
            raise Error("World.set_one_way: only static or kinematic bodies can be one-way")
        if self.one_way[i] != on:
            self.one_way[i] = on
            self._wake_near(i)

    def material(self, id: BodyId) raises -> Material:
        return self._material(self._checked(id, "material"))

    def set_material(mut self, id: BodyId, m: Material) raises:
        var i = self._checked(id, "set_material")
        if not m.valid():
            raise Error("World.set_material: a coefficient is negative or not finite, restitution is above 1, or a combine mode is unknown")
        self._surface[i] = m
        self.friction[i] = m.friction
        self.restitution[i] = m.restitution
        self._rich = True
        self._wake_near(i)

    def set_surface_velocity(mut self, id: BodyId, v: Self.V) raises:
        """The surface of the body moves at `v` over the body (a conveyor
        belt), in the body's frame: friction pulls what touches it to that
        speed. The part along a contact's normal does nothing."""
        var i = self._checked(id, "set_surface_velocity")
        if not vfinite[Self.D](v):
            raise Error("World.set_surface_velocity: the velocity must be finite")
        self.surface[i] = v
        self._rich = True
        self._wake_near(i)

    def set_sensor(mut self, id: BodyId, on: Bool) raises:
        """A sensor reports what overlaps it as contact events (impulse 0)
        and pushes nothing. It sees every body its category and mask allow
        that is not static when it is static itself, awake or not, where the
        bodies are when a step starts."""
        var i = self._checked(id, "set_sensor")
        self.sensor[i] = on
        if on:
            self._sensors = True
        self._wake_near(i)

    def contacts_of(self, id: BodyId) raises -> List[Touch]:
        """What the body touched in the last step (`events_on`), seen from it."""
        return touches_of(self._last, self._checked(id, "contacts_of"))

    def net_contact_force(self, id: BodyId) raises -> Self.V:
        """The force of all its contacts on the body over the last step,
        friction included (`events_on`): its weight while it rests."""
        var f = net_push(self._last, self._checked(id, "net_contact_force")) * (Real(1) / self._last_dt)
        var out = Self.V(0)
        comptime for k in range(Self.D):
            out[k] = f[k]
        return out

    def set_axis_locks(mut self, id: BodyId, lin: Self.V, ang: Self.B) raises:
        """Locks a dynamic body's motion along (`lin`) and turning about
        (`ang`) the world axes with a value other than 0; zeros free it.
        Along a locked axis the body takes part in contacts as a static one."""
        var i = self._checked(id, "set_axis_locks")
        var fl = Self.V(0)
        var fa = Self.B(0)
        var any = False
        comptime for k in range(Self.D):
            fl[k] = 1 if lin[k] == 0 else 0
            any = any or lin[k] != 0
        comptime for k in range(Self.D * (Self.D - 1) // 2):
            fa[k] = 1 if ang[k] == 0 else 0
            any = any or ang[k] != 0
        self._set_free(i, fl, fa, any)

    def _set_free(mut self, i: Int, lin: Self.V, ang: Self.B, any: Bool):
        self.free_lin[i] = lin
        self.free_ang[i] = ang
        self.locked[i] = any
        if any:
            self._locks = True
            if self.motion[i] == Motion.dynamic:
                self.v[i] = self.v[i] * lin
                self.w[i] = self.w[i] * ang
        self._place_inertia(i)
        self._wake_near(i)

    def _wake_near(mut self, i: Int):
        """Body `i` holds, rubs or stops other bodies differently from now on:
        wakes its island and the sleeping bodies that touch it, also those it
        passes through now, and also when it is a sensor now."""
        self._stirred.append(i)
        self._wake(i)
        self._wake_touching(i, False)

    def _wake_touching(mut self, i: Int, filtered: Bool):
        """Wakes the sleeping bodies that touch the last place of body `i`."""
        var near = List[Int]()
        var shape = self.world_shape[i]
        self._sleepers_at(shape, i, filtered, near)
        for k in range(len(near)):
            self._wake(near[k])

    def _leave(mut self, i: Int):
        """Before body `i` goes or is put elsewhere: wakes its island, or what
        rests on it and what is joined to it."""
        if self.motion[i] == Motion.dynamic:
            self._wake(i)
            return
        if not self.sensor[i]:
            self._wake_touching(i, True)
        for k in range(len(self.joints)):
            if self.joints[k].alive and (self.joints[k].a == i or self.joints[k].b == i):
                self._wake(self.joints[k].b if self.joints[k].a == i else self.joints[k].a)

    @always_inline
    def _free_part(self, i: Int, j: Self.V) -> Self.V:
        """The part of `j` along the axes body `i` may move along."""
        if self._locks and self.locked[i]:
            return j * self.free_lin[i]
        return j

    @always_inline
    def _im_along(self, i: Int, im: Real, d: Self.V) -> Real:
        """Inverse mass `im` of body `i` as seen along the unit vector `d`."""
        if self._locks and i >= 0 and self.locked[i]:
            return im * vdot[Self.D](d * self.free_lin[i], d)
        return im

    def _belt_velocity(self, i: Int) -> Self.V:
        """The surface velocity of body `i` in world axes; 0 for the tiles."""
        if i < 0:
            return Self.V(0)
        return rot_rotate[Self.D](self.q[i], self.surface[i])

    def _origin(self, i: Int) -> Self.V:
        return self.c[i] - rot_rotate[Self.D](self.q[i], self.local_center[i])

    def _refresh_shape(mut self, i: Int):
        """Puts the shape of body `i` where the body is. A leaf made for
        where it was goes."""
        self.world_shape[i] = shape_place[Self.D](self.shape[i], self._origin(i), self.q[i])
        self._shape_c[i] = self.c[i]
        self._shape_q[i] = self.q[i]
        self._lift(i)

    @always_inline
    def _shape_fits(self, i: Int) -> Bool:
        """Is `world_shape` where the body is? Not after a write to `c` or
        `q` from outside, nor where one of them is NaN."""
        return self.c[i] == self._shape_c[i] and rot_same[Self.D](self.q[i], self._shape_q[i])

    # ------------------------------------------------------------------
    # moving, pushing and waking a body. A sleeping body wakes with its island
    # when it is given something to do; zeros and the pose or value it has
    # already are nothing to do. What rests on a body that is put elsewhere,
    # or that no longer holds it, wakes too.

    def set_transform(mut self, id: BodyId, pos: Self.V, rot: Self.R) raises:
        """Puts the body's origin at `pos` and turns it to `rot`; its velocity
        stays. A body that is there already, but for rounding, stays as it is."""
        var i = self._checked(id, "set_transform")
        if not vfinite[Self.D](pos) or not rot_finite[Self.D](rot):
            raise Error("World.set_transform: the pose is not finite")
        if vlen[Self.D](self._way(i, pos, rot)) == 0 and ang_speed[Self.D](self._turn(i, rot)) == 0:
            return
        self._leave(i)
        self.c[i] = pos + rot_rotate[Self.D](rot, self.local_center[i])
        self.q[i] = rot
        self._place_inertia(i)
        self._refresh_shape(i)

    def move_to(mut self, id: BodyId, pos: Self.V, rot: Self.R, dt: Real) raises:
        """Gives a kinematic body the velocities that take its origin to `pos`
        and turn it to `rot`, the short way round, in one step of `dt`. Called
        before every step, it makes a lift or a door carry and push what it
        meets, as `set_transform` does not. Where the body is there already,
        but for rounding, it is at rest and what stands on it can sleep."""
        var i = self._checked(id, "move_to")
        if self.motion[i] != Motion.kinematic:
            raise Error("World.move_to: the body is not kinematic")
        if not (dt > 0) or not isfinite(dt):
            raise Error("World.move_to: dt must be finite and > 0")
        if not vfinite[Self.D](pos) or not rot_finite[Self.D](rot):
            raise Error("World.move_to: the pose is not finite")
        self.v[i] = self._way(i, pos, rot) / dt
        self.w[i] = turn_rate[Self.D](self._turn(i, rot), self.substeps, dt / Real(self.substeps))

    def _way(self, i: Int, pos: Self.V, rot: Self.R) -> Self.V:
        """How far the centre of mass of body `i` is from where it would be
        with the origin at `pos` and the angle `rot`; 0 for the few units in
        the last place that a step leaves."""
        var arm = self.local_center[i]
        var d = (pos - self._origin(i)) + (rot_rotate[Self.D](rot, arm) - rot_rotate[Self.D](self.q[i], arm))
        var size: Real = 1
        comptime for k in range(Self.D):
            size = max(size, abs(pos[k]))
        return Self.V(0) if vlen[Self.D](d) <= size * WAY_ROUNDING else d

    def _turn(self, i: Int, rot: Self.R) -> Self.B:
        var turn = rot_log[Self.D](rot_delta[Self.D](rot, self.q[i]))
        return Self.B(0) if ang_speed[Self.D](turn) <= TURN_ROUNDING else turn

    def set_velocity(mut self, id: BodyId, v: Self.V, w: Self.B) raises:
        """The velocity of the centre of mass and the spin, world axes. Locked
        axes and a fixed rotation stay still; a static body ignores it."""
        var i = self._checked(id, "set_velocity")
        if not vfinite[Self.D](v) or not ang_finite[Self.D](w):
            raise Error("World.set_velocity: the velocity is not finite")
        if self.motion[i] == Motion.static:
            return
        self.v[i] = v
        self.w[i] = Self.B(0) if self.fixed_rot[i] else w
        if self._locks and self.locked[i] and self.motion[i] == Motion.dynamic:
            self.v[i] = v * self.free_lin[i]
            self.w[i] = self.w[i] * self.free_ang[i]
        if not self._still(i):
            self._wake(i)

    def _takes_push(mut self, i: Int, nothing: Bool, wake: Bool) -> Bool:
        """Does a push reach body `i`? Wakes it if it should."""
        if nothing or self.motion[i] != Motion.dynamic:
            return False
        if wake:
            self._wake(i)
        return self.awake[i]

    def add_force(mut self, id: BodyId, f: Self.V, wake: Bool = True) raises:
        """A force at the centre of mass during the next step (N, world axes).
        It acts whole at the start of the step, gravity in every substep: a
        spring made with it keeps its amplitude, and a force that cancels
        gravity lets the body rise by g dt (1 - 1/substeps) / 2 a second. To
        hover, set the gravity scale to 0.
        With `wake=False` a sleeping body ignores it, here and in the three
        functions below, and an awake one can fall asleep under it: for a
        controller that pushes its body in every step."""
        var i = self._checked(id, "add_force")
        if not vfinite[Self.D](f):
            raise Error("World.add_force: the force is not finite")
        if self._takes_push(i, vlen[Self.D](f) == 0, wake):
            self.force[i] = self.force[i] + f

    def add_torque(mut self, id: BodyId, t: Self.B, wake: Bool = True) raises:
        """A torque during the next step (N m, world axes)."""
        var i = self._checked(id, "add_torque")
        if not ang_finite[Self.D](t):
            raise Error("World.add_torque: the torque is not finite")
        if self._takes_push(i, ang_speed[Self.D](t) == 0, wake):
            self.torque[i] = self.torque[i] + t

    def apply_impulse(mut self, id: BodyId, j: Self.V, at: Self.V, wake: Bool = True) raises:
        """An impulse (N s) at the point `at` of the world, at once."""
        var i = self._checked(id, "apply_impulse")
        if not vfinite[Self.D](j) or not vfinite[Self.D](at):
            raise Error("World.apply_impulse: the impulse or its point is not finite")
        if self._takes_push(i, vlen[Self.D](j) == 0, wake):
            self.v[i] = self.v[i] + self._free_part(i, j) * self.inv_m[i]
            self.w[i] = self.w[i] + inv_i_apply[Self.D](self.inv_i[i], wedge[Self.D](at - self.c[i], j))

    def apply_angular_impulse(mut self, id: BodyId, j: Self.B, wake: Bool = True) raises:
        """An angular impulse (N m s, world axes), at once."""
        var i = self._checked(id, "apply_angular_impulse")
        if not ang_finite[Self.D](j):
            raise Error("World.apply_angular_impulse: the impulse is not finite")
        if self._takes_push(i, ang_speed[Self.D](j) == 0, wake):
            self.w[i] = self.w[i] + inv_i_apply[Self.D](self.inv_i[i], j)

    def wake(mut self, id: BodyId) raises:
        """Wakes the body and its island; an awake one starts its
        `time_to_sleep` anew."""
        self._wake(self._checked(id, "wake"))

    def is_sleeping(self, id: BodyId) raises -> Bool:
        """Only a dynamic body sleeps."""
        return self._asleep(self._checked(id, "is_sleeping"))

    def set_can_sleep(mut self, id: BodyId, on: Bool) raises:
        """Off: neither the body nor what it touches falls asleep."""
        var i = self._checked(id, "set_can_sleep")
        self.can_sleep[i] = on
        if not on:
            self._wake(i)

    def set_sleep_thresholds(mut self, id: BodyId, lin: Real, ang: Real) raises:
        """The speeds (m/s, rad/s) below which this body counts as quiet,
        instead of `lin_sleep_tol` and `ang_sleep_tol`; below 0: those again."""
        var i = self._checked(id, "set_sleep_thresholds")
        if not isfinite(lin) or not isfinite(ang):
            raise Error("World.set_sleep_thresholds: a threshold is not finite")
        self.sleep_lin[i] = lin
        self.sleep_ang[i] = ang

    def set_filter(mut self, id: BodyId, category: UInt32, mask: UInt32) raises:
        """Two bodies meet when each one's category is in the other's mask."""
        var i = self._checked(id, "set_filter")
        if self.category[i] == category and self.mask[i] == mask:
            return
        self.category[i] = category
        self.mask[i] = mask
        self._wake_near(i)

    def set_gravity_scale(mut self, id: BodyId, scale: Real) raises:
        var i = self._checked(id, "set_gravity_scale")
        if not isfinite(scale):
            raise Error("World.set_gravity_scale: the scale is not finite")
        if self.gravity_scale[i] != scale:
            self.gravity_scale[i] = scale
            self._wake(i)

    def drop_through(mut self, id: BodyId, ticks: Int) raises:
        """The body passes one-way tiles and bodies for the next `ticks` steps."""
        if ticks < 0:
            raise Error("World.drop_through: ticks must be >= 0")
        var i = self._checked(id, "drop_through")
        self.drop_ticks[i] = ticks
        self._wake(i)

    def add_body_mass(
        mut self, shape: Self.S, pos: Self.V, rot: Self.R, motion: Motion, mass: Real, inertia: Self.B
    ) raises -> BodyId:
        """A body with a given mass and inertia (about its origin, which is
        its centre of mass) instead of the ones its shape and a density give:
        the shadow of a higher-dimensional body keeps that body's mass."""
        if not (mass > 0) or not isfinite(mass):
            raise Error("World.add_body_mass: mass must be finite and > 0")
        var id = self.add_body(shape, pos, rot, motion)
        var i = id.slot
        self.local_center[i] = Self.V(0)
        self.c[i] = pos
        self.mass[i] = mass
        self.inertia[i] = inertia
        self._update_mass(i)
        self._refresh_shape(i)
        return id

    def is_valid(self, id: BodyId) -> Bool:
        return id.slot >= 0 and id.slot < len(self.alive) and self.alive[id.slot] and self.gen[id.slot] == id.gen

    def remove_body(mut self, id: BodyId) raises:
        """Remove a body: the bodies touching it wake, and its cached
        contacts are dropped so a body reusing the slot does not warm start
        from them."""
        if not self.is_valid(id):
            raise Error("World.remove_body: invalid or removed body")
        var i = id.slot
        if self.has_joints(id):
            raise Error("World.remove_body: the body has a joint; remove the joint first")
        for k in range(len(self.contacts)):
            var ct = self.contacts[k]
            if ct.a == i and ct.b >= 0:
                self._wake(ct.b)
            elif ct.b == i and ct.a >= 0:
                self._wake(ct.a)
            if ct.a == i or ct.b == i:
                self.contacts[k].key = -1
                self.contacts[k].count = 0
        self._leave(i)
        self._log.forget(i)
        var kept = List[Touch](capacity=len(self._last))
        for k in range(len(self._last)):
            if self._last[k].a != i and self._last[k].b != i:
                kept.append(self._last[k])
        self._last = kept^
        self._lift(i)
        self._at[i] = Place.nowhere
        self._leave_ring(i)
        self.alive[i] = False
        self.awake[i] = False
        self.free.append(i)

    # ------------------------------------------------------------------
    # joints

    def add_joint(mut self, a: BodyId, b: BodyId, d: JointDef[Self.D]) raises -> JointId:
        """Joins two bodies as they stand now. At least one is dynamic."""
        var i = self._checked(a, "add_joint")
        var j = self._checked(b, "add_joint")
        if i == j:
            raise Error("World.add_joint: a body cannot be joined to itself")
        if self.motion[i] != Motion.dynamic and self.motion[j] != Motion.dynamic:
            raise Error("World.add_joint: one of the bodies must be dynamic")
        var wrong = d.problem()
        if wrong != "":
            raise Error("World.add_joint: " + wrong)
        return self._put_joint(Joint[Self.D](d, i, j, self._joint_body(i), self._joint_body(j)))

    def _put_joint(mut self, var jt: Joint[Self.D]) -> JointId:
        var i = jt.a
        var j = jt.b
        var collide = jt.collide
        jt.gen = 0
        var slot = len(self.joints)
        if len(self._free_joints) > 0:
            slot = self._free_joints.pop()
            jt.gen = self.joints[slot].gen + 1
            self.joints[slot] = jt^
        else:
            self.joints.append(jt^)
        if not collide:
            var key = (min(i, j) << 32) | max(i, j)
            self._apart[key] = self._apart.get(key, 0) + 1
        self._wake(i)
        self._wake(j)
        return JointId(slot, self.joints[slot].gen)

    def joint_is_valid(self, id: JointId) -> Bool:
        return id.slot >= 0 and id.slot < len(self.joints) and self.joints[id.slot].alive and self.joints[id.slot].gen == id.gen

    def _checked_joint(self, id: JointId, what: String) raises -> Int:
        if not self.joint_is_valid(id):
            raise Error("World." + what + ": invalid, broken or removed joint")
        return id.slot

    def remove_joint(mut self, id: JointId) raises:
        self._drop_joint(self._checked_joint(id, "remove_joint"))

    def _drop_joint(mut self, k: Int):
        var a = self.joints[k].a
        var b = self.joints[k].b
        self.joints[k].alive = False
        self.joints[k].active = False
        self._free_joints.append(k)
        if not self.joints[k].collide:
            var key = (min(a, b) << 32) | max(a, b)
            var left = self._apart.get(key, 1) - 1
            if left > 0:
                self._apart[key] = left
            else:
                _ = self._apart.pop(key, 0)
        self._wake(a)
        self._wake(b)

    def _pass_each_other(self, i: Int, j: Int) -> Bool:
        """Do the collision filters or a joint keep two bodies from touching?"""
        if (self.category[i] & self.mask[j]) == 0 or (self.category[j] & self.mask[i]) == 0:
            return True
        return ((min(i, j) << 32) | max(i, j)) in self._apart

    def has_joints(self, id: BodyId) -> Bool:
        for k in range(len(self.joints)):
            if self.joints[k].alive and (self.joints[k].a == id.slot or self.joints[k].b == id.slot):
                return self.is_valid(id)
        return False

    def set_joint_drives(mut self, id: JointId, travel: AxisDrive, angle: AxisDrive) raises:
        """Changes limits, motors and springs while the world runs. A joint
        set axis by axis has `set_joint_axis` instead."""
        var k = self._checked_joint(id, "set_joint_drives")
        if not travel.valid() or not angle.valid():
            raise Error("World.set_joint_drives: a drive needs lo <= hi and finite values, forces and stiffness >= 0")
        if len(self.joints[k].axes) > 0:
            raise Error("World.set_joint_drives: this joint is set axis by axis: use set_joint_axis")
        if (travel.acts() and not has_travel(self.joints[k].link)) or (angle.acts() and not has_angle(self.joints[k].turn)):
            raise Error("World.set_joint_drives: the joint has no such free coordinate")
        if (self.joints[k].link == LINK_LENGTH or self.joints[k].link == LINK_PULLEY) and travel.hi < SHORTEST:
            raise Error("World.set_joint_drives: a length below 1 mm")
        self.joints[k].travel = travel
        if self.joints[k].turn != TURN_CROSS:
            self.joints[k].angle = angle
        self._wake(self.joints[k].a)
        self._wake(self.joints[k].b)

    def set_joint_axis(mut self, id: JointId, axis: Int, drive: AxisDrive) raises:
        """Changes one drive of a joint made with `JointDef.by_axis`;
        `axis` counts as in `JointDef.axes`."""
        var k = self._checked_joint(id, "set_joint_axis")
        if len(self.joints[k].axes) == 0:
            raise Error("World.set_joint_axis: this joint is not set axis by axis")
        if axis < 0 or axis >= 6 or (Self.D == 2 and (axis == 2 or axis > 3)):
            raise Error("World.set_joint_axis: no such axis")
        if not drive.valid():
            raise Error("World.set_joint_axis: a drive needs lo <= hi and finite values, forces and stiffness >= 0")
        var turned = self.joints[k].turn == TURN_AXIS and not self.joints[k].axes[axis].holds() and axis >= 3
        self.joints[k].axes[axis] = drive
        self.joints[k]._settle()
        if not turned or self.joints[k].turn != TURN_AXIS:
            self.joints[k].last_angle = 0  # whole turns count about one axis only
        self._wake(self.joints[k].a)
        self._wake(self.joints[k].b)

    def joint_axes(self, id: JointId) raises -> Array[Real, 6]:
        """Where a joint made with `JointDef.by_axis` is on each axis, in the
        order of `JointDef.axes`; turns within half a turn."""
        var k = self._checked_joint(id, "joint_axes")
        if len(self.joints[k].axes) == 0:
            raise Error("World.joint_axes: this joint is not set axis by axis")
        return self.joints[k].by_axis(self._joint_body(self.joints[k].a), self._joint_body(self.joints[k].b))

    def joint_swing(self, id: JointId) raises -> Real:
        """The angle between the two axes of a 3D cone and twist joint. In
        2D it is the angle of `joint_coordinates`."""
        var k = self._checked_joint(id, "joint_swing")
        if self.joints[k].turn != TURN_CONE:
            raise Error("World.joint_swing: this joint has no cone")
        return self.joints[k].swing(self._joint_body(self.joints[k].a), self._joint_body(self.joints[k].b))

    def joint_coordinates(self, id: JointId) raises -> Tuple[Real, Real]:
        """(travel along the link axis, distance, or a pulley's sum of them;
        angle in radians counting whole turns, twist in a cone, or a gear's
        sum of turns); 0 for what the joint does not have."""
        var k = self._checked_joint(id, "joint_coordinates")
        return self.joints[k].coordinates(self._joint_body(self.joints[k].a), self._joint_body(self.joints[k].b))

    def joint_reaction(self, id: JointId) raises -> Tuple[Self.V, Self.B]:
        """Force and torque the joint put on its body b, averaged over the
        last step. Bodies that sleep keep the last value."""
        var k = self._checked_joint(id, "joint_reaction")
        var inv = Real(1) / self._last_joint_dt
        return (self.joints[k].total * inv, self.joints[k].total_turn * inv)

    def joint_error(self, id: JointId) raises -> Real:
        """How far apart the two points are that the joint holds together, in
        metres (LINK_LENGTH: how far beyond its limits)."""
        var k = self._checked_joint(id, "joint_error")
        return self.joints[k].error(self._joint_body(self.joints[k].a), self._joint_body(self.joints[k].b))

    def joint_turn_error(self, id: JointId) raises -> Real:
        """How far the bodies are turned from what the joint holds, limits
        included, in radians."""
        var k = self._checked_joint(id, "joint_turn_error")
        return self.joints[k].turn_error(self._joint_body(self.joints[k].a), self._joint_body(self.joints[k].b))

    @always_inline
    def _joint_body(self, i: Int) -> JointBody[Self.D]:
        var im = vsplat[Self.D](self.inv_m[i])
        if self._locks and self.locked[i]:
            im = im * self.free_lin[i]
        return JointBody[Self.D](self.c[i], self.q[i], self.v[i], self.w[i], im, self.inv_i[i])

    @always_inline
    def _take_joint_body(mut self, i: Int, b: JointBody[Self.D]):
        if self.motion[i] == Motion.dynamic:
            self.v[i] = b.v
            self.w[i] = b.w

    def _begin_joints(mut self):
        """Before `_collide`: a body joined to one that moves is awake too."""
        if len(self.joints) == 0:
            return
        self.broken_joints.clear()
        var again = True
        while again:
            again = False
            for k in range(len(self.joints)):
                if not self.joints[k].alive:
                    continue
                var a = self.joints[k].a
                var b = self.joints[k].b
                if self._asleep(a) and self._pulls(b):
                    self._wake(a)
                    again = True
                elif self._asleep(b) and self._pulls(a):
                    self._wake(b)
                    again = True

    @always_inline
    def _asleep(self, i: Int) -> Bool:
        return self.motion[i] == Motion.dynamic and not self.awake[i]

    @always_inline
    def _pulls(self, i: Int) -> Bool:
        """Does body `i` move, or was it put elsewhere since the last step?"""
        return self._moves(i) or (self._at[i] == Place.static and not self._shape_fits(i))

    def _prepare_joints(mut self, dt: Real, h: Real):
        if len(self.joints) == 0:
            return
        # the locked parts are stiffer than contacts, as in Box2D v3
        self._hold = Soft.make(min(self.joint_hertz, Real(0.25) * Real(self.substeps) / dt), self.joint_zeta, h)
        for k in range(len(self.joints)):
            var on = self.joints[k].alive and (self._moves(self.joints[k].a) or self._moves(self.joints[k].b))
            self.joints[k].active = on
            if on:
                self.joints[k].total = Self.V(0)
                self.joints[k].total_turn = Self.B(0)
                self.joints[k].look(self._joint_body(self.joints[k].a), self._joint_body(self.joints[k].b))
                if not self.joints[k].usable():
                    self.joints[k].forget()

    def _warm_start_joints(mut self):
        for k in range(len(self.joints)):
            if self.joints[k].active:
                var a = self._joint_body(self.joints[k].a)
                var b = self._joint_body(self.joints[k].b)
                self.joints[k].warm_start(a, b)
                self._take_joint_body(self.joints[k].a, a)
                self._take_joint_body(self.joints[k].b, b)

    def _solve_joints(mut self, h: Real, use_bias: Bool):
        for k in range(len(self.joints)):
            if self.joints[k].active:
                var a = self._joint_body(self.joints[k].a)
                var b = self._joint_body(self.joints[k].b)
                self.joints[k].solve(a, b, h, self._hold, use_bias, self.joint_max_push)
                self._take_joint_body(self.joints[k].a, a)
                self._take_joint_body(self.joints[k].b, b)
                if not use_bias:
                    self.joints[k].book(a, b)

    def _finish_joints(mut self, dt: Real):
        """Breaks overloaded joints. Those at rest keep their force."""
        if len(self.joints) == 0:
            return
        var longer = dt / self._last_joint_dt
        self._last_joint_dt = dt
        for k in range(len(self.joints)):
            if not self.joints[k].active:
                if longer != 1:
                    self.joints[k].total = self.joints[k].total * longer
                    self.joints[k].total_turn = self.joints[k].total_turn * longer
                continue
            var f = vlen[Self.D](self.joints[k].total)
            var t = ang_speed[Self.D](self.joints[k].total_turn)
            if f > self.joints[k].break_force * dt or t > self.joints[k].break_torque * dt:
                self.broken_joints.append(JointId(k, self.joints[k].gen))
                self._drop_joint(k)

    def overlaps(self, placed: Self.S, ignore: Int = -1) -> Bool:
        """Does a shape given in world coordinates penetrate a live body
        (slot `ignore` excepted)? Touching within the linear slop is not an
        overlap."""
        var b = shape_bounds[Self.D](placed)
        for i in range(len(self.alive)):
            if not self.alive[i] or i == ignore or self.sensor[i]:
                continue
            var o = shape_bounds[Self.D](self.world_shape[i])
            var apart = False
            comptime for ax in range(Self.D):
                apart = apart or o[0][ax] > b[1][ax] or o[1][ax] < b[0][ax]
            if apart:
                continue
            var m = shape_collide[Self.D](placed, self.world_shape[i], Real(0))
            for k in range(man_count[Self.D](m)):
                if man_sep[Self.D](m, k) < -LINEAR_SLOP:
                    return True
        return False

    def set_tiles(mut self, var grid: TileGrid2):
        """The tiles bodies meet from now on; everything wakes."""
        comptime assert Self.D == 2, "the tile grid is 2D only so far"
        self.tiles = grid^
        self._new_map = True
        self._wake_all()

    def set_tile(mut self, x: Int, y: Int, kind: Tile) raises:
        """Changes one cell and wakes what touches its square. A write to
        `tiles` itself wakes nobody."""
        comptime assert Self.D == 2, "the tile grid is 2D only so far"
        if self.tiles.get(x, y) == kind and x >= 0 and y >= 0 and x < self.tiles.width and y < self.tiles.height:
            return
        self.tiles.set(x, y, kind)
        var h = self.tiles.cell * Real(0.5)
        var middle = self.tiles.origin + Vec2(Real(x) + Real(0.5), Real(y) + Real(0.5)) * self.tiles.cell
        self._new_squares.append(AABB[2](middle - h, middle + h))
        var square = shape_place[2](Poly2.box(h, h), middle, Rot2.identity())
        var near = List[Int]()
        self._sleepers_at(rebind[Self.S](square), -1, False, near)
        for k in range(len(near)):
            self._wake(near[k])

    # ------------------------------------------------------------------
    # step

    def step(mut self, dt: Real):
        if not (dt > 0):
            return
        self._tally = self.events_on
        self._begin_joints()
        self._collide(dt)
        var h = dt / Real(self.substeps)
        var inv_h = Real(1) / h
        var hz = min(self.contact_hertz, Real(0.25) * Real(self.substeps) / dt)
        var soft = Soft.make(hz, self.contact_zeta, h)
        var static_soft = Soft.make(Real(2) * hz, self.contact_zeta, h)
        self._prepare()
        self._prepare_joints(dt, h)
        for k in range(self.substeps):
            if k > 0:
                self._find_again(h)
            self._integrate_velocities(h, dt if k == 0 else 0)
            self._warm_start()
            self._warm_start_joints()
            self._solve_joints(h, True)
            self._solve(inv_h, soft, static_soft, True)
            self._integrate_positions(h)
            self._solve_joints(h, False)
            self._solve(inv_h, soft, static_soft, False)
            self._book_impulses()
        self._restitution()
        _ = self._limit_gain()
        self._finish_joints(dt)
        self._finalize(dt)
        if self.events_on:
            var touches = self._touches(dt)
            var n = len(self.alive)
            var over = List[Vec3](length=n, fill=Vec3(0, 0, 0, 0))
            var gives = List[Bool](length=n, fill=False)
            for i in range(n):
                gives[i] = self.motion[i] == Motion.dynamic
                over[i] = as_vec3[Self.D](self.over[i] * dt)
            take_out(touches, over, gives, as_vec3[Self.D](self.gravity))
            self._last = self._log.advance(touches, dt, self.events)
            self._last_dt = dt
        else:
            self.events.clear()
            self._drop_moved()
        self.step_count += 1

    def _drop_moved(mut self):
        """A step without `events_on`: of what touched when they were last on,
        only the pairs at rest are still known to."""
        if len(self._last) == 0:
            return
        var kept = List[Touch](capacity=len(self._last))
        for k in range(len(self._last)):
            if self._rest_together(self._last[k]):
                kept.append(self._last[k])
        self._last = kept^

    def _rest_together(self, t: Touch) -> Bool:
        return not (t.a >= 0 and self._moves(t.a)) and not (t.b >= 0 and self._moves(t.b))

    def _book_impulses(mut self):
        """After a substep: its impulses are what each point holds now."""
        if not self._tally:
            return
        for p in range(len(self.points)):
            self.points[p].total += self.points[p].normal_impulse
            self.points[p].total_t += self.points[p].tangent_impulse

    def _touches(self, dt: Real) -> List[Touch]:
        """What touches after this step of `dt`. A contact row counts when it
        pushed or the shapes met; one that is only near counts for a pair that
        touched before, so a body that rocks on its corners does not end and
        begin all the time. A pair at rest has no rows: it goes on touching
        with the force it had when it came to rest. As the solver had them:
        the caller takes the scaled masses out (`take_out`)."""
        var out = self._sensed.copy()
        for k in range(len(self.contacts)):
            var ct = self.contacts[k]
            if ct.count == 0:
                continue
            var t = Touch(ct.a, ct.b, max(ct.cell, 0), sensor=False, sure=False)
            var best = ct.first
            var gap = Real.max
            var push = Self.V(0)
            for p in range(ct.first, ct.first + ct.count):
                var sp = self.points[p]
                t.impulse += sp.total
                t.approach = max(t.approach, -sp.rel_vel)
                gap = min(gap, sp.adjusted_sep + vdot[Self.D](sp.rb - sp.ra, ct.normal))
                push = push + self._push_of(ct, sp)
                if sp.total > self.points[best].total:
                    best = p
            if ct.again >= 0:
                t.impulse += self._again[ct.again].given
                push = push + self._again[ct.again].push
            t.sure = t.impulse > 0 or gap <= 0
            if not t.sure and gap > SPECULATIVE:
                continue
            var sp = self.points[best]
            var va = self._vel(ct.a)
            var vb = self._vel(ct.b)
            var dv = (vb[0] + ang_cross[Self.D](vb[1], sp.rb)) - (va[0] + ang_cross[Self.D](va[1], sp.ra))
            var from_a = self.c0[ct.a] if ct.a >= 0 else self.c0[ct.b]
            if ct.again >= 0:
                from_a = self._again[ct.again].ca
            t.point = as_vec3[Self.D](from_a + (sp.ra if ct.a >= 0 else sp.rb))
            t.normal = as_vec3[Self.D](ct.normal)
            t.tvel = as_vec3[Self.D](dv - ct.normal * vdot[Self.D](dv, ct.normal))
            t.push = as_vec3[Self.D](push)
            out.append(t)
        var longer = dt / self._last_dt
        for k in range(len(self._last)):
            var t = self._last[k]
            if t.sensor or not self._rest_together(t) or self._was_solved(t):
                continue
            t.put_back()
            t.impulse *= longer
            t.push = t.push * longer
            t.approach = 0
            t.tvel = Vec3(0, 0, 0, 0)
            out.append(t)
        return out^

    def _was_solved(self, t: Touch) -> Bool:
        """The pair fell asleep in this very step: it still has its rows."""
        return (t.a >= 0 and self.motion[t.a] == Motion.dynamic and self._slept_now(t.a)) or (
            t.b >= 0 and self.motion[t.b] == Motion.dynamic and self._slept_now(t.b)
        )

    def _slept_now(self, i: Int) -> Bool:
        return self.island[i] >> 32 == self.step_count

    # -- bodies at rest and bodies that move

    @always_inline
    def _moves(self, i: Int) -> Bool:
        """Does a step compute body `i`? An awake dynamic body, and a
        kinematic one with a velocity (NaN is one: `_finalize` takes it
        away). A kinematic body without one is held like a static body."""
        if self.motion[i] == Motion.dynamic:
            return self.awake[i]
        return self.motion[i] == Motion.kinematic and not self._still(i)

    @always_inline
    def _still(self, i: Int) -> Bool:
        return self.v[i] == Self.V(0) and self.w[i] == Self.B(0)

    def _lift(mut self, i: Int):
        """Takes body `i` out of its tree; the next step places it anew."""
        if self._at[i] == Place.static:
            self._statics.remove(self._leaf[i])
            self._at[i] = Place.nowhere
        elif self._at[i] == Place.sleep:
            self._sleepers.remove(self._leaf[i])
            self._at[i] = Place.nowhere

    def _lift_woken(mut self, first: Int):
        """Takes those of `_active[first:]` that slept out of the sleepers'
        tree: at once where none stays in it, else one by one."""
        var n = 0
        for k in range(first, len(self._active)):
            n += Int(self._at[self._active[k]] == Place.sleep)
        if n > 0 and n == len(self._sleepers):
            self._sleepers.clear()
        for k in range(first, len(self._active) if n > 0 else first):
            var i = self._active[k]
            if self._at[i] == Place.sleep:
                if len(self._sleepers) > 0:
                    self._sleepers.remove(self._leaf[i])
                self._at[i] = Place.nowhere

    def _leave_ring(mut self, i: Int):
        var p = self._prev[i]
        var n = self._next[i]
        self._next[p] = n
        self._prev[n] = p
        self._next[i] = i
        self._prev[i] = i

    def _bound(mut self, i: Int, dt: Real):
        """World shape of body `i` and the bounds it can reach in a tick. Where
        something about it is not finite the bounds are empty: it meets
        nothing, and `_finalize` puts it back. (A ball at NaN touched every
        body, and turned the spin of the static ones into NaN for good.)"""
        if not self._shape_fits(i):
            self._refresh_shape(i)
        var b = shape_bounds[Self.D](self.world_shape[i])
        var lo = b[0]
        var hi = b[1]
        var ok = self._finite_pose(i)
        self.turn[i] = 0
        self.way[i] = Self.V(0)
        if self._moves(i):
            self.turn[i] = self._turn_reach(i, b, dt)
            ok = ok and vfinite[Self.D](self.v[i]) and ang_finite[Self.D](self.w[i])
            var d = self.v[i] * dt
            self.way[i] = d
            lo = min(lo, lo + d)
            hi = max(hi, hi + d)
        var m = vsplat[Self.D](SPECULATIVE + self.turn[i])
        lo = lo - m
        hi = hi + m
        if not ok or not vfinite[Self.D](lo) or not vfinite[Self.D](hi):
            lo = vsplat[Self.D](Real.max)
            hi = vsplat[Self.D](-Real.max)
        self.lo[i] = lo
        self.hi[i] = hi

    def _place(mut self, i: Int):
        """Puts resting body `i` into its tree where it is now, unless its
        bounds are not finite."""
        self._lift(i)
        self._at[i] = Place.nowhere
        self._bound(i, 0)
        if self.lo[i][0] > self.hi[i][0]:
            return
        if self.motion[i] == Motion.dynamic:
            self._leaf[i] = self._sleepers.insert(i, self._box(i))
            self._at[i] = Place.sleep
        else:
            self._leaf[i] = self._statics.insert(i, self._box(i))
            self._at[i] = Place.static

    def _shift(mut self, i: Int, d: Self.V):
        """Body `i` and all it touches move by `d`, which wakes nobody."""
        var at = self._at[i]
        var fits = self._shape_fits(i)
        self.c[i] = self.c[i] + d
        self.c0[i] = self.c[i]
        self._refresh_shape(i)
        if fits and (at == Place.static or at == Place.sleep) and not self._moves(i):
            self._place(i)

    def _shift_map(mut self, d: Vec2):
        """The tile map moves by `d`, and the changes to it that the next step
        looks at with it. Wakes nobody."""
        self.tiles.origin = self.tiles.origin + d
        for k in range(len(self._new_squares)):
            var b = self._new_squares[k]
            self._new_squares[k] = AABB[2](b.min + d, b.max + d)

    def _settle(mut self, dt: Real):
        """Parts the bodies into those that this step computes (`_active`) and
        those at rest, which are in their trees already unless something put
        them elsewhere since the last step. What that must wake is noted for
        `_rouse`: what touches the place a static body left, or the one it
        came to, and a sleeping body whose pose or velocity was written."""
        self._active.clear()
        self._zones.clear()
        self._places.clear()
        self._nudged.clear()
        for k in range(len(self._dozed)):
            # not in `_finalize`: `_touches` needs where that step began
            var i = self._dozed[k]
            self.c0[i] = self._shape_c[i]
            self.q0[i] = self._shape_q[i]
        self._dozed.clear()
        if self.gravity != self._last_gravity:
            self._last_gravity = self.gravity
            self._wake_all()
        var kept = 0
        for k in range(len(self.order)):
            var i = self.order[k]
            if self._at[i] == Place.move and self._moves(i):
                self.order[kept] = i
                kept += 1
        self.order.shrink(kept)
        for i in range(len(self.alive)):
            if not self.alive[i]:
                continue
            var fits = self._shape_fits(i)
            if not fits and self._at[i] == Place.static:
                self._note_place(i)
            if self._moves(i):
                self._active.append(i)
                self._bound(i, dt)
                continue
            if self.motion[i] == Motion.dynamic:
                if not fits or not self._still(i):
                    self._nudged.append(i)
                    continue
                if self._at[i] != Place.sleep:
                    self._place(i)
            elif not fits or self._at[i] != Place.static:
                if self.motion[i] == Motion.kinematic and not self._finite_pose(i):
                    self._active.append(i)  # `_finalize` puts it back
                    self._bound(i, dt)
                    continue
                var came = not fits or self._at[i] == Place.nowhere
                self._place(i)
                self.c0[i] = self.c[i]
                self.q0[i] = self.q[i]
                if came and self._at[i] == Place.static:
                    self._note_place(i)
            if self._sensors and self.sensor[i]:
                self._zones.append(i)
        self._lift_woken(0)

    def _finite_pose(self, i: Int) -> Bool:
        return vfinite[Self.D](self.c[i]) and rot_finite[Self.D](self.q[i])

    def _note_place(mut self, i: Int):
        if (len(self._sleepers) > 0 or self._outside) and not self.sensor[i]:
            self._places.append(_Place[Self.D](i, self.world_shape[i]))

    def _resting(mut self, tree: Place, box: AABB[Self.D], mut out: List[Int]):
        """The static or the sleeping bodies whose bounds overlap `box`, in no
        particular order."""
        out.clear()
        if not self.broadphase:
            for j in range(len(self.alive)):
                if self._at[j] == tree and box.overlaps(self._box(j)):
                    out.append(j)
            self.pair_tests += len(self.alive)
        elif tree == Place.static:
            self.pair_tests += self._statics.query_region(box, out)
        else:
            self.pair_tests += self._sleepers.query_region(box, out)

    def _sleepers_at(mut self, shape: Self.S, body: Int, filtered: Bool, mut out: List[Int]):
        """The sleeping bodies that touch `shape`, the place that `body` has
        or had; `filtered`: only those it does not pass through."""
        var near = List[Int]()
        out.clear()
        if len(self._sleepers) == 0:
            return
        var b = shape_bounds[Self.D](shape)
        var m = vsplat[Self.D](SPECULATIVE)
        self._resting(Place.sleep, AABB[Self.D](b[0] - m, b[1] + m), near)
        for k in range(len(near)):
            var j = near[k]
            if j == body or self.awake[j] or self.sensor[j] or (filtered and self._pass_each_other(body, j)):
                continue
            if man_count[Self.D](shape_collide[Self.D](shape, self.world_shape[j], SPECULATIVE)) > 0:
                out.append(j)

    def _rise(mut self, j: Int, dt: Real):
        """Wakes the island of sleeping body `j` for this step."""
        if self.awake[j]:
            return
        var first = len(self._active)
        var m = j
        while True:
            if not self.awake[m]:
                self._active.append(m)
            m = self._next[m]
            if m == j:
                break
        self._wake(j)
        self._lift_woken(first)
        for w in range(first, len(self._active)):
            self._bound(self._active[w], dt)

    def _rouse(mut self, dt: Real):
        """Wakes the sleeping islands that were written to, those that touch a
        place noted by `_settle`, those that an active body touches or reaches
        within this tick, and the ones that all these touch in turn."""
        if len(self._sleepers) == 0 and len(self._nudged) == 0:
            return
        var near = List[Int]()
        var were = len(self._active)
        self._rouse_noted(dt, near)
        var k = 0
        while k < len(self._active):
            self._look_around(self._active[k], dt, near)  # those that rise look around too
            k += 1
        if len(self._active) > were:
            sort(self._active)

    def _rouse_noted(mut self, dt: Real, mut near: List[Int]):
        """Wakes the islands that `_settle` noted."""
        for k in range(len(self._nudged)):
            self._rise(self._nudged[k], dt)
        for k in range(len(self._places)):
            var p = self._places[k]
            self._sleepers_at(p.shape, p.body, True, near)
            for q in range(len(near)):
                self._rise(near[q], dt)

    def _look_around(mut self, i: Int, dt: Real, mut near: List[Int]):
        """Wakes the islands that active body `i` touches or reaches within
        this tick."""
        if self.sensor[i]:
            return
        self._resting(Place.sleep, self._box(i), near)
        for q in range(len(near)):
            var j = near[q]
            if self.awake[j] or self.sensor[j] or not self._pair_ok(i, j) or not self._reaches(min(i, j), max(i, j), dt):
                continue
            self._rise(j, dt)

    def _reaches(self, a: Int, b: Int, dt: Real) -> Bool:
        """Do two bodies touch now, or within this tick? (A body at 40 m/s
        went through a sleeping box 0.5 m thick when only the first counted:
        `test_dim_extreme` 9.)"""
        comptime if Self.D == 3:
            if shape_is_ground[Self.D](self.world_shape[a]) or shape_is_ground[Self.D](self.world_shape[b]):
                return self._reaches_ground(a, b, dt)
        var m = shape_collide[Self.D](self.world_shape[a], self.world_shape[b], self._speculative(a, b, dt))
        var mc = man_count[Self.D](m)
        if mc == 0 or self._passes(a, b, m, dt) or self._passes(b, a, m, dt):
            return False
        if (self.one_way[a] or self.one_way[b]) and not self._one_way_ok(a, b, m):
            return False
        var closing = min(vdot[Self.D](man_normal[Self.D](m), self.v[b] - self.v[a]), Real(0)) * dt
        for k in range(mc):
            if man_sep[Self.D](m, k) + closing < LINEAR_SLOP:
                return True
        return False

    def _reaches_ground(self, a: Int, b: Int, dt: Real) -> Bool:
        var g = a if shape_is_ground[Self.D](self.world_shape[a]) else b
        var i = b if g == a else a
        var w = GroundTouch()
        touch_ground(rebind[Shape3](self.world_shape[i]), rebind[Shape3](self.world_shape[g]), self._speculative(a, b, dt), w)
        for m in w.out:
            var closing = min(vdot[Self.D](rebind[Self.V](m.normal), self.v[i] - self.v[g]), Real(0)) * dt
            for k in range(m.count):
                if closing - m.depths[k] < LINEAR_SLOP:
                    return True
        return False

    def _meet_ground(mut self, a: Int, b: Int, dt: Real):
        """A contact per normal, all with the pair's key."""
        var g = a if shape_is_ground[Self.D](self.world_shape[a]) else b
        var i = b if g == a else a
        touch_ground(rebind[Shape3](self.world_shape[i]), rebind[Shape3](self.world_shape[g]), self._speculative(a, b, dt), self._touch)
        for k in range(len(self._touch.out)):
            var m = self._touch.out[k]
            if g == b:
                m.normal = -m.normal
            var man = rebind[Self.M](m)
            if (self.one_way[a] or self.one_way[b]) and not self._one_way_ok(a, b, man):
                continue
            self._add_contact(a, b, -1, (a << 32) | (b + 1), man)

    # -- pairs

    @always_inline
    def _key(self, i: Int) -> _Key:
        return _Key(self.lo[i][0], i)

    @always_inline
    def _box(self, i: Int) -> AABB[Self.D]:
        return AABB[Self.D](self.lo[i], self.hi[i])

    def _sort_order(mut self):
        """Sorts `order`: last tick's bodies are nearly sorted, the new ones
        are sorted on their own and merged in."""
        var fresh = List[_Key]()
        for k in range(len(self._active)):
            var i = self._active[k]
            if self._at[i] != Place.move:
                self._lift(i)
                self._at[i] = Place.move
                fresh.append(self._key(i))
        var old = len(self.order)
        for k in range(1, old):
            var slot = self.order[k]
            var key = self._key(slot)
            var j = k - 1
            while j >= 0 and key.before(self._key(self.order[j])):
                self.order[j + 1] = self.order[j]
                j -= 1
            self.order[j + 1] = slot
        if len(fresh) == 0:
            return
        sort(fresh, _cmp_key)
        self.order.resize(old + len(fresh), 0)
        var a = old - 1
        var b = len(fresh) - 1
        while b >= 0:
            if a >= 0 and fresh[b].before(self._key(self.order[a])):
                self.order[a + b + 1] = self.order[a]
                a -= 1
            else:
                self.order[a + b + 1] = fresh[b].slot
                b -= 1

    @always_inline
    def _link(mut self, i: Int, partner: Int):
        var k = len(self._links)
        self._links.append(_Link(partner, -1))
        if self._head[i] < 0:
            self._head[i] = k
        else:
            self._links[self._tail[i]].next = k
        self._tail[i] = k

    @always_inline
    def _meet_links(mut self, i: Int, until: _Key, dt: Real):
        """Contacts of body `i` with its linked partners that come before
        `until` in the sweep."""
        while self._head[i] >= 0:
            var l = self._links[self._head[i]]
            if not self._key(l.partner).before(until):
                return
            self._head[i] = l.next
            self._meet(i, l.partner, dt)

    def _last_corners(self, a: Int, b: Int) -> Optional[LastCorners]:
        """Last tick's four points of two boxes, where they are on body `a` now."""
        var sa = rebind[Shape3](self.world_shape[a])
        if sa.kind != ShapeKind.box or rebind[Shape3](self.world_shape[b]).kind != ShapeKind.box:
            return None
        var was = self.prev_index.get((a << 32) | (b + 1), -1)
        if was < 0 or self.prev_contacts[was].count != 4:
            return None
        var at = Array[Vec3, 4](fill=Vec3(0, 0, 0, 0))
        var q = rebind[Quat](self.q[a])
        for k in range(4):
            at[k] = sa.c + q.rotate(self.prev_points[self.prev_contacts[was].first + k].anchor())
        return LastCorners(at)

    @always_inline
    def _meet(mut self, i: Int, j: Int, dt: Real):
        var a = min(i, j)
        var b = max(i, j)
        comptime if Self.D == 3:
            if shape_is_ground[Self.D](self.world_shape[a]) or shape_is_ground[Self.D](self.world_shape[b]):
                self._meet_ground(a, b, dt)
                return
        var m: Self.M
        comptime if Self.D == 3:
            m = rebind[Self.M](collide3(rebind[Shape3](self.world_shape[a]), rebind[Shape3](self.world_shape[b]), self._speculative(a, b, dt), self._last_corners(a, b)))
        else:
            m = shape_collide[Self.D](self.world_shape[a], self.world_shape[b], self._speculative(a, b, dt))
        var again = self._turns_through(a, b)
        if man_count[Self.D](m) == 0 or self._passes(a, b, m, dt) or self._passes(b, a, m, dt):
            return
        if (self.one_way[a] or self.one_way[b]) and not self._one_way_ok(a, b, m):
            return
        self._add_contact(a, b, -1, (a << 32) | (b + 1), m)
        if again:
            var k = len(self.contacts) - 1
            while len(self.points) < self.contacts[k].first + MANIFOLD_MAX:  # it may get more points
                self.points.append(SolverPoint[Self.D](Self.V(0), Self.V(0), 0, 0))
            self.contacts[k].again = len(self._again)
            self._again_at[self.contacts[k].key] = len(self._again)
            self._again.append(_Again[Self.D](k, self.c[a], self.q[a], self.c[b], self.q[b], self._gap(m), self._end(a), self._end(b), False, 0, Self.V(0)))

    def _turns_through(self, a: Int, b: Int) -> Bool:
        """Can the turn of one of two free bodies bring its side nearer to the
        other in this tick by more than half the thickness of the thinner one?
        The points and the normal that they have where the tick begins are then
        wrong before it ends: a board that turned on a plate 1 cm thick went
        into it (#481)."""
        if not self.continuous or self.motion[a] != Motion.dynamic or self.motion[b] != Motion.dynamic or self.one_way[a] or self.one_way[b]:
            return False
        var thin = min(shape_inner_radius[Self.D](self.shape[a], self.local_center[a]), shape_inner_radius[Self.D](self.shape[b], self.local_center[b]))
        return self._turn_change(a, thin) or self._turn_change(b, thin)

    def _turn_change(self, i: Int, thin: Real) -> Bool:
        return self.turn[i] > thin and shape_turn_change[Self.D](self.shape[i], self.local_center[i]) > thin

    def _gap(self, m: Self.M) -> Real:
        """Two shapes with this manifold are at least this far apart. The points
        are cut to the face of one of them, so a corner beside it can be a
        little nearer than they are."""
        var least = man_sep[Self.D](m, 0)
        for p in range(1, man_count[Self.D](m)):
            least = min(least, man_sep[Self.D](m, p))
        return least * Real(0.7)

    def _end(self, i: Int) -> Real:
        """How far from the centre of body i its farthest point is that goes
        round when it turns."""
        var b = shape_bounds[Self.D](self.world_shape[i])
        return shape_core_reach[Self.D](self.shape[i], vlen[Self.D](max(b[1] - self.c[i], self.c[i] - b[0])))

    def _find_again(mut self, h: Real):
        """Before every substep but the first: the contacts in `_again` where
        the bodies are now. A point keeps the impulses of the one it was. A
        contact that took an impact it has to give back keeps its points, for
        `_rebound`. Two bodies that cannot meet in this substep have none."""
        for f in range(len(self._again)):
            var k = self._again[f].contact
            var ct = self.contacts[k]
            var a = ct.a
            var b = ct.b
            var bounces = False
            if ct.restitution != 0:
                for p in range(ct.first, ct.first + ct.count):
                    ref sp = self.points[p]
                    bounces = bounces or (sp.rel_vel <= -self.restitution_threshold and sp.max_normal_impulse > 0)
            if bounces:
                continue
            var was = self._again[f]
            var near = SPECULATIVE + vlen[Self.D](self.v[b] - self.v[a]) * h
            near += min(ang_speed[Self.D](self.w[a]) * h, Real(1)) * was.end_a + min(ang_speed[Self.D](self.w[b]) * h, Real(1)) * was.end_b
            var moved = vlen[Self.D]((self.c[b] - was.cb) - (self.c[a] - was.ca))
            moved += rot_chord[Self.D](was.qa, self.q[a]) * was.end_a + rot_chord[Self.D](was.qb, self.q[b]) * was.end_b
            if was.gap - moved > near:
                self._out_of_reach(ct)
                continue
            var m = shape_collide[Self.D](
                shape_place[Self.D](self.shape[a], self._origin(a), self.q[a]),
                shape_place[Self.D](self.shape[b], self._origin(b), self.q[b]),
                self._speculative(a, b, h),
            )
            var count = man_count[Self.D](m)
            if count == 0:
                self._out_of_reach(ct)
                continue
            var n = man_normal[Self.D](m)
            if ct.count > 0 and vdot[Self.D](n, ct.normal) < SAME_SIDE:
                self._again[f].jumped = True
            self._again[f].ca = self.c[a]
            self._again[f].qa = self.q[a]
            self._again[f].cb = self.c[b]
            self._again[f].qb = self.q[b]
            self._again[f].gap = self._gap(m)
            self._was.clear()
            for p in range(ct.first, ct.first + ct.count):
                var sp = self.points[p]
                self._was.append(sp)
                if self._tally:
                    self._again[f].given += sp.total
                    self._again[f].push += self._push_of(ct, sp)
            ct.normal = n
            ct.count = count
            self.contacts[k] = ct
            for p in range(count):
                var pt = man_point[Self.D](m, p)
                var ra = pt - self.c[a]
                var rb = pt - self.c[b]
                var sp = SolverPoint[Self.D](ra, rb, man_sep[Self.D](m, p) - vdot[Self.D](rb - ra, n), man_id[Self.D](m, p))
                comptime if Self.D != 2:
                    sp.on_a = rebind[Self.V](rebind[Quat](self.q[a]).conjugate().rotate(rebind[Vec3](ra)))
                self.points[ct.first + p] = sp
            var one = self._same_points(ct)
            var va = self._vel(a)
            var vb = self._vel(b)
            for p in range(count):
                var sp = self.points[ct.first + p]
                self._weigh(ct, sp)
                sp.rel_vel = vdot[Self.D](n, (vb[0] + ang_cross[Self.D](vb[1], sp.rb)) - (va[0] + ang_cross[Self.D](va[1], sp.ra)))
                if one[p] >= 0:
                    ref o = self._was[Int(one[p])]
                    sp.normal_impulse = o.normal_impulse
                    sp.tangent_impulse = o.tangent_impulse
                    sp.max_normal_impulse = o.max_normal_impulse
                    sp.stick = o.stick
                    if o.max_normal_impulse > 0:
                        sp.rel_vel = o.rel_vel
                self.points[ct.first + p] = sp
            for q in range(len(self._was)):
                # `_limit_gain` asks which pairs pushed in this tick
                self.points[ct.first].max_normal_impulse = max(self.points[ct.first].max_normal_impulse, self._was[q].max_normal_impulse)

    def _out_of_reach(mut self, ct: Contact[Self.D]):
        """The points of a contact push no more in this substep. What they
        pushed with in this tick stays known to `_touches`."""
        for p in range(ct.first, ct.first + ct.count):
            self.points[p].adjusted_sep = OUT_OF_REACH
            self.points[p].normal_impulse = 0
            self.points[p].tangent_impulse = TT[Self.D](0)

    @always_inline
    def _push_of(self, ct: Contact[Self.D], sp: SolverPoint[Self.D]) -> Self.V:
        """What a point gave body B so far in this tick, friction too."""
        var push = ct.normal * sp.total
        comptime for ti in range(Self.D - 1):
            push = push + tangent[Self.D](ct.normal, ti) * sp.total_t[ti]
        return push

    def _same_points(self, ct: Contact[Self.D]) -> SIMD[DType.int32, MANIFOLD_MAX]:
        """For each point of `ct` the one of `_was` that it was, -1 for none."""
        var out = SIMD[DType.int32, MANIFOLD_MAX](-1)
        comptime if Self.D == 2:
            for p in range(ct.count):
                for q in range(len(self._was)):
                    if self._was[q].id == self.points[ct.first + p].id:
                        out[p] = Int32(q)
        else:
            out = match_points(self.points, ct.first, ct.count, self._was, 0, len(self._was))
        return out

    @always_inline
    def _weigh(self, ct: Contact[Self.D], mut sp: SolverPoint[Self.D]):
        """The effective masses of a point along the normal and the tangents."""
        var a = ct.a
        var b = ct.b
        var ma = self._im(a)
        var ia = self._ii(a)
        var mb = self._im(b)
        var ib = self._ii(b)
        var n = ct.normal
        var sa = self._cs(a) if a >= 0 else Real(1)
        var sb = self._cs(b) if b >= 0 else Real(1)
        var kn = self._im_along(a, ma, n) + self._im_along(b, mb, n) + inv_i_quad[Self.D](ia, wedge[Self.D](sp.ra, n)) * sa + inv_i_quad[Self.D](ib, wedge[Self.D](sp.rb, n)) * sb
        sp.normal_mass = Real(1) / kn if kn > 0 else Real(0)
        comptime for ti in range(Self.D - 1):
            var t = tangent[Self.D](n, ti)
            var kt = self._im_along(a, ma, t) + self._im_along(b, mb, t) + inv_i_quad[Self.D](ia, wedge[Self.D](sp.ra, t)) * sa + inv_i_quad[Self.D](ib, wedge[Self.D](sp.rb, t)) * sb
            sp.tangent_mass[ti] = Real(1) / kt if kt > 0 else Real(0)

    def _find_pairs(mut self, dt: Real):
        """The contacts of the active bodies, in the order of one sweep over
        all bodies sorted by (low x, slot): by the first body of the pair,
        its tiles, then its partners. The result of the solver depends on
        this order; it does not depend on which bodies rest in a tree."""
        var near = List[Int]()
        var later = List[_Key]()
        var firsts = List[_Key]()  # static bodies that come before a partner
        self._links.clear()
        for k in range(len(self._fast_pairs)):
            self._fast_head[self._fast_pairs[k][0]] = -1
        self._fast_pairs.clear()
        for k in range(len(self.order) if len(self._statics) > 0 else 0):
            var i = self.order[k]
            if self.motion[i] != Motion.dynamic or self.sensor[i]:
                continue
            self._resting(Place.static, self._box(i), near)
            var own = self._key(i)
            later.clear()
            for q in range(len(near)):
                var j = near[q]
                if self.sensor[j] or not self._pair_ok(i, j):
                    continue
                var key = self._key(j)
                if own.before(key):
                    later.append(key)
                    continue
                if self._head[j] < 0:
                    firsts.append(key)
                self._link(j, i)
            if len(later) > 1:
                sort(later, _cmp_key)
            for q in range(len(later)):
                self._link(i, later[q].slot)
        sort(firsts, _cmp_key)
        var zones = List[_KeyPair]()
        var last = _Key(Real.max, 0)
        var f = 0
        var n = len(self.order)
        for oi in range(n):
            var i = self.order[oi]
            var own = self._key(i)
            var hx = self.hi[i][0]
            if own.x > hx:
                break  # empty bounds
            while f < len(firsts) and firsts[f].before(own):
                self._meet_links(firsts[f].slot, last, dt)
                f += 1
            comptime if Self.D == 2:
                if self.motion[i] == Motion.dynamic and not self.sensor[i]:
                    self._meet_tiles(i, dt)
            for oj in range(oi + 1, n):
                var j = self.order[oj]
                if self.lo[j][0] > hx:
                    break
                self.pair_tests += 1
                var apart = False
                comptime for ax in range(1, Self.D):
                    apart = apart or self.lo[j][ax] > self.hi[i][ax] or self.hi[j][ax] < self.lo[i][ax]
                if apart:
                    continue
                if self._sensors and (self.sensor[i] or self.sensor[j]):
                    if self._tally:
                        zones.append(_KeyPair(own, self._key(j)))
                    continue
                if not self._pair_ok(i, j):
                    continue
                if self._head[i] >= 0:
                    self._meet_links(i, self._key(j), dt)
                self._meet(i, j, dt)
                var apart_by = self.way[i] - self.way[j]
                if vdot[Self.D](apart_by, apart_by) > LINEAR_SLOP * LINEAR_SLOP:
                    self._fast_pair(i, j)
            self._meet_links(i, last, dt)
        if self._sensors and self._tally:
            self._sense_resting(zones)

    def _meet_tiles(mut self, i: Int, dt: Real):
        """The contacts of body `i` with the tile grid (2D only so far)."""
        if self.tiles.width <= 0 or self.tiles.height <= 0:
            return
        var c0 = self.tiles.cell_of(rebind[Vec2](self.lo[i]))
        var c1 = self.tiles.cell_of(rebind[Vec2](self.hi[i]))
        var spec = self._speculative(i, -1, dt)
        var one_way = self.drop_ticks[i] == 0
        for y in range(max(c0[1], 0), min(c1[1], self.tiles.height - 1) + 1):
            var depth = Real(-1)  # not looked up yet
            for x in range(max(c0[0], 0), min(c1[0], self.tiles.width - 1) + 1):
                if self.tiles.kinds[y * self.tiles.width + x] == Tile.empty:
                    continue
                if depth < 0:
                    depth = Real.max if one_way and self._stood_on_row(i, y, c0[0], c1[0]) else ONE_WAY_TOLERANCE
                var tm = collide_tile(self.tiles, x, y, rebind[Poly2](self.world_shape[i]), spec, one_way, depth)
                if tm.count > 0 and not circle_passes_tile(
                    self.tiles, x, y, rebind[Poly2](self.world_shape[i]), rebind[Vec2](self.c[i]), rebind[Vec2](self._on_the_way(i, dt)), tm,
                    rebind[Vec2](self.lo[i]), rebind[Vec2](self.hi[i]), spec, one_way, dt
                ):
                    var cell = y * self.tiles.width + x
                    self._add_contact(-1, i, cell, (i << 32) | _TILE_BIT | cell, rebind[Self.M](tm))

    def _stood_on_row(self, i: Int, y: Int, x0: Int, x1: Int) -> Bool:
        """Did a cell of row y, one-way or solid, hold body i up in the last
        tick? Then the body is above the row's one-way cells however deep it
        is in them now: the end of a long one that turns goes down more than
        `ONE_WAY_TOLERANCE` in a tick, and is not below them for that."""
        for x in range(max(x0, 0), min(x1, self.tiles.width - 1) + 1):
            var cell = y * self.tiles.width + x
            var kind = self.tiles.kinds[cell]
            if kind != Tile.one_way and kind != Tile.solid:
                continue
            var was = self.prev_index.get((i << 32) | _TILE_BIT | cell, -1)
            if was >= 0 and self.prev_contacts[was].normal[1] > Real(0.7):
                return True
        return False

    def _sense_resting(mut self, mut zones: List[_KeyPair]):
        """Sensor overlaps: adds the pairs with a body at rest to those of the
        sweep (`zones`) and looks at them in the sweep's order."""
        var near = List[Int]()
        for k in range(len(self._active) + len(self._zones)):
            var c = k - len(self._active)
            var i = self._zones[c] if c >= 0 else self._active[k]
            if c >= 0 and self._moves(i):
                continue  # woken in this step: it is in `_active` too
            for tree in [Place.static, Place.sleep]:
                self._resting(tree, self._box(i), near)
                for q in range(len(near)):
                    var j = near[q]
                    if not self.sensor[i] and not self.sensor[j]:
                        continue
                    if c >= 0 and (j == i or (self.sensor[j] and j < i)):
                        continue  # two resting sensors find each other
                    var a = self._key(i)
                    var b = self._key(j)
                    zones.append(_KeyPair(a, b) if a.before(b) else _KeyPair(b, a))
        sort(zones, _cmp_pair)
        for k in range(len(zones)):
            var i = zones[k].first.slot
            var j = zones[k].second.slot
            self._sense(min(i, j), max(i, j))

    def _sense(mut self, a: Int, b: Int):
        if not self._tally or (self.motion[a] == Motion.static and self.motion[b] == Motion.static):
            return
        if (self.category[a] & self.mask[b]) == 0 or (self.category[b] & self.mask[a]) == 0:
            return
        if man_count[Self.D](shape_collide[Self.D](self.world_shape[a], self.world_shape[b], Real(0))) > 0:
            self._sensed.append(Touch(a, b, 0, sensor=True))

    def _pair_ok(self, i: Int, j: Int) -> Bool:
        var mi = self.motion[i]
        var mj = self.motion[j]
        if mi != Motion.dynamic and mj != Motion.dynamic:
            return False
        if not self._moves(i) and not self._moves(j):
            return False
        if (self.category[i] & self.mask[j]) == 0 or (self.category[j] & self.mask[i]) == 0:
            return False
        if len(self._apart) > 0 and ((min(i, j) << 32) | max(i, j)) in self._apart:
            return False
        return True

    def _speculative(self, i: Int, j: Int, dt: Real) -> Real:
        var dv = self.v[j] - self.v[i] if j >= 0 else -self.v[i]
        return SPECULATIVE + vlen[Self.D](dv) * dt + self.turn[i] + (self.turn[j] if j >= 0 else 0)

    def _turn_reach(self, i: Int, b: Tuple[Self.V, Self.V], dt: Real) -> Real:
        """At most how far turning carries a point of body `i` in the tick. The
        round part of a shape does not go round with it."""
        var far = shape_core_reach[Self.D](self.shape[i], vlen[Self.D](max(b[1] - self.c[i], self.c[i] - b[0])))
        return min(ang_speed[Self.D](self.w[i]) * dt, Real(1)) * far

    def _on_the_way(self, i: Int, dt: Real) -> Self.V:
        """The mean velocity of body i in the tick when nothing touches it."""
        if self.motion[i] != Motion.dynamic:
            return self.v[i]
        var dv = self.gravity * self.gravity_scale[i] * (dt * Real(self.substeps + 1) / Real(2 * self.substeps)) + self.force[i] * (self.inv_m[i] * dt)
        if self._locks and self.locked[i]:
            dv = dv * self.free_lin[i]
        return self.v[i] + dv

    def _passes(self, i: Int, j: Int, m: Self.M, dt: Real) -> Bool:
        """Is body i a ball that goes by body j in this tick? A one-way
        body keeps its contact: of a row of them the next one does not hold
        what comes to its corner."""
        if self.one_way[j]:
            return False
        return ball_passes[Self.D](self.world_shape[i], self.c[i], self._on_the_way(i, dt), m, self.world_shape[j], self.c[j], self._on_the_way(j, dt), self.w[j], dt)

    def _one_way_ok(self, a: Int, b: Int, m: Self.M) -> Bool:
        var n = man_normal[Self.D](m)
        var up = n if self.one_way[a] else -n
        var other = b if self.one_way[a] else a
        if up[1] < Real(0.7) or self.drop_ticks[other] > 0:
            return False
        for k in range(man_count[Self.D](m)):
            if man_sep[Self.D](m, k) < -ONE_WAY_TOLERANCE:
                # it was above and turned in, as in `_stood_on_row`
                return ((min(a, b) << 32) | (max(a, b) + 1)) in self.prev_index
        return True

    def _add_contact(mut self, a: Int, b: Int, cell: Int, key: Int, m: Self.M):
        var fr_a = self.friction[a] if a >= 0 else self.tiles.friction
        var fr_b = self.friction[b] if b >= 0 else self.tiles.friction
        var re_a = self.restitution[a] if a >= 0 else self.tiles.restitution
        var re_b = self.restitution[b] if b >= 0 else self.tiles.restitution
        var static_pair = a < 0 or b < 0 or self.motion[a] != Motion.dynamic or self.motion[b] != Motion.dynamic
        var first = len(self.points)
        var n = man_normal[Self.D](m)
        var count = man_count[Self.D](m)
        for k in range(count):
            var pt = man_point[Self.D](m, k)
            var ca = self.c[a] if a >= 0 else pt
            var cb = self.c[b] if b >= 0 else pt
            var ra = pt - ca
            var rb = pt - cb
            self.points.append(
                SolverPoint[Self.D](ra, rb, man_sep[Self.D](m, k) - vdot[Self.D](rb - ra, n), man_id[Self.D](m, k))
            )
        var ct = Contact[Self.D](a, b, cell, key, n, first, count, sqrt(fr_a * fr_b), max(re_a, re_b), static_pair)
        ct.round = (a >= 0 and shape_is_round[Self.D](self.shape[a])) or (b >= 0 and shape_is_round[Self.D](self.shape[b]))
        if self._rich:
            var m = PairMaterial(self._material(a), self._material(b))
            ct.friction = m.friction
            ct.static_friction = m.static_friction
            ct.restitution = m.restitution
            ct.rolling = m.rolling
            ct.spinning = m.spinning
            ct.belt = self._belt_velocity(b) - self._belt_velocity(a)
        self.contacts.append(ct)

    def _collide(mut self, dt: Real):
        self._begin_collide(dt)
        self._rouse(dt)
        self._sort_order()
        self._find_pairs(dt)

    def _begin_collide(mut self, dt: Real):
        """Puts last tick's contacts aside and parts the bodies."""
        swap(self.prev_contacts, self.contacts)
        swap(self.prev_points, self.points)
        self.contacts.clear()
        self.points.clear()
        if len(self._again) > 0:
            self._again.clear()
            self._again_at.clear()
        self._sensed.clear()
        self.prev_index.clear()
        for k in reversed(range(len(self.prev_contacts))):  # the first of several with one key
            self.prev_index[self.prev_contacts[k].key] = k
        self.pair_tests = 0
        self._settle(dt)

    def _wake_all(mut self):
        for i in range(len(self.alive)):
            if self.alive[i] and self._asleep(i):
                self._wake(i)

    def _wake(mut self, i: Int):
        if self.motion[i] == Motion.static:
            return
        if not self.awake[i]:
            while self._next[i] != i:
                var k = self._next[i]
                self._leave_ring(k)
                if not self.awake[k]:
                    self.awake[k] = True
                    self.sleep_time[k] = 0
            self.awake[i] = True
        self.sleep_time[i] = 0

    @always_inline
    def _vel(self, i: Int) -> Tuple[Self.V, Self.B]:
        if i < 0:
            return (Self.V(0), Self.B(0))
        return (self.v[i], self.w[i])

    @always_inline
    def _cs(self, i: Int) -> Real:
        """Contact mass scale of body i (`max_mass_ratio`): its inverse mass
        and inertia in contact rows are multiplied by this (<= 1). 1 when the
        option is off; x * 1 is exact, so the step is then bit-identical."""
        return self.cscale[i] if self.max_mass_ratio > 0 else Real(1)

    @always_inline
    def _im(self, i: Int) -> Real:
        return self.inv_m[i] * self._cs(i) if i >= 0 else Real(0)

    def _join_held(self, mut parent: List[Int], mut held: List[Bool], at: Int):
        """Joins the bodies that touch, and marks those that a joint or a body
        that gives no way holds. Body i is entry `at` + i."""
        for k in range(len(self.joints)):
            if self.joints[k].alive:
                if self.joints[k].a >= 0:
                    held[at + self.joints[k].a] = True
                if self.joints[k].b >= 0:
                    held[at + self.joints[k].b] = True
        for k in range(len(self.contacts)):
            var a = self.contacts[k].a
            var b = self.contacts[k].b
            if a < 0 or b < 0 or self.motion[a] != Motion.dynamic or self.motion[b] != Motion.dynamic:
                if a >= 0:
                    held[at + a] = True
                if b >= 0:
                    held[at + b] = True
                continue
            join(parent, at + a, at + b)

    def _alike(self) -> Bool:
        """No awake body is `max_mass_ratio` times as heavy as another, nor
        is one of another world: no mass is scaled."""
        var least = Real.max
        var most: Real = 0
        for k in range(len(self._active)):
            var i = self._active[k]
            if self.motion[i] == Motion.dynamic:
                least = min(least, self.mass[i])
                most = max(most, self.mass[i])
                if i < len(self.ext_mass):
                    most = max(most, self.ext_mass[i])
        return most <= least * self.max_mass_ratio

    def _braced(self, fixed: List[Bool]) -> List[UInt8]:
        """Per contact: bit 0 = body a does not give way to b's push in it,
        bit 1 = b does not to a's. A body gives no way when it is not dynamic
        or `fixed` (a joint or another world holds it), or when such a body
        pushes it the other way: within `BRACE` of square on it does not
        count, so the floor braces nothing that is pushed along it."""
        var nc = len(self.contacts)
        var n = len(self.alive)
        var out = List[UInt8](length=nc, fill=0)
        # the contacts of each body, in one list
        var start = List[Int](length=n + 1, fill=0)
        for k in range(nc):
            if self.contacts[k].count == 0:
                continue
            if self.contacts[k].a >= 0:
                start[self.contacts[k].a + 1] += 1
            if self.contacts[k].b >= 0:
                start[self.contacts[k].b + 1] += 1
        for i in range(n):
            start[i + 1] += start[i]
        var size = List[Int](length=n, fill=0)
        var of = List[Int](length=start[n], fill=0)
        var queue = List[Int]()  # 2 x contact + (1 if b is the one that holds)
        for k in range(nc):
            if self.contacts[k].count == 0:
                continue
            for side in range(2):
                var i = self.contacts[k].a if side == 0 else self.contacts[k].b
                if i < 0 or self.motion[i] != Motion.dynamic or fixed[i]:
                    out[k] |= UInt8(1 << side)
                    queue.append(2 * k + side)
                if i >= 0:
                    of[start[i] + size[i]] = k
                    size[i] += 1
        var at = 0
        while at < len(queue):
            var k = queue[at] >> 1
            var side = queue[at] & 1
            at += 1
            var i = self.contacts[k].b if side == 0 else self.contacts[k].a
            if i < 0 or self.motion[i] != Motion.dynamic or fixed[i]:
                continue
            var push = self.contacts[k].normal if side == 0 else -self.contacts[k].normal
            var e = start[i]
            while e < start[i] + size[i]:
                var j = of[e]
                var mine = 0 if self.contacts[j].a == i else 1
                var other = -self.contacts[j].normal if mine == 0 else self.contacts[j].normal
                if j == k or vdot[Self.D](push, other) > -BRACE:
                    e += 1
                    continue
                if (out[j] & UInt8(1 << mine)) == 0:
                    out[j] |= UInt8(1 << mine)
                    queue.append(2 * j + mine)
                # found: it need not be looked at again
                size[i] -= 1
                of[e] = of[start[i] + size[i]]
        return out^

    def _mass_scales(mut self) -> List[Real]:
        """Sets `cscale` for this step and returns last step's. Bodies are
        grouped through contacts between two dynamic bodies that touch; a body
        acts with at least (heaviest of its group) / `max_mass_ratio`.

        A scaled body gives away more momentum than it has. That is what
        carries a load, and it goes into the floor. So only a group that
        something holds is scaled: one that touches a static or kinematic
        body, also through bodies of another world (`ext_held`), or that a
        joint may hold. A free
        group keeps its momentum, bit for bit as without the option.

        In a held group a body that brings momentum of its own is not scaled:
        one that comes at another faster than `restitution_threshold`, unless
        it was scaled last step and the other is heavier (a thin plate that
        the floor throws back at the box landing on it).

        A contact closing faster than `restitution_threshold` (an impact)
        groups its bodies only when the lighter one is itself slower than
        that along the normal, or was scaled last step: a heavy box landing
        on a thin plate at rest is carried load from the first tick
        (unscaled, the plate went 0.1 m into the floor in the 5 ticks of the
        landing), and a scaled body at rest brings no momentum. A light
        bullet in flight that hits a heavy stack is not grouped: scaled, it
        would hit as a heavy body (`physics` measured that case:
        `ContactScene6._contact_mass_scale`).

        A body that is only pushed along carries nothing: a contact groups its
        bodies only when something braces the lighter one against the push
        (`_braced`). Grouped by every contact, a box of 1 kg that one of
        100 kg pushed over the floor took part as 10 kg."""
        var n = len(self.alive)
        var prev = self.cscale.copy()
        self.cscale = List[Real](length=n, fill=1)
        if not (self.max_mass_ratio > 0) or self._alike():
            return prev^
        var flies = List[Bool](length=n, fill=False)
        var held = List[Bool](length=n, fill=False)
        for i in range(min(n, len(self.ext_held))):
            held[i] = self.ext_held[i]
        for k in range(len(self.joints)):
            if self.joints[k].alive:
                if self.joints[k].a >= 0:
                    held[self.joints[k].a] = True
                if self.joints[k].b >= 0:
                    held[self.joints[k].b] = True
        var braced = self._braced(held)
        var parent = List[Int](length=n, fill=0)
        for k in range(len(self._active)):
            parent[self._active[k]] = self._active[k]
        for k in range(len(self.contacts)):
            var ct = self.contacts[k]
            var a = ct.a
            var b = ct.b
            if a < 0 or b < 0 or self.motion[a] != Motion.dynamic or self.motion[b] != Motion.dynamic:
                if a >= 0:
                    held[a] = True
                if b >= 0:
                    held[b] = True
                continue
            var light_is_a = self.mass[a] < self.mass[b]
            var va = self._vel(a)
            var vb = self._vel(b)
            var thrown = False
            var touching = False
            for p in range(ct.first, ct.first + ct.count):
                var sp = self.points[p]
                var pa = va[0] + ang_cross[Self.D](va[1], sp.ra)
                var pb = vb[0] + ang_cross[Self.D](vb[1], sp.rb)
                if vdot[Self.D](ct.normal, pb - pa) < -self.restitution_threshold:
                    var own = vdot[Self.D](ct.normal, pa) if light_is_a else vdot[Self.D](ct.normal, pb)
                    var light = a if light_is_a else b
                    var was_scaled = light < len(prev) and prev[light] < 1
                    if abs(own) > self.restitution_threshold and not was_scaled:
                        thrown = True
                    # the normal points from a to b
                    var a_carried = a < len(prev) and prev[a] < 1 and self.mass[a] < self.mass[b]
                    var b_carried = b < len(prev) and prev[b] < 1 and self.mass[b] < self.mass[a]
                    if vdot[Self.D](ct.normal, pa) > self.restitution_threshold and not a_carried:
                        flies[a] = True
                    if -vdot[Self.D](ct.normal, pb) > self.restitution_threshold and not b_carried:
                        flies[b] = True
                touching = True
            var carries = self.mass[a] == self.mass[b] or (braced[k] & (UInt8(1) if light_is_a else UInt8(2))) != 0
            if touching and not thrown and carries:
                var ra = root(parent, a)
                var rb = root(parent, b)
                if ra != rb:
                    parent[max(ra, rb)] = min(ra, rb)
        var gmax = List[Real](length=n, fill=0)
        for k in range(len(self._active)):
            var i = self._active[k]
            if self.motion[i] == Motion.dynamic:
                var r = root(parent, i)
                gmax[r] = max(gmax[r], self.mass[i])
                if i < len(self.ext_mass):
                    gmax[r] = max(gmax[r], self.ext_mass[i])
        for k in range(len(self._active)):
            var i = self._active[k]
            if held[i] and self.motion[i] == Motion.dynamic:
                held[root(parent, i)] = True
        for k in range(len(self._active)):
            var i = self._active[k]
            if self.motion[i] == Motion.dynamic and self.mass[i] > 0 and held[root(parent, i)] and not flies[i]:
                var mc = max(self.mass[i], gmax[root(parent, i)] / self.max_mass_ratio)
                self.cscale[i] = self.mass[i] / mc
        return prev^

    def _weigh_over(mut self):
        """Sets `over` of the awake bodies: (scaled mass - mass) times the
        acceleration that gravity and the forces of the tick give, upward."""
        for k in range(len(self._active)):
            var i = self._active[k]
            var s = self._cs(i)
            if s < 1 and self.motion[i] == Motion.dynamic:
                var pull = self.gravity * (self.gravity_scale[i] * self.mass[i]) + self.force[i]
                self.over[i] = pull * (Real(1) - Real(1) / s)
            else:
                self.over[i] = Self.V(0)

    @always_inline
    def _ii(self, i: Int) -> Self.II:
        if i >= 0:
            return self.inv_i[i]
        return inv_i_zero[Self.D]()

    def _prepare(mut self):
        for k in range(len(self._active)):
            var i = self._active[k]
            # A pose that is already NaN (set from outside between steps) is
            # not taken as the start pose: `_finalize` puts the body back at
            # c0 / q0, and a NaN there would keep it NaN for good.
            if vfinite[Self.D](self.c[i]) and rot_finite[Self.D](self.q[i]):
                self.c0[i] = self.c[i]
                self.q0[i] = self.q[i]
        var prev_scale = self._mass_scales()
        if self._tally:
            self._weigh_over()
        self._impact = False
        for k in range(len(self.contacts)):
            var ct = self.contacts[k]
            var a = ct.a
            var b = ct.b
            var n = ct.normal
            var sa = self._cs(a) if a >= 0 else Real(1)
            var sb = self._cs(b) if b >= 0 else Real(1)
            # Cached impulses were sized for last step's scales: a body whose
            # scale grew (it left a heavy group) would take them as a far
            # lighter body, so they shrink by old / new of that body.
            var keep: Real = 1
            if self.max_mass_ratio > 0:
                if a >= 0 and a < len(prev_scale) and sa > prev_scale[a]:
                    keep = min(keep, prev_scale[a] / sa)
                if b >= 0 and b < len(prev_scale) and sb > prev_scale[b]:
                    keep = min(keep, prev_scale[b] / sb)
            if ct.again >= 0 and ct.restitution != 0:
                self._impact = True  # it may come to one in a later substep
            var old = self._old_contact(ct)
            var va = self._vel(a)
            var vb = self._vel(b)
            comptime if Self.D != 2:
                for p in range(ct.first, ct.first + ct.count):
                    self.points[p].on_a = rebind[Self.V](rebind[Quat](self.q[a]).conjugate().rotate(rebind[Vec3](self.points[p].ra)))
            var from_points = self._old_points(old, ct)
            if old >= 0:
                self.contacts[k].turn = self.prev_contacts[old].turn * keep
            for p in range(ct.first, ct.first + ct.count):
                var sp = self.points[p]
                self._weigh(ct, sp)
                var dv = (vb[0] + ang_cross[Self.D](vb[1], sp.rb)) - (va[0] + ang_cross[Self.D](va[1], sp.ra))
                sp.rel_vel = vdot[Self.D](n, dv)
                if ct.static_friction != ct.friction:
                    var slide = dv + ct.belt
                    slide = slide - n * vdot[Self.D](n, slide)
                    sp.stick = vdot[Self.D](slide, slide) < STICK_SPEED * STICK_SPEED
                if ct.restitution != 0 and sp.rel_vel <= -self.restitution_threshold:
                    self._impact = True
                # The impulse of an impact is not a load that goes on: started
                # from it, a pair that has rebounded is pushed again (energy
                # x 28 in one tick, 3D boxes at restitution 1). Contacts
                # without restitution keep theirs.
                if old >= 0 and (ct.restitution == 0 or abs(sp.rel_vel) <= self.restitution_threshold):
                    var oc = self.prev_contacts[old]
                    var from_point = Int(from_points[p - ct.first])
                    for q in range(oc.first, oc.first + oc.count):
                        if q == from_point:
                            sp.normal_impulse = self.prev_points[q].normal_impulse
                            sp.tangent_impulse = self.prev_points[q].tangent_impulse
                            if keep < 1:
                                sp.normal_impulse *= keep
                                comptime for ti in range(Self.D - 1):
                                    sp.tangent_impulse[ti] *= keep
                elif old >= 0:
                    self.contacts[k].turn = Self.B(0)
                self.points[p] = sp
        if self._impact:
            self._begin_loss()
        self._begin_gain()

    @always_inline
    def _old_contact(self, ct: Contact[Self.D]) -> Int:
        """Last tick's contact of the pair, -1 for none; of several (a body on
        a mesh) the one with the nearest normal."""
        var old = self.prev_index.get(ct.key, -1)
        comptime if Self.D == 3:
            if old >= 0:
                var k = old + 1
                while k < len(self.prev_contacts) and self.prev_contacts[k].key == ct.key:
                    if vdot[Self.D](self.prev_contacts[k].normal, ct.normal) > vdot[Self.D](self.prev_contacts[old].normal, ct.normal):
                        old = k
                    k += 1
        return old

    @always_inline
    def _old_points(self, old: Int, ct: Contact[Self.D]) -> SIMD[DType.int32, MANIFOLD_MAX]:
        """For each point of `ct`, last tick's point (of `prev_contacts[old]`)
        whose impulses it starts from, -1 for none. 2D: the one with its
        feature id. 3D manifold points carry no ids and change places:
        `match_points`."""
        var out = SIMD[DType.int32, MANIFOLD_MAX](-1)
        if old < 0:
            return out
        var oc = self.prev_contacts[old]
        comptime if Self.D == 2:
            for k in range(ct.count):
                for q in range(oc.first, oc.first + oc.count):
                    if self.prev_points[q].id == self.points[ct.first + k].id:
                        out[k] = Int32(q)
        else:
            out = match_points(self.points, ct.first, ct.count, self.prev_points, oc.first, oc.count)
        return out

    def _kinetic(self, i: Int) -> Float64:
        # q0: the inertia of the tick is the one at its start
        return kinetic[Self.D](self.mass[i], self.inertia[i], self.q0[i], self.v[i], self.w[i])

    def _begin_loss(mut self):
        self._lost.resize(len(self.alive), 0)
        self._energy.resize(len(self.alive), 0)
        for k in range(len(self._active)):
            self._lost[self._active[k]] = 0
        self._take_energy()

    def _book_loss(mut self):
        """Adds what each body lost since `_energy` was taken to `_lost`."""
        for k in range(len(self._active)):
            var i = self._active[k]
            if self.motion[i] == Motion.dynamic:
                self._lost[i] += self._energy[i] - self._kinetic(i)

    def _take_energy(mut self):
        for k in range(len(self._active)):
            var i = self._active[k]
            if self.motion[i] == Motion.dynamic:
                self._energy[i] = self._kinetic(i)

    def _integrate_velocities(mut self, h: Real, push: Real):
        """`push`: the time for which the forces and torques of the tick act
        here. All of the tick in the first substep, none in the others: a
        spring that a game makes with them gains energy when they are spread
        (#434). Gravity is spread."""
        if self._impact:
            self._book_loss()
        for k in range(len(self._active)):
            var i = self._active[k]
            if self.motion[i] != Motion.dynamic:
                continue
            var dv = self.gravity * self.gravity_scale[i] * h + self.force[i] * (self.inv_m[i] * push)
            self._given[i] += Float64(self.mass[i] * vdot[Self.D](dv, self.v[i] + dv * Real(0.5)))
            var v = self.v[i] + dv
            var w = self.w[i] + ang_accel[Self.D](self.inv_i[i], self.torque[i], push)
            v = v * (Real(1) / (Real(1) + h * self.lin_damp[i]))
            w = w * (Real(1) / (Real(1) + h * self.ang_damp[i]))
            if self._locks and self.locked[i]:
                v = v * self.free_lin[i]
                w = w * self.free_ang[i]
            self.v[i] = v
            self.w[i] = w
        if self._impact:
            self._take_energy()

    @always_inline
    def _apply[rich: Bool](mut self, a: Int, b: Int, ra: Self.V, rb: Self.V, j: Self.V):
        """Bodies without an inverse mass take nothing: 0 times an infinite
        impulse, or times an arm that is NaN, is NaN, and a floor whose
        velocity is NaN holds nothing up any more."""
        if a >= 0 and self.inv_m[a] > 0:
            var sa = self._cs(a)
            self.v[a] = self.v[a] - (self._free_part(a, j) if rich else j) * (self.inv_m[a] * sa)
            self.w[a] = self.w[a] - inv_i_apply[Self.D](self.inv_i[a], wedge[Self.D](ra, j)) * sa
        if b >= 0 and self.inv_m[b] > 0:
            var sb = self._cs(b)
            self.v[b] = self.v[b] + (self._free_part(b, j) if rich else j) * (self.inv_m[b] * sb)
            self.w[b] = self.w[b] + inv_i_apply[Self.D](self.inv_i[b], wedge[Self.D](rb, j)) * sb

    def _apply_turn(mut self, a: Int, b: Int, j: Self.B):
        if a >= 0 and self.inv_m[a] > 0:
            self.w[a] = self.w[a] - inv_i_apply[Self.D](self.inv_i[a], j) * self._cs(a)
        if b >= 0 and self.inv_m[b] > 0:
            self.w[b] = self.w[b] + inv_i_apply[Self.D](self.inv_i[b], j) * self._cs(b)

    def _solve_turn(mut self, k: Int):
        """Rolling and spin resistance of contact `k`: angular impulses
        against the pair's relative turn, about the tangents (3D: a disk) at
        most `rolling` x the normal impulse, about the normal at most
        `spinning` x it. Carried over from the last substep and tick as the
        other rows are: begun at zero, what joints and other contacts add
        within a substep was left as speed, and a chain over a step crept
        for good (#381)."""
        var ct = self.contacts[k]
        var load: Real = 0
        for p in range(ct.first, ct.first + ct.count):
            load += self.points[p].normal_impulse
        var rel = self._vel(ct.b)[1] - self._vel(ct.a)[1]
        var sa = self._cs(ct.a) if ct.a >= 0 else Real(1)
        var sb = self._cs(ct.b) if ct.b >= 0 else Real(1)
        var ia = self._ii(ct.a)
        var ib = self._ii(ct.b)
        comptime if Self.D == 2:
            var one = Self.B(1)
            var kk = inv_i_quad[Self.D](ia, one) * sa + inv_i_quad[Self.D](ib, one) * sb
            if not (kk > 0):
                return
            var cap = ct.rolling * load
            var now = min(max(ct.turn - rel / kk, Self.B(-cap)), Self.B(cap))
            self._apply_turn(ct.a, ct.b, now - ct.turn)
            ct.turn = now
        else:
            var n = rebind[Vec3](ct.normal)
            var tb = tangent_basis(n)
            var had = rebind[Vec3](ct.turn)
            var w = rebind[Vec3](rel)
            var roll = Vec3(0, 0, 0, 0)
            var spin: Real = 0
            for ax in range(3):
                var t = n if ax == 0 else (tb[0] if ax == 1 else tb[1])
                var tt = rebind[Self.B](t)
                var kk = inv_i_quad[Self.D](ia, tt) * sa + inv_i_quad[Self.D](ib, tt) * sb
                var now = dot(had, t)
                if kk > 0:
                    now -= dot(w, t) / kk
                if ax == 0:
                    spin = min(max(now, -ct.spinning * load), ct.spinning * load)
                else:
                    roll = roll + t * now
            var cap = ct.rolling * load
            var m2 = dot(roll, roll)
            if m2 > cap * cap:
                roll = roll * (cap / sqrt(m2))
            var now = roll + n * spin
            self._apply_turn(ct.a, ct.b, rebind[Self.B](now - had))
            ct.turn = rebind[Self.B](now)
        self.contacts[k] = ct

    def _warm_start(mut self):
        if self._rich or self._locks:
            self._warm_start_rows[True]()
        else:
            self._warm_start_rows[False]()

    def _warm_start_rows[rich: Bool](mut self):
        for k in range(len(self.contacts)):
            var ct = self.contacts[k]
            if rich and (ct.rolling > 0 or ct.spinning > 0):
                self._apply_turn(ct.a, ct.b, ct.turn)
            for p in range(ct.first, ct.first + ct.count):
                var sp = self.points[p]
                var j = ct.normal * sp.normal_impulse
                comptime for ti in range(Self.D - 1):
                    j = j + tangent[Self.D](ct.normal, ti) * sp.tangent_impulse[ti]
                self._apply[rich](ct.a, ct.b, sp.ra, sp.rb, j)

    def _solve(mut self, inv_h: Real, soft: Soft, static_soft: Soft, use_bias: Bool):
        """A world without `_rich` surfaces and `_locks` runs the rows
        compiled without them."""
        if self._rich or self._locks:
            self._solve_rows[True](inv_h, soft, static_soft, use_bias)
        else:
            self._solve_rows[False](inv_h, soft, static_soft, use_bias)

    def _solve_rows[rich: Bool](mut self, inv_h: Real, soft: Soft, static_soft: Soft, use_bias: Bool):
        """The contacts of one pair follow each other: a body has one for each
        cell of a tile map that it stands on. Their normal rows are solved
        together, then their friction."""
        var k = 0
        while k < len(self.contacts):
            var first = k
            var a = self.contacts[k].a
            var b = self.contacts[k].b
            var points = 0
            var hit = False
            while k < len(self.contacts) and self.contacts[k].a == a and self.contacts[k].b == b:
                points += self.contacts[k].count
                hit = self._solve_normals[rich](k, inv_h, soft, static_soft, use_bias) or hit
                k += 1
            if hit and points > 1:
                self._even_out[rich](first, k)
            for i in range(first, k):
                self._solve_friction[rich](i)

    @always_inline
    def _solve_normals[rich: Bool](mut self, k: Int, inv_h: Real, soft: Soft, static_soft: Soft, use_bias: Bool) -> Bool:
        """The normal rows of contact k once, and whether one of them took more
        than `PAIR_IMPACT` of approach speed."""
        var ct = self.contacts[k]
        var a = ct.a
        var b = ct.b
        var n = ct.normal
        var s = static_soft if ct.static_pair else soft
        # current anchors: rotate by the rotation since prepare
        var dca = Self.V(0)
        var dcb = Self.V(0)
        var dqa = rot_identity[Self.D]()
        var dqb = rot_identity[Self.D]()
        if a >= 0:
            dca = self.c[a] - self.c0[a]
            dqa = rot_delta[Self.D](self.q[a], self.q0[a])
        if b >= 0:
            dcb = self.c[b] - self.c0[b]
            dqb = rot_delta[Self.D](self.q[b], self.q0[b])
        if ct.again >= 0:
            ref f = self._again[ct.again]
            dca = self.c[a] - f.ca
            dqa = rot_delta[Self.D](self.q[a], f.qa)
            dcb = self.c[b] - f.cb
            dqb = rot_delta[Self.D](self.q[b], f.qb)
        var hit = False
        for p in range(ct.first, ct.first + ct.count):
            var sp = self.points[p]
            var ta = sp.ra
            var tb = sp.rb
            if ct.round:
                if a >= 0:
                    ta = shape_core_arm[Self.D](self.world_shape[a], ta, n)
                if b >= 0:
                    tb = shape_core_arm[Self.D](self.world_shape[b], tb, -n)
            var pra = rot_rotate[Self.D](dqa, ta)
            var prb = rot_rotate[Self.D](dqb, tb)
            var d = (dcb - dca) + (prb - tb) - (pra - ta)
            var sep = vdot[Self.D](d, n) + sp.adjusted_sep + vdot[Self.D](sp.rb - sp.ra, n)
            var aim = SolverAim(0, 1, 0)
            if sep > 0:
                aim.bias = sep * inv_h
            elif use_bias:
                aim = SolverAim(max(s.bias_rate * sep, -self.max_push), s.mass_scale, s.impulse_scale)
            var va = self._vel(a)
            var vb = self._vel(b)
            var dv = (vb[0] + ang_cross[Self.D](vb[1], sp.rb)) - (va[0] + ang_cross[Self.D](va[1], sp.ra))
            var vn = vdot[Self.D](dv, n)
            var imp = -sp.normal_mass * aim.mass_scale * (vn + aim.bias) - aim.impulse_scale * sp.normal_impulse
            var new_imp = max(sp.normal_impulse + imp, Real(0))
            imp = new_imp - sp.normal_impulse
            sp.normal_impulse = new_imp
            sp.max_normal_impulse = max(sp.max_normal_impulse, imp)
            sp.aim = aim
            self._apply[rich](a, b, sp.ra, sp.rb, n * imp)
            self.points[p] = sp
            hit = hit or abs(imp) > PAIR_IMPACT * sp.normal_mass
        return hit

    def _even_out[rich: Bool](mut self, first: Int, end: Int):
        """Solves the normal rows of one pair, contacts `first` to `end`, until
        its points agree. Solved once each, the first point takes most of an
        impact and the others cannot give all of it back: a column 1 m high
        that fell 1 m, exactly level, got 4.4 rad/s and fell over (#321)."""
        for _ in range(PAIR_ROUNDS):
            var load: Real = 0
            var most: Real = 0
            for k in range(first, end):
                var ct = self.contacts[k]
                for p in range(ct.first, ct.first + ct.count):
                    var sp = self.points[p]
                    var va = self._vel(ct.a)
                    var vb = self._vel(ct.b)
                    var dv = (vb[0] + ang_cross[Self.D](vb[1], sp.rb)) - (va[0] + ang_cross[Self.D](va[1], sp.ra))
                    var vn = vdot[Self.D](dv, ct.normal)
                    var imp = -sp.normal_mass * sp.aim.mass_scale * (vn + sp.aim.bias) - sp.aim.impulse_scale * sp.normal_impulse
                    var new_imp = max(sp.normal_impulse + imp, Real(0))
                    imp = new_imp - sp.normal_impulse
                    load += new_imp
                    most = max(most, abs(imp))
                    self.points[p].normal_impulse = new_imp
                    self._apply[rich](ct.a, ct.b, sp.ra, sp.rb, ct.normal * imp)
            if not (most > PAIR_EVEN * load):
                return

    @always_inline
    def _solve_friction[rich: Bool](mut self, k: Int):
        """The rolling, spin and friction rows of contact k."""
        if rich and (self.contacts[k].rolling > 0 or self.contacts[k].spinning > 0):
            self._solve_turn(k)
        var ct = self.contacts[k]
        comptime for ti in range(Self.D - 1):
            var t = tangent[Self.D](ct.normal, ti)
            for p in range(ct.first, ct.first + ct.count):
                var sp = self.points[p]
                var va = self._vel(ct.a)
                var vb = self._vel(ct.b)
                var dv = (vb[0] + ang_cross[Self.D](vb[1], sp.rb)) - (va[0] + ang_cross[Self.D](va[1], sp.ra))
                var vt = vdot[Self.D](dv, t)
                if rich:
                    vt += vdot[Self.D](ct.belt, t)
                var imp = -sp.tangent_mass[ti] * vt
                var max_f = (ct.static_friction if rich and sp.stick else ct.friction) * sp.normal_impulse
                var new_imp = min(max(sp.tangent_impulse[ti] + imp, -max_f), max_f)
                imp = new_imp - sp.tangent_impulse[ti]
                sp.tangent_impulse[ti] = new_imp
                self._apply[rich](ct.a, ct.b, sp.ra, sp.rb, t * imp)
                self.points[p] = sp

    @always_inline
    def _turns_freely(self, i: Int) -> Bool:
        """A 3D body whose rate changes while its angular momentum does not."""
        var it = rebind[Vec3](self.inertia[i])
        return self.motion[i] == Motion.dynamic and not self.fixed_rot[i] and not (self._locks and self.locked[i]) and not (it[0] == it[1] and it[1] == it[2])

    def _integrate_positions(mut self, h: Real):
        """The world inverse inertia stays as `_prepare` saw it until the
        tick ends: the effective masses of the contacts were computed with
        it, and a plate that turns in the substeps otherwise takes impulses
        too large for it (energy x 57 in one tick, `test_dim_energy`)."""
        for k in range(len(self._active)):
            var i = self._active[k]
            self.c[i] = self.c[i] + self.v[i] * h
            comptime if Self.D == 3:
                if self._turns_freely(i):
                    var q = spin_on(rebind[Quat](self.q[i]), rebind[Quat](self.q0[i]), rebind[Vec3](self.w[i]), rebind[Vec3](self.inertia[i]), h)
                    self.q[i] = rebind[Self.R](q)
                    continue
            self.q[i] = rot_integrate[Self.D](self.q[i], self.w[i], h)

    def _restitution(mut self):
        """Newton's rebound at every impact of the tick, limited per group of
        touching bodies to the energy its impacts took.

        One impact takes E and its rebound returns e^2 E. Each contact
        rebounds on its own, so a body with several impacts in a tick got
        back more than was taken (x 80 in 10 ticks for circles at e = 1).
        Where a group gets back more than e^2 of its loss, all its rebound
        velocities are scaled by one factor, which keeps its momentum and
        keeps contacts from closing (`test_dim_energy`)."""
        if not self._impact:
            return
        self._book_loss()
        var v0 = self.v.copy()
        var w0 = self.w.copy()
        self._rebound()
        var g = Rebounds(len(self.alive))
        self._join_rebounds(g, 0)
        self._sum_rebounds(g, 0, v0, w0)
        self._scale_rebounds(g, 0, v0, w0)

    def _rebound(mut self):
        """The rebound of every contact on its own (`rebound_passes`)."""
        for k in range(len(self.contacts)):
            var ct = self.contacts[k]
            if ct.restitution == 0:
                continue
            var n = ct.normal
            for _ in range(rebound_passes(ct.count)):
                for p in range(ct.first, ct.first + ct.count):
                    var sp = self.points[p]
                    if sp.rel_vel > -self.restitution_threshold or sp.max_normal_impulse == 0:
                        continue
                    var va = self._vel(ct.a)
                    var vb = self._vel(ct.b)
                    var dv = (vb[0] + ang_cross[Self.D](vb[1], sp.rb)) - (va[0] + ang_cross[Self.D](va[1], sp.ra))
                    var vn = vdot[Self.D](dv, n)
                    var imp = -sp.normal_mass * (vn + ct.restitution * sp.rel_vel)
                    var new_imp = max(sp.normal_impulse + imp, Real(0))
                    imp = new_imp - sp.normal_impulse
                    sp.normal_impulse = new_imp
                    sp.total += imp
                    self._apply[True](ct.a, ct.b, sp.ra, sp.rb, n * imp)
                    self.points[p] = sp

    def _begin_gain(mut self):
        var n = len(self.alive)
        self._given.resize(n, 0)
        self._worked_on.resize(n, False)
        for k in range(len(self._active)):
            var i = self._active[k]
            self._worked_on[i] = False
            if self.motion[i] == Motion.dynamic:
                self._given[i] = self._kinetic(i)
        self._pushed.clear()
        for k in range(len(self.contacts)):
            var ct = self.contacts[k]
            var push = False
            for p in range(ct.first, ct.first + ct.count):
                push = push or self.points[p].normal_impulse > 0
            self._pushed.append(push)

    def _limit_gain(mut self) -> Bool:
        """`physics2d.gain`. Not limited: a group with a joint (springs and
        motors), a belt, a moving kinematic body, a body with a torque or one
        that touches a body of another dimension (`MixedWorld._limit_across`
        does that). False: no body has more than it may have on its own."""
        var tol = Float64(self.lin_sleep_tol) * Float64(self.lin_sleep_tol)
        var bodies = List[Int](capacity=len(self._active))
        var some = False
        for k in range(len(self._active)):
            var i = self._active[k]
            if self.motion[i] != Motion.dynamic:
                continue
            bodies.append(i)
            var now = self._kinetic(i)
            some = some or (now > 0.5 * Float64(self.mass[i]) * tol and now > self._given[i])
        if not some:
            return False
        var n = len(self.alive)
        var parent = List[Int](length=n, fill=0)
        for k in range(len(self._active)):
            parent[self._active[k]] = self._active[k]
        var fixed = List[Bool](length=n, fill=False)
        var driven = List[Bool](length=n, fill=False)
        var touched = List[Bool](length=n, fill=False)
        self._join_gain(parent, touched, fixed, driven, 0)
        for k in range(len(bodies)):
            driven[bodies[k]] = driven[bodies[k]] or self._worked_on[bodies[k]]
        shrink_gain[Self.D](bodies, self._given, parent, touched, fixed, driven, tol, self.mass, self.inertia, self.q0, self.v, self.w)
        return True

    def _join_gain(self, mut parent: List[Int], mut touched: List[Bool], mut fixed: List[Bool], mut driven: List[Bool], at: Int):
        """The groups for `_limit_gain`. Body i is entry `at` + i."""
        for k in range(len(self.contacts)):
            var ct = self.contacts[k]
            var hit = self._pushed[k]
            for p in range(ct.first, ct.first + ct.count):
                hit = hit or self.points[p].max_normal_impulse > 0
            if not hit:
                continue
            var da = ct.a >= 0 and self.motion[ct.a] == Motion.dynamic
            var db = ct.b >= 0 and self.motion[ct.b] == Motion.dynamic
            var i = ct.a if da else ct.b
            touched[at + i] = True
            if vdot[Self.D](ct.belt, ct.belt) > 0:
                driven[at + i] = True
            if da and db:
                join(parent, at + ct.a, at + ct.b)
            else:
                fixed[at + i] = True
                var o = ct.b if da else ct.a
                if o >= 0 and self._moves(o):
                    driven[at + i] = True
        for k in range(len(self.joints)):
            if self.joints[k].active:
                if self.joints[k].a >= 0:
                    driven[at + self.joints[k].a] = True
                if self.joints[k].b >= 0:
                    driven[at + self.joints[k].b] = True
        for k in range(len(self._active)):
            var i = self._active[k]
            if self.motion[i] == Motion.dynamic:
                fixed[at + i] = fixed[at + i] or (self._locks and self.locked[i])
                driven[at + i] = driven[at + i] or bdot[Self.D](self.torque[i], self.torque[i]) > 0

    def _join_rebounds(self, mut g: Rebounds, at: Int):
        """Joins the bodies that touch, or that a joint holds, into groups.
        Body i is entry `at` + i of `g`."""
        for k in range(len(self._active)):
            g.parent[at + self._active[k]] = at + self._active[k]
        for k in range(len(self.contacts)):
            var ct = self.contacts[k]
            var hit = False
            for p in range(ct.first, ct.first + ct.count):
                hit = hit or self.points[p].max_normal_impulse > 0
            if not hit:
                continue
            var da = ct.a >= 0 and self.motion[ct.a] == Motion.dynamic
            var db = ct.b >= 0 and self.motion[ct.b] == Motion.dynamic
            var i = ct.a if da else ct.b
            g.bounce(at + i, ct.restitution)
            if da and db:
                g.join(at + ct.a, at + ct.b)
            else:
                # a moving kinematic body does work on what it hits
                var o = ct.b if da else ct.a
                if o >= 0 and self._moves(o):
                    g.driven[at + i] = True
        # A joint carries energy from one of its bodies to the other: only the
        # sum over both is lost.
        for k in range(len(self.joints)):
            if not self.joints[k].active:
                continue
            var a = self.joints[k].a
            var b = self.joints[k].b
            if self.motion[a] == Motion.dynamic and self.motion[b] == Motion.dynamic:
                g.join(at + a, at + b)

    def _sum_rebounds(self, mut g: Rebounds, at: Int, v0: List[Self.V], w0: List[Self.B]):
        for k in range(len(self._active)):
            var i = self._active[k]
            if self.motion[i] != Motion.dynamic:
                continue
            var r = root(g.parent, at + i)
            g.lost[r] += self._lost[i]
            g.driven[r] = g.driven[r] or g.driven[at + i]
            g.e2[r] = max(g.e2[r], g.e2[at + i])
            var q = kinetic[Self.D](self.mass[i], self.inertia[i], self.q0[i], self.v[i] - v0[i], self.w[i] - w0[i])
            if q > 0:
                g.quad[r] += q
                g.lin[r] += self._kinetic(i) - kinetic[Self.D](self.mass[i], self.inertia[i], self.q0[i], v0[i], w0[i]) - q

    def _scale_rebounds(mut self, g: Rebounds, at: Int, v0: List[Self.V], w0: List[Self.B]):
        for k in range(len(self._active)):
            var i = self._active[k]
            if self.motion[i] != Motion.dynamic:
                continue
            var s = g.scale(root(g.parent, at + i))
            if s:
                self.v[i] = v0[i] + (self.v[i] - v0[i]) * s.value()
                self.w[i] = w0[i] + (self.w[i] - w0[i]) * s.value()

    def _find(mut self, i: Int) -> Int:
        var r = i
        while self.uf[r] != r:
            r = self.uf[r]
        var k = i
        while self.uf[k] != r:
            var nxt = self.uf[k]
            self.uf[k] = r
            k = nxt
        return r

    def _sweep(mut self):
        """Stop fast bodies at static geometry (Box2D v3's continuous stage,
        for every dynamic body).

        The substeps can carry a body through a wall: it was rammed inside
        the tick and has no contact with the wall, or it has one and the push
        of a whole chain of bodies on it did not settle in the substeps. So a
        body that moved further than `SWEEP_MIN_MOVE` of its inner radius is
        swept once more from where the tick began to where it ended, in its
        final orientation, and put at the first place where its core touches
        a static body or a solid tile. Its velocity stays: the contact of the
        next tick takes it.

        Slow bodies are swept too while they are deep in a static contact:
        100 bodies pressed on one wall push each other in by a few cm a tick,
        less than `SWEEP_MIN_MOVE`.

        A turn is cut in the same way (`_limit_turn`), before the way. A body
        that the two cuts leave where it was keeps the pose that the solver gave
        it when that is clear of everything (`_ends_clear`)."""
        var deep = List[Bool](length=len(self.alive), fill=False)
        for k in range(len(self.contacts)):
            var ct = self.contacts[k]
            if not ct.static_pair:
                continue
            var i = ct.a if ct.a >= 0 and self.motion[ct.a] == Motion.dynamic else ct.b
            for p in range(ct.first, ct.first + ct.count):
                var sp = self.points[p]
                if sp.adjusted_sep + vdot[Self.D](sp.rb - sp.ra, ct.normal) < -LINEAR_SLOP:
                    var inner = shape_inner_radius[Self.D](self.shape[i], self.local_center[i])
                    if sp.adjusted_sep + vdot[Self.D](sp.rb - sp.ra, ct.normal) < -SWEEP_INSET * inner:
                        deep[i] = True
        self._pair_thrown()
        for k in range(len(self._active)):
            var i = self._active[k]
            if self.motion[i] != Motion.dynamic or self.sensor[i]:
                continue
            var turned = self.q[i]
            var spin = self.w[i]
            self._limit_turn(i)
            var d = self.c[i] - self.c0[i]
            var d2 = vdot[Self.D](d, d)
            if not deep[i] and not (d2 > LINEAR_SLOP * LINEAR_SLOP):
                continue
            var inner = shape_inner_radius[Self.D](self.shape[i], self.local_center[i])
            if not deep[i] and d2 <= (SWEEP_MIN_MOVE * inner) * (SWEEP_MIN_MOVE * inner):
                continue
            var go = self._sweep_along(i, d, inner)
            if vdot[Self.D](go, go) <= Real(1e-4) * d2 and self._ends_clear(i, d, turned, inner):
                go = d
                self.q[i] = turned
                self.w[i] = spin
                self._place_inertia(i)
            if d2 > (SWEEP_MIN_MOVE * inner) * (SWEEP_MIN_MOVE * inner) and self._fast_head[i] >= 0:
                go = self._sweep_moving(i, go, inner)
            if go != d:
                self.c[i] = self.c0[i] + go
                self.sweep_hits += 1

    def _limit_turn(mut self, i: Int):
        """Cuts the turn of body i in this tick where it takes the core into
        a static body, a solid tile, or a kinematic or far heavier body.
        A core that is in one already may turn, but not further in:
        a board that slid over a thin rim turned over it a little every tick,
        until the rim was in its middle (#480). A thin plate under a weight
        at 60 m/s turned by 0.7 radians in a tick while it lay on the floor,
        and ended with a corner 20 cm in it. The velocity turns back with the
        body, so that its energy stays."""
        var began = self.q0[i]
        var end = self.q[i]
        var turn = rot_log[Self.D](rot_delta[Self.D](end, began))
        if ang_speed[Self.D](turn) < SWEEP_MIN_TURN:
            return
        var inner = shape_inner_radius[Self.D](self.shape[i], self.local_center[i])
        if not self._turned_in(i, end, began, inner):
            return
        var free: Real = 0
        var held: Real = 1
        for _ in range(6):
            var mid = (free + held) / 2
            if self._turned_in(i, rot_between[Self.D](began, end, mid), began, inner):
                held = mid
            else:
                free = mid
        self.q[i] = rot_between[Self.D](began, end, free)
        comptime if Self.D != 2:
            if self._turns_freely(i):
                var back = rot_delta[Self.D](self.q[i], end)
                self.w[i] = rebind[Self.B](rot_rotate[Self.D](back, rebind[Self.V](self.w[i])))
        self._place_inertia(i)
        self.sweep_hits += 1

    def _turned_in(mut self, i: Int, q: Self.R, began: Self.R, inner: Real) -> Bool:
        """Is the core of body i, turned to `q` where the tick began, further
        in a static body, a solid tile or a moving body near it than it was
        turned to `began`? Each is held against its own depth: a plate that
        is in the weight on it may not go as deep into the floor. One its
        centre is in is left out, and a moving one that is not kinematic or
        far heavier gives way: with those cut too, two boxes held in one
        another stood still in the air for up to 200 ticks."""
        var at = shape_place[Self.D](self.shape[i], self.c0[i] - rot_rotate[Self.D](q, self.local_center[i]), q)
        var core = shape_inset[Self.D](at, SWEEP_INSET * inner)
        var ball = shape_ball[Self.D](self.c0[i], SWEEP_INSET * inner)
        var box = shape_bounds[Self.D](at)
        var was = shape_inset[Self.D](
            shape_place[Self.D](self.shape[i], self.c0[i] - rot_rotate[Self.D](began, self.local_center[i]), began),
            SWEEP_INSET * inner,
        )
        var near = List[Int]()
        self._resting(Place.static, AABB[Self.D](box[0], box[1]), near)
        for k in range(len(near)):
            var j = near[k]
            if self.sensor[j] or self.one_way[j] or not self._pair_ok(i, j):
                continue
            if self._further_in(core, was, ball, self.world_shape[j]):
                return True
        var e = self._fast_head[i]
        while e >= 0:
            var j = self._fast_pairs[e][0]
            e = self._fast_pairs[e][1]
            if j == i or self.sensor[j] or self.one_way[j] or self.one_way[i] or not self._pair_ok(i, j):
                continue
            if self.inv_m[j] * FAR_HEAVIER > self.inv_m[i]:
                continue
            var target = shape_place[Self.D](
                self.shape[j], self.c0[j] - rot_rotate[Self.D](self.q[j], self.local_center[j]), self.q[j]
            )
            var there = shape_bounds[Self.D](target)
            if not AABB[Self.D](box[0], box[1]).overlaps(AABB[Self.D](there[0], there[1])):
                continue
            if self._further_in(core, was, ball, target):
                return True
        comptime if Self.D == 2:
            ref g = self.tiles
            if g.width > 0 and g.height > 0:
                var c0 = g.cell_of(rebind[Vec2](box[0]))
                var c1 = g.cell_of(rebind[Vec2](box[1]))
                for y in range(max(c0[1], 0), min(c1[1], g.height - 1) + 1):
                    for x in range(max(c0[0], 0), min(c1[0], g.width - 1) + 1):
                        if g.get(x, y) == Tile.empty or g.get(x, y) == Tile.one_way:
                            continue
                        if self._further_in(core, was, ball, rebind[Self.S](g.cell_shape(x, y))):
                            return True
        return False

    def _ends_clear(mut self, i: Int, d: Self.V, q: Self.R, inner: Real) -> Bool:
        """Is the core of body i, moved by `d` and turned to `q` in this tick,
        no deeper than the slop, or than it began, in any static body or solid
        tile, with none of them in the way of its middle? Then it went through
        nothing. The turn and the way are
        cut one by one, and a board that rolls off a wall needs both: its turn
        alone took a corner 6 cm into the wall, its way alone was none while
        another corner touched, and it stood still in the air for 131 ticks."""
        var r = SWEEP_INSET * inner
        var c = self.c0[i] + d
        var ends = shape_place[Self.D](self.shape[i], c - rot_rotate[Self.D](q, self.local_center[i]), q)
        var core = shape_inset[Self.D](ends, r)
        var began = self.q0[i]
        var was = shape_inset[Self.D](shape_place[Self.D](self.shape[i], self.c0[i] - rot_rotate[Self.D](began, self.local_center[i]), began), r)
        var ball = shape_ball[Self.D](c, r)
        var middle = shape_ball[Self.D](self.c0[i], r)
        var b = shape_bounds[Self.D](ends)
        var lo = min(b[0], self.c0[i] - r)
        var hi = max(b[1], self.c0[i] + r)
        var near = List[Int]()
        self._resting(Place.static, AABB[Self.D](lo, hi), near)
        for k in range(len(near)):
            var j = near[k]
            if self.sensor[j] or not self._pair_ok(i, j):
                continue
            if self.one_way[j] or not self._clear_of(core, ball, was, middle, d, self.world_shape[j]):
                return False
        comptime if Self.D == 2:
            ref g = self.tiles
            if g.width > 0 and g.height > 0:
                var c0 = g.cell_of(rebind[Vec2](lo))
                var c1 = g.cell_of(rebind[Vec2](hi))
                for y in range(max(c0[1], 0), min(c1[1], g.height - 1) + 1):
                    for x in range(max(c0[0], 0), min(c1[0], g.width - 1) + 1):
                        if g.get(x, y) == Tile.empty:
                            continue
                        if g.get(x, y) == Tile.one_way or not self._clear_of(core, ball, was, middle, d, rebind[Self.S](g.cell_shape(x, y))):
                            return False
        return True

    def _clear_of(self, core: Self.S, ball: Self.S, was: Self.S, middle: Self.S, d: Self.V, target: Self.S) -> Bool:
        """`_ends_clear` for one of them: `core` with its middle `ball` where
        the tick ends, `was` with `middle` where it began."""
        if shape_cast[Self.D](middle, d, target).hit or not ball_center_outside[Self.D](ball, target):
            return False
        var deep = self._core_in(core, ball, target)
        return deep <= LINEAR_SLOP or deep <= self._core_in(was, middle, target)

    def _further_in(self, core: Self.S, was: Self.S, ball: Self.S, target: Self.S) -> Bool:
        """Is `core` more than the slop in `target`, and deeper than `was`?"""
        var deep = self._core_in(core, ball, target)
        return deep > LINEAR_SLOP and deep > self._core_in(was, ball, target)

    def _core_in(self, core: Self.S, ball: Self.S, target: Self.S) -> Real:
        """How deep `core` is in `target`; 0 where the centre is in it too."""
        var deep: Real = 0
        if not ball_center_outside[Self.D](ball, target):
            return deep
        var m = shape_collide[Self.D](target, core, Real(0))
        for p in range(man_count[Self.D](m)):
            deep = max(deep, -man_sep[Self.D](m, p))
        return deep

    def _sweep_along(mut self, i: Int, d: Self.V, inner: Real) -> Self.V:
        """How far body i gets on its way `d` past static bodies and tiles.
        What it touches already does not end its way: it goes on along that.
        A thin board across the edge of a thin wall had no contact that took
        its speed, and was put back to where the tick began 65 times."""
        var go = d
        var touched = List[Self.V]()
        for turn in range(4):
            var at = Self.V(0)
            var t = self._sweep_fraction(i, go, inner, at)
            if t > 0 or vdot[Self.D](at, at) == 0 or turn == 3:
                return go * t
            touched.append(at)
            go = way_along[Self.D](d, touched)
            if vdot[Self.D](go, go) == 0:
                break
        return go

    def _pushed_apart(self, i: Int, j: Int, ever: Bool = False) -> Bool:
        """Did a contact push bodies i and j apart in the last tick already?
        `ever`: at any time in it. Once the two part, the last pass of the
        solver, which only takes speed, leaves no impulse."""
        var was = self.prev_index.get((min(i, j) << 32) | (max(i, j) + 1), -1)
        if was < 0:
            return False
        ref ct = self.prev_contacts[was]
        for p in range(ct.first, ct.first + ct.count):
            ref sp = self.prev_points[p]
            if (sp.max_normal_impulse if ever else sp.normal_impulse) > 0:
                return True
        return False

    @always_inline
    def _fast_pair(mut self, i: Int, j: Int):
        self._fast_pairs.append((j, self._fast_head[i]))
        self._fast_head[i] = len(self._fast_pairs) - 1
        self._fast_pairs.append((i, self._fast_head[j]))
        self._fast_head[j] = len(self._fast_pairs) - 1

    def _pair_thrown(mut self):
        """Adds the pairs of bodies that a push in this tick carried out of the
        bounds in which `_find_pairs` looked."""
        var none = Self.V(0)
        var m = Self.V(SPECULATIVE)
        var thrown = List[Int]()
        var out = List[Self.V](length=len(self.alive), fill=none)
        var wide: Real = 0
        var most: Real = 0
        for k in range(len(self.order)):
            var j = self.order[k]
            var by = self.c[j] - self.c0[j]
            wide = max(wide, self.hi[j][0] - self.lo[j][0])
            if self.motion[j] != Motion.dynamic:
                continue
            var over = by - min(max(by, min(self.way[j], none) - m), max(self.way[j], none) + m)
            if over != none:
                out[j] = over
                most = max(most, abs(over[0]))
                thrown.append(j)
        for t in range(len(thrown)):
            var i = thrown[t]
            var lo = self.lo[i] + min(out[i], none)
            var hi = self.hi[i] + max(out[i], none)
            var a = 0
            var b = len(self.order)
            while a < b:
                var mid = (a + b) // 2
                if self.lo[self.order[mid]][0] > hi[0] + most:
                    b = mid
                else:
                    a = mid + 1
            while a > 0:
                a -= 1
                var j = self.order[a]
                if self.lo[j][0] < lo[0] - most - wide:
                    break
                if out[j] != none and j <= i:
                    continue  # itself, or found from the other
                var low = self.lo[j] + min(out[j], none)
                var high = self.hi[j] + max(out[j], none)
                if AABB[Self.D](lo, hi).overlaps(AABB[Self.D](low, high)) and not (
                    AABB[Self.D](self.lo[i], self.hi[i]).overlaps(AABB[Self.D](self.lo[j], self.hi[j]))
                    and vdot[Self.D](self.way[i] - self.way[j], self.way[i] - self.way[j]) > LINEAR_SLOP * LINEAR_SLOP
                ):
                    self._fast_pair(i, j)

    def _sweep_moving(mut self, i: Int, d: Self.V, inner: Real) -> Self.V:
        """`d` cut where the core of body i gets into a body that moves, seen
        from that body. The solver parts the two in 4 substeps, and a fast
        ball could end the tick with its centre in a slab: 27 of 1000 shots
        at 5 to 2000 m/s."""
        var start = shape_place[Self.D](
            self.shape[i], self.c0[i] - rot_rotate[Self.D](self.q[i], self.local_center[i]), self.q[i]
        )
        var core = shape_inset[Self.D](start, SWEEP_INSET * inner)
        var ball = shape_ball[Self.D](self.c0[i], SWEEP_INSET * inner)
        var b0 = shape_bounds[Self.D](start)
        var lo = min(b0[0], b0[0] + d)
        var hi = max(b0[1], b0[1] + d)
        var go = d
        var least = SWEEP_MIN_MOVE * inner
        var e = self._fast_head[i]
        while e >= 0:
            var j = self._fast_pairs[e][0]
            e = self._fast_pairs[e][1]
            var by = self.c[j] - self.c0[j]
            if vdot[Self.D](go - by, go - by) <= least * least:
                continue  # side by side: neither comes far into the other
            if self.inv_m[i] * FAR_HEAVIER < self.inv_m[j] and vdot[Self.D](go, go) < vdot[Self.D](by, by):
                continue  # the other is lighter and faster: it is held, and does not take this one along
            if not AABB[Self.D](min(lo, lo - by), max(hi, hi - by)).overlaps(self._box(j)):
                continue
            if j == i or self.sensor[j] or self.one_way[j] or self.one_way[i] or not self._pair_ok(i, j):
                continue
            if go == d and self._stayed_out(i, j, inner):
                continue
            # a body that nothing moves, or one far heavier and slower, holds this one as a wall does. Of two others,
            # one far heavier, that a contact pushed apart already none is held: a weight would take the plate under
            # it along
            var as_wall = self.motion[j] == Motion.kinematic or (
                self.inv_m[j] * FAR_HEAVIER < self.inv_m[i] and vdot[Self.D](by, by) * 4 < vdot[Self.D](go, go)
            )
            var uneven = max(self.inv_m[i], self.inv_m[j]) > FAR_HEAVIER * min(self.inv_m[i], self.inv_m[j])
            if not as_wall and uneven and self._pushed_apart(i, j):
                continue
            var target = shape_place[Self.D](
                self.shape[j], self.c0[j] - rot_rotate[Self.D](self.q[j], self.local_center[j]), self.q[j]
            )
            if as_wall:
                go = by + self._along_moving(core, ball, go - by, target)
                continue
            var h = self._cast_core(core, ball, go - by, target)
            if h.hit and h.t < 1:
                if h.t <= 0 and uneven and self._pushed_apart(i, j, ever=True):
                    continue  # a plate caught inside a weight comes out of it, and is not taken along (#491)
                go = by + (go - by) * max(h.t, Real(0))
        if go != d:
            # it may not be put into a wall for that, and goes on along one that it touches: a plate deep in the floor
            # with another beside it stood still in the air for 5 ticks
            go = self._sweep_along(i, go, inner)
        return go

    def _stayed_out(self, i: Int, j: Int, inner: Real) -> Bool:
        """Was the contact of bodies i and j found again in every substep, on
        the same side, and is the core of i no deeper in j than the slop, or
        than it was where the tick began? Then it did not go through, and the
        sweep has nothing to stop. It sweeps a body as it is turned where the
        tick ends: two plates that turn as one overlap in that pose at the
        place where the tick began, and one was put back 7 to 11 cm into the
        other (#481)."""
        if len(self._again) == 0:
            return False
        var at = self._again_at.get((min(i, j) << 32) | (max(i, j) + 1), -1)
        if at < 0 or self._again[at].jumped:
            return False
        var r = SWEEP_INSET * inner
        var ball = shape_ball[Self.D](self.c[i], r)
        var target = shape_place[Self.D](self.shape[j], self._origin(j), self.q[j])
        if not ball_center_outside[Self.D](ball, target):
            return False
        var core = shape_inset[Self.D](shape_place[Self.D](self.shape[i], self._origin(i), self.q[i]), r)
        var deep = self._core_in(core, ball, target)
        if deep <= LINEAR_SLOP:
            return True
        var q = self.q0[i]
        var p = self.q0[j]
        core = shape_inset[Self.D](shape_place[Self.D](self.shape[i], self.c0[i] - rot_rotate[Self.D](q, self.local_center[i]), q), r)
        target = shape_place[Self.D](self.shape[j], self.c0[j] - rot_rotate[Self.D](p, self.local_center[j]), p)
        return deep <= self._core_in(core, shape_ball[Self.D](self.c0[i], r), target) + LINEAR_SLOP

    def _along_moving(self, core: Self.S, ball: Self.S, d: Self.V, target: Self.S) -> Self.V:
        """How far a body gets on its way `d` past one solid. What it touches
        already does not end its way: it goes on along that, as in
        `_sweep_along`."""
        var go = d
        var touched = List[Self.V]()
        for turn in range(4):
            var by_core = True
            var h = self._cast_core(core, ball, go, target, by_core)
            var n = Self.V(0)
            if h.hit and h.t <= 0:
                n = self._normal_at(ball, target)
            else:
                if not by_core:
                    n = self._turned_into(core, ball, go, target, near=True, stops=h.hit)
                if n == Self.V(0):
                    return go * (min(h.t, Real(1)) if h.hit else Real(1))
            if vdot[Self.D](n, n) == 0 or turn == 3:
                return Self.V(0)
            touched.append(n)
            go = way_along[Self.D](d, touched)
            if vdot[Self.D](go, go) == 0:
                return go
        return go

    def _sweep_fraction(mut self, i: Int, d: Self.V, inner: Real) -> Real:
        var at = Self.V(0)
        return self._sweep_fraction(i, d, inner, at)

    def _sweep_fraction(mut self, i: Int, d: Self.V, inner: Real, mut at: Self.V) -> Real:
        """The part of `d` that body i goes before a static body or a tile
        stops it. Where that is 0, `at` is the normal there, toward it."""
        var start = shape_place[Self.D](
            self.shape[i], self.c0[i] - rot_rotate[Self.D](self.q[i], self.local_center[i]), self.q[i]
        )
        var core = shape_inset[Self.D](start, SWEEP_INSET * inner)
        # used where the core already touches when the tick begins
        var ball = shape_ball[Self.D](self.c0[i], SWEEP_INSET * inner)
        var b0 = shape_bounds[Self.D](start)
        var lo = min(b0[0], b0[0] + d)
        var hi = max(b0[1], b0[1] + d)
        var best: Real = 1
        var near = List[Int]()
        self._resting(Place.static, AABB[Self.D](lo, hi), near)
        for q in range(len(near)):
            var j = near[q]
            if self.sensor[j] or not self._pair_ok(i, j):
                continue
            var by_core = True
            var h = self._cast_core(core, ball, d, self.world_shape[j], by_core)
            if not by_core and (not h.hit or h.t > 0) and best > 0 and not self.one_way[j]:
                # it turned into it since the last tick: it goes on along that
                var n = self._turned_into(core, ball, d, self.world_shape[j], near=True, stops=h.hit)
                if n != Self.V(0):
                    best = 0
                    at = n
                    continue
            if h.hit and h.t < best:
                if self.one_way[j]:
                    if h.normal[1] < Real(0.7) or self.drop_ticks[i] > 0:
                        continue
                    var m = shape_collide[Self.D](start, self.world_shape[j], Real(0))
                    var inside = False
                    for k in range(man_count[Self.D](m)):
                        inside = inside or man_sep[Self.D](m, k) < -ONE_WAY_TOLERANCE
                    if inside:
                        continue
                best = h.t
                if best <= 0:
                    at = self._normal_at(ball, self.world_shape[j])
        comptime if Self.D == 2:
            ref g = self.tiles
            if g.width > 0 and g.height > 0:
                var c0 = g.cell_of(rebind[Vec2](lo))
                var c1 = g.cell_of(rebind[Vec2](hi))
                for y in range(max(c0[1], 0), min(c1[1], g.height - 1) + 1):
                    for x in range(max(c0[0], 0), min(c1[0], g.width - 1) + 1):
                        if not solid_for_cast(g, x, y, lo[1] - min(d[1], Real(0)), d[1]):
                            continue
                        if g.get(x, y) == Tile.one_way and self.drop_ticks[i] > 0:
                            continue
                        var by_core = True
                        var h = self._cast_core(core, ball, d, rebind[Self.S](g.cell_shape(x, y)), by_core)
                        if not by_core and (not h.hit or h.t > 0) and best > 0 and g.get(x, y) != Tile.one_way:
                            var n = self._turned_into(core, ball, d, rebind[Self.S](g.cell_shape(x, y)), near=True, stops=h.hit)
                            if n != Self.V(0):
                                best = 0
                                at = n
                                continue
                        if h.hit and h.t < best and not covered(g, x, y, rebind[Vec2](h.normal)):
                            best = h.t
                            if best <= 0:
                                at = self._normal_at(ball, rebind[Self.S](g.cell_shape(x, y)))
        return best

    def _normal_at(self, ball: Self.S, target: Self.S) -> Self.V:
        """The normal of `target` where a ball touches it, toward the ball."""
        var m = shape_collide[Self.D](target, ball, SPECULATIVE)
        return man_normal[Self.D](m) if man_count[Self.D](m) > 0 else Self.V(0)

    def _turned_into(self, core: Self.S, ball: Self.S, d: Self.V, target: Self.S, near: Bool = False, stops: Bool = False) -> Self.V:
        """The normal toward a body whose core overlaps `target` where its way
        `d` begins, and goes deeper; 0 for any other. The core touched it at
        the end of the last tick, and the body has turned since. With `near`
        a core less than LINEAR_SLOP away counts too, if it goes further in
        than that: a plate that slides along a floor does not. `stops`: the
        centre ends the way later; a plate that lies flat, whose core gets
        in by less than LINEAR_SLOP until then, is left to that."""
        if not ball_center_outside[Self.D](ball, target):
            return Self.V(0)
        var least: Real = 0
        var m = shape_collide[Self.D](target, core, Real(0))
        if man_count[Self.D](m) == 0 and near:
            m = shape_collide[Self.D](target, core, LINEAR_SLOP)
            least = LINEAR_SLOP
        if man_count[Self.D](m) == 0:
            return Self.V(0)
        var n = man_normal[Self.D](m)
        if vdot[Self.D](n, d) >= -least:
            return Self.V(0)
        if stops or least > 0:
            var box = shape_bounds[Self.D](ball)
            var far: Real = 0
            for p in range(man_count[Self.D](m)):
                far = max(far, vdot[Self.D](n, (box[0] + box[1]) * Real(0.5) - man_point[Self.D](m, p)))
            if far <= LINEAR_SLOP + (box[1][0] - box[0][0]) * Real(0.5):
                return Self.V(0)
        return n

    @always_inline
    def _cast_core(self, core: Self.S, ball: Self.S, d: Self.V, target: Self.S) -> _SweepHit:
        var by_core = True
        return self._cast_core(core, ball, d, target, by_core)

    @always_inline
    def _cast_core(self, core: Self.S, ball: Self.S, d: Self.V, target: Self.S, mut by_core: Bool) -> _SweepHit:
        """`by_core` ends False where the core said nothing and the ball decided."""
        var h = shape_cast[Self.D](core, d, target)
        # `swept_box_toi` calls a core that overlaps at the start and does not
        # move along its shallowest axis a miss: the ball decides then too.
        if not h.hit or h.t <= 0:
            by_core = False
            h = shape_cast[Self.D](ball, d, target)
            # A centre that is already inside is left to the contact, which
            # pushes it out: holding it here would keep it in.
            if h.hit and h.t <= 0 and not ball_center_outside[Self.D](ball, target):
                return _SweepHit.miss()
        return h

    def _finalize(mut self, dt: Real):
        self._end_motion(dt)
        self._fall_asleep(self._quiet_times())

    def _end_motion(mut self, dt: Real):
        """After the substeps: poses that are not finite, the sweep, forces,
        the time each body has been quiet, and the islands."""
        self._stirred.clear()
        self._new_squares.clear()
        self._new_map = False
        var n = len(self.alive)
        # NaN guard: put the body back where the step started, at rest
        for k in range(len(self._active)):
            var i = self._active[k]
            var ok = vfinite[Self.D](self.c[i]) and vfinite[Self.D](self.v[i])
            ok = ok and ang_finite[Self.D](self.w[i]) and rot_finite[Self.D](self.q[i])
            if not ok:
                self.c[i] = self.c0[i]
                self.q[i] = self.q0[i]
                self.v[i] = Self.V(0)
                self.w[i] = Self.B(0)
                self.counters.incr(NAN_QUARANTINED)
            comptime if Self.D != 2:
                if self.motion[i] == Motion.dynamic:
                    # the solver held the momentum over the inertia at q0
                    if self._turns_freely(i):
                        self.w[i] = rebind[Self.B](rate_at(rebind[Quat](self.q[i]), rebind[Quat](self.q0[i]), rebind[Vec3](self.w[i]), rebind[Vec3](self.inertia[i])))
                    else:
                        # locked axes: the same rate can stand for more energy at q
                        var z = Self.V(0)
                        var before = kinetic[Self.D](0, self.inertia[i], self.q0[i], z, self.w[i])
                        var after = kinetic[Self.D](0, self.inertia[i], self.q[i], z, self.w[i])
                        if after > before * (1 + REBOUND_SLACK):
                            self.w[i] = self.w[i] * Real(sqrt(before / after))
                self._place_inertia(i)
        if self.continuous:
            self._sweep()
        for i in range(n):
            self.force[i] = Self.V(0)
            self.torque[i] = Self.B(0)
            if self.drop_ticks[i] > 0:
                self.drop_ticks[i] -= 1
        # sleep timers
        for k in range(len(self._active)):
            var i = self._active[k]
            self.uf[i] = i
            var slow = self.sleep_lin[i] if self.sleep_lin[i] >= 0 else self.lin_sleep_tol
            var fast = vdot[Self.D](self.v[i], self.v[i]) > slow * slow
            fast = fast or ang_speed[Self.D](self.w[i]) > (self.sleep_ang[i] if self.sleep_ang[i] >= 0 else self.ang_sleep_tol)
            if fast or not self.can_sleep[i] or self.motion[i] == Motion.kinematic:
                self.sleep_time[i] = 0
            else:
                self.sleep_time[i] += dt
        # Islands over dynamic pairs that push each other, or are close enough
        # for one to wake the other (`_reaches`). Boxes side by side that do
        # not push fell asleep one by one and woke each other for ever while
        # only the push counted (`test_dim_sleep` 8).
        for k in range(len(self.contacts)):
            var ct = self.contacts[k]
            if ct.a < 0 or ct.b < 0:
                continue
            var touching = False
            for p in range(ct.first, ct.first + ct.count):
                ref sp = self.points[p]
                if sp.normal_impulse > 0 or sp.adjusted_sep + vdot[Self.D](sp.rb - sp.ra, ct.normal) < ISLAND_GAP:
                    touching = True
                    break
            if not touching:
                continue
            var da = self.motion[ct.a] == Motion.dynamic
            var db = self.motion[ct.b] == Motion.dynamic
            if da and db:
                var ra = self._find(ct.a)
                var rb = self._find(ct.b)
                if ra != rb:
                    self.uf[max(ra, rb)] = min(ra, rb)
            elif da and self._moves(ct.b):
                self.sleep_time[ct.a] = 0
            elif db and self._moves(ct.a):
                self.sleep_time[ct.b] = 0
        for k in range(len(self.joints)):
            if not self.joints[k].active:
                continue
            var a = self.joints[k].a
            var b = self.joints[k].b
            if self.motion[a] == Motion.dynamic and self.motion[b] == Motion.dynamic:
                var ra = self._find(a)
                var rb = self._find(b)
                if ra != rb:
                    self.uf[max(ra, rb)] = min(ra, rb)
            elif self.motion[a] == Motion.dynamic and self._moves(b):
                self.sleep_time[a] = 0
            elif self.motion[b] == Motion.dynamic and self._moves(a):
                self.sleep_time[b] = 0

    def _quiet_times(mut self) -> List[Real]:
        """Per root of an island (`_find`): how long all of it has been quiet."""
        var out = List[Real](length=len(self.alive), fill=Real.max)
        for k in range(len(self._active)):
            var i = self._active[k]
            if self.motion[i] == Motion.dynamic:
                var r = self._find(i)
                out[r] = min(out[r], self.sleep_time[i])
        return out^

    def _fall_asleep(mut self, quiet: List[Real]):
        """The islands that have been `quiet` long enough fall asleep; the
        shapes of the others follow their bodies."""
        for k in range(len(self._active)):
            var i = self._active[k]
            if self.motion[i] == Motion.dynamic:
                var r = self._find(i)
                if quiet[r] >= self.time_to_sleep:
                    self.awake[i] = False
                    self.island[i] = (self.step_count << 32) + r
                    self.v[i] = Self.V(0)
                    self.w[i] = Self.B(0)
                    self._leave_ring(i)
                    if r != i:  # r is the lowest slot: it came first
                        self._next[i] = self._next[r]
                        self._prev[i] = r
                        self._prev[self._next[r]] = i
                        self._next[r] = i
            self._refresh_shape(i)
            if self._asleep(i):
                self._place(i)
                self._dozed.append(i)

    # ------------------------------------------------------------------
    # diagnostics

    def awake_count(self) -> Int:
        var k = 0
        for i in range(len(self.alive)):
            if self.alive[i] and self.awake[i] and self.motion[i] == Motion.dynamic:
                k += 1
        return k

    def contact_count(self) -> Int:
        return len(self.contacts)

    def hash(self) -> UInt64:
        """FNV-1a over every live body's centre, rotation and velocities
        (float32 bits)."""
        var h = FNV_OFFSET
        for i in range(len(self.alive)):
            if not self.alive[i]:
                continue
            comptime for k in range(Self.D):
                h = _mix(h, self.c[i][k])
            comptime if Self.D == 2:
                var r = rebind[Rot2](self.q[i])
                h = _mix(h, r.c)
                h = _mix(h, r.s)
            else:
                var r = rebind[Quat](self.q[i])
                h = _mix(h, r.x)
                h = _mix(h, r.y)
                h = _mix(h, r.z)
                h = _mix(h, r.w)
            comptime for k in range(Self.D):
                h = _mix(h, self.v[i][k])
            comptime if Self.D == 2:
                h = _mix(h, rebind[Real](self.w[i]))
            else:
                comptime for k in range(3):
                    h = _mix(h, self.w[i][k])
        return h
