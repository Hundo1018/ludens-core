"""Joints between two bodies, written over the dimension `D` (ROADMAP 17.107).

A joint holds two frames, one fixed in each body, and says separately how
the frames may move apart and how they may turn:

  link (moving apart)                   turn
  `LINK_POINT`   the origins coincide   `TURN_LOCKED`  no relative turn
  `LINK_AXIS`    free along one axis    `TURN_AXIS`    free about one axis
  `LINK_LENGTH`  only the distance      `TURN_FREE`    free
                 of the origins counts  `TURN_CROSS`   an axis of a stays square to one of b
  `LINK_FREE`    free                   `TURN_CONE`    an axis of b stays in a cone about
  `LINK_PULLEY`  a weighted sum of the                 one of a; the twist about it is a drive
                 distances to two fixed `TURN_GEAR`    a weighted sum of both bodies' own
                 points counts                         turns counts
  `LINK_AXES`    a drive on each axis   `TURN_AXES`    a drive on each axis

The named joints are pairs of these, the same pairs in both dimensions:

  weld = POINT + LOCKED     slider = AXIS + LOCKED
  hinge = POINT + AXIS      wheel = AXIS + AXIS
  ball = POINT + FREE       rod, rope = LENGTH + FREE
  universal = POINT + CROSS (3D)        gear = FREE + GEAR
  cone and twist = POINT + CONE         pulley = PULLEY + FREE
  axis by axis = AXES + AXES

In 2D every turn is about the one axis there is, so TURN_FREE is TURN_AXIS:
a 2D ball joint is a hinge. A 2D cone is a hinge with limits. A joint set
axis by axis that amounts to one of the simpler links or turns is solved as
that one, bit for bit.

The one free coordinate of a link (travel along the axis, or the distance)
and the one of a turn (the angle) each carry an `AxisDrive`: limits, a motor
with a capped force and a spring.

Solving: as the contacts of `dim_world` (Box2D v3 soft step). Locked parts
are solved as one block (the D equations of a point, the D (D - 1) / 2 of a
turn), limits are one-sided and speculative, everything is warm started. A
slider's locked parts and its travel are solved together (`_solve_slider`),
as the prismatic joint of Box2D does the first two: its bodies may be far
apart, and one after the other each undoes the last.
Impulses act with the bodies' true masses, not the contact scale of
`World.max_mass_ratio`.

Rapier builds its 2D and 3D joints from one generic joint with a mask of
locked axes; here a mask of three choices takes its place, which keeps
rotations exact for any angle.
"""

from std.math import sqrt, isfinite, atan2
from geometry.vec import WorldType, Real, Vec2, Vec3, PadW, dot, cross
from geometry.quat import Quat
from geometry.trig import cos, sin
from .shape2d import Rot2, PI
from .dim_math import (
    VT,
    BT,
    RotT,
    InvIT,
    BivW,
    vdot,
    vlen,
    vfinite,
    wedge,
    ang_cross,
    inv_i_apply,
    inv_i_quad,
    inv_i_trace,
    ang_speed,
    ang_finite,
    rot_identity,
    rot_rotate,
    rot_mul,
    rot_inv,
    rot_onto,
    rot_log,
    unit_axis,
    bdot,
    solve_symmetric,
    Soft,
)

comptime LINK_POINT = 0
comptime LINK_AXIS = 1
comptime LINK_LENGTH = 2
comptime LINK_FREE = 3
comptime LINK_PULLEY = 4
comptime LINK_AXES = 5
comptime TURN_LOCKED = 0
comptime TURN_AXIS = 1
comptime TURN_FREE = 2
comptime TURN_GEAR = 3
comptime TURN_CROSS = 4
comptime TURN_CONE = 5
comptime TURN_AXES = 6

# A row whose effective inverse mass is below this part of what the bodies
# have in their free directions points along a locked axis, up to rounding.
# Solved, it would turn that rounding into a large impulse.
comptime LOCKED_ROW: Real = 1e-6
comptime SHORTEST: Real = 1e-3  # m: a shorter LINK_LENGTH has no direction to act along
comptime MAX_TURN_BACK: Real = 12  # rad/s


struct AxisDrive(Copyable, ImplicitlyCopyable, Movable):
    """What acts along the free coordinate q of a joint. Forces are newtons
    (travel, distance) or newton metres (angle).

    `hertz` is the frequency at which the two bodies would swing on the
    spring with no other joint on them, as in Box2D: a bar hinged at its end
    is stiffer to turn than about its middle, and swings slower."""

    var lo: Real  # lo <= q <= hi; lo == hi holds q there
    var hi: Real
    var speed: Real  # motor: drives dq/dt to this
    var max_force: Real  # with at most this; 0 = no motor
    var hertz: Real  # spring toward `rest`; 0 = none
    var zeta: Real
    var rest: Real
    var max_spring: Real  # a capped spring is a position motor
    # accumulated impulses of the substep
    var _lo: Real
    var _hi: Real
    var _motor: Real
    var _spring: Real

    def __init__(
        out self,
        lo: Real = -Real.max,
        hi: Real = Real.max,
        *,
        speed: Real = 0,
        max_force: Real = 0,
        hertz: Real = 0,
        zeta: Real = 1,
        rest: Real = 0,
        max_spring: Real = Real.max,
    ):
        self.lo = lo
        self.hi = hi
        self.speed = speed
        self.max_force = max_force
        self.hertz = hertz
        self.zeta = zeta
        self.rest = rest
        self.max_spring = max_spring
        self._lo = 0
        self._hi = 0
        self._motor = 0
        self._spring = 0

    def valid(self) -> Bool:
        var ok = self.lo <= self.hi and self.lo < Real.max and self.hi > -Real.max
        ok = ok and isfinite(self.speed) and self.max_force >= 0 and isfinite(self.max_force)
        ok = ok and self.hertz >= 0 and isfinite(self.hertz) and self.zeta >= 0 and isfinite(self.zeta)
        return ok and isfinite(self.rest) and self.max_spring >= 0

    @always_inline
    def acts(self) -> Bool:
        return self.max_force > 0 or self.hertz > 0 or self.lo > -Real.max or self.hi < Real.max

    @always_inline
    def holds(self) -> Bool:
        """Does it keep q at 0 and nothing else?"""
        return self.lo == 0 and self.hi == 0 and self.max_force == 0 and self.hertz == 0

    @always_inline
    def over(self, q: Real) -> Real:
        """How far q is beyond the limits."""
        return max(max(self.lo - q, q - self.hi), Real(0))

    @always_inline
    def impulse(self) -> Real:
        """All of them along +q."""
        return self._lo - self._hi + self._motor + self._spring

    def flipped(self) -> Self:
        """The same drive seen along -q. Twice gives the same bits."""
        var d = self
        d.lo = -self.hi
        d.hi = -self.lo
        d.speed = -self.speed
        d.rest = -self.rest
        d._lo = self._hi
        d._hi = self._lo
        d._motor = -self._motor
        d._spring = -self._spring
        return d

    def forget(mut self):
        self._lo = 0
        self._hi = 0
        self._motor = 0
        self._spring = 0

    def solve(mut self, q: Real, speed: Real, k: Real, h: Real, soft: Soft, use_bias: Bool, max_back: Real) -> Real:
        """One pass over the rows of this coordinate; `speed` is dq/dt now
        and `k` > 0 what an impulse of 1 adds to it. Errors are taken back
        at no more than `max_back`. Returns the impulse."""
        var before = self.impulse()
        var drove = self._motor + self._spring
        var v = speed
        var m = Real(1) / k
        if self.hertz > 0:
            var s = Soft.make(self.hertz, self.zeta, h)
            var cap = self.max_spring * h if self.max_spring < Real.max else Real.max
            var now = self._spring - m * s.mass_scale * (v + s.bias_rate * (q - self.rest)) - s.impulse_scale * self._spring
            now = min(max(now, -cap), cap)
            v += k * (now - self._spring)
            self._spring = now
        if self.max_force > 0:
            var cap = self.max_force * h
            var now = min(max(self._motor - m * (v - self.speed), -cap), cap)
            v += k * (now - self._motor)
            self._motor = now
        if self.lo == self.hi:
            var bias = min(max(soft.bias_rate * (q - self.lo), -max_back), max_back) if use_bias else Real(0)
            var ms = soft.mass_scale if use_bias else Real(1)
            var js = soft.impulse_scale if use_bias else Real(0)
            self._lo += -m * ms * (v + bias) - js * self._lo
            return self.impulse() - before
        var drives = self._motor + self._spring
        if self.lo > -Real.max:
            var now = Self._side(self._lo, q - self.lo, v, m, h, soft, use_bias, max_back, -drove, -drives)
            v += k * (now - self._lo)
            self._lo = now
        if self.hi < Real.max:
            self._hi = Self._side(self._hi, self.hi - q, -v, m, h, soft, use_bias, max_back, drove, drives)
        return self.impulse() - before

    @staticmethod
    @always_inline
    def _side(
        had: Real, gap: Real, v: Real, m: Real, h: Real, soft: Soft, use_bias: Bool, max_back: Real,
        drove: Real = 0, drives: Real = 0,
    ) -> Real:
        """A limit `gap` away, closed at -v. `drives`: the impulse with which
        the motor and the spring push on it, `drove` before this pass.

        A soft limit gives way by the force over the mass and the square of
        its frequency: 3 cm to a motor of 100 times the weight (#424). So what
        it holds against them is not soft, only the rest is."""
        var bias: Real = 0
        var ms: Real = 1
        var js: Real = 0
        if gap > 0:
            bias = gap / h
        elif use_bias:
            bias = max(soft.bias_rate * gap, -max_back)
            ms = soft.mass_scale
            js = soft.impulse_scale
        var was = max(drove, Real(0))
        var more = max(drives, Real(0)) - was
        return max(had + more - m * ms * (v + more / m + bias) - js * max(had - was, Real(0)), Real(0))


@always_inline
def has_travel(link: Int) -> Bool:
    """Does the link have the one coordinate that `travel` drives?"""
    return link == LINK_AXIS or link == LINK_LENGTH or link == LINK_PULLEY


@always_inline
def has_angle(turn: Int) -> Bool:
    """Does the turn have the one coordinate that `angle` drives?"""
    return turn == TURN_AXIS or turn == TURN_GEAR or turn == TURN_CONE


struct JointDef[D: Int](Copyable, Movable):
    """How to join two bodies, in world coordinates at their poses at the
    time of `World.add_joint`."""

    var link: Int
    var turn: Int
    var at: VT[Self.D]  # origin of the frame in body a
    var at_b: VT[Self.D]  # and in body b (LINK_LENGTH; else the same point)
    var link_axis: VT[Self.D]  # LINK_AXIS: b moves along this, fixed in a
    var turn_axis: VT[Self.D]  # 3D TURN_AXIS, and a's axis of GEAR, CROSS, CONE; 2D has only one and ignores this
    var turn_axis_b: VT[Self.D]  # b's axis of GEAR, CROSS, CONE
    var travel: AxisDrive  # on the free coordinate of the link
    var angle: AxisDrive  # on the angle of TURN_AXIS, the twist of CONE, the sum of GEAR; 0 at the time of joining
    var ratio: Real  # GEAR: ratio * turn of a + turn of b; PULLEY: distance of a + ratio * distance of b
    var cone: Real  # CONE: the largest angle between the axes, rad
    var over_a: VT[Self.D]  # PULLEY: the fixed points
    var over_b: VT[Self.D]
    var frame: RotT[Self.D]  # LINK_AXES, TURN_AXES: the axes, fixed in a
    var axes: Array[AxisDrive, 6]  # along x, y (, z), then from 3 on about them; 2D turns about [3]
    var collide: Bool  # may the two bodies touch each other
    var break_force: Real  # the joint breaks when it carries more, averaged over a step
    var break_torque: Real

    def __init__(out self, link: Int, turn: Int, at: VT[Self.D], at_b: VT[Self.D]):
        self.link = link
        self.turn = turn
        self.at = at
        self.at_b = at_b
        self.link_axis = unit_axis[Self.D](0)
        self.turn_axis = unit_axis[Self.D](0)
        self.turn_axis_b = unit_axis[Self.D](0)
        self.travel = AxisDrive()
        self.angle = AxisDrive()
        self.ratio = 1
        self.cone = PI
        self.over_a = VT[Self.D](0)
        self.over_b = VT[Self.D](0)
        self.frame = rot_identity[Self.D]()
        self.axes = Array[AxisDrive, 6](fill=AxisDrive(0, 0))
        self.collide = False
        self.break_force = Real.max
        self.break_torque = Real.max

    @staticmethod
    def weld(at: VT[Self.D]) -> Self:
        return Self(LINK_POINT, TURN_LOCKED, at, at)

    @staticmethod
    def ball(at: VT[Self.D]) -> Self:
        return Self(LINK_POINT, TURN_FREE, at, at)

    @staticmethod
    def hinge(at: VT[Self.D], axis: VT[Self.D] = unit_axis[Self.D](0), angle: AxisDrive = AxisDrive()) -> Self:
        """Turns about `axis` (3D) or in the plane (2D)."""
        var d = Self(LINK_POINT, TURN_AXIS, at, at)
        d.turn_axis = axis
        d.angle = angle
        return d^

    @staticmethod
    def slider(at: VT[Self.D], axis: VT[Self.D], travel: AxisDrive = AxisDrive()) -> Self:
        var d = Self(LINK_AXIS, TURN_LOCKED, at, at)
        d.link_axis = axis
        d.travel = travel
        return d^

    @staticmethod
    def wheel(
        at: VT[Self.D],
        up: VT[Self.D],
        axle: VT[Self.D] = unit_axis[Self.D](0),
        travel: AxisDrive = AxisDrive(),
        angle: AxisDrive = AxisDrive(),
    ) -> Self:
        """Moves along `up` (the suspension, `travel`) and turns about `axle`
        (the drive, `angle`)."""
        var d = Self(LINK_AXIS, TURN_AXIS, at, at)
        d.link_axis = up
        d.turn_axis = axle
        d.travel = travel
        d.angle = angle
        return d^

    @staticmethod
    def rod(at: VT[Self.D], at_b: VT[Self.D]) -> Self:
        """Keeps the two points as far apart as they are."""
        var l = vlen[Self.D](at_b - at)
        var d = Self(LINK_LENGTH, TURN_FREE, at, at_b)
        d.travel = AxisDrive(l, l)
        return d^

    @staticmethod
    def rope(at: VT[Self.D], at_b: VT[Self.D], length: Real) -> Self:
        var d = Self(LINK_LENGTH, TURN_FREE, at, at_b)
        d.travel = AxisDrive(hi=length)
        return d^

    @staticmethod
    def universal(at: VT[Self.D], axis_a: VT[Self.D], axis_b: VT[Self.D]) -> Self:
        """The cross of a Cardan shaft (3D only): `axis_a`, fixed in a, and
        `axis_b`, fixed in b, stay square to each other. Join them square."""
        var d = Self(LINK_POINT, TURN_CROSS, at, at)
        d.turn_axis = axis_a
        d.turn_axis_b = axis_b
        return d^

    @staticmethod
    def cone_twist(
        at: VT[Self.D],
        axis_a: VT[Self.D],
        cone: Real,
        axis_b: Optional[VT[Self.D]] = None,
        twist: AxisDrive = AxisDrive(),
    ) -> Self:
        """`axis_b`, fixed in b, stays within `cone` radians of `axis_a`,
        fixed in a; without it, the direction of `axis_a` at the time of
        joining. `twist` drives the turn about the axis (3D only). In 2D the
        cone is a pair of limits on the angle."""
        var d = Self(LINK_POINT, TURN_CONE, at, at)
        d.turn_axis = axis_a
        d.turn_axis_b = axis_b.value() if axis_b else axis_a
        d.cone = cone
        d.angle = twist
        return d^

    @staticmethod
    def gear(ratio: Real, axis_a: VT[Self.D] = unit_axis[Self.D](0), axis_b: VT[Self.D] = unit_axis[Self.D](0)) -> Self:
        """The bodies' turns about their own axes, each fixed in its body,
        keep `ratio` * turn of a + turn of b at 0: b turns `ratio` times as
        fast as a, the other way round (two spur gears); a ratio below 0
        turns them the same way (a belt). It holds no positions: each body
        needs its own hinge. Limits on `angle` instead of the 0 are a play
        between the teeth."""
        var o = VT[Self.D](0)
        var d = Self(LINK_FREE, TURN_GEAR, o, o)
        d.turn_axis = axis_a
        d.turn_axis_b = axis_b
        d.ratio = ratio
        d.angle = AxisDrive(0, 0)
        return d^

    @staticmethod
    def pulley(
        at: VT[Self.D], at_b: VT[Self.D], over_a: VT[Self.D], over_b: VT[Self.D], length: Real, ratio: Real = 1
    ) -> Self:
        """A rope from `at` on a over the fixed points `over_a` and `over_b`
        to `at_b` on b: distance of a + `ratio` * distance of b is at most
        `length`. A ratio of 2 is a block and tackle: b moves half as far and
        carries twice the force."""
        var d = Self(LINK_PULLEY, TURN_FREE, at, at_b)
        d.over_a = over_a
        d.over_b = over_b
        d.ratio = ratio
        d.travel = AxisDrive(hi=length)
        return d^

    @staticmethod
    def by_axis(at: VT[Self.D], frame: RotT[Self.D] = rot_identity[Self.D]()) -> Self:
        """Every axis of `frame` has its own drive in `axes`, all held at
        first (a weld). Turns are the parts of one rotation vector, each
        within half a turn."""
        var d = Self(LINK_AXES, TURN_AXES, at, at)
        d.frame = frame
        return d^

    def problem(self) -> String:
        """What is wrong with this definition; empty when nothing is."""
        if self.link < LINK_POINT or self.link > LINK_AXES or self.turn < TURN_LOCKED or self.turn > TURN_AXES:
            return "unknown link or turn"
        if (self.link == LINK_AXES) != (self.turn == TURN_AXES):
            return "a joint is set axis by axis as a whole"
        if not vfinite[Self.D](self.at) or not vfinite[Self.D](self.at_b):
            return "the joining points must be finite"
        var la = vdot[Self.D](self.link_axis, self.link_axis)
        var ta = vdot[Self.D](self.turn_axis, self.turn_axis)
        if self.link == LINK_AXIS and not (la > 1e-12 and isfinite(la)):
            return "the link axis must be finite and not 0"
        var tb = vdot[Self.D](self.turn_axis_b, self.turn_axis_b)
        var two = self.turn == TURN_CONE or (Self.D != 2 and (self.turn == TURN_GEAR or self.turn == TURN_CROSS))
        if (two or (Self.D != 2 and self.turn == TURN_AXIS)) and not (ta > 1e-12 and isfinite(ta)):
            return "the turn axis must be finite and not 0"
        if two and not (tb > 1e-12 and isfinite(tb)):
            return "the turn axis of b must be finite and not 0"
        if self.turn == TURN_CROSS:
            comptime if Self.D == 2:
                return "a universal joint needs a second axis to turn about, which 2D does not have"
            else:
                var c = cross(rebind[Vec3](self.turn_axis), rebind[Vec3](self.turn_axis_b))
                if dot(c, c) < 1e-4 * ta * tb:
                    return "the two axes of a universal joint must not be parallel"
        if self.turn == TURN_CONE and not (self.cone >= 0):
            return "a cone needs an angle >= 0"
        if (self.turn == TURN_GEAR or self.link == LINK_PULLEY) and (self.ratio == 0 or not isfinite(self.ratio)):
            return "a ratio must be finite and not 0"
        if self.link == LINK_PULLEY:
            if self.ratio < 0:
                return "the ratio of a pulley must be > 0"
            if not vfinite[Self.D](self.over_a) or not vfinite[Self.D](self.over_b):
                return "the points of a pulley must be finite"
        if self.link == LINK_AXES:
            for i in range(6):
                if not self.axes[i].valid():
                    return "a drive needs lo <= hi and finite values, forces and stiffness >= 0"
        if not self.travel.valid() or not self.angle.valid():
            return "a drive needs lo <= hi and finite values, forces and stiffness >= 0"
        if self.travel.acts() and not has_travel(self.link):
            return "a drive on a link that has no free coordinate"
        if self.angle.acts() and not (has_angle(self.turn) or (Self.D == 2 and self.turn == TURN_FREE)):
            return "a drive on a turn that is not about one axis"
        if Self.D == 2 and self.turn == TURN_CONE and self.angle.acts():
            return "a drive on the twist, which 2D does not have"
        if (self.link == LINK_LENGTH or self.link == LINK_PULLEY) and self.travel.hi < SHORTEST:
            return "a length below 1 mm: use LINK_POINT"
        if not (self.break_force > 0) or not (self.break_torque > 0):
            return "break thresholds must be > 0"
        return ""


@fieldwise_init
struct JointBody[D: Int](Copyable, ImplicitlyCopyable, Movable):
    """What a joint sees of a body: its state and how easily it moves. The
    inverse mass is per world axis, 0 on locked ones."""

    var c: VT[Self.D]
    var q: RotT[Self.D]
    var v: VT[Self.D]
    var w: BT[Self.D]
    var im: VT[Self.D]
    var ii: InvIT[Self.D]

    @always_inline
    def push(mut self, r: VT[Self.D], j: VT[Self.D]):
        self.v = self.v + j * self.im
        self.w = self.w + inv_i_apply[Self.D](self.ii, wedge[Self.D](r, j))

    @always_inline
    def spin(mut self, j: BT[Self.D]):
        self.w = self.w + inv_i_apply[Self.D](self.ii, j)

    @always_inline
    def speed_at(self, r: VT[Self.D]) -> VT[Self.D]:
        return self.v + ang_cross[Self.D](self.w, r)

    @always_inline
    def ease(self, r: VT[Self.D], n: VT[Self.D]) -> Real:
        """The speed along unit `n` at arm `r` that an impulse 1 along n
        there gives."""
        return vdot[Self.D](n * self.im, n) + inv_i_quad[Self.D](self.ii, wedge[Self.D](r, n))


@fieldwise_init
struct _Frames[D: Int](Copyable, ImplicitlyCopyable, Movable):
    """A joint's geometry at the bodies' current poses."""

    var ra: VT[Self.D]  # arm of the link's force on a
    var rb: VT[Self.D]
    var gap: VT[Self.D]  # origin b - origin a
    var axis: VT[Self.D]  # LINK_AXIS: the axis; LINK_LENGTH: a to b; LINK_PULLEY: fixed point to a
    var axis_b: VT[Self.D]  # LINK_PULLEY: fixed point to b
    var q: Real  # the link's coordinate
    var link: RotT[Self.D]  # LINK_AXIS: its x is the axis; LINK_AXES: all of them
    var turn: RotT[Self.D]  # a's turn frame
    var turn_b: RotT[Self.D]
    var spin: BT[Self.D]  # TURN_AXIS: unit direction of the angle


@always_inline
def _as_turn[D: Int](t: Vec3) -> BT[D]:
    comptime if D == 2:
        return BT[D](t[2])
    else:
        return rebind[BT[D]](t)


@fieldwise_init
struct _Rows(Copyable, ImplicitlyCopyable, Movable):
    """The two directions a CROSS or CONE acts in, in 3D: turning b against
    a at `w` changes the coordinate q0 at w . t0, and q1 at w . t1."""

    var t0: Vec3  # CROSS: about the common perpendicular; CONE: opens the swing
    var q0: Real  # CROSS: how far from square; CONE: the swing
    var t1: Vec3  # CONE: the twist
    var q1: Real


def _twist(ya: Vec3, za: Vec3, yb: Vec3, xa: Vec3, xb: Vec3, near: Real) -> Real:
    """The turn of b's frame about its x once a's frame is swung the short
    way so that the x axes agree; of all whole turns the one nearest to
    `near`."""
    var c = Real(1) + dot(xa, xb)
    if c < 1e-5:
        return near  # opposite axes: no short way
    var w = cross(xa, xb)
    var wy = cross(w, ya)
    var wz = cross(w, za)
    var y = ya + wy + cross(w, wy) / c
    var z = za + wz + cross(w, wz) / c
    var t = atan2(dot(yb, z), dot(yb, y))
    return t + 2 * PI * round((near - t) / (2 * PI))


struct Joint[D: Int](Copyable, Movable):
    comptime V = VT[Self.D]
    comptime B = BT[Self.D]
    comptime R = RotT[Self.D]
    comptime Body = JointBody[Self.D]
    comptime NB = Self.D * (Self.D - 1) // 2

    var alive: Bool
    var gen: UInt32
    var active: Bool  # solved this step
    var a: Int  # body slots
    var b: Int
    var link: Int
    var turn: Int
    var la: Self.V  # origins, from the centres of mass in the body frames
    var lb: Self.V
    var off: Real  # LINK_LENGTH, LINK_PULLEY on a plane: the part of the (a's) distance along the plane's normal
    var off_b: Real  # LINK_PULLEY: that of b's
    var over_a: Self.V  # LINK_PULLEY: the fixed points
    var over_b: Self.V
    var lever_a: Real  # LINK_PULLEY, TURN_GEAR: the weights of a and b in the sum
    var lever_b: Real
    var cone: Real
    var link_rot: Self.R  # in a: x is the link axis
    var turn_a: Self.R  # turn frames: x is the turn axis; they agree at angle 0
    var turn_b: Self.R
    var travel: AxisDrive
    var angle: AxisDrive  # TURN_CROSS: holds the axes square
    var axes: List[AxisDrive]  # set axis by axis: six, as in `JointDef.axes`; else none
    var mark_a: Self.R  # set axis by axis: the frame in a and in b; TURN_GEAR: how the bodies stood last
    var mark_b: Self.R
    var picked: SIMD[DType.int32, 4]  # by `joint_down`: which axes of the 3D joint these are
    var collide: Bool
    var break_force: Real
    var break_torque: Real
    var last_angle: Real  # counts whole turns; TURN_GEAR: the sum
    # accumulated impulses of the locked parts: world axes for POINT and
    # LOCKED, the frame's axes (lanes 1..) for AXIS; lane 1 for the swing of
    # CONE
    var held: Self.V
    var held_turn: Self.B
    # what b got over the step
    var total: Self.V
    var total_turn: Self.B

    def __init__(out self):
        """A weld of nothing; the fields are to be set."""
        self.alive = True
        self.gen = 0
        self.active = False
        self.a = -1
        self.b = -1
        self.link = LINK_POINT
        self.turn = TURN_LOCKED
        self.la = Self.V(0)
        self.lb = Self.V(0)
        self.off = 0
        self.off_b = 0
        self.over_a = Self.V(0)
        self.over_b = Self.V(0)
        self.lever_a = 1
        self.lever_b = 1
        self.cone = PI
        self.link_rot = rot_identity[Self.D]()
        self.turn_a = rot_identity[Self.D]()
        self.turn_b = rot_identity[Self.D]()
        self.travel = AxisDrive()
        self.angle = AxisDrive()
        self.axes = List[AxisDrive]()
        self.mark_a = rot_identity[Self.D]()
        self.mark_b = rot_identity[Self.D]()
        self.picked = SIMD[DType.int32, 4](0)
        self.collide = False
        self.break_force = Real.max
        self.break_torque = Real.max
        self.last_angle = 0
        self.held = Self.V(0)
        self.held_turn = Self.B(0)
        self.total = Self.V(0)
        self.total_turn = Self.B(0)

    def __init__(out self, d: JointDef[Self.D], a: Int, b: Int, ba: Self.Body, bb: Self.Body):
        self = Self()
        self.a = a
        self.b = b
        self.link = d.link
        # in 2D a free turn is a turn about the only axis
        self.turn = TURN_AXIS if Self.D == 2 and d.turn == TURN_FREE else d.turn
        var ia = rot_inv[Self.D](ba.q)
        var ib = rot_inv[Self.D](bb.q)
        var other = d.at_b if d.link == LINK_LENGTH or d.link == LINK_PULLEY else d.at
        self.la = rot_rotate[Self.D](ia, d.at - ba.c)
        self.lb = rot_rotate[Self.D](ib, other - bb.c)
        if d.link == LINK_AXIS:
            self.link_rot = rot_mul[Self.D](ia, rot_onto[Self.D](d.link_axis * (1 / vlen[Self.D](d.link_axis))))
        var frame = rot_identity[Self.D]()
        comptime if Self.D != 2:
            if d.turn != TURN_LOCKED and d.turn != TURN_FREE and d.turn != TURN_AXES:
                frame = rot_onto[Self.D](d.turn_axis * (1 / vlen[Self.D](d.turn_axis)))
        self.turn_a = rot_mul[Self.D](ia, frame)
        self.turn_b = rot_mul[Self.D](ib, frame)
        self.travel = d.travel
        self.angle = d.angle
        if d.link == LINK_PULLEY:
            self.over_a = d.over_a
            self.over_b = d.over_b
            self.lever_b = d.ratio
        if d.turn == TURN_GEAR:
            self.lever_a = d.ratio
            comptime if Self.D != 2:
                self.turn_b = rot_mul[Self.D](ib, rot_onto[Self.D](d.turn_axis_b * (1 / vlen[Self.D](d.turn_axis_b))))
        elif d.turn == TURN_CROSS:
            self.angle = AxisDrive(0, 0)
            self.turn_b = rot_mul[Self.D](ib, rot_onto[Self.D](d.turn_axis_b * (1 / vlen[Self.D](d.turn_axis_b))))
        elif d.turn == TURN_CONE:
            comptime if Self.D == 2:
                frame = rot_onto[Self.D](d.turn_axis * (1 / vlen[Self.D](d.turn_axis)))
            # b's frame: a's swung the short way, so that the twist is 0 now
            var xb = rot_rotate[Self.D](rot_inv[Self.D](frame), d.turn_axis_b * (1 / vlen[Self.D](d.turn_axis_b)))
            self.turn_a = rot_mul[Self.D](ia, frame)
            self.turn_b = rot_mul[Self.D](ib, rot_mul[Self.D](frame, rot_onto[Self.D](xb)))
            self.cone = d.cone
            if Self.D == 2:
                self.turn = TURN_AXIS
                self.angle = AxisDrive(-d.cone, d.cone) if d.cone < PI else AxisDrive()
            elif d.cone < 1e-3:
                self.turn = TURN_AXIS  # too narrow for a direction of the swing
        elif d.turn == TURN_AXES:
            self.mark_a = rot_mul[Self.D](ia, d.frame)
            self.mark_b = rot_mul[Self.D](ib, d.frame)
            for i in range(6):
                self.axes.append(d.axes[i])
            self._settle()
        self.collide = d.collide
        self.break_force = d.break_force
        self.break_torque = d.break_torque

    def _settle(mut self):
        """Set axis by axis: picks the simplest link and turn that do what
        the drives in `axes` ask for."""
        var free = 0
        var acting = 0
        var last = 0
        comptime for i in range(Self.D):
            if not self.axes[i].holds():
                free += 1
                last = i
                acting += 1 if self.axes[i].acts() else 0
        self.link_rot = self.mark_a
        self.travel = AxisDrive()
        if free == 0:
            self.link = LINK_POINT
        elif free == 1:
            self.link = LINK_AXIS
            self.link_rot = rot_mul[Self.D](self.mark_a, rot_onto[Self.D](unit_axis[Self.D](last)))
            self.travel = self.axes[last]
        else:
            self.link = LINK_FREE if free == Self.D and acting == 0 else LINK_AXES
        free = 0
        acting = 0
        last = 0
        comptime for i in range(Self.NB):
            if not self.axes[3 + i].holds():
                free += 1
                last = i
                acting += 1 if self.axes[3 + i].acts() else 0
        self.turn_a = self.mark_a
        self.turn_b = self.mark_b
        self.angle = AxisDrive()
        if free == 0:
            self.turn = TURN_LOCKED
        elif free == 1:
            self.turn = TURN_AXIS
            self.angle = self.axes[3 + last]
            comptime if Self.D != 2:
                var to = rot_onto[Self.D](unit_axis[Self.D](last))
                self.turn_a = rot_mul[Self.D](self.mark_a, to)
                self.turn_b = rot_mul[Self.D](self.mark_b, to)
        else:
            self.turn = TURN_FREE if free == Self.NB and acting == 0 else TURN_AXES
        self.forget()

    def forget(mut self):
        """Drops the impulses kept for the warm start."""
        self.held = Self.V(0)
        self.travel.forget()
        self.forget_turn()
        for i in range(len(self.axes)):
            self.axes[i].forget()

    def forget_turn(mut self):
        self.held_turn = Self.B(0)
        self.angle.forget()
        for i in range(3, len(self.axes)):
            self.axes[i].forget()

    def look(mut self, a: Self.Body, b: Self.Body):
        """Before a step: a gear counts from how the bodies stand now."""
        if self.turn == TURN_GEAR:
            self.mark_a = a.q
            self.mark_b = b.q

    def usable(self) -> Bool:
        """Are the kept impulses finite?"""
        var ok = vfinite[Self.D](self.held) and ang_finite[Self.D](self.held_turn)
        for i in range(len(self.axes)):
            ok = ok and isfinite(self.axes[i].impulse())
        return ok and isfinite(self.travel.impulse()) and isfinite(self.angle.impulse())

    def _frames(self, a: Self.Body, b: Self.Body) -> _Frames[Self.D]:
        var ra = rot_rotate[Self.D](a.q, self.la)
        var rb = rot_rotate[Self.D](b.q, self.lb)
        var gap = (b.c + rb) - (a.c + ra)
        var axis = Self.V(0)
        var axis_b = Self.V(0)
        var q: Real = 0
        var link = rot_identity[Self.D]()
        if self.link == LINK_AXIS:
            link = rot_mul[Self.D](a.q, self.link_rot)
            axis = rot_rotate[Self.D](link, unit_axis[Self.D](0))
            q = vdot[Self.D](gap, axis)
            # both forces act at b's origin: on one line, so no spin is made
            ra = ra + gap
        elif self.link == LINK_LENGTH:
            q = vlen[Self.D](gap)
            if self.off != 0:
                # the axis is then shorter than 1: the part of the force that is in the plane
                q = sqrt(q * q + self.off * self.off)
            axis = gap * (1 / q) if q > 1e-6 else unit_axis[Self.D](0)
        elif self.link == LINK_AXES:
            link = rot_mul[Self.D](a.q, self.link_rot)
            ra = ra + gap
        elif self.link == LINK_PULLEY:
            axis = a.c + ra - self.over_a
            axis_b = b.c + rb - self.over_b
            var l = sqrt(vdot[Self.D](axis, axis) + self.off * self.off)
            var l_b = sqrt(vdot[Self.D](axis_b, axis_b) + self.off_b * self.off_b)
            q = self.lever_a * l + self.lever_b * l_b
            axis = axis * (self.lever_a / l) if l > 1e-6 else Self.V(0)
            axis_b = axis_b * (self.lever_b / l_b) if l_b > 1e-6 else Self.V(0)
        var spin = Self.B(0)
        var turn = rot_mul[Self.D](a.q, self.turn_a)
        if self.turn == TURN_AXIS:
            comptime if Self.D == 2:
                spin = Self.B(1)
            else:
                spin = rebind[Self.B](rot_rotate[Self.D](turn, unit_axis[Self.D](0)))
        return _Frames[Self.D](ra, rb, gap, axis, axis_b, q, link, turn, rot_mul[Self.D](b.q, self.turn_b), spin)

    def _angle(self, f: _Frames[Self.D]) -> Real:
        """The angle of b's turn frame from a's, on the turn nearest to
        `last_angle`."""
        var t: Real
        comptime if Self.D == 2:
            t = rebind[Real](rot_log[Self.D](rot_mul[Self.D](f.turn_b, rot_inv[Self.D](f.turn))))
        else:
            var y = rebind[Vec3](rot_rotate[Self.D](f.turn, unit_axis[Self.D](1)))
            var z = rebind[Vec3](rot_rotate[Self.D](f.turn, unit_axis[Self.D](2)))
            var yb = rebind[Vec3](rot_rotate[Self.D](f.turn_b, unit_axis[Self.D](1)))
            t = atan2(dot(yb, z), dot(yb, y))
        return t + 2 * PI * round((self.last_angle - t) / (2 * PI))

    def _tilt(self, f: _Frames[Self.D]) -> Self.B:
        """TURN_AXIS in 3D: the rotation from a's turn axis to b's."""
        comptime if Self.D == 2:
            return Self.B(0)
        else:
            var x = rebind[Vec3](f.spin)
            var xb = rebind[Vec3](rot_rotate[Self.D](f.turn_b, unit_axis[Self.D](0)))
            var e = cross(x, xb)
            var s = sqrt(dot(e, e))
            if s < 1e-6:
                return rebind[Self.B](e)
            return rebind[Self.B](e * (atan2(s, dot(x, xb)) / s))

    def _rows(self, f: _Frames[Self.D]) -> _Rows:
        """TURN_CROSS and TURN_CONE."""
        var zero = Vec3(0, 0, 0, 0)
        comptime if Self.D == 2:
            return _Rows(zero, 0, zero, 0)
        else:
            var qa = rebind[Quat](f.turn)
            var qb = rebind[Quat](f.turn_b)
            var xa = qa.rotate(Vec3(1, 0, 0, 0))
            var xb = qb.rotate(Vec3(1, 0, 0, 0))
            var c = dot(xa, xb)
            var n = cross(xa, xb)
            var l = sqrt(dot(n, n))
            if self.turn == TURN_CROSS:
                # folded flat there is no perpendicular to turn about
                return _Rows(n * (-1 / l) if l > 1e-6 else zero, atan2(c, l), zero, 0)
            var ya = qa.rotate(Vec3(0, 1, 0, 0))
            var t = _twist(ya, qa.rotate(Vec3(0, 0, 1, 0)), qb.rotate(Vec3(0, 1, 0, 0)), xa, xb, self.last_angle)
            # swung nearly all the way round, a small swing is a large twist
            var about = (xa + xb) / (1 + c) if c > -0.9 else zero
            return _Rows(n / l if l > 1e-6 else ya, atan2(l, c), about, t)

    def _turned(self, f: _Frames[Self.D]) -> Self.B:
        """TURN_AXES: the rotation vector of b's frame in a's."""
        return rot_log[Self.D](rot_mul[Self.D](rot_inv[Self.D](f.turn), f.turn_b))

    def _axis_row(self, f: _Frames[Self.D], turned: Self.B, k: Int) -> Self.B:
        """The direction in which turning b against a changes `turned[k]` and
        no other part of it: row k of the inverse of the left Jacobian of the
        exponential map. (The axis itself while only one part is not 0.)"""
        comptime if Self.D == 2:
            return Self.B(1)
        else:
            var p = rebind[Vec3](turned)
            var e = rebind[Vec3](unit_axis[Self.D](k))
            var t = sqrt(dot(p, p))
            var c: Real = 1.0 / 12
            if t > 0.05:
                c = 1 / (t * t) - (1 + cos(t)) / (2 * t * sin(t)) if t < 3.1 else 1 / (PI * PI)
            var pe = cross(p, e)
            return rebind[Self.B](rebind[Quat](f.turn).rotate(e + pe * 0.5 + cross(p, pe) * c))

    def _gear_axes(self, f: _Frames[Self.D]) -> Tuple[Self.B, Self.B]:
        """The axes of a and b, each times its weight."""
        comptime if Self.D == 2:
            return (Self.B(self.lever_a), Self.B(self.lever_b))
        else:
            var x = unit_axis[Self.D](0)
            var ta = rebind[Self.B](rot_rotate[Self.D](f.turn, x)) * self.lever_a
            return (ta, rebind[Self.B](rot_rotate[Self.D](f.turn_b, x)) * self.lever_b)

    def coordinates(self, a: Self.Body, b: Self.Body) -> Tuple[Real, Real]:
        """(travel, distance or sum of them, angle, twist or sum of turns);
        0 where the joint has none."""
        var f = self._frames(a, b)
        if self.turn == TURN_GEAR:
            return (f.q, self.last_angle)
        if self.turn == TURN_CONE:
            return (f.q, self._rows(f).q1)
        return (f.q, self._angle(f) if self.turn == TURN_AXIS else Real(0))

    def swing(self, a: Self.Body, b: Self.Body) -> Real:
        """TURN_CONE: the angle between the axes."""
        return self._rows(self._frames(a, b)).q0

    def by_axis(self, a: Self.Body, b: Self.Body) -> Array[Real, 6]:
        """Set axis by axis: where it is on each."""
        var out = Array[Real, 6](fill=Real(0))
        var fa = rot_mul[Self.D](a.q, self.mark_a)
        var gap = b.c + rot_rotate[Self.D](b.q, self.lb) - a.c - rot_rotate[Self.D](a.q, self.la)
        var g = rot_rotate[Self.D](rot_inv[Self.D](fa), gap)
        var t = rot_log[Self.D](rot_mul[Self.D](rot_inv[Self.D](fa), rot_mul[Self.D](b.q, self.mark_b)))
        comptime for i in range(Self.D):
            out[i] = g[i]
        comptime for i in range(Self.NB):
            out[3 + i] = t[i]
        return out^

    def error(self, a: Self.Body, b: Self.Body) -> Real:
        """How far the joint is from what it holds, in metres."""
        var f = self._frames(a, b)
        if self.link == LINK_POINT:
            return vlen[Self.D](f.gap)
        if self.link == LINK_AXES:
            var sum: Real = 0
            comptime for i in range(Self.D):
                var o = self.axes[i].over(vdot[Self.D](f.gap, rot_rotate[Self.D](f.link, unit_axis[Self.D](i))))
                sum += o * o
            return sqrt(sum)
        var over = self.travel.over(f.q)
        if self.link == LINK_AXIS:
            return max(vlen[Self.D](f.gap - f.axis * f.q), over)
        return over

    def turn_error(self, a: Self.Body, b: Self.Body) -> Real:
        """How far the turn is from what the joint holds, in radians."""
        return self._turn_error(self._frames(a, b))

    def _turn_error(self, f: _Frames[Self.D]) -> Real:
        if self.turn == TURN_LOCKED:
            return ang_speed[Self.D](rot_log[Self.D](rot_mul[Self.D](f.turn_b, rot_inv[Self.D](f.turn))))
        if self.turn == TURN_AXIS:
            return max(ang_speed[Self.D](self._tilt(f)), self.angle.over(self._angle(f)))
        if self.turn == TURN_GEAR:
            return self.angle.over(self.last_angle)
        if self.turn == TURN_CROSS:
            return abs(self._rows(f).q0)
        if self.turn == TURN_CONE:
            var r = self._rows(f)
            return max(r.q0 - self.cone, self.angle.over(r.q1))
        var worst: Real = 0
        if self.turn == TURN_AXES:
            var t = self._turned(f)
            comptime for i in range(Self.NB):
                worst = max(worst, self.axes[3 + i].over(t[i]))
        return worst

    def _impulses(self, f: _Frames[Self.D]) -> Tuple[Self.V, Self.B]:
        """All kept impulses on b, in world axes. a gets the opposite, except
        of LINK_PULLEY and TURN_GEAR."""
        var p = f.axis * self.travel.impulse()
        if self.link == LINK_POINT:
            p = self.held
        elif self.link == LINK_PULLEY:
            p = f.axis_b * self.travel.impulse()
        elif self.link == LINK_AXES:
            var on = Self.V(0)
            comptime for i in range(Self.D):
                on[i] = self.axes[i].impulse()
            p = rot_rotate[Self.D](f.link, on)
        elif self.link == LINK_AXIS:
            p = p + rot_rotate[Self.D](f.link, self.held)
        var t = self.held_turn
        if self.turn == TURN_AXIS:
            comptime if Self.D == 2:
                t = Self.B(self.angle.impulse())
            else:
                t = rebind[Self.B](rot_rotate[Self.D](f.turn, rebind[Self.V](self.held_turn))) + f.spin * self.angle.impulse()
        elif self.turn == TURN_GEAR:
            t = self._gear_axes(f)[1] * self.angle.impulse()
        elif self.turn == TURN_CROSS:
            t = _as_turn[Self.D](self._rows(f).t0) * self.angle.impulse()
        elif self.turn == TURN_CONE:
            var r = self._rows(f)
            t = _as_turn[Self.D](r.t1) * self.angle.impulse() - _as_turn[Self.D](r.t0) * self._swing_held()
        elif self.turn == TURN_AXES:
            var turned = self._turned(f)
            comptime for i in range(Self.NB):
                t = t + self._axis_row(f, turned, i) * self.axes[3 + i].impulse()
        return (p, t)

    @always_inline
    def _swing_held(self) -> Real:
        """TURN_CONE: the kept impulse that closes the swing."""
        comptime if Self.D == 2:
            return 0
        else:
            return self.held_turn[1]

    def warm_start(self, mut a: Self.Body, mut b: Self.Body):
        var f = self._frames(a, b)
        var j = self._impulses(f)
        a.push(f.ra, f.axis * self.travel.impulse() if self.link == LINK_PULLEY else -j[0])
        b.push(f.rb, j[0])
        a.spin(self._gear_axes(f)[0] * self.angle.impulse() if self.turn == TURN_GEAR else -j[1])
        b.spin(j[1])

    def book(mut self, a: Self.Body, b: Self.Body):
        """After a substep: adds what it gave b, and follows the angle."""
        var f = self._frames(a, b)
        var j = self._impulses(f)
        self.total = self.total + j[0]
        self.total_turn = self.total_turn + j[1]
        if self.turn == TURN_AXIS:
            self.last_angle = self._angle(f)
        elif self.turn == TURN_CONE:
            self.last_angle = self._rows(f).q1
        elif self.turn == TURN_GEAR:
            var t = self._gear_axes(f)
            self.last_angle += bdot[Self.D](rot_log[Self.D](rot_mul[Self.D](a.q, rot_inv[Self.D](self.mark_a))), t[0])
            self.last_angle += bdot[Self.D](rot_log[Self.D](rot_mul[Self.D](b.q, rot_inv[Self.D](self.mark_b))), t[1])
            self.look(a, b)

    def _solve_slider(
        mut self, mut a: Self.Body, mut b: Self.Body, f: _Frames[Self.D], h: Real, soft: Soft, use_bias: Bool, max_push: Real
    ):
        """AXIS + LOCKED: the D - 1 equations across the axis and those of
        the turn as one block, and the travel with it. One after the other
        they undo each other: a force across at b's origin has an arm on a as
        long as the travel, so it turns a far more than it moves it (#307).

        The force across is taken at the point of the axis where it hardly
        turns the bodies against each other (in 2D not at all), which keeps
        the block well conditioned however long the travel; a force moved
        along the axis is the same force and a turn (`off`)."""
        var rate = soft.bias_rate if use_bias else Real(0)
        var ms = soft.mass_scale if use_bias else Real(1)
        var js = soft.impulse_scale if use_bias else Real(0)
        var ia = inv_i_trace[Self.D](a.ii)
        var ib = inv_i_trace[Self.D](b.ii)
        var spin_floor = LOCKED_ROW * (ia + ib)
        var push_floor = LOCKED_ROW * (a.im.reduce_max() + b.im.reduce_max())
        var t: Real = 0
        if ia + ib > 0:
            t = -(vdot[Self.D](f.ra, f.axis) * ia + vdot[Self.D](f.rb, f.axis) * ib) / (ia + ib)
        var off = f.axis * t
        var ra = f.ra + off
        var rb = f.rb + off

        comptime N = Self.D - 1 + Self.NB
        comptime W = 2 if Self.D == 2 else 8
        comptime Row = SIMD[WorldType, W]
        var across = Array[Self.V, Self.D](fill=Self.V(0))
        comptime for i in range(1, Self.D):
            across[i] = rot_rotate[Self.D](f.link, unit_axis[Self.D](i))
        var rows = Array[Row, N](fill=Row(0))
        comptime for i in range(Self.NB):
            var e = Self.B(0)
            e[i] = 1
            var turned = inv_i_apply[Self.D](a.ii, e) + inv_i_apply[Self.D](b.ii, e)
            comptime for j in range(Self.NB):
                rows[i][j] = turned[j]
        comptime for i in range(1, Self.D):
            comptime r = Self.NB + i - 1
            var wa = inv_i_apply[Self.D](a.ii, wedge[Self.D](ra, across[i]))
            var wb = inv_i_apply[Self.D](b.ii, wedge[Self.D](rb, across[i]))
            comptime for j in range(Self.NB):
                rows[r][j] = wa[j] + wb[j]
                rows[j][r] = wa[j] + wb[j]
            var moved = across[i] * (a.im + b.im) + ang_cross[Self.D](wa, ra) + ang_cross[Self.D](wb, rb)
            comptime for j in range(1, Self.D):
                rows[r][Self.NB + j - 1] = vdot[Self.D](moved, across[j])
        # Moves and turns differ by the square of the bodies' size, 1e6 for a
        # body of 1 mm: every row is scaled to 1 on the diagonal. One that is
        # locked is left out.
        var scale = Row(0)
        comptime for i in range(N):
            if rows[i][i] > (spin_floor if i < Self.NB else push_floor):
                scale[i] = 1 / sqrt(rows[i][i])
        comptime for i in range(N):
            rows[i] = rows[i] * scale * scale[i]

        def speeds(spin: Self.B, rel: Self.V) {across} -> Row:
            var o = Row(0)
            comptime for i in range(Self.NB):
                o[i] = spin[i]
            comptime for i in range(1, Self.D):
                o[Self.NB + i - 1] = vdot[Self.D](rel, across[i])
            return o

        def give(mut j: Self, mut a: Self.Body, mut b: Self.Body, x: Row, along: Self.V) {across, off, ra, rb}:
            var push = Self.V(0)
            comptime for i in range(1, Self.D):
                j.held[i] += x[Self.NB + i - 1]
                push = push + across[i] * x[Self.NB + i - 1]
            var turn = Self.B(0)
            comptime for i in range(Self.NB):
                turn[i] = x[i]
            j.held_turn = j.held_turn + turn + wedge[Self.D](off, push)
            a.push(ra, -(push + along))
            b.push(rb, push + along)
            a.spin(-turn)
            b.spin(turn)

        var err = rot_log[Self.D](rot_mul[Self.D](f.turn_b, rot_inv[Self.D](f.turn))) * rate
        var back = err * min(Real(1), MAX_TURN_BACK / max(ang_speed[Self.D](err), Real(1e-9)))
        var close = (f.gap - f.axis * f.q) * rate
        close = close * min(Real(1), max_push / max(vlen[Self.D](close), Real(1e-9)))
        close = close + ang_cross[Self.D](back, off)
        var need = speeds(b.w - a.w + back, b.speed_at(rb) - a.speed_at(ra) + close)
        # what is kept, as a force at the point and a turn
        var had = Self.V(0)
        comptime for i in range(1, Self.D):
            had = had + across[i] * self.held[i]
        var kept = speeds(self.held_turn - wedge[Self.D](off, had), had)
        var x = -solve_symmetric[N, W](rows, need * scale) * scale * ms - kept * js
        var along = Self.V(0)
        if self.travel.acts():
            # An impulse along the axis comes with what the block answers to
            # it (`answer`), and starts from the speed the block leaves: so
            # the travel reaches its aim and does not disturb the block. The
            # block gives up the part `js` of all it holds, this answer too.
            var wa = inv_i_apply[Self.D](a.ii, wedge[Self.D](ra, f.axis))
            var wb = inv_i_apply[Self.D](b.ii, wedge[Self.D](rb, f.axis))
            var moved = f.axis * (a.im + b.im) + ang_cross[Self.D](wa, ra) + ang_cross[Self.D](wb, rb)
            var row = speeds(wa + wb, moved)
            var answer = -solve_symmetric[N, W](rows, row * scale) * scale * (1 - js)
            var k = vdot[Self.D](moved, f.axis) + (row * answer).reduce_add()
            if k > push_floor:
                var v = vdot[Self.D](b.speed_at(rb) - a.speed_at(ra), f.axis) + (row * x).reduce_add()
                var j = self.travel.solve(f.q, v, k, h, soft, use_bias, max_push)
                x += answer * j
                along = f.axis * j
        give(self, a, b, x, along)

    def solve(mut self, mut a: Self.Body, mut b: Self.Body, h: Real, soft: Soft, use_bias: Bool, max_push: Real):
        """One pass: drives first, then the turn, then the link, so that what
        holds the bodies together has the last word. Errors are taken back
        at no more than `max_push` m/s and `MAX_TURN_BACK`."""
        var f = self._frames(a, b)
        var rate = soft.bias_rate if use_bias else Real(0)
        var ms = soft.mass_scale if use_bias else Real(1)
        var js = soft.impulse_scale if use_bias else Real(0)

        var spin_floor = LOCKED_ROW * (inv_i_trace[Self.D](a.ii) + inv_i_trace[Self.D](b.ii))
        var push_floor = LOCKED_ROW * (a.im.reduce_max() + b.im.reduce_max())

        if self.turn == TURN_LOCKED and self.link == LINK_AXIS:
            self._solve_slider(a, b, f, h, soft, use_bias, max_push)
            return
        if self.turn == TURN_AXIS and self.angle.acts():
            var k = inv_i_quad[Self.D](a.ii, f.spin) + inv_i_quad[Self.D](b.ii, f.spin)
            if k > spin_floor:
                var v = bdot[Self.D](b.w - a.w, f.spin)
                var j = self.angle.solve(self._angle(f), v, k, h, soft, use_bias, MAX_TURN_BACK)
                a.spin(f.spin * -j)
                b.spin(f.spin * j)
        elif self.turn == TURN_GEAR and self.angle.acts():
            var t = self._gear_axes(f)
            var k = inv_i_quad[Self.D](a.ii, t[0]) + inv_i_quad[Self.D](b.ii, t[1])
            if k > spin_floor:
                var v = bdot[Self.D](a.w, t[0]) + bdot[Self.D](b.w, t[1])
                var j = self.angle.solve(self.last_angle, v, k, h, soft, use_bias, MAX_TURN_BACK)
                a.spin(t[0] * j)
                b.spin(t[1] * j)
        if self.link == LINK_PULLEY:
            var k = a.ease(f.ra, f.axis) + b.ease(f.rb, f.axis_b)
            if self.travel.acts() and k > push_floor:
                var v = vdot[Self.D](a.speed_at(f.ra), f.axis) + vdot[Self.D](b.speed_at(f.rb), f.axis_b)
                var j = self.travel.solve(f.q, v, k, h, soft, use_bias, max_push)
                a.push(f.ra, f.axis * j)
                b.push(f.rb, f.axis_b * j)
        elif has_travel(self.link) and self.travel.acts():
            var k = a.ease(f.ra, f.axis) + b.ease(f.rb, f.axis)
            if k > push_floor:
                var v = vdot[Self.D](b.speed_at(f.rb) - a.speed_at(f.ra), f.axis)
                var j = f.axis * self.travel.solve(f.q, v, k, h, soft, use_bias, max_push)
                a.push(f.ra, -j)
                b.push(f.rb, j)

        if self.turn == TURN_LOCKED:
            var err = rot_log[Self.D](rot_mul[Self.D](f.turn_b, rot_inv[Self.D](f.turn))) * rate
            var back = err * min(Real(1), MAX_TURN_BACK / max(ang_speed[Self.D](err), Real(1e-9)))
            var rows = Array[Self.B, Self.NB](fill=Self.B(0))
            comptime for i in range(Self.NB):
                var e = Self.B(0)
                e[i] = 1
                rows[i] = inv_i_apply[Self.D](a.ii, e) + inv_i_apply[Self.D](b.ii, e)
            var need = -(b.w - a.w + back) * ms
            var j = solve_symmetric[Self.NB, BivW[Self.D]](rows, need) - self.held_turn * js
            self.held_turn = self.held_turn + j
            a.spin(-j)
            b.spin(j)
        elif self.turn == TURN_AXIS:
            comptime if Self.D != 2:
                var err = self._tilt(f) * rate
                var back = err * min(Real(1), MAX_TURN_BACK / max(ang_speed[Self.D](err), Real(1e-9)))
                comptime for i in range(1, 3):
                    var t = rebind[Self.B](rot_rotate[Self.D](f.turn, unit_axis[Self.D](i)))
                    var k = inv_i_quad[Self.D](a.ii, t) + inv_i_quad[Self.D](b.ii, t)
                    if k > spin_floor:
                        var v = bdot[Self.D](b.w - a.w + back, t)
                        var j = -ms * v / k - js * self.held_turn[i]
                        self.held_turn[i] += j
                        a.spin(t * -j)
                        b.spin(t * j)
        elif self.turn == TURN_CROSS or self.turn == TURN_CONE:
            var r = self._rows(f)
            var t1 = _as_turn[Self.D](r.t1)
            var k1 = inv_i_quad[Self.D](a.ii, t1) + inv_i_quad[Self.D](b.ii, t1)
            if self.turn == TURN_CONE and self.angle.acts() and k1 > spin_floor:
                var j = self.angle.solve(r.q1, bdot[Self.D](b.w - a.w, t1), k1, h, soft, use_bias, MAX_TURN_BACK)
                a.spin(t1 * -j)
                b.spin(t1 * j)
            var t0 = _as_turn[Self.D](r.t0)
            var k0 = inv_i_quad[Self.D](a.ii, t0) + inv_i_quad[Self.D](b.ii, t0)
            if k0 > spin_floor:
                var v = bdot[Self.D](b.w - a.w, t0)
                var j: Real
                if self.turn == TURN_CROSS:
                    j = self.angle.solve(r.q0, v, k0, h, soft, use_bias, MAX_TURN_BACK)
                else:
                    var had = self._swing_held()
                    var now = AxisDrive._side(had, self.cone - r.q0, -v, 1 / k0, h, soft, use_bias, MAX_TURN_BACK)
                    j = had - now
                    comptime if Self.D != 2:
                        self.held_turn[1] = now
                a.spin(t0 * -j)
                b.spin(t0 * j)
        elif self.turn == TURN_AXES:
            var turned = self._turned(f)
            comptime for i in range(Self.NB):
                if self.axes[3 + i].acts():
                    var t = self._axis_row(f, turned, i)
                    var k = inv_i_quad[Self.D](a.ii, t) + inv_i_quad[Self.D](b.ii, t)
                    if k > spin_floor:
                        var v = bdot[Self.D](b.w - a.w, t)
                        var j = self.axes[3 + i].solve(turned[i], v, k, h, soft, use_bias, MAX_TURN_BACK)
                        a.spin(t * -j)
                        b.spin(t * j)

        var close = f.gap * rate
        if self.link == LINK_AXIS:
            close = close - f.axis * (f.q * rate)
        close = close * min(Real(1), max_push / max(vlen[Self.D](close), Real(1e-9)))
        if self.link == LINK_POINT:
            var rows = Array[Self.V, Self.D](fill=Self.V(0))
            comptime for i in range(Self.D):
                var e = unit_axis[Self.D](i)
                rows[i] = e * (a.im + b.im)
                rows[i] = rows[i] + ang_cross[Self.D](inv_i_apply[Self.D](a.ii, wedge[Self.D](f.ra, e)), f.ra)
                rows[i] = rows[i] + ang_cross[Self.D](inv_i_apply[Self.D](b.ii, wedge[Self.D](f.rb, e)), f.rb)
            var need = -(b.speed_at(f.rb) - a.speed_at(f.ra) + close) * ms
            var j = solve_symmetric[Self.D, PadW[Self.D]](rows, need) - self.held * js
            self.held = self.held + j
            a.push(f.ra, -j)
            b.push(f.rb, j)
        elif self.link == LINK_AXIS:
            comptime for i in range(1, Self.D):
                var n = rot_rotate[Self.D](f.link, unit_axis[Self.D](i))
                var k = a.ease(f.ra, n) + b.ease(f.rb, n)
                if k > push_floor:
                    var v = vdot[Self.D](b.speed_at(f.rb) - a.speed_at(f.ra) + close, n)
                    var j = -ms * v / k - js * self.held[i]
                    self.held[i] += j
                    a.push(f.ra, n * -j)
                    b.push(f.rb, n * j)
        elif self.link == LINK_AXES:
            comptime for i in range(Self.D):
                if self.axes[i].acts():
                    var n = rot_rotate[Self.D](f.link, unit_axis[Self.D](i))
                    var k = a.ease(f.ra, n) + b.ease(f.rb, n)
                    if k > push_floor:
                        var v = vdot[Self.D](b.speed_at(f.rb) - a.speed_at(f.ra), n)
                        var j = self.axes[i].solve(vdot[Self.D](f.gap, n), v, k, h, soft, use_bias, max_push)
                        a.push(f.ra, n * -j)
                        b.push(f.rb, n * j)


comptime ON_PLANE: Real = 0.01
"""How far (sine of the angle) an axis may be from the plane's normal, or
from the plane, and still be taken to be on it."""


@always_inline
def _slant(e: Vec3) -> Real:
    """Sine of the angle between a unit vector and the normal."""
    return sqrt(e[0] * e[0] + e[1] * e[1])


def _turn_reach(j: Joint[3], fa: Quat, fb: Quat) -> Tuple[Real, Real]:
    """How far b's turn frame `fb` may turn about z, one way and the other,
    before the joint is further out than it is now; -+Real.max when it may
    turn half way round."""
    var o = Vec3(0, 0, 0, 0)

    def out(t: Real) {j, fa, fb, o} -> Real:
        var turned = Quat.from_axis_angle(Vec3(0, 0, 1, 0), t) * fb
        return j._turn_error(_Frames[3](o, o, o, o, o, 0, Quat.identity(), fa, turned, o))

    var most = max(out(0), Real(0)) + 1e-4
    var ends = Vec2(0, 0)
    for way in range(2):
        var sign = Real(-1) if way == 0 else Real(1)
        var last: Real = 0
        ends[way] = sign * Real.max
        for k in range(1, 181):
            var t = sign * Real(k) * (PI / 180)
            if out(t) > most:
                var far = t
                for _ in range(20):
                    var mid = (last + far) * 0.5
                    if out(mid) > most:
                        far = mid
                    else:
                        last = mid
                ends[way] = last
                break
            last = t
    return (ends[0], ends[1])


def _axes_down(j: Joint[3], frame: Quat, gap: Vec3, mut d: Joint[2]):
    """LINK_AXES, its axes turned into the plane's frame, b's origin `gap`
    from a's. Leaves `d` a point when the axes do not fit."""
    var e = Array[Vec3, 3](fill=Vec3(0, 0, 0, 0))
    for i in range(3):
        e[i] = frame.rotate(unit_axis[3](i))
    for i in range(3):
        if sqrt(e[i][0] * e[i][0] + e[i][1] * e[i][1]) < ON_PLANE:
            # one axis along the normal: the other two are the plane's
            var x = 1 if i == 0 else 0
            var y = 1 if i == 2 else 2
            var side = e[y][1] * e[x][0] - e[y][0] * e[x][1]
            d.link = LINK_AXES
            d.link_rot = rot_onto[2](Vec2(e[x][0], e[x][1]) * (1 / sqrt(e[x][0] * e[x][0] + e[x][1] * e[x][1])))
            d.axes = List[AxisDrive](length=6, fill=AxisDrive())
            d.axes[0] = j.axes[x]
            d.axes[1] = j.axes[y] if side > 0 else j.axes[y].flipped()
            d.picked = SIMD[DType.int32, 4](Int32(x), Int32(y), Int32(1 if side > 0 else -1), Int32(0))
            return
    for i in range(3):
        if j.axes[i].lo != j.axes[i].hi:
            continue
        # held along a slanted axis: what is left of the plane is a line
        var l = sqrt(e[i][0] * e[i][0] + e[i][1] * e[i][1])
        var along = Vec2(-e[i][1], e[i][0]) / l
        var lo = -Real.max
        var hi = Real.max
        for k in range(3):
            var c = along[0] * e[k][0] + along[1] * e[k][1]
            if k == i or abs(c) < ON_PLANE:
                continue
            var q = dot(gap, e[k])
            var one = (j.axes[k].lo - q) / c if j.axes[k].lo > -Real.max else -Real.max * (Real(1) if c > 0 else Real(-1))
            var two = (j.axes[k].hi - q) / c if j.axes[k].hi < Real.max else Real.max * (Real(1) if c > 0 else Real(-1))
            lo = max(lo, min(one, two))
            hi = min(hi, max(one, two))
        lo = min(lo, Real(0))
        hi = max(hi, Real(0))
        if hi - lo > SHORTEST:
            d.link = LINK_AXIS
            d.link_rot = rot_onto[2](along)
            d.travel = AxisDrive(lo, hi)
        return


def joint_down(
    j: Joint[3], pa: Vec3, qa: Quat, pb: Vec3, qb: Quat, o: Vec3, u: Vec3, v: Vec3, n: Vec3
) -> Tuple[Joint[2], Real]:
    """A 3D joint as two bodies on the plane (u, v, n) through `o` have it. `pa` and `qa`
    are the centre and orientation of a in the plane's frame, `pb` and `qb`
    those of b; their 2D bodies stand at angle 0. On the plane the bodies
    keep their heights and turn only about n, and the 2D joint allows exactly
    those of these poses that the 3D joint allows.

      hinge axis along n       a hinge; else no turn is possible: locked
      slider axis in the plane a slider; else no travel is possible: a point
      length, pulley           the lengths, with the heights' part of them fixed
      gear                     a gear; an axis counts by its part along n
      universal                free if one axis is along n; else no turn is possible
      cone and twist, a range  a hinge with limits where the 3D joint would stop
      about several axes
      a drive on several axes  the same on the plane's two axes if one of them is
                               along n; a slider if one of them is held; else a
                               point (the one case that allows less)

    Of drives that have no coordinate of their own on the plane only the
    limits act there. Returns the joint, its bodies not set, and the sign
    that takes the 3D angle to the 2D one (an axis along -n turns the other
    way), 0 if they are not the same angle."""
    var d = Joint[2]()
    d.collide = j.collide
    d.break_force = j.break_force
    d.break_torque = j.break_torque
    var sign: Real = 1

    # the link
    var oa = qa.rotate(j.la)
    var ob = qb.rotate(j.lb)
    d.la = Vec2(oa[0], oa[1])
    d.lb = Vec2(ob[0], ob[1])
    var held = Vec3(dot(j.held, u), dot(j.held, v), dot(j.held, n), 0)
    if j.link == LINK_LENGTH:
        d.link = LINK_LENGTH
        d.travel = j.travel
        d.off = (pb[2] + ob[2]) - (pa[2] + oa[2])
    elif j.link == LINK_PULLEY:
        var ga = j.over_a - o
        var gb = j.over_b - o
        d.link = LINK_PULLEY
        d.travel = j.travel
        d.over_a = Vec2(dot(ga, u), dot(ga, v))
        d.over_b = Vec2(dot(gb, u), dot(gb, v))
        d.off = pa[2] + oa[2] - dot(ga, n)
        d.off_b = pb[2] + ob[2] - dot(gb, n)
        d.lever_a = j.lever_a
        d.lever_b = j.lever_b
    elif j.link == LINK_FREE:
        d.link = LINK_FREE
    elif j.link == LINK_AXES:
        _axes_down(j, qa * j.link_rot, (pb + ob) - (pa + oa), d)
        if d.link != LINK_AXES:
            d.la = Vec2(pb[0] + ob[0] - pa[0], pb[1] + ob[1] - pa[1])
    elif j.link == LINK_AXIS:
        var frame = qa * j.link_rot
        var ax = frame.rotate(Vec3(1, 0, 0, 0))
        held = frame.rotate(j.held)
        if abs(ax[2]) < ON_PLANE:
            d.link = LINK_AXIS
            d.link_rot = rot_onto[2](Vec2(ax[0], ax[1]) * (1 / sqrt(ax[0] * ax[0] + ax[1] * ax[1])))
            d.travel = j.travel
            d.held[1] = vdot[2](Vec2(held[0], held[1]), d.link_rot.rotate(Vec2(0, 1)))
        else:
            d.la = Vec2(pb[0] + ob[0] - pa[0], pb[1] + ob[1] - pa[1])
            held = held + ax * j.travel.impulse()
    if d.link == LINK_POINT:
        d.held = Vec2(held[0], held[1])

    # the turn
    var fa = qa * j.turn_a
    var fb = qb * j.turn_b
    var r = fb * fa.conjugate()
    var about_n = Real(2) * atan2(r.z, r.w)
    var xa = fa.rotate(Vec3(1, 0, 0, 0))
    var xb = fb.rotate(Vec3(1, 0, 0, 0))
    if j.turn == TURN_GEAR:
        d.turn = TURN_GEAR
        d.lever_a = j.lever_a * xa[2]
        d.lever_b = j.lever_b * xb[2]
        d.angle = j.angle
        d.last_angle = j.last_angle
    elif j.turn == TURN_CROSS or j.turn == TURN_CONE or j.turn == TURN_AXES:
        # the 3D angle that turning about n changes alone, if there is one
        var own = -1
        var drive = j.angle
        var up = xa[2]
        if j.turn == TURN_CONE:
            own = 0 if min(xa[2] * xb[2], abs(xa[2])) > 0 and _slant(xa) < ON_PLANE and _slant(xb) < ON_PLANE else -1
        elif j.turn == TURN_AXES and 2 * sqrt(r.x * r.x + r.y * r.y) < ON_PLANE:
            for i in range(3):
                var e = fa.rotate(unit_axis[3](i))
                if _slant(e) < ON_PLANE:
                    own = i
                    drive = j.axes[3 + i]
                    up = e[2]
        if own >= 0:
            d.turn = TURN_AXIS
            d.turn_b = Rot2.from_angle(about_n)
            d.picked[3] = Int32(own)
            sign = 1 if up > 0 else -1
            d.angle = drive if up > 0 else drive.flipped()
            d.last_angle = sign * j.last_angle if j.turn == TURN_CONE else about_n
        elif j.turn == TURN_CROSS and (_slant(xa) < ON_PLANE or _slant(xb) < ON_PLANE):
            d.turn = TURN_AXIS
            sign = 0
        else:
            var ends = _turn_reach(j, fa, fb)
            sign = 0
            if ends[1] - ends[0] > ON_PLANE:
                d.turn = TURN_AXIS
                d.angle = AxisDrive(ends[0], ends[1])
    elif j.turn == TURN_FREE:
        d.turn = TURN_AXIS
    elif j.turn == TURN_LOCKED:
        d.turn_b = Rot2.from_angle(about_n)
        d.held_turn = BT[2](dot(j.held_turn, n))
    else:
        var ax = xa
        if _slant(ax) < ON_PLANE:
            d.turn = TURN_AXIS
            d.turn_b = Rot2.from_angle(about_n)
            sign = 1 if ax[2] > 0 else -1
            d.angle = j.angle if ax[2] > 0 else j.angle.flipped()
            d.last_angle = sign * j.last_angle
        else:
            d.held_turn = BT[2](fa.rotate(j.held_turn)[2] + ax[2] * j.angle.impulse())
    return (d^, sign)


def joint_up(full: Joint[3], start: Joint[2], now: Joint[2], sign: Real, u: Vec3, v: Vec3, n: Vec3) -> Joint[3]:
    """The 3D joint `full` after its time on a plane as `start` became
    `now`: drives as they are now, the angle with its turns, and the kept
    impulses. What did not change comes back with its bits."""
    var j = full.copy()
    if full.turn == TURN_AXIS and now.turn == TURN_AXIS:
        j.angle = now.angle if sign > 0 else now.angle.flipped()
        j.last_angle = sign * now.last_angle
    elif full.turn == TURN_GEAR:
        j.angle = now.angle
        j.last_angle = now.last_angle
    elif full.turn == TURN_CROSS or full.turn == TURN_CONE or full.turn == TURN_AXES:
        if sign != 0:
            var drive = now.angle if sign > 0 else now.angle.flipped()
            if full.turn == TURN_CONE:
                j.angle = drive
                j.last_angle = sign * now.last_angle
            else:
                j.axes[3 + Int(now.picked[3])] = drive
        elif now.angle.impulse() != start.angle.impulse() or now.last_angle != start.last_angle:
            j.forget_turn()
    if full.link == LINK_AXES:
        if now.link == LINK_AXES:
            j.axes[Int(now.picked[0])] = now.axes[0]
            j.axes[Int(now.picked[1])] = now.axes[1] if now.picked[2] > 0 else now.axes[1].flipped()
        elif now.held[0] != start.held[0] or now.held[1] != start.held[1]:
            for i in range(3):
                j.axes[i].forget()
    elif full.link != LINK_POINT and now.link == full.link:
        j.travel = now.travel
    if now.held[0] != start.held[0] or now.held[1] != start.held[1]:
        j.held = Vec3(0, 0, 0, 0)
        if full.link == LINK_POINT:
            j.held = u * now.held[0] + v * now.held[1] + n * dot(full.held, n)
    if rebind[Real](now.held_turn) != rebind[Real](start.held_turn):
        j.forget_turn()
        if full.turn == TURN_LOCKED:
            j.held_turn = n * rebind[Real](now.held_turn)
    return j^
