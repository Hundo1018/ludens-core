"""Joints between two bodies, written over the dimension `D` (ROADMAP 17.107).

A joint holds two frames, one fixed in each body, and says separately how
the frames may move apart and how they may turn:

  link (moving apart)                   turn
  `LINK_POINT`   the origins coincide   `TURN_LOCKED`  no relative turn
  `LINK_AXIS`    free along one axis    `TURN_AXIS`    free about one axis
  `LINK_LENGTH`  only the distance      `TURN_FREE`    free
                 of the origins counts

The named joints are pairs of these, the same pairs in both dimensions:

  weld = POINT + LOCKED     slider = AXIS + LOCKED
  hinge = POINT + AXIS      wheel = AXIS + AXIS
  ball = POINT + FREE       rod, rope = LENGTH + FREE

In 2D every turn is about the one axis there is, so TURN_FREE is TURN_AXIS:
a 2D ball joint is a hinge.

The one free coordinate of a link (travel along the axis, or the distance)
and the one of a turn (the angle) each carry an `AxisDrive`: limits, a motor
with a capped force and a spring.

Solving: as the contacts of `dim_world` (Box2D v3 soft step). Locked parts
are solved as one block (the D equations of a point, the D (D - 1) / 2 of a
turn), limits are one-sided and speculative, everything is warm started.
Impulses act with the bodies' true masses, not the contact scale of
`World.max_mass_ratio`.

Rapier builds its 2D and 3D joints from one generic joint with a mask of
locked axes; here a mask of three choices takes its place, which keeps
rotations exact for any angle.
"""

from std.math import sqrt, isfinite, atan2
from geometry.vec import WorldType, Real, Vec3, PadW, dot, cross
from geometry.quat import Quat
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
comptime TURN_LOCKED = 0
comptime TURN_AXIS = 1
comptime TURN_FREE = 2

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
        lo: Real = -Real.MAX,
        hi: Real = Real.MAX,
        *,
        speed: Real = 0,
        max_force: Real = 0,
        hertz: Real = 0,
        zeta: Real = 1,
        rest: Real = 0,
        max_spring: Real = Real.MAX,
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
        var ok = self.lo <= self.hi and self.lo < Real.MAX and self.hi > -Real.MAX
        ok = ok and isfinite(self.speed) and self.max_force >= 0 and isfinite(self.max_force)
        ok = ok and self.hertz >= 0 and isfinite(self.hertz) and self.zeta >= 0 and isfinite(self.zeta)
        return ok and isfinite(self.rest) and self.max_spring >= 0

    @always_inline
    def acts(self) -> Bool:
        return self.max_force > 0 or self.hertz > 0 or self.lo > -Real.MAX or self.hi < Real.MAX

    @always_inline
    def impulse(self) -> Real:
        """All of them along +q."""
        return self._lo - self._hi + self._motor + self._spring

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
        var v = speed
        var m = Real(1) / k
        if self.hertz > 0:
            var s = Soft.make(self.hertz, self.zeta, h)
            var cap = self.max_spring * h if self.max_spring < Real.MAX else Real.MAX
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
        if self.lo > -Real.MAX:
            var now = Self._side(self._lo, q - self.lo, v, m, h, soft, use_bias, max_back)
            v += k * (now - self._lo)
            self._lo = now
        if self.hi < Real.MAX:
            self._hi = Self._side(self._hi, self.hi - q, -v, m, h, soft, use_bias, max_back)
        return self.impulse() - before

    @staticmethod
    @always_inline
    def _side(had: Real, gap: Real, v: Real, m: Real, h: Real, soft: Soft, use_bias: Bool, max_back: Real) -> Real:
        """A limit `gap` away, closed at -v."""
        var bias: Real = 0
        var ms: Real = 1
        var js: Real = 0
        if gap > 0:
            bias = gap / h
        elif use_bias:
            bias = max(soft.bias_rate * gap, -max_back)
            ms = soft.mass_scale
            js = soft.impulse_scale
        return max(had - m * ms * (v + bias) - js * had, Real(0))


struct JointDef[D: Int](Copyable, Movable):
    """How to join two bodies, in world coordinates at their poses at the
    time of `World.add_joint`."""

    var link: Int
    var turn: Int
    var at: VT[Self.D]  # origin of the frame in body a
    var at_b: VT[Self.D]  # and in body b (LINK_LENGTH; else the same point)
    var link_axis: VT[Self.D]  # LINK_AXIS: b moves along this, fixed in a
    var turn_axis: VT[Self.D]  # 3D TURN_AXIS; 2D has only one and ignores this
    var travel: AxisDrive  # on the free coordinate of the link
    var angle: AxisDrive  # on the angle of TURN_AXIS, 0 at the time of joining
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
        self.travel = AxisDrive()
        self.angle = AxisDrive()
        self.collide = False
        self.break_force = Real.MAX
        self.break_torque = Real.MAX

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

    def problem(self) -> String:
        """What is wrong with this definition; empty when nothing is."""
        if self.link < LINK_POINT or self.link > LINK_LENGTH or self.turn < TURN_LOCKED or self.turn > TURN_FREE:
            return "unknown link or turn"
        if not vfinite[Self.D](self.at) or not vfinite[Self.D](self.at_b):
            return "the joining points must be finite"
        var la = vdot[Self.D](self.link_axis, self.link_axis)
        var ta = vdot[Self.D](self.turn_axis, self.turn_axis)
        if self.link == LINK_AXIS and not (la > 1e-12 and isfinite(la)):
            return "the link axis must be finite and not 0"
        if Self.D != 2 and self.turn == TURN_AXIS and not (ta > 1e-12 and isfinite(ta)):
            return "the turn axis must be finite and not 0"
        if not self.travel.valid() or not self.angle.valid():
            return "a drive needs lo <= hi and finite values, forces and stiffness >= 0"
        if self.link == LINK_POINT and self.travel.acts():
            return "a drive on a link that has no free coordinate"
        if self.angle.acts() and (self.turn == TURN_LOCKED or (Self.D != 2 and self.turn == TURN_FREE)):
            return "a drive on a turn that is not about one axis"
        if self.link == LINK_LENGTH and self.travel.hi < SHORTEST:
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
    var axis: VT[Self.D]  # LINK_AXIS: the axis; LINK_LENGTH: a to b
    var q: Real  # the link's coordinate
    var link: RotT[Self.D]  # LINK_AXIS: its x is the axis
    var turn: RotT[Self.D]  # a's turn frame
    var turn_b: RotT[Self.D]
    var spin: BT[Self.D]  # TURN_AXIS: unit direction of the angle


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
    var link_rot: Self.R  # in a: x is the link axis
    var turn_a: Self.R  # turn frames: x is the turn axis; they agree at angle 0
    var turn_b: Self.R
    var travel: AxisDrive
    var angle: AxisDrive
    var collide: Bool
    var break_force: Real
    var break_torque: Real
    var last_angle: Real  # counts whole turns
    # accumulated impulses of the locked parts: world axes for POINT and
    # LOCKED, the frame's axes (lanes 1..) for AXIS
    var held: Self.V
    var held_turn: Self.B
    # what b got over the step
    var total: Self.V
    var total_turn: Self.B

    def __init__(out self, d: JointDef[Self.D], a: Int, b: Int, ba: Self.Body, bb: Self.Body):
        self.alive = True
        self.gen = 0
        self.active = False
        self.a = a
        self.b = b
        self.link = d.link
        # in 2D a free turn is a turn about the only axis
        self.turn = TURN_AXIS if Self.D == 2 and d.turn == TURN_FREE else d.turn
        var ia = rot_inv[Self.D](ba.q)
        var ib = rot_inv[Self.D](bb.q)
        var other = d.at_b if d.link == LINK_LENGTH else d.at
        self.la = rot_rotate[Self.D](ia, d.at - ba.c)
        self.lb = rot_rotate[Self.D](ib, other - bb.c)
        self.link_rot = rot_identity[Self.D]()
        if d.link == LINK_AXIS:
            self.link_rot = rot_mul[Self.D](ia, rot_onto[Self.D](d.link_axis * (1 / vlen[Self.D](d.link_axis))))
        var frame = rot_identity[Self.D]()
        comptime if Self.D != 2:
            if d.turn == TURN_AXIS:
                frame = rot_onto[Self.D](d.turn_axis * (1 / vlen[Self.D](d.turn_axis)))
        self.turn_a = rot_mul[Self.D](ia, frame)
        self.turn_b = rot_mul[Self.D](ib, frame)
        self.travel = d.travel
        self.angle = d.angle
        self.collide = d.collide
        self.break_force = d.break_force
        self.break_torque = d.break_torque
        self.last_angle = 0
        self.held = Self.V(0)
        self.held_turn = Self.B(0)
        self.total = Self.V(0)
        self.total_turn = Self.B(0)

    def forget(mut self):
        """Drops the impulses kept for the warm start."""
        self.held = Self.V(0)
        self.held_turn = Self.B(0)
        self.travel.forget()
        self.angle.forget()

    def usable(self) -> Bool:
        """Are the kept impulses finite?"""
        var ok = vfinite[Self.D](self.held) and ang_finite[Self.D](self.held_turn)
        return ok and isfinite(self.travel.impulse()) and isfinite(self.angle.impulse())

    def _frames(self, a: Self.Body, b: Self.Body) -> _Frames[Self.D]:
        var ra = rot_rotate[Self.D](a.q, self.la)
        var rb = rot_rotate[Self.D](b.q, self.lb)
        var gap = (b.c + rb) - (a.c + ra)
        var axis = Self.V(0)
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
            axis = gap * (1 / q) if q > 1e-6 else unit_axis[Self.D](0)
        var spin = Self.B(0)
        var turn = rot_mul[Self.D](a.q, self.turn_a)
        if self.turn == TURN_AXIS:
            comptime if Self.D == 2:
                spin = Self.B(1)
            else:
                spin = rebind[Self.B](rot_rotate[Self.D](turn, unit_axis[Self.D](0)))
        return _Frames[Self.D](ra, rb, gap, axis, q, link, turn, rot_mul[Self.D](b.q, self.turn_b), spin)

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

    def coordinates(self, a: Self.Body, b: Self.Body) -> Tuple[Real, Real]:
        """(travel or distance, angle); 0 where the joint has none."""
        var f = self._frames(a, b)
        return (f.q, self._angle(f) if self.turn == TURN_AXIS else Real(0))

    def error(self, a: Self.Body, b: Self.Body) -> Real:
        """How far the joint is from what it holds, in metres."""
        var f = self._frames(a, b)
        if self.link == LINK_POINT:
            return vlen[Self.D](f.gap)
        var over = max(max(self.travel.lo - f.q, f.q - self.travel.hi), Real(0))
        if self.link == LINK_AXIS:
            return max(vlen[Self.D](f.gap - f.axis * f.q), over)
        return over

    def _impulses(self, f: _Frames[Self.D]) -> Tuple[Self.V, Self.B]:
        """All kept impulses on b, in world axes."""
        var p = f.axis * self.travel.impulse()
        if self.link == LINK_POINT:
            p = self.held
        elif self.link == LINK_AXIS:
            p = p + rot_rotate[Self.D](f.link, self.held)
        var t = self.held_turn
        if self.turn == TURN_AXIS:
            comptime if Self.D == 2:
                t = Self.B(self.angle.impulse())
            else:
                t = rebind[Self.B](rot_rotate[Self.D](f.turn, rebind[Self.V](self.held_turn))) + f.spin * self.angle.impulse()
        return (p, t)

    def warm_start(self, mut a: Self.Body, mut b: Self.Body):
        var f = self._frames(a, b)
        var j = self._impulses(f)
        a.push(f.ra, -j[0])
        b.push(f.rb, j[0])
        a.spin(-j[1])
        b.spin(j[1])

    def book(mut self, a: Self.Body, b: Self.Body):
        """After a substep: adds what it gave b, and follows the angle."""
        var f = self._frames(a, b)
        var j = self._impulses(f)
        self.total = self.total + j[0]
        self.total_turn = self.total_turn + j[1]
        if self.turn == TURN_AXIS:
            self.last_angle = self._angle(f)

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

        if self.turn == TURN_AXIS and self.angle.acts():
            var k = inv_i_quad[Self.D](a.ii, f.spin) + inv_i_quad[Self.D](b.ii, f.spin)
            if k > spin_floor:
                var v = bdot[Self.D](b.w - a.w, f.spin)
                var j = self.angle.solve(self._angle(f), v, k, h, soft, use_bias, MAX_TURN_BACK)
                a.spin(f.spin * -j)
                b.spin(f.spin * j)
        if self.link != LINK_POINT and self.travel.acts():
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
