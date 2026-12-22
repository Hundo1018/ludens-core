"""Easing curves and a generic value tween, screw-interpolated for motors.

Penner's easing set (linear, plus ten families -- quad, cubic, quart, quint,
sine, expo, circ, back, elastic, bounce -- each with in/out/in-out variants,
31 curves total) selected by `kind: Int`, a COMPTIME bracket parameter on
`ease[e]`: the family/variant lookup happens at compile time (`comptime
if`), so `ease[EASE_QUAD_OUT](t)` compiles straight to the quad-out formula
with no runtime branch at all -- the dispatch really is free, not just
cheap. `ease_dyn(kind, t)` is the data-driven counterpart (kind decided at
runtime, e.g. loaded from an asset) built from the SAME `ease[k]` bodies via
a `comptime for`-generated if-chain; `bench_tween.mojo` measures the two
side by side.

Every "out" and "in-out" variant is DERIVED from its family's "in" formula
by the standard construction (`_ease_in` is the only formula hand-written
per family):

    out(t)    = 1 - in(1 - t)
    in_out(t) = t < 0.5 ? in(2t)/2 : 1 - in(2 - 2t)/2

which makes `e(0) = 0`, `e(1) = 1` and the in/out symmetry
`e_out(t) = 1 - e_in(1 - t)` hold BY CONSTRUCTION for all 30 non-linear
curves, rather than by separately transcribing (and risking a transcription
bug in) each closed form -- `test_tween` still checks both properties, as a
check on the wiring (right family selected, composition applied correctly),
not as a proof of algebra already guaranteed by this file's own structure.
`ease`/`ease_dyn` do not clamp `t` -- they are the raw curve; a `t` outside
`[0, 1]` extrapolates the formula (harmless for the polynomial/trig families,
can produce large excursions for back/elastic). Clamping happens one layer
up, in `Tween`.

`Tween[L, ease_kind]` tweens a value of type `L.Value` from `start` to `end`
over `duration` (a `Real`, same unit as whatever drives `advance` -- seconds
if driven by wall/frame time, ticks if driven by `scheduler.timers`), with
`L: Interpolator` (`LerpReal`, `LerpVec3`, `GeodesicMotor3`, `GeodesicMotor2`) supplying the interpolation itself and `ease_kind`
selecting the easing (again a comptime parameter, so the whole per-frame
`value()` call is fully monomorphized). `T` is deliberately NOT constrained
by a shared "Tweenable" trait: `Real` and `Vec3` are stdlib/alias types this
package does not own, so there is nothing to declare conformance on, and a
trait requirement would buy nothing a plain function parameter does not
already give (`geometry.galie.geodesic3` already has exactly the
`def(Motor3, Motor3, Real) -> Motor3` shape `Tween` wants, unmodified).

Rigid-motion tweens (`Tween[Motor3, ..., ...]` / `Tween[Motor2, ..., ...]`)
pass `geodesic3`/`geodesic2` as `F`: screw interpolation along the motor
manifold, constant angular+linear speed in one uniform motion, which
lerp-position-plus-slerp-rotation cannot produce (the two would-be-separate
paths only agree at the endpoints -- see `docs/CATEGORY.md` §3's SE(3)
representation-functor discussion). Motors are compared BY ACTION on points
(`M` and `-M` are the same rigid motion), never by coefficient, matching
`test_motor_parity`'s convention -- `test_tween`'s motor cases apply both
motors to sample points rather than comparing fields.
"""

from std.math import sqrt, pow
from geometry.trig import sin, cos
from geometry.vec import Real, Vec3
from geometry.motor import Motor2, Motor3
from geometry.galie import geodesic2, geodesic3

comptime PI: Real = 3.14159265358979323846

# ---------------------------------------------------------------- easing curves
enum EaseCurve(Equatable, ImplicitlyCopyable, Writable):
    """The curve family; `_ease_in` has one formula per case."""

    case linear
    case quad
    case cubic
    case quart
    case quint
    case sine
    case expo
    case circ
    case back
    case elastic
    case bounce


enum EaseSide(Equatable, ImplicitlyCopyable, Writable):
    """Where the curve is slow: at the start (ease-in), at the end (ease-out) or at both."""

    case start
    case end
    case both


@fieldwise_init
struct Ease(Equatable, ImplicitlyCopyable, Writable):
    """One easing: `Ease.linear`, or a curve and the side it eases, e.g. `Ease(.cubic, .end)`. 31 different ones: the
    side changes nothing for the linear curve."""

    var curve: EaseCurve
    var side: EaseSide

    comptime linear = Self(.linear, .start)


def _bounce_out_raw(x0: Real) -> Real:
    """`easeOutBounce`, Penner's primitive for the bounce family (every other
    family instead defines "in" as the primitive -- bounce is the one
    exception in the canonical set, so `_ease_in[.bounce]` is written in
    terms of THIS, flipped, rather than the other way around)."""
    comptime n1: Real = 7.5625
    comptime d1: Real = 2.75
    var x = x0
    if x < 1.0 / d1:
        return n1 * x * x
    elif x < 2.0 / d1:
        x -= 1.5 / d1
        return n1 * x * x + 0.75
    elif x < 2.5 / d1:
        x -= 2.25 / d1
        return n1 * x * x + 0.9375
    else:
        x -= 2.625 / d1
        return n1 * x * x + 0.984375


def _ease_in[curve: EaseCurve](t: Real) -> Real:
    """The one hand-written formula per family; `ease[e]` derives out/
    in-out from this. Domain `[0, 1]` (guaranteed by how `ease[e]`
    composes calls to this function -- see module docstring)."""
    comptime match curve:
        case .quad:
            return t * t
        case .cubic:
            return t * t * t
        case .quart:
            var t2 = t * t
            return t2 * t2
        case .quint:
            var t2 = t * t
            return t2 * t2 * t
        case .sine:
            return 1 - cos(t * PI * 0.5)
        case .expo:
            if t <= 0:
                return 0
            return pow(Real(2), 10 * t - 10)
        case .circ:
            return 1 - sqrt(1 - t * t)
        case .back:
            comptime c1: Real = 1.70158
            comptime c3: Real = c1 + 1
            return c3 * t * t * t - c1 * t * t
        case .elastic:
            if t <= 0:
                return 0
            elif t >= 1:
                return 1
            comptime c4: Real = 2 * PI / 3
            return -pow(Real(2), 10 * t - 10) * sin((t * 10 - 10.75) * c4)
        case .linear:
            return t
        case .bounce:
            return 1 - _bounce_out_raw(1 - t)


def ease[e: Ease](t: Real) -> Real:
    """Comptime-dispatched easing: `e` is a bracket parameter, so this
    monomorphizes to exactly one curve/side's formula with no runtime
    branch. See module docstring for the out/in-out derivation."""
    comptime if e.curve == EaseCurve.linear:
        return t
    comptime match e.side:
        case .start:
            return _ease_in[e.curve](t)
        case .end:
            return 1 - _ease_in[e.curve](1 - t)
        case .both:
            if t < 0.5:
                return _ease_in[e.curve](2 * t) * 0.5
            else:
                return 1 - _ease_in[e.curve](2 - 2 * t) * 0.5


@always_inline
def _ease_side[curve: EaseCurve](side: EaseSide, t: Real) -> Real:
    match side:
        case .start:
            return ease[Ease(curve, .start)](t)
        case .end:
            return ease[Ease(curve, .end)](t)
        case .both:
            return ease[Ease(curve, .both)](t)


def ease_dyn(e: Ease, t: Real) -> Real:
    """Runtime-dispatched easing for an easing not known until runtime (e.g.
    loaded from data): two `match`es that end in the same `ease[e]` the
    comptime path uses, so the difference `bench_tween` measures is purely
    the cost of the runtime branches."""
    match e.curve:
        case .linear:
            return t
        case .quad:
            return _ease_side[.quad](e.side, t)
        case .cubic:
            return _ease_side[.cubic](e.side, t)
        case .quart:
            return _ease_side[.quart](e.side, t)
        case .quint:
            return _ease_side[.quint](e.side, t)
        case .sine:
            return _ease_side[.sine](e.side, t)
        case .expo:
            return _ease_side[.expo](e.side, t)
        case .circ:
            return _ease_side[.circ](e.side, t)
        case .back:
            return _ease_side[.back](e.side, t)
        case .elastic:
            return _ease_side[.elastic](e.side, t)
        case .bounce:
            return _ease_side[.bounce](e.side, t)


# ---------------------------------------------------------------- interpolants
def lerp_real(a: Real, b: Real, t: Real) -> Real:
    return a + (b - a) * t


def lerp_vec3(a: Vec3, b: Vec3, t: Real) -> Vec3:
    return a + (b - a) * t


trait Interpolator(Copyable, Movable, Deinitable):
    """What `Tween` interpolates with: `lerp(a, b, t)` for `t` in `[0, 1]` over
    `Value`. It is a trait implemented by empty structs, so that an
    interpolation carries its value type with it."""

    comptime Value: Copyable & Deinitable

    def lerp(self, a: Self.Value, b: Self.Value, t: Real) -> Self.Value:
        ...


@fieldwise_init
struct LerpReal(Interpolator):
    comptime Value = Real

    def lerp(self, a: Real, b: Real, t: Real) -> Real:
        return lerp_real(a, b, t)


@fieldwise_init
struct LerpVec3(Interpolator):
    comptime Value = Vec3

    def lerp(self, a: Vec3, b: Vec3, t: Real) -> Vec3:
        return lerp_vec3(a, b, t)


@fieldwise_init
struct GeodesicMotor3(Interpolator):
    """Screw interpolation of `Motor3` (`geometry.galie.geodesic3`)."""

    comptime Value = Motor3

    def lerp(self, a: Motor3, b: Motor3, t: Real) -> Motor3:
        return geodesic3(a, b, t)


@fieldwise_init
struct GeodesicMotor2(Interpolator):
    """Screw interpolation of `Motor2` (`geometry.galie.geodesic2`)."""

    comptime Value = Motor2

    def lerp(self, a: Motor2, b: Motor2, t: Real) -> Motor2:
        return geodesic2(a, b, t)


# ---------------------------------------------------------------- Tween
struct Tween[L: Interpolator, ease_kind: Ease](Movable, Deinitable):
    """`start` -> `end` over `duration`, eased by `ease_kind`, interpolated by
    `L`. Stateful (`advance`/`done`/`reset`) for the common "drive it every
    frame" use; `value_at(t)` is the stateless counterpart for scrubbing or
    one-shot evaluation. `duration <= 0` is a valid, deliberately-supported
    degenerate case ("zero-duration tween"): `u()` reports 1 immediately, so
    the tween is `done()` before its first `advance` and evaluates to `end`
    -- not a divide-by-zero, not an error, because a designer setting a
    tween's duration to 0 (or an animation curve collapsing to a snap) is a
    normal authoring choice, not invalid input."""

    var start: Self.L.Value
    var end: Self.L.Value
    var duration: Real
    var elapsed: Real
    var f: Self.L

    def __init__(
        out self, var start: Self.L.Value, var end: Self.L.Value, duration: Real, var f: Self.L
    ):
        self.start = start^
        self.end = end^
        self.duration = duration
        self.elapsed = 0
        self.f = f^

    def reset(mut self):
        self.elapsed = 0

    def retarget(mut self, var new_end: Self.L.Value):
        """Change the end mid-way (17.108, #171): the tween restarts from the value it shows now toward `new_end`
        over the same `duration`, so the value does not jump. Its velocity does (the easing starts again); to keep
        the velocity too, start a `procedural.spring.InertialBlend` with the old and new velocities and add its
        offset, or drive the value with a `procedural.spring.Spring` instead."""
        self.start = self.value()
        self.end = new_end^
        self.elapsed = 0

    def advance(mut self, dt: Real) -> Bool:
        """Step elapsed time forward by `dt`; returns `done()` after the step."""
        self.elapsed += dt
        return self.done()

    def done(self) -> Bool:
        return self.elapsed >= self.duration

    def u(self) -> Real:
        """Normalized, CLAMPED progress in `[0, 1]`. `duration <= 0` reports
        1 (see struct docstring); otherwise `elapsed / duration` clamped --
        the "t outside [0,1]" extreme case (`elapsed` can overshoot past a
        cap, or a caller can rewind `elapsed` negative) never reaches `ease`
        with an out-of-range input from THIS path."""
        if self.duration <= 0:
            return 1
        var raw = self.elapsed / self.duration
        if raw < 0:
            return 0
        if raw > 1:
            return 1
        return raw

    def value(self) -> Self.L.Value:
        return self.f.lerp(self.start, self.end, ease[Self.ease_kind](self.u()))

    def value_at(self, t: Real) -> Self.L.Value:
        """Stateless evaluation at an explicit, CLAMPED `t` -- ignores
        `elapsed`. `t` outside `[0, 1]` is the other half of the documented
        extreme case: clamped here too, same as `u()`."""
        var tc = t
        if tc < 0:
            tc = 0
        if tc > 1:
            tc = 1
        return self.f.lerp(self.start, self.end, ease[Self.ease_kind](tc))
