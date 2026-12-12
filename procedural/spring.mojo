"""Damped springs with an exact step, and inertial blends that carry a velocity (ROADMAP 17.108, issue #171).

`Spring[w]` moves a value `x` with velocity `v` toward `target` as the damped oscillator

    x'' = -omega^2 (x - target) - 2 zeta omega x'

with `omega = 2 pi freq_hz` and damping ratio `zeta` (< 1 overshoots and rings, = 1 critical, > 1 overdamped). `step`
uses the closed-form solution, so one `step(2 dt)` equals two `step(dt)` up to rounding, for any `dt`. With
`c = x - target`, every regime is the same 2 x 2 map

    c' = e (C + lam S) c + e S v,    v' = -e omega^2 S c + e (C - lam S) v,    e = exp(-lam t), lam = zeta omega

where, with `q = omega sqrt(|1 - zeta^2|)`, `C, S` are `cos(q t), sin(q t) / q` (underdamped), `cosh(q t), sinh(q t) / q`
(overdamped) and `1, t` (critical). `S` is evaluated as `t * sinc` near `q t = 0`, so `zeta` next to 1 does not
divide by a vanishing `q`; the overdamped case uses the two decaying exponentials `exp(-(lam -+ q) t)` so a long `t`
gives 0, not `0 * inf`. `retarget` changes only `target`: `x` and `v` are untouched, so the velocity is continuous.
`Spring.from_half_life(h)` is the critical spring `procedural.camera_math.spring_damp` steps (same `omega`).

The value type is `SIMD[WorldType, w]`: `w = 1` a scalar, 2 a 2D vector, 4 a 3D `Vec3` (`geometry.vec.PadW[D]` for a
dimension `D`), one program for every dimension. Coefficients are scalars computed once per step and shared by the lanes.

`InertialBlend[w]` is the scalar / vector counterpart of `procedural.inertialize.Inertializer`, with velocity: at a
switch it stores the offset `x0 = shown - new` and the velocity offset `v0 = shown_v - new_v`, then decays them
with Bollo's quintic (GDC 2018, a0 = 0): `x(t) = A t^5 + B t^4 + C t^3 + v0 t + x0` with zero value, slope and curvature
at `t = duration`. Adding `offset()` to the new value keeps the shown value AND its velocity continuous at the switch,
and from `duration` on adds exactly 0. With `v0 = 0` the curve is `x0 * (1 - 10u^3 + 15u^4 - 6u^5)`, the decay
`Inertializer` uses. Bollo also shortens the blend when `v0` heads toward 0 fast enough to overshoot; this does not
(it would break the velocity match per lane), so a large `v0` toward the new value overshoots it: the test measures it.
"""

from std.math import exp, sqrt
from geometry.trig import sin, cos
from geometry.vec import Real, WorldType

comptime TWO_PI: Real = 6.283185307179586
comptime LN2: Real = 0.69314718  # the constant `camera_math.spring_damp` uses


struct SpringStep(Copyable, Movable):
    """The 2 x 2 map one `Spring.step(dt)` applies to `(x - target, v)`; see the module docstring."""

    var a11: Real
    var a12: Real
    var a21: Real
    var a22: Real

    def __init__(out self, omega: Real, zeta: Real, t: Real):
        var lam = zeta * omega
        var d = (1 - zeta) * (1 + zeta)  # 1 - zeta^2 without losing digits next to zeta 1
        var q = omega * sqrt(abs(d))
        var x = q * t
        var eC: Real
        var eS: Real
        if x < 0.1:
            # cos / cosh and sin(x)/x / sinh(x)/x as series around q t = 0 (next term below 3e-13); covers zeta = 1
            # and keeps the overdamped (e1 - e2) / 2q below from cancelling for a small q
            var e = exp(-lam * t)
            var y = (x * x) if d < 0 else -(x * x)  # +x^2: cosh / sinh, -x^2: cos / sin
            eC = e * (1 + y / 2 * (1 + y / 12 * (1 + y / 30)))
            eS = e * t * (1 + y / 6 * (1 + y / 20 * (1 + y / 42)))
        elif d > 0:
            var e = exp(-lam * t)
            eC = e * cos(x)
            eS = e * sin(x) / q
        else:
            # lam - q = omega (zeta - sqrt(zeta^2 - 1)) = omega / (zeta + sqrt(zeta^2 - 1)): no cancellation for a large zeta
            var slow = omega / (zeta + sqrt(-d))
            var e1 = exp(-slow * t)
            var e2 = exp(-(lam + q) * t)
            eC = (e1 + e2) / 2
            eS = (e1 - e2) / (2 * q)
        self.a11 = eC + lam * eS
        self.a12 = eS
        self.a21 = -omega * omega * eS
        self.a22 = eC - lam * eS


struct Spring[w: SIMDLength](Copyable, Movable):
    """A damped spring on a `SIMD[WorldType, w]` value. `freq_hz > 0`; `damping_ratio >= 0`."""

    comptime V = SIMD[WorldType, Self.w]

    var x: Self.V
    var v: Self.V
    var target: Self.V
    var omega: Real
    var zeta: Real

    def __init__(out self, freq_hz: Real, damping_ratio: Real, x: Self.V = Self.V(0), v: Self.V = Self.V(0)) raises:
        if not (freq_hz > 0) or not (damping_ratio >= 0):
            raise Error("Spring: freq_hz must be > 0 and damping_ratio >= 0")
        self.x = x
        self.v = v
        self.target = x
        self.omega = TWO_PI * freq_hz
        self.zeta = damping_ratio

    @staticmethod
    def from_half_life(half_life: Real, x: Self.V = Self.V(0), v: Self.V = Self.V(0)) raises -> Self:
        """The critical spring `camera_math.spring_damp(x, v, target, half_life, dt)` steps."""
        var omega = 4 * LN2 / max(half_life, Real(1e-6)) / 2
        var s = Spring[Self.w](1, 1, x, v)
        s.omega = omega
        return s^

    def retarget(mut self, target: Self.V):
        """Move the target; `x` and `v` stay as they are."""
        self.target = target

    def step(mut self, dt: Real):
        """Advance by `dt` with the exact solution (`dt <= 0` does nothing)."""
        if not (dt > 0):
            return
        self.apply(SpringStep(self.omega, self.zeta, dt))

    def apply(mut self, k: SpringStep):
        """Advance by a precomputed step: many springs with the same `omega`, `zeta` and `dt` share one `SpringStep`."""
        var c = self.x - self.target
        var nc = c * k.a11 + self.v * k.a12
        self.v = c * k.a21 + self.v * k.a22
        self.x = self.target + nc


def _poly(x0: Real, v0: Real, t1: Real, t: Real) -> Tuple[Real, Real]:
    """Bollo's quintic (a0 = 0) at `t`: value and slope."""
    var t2 = t1 * t1
    var a = -(6 * v0 * t1 + 12 * x0) / (2 * t2 * t2 * t1)
    var b = (16 * v0 * t1 + 30 * x0) / (2 * t2 * t2)
    var c = -(12 * v0 * t1 + 20 * x0) / (2 * t2 * t1)
    var tt = t * t
    var x = ((a * t + b) * t + c) * tt * t + v0 * t + x0
    var dx = ((5 * a * t + 4 * b) * t + 3 * c) * tt + v0
    return (x, dx)


struct InertialBlend[w: SIMDLength](Copyable, Movable):
    """The offset that keeps a shown value and its velocity continuous across a switch, decayed to 0 over
    `duration` (module docstring). Inactive (offset 0) until `start` and again from `duration` on."""

    comptime V = SIMD[WorldType, Self.w]

    var x0: Self.V
    var v0: Self.V
    var duration: Real
    var elapsed: Real

    def __init__(out self):
        self.x0 = Self.V(0)
        self.v0 = Self.V(0)
        self.duration = 0
        self.elapsed = 0

    def start(mut self, shown: Self.V, shown_v: Self.V, new_value: Self.V, new_v: Self.V, duration: Real):
        """Record the offset between what was shown and the new value. `duration <= 0` switches at once."""
        self.x0 = shown - new_value
        self.v0 = shown_v - new_v
        self.duration = duration
        self.elapsed = 0

    def active(self) -> Bool:
        return self.duration > 0 and self.elapsed < self.duration

    def advance(mut self, dt: Real):
        if self.active():
            self.elapsed += dt

    def offset(self) -> Self.V:
        """Add to the new value. Exactly 0 when inactive."""
        if not self.active():
            return Self.V(0)
        var r = Self.V(0)
        comptime for i in range(Self.w):
            r[i] = _poly(self.x0[i], self.v0[i], self.duration, self.elapsed)[0]
        return r

    def offset_velocity(self) -> Self.V:
        """Add to the new value's velocity."""
        if not self.active():
            return Self.V(0)
        var r = Self.V(0)
        comptime for i in range(Self.w):
            r[i] = _poly(self.x0[i], self.v0[i], self.duration, self.elapsed)[1]
        return r

    def value(self, new_value: Self.V) -> Self.V:
        return new_value + self.offset()
