"""A 3D body that turns freely, for one step."""

from std.math import sqrt
from geometry.quat import Quat
from geometry.trig import cos, sin
from geometry.vec import Real, Vec3, dot

comptime FINEST: Real = 0.25
"""The most, in radians, that a body turns about its momentum in one part of a
step."""
comptime MOST_PARTS = 64
comptime SLACK: Real = 1e-3
comptime STILL: Real = 1e-4
"""A body that turns by less in a substep, 0.024 rad/s at 60 Hz, keeps its rate:
most bodies that rest on others."""


@always_inline
def _turn(f: Vec3) -> Quat:
    """The rotation by the vector `f`."""
    var t2 = dot(f, f)
    # to float precision up to 0.3 rad
    var a = Real(0.5) - t2 * (Real(1.0 / 48) - t2 * Real(1.0 / 3840))
    var c = 1 - t2 * (Real(0.125) - t2 * (Real(1.0 / 384) - t2 * Real(1.0 / 46080)))
    if t2 > 0.09:
        var t = sqrt(t2)
        a = sin(t / 2) / t
        c = cos(t / 2)
    return Quat(f[0] * a, f[1] * a, f[2] * a, c)


@always_inline
def _about(f: Vec3, mut q: Quat, mut l: Vec3):
    """Turns the body by `f`, along one of its own axes; `l` is a world vector
    in body axes."""
    var r = _turn(f)
    q = q * r
    l = r.conjugate().rotate(l)


@always_inline
def _momentum(q: Quat, q0: Quat, w: Vec3, inertia: Vec3) -> Vec3:
    """The angular momentum in the body axes at `q`. `w` is the rate that the
    solver holds during a tick: the momentum over the inertia at the start
    pose `q0`. Where the pose has turned since, the same momentum can stand
    for more energy than the solver gave; then it is cut to that."""
    var w0 = q0.conjugate().rotate(w)
    var l0 = w0 * inertia
    var l = (q.conjugate() * q0).rotate(l0)
    var given = dot(w0, l0)
    var held = dot(l, over(l, inertia))
    if held > given * (1 + SLACK):
        l = l * sqrt(given / held)
    return l


@always_inline
def over(l: Vec3, inertia: Vec3) -> Vec3:
    return Vec3(l[0] / inertia[0], l[1] / inertia[1], l[2] / inertia[2], 0)


def rate_at(q: Quat, q0: Quat, w: Vec3, inertia: Vec3) -> Vec3:
    """The body's rate at the end of the tick, from the solver's (`_momentum`)."""
    return q.rotate(over(_momentum(q, q0, w, inertia), inertia))


def spin_on(q: Quat, q0: Quat, w: Vec3, inertia: Vec3, h: Real) -> Quat:
    """The orientation after `h` without a torque, from the principal moments
    `inertia`, the pose `q0` at the start of the tick and the solver's rate `w`
    (`_momentum`).

    The energy L . I^-1 L / 2 is split into L^2 over the middle moment, which
    turns the body about L, and what the other two axes add, which turns it
    about them (Dullweber, Leimkuhler, McLachlan 1997). Each turn is exact, so
    L keeps its length, and nothing is iterated: `rigid6.lgvci_rate` did not
    converge for a capsule 3 m long at 150 rad/s, whose energy went up 4
    times in 10 s (#466). For a body with two equal moments the result is exact.
    Turns of more than `FINEST` about L are cut: at 1.7 a thin board gained
    energy. L decides how fine, which stays the same while nothing touches
    the body: with the rate, which goes up and down as a board turns over, the
    energy was off by 1.3 % in 10 s."""
    if dot(w, w) * h * h < STILL * STILL:
        return (_turn(w * h) * q).normalized()
    var free = over(Vec3(1, 1, 1, 0), inertia)
    # the middle one of the three
    var per = max(min(free[0], free[1]), min(max(free[0], free[1]), free[2]))
    var l = _momentum(q, q0, w, inertia)
    var parts = 1
    var turn = dot(l, l) * (per * h) * (per * h)
    if turn > FINEST * FINEST:
        parts = Int(min(sqrt(turn) / FINEST, Real(MOST_PARTS - 1))) + 1
    var dt = h / Real(parts)
    # what is left for the other two axes: the one with more of it is turned
    # whole, the other in two halves
    var rest = (free - Vec3(per, per, per, 0)) * dt
    var r0 = abs(rest[0])
    var r1 = abs(rest[1])
    var r2 = abs(rest[2])
    var one = Vec3(0, 0, 1, 0)
    if r0 >= r1 and r0 >= r2:
        one = Vec3(1, 0, 0, 0)
    elif r1 >= r2:
        one = Vec3(0, 1, 0, 0)
    var whole = rest * one
    var half = (rest - whole) * Real(0.5)
    var both = r0 + r1 + r2 > max(r0, max(r1, r2))
    var q1 = q
    for _ in range(parts):
        q1 = q1 * _turn(l * (per * dt))
        if both:
            _about(half * l, q1, l)
        _about(whole * l, q1, l)
        if both:
            _about(half * l, q1, l)
    return q1.normalized()
