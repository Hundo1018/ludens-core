"""A rigid body that turns freely: its orientation and momentum after a step,
by exact turns. `physics2d/spin3.mojo` (`World[3]`) turns bodies with it, and
`physics/rigid6.mojo` those whose iteration does not converge."""

from std.math import sqrt
from .quat import Quat
from .trig import cos, sin
from .vec import Real, Vec3, dot

comptime FINEST: Real = 0.25
"""The most, in radians, that a body turns about its momentum in one part of a
step."""
comptime MOST_PARTS = 64
comptime FAST: Real = 0.25
"""How far, in radians, a body may turn in a step that iterates
(`rigid6.lgvci_rate`)."""


@always_inline
def turn_by(f: Vec3) -> Quat:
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
    var r = turn_by(f)
    q = q * r
    l = r.conjugate().rotate(l)


@always_inline
def over(l: Vec3, inertia: Vec3) -> Vec3:
    return Vec3(l[0] / inertia[0], l[1] / inertia[1], l[2] / inertia[2], 0)


def free_turn(q: Quat, momentum: Vec3, inertia: Vec3, h: Real) -> Tuple[Quat, Vec3]:
    """The orientation (not normalized) and the momentum in body axes after `h`
    without a torque, from the orientation `q`, the `momentum` in body axes and
    the principal moments `inertia`.

    The energy L . I^-1 L / 2 is split into L^2 over the middle moment, which
    turns the body about L, and what the other two axes add, which turns it
    about them (Dullweber, Leimkuhler, McLachlan 1997). Each turn is exact, so
    L keeps its length, and nothing is iterated: five passes of
    `rigid6.lgvci_rate` did not converge for a capsule 3 m long at 150 rad/s,
    whose energy went up 4 times in 10 s (#466). For a body with two equal
    moments the result is exact.
    Turns of more than `FINEST` about L are cut: at 1.7 a thin board gained
    energy. L decides how fine, which stays the same while nothing touches
    the body: with the rate, which goes up and down as a board turns over, the
    energy was off by 1.3 % in 10 s."""
    var free = over(Vec3(1, 1, 1, 0), inertia)
    # the middle one of the three
    var per = max(min(free[0], free[1]), min(max(free[0], free[1]), free[2]))
    var parts = 1
    var turn = dot(momentum, momentum) * (per * h) * (per * h)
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
    var l = momentum
    for _ in range(parts):
        q1 = q1 * turn_by(l * (per * dt))
        if both:
            _about(half * l, q1, l)
        _about(whole * l, q1, l)
        if both:
            _about(half * l, q1, l)
    return (q1, l)


@always_inline
def turns_fast(l: Vec3, inertia: Vec3, h: Real) -> Bool:
    """Whether a body with the momentum `l` in body axes turns by more than
    `FAST` in `h`. Asked of the momentum and the energy, which stay the same
    while nothing touches the body: its rate goes up and down as it turns over,
    and a change of method back and forth cost up to 3 % of the energy in 25 s."""
    var least = min(inertia[0], min(inertia[1], inertia[2]))
    var middle = max(min(inertia[0], inertia[1]), min(max(inertia[0], inertia[1]), inertia[2]))
    var l2 = dot(l, l)
    # what the energy has over that of a turn about the middle axis is in the
    # turn about the axis with the least moment
    var more = max(dot(l, over(l, inertia)) - l2 / middle, Real(0))
    return (l2 / (middle * middle) + more / least) * (h * h) > FAST * FAST
