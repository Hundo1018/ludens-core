"""A 3D body that turns freely, for one step."""

from std.math import sqrt
from geometry.quat import Quat
from geometry.spin import free_turn, over, turn_by
from geometry.vec import Real, Vec3, dot

comptime SLACK: Real = 1e-3
comptime STILL: Real = 1e-4
"""A body that turns by less in a substep, 0.024 rad/s at 60 Hz, keeps its rate:
most bodies that rest on others."""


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


def rate_at(q: Quat, q0: Quat, w: Vec3, inertia: Vec3) -> Vec3:
    """The body's rate at the end of the tick, from the solver's (`_momentum`)."""
    return q.rotate(over(_momentum(q, q0, w, inertia), inertia))


def spin_on(q: Quat, q0: Quat, w: Vec3, inertia: Vec3, h: Real) -> Quat:
    """The orientation after `h` without a torque, from the principal moments
    `inertia`, the pose `q0` at the start of the tick and the solver's rate `w`
    (`_momentum`), by `geometry.spin.free_turn`."""
    if dot(w, w) * h * h < STILL * STILL:
        return (turn_by(w * h) * q).normalized()
    return free_turn(q, _momentum(q, q0, w, inertia), inertia, h)[0].normalized()
