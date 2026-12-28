"""A group of touching bodies ends a tick with no more kinetic energy than it
had and gravity and forces gave it (ROADMAP 17.107, issue #354).

A contact starts the tick with the impulse of the last one. After an impact
that is far too much; one sweep over a long row does not take all of it back,
and the row was pushed apart for some ticks (up to 9.5 % more energy in one).
What a group has too much is taken from the velocities relative to its centre
of mass, or from all of them when it touches a static body, by one factor: its
momentum stays, and contacts that open do not close. Its spin shrinks with
them.

What gravity gave is what it added to the velocities. Taken from how far the
bodies fell, a body that is pushed out of another one counted as lifted, and a
falling heap lost half of its speed.

A group of which no body is faster than the speed at which bodies fall asleep
is left alone, so what rests keeps every bit.

Used by `World[D]` and `World2`, which find the groups (`_limit_gain`).
`MixedWorld._limit_across` does the same for groups of both dimensions.
"""
from std.math import sqrt
from geometry.vec import Real
from .dim_math import VT, BT, RotT, kinetic, vdot

comptime GAIN_SLACK: Float64 = 1e-5  # rounding, relative


def root(parent: List[Int], i: Int) -> Int:
    var r = i
    while parent[r] != r:
        r = parent[r]
    return r


def join(mut parent: List[Int], a: Int, b: Int):
    var ra = root(parent, a)
    var rb = root(parent, b)
    if ra != rb:
        parent[max(ra, rb)] = min(ra, rb)


def shrink_gain[D: Int](
    bodies: List[Int],
    given: List[Float64],
    parent: List[Int],
    mut touched: List[Bool],
    mut fixed: List[Bool],
    mut driven: List[Bool],
    tol: Float64,
    mass: List[Real],
    inertia: List[BT[D]],
    q0: List[RotT[D]],
    mut v: List[VT[D]],
    mut w: List[BT[D]],
):
    """`bodies`: the dynamic ones; `given`: the energy each may have on its
    own; `parent`: whom it touches; `touched`, `fixed` (by a static body) and
    `driven` (not limited) per body; `tol`: the speed of rest, squared."""
    var n = len(parent)
    var may = List[Float64](length=n, fill=0)
    var now = List[Float64](length=n, fill=0)
    var total = List[Float64](length=n, fill=0)
    var base = List[VT[D]](length=n, fill=VT[D](0))  # what the shrinking velocities are measured from
    for k in range(len(bodies)):
        var i = bodies[k]
        var r = root(parent, i)
        may[r] += given[i]
        now[r] += kinetic[D](mass[i], inertia[i], q0[i], v[i], w[i])
        total[r] += Float64(mass[i])
        base[r] = base[r] + v[i] * mass[i]
        touched[r] = touched[r] or touched[i]
        fixed[r] = fixed[r] or fixed[i]
        driven[r] = driven[r] or driven[i]
    var whole = List[Float64](length=n, fill=0)
    for r in range(n):
        if fixed[r]:
            base[r] = VT[D](0)
        elif total[r] > 0:
            base[r] = base[r] * Real(1 / total[r])
            whole[r] = 0.5 * total[r] * Float64(vdot[D](base[r], base[r]))
    var quick = List[Bool](length=n, fill=False)
    for k in range(len(bodies)):
        var i = bodies[k]
        var r = root(parent, i)
        var inner = kinetic[D](mass[i], inertia[i], q0[i], v[i] - base[r], w[i])
        quick[r] = quick[r] or inner > 0.5 * Float64(mass[i]) * tol
    for k in range(len(bodies)):
        var i = bodies[k]
        var r = root(parent, i)
        if driven[r] or not touched[r] or not quick[r] or not (now[r] > may[r] * (1 + GAIN_SLACK)):
            continue
        var inner = now[r] - whole[r]
        if not (inner > 0):
            continue
        var s = Real(sqrt(min(max(may[r] - whole[r], Float64(0)) / inner, Float64(1))))
        v[i] = base[r] + (v[i] - base[r]) * s
        w[i] = w[i] * s
