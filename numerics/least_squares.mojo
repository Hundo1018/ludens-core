"""Nonlinear least squares with bounds: Levenberg-Marquardt (ROADMAP 17.84).

For finding a few numbers of a simulation (friction, restitution, a mass) from what was seen of it: `Residuals` gives the
differences between simulated and seen values and their derivatives (`geometry/field.mojo` carries them through a rollout),
`fit` finds the numbers with the smallest sum of squares.

The damping is Nielsen's (Madsen, Nielsen and Tingleff, "Methods for non-linear least squares problems", 2004, section 3.2):
the ratio of the decrease that was reached to the one the linear model promised sets it, so a rollout whose derivative holds
only nearby (another contact, one bounce more) shortens the step instead of ending the search. Marquardt's scaling makes the
damping the same for unknowns of any size. An unknown at a bound that would leave it is held there for the step.
A point whose residuals are not numbers counts as no decrease. It finds the minimum of the valley it starts in."""

from std.math import isfinite, sqrt
from geometry.vec import Real
from .dense import cholesky, cholesky_solve


trait Residuals:
    def evaluate(mut self, x: List[Real], mut r: List[Real], mut j: List[Real]) raises:
        """Append the residuals at `x` to the empty `r`, and their derivatives, one row of `len(x)` a residual, to `j`."""
        ...


@fieldwise_init
struct Fit(Copyable, Movable):
    var x: List[Real]
    var cost: Real  # half the sum of squares at `x`
    var evaluations: Int
    var converged: Bool  # False: out of evaluations, or the start had residuals that are not numbers


def _cost(r: List[Real]) -> Float64:
    var c = Float64(0)
    for v in r:
        c += Float64(v) * Float64(v)
    return 0.5 * c


def fit[P: Residuals](
    mut problem: P, start: List[Real], lower: List[Real], upper: List[Real], max_evaluations: Int = 60, tol: Real = 1e-5,
) raises -> Fit:
    """The unknowns within `lower` .. `upper` that make the residuals smallest, from `start` (moved inside the bounds).
    Ends when a step would change every unknown by less than `tol` times its size, or no step helps any more."""
    var n = len(start)
    if n == 0:
        raise Error("least_squares.fit: no unknowns")
    if len(lower) != n or len(upper) != n:
        raise Error("least_squares.fit: one lower and one upper bound per unknown")
    var x = start.copy()
    for i in range(n):
        if not lower[i] <= upper[i]:
            raise Error("least_squares.fit: a lower bound above the upper one")
        x[i] = min(max(x[i], lower[i]), upper[i])
    var r = List[Real]()
    var j = List[Real]()
    problem.evaluate(x, r, j)
    if len(j) != len(r) * n:
        raise Error("least_squares.fit: the derivatives need one row of every unknown per residual")
    var evaluations = 1
    var cost = _cost(r)
    if not isfinite(cost):
        return Fit(x^, Real(cost), evaluations, False)
    var damping = Real(1e-3)
    var growth = Real(2)
    while evaluations < max_evaluations:
        # normal equations of the unknowns that may move, each scaled by the length of its column
        var g = List[Float64](length=n, fill=0)
        var size = List[Real](length=n, fill=0)
        for i in range(n):
            var d = Float64(0)
            for k in range(len(r)):
                g[i] += Float64(j[k * n + i]) * Float64(r[k])
                d += Float64(j[k * n + i]) * Float64(j[k * n + i])
            size[i] = Real(sqrt(d))
        var free = List[Int]()
        for i in range(n):
            if size[i] > 0 and not (x[i] <= lower[i] and g[i] > 0) and not (x[i] >= upper[i] and g[i] < 0):
                free.append(i)
        var m = len(free)
        if m == 0:
            return Fit(x^, Real(cost), evaluations, True)
        var a = List[Real](length=m * m, fill=0)
        var b = List[Real](length=m, fill=0)
        for p in range(m):
            b[p] = Real(-g[free[p]]) / size[free[p]]
            for q in range(m):
                var d = Float64(0)
                for k in range(len(r)):
                    d += Float64(j[k * n + free[p]]) * Float64(j[k * n + free[q]])
                a[p * m + q] = Real(d) / (size[free[p]] * size[free[q]])
        # a step at this damping, or at a larger one until the cost goes down
        while True:
            var damped = a.copy()
            for p in range(m):
                damped[p * m + p] += damping
            var l = cholesky(damped, m)
            var gained = False
            if l[1]:
                var step = cholesky_solve(l[0], b, m)
                var y = x.copy()
                var small = True
                for p in range(m):
                    var i = free[p]
                    y[i] = min(max(x[i] + step[p] / size[i], lower[i]), upper[i])
                    if abs(y[i] - x[i]) > tol * (abs(x[i]) + tol):
                        small = False
                if small:
                    return Fit(x^, Real(cost), evaluations, True)
                if evaluations >= max_evaluations:
                    break
                var ry = List[Real]()
                var jy = List[Real]()
                problem.evaluate(y, ry, jy)
                evaluations += 1
                var cy = _cost(ry)
                # what the linear model promises for the step that was taken
                var promised = cost
                for k in range(len(r)):
                    var v = Float64(r[k])
                    for i in range(n):
                        v += Float64(j[k * n + i]) * Float64(y[i] - x[i])
                    promised -= 0.5 * v * v
                if isfinite(cy) and cy < cost:
                    var t = Real(2 * (cost - cy) / promised - 1) if promised > 0 else Real(0)
                    damping = max(damping * max(Real(1) / 3, 1 - t * t * t), Real(1e-7))
                    growth = 2
                    x = y^
                    r = ry^
                    j = jy^
                    cost = cy
                    gained = True
            if gained:
                break
            damping *= growth
            growth *= 2
            if not damping < 1e12:
                return Fit(x^, Real(cost), evaluations, True)
    return Fit(x^, Real(cost), evaluations, False)
