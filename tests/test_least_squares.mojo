# tier: unit
"""`numerics.least_squares.fit` (Levenberg-Marquardt with bounds; ROADMAP 17.84)."""

from std.math import exp, isfinite, nan
from harness.runner import Suite
from geometry.vec import Real
from numerics.least_squares import Residuals, fit


struct Line(Residuals):
    """A line x0 + x1 t through points that lie on no line."""

    def __init__(out self):
        pass

    def evaluate(mut self, x: List[Real], mut r: List[Real], mut j: List[Real]) raises:
        var y: List[Real] = [1, 2.5, 2, 4]
        for i in range(4):
            r.append(x[0] + x[1] * Real(i) - y[i])
            j.append(1)
            j.append(Real(i))


struct Valley(Residuals):
    """Rosenbrock's: a curved valley; Gauss-Newton without damping leaves it."""

    var calls: Int

    def __init__(out self):
        self.calls = 0

    def evaluate(mut self, x: List[Real], mut r: List[Real], mut j: List[Real]) raises:
        self.calls += 1
        r.append(10 * (x[1] - x[0] * x[0]))
        r.append(1 - x[0])
        for v in [-20 * x[0], Real(10), Real(-1), Real(0)]:
            j.append(v)


struct Decay(Residuals):
    """The decay exp(-k t) seen at four times; not a number for k > 5 and k < 0.5, as a simulation that blows up."""

    def __init__(out self):
        pass

    def evaluate(mut self, x: List[Real], mut r: List[Real], mut j: List[Real]) raises:
        for i in range(1, 5):
            var t = Real(i) * 0.5
            r.append(exp(-x[0] * t) - exp(Real(-1.5) * t) if x[0] <= 5 and x[0] >= 0.5 else nan[DType.float32]().cast[Real.dtype]())
            j.append(-t * exp(-x[0] * t))


struct Flat(Residuals):
    """The second unknown changes nothing."""

    def __init__(out self):
        pass

    def evaluate(mut self, x: List[Real], mut r: List[Real], mut j: List[Real]) raises:
        r.append(x[0] - 3)
        j.append(1)
        j.append(0)


def main() raises:
    var s = Suite("least_squares")
    var free_lo: List[Real] = [-100, -100]
    var free_hi: List[Real] = [100, 100]

    var line = Line()
    var a = fit(line, [0, 0], free_lo, free_hi)
    s.almost(Float64(a.x[0]), 1.1, "line: the intercept of the normal equations", tol=1e-4)
    s.almost(Float64(a.x[1]), 0.85, "line: the slope of the normal equations", tol=1e-4)
    s.check(a.converged, "line: done")

    var valley = Valley()
    var b = fit(valley, [-1.2, 1], free_lo, free_hi)
    print("   valley: x", b.x[0], b.x[1], "after", b.evaluations, "evaluations, cost", b.cost)
    s.check(abs(b.x[0] - 1) < 1e-3 and abs(b.x[1] - 1) < 2e-3, "valley: finds (1, 1)")
    s.eqi(b.evaluations, valley.calls, "valley: counts its evaluations")

    # the smallest cost inside the bounds, on a bound; and the start is moved inside
    var c = fit(valley, [-1.2, 9], [-2, -2], [0.5, 2])
    s.check(abs(c.x[0] - 0.5) < 1e-3 and abs(c.x[1] - 0.25) < 1e-3, "valley: stops at the bound x <= 0.5")

    var out = fit(valley, [-1.2, 9], [-2, -2], [0.5, 2], max_evaluations=1)
    s.check(out.x[1] == 2 and not out.converged, "valley: out of evaluations at once, it is the start inside the bounds")
    var last = Real(1e30)
    var worse = 0
    for budget in range(1, 33):
        var g = fit(valley, [-1.2, 1], free_lo, free_hi, max_evaluations=budget)
        worse += Int(not g.cost <= last)
        last = g.cost
    s.eqi(worse, 0, "valley: a longer search is never worse")

    var decay = Decay()
    var d = fit(decay, [4.9], [0], [100])
    print("   decay: k", d.x[0], "after", d.evaluations, "evaluations")
    s.almost(Float64(d.x[0]), 1.5, "decay: from a slope that is nearly flat, past a region that is not a number", tol=1e-3)
    var e = fit(decay, [50], [0], [100])
    s.check(not e.converged and e.x[0] == 50, "decay: a start that is not a number is reported, not improved")

    var flat = Flat()
    var f = fit(flat, [0, 7], free_lo, free_hi)
    s.almost(Float64(f.x[0]), 3, "flat: solves what it can", tol=1e-4)
    s.check(f.x[1] == 7, "flat: leaves an unknown that changes nothing alone")

    for k in range(3):
        var raised = False
        try:
            if k == 0:
                _ = fit(flat, List[Real](), free_lo, free_hi)
            elif k == 1:
                _ = fit(flat, [0, 0], [0], free_hi)
            else:
                _ = fit(flat, [0, 0], [1, 1], [0, 2])
        except:
            raised = True
        s.check(raised, "refuses " + ["no unknowns", "bounds of another length", "a lower bound above the upper one"][k])
    s.finish()
