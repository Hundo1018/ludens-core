"""Utility AI (ROADMAP 17.15).

Each action has a weight and a list of considerations. A consideration reads
one blackboard key, normalises it to [0, 1] over [lo, hi], and maps it
through a response curve:

- `Curve.linear(m, b)`:         m * x + b
- `Curve.poly(m, k, b, c)`:     m * (x - c)^k + b, k a whole number
- `Curve.logistic(m, k, b, c)`: k / (1 + exp(-m * (x - c))) + b
- `Curve.step(c)`:              1 if x >= c else 0
- `Curve.step_below(c)`:        1 if x < c else 0

clamped to [0, 1]. An unset key scores `missing` (default 0). The action score
is the product of its considerations with Dave Mark's compensation factor
(so adding considerations does not by itself drive scores to zero), times its
weight; the running action gets `momentum` added (hysteresis, so two near-equal
actions do not flicker). `UtilityAI.decide` returns the best action (lowest
index on ties) or -1 when every score is 0.
"""

from std.math import exp
from geometry.vec import Real
from ai.blackboard import Blackboard


union Curve(ImplicitlyCopyable):
    """Response curve of a consideration, with only the numbers it uses (formulas in the module docstring)."""

    case linear(Real, Real)  # m, b
    case poly(Real, Int, Real, Real)  # m, k, b, c
    case logistic(Real, Real, Real, Real)  # m, k, b, c
    case step(Real)  # c
    case step_below(Real)  # c

    def at(self, x: Real) -> Real:
        match self:
            case .linear(m, b):
                return m * x + b
            case .poly(m, k, b, c):
                var d = x - c
                var p = Real(1)
                for _ in range(k):
                    p *= d
                return m * p + b
            case .logistic(m, k, b, c):
                return k / (1 + exp(-m * (x - c))) + b
            case .step(c):
                return Real(1) if x >= c else Real(0)
            case .step_below(c):
                return Real(1) if x < c else Real(0)


struct Consideration(Copyable, ImplicitlyCopyable, Movable):
    var key: Int
    var lo: Real
    var hi: Real
    var curve: Curve
    var missing: Real  # score when the key is unset

    def __init__(out self, key: Int, lo: Real, hi: Real, curve: Curve, missing: Real = 0):
        self.key = key
        self.lo = lo
        self.hi = hi
        self.curve = curve
        self.missing = missing

    def score(self, bb: Blackboard) -> Real:
        if not bb.has(self.key):
            return self.missing
        var span = self.hi - self.lo
        var x = (bb.get(self.key) - self.lo) / span if span != 0 else Real(0)
        x = min(max(x, 0), 1)
        return min(max(self.curve.at(x), 0), 1)


struct UtilityAI(Movable):
    var weight: List[Real]
    var cons: List[List[Consideration]]
    var momentum: Real
    var current: List[Int]  # per agent: running action (-1 none)

    def __init__(out self, momentum: Real = 0.0):
        self.weight = List[Real]()
        self.cons = List[List[Consideration]]()
        self.momentum = momentum
        self.current = List[Int]()

    def add_action(mut self, weight: Real = 1) -> Int:
        self.weight.append(weight)
        self.cons.append(List[Consideration]())
        return len(self.weight) - 1

    def consider(mut self, action: Int, c: Consideration):
        self.cons[action].append(c)

    def score(self, action: Int, bb: Blackboard) -> Real:
        var n = len(self.cons[action])
        var s = Real(1)
        if n > 0:
            var mod = 1 - Real(1) / Real(n)
            for c in self.cons[action]:
                var v = c.score(bb)
                v += (1 - v) * mod * v  # compensation factor
                s *= v
        return s * self.weight[action]

    def decide(mut self, agent: Int, bb: Blackboard) -> Int:
        while len(self.current) <= agent:
            self.current.append(-1)
        var best = -1
        var best_s = Real(0)
        for a in range(len(self.weight)):
            var s = self.score(a, bb)
            if s > 0 and a == self.current[agent]:
                s += self.momentum
            if s > best_s:
                best_s = s
                best = a
        self.current[agent] = best
        return best
