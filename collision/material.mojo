"""Per-body physics materials: combine modes (ROADMAP 17.23).

Before this, restitution combine was hardcoded to `max` (`solver6
._restitution_pass`) and friction was a single scalar (`mu`) threaded
through the whole solve as if every body shared one coefficient
(`solver6._solve_pair`'s `cap = mu * pr.acc[k]`). Real engines let each
body carry its own coefficient plus an opinion on how a PAIR's two
coefficients combine (Unity `PhysicMaterial.combine`, PhysX
`PxCombineMode`, Jolt `PhysicsMaterial`, UE `FrictionCombineMode`) --
`combine` is that arithmetic, `physics.body_set.BodySet` holds the
per-body coefficient + combine-mode choice.

Five modes, an enum so the per-contact dispatch (`combine`
runs once per solved pair, every substep) is a cheap branch, not
a virtual call or a string lookup. The PAIR's mode is decided by PhysX's
rule: when the two bodies disagree, the HIGHER-VALUED mode wins -- so the
ordering below (AVERAGE < MIN < MULTIPLY < MAX) is itself part of the
contract, not just enum bookkeeping. AVERAGE is deliberately the lowest
priority: it is also the identity default (ROADMAP 17.0g-2's "defaults
must reproduce today exactly" rule), so a body that never opts into a
combine mode never silently overrides one that did.

GEOMETRIC, the square root of the product (Box2D's rule), is the default of
friction in `physics2d.dim_world` and ranks below AVERAGE for the same
reason. `ContactScene6` does not offer it.
"""

from std.math import sqrt
from geometry.vec import Real

enum Combine(Equatable, ImplicitlyCopyable, Writable):
    """How the coefficients of two touching bodies become the pair's one."""

    case geometric  # the square root of the product
    case average
    case minimum
    case multiply
    case maximum

    def code(self) -> Int:
        """The number snapshots and scenes store, and the rank of the PhysX
        rule: of a pair's two modes the one with the higher number holds."""
        match self:
            case .geometric:
                return -1
            case .average:
                return 0
            case .minimum:
                return 1
            case .multiply:
                return 2
            case .maximum:
                return 3

    @staticmethod
    def from_code(code: Int) -> Optional[Self]:
        """None for a number no case has."""
        match code:
            case -1:
                return Self.geometric
            case 0:
                return Self.average
            case 1:
                return Self.minimum
            case 2:
                return Self.multiply
            case 3:
                return Self.maximum
            case _:
                return None


def combine(a: Real, b: Real, mode_a: Combine, mode_b: Combine) -> Real:
    """One pair's combined coefficient from its two bodies' own coefficient
    + combine-mode choice. PhysX rule: the mode with the higher `code` picks which
    formula runs (see the module docstring for why AVERAGE is 0 and MAX is
    3). `restitution`'s old hardcoded `max(a, b)` is `combine` with both
    modes fixed at `Combine.maximum` -- the identity BodySet's default
    `restitution_combine` reproduces; friction's old single shared `mu`
    (`a == b == mu`) is `combine` with both modes at the default
    `Combine.average`, where `(mu + mu) * 0.5 == mu` bit-exactly (IEEE 754
    doubling then halving is exact for any finite float)."""
    match mode_a if mode_a.code() >= mode_b.code() else mode_b:
        case .geometric:
            return sqrt(a * b)
        case .average:
            return (a + b) * Real(0.5)
        case .minimum:
            return min(a, b)
        case .multiply:
            return a * b
        case .maximum:
            return max(a, b)
