"""Free-rotation integrator seam: how to advance a tumbling rigid body.

The torque-free Euler equations `ω̇ = I⁻¹(−ω × Iω)` (principal body frame) are
the classic stress test for integrators — the Dzhanibekov / tennis-racket
tumble is chaotic about the intermediate axis, and cheap integrators leak
energy. `SpinIntegrator` is the swap seam; the pose always advances by the
closed-form motor exponential (`galie.exp_screw3`), what varies is the ω
update:

  * `EulerSpin`    — explicit forward Euler (the bodies' ω update before
    ROADMAP 17.46; it gains energy and diverges once |ω| dt nears 1).
  * `Rk2Spin`      — explicit midpoint (RK2): O(dt²) local energy error.
  * `MidpointSpin` — IMPLICIT midpoint via fixed-point iteration: symplectic
    flavor, near-conserves energy and momentum over long runs.
  * `LgvciSpin`    — the true Lie-group VARIATIONAL integrator (ROADMAP 4.1b):
    Moser–Veselov discrete Euler equations. The relative rotation F ∈ SO(3)
    solves `F·J_d − J_d·Fᵀ = h·skew(Π)` (J_d the mass-distribution matrix,
    Π = Iω the body momentum), then `Π' = Fᵀ·Π`, `R' = R·F`. Because the
    scheme derives from a DISCRETE variational principle, the body momentum
    is transported by an exact rotation — world angular momentum is conserved
    to roundoff (not just to O(dtⁿ)) and energy oscillates boundedly. Its ω
    update (`rigid6.lgvci_rate`) is what `QuatBody6` / `ScrewBody6` use
    since ROADMAP 17.46.

Gates: `tests/test_integrator6.mojo` (cross parity + conservation ordering),
`benchmarks/bench_rigid6.mojo` (cost + drift tables).
"""

from std.math import sqrt
from geometry.vec import Real, Vec3, cross
from geometry.motor import Motor3
from geometry.galie import exp_screw3
from .screw import screw_velocity
from .rigid6 import Inertia3, lgvci_rate


def _torque_free(wb: Vec3, inertia: Inertia3) -> Vec3:
    """ω̇ = I⁻¹(−ω × Iω) in the principal body frame."""
    return inertia.apply_inv(-cross(wb, inertia.apply(wb)))


def _advance(pose: Motor3, wb: Vec3, dt: Real) -> Motor3:
    """Rotate the pose by the body rate ω over dt (closed-form motor exp)."""
    return (
        pose * exp_screw3(screw_velocity(wb, Vec3(0, 0, 0, 0)).scaled(dt))
    ).normalized()


trait SpinIntegrator(Movable, Deinitable):
    @staticmethod
    def step(
        pose: Motor3, wb: Vec3, inertia: Inertia3, dt: Real
    ) -> Tuple[Motor3, Vec3]: ...


struct EulerSpin(SpinIntegrator, Movable, Deinitable):
    @staticmethod
    def step(
        pose: Motor3, wb: Vec3, inertia: Inertia3, dt: Real
    ) -> Tuple[Motor3, Vec3]:
        var w2 = wb + _torque_free(wb, inertia) * dt
        return (_advance(pose, w2, dt), w2)


struct Rk2Spin(SpinIntegrator, Movable, Deinitable):
    @staticmethod
    def step(
        pose: Motor3, wb: Vec3, inertia: Inertia3, dt: Real
    ) -> Tuple[Motor3, Vec3]:
        var wm = wb + _torque_free(wb, inertia) * (dt * 0.5)
        var w2 = wb + _torque_free(wm, inertia) * dt
        return (_advance(pose, wm, dt), w2)


struct MidpointSpin(SpinIntegrator, Movable, Deinitable):
    """Implicit midpoint `ω½ = ω + f(ω½)·dt/2` by fixed-point iteration
    (converges fast for dt·|ω| ≪ 1), then `ω' = 2ω½ − ω`."""

    @staticmethod
    def step(
        pose: Motor3, wb: Vec3, inertia: Inertia3, dt: Real
    ) -> Tuple[Motor3, Vec3]:
        var wh = wb
        for _ in range(4):
            wh = wb + _torque_free(wh, inertia) * (dt * 0.5)
        var w2 = wh * 2 - wb
        return (_advance(pose, wh, dt), w2)


struct LgvciSpin(SpinIntegrator, Movable, Deinitable):
    """Moser–Veselov DMV step. The implicit equation is solved by fixed point
    on the rotation vector: `ax(F(f)·J_d − J_d·F(f)ᵀ) = I·f + O(|f|²)`, so
    `f ← f + I⁻¹(h·Π − ax(...))` contracts at rate O(h|ω|) from the explicit
    guess f₀ = h·ω (same convergence class as `MidpointSpin`'s iteration)."""

    @staticmethod
    def step(
        pose: Motor3, wb: Vec3, inertia: Inertia3, dt: Real
    ) -> Tuple[Motor3, Vec3]:
        var r = lgvci_rate(wb, inertia, dt)
        var f = r[0]
        var w2 = r[1]
        var pose2 = (
            pose * exp_screw3(screw_velocity(f, Vec3(0, 0, 0, 0)).scaled(1))
        ).normalized()
        return (pose2, w2)


def run_spin[I: SpinIntegrator](
    var pose: Motor3, var wb: Vec3, inertia: Inertia3, dt: Real, steps: Int
) -> Tuple[Motor3, Vec3]:
    for _ in range(steps):
        var r = I.step(pose, wb, inertia, dt)
        pose = r[0]
        wb = r[1]
    return (pose, wb)


def spin_energy(wb: Vec3, inertia: Inertia3) -> Real:
    var l = inertia.apply(wb)
    return (wb[0] * l[0] + wb[1] * l[1] + wb[2] * l[2]) * 0.5


def spin_momentum_world(pose: Motor3, wb: Vec3, inertia: Inertia3) -> Vec3:
    """World-frame angular momentum (exactly conserved by the true flow)."""
    return pose.to_quat_translation()[0].rotate(inertia.apply(wb))
