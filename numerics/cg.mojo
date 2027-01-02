"""Conjugate gradients, plain and preconditioned.

CG is the right global solver for the systems this engine produces: they are
symmetric positive definite (mass plus stiffness, or a Laplacian), large, and
sparse. It needs only `A @ x`, so it works matrix-free, and its convergence is
governed by the condition number rather than by the mesh size directly — which
is exactly why a preconditioner is not an optimisation but a change in what is
solvable.

Everything here reports rather than assumes. `CgResult` carries whether the
solve converged, how many iterations it used and the final relative residual,
because "the solver returned" and "the solver solved it" are different claims
and a physics step that mistakes one for the other produces a plausible-looking
wrong answer. A stalled or diverging solve is detected and reported, not
silently accepted: `test_numerics` drives both cases on purpose.

MIXED PRECISION, and not as a refinement. The operator applies in float32
because that is what the engine's state is, but the Krylov recurrence runs in
float64. Measured on the 1D Poisson system: at n=64 a float32 recurrence
converges to a relative residual of 1.6e-7, and at n=256 it DIVERGES — final
residual 8.4, solution off by 4560. The condition number there is around 2.6e4,
which eats most of float32's seven digits, and what is left is not enough to
keep the search directions conjugate. Widening the recurrence costs two
conversions per iteration and is the difference between a solver that works at
scale and one that quietly does not.

Vectors are flat lists; see `vecops` for why they are not `List[Vec3]`.
"""

from std.math import sqrt
from geometry.vec import Real
from .sparse import LinearOperator
from .vecops import (
    zeros, zeros64, dot64, axpy64, scale_add64, norm64, narrow, widen, norm2,
)


@fieldwise_init
struct CgResult(Copyable, ImplicitlyCopyable, Movable):
    """What a solve actually did.

    `converged` is the only field a caller may treat as permission to use the
    answer. `stalled` separates "ran out of iterations" from "the operator is
    not what CG assumed" — the second means no iteration budget will help."""

    var converged: Bool
    # True only for a genuine BREAKDOWN: a search direction along which the
    # operator is not positive definite. An earlier version also set it from a
    # "residual has not improved for 32 iterations" heuristic, which was wrong
    # in a way worth recording -- CG minimises the A-norm of the ERROR, not the
    # residual norm, so ||r|| is not monotonic and plateaus early on a
    # well-posed problem. That heuristic reported the n=256 Poisson system as
    # stalled at iteration 33 when it was converging normally and needed ~180.
    # Running out of iterations is `converged=False, stalled=False`; those are
    # different situations and the caller can act on the difference.
    var stalled: Bool
    var iters: Int
    var residual: Real  # final ||b - Ax|| / ||b||


trait Preconditioner:
    """An approximate inverse of the operator, symmetric and positive definite."""

    def solve(self, r: List[Float64], mut z: List[Float64]):
        """`z` = M^-1 `r`."""
        ...


struct _Diagonal(Preconditioner, Movable):
    var minv: List[Float64]

    def __init__(out self, var minv: List[Float64]):
        self.minv = minv^

    def solve(self, r: List[Float64], mut z: List[Float64]):
        for i in range(len(self.minv)):
            z[i] = self.minv[i] * r[i]


def cg[Op: LinearOperator](
    a: Op, b: List[Real], mut x: List[Real],
    tol: Real = 1e-6, max_iters: Int = 0,
) -> CgResult:
    """Solve `A x = b` by conjugate gradients, starting from `x`.

    `max_iters = 0` means `n`, the dimension — in exact arithmetic CG converges
    in at most that many steps, so needing more is a statement about rounding,
    not about the algorithm."""
    var one = zeros64(a.size())
    for i in range(len(one)):
        one[i] = 1.0
    return pcg_with(a, _Diagonal(one^), b, x, tol, max_iters)


def pcg[Op: LinearOperator](
    a: Op, b: List[Real], mut x: List[Real],
    tol: Real = 1e-6, max_iters: Int = 0,
) -> CgResult:
    """CG with Jacobi (diagonal) preconditioning.

    Jacobi is the cheapest useful preconditioner and the only one always
    available: it needs the diagonal, which the operator interface already
    exposes. It helps exactly when the diagonal VARIES — a stiffness matrix
    with elements of very different sizes, a mass matrix with a heavy body next
    to a light one. On a uniform Poisson matrix the diagonal is constant, so
    Jacobi is a scalar multiple of the identity and changes nothing at all.
    `bench_numerics` reports both regimes rather than only the flattering one:
    a preconditioner that helped everywhere would be a sign of a measurement
    error, not of a good preconditioner."""
    var diag = zeros(a.size())
    a.diagonal(diag)
    var minv = zeros64(len(diag))
    for i in range(len(diag)):
        # A zero diagonal means the row is entirely off-diagonal; the
        # identity is the only safe choice and costs one multiply.
        minv[i] = 1.0 / Float64(diag[i]) if diag[i] != 0 else 1.0
    return pcg_with(a, _Diagonal(minv^), b, x, tol, max_iters)


trait KrylovSystem:
    """A x = b with its vectors: what `conjugate_gradients` needs done to them, however they are laid out."""

    def start(mut self) -> Tuple[Float64, Float64]:
        """`r` = b - A x; returns |b| and |r|."""
        ...

    def zero(mut self):
        """`x` = 0: the answer when b is."""
        ...

    def precondition(mut self) -> Float64:
        """`z` = M^-1 r; returns r . z."""
        ...

    def search(mut self, beta: Float64) -> Float64:
        """`p` = z + beta p; returns p . A p."""
        ...

    def advance(mut self, alpha: Float64) -> Float64:
        """`x` += alpha p, r -= alpha A p; returns |r|."""
        ...


def conjugate_gradients[S: KrylovSystem](mut s: S, tol: Float64, limit: Int) -> CgResult:
    """The recurrence and when it ends, for every solver here that preconditions: two copies that must agree would be two
    chances to make the same subtle sign error differently."""
    var sizes = s.start()
    if sizes[0] == 0:
        # A zero right-hand side has the zero solution, and the relative
        # residual would be 0/0. Leaving a non-zero starting guess in place
        # would be wrong, so it is cleared explicitly.
        s.zero()
        return CgResult(True, False, 0, 0)
    var rel = sizes[1] / sizes[0]
    if rel <= tol:
        return CgResult(True, False, 0, Real(rel))
    var rz_old = Float64(0)
    for k in range(limit):
        var rz = s.precondition()
        var pap = s.search(rz / rz_old if k > 0 else 0)
        if not (pap > 0):
            # p^T A p <= 0 means A is not positive definite along p. Continuing
            # would step the wrong way along that direction and return a
            # confidently wrong answer, so the solve stops and says so.
            return CgResult(False, True, k, Real(rel))
        rel = s.advance(rz / pap) / sizes[0]
        if rel <= tol:
            return CgResult(True, False, k + 1, Real(rel))
        rz_old = rz
    return CgResult(False, False, limit, Real(rel))


struct _Listed[Op: LinearOperator, M: Preconditioner, oa: Origin[mut=False], om: Origin[mut=False]](KrylovSystem, Movable):
    """An operator and a preconditioner on flat lists."""

    var a: Pointer[Self.Op, Self.oa]
    var m: Pointer[Self.M, Self.om]
    var b: List[Float64]
    var x: List[Float64]
    var r: List[Float64]
    var z: List[Float64]
    var p: List[Float64]
    var ap: List[Float64]
    var narrowed: List[Real]
    var applied: List[Real]

    def __init__(out self, ref [Self.oa] a: Self.Op, ref [Self.om] m: Self.M, b: List[Real], x: List[Real]):
        var n = a.size()
        self.a = Pointer(to=a)
        self.m = Pointer(to=m)
        self.b = zeros64(n)
        self.x = zeros64(n)
        widen(b, self.b)
        widen(x, self.x)
        self.r = zeros64(n)
        self.z = zeros64(n)
        self.p = zeros64(n)
        self.ap = zeros64(n)
        self.narrowed = zeros(n)
        self.applied = zeros(n)

    def start(mut self) -> Tuple[Float64, Float64]:
        narrow(self.x, self.narrowed)
        self.a[].apply(self.narrowed, self.applied)
        for i in range(len(self.r)):
            self.r[i] = self.b[i] - Float64(self.applied[i])
        return (norm64(self.b), norm64(self.r))

    def zero(mut self):
        for i in range(len(self.x)):
            self.x[i] = 0

    def precondition(mut self) -> Float64:
        self.m[].solve(self.r, self.z)
        return dot64(self.r, self.z)

    def search(mut self, beta: Float64) -> Float64:
        scale_add64(beta, self.p, self.z)
        narrow(self.p, self.narrowed)
        self.a[].apply(self.narrowed, self.applied)
        widen(self.applied, self.ap)
        return dot64(self.p, self.ap)

    def advance(mut self, alpha: Float64) -> Float64:
        axpy64(alpha, self.p, self.x)
        axpy64(-alpha, self.ap, self.r)
        return norm64(self.r)


def pcg_with[Op: LinearOperator, M: Preconditioner](
    a: Op, m: M, b: List[Real], mut x: List[Real],
    tol: Real = 1e-6, max_iters: Int = 0,
) -> CgResult:
    """CG with any preconditioner."""
    var s = _Listed(a, m, b, x)
    var r = conjugate_gradients(s, Float64(tol), max_iters if max_iters > 0 else a.size())
    narrow(s.x, x)
    return r


def jacobi_solve[Op: LinearOperator](
    a: Op, b: List[Real], mut x: List[Real], iters: Int
) -> Real:
    """The control group: plain Jacobi iteration, the local method this engine
    already uses everywhere.

    Kept beside CG so the comparison the whole package is justified by can
    actually be run — "global solve beats local iteration" is a claim about two
    methods on the same system, and both have to be present to measure it.
    Returns the final relative residual."""
    var n = a.size()
    var diag = zeros(n)
    a.diagonal(diag)
    var ax = zeros(n)
    var bnorm = norm2(b)
    if bnorm == 0:
        return 0
    for _ in range(iters):
        a.apply(x, ax)
        for i in range(n):
            if diag[i] != 0:
                x[i] += (b[i] - ax[i]) / diag[i]
    a.apply(x, ax)
    var r = zeros(n)
    for i in range(n):
        r[i] = b[i] - ax[i]
    return norm2(r) / bnorm
