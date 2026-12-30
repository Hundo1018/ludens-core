"""What depends on the dimension in the rigid-body code written over `D`
(ROADMAP 17.107): the types of vectors, angular quantities and rotations, and
the leaf functions on them, each a `comptime if D == 2 ... else ...`.

`dim_world` (bodies, contacts) and `dim_joint` (joints) are written with these
and have no `2` or `3` of their own beyond shapes and the tile grid.
"""

from std.math import sqrt, isfinite, atan2
from geometry.vec import WorldType, Real, Vec2, Vec3, PadW, dot, cross, tangent_basis
from geometry.quat import Quat, slerp
from geometry.mat3 import Mat3x3
from geometry.trig import sin, cos
from .shape2d import Rot2, dot2, cross2, cross_sv, right_perp, len2, PI

comptime BivW[d: Int] = 1 if d == 2 else 4  # lanes of an angular quantity
comptime TanW[d: Int] = 1 if d == 2 else 2  # tangent directions of a contact
comptime VT[d: Int] = SIMD[WorldType, PadW[d]]
comptime BT[d: Int] = SIMD[WorldType, BivW[d]]
comptime TT[d: Int] = SIMD[WorldType, TanW[d]]
comptime RotT[d: Int] = Rot2 if d == 2 else Quat
comptime InvIT[d: Int] = Real if d == 2 else Mat3x3


comptime REBOUND_PASSES = 8  # 4 leave a flat capsule at 20 m/s a spin of 0.1 rad/s


def rebound_passes(points: Int) -> Int:
    """How often the rebound goes through the points of one contact. After one
    pass the first point has lost its speed again to the push at the second:
    a box that lands flat left with 0.88 of its restitution, turning."""
    return REBOUND_PASSES if points > 1 else 1


@always_inline
def vdot[D: Int](a: VT[D], b: VT[D]) -> Real:
    comptime if D == 2:
        return dot2(rebind[Vec2](a), rebind[Vec2](b))
    else:
        return dot(rebind[Vec3](a), rebind[Vec3](b))


@always_inline
def vlen[D: Int](a: VT[D]) -> Real:
    comptime if D == 2:
        return len2(rebind[Vec2](a))
    else:
        return sqrt(dot(rebind[Vec3](a), rebind[Vec3](a)))


@always_inline
def vsplat[D: Int](s: Real) -> VT[D]:
    """`s` in every real lane (the pad lane of a 3D vector stays 0)."""
    comptime if D == 2:
        return rebind[VT[D]](Vec2(s, s))
    else:
        return rebind[VT[D]](Vec3(s, s, s, 0))


@always_inline
def vfinite[D: Int](a: VT[D]) -> Bool:
    var ok = True
    comptime for k in range(D):
        ok = ok and isfinite(a[k])
    return ok


@always_inline
def wedge[D: Int](r: VT[D], j: VT[D]) -> BT[D]:
    """The wedge r ^ j: the torque of the force j at the arm r."""
    comptime if D == 2:
        return rebind[BT[D]](cross2(rebind[Vec2](r), rebind[Vec2](j)))
    else:
        return rebind[BT[D]](cross(rebind[Vec3](r), rebind[Vec3](j)))


@always_inline
def ang_cross[D: Int](w: BT[D], r: VT[D]) -> VT[D]:
    """The velocity of the point at arm r of a body turning at w."""
    comptime if D == 2:
        return rebind[VT[D]](cross_sv(rebind[Real](w), rebind[Vec2](r)))
    else:
        return rebind[VT[D]](cross(rebind[Vec3](w), rebind[Vec3](r)))


@always_inline
def inv_i_zero[D: Int]() -> InvIT[D]:
    comptime if D == 2:
        return rebind[InvIT[D]](Real(0))
    else:
        return rebind[InvIT[D]](Mat3x3.zero())


@always_inline
def inv_i_apply[D: Int](ii: InvIT[D], b: BT[D]) -> BT[D]:
    comptime if D == 2:
        return rebind[BT[D]](rebind[Real](ii) * rebind[Real](b))
    else:
        return rebind[BT[D]](rebind[Mat3x3](ii).matvec(rebind[Vec3](b)))


@always_inline
def inv_i_quad[D: Int](ii: InvIT[D], b: BT[D]) -> Real:
    """The value b . I^-1 b: the angular part of an effective mass."""
    comptime if D == 2:
        return rebind[Real](ii) * rebind[Real](b) * rebind[Real](b)
    else:
        return dot(rebind[Vec3](b), rebind[Mat3x3](ii).matvec(rebind[Vec3](b)))


@always_inline
def inv_i_trace[D: Int](ii: InvIT[D]) -> Real:
    comptime if D == 2:
        return rebind[Real](ii)
    else:
        var m = rebind[Mat3x3](ii)
        return m.m[0] + m.m[4] + m.m[8]


@always_inline
def ang_accel[D: Int](ii: InvIT[D], torque: BT[D], h: Real) -> BT[D]:
    comptime if D == 2:
        return rebind[BT[D]](h * rebind[Real](ii) * rebind[Real](torque))
    else:
        return rebind[BT[D]](rebind[Mat3x3](ii).matvec(rebind[Vec3](torque)) * h)


@always_inline
def world_inv_i[D: Int](q: RotT[D], body: BT[D]) -> InvIT[D]:
    """The inverse inertia in world axes from the body-frame diagonal."""
    comptime if D == 2:
        return rebind[InvIT[D]](rebind[Real](body))
    else:
        var qq = rebind[Quat](q)
        var d = rebind[Vec3](body)
        var e0 = qq.rotate(Vec3(1, 0, 0, 0))
        var e1 = qq.rotate(Vec3(0, 1, 0, 0))
        var e2 = qq.rotate(Vec3(0, 0, 1, 0))
        var r0 = e0 * (d[0] * e0[0]) + e1 * (d[1] * e1[0]) + e2 * (d[2] * e2[0])
        var r1 = e0 * (d[0] * e0[1]) + e1 * (d[1] * e1[1]) + e2 * (d[2] * e2[1])
        var r2 = e0 * (d[0] * e0[2]) + e1 * (d[1] * e1[2]) + e2 * (d[2] * e2[2])
        return rebind[InvIT[D]](Mat3x3.from_rows(r0, r1, r2))


def as_vec3[D: Int](v: VT[D]) -> Vec3:
    comptime if D == 2:
        return Vec3(v[0], v[1], 0, 0)
    else:
        return rebind[Vec3](v)


def inv_i_free[D: Int](ii: InvIT[D], free: BT[D]) -> InvIT[D]:
    """The inverse inertia of a body that turns only about the axes where
    `free` is 1."""
    comptime if D == 2:
        return rebind[InvIT[D]](rebind[Real](ii) * rebind[Real](free))
    else:
        var m = rebind[Mat3x3](ii)
        var f = rebind[Vec3](free)
        for r in range(3):
            for c in range(3):
                m.m[r * 3 + c] = m.m[r * 3 + c] * f[r] * f[c]
        return rebind[InvIT[D]](m)


def kinetic[D: Int](mass: Real, inertia: BT[D], q: RotT[D], v: VT[D], w: BT[D]) -> Float64:
    """Kinetic energy of a body with the body-frame diagonal `inertia`."""
    var e: Float64 = 0
    comptime for ax in range(D):
        e += Float64(mass) * Float64(v[ax]) * Float64(v[ax])
    comptime if D == 2:
        e += Float64(rebind[Real](inertia)) * Float64(rebind[Real](w)) * Float64(rebind[Real](w))
    else:
        var l = rebind[Quat](q).conjugate().rotate(rebind[Vec3](w))
        var ib = rebind[Vec3](inertia)
        comptime for ax in range(3):
            e += Float64(ib[ax]) * Float64(l[ax]) * Float64(l[ax])
    return 0.5 * e


@always_inline
def biv_recip[D: Int](inertia: BT[D]) -> BT[D]:
    """Lane-wise 1 / inertia, 0 where the inertia is not positive."""
    comptime if D == 2:
        var i = rebind[Real](inertia)
        return rebind[BT[D]](Real(0) if i <= 0 else Real(1) / i)
    else:
        var v = rebind[Vec3](inertia)
        return rebind[BT[D]](
            Vec3(
                Real(0) if v[0] <= 0 else Real(1) / v[0],
                Real(0) if v[1] <= 0 else Real(1) / v[1],
                Real(0) if v[2] <= 0 else Real(1) / v[2],
                0,
            )
        )


@always_inline
def ang_speed[D: Int](w: BT[D]) -> Real:
    comptime if D == 2:
        return abs(rebind[Real](w))
    else:
        return sqrt(dot(rebind[Vec3](w), rebind[Vec3](w)))


@always_inline
def ang_finite[D: Int](w: BT[D]) -> Bool:
    comptime if D == 2:
        return isfinite(rebind[Real](w))
    else:
        return isfinite(w[0]) and isfinite(w[1]) and isfinite(w[2])


@always_inline
def rot_identity[D: Int]() -> RotT[D]:
    comptime if D == 2:
        return rebind[RotT[D]](Rot2.identity())
    else:
        return rebind[RotT[D]](Quat.identity())


@always_inline
def rot_rotate[D: Int](q: RotT[D], v: VT[D]) -> VT[D]:
    comptime if D == 2:
        return rebind[VT[D]](rebind[Rot2](q).rotate(rebind[Vec2](v)))
    else:
        return rebind[VT[D]](rebind[Quat](q).rotate(rebind[Vec3](v)))


@always_inline
def rot_delta[D: Int](q: RotT[D], q0: RotT[D]) -> RotT[D]:
    """The product q q0^-1: the rotation since q0."""
    comptime if D == 2:
        var a = rebind[Rot2](q)
        var b = rebind[Rot2](q0)
        return rebind[RotT[D]](a.mul(Rot2(b.c, -b.s)))
    else:
        return rebind[RotT[D]](rebind[Quat](q) * rebind[Quat](q0).conjugate())


@always_inline
def rot_integrate[D: Int](q: RotT[D], w: BT[D], h: Real) -> RotT[D]:
    comptime if D == 2:
        var ww = rebind[Real](w)
        if ww != 0:
            return rebind[RotT[D]](rebind[Rot2](q).integrate(h * ww))
        return q
    else:
        var qq = rebind[Quat](q)
        var hw = rebind[Vec3](w) * (h * Real(0.5))
        var dq = Quat(hw[0], hw[1], hw[2], 0) * qq
        return rebind[RotT[D]](Quat(qq.x + dq.x, qq.y + dq.y, qq.z + dq.z, qq.w + dq.w).normalized())


@always_inline
def rot_same[D: Int](a: RotT[D], b: RotT[D]) -> Bool:
    comptime if D == 2:
        var p = rebind[Rot2](a)
        var q = rebind[Rot2](b)
        return p.c == q.c and p.s == q.s
    else:
        var p = rebind[Quat](a)
        var q = rebind[Quat](b)
        return p.x == q.x and p.y == q.y and p.z == q.z and p.w == q.w


@always_inline
def rot_finite[D: Int](q: RotT[D]) -> Bool:
    comptime if D == 2:
        var a = rebind[Rot2](q)
        return isfinite(a.c) and isfinite(a.s)
    else:
        var a = rebind[Quat](q)
        return isfinite(a.x) and isfinite(a.y) and isfinite(a.z) and isfinite(a.w)


@always_inline
def tangent[D: Int](n: VT[D], k: Int) -> VT[D]:
    """The k-th of the D - 1 unit tangents of a contact normal."""
    comptime if D == 2:
        return rebind[VT[D]](right_perp(rebind[Vec2](n)))
    else:
        var t = tangent_basis(rebind[Vec3](n))
        return rebind[VT[D]](t[0] if k == 0 else t[1])


@always_inline
def rot_mul[D: Int](a: RotT[D], b: RotT[D]) -> RotT[D]:
    """The rotation b, then a."""
    comptime if D == 2:
        return rebind[RotT[D]](rebind[Rot2](a).mul(rebind[Rot2](b)))
    else:
        return rebind[RotT[D]](rebind[Quat](a) * rebind[Quat](b))


@always_inline
def rot_inv[D: Int](q: RotT[D]) -> RotT[D]:
    comptime if D == 2:
        var a = rebind[Rot2](q)
        return rebind[RotT[D]](Rot2(a.c, -a.s))
    else:
        return rebind[RotT[D]](rebind[Quat](q).conjugate())


def rot_onto[D: Int](axis: VT[D]) -> RotT[D]:
    """The shortest rotation that takes the x axis to the unit `axis`."""
    comptime if D == 2:
        return rebind[RotT[D]](Rot2(axis[0], axis[1]))
    else:
        var u = rebind[Vec3](axis)
        if u[0] < -0.99999:
            return rebind[RotT[D]](Quat(0, 0, 1, 0))  # half a turn about z
        return rebind[RotT[D]](Quat(0, -u[2], u[1], 1 + u[0]).normalized())


def rot_between[D: Int](a: RotT[D], b: RotT[D], t: Real) -> RotT[D]:
    """The rotation at part `t` of the short way round from a to b."""
    comptime if D == 2:
        var angle = rebind[Real](rot_log[D](rot_delta[D](b, a)))
        return rebind[RotT[D]](Rot2.from_angle(angle * t).mul(rebind[Rot2](a)))
    else:
        return rebind[RotT[D]](slerp(rebind[Quat](a), rebind[Quat](b), t))


def rot_log[D: Int](q: RotT[D]) -> BT[D]:
    """The rotation as an angular quantity (3D: axis x angle), the short way
    round."""
    comptime if D == 2:
        var a = rebind[Rot2](q)
        return rebind[BT[D]](atan2(a.s, a.c))
    else:
        var a = rebind[Quat](q)
        var v = Vec3(a.x, a.y, a.z, 0) * (Real(1) if a.w >= 0 else Real(-1))
        var s = sqrt(dot(v, v))
        if s < 1e-7:
            return rebind[BT[D]](v * 2)
        return rebind[BT[D]](v * (Real(2) * atan2(s, abs(a.w)) / s))


def turn_rate[D: Int](turn: BT[D], n: Int, h: Real) -> BT[D]:
    """The angular velocity with which `n` calls of `rot_integrate` over `h`
    each turn a body by `turn` (as `rot_log` gives it). One call turns by
    atan(w h) in 2D and by 2 atan(w h / 2) in 3D; it is asked for at most 1.5
    and 3 radians."""
    var angle = ang_speed[D](turn)
    if not (angle > 0):
        return BT[D](0)
    var share = Real(1) if D == 2 else Real(2)
    var part = min(angle / (Real(n) * share), Real(1.5))
    return turn * (share * sin(part) / (cos(part) * h * angle))


@always_inline
def unit_axis[D: Int](k: Int) -> VT[D]:
    var e = VT[D](0)
    e[k] = 1
    return e


@always_inline
def bdot[D: Int](a: BT[D], b: BT[D]) -> Real:
    comptime if D == 2:
        return rebind[Real](a) * rebind[Real](b)
    else:
        return dot(rebind[Vec3](a), rebind[Vec3](b))


def solve_symmetric[n: Int, W: Int](k: Array[SIMD[WorldType, W], n], r: SIMD[WorldType, W]) -> SIMD[WorldType, W]:
    """The x with K x = r for a symmetric positive semi-definite n x n matrix
    (row i is `k[i]`). A direction K does not move gets x = 0."""
    var a = k.copy()
    var b = r
    var top: Real = 0
    comptime for i in range(n):
        top = max(top, a[i][i])
    var eps = top * Real(1e-6)
    comptime for i in range(n):
        if not (a[i][i] > eps):
            continue
        comptime for j in range(i + 1, n):
            var f = a[j][i] / a[i][i]
            a[j] = a[j] - a[i] * f
            b[j] = b[j] - b[i] * f
    var x = SIMD[WorldType, W](0)
    comptime for m in range(n):
        comptime i = n - 1 - m
        if a[i][i] > eps:
            var sum = b[i]
            comptime for j in range(i + 1, n):
                sum -= a[i][j] * x[j]
            x[i] = sum / a[i][i]
    return x


# The contact points of one pair are solved again until none of them changes by
# more than this part of what all of them hold (`World._even_out`)
comptime PAIR_EVEN: Real = 0.01
comptime PAIR_ROUNDS = 16
# Only where a point changes the approach speed by more than this (m/s): at
# rest one round is enough
comptime PAIR_IMPACT: Real = 0.5


@fieldwise_init
struct SolverAim(Copyable, ImplicitlyCopyable, Movable):
    """What the normal row of a contact point aims at in one substep."""

    var bias: Real
    var mass_scale: Real
    var impulse_scale: Real


@fieldwise_init
struct Soft(Copyable, ImplicitlyCopyable, Movable):
    var bias_rate: Real
    var mass_scale: Real
    var impulse_scale: Real

    @staticmethod
    def make(hertz: Real, zeta: Real, h: Real) -> Self:
        if hertz == 0:
            return Self(0, 1, 0)
        var omega = Real(2) * PI * hertz
        var a1 = Real(2) * zeta + h * omega
        var a2 = h * omega * a1
        var a3 = Real(1) / (Real(1) + a2)
        return Self(omega / a1, a2 * a3, a3)


comptime _ALIKE: Real = 1e-3
"""Two rows whose matrix has a determinant below this part of the product of
its diagonal are taken as one: the body cannot turn between them."""


def push_both(k: Vec3, free: Vec2) -> Vec2:
    """The two impulses x >= 0 of contact rows that are solved together: with
    the matrix [[k0, k1], [k1, k2]] the speeds `free` + k x are >= 0, and 0
    where x > 0. Two equal ends get equal impulses, whichever comes first."""
    var det = k[0] * k[2] - k[1] * k[1]
    if det <= _ALIKE * k[0] * k[2]:
        var x = max(-min(free[0], free[1]), Real(0)) / (Real(0.5) * (k[0] + k[2]) + k[1])
        return Vec2(x, x)
    var x = Vec2(k[1] * free[1] - k[2] * free[0], k[1] * free[0] - k[0] * free[1]) * (Real(1) / det)
    if x[0] >= 0 and x[1] >= 0:
        return x
    var x0 = -free[0] / k[0]
    if x0 >= 0 and k[1] * x0 + free[1] >= 0:
        return Vec2(x0, 0)
    var x1 = -free[1] / k[2]
    if x1 >= 0 and k[1] * x1 + free[0] >= 0:
        return Vec2(0, x1)
    return Vec2(0, 0)


def rub_both(k: Vec3, slide: Vec2, was: Vec2, most: Vec2) -> Vec2:
    """The impulses of two friction rows that are solved together, from `was`:
    they stop the speeds `slide`, each at most `most` either way."""
    var det = k[0] * k[2] - k[1] * k[1]
    var x: Vec2
    if det <= _ALIKE * k[0] * k[2]:
        var each = -Real(0.5) * (slide[0] + slide[1]) / (Real(0.5) * (k[0] + k[2]) + k[1])
        x = was + Vec2(each, each)
    else:
        x = was + Vec2(k[1] * slide[1] - k[2] * slide[0], k[1] * slide[0] - k[0] * slide[1]) * (Real(1) / det)
    var over0 = abs(x[0]) > most[0]
    var over1 = abs(x[1]) > most[1]
    x = Vec2(min(max(x[0], -most[0]), most[0]), min(max(x[1], -most[1]), most[1]))
    # the one that holds takes over what the other cannot
    if over0 and not over1:
        var y = was[1] - (slide[1] + k[1] * (x[0] - was[0])) / k[2]
        x = Vec2(x[0], min(max(y, -most[1]), most[1]))
    elif over1 and not over0:
        var y = was[0] - (slide[0] + k[1] * (x[1] - was[1])) / k[0]
        x = Vec2(min(max(y, -most[0]), most[0]), x[1])
    return x
