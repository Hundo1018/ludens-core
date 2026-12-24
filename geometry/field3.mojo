"""3-vectors and quaternions over any `SolverField` scalar.

One program for plain numbers, derivatives and batches of worlds
(`geometry.field`); used by the differentiable solver (`physics.diffsolver`),
its contact geometry (`collision.manifold_field`) and inverse kinematics
(`procedural.ik_ad`)."""

from .vec import Real, Vec3
from .field import SolverField
from .quat import Quat


# ------------------------------------------------------------- 3-vectors


@fieldwise_init
struct V3[F: SolverField](Copyable, ImplicitlyCopyable, Movable):
    var x: Self.F
    var y: Self.F
    var z: Self.F

    @staticmethod
    def zero() -> Self:
        return Self(Self.F.zero(), Self.F.zero(), Self.F.zero())

    @staticmethod
    def const(v: Vec3) -> Self:
        return Self(Self.F.const(v[0]), Self.F.const(v[1]), Self.F.const(v[2]))

    @staticmethod
    def lanes(v: List[Vec3]) -> Self:
        """A constant with `v[k]` in lane `k`."""
        var c = Array[List[Real], 3](fill=List[Real]())
        for k in range(len(v)):
            for i in range(3):
                c[i].append(v[k][i])
        return Self(Self.F.lanes(c[0]), Self.F.lanes(c[1]), Self.F.lanes(c[2]))

    @staticmethod
    def pick(xs: List[Self], idx: List[Int]) -> Self:
        """`xs[idx[k]]` in lane `k`."""
        var c = Array[List[Self.F], 3](fill=List[Self.F]())
        for v in xs:
            c[0].append(v.x)
            c[1].append(v.y)
            c[2].append(v.z)
        return Self(Self.F.pick(c[0], idx), Self.F.pick(c[1], idx), Self.F.pick(c[2], idx))

    def value(self) -> Vec3:
        return Vec3(self.x.value(), self.y.value(), self.z.value(), 0)

    def lane(self, k: Int) -> Vec3:
        """The vector in world `k`, without its derivative."""
        return Vec3(self.x.lane(k), self.y.lane(k), self.z.lane(k), 0)

    def at(self, i: Int) -> Self.F:
        return self.x if i == 0 else (self.y if i == 1 else self.z)

    def __add__(self, o: Self) -> Self:
        return Self(self.x + o.x, self.y + o.y, self.z + o.z)

    def __sub__(self, o: Self) -> Self:
        return Self(self.x - o.x, self.y - o.y, self.z - o.z)

    def __mul__(self, s: Self.F) -> Self:
        return Self(self.x * s, self.y * s, self.z * s)

    def dot(self, o: Self) -> Self.F:
        return self.x * o.x + self.y * o.y + self.z * o.z

    def cross(self, o: Self) -> Self:
        return Self(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )

    def unit(self) -> Self:
        return self * self.dot(self).root().recip()


def relu[F: SolverField](x: F) -> F:
    """Branch-free max(x, 0)."""
    return x * x.positive()


def clamp_sym[F: SolverField](x: F, cap: F) -> F:
    """Clamp `x` to [-cap, cap] (cap >= 0), branch-free."""
    return x - relu(x - cap) + relu(F.zero() - cap - x)


def clamp01[F: SolverField](x: F) -> F:
    """Clamp `x` to [0, 1], branch-free."""
    return x - relu(x - F.const(1)) + relu(F.zero() - x)


def relu_k[F: SolverField](x: F, k: Real) -> F:
    """`relu`, or with k > 0 the smooth x / (1 + exp(-k x)) (ROADMAP 17.84):
    within 1/k of relu, with a derivative that passes through 0."""
    return relu(x) if k <= 0 else x * x.smooth_positive(k)


def clamp_sym_k[F: SolverField](x: F, cap: F, k: Real) -> F:
    """`clamp_sym` built on `relu_k`."""
    return x - relu_k(x - cap, k) + relu_k(F.zero() - cap - x, k)


def length[F: SolverField](v: V3[F]) -> F:
    return v.dot(v).root()


def tangent_basis_f[F: SolverField](n: V3[F]) -> Tuple[V3[F], V3[F]]:
    """`geometry.vec.tangent_basis` branch-free: seed (0,1,0) when |n.x| >
    0.9 else (1,0,0), then t1 = seed x n normalised, t2 = n x t1."""
    var s = (n.x * n.x - F.const(0.81)).positive()
    var one = F.const(1)
    var seed = V3[F](one - s, s, F.zero())
    var t1 = seed.cross(n)
    var l2 = t1.dot(t1)
    var floor = F.const(1e-12)
    l2 = l2 + relu(floor - l2)
    t1 = t1 * l2.root().recip()
    return (t1, n.cross(t1))


# ------------------------------------------------------------ quaternion


@fieldwise_init
struct QF[F: SolverField](Copyable, ImplicitlyCopyable, Movable):
    var x: Self.F
    var y: Self.F
    var z: Self.F
    var w: Self.F

    @staticmethod
    def identity() -> Self:
        return Self(Self.F.zero(), Self.F.zero(), Self.F.zero(), Self.F.const(1))

    @staticmethod
    def const(q: Quat) -> Self:
        return Self(Self.F.const(q.x), Self.F.const(q.y), Self.F.const(q.z), Self.F.const(q.w))

    def value(self) -> Quat:
        return Quat(self.x.value(), self.y.value(), self.z.value(), self.w.value())

    def lane(self, k: Int) -> Quat:
        """The quaternion in world `k`, without its derivative."""
        return Quat(self.x.lane(k), self.y.lane(k), self.z.lane(k), self.w.lane(k))

    @staticmethod
    def pick(xs: List[Self], idx: List[Int]) -> Self:
        """`xs[idx[k]]` in lane `k`."""
        var c = Array[List[Self.F], 4](fill=List[Self.F]())
        for v in xs:
            c[0].append(v.x)
            c[1].append(v.y)
            c[2].append(v.z)
            c[3].append(v.w)
        return Self(Self.F.pick(c[0], idx), Self.F.pick(c[1], idx), Self.F.pick(c[2], idx), Self.F.pick(c[3], idx))

    def conjugate(self) -> Self:
        var z = Self.F.zero()
        return Self(z - self.x, z - self.y, z - self.z, self.w)

    def rotate(self, v: V3[Self.F]) -> V3[Self.F]:
        """Same formula as `geometry.quat.Quat.rotate`."""
        var qv = V3[Self.F](self.x, self.y, self.z)
        var t = qv.cross(v) * Self.F.const(2)
        return v + t * self.w + qv.cross(t)

    def axes(self) -> Array[V3[Self.F], 3]:
        """The turned x, y and z axes."""
        var out = Array[V3[Self.F], 3](fill=self.rotate(V3[Self.F].const(Vec3(1, 0, 0, 0))))
        out[1] = self.rotate(V3[Self.F].const(Vec3(0, 1, 0, 0)))
        out[2] = self.rotate(V3[Self.F].const(Vec3(0, 0, 1, 0)))
        return out^

    def turned(self, w: V3[Self.F], h: Self.F) -> Self:
        """Turned at the constant world rate `w` for `h`: `exp(h w / 2) q`, by
        the series in `|h w / 2|^2` (no root, so also differentiable at rest;
        exact to float32 up to half a turn in `h`)."""
        var half = h * Self.F.const(0.5)
        var v = w * half
        var u = v.dot(v)
        var s = Self.F.const(1.0 / 6227020800.0)
        var c = Self.F.const(1.0 / 479001600.0)
        # sin(x)/x and cos(x) as polynomials of x^2, highest power first
        var sc: List[Real] = [-1.0 / 39916800.0, 1.0 / 362880.0, -1.0 / 5040.0, 1.0 / 120.0, -1.0 / 6.0, 1.0]
        var cc: List[Real] = [-1.0 / 3628800.0, 1.0 / 40320.0, -1.0 / 720.0, 1.0 / 24.0, -0.5, 1.0]
        for k in range(len(sc)):
            s = s * u + Self.F.const(sc[k])
            c = c * u + Self.F.const(cc[k])
        v = v * s
        var q = Self(
            v.x * self.w + v.y * self.z - v.z * self.y + c * self.x,
            v.y * self.w + v.z * self.x - v.x * self.z + c * self.y,
            v.z * self.w + v.x * self.y - v.y * self.x + c * self.z,
            c * self.w - v.x * self.x - v.y * self.y - v.z * self.z,
        )
        var inv = (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w).root().recip()
        return Self(q.x * inv, q.y * inv, q.z * inv, q.w * inv)

    def integrate(self, w: V3[Self.F], h: Self.F) -> Self:
        """First-order exponential: q + (h/2)·(w,0)·q, renormalised."""
        var hh = h * Self.F.const(0.5)
        var dx = (w.x * self.w + w.y * self.z - w.z * self.y) * hh
        var dy = (w.y * self.w + w.z * self.x - w.x * self.z) * hh
        var dz = (w.z * self.w + w.x * self.y - w.y * self.x) * hh
        var dw = (Self.F.zero() - w.x * self.x - w.y * self.y - w.z * self.z) * hh
        var q = Self(self.x + dx, self.y + dy, self.z + dz, self.w + dw)
        var inv = (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w).root().recip()
        return Self(q.x * inv, q.y * inv, q.z * inv, q.w * inv)
