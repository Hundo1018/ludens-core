"""Differentiable IK (ROADMAP 17.3): the gradients of `procedural.ik` and the solver built on them.

  `jacobian_ik`     a chain of any length with a fixed root, solved by damped least squares; the Jacobian of its end
                    comes from running the chain's own forward kinematics over dual numbers, not from a formula
                    written beside it. Third member of the seam in `procedural.ik` (closed form, FABRIK).
                    Slower than FABRIK at every length measured (`bench_ik`).
  `two_bone_grad`   where the knee and the ankle of the closed form go when a bone length, the target or the pole
                    changes: to fit a rig to observed joints, or to carry a loss on the pose back to its target
  `two_bone_field`  the closed form over any `SolverField`, for a caller with its own dual numbers or tape

The gradient has the closed form's own breaks: it grows without bound as the pole nears the root-target line (the knee
flips there) and as the leg straightens. On the pole line, where the closed form keeps some side, the pole's part is 0.
"""

from std.math import sqrt, isfinite
from geometry.vec import Real, Vec3, dot, cross, length
from geometry.quat import Quat
from geometry.field import SolverField, RealF, DualBatch


@fieldwise_init
struct V3[F: SolverField](Copyable, ImplicitlyCopyable, Movable):
    """Three coefficients of a field, with the vector operations IK needs."""

    var x: Self.F
    var y: Self.F
    var z: Self.F

    @staticmethod
    def const(v: Vec3) -> Self:
        return Self(Self.F.const(v[0]), Self.F.const(v[1]), Self.F.const(v[2]))

    def value(self) -> Vec3:
        return Vec3(self.x.value(), self.y.value(), self.z.value(), 0)

    def __add__(self, o: Self) -> Self:
        return Self(self.x + o.x, self.y + o.y, self.z + o.z)

    def __sub__(self, o: Self) -> Self:
        return Self(self.x - o.x, self.y - o.y, self.z - o.z)

    def __mul__(self, k: Self.F) -> Self:
        return Self(self.x * k, self.y * k, self.z * k)

    def dot(self, o: Self) -> Self.F:
        return self.x * o.x + self.y * o.y + self.z * o.z

    def cross(self, o: Self) -> Self:
        return Self(
            self.y * o.z - self.z * o.y, self.z * o.x - self.x * o.z, self.x * o.y - self.y * o.x
        )

    def unit(self) -> Self:
        return self * self.dot(self).root().recip()


# ---------------------------------------------------------------- the chain


def _turn[F: SolverField](u: V3[F], v: V3[F]) -> V3[F]:
    """`v` turned by the unit quaternion along (1, u): by 2 u to first order."""
    var c = u.cross(v)
    var k = F.const(2) * (F.const(1) + u.dot(u)).recip()
    return v + (c + u.cross(c)) * k


def chain_end[F: SolverField](joints: List[Vec3], half: List[V3[F]]) -> V3[F]:
    """Where the last joint goes when joint i turns everything after it by the unit quaternion along (1, half[i])."""
    var n = len(joints)
    var e = V3[F].const(joints[n - 1])
    for i in range(n - 2, -1, -1):
        var j = V3[F].const(joints[i])
        e = j + _turn(half[i], e - j)
    return e


def chain_jacobian(joints: List[Vec3]) -> List[Vec3]:
    """The end's velocity per unit turn rate: entry 3 i + k for joint i about world axis k. Four turns per pass."""
    var m = 3 * (len(joints) - 1)
    var out = List[Vec3](capacity=m)
    var half = List[V3[DualBatch]](length=len(joints) - 1, fill=V3[DualBatch].const(Vec3(0, 0, 0, 0)))
    for first in range(0, m, 4):
        for c in range(first, min(first + 4, m)):
            var d = DualBatch.zero()
            d.b[c - first] = 0.5  # `half` is half the turn
            if c % 3 == 0:
                half[c // 3].x = d
            elif c % 3 == 1:
                half[c // 3].y = d
            else:
                half[c // 3].z = d
        var e = chain_end(joints, half)
        for c in range(first, min(first + 4, m)):
            var l = c - first
            out.append(Vec3(e.x.b[l], e.y.b[l], e.z.b[l], 0))
            half[c // 3] = V3[DualBatch].const(Vec3(0, 0, 0, 0))
    return out^


def _apply(joints: List[Vec3], lens: List[Real], turns: List[Vec3]) -> List[Vec3]:
    """The chain after each joint i turned everything beyond it by `turns[i]` (as `chain_end`), lengths restored."""
    var out = List[Vec3](capacity=len(joints))
    out.append(joints[0])
    var q = Quat.identity()
    for i in range(len(lens)):
        var h = turns[i] * 0.5
        q = (q * Quat(h[0], h[1], h[2], 1).normalized()).normalized()
        var b = q.rotate(joints[i + 1] - joints[i])
        var l = length(b)
        out.append(out[i] + b * (lens[i] / l if l > 1e-12 else Real(0)))
    return out^


def _solve3(a: Vec3, b: Vec3, c: Vec3, r: Vec3) -> Vec3:
    """X with [a b c] X = r, for a symmetric positive definite matrix given by its columns."""
    var bc = cross(b, c)
    var det = dot(a, bc)
    if not (abs(det) > 0):
        return Vec3(0, 0, 0, 0)
    return Vec3(dot(r, bc), dot(a, cross(r, c)), dot(a, cross(b, r)), 0) / det


def jacobian_ik(mut joints: List[Vec3], target: Vec3, iters: Int = 50, tol: Real = 1e-4) -> Int:
    """Solve in place with `joints[0]` fixed; returns the iterations used, `iters` when the end is still more than `tol`
    away. As `fabrik`: 0 with the chain laid straight for a target out of reach, 0 with it untouched for one that is
    not finite."""
    var n = len(joints)
    if n < 2 or not (isfinite(target[0]) and isfinite(target[1]) and isfinite(target[2])):
        return 0
    var lens = List[Real](capacity=n - 1)
    var total = Real(0)
    for i in range(n - 1):
        lens.append(length(joints[i + 1] - joints[i]))
        total += lens[i]
    var away = target - joints[0]
    if length(away) >= total:
        var dir = away / max(length(away), Real(1e-12))
        for i in range(n - 1):
            joints[i + 1] = joints[i] + dir * lens[i]
        return 0
    var err = target - joints[n - 1]
    var miss = length(err)
    var damping = Real(1e-3)
    var turns = List[Vec3](length=n - 1, fill=Vec3(0, 0, 0, 0))
    var it = 0
    while it < iters and miss > tol:
        var jac = chain_jacobian(joints)
        # J Jt is 3 x 3 whatever the chain's length
        var a = Vec3(0, 0, 0, 0)
        var b = Vec3(0, 0, 0, 0)
        var c = Vec3(0, 0, 0, 0)
        for col in jac:
            a = a + col * col[0]
            b = b + col * col[1]
            c = c + col * col[2]
        var size = a[0] + b[1] + c[2]
        var pull = Real(0)
        for col in jac:
            pull += dot(col, err) * dot(col, err)
        if sqrt(pull) <= 1e-3 * miss * sqrt(size):
            # No turn brings the end closer to first order: the chain and the target are on one line. Bend it.
            var side = cross(err, Vec3(1, 0, 0, 0))
            if length(side) < 0.5 * miss:
                side = cross(err, Vec3(0, 0, 1, 0))
            side = side * (0.2 / length(side))
            for i in range(n - 1):
                turns[i] = side
            joints = _apply(joints, lens, turns)
            err = target - joints[n - 1]
            miss = length(err)
            it += 1
            continue
        while it < iters:
            it += 1
            var k = damping * size
            var x = _solve3(a + Vec3(k, 0, 0, 0), b + Vec3(0, k, 0, 0), c + Vec3(0, 0, k, 0), err)
            for i in range(n - 1):
                var t = Vec3(dot(jac[3 * i], x), dot(jac[3 * i + 1], x), dot(jac[3 * i + 2], x), 0)
                var l = length(t)
                turns[i] = t if l < 1 else t / l
            var next = _apply(joints, lens, turns)
            var e = target - next[n - 1]
            if length(e) < miss:
                joints = next^
                err = e
                miss = length(e)
                damping = max(damping * 0.2, Real(1e-7))
                break
            damping *= 5
            if damping > 1e6:  # as close as it gets
                return iters
    return it if miss <= tol else iters


# ---------------------------------------------------------------- the closed form


def two_bone_field[F: SolverField](l1: F, l2: F, root: V3[F], target: V3[F], pole: V3[F]) -> Tuple[V3[F], V3[F]]:
    """(knee, ankle) of `procedural.ik.two_bone` for bones `l1`, `l2` > 0, over any field."""
    var to = target - root
    var d2 = to.dot(to)
    var up = V3[F].const(Vec3(0, 1, 0, 0))
    var on_root = d2.value() < 1e-18
    var d = F.zero() if on_root else d2.root()
    var dir = up if on_root else to * d.recip()
    var pv = pole - root
    var bend = pv - dir * pv.dot(dir)
    if bend.dot(bend).value() < 1e-12:
        # the pole is on the line: any fixed side
        bend = dir.cross(V3[F].const(Vec3(0, 0, 1, 0)))
        if bend.dot(bend).value() < 1e-12:
            bend = dir.cross(V3[F].const(Vec3(1, 0, 0, 0)))
    bend = bend.unit()
    var reach = l1 + l2
    var fold = l1 - l2 if l1.value() >= l2.value() else l2 - l1
    if d.value() >= reach.value():
        return (root + dir * l1, root + dir * reach)
    if d.value() <= fold.value():
        var side = F.const(1) if l1.value() >= l2.value() else F.const(-1)
        return (root + dir * (l1 * side), root + dir * fold)
    var along = (l1 * l1 + d * d - l2 * l2) * (F.const(2) * d).recip()
    var h2 = l1 * l1 - along * along
    var height = h2.root() if h2.value() > 0 else F.zero()
    return (root + dir * along + bend * height, root + dir * d)


struct TwoBoneGrad(Copyable, Movable):
    """The closed form and how it moves: entry k of `mid` and `end` is the velocity of the knee and the ankle per unit
    of parameter k = 0, 1: the lengths; 2, 3, 4: the target; 5, 6, 7: the pole."""

    var knee: Vec3
    var ankle: Vec3
    var mid: List[Vec3]
    var end: List[Vec3]

    def __init__(out self):
        self.knee = Vec3(0, 0, 0, 0)
        self.ankle = Vec3(0, 0, 0, 0)
        self.mid = List[Vec3](capacity=8)
        self.end = List[Vec3](capacity=8)


def two_bone_grad(l1: Real, l2: Real, root: Vec3, target: Vec3, pole: Vec3) -> TwoBoneGrad:
    var out = TwoBoneGrad()
    var x: List[Real] = [l1, l2, target[0], target[1], target[2], pole[0], pole[1], pole[2]]
    for first in range(0, 8, 4):
        var p = List[DualBatch](capacity=8)
        for k in range(8):
            p.append(DualBatch.seed(x[k], k - first) if k >= first and k < first + 4 else DualBatch.const(x[k]))
        var r = two_bone_field[DualBatch](
            p[0], p[1], V3[DualBatch].const(root), V3[DualBatch](p[2], p[3], p[4]), V3[DualBatch](p[5], p[6], p[7])
        )
        out.knee = r[0].value()
        out.ankle = r[1].value()
        for l in range(4):
            out.mid.append(Vec3(r[0].x.b[l], r[0].y.b[l], r[0].z.b[l], 0))
            out.end.append(Vec3(r[1].x.b[l], r[1].y.b[l], r[1].z.b[l], 0))
    return out^
