# tier: component
"""The differentiable contact manifolds against the production ones (ROADMAP 17.84).

For random poses of boxes, spheres and capsules -- faces, edges, corners, one shape inside another, apart by less than
the margin -- `collision.manifold_field` must give the production numbers, lane by lane also when each world of a batch
touches with other features, and its derivatives must be those of the production numbers."""

from harness.runner import Suite
from harness.target import FUSED_PRODUCTS
from geometry.vec import Real, Vec3, WorldType, cross, dot, length, normalize
from geometry.quat import Quat
from geometry.field import (
    BatchReal, BatchTape, DualReal, RealF, RevBatch, RevReal, SolverField, Tape, rev_batch_seed, rev_seed,
)
from geometry.field3 import QF, V3
from collision.manifold import (
    Approach, Axes3, ContactManifold, StepMotion, box_box_axis, box_box_manifold, capsule_box_manifold, capsule_capsule_manifold,
    capsule_sphere_manifold, sphere_box_manifold, sphere_sphere_manifold,
)
from collision.manifold_field import (
    ApproachF, FieldManifold, StepMotionF, box_box_field, capsule_box_field, capsule_capsule_field, capsule_sphere_field, sphere_box_field,
    sphere_sphere_field,
)
from scheduler.rng import SplitMix64


comptime BOX_BOX = 0
comptime SPHERE_BOX = 1
comptime CAPSULE_BOX = 2
comptime SPHERE_SPHERE = 3
comptime CAPSULE_SPHERE = 4
comptime CAPSULE_CAPSULE = 5
comptime MOVING_BOXES = 6
"""Boxes a little apart that move in the step: the sides of the reference face go out by what comes in over them."""
comptime KINDS = 7


def _name(kind: Int) -> String:
    var names: List[String] = [
        "box, box", "sphere, box", "capsule, box", "sphere, sphere", "capsule, sphere", "capsule, capsule",
        "moving boxes",
    ]
    return names[kind]


@fieldwise_init
struct Case(Copyable, ImplicitlyCopyable, Movable):
    """Two posed shapes and the margin. Half extents; a sphere has its radius in x, a capsule radius and half length."""

    var ca: Vec3
    var qa: Quat
    var ha: Vec3
    var cb: Vec3
    var qb: Quat
    var hb: Vec3
    var reach: Real
    var da: Vec3
    """What `a` moves in the step, and `ta` the rotation vector it turns by."""
    var ta: Vec3
    var db: Vec3
    var tb: Vec3

    def approach(self) -> Approach:
        return Approach(StepMotion(self.ca, self.da, self.ta), StepMotion(self.cb, self.db, self.tb))

    def moved(self, v: Vec3, w: Vec3, h: Real) -> Self:
        """`a` shifted by v h and turned by w h."""
        var out = self
        out.ca = self.ca + v * h
        var a = length(w) * h
        if a != 0:
            out.qa = Quat.from_axis_angle(normalize(w), a) * self.qa
        return out


def _axes(q: Quat) -> Axes3:
    var out = Axes3(fill=q.rotate(Vec3(1, 0, 0, 0)))
    out[1] = q.rotate(Vec3(0, 1, 0, 0))
    out[2] = q.rotate(Vec3(0, 0, 1, 0))
    return out^


def _plain(kind: Int, c: Case) -> ContactManifold[3]:
    var xa = _axes(c.qa)
    var xb = _axes(c.qb)
    if kind == BOX_BOX:
        return box_box_manifold(c.ca, xa, c.ha, c.cb, xb, c.hb, c.reach * 0.5)
    if kind == MOVING_BOXES:
        return box_box_manifold(c.ca, xa, c.ha, c.cb, xb, c.hb, c.reach * 0.5, c.approach())
    if kind == SPHERE_BOX:
        return sphere_box_manifold(c.ca, c.ha[0] + c.reach, c.cb, xb, c.hb)
    if kind == CAPSULE_BOX:
        return capsule_box_manifold(c.ca, xa[1], c.ha[1], c.ha[0] + c.reach, c.cb, xb, c.hb)
    var half = c.reach * 0.5
    if kind == SPHERE_SPHERE:
        return sphere_sphere_manifold(c.ca, c.ha[0] + half, c.cb, c.hb[0] + half)
    if kind == CAPSULE_SPHERE:
        return capsule_sphere_manifold(c.ca, xa[1], c.ha[1], c.ha[0] + half, c.cb, c.hb[0] + half)
    return capsule_capsule_manifold(c.ca, xa[1], c.ha[1], c.ha[0] + half, c.cb, xb[1], c.hb[1], c.hb[0] + half)


def _field[F: SolverField](
    kind: Int, ca: V3[F], qa: QF[F], ha: V3[F], cb: V3[F], qb: QF[F], hb: V3[F], reach: F,
    move: ApproachF[F],
) -> FieldManifold[F]:
    var xa = qa.axes()
    var xb = qb.axes()
    var half = reach * F.const(0.5)
    if kind == BOX_BOX:
        return box_box_field(ca, xa, ha, cb, xb, hb, half)
    if kind == MOVING_BOXES:
        return box_box_field(ca, xa, ha, cb, xb, hb, half, move.copy())
    if kind == SPHERE_BOX:
        return sphere_box_field(ca, ha.x + reach, cb, xb, hb)
    if kind == CAPSULE_BOX:
        return capsule_box_field(ca, xa[1], ha.y, ha.x + reach, cb, xb, hb)
    if kind == SPHERE_SPHERE:
        return sphere_sphere_field(ca, ha.x + half, cb, hb.x + half)
    if kind == CAPSULE_SPHERE:
        return capsule_sphere_field(ca, xa[1], ha.y, ha.x + half, cb, hb.x + half)
    return capsule_capsule_field(ca, xa[1], ha.y, ha.x + half, cb, xb[1], hb.y, hb.x + half)


def _quat[F: SolverField](q: List[Quat]) -> QF[F]:
    return QF[F](
        F.lanes([v.x for v in q]), F.lanes([v.y for v in q]), F.lanes([v.z for v in q]), F.lanes([v.w for v in q])
    )


def _of[F: SolverField](kind: Int, cs: List[Case]) -> FieldManifold[F]:
    """One world per lane."""
    return _field[F](
        kind, V3[F].lanes([c.ca for c in cs]), _quat[F]([c.qa for c in cs]), V3[F].lanes([c.ha for c in cs]),
        V3[F].lanes([c.cb for c in cs]), _quat[F]([c.qb for c in cs]), V3[F].lanes([c.hb for c in cs]),
        F.lanes([c.reach for c in cs]),
        ApproachF(
            StepMotionF(V3[F].lanes([c.ca for c in cs]), V3[F].lanes([c.da for c in cs]), V3[F].lanes([c.ta for c in cs])),
            StepMotionF(V3[F].lanes([c.cb for c in cs]), V3[F].lanes([c.db for c in cs]), V3[F].lanes([c.tb for c in cs])),
        ),
    )


def _in(mut rng: SplitMix64, lo: Real, hi: Real) -> Real:
    return lo + (hi - lo) * Real(rng.next_f32())


def _level(kind: Int, c: Case) -> Bool:
    """A capsule within 0.02 rad of the other capsule or of an edge of the box: which point of its axis is the nearest is
    then settled by rounding, in production too."""
    var a = c.qa.rotate(Vec3(0, 1, 0, 0))
    if kind == CAPSULE_CAPSULE:
        return length(cross(a, c.qb.rotate(Vec3(0, 1, 0, 0)))) < 0.02
    if kind == CAPSULE_BOX:
        var xb = _axes(c.qb)
        for i in range(3):
            if length(cross(a, xb[i])) < 0.02:
                return True
    return False


def _numbers(f: FieldManifold[RealF]) -> ContactManifold[3]:
    var m = ContactManifold[3].hit_along(f.normal.value())
    for k in range(f.count[0]):
        m.add(f.points[k].value(), f.depths[k].v)
    return m


def _unit(mut rng: SplitMix64) -> Vec3:
    while True:
        var v = Vec3(_in(rng, -1, 1), _in(rng, -1, 1), _in(rng, -1, 1), 0)
        var l = length(v)
        if l > 0.1 and l < 1:
            return v / l


def _turn(mut rng: SplitMix64, how: Int) -> Quat:
    """Level, a little off level, or any."""
    if how == 0:
        return Quat.identity()
    if how == 1:
        return Quat.from_axis_angle(_unit(rng), _in(rng, -0.05, 0.05))
    return Quat.from_axis_angle(_unit(rng), _in(rng, -3.1, 3.1))


def _case(mut rng: SplitMix64, i: Int) -> Case:
    """Moved together until they touch about as deep as the case says."""
    var ha = Vec3(_in(rng, 0.1, 0.6), _in(rng, 0.1, 0.6), _in(rng, 0.1, 0.6), 0)
    var hb = Vec3(_in(rng, 0.1, 0.6), _in(rng, 0.1, 0.6), _in(rng, 0.1, 0.6), 0)
    if i % 7 == 3:
        hb = Vec3(50, 0.5, 50, 0)  # a floor
    var c = Case(
        Vec3(0, 0, 0, 0), _turn(rng, i % 3), ha, Vec3(0, 0, 0, 0), _turn(rng, (i // 3) % 3), hb,
        Real(0) if i % 5 == 0 else _in(rng, 0.02, 0.1), Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0),
    )
    var dir = _unit(rng)
    if i % 7 == 3:
        dir = normalize(Vec3(0.3 * dir[0], 1, 0.3 * dir[2], 0))
    c.ca = dir * _in(rng, 0.02, 1.1)
    return c


def _settle(kind: Int, start: Case, mut rng: SplitMix64) -> Case:
    """Slides `a` out along its line until the shapes overlap by a few centimetres at most, or are just apart."""
    var c = start
    var dir = normalize(c.ca)
    var deep = Real(0.03)
    if kind == MOVING_BOXES:
        # apart by up to half the margin, and closing at some angle
        deep = -c.reach * _in(rng, 0, 0.5)
        c.da = _unit(rng) * 0.1 - dir * 0.1
        c.db = _unit(rng) * 0.05
        c.ta = _unit(rng) * 0.3
        c.tb = _unit(rng) * 0.2
    for _ in range(200):
        var m = _plain(kind, c)
        if not m.hit or m.max_depth() < c.reach + deep:
            return c
        c.ca = c.ca + dir * 0.01
    return c


def _same_features(kind: Int, a: Case, b: Case) -> Bool:
    """The production result has the same shape, and no point jumped."""
    var ma = _plain(kind, a)
    var mb = _plain(kind, b)
    if ma.hit != mb.hit or ma.count != mb.count or length(ma.normal - mb.normal) > 0.02:
        return False
    if kind == BOX_BOX or kind == MOVING_BOXES:
        var fa = box_box_axis(a.ca, _axes(a.qa), a.ha, a.cb, _axes(a.qb), a.hb, a.reach * 0.5).value()
        var fb = box_box_axis(b.ca, _axes(b.qa), b.ha, b.cb, _axes(b.qb), b.hb, b.reach * 0.5).value()
        if fa.edge != fb.edge or fa.on_a != fb.on_a or fa.ja != fb.ja or fa.jb != fb.jb:
            return False
    for k in range(ma.count):
        if length(ma.points[k] - mb.points[k]) > 0.02:
            return False
    return True


def main() raises:
    var s = Suite("manifold_field")
    var rng = SplitMix64.seeded(1784)

    for kind in range(KINDS):
        var cases = List[Case]()
        for i in range(400):
            cases.append(_settle(kind, _case(rng, i), rng))

        # 1. the production numbers
        var hits = 0
        var edges = 0
        var many = 0
        var wrong = 0
        var worst = Real(0)
        var worst_depth = Real(0)
        var level = 0
        for i in range(len(cases)):
            var m = _plain(kind, cases[i])
            var f = _of[RealF](kind, [cases[i]])
            if f.count[0] != (m.count if m.hit else 0):
                wrong += 1
                continue
            if not m.hit:
                continue
            hits += 1
            if m.count > 1:
                many += 1
            if kind == BOX_BOX:
                var c = cases[i]
                if box_box_axis(c.ca, _axes(c.qa), c.ha, c.cb, _axes(c.qb), c.hb, c.reach * 0.5).value().edge:
                    edges += 1
            worst = max(worst, length(f.normal.value() - m.normal))
            var beside = _level(kind, cases[i])
            if beside:
                level += 1
            for k in range(m.count):
                var apart = f.points[k].value() - m.points[k]
                if beside:
                    # anywhere along the axis is right, across it is not
                    var axis = cases[i].qa.rotate(Vec3(0, 1, 0, 0))
                    apart = (apart - axis * dot(apart, axis)) * 0.02
                worst = max(worst, length(apart))
                worst_depth = max(worst_depth, abs(f.depths[k].v - m.depths[k]))
        var tag = _name(kind) + ": "
        print("  ", tag, hits, "touch,", many, "with several points,", edges, "edge to edge,", level, "side by side; largest difference", worst, "depth", worst_depth)
        s.eqi(wrong, 0, tag + "the same number of points")
        s.check(hits > 200, tag + "most cases touch")
        # production searches for the nearest point of a capsule's axis to a box to about 1e-3 of its length
        s.check(worst < (Real(1e-3) if kind == CAPSULE_BOX else Real(2e-5)), tag + "normal and points")
        s.check(worst_depth < Real(2e-5), tag + "depths")
        if kind == MOVING_BOXES:
            var wider = 0
            for c in cases:
                var m = _plain(kind, c)
                var still = c
                still.da = Vec3(0, 0, 0, 0)
                still.db = Vec3(0, 0, 0, 0)
                still.ta = Vec3(0, 0, 0, 0)
                still.tb = Vec3(0, 0, 0, 0)
                var q = _plain(kind, still)
                var same = m.count == q.count
                for k in range(min(m.count, q.count)):
                    same = same and length(m.points[k] - q.points[k]) < 1e-5
                if not same:
                    wider += 1
            print("   moving boxes: the motion moves a side in", wider, "cases")
            s.check(wider > 50, tag + "the motion matters")
        if kind == BOX_BOX:
            s.check(edges > 20 and many > 100, "box, box: faces and edges both occur")

        # 2. eight worlds at once, each with its own features. Where products are fused, a * b - c * d may round the one
        # product in a lane and the other in a scalar (arm does): there the two are only close.
        comptime CLOSE = Real(1e-5) if FUSED_PRODUCTS else Real(0)
        var differ = 0
        var i = 0
        while i + 8 <= len(cases):
            var eight = [cases[i + k] for k in range(8)]
            var b = _of[BatchReal[8]](kind, eight)
            for k in range(8):
                var one = _of[RealF](kind, [eight[k]])
                if one.count[0] != b.count[k]:
                    differ += 1
                    continue
                if one.count[0] == 0:
                    continue
                if not length(one.normal.value() - b.normal.lane(k)) <= CLOSE:
                    differ += 1
                for p in range(one.count[0]):
                    if not length(one.points[p].value() - b.points[p].lane(k)) <= CLOSE or not abs(one.depths[p].v - b.depths[p].lane(k)) <= CLOSE:
                        differ += 1
            i += 8
        s.eqi(differ, 0, tag + "each lane of a batch is its world, bit for bit without fused products")

        # 3. derivatives against central differences of the production function
        var compared = 0
        var off = 0
        var worst_d = Real(0)
        for i in range(len(cases)):
            var c = cases[i]
            var v = _unit(rng)
            var w = _unit(rng) if i % 2 == 0 else Vec3(0, 0, 0, 0)
            var h = Real(2e-3)
            var lo = c.moved(v, w, -h)
            var hi = c.moved(v, w, h)
            var m = _plain(kind, c)
            if _level(kind, c):
                continue
            if kind == CAPSULE_BOX and m.hit and m.max_depth() > (c.ha[0] + c.reach) * Real(0.999):
                continue  # its axis enters the box: no point of that part is nearer than the next
            if not m.hit or not _same_features(kind, lo, c) or not _same_features(kind, hi, c):
                continue
            var ml = _plain(kind, lo)
            var mh = _plain(kind, hi)
            if kind == CAPSULE_BOX:
                # production searches for the nearest point to about 1e-4 of the length, more than a difference over
                # 4 mm can bear; the exact place, which part 1 found within that of it, gives the reference here
                ml = _numbers(_of[RealF](kind, [lo]))
                m = _numbers(_of[RealF](kind, [c]))
                mh = _numbers(_of[RealF](kind, [hi]))
            var turn = Quat(w[0], w[1], w[2], 0) * c.qa
            var d = _field[DualReal](
                kind,
                V3[DualReal](DualReal(c.ca[0], v[0]), DualReal(c.ca[1], v[1]), DualReal(c.ca[2], v[2])),
                QF[DualReal](
                    DualReal(c.qa.x, turn.x * 0.5), DualReal(c.qa.y, turn.y * 0.5), DualReal(c.qa.z, turn.z * 0.5),
                    DualReal(c.qa.w, turn.w * 0.5),
                ),
                V3[DualReal].const(c.ha), V3[DualReal].const(c.cb), _quat[DualReal]([c.qb]), V3[DualReal].const(c.hb),
                DualReal.const(c.reach),
                ApproachF(
                    StepMotionF(
                        V3[DualReal](DualReal(c.ca[0], v[0]), DualReal(c.ca[1], v[1]), DualReal(c.ca[2], v[2])),
                        V3[DualReal].const(c.da), V3[DualReal].const(c.ta),
                    ),
                    StepMotionF(V3[DualReal].const(c.cb), V3[DualReal].const(c.db), V3[DualReal].const(c.tb)),
                ),
            )
            # A point that switches sides within the step has no derivative there: its two one-sided slopes differ.
            var smooth = True
            for k in range(m.count):
                var bend = (mh.points[k] - m.points[k]) - (m.points[k] - ml.points[k])
                if length(bend) > 0.02 * h:
                    smooth = False
            if not smooth:
                continue
            compared += 1
            var e = length((mh.normal - ml.normal) / (2 * h) - Vec3(d.normal.x.b, d.normal.y.b, d.normal.z.b, 0))
            for k in range(m.count):
                e = max(e, abs((mh.depths[k] - ml.depths[k]) / (2 * h) - d.depths[k].b))
                e = max(e, length(
                    (mh.points[k] - ml.points[k]) / (2 * h) - Vec3(d.points[k].x.b, d.points[k].y.b, d.points[k].z.b, 0)
                ))
            if e > 0.03:
                off += 1
                if off <= 3:
                    print("    case", i, "count", m.count, "is off by", e)
            else:
                worst_d = max(worst_d, e)
        print("  ", tag, compared, "derivatives compared; largest difference of the good ones", worst_d)
        s.check(compared > 100, tag + "enough cases keep their features")
        s.eqi(off, 0, tag + "the derivative is that of the production numbers")

        # 4. a reverse batch: no lane may spoil another, nor a missing point the gradient
        var bad = 0
        i = 0
        while i + 8 <= 160:
            comptime R = RevBatch[8]
            var eight = [cases[i + k] for k in range(8)]
            eight[3].ca = Vec3(500, 0, 0, 0)  # apart
            var t = BatchTape[8]()
            var x = SIMD[WorldType, 8](0)
            var y = SIMD[WorldType, 8](0)
            var z = SIMD[WorldType, 8](0)
            for k in range(8):
                x[k] = eight[k].ca[0]
                y[k] = eight[k].ca[1]
                z[k] = eight[k].ca[2]
            var ca = V3[R](rev_batch_seed(t, x), rev_batch_seed(t, y), rev_batch_seed(t, z))
            var f = _field[R](
                kind, ca, _quat[R]([c.qa for c in eight]), V3[R].lanes([c.ha for c in eight]),
                V3[R].lanes([c.cb for c in eight]), _quat[R]([c.qb for c in eight]), V3[R].lanes([c.hb for c in eight]),
                R.lanes([c.reach for c in eight]),
                ApproachF(
                    StepMotionF(ca, V3[R].lanes([c.da for c in eight]), V3[R].lanes([c.ta for c in eight])),
                    StepMotionF(V3[R].lanes([c.cb for c in eight]), V3[R].lanes([c.db for c in eight]), V3[R].lanes([c.tb for c in eight])),
                ),
            )
            var sum = R.zero()
            for p in range(f.slots()):
                var on = R.lanes([Real(1) if p < n else Real(0) for n in f.count])
                sum = sum + f.depths[p] * on
            var g = t.grad(sum.idx)
            for k in range(8):
                # the same world alone
                var tape = Tape()
                comptime O = RevReal
                var c = eight[k]
                var own = V3[O](rev_seed(tape, c.ca[0]), rev_seed(tape, c.ca[1]), rev_seed(tape, c.ca[2]))
                var one = _field[O](
                    kind, own, _quat[O]([c.qa]), V3[O].const(c.ha), V3[O].const(c.cb), _quat[O]([c.qb]),
                    V3[O].const(c.hb), O.const(c.reach),
                    ApproachF(
                        StepMotionF(own, V3[O].const(c.da), V3[O].const(c.ta)),
                        StepMotionF(V3[O].const(c.cb), V3[O].const(c.db), V3[O].const(c.tb)),
                    ),
                )
                var depth = O.zero()
                for p in range(one.count[0]):
                    depth = depth + one.depths[p]
                var want = Vec3(0, 0, 0, 0)
                if depth.idx >= 0:
                    var w = tape.grad(depth.idx)
                    want = Vec3(w[own.x.idx], w[own.y.idx], w[own.z.idx], 0)
                var got = Vec3(g[ca.x.idx][k], g[ca.y.idx][k], g[ca.z.idx][k], 0)
                if not length(got - want) <= Real(1e-5) * Real(max(f.count[k], 1)):
                    bad += 1
                    if bad <= 3:
                        print("    lane", k, "count", f.count[k], "gradient", got, "alone", want)
            i += 8
        s.eqi(bad, 0, tag + "the gradient of the depths in a reverse batch")
    s.finish()
