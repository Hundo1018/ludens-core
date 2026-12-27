"""Contact manifolds over any `SolverField` scalar: the shape pairs of
`collision.manifold`, with derivatives and in batches (ROADMAP 17.84).

What touches what is a choice, not a formula. So each world's choice -- which
face, which two edges, which corner of the clipped face -- is read off the
production function on the plain numbers of that world, and the normal, the
points and the depths are then computed again in `F` from the chosen features.
The numbers are the production ones up to rounding; the derivative is that of
the chosen features, and does not see a change to other ones.

Lane `k` of a batch has its own features and its own number of points
(`FieldManifold.count`). What a lane does not have is a finite number there that
means nothing: a NaN in a partial derivative would reach every gradient."""

from geometry.vec import Real, Vec3, dot, cross
from geometry.field import SolverField
from geometry.field3 import V3, clamp01, clamp_sym
from .manifold import (
    Approach, Axes3, BoxAxis, ContactManifold, box_box_axis, box_box_manifold, AxisPoint, capsule_box_probed, incident_face,
    _seg_seg_closest, SIDE_SLACK, side_room, StepMotion,
)


comptime _PARALLEL: Real = 1e-4
"""Squared sine of the angle below which two lines count as parallel: which of
their points are the nearest is then rounding, not a function of the pose."""

comptime AxesF[F: SolverField] = Array[V3[F], 3]


struct FieldManifold[F: SolverField](Copyable, Movable):
    """`ContactManifold[3]` over `F`."""

    var normal: V3[Self.F]
    var points: Array[V3[Self.F], 4]
    var depths: Array[Self.F, 4]
    var count: List[Int]
    """Points per lane; 0 = apart."""

    def __init__(out self, normal: V3[Self.F]):
        self.normal = normal
        self.points = Array[V3[Self.F], 4](fill=V3[Self.F].zero())
        self.depths = Array[Self.F, 4](fill=Self.F.zero())
        self.count = List[Int](length=Self.F.LANES, fill=0)

    def slots(self) -> Int:
        """The most points any lane has."""
        var n = 0
        for c in self.count:
            n = max(n, c)
        return n

    def flipped(self) -> Self:
        var out = self.copy()
        out.normal = V3[Self.F].zero() - self.normal
        return out^


def axes_lane[F: SolverField](ax: AxesF[F], k: Int) -> Axes3:
    var out = Axes3(fill=ax[0].lane(k))
    out[1] = ax[1].lane(k)
    out[2] = ax[2].lane(k)
    return out^


def _is[F: SolverField](v: List[Bool]) -> F:
    """1 in the lanes where `v` holds, else 0."""
    return F.lanes([Real(1) if b else Real(0) for b in v])


def _any(v: List[Bool]) -> Bool:
    for b in v:
        if b:
            return True
    return False


# ------------------------------------------------------------- box and box


def _choose_sides(
    a1: List[Real], a2: List[Real], b: List[Real], at: Tuple[Real, Real], size: Real
) -> Tuple[Int, Int]:
    """Which two of the eight side lines a1 x + a2 y = b meet at `at`. The four
    lines of the touching face come first and win a tie: a corner that lies on
    a side of the other face is still a corner."""
    var best = (0, 2)
    var bd = Real(1e30)
    for i in range(8):
        for j in range(i + 1, 8):
            var det = a1[i] * a2[j] - a1[j] * a2[i]
            if abs(det) < Real(1e-5):
                continue
            var x = (b[i] * a2[j] - b[j] * a2[i]) / det
            var y = (a1[i] * b[j] - a1[j] * b[i]) / det
            var d = abs(x - at[0]) + abs(y - at[1])
            if d < bd - Real(1e-5) * size:
                bd = d
                best = (i, j)
    return best


struct StepMotionF[F: SolverField](Copyable, Movable):
    """`StepMotion` over `F`."""

    var at: V3[Self.F]
    var disp: V3[Self.F]
    var rot: V3[Self.F]

    def __init__(out self, at: V3[Self.F], disp: V3[Self.F], rot: V3[Self.F]):
        self.at = at
        self.disp = disp
        self.rot = rot

    def goes(self, p: V3[Self.F]) -> V3[Self.F]:
        return self.disp + self.rot.cross(p - self.at)

    def lane(self, k: Int) -> StepMotion:
        return StepMotion(self.at.lane(k), self.disp.lane(k), self.rot.lane(k))


struct ApproachF[F: SolverField](Copyable, Movable):
    """`Approach` over `F`: how a moves relative to b."""

    var own: StepMotionF[Self.F]
    var other: StepMotionF[Self.F]

    def __init__(out self, var own: StepMotionF[Self.F], var other: StepMotionF[Self.F]):
        self.own = own^
        self.other = other^

    def goes(self, p: V3[Self.F]) -> V3[Self.F]:
        return self.own.goes(p) - self.other.goes(p)

    def lane(self, k: Int) -> Approach:
        return Approach(self.own.lane(k), self.other.lane(k))


def _side_rooms[F: SolverField](
    move: ApproachF[F], rc: V3[F], corners: List[V3[F]], nf: V3[F], rn: F, wu: V3[F], wv: V3[F], least: F, incident_b: List[Real],
) -> List[F]:
    """`side_room` of the four sides (+u, -u, +v, -v) over `F`: each lane has
    its own corner that comes in the farthest, or `least`.
    `corners` are from `rc`;
    `incident_b` is -1 in a lane whose touching face is b's."""
    var ways = List[V3[F]]()
    var gaps = List[F]()
    for c in corners:
        ways.append(move.goes(rc + c) * F.lanes(incident_b))
        gaps.append(nf.dot(c) - rn)
    var rooms = List[F]()
    for s in range(4):
        var out = (wu if s < 2 else wv) * F.const(Real(1) if s % 2 == 0 else Real(-1))
        var who = List[Int]()
        var kind = List[Int]()  # 0: none, 1: the whole way, 2: until it arrives
        var some = False
        for k in range(F.LANES):
            var best = least.lane(k)
            var i_best = 0
            var how = 0
            for i in range(4):
                var r = side_room(gaps[i].lane(k), ways[i].lane(k), nf.lane(k), out.lane(k))
                if r[0] > best:
                    best = r[0]
                    i_best = i
                    how = 2 if r[1] else 1
            who.append(i_best)
            kind.append(how)
            some = some or how != 0
        if not some:
            rooms.append(least.copy())
            continue
        var way = V3[F].pick(ways, who)
        var inward = F.zero() - way.dot(out)
        # a lane that does not divide gets 1 to divide by
        var closing = F.pick([F.const(1), F.zero() - way.dot(nf)], [1 if h == 2 else 0 for h in kind])
        var part = inward * F.pick(gaps, who) * closing.recip()
        rooms.append(F.pick([least.copy(), inward, part], kind))
    return rooms^


def box_box_field[F: SolverField](
    ca: V3[F], axa: AxesF[F], ha: V3[F], cb: V3[F], axb: AxesF[F], hb: V3[F], spec: F,
    move: Optional[ApproachF[F]] = None,
) -> FieldManifold[F]:
    """`box_box_manifold` over `F`."""
    comptime L = F.LANES
    var one = F.const(1)
    var two = F.const(2)
    # the choices, lane by lane
    var side = List[Int]()  # the box whose face is the reference
    var j = List[Int]()  # its axis
    var ju = List[Int]()
    var jv = List[Int]()
    var sign = List[Real]()
    var out_sign = List[Real]()  # reference face normal -> manifold normal
    var ik = List[Int]()  # the touching face of the other box
    var iu = List[Int]()
    var iv = List[Int]()
    var isign = List[Real]()
    var edge = List[Bool]()
    var face = List[Bool]()
    var ea = List[Int]()
    var eb = List[Int]()
    var esign = List[Real]()
    var ms = List[ContactManifold[3]]()
    var out = FieldManifold[F](axa[0])
    for k in range(L):
        var pa = ca.lane(k)
        var pb = cb.lane(k)
        var xa = axes_lane(axa, k)
        var xb = axes_lane(axb, k)
        var sp = spec.lane(k)
        var mk: Optional[Approach] = None
        if move:
            mk = move.value().lane(k)
        var m = box_box_manifold(pa, xa, ha.lane(k), pb, xb, hb.lane(k), sp, mk)
        var f = BoxAxis(False, True, 0, 0, xa[0], 0)
        if m.hit:
            f = box_box_axis(pa, xa, ha.lane(k), pb, xb, hb.lane(k), sp).value()
        out.count[k] = m.count if m.hit else 0
        edge.append(m.hit and f.edge)
        face.append(m.hit and not f.edge)
        # an edge lane and a lane without contact get some face, for finite numbers
        var on_a = f.on_a or f.edge
        var jj = 0 if f.edge else f.ja
        var t = pb - pa if on_a else pa - pb
        var ref_ax = xa[jj] if on_a else xb[jj]
        var s = Real(1) if dot(t, ref_ax) >= 0 else Real(-1)
        side.append(0 if on_a else 1)
        j.append(jj + 3 * side[k])
        ju.append((jj + 1) % 3 + 3 * side[k])
        jv.append((jj + 2) % 3 + 3 * side[k])
        sign.append(s)
        out_sign.append(Real(1) if on_a else Real(-1))
        var inc = incident_face(xb if on_a else xa, ref_ax * s)
        var other = 3 - 3 * side[k]
        ik.append(inc[0] + other)
        iu.append((inc[0] + 1) % 3 + other)
        iv.append((inc[0] + 2) % 3 + other)
        isign.append(inc[1])
        ea.append(f.ja if f.edge else 3)
        eb.append(f.jb if f.edge else 3)
        esign.append(Real(-1) if f.edge and dot(pb - pa, f.axis) < 0 else Real(1))
        ms.append(m)
    var any_edge = _any(edge)

    if _any(face) or not any_edge:
        var c2: List[V3[F]] = [ca, cb]
        var ax6: List[V3[F]] = [axa[0], axa[1], axa[2], axb[0], axb[1], axb[2]]
        var h6: List[F] = [ha.x, ha.y, ha.z, hb.x, hb.y, hb.z]
        var rc = V3[F].pick(c2, side)
        var ic = V3[F].pick(c2, [1 - s for s in side])
        var nf = V3[F].pick(ax6, j) * F.lanes(sign)
        var rn = F.pick(h6, j)
        var eu = V3[F].pick(ax6, iu)
        var ev = V3[F].pick(ax6, iv)
        var hu = F.pick(h6, iu)
        var hv = F.pick(h6, iv)
        var fc = ic + V3[F].pick(ax6, ik) * (F.pick(h6, ik) * F.lanes(isign)) - rc
        out.normal = nf * F.lanes(out_sign)
        # The touching face is fc + x eu + y ev (from the reference centre); its
        # own four sides and those of the reference face, moved out by `rooms`,
        # are the lines a1 x + a2 y = b.
        var rooms = List[F](length=4, fill=spec)
        if move:
            var corners: List[V3[F]] = [
                fc + eu * hu + ev * hv, fc + eu * hu - ev * hv, fc - eu * hu + ev * hv, fc - eu * hu - ev * hv,
            ]
            var choices: List[F] = [F.pick(h6, ju) * F.const(SIDE_SLACK), F.pick(h6, jv) * F.const(SIDE_SLACK), spec]
            var smallest = List[Int]()
            for k in range(L):
                var c = 1 if choices[1].lane(k) < choices[0].lane(k) else 0
                smallest.append(2 if spec.lane(k) < choices[c].lane(k) else c)
            var least = F.pick(choices, smallest)
            rooms = _side_rooms(
                move.value(), rc, corners, nf, rn, V3[F].pick(ax6, ju), V3[F].pick(ax6, jv), least,
                [Real(-1) if s == 0 else Real(1) for s in side],
            )
        var zero = F.zero()
        var a1: List[F] = [one, one, zero, zero]
        var a2: List[F] = [zero, zero, one, one]
        var b: List[F] = [hu, zero - hu, hv, zero - hv]
        for r in range(2):
            var w = V3[F].pick(ax6, ju if r == 0 else jv)
            var reach = F.pick(h6, ju if r == 0 else jv)
            var wx = w.dot(eu)
            var wy = w.dot(ev)
            var off = w.dot(fc)
            for s in range(2):
                a1.append(wx)
                a2.append(wy)
                b.append((reach + rooms[2 * r] if s == 0 else zero - reach - rooms[2 * r + 1]) - off)
        var slots = 0
        for k in range(L):
            if face[k]:
                slots = max(slots, ms[k].count)
        for p in range(slots):
            var i0 = List[Int]()
            var i1 = List[Int]()
            for k in range(L):
                var pair = (0, 2)
                if face[k] and p < ms[k].count:
                    var d = ms[k].points[p] - (fc.lane(k) + rc.lane(k))
                    pair = _choose_sides(
                        [v.lane(k) for v in a1], [v.lane(k) for v in a2], [v.lane(k) for v in b],
                        (dot(d, eu.lane(k)), dot(d, ev.lane(k))), hu.lane(k) + hv.lane(k),
                    )
                i0.append(pair[0])
                i1.append(pair[1])
            var p1 = F.pick(a1, i0)
            var p2 = F.pick(a2, i0)
            var pb = F.pick(b, i0)
            var q1 = F.pick(a1, i1)
            var q2 = F.pick(a2, i1)
            var qb = F.pick(b, i1)
            var inv = (p1 * q2 - q1 * p2).recip()
            var at = fc + eu * ((pb * q2 - qb * p2) * inv) + ev * ((p1 * qb - q1 * pb) * inv)
            out.points[p] = rc + at
            out.depths[p] = rn - nf.dot(at) + two * spec

    if any_edge:
        # a lane without an edge contact gets two crossed unit axes
        var ua = V3[F].pick([axa[0], axa[1], axa[2], V3[F].const(Vec3(1, 0, 0, 0))], ea)
        var ub = V3[F].pick([axb[0], axb[1], axb[2], V3[F].const(Vec3(0, 1, 0, 0))], eb)
        var len_a = F.pick([ha.x, ha.y, ha.z, one], ea)
        var len_b = F.pick([hb.x, hb.y, hb.z, one], eb)
        var n = ua.cross(ub).unit() * F.lanes(esign)
        # the middle of each edge
        var pa = ca
        var pb = cb
        for i in range(3):
            var sa = List[Real]()
            var sb = List[Real]()
            for k in range(L):
                var nk = n.lane(k)
                sa.append(Real(0) if ea[k] == i or not edge[k] else (Real(1) if dot(axa[i].lane(k), nk) > 0 else Real(-1)))
                sb.append(Real(0) if eb[k] == i or not edge[k] else (Real(1) if dot(axb[i].lane(k), nk) > 0 else Real(-1)))
            pa = pa + axa[i] * (ha.at(i) * F.lanes(sa))
            pb = pb - axb[i] * (hb.at(i) * F.lanes(sb))
        # `_closest_on_edges`: s is the best for t also where t is not cut off
        var d = pb - pa
        var c = ua.dot(ub)
        var qa = ua.dot(d)
        var qb = ub.dot(d)
        var l = ua.cross(ub)
        var s0 = clamp_sym((qa - c * qb) * l.dot(l).recip(), len_a)
        var t = clamp_sym(c * s0 - qb, len_b)
        var s = clamp_sym(c * t + qa, len_a)
        var point = (pa + ua * s + pb + ub * t) * F.const(0.5)
        var depth = n.dot(pa - pb) + two * spec
        var which = [1 if e else 0 for e in edge]
        out.normal = V3[F].pick([out.normal, n], which)
        out.points[0] = V3[F].pick([out.points[0], point], which)
        out.depths[0] = F.pick([out.depths[0], depth], which)
    return out^


# --------------------------------------------------------------- round shapes


def sphere_sphere_field[F: SolverField](ca: V3[F], ra: F, cb: V3[F], rb: F) -> FieldManifold[F]:
    """`sphere_sphere_manifold` over `F` (normal a -> b)."""
    var d = cb - ca
    var d2 = d.dot(d)
    var rsum = ra + rb
    var same = List[Bool]()
    var hits = List[Int]()
    for k in range(F.LANES):
        var v = d2.lane(k)
        var r = rsum.lane(k)
        same.append(not v > Real(1e-12))
        hits.append(1 if v <= r * r else 0)
    if _any(same):
        # on the same spot: up, as in production
        var fix = _is[F](same)
        d = d * (F.const(1) - fix) + V3[F].const(Vec3(0, 1, 0, 0)) * fix
        d2 = d.dot(d)
        var dist = d2.root()
        var n = d * dist.recip()
        dist = dist * (F.const(1) - fix)
        var out = FieldManifold[F](n)
        out.points[0] = ca + n * (ra - (rsum - dist) * F.const(0.5))
        out.depths[0] = rsum - dist
        out.count = hits^
        return out^
    var dist = d2.root()
    var n = d * dist.recip()
    var out = FieldManifold[F](n)
    out.points[0] = ca + n * (ra - (rsum - dist) * F.const(0.5))
    out.depths[0] = rsum - dist
    out.count = hits^
    return out^


def _to_local[F: SolverField](c: V3[F], ax: AxesF[F], p: V3[F]) -> V3[F]:
    var d = p - c
    return V3[F](d.dot(ax[0]), d.dot(ax[1]), d.dot(ax[2]))


def _region(lp: Vec3, h: Vec3) -> Vec3:
    """Per axis: beyond the upper face 1, beyond the lower one -1, between 0."""
    var out = Vec3(0, 0, 0, 0)
    for i in range(3):
        out[i] = Real(1) if lp[i] > h[i] else (Real(-1) if lp[i] < -h[i] else Real(0))
    return out


def sphere_box_field[F: SolverField](
    cs: V3[F], r: F, cb: V3[F], axb: AxesF[F], hb: V3[F]
) -> FieldManifold[F]:
    """`sphere_box_manifold` over `F`; the normal points SPHERE -> BOX."""
    var lp = _to_local(cb, axb, cs)
    var region = List[Vec3]()
    var free = List[Vec3]()
    var inside = List[Bool]()
    var hits = List[Int]()
    var axis = List[Int]()
    var push = List[Real]()
    for k in range(F.LANES):
        var p = lp.lane(k)
        var h = hb.lane(k)
        var g = _region(p, h)
        region.append(g)
        free.append(Vec3(1, 1, 1, 0) - g * g)
        var dl = (p - g * h) * g
        var d2 = dot(dl, dl)
        var rr = r.lane(k) * r.lane(k)
        var tiny = rr * Real(1e-12)
        inside.append(not d2 > tiny)
        hits.append(1 if d2 <= rr or d2 <= tiny else 0)
        var best = 0
        for i in range(1, 3):
            if h[i] - abs(p[i]) < h[best] - abs(p[best]):
                best = i
        axis.append(best)
        push.append(Real(1) if p[best] >= 0 else Real(-1))
    var g = V3[F].lanes(region)
    var u = V3[F].lanes(free)
    # the nearest point of the box
    var q = V3[F](lp.x * u.x + hb.x * g.x, lp.y * u.y + hb.y * g.y, lp.z * u.z + hb.z * g.z)
    var dl = lp - q
    var d2 = dl.dot(dl)
    var some = _any(inside)
    if some:
        d2 = d2 + _is[F](inside)  # no root of 0: these lanes take the other formula
    var dist = d2.root()
    var nl = dl * (F.zero() - dist.recip())
    var out = FieldManifold[F](axb[0] * nl.x + axb[1] * nl.y + axb[2] * nl.z)
    out.points[0] = cb + axb[0] * q.x + axb[1] * q.y + axb[2] * q.z
    out.depths[0] = r - dist
    if some:
        var s = F.lanes(push)
        var which = [1 if i else 0 for i in inside]
        var n = V3[F].pick([axb[0], axb[1], axb[2]], axis) * (F.zero() - s)
        var pen = F.pick([hb.x, hb.y, hb.z], axis) - F.pick([lp.x, lp.y, lp.z], axis) * s
        out.normal = V3[F].pick([out.normal, n], which)
        out.points[0] = V3[F].pick([out.points[0], cs], which)
        out.depths[0] = F.pick([out.depths[0], pen + r], which)
    out.count = hits^
    return out^


def capsule_box_field[F: SolverField](
    cc: V3[F], cax: V3[F], hl: F, r: F, cb: V3[F], axb: AxesF[F], hb: V3[F]
) -> FieldManifold[F]:
    """`capsule_box_manifold` over `F`; the normal points CAPSULE -> BOX."""
    var p0 = cc - cax * hl
    var d = cax * (hl * F.const(2))
    var l0 = _to_local(cb, axb, p0)
    var ld = V3[F](d.dot(axb[0]), d.dot(axb[1]), d.dot(axb[2]))
    var counts = List[Int]()
    var at = List[Array[AxisPoint, 2]]()
    for k in range(F.LANES):
        var got = capsule_box_probed(
            cc.lane(k), cax.lane(k), hl.lane(k), r.lane(k), cb.lane(k), axes_lane(axb, k), hb.lane(k)
        )
        counts.append(got[0].count if got[0].hit else 0)
        at.append(got[1].copy())
    var slots = 1
    for c in counts:
        slots = max(slots, c)
    var out = FieldManifold[F](cax)
    for p in range(slots):
        # Where along the axis: an end stays that end. Between them the nearest
        # point to an edge or a corner of the box moves along with the pose; one
        # over a face, or beside an edge it is parallel to, is no nearer than its
        # neighbours and stays where production put it.
        var fixed = List[Real]()
        var moving = List[Bool]()
        var region = List[Vec3]()
        var planes = List[Int]()
        var faces = List[Int]()
        for k in range(F.LANES):
            var from_ = at[k][p] if p < counts[k] else AxisPoint(0, 0, 0)
            var t = from_.t
            fixed.append(t)
            planes.append(from_.plane)
            faces.append(from_.face)
            var g = _region(l0.lane(k) + ld.lane(k) * t, hb.lane(k))
            region.append(g)
            var along = ld.lane(k) * g
            var den = dot(along, along)
            moving.append(
                from_.plane == 0 and from_.face == 0
                and t > Real(1e-5) and t < Real(1) - Real(1e-5) and dot(g, g) >= 2
                and den > _PARALLEL * dot(ld.lane(k), ld.lane(k))
                and abs(dot(along, hb.lane(k) - g * l0.lane(k)) / den - t) < Real(1e-2)
            )
        var t = F.lanes(fixed)
        if _any(moving):
            var g = V3[F].lanes(region)
            var use = _is[F](moving)
            var num = F.zero()
            var den = F.const(1) - use
            for i in range(3):
                var gi = g.at(i) * use
                num = num + gi * ld.at(i) * (hb.at(i) - gi * l0.at(i))
                den = den + gi * gi * ld.at(i) * ld.at(i)
            t = F.pick([t, num * den.recip()], [1 if m else 0 for m in moving])
        # An end cut off by a side of the box stays on that side's plane.
        var cut = [1 if i != 0 else 0 for i in planes]
        if 1 in cut:
            var which = [max(abs(i) - 1, 0) for i in planes]
            var side = F.lanes([Real(-1) if i < 0 else Real(1) for i in planes])
            var slope = F.pick([ld.x, ld.y, ld.z], which)
            var start = F.pick([l0.x, l0.y, l0.z], which)
            var h = F.pick([hb.x, hb.y, hb.z], which)
            t = F.pick([t, (side * h - start) * F.pick([F.const(1), slope], cut).recip()], cut)
        var c = p0 + d * t
        var m = sphere_box_field(c, r, cb, axb, hb)
        var normal = m.normal
        var point = m.points[0]
        var depth = m.depths[0]
        var pressed = [1 if i != 0 else 0 for i in faces]
        if 1 in pressed:
            var which = [max(abs(i) - 1, 0) for i in faces]
            var up = F.lanes([Real(-1) if i < 0 else Real(1) for i in faces])
            var axis = V3[F].pick([axb[0], axb[1], axb[2]], which) * up
            var gap = (c - cb).dot(axis) - F.pick([hb.x, hb.y, hb.z], which)
            var outside = gap * gap.positive()
            normal = V3[F].pick([normal, axis * F.const(-1)], pressed)
            point = V3[F].pick([point, c - axis * outside], pressed)
            depth = F.pick([depth, r - gap], pressed)
        if p == 0:
            out.normal = normal
        out.points[p] = point
        out.depths[p] = depth
    out.count = counts^
    return out^


def capsule_sphere_field[F: SolverField](
    cc: V3[F], cax: V3[F], hl: F, r: F, cs: V3[F], rs: F
) -> FieldManifold[F]:
    """`capsule_sphere_manifold` over `F`; the normal points CAPSULE -> SPHERE."""
    var p0 = cc - cax * hl
    var d = cax * (hl * F.const(2))
    var t = clamp01((cs - p0).dot(d) * d.dot(d).recip())
    return sphere_sphere_field(p0 + d * t, r, cs, rs)


def capsule_capsule_field[F: SolverField](
    ca: V3[F], axa: V3[F], ha: F, ra: F, cb: V3[F], axb: V3[F], hb: F, rb: F
) -> FieldManifold[F]:
    """`capsule_capsule_manifold` over `F` (normal a -> b)."""
    var a0 = ca - axa * ha
    var b0 = cb - axb * hb
    var d1 = axa * (ha * F.const(2))
    var d2 = axb * (hb * F.const(2))
    var rr = a0 - b0
    var la = d1.dot(d1)
    var lb = d2.dot(d2)
    var b = d1.dot(d2)
    var c = d1.dot(rr)
    var f = d2.dot(rr)
    var den = la * lb - b * b
    # parallel: every place is as near as the next, so where production put it
    var level = List[Bool]()
    var put = List[Real]()
    for k in range(F.LANES):
        var flat = not den.lane(k) > _PARALLEL * la.lane(k) * lb.lane(k)
        level.append(flat)
        put.append(0)
        if flat:
            var p = a0.lane(k)
            var q = b0.lane(k)
            var near = _seg_seg_closest(p, p + d1.lane(k), q, q + d2.lane(k))
            put[k] = dot(near[0] - p, d1.lane(k)) / la.lane(k)
    var flat = _is[F](level)
    var off = F.const(1) - flat
    var s0 = clamp01((b * f - c * lb) * (den * off + flat).recip()) * off + F.lanes(put)
    var t = clamp01((b * s0 + f) * lb.recip())
    var s = clamp01((b * t - c) * la.recip())
    return sphere_sphere_field(a0 + d1 * s, ra, b0 + d2 * t, rb)
