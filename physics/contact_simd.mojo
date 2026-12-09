"""SIMD contact sweep over graph colors (ROADMAP 17.100 item 3).

`sweep_colored` solves the pairs of one color one after another; they share
no dynamic body, so their order inside the color does not matter. This module
solves `LANES` of them at once: lane j of every `SIMD[WorldType, LANES]` is
one pair, and each Vec3 is held transposed (x, y, z, w as four lane vectors).
A lane does exactly the arithmetic `contact6.solve_contact` does for its pair,
in the same order -- `dot` is `(x x' + z z') + (y y' + w w')`, the order of
`SIMD.reduce_add` -- and a step that the scalar code skips with a branch is a
lane that keeps its old value through `select`. So the result is
bit-identical to `sweep_colored` (`test_contact_simd` compares serialized
scenes), on native x86-64 and on wasm64 (simd128).

Covered: `contact_features(bset) == 0` (no contact model, pyramid cone, no
block solve) and a body type whose velocity is plain state
(`Body6.velocity_is_state`). Anything else falls back to `sweep_colored`.
"""

from std.math import sqrt
from geometry.vec import Real, Vec3, dot, WorldType
from .rigid6 import Body6
from .body_set import BodySet
from .material import combine
from .contact6 import ContactConstraint, SweepCache, prepare_sweep, sweep_colored, contact_features
from scheduler.dispatch import Dispatch

comptime LANES = 4
comptime FV = SIMD[WorldType, LANES]
comptime MV = SIMD[DType.bool, LANES]


@fieldwise_init
struct _V3(Copyable, ImplicitlyCopyable, Movable):
    """A Vec3 per lane, transposed."""

    var x: FV
    var y: FV
    var z: FV
    var w: FV

    @staticmethod
    @always_inline
    def zero() -> Self:
        return Self(FV(0), FV(0), FV(0), FV(0))

    @always_inline
    def set(mut self, j: Int, v: Vec3):
        self.x[j] = v[0]
        self.y[j] = v[1]
        self.z[j] = v[2]
        self.w[j] = v[3]

    @always_inline
    def get(self, j: Int) -> Vec3:
        return Vec3(self.x[j], self.y[j], self.z[j], self.w[j])


@always_inline
def _dot(a: _V3, b: _V3) -> FV:
    """`geometry.vec.dot` per lane: lane-wise product, then `reduce_add`'s
    order (x + z) + (y + w)."""
    return (a.x * b.x + a.z * b.z) + (a.y * b.y + a.w * b.w)


@always_inline
def _scaled(a: _V3, s: FV) -> _V3:
    return _V3(a.x * s, a.y * s, a.z * s, a.w * s)


@always_inline
def _add_where(m: MV, a: _V3, d: _V3) -> _V3:
    return _V3(
        m.select(a.x + d.x, a.x), m.select(a.y + d.y, a.y),
        m.select(a.z + d.z, a.z), m.select(a.w + d.w, a.w),
    )


struct _Group(Copyable, Movable):
    """Per-sweep constants of up to `LANES` pairs of one color."""

    var pair: Array[Int, LANES]  # -1 = empty lane
    var on: MV  # lane holds a pair that is solved (not both sides inert)
    var moves_a: MV
    var moves_b: MV
    var dyn_a: MV
    var dyn_b: MV
    var conveyor: MV
    var n: _V3
    var t1: _V3
    var t2: _V3
    var la: FV
    var lb: FV
    var mu: FV
    var p_bias: FV
    var p_ms: FV
    var p_isc: FV
    var cv1: FV  # dot(vsurf, t1)
    var cv2: FV
    var npts: Int  # largest point count among the lanes

    def __init__(out self):
        self.pair = Array[Int, LANES](fill=-1)
        self.on = MV(fill=False)
        self.moves_a = MV(fill=False)
        self.moves_b = MV(fill=False)
        self.dyn_a = MV(fill=False)
        self.dyn_b = MV(fill=False)
        self.conveyor = MV(fill=False)
        self.n = _V3.zero()
        self.t1 = _V3.zero()
        self.t2 = _V3.zero()
        self.la = FV(0)
        self.lb = FV(0)
        self.mu = FV(0)
        self.p_bias = FV(0)
        self.p_ms = FV(0)
        self.p_isc = FV(0)
        self.cv1 = FV(0)
        self.cv2 = FV(0)
        self.npts = 0


struct _Point(Copyable, Movable):
    """Per-sweep constants of point k of every lane of a group."""

    var valid: MV  # lane has this point and its normal denominator is > 0
    var d: FV  # depth less the anchors' drift since prep
    var dn: FV
    var dt1: FV
    var dt2: FV
    var xan: _V3
    var xbn: _V3
    var xat1: _V3
    var xbt1: _V3
    var xat2: _V3
    var xbt2: _V3
    var wan: _V3
    var wbn: _V3
    var wat1: _V3
    var wbt1: _V3
    var wat2: _V3
    var wbt2: _V3

    def __init__(out self):
        self.valid = MV(fill=False)
        self.d = FV(0)
        self.dn = FV(1)
        self.dt1 = FV(1)
        self.dt2 = FV(1)
        self.xan = _V3.zero()
        self.xbn = _V3.zero()
        self.xat1 = _V3.zero()
        self.xbt1 = _V3.zero()
        self.xat2 = _V3.zero()
        self.xbt2 = _V3.zero()
        self.wan = _V3.zero()
        self.wbn = _V3.zero()
        self.wat1 = _V3.zero()
        self.wbt1 = _V3.zero()
        self.wat2 = _V3.zero()
        self.wbt2 = _V3.zero()


def simd_sweep_supported[B: Body6](bset: BodySet[B]) -> Bool:
    """Whether `sweep_colored_simd` takes the SIMD path for `bset`."""
    return contact_features(bset) == 0 and B.velocity_is_state()


def _build[B: Body6](
    bset: BodySet[B], pairs: List[ContactConstraint], cache: SweepCache,
    clo: List[Int], chi: List[Int], h: Real, bias_rate: Real, mass_scale: Real,
    impulse_scale: Real, mu: Real,
    mut groups: List[_Group], mut points: List[_Point], mut gcol: List[Int],
):
    """Lane groups of every color, with the per-pair values `solve_contact`
    computes before its point loop (F = 0 branch)."""
    for col in range(len(clo)):
        var c = clo[col]
        while c < chi[col]:
            var g = _Group()
            var pts = List[_Point]()
            for _ in range(4):
                pts.append(_Point())
            for j in range(LANES):
                if c + j >= chi[col]:
                    break
                var pi = c + j
                g.pair[j] = pi
                ref pr = pairs[pi]
                if bset.impulse_inert(pr.a) and bset.impulse_inert(pr.b):
                    continue
                g.on[j] = True
                g.moves_a[j] = bset.moves(pr.a)
                g.moves_b[j] = bset.moves(pr.b)
                g.dyn_a[j] = bset.is_dynamic(pr.a)
                g.dyn_b[j] = bset.is_dynamic(pr.b)
                var n = pr.m.normal
                g.n.set(j, n)
                var pair_mu = combine(
                    bset.eff_friction(pr.a, mu), bset.eff_friction(pr.b, mu),
                    bset.friction_combine[pr.a], bset.friction_combine[pr.b],
                )
                if pr.mu_override >= 0:
                    pair_mu = pr.mu_override
                g.mu[j] = pair_mu
                var p_bias = bias_rate
                var p_ms = mass_scale
                var p_isc = impulse_scale
                if pr.soft_hz > 0:
                    var om = Real(6.283185307179586) * pr.soft_hz
                    var cc = h * om * (2 * pr.soft_zeta + h * om)
                    p_bias = om / (2 * pr.soft_zeta + h * om)
                    p_ms = cc / (1 + cc)
                    p_isc = 1 / (1 + cc)
                g.p_bias[j] = p_bias
                g.p_ms[j] = p_ms
                g.p_isc[j] = p_isc
                var co = pi - cache.base
                var tb0 = cache.t1[co]
                var tb1 = cache.t2[co]
                g.t1.set(j, tb0)
                g.t2.set(j, tb1)
                g.la[j] = cache.la[co]
                g.lb[j] = cache.lb[co]
                g.conveyor[j] = pr.vsurf[0] != 0 or pr.vsurf[1] != 0 or pr.vsurf[2] != 0
                g.cv1[j] = dot(pr.vsurf, tb0)
                g.cv2[j] = dot(pr.vsurf, tb1)
                g.npts = max(g.npts, pr.m.count)
                for k in range(pr.m.count):
                    var ci = 4 * co + k
                    ref p = pts[k]
                    var dn = cache.dn[ci]
                    p.valid[j] = dn > 0
                    p.d[j] = pr.m.depths[k] - dot(cache.pwb[ci] - cache.pwa[ci], n)
                    p.dn[j] = dn
                    p.dt1[j] = cache.dt1[ci]
                    p.dt2[j] = cache.dt2[ci]
                    p.xan.set(j, cache.xan[ci])
                    p.xbn.set(j, cache.xbn[ci])
                    p.xat1.set(j, cache.xat1[ci])
                    p.xbt1.set(j, cache.xbt1[ci])
                    p.xat2.set(j, cache.xat2[ci])
                    p.xbt2.set(j, cache.xbt2[ci])
                    p.wan.set(j, cache.wan[ci])
                    p.wbn.set(j, cache.wbn[ci])
                    p.wat1.set(j, cache.wat1[ci])
                    p.wbt1.set(j, cache.wbt1[ci])
                    p.wat2.set(j, cache.wat2[ci])
                    p.wbt2.set(j, cache.wbt2[ci])
            groups.append(g^)
            for k in range(4):
                points.append(pts[k].copy())
            gcol.append(col)
            c += LANES


@always_inline
def _vrel(g: _Group, va: _V3, wa: _V3, vb: _V3, wb: _V3, ax: _V3, xa: _V3, xb: _V3) -> FV:
    """`contact6._vrel` per lane: 0, plus b's part when b moves, minus a's
    when a moves."""
    var v = g.moves_b.select(FV(0) + (_dot(vb, ax) + _dot(wb, xb)), FV(0))
    return g.moves_a.select(v - (_dot(va, ax) + _dot(wa, xa)), v)


@always_inline
def _push(
    g: _Group, m: MV, mut va: _V3, mut wa: _V3, mut vb: _V3, mut wb: _V3,
    ax: _V3, lam: FV, ra: _V3, rb: _V3,
):
    """`contact6._push` per lane, in lanes `m`."""
    var ma = m & g.dyn_a
    var mb = m & g.dyn_b
    va = _add_where(ma, va, _scaled(ax, -lam * g.la))
    wa = _add_where(ma, wa, _scaled(ra, -lam))
    vb = _add_where(mb, vb, _scaled(ax, lam * g.lb))
    wb = _add_where(mb, wb, _scaled(rb, lam))


def sweep_colored_simd[B: Body6](
    mut bset: BodySet[B],
    mut pairs: List[ContactConstraint],
    clo: List[Int],
    chi: List[Int],
    h: Real,
    bias_rate: Real,
    mass_scale: Real,
    impulse_scale: Real,
    use_bias: Bool,
    iters: Int,
    mu: Real,
    max_push: Real = 4,
):
    """`sweep_colored` (serial) with `LANES` pairs of a color per step;
    bit-identical to it. Falls back to it when `simd_sweep_supported` is
    false."""
    if not simd_sweep_supported(bset):
        sweep_colored(
            bset, pairs, clo, chi, h, bias_rate, mass_scale, impulse_scale,
            use_bias, iters, mu, False, 0, Dispatch.parallel(), max_push,
        )
        return
    var cache = prepare_sweep(bset, pairs, 0, len(pairs))
    var groups = List[_Group]()
    var points = List[_Point]()
    var gcol = List[Int]()
    _build(bset, pairs, cache, clo, chi, h, bias_rate, mass_scale, impulse_scale, mu, groups, points, gcol)
    var hv = FV(h)
    var mpush = FV(-max_push)
    for _ in range(iters):
        for gi in range(len(groups)):
            ref g = groups[gi]
            # gather velocities and accumulators
            var va = _V3.zero()
            var wa = _V3.zero()
            var vb = _V3.zero()
            var wb = _V3.zero()
            var acc = Array[FV, 4](fill=FV(0))
            var at1 = Array[FV, 4](fill=FV(0))
            var at2 = Array[FV, 4](fill=FV(0))
            for j in range(LANES):
                if not g.on[j]:
                    continue
                ref pr = pairs[g.pair[j]]
                if g.moves_a[j]:
                    va.set(j, bset.bodies[pr.a].linear_velocity())
                    wa.set(j, bset.bodies[pr.a].omega_world())
                if g.moves_b[j]:
                    vb.set(j, bset.bodies[pr.b].linear_velocity())
                    wb.set(j, bset.bodies[pr.b].omega_world())
                for k in range(pr.m.count):
                    acc[k][j] = pr.acc[k]
                    at1[k][j] = pr.acc_t1[k]
                    at2[k][j] = pr.acc_t2[k]
            for k in range(g.npts):
                ref p = points[4 * gi + k]
                var pm = g.on & p.valid
                if not pm.reduce_or():
                    continue
                # normal
                var vn = _vrel(g, va, wa, vb, wb, g.n, p.xan, p.xbn)
                var neg = p.d.lt(0)
                var biased = (~neg) & MV(fill=use_bias)
                var bias = neg.select(-p.d / hv, biased.select(max(-g.p_bias * p.d, mpush), FV(0)))
                var ms = biased.select(g.p_ms, FV(1))
                var isc = biased.select(g.p_isc, FV(0))
                var raw = -ms * (vn + bias) / p.dn - isc * acc[k]
                var new_acc = max(acc[k] + raw, FV(0))
                var dl = new_acc - acc[k]
                acc[k] = pm.select(new_acc, acc[k])
                _push(g, pm & dl.ne(0), va, wa, vb, wb, g.n, dl, p.wan, p.wbn)
                # friction
                var lam = acc[k].gt(0).select(acc[k], FV(0))
                var cap = g.mu * lam
                # t1
                var m1 = pm & p.dt1.gt(0)
                var vt = _vrel(g, va, wa, vb, wb, g.t1, p.xat1, p.xbt1)
                vt = g.conveyor.select(vt + g.cv1, vt)
                var nt = at1[k] - vt / p.dt1
                nt = nt.gt(cap).select(cap, nt.lt(-cap).select(-cap, nt))
                var dtl = nt - at1[k]
                at1[k] = m1.select(nt, at1[k])
                _push(g, m1 & dtl.ne(0), va, wa, vb, wb, g.t1, dtl, p.wat1, p.wbt1)
                # t2
                var m2 = pm & p.dt2.gt(0)
                vt = _vrel(g, va, wa, vb, wb, g.t2, p.xat2, p.xbt2)
                vt = g.conveyor.select(vt + g.cv2, vt)
                nt = at2[k] - vt / p.dt2
                nt = nt.gt(cap).select(cap, nt.lt(-cap).select(-cap, nt))
                dtl = nt - at2[k]
                at2[k] = m2.select(nt, at2[k])
                _push(g, m2 & dtl.ne(0), va, wa, vb, wb, g.t2, dtl, p.wat2, p.wbt2)
            # scatter
            for j in range(LANES):
                if not g.on[j]:
                    continue
                ref pr = pairs[g.pair[j]]
                if g.dyn_a[j]:
                    bset.bodies[pr.a].set_velocity(va.get(j), wa.get(j))
                if g.dyn_b[j]:
                    bset.bodies[pr.b].set_velocity(vb.get(j), wb.get(j))
                for k in range(pr.m.count):
                    pr.acc[k] = acc[k][j]
                    pr.acc_t1[k] = at1[k][j]
                    pr.acc_t2[k] = at2[k][j]
