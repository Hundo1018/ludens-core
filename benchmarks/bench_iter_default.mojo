"""ROADMAP 17.100 item 4: the solver's iteration default, 4 substeps x 4
iterations against 4 x 1 (Box2D v3's default; the relax pass after each
substep is unchanged, 2 velocity-only iterations), on the stability scenes the
item names. Every scene uses `SolverConfig()` with only `iters` changed and
sleeping turned off, so the solve runs every tick.

  stack    10 boxes (0.5 m) on the floor for 10 s: top box sideways drift and
           height lost from its resting height after 1 s.
  pyramid  20 rows (210 boxes, 0.5 m, 2 cm gaps) for 10 s: worst sideways
           drift of any box, and worst height lost after 1 s.
  chain    20 ball-jointed 1 kg links holding 100 kg for 5 s: change of the
           anchor-to-weight drop over its nominal 10.65 m, percent (the
           absolute value depends on that estimate; compare the columns).
  heavy    100 kg on 1 kg on the floor for 5 s: worst box overlap.
  cost     the pyramid's mean ms per tick, and a falling, toppling pile of
           200 / 1000 awake boxes (120 ticks, best of 3; the scene of
           `bench_bp_incremental`).
"""

from std.time import perf_counter_ns
from geometry.vec import Real, Vec3
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6
from physics.joints6 import Joint6
from physics.solver_config import SolverConfig
from physics.body_set import BodyId

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)


def _cfg(iters: Int) -> SolverConfig:
    var c = SolverConfig()
    c.iters = iters
    c.broadphase = True
    c.lin_sleep_tol = 0
    c.ang_sleep_tol = 0
    return c^


def _floor(mut sc: ContactScene6[QuatBody6]):
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 50, 0.5, 50)), Vec3(50, 0.5, 50, 0), True)


def _box(mut sc: ContactScene6[QuatBody6], p: Vec3, m: Real = 1) -> BodyId:
    return sc.add(QuatBody6.at_rest(p, Inertia3.box(m, 0.25, 0.25, 0.25)), Vec3(0.25, 0.25, 0.25, 0), False)


def _stack(iters: Int) raises -> Tuple[Real, Real]:
    var cfg = _cfg(iters)
    var sc = ContactScene6[QuatBody6]()
    _floor(sc)
    var top = BodyId(0, 0)
    for k in range(10):
        top = _box(sc, Vec3(0, 0.25 + 0.5 * Real(k), 0, 0))
    var y1 = Real(0)
    var drift = Real(0)
    var drop = Real(0)
    for t in range(600):
        sc.step(DT, G, cfg)
        var p = sc.pose(top).pos
        drift = max(drift, max(abs(p[0]), abs(p[2])))
        if t == 59:
            y1 = p[1]
        if t >= 60:
            drop = max(drop, y1 - p[1])
    return (drift, drop)


def _pyramid(iters: Int) raises -> Tuple[Real, Real, Real]:
    var cfg = _cfg(iters)
    var sc = ContactScene6[QuatBody6]()
    _floor(sc)
    var ids = List[BodyId]()
    var x0 = List[Real]()
    for row in range(20):
        var n = 20 - row
        for k in range(n):
            var x = (Real(k) - Real(n - 1) * 0.5) * 0.52
            ids.append(_box(sc, Vec3(x, 0.25 + 0.5 * Real(row), 0, 0)))
            x0.append(x)
    var y1 = List[Real]()
    var drift = Real(0)
    var drop = Real(0)
    var t0 = Int(perf_counter_ns())
    for t in range(600):
        sc.step(DT, G, cfg)
        if t == 59:
            for i in range(len(ids)):
                y1.append(sc.pose(ids[i]).pos[1])
        if t >= 60:
            for i in range(len(ids)):
                var p = sc.pose(ids[i]).pos
                drift = max(drift, max(abs(p[0] - x0[i]), abs(p[2])))
                drop = max(drop, y1[i] - p[1])
    var ms = Real(Int(perf_counter_ns()) - t0) / 600.0 / 1e6
    return (drift, drop, ms)


def _chain(iters: Int) raises -> Real:
    var cfg = _cfg(iters)
    var ch = ContactScene6[QuatBody6]()
    var anchor = ch.add(QuatBody6.at_rest(Vec3(0, 20, 0, 0), Inertia3.box(1, 0.1, 0.1, 0.1)), Vec3(0.1, 0.1, 0.1, 0), True)
    var prev = anchor.index()
    for k in range(20):
        var b = ch.add(QuatBody6.at_rest(Vec3(0, 20 - 0.5 * Real(k + 1), 0, 0), Inertia3.box(1, 0.05, 0.25, 0.05)), Vec3(0.05, 0.2, 0.05, 0), False)
        _ = ch.add_joint(Joint6.ball(prev, b.index(), Vec3(0, Real(-0.25) if k > 0 else Real(-0.1), 0, 0), Vec3(0, 0.25, 0, 0)))
        prev = b.index()
    var w = ch.add(QuatBody6.at_rest(Vec3(0, 20 - 0.5 * 21, 0, 0), Inertia3.box(100, 0.2, 0.2, 0.2)), Vec3(0.2, 0.2, 0.2, 0), False)
    _ = ch.add_joint(Joint6.ball(prev, w.index(), Vec3(0, -0.25, 0, 0), Vec3(0, 0.2, 0, 0)))
    for _ in range(300):
        ch.step(DT, G, cfg)
    # rest length: 0.1 + 20 * 0.5 + 0.25 + 0.2 + 0.1 (anchor to weight centre)
    var rest = Real(10.65)
    return ((20 - ch.pose(w).pos[1]) - rest) / rest * 100


def _heavy(iters: Int) raises -> Real:
    var cfg = _cfg(iters)
    var sc = ContactScene6[QuatBody6]()
    _floor(sc)
    var l = _box(sc, Vec3(0, 0.25, 0, 0))
    var h = _box(sc, Vec3(0, 0.75, 0, 0), 100)
    var ov = Real(0)
    for _ in range(300):
        sc.step(DT, G, cfg)
        var yl = sc.pose(l).pos[1]
        var yh = sc.pose(h).pos[1]
        ov = max(ov, max(0.25 - yl, 0.5 - (yh - yl)))
    return ov


def _pile_ms(n: Int, iters: Int) raises -> Real:
    var best = Int.MAX
    for _ in range(3):
        var cfg = SolverConfig()
        cfg.iters = iters
        cfg.broadphase = True
        var sc = ContactScene6[QuatBody6]()
        var side = 1
        while side * side * side < n:
            side += 1
        var g = Real(side) * 1.2 + 4
        _ = sc.add(QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, g, 1, g)), Vec3(g, 1, g, 0), True)
        var k = 0
        for y in range(side):
            for a in range(side):
                for b in range(side):
                    if k == n:
                        break
                    var off = Real(0.12) if y % 2 == 1 else Real(0)
                    _ = _box(sc, Vec3(Real(a) * 1.2 - Real(side) * 0.6 + off, 0.5 + Real(y) * 1.1, Real(b) * 1.2 - Real(side) * 0.6 + off, 0))
                    k += 1
        var t0 = Int(perf_counter_ns())
        for _ in range(120):
            sc.step(DT, G, cfg)
        best = min(best, Int(perf_counter_ns()) - t0)
    return Real(best) / 120.0 / 1e6


def main() raises:
    print("### 17.100 item 4: 4 x 4, 4 x 2 and 4 x 1 on the stability scenes")
    print("")
    print("| scene | metric | 4 x 4 | 4 x 2 | 4 x 1 |")
    print("|---|---|---:|---:|---:|")
    var st = List[Tuple[Real, Real]]()
    var py = List[Tuple[Real, Real, Real]]()
    var chn = List[Real]()
    var hv = List[Real]()
    for it in [4, 2, 1]:
        st.append(_stack(it))
        py.append(_pyramid(it))
        chn.append(_chain(it))
        hv.append(_heavy(it))
    print("| stack 10 | top drift m |", st[0][0], "|", st[1][0], "|", st[2][0], "|")
    print("| stack 10 | top height lost m |", st[0][1], "|", st[1][1], "|", st[2][1], "|")
    print("| pyramid 20 rows | worst drift m |", py[0][0], "|", py[1][0], "|", py[2][0], "|")
    print("| pyramid 20 rows | worst height lost m |", py[0][1], "|", py[1][1], "|", py[2][1], "|")
    print("| pyramid 20 rows | ms / tick |", py[0][2], "|", py[1][2], "|", py[2][2], "|")
    print("| chain 20 + 100 kg | length change % |", chn[0], "|", chn[1], "|", chn[2], "|")
    print("| 100 kg on 1 kg | worst overlap m |", hv[0], "|", hv[1], "|", hv[2], "|")
    for n in [200, 1000]:
        print("| pile", n, "| ms / tick |", _pile_ms(n, 4), "|", _pile_ms(n, 2), "|", _pile_ms(n, 1), "|")
