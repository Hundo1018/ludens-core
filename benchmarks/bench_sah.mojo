"""BVH build heuristic: median-split vs binned SAH.

`test_sah` proves the two builds answer every query identically; this table
shows what the heuristic buys: SAH cuts a TIGHTER tree (lower Σ node area),
which is repaid in cheaper queries — most on a clustered scene with empty
space to exploit, least on a uniform one where the two trees end up nearly
identical (honesty rows).

NOTE the textbook trade ("SAH costs more to build") does NOT hold here: SAH
also builds faster, because the median path sorts centroids with an insertion
sort (O(n²)) while binned SAH histograms into 12 bins per axis (O(n)). That is
a property of this median baseline, not of the heuristic — see the report
section for the full reading.
"""

from std.math import sqrt
from std.time import perf_counter_ns
from harness.bench import BenchTable
from geometry.vec import WorldType, Real, Vec3
from geometry.aabb import AABB
from spatial.bvh import BVH, _Leaf
from geometry.ray import Ray, ray_aabb
from scheduler.rng import XorShift64, range_f

comptime N = 2000
comptime M = 4000


def _scene(mut rng: XorShift64, clustered: Bool) -> List[_Leaf[3]]:
    var leaves = List[_Leaf[3]]()
    for i in range(N):
        var cx: Real
        var cy: Real
        var cz: Real
        if clustered and i % 5 != 0:
            var c = i % 3
            var bx = Real(c) * 20 - 20
            cx = bx + range_f(rng, -1.5, 1.5)
            cy = range_f(rng, -1.5, 1.5)
            cz = bx + range_f(rng, -1.5, 1.5)
        else:
            cx = range_f(rng, -40, 40)
            cy = range_f(rng, -40, 40)
            cz = range_f(rng, -40, 40)
        var _h = range_f(rng, 0.2, 0.8)
        var half = Vec3(_h, _h, _h, 0)  # explicit: a splat would put _h in the pad lane
        leaves.append(_Leaf[3](AABB[3].from_center(Vec3(cx, cy, cz, 0), half), i))
    return leaves^


def _rays(mut rng: XorShift64) -> List[Ray[3]]:
    var rays = List[Ray[3]]()
    for _ in range(M):
        var o = Vec3(
            range_f(rng, -50, 50), range_f(rng, -50, 50), range_f(rng, -50, 50)
        , 0)
        var d = Vec3(
            range_f(rng, -1, 1), range_f(rng, -1, 1), range_f(rng, -1, 1)
        , 0)
        var dl = sqrt(
            Float64(d[0]) ** 2 + Float64(d[1]) ** 2 + Float64(d[2]) ** 2
        )
        if dl < 1e-6:
            dl = 1
        rays.append(Ray[3](o, d / Real(dl), 300))
    return rays^


def _build_ns(leaves: List[_Leaf[3]], sah: Bool, lbvh: Bool = False) raises -> Int:
    # rebuild several times so the timing is above the clock's noise floor
    var t0 = Int(perf_counter_ns())
    for _ in range(20):
        var b = BVH[3]()
        var copy = List[_Leaf[3]]()
        for i in range(len(leaves)):
            copy.append(leaves[i])
        b.build(copy^, sah, lbvh)
    return (Int(perf_counter_ns()) - t0) // 20


def _query_ns(bvh: BVH[3], rays: List[Ray[3]]) raises -> Int:
    """Min-of-reps: the three builds' query costs sit within ~15% of each
    other, so a single timed pass lets scheduler noise decide which one 'wins'
    and flips the amortisation verdict between runs."""
    var best = Int.MAX
    for _ in range(5):
        var t0 = Int(perf_counter_ns())
        var acc = 0
        for i in range(len(rays)):
            acc += bvh.raycast(rays[i]).proxy
        var dt = Int(perf_counter_ns()) - t0
        _ = acc
        if dt < best:
            best = dt
    return best


def _ray_visits(t: BVH[3], node: Int, ray: Ray[3], mut best_t: Real) -> Int:
    """Nodes `BVH.raycast` enters for this ray (the same descent: skip a node the ray misses or meets beyond the best
    hit so far)."""
    var n = t.nodes[node]
    var bh = ray_aabb(ray, n.box)
    if not bh.hit or bh.t > best_t:
        return 1
    if n.is_leaf():
        best_t = min(best_t, bh.t)
        return 1
    var a = _ray_visits(t, n.left, ray, best_t)
    return 1 + a + _ray_visits(t, n.right, ray, best_t)


def _box_visits(t: BVH[3], node: Int, box: AABB[3]) -> Int:
    """Nodes `BVH.query_region` tests for this box."""
    var n = t.nodes[node]
    if not n.box.overlaps(box) or n.is_leaf():
        return 1
    return 1 + _box_visits(t, n.left, box) + _box_visits(t, n.right, box)


def _overlap_ns(t: BVH[3], leaves: List[_Leaf[3]]) raises -> Int:
    """Self-overlap: one region query per proxy box (what a broadphase built on this tree does), min of 5."""
    var best = Int.MAX
    for _ in range(5):
        var t0 = Int(perf_counter_ns())
        var acc = 0
        for i in range(len(leaves)):
            var hits = List[Int]()
            t.query_region(leaves[i].box, hits)
            acc += len(hits)
        var dt = Int(perf_counter_ns()) - t0
        _ = acc
        if dt < best:
            best = dt
    return best


def _visits(t: BVH[3], rays: List[Ray[3]], leaves: List[_Leaf[3]]) -> Tuple[Float64, Float64]:
    var vr = 0
    for r in rays:
        var bt = r.max_t
        vr += _ray_visits(t, t.root, r, bt)
    var vb = 0
    for lf in leaves:
        vb += _box_visits(t, t.root, lf.box)
    return (Float64(vr) / Float64(len(rays)), Float64(vb) / Float64(len(leaves)))


def _amortise(
    label: String, cheap: String, rich: String,
    b_cheap: Int, q_cheap: Int, b_rich: Int, q_rich: Int,
):
    """Where does the pricier build repay itself? Solving
    b_rich + k*q_rich = b_cheap + k*q_cheap for k gives the queries-per-build
    ratio above which `rich` wins. A crossover only exists when `rich` really
    is pricier to build and really is faster to query — otherwise one side
    dominates outright and reporting a number would be misleading."""
    var db = Float64(b_rich - b_cheap)
    var dq = Float64(q_cheap - q_rich) / Float64(M)
    if db <= 0 and dq >= 0:
        print("  [" + label + "] " + rich + " DOMINATES " + cheap
              + " (cheaper build and faster queries)")
    elif db > 0 and dq > 0:
        print("  [" + label + "] " + rich + " repays its build vs " + cheap
              + " after ~", Int(db / dq), "rays")
    elif db > 0 and dq <= 0:
        print("  [" + label + "] " + cheap + " DOMINATES " + rich
              + " (cheaper build and no slower)")
    else:
        print("  [" + label + "] " + cheap + " trades cheaper queries for a"
              + " pricier build vs " + rich)


def _row(mut t: BenchTable, label: String, clustered: Bool, mixed: Bool = False) raises:
    var sr = XorShift64(0xC0FFEE)
    var leaves = _scene(sr, clustered)
    if mixed:  # one box in ten 8-20x wider than the rest (ROADMAP 7.1: the size-mixed scene)
        for i in range(0, len(leaves), 10):
            var c = leaves[i].box.center()
            var h = range_f(sr, 4.0, 8.0)
            leaves[i] = _Leaf[3](AABB[3].from_center(c, Vec3(h, h, h, 0)), leaves[i].proxy)
    var med = BVH[3]()
    var sah = BVH[3]()
    var lin = BVH[3]()
    var lm = List[_Leaf[3]]()
    var ls = List[_Leaf[3]]()
    var ll = List[_Leaf[3]]()
    for i in range(len(leaves)):
        lm.append(leaves[i])
        ls.append(leaves[i])
        ll.append(leaves[i])
    med.build(lm^, sah=False)
    sah.build(ls^, sah=True)
    lin.build(ll^, sah=False, lbvh=True)
    var qr = XorShift64(0xBEEF)
    var rays = _rays(qr)
    print(
        "  [" + label + "] Σarea median", Float64(med.cost()),
        " SAH", Float64(sah.cost()),
        " LBVH", Float64(lin.cost()),
        " (SAH/median", Float64(sah.cost()) / Float64(med.cost()),
        ", LBVH/median", Float64(lin.cost()) / Float64(med.cost()), ")",
    )
    var bm = _build_ns(leaves, False)
    var bs = _build_ns(leaves, True)
    var bl = _build_ns(leaves, False, True)
    var qm = _query_ns(med, rays)
    var qs = _query_ns(sah, rays)
    var ql = _query_ns(lin, rays)
    t.add(label + " build median", N, "build", bm, 1)
    t.add(label + " build SAH", N, "build", bs, 1)
    t.add(label + " build LBVH (morton+radix)", N, "build", bl, 1)
    t.add(label + " raycast median", M, "ray", qm, M)
    t.add(label + " raycast SAH", M, "ray", qs, M)
    t.add(label + " raycast LBVH", M, "ray", ql, M)
    # Amortisation: the ray count at which a pricier build repays itself.
    # build_x + k*query_x = build_y + k*query_y  ->  k = (bx-by)/(qy-qx)
    # Amortisation only has a crossover when one build is pricier AND its
    # queries are faster; otherwise one option simply dominates.
    var om = _overlap_ns(med, leaves)
    var os = _overlap_ns(sah, leaves)
    var ol = _overlap_ns(lin, leaves)
    t.add(label + " self-overlap median", N, "box query", om, N)
    t.add(label + " self-overlap SAH", N, "box query", os, N)
    t.add(label + " self-overlap LBVH", N, "box query", ol, N)
    var vm = _visits(med, rays, leaves)
    var vs = _visits(sah, rays, leaves)
    var vl = _visits(lin, rays, leaves)
    print("  [" + label + "] nodes visited per ray  median", vm[0], " SAH", vs[0], " LBVH", vl[0],
          "| per box query  median", vm[1], " SAH", vs[1], " LBVH", vl[1])
    print("  [" + label + "] avg leaf depth  median", Float64(med.avg_leaf_depth()), " SAH", Float64(sah.avg_leaf_depth()),
          " LBVH", Float64(lin.avg_leaf_depth()))
    _amortise(label, "median", "SAH", bm, qm, bs, qs)
    _amortise(label, "LBVH", "SAH", bl, ql, bs, qs)
    _amortise(label, "LBVH", "median", bl, ql, bm, qm)


def main() raises:
    var t = BenchTable("BVH build heuristic: median vs binned SAH vs LBVH")
    _row(t, "clustered", True)
    _row(t, "uniform", False)
    _row(t, "mixed sizes", False, True)
    t.print_report()
