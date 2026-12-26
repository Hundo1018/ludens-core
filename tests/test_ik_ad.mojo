# tier: component
"""Differentiable IK (ROADMAP 17.3): the solver that takes its Jacobian from automatic differentiation against the
closed form and FABRIK, the closed form's gradients against finite differences and against that solver, and a gradient
used for what it is for (bone lengths fitted to observed knees)."""

from std.math import isfinite
from harness.runner import Suite
from scheduler.rng import SplitMix64, range_f
from geometry.vec import Real, Vec3, dot, length
from geometry.field import RealF, RevReal, Tape, rev_seed
from procedural.ik import two_bone, fabrik, chain_lengths
from geometry.field3 import V3
from procedural.ik_ad import chain_jacobian, jacobian_ik, two_bone_field, two_bone_grad

comptime O = Vec3(0, 0, 0, 0)


def _rand(mut r: SplitMix64, s: Real) -> Vec3:
    return Vec3(Real(range_f(r, -1, 1)) * s, Real(range_f(r, -1, 1)) * s, Real(range_f(r, -1, 1)) * s, 0)


def _chain(n: Int) -> List[Vec3]:
    """Joints one after the other with a slight curve, 1 m long in all."""
    var out = List[Vec3]()
    for i in range(n):
        var t = Real(i) / Real(n - 1)
        out.append(Vec3(0.1 * t * (1 - t), t, 0.05 * t, 0))
    return out^


def _lengths_kept(a: List[Vec3], lens: List[Real]) -> Bool:
    var now = chain_lengths(a)
    for i in range(len(lens)):
        if not (abs(now[i] - lens[i]) < 2e-5):
            return False
    return True


def main() raises:
    var s = Suite("ik_ad")
    var rng = SplitMix64.seeded(173)
    var hip = Vec3(0, 1, 0, 0)
    var knee = Vec3(0, 0.55, 0.05, 0)
    var ankle = Vec3(0, 0.1, 0, 0)
    var l1 = length(knee - hip)
    var l2 = length(ankle - knee)

    # 1. The Jacobian of the chain's end: turning joint i about axis k moves the end by k x (end - joint i).
    var ch = _chain(7)
    var jac = chain_jacobian(ch)
    var worst = Real(0)
    for i in range(6):
        var r = ch[6] - ch[i]
        var want = [Vec3(0, -r[2], r[1], 0), Vec3(r[2], 0, -r[0], 0), Vec3(-r[1], r[0], 0, 0)]
        for k in range(3):
            worst = max(worst, length(jac[3 * i + k] - want[k]))
    s.check(len(jac) == 18 and worst < 1e-6, "Jacobian by automatic differentiation == axis x arm")

    # 2. Seam parity: three solvers, one leg, 200 random reachable targets.
    var end_ad = Real(0)
    var end_fab = Real(0)
    var knee_ad = Real(0)
    var kept = True
    for _ in range(200):
        var dir = _rand(rng, 1)
        while length(dir) < 0.1:
            dir = _rand(rng, 1)
        var target = hip + dir * ((l1 + l2) * Real(range_f(rng, 0.2, 0.98)) / length(dir))
        var pole = hip + _rand(rng, 1)
        var a = two_bone(hip, knee, ankle, target, pole)
        var leg: List[Vec3] = [hip, knee, ankle]
        _ = fabrik(leg, target, 400, 1e-5)
        end_fab = max(end_fab, length(leg[2] - a.end))
        # started in the plane of the pole, the least-turn steps stay in it: the knee is the closed form's too
        var near = two_bone(hip, knee, ankle, hip + (target - hip) * 0.8 + (pole - hip) * 0.1, pole)
        var bent: List[Vec3] = [hip, near.mid, near.end]
        _ = jacobian_ik(bent, target, 100, 1e-5)
        end_ad = max(end_ad, length(bent[2] - a.end))
        knee_ad = max(knee_ad, length(bent[1] - a.mid))
        kept = kept and _lengths_kept(bent, [l1, l2])
    s.check(end_fab < 1e-3, "FABRIK == closed form: ends within 1 mm on 200 targets")
    s.check(end_ad < 1e-4, "Jacobian solver == closed form: ends within 0.1 mm on 200 targets")
    s.check(knee_ad < 2e-3, "Jacobian solver == closed form: knees within 2 mm when started in the pole's plane")
    s.check(kept, "Jacobian solver keeps the bone lengths")

    # 3. Long chains, against FABRIK.
    for n in [4, 16, 64]:
        var c = _chain(n)
        var f = c.copy()
        var lens = chain_lengths(c)
        var target = Vec3(0.4, 0.5, 0.2, 0)
        var used = jacobian_ik(c, target, 100, 1e-4)
        _ = fabrik(f, target, 200, 1e-4)
        s.check(used < 100 and length(c[n - 1] - target) <= 1e-4, String(n) + " joints: the end is on the target")
        s.check(length(f[n - 1] - target) <= 1e-4, String(n) + " joints: FABRIK's end too")
        s.check(_lengths_kept(c, lens) and c[0] == O, String(n) + " joints: lengths kept, root fixed")

    # 4. The closed form over a field: same leg, and its gradients against central differences.
    var gap = Real(0)
    var off = Real(0)
    var rev = Real(0)
    var counted = 0
    for _ in range(100):
        var dir = _rand(rng, 1)
        var pole = hip + _rand(rng, 1)
        if length(dir) < 0.2:
            continue
        dir = dir * (1 / length(dir))
        var pd = pole - hip
        if length(pd - dir * dot(pd, dir)) < 0.2:  # the bend direction turns fast near the target line
            continue
        var target = hip + dir * ((l1 + l2) * Real(range_f(rng, 0.3, 0.9)))
        var a = two_bone(hip, knee, ankle, target, pole)
        var b = two_bone_field[RealF](RealF(l1), RealF(l2), V3[RealF].const(hip), V3[RealF].const(target), V3[RealF].const(pole))
        gap = max(gap, max(length(b[0].value() - a.mid), length(b[1].value() - a.end)))
        var g = two_bone_grad(l1, l2, hip, target, pole)
        counted += 1
        comptime H: Real = 2e-3
        for k in range(8):
            var hi = _moved(l1, l2, hip, target, pole, k, H)
            var lo = _moved(l1, l2, hip, target, pole, k, -H)
            off = max(off, length(g.mid[k] - (hi[0] - lo[0]) / (2 * H)))
            off = max(off, length(g.end[k] - (hi[1] - lo[1]) / (2 * H)))
        # the same function in reverse: one sweep for all eight
        var tape = Tape()
        var x = List[RevReal]()
        for v in [l1, l2, target[0], target[1], target[2], pole[0], pole[1], pole[2]]:
            x.append(rev_seed(tape, v))
        var r = two_bone_field[RevReal](
            x[0], x[1], V3[RevReal].const(hip), V3[RevReal](x[2], x[3], x[4]), V3[RevReal](x[5], x[6], x[7])
        )
        var back = tape.grad(r[0].y.idx)
        for k in range(8):
            rev = max(rev, abs(back[x[k].idx] - g.mid[k][1]))
    s.check(counted > 50 and gap < 2e-6, "closed form over a field == two_bone")
    s.check(off < 0.02, "gradients by length, target and pole == central differences")
    s.check(rev < 1e-4, "reverse mode == forward mode")

    # 5. The two methods check each other: the closed form's gradient predicts where the Jacobian solver's knee goes.
    var target = Vec3(0.1, 0.35, 0.3, 0)
    var pole = Vec3(0.1, 0.6, 2, 0)
    var at = two_bone(hip, knee, ankle, target, pole)
    var g = two_bone_grad(l1, l2, hip, target, pole)
    var d = (target - hip) * (0.01 / length(target - hip))  # along the line, so the plane stays
    var leg: List[Vec3] = [hip, at.mid, at.end]
    _ = jacobian_ik(leg, target + d, 50, 1e-6)
    var predicted = g.mid[2] * d[0] + g.mid[3] * d[1] + g.mid[4] * d[2]
    s.check(length(leg[1] - at.mid - predicted) < 0.1 * length(predicted), "gradient predicts the solver's knee motion")

    # 6. What the gradient is for: bone lengths from observed knees (Gauss-Newton from a wrong guess).
    var seen = List[Vec3]()
    var goals = List[Vec3]()
    for _ in range(8):
        goals.append(hip + Vec3(Real(range_f(rng, -0.3, 0.3)), Real(range_f(rng, -0.6, -0.4)), Real(range_f(rng, 0, 0.3)), 0))
        seen.append(two_bone_grad(0.42, 0.47, hip, goals[len(goals) - 1], pole).knee)
    var u = Real(0.6)
    var v = Real(0.35)
    for _ in range(12):
        var a11 = Real(0)
        var a12 = Real(0)
        var a22 = Real(0)
        var b1 = Real(0)
        var b2 = Real(0)
        for i in range(8):
            var e = two_bone_grad(u, v, hip, goals[i], pole)
            var res = seen[i] - e.knee
            a11 += dot(e.mid[0], e.mid[0])
            a12 += dot(e.mid[0], e.mid[1])
            a22 += dot(e.mid[1], e.mid[1])
            b1 += dot(e.mid[0], res)
            b2 += dot(e.mid[1], res)
        var det = a11 * a22 - a12 * a12
        u += (a22 * b1 - a12 * b2) / det
        v += (a11 * b2 - a12 * b1) / det
    s.check(abs(u - 0.42) < 1e-4 and abs(v - 0.47) < 1e-4, "bone lengths recovered to 0.1 mm from eight knees")

    # 7. Extremes.
    var far: List[Vec3] = [hip, knee, ankle]
    _ = jacobian_ik(far, Vec3(0, 5, 3, 0))
    var a = two_bone(hip, knee, ankle, Vec3(0, 5, 3, 0), pole)
    s.check(length(far[2] - a.end) < 1e-4, "out of reach: straight toward the target, as the closed form")
    var line: List[Vec3] = [O, Vec3(0, 0.5, 0, 0), Vec3(0, 1, 0, 0)]
    var used = jacobian_ik(line, Vec3(0, 0.6, 0, 0), 100, 1e-4)
    s.check(used < 100 and length(line[2] - Vec3(0, 0.6, 0, 0)) <= 1e-4, "straight chain, target on its line: it bends and reaches")
    var back: List[Vec3] = [O, Vec3(0, 0.5, 0, 0), Vec3(0, 1, 0, 0)]
    used = jacobian_ik(back, Vec3(0, -0.9, 0, 0), 100, 1e-4)
    s.check(used < 100 and length(back[2] - Vec3(0, -0.9, 0, 0)) <= 1e-4, "target straight behind: reached")
    var root: List[Vec3] = [O, Vec3(0, 0.5, 0, 0), Vec3(0, 1, 0, 0)]
    _ = jacobian_ik(root, O, 100, 1e-4)
    s.check(length(root[2]) < 1e-3 and _lengths_kept(root, [0.5, 0.5]), "target on the root: folded onto it")
    var inner: List[Vec3] = [O, Vec3(0, 0.8, 0, 0), Vec3(0.1, 0.65, 0, 0)]
    var li = chain_lengths(inner)
    _ = jacobian_ik(inner, Vec3(0.1, 0, 0, 0), 200, 1e-4)
    s.check(abs(length(inner[2]) - (li[0] - li[1])) < 5e-3, "target too close for the chain: as near as it folds")
    var on: List[Vec3] = [hip, knee, ankle]
    _ = jacobian_ik(on, knee)
    s.check(_lengths_kept(on, [l1, l2]) and length(on[2] - knee) < 1e-3, "target on a joint: reached")
    var bad: List[Vec3] = [hip, knee, ankle]
    s.check(jacobian_ik(bad, Vec3(Real(0) / Real(0), 0, 0, 0)) == 0 and bad[2] == ankle, "NaN target: chain untouched")
    var stub: List[Vec3] = [hip, hip, ankle]
    _ = jacobian_ik(stub, Vec3(0.3, 0.5, 0, 0))
    s.check(isfinite(stub[2][0]) and stub[1] == hip, "zero-length bone: finite, still zero")
    var flip_a = two_bone_grad(l1, l2, hip, target, hip + (target - hip) + Vec3(0, 0, 1e-3, 0))
    var flip_b = two_bone_grad(l1, l2, hip, target, hip + (target - hip) - Vec3(0, 0, 1e-3, 0))
    s.check(length(flip_a.knee - flip_b.knee) > 0.1, "pole crossing the target line flips the knee")
    var big = Real(0)
    for k in range(5, 8):
        big = max(big, length(flip_a.mid[k]))
    s.check(isfinite(big) and big > 10, "and the gradient by the pole says so: large, finite")
    var on_line = two_bone_grad(l1, l2, hip, target, target)
    s.check(isfinite(length(on_line.knee)) and length(on_line.mid[5]) == 0, "pole on the target line: finite, no pole gradient")
    var too_far = two_bone_grad(l1, l2, hip, Vec3(0, -2, 0, 0), pole)
    s.check(abs(length(too_far.end[0]) - 1) < 1e-4, "out of reach: a longer bone moves the end by as much")
    s.finish()


def _moved(l1: Real, l2: Real, root: Vec3, target: Vec3, pole: Vec3, k: Int, h: Real) -> Tuple[Vec3, Vec3]:
    """The closed form with parameter `k` moved by `h`."""
    var a = l1 + (h if k == 0 else 0)
    var b = l2 + (h if k == 1 else 0)
    var t = target
    var p = pole
    if k >= 2 and k < 5:
        t[k - 2] += h
    if k >= 5:
        p[k - 5] += h
    var r = two_bone_field[RealF](RealF(a), RealF(b), V3[RealF].const(root), V3[RealF].const(t), V3[RealF].const(p))
    return (r[0].value(), r[1].value())
