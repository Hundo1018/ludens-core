# tier: integration
"""A capsule lying on boxes (issue #357).

Every point of a segment parallel to a face is equally close to it, so the
closest one is a matter of rounding. The manifold has to hold the two outermost
points that the box supports, not that one and an end: with both in one half
the capsule tipped 0.25 degrees and sank 0.8 mm.

  1. geometry: level on a box, over its edge, wider than it, along its edge,
     box turned and large offsets, slightly tilted, standing, missing;
  2. rest: dropped level on a box, across two boxes, on four starts, with the
     cylinder (which uses the same manifold) as well;
  3. an overhanging capsule stays while its centre is over the box and falls
     off when it is not.
"""

from std.math import abs, isfinite
from harness.runner import Suite
from geometry.vec import Real, Vec3, length, dot
from geometry.quat import Quat
from geometry.trig import sin, cos
from collision.manifold import Axes3, ContactManifold, capsule_box_manifold
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)
comptime R: Real = 0.1


def _axes(q: Quat) -> Axes3:
    var o = Axes3(fill=Vec3(0, 0, 0, 0))
    o[0] = q.rotate(Vec3(1, 0, 0, 0))
    o[1] = q.rotate(Vec3(0, 1, 0, 0))
    o[2] = q.rotate(Vec3(0, 0, 1, 0))
    return o^


def _span(m: ContactManifold[3], axis: Vec3, c: Vec3) -> Tuple[Real, Real]:
    """Smallest and largest contact position along `axis` from `c`."""
    var lo = Real(1e9)
    var hi = Real(-1e9)
    for k in range(m.count):
        var x = dot(m.points[k] - c, axis)
        lo = min(lo, x)
        hi = max(hi, x)
    return (lo, hi)


def _floor(mut sc: ContactScene6[QuatBody6], x: Real, half: Vec3) raises:
    _ = sc.add(QuatBody6.at_rest(Vec3(x, -half[1], 0, 0), Inertia3.box(1, half[0], half[1], half[2])), half, True)


def _on_x(pos: Vec3, cylinder: Bool) -> QuatBody6:
    """At rest with its long axis (y) along world x."""
    var b = QuatBody6.at_rest(pos, Inertia3.capsule(1, R, 0.2))
    b.q = Quat.from_axis_angle(Vec3(0, 0, 1, 0), -1.5707963)
    return b^


def main() raises:
    var s = Suite("capsule_rest")
    var X = Vec3(1, 0, 0, 0)

    # ---- 1. the manifold --------------------------------------------------------
    var bad = 0
    var total = 0
    var worst = Real(0)
    var worst_depth = Real(0)
    # (capsule centre x, half length, box half x): supported span is the overlap
    for turn in range(12):
        var q = Quat.from_axis_angle(Vec3(0.3, 1, -0.2, 0) * (1 / length(Vec3(0.3, 1, -0.2, 0))), Real(turn) * 0.37)
        for far in [Real(0), 40]:
            var cb = Vec3(far, -far, 0.5 * far, 0)
            var ax = _axes(q)
            for j in range(9):
                var cx = [Real(0), 0.013, 0.3, -0.41, 0, 0.7, 0.05, 0.2, -0.6][j]
                var hl = [Real(0.2), 0.2, 0.4, 0.3, 1.5, 0.5, 0.9, 0.05, 0.25][j]
                for pen in [Real(0.0005), 0.02]:
                    var hb = Vec3(0.5, 0.3, 0.4, 0)
                    var c = cb + ax[0] * cx + ax[1] * (hb[1] + R - pen)
                    var m = capsule_box_manifold(c, ax[0], hl, R, cb, ax, hb)
                    var lo = max(cx - hl, -hb[0])
                    var hi = min(cx + hl, hb[0])
                    total += 1
                    var sp = _span(m, ax[0], cb)
                    var e = max(abs(sp[0] - lo), abs(sp[1] - hi))
                    if not m.hit or m.count < 2 or e > 1e-3:
                        bad += 1
                    worst = max(worst, e)
                    for k in range(m.count):
                        worst_depth = max(worst_depth, abs(m.depths[k] - pen))
    print("  level capsules:", total, " without the two outermost points:", bad)
    s.eqi(bad, 0, "level: the two outermost supported points, worst " + String(worst) + " m")
    s.check(worst_depth < 5e-5, "level: both as deep as the capsule sits, worst " + String(worst_depth) + " m")

    # along the box's edge, just outside it: the closest feature is the edge
    var I = _axes(Quat.identity())
    var hb = Vec3(0.5, 0.3, 0.4, 0)
    bad = 0
    for i in range(40):
        var cx = Real(i) * 0.02 - 0.4
        var c = Vec3(cx, 0.3 + 0.05, 0.4 + 0.05, 0)
        var m = capsule_box_manifold(c, X, 0.2, R, Vec3(0, 0, 0, 0), I, hb)
        var sp = _span(m, X, Vec3(0, 0, 0, 0))
        if m.count < 2 or abs(sp[0] - max(cx - 0.2, -0.5)) > 1e-3 or abs(sp[1] - min(cx + 0.2, 0.5)) > 1e-3:
            bad += 1
    s.eqi(bad, 0, "along the edge: the two outermost points of the edge")

    # tilted by up to 5 degrees, low end inside the face: the low end is the
    # deepest, the other point is there as long as it touches
    var ok = True
    for i in range(1, 51):
        var a = Real(i) * 0.1 * 0.01745329
        var d = Vec3(cos(a), sin(a), 0, 0)
        var low = Vec3(-0.2, 0.3 + R - 0.01, 0, 0)
        var m = capsule_box_manifold(low + d * 0.2, d, 0.2, R, Vec3(0, 0, 0, 0), I, hb)
        var deepest = Real(-1)
        for k in range(m.count):
            deepest = max(deepest, m.depths[k])
        var lift = Real(0.4) * sin(a)
        var want = 2 if lift < 0.0099 else 1
        if abs(deepest - 0.01) > 1e-4 or (abs(lift - 0.01) > 2e-4 and m.count != want):
            ok = False
    s.check(ok, "tilted: the low end is as deep as it sits, the high end counts while it touches")
    var up = capsule_box_manifold(Vec3(0.1, 0.3 + 0.2 + R - 0.01, 0, 0), Vec3(0, 1, 0, 0), 0.2, R, Vec3(0, 0, 0, 0), I, hb)
    s.check(up.hit and up.count == 1 and abs(up.depths[0] - 0.01) < 1e-4, "standing: one point")
    var miss = capsule_box_manifold(Vec3(0, 0.3 + R + 0.001, 0, 0), X, 0.2, R, Vec3(0, 0, 0, 0), I, hb)
    s.check(not miss.hit, "1 mm above: no contact")

    # ---- 2. rest ------------------------------------------------------------------
    for kind in range(2):
        for ground in range(2):
            var tilt = Real(0)
            var low = Real(1)
            var left = Real(0)
            for start in range(4):
                var sc = ContactScene6[QuatBody6]()
                if ground == 0:
                    _floor(sc, 0, Vec3(2, 0.5, 2, 0))
                else:
                    # two boxes with a gap of 10 cm under the middle
                    _floor(sc, -1.05, Vec3(1, 0.5, 1, 0))
                    _floor(sc, 1.05, Vec3(1, 0.5, 1, 0))
                var b = _on_x(Vec3(0.001 * Real(start), 2 * R, 0, 0), kind == 1)
                var id = sc.add_cylinder(b^, R, 0.2, False) if kind == 1 else sc.add_capsule(b^, R, 0.2, False)
                for _ in range(120):
                    sc.step(DT, G, SolverConfig())
                    tilt = max(tilt, abs(sc.pose(id).rot.rotate(Vec3(0, 1, 0, 0))[1]) * 57.29578)
                    low = min(low, sc.pose(id).pos[1])
                left = max(left, abs(sc.pose(id).rot.rotate(Vec3(0, 1, 0, 0))[1]) * 57.29578)
            var what = String("cylinder" if kind == 1 else "capsule") + (" across two boxes" if ground == 1 else " on a box")
            # the blow itself turns it by up to 0.02 degrees where two boxes take it (two manifolds, one after the other)
            s.check(tilt < 0.03, what + " dropped level: tilts " + String(tilt) + " degrees at most")
            s.check(left < 0.002, what + ": " + String(left) + " degrees are left after 2 s")
            s.check(low > R - 0.0006, what + ": sinks " + String((R - low) * 1000) + " mm at most")

    # ---- 3. over the edge -----------------------------------------------------------
    var stays = True
    var falls = True
    for i in range(6):
        var over = Real(i) * 0.03 + 0.02  # centre inside / outside by this much
        for side in range(2):
            var sc = ContactScene6[QuatBody6]()
            _floor(sc, 0, Vec3(0.5, 0.5, 0.5, 0))
            var x = 0.5 - over if side == 0 else 0.5 + over
            var id = sc.add_capsule(_on_x(Vec3(x, R, 0, 0), False), R, 0.2, False)
            for _ in range(120):
                sc.step(DT, G, SolverConfig())
            var y = sc.pose(id).pos[1]
            if side == 0 and (abs(y - R) > 1e-3 or abs(sc.pose(id).pos[0] - x) > 1e-2):
                stays = False
            if side == 1 and y > -1:
                falls = False
    s.check(stays, "centre over the box (2 to 17 cm inside): stays")
    s.check(falls, "centre past its edge (2 to 17 cm): falls off")
    s.finish()
