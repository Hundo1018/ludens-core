# tier: component
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3, dot, cross
from geometry.aabb import AABB2, AABB3
from geometry.shape import Polygon
from geometry.sat import sat_collide
from geometry.obb import OBB, obb_collide
from geometry.gjk import ConvexPoly
from geometry.epa import gjk_collide, epa_witness3
from std.math import cos, sin, sqrt
from std.random import seed, random_float64
from geometry.quat import Quat
from collision.narrowphase import AABBNarrowPhase
from collision.manifold import (
    ContactManifold,
    AABBManifoldNarrowPhase,
    SATManifoldNarrowPhase,
    OBBManifoldNarrowPhase,
    Axes3,
    box_box_manifold,
    GjkManifoldNarrowPhase,
)


def _cube(cx: Float32, cy: Float32, cz: Float32, h: Float32) -> ConvexPoly[3]:
    var p = ConvexPoly[3]()
    p.add(Vec3(cx - h, cy - h, cz - h, 0))
    p.add(Vec3(cx + h, cy - h, cz - h, 0))
    p.add(Vec3(cx + h, cy + h, cz - h, 0))
    p.add(Vec3(cx - h, cy + h, cz - h, 0))
    p.add(Vec3(cx - h, cy - h, cz + h, 0))
    p.add(Vec3(cx + h, cy - h, cz + h, 0))
    p.add(Vec3(cx + h, cy + h, cz + h, 0))
    p.add(Vec3(cx - h, cy + h, cz + h, 0))
    return p^


def _axes(q: Quat) -> Axes3:
    var out = Axes3(fill=Vec3(0, 0, 0, 0))
    out[0] = q.rotate(Vec3(1, 0, 0, 0))
    out[1] = q.rotate(Vec3(0, 1, 0, 0))
    out[2] = q.rotate(Vec3(0, 0, 1, 0))
    return out^


def _closest_by_search(a0: Vec3, a1: Vec3, b0: Vec3, b1: Vec3) -> Tuple[Vec3, Vec3]:
    """Closest points of two segments by scanning the first one three times,
    each scan ten steps around the best point of the last one."""
    var best_s = Float64(0.5)
    var span = Float64(0.5)
    var out = (a0, b0)
    for _ in range(4):
        var best = Float64(1e30)
        var mid = best_s
        for k in range(-200, 201):
            var s = min(max(mid + span * Float64(k) / 200, 0), 1)
            var p = a0 + (a1 - a0) * Real(s)
            var e = b1 - b0
            var t = min(max(dot(p - b0, e) / dot(e, e), 0), 1)
            var q = b0 + e * t
            var d = Float64(dot(p - q, p - q))
            if d < best:
                best = d
                best_s = s
                out = (p, q)
        span = span / 20
    return out


def _edge_along(c: Vec3, ax: Axes3, h: Vec3, j: Int, n: Vec3) -> Tuple[Vec3, Vec3]:
    """The box edge along axis `j` that lies furthest along `n`."""
    var p = c
    for k in range(3):
        if k != j:
            p = p + ax[k] * (h[k] if dot(ax[k], n) > 0 else -h[k])
    return (p - ax[j] * h[j], p + ax[j] * h[j])


def main() raises:
    var s = Suite("manifold")

    # 2D — same scene as test_narrowphase's AABB case, so parity is direct.
    var mn = AABBManifoldNarrowPhase[2]()
    _ = mn.add(AABB2(Vec2(0, 0), Vec2(2, 2)))  # 0
    _ = mn.add(AABB2(Vec2(1.5, 0), Vec2(3.5, 2)))  # 1 overlaps by 0.5 in x
    _ = mn.add(AABB2(Vec2(10, 10), Vec2(11, 11)))  # 2 far
    var an = AABBNarrowPhase[2]()
    _ = an.add(AABB2(Vec2(0, 0), Vec2(2, 2)))
    _ = an.add(AABB2(Vec2(1.5, 0), Vec2(3.5, 2)))
    _ = an.add(AABB2(Vec2(10, 10), Vec2(11, 11)))

    var m = mn.test_manifold(0, 1)
    var c = an.test(0, 1)
    s.check(m.hit, "2d hit")
    s.check(m.count == 2, "2d manifold has 2 points")
    # Parity with the single-point path via summary().
    s.almost(Float64(m.summary().depth), Float64(c.depth), "2d depth parity")
    s.check(
        m.normal[0] == c.normal[0] and m.normal[1] == c.normal[1],
        "2d normal parity",
    )
    # Points lie in the overlap region x in [1.5,2], y in [0,2],
    # on the contact plane x = 1.75.
    for i in range(m.count):
        s.almost(Float64(m.points[i][0]), 1.75, "2d point on contact plane")
        s.check(
            m.points[i][1] >= 0 and m.points[i][1] <= 2, "2d point in overlap"
        )
        s.almost(Float64(m.depths[i]), 0.5, "2d per-point depth")
    s.check(m.points[0][1] != m.points[1][1], "2d points distinct")
    s.check(not mn.test_manifold(0, 2).hit, "2d far miss")
    s.check(mn.test_manifold(0, 2).count == 0, "2d miss has no points")

    # 3D — box resting on a ground box: contact axis y, 4 corner points.
    var mn3 = AABBManifoldNarrowPhase[3]()
    _ = mn3.add(AABB3(Vec3(0, 0, 0, 0), Vec3(2, 2, 2, 0)))  # 0 ground
    _ = mn3.add(AABB3(Vec3(0.25, 1.9, 0.25, 0), Vec3(1.75, 3.9, 1.75, 0)))  # 1 on top
    var an3 = AABBNarrowPhase[3]()
    _ = an3.add(AABB3(Vec3(0, 0, 0, 0), Vec3(2, 2, 2, 0)))
    _ = an3.add(AABB3(Vec3(0.25, 1.9, 0.25, 0), Vec3(1.75, 3.9, 1.75, 0)))

    var m3 = mn3.test_manifold(0, 1)
    var c3 = an3.test(0, 1)
    s.check(m3.hit, "3d hit")
    s.check(m3.count == 4, "3d manifold has 4 points")
    s.almost(Float64(m3.summary().depth), Float64(c3.depth), "3d depth parity")
    s.check(m3.normal[1] == c3.normal[1], "3d normal parity (+y)")
    # Points are the 4 corners of overlap rect x,z in [0.25,1.75], y = 1.95.
    var seen_x_lo = False
    var seen_x_hi = False
    for i in range(m3.count):
        s.almost(Float64(m3.points[i][1]), 1.95, "3d point on contact plane")
        s.check(
            m3.points[i][0] >= 0.25 and m3.points[i][0] <= 1.75,
            "3d point in overlap x",
        )
        s.check(
            m3.points[i][2] >= 0.25 and m3.points[i][2] <= 1.75,
            "3d point in overlap z",
        )
        s.almost(Float64(m3.depths[i]), 0.1, "3d per-point depth")
        if m3.points[i][0] < 1.0:
            seen_x_lo = True
        else:
            seen_x_hi = True
    s.check(seen_x_lo and seen_x_hi, "3d corners span the overlap rect")

    # SAT clipping manifold — face-face squares -> 2 points on the incident face.
    var sm = SATManifoldNarrowPhase()
    _ = sm.add(Polygon.box(0, 0, 1, 1))  # 0
    _ = sm.add(Polygon.box(1.5, 0, 1, 1))  # 1 overlap 0.5 in x
    _ = sm.add(Polygon.box(5, 0, 1, 1))  # 2 far
    var ms = sm.test_manifold(0, 1)
    var cs = sat_collide(Polygon.box(0, 0, 1, 1), Polygon.box(1.5, 0, 1, 1))
    s.check(ms.hit, "sat hit")
    s.check(ms.count == 2, "sat face-face -> 2 points")
    s.almost(Float64(ms.summary().depth), Float64(cs.depth), "sat depth parity")
    s.check(
        ms.normal[0] == cs.normal[0] and ms.normal[1] == cs.normal[1],
        "sat normal parity",
    )
    for i in range(ms.count):
        s.almost(Float64(ms.points[i][0]), 0.5, "sat point on incident face")
        s.check(
            ms.points[i][1] >= -1 and ms.points[i][1] <= 1,
            "sat point in overlap band",
        )
        s.almost(Float64(ms.depths[i]), 0.5, "sat per-point depth")
    s.check(ms.points[0][1] != ms.points[1][1], "sat points distinct")
    s.check(not sm.test_manifold(0, 2).hit, "sat far miss")

    # OBB clipping manifold — 45-degree diamond corner into a face -> 1 point.
    var square = OBB(Vec2(0, 0), Vec2(1, 1), 0)
    var diamond = OBB(Vec2(1.5, 0), Vec2(1, 1), 0.7853981633974483)
    var om = OBBManifoldNarrowPhase()
    _ = om.add(square)
    _ = om.add(diamond)
    var mo = om.test_manifold(0, 1)
    var co = obb_collide(square, diamond)
    s.check(mo.hit, "obb hit")
    s.check(mo.count == 1, "obb corner-face -> 1 point")
    s.almost(Float64(mo.summary().depth), Float64(co.depth), "obb depth parity")
    s.check(mo.normal[0] == co.normal[0], "obb normal parity (+x)")
    # The single point is the diamond's leftmost corner (1.5 - sqrt(2), 0).
    s.almost(
        Float64(mo.points[0][0]), 0.08578643762690485, "obb corner x", 1e-3
    )
    s.almost(Float64(mo.points[0][1]), 0.0, "obb corner y", 1e-3)
    s.almost(
        Float64(mo.depths[0]), Float64(co.depth), "obb per-point depth", 1e-3
    )

    # 3D EPA — cubes overlapping by 0.5 in x (was boolean-only / zero depth).
    var ge = gjk_collide[3](_cube(0, 0, 0, 1), _cube(1.5, 0, 0, 1))
    s.check(ge.hit, "epa3 hit")
    s.almost(Float64(ge.depth), 0.5, "epa3 nonzero depth (axis parity)", 1e-3)
    s.almost(Float64(ge.normal[0]), 1.0, "epa3 normal +x", 1e-3)

    # Witness points: deepest point of A on x=1, of B on x=0.5, and
    # point_a - point_b == normal * depth.
    var w = epa_witness3(_cube(0, 0, 0, 1), _cube(1.5, 0, 0, 1))
    s.check(w.hit, "witness hit")
    s.almost(Float64(w.point_a[0]), 1.0, "witness a on face x=1", 1e-3)
    s.almost(Float64(w.point_b[0]), 0.5, "witness b on face x=0.5", 1e-3)
    for k in range(3):
        s.almost(
            Float64(w.point_a[k] - w.point_b[k]),
            Float64(w.normal[k] * w.depth),
            "witness offset = normal*depth",
            1e-3,
        )
    s.check(not epa_witness3(_cube(0, 0, 0, 1), _cube(5, 0, 0, 1)).hit, "witness miss")

    # Deep penetration: offset (0.25, 0.1, 0) -> min axis x, depth 1.75.
    var wd = epa_witness3(_cube(0, 0, 0, 1), _cube(0.25, 0.1, 0, 1))
    s.check(wd.hit, "deep hit")
    s.almost(Float64(wd.depth), 1.75, "deep depth 1.75", 1e-3)
    s.almost(Float64(abs(wd.normal[0])), 1.0, "deep normal +-x", 1e-3)

    # GJK manifold seam: one witness-midpoint contact.
    var gm = GjkManifoldNarrowPhase()
    _ = gm.add(_cube(0, 0, 0, 1))
    _ = gm.add(_cube(1.5, 0, 0, 1))
    _ = gm.add(_cube(5, 0, 0, 1))
    var mg = gm.test_manifold(0, 1)
    s.check(mg.hit, "gjk manifold hit")
    s.check(mg.count == 1, "gjk manifold 1 witness point")
    s.almost(Float64(mg.points[0][0]), 0.75, "gjk manifold point at midpoint", 1e-3)
    s.almost(Float64(mg.summary().depth), Float64(ge.depth), "gjk manifold depth parity", 1e-3)
    s.check(not gm.test_manifold(0, 2).hit, "gjk manifold far miss")

    # Rotated box-box manifold: axis-aligned parity with the AABB path.
    var idax = Axes3(fill=Vec3(0, 0, 0, 0))
    idax[0] = Vec3(1, 0, 0, 0)
    idax[1] = Vec3(0, 1, 0, 0)
    idax[2] = Vec3(0, 0, 1, 0)
    var bb = box_box_manifold(
        Vec3(1, 1, 1, 0), idax, Vec3(1, 1, 1, 0),
        Vec3(1, 2.9, 1, 0), idax, Vec3(0.75, 1, 0.75, 0),
    )
    s.check(bb.hit, "bb hit")
    s.check(bb.count == 4, "bb axis-aligned -> 4 points")
    s.check(bb.normal[1] == 1, "bb normal +y (parity with AABB path)")
    for i in range(bb.count):
        s.almost(Float64(bb.depths[i]), 0.1, "bb per-point depth", 1e-4)
        s.almost(Float64(bb.points[i][1]), 1.9, "bb point on incident face", 1e-4)
        s.check(
            bb.points[i][0] >= 0.25 and bb.points[i][0] <= 1.75,
            "bb point in overlap x",
        )
    s.check(not box_box_manifold(
        Vec3(0, 0, 0, 0), idax, Vec3(1, 1, 1, 0),
        Vec3(5, 0, 0, 0), idax, Vec3(1, 1, 1, 0),
    ).hit, "bb far miss")

    # Tilted box on the ground: the manifold must be depth-ASYMMETRIC — the
    # dipped edge is deeper, which is what gives the solver a restoring torque.
    var th = Float32(0.05)
    var tax = Axes3(fill=Vec3(0, 0, 0, 0))
    tax[0] = Vec3(cos(th), sin(th), 0, 0)
    tax[1] = Vec3(-sin(th), cos(th), 0, 0)
    tax[2] = Vec3(0, 0, 1, 0)
    var tb = box_box_manifold(
        Vec3(0, -1, 0, 0), idax, Vec3(10, 1, 10, 0),
        Vec3(0, 0.245, 0, 0), tax, Vec3(0.25, 0.25, 0.25, 0),
    )
    s.check(tb.hit, "tilted bb hit")
    s.check(tb.count >= 2, "tilted bb has a patch")
    s.check(tb.normal[1] == 1, "tilted bb normal from ground face")
    # The kept contacts are the DIPPED edge: the patch centroid is displaced
    # from the box centre (x=0), so the normal impulses restore the tilt.
    var cx = Float64(0)
    for i in range(tb.count):
        cx += Float64(tb.points[i][0])
    cx /= Float64(tb.count)
    s.check(cx < -0.1, "tilted bb patch offset to the dipped edge (restoring)")

    # Speculative margin (`spec`, ROADMAP 17.19, 2026-11-25): between two
    # faces the depths are those of boxes grown by `spec`, the points stay on
    # the real incident face. A 0.1 m box 0.68 m in front of a 2 x 2 m wall face, spec
    # 0.427 (the 50 m/s bullet of test_ccd6): inflating the extents had put
    # the four points at y, z = +-0.527.
    var sp = Real(0.42666665)
    var wb = box_box_manifold(
        Vec3(0, 0, 0, 0), idax, Vec3(0.05, 2, 2, 0),
        Vec3(-0.83333325, 0, 0, 0), idax, Vec3(0.1, 0.1, 0.1, 0), sp,
    )
    var wi = box_box_manifold(
        Vec3(0, 0, 0, 0), idax, Vec3(0.05 + sp, 2 + sp, 2 + sp, 0),
        Vec3(-0.83333325, 0, 0, 0), idax, Vec3(0.1 + sp, 0.1 + sp, 0.1 + sp, 0),
    )
    s.check(wb.hit and wi.hit, "spec bb hit, like the inflated boxes")
    s.check(wb.count == 4, "spec bb 4 points")
    s.check(wb.normal[0] == wi.normal[0], "spec bb normal = inflated normal")
    for i in range(wb.count):
        s.almost(Float64(wb.points[i][0]), -0.73333325, "spec bb point on the real face", 1e-5)
        s.check(abs(wb.points[i][1]) <= 0.1 + 1e-6 and abs(wb.points[i][2]) <= 0.1 + 1e-6,
            "spec bb point inside the real face")
        s.almost(Float64(wb.depths[i]), Float64(wi.depths[i]), "spec bb depth = inflated depth", 1e-5)
    s.check(not box_box_manifold(
        Vec3(0, 0, 0, 0), idax, Vec3(1, 1, 1, 0),
        Vec3(5, 0, 0, 0), idax, Vec3(1, 1, 1, 0), 0.4,
    ).hit, "spec bb miss beyond the margin")
    var zb = box_box_manifold(
        Vec3(1, 1, 1, 0), idax, Vec3(1, 1, 1, 0),
        Vec3(1, 2.9, 1, 0), idax, Vec3(0.75, 1, 0.75, 0), 0,
    )
    var same = zb.count == bb.count
    for i in range(min(zb.count, bb.count)):
        same = same and zb.depths[i] == bb.depths[i] and zb.points[i][0] == bb.points[i][0]
    s.check(same, "spec 0 is bit-identical to no spec")

    # Edge on edge (#325): the one contact point lies where the two edges
    # cross. Two beams, 4 m long, each turned 45 degrees about its length so
    # an edge is up, the upper one moved sideways along both lengths.
    var qa = Quat.from_axis_angle(Vec3(1, 0, 0, 0), 0.78539816)
    var qb = (Quat.from_axis_angle(Vec3(0, 1, 0, 0), 1.57079633) * qa).normalized()
    var beam = Vec3(2, 0.1, 0.1, 0)
    var up = Real(0.2828427) - 0.002
    for k in range(7):
        var x = Real(0.3) * Real(k)
        var eb = box_box_manifold(
            Vec3(0, 0, 0, 0), _axes(qa), beam, Vec3(x, up, -0.5 * x, 0), _axes(qb), beam,
        )
        s.check(eb.hit and eb.count == 1 and eb.normal[1] > 0.9999, "crossed beams: one point, normal up")
        s.almost(Float64(eb.points[0][0]), Float64(x), "crossed beams: point at the crossing (x)", 1e-4)
        s.almost(Float64(eb.points[0][1]), Float64(up * 0.5), "crossed beams: point between the edges (y)", 1e-4)
        s.almost(Float64(eb.points[0][2]), 0, "crossed beams: point at the crossing (z)", 1e-4)
        s.almost(Float64(eb.depths[0]), 0.002, "crossed beams: depth", 1e-5)

    # With a speculative margin the depth is the real one plus the margin,
    # also between two edges: 5 mm apart, 2 cm of margin. Two boxes grown by
    # 1 cm each have their edges 1.41 cm further out, not 1 cm.
    for gap in [Real(0.005), Real(-0.002)]:
        var sb = box_box_manifold(
            Vec3(0, 0, 0, 0), _axes(qa), beam, Vec3(0.3, 0.2828427 + gap, 0, 0), _axes(qb), beam, 0.01,
        )
        s.check(sb.hit and sb.count == 1 and sb.normal[1] > 0.9999, "crossed beams with a margin: one point, normal up")
        s.almost(Float64(sb.depths[0]), 0.02 - Float64(gap), "crossed beams with a margin: real depth + margin", 1e-5)
    s.check(not box_box_manifold(
        Vec3(0, 0, 0, 0), _axes(qa), beam, Vec3(0.3, 0.2828427 + 0.021, 0, 0), _axes(qb), beam, 0.01,
    ).hit, "crossed beams further apart than the margin: no contact")

    # The same for random boxes: whenever the normal is that of an edge pair,
    # the point is halfway between the closest points of those two edges.
    seed(325)
    var pairs = 0
    var worst = Float64(0)
    var tries = 0
    while pairs < 1000 and tries < 200000:
        tries += 1
        var r = Array[Float64, 14](fill=0)
        for i in range(14):
            r[i] = random_float64(-1, 1)
        var q1 = Quat(Real(r[0]), Real(r[1]), Real(r[2]), Real(r[3]))
        var q2 = Quat(Real(r[4]), Real(r[5]), Real(r[6]), Real(r[7]))
        if q1.x * q1.x + q1.y * q1.y + q1.z * q1.z + q1.w * q1.w < 0.01 or q2.x * q2.x + q2.y * q2.y + q2.z * q2.z + q2.w * q2.w < 0.01:
            continue
        var a1 = _axes(q1.normalized())
        var a2 = _axes(q2.normalized())
        var h1 = Vec3(0.55 + 0.45 * Real(r[8]), 0.55 + 0.45 * Real(r[9]), 0.4, 0)
        var h2 = Vec3(0.3, 0.55 + 0.45 * Real(r[10]), 0.6, 0)
        var c2 = Vec3(Real(r[11]), Real(r[12]), Real(r[13]), 0) * 1.6
        var m = box_box_manifold(Vec3(0, 0, 0, 0), a1, h1, c2, a2, h2)
        if not m.hit or m.count != 1:
            continue
        # which edge pair has this normal (a corner on a face has one point
        # as well, with that face's normal)
        var face = False
        for i in range(3):
            face = face or abs(dot(a1[i], m.normal)) > 0.9999 or abs(dot(a2[i], m.normal)) > 0.9999
        if face:
            continue
        var ja = -1
        var jb = -1
        for i in range(3):
            for j in range(3):
                var l = cross(a1[i], a2[j])
                var ll = dot(l, l)
                if ll > 0.03 and abs(dot(l, m.normal)) > 0.99999 * sqrt(ll):
                    ja = i
                    jb = j
        if ja < 0:
            continue
        var e1 = _edge_along(Vec3(0, 0, 0, 0), a1, h1, ja, m.normal)
        var e2 = _edge_along(c2, a2, h2, jb, -m.normal)
        var w = _closest_by_search(e1[0], e1[1], e2[0], e2[1])
        var off = m.points[0] - (w[0] + w[1]) * 0.5
        worst = max(worst, sqrt(Float64(dot(off, off))))
        pairs += 1
    s.eqi(pairs, 1000, "random boxes: 1000 edge contacts found")
    s.check(worst < 1e-3, "random boxes: every edge contact is halfway between the two edges' closest points")
    if worst >= 1e-3:
        print("  worst distance of an edge contact from the closest points:", worst, "m")

    s.finish()
