# tier: integration
"""Active edges against ghost collisions on triangle meshes (ROADMAP 17.45).

Measured before the fix (frictionless box, 0.5 m cube, sliding 1.5 s): over a
2-triangle floor it keeps 2.0 m/s, over the same floor cut into 80 or 400
quads it ends at -0.26 or 0.03 m/s with up to 0.77 m/s of vertical velocity
and tumbling -- the hull narrowphase meets each triangle alone and hands the
box the flat seams' edge normals. With `geometry.mesh_bake.active_edges`
installed (`add_trimesh(..., active)`), seams between coplanar triangles are
inactive and `contact_gen` keeps the face normal there.

  1. Ordinary: 80- and 400-quad floors with active edges keep the speed
     (2 and 8 m/s) within 1e-3 and vertical velocity under 1e-2.
  2. Integration: a real crease still works -- a floor that rises into a
     vertical wall (90 degrees, active) stops the box at the wall.
  Heightfields compute their flags from the grid (`set_active_angle`).
  3. Extreme / parity: a 2-triangle floor (one internal diagonal) gives the
     same trajectory with or without flags, and a mesh with every edge active
     is bit-identical to no flags at all.
  4. Complex: 400 random boxes and hulls, tilted, in and just over a floor cut
     into triangles, or hanging over its border: the contacts must say what the
     floor in one piece says. Before, half of the lower corners had no contact
     and contact points lay up to 0.49 m off the body (`_cut_floors`).
  5. Boundary: a box sliding along the outside of a sheet's border keeps its
     speed; the corners ahead used to take 3 of 5 m/s (`_along_the_border`).
  6. Boundary: a box landing flat, all gaps equal up to rounding, is held at
     its four corners whatever the cuts under it (`_flat_landing`).
"""

from std.random import random_float64, seed
from harness.runner import Suite
from geometry.vec import Real, Vec3, dot, length, normalize
from geometry.quat import Quat
from geometry.gjk import ConvexPoly
from geometry.gjk_distance import convex_distance
from geometry.mesh_bake import active_edges
from collision.collider_set import ColliderSet, Pose3
from collision.contact_gen import RawContact, try_mesh_pair
from collision.hull import HullShape, hull_manifold
from collision.manifold import Axes3
from diag.arena import ScratchList
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6
from physics.serialize import scene_to_bytes, scene_from_bytes

comptime DT: Real = 1.0 / 60.0


def _floor(n: Int, wall: Bool) -> Tuple[List[Real], List[Int]]:
    """A 40 x 4 m strip at y = 0 cut into n x 2 quads; with `wall`, the strip
    ends at x = 10 in a 2 m vertical wall facing -x."""
    var v = List[Real]()
    var ix = List[Int]()
    var x1 = Real(10) if wall else Real(35)
    for j in range(3):
        for i in range(n + 1):
            v.append(-5 + (x1 + 5) * Real(i) / Real(n))
            v.append(0)
            v.append(-2 + 2 * Real(j))
    for j in range(2):
        for i in range(n):
            var a = j * (n + 1) + i
            var b = a + 1
            var c = a + n + 1
            var d = c + 1
            ix.append(a); ix.append(c); ix.append(b)
            ix.append(b); ix.append(c); ix.append(d)
    if wall:
        # wall quad strip x = x1, y in [0, 2], sharing the floor's last column
        var base = len(v) // 3
        for j in range(3):
            v.append(x1); v.append(2); v.append(-2 + 2 * Real(j))
        for j in range(2):
            var a = j * (n + 1) + n  # floor vertex at (x1, 0, z_j)
            var c = (j + 1) * (n + 1) + n
            var b = base + j
            var d = base + j + 1
            # facing -x: (a, b, c), (b, d, c)
            ix.append(a); ix.append(b); ix.append(c)
            ix.append(b); ix.append(d); ix.append(c)
    return (v^, ix^)


def _run(n: Int, speed: Real, flags: Int, wall: Bool = False, steps: Int = 90) raises -> Tuple[Real, Real, Real]:
    """flags: 0 = every edge active (`set_mesh_active_angle(-1)`), 1 = baked
    active edges, 2 = every edge active (flag bytes), 3 = nothing passed (the
    17.19 default, `ACTIVE_ANGLE_DEFAULT`).
    Returns (final vx, max |vy|, final x)."""
    var sc = ContactScene6[QuatBody6]()
    var f = _floor(n, wall)
    var act = List[UInt8]()
    if flags == 1:
        act = active_edges(f[0], f[1], 0.0872664626)
    elif flags == 2:
        for _ in range(len(f[1]) // 3):
            act.append(7)
    var mid = sc.add_trimesh(QuatBody6.at_rest(Vec3(0, 0, 0, 0), Inertia3.box(1, 1, 1, 1)), f[0], f[1], act)
    if flags == 0:
        sc.set_mesh_active_angle(mid, -1)  # every edge active (the default computes flags since 17.19)
    var b = QuatBody6.at_rest(Vec3(0, 0.25, 0, 0), Inertia3.box(1, 0.25, 0.25, 0.25))
    b.vel = Vec3(speed, 0, 0, 0)
    var id = sc.add(b^, Vec3(0.25, 0.25, 0.25, 0), False)
    sc.set_can_sleep(id, False)
    var maxvy = Real(0)
    for _ in range(steps):
        sc.step_soft(DT, Vec3(0, -9.8, 0, 0), mu=0.0)
        maxvy = max(maxvy, abs(sc.bset.bodies[1].vel[1]))
    return (sc.bset.bodies[1].vel[0], maxvy, sc.bset.bodies[1].pos[0])


def _run_field(speed: Real, angle: Real, slope: Bool = False) raises -> Tuple[Real, Real, Real]:
    """A box sliding over a 41 x 41 heightfield (0.5 m cells; flat, or a
    gentle 0.1 slope in z only); `angle` < 0 = no active-edge flags."""
    var sc = ContactScene6[QuatBody6]()
    var h = List[Real]()
    for iz in range(41):
        for _ in range(41):
            h.append(Real(iz) * 0.05 if slope else Real(0))
    _ = sc.add_heightfield(QuatBody6.at_rest(Vec3(0, 0, 0, 0), Inertia3.box(1, 1, 1, 1)), h, 41, 41, 0.5, -10, -10)
    sc.colliders.fields[0].set_active_angle(angle)  # < 0: every edge active
    var y0 = Real(0.25) + (Real(20.6 * 0.05) if slope else Real(0))  # z = 0.3 is grid row 20.6
    var b = QuatBody6.at_rest(Vec3(-8, y0, 0.3, 0), Inertia3.box(1, 0.25, 0.25, 0.25))
    b.vel = Vec3(speed, 0, 0, 0)
    var id = sc.add(b^, Vec3(0.25, 0.25, 0.25, 0), False)
    sc.set_can_sleep(id, False)
    var maxvy = Real(0)
    for _ in range(90):
        sc.step_soft(DT, Vec3(0, -9.8, 0, 0), mu=0.0)
        maxvy = max(maxvy, abs(sc.bset.bodies[1].vel[1]))
    return (sc.bset.bodies[1].vel[0], maxvy, sc.bset.bodies[1].pos[0])


# --------------------------------------------------------------- CUT FLOOR
def _rnd(lo: Real, hi: Real) -> Real:
    return Real(random_float64(Float64(lo), Float64(hi)))


def _cut_floor(kind: Int) -> Tuple[List[Real], List[Int], Vec3]:
    """A flat rectangle at y = 0 cut into triangles: a 0.25 m grid, 0.5 x 8 m strips, or two triangles of 34 m; and its
    half size."""
    var nx = 16 if kind != 2 else 1
    var nz = 16 if kind == 0 else 1
    var w = Real(2 if kind == 0 else (4 if kind == 1 else 17))
    var h = Vec3(w, 0, w, 0)
    var v = List[Real]()
    var ix = List[Int]()
    for j in range(nz + 1):
        for i in range(nx + 1):
            v.append(-h[0] + 2 * h[0] * Real(i) / Real(nx))
            v.append(0)
            v.append(-h[2] + 2 * h[2] * Real(j) / Real(nz))
    for j in range(nz):
        for i in range(nx):
            var a = j * (nx + 1) + i
            var c = a + nx + 1
            ix.append(a); ix.append(c); ix.append(a + 1)
            ix.append(a + 1); ix.append(c); ix.append(c + 1)
    return (v^, ix^, h)


def _box_gap(q: Vec3, c: Vec3, ax: Axes3, h: Vec3) -> Real:
    """Distance of `q` from the surface of a box (inside: to the nearest face)."""
    var out = Vec3(0, 0, 0, 0)
    var inside = Real(1e30)
    comptime for k in range(3):
        var d = abs(dot(q - c, ax[k])) - h[k]
        out[k] = max(d, 0)
        inside = min(inside, -d)
    return inside if inside > 0 else length(out)


def _case_cut_floor(kind: Int, reduce: Bool, edge: Bool) raises -> List[Float64]:
    """400 random boxes, half of them as hulls, tilted by up to 6 degrees, from 2 mm deep to 6 cm above a floor cut into
    triangles, well inside it or (`edge`) hanging over its border. The cuts are not there for a body: what the contacts
    say must be what the floor in one piece would say. Returns [contacts; normals that are none of these: the floor's,
    the one towards the floor in one piece, the box's own lower face's; worst distance of a contact's point from the floor plane and, across its gap,
    from the box; worst difference of the smallest gap; boxes whose lowest corner has no contact; share of the lower
    corners that have none]."""
    seed(1000 + kind)
    var f = _cut_floor(kind)
    var h = f[2]
    var cs = ColliderSet()
    var mesh = cs.add_trimesh(f[0], f[1])
    cs.reduce_mesh = reduce
    var rect = ConvexPoly[3]()
    for p in [Vec3(-h[0], 0, -h[2], 0), Vec3(h[0], 0, -h[2], 0), Vec3(h[0], 0, h[2], 0), Vec3(-h[0], 0, h[2], 0)]:
        rect.add(p)
    var up: List[Real] = [0, 1, 0]
    var n = 0
    var turned = 0
    var off = Real(0)
    var gap = Real(0)
    var missing = 0
    var low = 0
    var corners = 0
    comptime MARGIN: Real = 0.1
    for k in range(400):
        var half = Vec3(_rnd(0.05, 0.5), _rnd(0.05, 0.3), _rnd(0.05, 0.5), 0)
        var at: Int
        if k % 2 == 0:
            at = cs.add(half)
        else:
            var hv = List[Real]()
            for x in [Real(-1), Real(1)]:
                for y in [Real(-1), Real(1)]:
                    for z in [Real(-1), Real(1)]:
                        hv.append(half[0] * x); hv.append(half[1] * y); hv.append(half[2] * z)
            at = cs.add_hull(hv^)
        var lean = Quat.from_axis_angle(normalize(Vec3(_rnd(-1, 1), 0, _rnd(-1, 1), 0) + Vec3(1e-3, 0, 0, 0)), _rnd(0, 0.1))
        var q = lean * Quat.from_axis_angle(Vec3(0, 1, 0, 0), _rnd(0, 6.28))
        var ax = Axes3(fill=Vec3(0, 0, 0, 0))
        comptime for j in range(3):
            var e = Vec3(0, 0, 0, 0)
            e[j] = 1
            ax[j] = q.rotate(e)
        var reach = Vec3(0, 0, 0, 0)  # half size of the box's bounds
        comptime for j in range(3):
            reach[j] = abs(ax[0][j]) * half[0] + abs(ax[1][j]) * half[1] + abs(ax[2][j]) * half[2]
        var c = Vec3(_rnd(-1, 1) * (h[0] - reach[0]), reach[1] + _rnd(-0.002, 0.06), _rnd(-1, 1) * (h[2] - reach[2]), 0)
        if edge:
            # over the border by up to 0.9 of its half size; from above only (deep, the way out may be sideways)
            c[0] = h[0] + reach[0] * _rnd(-0.9, 0.9)
            c[1] = reach[1] + _rnd(0.001, 0.06)
        var pose = Pose3(c, ax.copy())
        var floor_pose = Pose3(Vec3(0, 0, 0, 0), Axes3(fill=Vec3(0, 0, 0, 0)))
        var out = ScratchList[RawContact]()
        try_mesh_pair(cs, mesh, at, floor_pose, pose, MARGIN, out)
        var poly = HullShape.box_world(half, c, ax[0], ax[1], ax[2])
        var faces = List[Real]()
        for j in range(3):
            for sign in [Real(-1), Real(1)]:
                for e in range(3):
                    faces.append(sign * ax[j][e])
        var cd = convex_distance(poly.points, 0, rect.points, 0)
        var whole = hull_manifold(poly, rect, faces, up, MARGIN)
        var best = Real(-1e30)
        for i in range(len(out)):
            ref m = out[i].m
            n += 1
            var down = -m.normal[1] > Real(0.9999)
            var like = dot(m.normal, cd.normal) > Real(0.9998) or -dot(m.normal, ax[1]) > Real(0.9998)
            for g in range(m.count):
                var p = m.points[g]
                if m.depths[g] > -MARGIN * 0.999:  # deeper gaps are cut off there
                    off = max(off, max(abs(p[1]), _box_gap(p + m.normal * m.depths[g], c, ax, half)))
                best = max(best, m.depths[g])
            if not down and not like:
                turned += 1
        var want = -cd.dist if not cd.overlap else reach[1] - c[1]
        var flat = want
        if whole.hit:
            for g in range(whole.count):
                flat = whole.depths[g] if g == 0 else max(flat, whole.depths[g])
        if want < -MARGIN * 0.95:
            continue
        gap = max(gap, max(best - max(want, flat), min(want, flat) - best))
        var lowest = Real(1e30)
        var lowest_seen = True
        for x in [Real(-1), Real(1)]:
            for z in [Real(-1), Real(1)]:
                var p = c + ax[0] * (half[0] * x) - ax[1] * half[1] + ax[2] * (half[2] * z)
                if p[1] > MARGIN * 0.9 or abs(p[0]) > h[0] or abs(p[2]) > h[2]:
                    continue
                var seen = False
                for i in range(len(out)):
                    ref m = out[i].m
                    for g in range(m.count):
                        var d = m.points[g] + m.normal * m.depths[g] - p
                        seen = seen or length(d) < Real(2e-3)
                corners += 1
                if not seen:
                    missing += 1
                if p[1] < lowest:
                    lowest = p[1]
                    lowest_seen = seen
        if not lowest_seen:
            low += 1
    return [Float64(n), Float64(turned), Float64(off), Float64(gap), Float64(low), Float64(missing) / Float64(corners)]


def _cut_floors(mut s: Suite) raises:
    var names: List[String] = ["0.25 m grid", "0.5 x 8 m strips", "two triangles of 34 m"]
    for edge in [False, True]:
        for kind in range(3):
            for reduce in [False, True]:
                var r = _case_cut_floor(kind, reduce, edge)
                var what = names[kind] + (", over the border" if edge else "") + (", reduced" if reduce else "")
                s.check(r[0] >= 300, what + ": there are contacts")
                s.eqi(Int(r[1]), 0, what + ": no contact has the normal of a cut")
                # contacts whose normals agree to 1.8 degrees share one when reduced
                s.check(r[2] < (3e-3 if reduce else 1e-4), what + ": every contact joins the floor and the box across the gap it gives")
                s.check(r[3] < 3e-4, what + ": the smallest gap is the one to the floor in one piece (0.3 mm)")
                if not edge:  # over the border the floor's own corners take their places
                    s.eqi(Int(r[4]), 0, what + ": the box's lowest corner has its contact")
                    s.check(r[5] < 0.15, what + ": all but 15 % of the lower corners have theirs (a triangle holds four points)")


# --------------------------------------------------------------- FLAT ON A CUT FLOOR
def _flat_landing(mut s: Suite) raises:
    """300 boxes level to 1e-5 rad and 5 mm above a cut floor: the points clipped from its triangles all have the same
    gap up to rounding, and the four that are kept must be the box's corners."""
    var names: List[String] = ["0.25 m grid", "0.5 x 8 m strips", "two triangles of 34 m"]
    seed(77)
    for kind in range(3):
        var f = _cut_floor(kind)
        var h = f[2]
        var cs = ColliderSet()
        var mesh = cs.add_trimesh(f[0], f[1])
        cs.reduce_mesh = True
        var lost = 0
        for _ in range(300):
            var half = Vec3(_rnd(0.1, 0.6), _rnd(0.1, 0.5), _rnd(0.1, 0.6), 0)
            var at = cs.add(half)
            var lean = Quat.from_axis_angle(normalize(Vec3(_rnd(-1, 1), 0, _rnd(-1, 1), 0) + Vec3(1e-3, 0, 0, 0)), _rnd(0, 1e-5))
            var q = lean * Quat.from_axis_angle(Vec3(0, 1, 0, 0), _rnd(0, 6.28))
            var ax = Axes3(fill=Vec3(0, 0, 0, 0))
            comptime for j in range(3):
                var e = Vec3(0, 0, 0, 0)
                e[j] = 1
                ax[j] = q.rotate(e)
            var c = Vec3(_rnd(-1, 1) * (h[0] - 0.9), half[1] + 0.005, _rnd(-1, 1) * (h[2] - 0.9), 0)
            var out = ScratchList[RawContact]()
            try_mesh_pair(cs, mesh, at, Pose3(Vec3(0, 0, 0, 0), Axes3(fill=Vec3(0, 0, 0, 0))), Pose3(c, ax.copy()), 0.02, out)
            var held = 0
            for x in [Real(-1), Real(1)]:
                for z in [Real(-1), Real(1)]:
                    var p = c + ax[0] * (half[0] * x) - ax[1] * half[1] + ax[2] * (half[2] * z)
                    p[1] = 0
                    var seen = False
                    for i in range(len(out)):
                        ref m = out[i].m
                        for g in range(m.count):
                            seen = seen or length(m.points[g] - p) < Real(1e-3)
                    held += Int(seen)
            if len(out) != 1 or held != 4:
                lost += 1
        s.eqi(lost, 0, names[kind] + ": a box landing flat is held at its four corners")


# --------------------------------------------------------------- ALONG THE BORDER
def _slide_along(gap: Real, speed: Real, y: Real) raises -> Vec3:
    """A frictionless box beside a 1 x 40 m sheet cut into 80 pieces, `gap` from its border, its centre `y` above the
    sheet; its velocity after 60 steps without gravity."""
    var sc = ContactScene6[QuatBody6]()
    var v = List[Real]()
    var ix = List[Int]()
    for j in range(81):
        for i in range(2):
            v.append(Real(i - 1))
            v.append(0)
            v.append(-10 + 0.5 * Real(j))
    for j in range(80):
        var a = j * 2
        ix.append(a); ix.append(a + 2); ix.append(a + 1)
        ix.append(a + 1); ix.append(a + 2); ix.append(a + 3)
    _ = sc.add_trimesh(QuatBody6.at_rest(Vec3(0, 0, 0, 0), Inertia3.box(1, 1, 1, 1)), v, ix)
    var b = QuatBody6.at_rest(Vec3(0.25 + gap, y, 0.03, 0), Inertia3.box(1, 0.25, 0.25, 0.25))
    b.vel = Vec3(0, 0, speed, 0)
    _ = sc.add(b^, Vec3(0.25, 0.25, 0.25, 0), False)
    for _ in range(60):
        sc.step_soft(DT, Vec3(0, 0, 0, 0), mu=0.0)
    return sc.bset.bodies[1].vel


def _along_the_border(mut s: Suite) raises:
    for y in [Real(0), 0.255]:
        for speed in [Real(1), 5, 20]:
            for gap in [Real(0.0005), 0.002, 0.005, 0.015]:
                var off = length(_slide_along(gap, speed, y) - Vec3(0, 0, speed, 0))
                s.check(off < 1e-3, "along a border at " + String(speed) + " m/s, " + String(gap * 1000) + " mm beside it, centre " + String(y) + " m above: the speed stays")


def main() raises:
    var s = Suite("active_edges")

    for sp in [2, 8]:
        for n in [80, 400]:
            var before = _run(n, Real(sp), 0)
            var after = _run(n, Real(sp), 1)
            print("  speed", sp, " n", n, " vx without flags", before[0], " with", after[0], " max|vy| with", after[1])
            s.check(abs(after[0] - Real(sp)) < 1e-3, "speed " + String(sp) + ", " + String(n) + " quads: speed kept within 1e-3")
            s.check(after[1] < 1e-2, "speed " + String(sp) + ", " + String(n) + " quads: no seam kick (|vy| < 1e-2)")
    var ghost = _run(400, 2, 0)
    s.check(abs(ghost[0] - 2) > 1, "control: without flags the 400-quad floor stops the box (the defect is real)")

    var w = _run(40, 4, 1, True, 180)  # 3 s: without the wall the box would pass x = 12
    print("  wall at x = 10: final x", w[2], " vx", w[0])
    s.check(w[2] < 10 and w[2] > 9 and w[0] < 0.5, "a real 90-degree crease still stops the box at the wall (x in (9, 10))")

    # 17.19: with no flags passed the mesh computes them (5 degrees), the
    # same as the baked flags at that angle
    var d3 = _run(400, 8, 3)
    var d1 = _run(400, 8, 1)
    print("  default flags, 400 quads, 8 m/s: vx", d3[0], " max|vy|", d3[1])
    s.check(d3[0] == d1[0] and d3[1] == d1[1] and d3[2] == d1[2], "no flags passed == baked flags at 5 degrees, bit for bit")
    # snapshots (format 7): an omitted entry means the default flags, so a
    # mesh / heightfield switched to every-edge-active must come back that way
    for kind in [0, 1]:
        for ang in [Real(-1), Real(0.0872664626), Real(0.3)]:
            var sa = ContactScene6[QuatBody6]()
            if kind == 0:
                var f = _floor(80, False)
                var mid = sa.add_trimesh(QuatBody6.at_rest(Vec3(0, 0, 0, 0), Inertia3.box(1, 1, 1, 1)), f[0], f[1])
                sa.set_mesh_active_angle(mid, ang)
            else:
                var hz = List[Real]()
                for _ in range(41 * 41):
                    hz.append(0)
                var hid = sa.add_heightfield(QuatBody6.at_rest(Vec3(0, 0, 0, 0), Inertia3.box(1, 1, 1, 1)), hz, 41, 41, 0.5, -10, -10)
                sa.set_mesh_active_angle(hid, ang)
            var bb = QuatBody6.at_rest(Vec3(-4, 0.25, 0.3, 0), Inertia3.box(1, 0.25, 0.25, 0.25))
            bb.vel = Vec3(4, 0, 0, 0)
            var bid = sa.add(bb^, Vec3(0.25, 0.25, 0.25, 0), False)
            sa.set_can_sleep(bid, False)
            var sb = scene_from_bytes(scene_to_bytes(sa))
            for _ in range(60):
                sa.step_soft(DT, Vec3(0, -9.8, 0, 0), mu=0.0)
                sb.step_soft(DT, Vec3(0, -9.8, 0, 0), mu=0.0)
            var kname = "mesh" if kind == 0 else "heightfield"
            s.check(
                sa.bset.bodies[1].pos[0] == sb.bset.bodies[1].pos[0] and sa.bset.bodies[1].vel[0] == sb.bset.bodies[1].vel[0],
                kname + " active angle " + String(ang) + " survives save / load (same trajectory after 60 steps)",
            )
    var c0 = _run(1, 2, 0)
    var c1 = _run(1, 2, 1)
    s.check(c0[0] == c1[0] and c0[2] == c1[2], "2-triangle floor: identical with or without flags")
    var a0 = _run(80, 2, 0)
    var a2 = _run(80, 2, 2)
    s.check(a0[0] == a2[0] and a0[1] == a2[1] and a0[2] == a2[2], "all edges active == no flags, bit for bit")

    # ---- heightfields (computed from the grid, set_active_angle) ----
    var hf0 = _run_field(8, -1)
    var hf1 = _run_field(8, 0.0872664626)
    print("  heightfield 0.5 m cells, 8 m/s: vx without flags", hf0[0], " max|vy|", hf0[1], "  with", hf1[0], " max|vy|", hf1[1])
    s.check(abs(hf1[0] - 8) < 1e-3 and hf1[1] < 1e-2, "heightfield with active edges: speed kept within 1e-3, |vy| < 1e-2")
    var hd = _run_field(8, -1)
    var hz = _run_field(8, -1)
    s.check(hd[0] == hz[0] and hd[1] == hz[1], "heightfield without flags: deterministic (default unchanged)")
    var crease = _run_field(4, 0.0872664626, True)
    print("  heightfield with a 0.1 slope along z (crossing x at 4 m/s): final x", crease[2], " vx", crease[0])
    s.check(abs(crease[0] - 4) < 1e-2, "sloped heightfield: coplanar seams on the slope stay inactive")

    _cut_floors(s)
    _flat_landing(s)
    _along_the_border(s)
    s.finish()
