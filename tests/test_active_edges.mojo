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
     and contact points lay up to 0.49 m off the body (`_cut_floors`). A cut
     through a flat floor gives no contact points of its own; a bent one does
     (`_on_a_ridge`).
  5. Boundary: a box sliding along the outside of a sheet's border keeps its
     speed; the corners ahead used to take 3 of 5 m/s (`_along_the_border`).
  6. Boundary: a box landing flat, all gaps equal up to rounding, is held at
     its four corners whatever the cuts under it (`_flat_landing`).
  7. Boundary: a corner exactly on a cut, or 0.1 um to 0.1 mm beside it, up to
     1000 m from the origin, has its contact at the right depth
     (`_on_the_cuts`); so have boxes beside a border, a corner or a vertex of a
     sheet (`_round_the_ends`), and a box in the corner of two walls
     (`_in_the_corner`).
  8. Extreme: a cube with its middle under the surface, and one pressed deep
     into the border of a sheet, are pushed out the short way (`_deep`).
  9. Which edges are cuts, against a search over all pairs of triangles
     (`_cut_flags`), and after a load, a move, new materials (`_flags_stay`).
 10. Complex: planks and cubes slide without friction over hills and waves that
     bend by 1 or 3 degrees between two triangles; the next triangle used to
     take up to 66 % of the energy in one step (`_over_bends`).
 11. Extreme: a corner 1 to 8 cm under the floor, out of reach of the triangle
     above it, is held as deep as it is (`_pressed_through`).
 12. Boundary: a box beside the line between two materials touches its own
     (`_beside_another_material`).
 13. Extreme: boxes that turn by up to 1 rad in the step have a contact at the
     corners that land, where they land (`_landings`).
"""

from geometry.trig import cos, sin
from std.random import random_float64, seed
from harness.runner import Suite
from geometry.vec import Real, Vec3, cross, dot, length, normalize
from geometry.quat import Quat
from geometry.gjk import ConvexPoly
from geometry.gjk_distance import convex_distance
from geometry.mesh_bake import active_edges
from collision.collider_set import ColliderSet, Pose3
from collision.contact_gen import RawContact, _deepest, try_mesh_pair
from collision.hull import HullShape, hull_manifold
from collision.manifold import Approach, Axes3, StepMotion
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
    """A flat rectangle at y = 0 cut into triangles: a 0.25 m grid, 0.5 x 8 m strips, two triangles of 34 m, or a 3 cm
    grid; and its half size."""
    var nx = 16 if kind != 2 else 1
    var nz = 16 if kind == 0 or kind == 3 else 1
    var w = Real(2) if kind == 0 else (Real(4) if kind == 1 else (Real(17) if kind == 2 else Real(0.25)))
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
    the one towards the floor in one piece, the box's own lower face's; worst distance of a contact's point from the floor
    plane and, across its gap, from the box; worst difference of the smallest gap beyond 1 %; boxes whose lowest corner has no
    contact; lower corners that have none; contact points that are at none of the box's corners]."""
    seed(1000 + kind)
    var f = _cut_floor(kind % 3)
    var h = f[2]
    var cs = ColliderSet()
    var mesh = cs.add_trimesh(f[0], f[1]) if kind < 3 else cs.add_heightfield(List[Real](length=17 * 17, fill=0), 17, 17, 0.25, -2, -2)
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
    var between = 0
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
        var cd = convex_distance(poly.points.items(), 0, rect.points.items(), 0)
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
                var at_corner = False
                for x in [Real(-1), Real(1)]:
                    for y in [Real(-1), Real(1)]:
                        for z in [Real(-1), Real(1)]:
                            var d = c + ax[0] * (half[0] * x) + ax[1] * (half[1] * y) + ax[2] * (half[2] * z) - p - m.normal * m.depths[g]
                            at_corner = at_corner or length(d) < Real(2e-3)
                between += Int(not at_corner)
            if not down and not like:
                turned += 1
        var want = -cd.dist if not cd.overlap else reach[1] - c[1]
        var flat = want
        if whole.hit:
            for g in range(whole.count):
                flat = whole.depths[g] if g == 0 else max(flat, whole.depths[g])
        if want < -MARGIN * 0.95:
            continue
        # a face within 5 degrees of the shortest way gives a gap up to 1 % longer
        gap = max(gap, max(best - max(want, flat), min(want, flat) - best) - 0.01 * abs(want))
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
                if not seen:
                    missing += 1
                if p[1] < lowest:
                    lowest = p[1]
                    lowest_seen = seen
        if not lowest_seen:
            low += 1
    return [Float64(n), Float64(turned), Float64(off), Float64(gap), Float64(low), Float64(missing), Float64(between)]


def _cut_floors(mut s: Suite) raises:
    var names: List[String] = ["0.25 m grid", "0.5 x 8 m strips", "two triangles of 34 m", "heightfield of 0.25 m"]
    for edge in [False, True]:
        for kind in range(4):
            for reduce in [False, True]:
                var r = _case_cut_floor(kind, reduce, edge)
                var what = names[kind] + (", over the border" if edge else "") + (", reduced" if reduce else "")
                s.check(r[0] >= 300, what + ": there are contacts")
                s.eqi(Int(r[1]), 0, what + ": no contact has the normal of a cut")
                # contacts whose normals agree to 1.8 degrees share one when reduced
                s.check(r[2] < (3e-3 if reduce else 1e-4), what + ": every contact joins the floor and the box across the gap it gives")
                s.check(r[3] < 1e-4, what + ": the smallest gap is the one to the floor in one piece (1 % and 0.1 mm)")
                if not edge:  # over the border the floor's own corners take their places
                    s.eqi(Int(r[4]), 0, what + ": the box's lowest corner has its contact")
                    s.eqi(Int(r[5]), 0, what + ": so has every other corner of its lower side")
                    s.eqi(Int(r[6]), 0, what + ": and there is no contact point between the corners")


# --------------------------------------------------------------- WHICH EDGES ARE CUTS
comptime V64 = SIMD[DType.float64, 4]


def _cross64(a: V64, b: V64) -> V64:
    return V64(a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0], 0)


def _dot64(a: V64, b: V64) -> Float64:
    return (a * b).reduce_add()


def _cuts_by_search(tris: List[Array[Vec3, 3]], material: List[Int]) -> List[Int]:
    """`TriMesh.flat` of every triangle, found by comparing each with all the others in Float64."""
    var n = len(tris)
    var out = List[Int](length=n, fill=0)
    for t in range(n):
        for k in range(3):
            var a = tris[t][k].cast[DType.float64]()
            var b = tris[t][(k + 1) % 3].cast[DType.float64]()
            var c = tris[t][(k + 2) % 3].cast[DType.float64]()
            var along = (b - a) / _dot64(b - a, b - a) ** 0.5
            var up = _cross64(along, c - a)
            up = up / _dot64(up, up) ** 0.5
            for o in range(n):
                var shared = 0
                var far = a
                for p in tris[o]:
                    if p == tris[t][k] or p == tris[t][(k + 1) % 3]:
                        shared += 1
                    else:
                        far = p.cast[DType.float64]()
                if o == t or shared != 2 or material[o] != material[t]:
                    continue
                var off = abs(_dot64(far - a, up))  # from this triangle's plane
                var beyond = -_dot64(far - a, _cross64(up, along))  # from the shared edge, away from this triangle
                if beyond > 0 and (off <= 1e-5 or off <= 2e-4 * beyond):
                    out[t] |= 1 << k
    return out^


def _cut_flags(mut s: Suite) raises:
    """60 random heightfields and the meshes with the same triangles: flat pieces, slopes, corners off by 2 micrometres
    (still flat) or 2 to 4 cm (not), patches of two materials. Which edges are active and which are cuts must be the
    same for both, and what a search over all triangles finds."""
    seed(1912)
    var wrong_active = 0
    var wrong_field = 0
    var wrong_mesh = 0
    var by_count = List[Int](length=4, fill=0)  # triangles with so many cuts
    var total = 0
    for f in range(60):
        var nx = 2 + Int(_rnd(0, 8.99))
        var nz = 2 + Int(_rnd(0, 8.99))
        var cell = _rnd(0.2, 1.5)
        var slope = Vec3(_rnd(-1, 1), 0, _rnd(-1, 1), 0) * Real(f % 3) * 0.3
        var rough = max(_rnd(-0.1, 0.2), 0)
        var h = List[Real]()
        for iz in range(nz):
            for ix in range(nx):
                var y = slope[0] * Real(ix) * cell + slope[2] * Real(iz) * cell
                var kind = _rnd(0, 1)
                if kind < rough:
                    y += _rnd(0.02, 0.04) * (Real(1) if _rnd(-1, 1) > 0 else Real(-1))
                elif kind < 0.6:
                    y += _rnd(-2e-6, 2e-6)
                h.append(y)
        var cs = ColliderSet()
        var field = cs.add_heightfield(h, nx, nz, cell, -1, 2)
        var same = cs.fields[0].to_trimesh()
        var mesh = cs.add_trimesh(same.v, same.idx)
        var n = same.ntri()
        var material = List[Int](length=n, fill=0)
        if f % 2 == 1:
            var line = _rnd(0, Real(nx - 1))
            for t in range(n):
                material[t] = Int(Real((t // 2) % (nx - 1)) + Real(t % 2) * 0.5 > line)
            cs.set_materials(field, material)
            cs.set_materials(mesh, material)
        if f % 5 == 4:  # by default 5 degrees
            cs.set_active_angle(field, 0.02)
            cs.set_active_angle(mesh, 0.02)
        var tris = List[Array[Vec3, 3]]()
        for t in range(n):
            var p = cs.mesh_tri(mesh, t)
            tris.append([p.points[0], p.points[1], p.points[2]])
        var want = _cuts_by_search(tris, material)
        for t in range(n):
            wrong_active += Int(cs.fields[0].active(t) != cs.meshes[0].active[t])
            wrong_field += Int(Int(cs.fields[0].flat(t)) != want[t])
            wrong_mesh += Int(Int(cs.meshes[0].flat[t]) != want[t])
            by_count[(want[t] & 1) + ((want[t] >> 1) & 1) + (want[t] >> 2)] += 1
            total += 1
    print("  cuts in 60 heightfields:", total, "triangles, 0, 1, 2, 3 of their edges a cut", by_count[0], by_count[1], by_count[2], by_count[3])
    s.check(min(min(by_count[0], by_count[1]), min(by_count[2], by_count[3])) > 100, "the fields have triangles of every kind")
    s.eqi(wrong_active, 0, "a heightfield and its mesh have the same active edges")
    s.eqi(wrong_field, 0, "a heightfield finds the cuts the search finds")
    s.eqi(wrong_mesh, 0, "so does a mesh")


def _flags_stay(mut s: Suite) raises:
    """What the narrow phase asks for (`mesh_flat`) stays with a mesh of two materials that is moved, seen from another
    origin or saved and loaded; an edge the caller marks as active is no cut any more."""
    var f = _cut_floor(0)
    var sc = ContactScene6[QuatBody6]()
    var id = sc.add_trimesh(QuatBody6.at_rest(Vec3(0, 0, 0, 0), Inertia3.box(1, 1, 1, 1)), f[0], f[1])
    var n = len(f[1]) // 3
    var material = List[Int]()
    for t in range(n):
        material.append(Int(t % 32 < 10))
    sc.set_triangle_materials(id, material)
    var before = List[UInt8]()
    var inside = -1
    for t in range(n):
        before.append(sc.colliders.mesh_flat(0, t))
        if before[t] == 7:
            inside = t
    s.check(inside >= 0 and before[0] != 7, "a cut floor has triangles inside it and at its border")
    var loaded = scene_from_bytes(scene_to_bytes(sc))
    sc.shift_origin(Vec3(3.1, 0.7, -2.3, 0))
    var moved = ColliderSet()
    var at = moved.add_trimesh(f[0], f[1])
    moved.set_materials(at, material)
    var q = Quat.from_axis_angle(normalize(Vec3(1, 2, 3, 0)), 0.8)
    var v = List[Real]()
    for k in range(len(f[0]) // 3):
        var p = q.rotate(Vec3(f[0][3 * k], f[0][3 * k + 1], f[0][3 * k + 2], 0)) + Vec3(5, 6, 7, 0)
        for a in range(3):
            v.append(p[a])
    moved.move_trimesh(at, v)
    var lost: List[Int] = [0, 0, 0]
    for t in range(n):
        lost[0] += Int(loaded.colliders.mesh_flat(0, t) != before[t])
        lost[1] += Int(sc.colliders.mesh_flat(0, t) != before[t])
        lost[2] += Int(moved.mesh_flat(at, t) != before[t])
    s.eqi(lost[0], 0, "a loaded mesh has the same cuts")
    s.eqi(lost[1], 0, "so has a mesh seen from another origin")
    s.eqi(lost[2], 0, "so has a mesh that was moved and turned")
    var edges = List[UInt8](length=n, fill=0)
    edges[inside] = 2
    moved.meshes[0].set_active_edges(edges)
    s.eqi(Int(moved.mesh_flat(at, inside)), 7 - 2, "an edge marked active is no cut")
    # what an editor puts back (17.43): the cuts follow the materials
    var was = sc.colliders.surface(0)
    sc.set_triangle_materials(id, List[Int](length=n, fill=0))
    var changed = 0
    for t in range(n):
        changed += Int(sc.colliders.mesh_flat(0, t) != before[t])
    s.check(changed > 0, "one material for the whole mesh: the line between the two was no cut and is one now")
    sc.colliders.set_surface(0, was)
    changed = 0
    for t in range(n):
        changed += Int(sc.colliders.mesh_flat(0, t) != before[t])
    s.eqi(changed, 0, "two materials put back: so are the cuts")
    # cells of 1 cm that meet at 8e-4 rad, 0.008 mm: a cut, unless edges are active from less than that
    var fall = Real(-8e-6)
    var bent = ColliderSet()
    var field = bent.add_heightfield([fall, 0, 0, fall, 0, 0], 3, 2, 0.01, 0, 0)
    var cuts = bent.mesh_flat(field, 1)
    s.eqi(Int(cuts), 3, "a field that bends by 0.008 mm is flat there")
    bent.set_active_angle(field, 0)
    s.check(bent.mesh_flat(field, 1) < cuts, "and is not when every bend is active")
    # a sheet folded back onto itself ends at the fold, also when the caller says that none of its edges is active
    var fold = ColliderSet()
    var sheet: List[Real] = [0, 0, 0, 1, 0, 0, 0.5, 0, 1, 0.4, 0, 0.8]
    for active in [List[UInt8](), List[UInt8](length=2, fill=0)]:
        var at2 = fold.add_trimesh(sheet, [0, 1, 2, 1, 0, 3], active=active)
        s.eqi(Int(fold.mesh_flat(at2, 0)) + Int(fold.mesh_flat(at2, 1)), 0, "a fold is no cut")


# --------------------------------------------------------------- RIDGE
def _on_a_ridge(mut s: Suite) raises:
    """A plate of 1 x 1 m across the ridge between two halves of a floor, as deep in it as 0.1 mm. The seam bends, so
    it is no cut: the plate lies on it, its corners are in the air."""
    for bend in [Real(0.002), Real(0.02), Real(0.08)]:  # rad; from 5 degrees = 0.087 the edge is active
        for field in [False, True]:
            for turn in [Real(0), Real(0.5)]:
                var fall = -bend / 2 * 4
                var cs = ColliderSet()
                var mesh: Int
                if field:
                    mesh = cs.add_heightfield([fall, 0, fall, fall, 0, fall, fall, 0, fall], 3, 3, 4, -4, -4)
                else:
                    mesh = cs.add_trimesh(
                        [-4, fall, -4, 0, 0, -4, 4, fall, -4, -4, fall, 4, 0, 0, 4, 4, fall, 4],
                        [0, 3, 1, 1, 3, 4, 1, 4, 2, 2, 4, 5],
                    )
                var half = Vec3(0.5, 0.05, 0.5, 0)
                var at = cs.add(half)
                var q = Quat.from_axis_angle(Vec3(0, 1, 0, 0), turn)
                var ax: Axes3 = [q.rotate(Vec3(1, 0, 0, 0)), Vec3(0, 1, 0, 0), q.rotate(Vec3(0, 0, 1, 0))]
                var out = ScratchList[RawContact]()
                try_mesh_pair(
                    cs, mesh, at, Pose3(Vec3(0, 0, 0, 0), Axes3(fill=Vec3(0, 0, 0, 0))), Pose3(Vec3(0, 0.0499, 0, 0), ax.copy()), 0.02, out
                )
                var lo = Real(1)
                var hi = Real(-1)
                var upright = Real(1)
                for i in range(len(out)):
                    ref m = out[i].m
                    if m.depths[_deepest(m)] > 0:
                        upright = min(upright, -m.normal[1])
                    for g in range(m.count):
                        if m.depths[g] > 0 and abs(m.points[g][0]) < Real(1e-3):
                            lo = min(lo, m.points[g][2])
                            hi = max(hi, m.points[g][2])
                var what = String(t"a plate across a ridge of {bend} rad, turned by {turn}, ") + ("heightfield" if field else "mesh")
                s.check(hi - lo > Real(0.98), what + ": it lies on the ridge from one side to the other")
                s.check(bend > 0.05 or upright > Real(0.999999), what + ": and is held up square to itself, not to either slope")


# --------------------------------------------------------------- IN A CORNER
def _in_the_corner(mut s: Suite) raises:
    """A box on a floor in front of a wall, both cut into 0.25 m squares, turned by 45 degrees so that one lower corner
    stands exactly on a vertex where floor and wall meet. The wall's edges lead up from there, but the floor holds the
    box there as well as at its other three corners."""
    var v = List[Real]()
    var ix = List[Int]()
    for j in range(17):
        for i in range(17):
            v.append(Real(-2) + Real(0.25) * Real(min(i, 8)))
            v.append(Real(0.25) * Real(max(i - 8, 0)))
            v.append(Real(-2) + Real(0.25) * Real(j))
    for j in range(16):
        for i in range(16):
            var o = j * 17 + i
            for k in [o, o + 17, o + 18, o, o + 18, o + 1]:
                ix.append(k)
    var cs = ColliderSet()
    var mesh = cs.add_trimesh(v, ix)
    var at = cs.add(Vec3(0.25, 0.25, 0.25, 0))
    var h = Real(0.5) ** 0.5
    var ax: Axes3 = [Vec3(h, 0, -h, 0), Vec3(0, 1, 0, 0), Vec3(h, 0, h, 0)]
    for reduce in [False, True]:
        cs.reduce_mesh = reduce
        for gap in [Real(-0.001), 0, 0.005]:
            var c = Vec3(-h / 2, 0.25 + gap, 0, 0)
            var out = ScratchList[RawContact]()
            try_mesh_pair(cs, mesh, at, Pose3(Vec3(0, 0, 0, 0), Axes3(fill=Vec3(0, 0, 0, 0))), Pose3(c, ax.copy()), 0.02, out)
            var held = 0
            var wall = 0
            for x in [Real(-1), Real(1)]:
                for z in [Real(-1), Real(1)]:
                    var p = c + ax[0] * (Real(0.25) * x) + ax[2] * (Real(0.25) * z)
                    p[1] = 0
                    var seen = False
                    for i in range(len(out)):
                        ref m = out[i].m
                        for g in range(m.count):
                            seen = seen or (m.normal[1] < Real(-0.9999) and length(m.points[g] - p) < Real(1e-3) and abs(m.depths[g] + gap) < Real(1e-4))
                    held += Int(seen)
            for i in range(len(out)):
                wall += Int(out[i].m.normal[0] > 0.9999)
            var what = "a box in a corner, " + String(gap * 1000) + " mm above the floor" + (", reduced" if reduce else "")
            s.eqi(held, 4, what + ": the floor holds it at its four corners")
            s.check(wall > 0, what + ": and the wall is in contact too")
    # a needle that leans away from the wall, its tip on such a vertex of a floor of two triangles: that point is all the
    # floor has of it
    mesh = cs.add_trimesh([-2, 0, 0, 0, 0, 0, -2, 0, 2, 0, 0, 2, 0, 2, 0, 0, 2, 2], [0, 2, 1, 1, 2, 3, 1, 3, 5, 1, 5, 4])
    var tip = cs.add_hull([0, -0.5, 0, 0.02, 0.5, 0.01, -0.02, 0.5, 0.01, 0, 0.5, -0.02])
    var lean = Quat.from_axis_angle(Vec3(0, 0, 1, 0), 0.3)
    ax = [lean.rotate(Vec3(1, 0, 0, 0)), lean.rotate(Vec3(0, 1, 0, 0)), Vec3(0, 0, 1, 0)]
    for gap in [Real(-0.001), 0, 0.005]:
        var c = ax[1] * 0.5 + Vec3(0, gap, 0, 0)
        var out = ScratchList[RawContact]()
        try_mesh_pair(cs, mesh, tip, Pose3(Vec3(0, 0, 0, 0), Axes3(fill=Vec3(0, 0, 0, 0))), Pose3(c, ax.copy()), 0.02, out)
        var seen = False
        for i in range(len(out)):
            ref m = out[i].m
            for g in range(m.count):
                seen = seen or (m.normal[1] < Real(-0.9999) and length(m.points[g]) < Real(1e-3) and abs(m.depths[g] + gap) < Real(1e-4))
        s.check(seen, "a needle on its tip at the foot of a wall, " + String(gap * 1000) + " mm above the floor: held there")


# --------------------------------------------------------------- THE LOWEST CORNER ON A CUT
def _on_a_cut(kind: Int, origin: Real, gap: Real) raises -> List[Int]:
    """Hulls in any attitude `gap` above a floor cut into 0.25 m squares (kind 0 a mesh, 1 a heightfield, 2 a mesh that
    falls off by 0.1 mm per metre to both sides of a cut) or into 3 cm squares (3 a mesh, 4 a heightfield), all of it
    `origin` from the origin: every third is a needle of 1 x 0.02 m on its tip. The lowest corner is over a cut or a
    crossing of cuts, exactly or up to 0.1 mm beside it. [hulls, those without a contact point below that corner and as
    far from it as the floor]."""
    seed(170 + kind)
    var w = Real(0.25) if kind < 3 else Real(0.03)
    var bend = Real(1e-4) if kind == 2 else Real(0)
    var cs = ColliderSet()
    var mesh: Int
    if kind == 1 or kind == 4:
        mesh = cs.add_heightfield(List[Real](length=17 * 17, fill=0), 17, 17, w, origin - 8 * w, origin - 8 * w)
    else:
        var v = List[Real]()
        var ix = List[Int]()
        for j in range(17):
            for i in range(17):
                var x = Real(i) * w - 8 * w
                v.append(origin + x); v.append(-bend * abs(x)); v.append(origin + Real(j) * w - 8 * w)
        for j in range(16):
            for i in range(16):
                var a = j * 17 + i
                for k in [a, a + 17, a + 1, a + 1, a + 17, a + 18]:
                    ix.append(k)
        mesh = cs.add_trimesh(v, ix)
    var margin = max(gap * 2, 0.02)
    var beside: List[Real] = [0, 1e-7, -1e-7, 1e-6, -1e-6, 1e-5, -1e-5, 1e-4, -1e-4]
    var out: List[Int] = [0, 0]
    for k in range(270 if gap < 0.1 else 27):
        var v = List[Real]()
        if k % 3 == 0:
            v = [0, -0.5, 0, 0.01, 0.5, 0.006, -0.01, 0.5, 0.006, 0, 0.5, -0.01]
        else:
            for _ in range(15 + 3 * (k % 10)):
                v.append(_rnd(-0.4, 0.4))
        var at = cs.add_hull(v^)
        var q = Quat.from_axis_angle(
            normalize(Vec3(_rnd(-1, 1), _rnd(-1, 1), _rnd(-1, 1) + 1e-3, 0)), _rnd(0, 0.02) if k % 3 == 0 else _rnd(0, 3.14)
        )
        var ax: Axes3 = [q.rotate(Vec3(1, 0, 0, 0)), q.rotate(Vec3(0, 1, 0, 0)), q.rotate(Vec3(0, 0, 1, 0))]
        var low = Vec3(0, 1, 0, 0)
        for p in cs.hulls[cs.hull_id[at]].world(Vec3(0, 0, 0, 0), ax[0], ax[1], ax[2]).points.items():
            if p[1] < low[1]:
                low = p
        var foot = Vec3(origin + beside[k % 9], 0, origin + w * Real(k % 5) - (0 if k % 2 == 0 else _rnd(0, w)), 0)
        var c = foot + Vec3(0, gap, 0, 0) - low
        foot = c + low  # as far as Float32 has it
        foot[1] = 0
        var found = ScratchList[RawContact]()
        try_mesh_pair(cs, mesh, at, Pose3(Vec3(0, 0, 0, 0), Axes3(fill=Vec3(0, 0, 0, 0))), Pose3(c, ax.copy()), margin, found)
        var seen = False
        for i in range(len(found)):
            ref m = found[i].m
            for g in range(m.count):
                var near = Real(2e-4) + Real(4e-7) * origin
                seen = seen or (length(m.points[g] - foot) < near and abs(m.depths[g] + gap) < near and m.normal[1] < -0.9999)
        out[0] += 1
        out[1] += Int(not seen)
    return out^


def _on_the_cuts(mut s: Suite) raises:
    var names: List[String] = ["a grid", "a height field", "a grid that bends by 2e-4 rad", "a 3 cm grid", "a height field of 3 cm"]
    for kind in range(5):
        for origin in [Real(0), 100, 1000]:
            for gap in [Real(-0.001), 0.001, 0.5]:
                var c = _on_a_cut(kind, origin, gap)
                var what = "hulls " + String(gap * 1000) + " mm above " + names[kind] + ", " + String(origin) + " m from the origin"
                s.eqi(c[1], 0, what + ": the lowest corner, over a cut, has its contact")


# --------------------------------------------------------------- PRESSED IN DEEP
def _deep(mut s: Suite) raises:
    """A 1 m cube 0.6 m deep in the ground, its middle below the surface. A height field is solid below and holds it at
    its lower corners; a mesh is a sheet, from behind which it is pushed down again, at the upper ones. And one beside
    the border of a mesh, over it by less than it is above or below: sideways is the way out, and no triangle under the
    one or over the other of its sides pushes it up or down."""
    var f = _cut_floor(0)
    for field in [False, True]:
        var cs = ColliderSet()
        var mesh = cs.add_heightfield(List[Real](length=17 * 17, fill=0), 17, 17, 0.25, -2, -2) if field else cs.add_trimesh(f[0], f[1])
        cs.reduce_mesh = True
        var at = cs.add(Vec3(0.5, 0.5, 0.5, 0))
        var c = Vec3(0.07, -0.1, 0.03, 0)
        var ax: Axes3 = [Vec3(1, 0, 0, 0), Vec3(0, 1, 0, 0), Vec3(0, 0, 1, 0)]
        var found = ScratchList[RawContact]()
        try_mesh_pair(cs, mesh, at, Pose3(Vec3(0, 0, 0, 0), Axes3(fill=Vec3(0, 0, 0, 0))), Pose3(c, ax.copy()), 0.02, found)
        var held = 0
        var want = Real(0.6) if field else Real(0.4)
        for i in range(len(found)):
            ref m = found[i].m
            for g in range(m.count):
                held += Int(abs(m.normal[1] - (Real(-1) if field else Real(1))) < 1e-4 and abs(m.depths[g] - want) < 1e-4)
        s.eqi(held, 4, "a cube with its middle under " + ("a height field: held at its lower corners" if field else "a mesh: held at its upper corners"))
    var cs = ColliderSet()
    var mesh = cs.add_trimesh(f[0], f[1])
    var at = cs.add(Vec3(0.5, 0.5, 0.5, 0))
    seed(31)
    var otherwise = 0
    var wrong = 0
    for k in range(400):
        cs.reduce_mesh = k % 2 == 1
        var q = Quat.from_axis_angle(Vec3(0, 1, 0, 0), _rnd(-0.1, 0.1))
        var ax: Axes3 = [q.rotate(Vec3(1, 0, 0, 0)), Vec3(0, 1, 0, 0), q.rotate(Vec3(0, 0, 1, 0))]
        var over = _rnd(0.02, 0.4)  # so far over the border at its farthest corner
        var y = _rnd(-1, 1) * (0.45 - over)
        var c = Vec3(2 + 0.5 * (abs(ax[0][0]) + abs(ax[2][0])) - over, y, _rnd(-1, 1), 0)
        var found = ScratchList[RawContact]()
        try_mesh_pair(cs, mesh, at, Pose3(Vec3(0, 0, 0, 0), Axes3(fill=Vec3(0, 0, 0, 0))), Pose3(c, ax.copy()), 0.02, found)
        var side = Real(-1)
        for i in range(len(found)):
            ref m = found[i].m
            for g in range(m.count):
                if m.normal[0] > -0.99:
                    otherwise += Int(m.depths[g] > 1e-3)
                else:
                    side = max(side, m.depths[g])
        # (the triangles under its end say nothing: past them it is not as far as sideways)
        wrong += Int(side > over * 1.01 + 1e-4 or side < over * 0.99 - (over + 0.25) * abs(ax[2][0]) - 1e-4)
    s.eqi(otherwise, 0, "a cube over the border of a sheet by less than it is above or below it: no other way out than sideways")
    s.eqi(wrong, 0, "and that is as long as the cube is over the border")


# --------------------------------------------------------------- PRESSED THROUGH
def _pressed_through(mut s: Suite) raises:
    """400 thin plates per floor that stand 20 to 70 degrees steep, the lowest corner 1 to 8 cm under it: out of reach of
    the triangle above that corner, which the plate does not touch any more. The contact has the corner all the same,
    as deep as it is. (Every triangle of the 3 cm strips has a side where the floor ends.)"""
    var names: List[String] = ["a 0.25 m grid", "a 3 cm grid", "strips of 3 cm", "a height field of 0.25 m", "a height field of 5 cm"]
    for kind in range(5):
        seed(404)
        var cs = ColliderSet()
        var mesh: Int
        if kind < 2:
            var f = _cut_floor(3 * kind)
            mesh = cs.add_trimesh(f[0], f[1])
        elif kind == 2:
            var v = List[Real]()
            var ix = List[Int]()
            for i in range(35):
                for z in [Real(-1), Real(1)]:
                    v.append(Real(i - 17) * 0.03); v.append(0); v.append(z)
                if i < 34:
                    for k in [2 * i, 2 * i + 1, 2 * i + 2, 2 * i + 2, 2 * i + 1, 2 * i + 3]:
                        ix.append(k)
            mesh = cs.add_trimesh(v, ix)
        else:
            var w = Real(0.25) if kind == 3 else Real(0.05)
            mesh = cs.add_heightfield(List[Real](length=17 * 17, fill=0), 17, 17, w, -8 * w, -8 * w)
        cs.reduce_mesh = True
        var lost = 0
        var n = 0
        while n < 400:
            var half = Vec3(_rnd(0.1, 0.4), _rnd(0.002, 0.02), _rnd(0.1, 0.4), 0)
            var tip = _rnd(0, 6.28)
            var q = (
                Quat.from_axis_angle(Vec3(cos(tip), 0, sin(tip), 0), _rnd(0.35, 1.22)) * Quat.from_axis_angle(Vec3(0, 1, 0, 0), _rnd(0, 6.28))
            ).normalized()
            var ax: Axes3 = [q.rotate(Vec3(1, 0, 0, 0)), q.rotate(Vec3(0, 1, 0, 0)), q.rotate(Vec3(0, 0, 1, 0))]
            var low = Vec3(0, 0, 0, 0)
            for i in range(3):
                low -= ax[i] * (half[i] if ax[i][1] > 0 else -half[i])
            var deep = _rnd(0.01, 0.08)
            var corner = Vec3(_rnd(-0.1, 0.1), -deep, _rnd(-0.1, 0.1), 0)
            var through = corner - low * (deep / -low[1])  # on the way from its middle to the corner
            if -low[1] < 1.5 * deep or max(abs(through[0]), abs(through[2])) > 0.24:
                continue  # its middle is hardly over the floor, or it reaches round the end of the smallest
            n += 1
            var at = cs.add(half)
            var found = ScratchList[RawContact]()
            try_mesh_pair(cs, mesh, at, Pose3(Vec3(0, 0, 0, 0), Axes3(fill=Vec3(0, 0, 0, 0))), Pose3(corner - low, ax.copy()), 0.02, found)
            var held = False
            for i in range(len(found)):
                ref m = found[i].m
                for g in range(m.count):
                    held = held or (m.normal[1] < -0.9999 and abs(m.depths[g] - deep) < 1e-4 and length(m.points[g] - m.normal * -deep - corner) < 1e-3)
            lost += Int(not held)
        s.eqi(lost, 0, "thin plates with a corner 1 .. 8 cm under " + names[kind] + ": held at that corner, as deep as it is")


# --------------------------------------------------------------- BESIDE ANOTHER MATERIAL
def _beside_another_material(mut s: Suite) raises:
    """A box beside the line between two materials, 0.2 to 19 mm from it and up to 5 mm above or 1 mm in the floor: only
    the one it stands on is in contact with it."""
    for field in [False, True]:
        for bend in [Real(0), 0.02]:  # rad, along the line
            seed(505)
            var cs = ColliderSet()
            var mesh: Int
            var h = List[Real]()
            var v = List[Real]()
            var ix = List[Int]()
            for j in range(17):
                for i in range(17):
                    var y = bend * Real(max(i - 8, 0)) * 0.25
                    h.append(y)
                    v.append(Real(i) * 0.25 - 2); v.append(y); v.append(Real(j) * 0.25 - 2)
                    if i < 16 and j < 16:
                        var a = j * 17 + i
                        for k in [a, a + 17, a + 1, a + 1, a + 17, a + 18]:
                            ix.append(k)
            mesh = cs.add_heightfield(h, 17, 17, 0.25, -2, -2) if field else cs.add_trimesh(v, ix)
            var ids = List[Int]()
            for t in range(512):
                ids.append(Int(t % 32 >= 16))
            cs.set_materials(mesh, ids)
            var other = 0
            var lost = 0
            for k in range(400):
                cs.reduce_mesh = k % 2 == 1
                var half = Vec3(_rnd(0.05, 0.5), _rnd(0.05, 0.3), _rnd(0.05, 0.5), 0)
                var at = cs.add(half)
                var c = Vec3(-half[0] - _rnd(0.0002, 0.019), half[1] + _rnd(-0.001, 0.005), _rnd(-1, 1), 0)
                var ax: Axes3 = [Vec3(1, 0, 0, 0), Vec3(0, 1, 0, 0), Vec3(0, 0, 1, 0)]
                var found = ScratchList[RawContact]()
                try_mesh_pair(cs, mesh, at, Pose3(Vec3(0, 0, 0, 0), Axes3(fill=Vec3(0, 0, 0, 0))), Pose3(c, ax^), 0.02, found)
                var on = 0
                for i in range(len(found)):
                    if cs.material(mesh, found[i].feat) == 0:
                        on += found[i].m.count
                    else:
                        other += 1
                lost += Int(on < 4)
            var what = String(t"boxes 0.2 .. 19 mm beside another material, the floor bends by {bend} rad there, ") + ("height field" if field else "mesh")
            s.eqi(other, 0, what + ": no contact with that")
            s.eqi(lost, 0, what + ": four with their own")


# --------------------------------------------------------------- LANDS TURNING
def _landing_floor(mut cs: ColliderSet, kind: Int) raises -> Tuple[Int, Real, Int]:
    """[the floor, its half size, cells along a side]: 0 two triangles of 4 m, 1 a 10 cm grid, 2 the same as a height
    field, 3 a 10 cm grid of 1 x 1 m, 4 a bowl of 4 m that bends by 3 degrees every 10 cm."""
    var cells = 1 if kind == 0 else (10 if kind == 3 else 40)
    var w = Real(0.5) if kind == 3 else Real(2)
    var bend = Real(0.26) if kind == 4 else Real(0)
    var h = List[Real]()
    var v = List[Real]()
    var ix = List[Int]()
    for j in range(cells + 1):
        for i in range(cells + 1):
            var x = -w + 2 * w * Real(i) / Real(cells)
            var z = -w + 2 * w * Real(j) / Real(cells)
            h.append(bend * (x * x + z * z))
            v.append(x); v.append(h[len(h) - 1]); v.append(z)
            if i < cells and j < cells:
                var a = j * (cells + 1) + i
                for k in [a, a + cells + 1, a + 1, a + 1, a + cells + 1, a + cells + 2]:
                    ix.append(k)
    var at = cs.add_heightfield(h, cells + 1, cells + 1, 0.1, -w, -w) if kind == 2 else cs.add_trimesh(v, ix)
    return (at, w, cells)


def _lands_turning(kind: Int) raises -> List[Int]:
    """1000 boxes and plates that turn by up to 1 rad in the step and come down on a floor (`_landing_floor`). [those
    that land on it first with a corner, those of them without a contact there, corners that land after the first and
    not behind it, those of them without a contact, contacts at a corner behind the first]. A corner is behind another
    that is below it by more than 45 degrees when the first one lands; those within 5 degrees of that do not count."""
    seed(606)
    var cs = ColliderSet()
    var f = _landing_floor(cs, kind)
    cs.reduce_mesh = True
    var out: List[Int] = [0, 0, 0, 0, 0]
    for _ in range(1000):
        var half = Vec3(_rnd(0.05, 0.4), _rnd(0.01, 0.2), _rnd(0.05, 0.4), 0)
        var q = Quat.from_axis_angle(normalize(Vec3(_rnd(-1, 1), _rnd(-1, 1), _rnd(-1, 1) + 1e-3, 0)), _rnd(0, 3.14))
        var ax: Axes3 = [q.rotate(Vec3(1, 0, 0, 0)), q.rotate(Vec3(0, 1, 0, 0)), q.rotate(Vec3(0, 0, 1, 0))]
        var corners = List[Vec3]()
        for i in range(8):
            corners.append(
                ax[0] * (half[0] if i & 1 == 1 else -half[0]) + ax[1] * (half[1] if i & 2 == 2 else -half[1])
                + ax[2] * (half[2] if i & 4 == 4 else -half[2])
            )
        var c = Vec3(_rnd(-0.8, 0.8), 0, _rnd(-0.8, 0.8), 0)
        var low = Real(-1e9)
        for i in range(8):
            var d = c + corners[i]
            low = max(low, _height(kind, d[0], d[2]) - d[1])
        c[1] = low + _rnd(0, 0.1)
        for i in range(8):
            corners[i] += c
        var move = Approach(StepMotion(
            c, Vec3(_rnd(-0.2, 0.2), _rnd(-0.3, 0), _rnd(-0.2, 0.2), 0),
            normalize(Vec3(_rnd(-1, 1), _rnd(-1, 1), _rnd(-1, 1) + 1e-3, 0)) * _rnd(0, 1),
        ))
        var first = -1
        var when = Real(0)
        for u in range(1001):
            when = Real(u) / 1000
            var lowest = Real(0)
            for i in range(8):
                var d = move.after(corners[i], when)
                var gap = d[1] - _height(kind, d[0], d[2])
                if gap < lowest:
                    lowest = gap
                    first = i
            if first >= 0:
                break
        if first < 0:
            continue
        var down = move.after(corners[first], when)
        var last = move.after(corners[first], 1)
        if max(abs(down[0]), abs(down[2])) > f[1] - 0.002 or last[1] - _height(kind, last[0], last[2]) > -0.001:
            continue  # it lands beside the floor, or comes up again
        out[0] += 1
        var at = cs.add(half)
        var found = ScratchList[RawContact]()
        var margin = Real(0.02) + length(move.own.disp) + length(move.own.rot) * length(half)
        try_mesh_pair(cs, at, f[0], Pose3(c, ax.copy()), Pose3(Vec3(0, 0, 0, 0), Axes3(fill=Vec3(0, 0, 0, 0))), margin, found, 0.02, move, True)
        var held = List[Bool](length=8, fill=False)
        # a corner still beside the small floor comes near its border, and in the bowl a corner of the triangle it
        # lands on may be as deep
        var near = Real(0.04) if kind > 2 else Real(0.001)
        for i in range(len(found)):
            ref m = found[i].m
            if m.normal[1] > (Real(-0.7) if kind > 2 else Real(-0.9999)):
                continue
            for g in range(m.count):
                for k in range(8):
                    held[k] = held[k] or length(m.points[g] + m.normal * m.depths[g] - corners[k]) < near
        out[1] += Int(not held[first])
        if kind > 2:
            continue
        var need = List[Int]()
        for i in range(8):
            var p = move.after(corners[i], when)
            var behind = Real(-1)  # the most another corner is below it, seen from there: the sine of the angle
            for k in range(8):
                var e = p - move.after(corners[k], when)
                if k != i:
                    behind = max(behind, e[1] / length(e))
            out[4] += Int(held[i] and behind > 0.766 and i != first)
            if move.after(corners[i], 1)[1] < Real(-0.001) and behind < 0.643 and i != first:
                need.append(i)
        if len(need) < 4:
            out[2] += len(need)
            for i in need:
                out[3] += Int(not held[i])
    return out^


def _landings(mut s: Suite) raises:
    var names: List[String] = ["two triangles", "a 10 cm grid", "a height field of 10 cm", "a 1 x 1 m grid", "a bowl"]
    for kind in range(5):
        var r = _lands_turning(kind)
        print("  landing turning on", names[kind], ":", r[0], "boxes,", r[1], "without a contact where they land;", r[2], "more corners,", r[3], "without one;", r[4], "contacts behind")
        # over the border of the small one there are more than four points to choose from: 4 of 310 choose others
        s.check(r[0] > 200 and r[1] <= (6 if kind == 3 else 0), "boxes that land turning on " + names[kind] + ": in contact with the corner that lands first")
        if kind < 3:
            s.eqi(r[3], 0, "boxes that land turning on " + names[kind] + ": and with those that land after it")
            s.eqi(r[4], 0, "boxes that land turning on " + names[kind] + ": and with none behind it")


def _height(kind: Int, x: Real, z: Real) -> Real:
    """The height of `_landing_floor` at (`x`, `z`): the bowl is flat between the corners of its triangles."""
    if kind != 4:
        return 0
    var i = min(max(Int((x + 2) * 10), 0), 39)
    var j = min(max(Int((z + 2) * 10), 0), 39)
    var u = (x + 2) * 10 - Real(i)
    var w = (z + 2) * 10 - Real(j)
    var h: Array[Real, 4] = [0, 0, 0, 0]  # at (0, 0), (1, 0), (0, 1), (1, 1) of the cell
    for k in range(4):
        var a = Real(i + (k & 1)) * 0.1 - 2
        var b = Real(j + (k >> 1)) * 0.1 - 2
        h[k] = Real(0.26) * (a * a + b * b)
    if u + w < 1:
        return h[0] + (h[1] - h[0]) * u + (h[2] - h[0]) * w
    return h[3] + (h[2] - h[3]) * (1 - u) + (h[1] - h[3]) * (1 - w)


# --------------------------------------------------------------- ROUND THE END OF A SHEET
def _round_the_end(kind: Int, reduce: Bool, place: Int) raises -> List[Float64]:
    """Boxes 0 .. 2 cm from a flat sheet, one corner straight across from a point of it: on its border (place 0), at a
    corner of the sheet (1), at a vertex on the border (2), inside (3), or on the border near a corner, the way there
    square to the cut that ends at that corner (4). The rest of the box and of the sheet is farther, so distance and
    direction are known. A face of the box that is not quite square to that direction may stand in for the corner: it
    is up to 5 % farther, so its normal is up to acos(0.95) = 18 degrees off. [boxes, those without a contact, those
    where the nearest contact is more than 5 % and 0.12 mm off the distance, those with a normal farther off than such a
    face or 0.12 mm explain, worst difference in mm]."""
    seed(17191 + kind)
    var cs = ColliderSet()
    var mesh: Int
    var h: Vec3
    if kind == 4:
        h = Vec3(2, 0, 2, 0)
        mesh = cs.add_heightfield(List[Real](length=17 * 17, fill=0), 17, 17, 0.25, -2, -2)
    else:
        var f = _cut_floor(kind)
        h = f[2]
        mesh = cs.add_trimesh(f[0], f[1])
    cs.reduce_mesh = reduce
    var out: List[Float64] = [0, 0, 0, 0, 0]
    for k in range(400):
        var half = Vec3(_rnd(0.05, 0.5), _rnd(0.05, 0.3), _rnd(0.05, 0.5), 0)
        var at = cs.add(half)
        var q = Quat.from_axis_angle(normalize(Vec3(_rnd(-1, 1), _rnd(-1, 1), _rnd(-1, 1) + 1e-3, 0)), _rnd(0, 3.14))
        var ax: Axes3 = [q.rotate(Vec3(1, 0, 0, 0)), q.rotate(Vec3(0, 1, 0, 0)), q.rotate(Vec3(0, 0, 1, 0))]
        var side = Real(1) if k & 1 == 1 else Real(-1)
        var up = _rnd(Real(0) if kind == 4 else Real(-1.57), 1.57)  # a height field is solid below
        var p: Vec3
        var way: Vec3
        if place == 1:
            var a = _rnd(0, 1.57)
            var other = Real(1) if k & 2 == 2 else Real(-1)
            p = Vec3(side * h[0], 0, other * h[2], 0)
            way = Vec3(cos(up) * cos(a) * side, sin(up), cos(up) * sin(a) * other, 0)
        elif place == 3:
            p = Vec3(_rnd(-1, 1) * h[0], 0, _rnd(-1, 1) * h[2], 0)
            way = Vec3(0, Real(1) if up > 0 else Real(-1), 0, 0)
        elif place == 4:
            p = Vec3(side * h[0], 0, -side * h[2], 0)
            way = Vec3(0, sin(up), -cos(up) * side, 0)
        else:
            var along = _rnd(-1, 1) if place == 0 else Real(Int(_rnd(0, 14.99)) - 7) / 8
            p = Vec3(side * h[0], 0, along * h[2], 0)
            way = Vec3(cos(up) * side, sin(up), 0, 0)
            if k & 2 == 2:
                p = Vec3(along * h[0], 0, side * h[2], 0)
                way = Vec3(0, sin(up), cos(up) * side, 0)
        var gap = _rnd(0, 0.02)
        if place == 4:
            p[0] -= side * gap * cos(up)
        var c = p + way * gap
        for j in range(3):
            c += ax[j] * (half[j] if dot(ax[j], way) > 0 else -half[j])
        var found = ScratchList[RawContact]()
        try_mesh_pair(cs, mesh, at, Pose3(Vec3(0, 0, 0, 0), Axes3(fill=Vec3(0, 0, 0, 0))), Pose3(c, ax.copy()), 0.03, found)
        out[0] += 1
        var near = Real(1e9)
        var n = way
        for i in range(len(found)):
            ref m = found[i].m
            for g in range(m.count):
                if -m.depths[g] < near:
                    near = -m.depths[g]
                    n = -m.normal
        if len(found) == 0:
            out[1] += 1
            continue
        var most = Real(1.2e-4) + Real(0.05) * gap
        out[2] += Float64(Int(abs(near - gap) > most))
        out[4] = max(out[4], Float64(abs(near - gap)) * 1000)
        out[3] += Float64(Int(dot(n, way) < Real(0.95) - Real(1.2e-4) / gap))
    return out^


def _round_the_ends(mut s: Suite) raises:
    var places: List[String] = [
        "on its border", "at a corner of it", "at a vertex on its border", "inside it", "square to the cut that ends at a corner of it"
    ]
    var names: List[String] = ["a 0.25 m grid", "strips", "two triangles", "a 3 cm grid", "a height field"]
    for kind in range(5):
        for place in range(5):
            var sum: List[Float64] = [0, 0, 0, 0, 0]
            for reduce in [False, True]:
                var c = _round_the_end(kind, reduce, place)
                for k in range(4):
                    sum[k] += c[k]
                sum[4] = max(sum[4], c[4])
            print("  boxes 0 .. 2 cm from", names[kind], places[place], ":", sum[0], "| without a contact", sum[1], "| nearest contact off by more than 5 %", sum[2], ", at most", sum[4], "mm | normal off", sum[3])
            s.check(sum[1] == 0 and sum[2] == 0 and sum[3] == 0, "boxes near " + names[kind] + ", " + places[place] + ": the nearest contact is as far as the sheet and that way")


# --------------------------------------------------------------- FLAT ON A CUT FLOOR
def _flat_landing(mut s: Suite) raises:
    """300 boxes level to 1e-5 rad and 5 mm above a cut floor: the points clipped from its triangles all have the same
    gap up to rounding, and the four that are kept must be the box's corners. Unreduced, the triangles have no other
    points either. Every second box has a corner on a cut or up to 0.1 mm beside it. So it is with floor and boxes 16
    times smaller, and 1000 m from the origin, where a point on a cut may be 0.06 mm beside it."""
    var names: List[String] = ["0.25 m grid", "0.5 x 8 m strips", "two triangles of 34 m"]
    var beside: List[Real] = [0, 1e-5, -1e-5, 3e-5, -3e-5, 1e-4, -1e-4]
    seed(77)
    for k in range(12):
        var size = Real(1) if k % 2 == 0 else Real(0.0625)
        var origin = Real(0) if k % 4 < 2 else Real(1000)
        var f = _cut_floor(k // 4)
        var h = f[2] * size
        for i in range(len(f[0]) // 3):
            f[0][3 * i] = f[0][3 * i] * size + origin
            f[0][3 * i + 2] = f[0][3 * i + 2] * size + origin
        var cs = ColliderSet()
        var mesh = cs.add_trimesh(f[0], f[1])
        var lost = 0
        for b in range(300):
            var half = Vec3(_rnd(0.1, 0.6), _rnd(0.1, 0.5), _rnd(0.1, 0.6), 0) * size
            var at = cs.add(half)
            var lean = Quat.from_axis_angle(normalize(Vec3(_rnd(-1, 1), 0, _rnd(-1, 1), 0) + Vec3(1e-3, 0, 0, 0)), _rnd(0, 1e-5))
            var q = lean * Quat.from_axis_angle(Vec3(0, 1, 0, 0), _rnd(0, 6.28))
            var ax: Axes3 = [q.rotate(Vec3(1, 0, 0, 0)), q.rotate(Vec3(0, 1, 0, 0)), q.rotate(Vec3(0, 0, 1, 0))]
            var c = Vec3(_rnd(-1, 1) * (h[0] - 1.2 * size), half[1] + 0.005, _rnd(-1, 1) * (h[2] - 1.2 * size), 0)
            if b % 2 == 0:
                var q = c + ax[0] * (half[0] if b % 4 < 2 else -half[0]) + ax[2] * (half[2] if b % 8 < 4 else -half[2])
                var by = size * beside[b // 2 % 7]
                if k // 4 == 2:  # its cut is where x + z = 0
                    c -= Vec3(1, 0, 1, 0) * ((q[0] + q[2] - by) / 2)
                else:
                    var w = size * (Real(0.25) if k < 4 else Real(0.5))
                    c[0] += round(q[0] / w) * w + by - q[0]
            c += Vec3(origin, 0, origin, 0)
            for reduce in [False, True]:
                cs.reduce_mesh = reduce
                var out = ScratchList[RawContact]()
                try_mesh_pair(cs, mesh, at, Pose3(Vec3(0, 0, 0, 0), Axes3(fill=Vec3(0, 0, 0, 0))), Pose3(c, ax.copy()), 0.02, out)
                var held = 0  # corners that have a contact
                var there = 0  # contact points at a corner
                var points = 0
                for i in range(len(out)):
                    points += out[i].m.count
                for x in [Real(-1), Real(1)]:
                    for z in [Real(-1), Real(1)]:
                        var p = c + ax[0] * (half[0] * x) - ax[1] * half[1] + ax[2] * (half[2] * z)
                        p[1] = 0
                        var seen = 0
                        for i in range(len(out)):
                            ref m = out[i].m
                            for g in range(m.count):
                                seen += Int(length(m.points[g] - p) < Real(1e-3))
                        held += Int(seen > 0)
                        there += seen
                lost += Int(held != 4 or there != points or (reduce and len(out) != 1))
        var what = names[k // 4] + (", 16 times smaller" if size < 1 else "") + ", " + String(origin) + " m from the origin"
        s.eqi(lost, 0, what + ": a box landing flat is held at its four corners, and nowhere else")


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


# --------------------------------------------------------------- OVER BENT GROUND
def _bent(kind: Int, bend: Real, x: Real, z: Real) -> Real:
    """The height of a hill, a bowl or waves of 4 m that bend by `bend` in 25 cm, the waves at the most."""
    if kind == 0:
        return -2 * bend * x * x
    if kind == 1:
        return 2 * bend * (x * x + z * z)
    return bend * Real(1.6211389) * sin(x * Real(1.5707964))


def _over_a_bend(kind: Int, bend: Real, mesh: Bool, half: Vec3, start: Int) raises -> Tuple[Real, Real]:
    """A box (`start` even) or the same as a hull slides without friction over bent ground in cells of 25 cm, 50 steps at
    3 m/s; the largest share of its energy that it lost in a step, and that it gained."""
    var h = List[Real]()
    var v = List[Real]()
    var ix = List[Int]()
    for j in range(41):
        for i in range(41):
            var x = Real(i) * 0.25 - 5
            var z = Real(j) * 0.25 - 5
            var y = _bent(kind, bend, x, z)
            h.append(y)
            v.append(x); v.append(y); v.append(z)
            if i < 40 and j < 40:
                var a = j * 41 + i
                for k in [a, a + 41, a + 1, a + 1, a + 41, a + 42]:
                    ix.append(k)
    var sc = ContactScene6[QuatBody6]()
    var g = QuatBody6.at_rest(Vec3(0, 0, 0, 0), Inertia3.box(1, 1, 1, 1))
    if mesh:
        _ = sc.add_trimesh(g^, v, ix)
    else:
        _ = sc.add_heightfield(g^, h, 41, 41, 0.25, -5, -5)
    # it lies along the ground where it starts, its underside 3 mm clear of it
    var x = _rnd(-3, 0)
    var z = _rnd(-1, 1)
    var n = normalize(Vec3(_bent(kind, bend, x - 0.01, z) - _bent(kind, bend, x + 0.01, z), 0.02, _bent(kind, bend, x, z - 0.01) - _bent(kind, bend, x, z + 0.01), 0))
    var way = _rnd(-0.45, 0.45)
    var to = Vec3(cos(way), 0, sin(way), 0)
    var up = Vec3(0, 1, 0, 0)
    var q = Quat.from_axis_angle(up, _rnd(0, 3))
    var tip = cross(up, n)
    if length(tip) > 1e-6:
        q = (Quat.from_axis_angle(tip / length(tip), length(tip)) * q).normalized()
    var c = Vec3(x, 0, z, 0) + n * half[1]
    var clear = Real(1e9)
    for i in range(9):
        for j in range(5):
            var p = c + q.rotate(Vec3(half[0] * Real(i - 4) / 4, -half[1], half[2] * Real(j - 2) / 2, 0))
            clear = min(clear, p[1] - _bent(kind, bend, p[0], p[2]))
    var b = QuatBody6.at_rest(c + Vec3(0, 0.003 - clear, 0, 0), Inertia3.box(1, half[0], half[1], half[2]))
    b.q = q
    b.vel = normalize(to - n * dot(to, n)) * 3
    var y0 = b.pos[1]
    if start % 2 == 0:
        _ = sc.add(b^, half, False)
    else:
        var pts = List[Real]()
        for k in range(8):
            pts.append(half[0] if k & 1 == 1 else -half[0])
            pts.append(half[1] if k & 2 == 2 else -half[1])
            pts.append(half[2] if k & 4 == 4 else -half[2])
        _ = sc.add_hull(b^, pts^, False)
    var i3 = Vec3(half[1] * half[1] + half[2] * half[2], half[0] * half[0] + half[2] * half[2], half[0] * half[0] + half[1] * half[1], 0) / 3
    var before = Real(4.5)
    var lost = Real(0)
    var gained = Real(0)
    for _ in range(50):
        sc.step_soft(DT, Vec3(0, -9.8, 0, 0), mu=0)
        ref m = sc.bset.bodies[1]
        var w = m.q.conjugate().rotate(m.omega_world())
        var now = 0.5 * dot(m.vel, m.vel) + 0.5 * dot(w * w, i3) + 9.8 * (m.pos[1] - y0)
        lost = max(lost, (before - now) / 4.5)
        gained = max(gained, (now - before) / 4.5)
        before = now
    return (lost, gained)


def _over_bends(mut s: Suite) raises:
    """A corner that meets ground `a` steeper than its way loses that part of its speed, sin(a) squared of its energy:
    half a percent across two bends of 3 degrees, 3 % for the end of a plank of 1 m that spans four of them. A body
    that lost 20 to 118 % in one step had met the next triangle, 6 to 50 mm ahead, as a wall."""
    seed(91)
    var names: List[String] = ["a hill", "a bowl", "waves"]
    for kind in range(3):
        for deg in [1, 3]:
            for plank in [False, True]:
                var half = Vec3(0.5, 0.05, 0.15, 0) if plank else Vec3(0.1, 0.1, 0.1, 0)
                var lost = Real(0)
                var gained = Real(0)
                for start in range(16):
                    var r = _over_a_bend(kind, Real(deg) * Real(0.017453293), start % 4 > 1, half, start)
                    lost = max(lost, r[0])
                    gained = max(gained, r[1])
                var what = ("planks" if plank else "cubes") + String(" over ") + names[kind] + ", " + String(deg) + " degrees per 25 cm"
                print("  " + what + ": lost at most", lost * 100, "% of the energy in a step, gained", gained * 100, "%")
                s.check(lost < 0.05 and gained < 0.01, what + ": no step takes 5 % of the energy")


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

    _cut_flags(s)
    _flags_stay(s)
    _in_the_corner(s)
    _on_the_cuts(s)
    _pressed_through(s)
    _beside_another_material(s)
    _landings(s)
    _deep(s)
    _cut_floors(s)
    _on_a_ridge(s)
    _round_the_ends(s)
    _flat_landing(s)
    _along_the_border(s)
    _over_bends(s)
    s.finish()
