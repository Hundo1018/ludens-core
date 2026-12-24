"""Mass properties of a compound body (ROADMAP 17.44).

Each child of a `collision.collider_set.CompoundSpec` contributes its mass,
centre of mass and inertia tensor (closed forms for box / sphere / capsule /
ellipsoid; a hull is integrated over its surface triangles,
`geometry.polytope`). The tensors are turned into the parent frame
(R I R^T), moved to the compound's centre of mass (parallel axis theorem:
I + m (|d|^2 E - d d^T)) and summed; the sum is diagonalised by
`geometry.mat3.sym_eigen3` (Jacobi), which gives the principal moments and
the principal frame. `ContactScene6.add_compound` puts the body origin at
that centre of mass and its axes on that frame, so `Inertia3`'s diagonal
form is exact for the compound -- including products of inertia, which an
L-shaped body has and a diagonal-only sum would drop.
"""

from std.math import sqrt
from geometry.vec import Real, Vec3, dot
from geometry.quat import Quat
from geometry.mat3 import Mat3x3, sym_eigen3
from collision.collider_set import CompoundSpec, SHAPE_BOX, SHAPE_SPHERE, SHAPE_CAPSULE, SHAPE_HULL, SHAPE_ELLIPSOID
from geometry.polytope import convex_hull
from .rigid6 import Inertia3

comptime _PI: Real = 3.14159265358979


@fieldwise_init
struct CompoundMass(Copyable, ImplicitlyCopyable, Movable):
    var mass: Real
    var com: Vec3  # in the spec's frame
    var moments: Vec3  # principal moments
    var frame: Quat  # principal axes in the spec's frame (columns of R)


def _rot_mat(q: Quat) -> Mat3x3:
    return Mat3x3.from_cols(q.rotate(Vec3(1, 0, 0, 0)), q.rotate(Vec3(0, 1, 0, 0)), q.rotate(Vec3(0, 0, 1, 0)))


def quat_from_mat(r: Mat3x3) -> Quat:
    """Unit quaternion of a rotation matrix (Shepperd's branch choice)."""
    var t = r.get(0, 0) + r.get(1, 1) + r.get(2, 2)
    var x: Real
    var y: Real
    var z: Real
    var w: Real
    if t > 0:
        var s = sqrt(t + 1) * 2
        w = s / 4
        x = (r.get(2, 1) - r.get(1, 2)) / s
        y = (r.get(0, 2) - r.get(2, 0)) / s
        z = (r.get(1, 0) - r.get(0, 1)) / s
    elif r.get(0, 0) > r.get(1, 1) and r.get(0, 0) > r.get(2, 2):
        var s = sqrt(1 + r.get(0, 0) - r.get(1, 1) - r.get(2, 2)) * 2
        w = (r.get(2, 1) - r.get(1, 2)) / s
        x = s / 4
        y = (r.get(0, 1) + r.get(1, 0)) / s
        z = (r.get(0, 2) + r.get(2, 0)) / s
    elif r.get(1, 1) > r.get(2, 2):
        var s = sqrt(1 + r.get(1, 1) - r.get(0, 0) - r.get(2, 2)) * 2
        w = (r.get(0, 2) - r.get(2, 0)) / s
        x = (r.get(0, 1) + r.get(1, 0)) / s
        y = s / 4
        z = (r.get(1, 2) + r.get(2, 1)) / s
    else:
        var s = sqrt(1 + r.get(2, 2) - r.get(0, 0) - r.get(1, 1)) * 2
        w = (r.get(1, 0) - r.get(0, 1)) / s
        x = (r.get(0, 2) + r.get(2, 0)) / s
        y = (r.get(1, 2) + r.get(2, 1)) / s
        z = s / 4
    var q = Quat(x, y, z, w)
    return q.normalized()


def _diag(a: Real, b: Real, c: Real) -> Mat3x3:
    var m = Mat3x3()
    m.set(0, 0, a)
    m.set(1, 1, b)
    m.set(2, 2, c)
    return m^


def hull_mass(verts: List[Real], density: Real) -> Tuple[Real, Vec3, Mat3x3]:
    """(mass, centre of mass, inertia tensor about it) of the convex hull of
    local vertices (flat, stride 3), from its surface triangles
    (`geometry.polytope`, exact for a closed mesh). (0, the mean vertex, 0)
    for vertices that span no volume."""
    var pts = List[Float64](capacity=len(verts))
    for x in verts:
        pts.append(Float64(x))
    var p = convex_hull(pts)
    var inertia = Mat3x3()
    if p.is_empty():
        var o = Vec3(0, 0, 0, 0)
        for v in range(len(verts) // 3):
            o = o + Vec3(verts[3 * v], verts[3 * v + 1], verts[3 * v + 2], 0)
        return (Real(0), o / Real(max(len(verts) // 3, 1)), inertia^)
    var c = p.centroid()
    var t = p.inertia_tensor()  # xx, yy, zz, xy, xz, yz
    for k in range(3):
        inertia.set(k, k, density * Real(t[k]))
        var a = k // 2  # xy, xz, yz
        var b = (k + 3) // 2
        inertia.set(a, b, density * Real(t[3 + k]))
        inertia.set(b, a, density * Real(t[3 + k]))
    return (density * Real(p.volume()), Vec3(Real(c[0]), Real(c[1]), Real(c[2]), 0), inertia^)


def child_mass(spec: CompoundSpec, k: Int, density: Real) -> Tuple[Real, Vec3, Mat3x3]:
    """(mass, centre in the child's own frame, inertia about it in that
    frame) of child `k`."""
    var h = spec.half[k]
    var kind = spec.kind[k]
    if kind == SHAPE_HULL:
        return hull_mass(spec.child_verts(k), density)
    var m: Real
    var i: Inertia3
    # if/elif on purpose: as a `match` (Mojo 1.2.0) the same arithmetic rounds
    # differently in the last bits, which breaks test_compound's bit-for-bit
    # single-child == plain-box check and moves test_ccd_shapes (issue #67).
    if kind == SHAPE_BOX:
        m = density * 8 * h[0] * h[1] * h[2]
        i = Inertia3.box(m, h[0], h[1], h[2])
    elif kind == SHAPE_SPHERE:
        m = density * Real(4.0 / 3.0) * _PI * h[0] * h[0] * h[0]
        i = Inertia3.sphere(m, h[0])
    elif kind == SHAPE_CAPSULE:
        m = density * (_PI * h[0] * h[0] * 2 * h[1] + Real(4.0 / 3.0) * _PI * h[0] * h[0] * h[0])
        i = Inertia3.capsule(m, h[0], h[1])
    else:
        m = density * Real(4.0 / 3.0) * _PI * h[0] * h[1] * h[2]
        i = Inertia3.ellipsoid(m, h[0], h[1], h[2])
    return (m, Vec3(0, 0, 0, 0), _diag(i.ix, i.iy, i.iz))


def compound_mass(spec: CompoundSpec, density: Real) -> CompoundMass:
    """Total mass, centre of mass, principal moments and principal frame of
    the children of `spec` at uniform `density`."""
    var total = Real(0)
    var mom = Vec3(0, 0, 0, 0)
    var parts = List[Real]()
    var centres = List[Vec3]()
    var tensors = List[Mat3x3]()
    for k in range(len(spec)):
        var cm = child_mass(spec, k, density)
        var r = _rot_mat(spec.rot[k])
        var c = spec.pos[k] + spec.rot[k].rotate(cm[1])
        total += cm[0]
        mom = mom + c * cm[0]
        parts.append(cm[0])
        centres.append(c)
        tensors.append(r * cm[2] * r.transpose())
    var com = mom / total
    var sum = Mat3x3()
    for k in range(len(parts)):
        var d = centres[k] - com
        var dd = dot(d, d)
        for p in range(3):
            for q in range(3):
                var pa = parts[k] * ((dd if p == q else 0) - d[p] * d[q])
                sum.set(p, q, sum.get(p, q) + tensors[k].get(p, q) + pa)
    var eig = sym_eigen3(sum)
    return CompoundMass(total, com, eig[0], quat_from_mat(eig[1]))
