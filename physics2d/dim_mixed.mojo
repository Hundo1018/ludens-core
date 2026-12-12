"""Entities that each have their own dimension (ROADMAP 17.107, step 2).

`MixedWorld` holds one 3D world and one 2D world on the plane z = 0 (normal
+z), both `World[D]`. A 3D entity can be lowered to the plane and raised
back:

    var w = MixedWorld(Vec3(0, -10, 0, 0))
    var e = w.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 2, 0, 0), Quat.identity(), MOTION_DYNAMIC)
    if w.lower(e) == DIM_OK:      # now a 2D body: the box's shadow on z = 0
        w.step(1.0 / 60.0)
    _ = w.raise_up(e)             # a 3D box again

Lowering takes the shadow: the shape projected along the normal (a sphere
gives a circle of the same radius, a box the convex hull of its 8 projected
corners, a hexagon when it is tilted). The shadow keeps the body's mass; its
inertia is the 3D inertia tensor's component about the normal. The in-plane
position, velocity and the spin about the normal go on in 2D. What leaves
the plane is stored: the original shape, the z position, the orientation,
the z velocity and the two other spin components.

Raising puts the stored values back, turned about the normal by the angle
the body turned in 2D. When the body did not turn, nothing is computed and
the stored bits are used as they are, so `lower` followed at once by
`raise_up` restores the 3D world's `hash()`.

A request that cannot be done is refused: the result code says why, the
state does not change, and `refused` counts it (design note
`docs/design/17.107-dimension-param.md`, case table rows 5 and 6):

  * `lower`: the shadow would overlap a body already on the plane, or the
    cross-section of a 3D body that is passing through the plane;
  * `raise_up`: the place in 3D is taken by another body; or the entity was
    made in 2D (those cannot become 3D yet).

`request_lower` / `request_raise` queue the change: it is applied, in the
order asked, when the next `step` starts (row 9), and `last_result` gives its
result code. `lower` / `raise_up` do it at once and are for calls between
steps. Gravity and forces act on a
lowered entity with their in-plane components only (row 13).

A 3D body and a 2D body touch only where the 3D shape crosses the plane
(its extent along the normal contains z = 0; row 7). Then the contact is
found in 2D between the 3D body's cross-section on the plane (`section_of`:
what of the shape lies in the plane, not its shadow) and the 2D body, and solved inside
the same substeps as the two worlds' own contacts (`step` runs both worlds'
phases side by side). The impulse lies in the plane. The 3D body answers as
a 2D body of that cross-section would: its in-plane velocity changes, and the torque about the
normal acts through its 3D inverse inertia. Its motion along the normal is
not touched, so a 2D body never stops a 3D body moving along the normal;
if the cross-section already overlaps the 2D body when it arrives, they separate in the plane
at no more than `max_push` (row 8).

Not done yet for these cross-dimension contacts: warm starting (each tick
starts from zero impulse), the change of the 3D body's anchor by its own
turn within a tick, a broadphase (every crossing 3D body is tested against
every 2D body), restitution, and sleep (bodies touching across dimensions
are kept awake).
"""

from std.math import sqrt
from geometry.vec import Real, Vec2, Vec3
from geometry.quat import Quat
from .shape2d import Poly2, Rot2, cross2, cross_sv, dot2, len2, right_perp
from .collide2d import collide, SPECULATIVE, LINEAR_SLOP
from .dim_world import (
    World,
    Shape3,
    BodyId,
    SHAPE3_SPHERE,
    MOTION_DYNAMIC,
    shape_place,
    shape_bounds,
    rot_delta,
    _Soft,
    _mix,
)

comptime DIM_OK = 0
comptime DIM_ALREADY = 1  # already in the requested dimension; nothing done
comptime DIM_REFUSED_OVERLAP = 2  # lower: the shadow overlaps a body on the plane
comptime DIM_REFUSED_OCCUPIED = 3  # raise_up: the place in 3D is taken
comptime DIM_REFUSED_NATIVE_2D = 4  # raise_up: the entity was made in 2D
comptime DIM_REFUSED_INVALID = 5  # no such entity

comptime _HULL_EPS: Real = 1e-6


def shadow_of(s: Shape3, q: Quat) raises -> Poly2:
    """The shadow on z = 0 of a shape with orientation `q`, relative to the
    projection of its centre: a circle for a sphere, the convex hull of the
    projected corners for a box (counter-clockwise, 4 or 6 vertices). A box
    seen edge-on, whose shadow is thinner than `LINEAR_SLOP`, gives a capsule
    of that radius about the line (row 10)."""
    if s.kind == SHAPE3_SPHERE:
        return Poly2.circle(Vec2(0, 0), s.r)
    var pts = List[Vec2]()
    for k in range(8):
        var sx = Real(1) if (k & 1) != 0 else Real(-1)
        var sy = Real(1) if (k & 2) != 0 else Real(-1)
        var sz = Real(1) if (k & 4) != 0 else Real(-1)
        var p = q.rotate(Vec3(sx * s.h[0], sy * s.h[1], sz * s.h[2], 0))
        pts.append(Vec2(p[0], p[1]))
    return _convex_or_capsule(pts, True)


def _convex_or_capsule(pts: List[Vec2], point_ok: Bool) raises -> Poly2:
    """The convex hull of `pts` as a polygon. When the hull is thinner than
    `LINEAR_SLOP` (a line): a capsule of that radius about the two points
    farthest apart (row 10). When even those are closer than `LINEAR_SLOP`:
    a circle of that radius if `point_ok`, else nothing (count 0)."""
    var hull = _hull(pts)
    var thin = len(hull) < 3
    if not thin:
        # width of the hull: the smallest, over its edges, of the farthest
        # vertex's distance from the edge
        var width: Real = 1e30
        for i in range(len(hull)):
            var e0 = hull[i]
            var t = hull[(i + 1) % len(hull)] - e0
            var far: Real = 0
            for j in range(len(hull)):
                far = max(far, cross2(t, hull[j] - e0))
            width = min(width, far / len2(t))
        thin = width < LINEAR_SLOP
    if thin:
        var a = pts[0]
        var b = pts[0]
        var best: Real = -1
        for i in range(len(pts)):
            for j in range(i + 1, len(pts)):
                var d = len2(pts[j] - pts[i])
                if d > best:
                    best = d
                    a = pts[i]
                    b = pts[j]
        if best < LINEAR_SLOP:
            return Poly2.circle(Vec2(0, 0), LINEAR_SLOP) if point_ok else Poly2()
        return Poly2.capsule(a, b, LINEAR_SLOP)
    return Poly2.polygon(hull)


def section_of(s: Shape3, q: Quat, z: Real) raises -> Poly2:
    """The cross-section on z = 0 of a shape with orientation `q` whose
    centre is at height `z`, relative to the projection of its centre: what
    of the shape lies in the plane. A sphere gives a circle of radius
    sqrt(r^2 - z^2); a box the convex polygon the plane cuts from it (3 to 6
    vertices). `count == 0` when the shape does not pass through the plane
    (touching it does not count)."""
    if s.kind == SHAPE3_SPHERE:
        var r2 = s.r * s.r - z * z
        if not (r2 > 0):
            return Poly2()
        return Poly2.circle(Vec2(0, 0), sqrt(r2))
    var corner = List[Vec3]()
    var below = 0
    var above = 0
    for k in range(8):
        var sx = Real(1) if (k & 1) != 0 else Real(-1)
        var sy = Real(1) if (k & 2) != 0 else Real(-1)
        var sz = Real(1) if (k & 4) != 0 else Real(-1)
        var p = q.rotate(Vec3(sx * s.h[0], sy * s.h[1], sz * s.h[2], 0))
        p = Vec3(p[0], p[1], p[2] + z, 0)
        corner.append(p)
        if p[2] < 0:
            below += 1
        elif p[2] > 0:
            above += 1
    if below == 0 or above == 0:
        return Poly2()
    var pts = List[Vec2]()
    # the 12 edges: corners that differ in one bit
    for k in range(8):
        var a = corner[k]
        if a[2] == 0:
            pts.append(Vec2(a[0], a[1]))
        for bit in range(3):
            var m = k | (1 << bit)
            if m == k:
                continue
            var b = corner[m]
            if (a[2] < 0 and b[2] > 0) or (a[2] > 0 and b[2] < 0):
                var t = a[2] / (a[2] - b[2])
                pts.append(Vec2(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
    if len(pts) < 2:
        return Poly2()
    return _convex_or_capsule(pts, False)


def _hull(pts: List[Vec2]) -> List[Vec2]:
    """Convex hull (monotone chain), counter-clockwise, collinear and
    repeated points dropped."""
    var n = len(pts)
    var idx = List[Int]()
    for i in range(n):
        idx.append(i)
    # insertion sort by (x, y)
    for k in range(1, n):
        var key = idx[k]
        var j = k - 1
        while j >= 0:
            var o = idx[j]
            if pts[o][0] < pts[key][0] or (pts[o][0] == pts[key][0] and pts[o][1] <= pts[key][1]):
                break
            idx[j + 1] = o
            j -= 1
        idx[j + 1] = key
    var h = List[Vec2]()
    for i in range(n):
        var p = pts[idx[i]]
        while len(h) >= 2 and cross2(h[len(h) - 1] - h[len(h) - 2], p - h[len(h) - 1]) <= _HULL_EPS:
            _ = h.pop()
        h.append(p)
    var lower = len(h) + 1
    for i in range(n - 2, -1, -1):
        var p = pts[idx[i]]
        while len(h) >= lower and cross2(h[len(h) - 1] - h[len(h) - 2], p - h[len(h) - 1]) <= _HULL_EPS:
            _ = h.pop()
        h.append(p)
    _ = h.pop()  # the first point again
    return h^


def inertia_about_z(inertia_body: Vec3, q: Quat) -> Real:
    """The value n . I n for n = +z: the component about the plane normal of the
    inertia tensor whose body-frame diagonal is `inertia_body`."""
    var e0 = q.rotate(Vec3(1, 0, 0, 0))
    var e1 = q.rotate(Vec3(0, 1, 0, 0))
    var e2 = q.rotate(Vec3(0, 0, 1, 0))
    return inertia_body[0] * e0[2] * e0[2] + inertia_body[1] * e1[2] * e1[2] + inertia_body[2] * e2[2] * e2[2]


@fieldwise_init
struct EntityId(Copyable, ImplicitlyCopyable, Movable):
    var index: Int


struct _Entity(Copyable, ImplicitlyCopyable, Movable):
    var dim: Int  # the dimension it is in now
    var native: Int  # the dimension it was made in
    var body: BodyId  # in `w3` when dim == 3, in `w2` when dim == 2
    # what left the plane when a 3D entity was lowered
    var shape: Shape3
    var motion: Int
    var z: Real
    var q: Quat
    var vz: Real
    var wx: Real
    var wy: Real
    var mass: Real
    var inertia: Vec3
    var last: Int  # result code of its last applied request, -1 = none

    def __init__(out self, dim: Int, body: BodyId):
        self.dim = dim
        self.native = dim
        self.body = body
        self.shape = Shape3.sphere(1)
        self.motion = MOTION_DYNAMIC
        self.z = 0
        self.q = Quat.identity()
        self.vz = 0
        self.wx = 0
        self.wy = 0
        self.mass = 0
        self.inertia = Vec3(0, 0, 0, 0)
        self.last = -1


@fieldwise_init
struct _Request(Copyable, ImplicitlyCopyable, Movable):
    var index: Int  # entity
    var dim: Int  # the dimension asked for


@fieldwise_init
struct _CrossPoint(Copyable, ImplicitlyCopyable, Movable):
    var ra: Vec2  # from the 3D body's projected centre
    var rb: Vec2  # from the 2D body's centre
    var adjusted_sep: Real
    var normal_impulse: Real
    var tangent_impulse: Real
    var normal_mass: Real
    var tangent_mass: Real


@fieldwise_init
struct _Cross(Copyable, ImplicitlyCopyable, Movable):
    """A contact between the cross-section of 3D body `a` and 2D body `b`; the
    normal (in the plane) points from a to b."""

    var a: Int  # slot in w3
    var b: Int  # slot in w2
    var normal: Vec2
    var first: Int
    var count: Int
    var friction: Real
    var static_pair: Bool


struct MixedWorld(Movable):
    var w3: World[3]
    var w2: World[2]  # the plane z = 0
    var entities: List[_Entity]
    var refused: Int  # requests refused so far
    var cross: List[_Cross]  # this tick's 3D-2D contacts
    var cross_points: List[_CrossPoint]
    var pending: List[_Request]  # applied when the next step starts

    def __init__(out self, gravity: Vec3):
        self.w3 = World[3](gravity)
        self.w2 = World[2](Vec2(gravity[0], gravity[1]))
        self.entities = List[_Entity]()
        self.refused = 0
        self.cross = List[_Cross]()
        self.cross_points = List[_CrossPoint]()
        self.pending = List[_Request]()

    def add_3d(mut self, shape: Shape3, pos: Vec3, rot: Quat, motion: Int, density: Real = 1) raises -> EntityId:
        var b = self.w3.add_body(shape, pos, rot, motion, density)
        var e = _Entity(3, b)
        e.shape = shape
        e.motion = motion
        self.entities.append(e)
        return EntityId(len(self.entities) - 1)

    def add_2d(mut self, shape: Poly2, pos: Vec2, rot: Rot2, motion: Int, density: Real = 1) raises -> EntityId:
        """An entity made on the plane z = 0. It cannot be raised to 3D."""
        var b = self.w2.add_body(shape, pos, rot, motion, density)
        var e = _Entity(2, b)
        e.motion = motion
        self.entities.append(e)
        return EntityId(len(self.entities) - 1)

    def dimension(self, id: EntityId) -> Int:
        """2 or 3; 0 for an id that names no entity."""
        if id.index < 0 or id.index >= len(self.entities):
            return 0
        return self.entities[id.index].dim

    def body(self, id: EntityId) -> BodyId:
        """The entity's body in `w3` (dimension 3) or `w2` (dimension 2)."""
        return self.entities[id.index].body

    def _refuse(mut self, code: Int) -> Int:
        self.refused += 1
        return code

    def lower(mut self, id: EntityId) raises -> Int:
        """3D -> 2D: replace the body by its shadow on z = 0."""
        if id.index < 0 or id.index >= len(self.entities):
            return self._refuse(DIM_REFUSED_INVALID)
        var e = self.entities[id.index]
        if e.dim == 2:
            return DIM_ALREADY
        var i = e.body.slot
        var c = self.w3.c[i]
        var q = self.w3.q[i]
        var shadow = shadow_of(e.shape, q)
        var pos = Vec2(c[0], c[1])
        var placed = shape_place[2](shadow, pos, Rot2.identity())
        if self.w2.overlaps(placed) or self._overlaps_section(placed, i):
            return self._refuse(DIM_REFUSED_OVERLAP)
        var v = self.w3.v[i]
        var w = self.w3.w[i]
        e.z = c[2]
        e.q = q
        e.vz = v[2]
        e.wx = w[0]
        e.wy = w[1]
        e.mass = self.w3.mass[i]
        e.inertia = self.w3.inertia[i]
        var b = self.w2.add_body_mass(shadow, pos, Rot2.identity(), e.motion, e.mass, inertia_about_z(e.inertia, q))
        self.w2.set_velocity(b, Vec2(v[0], v[1]), w[2])
        self.w3._wake(i)  # its island wakes (row 9)
        self.w3.remove_body(e.body)
        e.body = b
        e.dim = 2
        self.entities[id.index] = e
        return DIM_OK

    def _overlaps_section(self, placed: Poly2, ignore: Int) raises -> Bool:
        """Does a 2D shape in world coordinates penetrate the cross-section
        of a 3D body passing through the plane (slot `ignore` excepted)?
        Those cross-sections are on the plane too (row 5)."""
        var pb = placed.bounds()
        for i in range(len(self.w3.alive)):
            if not self.w3.alive[i] or i == ignore:
                continue
            var b3 = shape_bounds[3](self.w3.world_shape[i])
            if b3[0][2] > 0 or b3[1][2] < 0:
                continue
            if b3[0][0] > pb[1][0] or b3[1][0] < pb[0][0] or b3[0][1] > pb[1][1] or b3[1][1] < pb[0][1]:
                continue
            var c = self.w3.c[i]
            var section = section_of(self.w3.shape[i], self.w3.q[i], c[2])
            if section.count == 0:
                continue
            var m = collide(placed, shape_place[2](section, Vec2(c[0], c[1]), Rot2.identity()), Real(0))
            for k in range(m.count):
                if m.point(k).separation < -LINEAR_SLOP:
                    return True
        return False

    def raise_up(mut self, id: EntityId) raises -> Int:
        """2D -> 3D for an entity that was lowered: the original shape and
        what was stored, turned by the angle it turned on the plane."""
        if id.index < 0 or id.index >= len(self.entities):
            return self._refuse(DIM_REFUSED_INVALID)
        var e = self.entities[id.index]
        if e.dim == 3:
            return DIM_ALREADY
        if e.native == 2:
            return self._refuse(DIM_REFUSED_NATIVE_2D)
        var i = e.body.slot
        var c2 = self.w2.c[i]
        var r = self.w2.q[i]
        var v2 = self.w2.v[i]
        var q = e.q
        var wx = e.wx
        var wy = e.wy
        if r.c != 1 or r.s != 0:
            # turned by the angle of r about +z: half-angle from (cos, sin)
            var ch = sqrt(max((Real(1) + r.c) * Real(0.5), Real(0)))
            var sh = sqrt(max((Real(1) - r.c) * Real(0.5), Real(0)))
            if r.s < 0:
                sh = -sh
            q = (Quat(0, 0, sh, ch) * e.q).normalized()
            wx = r.c * e.wx - r.s * e.wy
            wy = r.s * e.wx + r.c * e.wy
        var pos = Vec3(c2[0], c2[1], e.z, 0)
        var placed = shape_place[3](e.shape, pos, q)
        if self.w3.overlaps(placed):
            return self._refuse(DIM_REFUSED_OCCUPIED)
        var b = self.w3.add_body_mass(e.shape, pos, q, e.motion, e.mass, e.inertia)
        self.w3.set_velocity(b, Vec3(v2[0], v2[1], e.vz, 0), Vec3(wx, wy, self.w2.w[i], 0))
        self.w2._wake(i)
        self.w2.remove_body(e.body)
        e.body = b
        e.dim = 3
        self.entities[id.index] = e
        return DIM_OK

    def request_lower(mut self, id: EntityId):
        """Ask for `lower(id)` when the next `step` starts (row 9)."""
        self.pending.append(_Request(id.index, 2))

    def request_raise(mut self, id: EntityId):
        """Ask for `raise_up(id)` when the next `step` starts."""
        self.pending.append(_Request(id.index, 3))

    def pending_count(self) -> Int:
        """Requests waiting for the next `step`."""
        return len(self.pending)

    def last_result(self, id: EntityId) -> Int:
        """Result code of the entity's last applied request; -1 when it had
        none (or the id is unknown)."""
        if id.index < 0 or id.index >= len(self.entities):
            return -1
        return self.entities[id.index].last

    def _apply_pending(mut self):
        # in the order asked; a refused request is not retried
        for k in range(len(self.pending)):
            var r = self.pending[k]
            var code: Int
            try:
                if r.dim == 2:
                    code = self.lower(EntityId(r.index))
                else:
                    code = self.raise_up(EntityId(r.index))
            except:
                code = self._refuse(DIM_REFUSED_INVALID)
            if r.index >= 0 and r.index < len(self.entities):
                self.entities[r.index].last = code
        self.pending.clear()

    def cross_contact_count(self) -> Int:
        """3D-2D contacts found by the last `step`."""
        return len(self.cross)

    def _cross_collide(mut self, dt: Real):
        self.cross.clear()
        self.cross_points.clear()
        for i in range(len(self.w3.alive)):
            if not self.w3.alive[i]:
                continue
            var b3 = shape_bounds[3](self.w3.world_shape[i])
            if b3[0][2] > 0 or b3[1][2] < 0:
                continue  # does not cross the plane
            var a_dyn = self.w3.motion[i] == MOTION_DYNAMIC
            var c = self.w3.c[i]
            var section: Poly2
            try:
                section = section_of(self.w3.shape[i], self.w3.q[i], c[2])
            except:
                continue
            if section.count == 0:
                continue
            var placed = shape_place[2](section, Vec2(c[0], c[1]), Rot2.identity())
            var sb = placed.bounds()
            var va = Vec2(self.w3.v[i][0], self.w3.v[i][1])
            for j in range(len(self.w2.alive)):
                if not self.w2.alive[j]:
                    continue
                var b_dyn = self.w2.motion[j] == MOTION_DYNAMIC
                if not a_dyn and not b_dyn:
                    continue
                var spec = SPECULATIVE + len2(self.w2.v[j] - va) * dt
                var ob = self.w2.world_shape[j].bounds()
                if ob[0][0] > sb[1][0] + spec or ob[1][0] < sb[0][0] - spec or ob[0][1] > sb[1][1] + spec or ob[1][1] < sb[0][1] - spec:
                    continue
                var m = collide(placed, self.w2.world_shape[j], spec)
                if m.count == 0:
                    continue
                var touching = False
                for k in range(m.count):
                    if m.point(k).separation < LINEAR_SLOP:
                        touching = True
                if touching:
                    self.w3._wake(i)
                    self.w2._wake(j)
                elif (a_dyn and not self.w3.awake[i]) or (b_dyn and not self.w2.awake[j]):
                    continue
                var first = len(self.cross_points)
                for k in range(m.count):
                    var cp = m.point(k)
                    var ra = cp.point - Vec2(c[0], c[1])
                    var rb = cp.point - self.w2.c[j]
                    self.cross_points.append(_CrossPoint(ra, rb, cp.separation - dot2(rb - ra, m.normal), 0, 0, 0, 0))
                self.cross.append(
                    _Cross(i, j, m.normal, first, m.count, sqrt(self.w3.friction[i] * self.w2.friction[j]), not (a_dyn and b_dyn))
                )

    def _cross_prepare(mut self):
        for k in range(len(self.cross)):
            var ct = self.cross[k]
            var ma = self.w3.inv_m[ct.a]
            var ia = self.w3.inv_i[ct.a].get(2, 2)
            var mb = self.w2.inv_m[ct.b]
            var ib = self.w2.inv_i[ct.b]
            var n = ct.normal
            var t = right_perp(n)
            for p in range(ct.first, ct.first + ct.count):
                var sp = self.cross_points[p]
                var rna = cross2(sp.ra, n)
                var rnb = cross2(sp.rb, n)
                var kn = ma + mb + ia * rna * rna + ib * rnb * rnb
                sp.normal_mass = Real(1) / kn if kn > 0 else Real(0)
                var rta = cross2(sp.ra, t)
                var rtb = cross2(sp.rb, t)
                var kt = ma + mb + ia * rta * rta + ib * rtb * rtb
                sp.tangent_mass = Real(1) / kt if kt > 0 else Real(0)
                self.cross_points[p] = sp

    @always_inline
    def _cross_dv(self, a: Int, b: Int, ra: Vec2, rb: Vec2) -> Vec2:
        var va = Vec2(self.w3.v[a][0], self.w3.v[a][1]) + cross_sv(self.w3.w[a][2], ra)
        var vb = self.w2.v[b] + cross_sv(self.w2.w[b], rb)
        return vb - va

    @always_inline
    def _cross_apply(mut self, a: Int, b: Int, ra: Vec2, rb: Vec2, j: Vec2):
        """Impulse -j on the 3D body, +j on the 2D body, both in the plane."""
        var ma = self.w3.inv_m[a]
        self.w3.v[a] = self.w3.v[a] - Vec3(j[0] * ma, j[1] * ma, 0, 0)
        self.w3.w[a] = self.w3.w[a] - self.w3.inv_i[a].matvec(Vec3(0, 0, cross2(ra, j), 0))
        self.w2.v[b] = self.w2.v[b] + j * self.w2.inv_m[b]
        self.w2.w[b] = self.w2.w[b] + self.w2.inv_i[b] * cross2(rb, j)

    def _cross_solve(mut self, inv_h: Real, soft: _Soft, static_soft: _Soft, use_bias: Bool):
        for k in range(len(self.cross)):
            var ct = self.cross[k]
            var a = ct.a
            var b = ct.b
            var n = ct.normal
            var s = static_soft if ct.static_pair else soft
            var d3 = self.w3.c[a] - self.w3.c0[a]
            var dca = Vec2(d3[0], d3[1])
            var dcb = self.w2.c[b] - self.w2.c0[b]
            var dqb = rot_delta[2](self.w2.q[b], self.w2.q0[b])
            for p in range(ct.first, ct.first + ct.count):
                var sp = self.cross_points[p]
                var prb = dqb.rotate(sp.rb)
                var d = (dcb - dca) + (prb - sp.rb)
                var sep = dot2(d, n) + sp.adjusted_sep + dot2(sp.rb - sp.ra, n)
                var bias: Real = 0
                var mass_scale: Real = 1
                var impulse_scale: Real = 0
                if sep > 0:
                    bias = sep * inv_h
                elif use_bias:
                    bias = max(s.bias_rate * sep, -self.w2.max_push)
                    mass_scale = s.mass_scale
                    impulse_scale = s.impulse_scale
                var vn = dot2(self._cross_dv(a, b, sp.ra, sp.rb), n)
                var imp = -sp.normal_mass * mass_scale * (vn + bias) - impulse_scale * sp.normal_impulse
                var new_imp = max(sp.normal_impulse + imp, Real(0))
                imp = new_imp - sp.normal_impulse
                sp.normal_impulse = new_imp
                self._cross_apply(a, b, sp.ra, sp.rb, n * imp)
                self.cross_points[p] = sp
            var t = right_perp(n)
            for p in range(ct.first, ct.first + ct.count):
                var sp = self.cross_points[p]
                var vt = dot2(self._cross_dv(a, b, sp.ra, sp.rb), t)
                var imp = -sp.tangent_mass * vt
                var max_f = ct.friction * sp.normal_impulse
                var new_imp = min(max(sp.tangent_impulse + imp, -max_f), max_f)
                imp = new_imp - sp.tangent_impulse
                sp.tangent_impulse = new_imp
                self._cross_apply(a, b, sp.ra, sp.rb, t * imp)
                self.cross_points[p] = sp

    def step(mut self, dt: Real):
        """One tick of both worlds, their phases side by side so the 3D-2D
        contacts are solved in the same substeps. Each world does exactly
        what its own `step` does, so without 3D-2D contacts the result is
        that of stepping the two worlds separately."""
        if not (dt > 0):
            return
        self._apply_pending()
        self.w3._collide(dt)
        self.w2._collide(dt)
        self._cross_collide(dt)
        # one substep count for both worlds: the 2D world's
        self.w3.substeps = self.w2.substeps
        var h = dt / Real(self.w2.substeps)
        var inv_h = Real(1) / h
        var hz3 = min(self.w3.contact_hertz, Real(0.25) * Real(self.w3.substeps) / dt)
        var soft3 = _Soft.make(hz3, self.w3.contact_zeta, h)
        var static3 = _Soft.make(Real(2) * hz3, self.w3.contact_zeta, h)
        var hz = min(self.w2.contact_hertz, Real(0.25) * Real(self.w2.substeps) / dt)
        var soft = _Soft.make(hz, self.w2.contact_zeta, h)
        var static_soft = _Soft.make(Real(2) * hz, self.w2.contact_zeta, h)
        self.w3._prepare()
        self.w2._prepare()
        self._cross_prepare()
        for _ in range(self.w2.substeps):
            self.w3._integrate_velocities(h)
            self.w3._warm_start()
            self.w2._integrate_velocities(h)
            self.w2._warm_start()
            # 3D-2D contacts first, each world's own contacts after them: what
            # is solved last is kept best, and those include the floors
            self._cross_solve(inv_h, soft, static_soft, True)
            self.w3._solve(inv_h, soft3, static3, True)
            self.w2._solve(inv_h, soft, static_soft, True)
            self.w3._integrate_positions(h)
            self.w2._integrate_positions(h)
            self._cross_solve(inv_h, soft, static_soft, False)
            self.w3._solve(inv_h, soft3, static3, False)
            self.w2._solve(inv_h, soft, static_soft, False)
        self.w3._restitution()
        self.w2._restitution()
        self.w3._finalize(dt)
        self.w2._finalize(dt)
        self.w3.step_count += 1
        self.w2.step_count += 1

    def hash(self) -> UInt64:
        """Both worlds and what is stored for the lowered entities."""
        var h = self.w3.hash()
        h = (h ^ self.w2.hash()) * 0x100000001B3
        for k in range(len(self.entities)):
            var e = self.entities[k]
            if e.dim == 2 and e.native == 3:
                for x in [e.z, e.q.x, e.q.y, e.q.z, e.q.w, e.vz, e.wx, e.wy]:
                    h = _mix(h, x)
        for k in range(len(self.pending)):
            h = (h ^ UInt64(self.pending[k].index * 4 + self.pending[k].dim)) * 0x100000001B3
        return h
