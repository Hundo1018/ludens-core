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

  * `lower`: the shadow would overlap a body already on the plane;
  * `raise_up`: the place in 3D is taken by another body; or the entity was
    made in 2D (those cannot become 3D yet).

Call `lower` / `raise_up` between steps. Gravity and forces act on a
lowered entity with their in-plane components only (row 13). 3D and 2D
entities do not touch each other yet (rows 7 and 8 are the next step).
"""

from std.math import sqrt
from geometry.vec import Real, Vec2, Vec3
from geometry.quat import Quat
from .shape2d import Poly2, Rot2, cross2
from .dim_world import World, Shape3, BodyId, SHAPE3_SPHERE, MOTION_DYNAMIC, shape_place, _mix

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
    projected corners for a box (counter-clockwise, 4 or 6 vertices)."""
    if s.kind == SHAPE3_SPHERE:
        return Poly2.circle(Vec2(0, 0), s.r)
    var pts = List[Vec2]()
    for k in range(8):
        var sx = Real(1) if (k & 1) != 0 else Real(-1)
        var sy = Real(1) if (k & 2) != 0 else Real(-1)
        var sz = Real(1) if (k & 4) != 0 else Real(-1)
        var p = q.rotate(Vec3(sx * s.h[0], sy * s.h[1], sz * s.h[2], 0))
        pts.append(Vec2(p[0], p[1]))
    return Poly2.polygon(_hull(pts))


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


struct MixedWorld(Movable):
    var w3: World[3]
    var w2: World[2]  # the plane z = 0
    var entities: List[_Entity]
    var refused: Int  # requests refused so far

    def __init__(out self, gravity: Vec3):
        self.w3 = World[3](gravity)
        self.w2 = World[2](Vec2(gravity[0], gravity[1]))
        self.entities = List[_Entity]()
        self.refused = 0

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
        if self.w2.overlaps(placed):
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
        self.w3.remove_body(e.body)
        e.body = b
        e.dim = 2
        self.entities[id.index] = e
        return DIM_OK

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
        self.w2.remove_body(e.body)
        e.body = b
        e.dim = 3
        self.entities[id.index] = e
        return DIM_OK

    def step(mut self, dt: Real):
        self.w3.step(dt)
        self.w2.step(dt)

    def hash(self) -> UInt64:
        """Both worlds and what is stored for the lowered entities."""
        var h = self.w3.hash()
        h = (h ^ self.w2.hash()) * 0x100000001B3
        for k in range(len(self.entities)):
            var e = self.entities[k]
            if e.dim == 2 and e.native == 3:
                for x in [e.z, e.q.x, e.q.y, e.q.z, e.q.w, e.vz, e.wx, e.wy]:
                    h = _mix(h, x)
        return h
