"""The 3D shapes of `World[3]` (`dim_world`): sphere, box, capsule, convex
polyhedron, and for bodies that do not fall a triangle mesh or height field
(ROADMAP 17.107). Their contacts and casts are in `collide3d`, `collide_hull`
and `collide_ground`."""

from geometry.vec import Real, Vec3
from geometry.quat import Quat
from collision.collider_set import ShapeKind
from collision.manifold import Axes3
from .ground3 import Ground3
from .hull3 import Hull3

comptime HullRef = Pointer[Hull3, MutUnsafeUntrackedOrigin]
comptime GroundRef = Pointer[Ground3, MutUnsafeUntrackedOrigin]


struct Shape3(Copyable, ImplicitlyCopyable, Movable):
    """A sphere, an oriented box, a capsule or a hull. Body frame: centre at
    the origin, axes the unit axes; a capsule's axis is y. World frame
    (`placed`): `c` and the axes. A hull's vertices are in a `Hull3` that the
    world owns (`World.hull`), the triangles of a mesh or field in a `Ground3`
    (`World.mesh`, `World.field`)."""

    var kind: ShapeKind  # `sphere`, `box`, `capsule`, `hull`, `trimesh` or `heightfield`
    var h: Vec3  # half extents (box); (0, half length of the axis, 0) for a capsule
    var r: Real  # radius (sphere, capsule, rounded box); above 0 for a hull: its `core`
    var _store: Optional[Pointer[NoneType, MutUnsafeUntrackedOrigin]]  # the `Hull3` or `Ground3`; one field: a step copies shapes a lot
    var c: Vec3
    var a0: Vec3
    var a1: Vec3
    var a2: Vec3

    def __init__(out self, kind: ShapeKind, h: Vec3, r: Real):
        self.kind = kind
        self.h = h
        self.r = r
        self._store = None
        self.c = Vec3(0, 0, 0, 0)
        self.a0 = Vec3(1, 0, 0, 0)
        self.a1 = Vec3(0, 1, 0, 0)
        self.a2 = Vec3(0, 0, 1, 0)

    def axes(self) -> Axes3:
        var ax = Axes3(fill=self.a0)
        ax[1] = self.a1
        ax[2] = self.a2
        return ax^

    @staticmethod
    def sphere(r: Real) -> Self:
        return Self(ShapeKind.sphere, Vec3(r, r, r, 0), r)

    @staticmethod
    def box(hx: Real, hy: Real, hz: Real) -> Self:
        return Self(ShapeKind.box, Vec3(hx, hy, hz, 0), 0)

    @staticmethod
    def rounded_box(hx: Real, hy: Real, hz: Real, r: Real) -> Self:
        """A box of these outer half extents whose edges and corners are round
        with radius `r`. For queries (`dim_query`): not the shape of a body."""
        return Self(ShapeKind.box, Vec3(hx - r, hy - r, hz - r, 0), r)

    @staticmethod
    def capsule(r: Real, half_len: Real) -> Self:
        """What is within `r` of a line along y from -half_len to half_len."""
        return Self(ShapeKind.capsule, Vec3(0, half_len, 0, 0), r)

    @staticmethod
    def _of(hull: HullRef) -> Self:
        var s = Self(ShapeKind.hull, Vec3(0, 0, 0, 0), 0)
        s._store = hull.unsafe_bitcast[NoneType]()
        return s

    @staticmethod
    def _on(ground: GroundRef) -> Self:
        var s = Self(ShapeKind.heightfield if ground[].is_field else ShapeKind.trimesh, Vec3(0, 0, 0, 0), 0)
        s._store = ground.unsafe_bitcast[NoneType]()
        return s

    @always_inline
    def is_ground(self) -> Bool:
        """A triangle mesh or a height field."""
        return self.kind == ShapeKind.trimesh or self.kind == ShapeKind.heightfield

    def hull_ref(self) -> HullRef:
        return self._store.value().unsafe_bitcast[Hull3]()

    def ground_ref(self) -> GroundRef:
        return self._store.value().unsafe_bitcast[Ground3]()

    def ground(self) -> ref[MutUnsafeUntrackedOrigin] Ground3:
        """Of a shape that `is_ground`."""
        return self.ground_ref()[]

    def poly(self) -> ref[MutUnsafeUntrackedOrigin] Hull3:
        """Of a shape of kind `hull`."""
        return self.hull_ref()[]

    def turned(self, p: Vec3) -> Vec3:
        """The body vector `p` in world axes."""
        return self.a0 * p[0] + self.a1 * p[1] + self.a2 * p[2]

    def round(self) -> Real:
        """The shape is what is within this of its box `h`; a sphere's is not
        told this way."""
        return self.r if self.kind == ShapeKind.capsule else 0

    @staticmethod
    def _with(s: Self, h: Vec3, r: Real) -> Self:
        var t = s
        t.h = h
        t.r = r
        return t

    def placed(self, origin: Vec3, q: Quat) -> Self:
        var s = self
        s.c = origin
        s.a0 = q.rotate(Vec3(1, 0, 0, 0))
        s.a1 = q.rotate(Vec3(0, 1, 0, 0))
        s.a2 = q.rotate(Vec3(0, 0, 1, 0))
        return s

    def bounds(self) -> Tuple[Vec3, Vec3]:
        if self.kind == ShapeKind.sphere:
            var e = Vec3(self.r, self.r, self.r, 0)
            return (self.c - e, self.c + e)
        if self.kind == ShapeKind.capsule:
            var e = abs(self.a1) * self.h[1] + Vec3(self.r, self.r, self.r, 0)
            return (self.c - e, self.c + e)
        if self.kind == ShapeKind.hull:
            var lo = Vec3(Real.max, Real.max, Real.max, 0)
            var hi = -lo
            for p in self.poly().v:
                var x = self.turned(p)
                lo = min(lo, x)
                hi = max(hi, x)
            return (self.c + lo, self.c + hi)
        var h = self.h
        var c = self.c
        if self.is_ground():
            ref g = self.ground()
            h = (g.hi - g.lo) * Real(0.5)
            c = c + self.turned((g.hi + g.lo) * Real(0.5))
        var e = abs(self.a0) * h[0] + abs(self.a1) * h[1] + abs(self.a2) * h[2]
        if self.r > 0:
            e = e + Vec3(self.r, self.r, self.r, 0)
        return (c - e, c + e)
