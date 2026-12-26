"""The 3D shapes of `World[3]` (`dim_world`): sphere, box, capsule
(ROADMAP 17.107). Their contacts and casts are in `collide3d`."""

from geometry.vec import Real, Vec3
from geometry.quat import Quat
from collision.collider_set import ShapeKind
from collision.manifold import Axes3


struct Shape3(Copyable, ImplicitlyCopyable, Movable):
    """A sphere, an oriented box or a capsule. Body frame: centre at the
    origin, axes the unit axes; a capsule's axis is y. World frame
    (`placed`): `c` and the axes."""

    var kind: ShapeKind  # `sphere`, `box` or `capsule`
    var h: Vec3  # half extents (box); (0, half length of the axis, 0) for a capsule
    var r: Real  # radius (sphere, capsule)
    var c: Vec3
    var a0: Vec3
    var a1: Vec3
    var a2: Vec3

    def __init__(out self, kind: ShapeKind, h: Vec3, r: Real):
        self.kind = kind
        self.h = h
        self.r = r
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
    def capsule(r: Real, half_len: Real) -> Self:
        """What is within `r` of a line along y from -half_len to half_len."""
        return Self(ShapeKind.capsule, Vec3(0, half_len, 0, 0), r)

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
        var s = Self(self.kind, self.h, self.r)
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
        var e = abs(self.a0) * self.h[0] + abs(self.a1) * self.h[1] + abs(self.a2) * self.h[2]
        return (self.c - e, self.c + e)
