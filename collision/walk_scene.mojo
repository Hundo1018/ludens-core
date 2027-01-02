"""What a kinematic character asks of the world it walks in, over the
dimension (ROADMAP 17.107 step 4).

`gameplay.character` and `gameplay.movement` are one program for 2D and 3D.
They see the world through `WalkScene`: the first thing a capsule or a box
meets along a way, what it overlaps, a ray, and how the bodies it touches
move. `physics.solver6.ContactScene6` is one (`Dim = 3`);
`gameplay.world_walk.WorldWalk` makes one of `physics2d.dim_world.World[D]`.

What a scene does not have is empty there: no 3D scene has tile cells, so
`cell` is -1, and `ContactScene6` has no one-way floors, so `one_way` is False.
"""

from geometry.quat import Quat
from geometry.vec import PadW, Real, WorldType

comptime WalkV[d: Int] = SIMD[WorldType, PadW[d]]


@fieldwise_init
struct WalkShape[D: Int](Copyable, ImplicitlyCopyable, Movable):
    """A capsule along `axis` (`half_height` from its centre to the centre of
    a round end), or with `rounding >= 0` the box of the same extents."""

    var axis: WalkV[Self.D]
    var half_height: Real
    var radius: Real
    var rounding: Real
    var orient: Quat  # a 3D box: takes +y to the character's up

    def is_box(self) -> Bool:
        return self.rounding >= 0


@fieldwise_init
struct WalkFilter(Copyable, ImplicitlyCopyable, Movable):
    var mask: UInt32  # categories that block
    var own: Int  # the slot of the body that stands for the character; -1 = none
    var through: Bool  # one-way floors do not hold (dropping through one)

    @staticmethod
    def all() -> Self:
        return Self(0xFFFFFFFF, -1, False)


struct WalkHit[D: Int](Copyable, ImplicitlyCopyable, Movable):
    """`t` is the way travelled along the unit direction; `normal` points out
    of what was hit."""

    var hit: Bool
    var body: Int  # slot; -1 = none (a tile)
    var cell: Int  # tile cell; -1 = none
    var one_way: Bool
    var t: Real
    var point: WalkV[Self.D]
    var normal: WalkV[Self.D]
    var start_solid: Bool

    def __init__(out self):
        """A miss."""
        self.hit = False
        self.body = -1
        self.cell = -1
        self.one_way = False
        self.t = 0
        self.point = WalkV[Self.D](0)
        self.normal = WalkV[Self.D](0)
        self.start_solid = False

    def __init__(out self, body: Int, t: Real, point: WalkV[Self.D], normal: WalkV[Self.D], start_solid: Bool = False):
        self = Self()
        self.hit = True
        self.body = body
        self.t = t
        self.point = point
        self.normal = normal
        self.start_solid = start_solid


@fieldwise_init
struct WalkPush[D: Int](Copyable, ImplicitlyCopyable, Movable):
    var normal: WalkV[Self.D]  # out of what is overlapped
    var depth: Real


trait WalkScene:
    """The world of a character of dimension `Dim`. Directions are unit."""

    comptime Dim: Int

    def walk_cast(
        self, s: WalkShape[Self.Dim], at: WalkV[Self.Dim], d: WalkV[Self.Dim], dist: Real, f: WalkFilter
    ) -> WalkHit[Self.Dim]:
        """The first thing `s`, centred at `at`, meets within `dist` along `d`."""
        ...

    def walk_overlaps(self, s: WalkShape[Self.Dim], at: WalkV[Self.Dim], f: WalkFilter) -> List[WalkPush[Self.Dim]]:
        """A push out of each thing `s` overlaps."""
        ...

    def walk_ray(self, o: WalkV[Self.Dim], d: WalkV[Self.Dim], dist: Real, f: WalkFilter) -> WalkHit[Self.Dim]:
        ...

    def walk_rays(
        self, o: List[WalkV[Self.Dim]], d: WalkV[Self.Dim], dist: Real, f: WalkFilter
    ) -> List[WalkHit[Self.Dim]]:
        """One ray along `d` from each of `o`."""
        ...

    def walk_bodies(self) -> Int:
        """Slots run from 0 up to this."""
        ...

    def walk_alive(self, body: Int) -> Bool:
        """False for the slot of a removed body."""
        ...

    def walk_point(self, body: Int, local: WalkV[Self.Dim]) -> WalkV[Self.Dim]:
        """A point of the body's frame, in the world."""
        ...

    def walk_dynamic(self, body: Int) -> Bool:
        ...

    def walk_moves(self, body: Int) -> Bool:
        """Dynamic or kinematic: it carries what stands on it."""
        ...

    def walk_velocity(self, body: Int, p: WalkV[Self.Dim]) -> WalkV[Self.Dim]:
        """The velocity of the body's material at the world point `p`."""
        ...

    def walk_turn(self, body: Int, up: WalkV[Self.Dim]) -> Real:
        """How fast the body turns about `up` (rad/s); 0 in 2D, where no body
        can."""
        ...

    def walk_shove(mut self, body: Int, d: WalkV[Self.Dim], speed: Real, share: Real, at: WalkV[Self.Dim]) -> Bool:
        """Bring the speed of a dynamic body at `at` along `d` toward `speed`
        (`share` of the difference, as if it were free). False when it is not
        dynamic or already that fast."""
        ...
