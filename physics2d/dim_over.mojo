"""Where a 3D body lies over a 2D shape (ROADMAP 17.107).

Seen along the normal of a plane, a convex 3D body has a lower surface: what
of it is nearest the plane. `points_over` gives the corners of the part of that
surface which is over a 2D shape of the plane. Each has a height, and between
them the surface is flat, so its lowest place over the shape is one of them:

  * the body's own corners over the shape;
  * where an edge of the lower surface crosses the shape's outline;
  * the shape's own corners under a face of the body.

The first and the last alone are not enough: a plank across a narrower plate
has neither. (The same three kinds are what a box-box manifold gets by
clipping a face against the sides of another.)

The 2D shape is a plate without thickness, and each point has the normal that
two such solids have there. A corner of the body stands on the plate: the
plane's normal. A face of the body lies on the plate's rim: the face's normal,
so a plank over the rim slides down its own slope. An edge between two such
faces crosses the rim: the normal of both lines, as far as it is between those
of the two faces. A ball touches the plate's nearest point.

Where the body's surface goes down from the rim over the plate, the two are
nearer somewhere else, and the rim has no such normal. Such a point is kept
when the plane through it, at right angles to its normal, still parts the two
bodies: a plank that comes down 10 degrees off level needs the rim on both
sides, or it turns through the plate in one tick. When it does not part them
it is dropped: beside a plate's corner, the point under the next face of a
plank that tipped over the rim stopped its fall by 0.34 m/s in a tick.

The rules ask the plate only for what a `Sheet` can tell, so the solid cells
of a tile map under the body, which have holes, hold it by the same ones
(`dim_tiles.TileSheet`).

`plate_gap` is the distance of a 3D body from such a plate, and `plate_cast`
finds where a body that moves without turning first touches one.
"""

from std.math import sqrt
from geometry.vec import Real, Vec2, Vec3, dot, cross
from geometry.gjk import Support3
from geometry.gjk_distance import support_distance
from geometry.support import SupportBox
from collision.collider_set import ShapeKind
from .shape2d import Poly2, cross_sv, dot2, left_perp, len2, norm2
from .collide2d import SPECULATIVE, LINEAR_SLOP
from .distance2d import CAST_TOLERANCE
from .capsule3 import capsule_chord
from .collide_hull import hull_support
from .hull_plane import hull_chord
from .dim_world import Shape3
from .flyby import flies_past, outside

comptime FACE_DEPTH: Real = 0.02
"""A 3D body reaches at most this far past the plane where it lies on a 2D
shape. Deeper over the shape it is passing through the plane beside it, and its
cross-section meets the shape there."""

comptime RIM_SLACK: Real = 0.5 * LINEAR_SLOP  # a corner this far outside the outline still counts as over the shape
comptime OVER_MAX = 32  # no pair has more points than this
comptime _WALL: Real = 0.02  # a face whose normal is this near to the plane (cosine) has nothing under it
comptime _FALLS: Real = 0.1  # m/s: a corner that a plate holds up does not come down as fast as this
comptime _LEVEL: Real = 0.087  # sine of 5 degrees: so far from level, a body that lies flat still rests on both sides of a shape
comptime _COS_45: Real = 0.70710678
comptime _SAME_PLACE: Real = 0.02  # two places on a capsule's axis, relative to its radius
comptime _APART_BY: Real = 0.1  # and two that need a point each

comptime STEEPEST: Real = 0.25881905
"""What lies on a rim has a normal within 75 degrees (this is the cosine) of
the plane's. Steeper, it stands beside the 2D shape, and its cross-section
meets it."""


trait Sheet:
    """What of a plane a 3D body can lie on, without thickness: one 2D shape
    (`Plate`), or the solid cells of a tile map under the body."""

    comptime one_piece: Bool
    """It is convex: what is over it at both ends is over it all the way."""

    def over(self, p: Vec2) -> Bool:
        """Is the point in it, or at most `RIM_SLACK` beside it?"""
        ...

    def holds(self, p: Vec2) -> Bool:
        """Is the point in it?"""
        ...

    def rims(self) -> Int:
        """How many parts of its outline `cut` knows."""
        ...

    def cut(self, rim: Int, p: Vec2, d: Vec2) -> _Span:
        """The part of the line p + t d inside it, as far as this part of the
        outline ends it."""
        ...

    def corners(self) -> Int:
        """How many points of its outline have it as their hull."""
        ...

    def corner(self, k: Int) -> Vec2:
        ...

    def ways(self, k: Int) -> Tuple[Vec2, Vec2]:
        """From corner k into it along both sides (unit vectors)."""
        ...

    def is_round(self) -> Bool:
        """Its corners are only some of the points of a round outline."""
        ...

    def farthest(self, d: Vec2) -> Vec2:
        """Its point farthest along the unit vector `d`, for a round one."""
        ...

    def nears(self) -> Int:
        """How many points `nearest` may have."""
        ...

    def nearest(self, k: Int, p: Vec2) -> Optional[Tuple[Vec2, Vec2]]:
        """A point of its outline than which none beside it is nearer to `p`,
        which is not in it, and which way the outline runs there: 0 at a
        corner, and for one that is in one piece."""
        ...

    def passed_by(self, look: Above, within: Real) -> Bool:
        """Does the centre of a ball stay farther than this from it in this
        tick? False when it does not know."""
        ...

    def keeps(self, s: Shape3, look: Above, q: Vec2, height: Real) -> Bool:
        """Does it hold the placed body `s`, which is `height` above its point
        `q`?"""
        ...


@fieldwise_init
struct Above(Copyable, ImplicitlyCopyable, Movable):
    """A plane as a 3D body sees it from one side, in this tick, with one of
    its 2D bodies."""

    var u: Vec3  # the plane's axes
    var v: Vec3
    var toward: Vec3  # its normal on the 3D body's side
    var at: Vec2  # the 3D body's centre in the plane
    var height: Real  # and above it, on that side
    var vel: Vec3  # the 3D body's velocity and spin
    var spin: Vec3
    var at2: Vec2  # the 2D body's centre, velocity and spin
    var vel2: Vec2
    var spin2: Real
    var dt: Real
    var reach: Real  # at most this much nearer can a point of one body come to one of the other in the tick
    var go: Vec2  # `at` is this far ahead of the 3D body, where it comes down (`arriving`)
    var came: Real  # and this much later

    def arriving(self, extent: Real) -> Self:
        """The same with the 3D body where it comes down in this tick, against
        the 2D body, when that is far from here. `extent`: how far it reaches
        towards the plane. A rod at 50 m/s that came down 0.5 m farther along
        a plate was held at the points over the plate when the tick began, on
        one side of its centre, and turned (#332)."""
        var out = self
        var falls = -dot(self.vel, self.toward)
        var gap = self.height - extent
        if gap <= 0 or falls * self.dt <= gap:
            return out
        var t = gap / falls
        var go = (Vec2(dot(self.vel, self.u), dot(self.vel, self.v)) - self.vel2 - cross_sv(self.spin2, self.at - self.at2)) * t
        if dot2(go, go) > LINEAR_SLOP * LINEAR_SLOP:
            out.at = self.at + go
            out.go = go
            out.came = t
        return out

    @always_inline
    def down(self, r: Vec3) -> Vec2:
        """The point of the plane under the 3D body's point at `r` from its
        centre."""
        return self.at + Vec2(dot(r, self.u), dot(r, self.v))

    @always_inline
    def level(self, r: Vec3, height: Real) -> OverPoint:
        """The 3D body's point at `r`, held along the plane's normal.

        `soon` counts what the point does when another one lands first: a rod
        goes round the end that landed, and the other end, which may have
        gone up until then, comes down at up to 1.75 times the speed of the
        centre."""
        var falls = max(-dot(self.vel + cross(self.spin, r), self.toward), -2 * dot(self.vel, self.toward), Real(0))
        return OverPoint(r, self.toward, Vec2(0, 0), True, height, height - falls * self.dt, self.go)

    @always_inline
    def lands[S: Sheet](self, s: Shape3, r: Vec3, height: Real, sheet: S, over: Bool) -> Bool:
        """Does the sheet hold the corner of the box `s` at `r`? `over`: it is
        over the sheet now. One that comes down counts where it is when it is
        down, `LINEAR_SLOP` below the plane, or at the end of the tick: what
        slides off a plate goes down past the rim, and the plane stopped it
        there and turned it."""
        var v = self.vel + cross(self.spin, r)
        var falls = -dot(v, self.toward)
        if falls < _FALLS:
            return over
        var t = max(min(max(height + LINEAR_SLOP, Real(0)) / falls, self.dt) - self.came, Real(0))
        var p = self.down(r)
        var go = (Vec2(dot(v, self.u), dot(v, self.v)) - self.vel2 - cross_sv(self.spin2, p - self.at2)) * t
        if dot2(go, go) < 1e-8:
            return over
        if S.one_piece or not sheet.holds(p + go):
            return sheet.holds(p + go)
        # there may be tiles there that the box is beside
        var then = self
        then.at = self.at + go
        return sheet.keeps(s, then, p + go, height)

    @always_inline
    def sinks(self, normal: Vec3, into: Vec2) -> Bool:
        """From a point of the rim, does the surface with the inward `normal`
        go down along `into`, over the shape? Then the body is nearer to the
        shape there, and the rim has no such normal."""
        return dot(normal, self.u) * into[0] + dot(normal, self.v) * into[1] > _LEVEL

    def misses(self, d: Vec3, along: Vec2, r: Real) -> Bool:
        """Does a ball with radius `r` go past a point of the outline in this
        tick, without touching it? Its centre is at `d` from there now, and
        the outline runs `along`, 0 at a corner."""
        var a = self.u * along[0] + self.v * along[1]
        var v = self.vel - self.u * self.vel2[0] - self.v * self.vel2[1]
        v = v - a * dot(v, a)
        var l = dot(v, v)
        var q = d + v * (min(max(-dot(d, v) / l, Real(0)), self.dt) if l > 0 else Real(0))
        return dot(q, q) > (r + SPECULATIVE) * (r + SPECULATIVE)

    @always_inline
    def rim(self, r: Vec3, height: Real, normal: Vec3) -> OverPoint:
        """A point of the plate's rim at `height` under the 3D body's point at
        `r`, where the surface has the inward unit `normal`."""
        var n2 = Vec2(dot(normal, self.u), dot(normal, self.v))
        if dot2(n2, n2) < 1e-12:
            return self.level(r, height)
        var sep = height * dot(normal, self.toward)
        # the gap now, before the body has moved along the plane
        return self.slanted(r - self.toward * height + normal * sep, sep - dot2(n2, self.go), normal, n2)

    @always_inline
    def slanted(self, r: Vec3, sep: Real, normal: Vec3, n2: Vec2) -> OverPoint:
        var closing = dot(self.vel + cross(self.spin, r), normal) - dot2(self.vel2 + cross_sv(self.spin2, self.down(r) - self.at2), n2)
        return OverPoint(r, normal, n2, False, sep, sep + min(closing, Real(0)) * self.dt, self.go)


@fieldwise_init
struct OverPoint(Copyable, ImplicitlyCopyable, Movable):
    var r: Vec3  # from the 3D body's centre, world axes
    var normal: Vec3  # from the plate into the 3D body
    var n2: Vec2  # its part in the plane, plane axes
    var level: Bool  # `normal` is the plane's, and n2 is 0
    var sep: Real  # distance along the normal, below 0 inside
    var soon: Real  # at the end of the tick, if they come nearer; else `sep`
    var go: Vec2  # how far the 3D body moves along the plane before it is held there


def nearest_on(s: Poly2, p: Vec2) -> Vec2:
    """The point of a placed 2D shape that is nearest to a point outside it."""
    var core = s.vert(0)
    var near = dot2(p - core, p - core)
    for k in range(s.count if s.count > 1 else 0):
        var a = s.vert(k)
        var e = s.vert(k + 1 if k + 1 < s.count else 0) - a
        var l = dot2(e, e)
        var t = min(max(dot2(p - a, e) / l, Real(0)), Real(1)) if l > 0 else Real(0)
        var q = a + e * t
        var d = dot2(p - q, p - q)
        if d < near:
            near = d
            core = q
    return core + norm2(p - core) * s.radius if s.radius > 0 else core


def farthest_on(s: Poly2, d: Vec2) -> Vec2:
    """The point of a placed 2D shape that is farthest along the unit vector d."""
    var best = 0
    for k in range(1, s.count):
        if dot2(s.vert(k), d) > dot2(s.vert(best), d):
            best = k
    return s.vert(best) + d * s.radius


@fieldwise_init
struct _Span(Copyable, ImplicitlyCopyable, Movable):
    """The part of the line p + t d inside a 2D shape: from t0 to t1 (none
    when t0 > t1), and the outline's normals there."""

    var t0: Real
    var t1: Real
    var n0: Vec2
    var n1: Vec2

    @staticmethod
    def none() -> Self:
        return Self(1e30, -1e30, Vec2(0, 0), Vec2(0, 0))

    def join(self, o: Self) -> Self:
        """Of two shapes that make a convex one together."""
        if o.t0 > o.t1:
            return self
        if self.t0 > self.t1:
            return o
        var s = self
        if o.t0 < s.t0:
            s.t0 = o.t0
            s.n0 = o.n0
        if o.t1 > s.t1:
            s.t1 = o.t1
            s.n1 = o.n1
        return s


def _side(s: _Span, n: Vec2, off: Vec2, d: Vec2) -> _Span:
    """The span cut by the half plane with outward normal n; `off` goes from
    a point of its edge to p."""
    var out = s
    var beyond = dot2(n, off)
    var go = dot2(n, d)
    if go > 0:
        var t = -beyond / go
        if t < out.t1:
            out.t1 = t
            out.n1 = n
    elif go < 0:
        var t = -beyond / go
        if t > out.t0:
            out.t0 = t
            out.n0 = n
    elif beyond > 0:
        return _Span.none()
    return out


def _disc(c: Vec2, r: Real, p: Vec2, d: Vec2) -> _Span:
    var o = p - c
    var a = dot2(d, d)
    var b = dot2(d, o)
    var k = dot2(o, o) - r * r
    if a == 0:
        return _Span(-1e30, 1e30, Vec2(0, 0), Vec2(0, 0)) if k <= 0 else _Span.none()
    var disc = b * b - a * k
    if disc < 0:
        return _Span.none()
    var root = sqrt(disc)
    var t0 = (-b - root) / a
    var t1 = (-b + root) / a
    return _Span(t0, t1, norm2(o + d * t0), norm2(o + d * t1))


def _span(s: Poly2, p: Vec2, d: Vec2) -> _Span:
    """The part of the line p + t d inside a placed 2D shape."""
    var all = _Span(-1e30, 1e30, Vec2(0, 0), Vec2(0, 0))
    var out = _Span.none()
    if s.count > 2:
        out = all
        for k in range(s.count):
            out = _side(out, s.norm(k), p - s.vert(k), d)
    if s.radius == 0:
        return out
    # rounded: the core, a strip along each edge and a disc at each vertex
    for k in range(s.count):
        var a = s.vert(k)
        out = out.join(_disc(a, s.radius, p, d))
        if s.count == 1 or (s.count == 2 and k == 1):
            continue
        var b = s.vert(k + 1 if k + 1 < s.count else 0)
        var n = s.norm(k)
        var t = left_perp(n)
        var strip = _side(all, n, p - a - n * s.radius, d)
        strip = _side(strip, -n, p - a + n * (s.radius if s.count == 2 else Real(0)), d)
        strip = _side(strip, -t, p - a, d)
        strip = _side(strip, t, p - b, d)
        out = out.join(strip)
    return out


def rim_count(s: Poly2) -> Int:
    """How many points `rim_point` has for the shape."""
    if s.count == 1:
        return 8
    if s.count == 2:
        return 10
    return s.count if s.radius == 0 else 3 * s.count


def rim_point(s: Poly2, k: Int) -> Vec2:
    """Points of a placed 2D shape's outline whose hull is the shape: a
    polygon's vertices; 8 around a circle and 5 around each end of a capsule,
    which turn with the body (their hull is up to 7.6 % of the radius inside)."""
    if s.count == 1:
        var n = s.norm(0)
        var t = left_perp(n)
        var d = n if k & 4 == 0 else -n
        var e = t if k & 4 == 0 else -t
        if k & 3 == 1:
            d = (d + e) * _COS_45
        elif k & 3 == 2:
            d = e
        elif k & 3 == 3:
            d = (e - d) * _COS_45
        return s.vert(0) + d * s.radius
    if s.count == 2:
        var end = k // 5
        var n = s.norm(0)
        var t = left_perp(n) * (Real(-1) if end == 0 else Real(1))
        var d = n
        var m = k % 5
        if m == 1:
            d = -n
        elif m == 2:
            d = t
        elif m == 3:
            d = (t + n) * _COS_45
        elif m == 4:
            d = (t - n) * _COS_45
        return s.vert(end) + d * s.radius
    if s.radius == 0:
        return s.vert(k)
    var i = k // 3
    var before = s.norm(i - 1 if i > 0 else s.count - 1)
    var after = s.norm(i)
    var d = before if k % 3 == 0 else (after if k % 3 == 1 else norm2(before + after))
    return s.vert(i) + d * s.radius


def rim_ways(s: Poly2, k: Int) -> Tuple[Vec2, Vec2]:
    """From `rim_point` k into the shape: along the two edges of a polygon's
    vertex, to the middle of a round part."""
    if s.count > 2 and s.radius == 0:
        # an edge runs along left_perp of its normal
        return (left_perp(s.norm(k)), -left_perp(s.norm(k - 1 if k > 0 else s.count - 1)))
    var at = s.vert(0) if s.count == 1 else (s.vert(k // 5) if s.count == 2 else s.vert(k // 3))
    var d = (at - rim_point(s, k)) * (Real(1) / s.radius)
    return (d, d)


def _entry(box: Shape3, start: Vec3, along: Vec3) -> Tuple[Real, Int]:
    """How far along the unit vector `along` a line enters the placed box,
    and through a face of which axis; it starts at `start` from the box's
    centre. `Real.max` when it misses."""
    var t_in: Real = -1e30
    var t_out: Real = 1e30
    var face = 0
    for ax in range(3):
        var axis = box.a0 if ax == 0 else (box.a1 if ax == 1 else box.a2)
        var o = dot(start, axis)
        var d = dot(along, axis)
        if abs(d) < 1e-9:
            if abs(o) > box.h[ax]:
                return (Real.max, 0)
            continue
        var t0 = (-box.h[ax] - o) / d
        var t1 = (box.h[ax] - o) / d
        if min(t0, t1) > t_in:
            t_in = min(t0, t1)
            face = ax
        t_out = min(t_out, max(t0, t1))
    return (t_in, face) if t_in <= t_out else (Real.max, 0)


def top_over(s: Shape3, look: Above, q: Vec2, height: Real) -> Real:
    """How high the upper surface of the placed body is over point `q` of the
    plane, over which its lower one is at `height`."""
    var off = q - look.at
    if s.kind == ShapeKind.sphere:
        var left = s.r * s.r - dot2(off, off)
        return look.height + sqrt(left) if left > 0 else height
    var start = look.u * off[0] + look.v * off[1] - look.toward * look.height
    if s.kind == ShapeKind.capsule:
        var inside = capsule_chord(s, s.c + start, look.toward)
        return inside.value()[1] if inside else height
    if s.kind == ShapeKind.hull:
        var c = hull_chord(s, start, look.toward)
        return c.t1 if c.t0 <= c.t1 else height
    var down = _entry(s, start, -look.toward)[0]
    return -down if down != Real.max else height


def points_over[S: Sheet](s: Shape3, look: Above, sheet: S, mut out: List[OverPoint], deep: Real = FACE_DEPTH) -> Bool:
    """Does the placed 3D shape lie on the sheet in this tick, or above it?
    Then `out` has the points that hold it: those that are, or can come,
    within `SPECULATIVE`. Not when the sheet is deeper than `deep` in the body
    anywhere."""
    out.clear()
    if s.kind == ShapeKind.sphere:
        _ball_over(s, look, sheet, out, deep)
    elif s.kind == ShapeKind.capsule:
        if not _capsule_over(s, look, sheet, out, deep):
            return False
    elif s.kind == ShapeKind.hull:
        if not _hull_over(s, look, sheet, out, deep):
            return False
    elif not _box_over(s, look, sheet, out, deep):
        return False
    return len(out) > 0


def _ball_over[S: Sheet](s: Shape3, look: Above, sheet: S, mut out: List[OverPoint], deep: Real):
    var r = s.r
    if sheet.passed_by(look, r + SPECULATIVE):
        return
    if sheet.holds(look.at):
        var p = look.level(look.toward * -r, look.height - r)
        if p.soon <= SPECULATIVE and p.sep > -deep and sheet.keeps(s, look, look.at, p.sep):
            out.append(p)
        return
    for k in range(sheet.nears()):
        # the sheet's nearest point there is on its rim
        var q = sheet.nearest(k, look.at)
        if not q:
            continue
        var off = look.at - q.value()[0]
        var d = look.u * off[0] + look.v * off[1] + look.toward * look.height
        var l = sqrt(dot(d, d))
        if look.height < STEEPEST * l or l == 0:
            continue
        if not S.one_piece and look.misses(d, q.value()[1], r):
            continue  # it flies through a hole
        var n = d * (Real(1) / l)
        var again = False  # where two parts of the outline end in one point
        for o in out:
            again = again or dot(o.normal, n) > Real(1) - Real(1e-5)
        if again:
            continue
        var p = look.slanted(n * -r, l - r, n, off * (Real(1) / l))
        if p.soon <= SPECULATIVE and p.sep > -deep and sheet.keeps(s, look, q.value()[0], p.sep):
            out.append(p)


struct _Along[origin: Origin[mut=False], S: Sheet](Movable):
    """A capsule over a sheet, asked at one place of its axis after the
    other: there it is a ball. `points_over` for it."""

    var s: Shape3
    var look: Above
    var sheet: Pointer[Self.S, Self.origin]
    var deep: Real
    var flat: Vec2  # the axis in the plane
    var up: Real  # and along the normal
    var at: List[Real]  # where on the axis the points found are

    def __init__(out self, s: Shape3, look: Above, ref[Self.origin] sheet: Self.S, deep: Real):
        self.s = s
        self.look = look
        self.sheet = Pointer(to=sheet)
        self.deep = deep
        self.flat = Vec2(dot(s.a1, look.u), dot(s.a1, look.v))
        self.up = dot(s.a1, look.toward)
        self.at = List[Real]()

    @always_inline
    def nearest_to(self, q: Vec2) -> Real:
        """The place of the axis nearest to a point of the plane."""
        return min(max(dot2(q - self.look.at, self.flat) - self.look.height * self.up, -self.s.h[1]), self.s.h[1])

    def slope(self, t: Real) -> Real:
        """How fast the distance (squared, half) from the sheet grows along
        the axis; it never falls when the sheet is in one piece."""
        var p = self.look.at + self.flat * t
        var out = (self.look.height + self.up * t) * self.up
        if not self.sheet[].holds(p):
            var q = self.sheet[].nearest(0, p)
            if q:
                out += dot2(p - q.value()[0], self.flat)
        return out

    def ball(mut self, t: Real, mut out: List[OverPoint]) -> Bool:
        """Adds where the ball at place `t` of the axis touches the sheet, when
        no other place is nearer to that point. False when it is too deep."""
        var arm = self.s.a1 * t
        var r = self.s.r
        var p = self.look.at + self.flat * t
        var height = self.look.height + self.up * t
        if self.sheet[].holds(p):
            var held = self.look.level(arm + self.look.toward * -r, height - r)
            if not self.sheet[].keeps(self.s, self.look, p, held.sep):
                return True
            self._add(held, t, out)
            return held.sep > -self.deep
        for k in range(self.sheet[].nears()):
            var q = self.sheet[].nearest(k, p)
            if not q:
                continue
            var off = p - q.value()[0]
            var d = self.look.u * off[0] + self.look.v * off[1] + self.look.toward * height
            var l = sqrt(dot(d, d))
            if height < STEEPEST * l or l == 0 or l - r > SPECULATIVE + self.look.reach:
                continue
            if abs(self.nearest_to(q.value()[0]) - t) > _SAME_PLACE * r:
                continue
            if not Self.S.one_piece:
                var there = self.look
                there.vel = there.vel + cross(there.spin, arm)
                if there.misses(d, q.value()[1], r):
                    continue  # it flies through a hole
            var n = d * (Real(1) / l)
            var held = self.look.slanted(arm - n * r, l - r, n, off * (Real(1) / l))
            if not self.sheet[].keeps(self.s, self.look, q.value()[0], held.sep):
                continue
            self._add(held, t, out)
            if held.sep <= -self.deep:
                return False
        return True

    def _add(mut self, held: OverPoint, t: Real, mut out: List[OverPoint]):
        if held.soon > SPECULATIVE:
            return
        for k in range(len(out)):
            if abs(self.at[k] - t) < _APART_BY * self.s.r and dot(out[k].normal, held.normal) > Real(0.999):
                return
        out.append(held)
        self.at.append(t)


def _capsule_over[S: Sheet](s: Shape3, look: Above, sheet: S, mut out: List[OverPoint], deep: Real) -> Bool:
    """A capsule is a ball at every place of its axis, and rests on the sheet
    with those at its two ends, where the axis crosses the outline, beside the
    sheet's corners, and at the nearest place of all."""
    var c = _Along(s, look, sheet, deep)
    var hl = s.h[1]
    if look.height - abs(c.up) * hl - s.r > SPECULATIVE + look.reach:
        return True
    if not c.ball(-hl, out) or not c.ball(hl, out):
        return False
    if dot2(c.flat, c.flat) > 1e-6:
        for rim in range(sheet.rims()):
            var in_ = sheet.cut(rim, look.at, c.flat)
            if in_.t0 > in_.t1:
                continue
            for end in range(2):
                var t = in_.t0 if end == 0 else in_.t1
                if abs(t) > 1e29:
                    continue
                # the place nearest to the line of the rim there
                var away = dot2(c.flat, in_.n0 if end == 0 else in_.n1)
                var g = away * away + c.up * c.up
                if g < 1e-6:
                    continue
                t -= (look.height + c.up * t) * c.up / g
                if abs(t) < hl and not c.ball(t, out):
                    return False
    for k in range(sheet.corners()):
        var t = c.nearest_to(sheet.corner(k))
        if abs(t) < hl and not c.ball(t, out):
            return False
    if sheet.is_round() and c.slope(-hl) < 0 and c.slope(hl) > 0:
        var lo = -hl
        var hi = hl
        for _ in range(24):
            var mid = Real(0.5) * (lo + hi)
            if c.slope(mid) < 0:
                lo = mid
            else:
                hi = mid
        return c.ball(Real(0.5) * (lo + hi), out)
    return True


struct _Under(Movable):
    """The corners of the part of the sheet that is under the box, and the
    least height of the box over it."""

    var at: Array[Vec2, 64]  # a plate has at most 40
    var more: List[Vec2]
    var count: Int
    var floor: Real

    def __init__(out self):
        self.at = Array[Vec2, 64](fill=Vec2(0, 0))
        self.more = List[Vec2]()
        self.count = 0
        self.floor = Real.max

    @always_inline
    def add(mut self, q: Vec2, height: Real):
        self.floor = min(self.floor, height)
        if self.count < 64:
            self.at[self.count] = q
            self.count += 1
        else:
            self.more.append(q)

    def parted(self, look: Above, held: _Held) -> Bool:
        """Once the box has come down on the sheet, does the plane of this
        contact part the two, to within `FACE_DEPTH`?"""
        var up = dot(held.normal, look.toward)
        var n2 = Vec2(dot(held.normal, look.u), dot(held.normal, look.v))
        var q = look.down(held.r)
        for k in range(self.count + len(self.more)):
            var p = self.at[k] if k < 64 else self.more[k - 64]
            if held.height - dot2(n2, p - q) / up < self.floor - FACE_DEPTH:
                return False
        return True


@fieldwise_init
struct _Held(Copyable, ImplicitlyCopyable, Movable):
    """A point of the rim, seen from the box's point `r` that is `height` over
    it, with the box's inward normal there."""

    var r: Vec3
    var height: Real
    var normal: Vec3


def _box_over[S: Sheet](s: Shape3, look: Above, sheet: S, mut out: List[OverPoint], deep: Real) -> Bool:
    var lowest = Real.max
    # the box's corners: bit k of a corner's number is set on the - side of axis k
    var r = Array[Vec3, 8](fill=Vec3(0, 0, 0, 0))
    var p = Array[Vec2, 8](fill=Vec2(0, 0))
    var h = Array[Real, 8](fill=Real(0))
    var near = 0  # corners so low that an edge from them may hold
    var over = 0  # corners over the sheet
    var low = (SPECULATIVE + look.reach) / STEEPEST
    for k in range(8):
        r[k] = (
            s.a0 * (s.h[0] if k & 1 == 0 else -s.h[0])
            + s.a1 * (s.h[1] if k & 2 == 0 else -s.h[1])
            + s.a2 * (s.h[2] if k & 4 == 0 else -s.h[2])
        )
        h[k] = look.height + dot(r[k], look.toward)
        if h[k] <= low:
            near |= 1 << k
    if near == 0:
        return False
    # the faces that look down on the plane, by axis: 0 the + face, 1 the - face, 2 neither; and their normals into the box
    var faces = Array[Int, 3](fill=2)
    var up = Array[Vec3, 3](fill=Vec3(0, 0, 0, 0))
    var cosine = Array[Real, 3](fill=Real(0))
    for ax in range(3):
        var axis = s.a0 if ax == 0 else (s.a1 if ax == 1 else s.a2)
        var f = dot(axis, look.toward)
        cosine[ax] = abs(f)
        if cosine[ax] > _WALL:
            faces[ax] = 1 if f > 0 else 0
            up[ax] = axis if f > 0 else -axis
    var under = _Under()
    var down = List[_Held]()  # points from which the surface goes down over the sheet
    for k in range(8):
        var lower = k & 1 == faces[0] or (k >> 1) & 1 == faces[1] or k >> 2 == faces[2]
        if near & (1 << k) == 0 and not lower:
            continue
        p[k] = look.down(r[k])
        var inside = sheet.over(p[k])
        if inside:
            over |= 1 << k
            if not sheet.keeps(s, look, p[k], h[k]):
                continue
            if lower:
                under.add(p[k], h[k])
        if near & (1 << k) == 0:
            continue
        if inside:
            lowest = min(lowest, h[k])
        var held = look.level(r[k], h[k])
        if held.soon <= SPECULATIVE and look.lands(s, r[k], h[k], sheet, inside):
            out.append(held)
    # the edges of the lower surface that cross the outline
    for ax in range(3):
        var b = (ax + 1) % 3
        var c = (ax + 2) % 3
        for e in range(4):
            var k0 = ((e & 1) << b) | ((e >> 1) << c)
            var k1 = k0 | (1 << ax)
            var ends = (1 << k0) | (1 << k1)
            var on_b = e & 1 == faces[b]
            var on_c = e >> 1 == faces[c]
            if (S.one_piece and over & ends == ends) or not (on_b or on_c):
                continue
            for rim in range(sheet.rims()):
                var in_ = sheet.cut(rim, p[k0], p[k1] - p[k0])
                if in_.t0 > in_.t1:
                    continue
                for end in range(2):
                    var t = in_.t0 if end == 0 else in_.t1
                    if t <= 0 or t >= 1:
                        continue
                    var q = p[k0] + (p[k1] - p[k0]) * t
                    var next = k0 if end == 0 else k1
                    if over & (1 << next) != 0 and (S.one_piece or len2(q - p[next]) <= Real(2) * RIM_SLACK):
                        continue  # the box's corner says it
                    var at = r[k0] + (r[k1] - r[k0]) * t
                    var height = h[k0] + (h[k1] - h[k0]) * t
                    var out2 = in_.n0 if end == 0 else in_.n1
                    if not sheet.keeps(s, look, q, height):
                        continue
                    under.add(q, height)
                    if height > low:
                        continue
                    var normal = up[b] if on_b else up[c]
                    if on_b and on_c:
                        normal = _ridge(s.a0 if ax == 0 else (s.a1 if ax == 1 else s.a2), look.u * -out2[1] + look.v * out2[0], up[b], up[c], look.toward)
                    var held = look.rim(at, height, normal)
                    if held.soon > SPECULATIVE:
                        continue
                    lowest = min(lowest, held.sep)
                    if dot(normal, look.toward) < STEEPEST:
                        continue
                    if look.sinks(normal, -out2):
                        down.append(_Held(at, height, normal))
                    else:
                        out.append(held)
    # the sheet's own corners under a face; of a round one also the point farthest down the face's slope
    var far = dot(s.h, s.h)
    var corners = sheet.corners()
    for k in range(corners + (3 if sheet.is_round() else 0)):
        var q: Vec2
        if k < corners:
            q = sheet.corner(k)
        else:
            var slope = Vec2(dot(up[k - corners], look.u), dot(up[k - corners], look.v))
            var l = len2(slope)
            if cosine[k - corners] < STEEPEST or l < _WALL:
                continue
            q = sheet.farthest(slope * (Real(1) / l))
        var off = q - look.at
        if dot2(off, off) > far or (S.one_piece and len(out) == OVER_MAX):
            continue
        var start = look.u * off[0] + look.v * off[1] - look.toward * look.height
        var hit = _entry(s, start, look.toward)
        if hit[0] == Real.max or faces[hit[1]] == 2:
            continue
        if not sheet.keeps(s, look, q, hit[0]):
            continue
        under.add(q, hit[0])
        if hit[0] > low:
            continue
        var normal = up[hit[1]]
        var at = start + look.toward * hit[0]
        var held = look.rim(at, hit[0], normal)
        if held.soon > SPECULATIVE:
            continue
        lowest = min(lowest, held.sep)
        if cosine[hit[1]] < STEEPEST:
            continue
        var into = sheet.ways(k) if k < corners else (Vec2(0, 0), Vec2(0, 0))
        if look.sinks(normal, into[0]) or look.sinks(normal, into[1]):
            down.append(_Held(at, hit[0], normal))
        else:
            out.append(held)
    for held in down:
        if (len(out) < OVER_MAX or not S.one_piece) and under.parted(look, held):
            out.append(look.rim(held.r, held.height, held.normal))
    return lowest > -deep


def _hull_over[S: Sheet](s: Shape3, look: Above, sheet: S, mut out: List[OverPoint], deep: Real) -> Bool:
    """`_box_over` for any convex polyhedron: its corners, its edges over the
    outline, the sheet's corners under its faces."""
    ref hull = s.poly()
    var nv = len(hull.v)
    var nf = len(hull.normal)
    var lowest = Real.max
    var low = (SPECULATIVE + look.reach) / STEEPEST
    var r = List[Vec3](capacity=nv)
    var h = List[Real](capacity=nv)
    var any_near = False
    for v in hull.v:
        r.append(s.turned(v))
        h.append(look.height + dot(r[len(r) - 1], look.toward))
        any_near = any_near or h[len(h) - 1] <= low
    if not any_near:
        return False
    # the faces that look down on the plane, their normals into the hull, and which corners they have
    var up = List[Vec3](capacity=nf)
    var cosine = List[Real](capacity=nf)
    var lower = List[Bool](length=nv, fill=False)
    for f in range(nf):
        up.append(-s.turned(hull.normal[f]))
        cosine.append(dot(up[f], look.toward))
        if cosine[f] > _WALL:
            for k in range(hull.start[f], hull.start[f + 1]):
                lower[hull.loop[k]] = True
    var under = _Under()
    var down = List[_Held]()  # points from which the surface goes down over the sheet
    var p = List[Vec2](capacity=nv)
    var over = List[Bool](length=nv, fill=False)
    for k in range(nv):
        p.append(look.down(r[k]))
        var near = h[k] <= low
        if not near and not lower[k]:
            continue
        over[k] = sheet.over(p[k])
        if over[k]:
            if not sheet.keeps(s, look, p[k], h[k]):
                continue
            if lower[k]:
                under.add(p[k], h[k])
        if not near:
            continue
        if over[k]:
            lowest = min(lowest, h[k])
        var held = look.level(r[k], h[k])
        if held.soon <= SPECULATIVE and look.lands(s, r[k], h[k], sheet, over[k]):
            out.append(held)
    for e in hull.edges:
        var on_l = cosine[e.left] > _WALL
        var on_r = cosine[e.right] > _WALL
        if (S.one_piece and over[e.a] and over[e.b]) or not (on_l or on_r):
            continue
        for rim in range(sheet.rims()):
            var in_ = sheet.cut(rim, p[e.a], p[e.b] - p[e.a])
            if in_.t0 > in_.t1:
                continue
            for end in range(2):
                var t = in_.t0 if end == 0 else in_.t1
                if t <= 0 or t >= 1:
                    continue
                var q = p[e.a] + (p[e.b] - p[e.a]) * t
                var next = e.a if end == 0 else e.b
                if over[next] and (S.one_piece or len2(q - p[next]) <= Real(2) * RIM_SLACK):
                    continue  # the corner says it
                var at = r[e.a] + (r[e.b] - r[e.a]) * t
                var height = h[e.a] + (h[e.b] - h[e.a]) * t
                var out2 = in_.n0 if end == 0 else in_.n1
                if not sheet.keeps(s, look, q, height):
                    continue
                under.add(q, height)
                if height > low:
                    continue
                var normal = up[e.left] if on_l else up[e.right]
                if on_l and on_r:
                    var edge = r[e.b] - r[e.a]
                    normal = _ridge(edge * (Real(1) / sqrt(dot(edge, edge))), look.u * -out2[1] + look.v * out2[0], up[e.left], up[e.right], look.toward)
                var held = look.rim(at, height, normal)
                if held.soon > SPECULATIVE:
                    continue
                lowest = min(lowest, held.sep)
                if dot(normal, look.toward) < STEEPEST:
                    continue
                if look.sinks(normal, -out2):
                    down.append(_Held(at, height, normal))
                else:
                    out.append(held)
    # the sheet's own corners under a face; of a round one also the point farthest down each face's slope
    var far = hull.outer * hull.outer
    var corners = sheet.corners()
    for k in range(corners + (nf if sheet.is_round() else 0)):
        var q: Vec2
        if k < corners:
            q = sheet.corner(k)
        else:
            var slope = Vec2(dot(up[k - corners], look.u), dot(up[k - corners], look.v))
            var l = len2(slope)
            if cosine[k - corners] < STEEPEST or l < _WALL:
                continue
            q = sheet.farthest(slope * (Real(1) / l))
        var off = q - look.at
        if dot2(off, off) > far:
            continue
        var start = look.u * off[0] + look.v * off[1] - look.toward * look.height
        var hit = hull_chord(s, start, look.toward)
        if hit.t0 > hit.t1 or cosine[hit.f0] <= _WALL:
            continue
        if not sheet.keeps(s, look, q, hit.t0):
            continue
        under.add(q, hit.t0)
        if hit.t0 > low:
            continue
        var normal = up[hit.f0]
        var at = start + look.toward * hit.t0
        var held = look.rim(at, hit.t0, normal)
        if held.soon > SPECULATIVE:
            continue
        lowest = min(lowest, held.sep)
        if cosine[hit.f0] < STEEPEST:
            continue
        var into = sheet.ways(k) if k < corners else (Vec2(0, 0), Vec2(0, 0))
        if look.sinks(normal, into[0]) or look.sinks(normal, into[1]):
            down.append(_Held(at, hit.t0, normal))
        else:
            out.append(held)
    for held in down:
        if under.parted(look, held):
            out.append(look.rim(held.r, held.height, held.normal))
    return lowest > -deep


def _ridge(edge: Vec3, rim: Vec3, up_b: Vec3, up_c: Vec3, toward: Vec3) -> Vec3:
    """The normal where an edge between two faces that look down crosses the
    rim, all unit vectors: at right angles to both lines, or that of a face
    when it is not between those of the two. Along the rim the box then comes
    nearer under that face."""
    var n = cross(edge, rim)
    var l = dot(n, n)
    if l < 0.01:  # almost parallel
        return up_b if dot(up_b, toward) >= dot(up_c, toward) else up_c
    n = n * (Real(1) / sqrt(l))
    if dot(n, toward) < 0:
        n = -n
    if dot(n, up_c) < 0:
        return up_b
    return up_c if dot(n, up_b) < 0 else n


# ----------------------------------------------------------------------
# a moving body and a plate

comptime _CAST_ITERS = 32


struct Plate[origin: Origin[mut=False]](Copyable, ImplicitlyCopyable, Movable, Sheet, Support3):
    """A placed 2D shape as a convex solid without thickness: in the plane
    z = 0 where it is asked as a solid."""

    comptime one_piece = True

    var s: Pointer[Poly2, Self.origin]

    @always_inline
    def __init__(out self, ref[Self.origin] s: Poly2):
        self.s = Pointer(to=s)

    @always_inline
    def over(self, p: Vec2) -> Bool:
        return outside(self.s[], p) <= RIM_SLACK

    @always_inline
    def holds(self, p: Vec2) -> Bool:
        return outside(self.s[], p) <= 0

    @always_inline
    def rims(self) -> Int:
        return 1

    @always_inline
    def cut(self, rim: Int, p: Vec2, d: Vec2) -> _Span:
        return _span(self.s[], p, d)

    @always_inline
    def corners(self) -> Int:
        return rim_count(self.s[])

    @always_inline
    def corner(self, k: Int) -> Vec2:
        return rim_point(self.s[], k)

    @always_inline
    def ways(self, k: Int) -> Tuple[Vec2, Vec2]:
        return rim_ways(self.s[], k)

    @always_inline
    def is_round(self) -> Bool:
        return self.s[].radius > 0

    def passed_by(self, look: Above, within: Real) -> Bool:
        var v = Vec2(dot(look.vel, look.u), dot(look.vel, look.v))
        return flies_past(self.s[], look.at2, look.vel2, look.spin2, look.at, look.height, v, dot(look.vel, look.toward), within, look.dt)

    @always_inline
    def farthest(self, d: Vec2) -> Vec2:
        return farthest_on(self.s[], d)

    @always_inline
    def nears(self) -> Int:
        return 1

    @always_inline
    def nearest(self, k: Int, p: Vec2) -> Optional[Tuple[Vec2, Vec2]]:
        return (nearest_on(self.s[], p), Vec2(0, 0))

    @always_inline
    def keeps(self, s: Shape3, look: Above, q: Vec2, height: Real) -> Bool:
        return True

    def support_point(self, d: Vec3) -> Vec3:
        var e = Vec2(d[0], d[1])
        var l = len2(e)
        var p = farthest_on(self.s[], e * (Real(1) / l) if l > 0 else Vec2(1, 0))
        return Vec3(p[0], p[1], 0, 0)

    def center_point(self) -> Vec3:
        var p = Vec2(0, 0)
        for k in range(self.s[].count):
            p = p + self.s[].vert(k) * (Real(1) / Real(self.s[].count))
        return Vec3(p[0], p[1], 0, 0)


@fieldwise_init
struct PlateHit(Copyable, ImplicitlyCopyable, Movable):
    """Where a moving 3D body meets a plate (`plate_cast`)."""

    var hit: Bool
    var t: Real  # part of the displacement
    var normal: Vec3  # from the plate to the body there (unit); 0 when they overlap from the start
    var rim: Bool  # beside the plate, not on its face
    var out: Vec3  # the way out of the plate, in the plane, for a body that its turn put into it
    var moves: Bool  # the plate moved in this tick

    def __init__(out self, hit: Bool, t: Real, normal: Vec3):
        self.moves = False
        self.out = Vec3(0, 0, 0, 0)
        self.hit = hit
        self.t = t
        self.normal = normal
        self.rim = False

    @staticmethod
    def miss() -> Self:
        return Self(False, 1, Vec3(0, 0, 0, 0))


def plate_gap(s: Shape3, at: Vec3, ws: Poly2) -> Tuple[Real, Vec3]:
    """How far the placed 3D shape `s`, moved to `at`, is from the placed 2D
    shape `ws`, a plate without thickness in the plane z = 0, and the direction
    from the plate to it there. Both are 0 when a box overlaps the plate. A ball
    or a capsule that does is nearer than 0, and has no direction with its
    centre or its axis in it."""
    if s.kind == ShapeKind.sphere:
        var p = Vec2(at[0], at[1])
        var q = p if outside(ws, p) <= 0 else nearest_on(ws, p)
        var n = Vec3(p[0] - q[0], p[1] - q[1], at[2], 0)
        var l = sqrt(dot(n, n))
        return (l - s.r, n * (Real(1) / l) if l > 0 else n)
    if s.kind == ShapeKind.hull:
        var there = s
        there.c = at
        var to = support_distance(Plate(ws), 0, hull_support(there), 0)
        return (to.dist, to.normal if to.dist > 0 else Vec3(0, 0, 0, 0))
    var g = support_distance(Plate(ws), 0, SupportBox(at, s.a0, s.a1, s.a2, s.h), s.round())
    return (g.dist, g.normal if g.dist + s.round() > 0 else Vec3(0, 0, 0, 0))


def plate_cast(s: Shape3, d: Vec3, ws: Poly2) -> PlateHit:
    """The first part of the displacement `d` at which the placed 3D shape `s`
    is within `CAST_TOLERANCE` of the placed 2D shape `ws`, a plate without
    thickness in the plane z = 0. `s` and `d` are in that plane's axes; the
    body does not turn. A body that touches the plate from the start and moves
    away from it misses.

    Until its lowest point is at the plane it cannot touch the plate, and when
    that point is over the plate then, that is the contact. Otherwise Newton
    steps on the distance, which is convex along the motion, so that no step
    passes the first contact (`_cast_ball`)."""
    var up: Real = 1 if s.c[2] >= 0 else -1
    # from the centre to its lowest point (one of them)
    var low = Vec3(0, 0, -up * s.r, 0)
    if s.kind == ShapeKind.hull:
        low = hull_support(s).support_point(Vec3(0, 0, -up, 0)) - s.c
    elif s.kind != ShapeKind.sphere:
        low = (
            s.a0 * (-s.h[0] if s.a0[2] * up > 0 else s.h[0])
            + s.a1 * (-s.h[1] if s.a1[2] * up > 0 else s.h[1])
            + s.a2 * (-s.h[2] if s.a2[2] * up > 0 else s.h[2])
            + Vec3(0, 0, -up * s.round(), 0)
        )
    var height = (s.c[2] + low[2]) * up
    var t: Real = 0
    if height > CAST_TOLERANCE:
        var falls = -d[2] * up
        if not (falls > height - CAST_TOLERANCE):
            return PlateHit.miss()
        t = (height - Real(0.5) * CAST_TOLERANCE) / falls
        if t > 1:
            return PlateHit.miss()
        var p = s.c + low + d * t
        if outside(ws, Vec2(p[0], p[1])) <= 0:
            return PlateHit(True, t, Vec3(0, 0, up, 0))
    for it in range(_CAST_ITERS):
        var g = plate_gap(s, s.c + d * t, ws)
        var gap = g[0]
        var normal = g[1]
        if dot(normal, normal) == 0:
            return PlateHit(True, t, normal)
        var closes = -dot(d, normal)
        if closes <= 0 and (gap > CAST_TOLERANCE or it == 0):
            return PlateHit.miss()
        if gap <= CAST_TOLERANCE:
            return PlateHit(True, t, normal)
        t += (gap - Real(0.5) * CAST_TOLERANCE) / closes
        if t > 1:
            return PlateHit.miss()
    return PlateHit.miss()
