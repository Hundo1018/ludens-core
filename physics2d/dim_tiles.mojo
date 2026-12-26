"""The tile map of a plane under a 3D body, as one sheet (ROADMAP 17.107).

Seen from above, a 3D body lies on the solid cells of a map as on a plate, and
`dim_over.points_over` finds where. Taken cell by cell they would be plates
that touch each other, and a box over a seam would lie on two rims, which have
slanted normals. So all cells under the body are one `Sheet`:

  * its outline is where a cell fills its side of a grid line and the next cell
    does not, one straight part for all such cells in a row, and the long
    sides of the slopes;
  * its corners are the grid points around which more than half a turn is
    empty. A point on a straight outline, in an inner corner, or where two
    cells touch only there is none.

Coordinates are from the 3D body's centre. A grid line is then one number for
the cells on both sides of it, at 1 km from the origin too.

A body that goes through the plane beside a cell does not lie on that one.
Which cells it is beside, and on which it lies, is known before for those that
its cross-section touches (`MixedWorld._meet_map`), for each of them as for a
2D body. In the others it finds no way out in the plane: there
it is pushed out along the normal, unless a cell that it is beside has an
outline which is nearer than that (`TileSheet.keeps`).
"""

from std.math import sqrt
from geometry.vec import Real, Vec2, dot
from .shape2d import Poly2, dot2, len2
from .collide2d import LINEAR_SLOP
from .dim_world import Shape3
from .dim_over import FACE_DEPTH, RIM_SLACK, Above, OverPoint, Sheet, top_over, _Span
from .flyby import flies_past
from .tile2d import Side, Tile, TileGrid2, _covers, floor_real, outer_corner, solid_around

comptime _HAIR: Real = 1e-4  # m: two ways to compute one place are no farther apart, for bodies up to 100 m
comptime _ROOT_HALF: Real = 0.70710678


@fieldwise_init
struct _Rim(Copyable, ImplicitlyCopyable, Movable):
    """A straight part of the outline."""

    var start: Vec2
    var along: Vec2  # unit vector
    var length: Real
    var out: Vec2  # its unit normal, away from the solid side


@fieldwise_init
struct _Corner(Copyable, ImplicitlyCopyable, Movable):
    var at: Vec2
    var way0: Vec2  # from there into the sheet along both sides (unit vectors)
    var way1: Vec2


@fieldwise_init
struct CellMark(Copyable, ImplicitlyCopyable, Movable):
    """A cell, and the side of the plane on which a 3D body lies on it, 0 when
    it is beside it."""

    var cell: Int
    var side: Int


def near_cell(grid: TileGrid2, cell: Int, p: Vec2) -> Bool:
    """Is the point of the plane in the square of this cell, or at most
    `RIM_SLACK` beside it, and is there still something in it?"""
    var x = cell % grid.width
    var y = cell // grid.width
    if grid.get(x, y) == Tile.empty:
        return False
    var half = grid.cell * Real(0.5)
    var off = p - grid.origin - Vec2(Real(x), Real(y)) * grid.cell - Vec2(half, half)
    return max(abs(off[0]), abs(off[1])) <= half + RIM_SLACK


struct TileSheet[origin: Origin[mut=False]](Sheet):
    comptime one_piece = False

    var grid: Pointer[TileGrid2, Self.origin]
    var low: Vec2  # the lower left corner of cell (0, 0)
    var one_way: Bool  # one-way cells hold like solid ones
    var rim: List[_Rim]
    var corner_: List[_Corner]
    var touched: List[CellMark]  # by the body's cross-section
    var side: Int  # from which the plane is looked at now
    var rest: Int  # the side on which other cells hold, however deep they are in the body
    var through: Bool  # the body reaches farther than `FACE_DEPTH` past the plane
    var sunk: Bool  # and that where the cells are solid, not through a hole

    def __init__(
        out self,
        ref[Self.origin] grid: TileGrid2,
        centre: Vec2,
        half: Vec2,
        one_way: Bool,
        var touched: List[CellMark],
        rest: Int,
        through: Bool,
        sunk: Bool,
    ):
        """The cells of `grid` that are under a body whose shadow reaches
        `half` to all sides of its `centre`."""
        self.grid = Pointer(to=grid)
        self.low = grid.origin - centre
        self.one_way = one_way
        self.rim = List[_Rim]()
        self.corner_ = List[_Corner]()
        self.touched = touched^
        self.side = rest
        self.rest = rest
        self.through = through
        self.sunk = sunk
        var a = (-half - self.low) / grid.cell
        var b = (half - self.low) / grid.cell
        var x0 = max(Int(floor_real(a[0])), 0)
        var y0 = max(Int(floor_real(a[1])), 0)
        var x1 = min(Int(floor_real(b[0])), grid.width - 1)
        var y1 = min(Int(floor_real(b[1])), grid.height - 1)
        if x0 > x1 or y0 > y1:
            return
        self._trace(x0, y0, x1, y1)
        self._trace_slopes(x0, y0, x1, y1)
        for y in range(y0, y1 + 2):
            for x in range(x0, x1 + 2):
                var solid = solid_around(self.kind(x, y), self.kind(x - 1, y), self.kind(x - 1, y - 1), self.kind(x, y - 1))
                if solid == 0 or solid == 0xFF:
                    continue
                var mine = False
                for c in [(x, y), (x - 1, y), (x - 1, y - 1), (x, y - 1)]:
                    mine = mine or (x0 <= c[0] <= x1 and y0 <= c[1] <= y1 and self.kind(c[0], c[1]) != Tile.empty)
                if not mine:
                    continue  # a corner of a cell that the body is not over yet
                var ways = outer_corner(solid)
                # half a turn is a straight side
                if ways and dot2(ways.value()[0], ways.value()[1]) > Real(-0.99):
                    self.corner_.append(_Corner(self._point(x, y), ways.value()[0], ways.value()[1]))

    @always_inline
    def kind(self, x: Int, y: Int) -> Tile:
        """What cell (x, y) is for a body that lies on the plane."""
        var k = self.grid[].get(x, y)
        if k == Tile.one_way:
            return Tile.solid if self.one_way else Tile.empty
        return k

    @always_inline
    def _point(self, x: Int, y: Int) -> Vec2:
        return self.low + Vec2(Real(x), Real(y)) * self.grid[].cell

    def _trace(mut self, x0: Int, y0: Int, x1: Int, y1: Int):
        """The outline along the grid lines of these cells, without the sides
        of the cells next to them: a body that rolls over a gap at 30 m/s was
        stopped by the rim behind it, over which it passes."""
        for axis in range(2):
            var flat = axis == 0  # lines along x, else along y
            var n0 = x0 if flat else y0
            var n1 = x1 if flat else y1
            var before = Side.up if flat else Side.right
            var after = Side.down if flat else Side.left
            var first = y0 if flat else x0
            var last = (y1 if flat else x1) + 1
            for line in range(first, last + 1):
                var begun = n0
                var had = 0  # 1: solid below or left of the line only, -1: above or right of it only
                for k in range(n0, n1 + 2):
                    var now = 0
                    if k <= n1:
                        now += 1 if _covers(self.kind(k, line - 1) if flat else self.kind(line - 1, k), before) else 0
                        now -= 1 if _covers(self.kind(k, line) if flat else self.kind(line, k), after) else 0
                        if (line == first and now > 0) or (line == last and now < 0):
                            now = 0
                    if now == had:
                        continue
                    if had != 0:
                        var out = Vec2(0, Real(had)) if flat else Vec2(Real(had), 0)
                        var start = self._point(begun, line) if flat else self._point(line, begun)
                        self.rim.append(_Rim(start, Vec2(1, 0) if flat else Vec2(0, 1), Real(k - begun) * self.grid[].cell, out))
                    begun = k
                    had = now

    def _trace_slopes(mut self, x0: Int, y0: Int, x1: Int, y1: Int):
        """The long sides of these cells' slopes."""
        for y in range(y0, y1 + 1):
            for x in range(x0, x1 + 1):
                var k = self.kind(x, y)
                if k != Tile.slope_up_right and k != Tile.slope_up_left:
                    continue
                # to the right it goes up, or down
                var up = 1 if k == Tile.slope_up_right else -1
                if x > x0 and y0 <= y - up <= y1 and self.kind(x - 1, y - up) == k:
                    continue  # it goes on from there
                var n = 1
                while x + n <= x1 and y0 <= y + n * up <= y1 and self.kind(x + n, y + n * up) == k:
                    n += 1
                var along = Vec2(_ROOT_HALF, _ROOT_HALF * Real(up))
                self.rim.append(
                    _Rim(self._point(x, y if up > 0 else y + 1), along, Real(n) * self.grid[].cell / _ROOT_HALF, Vec2(-_ROOT_HALF * Real(up), _ROOT_HALF))
                )

    def _beside(self, x: Int, y: Int, p: Vec2) -> Real:
        """How far the point is from what is solid of cell (x, y): 0 in it.
        Beside a slope's long side, the distance from its line."""
        var k = self.kind(x, y)
        if k == Tile.empty:
            return Real.max
        var a = p - self._point(x, y)
        var b = self._point(x + 1, y + 1) - p
        var off = len2(max(max(-a, -b), Vec2(0, 0)))
        if k == Tile.slope_up_right:
            return max(off, (a[1] - a[0]) * _ROOT_HALF)
        if k == Tile.slope_up_left:
            return max(off, (a[1] - b[0]) * _ROOT_HALF)
        return off

    def cell_at(self, p: Vec2, slack: Real) -> Int:
        """The solid cell that the point is in, or the nearest one that it is
        at most `slack` beside; -1 for none."""
        var f = (p - self.low) / self.grid[].cell
        var x = Int(floor_real(f[0]))
        var y = Int(floor_real(f[1]))
        if self._beside(x, y, p) <= 0:
            return y * self.grid[].width + x
        var out = -1
        var least = slack
        for dy in range(-1, 2):
            for dx in range(-1, 2):
                var far = self._beside(x + dx, y + dy, p)
                if far < least or (far == least and out < 0):
                    least = far
                    out = (y + dy) * self.grid[].width + x + dx
        return out

    def over(self, p: Vec2) -> Bool:
        return self.cell_at(p, RIM_SLACK) >= 0

    def holds(self, p: Vec2) -> Bool:
        return self.cell_at(p, _HAIR) >= 0

    @always_inline
    def rims(self) -> Int:
        return len(self.rim)

    @always_inline
    def cut(self, rim: Int, p: Vec2, d: Vec2) -> _Span:
        ref r = self.rim[rim]
        var go = dot2(r.out, d)
        if go == 0:
            return _Span.none()
        var t = dot2(r.out, r.start - p) / go
        var at = dot2(p + d * t - r.start, r.along)
        if at < -_HAIR or at > r.length + _HAIR:
            return _Span.none()
        if go < 0:
            return _Span(t, 1e30, r.out, Vec2(0, 0))
        return _Span(-1e30, t, Vec2(0, 0), r.out)

    @always_inline
    def corners(self) -> Int:
        return len(self.corner_)

    @always_inline
    def corner(self, k: Int) -> Vec2:
        return self.corner_[k].at

    @always_inline
    def ways(self, k: Int) -> Tuple[Vec2, Vec2]:
        return (self.corner_[k].way0, self.corner_[k].way1)

    @always_inline
    def is_round(self) -> Bool:
        return False

    @always_inline
    def farthest(self, d: Vec2) -> Vec2:
        return Vec2(0, 0)

    @always_inline
    def nears(self) -> Int:
        return len(self.rim) + len(self.corner_)

    def nearest(self, k: Int, p: Vec2) -> Optional[Tuple[Vec2, Vec2]]:
        if k >= len(self.rim):
            ref c = self.corner_[k - len(self.rim)]
            if dot2(p - c.at, c.way0) > _HAIR or dot2(p - c.at, c.way1) > _HAIR:
                return None
            return (c.at, Vec2(0, 0))
        ref r = self.rim[k]
        var at = dot2(p - r.start, r.along)
        if at < -_HAIR or at > r.length + _HAIR or dot2(p - r.start, r.out) < 0:
            return None
        return (r.start + r.along * at, r.along)

    @always_inline
    def passed_by(self, look: Above, within: Real) -> Bool:
        var falls = -dot(look.vel, look.toward)
        if falls <= 0 or look.height <= within:
            return False  # `Above.misses` asks for each part of the outline
        # the cells it can come near while it is near the plane
        var t0 = min((look.height - within) / falls, look.dt)
        var t1 = min((look.height + within) / falls, look.dt)
        var v = Vec2(dot(look.vel, look.u), dot(look.vel, look.v))
        ref g = self.grid[]
        var at = g.origin - self.low
        var m = Vec2(within, within)
        var lo = g.cell_of(at + Vec2(min(v[0] * t0, v[0] * t1), min(v[1] * t0, v[1] * t1)) - m)
        var hi = g.cell_of(at + Vec2(max(v[0] * t0, v[0] * t1), max(v[1] * t0, v[1] * t1)) + m)
        for y in range(max(lo[1], 0), min(hi[1], g.height - 1) + 1):
            for x in range(max(lo[0], 0), min(hi[0], g.width - 1) + 1):
                if self.kind(x, y) != Tile.empty and not flies_past(
                    g.cell_shape(x, y), at, Vec2(0, 0), 0, at, look.height, v, -falls, within, look.dt
                ):
                    return False
        return True

    def keeps(self, s: Shape3, look: Above, q: Vec2, height: Real) -> Bool:
        if not self.through:
            return True
        if self.sunk:
            # no part of it came through a hole: a plank that hit the floor at 47 rad/s had its whole end under it
            return self.side == self.rest
        var lain = self._lain_on(q)
        if lain >= 0:
            return lain == self.side
        var top = top_over(s, look, q, height)
        if height >= -FACE_DEPTH or top <= FACE_DEPTH:
            # all of the body that is over this point is on one side of the plane
            return height + top > 0
        return self.side == self.rest

    def _lain_on(self, p: Vec2) -> Int:
        """The side on which the body lies on the cell at this point, 0 when
        it is beside that; -1 when its cross-section touches none there."""
        var cell = self.cell_at(p, RIM_SLACK)
        for k in range(len(self.touched)):
            if self.touched[k].cell == cell:
                return self.touched[k].side
        return -1


# ----------------------------------------------------------------------


def _beyond(a: Vec2, b: Vec2, p: Vec2) -> Real:
    """How far `p` is to the right of the line from a to b."""
    var d = b - a
    var l = len2(d)
    return (d[1] * (p[0] - a[0]) - d[0] * (p[1] - a[1])) / l if l > 0 else Real(0)


def fewest(pts: List[OverPoint], look: Above, most: Int) -> List[Int]:
    """Which `most` of the points hold a body as all of them do, in their
    order. A flat body is held by those at the corners of the hull of all, so
    these come first, each time the one that is farthest outside the hull of
    those before it, until all are inside to `LINEAR_SLOP`; then those that are
    farthest from every other one, a point with another normal at the same
    place as well."""
    var n = len(pts)
    var at = List[Vec2](capacity=n)
    for k in range(n):
        at.append(look.down(pts[k].r))
    var taken = List[Bool](length=n, fill=False)
    var chosen = 0
    # the hull, counterclockwise from one along x and the one farthest from it: the corner after each, and for the
    # other points the corner before the side that they are outside of, and how far
    var after = List[Int](length=n, fill=-1)
    var side = List[Int](length=n, fill=-1)
    var out = List[Real](length=n, fill=0)
    var first = 0
    for k in range(1, n):
        if at[k][0] < at[first][0] or (at[k][0] == at[first][0] and at[k][1] < at[first][1]):
            first = k
    var second = first
    for k in range(n):
        if len2(at[k] - at[first]) > len2(at[second] - at[first]):
            second = k
    after[first] = second
    after[second] = first
    for c in [first, second]:
        chosen += 0 if taken[c] else 1
        taken[c] = True
        for k in range(n):
            var far = _beyond(at[c], at[after[c]], at[k])
            if far > out[k]:
                out[k] = far
                side[k] = c
    while chosen < most:
        var best = -1
        for k in range(n):
            if not taken[k] and out[k] > (out[best] if best >= 0 else LINEAR_SLOP):
                best = k
        if best < 0:
            break
        var a = side[best]
        var b = after[a]
        after[a] = best
        after[best] = b
        taken[best] = True
        chosen += 1
        for k in range(n):
            if taken[k] or side[k] != a:
                continue
            out[k] = max(_beyond(at[a], at[best], at[k]), Real(0))
            if out[k] == 0:
                side[k] = best
                out[k] = max(_beyond(at[best], at[b], at[k]), Real(0))
    # how far each is from the nearest chosen one
    var near = List[Real](length=n, fill=Real.max)
    for m in range(n):
        if taken[m]:
            _closer(near, pts, at, m)
    while chosen < min(most, n):
        var best = -1
        for k in range(n):
            if not taken[k] and (best < 0 or near[k] > near[best]):
                best = k
        taken[best] = True
        chosen += 1
        _closer(near, pts, at, best)
    var kept = List[Int](capacity=most)
    for k in range(n):
        if taken[k]:
            kept.append(k)
    return kept^


def fewest_low(pts: List[OverPoint], look: Above, most: Int) -> List[Int]:
    """`fewest` for a body that need not be flat below, in their order: first
    the points as deep as the deepest to `LINEAR_SLOP`, then the next deepest.
    The corners of a stone that are farthest out can all be in the air."""
    var low = Real.max
    for p in pts:
        low = min(low, p.sep)
    var deep = List[Int]()
    var taken = List[Bool](length=len(pts), fill=False)
    for k in range(len(pts)):
        if pts[k].sep <= low + LINEAR_SLOP:
            deep.append(k)
            taken[k] = True
    if len(deep) > most:
        var some = List[OverPoint](capacity=len(deep))
        for k in deep:
            some.append(pts[k])
        var kept = List[Int](capacity=most)
        for k in fewest(some, look, most):
            kept.append(deep[k])
        return kept^
    for _ in range(min(most, len(pts)) - len(deep)):
        var next = -1
        for k in range(len(pts)):
            if not taken[k] and (next < 0 or pts[k].sep < pts[next].sep):
                next = k
        taken[next] = True
    var kept = List[Int](capacity=most)
    for k in range(len(pts)):
        if taken[k]:
            kept.append(k)
    return kept^


def _closer(mut near: List[Real], pts: List[OverPoint], at: List[Vec2], m: Int):
    """Point m was chosen: how far (squared) the others are from it, if they
    are nearer to no other. A normal counts as a part of the place."""
    for k in range(len(near)):
        var dn = pts[k].normal - pts[m].normal
        var dr = at[k] - at[m]
        near[k] = min(near[k], dot2(dr, dr) + dot(dn, dn))
