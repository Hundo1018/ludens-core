"""Tile grid collision for `physics2d` (ROADMAP 17.106).

A `TileGrid2` is a static grid of square cells: empty, solid, one-way
(solid only from above) or a 45-degree slope (`TILE_SLOPE_UP_RIGHT` is
solid below the diagonal from its lower-left to its upper-right corner,
`TILE_SLOPE_UP_LEFT` the mirror). Bodies collide with each nearby cell's
polygon (a box or a triangle), but only through the cell's exposed edges:
an edge that a neighbour covers completely is never a contact normal, so
a box sliding across a floor of tiles does not catch on the seams between
them (the "ghost collision" of per-tile boxes). A contact whose SAT normal
would point through a covered edge is replaced by a contact against the
exposed edge the body penetrates least. A slope's diagonal is always
exposed.

One-way cells expose only their top edge and only to a body whose lowest
point was above it (within `ONE_WAY_TOLERANCE`) at the start of the step;
a body jumping up through one, or one told to drop through
(`World2.drop_through`), passes.
"""

from geometry.vec import Real, Vec2
from .shape2d import Poly2, dot2
from .collide2d import Manifold2, collide, collide_face

comptime TILE_EMPTY: UInt8 = 0
comptime TILE_SOLID: UInt8 = 1
comptime TILE_ONE_WAY: UInt8 = 2
comptime TILE_SLOPE_UP_RIGHT: UInt8 = 3
comptime TILE_SLOPE_UP_LEFT: UInt8 = 4

comptime DIR_LEFT = 0
comptime DIR_RIGHT = 1
comptime DIR_DOWN = 2
comptime DIR_UP = 3

comptime ONE_WAY_TOLERANCE: Real = 0.02


@always_inline
def floor_real(x: Real) -> Real:
    var t = Real(Int(x))
    return t - 1 if t > x else t


def _dir_of(n: Vec2) -> Int:
    """The axis direction of an axis-aligned edge normal, -1 for a diagonal."""
    if n[0] < -0.9:
        return DIR_LEFT
    if n[0] > 0.9:
        return DIR_RIGHT
    if n[1] < -0.9:
        return DIR_DOWN
    if n[1] > 0.9:
        return DIR_UP
    return -1


def _covers(kind: UInt8, d: Int) -> Bool:
    """Does a cell of `kind` fill its whole edge on side `d`?"""
    if kind == TILE_SOLID:
        return True
    if kind == TILE_SLOPE_UP_RIGHT:
        return d == DIR_DOWN or d == DIR_RIGHT
    if kind == TILE_SLOPE_UP_LEFT:
        return d == DIR_DOWN or d == DIR_LEFT
    return False


struct TileGrid2(Copyable, Movable):
    """`width` x `height` cells of side `cell`, cell (0, 0) has its lower-left
    corner at `origin`; row 0 is the bottom row."""

    var origin: Vec2
    var cell: Real
    var width: Int
    var height: Int
    var kinds: List[UInt8]
    var friction: Real
    var restitution: Real

    def __init__(out self):
        self.origin = Vec2(0, 0)
        self.cell = 1
        self.width = 0
        self.height = 0
        self.kinds = List[UInt8]()
        self.friction = 0.6
        self.restitution = 0

    def __init__(out self, origin: Vec2, cell: Real, width: Int, height: Int) raises:
        if cell <= 0 or width < 0 or height < 0:
            raise Error("TileGrid2: cell must be > 0 and sizes >= 0")
        self.origin = origin
        self.cell = cell
        self.width = width
        self.height = height
        self.kinds = List[UInt8](length=width * height, fill=TILE_EMPTY)
        self.friction = 0.6
        self.restitution = 0

    def set(mut self, x: Int, y: Int, kind: UInt8) raises:
        if x < 0 or y < 0 or x >= self.width or y >= self.height:
            raise Error("TileGrid2.set: cell (" + String(x) + ", " + String(y) + ") outside the grid")
        if kind > TILE_SLOPE_UP_LEFT:
            raise Error("TileGrid2.set: unknown tile kind " + String(kind))
        self.kinds[y * self.width + x] = kind

    @always_inline
    def get(self, x: Int, y: Int) -> UInt8:
        if x < 0 or y < 0 or x >= self.width or y >= self.height:
            return TILE_EMPTY
        return self.kinds[y * self.width + x]

    def cell_of(self, p: Vec2) -> Tuple[Int, Int]:
        var q = (p - self.origin) / self.cell
        return (Int(floor_real(q[0])), Int(floor_real(q[1])))

    def top(self, y: Int) -> Real:
        return self.origin[1] + Real(y + 1) * self.cell

    def cell_shape(self, x: Int, y: Int) -> Poly2:
        """The cell's polygon in world coordinates: a box (vertices
        counter-clockwise from the lower left; edge 2 is the top), or a
        triangle for a slope."""
        var lo = self.origin + Vec2(Real(x), Real(y)) * self.cell
        var s = self.cell
        var k = self.get(x, y)
        if k == TILE_SLOPE_UP_RIGHT or k == TILE_SLOPE_UP_LEFT:
            var v = List[Vec2]()
            v.append(lo)
            v.append(lo + Vec2(s, 0))
            if k == TILE_SLOPE_UP_RIGHT:
                v.append(lo + Vec2(s, s))
            else:
                v.append(lo + Vec2(0, s))
            try:
                return Poly2.polygon(v)
            except:
                pass
        var h = s * Real(0.5)
        return Poly2.box(h, h, lo + Vec2(h, h))

    def edge_exposed(self, x: Int, y: Int, shape: Poly2, i: Int) -> Bool:
        """Is edge `i` of cell (x, y)'s polygon `shape` a possible contact
        normal? One-way cells: only the top edge, and only below a cell that
        does not cover it. Diagonals: always. Axis edges: unless the
        neighbour on that side covers its facing edge."""
        var k = self.get(x, y)
        var d = _dir_of(shape.norm(i))
        if k == TILE_ONE_WAY:
            return d == DIR_UP and not _covers(self.get(x, y + 1), DIR_DOWN)
        if d < 0:
            return True
        if d == DIR_LEFT:
            return not _covers(self.get(x - 1, y), DIR_RIGHT)
        if d == DIR_RIGHT:
            return not _covers(self.get(x + 1, y), DIR_LEFT)
        if d == DIR_DOWN:
            return not _covers(self.get(x, y - 1), DIR_UP)
        return not _covers(self.get(x, y + 1), DIR_DOWN)


def _allows(grid: TileGrid2, x: Int, y: Int, tile: Poly2, n: Vec2) -> Bool:
    """True when normal `n` (tile -> body) is at least 60 degrees away from
    every covered edge's normal."""
    for i in range(tile.count):
        if not grid.edge_exposed(x, y, tile, i) and dot2(n, tile.norm(i)) > Real(0.5):
            return False
    return True


def _corner_ok(grid: TileGrid2, x: Int, y: Int, tile: Poly2, m: Manifold2) -> Bool:
    """A normal that is no edge's normal came from a tile corner (a circle or
    a rounded shape over the corner). Keep it only when both edges at that
    corner are exposed (a real outer corner); at a corner where a
    neighbour continues the surface it is the seam between two tiles."""
    for i in range(tile.count):
        if dot2(m.normal, tile.norm(i)) > Real(0.9999):
            return True
    var p = m.p0.point
    var j = 0
    var best = Real.MAX
    for i in range(tile.count):
        var dd = tile.vert(i) - p
        var d2 = dot2(dd, dd)
        if d2 < best:
            best = d2
            j = i
    var prev = (j + tile.count - 1) % tile.count
    return grid.edge_exposed(x, y, tile, prev) and grid.edge_exposed(x, y, tile, j)


def collide_tile(grid: TileGrid2, x: Int, y: Int, body: Poly2, speculative: Real, allow_one_way: Bool) -> Manifold2:
    """Contact of `body` (world frame) with cell (x, y); the normal points
    from the tile to the body."""
    var k = grid.get(x, y)
    if k == TILE_EMPTY:
        return Manifold2.empty()
    var tile = grid.cell_shape(x, y)
    var any = False
    for i in range(tile.count):
        if grid.edge_exposed(x, y, tile, i):
            any = True
    if not any:
        return Manifold2.empty()
    if k == TILE_ONE_WAY:
        if not allow_one_way:
            return Manifold2.empty()
        var m = collide_face(tile.vert(2), tile.vert(3), body, speculative)
        for i in range(m.count):
            if m.point(i).separation < -ONE_WAY_TOLERANCE:
                return Manifold2.empty()
        return m
    var m = collide(tile, body, speculative)
    if m.count == 0:
        return m
    if _allows(grid, x, y, tile, m.normal) and _corner_ok(grid, x, y, tile, m):
        return m
    # the exposed edge the body penetrates least, among the edges the
    # body's centre is outside of
    var centre = Vec2(0, 0)
    for j in range(body.count):
        centre = centre + body.vert(j)
    centre = centre / Real(body.count)
    var best = -1
    var best_sep = -Real.MAX
    for i in range(tile.count):
        if not grid.edge_exposed(x, y, tile, i):
            continue
        var n = tile.norm(i)
        var plane = dot2(tile.vert(i), n)
        if dot2(centre, n) < plane:
            continue
        var deepest = Real.MAX
        for j in range(body.count):
            deepest = min(deepest, dot2(body.vert(j), n) - body.radius - plane)
        if deepest > best_sep:
            best_sep = deepest
            best = i
    if best < 0:
        return Manifold2.empty()
    return collide_face(tile.vert(best), tile.vert((best + 1) % tile.count), body, speculative)


def solid_for_cast(grid: TileGrid2, x: Int, y: Int, low: Real, dy: Real) -> Bool:
    """Whether a cast whose shape's lowest point is at `low`, moving with
    vertical component `dy`, can hit cell (x, y): one-way cells only from
    above while moving down."""
    var k = grid.get(x, y)
    if k == TILE_EMPTY:
        return False
    if k == TILE_ONE_WAY:
        return dy < 0 and low >= grid.top(y) - ONE_WAY_TOLERANCE
    return True
