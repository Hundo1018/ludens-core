"""Tile grid collision for `physics2d` (ROADMAP 17.106).

A `TileGrid2` is a static grid of square cells: empty, solid, one-way
(solid only from above) or a 45-degree slope (`Tile.slope_up_right` is
solid below the diagonal from its lower-left to its upper-right corner,
`Tile.slope_up_left` the mirror). Bodies collide with each nearby cell's
polygon (a box or a triangle), but only through the cell's exposed edges:
an edge that a neighbour covers completely is never a contact normal, so
a box sliding across a floor of tiles does not catch on the seams between
them (the "ghost collision" of per-tile boxes). A contact whose SAT normal
would point through a covered edge is replaced by a contact against the
exposed edge the body penetrates least. A slope's diagonal is always
exposed. What a cell's corner does is decided by all four cells around it
(`holds`): the top of a roof of two slopes holds a body, although neither
slope has both of its edges exposed there.

One-way cells expose only their top edge and only to a body whose lowest
point was above it (within `ONE_WAY_TOLERANCE`) at the start of the step;
a body jumping up through one, or one told to drop through
(`World2.drop_through`), passes.
"""

from std.math import sqrt

from geometry.vec import Real, Vec2
from .shape2d import Poly2, dot2, len2
from .collide2d import LINEAR_SLOP, Manifold2, collide, collide_face


enum Tile(Equatable, ImplicitlyCopyable, Writable):
    """What fills a cell."""

    case empty
    case solid
    case one_way  # solid only from above
    case slope_up_right
    case slope_up_left

    def code(self) -> UInt8:
        """The number a level file stores."""
        match self:
            case .empty:
                return 0
            case .solid:
                return 1
            case .one_way:
                return 2
            case .slope_up_right:
                return 3
            case .slope_up_left:
                return 4

    @staticmethod
    def from_code(code: UInt8) -> Optional[Self]:
        """None for a number no case has."""
        if code == 0:
            return Self.empty
        if code == 1:
            return Self.solid
        if code == 2:
            return Self.one_way
        if code == 3:
            return Self.slope_up_right
        if code == 4:
            return Self.slope_up_left
        return None


enum Side(Equatable, ImplicitlyCopyable, Writable):
    """A side of a cell."""

    case left
    case right
    case down
    case up



comptime ONE_WAY_TOLERANCE: Real = 0.02
comptime _ROOT_HALF: Real = 0.70710678
comptime _CORNER_SLACK: Real = 0.01  # sine of how far a normal may lean over the ground at a corner


@always_inline
def floor_real(x: Real) -> Real:
    var t = Real(Int(x))
    return t - 1 if t > x else t


def _dir_of(n: Vec2) -> Optional[Side]:
    """The axis direction of an axis-aligned edge normal, None for a diagonal."""
    if n[0] < -0.9:
        return Side.left
    if n[0] > 0.9:
        return Side.right
    if n[1] < -0.9:
        return Side.down
    if n[1] > 0.9:
        return Side.up
    return None


def _covers(kind: Tile, d: Side) -> Bool:
    """Does a cell of `kind` fill its whole edge on side `d`?"""
    if kind == Tile.solid:
        return True
    if kind == Tile.slope_up_right:
        return d == Side.down or d == Side.right
    if kind == Tile.slope_up_left:
        return d == Side.down or d == Side.left
    return False


struct TileGrid2(Copyable, Movable):
    """`width` x `height` cells of side `cell`, cell (0, 0) has its lower-left
    corner at `origin`; row 0 is the bottom row."""

    var origin: Vec2
    var cell: Real
    var width: Int
    var height: Int
    var kinds: List[Tile]
    var friction: Real
    var restitution: Real

    def __init__(out self):
        self.origin = Vec2(0, 0)
        self.cell = 1
        self.width = 0
        self.height = 0
        self.kinds = List[Tile]()
        self.friction = 0.6
        self.restitution = 0

    def __init__(out self, origin: Vec2, cell: Real, width: Int, height: Int) raises:
        if cell <= 0 or width < 0 or height < 0:
            raise Error("TileGrid2: cell must be > 0 and sizes >= 0")
        self.origin = origin
        self.cell = cell
        self.width = width
        self.height = height
        self.kinds = List[Tile](length=width * height, fill=Tile.empty)
        self.friction = 0.6
        self.restitution = 0

    def set(mut self, x: Int, y: Int, kind: Tile) raises:
        if x < 0 or y < 0 or x >= self.width or y >= self.height:
            raise Error("TileGrid2.set: cell (" + String(x) + ", " + String(y) + ") outside the grid")
        self.kinds[y * self.width + x] = kind

    @always_inline
    def get(self, x: Int, y: Int) -> Tile:
        if x < 0 or y < 0 or x >= self.width or y >= self.height:
            return Tile.empty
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
        if k == Tile.slope_up_right or k == Tile.slope_up_left:
            var v = List[Vec2]()
            v.append(lo)
            v.append(lo + Vec2(s, 0))
            if k == Tile.slope_up_right:
                v.append(lo + Vec2(s, s))
            else:
                v.append(lo + Vec2(0, s))
            try:
                return Poly2.polygon(v)
            except:
                pass
        var h = s * Real(0.5)
        return Poly2.box(h, h, lo + Vec2(h, h))

    @always_inline
    def held(self, x: Int, y: Int, dx: Int, dy: Int, under: Int) -> Tile:
        """What the cell at (dx, dy) from cell (x, y) is for a body that is
        above the one-way cells `under` (`cells_under`)."""
        var k = self.get(x + dx, y + dy)
        return Tile.solid if under != 0 and k == Tile.one_way and under & _bit(dx, dy) != 0 else k

    def edge_exposed(self, x: Int, y: Int, shape: Poly2, i: Int, under: Int = 0) -> Bool:
        """Is edge `i` of cell (x, y)'s polygon `shape` a possible contact
        normal? One-way cells: only the top edge, and only below a cell that
        does not cover it. Diagonals: always. Axis edges: unless the
        neighbour on that side covers its facing edge, as a one-way cell of
        `under` (`cells_under`) does."""
        var k = self.get(x, y)
        var d = _dir_of(shape.norm(i))
        if k == Tile.one_way:
            return d == Side.up and not _covers(self.held(x, y, 0, 1, under), Side.down)
        if not d:
            return True
        if d == Side.left:
            return not _covers(self.held(x, y, -1, 0, under), Side.right)
        if d == Side.right:
            return not _covers(self.held(x, y, 1, 0, under), Side.left)
        if d == Side.down:
            return not _covers(self.held(x, y, 0, -1, under), Side.up)
        return not _covers(self.held(x, y, 0, 1, under), Side.down)


comptime ALL_AROUND: Int = 0x1FF  # every cell around, for `under`


@always_inline
def _bit(dx: Int, dy: Int) -> Int:
    return 1 << (3 * dy + dx + 4)


def lowest_between(body: Poly2, left: Real, right: Real) -> Real:
    """The height of the body's lowest point in this range of x, or of all of
    it when it has none there."""
    var out = Real.max
    var r = body.radius
    for i in range(body.count):
        var a = body.vert(i)
        var dx = min(max(a[0], left), right) - a[0]
        if abs(dx) <= r:
            out = min(out, a[1] - sqrt(r * r - dx * dx))
        # the edge, moved out by the radius on its lower side
        var b = body.vert(i + 1 if i + 1 < body.count else 0)
        var e = b - a
        var l = len2(e)
        if l <= 0:
            continue
        var down = Vec2(e[1], -e[0]) * (r / l if e[0] > 0 else -r / l)
        a = a + down
        b = b + down
        var x0 = max(min(a[0], b[0]), left)
        var x1 = min(max(a[0], b[0]), right)
        if x0 > x1:
            continue
        if e[0] == 0:
            out = min(out, min(a[1], b[1]))
        else:
            out = min(out, min(a[1] + (x0 - a[0]) * e[1] / e[0], a[1] + (x1 - a[0]) * e[1] / e[0]))
    return out if out < Real.max else body.bounds()[0][1]


def cells_under(grid: TileGrid2, x: Int, y: Int, body: Poly2, depth: Real = ONE_WAY_TOLERANCE) -> Int:
    """The one-way cells around cell (x, y) that the body is above: a bit for
    each. They hold it, so for it their neighbours' sides are covered. In the
    row of the cell above means at most `depth` below the top."""
    var out = 0
    var low = Real.max  # of the whole body, once it is asked for
    for dy in range(-1, 2):
        for dx in range(-1, 2):
            if grid.get(x + dx, y + dy) != Tile.one_way:
                continue
            if low == Real.max:
                low = body.bounds()[0][1]
            var least = -(depth if dy == 0 else ONE_WAY_TOLERANCE)
            var top = grid.top(y + dy)
            var left = grid.origin[0] + Real(x + dx) * grid.cell
            if low - top >= least or lowest_between(body, left, left + grid.cell) - top >= least:
                out |= _bit(dx, dy)
    return out


def solid_around(right_up: Tile, left_up: Tile, left_down: Tile, right_down: Tile) -> Int:
    """What is solid around a grid point, from its four cells: bit k for the
    45 degrees that begin at 45 k."""
    var out = 0
    if right_up == Tile.solid or right_up == Tile.slope_up_left:
        out |= 0b11
    elif right_up == Tile.slope_up_right:
        out |= 0b01
    if left_up == Tile.solid or left_up == Tile.slope_up_right:
        out |= 0b11 << 2
    elif left_up == Tile.slope_up_left:
        out |= 0b10 << 2
    if left_down == Tile.solid:
        out |= 0b11 << 4
    elif left_down == Tile.slope_up_right:
        out |= 0b10 << 4
    if right_down == Tile.solid:
        out |= 0b11 << 6
    elif right_down == Tile.slope_up_left:
        out |= 0b01 << 6
    return out


def outer_corner(solid: Int) -> Optional[Tuple[Vec2, Vec2]]:
    """The two directions between which all of `solid_around` is, counter-clockwise
    from the first to the second, when that is at most half a turn."""
    for k in range(8):
        # the first solid part after four empty ones
        var turned = ((solid << 8) | solid) >> k
        if turned & 1 != 0 and (turned >> 4) & 0b1111 == 0:
            var last = 3
            while (turned >> last) & 1 == 0:
                last -= 1
            return (_way(k), _way(k + last + 1))
    return None


def _way(k: Int) -> Vec2:
    """The unit vector at 45 k degrees."""
    var m = k % 8
    var x: Real = 0 if m % 4 == 2 else (1 if m % 4 == 0 else _ROOT_HALF)
    var y: Real = 0 if m % 4 == 0 else (1 if m % 4 == 2 else _ROOT_HALF)
    return Vec2(-x if 2 < m < 6 else x, -y if m > 4 else y)


def _corner_at(grid: TileGrid2, x: Int, y: Int, p: Vec2, under: Int) -> Optional[Tuple[Vec2, Vec2]]:
    """`outer_corner` of the ground around the corner `p` of cell (x, y)."""
    var off = (p - grid.origin) / grid.cell
    var r = Int(off[0] - Real(x) > Real(0.5))
    var u = Int(off[1] - Real(y) > Real(0.5))
    return outer_corner(
        solid_around(
            grid.held(x, y, r, u, under),
            grid.held(x, y, r - 1, u, under),
            grid.held(x, y, r - 1, u - 1, under),
            grid.held(x, y, r, u - 1, under),
        )
    )


def holds(grid: TileGrid2, x: Int, y: Int, tile: Poly2, n: Vec2, under: Int) -> Bool:
    """Can cell (x, y) push a body along `n`? Along the normal of an exposed
    edge, and from a corner of the ground along the normals between those of
    the two surfaces that meet there. `under`: `cells_under`."""
    var j = 0
    for i in range(tile.count):
        if dot2(n, tile.norm(i)) > Real(0.9999):
            return grid.edge_exposed(x, y, tile, i, under)
        if dot2(tile.vert(i) - tile.vert(j), n) > 0:
            j = i
    var ways = _corner_at(grid, x, y, tile.vert(j), under)
    return Bool(ways) and max(dot2(ways.value()[0], n), dot2(ways.value()[1], n)) < _CORNER_SLACK


def flat_way(grid: TileGrid2, x: Int, y: Int, tile: Poly2, n: Vec2, under: Int) -> Int:
    """The edge of cell (x, y) whose normal a contact along `n` has to take:
    one that is exposed and less than 8 degrees from `n`, when the body
    touches the cell where the ground goes straight on into the next one.
    A box that was turned by 0.1 degrees got its own side's normal there from
    one cell and the wall's from the next, and pressed between two walls it
    went faster at every tick (#342). -1: none, as at a corner of the ground."""
    var j = 0
    for i in range(1, tile.count):
        if dot2(tile.vert(i) - tile.vert(j), n) > 0:
            j = i
    for i in range(tile.count):
        var d = dot2(tile.norm(i), n)
        if _SAME_WAY < d < Real(0.9999999) and grid.edge_exposed(x, y, tile, i, under):
            var ways = _corner_at(grid, x, y, tile.vert(j), under)
            if ways and dot2(ways.value()[0], ways.value()[1]) < Real(-0.9999):
                return i
    return -1


def _separation(body: Poly2, p: Vec2, n: Vec2) -> Real:
    """Of the body from the line through `p` with normal `n`."""
    var out = Real.max
    for i in range(body.count):
        out = min(out, dot2(body.vert(i) - p, n))
    return out - body.radius


def _other_side(grid: TileGrid2, x: Int, y: Int, p: Vec2, body: Poly2, under: Int) -> Real:
    """The separation of the body from the surfaces that meet at the corner `p`
    of cell (x, y): the larger one."""
    var ways = _corner_at(grid, x, y, p, under)
    if not ways:
        return -Real.max
    var a = ways.value()[0]
    var b = ways.value()[1]
    return max(_separation(body, p, Vec2(a[1], -a[0])), _separation(body, p, Vec2(-b[1], b[0])))


def _any_exposed(grid: TileGrid2, x: Int, y: Int, tile: Poly2, under: Int) -> Bool:
    for i in range(tile.count):
        if grid.edge_exposed(x, y, tile, i, under):
            return True
    return False


comptime _SAME_WAY: Real = 0.99026807  # cosine of 8 degrees


def collide_tile(
    grid: TileGrid2,
    x: Int,
    y: Int,
    body: Poly2,
    speculative: Real,
    allow_one_way: Bool,
    one_way_depth: Real = ONE_WAY_TOLERANCE,
    middle: Optional[Vec2] = None,
    held: Int = 0,
) -> Manifold2:
    """Contact of `body` (world frame) with cell (x, y); the normal points
    from the tile to the body. A one-way cell holds what is at most
    `one_way_depth` below its top, and then covers the sides of the cells next
    to it (#346). A body that is deep in the tiles gets out
    through a face that has its `middle` outside (none: that of its corners).
    `held`: one-way cells that it is above for another reason (`cells_under`)."""
    var k = grid.get(x, y)
    if k == Tile.empty:
        return Manifold2.empty()
    var tile = grid.cell_shape(x, y)
    var under = held
    if not _any_exposed(grid, x, y, tile, under):
        return Manifold2.empty()
    if allow_one_way and k != Tile.one_way and held != ALL_AROUND:
        under |= cells_under(grid, x, y, body, one_way_depth)
        if under != held and not _any_exposed(grid, x, y, tile, under):
            return Manifold2.empty()
    if k == Tile.one_way:
        if not allow_one_way:
            return Manifold2.empty()
        var m = collide_face(tile.vert(2), tile.vert(3), body, speculative)
        for i in range(m.count):
            if m.point(i).separation < -one_way_depth:
                return Manifold2.empty()
        return m
    var m = collide(tile, body, speculative)
    if m.count == 0:
        return m
    var way = flat_way(grid, x, y, tile, m.normal, under)
    if way >= 0:
        var on_it = collide_face(tile.vert(way), tile.vert((way + 1) % tile.count), body, speculative)
        if on_it.count > 0:
            return on_it
    if holds(grid, x, y, tile, m.normal, under):
        return m
    # the exposed edge the body penetrates least, among the edges the
    # body's centre is outside of. If it penetrates another surface at one of
    # the edge's ends less, that surface holds it
    var centre = Vec2(0, 0)
    if middle:
        centre = middle.value()
    else:
        for j in range(body.count):
            centre = centre + body.vert(j)
        centre = centre / Real(body.count)
    var best = -1
    var best_sep = -Real.max
    for i in range(tile.count):
        if not grid.edge_exposed(x, y, tile, i, under):
            continue
        var a = tile.vert(i)
        if dot2(centre - a, tile.norm(i)) < 0:
            continue
        var sep = _separation(body, a, tile.norm(i))
        if sep > best_sep and max(_other_side(grid, x, y, a, body, under), _other_side(grid, x, y, tile.vert((i + 1) % tile.count), body, under)) < sep + 0.1 * LINEAR_SLOP:
            best_sep = sep
            best = i
    if best < 0:
        return Manifold2.empty()
    return collide_face(tile.vert(best), tile.vert((best + 1) % tile.count), body, speculative)


def covered(grid: TileGrid2, x: Int, y: Int, n: Vec2) -> Bool:
    """Is `n`, where a cast hit cell (x, y), the normal of an edge that the
    next cell covers? Only what is in the ground already gets there: the
    corner of a plate, a little in the floor, was stopped at every seam it
    slid over (#491)."""
    var tile = grid.cell_shape(x, y)
    for i in range(tile.count):
        if dot2(n, tile.norm(i)) > Real(0.9999):
            return not grid.edge_exposed(x, y, tile, i, 0)
    return False


def solid_for_cast(grid: TileGrid2, x: Int, y: Int, low: Real, dy: Real) -> Bool:
    """Whether a cast whose shape's lowest point is at `low`, moving with
    vertical component `dy`, can hit cell (x, y): one-way cells only from
    above while moving down."""
    var k = grid.get(x, y)
    if k == Tile.empty:
        return False
    if k == Tile.one_way:
        return dy < 0 and low >= grid.top(y) - ONE_WAY_TOLERANCE
    return True
