"""Tile grid collision for `physics2d` (ROADMAP 17.106).

A `TileGrid2` is a static grid of square cells: empty, solid, or one-way
(solid only from above). Bodies collide with each nearby solid cell as a
box, but only through the cell's exposed faces: a face shared with
another solid cell is never a contact normal, so a box sliding across a
floor of tiles does not catch on the seams between them (the "ghost
collision" of per-tile boxes). A contact whose SAT normal would point
through a covered face is replaced by a contact against the nearest
exposed face.

One-way cells expose only their top face and only to a body whose lowest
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

comptime FACE_LEFT = 1
comptime FACE_RIGHT = 2
comptime FACE_DOWN = 4
comptime FACE_UP = 8

comptime ONE_WAY_TOLERANCE: Real = 0.02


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
        if kind > TILE_ONE_WAY:
            raise Error("TileGrid2.set: unknown tile kind " + String(kind))
        self.kinds[y * self.width + x] = kind

    @always_inline
    def get(self, x: Int, y: Int) -> UInt8:
        if x < 0 or y < 0 or x >= self.width or y >= self.height:
            return TILE_EMPTY
        return self.kinds[y * self.width + x]

    def cell_of(self, p: Vec2) -> Tuple[Int, Int]:
        var q = (p - self.origin) / self.cell
        return (Int(_floor(q[0])), Int(_floor(q[1])))

    def cell_box(self, x: Int, y: Int) -> Poly2:
        var h = self.cell * Real(0.5)
        var c = self.origin + Vec2((Real(x) + Real(0.5)) * self.cell, (Real(y) + Real(0.5)) * self.cell)
        return Poly2.box(h, h, c)

    def exposed(self, x: Int, y: Int) -> Int:
        """Faces of solid cell (x, y) not covered by a solid neighbour (cells
        outside the grid count as empty). One-way cells expose only the top,
        and only if the cell above is not solid."""
        var k = self.get(x, y)
        if k == TILE_ONE_WAY:
            return FACE_UP if self.get(x, y + 1) != TILE_SOLID else 0
        var m = 0
        if self.get(x - 1, y) != TILE_SOLID:
            m |= FACE_LEFT
        if self.get(x + 1, y) != TILE_SOLID:
            m |= FACE_RIGHT
        if self.get(x, y - 1) != TILE_SOLID:
            m |= FACE_DOWN
        if self.get(x, y + 1) != TILE_SOLID:
            m |= FACE_UP
        return m


@always_inline
def _floor(x: Real) -> Real:
    var t = Real(Int(x))
    return t - 1 if t > x else t


def _face_normal(face: Int) -> Vec2:
    if face == FACE_LEFT:
        return Vec2(-1, 0)
    if face == FACE_RIGHT:
        return Vec2(1, 0)
    if face == FACE_DOWN:
        return Vec2(0, -1)
    return Vec2(0, 1)


def _face_allows(mask: Int, n: Vec2) -> Bool:
    """True when normal `n` (tile -> body) leaves through an exposed face:
    every covered face direction must be at least 60 degrees away."""
    comptime C = Real(0.5)
    if (mask & FACE_LEFT) == 0 and -n[0] > C:
        return False
    if (mask & FACE_RIGHT) == 0 and n[0] > C:
        return False
    if (mask & FACE_DOWN) == 0 and -n[1] > C:
        return False
    if (mask & FACE_UP) == 0 and n[1] > C:
        return False
    return True


def _face(tile: Poly2, face: Int, body: Poly2, speculative: Real) -> Manifold2:
    """`body` against one face of a tile box (vertices 0..3 counter-clockwise
    from the lower left), that face's outward normal forced."""
    var lo = tile.vert(0)
    var hi = tile.vert(2)
    if face == FACE_UP:
        return collide_face(Vec2(hi[0], hi[1]), Vec2(lo[0], hi[1]), body, speculative)
    if face == FACE_DOWN:
        return collide_face(Vec2(lo[0], lo[1]), Vec2(hi[0], lo[1]), body, speculative)
    if face == FACE_LEFT:
        return collide_face(Vec2(lo[0], hi[1]), Vec2(lo[0], lo[1]), body, speculative)
    return collide_face(Vec2(hi[0], lo[1]), Vec2(hi[0], hi[1]), body, speculative)


def collide_tile(grid: TileGrid2, x: Int, y: Int, body: Poly2, speculative: Real, allow_one_way: Bool) -> Manifold2:
    """Contact of `body` (world frame) with cell (x, y); the normal points
    from the tile to the body."""
    var mask = grid.exposed(x, y)
    if mask == 0:
        return Manifold2.empty()
    var tile = grid.cell_box(x, y)
    if grid.get(x, y) == TILE_ONE_WAY:
        if not allow_one_way:
            return Manifold2.empty()
        var m = _face(tile, FACE_UP, body, speculative)
        for i in range(m.count):
            if m.point(i).separation < -ONE_WAY_TOLERANCE:
                return Manifold2.empty()
        return m
    var m = collide(tile, body, speculative)
    if m.count == 0 or _face_allows(mask, m.normal):
        return m
    # nearest exposed face by penetration
    var best = 0
    var best_sep = -Real.MAX
    for f in [FACE_LEFT, FACE_RIGHT, FACE_DOWN, FACE_UP]:
        if (mask & f) == 0:
            continue
        var n = _face_normal(f)
        var plane = Real(-1e30)
        for i in range(tile.count):
            plane = max(plane, dot2(tile.vert(i), n))
        var deepest = Real.MAX
        for i in range(body.count):
            deepest = min(deepest, dot2(body.vert(i), n) - body.radius - plane)
        if deepest > best_sep:
            best_sep = deepest
            best = f
    return _face(tile, best, body, speculative)
