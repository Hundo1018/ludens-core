"""World queries for `physics2d` (ROADMAP 17.106): ray cast, shape cast and
overlap tests against the bodies and the tile grid of a `World[2]`.

    var h = raycast(w, Vec2(0, 5), Vec2(0, -10))      # down 10 m
    if h.hit:
        print(h.point, h.normal, h.fraction, h.cell)  # cell >= 0: a tile

`cast_shape` moves a world-frame `Poly2` along a translation and reports
the first thing it touches (`distance2d.cast`, conservative advancement,
to within `CAST_TOLERANCE`). One-way tiles stop only a shape moving down
whose lowest point starts above the tile top. Bodies are filtered by the
`mask` against each body's category; `ignore` skips one body (the caster's
own), and sensors are not seen. Bodies are tested by bounding box first (a
linear scan: queries are per character, not per body).
"""

from geometry.vec import Real, Vec2
from .shape2d import Poly2, dot2, len2
from .distance2d import cast, distance, Cast2
from .tile2d import TileGrid2, Tile, ONE_WAY_TOLERANCE, solid_for_cast, floor_real
from .dim_world import World, BodyId


@fieldwise_init
struct Hit2(Copyable, ImplicitlyCopyable, Movable):
    var hit: Bool
    var body: BodyId  # slot -1 for a tile
    var cell: Int  # tile cell (y * width + x), -1 for a body
    var fraction: Real
    var point: Vec2
    var normal: Vec2  # surface normal at the hit, toward the caster

    @staticmethod
    def miss() -> Self:
        return Self(False, BodyId(-1, 0), -1, 1, Vec2(0, 0), Vec2(0, 0))


def _better(mut best: Hit2, c: Cast2, body: BodyId, cell: Int):
    if c.hit and (not best.hit or c.fraction < best.fraction):
        best = Hit2(True, body, cell, c.fraction, c.point, c.normal)


def _tile_ok(grid: TileGrid2, x: Int, y: Int, shape: Poly2, delta: Vec2, one_way: Bool) -> Bool:
    if not one_way and grid.get(x, y) == Tile.one_way:
        return False
    return solid_for_cast(grid, x, y, shape.bounds()[0][1], delta[1])


def _cast_tiles(w: World[2], shape: Poly2, delta: Vec2, one_way: Bool, mut best: Hit2):
    ref g = w.tiles
    if g.width == 0 or g.height == 0:
        return
    var b = shape.bounds()
    var lo = min(b[0], b[0] + delta)
    var hi = max(b[1], b[1] + delta)
    var c0 = g.cell_of(lo)
    var c1 = g.cell_of(hi)
    var x0 = max(c0[0], 0)
    var x1 = min(c1[0], g.width - 1)
    var y0 = max(c0[1], 0)
    var y1 = min(c1[1], g.height - 1)
    if shape.count == 1 and shape.radius == 0:
        _ray_tiles(w, shape.vert(0), delta, one_way, best)
        return
    for y in range(y0, y1 + 1):
        for x in range(x0, x1 + 1):
            if not _tile_ok(g, x, y, shape, delta, one_way):
                continue
            _better(best, cast(shape, delta, g.cell_shape(x, y)), BodyId(-1, 0), y * g.width + x)


def _ray_tiles(w: World[2], o: Vec2, d: Vec2, one_way: Bool, mut best: Hit2):
    """Grid walk (Amanatides-Woo): cells in the order the ray enters them,
    so the first cell that hits is the nearest tile."""
    ref g = w.tiles
    var p = (o - g.origin) / g.cell
    var dd = d / g.cell
    var cx = Int(floor_real(p[0]))
    var cy = Int(floor_real(p[1]))
    var sx = 1 if dd[0] > 0 else -1
    var sy = 1 if dd[1] > 0 else -1
    var big = Real(1e30)
    var tdx = abs(Real(1) / dd[0]) if dd[0] != 0 else big
    var tdy = abs(Real(1) / dd[1]) if dd[1] != 0 else big
    var nx = Real(cx + 1) - p[0] if sx > 0 else p[0] - Real(cx)
    var ny = Real(cy + 1) - p[1] if sy > 0 else p[1] - Real(cy)
    var tx = nx * tdx if dd[0] != 0 else big
    var ty = ny * tdy if dd[1] != 0 else big
    var shape = Poly2.circle(o, 0)
    var t: Real = 0
    while t <= 1:
        if cx >= 0 and cy >= 0 and cx < g.width and cy < g.height and _tile_ok(g, cx, cy, shape, d, one_way):
            var c = cast(shape, d, g.cell_shape(cx, cy))
            if c.hit:
                _better(best, c, BodyId(-1, 0), cy * g.width + cx)
                return
        if tx < ty:
            t = tx
            tx += tdx
            cx += sx
        else:
            t = ty
            ty += tdy
            cy += sy
        if best.hit and t > best.fraction:
            return


def cast_shape(
    w: World[2],
    shape: Poly2,
    delta: Vec2,
    mask: UInt32 = 0xFFFFFFFF,
    ignore: Int = -1,
    tiles: Bool = True,
    one_way: Bool = True,
) -> Hit2:
    """The first body or tile that `shape` (world frame) touches when moved
    by `delta`. `one_way = False` passes through one-way tiles and bodies
    (dropping through). One-way bodies (`World.set_one_way`) stop only a
    shape moving down whose lowest point starts above their top."""
    var best = Hit2.miss()
    var b = shape.bounds()
    var lo = min(b[0], b[0] + delta)
    var hi = max(b[1], b[1] + delta)
    for i in range(len(w.alive)):
        if not w.alive[i] or w.sensor[i] or i == ignore or (w.category[i] & mask) == 0:
            continue
        var ob = w.world_shape[i].bounds()
        if ob[0][0] > hi[0] or ob[1][0] < lo[0] or ob[0][1] > hi[1] or ob[1][1] < lo[1]:
            continue
        if w.one_way[i] and (not one_way or delta[1] >= 0 or b[0][1] < ob[1][1] - ONE_WAY_TOLERANCE):
            continue
        _better(best, cast(shape, delta, w.world_shape[i]), w.id_of(i), -1)
    if tiles:
        _cast_tiles(w, shape, delta, one_way, best)
    return best


def raycast(
    w: World[2], origin: Vec2, delta: Vec2, mask: UInt32 = 0xFFFFFFFF, ignore: Int = -1, tiles: Bool = True, one_way: Bool = True
) -> Hit2:
    """The first body or tile on the segment origin -> origin + delta."""
    return cast_shape(w, Poly2.circle(origin, 0), delta, mask, ignore, tiles, one_way)


def overlap_aabb(w: World[2], lo: Vec2, hi: Vec2, mask: UInt32 = 0xFFFFFFFF) -> List[BodyId]:
    """Bodies whose bounding boxes overlap [lo, hi], in slot order."""
    var out = List[BodyId]()
    for i in range(len(w.alive)):
        if not w.alive[i] or w.sensor[i] or (w.category[i] & mask) == 0:
            continue
        var ob = w.world_shape[i].bounds()
        if ob[0][0] > hi[0] or ob[1][0] < lo[0] or ob[0][1] > hi[1] or ob[1][1] < lo[1]:
            continue
        out.append(w.id_of(i))
    return out^


def overlap_shape(w: World[2], shape: Poly2, mask: UInt32 = 0xFFFFFFFF, ignore: Int = -1) -> List[BodyId]:
    """Bodies whose shapes overlap `shape` (world frame), in slot order."""
    var out = List[BodyId]()
    var b = shape.bounds()
    for i in range(len(w.alive)):
        if not w.alive[i] or w.sensor[i] or i == ignore or (w.category[i] & mask) == 0:
            continue
        var ob = w.world_shape[i].bounds()
        if ob[0][0] > b[1][0] or ob[1][0] < b[0][0] or ob[0][1] > b[1][1] or ob[1][1] < b[0][1]:
            continue
        if distance(shape, w.world_shape[i]).overlap:
            out.append(w.id_of(i))
    return out^


def overlap_tiles(w: World[2], shape: Poly2) -> List[Int]:
    """Solid and slope (not one-way) tile cells that `shape` overlaps."""
    var out = List[Int]()
    ref g = w.tiles
    if g.width == 0 or g.height == 0:
        return out^
    var b = shape.bounds()
    var c0 = g.cell_of(b[0])
    var c1 = g.cell_of(b[1])
    for y in range(max(c0[1], 0), min(c1[1], g.height - 1) + 1):
        for x in range(max(c0[0], 0), min(c1[0], g.width - 1) + 1):
            var k = g.kinds[y * g.width + x]
            if k == Tile.empty or k == Tile.one_way:
                continue
            if distance(shape, g.cell_shape(x, y)).overlap:
                out.append(y * g.width + x)
    return out^
