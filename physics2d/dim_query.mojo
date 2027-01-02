"""World queries over the dimension (ROADMAP 17.107 step 4): ray cast, shape
cast, overlaps and pushes against the bodies, and in 2D the tile grid, of a
`World[D]`.

    var h = raycast(w, Vec2(0, 5), Vec2(0, -10))      # down 10 m
    if h.hit:
        print(h.point, h.normal, h.fraction, h.cell)  # cell >= 0: a tile

A shape is in the world: a `Poly2`, or a `Shape3` after `placed`.
`cast_shape` moves it along a translation, without turning it, and reports the
first thing it touches, to within `CAST_TOLERANCE`. What it touches at the
start counts when it goes toward it; what it is inside of is hit at once, with
the normal against the way. A mesh is a sheet with two sides; a height field
is met from above only.

One-way tiles and bodies stop only a shape moving down whose lowest point
starts above their top. Bodies are filtered by the `mask` against each body's
category; `ignore` skips one body (the caster's own), and sensors are not
seen. Bodies are tested by bounding box first (a linear scan: queries are per
character, not per body).
"""

from collision.collider_set import ShapeKind
from geometry.vec import Real, Vec2, Vec3
from .collide2d import collide
from .collide3d import collide3
from .collide_ground import GroundTouch, cast_onto, over_ground, touch_ground
from .collide_hull import Cast3, cast_solid, gap3
from .dim_math import VT, vfinite
from .dim_world import BodyId, ShapeT, World, shape_ball, shape_bounds
from .distance2d import Cast2, cast, distance
from .shape2d import Poly2
from .shape3d import Shape3
from .tile2d import ONE_WAY_TOLERANCE, Tile, TileGrid2, floor_real, solid_for_cast


@fieldwise_init
struct Hit[D: Int](Copyable, ImplicitlyCopyable, Movable):
    var hit: Bool
    var body: BodyId  # slot -1 for a tile
    var cell: Int  # tile cell (y * width + x), -1 for a body
    var fraction: Real
    var point: VT[Self.D]
    var normal: VT[Self.D]  # surface normal at the hit, toward the caster

    @staticmethod
    def miss() -> Self:
        return Self(False, BodyId(-1, 0), -1, 1, VT[Self.D](0), VT[Self.D](0))


@fieldwise_init
struct Push[D: Int](Copyable, ImplicitlyCopyable, Movable):
    """Moved by `normal * depth` the shape is out of `body` (slot -1: a tile)."""

    var body: BodyId
    var normal: VT[Self.D]
    var depth: Real


@fieldwise_init
struct _Met[D: Int](Copyable, ImplicitlyCopyable, Movable):
    var hit: Bool
    var fraction: Real
    var point: VT[Self.D]
    var normal: VT[Self.D]


def _met(c: Cast2) -> _Met[2]:
    return _Met[2](c.hit, c.fraction, c.point, c.normal)


def _cast[D: Int](a: ShapeT[D], d: VT[D], b: ShapeT[D]) -> _Met[D]:
    comptime if D == 2:
        return rebind[_Met[D]](_met(cast(rebind[Poly2](a), rebind[Vec2](d), rebind[Poly2](b))))
    else:
        var on = rebind[Shape3](b)
        var c: Optional[Cast3]
        if on.is_ground():
            c = cast_onto[True](rebind[Shape3](a), rebind[Vec3](d), on)
        else:
            c = cast_solid[True](rebind[Shape3](a), rebind[Vec3](d), on)
        if not c:
            return _Met[D](False, 1, VT[D](0), VT[D](0))
        var h = c.value()
        return _Met[D](True, h.fraction, rebind[VT[D]](h.point), rebind[VT[D]](h.normal))


def _better[D: Int](mut best: Hit[D], c: _Met[D], body: BodyId, cell: Int):
    if c.hit and (not best.hit or c.fraction < best.fraction):
        best = Hit[D](True, body, cell, c.fraction, c.point, c.normal)


def _tile_ok(grid: TileGrid2, x: Int, y: Int, shape: Poly2, delta: Vec2, one_way: Bool) -> Bool:
    if not one_way and grid.get(x, y) == Tile.one_way:
        return False
    return solid_for_cast(grid, x, y, shape.bounds()[0][1], delta[1])


def _cast_tiles(g: TileGrid2, shape: Poly2, delta: Vec2, one_way: Bool, mut best: Hit[2]):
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
        _ray_tiles(g, shape.vert(0), delta, one_way, best)
        return
    for y in range(y0, y1 + 1):
        for x in range(x0, x1 + 1):
            if not _tile_ok(g, x, y, shape, delta, one_way):
                continue
            _better[2](best, _met(cast(shape, delta, g.cell_shape(x, y))), BodyId(-1, 0), y * g.width + x)


def _ray_tiles(g: TileGrid2, o: Vec2, d: Vec2, one_way: Bool, mut best: Hit[2]):
    """Grid walk (Amanatides-Woo): cells in the order the ray enters them,
    so the first cell that hits is the nearest tile."""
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
                _better[2](best, _met(c), BodyId(-1, 0), cy * g.width + cx)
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


@always_inline
def _apart[D: Int](b: Tuple[VT[D], VT[D]], lo: VT[D], hi: VT[D]) -> Bool:
    var out = False
    comptime for k in range(D):
        out = out or b[0][k] > hi[k] or b[1][k] < lo[k]
    return out


@always_inline
def _seen[D: Int](w: World[D], i: Int, mask: UInt32, ignore: Int) -> Bool:
    return w.alive[i] and not w.sensor[i] and i != ignore and (w.category[i] & mask) != 0


def cast_shape[D: Int](
    w: World[D],
    shape: ShapeT[D],
    delta: VT[D],
    mask: UInt32 = 0xFFFFFFFF,
    ignore: Int = -1,
    tiles: Bool = True,
    one_way: Bool = True,
) -> Hit[D]:
    """The first body or tile that `shape` (world frame) touches when moved
    by `delta`. `one_way = False` passes through one-way tiles and bodies
    (dropping through). One-way bodies (`World.set_one_way`) stop only a
    shape moving down whose lowest point starts above their top."""
    var best = Hit[D].miss()
    if not vfinite[D](delta):
        return best
    var b = shape_bounds[D](shape)
    var lo = min(b[0], b[0] + delta)
    var hi = max(b[1], b[1] + delta)
    for i in range(len(w.alive)):
        if not _seen(w, i, mask, ignore):
            continue
        var ob = shape_bounds[D](w.world_shape[i])
        if _apart[D](ob, lo, hi):
            continue
        if w.one_way[i] and (not one_way or delta[1] >= 0 or b[0][1] < ob[1][1] - ONE_WAY_TOLERANCE):
            continue
        _better[D](best, _cast[D](shape, delta, w.world_shape[i]), w.id_of(i), -1)
    comptime if D == 2:
        if tiles:
            var h = rebind[Hit[2]](best)
            _cast_tiles(w.tiles, rebind[Poly2](shape), rebind[Vec2](delta), one_way, h)
            best = rebind[Hit[D]](h)
    return best


def raycast[D: Int](
    w: World[D], origin: VT[D], delta: VT[D], mask: UInt32 = 0xFFFFFFFF, ignore: Int = -1, tiles: Bool = True, one_way: Bool = True
) -> Hit[D]:
    """The first body or tile on the segment origin -> origin + delta."""
    return cast_shape[D](w, shape_ball[D](origin, 0), delta, mask, ignore, tiles, one_way)


def overlap_aabb[D: Int](w: World[D], lo: VT[D], hi: VT[D], mask: UInt32 = 0xFFFFFFFF) -> List[BodyId]:
    """Bodies whose bounding boxes overlap [lo, hi], in slot order."""
    var out = List[BodyId]()
    for i in range(len(w.alive)):
        if _seen(w, i, mask, -1) and not _apart[D](shape_bounds[D](w.world_shape[i]), lo, hi):
            out.append(w.id_of(i))
    return out^


def overlap_shape[D: Int](w: World[D], shape: ShapeT[D], mask: UInt32 = 0xFFFFFFFF, ignore: Int = -1) -> List[BodyId]:
    """Bodies whose shapes overlap `shape` (world frame), in slot order."""
    var out = List[BodyId]()
    var b = shape_bounds[D](shape)
    for i in range(len(w.alive)):
        if not _seen(w, i, mask, ignore) or _apart[D](shape_bounds[D](w.world_shape[i]), b[0], b[1]):
            continue
        var over: Bool
        comptime if D == 2:
            over = distance(rebind[Poly2](shape), rebind[Poly2](w.world_shape[i])).overlap
        else:
            var s = rebind[Shape3](shape)
            var on = rebind[Shape3](w.world_shape[i])
            if on.is_ground():
                over = over_ground(s, on)
            else:
                var g = gap3(s, on)
                over = g.overlap or g.dist < 0
        if over:
            out.append(w.id_of(i))
    return out^


def _round(s: Shape3) -> Real:
    """How far a rounded box reaches beyond its core: the contact functions
    see the core only."""
    return s.r if s.kind == ShapeKind.box else 0


def push_out[D: Int](
    w: World[D], shape: ShapeT[D], mask: UInt32 = 0xFFFFFFFF, ignore: Int = -1, tiles: Bool = True
) -> List[Push[D]]:
    """A push out of each body and tile that `shape` (world frame) overlaps;
    of a mesh one for each of its surfaces. One-way tiles and bodies never
    push: they are passed from below.

    Of the ground (a mesh or a height field) a shape that is far in may get no
    push: of random overlaps 2 % with a mesh, where the core crosses a ridge,
    and 6 % (capsules) and 33 % (boxes) with a field, mostly of shapes that lie
    largely under it. A shape wholly below the lowest point of a field is not
    seen at all. A character gets there only when it is put there."""
    var out = List[Push[D]]()
    var b = shape_bounds[D](shape)
    comptime if D == 2:
        if tiles:
            var s = rebind[Poly2](shape)
            for cell in _tiles_under(w.tiles, s):
                _push2[D](out, s, w.tiles.cell_shape(cell % w.tiles.width, cell // w.tiles.width), BodyId(-1, 0))
    for i in range(len(w.alive)):
        if not _seen(w, i, mask, ignore) or w.one_way[i] or _apart[D](shape_bounds[D](w.world_shape[i]), b[0], b[1]):
            continue
        comptime if D == 2:
            _push2[D](out, rebind[Poly2](shape), rebind[Poly2](w.world_shape[i]), w.id_of(i))
        else:
            _push3[D](out, rebind[Shape3](shape), rebind[Shape3](w.world_shape[i]), w.id_of(i))
    return out^


def _push2[D: Int](mut out: List[Push[D]], s: Poly2, on: Poly2, body: BodyId):
    var r = distance(s, on)
    if r.core_distance > 0:
        if r.distance < 0:
            out.append(Push[D](body, rebind[VT[D]](-r.normal), -r.distance))
        return
    var m = collide(s, on, 0)
    var deep: Real = 0
    for k in range(m.count):
        deep = max(deep, -m.point(k).separation)
    if deep > 0:
        out.append(Push[D](body, rebind[VT[D]](-m.normal), deep))


def _push3[D: Int](mut out: List[Push[D]], s: Shape3, on: Shape3, body: BodyId):
    var more = _round(s)
    if on.is_ground():
        var w = GroundTouch()
        touch_ground(s, on, more, w)
        for m in w.out:
            var deep = -Real.max
            for k in range(m.count):
                deep = max(deep, m.depths[k] + more)
            if deep > 0:
                out.append(Push[D](body, rebind[VT[D]](m.normal), deep))
        return
    var g = gap3(s, on)
    if not g.overlap:
        if g.dist < 0:
            out.append(Push[D](body, rebind[VT[D]](-g.normal), -g.dist))
        return
    var m = collide3(s, on, more)
    var deep = -Real.max
    for k in range(m.count):
        deep = max(deep, m.depths[k] + more)
    if deep > 0:
        out.append(Push[D](body, rebind[VT[D]](-m.normal), deep))


def overlap_tiles(w: World[2], shape: Poly2) -> List[Int]:
    """Solid and slope (not one-way) tile cells that `shape` overlaps."""
    return _tiles_under(w.tiles, shape)


def _tiles_under(g: TileGrid2, shape: Poly2) -> List[Int]:
    var out = List[Int]()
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
