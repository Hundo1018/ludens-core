"""Balls that pass a shape in the air within a tick (ROADMAP 17.107, #300).

A speculative contact takes the distance and the normal of the start of the
tick for the whole tick, and pushed aside a ball that would have gone by.
Before one is made for a ball that does not touch yet, `stays_off` looks at the
free way of its centre: at the least distance to the shape.

Used by `World2` and `World[D]` (a ball and a body or a tile) and by
`MixedWorld` (a 3D ball and a flat 2D shape).
"""

from std.math import sqrt
from geometry.vec import Real, Vec2
from .shape2d import Poly2, Rot2, cross_sv, dot2, len2
from .collide2d import Manifold2
from .distance2d import CAST_TOLERANCE
from .tile2d import ONE_WAY_TOLERANCE, Tile, TileGrid2, collide_tile

comptime _GOLDEN: Real = 0.618034
comptime PUSHES: Real = 2  # ticks of closing within which a contact pushes: the last relax pass looks one substep past the tick
comptime GRAZE: Real = 1e-4  # m: a ball of one world that passes at this distance does not touch


trait Way:
    """The way of a ball's centre past a shape."""

    def gap(self, t: Real) -> Real:
        """How far the centre is from the shape at time t."""
        ...


def stays_off[W: Way](way: W, fast: Real, turns: Bool, within: Real, dt: Real) -> Bool:
    """Does the centre stay farther than `within` for the whole tick? `fast`:
    no faster do the two come together. `turns`: the shape does. False when it
    is not sure."""
    var near = way.gap(0)
    if near <= within:
        return False
    if near - fast * dt > within:
        return True
    if turns:
        # conservative advancement: it cannot be there sooner than the distance allows
        var t: Real = 0
        for _ in range(256):
            t += (near - within) / fast
            if t >= dt:
                return True
            near = way.gap(t)
            if near <= within:
                return False
        return False
    # the distance to a convex shape along a line falls and then rises: golden section
    var lo: Real = 0
    var hi = dt
    var a = hi - _GOLDEN * (hi - lo)
    var b = lo + _GOLDEN * (hi - lo)
    var fa = way.gap(a)
    var fb = way.gap(b)
    for _ in range(40):
        near = min(fa, fb)
        if near <= within:
            return False
        if near - fast * (hi - lo) > within:
            return True
        if fa < fb:
            hi = b
            b = a
            fb = fa
            a = hi - _GOLDEN * (hi - lo)
            fa = way.gap(a)
        else:
            lo = a
            a = b
            fa = fb
            b = lo + _GOLDEN * (hi - lo)
            fb = way.gap(b)
    return min(fa, fb) > within


@fieldwise_init
struct _PastFlat(Way):
    var shape: Poly2
    var c: Vec2
    var arm: Vec2  # from c to the centre at the start, in the plane
    var go: Vec2  # relative velocity in the plane
    var spin: Real
    var height: Real
    var comes: Real

    def gap(self, t: Real) -> Real:
        var p = self.arm + self.go * t
        if self.spin != 0:
            p = Rot2.from_angle(-self.spin * t).rotate(p)
        var off = max(outside(self.shape, self.c + p), Real(0))
        var h = self.height + self.comes * t
        return sqrt(off * off + h * h)


def flies_past(shape: Poly2, c: Vec2, vel: Vec2, spin: Real, at: Vec2, height: Real, v: Vec2, comes: Real, within: Real, dt: Real) -> Bool:
    """Does a point stay farther than `within`, and 1 mm more, from a flat 2D
    shape for the whole tick? The shape moves at `vel` and turns at `spin` about `c`. The point is over `at` in the plane, at `height`
    from it, and moves at `v` in the plane and `comes` along the normal."""
    var arm = at - c
    var go = v - vel
    var fast = sqrt(dot2(go, go) + comes * comes)
    if spin != 0:
        fast += abs(spin) * (len2(arm) + len2(go) * dt)
    return stays_off(_PastFlat(shape, c, arm, go, spin, height, comes), fast, spin != 0, within + CAST_TOLERANCE, dt)


def circle_passes(ball: Poly2, at: Vec2, v: Vec2, m: Manifold2, shape: Poly2, c: Vec2, vel: Vec2, spin: Real, dt: Real) -> Bool:
    """Would the contact `m` of a circle about its body's centre `at`, which
    does not touch the shape yet, push it in this tick, though it goes by? A
    contact that would not push stays: a ball at rest or slow keeps all."""
    if ball.count != 1 or m.count != 1 or m.point(0).separation <= 0 or len2(ball.vert(0) - at) > CAST_TOLERANCE:
        return False
    var p = m.point(0).point
    var closing = dot2(m.normal, vel + cross_sv(spin, p - c) - v)
    if (closing if dot2(m.normal, at - p) > 0 else -closing) * dt * PUSHES <= m.point(0).separation:
        return False
    var arm = at - c
    var go = v - vel
    var fast = len2(go)
    if spin != 0:
        fast += abs(spin) * (len2(arm) + fast * dt * PUSHES)
    # one that only does not get there yet is not one that goes by
    return stays_off(_PastFlat(shape, c, arm, go, spin, 0, 0), fast, spin != 0, ball.radius + GRAZE, dt * PUSHES)


def circle_passes_tile(
    grid: TileGrid2, x: Int, y: Int, ball: Poly2, at: Vec2, v: Vec2, m: Manifold2, lo: Vec2, hi: Vec2, reach: Real, one_way: Bool, dt: Real
) -> Bool:
    """`circle_passes` for the contact `m` with cell (x, y). `lo` and `hi`: the
    bounds that the ball's contacts were looked for in, at `reach`.

    Where it hits another cell on its way, one of those must have a contact.
    A cell whose edge towards the ball is covered by its neighbour has none
    yet, nor has the next one-way cell, and then the one of the neighbour
    stays: it has to stop the ball."""
    if not circle_passes(ball, at, v, m, grid.cell_shape(x, y), at, Vec2(0, 0), 0, dt):
        return False
    var c0 = grid.cell_of(lo)
    var c1 = grid.cell_of(hi)
    var hits = False
    for cy in range(max(c0[1], 0), min(c1[1], grid.height - 1) + 1):
        for cx in range(max(c0[0], 0), min(c1[0], grid.width - 1) + 1):
            var kind = grid.kinds[cy * grid.width + cx]
            if kind == Tile.empty or (cx == x and cy == y):
                continue
            if kind == Tile.one_way and (not one_way or at[1] - ball.radius < grid.top(cy) - ONE_WAY_TOLERANCE):
                continue
            if stays_off(_PastFlat(grid.cell_shape(cx, cy), at, Vec2(0, 0), v, 0, 0, 0), len2(v), False, ball.radius + GRAZE, dt):
                continue
            if collide_tile(grid, cx, cy, ball, reach, one_way).count > 0:
                return True
            hits = True
    return not hits


def outside(s: Poly2, p: Vec2) -> Real:
    """How far the point is outside the outline of a placed 2D shape; not
    above 0 inside."""
    if s.count == 1:
        return len2(p - s.vert(0)) - s.radius
    if s.count > 2:
        var out: Real = -1e30
        for k in range(s.count):
            out = max(out, dot2(s.norm(k), p - s.vert(k)))
        if out <= 0:
            return out - s.radius
    var near: Real = 1e30
    for k in range(s.count):
        var a = s.vert(k)
        var e = s.vert(k + 1 if k + 1 < s.count else 0) - a
        var l = dot2(e, e)
        var t = min(max(dot2(p - a, e) / l, Real(0)), Real(1)) if l > 0 else Real(0)
        near = min(near, len2(p - a - e * t))
    return near - s.radius
