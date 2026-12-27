# tier: integration
"""The tile map of a plane when the plane moves, and when entities come onto it
(ROADMAP 17.107, #338): `MixedWorld.move_plane`, `lower`, `lower_joined`.
dt = 1/60.

A map is treated as an entity made in 2D: it keeps its shape and its angle on
the plane, and its centre is projected onto the plane's new place.

  1. The origin slides along the plane: every cell stays where it is in the
     world, within 1 mm after 2000 slides of up to 40 m, and the 2D and the 3D
     crate asleep on the map stay asleep and in place.
  2. 600 slides while bodies fall on a floor with a slope and a wall: they are
     within 1 mm of where they are without the slides.
  3. A cell changed just before a slide wakes the crate on it and no other.
  4. `lower` into a solid cell and into a slope is refused, and nothing
     changes. Into an empty and a one-way cell, over the empty half of a
     slope, on top of a cell, or as a sensor it is not. Cells of 0.05 and 50 m.
  5. `lower_joined`: one of three in a cell refuses all three.
  6. The plane moves along its normal: the map stays under what stands on it.
  7. The plane turns: a crate that would end in a solid cell refuses the turn,
     and nothing changes; a turn that leaves all of them free takes the map's
     centre along as it does an entity's.
  8. 200 random maps, planes and moves with 30 entities each: a move is refused
     and changes nothing, or no entity is in a solid cell after it.
"""

from std.math import isfinite
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3
from geometry.quat import Quat
from physics2d.shape2d import Poly2, Rot2
from physics2d.collide2d import collide
from physics2d.dim_joint import JointDef
from physics2d.dim_world import Shape3
from physics2d.motion import Motion
from physics2d.tile2d import Tile, TileGrid2
from physics2d.dim_mixed import DimChange, EntityId, MixedWorld, Plane3

comptime DT: Real = 1.0 / 60.0
comptime DEG: Real = 3.14159265358979 / 180.0


struct Rng(Movable):
    var s: UInt64

    def __init__(out self, seed: UInt64):
        self.s = seed

    def next(mut self) -> UInt64:
        self.s = self.s * 6364136223846793005 + 1442695040888963407
        return self.s >> 33

    def span(mut self, lo: Real, hi: Real) -> Real:
        return lo + (hi - lo) * Real(Int(self.next() % 10000)) / Real(10000)

    def below(mut self, n: Int) -> Int:
        return Int(self.next() % UInt64(n))


def row(origin: Vec2, cell: Real, width: Int, height: Int) raises -> TileGrid2:
    """A map whose lowest row is solid."""
    var g = TileGrid2(origin, cell, width, height)
    for x in range(width):
        g.set(x, 0, Tile.solid)
    return g^


def corner(w: MixedWorld, x: Int, y: Int) -> Vec3:
    """Where the lower left corner of a cell of plane 0 is in the world."""
    ref g = w.w2s[0].tiles
    var p = g.origin + Vec2(Real(x), Real(y)) * g.cell
    return w.planes[0].from_plane(p[0], p[1], 0)


def off(a: Vec3, b: Vec3) -> Real:
    var d = a - b
    return max(abs(d[0]), max(abs(d[1]), abs(d[2])))


def slid(w: MixedWorld, by: Vec2) -> Plane3:
    var pl = w.planes[0]
    pl.origin = pl.origin + pl.u * by[0] + pl.v * by[1]
    return pl


def in_cell(w: MixedWorld, e: EntityId) -> Bool:
    """Is a 2D entity more than 1 cm inside a cell that is not one-way?"""
    ref world = w.w2s[w.plane_of(e)]
    ref g = world.tiles
    for y in range(g.height):
        for x in range(g.width):
            if g.get(x, y) == Tile.empty or g.get(x, y) == Tile.one_way:
                continue
            var m = collide(world.world_shape[w.body(e).slot], g.cell_shape(x, y), Real(0))
            for k in range(m.count):
                if m.point(k).separation < -0.01:
                    return True
    return False


def crates_asleep(gravity: Vec3) raises -> Tuple[Bool, Real, Real, Int]:
    """Both crates asleep before and after 2000 slides, how far a cell is off,
    how far a crate, and how many slides were refused."""
    var w = MixedWorld(gravity)
    var above = gravity[2] != 0
    var g = TileGrid2(Vec2(-5, -1), 1, 10, 6)
    for x in range(10):
        for y in range(6 if above else 1):
            g.set(x, y, Tile.solid)
    w.w2s[0].set_tiles(g^)
    var flat = List[EntityId]()
    if not above:
        flat.append(w.add_2d(Poly2.box(0.5, 0.5), Vec2(-2, 0.5), Rot2.identity(), Motion.dynamic, 1, 0))
    flat.append(w.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(2, 0.5, Real(0.501) if above else Real(0), 0), Quat.identity(), Motion.dynamic, 1))
    for _ in range(180):
        w.step(DT)
    var at = List[Vec3]()
    var asleep = True
    for k in range(len(flat)):
        at.append(w.position3(flat[k]))
        asleep = asleep and w.is_sleeping(flat[k])
    var low = corner(w, 0, 0)
    var high = corner(w, 10, 6)
    var rng = Rng(338)
    var refused = 0
    for k in range(2000):
        # back towards the middle, or 2000 of them go 1 km away
        var o = w.planes[0].origin
        var to = Vec2(rng.span(-40, 40) - o[0] * Real(0.5), rng.span(-40, 40) - o[1] * Real(0.5))
        if w.move_plane(0, slid(w, to)) != DimChange.ok:
            refused += 1
        if k % 100 == 0:
            w.step(DT)
    var worst: Real = 0
    for k in range(len(flat)):
        asleep = asleep and w.is_sleeping(flat[k])
        worst = max(worst, off(w.position3(flat[k]), at[k]))
    return (asleep, max(off(corner(w, 0, 0), low), off(corner(w, 10, 6), high)), worst, refused)


def falling(slides: Bool) raises -> List[Vec3]:
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    var g = row(Vec2(-8, -1), 1, 16, 4)
    g.set(11, 1, Tile.slope_up_right)
    for y in range(1, 4):
        g.set(12, y, Tile.solid)
    w.w2s[0].set_tiles(g^)
    var ids = List[EntityId]()
    ids.append(w.add_2d(Poly2.box(0.3, 0.3), Vec2(-3, 2), Rot2.identity(), Motion.dynamic, 1, 0))
    ids.append(w.add_2d(Poly2.circle(Vec2(0, 0), 0.3), Vec2(3.6, 2), Rot2.identity(), Motion.dynamic, 1, 0))
    ids.append(w.add_3d(Shape3.box(0.3, 0.2, 0.4), Vec3(-5, 1.5, 0.1, 0), Quat.identity(), Motion.dynamic, 1))
    var low = w.add_3d(Shape3.box(0.3, 0.2, 0.4), Vec3(0, 2.5, 1.5, 0), Quat.identity(), Motion.dynamic, 1)
    _ = w.lower(low)
    ids.append(low)
    for k in range(600):
        if slides:
            _ = w.move_plane(0, slid(w, Vec2(0.0625, Real(0.0625) if k % 2 == 0 else Real(-0.0625))))
        w.step(DT)
    var out = List[Vec3]()
    for k in range(len(ids)):
        out.append(w.position3(ids[k]))
    return out^


def changed_cell(first_slide: Bool) raises -> Tuple[Bool, Bool, Bool]:
    """Two crates sleep, the cell under the first goes, the plane slides 30 m:
    did they sleep, does the first wake, does the other?"""
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    w.w2s[0].set_tiles(row(Vec2(-5, -1), 1, 10, 2))
    var a = w.add_3d(Shape3.box(0.4, 0.4, 0.4), Vec3(-2.5, 0.4, 0, 0), Quat.identity(), Motion.dynamic, 1)
    var b = w.add_3d(Shape3.box(0.4, 0.4, 0.4), Vec3(2.5, 0.4, 0, 0), Quat.identity(), Motion.dynamic, 1)
    for _ in range(180):
        w.step(DT)
    var slept = w.is_sleeping(a) and w.is_sleeping(b)
    if first_slide:
        _ = w.move_plane(0, slid(w, Vec2(30, 0)))
    w.w2s[0].set_tile(2, 0, Tile.empty)
    if not first_slide:
        _ = w.move_plane(0, slid(w, Vec2(30, 0)))
    w.step(DT)
    return (slept, not w.is_sleeping(a), not w.is_sleeping(b))


def lowered(kind: Tile, at: Vec2, cell: Real, sensor: Bool = False) raises -> Tuple[DimChange, Bool]:
    """A box of 0.6 cells is lowered with its centre at `at`, in cells, from
    the corner of a cell of this kind. What came of it, and is the world as
    it was?"""
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    var g = TileGrid2(Vec2(-cell, -cell), cell, 3, 3)
    g.set(1, 1, kind)
    w.w2s[0].set_tiles(g^)
    var h = cell * Real(0.3)
    var e = w.add_3d(Shape3.box(h, h, h), Vec3(at[0] * cell, at[1] * cell, 5 * cell, 0), Quat.identity(), Motion.dynamic, 1)
    w.w3.sensor[w.body(e).slot] = sensor
    var h2 = w.w2s[0].hash()
    var h3 = w.w3.hash()
    var r = w.lower(e)
    return (r, w.w2s[0].hash() == h2 and w.w3.hash() == h3 and w.dimension(e) == 3)


def main() raises:
    var s = Suite("dim_plane_tiles")

    # 1. sleepers on a map while the origin slides
    for above in [False, True]:
        var name = String("seen from above: ") if above else String("seen from the side: ")
        var r = crates_asleep(Vec3(0, 0, -10, 0) if above else Vec3(0, -10, 0, 0))
        s.eqi(r[3], 0, name + "no slide is refused")
        s.check(r[0], name + "the crates sleep before 2000 slides and after them")
        s.check(r[1] < 1e-3, name + "every cell stays where it is, within 1 mm: " + String(r[1]))
        s.check(r[2] < 1e-3, name + "and so do the crates: " + String(r[2]))

    # 2. a camera that pans while bodies fall
    var still = falling(False)
    var panned = falling(True)
    var worst: Real = 0
    for k in range(len(still)):
        worst = max(worst, off(still[k], panned[k]))
    s.check(worst < 1e-3, "600 slides while four bodies fall on floor, slope and wall: " + String(worst) + " m off")

    # 3. a cell that changes
    for first in [False, True]:
        var r = changed_cell(first)
        s.check(r[0] and r[1] and not r[2], ("after" if first else "before") + String(" a slide a cell goes: the crate on it wakes, the other does not"))

    # 4. what `lower` finds in the cells
    for cell in [Real(0.05), Real(1), Real(50)]:
        var name = "cells of " + String(cell) + " m: "
        for kind in [Tile.solid, Tile.slope_up_right, Tile.slope_up_left]:
            var r = lowered(kind, Vec2(0.5, 0.4), cell)
            s.check(r[0] == DimChange.refused_overlap and r[1], name + "in the middle of a cell of kind " + String(kind.code()) + " refused, nothing changed")
        s.check(lowered(Tile.empty, Vec2(0.5, 0.5), cell)[0] == DimChange.ok, name + "an empty cell")
        s.check(lowered(Tile.one_way, Vec2(0.5, 0.5), cell)[0] == DimChange.ok, name + "a one-way cell")
        s.check(lowered(Tile.solid, Vec2(0.5, 1.3), cell)[0] == DimChange.ok, name + "on top of a cell")
        s.check(lowered(Tile.solid, Vec2(1.31, 0.5), cell)[0] == DimChange.ok, name + "beside a cell")
        s.check(lowered(Tile.solid, Vec2(1.1, 0.5), cell)[0] == DimChange.refused_overlap, name + "a fifth of a cell into it")
        s.check(lowered(Tile.slope_up_right, Vec2(0, 1.0), cell)[0] == DimChange.ok, name + "over the empty half of a slope")
        s.check(lowered(Tile.solid, Vec2(0.5, 0.5), cell, True)[0] == DimChange.ok, name + "a sensor")

    # 5. a group of three
    var c = MixedWorld(Vec3(0, -10, 0, 0))
    c.w2s[0].set_tiles(row(Vec2(-5, -1), 1, 10, 2))
    var chain = List[EntityId]()
    for k in range(3):
        chain.append(c.add_3d(Shape3.sphere(0.2), Vec3(Real(k), 1.5 - Real(k), 3, 0), Quat.identity(), Motion.dynamic, 1))
        if k > 0:
            _ = c.add_joint(chain[k - 1], chain[k], JointDef[3].ball(Vec3(Real(k) - 0.5, 2 - Real(k), 3, 0)))
    s.check(c.lower_joined(chain[0]) == DimChange.refused_overlap, "one of three joined balls would be in a cell: refused")
    s.check(c.dimension(chain[0]) == 3 and c.dimension(chain[1]) == 3 and c.dimension(chain[2]) == 3, "all three stay 3D")
    s.eqi(c.refused, 1, "counted once")

    # 6. along the normal
    var n = MixedWorld(Vec3(0, -10, 0, 0))
    n.w2s[0].set_tiles(row(Vec2(-5, -1), 1, 10, 2))
    var stands = n.add_2d(Poly2.box(0.5, 0.5), Vec2(1, 0.5), Rot2.identity(), Motion.dynamic, 1, 0)
    for _ in range(120):
        n.step(DT)
    var pl = Plane3.make(Vec3(3, -2, 1.5, 0), Quat.identity())
    s.check(n.move_plane(0, pl) == DimChange.ok, "along the normal and aside: accepted")
    s.check(off(corner(n, 0, 0), Vec3(-5, -1, 1.5, 0)) < 1e-5, "the map goes along the normal only")
    for _ in range(120):
        n.step(DT)
    s.check(off(n.position3(stands), Vec3(1, 0.5, 1.5, 0)) < 2e-3, "and what stands on it still does: y " + String(n.position3(stands)[1]))

    # 7. a turn about v
    var turn = Plane3.make(Vec3(0, 0, 0, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), 60 * DEG))
    for wall in [False, True]:
        var t = MixedWorld(Vec3(0, -10, 0, 0))
        var g = row(Vec2(-10, -1), 1, 20, 4)
        if wall:
            for y in range(1, 4):
                g.set(12, y, Tile.solid)
        t.w2s[0].set_tiles(g^)
        # its centre comes from x = 5 to 2.5, which is in the wall
        var e = t.add_2d(Poly2.box(0.4, 0.4), Vec2(5, 0.4), Rot2.identity(), Motion.dynamic, 1, 0)
        var hash = t.w2s[0].hash()
        var r = t.move_plane(0, turn)
        if wall:
            s.check(r == DimChange.refused_overlap and t.w2s[0].hash() == hash and t.planes[0].n[2] == 1, "a turn that puts a crate into a wall of tiles is refused, nothing changed")
            s.check(off(corner(t, 0, 0), Vec3(-10, -1, 0, 0)) == 0, "the map neither")
        else:
            s.check(r == DimChange.ok, "without the wall it is not")
            s.check(off(corner(t, 10, 2), Vec3(0, 1, 0, 0)) < 1e-5, "the middle of the map stays where it is")
            for _ in range(60):
                t.step(DT)
            s.check(abs(t.position3(e)[1] - 0.4) < 2e-3, "and the crate stands on it")

    # 8. anything
    var rng = Rng(7)
    var accepted = 0
    var refused = 0
    var changed = 0
    var inside = 0
    for _ in range(200):
        var w = MixedWorld(Vec3(0, -10, 0, 0))
        var size = rng.span(0.3, 2)
        var g = TileGrid2(Vec2(rng.span(-12, -8), rng.span(-6, -4)), size, 12, 8)
        for y in range(8):
            for x in range(12):
                if rng.below(4) == 0:
                    g.set(x, y, [Tile.solid, Tile.one_way, Tile.slope_up_right, Tile.slope_up_left][rng.below(4)])
        w.w2s[0].set_tiles(g^)
        var ids = List[EntityId]()
        for _ in range(30):
            var shape = Shape3.box(rng.span(0.05, 0.6), rng.span(0.05, 0.6), rng.span(0.05, 0.6)) if rng.below(2) == 0 else Shape3.sphere(rng.span(0.05, 0.5))
            var e = w.add_3d(shape, Vec3(rng.span(-10, 10), rng.span(-6, 6), rng.span(-6, 6), 0), Quat.from_euler(rng.span(-3, 3), rng.span(-1, 1), rng.span(-3, 3)), Motion.dynamic, 1)
            if w.lower(e) == DimChange.ok:
                ids.append(e)
                if in_cell(w, e):
                    inside += 1
        for _ in range(6):
            var h2 = w.w2s[0].hash()
            var from_ = w.w2s[0].tiles.origin
            var to = Plane3.make(Vec3(rng.span(-3, 3), rng.span(-3, 3), rng.span(-3, 3), 0), Quat.from_euler(rng.span(-0.2, 0.2), rng.span(-0.2, 0.2), rng.span(-0.2, 0.2)))
            if w.move_plane(0, to) == DimChange.ok:
                accepted += 1
                for k in range(len(ids)):
                    if in_cell(w, ids[k]):
                        inside += 1
            else:
                refused += 1
                if w.w2s[0].hash() != h2 or w.w2s[0].tiles.origin != from_:
                    changed += 1
    s.eqi(inside, 0, "200 random maps: no entity is in a cell after `lower` or a move")
    s.eqi(changed, 0, "and a refused move changes nothing")
    s.check(accepted > 20 and refused > 20, String(accepted) + " moves accepted, " + String(refused) + " refused")
    s.finish()
