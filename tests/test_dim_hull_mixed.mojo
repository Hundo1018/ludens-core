# tier: integration
"""Convex hulls in `MixedWorld` (ROADMAP 17.107 step 3): shadow, cross-section,
lying on 2D bodies and tiles. "Table coordinates" are those of a plane in
general position, its normal against gravity.

  1. 300 random hulls lowered and raised again: the world's hash is the old one,
     bit for bit. The shadow of a hull with up to 40 corners against the exact
     support function in 128 directions: within 10 % of the hull's radius.
  2. The cross-section of 3000 random poses likewise, against the hull of the
     points where all pairs of corners go through the plane; none exactly when
     the plane misses it (0.2 % of the radius left out: there it is smaller than
     `LINEAR_SLOP`).
  3. A cube as a hull does what the box does: on a wide plate, a narrow bar, a
     circle, a hexagon and over the gap between two plates the centre rests at
     the same height, asleep. A pyramid on its base, a tetrahedron, a prism and
     a 32-corner stone rest on a face, from above and from below.
  4. Its middle beside the plate: it falls. 400 random poses dropped on a plate
     that they may miss: on it or below it, none stuck in it.
  5. Shot at a plate along the normal at 5 to 100 m/s, turning: none gets through.
  6. Tiles, solid and one-way: slanted landings seen from the side and from
     above, 300 each: none gets through solid ones or from above; from the side
     on one-way tiles at most 4 % (boxes 1.8 %, #382).
  7. The same throw at a 2D plate and at a 3D plate with its top there, 100
     hulls on a wide plate and 100 at one they are longer than: on both or on
     neither, except for at most 4, and where they stop half are within 2 cm
     (3 cm on the short plate).
  8. A pyramid pushed by a 2D box at its middle: no momentum is lost.
  9. A sheet 6 mm thick, a hull and a box, at rest on a plate and then pressed
     in until its centre is 4 mm below the plane: it comes back up.
 10. 60 hulls, boxes and balls on plates and tiles: two runs, one hash.
"""

from std.math import isfinite, sqrt
from geometry.trig import sin, cos
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3, dot
from geometry.quat import Quat
from physics2d.shape2d import Poly2, Rot2, dot2, len2
from physics2d.dim_world import Material, Shape3, World
from physics2d.hull3 import Hull3
from physics2d.motion import Motion
from physics2d.dim_mixed import DimChange, EntityId, MixedWorld, Plane3, section_of, shadow_of
from physics2d.tile2d import Tile, TileGrid2

comptime DT: Real = 1.0 / 60.0
comptime DEG: Real = 3.14159265358979 / 180.0


struct Dice(Copyable, Movable):
    var state: UInt64

    def __init__(out self, seed: UInt64):
        self.state = seed

    def next(mut self, lo: Real, hi: Real) -> Real:
        self.state = self.state * 6364136223846793005 + 1442695040888963407
        return lo + (hi - lo) * Real(Int((self.state >> 33) % 1000003)) / Real(1000003)


struct Table(Movable):
    """A mixed world with one more plane; its scenes are given in table
    coordinates (above)."""

    var w: MixedWorld
    var pl: Plane3
    var side: Real

    def __init__(out self, side: Real = 1, q: Quat = Quat.identity(), origin: Vec3 = Vec3(0, 0, 0, 0)):
        self.pl = Plane3.make(origin, q)
        self.side = side
        self.w = MixedWorld(self.pl.n * (Real(-10) * side))
        _ = self.w.add_plane(self.pl)

    def plate(mut self, shape: Poly2, x: Real, y: Real, turn: Real = 0, motion: Motion = Motion.static) raises -> EntityId:
        """On the plane; `turn` as seen from the table's upper side."""
        return self.w.add_2d(shape, Vec2(x, self.side * y), Rot2.from_angle(self.side * turn), motion, 1, 1)

    def turned(self, q: Quat) -> Quat:
        var frame = self.pl.q
        if self.side < 0:
            frame = frame * Quat(1, 0, 0, 0)  # half a turn about u: z is down
        return (frame * q).normalized()

    def put(mut self, shape: Shape3, at: Vec3, q: Quat, motion: Motion = Motion.dynamic, density: Real = 1) raises -> EntityId:
        var p = self.pl.from_plane(at[0], self.side * at[1], self.side * at[2])
        return self.w.add_3d(shape, p, self.turned(q), motion, density)

    def at(self, e: EntityId) -> Vec3:
        var p = self.pl.to_plane(self.w.w3.c[self.w.body(e).slot])
        return Vec3(p[0], self.side * p[1], self.side * p[2], 0)

    def axis(self, e: EntityId, a: Vec3) -> Vec3:
        """Where the body axis `a` points, table coordinates."""
        var d = self.pl.dir_to_plane(self.w.w3.q[self.w.body(e).slot].rotate(a))
        return Vec3(d[0], self.side * d[1], self.side * d[2], 0)

    def push(mut self, e: EntityId, v: Vec3):
        self.w.w3.v[self.w.body(e).slot] = self.pl.dir_from_plane(v[0], self.side * v[1], self.side * v[2])

    def run(mut self, ticks: Int):
        for _ in range(ticks):
            self.w.step(DT)


def about_y(deg: Real) -> Quat:
    return Quat.from_axis_angle(Vec3(0, 1, 0, 0), deg * DEG)


def about_x(deg: Real) -> Quat:
    return Quat.from_axis_angle(Vec3(1, 0, 0, 0), deg * DEG)


def about_z(deg: Real) -> Quat:
    return Quat.from_axis_angle(Vec3(0, 0, 1, 0), deg * DEG)


def ngon(n: Int, r: Real, squash: Real = 1) raises -> Poly2:
    var pts = List[Vec2]()
    for k in range(n):
        var a = Real(2) * Real(3.14159265358979) * Real(k) / Real(n)
        pts.append(Vec2(r * cos(a), r * squash * sin(a)))
    return Poly2.polygon(pts)


def turned(mut d: Dice) -> Quat:
    return Quat(d.next(-1, 1), d.next(-1, 1), d.next(-1, 1), d.next(-1, 1)).normalized()


def cloud(mut d: Dice, n: Int, size: Real, thin: Real = 0.2) -> List[Vec3]:
    """`n` points on an ellipsoid with half axes from `thin` times `size` to `size`."""
    var squash = Vec3(1, d.next(thin, 1), d.next(thin, 1), 0)
    var out = List[Vec3]()
    for _ in range(n):
        var p = Vec3(d.next(-1, 1), d.next(-1, 1), d.next(-1, 1), 0)
        out.append(p * squash * (size / sqrt(dot(p, p) + 1e-6)))
    return out^


def corners_of_box(x: Real, y: Real, z: Real) -> List[Vec3]:
    var out = List[Vec3]()
    for k in range(8):
        out.append(Vec3(x if k & 1 else -x, y if k & 2 else -y, z if k & 4 else -z, 0))
    return out^


def most_off(p: Poly2, pts: List[Vec2]) -> Real:
    """The largest difference between the support functions of a polygon and of points, 128 directions."""
    var most: Real = 0
    for m in range(128):
        var t = Real(2) * Real(3.14159265) * Real(m) / 128
        var u = Vec2(cos(t), sin(t))
        var got: Real = -1e30
        var want: Real = -1e30
        for v in range(p.count):
            got = max(got, dot2(p.vert(v), u))
        for x in pts:
            want = max(want, dot2(x, u))
        most = max(most, abs(got + p.radius - want))
    return most


def shadows(mut s: Suite) raises:
    var d = Dice(11)
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    var ids = List[EntityId]()
    for k in range(300):
        var at = Vec3(Real(k % 20) * 12, Real(k // 20) * 12, d.next(-3, 3), 0)
        var h = w.hull(Hull3(cloud(d, 4 + k % 37, d.next(0.05, 2))))
        ids.append(w.add_3d(h, at, turned(d), Motion.dynamic, d.next(0.1, 10)))
    var before = w.hash()
    var all_ok = True
    for k in range(300):
        all_ok = all_ok and w.lower(ids[k]) == DimChange.ok
    for k in range(299, -1, -1):
        all_ok = all_ok and w.raise_up(ids[k]) == DimChange.ok
    s.check(all_ok and w.hash() == before, "300 hulls lowered and raised: the same hash")
    var worst: Real = 0
    var sum: Real = 0
    for k in range(1000):
        var h = Hull3(cloud(d, 4 + k % 37, Real(10) ** d.next(-1.3, 1), 0.02))
        var flat = List[Vec2]()
        var r = h.outer
        var q = turned(d)
        for v in h.v:
            var x = q.rotate(v)
            flat.append(Vec2(x[0], x[1]))
        var shape = w.hull(h^)
        var off = most_off(shadow_of(shape, q), flat) / r
        worst = max(worst, off)
        sum += off
    s.check(worst < 0.1, "1000 shadows within 10 % of the radius, worst " + String(worst))
    s.check(sum < 15, "1.5 % on average, got " + String(sum / 1000))
    s.check(w.hash() == before, "and the world is as it was")


def sections(mut s: Suite) raises:
    var d = Dice(5)
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    var worst: Real = 0
    var sum: Real = 0
    var n = 0
    var wrong = 0
    for k in range(3000):
        var h = Hull3(cloud(d, 4 + k % 37, Real(10) ** d.next(-1, 1), 0.05))
        var q = turned(d)
        var r = h.outer
        var p = List[Vec3]()
        var lo: Real = 1e30
        var hi: Real = -1e30
        for v in h.v:
            p.append(q.rotate(v))
            lo = min(lo, p[len(p) - 1][2])
            hi = max(hi, p[len(p) - 1][2])
        var z = -lo - (hi - lo) * d.next(-0.05, 1.05)
        var got = section_of(w.hull(h^), q, z)
        var gap = max(lo + z, -hi - z)  # over 0: beside the plane
        if abs(gap) < 2e-3 * r:
            continue
        if (got.count > 0) != (gap < 0):
            wrong += 1
        if got.count == 0 or gap >= 0:
            continue
        var cuts = List[Vec2]()
        for a in p:
            for b in p:
                if a[2] + z < 0 and b[2] + z >= 0:
                    var t = (a[2] + z) / (a[2] - b[2])
                    cuts.append(Vec2(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
        var off = most_off(got, cuts) / r
        worst = max(worst, off)
        sum += off
        n += 1
    s.check(wrong == 0, "a cross-section exactly when the plane cuts it, wrong " + String(wrong))
    s.check(worst < 0.1, String(n) + " cross-sections within 10 % of the radius, worst " + String(worst))
    s.check(sum / Real(n) < 0.015, "1.5 % on average, got " + String(sum / Real(n)))
    _ = w.hash()


def frame() -> Quat:
    return Quat.from_euler(0.4, 0.7, -0.3)


def base(mut t: Table, how: Int) raises -> String:
    """2D bodies to lie on."""
    if how == 0:
        _ = t.plate(Poly2.box(3, 3), 0, 0)
        return "a wide plate"
    if how == 1:
        _ = t.plate(Poly2.box(1, 0.1), 0, 0.05)
        return "a bar 0.2 wide"
    if how == 2:
        _ = t.plate(Poly2.circle(Vec2(0, 0), 0.15), 0, 0)
        return "a circle of radius 0.15"
    if how == 3:
        _ = t.plate(ngon(6, 0.3), 0, 0, 0.2)
        return "a hexagon"
    _ = t.plate(Poly2.box(1, 0.3), 0, 0.42)
    _ = t.plate(Poly2.box(1, 0.3), 0, -0.42)
    return "a gap between two plates"


def resting(mut s: Suite) raises:
    for side in [Real(1), Real(-1)]:
        var name = " from above" if side > 0 else " from below"
        for how in range(5):
            var at = List[Real]()
            var slept = True
            var label = String()
            for kind in range(2):
                var t = Table(side, frame(), Vec3(1, 2, 3, 0))
                label = base(t, how)
                var shape = Shape3.box(0.3, 0.3, 0.2) if kind == 0 else t.w.hull(Hull3(corners_of_box(0.3, 0.3, 0.2)))
                var e = t.put(shape, Vec3(0, 0, 0.25, 0), about_z(20))
                t.run(600)
                at.append(t.at(e)[2])
                slept = slept and t.w.is_sleeping(e)
            var ok = slept and abs(at[0] - 0.2) < 0.006 and abs(at[1] - at[0]) < 0.001
            var note = "" if ok else ": box " + String(at[0]) + ", hull " + String(at[1]) + ("" if slept else ", awake")
            s.check(ok, "a cube as a hull on " + label + name + note)
        for kind in range(4):
            var t = Table(side, frame(), Vec3(1, 2, 3, 0))
            _ = t.plate(Poly2.box(4, 4), 0, 0)
            var pts = List[Vec3]()
            var label = String("a tetrahedron")
            var d = Dice(6)
            if kind == 0:
                pts = [Vec3(0.4, 0.4, 0.4, 0), Vec3(-0.4, -0.4, 0.4, 0), Vec3(-0.4, 0.4, -0.4, 0), Vec3(0.4, -0.4, -0.4, 0)]
            elif kind == 1:
                pts = [Vec3(-0.4, -0.4, 0, 0), Vec3(0.4, -0.4, 0, 0), Vec3(0.4, 0.4, 0, 0), Vec3(-0.4, 0.4, 0, 0), Vec3(0, 0, 0.6, 0)]
                label = "a pyramid"
            elif kind == 2:
                for k in range(12):
                    var a = Real(60 * (k % 6)) * DEG
                    pts.append(Vec3(0.3 * cos(a), 0.3 * sin(a), Real(-0.2) if k < 6 else Real(0.2), 0))
                label = "a prism"
            else:
                pts = cloud(d, 32, 0.4, 0.5)
                label = "a 32-corner stone"
            var shape = t.w.hull(Hull3(pts))
            var e = t.put(shape, Vec3(0, 0, 0.8, 0), turned(d))
            t.w.w3.set_material(t.w.body(e), Material(friction=0.6, rolling=0.02))
            t.run(900)
            # as deep as its lowest corner, and at least three corners down there
            var low: Real = 1e30
            var down = 0
            for turn in range(2):
                for v in shape.poly().v:
                    var z = t.at(e)[2] + side * t.pl.dir_to_plane(t.w.w3.q[t.w.body(e).slot].rotate(v))[2]
                    if turn == 0:
                        low = min(low, z)
                    elif z < low + 0.01:
                        down += 1
            var ok = t.w.is_sleeping(e) and abs(low) < 0.006 and down >= 3
            s.check(ok, label + " on a face" + name + ("" if ok else ": low " + String(low) + ", corners " + String(down) + ("" if t.w.is_sleeping(e) else ", awake")))


def drops(mut s: Suite) raises:
    var t = Table(1, frame())
    _ = t.plate(Poly2.box(1, 0.3), 0, 0)
    var e = t.put(t.w.hull(Hull3(corners_of_box(0.1, 0.5, 0.1))), Vec3(0, 0.45, 0.12, 0), Quat.identity())
    t.run(120)
    s.check(t.at(e)[2] < -1, "its middle beyond the rim: it falls")
    var d = Dice(3)
    var on = 0
    var through = 0
    var stuck = 0
    for _ in range(400):
        var u = Table(1, frame())
        _ = u.plate(Poly2.box(0.8, 0.8) if d.next(0, 1) < 0.5 else Poly2.circle(Vec2(0, 0), 0.8), 0, 0)
        var h = Hull3(cloud(d, 4 + Int(d.next(0, 28)), d.next(0.08, 0.6)))
        var x = d.next(0, 1.2)
        var r = h.inner
        var big = h.outer
        var c = u.put(u.w.hull(h^), Vec3(x, d.next(-0.3, 0.3), big + d.next(0.01, 1), 0), turned(d))
        # where its middle gets under the plate: one that falls beside the rim
        # may drift below the plate later
        var over = False
        var under = False
        for _ in range(240):
            u.w.step(DT)
            var p = u.at(c)
            if not under and p[2] < -0.6 * r:
                under = True
                over = max(abs(p[0]), abs(p[1])) < 0.8 - big
        var p = u.at(c)
        through += 1 if over else 0
        if p[2] > r - 0.01:
            on += 1
        elif p[2] > -1 and abs(dot(u.w.w3.v[u.w.body(c).slot], u.pl.n)) < 0.1:
            stuck += 1
    s.check(through == 0, "400 random poses: through the plate " + String(through))
    s.check(stuck == 0, "stuck in it " + String(stuck))
    s.check(on > 150 and on < 390, "some stay on it, some fall beside it: " + String(on) + " on it")


def pushed(mut s: Suite) raises:
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    var h = w.hull(Hull3([Vec3(-0.4, -0.4, 0, 0), Vec3(0.4, -0.4, 0, 0), Vec3(0.4, 0.4, 0, 0), Vec3(-0.4, 0.4, 0, 0), Vec3(0, 0, 0.6, 0)]))
    var e = w.add_3d(h, Vec3(0, 0, 0, 0), Quat.identity(), Motion.dynamic)
    var b = w.add_2d(Poly2.box(0.5, 0.5), Vec2(-1.2, 0), Rot2.identity(), Motion.dynamic)
    var i = w.body(e).slot
    var j = w.body(b).slot
    w.w2s[0].v[j] = Vec2(4, 0)
    var p0 = w.w2s[0].mass[j] * 4
    for _ in range(120):
        w.step(DT)
    s.check(w.w3.v[i][0] > 0.5, "a 2D box pushes a pyramid")
    var p = w.w2s[0].mass[j] * w.w2s[0].v[j][0] + w.w3.mass[i] * w.w3.v[i][0]
    s.check(abs(p - p0) < 1e-3 * p0, "and no momentum is lost")


def shots(mut s: Suite) raises:
    var d = Dice(21)
    var through = 0
    var n = 0
    for v in [Real(5), Real(15), Real(40), Real(100)]:
        for _ in range(40):
            var t = Table(1, frame())
            _ = t.plate(Poly2.box(200, 200), 0, 0)
            var h = Hull3(cloud(d, 4 + Int(d.next(0, 28)), d.next(0.1, 1)))
            var high = h.outer + d.next(0.05, 2)
            var e = t.put(t.w.hull(h^), Vec3(0, 0, high, 0), turned(d))
            t.push(e, Vec3(d.next(-3, 3), d.next(-3, 3), -v, 0))
            t.w.w3.w[t.w.body(e).slot] = Vec3(d.next(-20, 20), d.next(-20, 20), d.next(-20, 20), 0)
            var low: Real = 1
            for _ in range(60):
                t.w.step(DT)
                low = min(low, t.at(e)[2])
            n += 1
            through += 1 if low < 0 else 0
    s.check(through == 0, String(n) + " shots at a plate, through it " + String(through))


def tiles(mut s: Suite) raises:
    for view in range(2):
        for kind in [Tile.solid, Tile.one_way]:
            var d = Dice(8)
            var through = 0
            for _ in range(300):
                var cell = Real(0.25) * (1 + Real(Int(d.next(0, 3.99))))
                var n = Int(Real(60) / cell)
                var wide = 1 if view == 0 else n
                var low = -cell if view == 0 else Real(-30)
                var g = TileGrid2(Vec2(-30, low), cell, n, wide)
                for y in range(wide):
                    for x in range(n):
                        g.set(x, y, kind)
                var hull = Hull3(cloud(d, 4 + Int(d.next(0, 28)), d.next(0.15, 1), 0.4))
                var big = hull.outer
                var down = -(Real(2) * Real(30) ** d.next(0, 1))
                var along = d.next(-1, 1) * 15
                var h = big + d.next(0.01, 1)
                var w = MixedWorld(Vec3(0, -10, 0, 0))
                var shape = w.hull(hull^)
                var e: EntityId
                if view == 0:
                    w.w2s[0].set_tiles(g^)
                    e = w.add_3d(shape, Vec3(d.next(-1, 1), h, 0, 0), turned(d), Motion.dynamic)
                else:
                    var pk = w.add_plane(Plane3.xz())
                    w.w2s[pk].set_tiles(g^)
                    e = w.add_3d(shape, Vec3(d.next(-1, 1), h, d.next(-1, 1), 0), turned(d), Motion.dynamic)
                w.w3.v[w.body(e).slot] = Vec3(along, down, 0, 0)
                for _ in range(60):
                    w.step(DT)
                through += 1 if w.position3(e)[1] < 0 else 0
            var name = String("solid" if kind == Tile.solid else "one-way") + (" tiles from the side" if view == 0 else " tiles from above")
            # a long body that turns can come down with an end more than ONE_WAY_TOLERANCE in a one-way cell (#382)
            var most = 12 if view == 0 and kind == Tile.one_way else 0
            s.check(through <= most, "300 slanted landings on " + name + ", through them " + String(through))


def on_a_2d_body(mut s: Suite) raises:
    """Seen from the side, hulls come down on a 2D body. One that its turn puts
    into the body is moved out within the plane: when it was moved along the
    normal of its own face, it left the plane and fell past the body (#419)."""
    var d = Dice(77)
    var through = 0
    for _ in range(1200):
        var half = Real(0.125) * (1 + Real(Int(d.next(0, 3.99))))
        var hull = Hull3(cloud(d, 4 + Int(d.next(0, 28)), d.next(0.15, 1), 0.4))
        var big = hull.outer
        var down = -(Real(2) * Real(30) ** d.next(0, 1))
        var along = d.next(-1, 1) * 15
        var h = big + d.next(0.01, 1)
        var w = MixedWorld(Vec3(0, -10, 0, 0))
        var shape = w.hull(hull^)
        _ = w.add_2d(Poly2.box(30, half), Vec2(0, -half), Rot2.identity(), Motion.static, 1)
        var e = w.add_3d(shape, Vec3(d.next(-1, 1), h, 0, 0), turned(d), Motion.dynamic)
        w.w3.v[w.body(e).slot] = Vec3(along, down, 0, 0)
        for _ in range(60):
            w.step(DT)
        through += Int(w.position3(e)[1] < 0)
    s.check(through <= 3, "1200 hulls come down on a 2D body seen from the side, past it " + String(through))


def like_a_3d_plate(mut s: Suite) raises:
    for small in range(2):
        var half = Real(0.6) if small == 1 else Real(4)
        var apart = List[Real]()
        var differ = 0
        for k in range(100):
            var at = List[Vec3]()
            for flat in range(2):
                var d = Dice(UInt64(k * 7 + 3))
                var t = Table(1, Quat.from_euler(0.4, 0.7, -0.3))
                if flat == 1:
                    _ = t.plate(Poly2.box(half, half), 0, 0)
                else:
                    _ = t.put(Shape3.box(half, half, 0.05), Vec3(0, 0, -0.05, 0), Quat.identity(), Motion.static)
                var h = Hull3(cloud(d, 4 + Int(d.next(0, 28)), d.next(0.15, 0.6) + 0.5 * Real(small)))
                var big = h.outer
                var x = d.next(-0.5, 0.5) * Real(small)
                var y = d.next(-0.5, 0.5) * Real(small)
                var q = turned(d)
                var z = big + d.next(0.01, 0.1)
                var e = t.put(t.w.hull(h^), Vec3(x, y, z, 0), q)
                t.w.w3.set_material(t.w.body(e), Material(friction=0.6, rolling=0.02))
                t.push(e, Vec3(d.next(-1, 1), d.next(-1, 1), -d.next(0, 1), 0))
                t.run(420)
                at.append(t.at(e))
            if (at[0][2] > 0) != (at[1][2] > 0):
                differ += 1
            elif at[0][2] > 0:
                var o = at[1] - at[0]
                apart.append(sqrt(dot(o, o)))
        sort(apart)
        var half_of_them = apart[len(apart) // 2]
        var name = String("longer than the plate" if small == 1 else "on a wide plate")
        # the median of 8 hundreds longer than the plate: 1.3 to 3.6 cm
        s.check(differ <= 4 and len(apart) > (40 if small == 1 else 80) and half_of_them < Real(0.03 if small == 1 else 0.02), "100 thrown hulls " + name + " end where a 3D plate leaves them: on one only " + String(differ))


def pressed_in(mut s: Suite) raises:
    for kind in range(2):
        var t = Table(1, frame())
        _ = t.plate(Poly2.box(3, 3), 0, 0)
        var shape = Shape3.box(0.2, 0.1, 0.003) if kind == 0 else t.w.hull(Hull3(corners_of_box(0.2, 0.1, 0.003)))
        var e = t.put(shape, Vec3(0, 0, 0.004, 0), Quat.identity())
        t.run(20)
        var i = t.w.body(e).slot
        t.w.w3.c[i] = t.w.w3.c[i] - t.pl.n * (t.at(e)[2] + 0.004)
        t.push(e, Vec3(0, 0, -0.5, 0))
        t.run(120)
        var z = t.at(e)[2]
        s.check(abs(z - 0.003) < 0.006, String("a thin box" if kind == 0 else "a thin hull") + " pressed into a plate comes back, at " + String(z))


def heap(steps: Int) raises -> Tuple[UInt64, Bool]:
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    var pk = w.add_plane(Plane3.xz())
    var g = TileGrid2(Vec2(-4, -4), 0.5, 16, 16)
    for y in range(16):
        for x in range(16):
            if (x + 2 * y) % 7 != 0:
                g.set(x, y, Tile.solid)
    w.w2s[pk].set_tiles(g^)
    _ = w.add_2d(Poly2.box(3, 0.1), Vec2(0, 1.5), Rot2.from_angle(0.1), Motion.dynamic)
    var d = Dice(77)
    for k in range(60):
        var at = Vec3(d.next(-2, 2), 1 + 0.25 * Real(k), d.next(-2, 2), 0)
        var a = d.next(0.1, 0.25)
        var shape = w.hull(Hull3(cloud(d, 4 + k % 28, d.next(0.15, 0.5))))
        if k % 3 == 1:
            shape = Shape3.box(a, d.next(0.1, 0.4), a)
        elif k % 3 == 2:
            shape = Shape3.sphere(a)
        _ = w.add_3d(shape, at, turned(d), Motion.dynamic, d.next(0.5, 5))
    var ok = True
    for _ in range(steps):
        w.step(DT)
    for i in range(len(w.w3.c)):
        ok = ok and isfinite(w.w3.c[i][1])
    return (w.hash(), ok)


def main() raises:
    var s = Suite("dim_hull_mixed")
    shadows(s)
    sections(s)
    resting(s)
    drops(s)
    pushed(s)
    shots(s)
    tiles(s)
    on_a_2d_body(s)
    like_a_3d_plate(s)
    pressed_in(s)
    var a = heap(300)
    var b = heap(300)
    s.check(a[0] == b[0] and a[1], "60 mixed shapes on tiles and a plate: two runs, one hash")
    s.finish()
