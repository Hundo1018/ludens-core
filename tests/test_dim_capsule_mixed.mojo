# tier: integration
"""Capsules in `MixedWorld` (ROADMAP 17.107 step 3): shadow, cross-section, lying
on 2D bodies and tiles. "Table coordinates" are those of a plane in general
position, its normal against gravity.

  1. The shadow: a 2D capsule whose ends are the ends of the axis, a circle
     when upright. 300 random capsules lowered and raised again: the world's
     hash is the old one, bit for bit.
  2. The cross-section of 3000 random poses, from 0.1 to 20 times as long as
     thick, against the exact support function in 128 directions: within 10 %
     of the radius, 1 % on average; none exactly when the plane misses it. In
     the plane a 2D capsule, upright a circle.
  3. On a wide plate: lying, upright and leaning; lying across a bar narrower
     than its radius, along one, over a small circle, a hexagon and a capsule
     plate, over the gap between two plates. It rests where a 3D plate would
     hold it, and sleeps.
  4. Its middle beside the plate: it falls. 400 random poses dropped on a plate
     that they may miss: on it or below it, none stuck in it.
  5. Side view: with the axis in the plane it lands on a 2D floor, and two of
     them on each other, where `World[2]` puts 2D capsules, within 5 mm.
  6. Upright through the plane and pushed by a 2D box at its middle it stays
     upright; no momentum is lost.
  7. Shot at a plate along the normal at 5 to 100 m/s, turning: none gets through.
  8. Tiles, solid and one-way: slanted landings seen from the side and from
     above, 300 each: none gets through; from the side on one-way tiles at most
     2 % (boxes and 2D capsules do so too, #382).
  9. The same throw at a 2D plate and at a 3D plate with its top there, 100
     capsules with rolling resistance on a wide plate and 100 at one they are
     longer than: on both or on neither, except for at most 2, and where they
     stop half are within 2 cm.
 10. 60 capsules, boxes and balls on plates and tiles: two runs, one hash.
"""

from std.math import isfinite, sqrt
from geometry.trig import sin, cos
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3, dot
from geometry.quat import Quat
from physics2d.shape2d import Poly2, Rot2, dot2, len2
from physics2d.dim_world import Material, Shape3, World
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


def shadows(mut s: Suite) raises:
    var flat = shadow_of(Shape3.capsule(0.2, 0.5), Quat.identity())
    s.check(flat.count == 2 and abs(flat.radius - 0.2) < 1e-6 and abs(flat.vert(1)[1] - flat.vert(0)[1]) > 0.999, "the shadow of a lying capsule is a 2D capsule")
    s.check(shadow_of(Shape3.capsule(0.2, 0.5), about_x(90)).count == 1, "of an upright one a circle")
    var tilted = shadow_of(Shape3.capsule(0.2, 0.5), about_x(60))
    s.almost(Float64(len2(tilted.vert(1) - tilted.vert(0))), 0.5, "60 degrees from the plane it is half as long", tol=1e-5)
    var d = Dice(11)
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    var ids = List[EntityId]()
    for k in range(300):
        var at = Vec3(Real(k % 20) * 12, Real(k // 20) * 12, d.next(-3, 3), 0)
        ids.append(w.add_3d(Shape3.capsule(d.next(0.05, 1), d.next(0, 2)), at, turned(d), Motion.dynamic, d.next(0.1, 10)))
    var before = w.hash()
    var all_ok = True
    for k in range(300):
        all_ok = all_ok and w.lower(ids[k]) == DimChange.ok
    for k in range(299, -1, -1):
        all_ok = all_ok and w.raise_up(ids[k]) == DimChange.ok
    s.check(all_ok and w.hash() == before, "300 capsules lowered and raised: the same hash")


def sections(mut s: Suite) raises:
    var d = Dice(5)
    var worst: Real = 0
    var sum: Real = 0
    var n = 0
    var wrong = 0
    for k in range(3000):
        var r = d.next(0.05, 1)
        var hl = r * Real(10) ** d.next(-1, 1.3)
        var q = turned(d)
        if k % 3 == 1:  # nearly in the plane
            q = about_z(d.next(0, 360)) * about_x(Real(60) * Real(10) ** d.next(-4, 0))
        elif k % 3 == 2:  # nearly upright
            q = about_z(d.next(0, 360)) * about_x(Real(90) - Real(60) * Real(10) ** d.next(-4, 0))
        var a = q.rotate(Vec3(0, 1, 0, 0))
        var z = d.next(-1.05, 1.05) * (hl * abs(a[2]) + r)
        var p = section_of(Shape3.capsule(r, hl), q, z)
        var gap = abs(z) - hl * abs(a[2]) - r
        if abs(gap) < 1e-3 * r:
            continue
        if (p.count > 0) != (gap < 0):
            wrong += 1
        if p.count == 0 or gap >= 0:
            continue
        var most: Real = 0
        for m in range(128):
            var t = Real(2) * Real(3.14159265) * Real(m) / 128
            var u = Vec2(cos(t), sin(t))
            # the farthest point along u: the best over the axis, by thirds (the height is concave in it)
            var lo = -hl
            var hi = hl
            if abs(a[2]) > 1e-9:
                var t0 = (-r - z) / a[2]
                var t1 = (r - z) / a[2]
                lo = max(lo, min(t0, t1))
                hi = min(hi, max(t0, t1))

            def far(x: Real) {imm} -> Real:
                var h = z + a[2] * x
                return x * (a[0] * u[0] + a[1] * u[1]) + sqrt(max(r * r - h * h, Real(0)))

            for _ in range(60):
                var x0 = lo + (hi - lo) / 3
                var x1 = hi - (hi - lo) / 3
                if far(x0) < far(x1):
                    lo = x0
                else:
                    hi = x1
            var got: Real = -1e30
            for v in range(p.count):
                got = max(got, dot2(p.vert(v), u))
            most = max(most, abs(got + p.radius - far(Real(0.5) * (lo + hi))))
        worst = max(worst, most / r)
        sum += most / r
        n += 1
    s.check(wrong == 0, "a cross-section exactly when the plane cuts it, wrong " + String(wrong))
    s.check(worst < 0.1, String(n) + " cross-sections within 10 % of the radius, worst " + String(worst))
    s.check(sum / Real(n) < 0.012, "1 % on average, got " + String(sum / Real(n)))
    var flat = section_of(Shape3.capsule(0.5, 2), about_z(30), 0.3)
    s.check(flat.count == 2 and abs(flat.radius - 0.4) < 1e-5 and abs(len2(flat.vert(1) - flat.vert(0)) - 4) < 1e-4, "parallel to the plane: a 2D capsule")
    var up = section_of(Shape3.capsule(0.5, 2), about_x(90), 0.3)
    s.check(up.count == 1 and abs(up.radius - 0.5) < 1e-5 and len2(up.vert(0)) < 1e-5, "upright: a circle about the axis")


def frame() -> Quat:
    return Quat.from_euler(0.4, 0.7, -0.3)


def lies(mut s: Suite, mut t: Table, e: EntityId, height: Real, lean: Real, label: String) raises:
    """Asleep, the centre at `height` within 6 mm, the axis at `lean` (its part along the normal) within 0.02."""
    var z = t.at(e)[2]
    var a = abs(t.axis(e, Vec3(0, 1, 0, 0))[2])
    var ok = t.w.is_sleeping(e) and abs(z - height) < 0.006 and abs(a - lean) < 0.02
    var note = "" if ok else ": height off by " + String((z - height) * 1000) + " mm, axis " + String(a) + (", asleep" if t.w.is_sleeping(e) else ", awake")
    s.check(ok, label + note)


def resting(mut s: Suite) raises:
    for side in [Real(1), Real(-1)]:
        var name = " from above" if side > 0 else " from below"
        for how in range(9):
            var t = Table(side, frame(), Vec3(1, 2, 3, 0))
            var r: Real = 0.2
            var log = Shape3.capsule(r, 0.6)
            var q = Quat.identity()  # along the table's y
            var z = r + 0.05
            var want = r
            var lean: Real = 0
            var label = String("lying on a wide plate")
            if how <= 2:
                _ = t.plate(Poly2.box(3, 3), 0, 0)
            if how == 1:
                q = about_x(90)
                z = want + 0.65
                want = 0.8
                lean = 1
                label = "upright on it"
            elif how == 2:
                q = about_x(35)
                z = 0.7
                label = "leaning, it falls over and lies"
            elif how == 3:
                _ = t.plate(Poly2.box(1, 0.1), 0, 0.1)
                label = "across a bar 0.2 wide"
            elif how == 4:
                _ = t.plate(Poly2.box(0.05, 2), 0, 0)
                label = "along a bar 0.1 wide"
            elif how == 5:
                _ = t.plate(Poly2.circle(Vec2(0, 0), 0.15), 0, 0)
                label = "on a circle of radius 0.15"
            elif how == 6:
                _ = t.plate(ngon(6, 0.3), 0, 0, 0.2)
                label = "on a hexagon"
            elif how == 7:
                _ = t.plate(Poly2.capsule(Vec2(-0.4, 0), Vec2(0.4, 0), 0.1), 0, 0)
                label = "across a capsule plate"
            elif how == 8:
                _ = t.plate(Poly2.box(1, 0.3), 0, 0.6)
                _ = t.plate(Poly2.box(1, 0.3), 0, -0.6)
                label = "over a gap between two plates"
            var e = t.put(log, Vec3(0, 0, z, 0), q)
            if how == 2:
                t.w.w3.friction[t.w.body(e).slot] = 0.6
            t.run(600)
            lies(s, t, e, want, lean, label + name)


def drops(mut s: Suite) raises:
    var t = Table(1, frame())
    _ = t.plate(Poly2.box(1, 0.3), 0, 0)
    var e = t.put(Shape3.capsule(0.1, 0.5), Vec3(0, 0.45, 0.12, 0), Quat.identity())
    t.run(120)
    s.check(t.at(e)[2] < -1, "its middle beyond the rim: it falls")
    var d = Dice(3)
    var on = 0
    var through = 0
    var stuck = 0
    for _ in range(400):
        var u = Table(1, frame())
        _ = u.plate(Poly2.box(0.8, 0.8) if d.next(0, 1) < 0.5 else Poly2.circle(Vec2(0, 0), 0.8), 0, 0)
        var r = d.next(0.05, 0.3)
        var hl = d.next(0, 4) * r
        var x = d.next(0, 1.2)
        var c = u.put(Shape3.capsule(r, hl), Vec3(x, d.next(-0.3, 0.3), hl + r + d.next(0.01, 1), 0), turned(d))
        var over = False
        for _ in range(240):
            u.w.step(DT)
            var p = u.at(c)
            over = over or p[2] < -0.6 * r and max(abs(p[0]), abs(p[1])) < 0.8 - hl - r
        var p = u.at(c)
        through += 1 if over else 0
        if p[2] > r - 0.01:
            on += 1
        elif p[2] > -1 and abs(dot(u.w.w3.v[u.w.body(c).slot], u.pl.n)) < 0.1:
            stuck += 1
    s.check(through == 0, "400 random poses: through the plate " + String(through))
    s.check(stuck == 0, "stuck in it " + String(stuck))
    s.check(on > 150 and on < 390, "some stay on it, some fall beside it: " + String(on) + " on it")


def side_view(mut s: Suite) raises:
    for high in range(2):
        var w = MixedWorld(Vec3(0, -10, 0, 0))
        var f = World[2](Vec2(0, -10))
        _ = w.add_2d(Poly2.box(10, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static)
        _ = f.add_body(Poly2.box(10, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static)
        var r: Real = 0.2
        var ids = List[EntityId]()
        var flat = List[Int]()
        for k in range(1 + high):
            var at = Vec3(0.1 * Real(k), 0.3 + 0.5 * Real(k), 0, 0)
            var tip = Real(90 - 10 * k)
            if k == 0:
                ids.append(w.add_3d(Shape3.capsule(r, 0.6), at, about_z(tip), Motion.dynamic))
            else:
                ids.append(w.add_2d(Poly2.capsule(Vec2(0, -0.6), Vec2(0, 0.6), r), Vec2(at[0], at[1]), Rot2.from_angle(tip * DEG), Motion.dynamic))
            flat.append(f.add_body(Poly2.capsule(Vec2(0, -0.6), Vec2(0, 0.6), r), Vec2(at[0], at[1]), Rot2.from_angle(tip * DEG), Motion.dynamic).slot)
        for _ in range(600):
            w.step(DT)
            f.step(DT)
        var off: Real = 0
        for k in range(1 + high):
            var y = w.position3(ids[k])[1]
            off = max(off, abs(y - f.c[flat[k]][1]))
        s.check(off < 0.005, ("a 2D capsule on a 3D one" if high == 1 else "on a 2D floor") + String(" as in World[2], off by ") + String(off * 1000) + " mm")
        s.check(abs(w.position3(ids[0])[2]) < 1e-3, "and it stays in the plane")


def pushed(mut s: Suite) raises:
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    var e = w.add_3d(Shape3.capsule(0.2, 1), Vec3(0, 0, 0, 0), about_x(90), Motion.dynamic)
    var b = w.add_2d(Poly2.box(0.5, 0.5), Vec2(-1, 0), Rot2.identity(), Motion.dynamic)
    var i = w.body(e).slot
    var j = w.body(b).slot
    w.w2s[0].v[j] = Vec2(4, 0)
    var p0 = w.w2s[0].mass[j] * 4
    for _ in range(120):
        w.step(DT)
    var a = w.w3.q[i].rotate(Vec3(0, 1, 0, 0))
    s.check(w.w3.v[i][0] > 1, "a 2D box pushes an upright capsule")
    s.check(abs(a[2]) > 0.9999, "it stays upright, axis " + String(abs(a[2])))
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
            var r = d.next(0.05, 0.3)
            var hl = d.next(0, 5) * r
            var e = t.put(Shape3.capsule(r, hl), Vec3(0, 0, hl + r + d.next(0.05, 2), 0), turned(d))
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
                var r = d.next(0.1, 0.4)
                var hl = d.next(0, 3) * r
                var down = -(Real(2) * Real(30) ** d.next(0, 1))
                var along = d.next(-1, 1) * 15
                var h = hl + r + d.next(0.01, 1)
                var w = MixedWorld(Vec3(0, -10, 0, 0))
                var e: EntityId
                if view == 0:
                    w.w2s[0].set_tiles(g^)
                    e = w.add_3d(Shape3.capsule(r, hl), Vec3(d.next(-1, 1), h, 0, 0), about_z(d.next(0, 180)), Motion.dynamic)
                else:
                    var pk = w.add_plane(Plane3.xz())
                    w.w2s[pk].set_tiles(g^)
                    e = w.add_3d(Shape3.capsule(r, hl), Vec3(d.next(-1, 1), h, d.next(-1, 1), 0), turned(d), Motion.dynamic)
                w.w3.v[w.body(e).slot] = Vec3(along, down, 0, 0)
                for _ in range(60):
                    w.step(DT)
                through += 1 if w.position3(e)[1] < 0 else 0
            var name = String("solid" if kind == Tile.solid else "one-way") + (" tiles from the side" if view == 0 else " tiles from above")
            # a long body that turns can come down with an end more than ONE_WAY_TOLERANCE in a one-way cell (#382)
            var most = 6 if view == 0 and kind == Tile.one_way else 0
            s.check(through <= most, "300 slanted landings on " + name + ", through them " + String(through))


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
                var r = d.next(0.05, 0.25)
                var hl = d.next(0.2, 4) * r
                var x = d.next(-0.5, 0.5) * Real(small)
                var y = d.next(-0.5, 0.5) * Real(small)
                var q = about_z(d.next(0, 180)) if small == 1 else turned(d)
                var z = r + d.next(0.01, 0.1) + (hl + r) * Real(1 - small)
                var e = t.put(Shape3.capsule(r, hl), Vec3(x, y, z, 0), q)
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
        s.check(differ <= 2 and len(apart) > 80 and half_of_them < 0.02, "100 thrown capsules " + name + " end where a 3D plate leaves them: on one only " + String(differ))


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
        var shape = Shape3.capsule(a, d.next(0, 0.5))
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
    var s = Suite("dim_capsule_mixed")
    shadows(s)
    sections(s)
    resting(s)
    drops(s)
    side_view(s)
    pushed(s)
    shots(s)
    tiles(s)
    like_a_3d_plate(s)
    var a = heap(300)
    var b = heap(300)
    s.check(a[0] == b[0] and a[1], "60 mixed shapes on tiles and a plate: two runs, one hash")
    s.finish()
