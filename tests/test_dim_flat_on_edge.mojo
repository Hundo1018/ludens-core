# tier: integration
"""A face that lies on an edge is held along the edge, not at one point
(ROADMAP 17.107, issues #320 and #381; `flat_on_edge` in
`collision/manifold.mojo`, used by `physics2d/collide3d.mojo`). dt = 1/60.

The separating axis of a face that leans on an edge by 1 to 4 degrees is that
of two edges, which gives one point, at one end of the face. The body turned
about it, the point went to the other end, and so on in every tick.

  1. A box whose face lies on the rim of a slab, tilted by 0 to 4 degrees along
     the rim (as far as its raised end stays within the speculative distance),
     any way up and with either body first: two points, at least half a face
     apart, no deeper than the one of the edges by more than the slop.
  2. Two boxes that cross with their edges keep their one point.
  3. 400 random boxes that tip over a rim: none twists off it, and under 2 % of
     the ticks have one point.
  4. Ten links on ball joints over a step, boxes and hulls: asleep in 15 s.
"""
from std.math import sqrt
from geometry.trig import cos, sin
from harness.runner import Suite
from geometry.vec import Real, Vec3
from geometry.quat import Quat
from physics2d.collide3d import collide3
from physics2d.dim_joint import JointDef
from physics2d.dim_world import Material, Shape3, World
from physics2d.hull3 import Hull3
from physics2d.motion import Motion

comptime DT: Real = 1.0 / 60.0
comptime DEG: Real = 3.14159265358979 / 180.0


struct Dice(Copyable, Movable):
    var state: UInt64

    def __init__(out self, seed: UInt64):
        self.state = seed

    def next(mut self, lo: Real, hi: Real) -> Real:
        self.state = self.state * 6364136223846793005 + 1442695040888963407
        return lo + (hi - lo) * Real(Int((self.state >> 33) % 1000003)) / Real(1000003)


def turned(axis: Vec3, deg: Real) -> Quat:
    return Quat.from_axis_angle(axis, deg * DEG)


def leaning(mut s: Suite):
    """The slab's rim is the y axis at x = 0, z = 0; the box leans over it by
    40 degrees with the middle of its face on the rim."""
    var d = Dice(3)
    var few = 0
    var short = 0
    var deep = 0
    for k in range(2000):
        var h = Vec3(d.next(0.05, 0.5), d.next(0.05, 0.5), d.next(0.05, 0.5), 0)
        var lean = turned(Vec3(0, 1, 0, 0), d.next(20, 70))
        # the raised end stays within the 2 cm in which contacts are found
        var most = min(Real(4), 0.0075 / h[1] / DEG)
        var q = turned(Vec3(1, 0, 0, 0), d.next(-most, most)) * lean
        var up = q.rotate(Vec3(0, 0, 1, 0))
        var spin = turned(up, d.next(-1, 1)) * q
        var all = Quat(d.next(-1, 1), d.next(-1, 1), d.next(-1, 1), d.next(0.1, 1)).normalized()
        # pressed 1 mm into the rim
        var c = up * (h[2] - 0.001)
        var slab = Shape3.box(1, 3, 0.5)
        var box = Shape3.box(h[0], h[1], h[2])
        var a = slab.placed(all.rotate(Vec3(-1, 0, -0.5, 0)), all)
        var b = box.placed(all.rotate(c), all * spin)
        var m = collide3(a, b, 0.02) if k % 2 == 0 else collide3(b, a, 0.02)
        if m.count < 2:
            few += 1
            continue
        var p = m.points[0] - m.points[1]
        short += Int(sqrt((p * p).reduce_add()) < h[1])
        for i in range(m.count):
            # the end of the face that is tilted down is this deep
            deep += Int(m.depths[i] > 0.001 + h[1] * sin(most * DEG) + 0.006)
    s.eqi(few, 0, "a face on a rim, tilted up to 4 degrees: pairs of 2000 with one point")
    s.eqi(short, 0, "  with points nearer than half a face to each other")
    s.eqi(deep, 0, "  with a point deeper than the face goes")


def crossing(mut s: Suite):
    """Edge over edge at 45 degrees to every face."""
    var d = Dice(4)
    var more = 0
    for _ in range(1000):
        var h: Real = d.next(0.1, 0.4)
        var a = Shape3.box(1, h, h).placed(Vec3(0, 0, 0, 0), turned(Vec3(1, 0, 0, 0), d.next(30, 60)))
        var side = turned(Vec3(0, 1, 0, 0), d.next(30, 60))
        var b = Shape3.box(h, 1, h).placed(Vec3(0, 0, h * 2.75, 0), turned(Vec3(0, 0, 1, 0), d.next(-30, 30)) * side)
        var m = collide3(a, b, 0.2)
        more += Int(m.count > 1)
    s.eqi(more, 0, "crossed edges: pairs of 1000 with more than one point")


def tipping(mut s: Suite) raises:
    var d = Dice(5)
    var twisted = 0
    var tipped = 0
    var ones = 0
    var ticks = 0
    for _ in range(400):
        var h = Vec3(d.next(0.2, 0.6), d.next(0.2, 0.6), d.next(0.1, 0.4), 0)
        var x = d.next(0.03, 0.08)
        var up = d.next(0, 0.05)
        var a = d.next(-90, 90) * DEG
        var v = Vec3(d.next(0, 0.5), d.next(-1, 1), 0, 0)
        var m = Material(friction=d.next(0.3, 0.9))
        var w = World[3](Vec3(0, 0, -10, 0))
        var top = w.add_body(Shape3.box(1, 3, 0.05), Vec3(-1, 0, -0.05, 0), Quat.identity(), Motion.static, 1)
        var b = w.add_body(Shape3.box(h[0], h[1], h[2]), Vec3(x, 0, h[2] + up, 0), Quat(0, 0, sin(a / 2), cos(a / 2)), Motion.dynamic, 1)
        w.set_material(top, m)
        w.set_material(b, m)
        var i = b.slot
        w.v[i] = v
        for _ in range(150):
            w.step(DT)
            if w.c[i][2] < h[2] * 0.5:
                break
            ticks += 1
            var k = 0
            for g in range(len(w.contacts)):
                k += w.contacts[g].count
            ones += Int(k == 1)
        if w.c[i][2] < h[2] * 0.5:
            tipped += 1
            twisted += Int(abs(w.w[i][0]) > 0.25 * abs(w.w[i][1]))
    s.eqi(tipped, 400, "boxes that tip over the rim, of 400")
    s.check(twisted < 20, "  twist by more than a quarter: under 5 %")
    s.check(ones * 50 < ticks, String("  ticks on one point: under 2 % (", ones, " of ", ticks, ")"))


def chain(mut s: Suite, hulls: Bool, substeps: Int) raises:
    var w = World[3](Vec3(0, -10, 0, 0))
    w.substeps = substeps
    _ = w.add_body(Shape3.box(20, 1, 20), Vec3(0, -1, 0, 0), Quat.identity(), Motion.static)
    _ = w.add_body(Shape3.box(0.5, 0.25, 2), Vec3(1.5, 0.25, 0, 0), Quat.identity(), Motion.static)
    var corners = List[Vec3]()
    for k in range(8):
        corners.append(Vec3(Real(0.07) if k & 1 else Real(-0.07), Real(0.24) if k & 2 else Real(-0.24), Real(0.07) if k & 4 else Real(-0.07), 0))
    var link = w.hull(Hull3(corners)) if hulls else Shape3.box(0.07, 0.24, 0.07)
    var ids = List[Int]()
    var last = w.add_body(Shape3.box(1, 1, 1), Vec3(0, -9, 0, 0), Quat.identity(), Motion.static)
    for k in range(10):
        var b = w.add_body(link, Vec3(Real(0.35) * Real(k), 2, Real(0.02) * Real(k % 2), 0), turned(Vec3(0, 0, 1, 0), 90), Motion.dynamic, 500)
        ids.append(b.slot)
        if k > 0:
            _ = w.add_joint(last, b, JointDef[3].ball(Vec3(Real(0.35) * Real(k) - 0.175, 2, 0.01, 0)))
        last = b
    for _ in range(900):
        w.step(DT)
    var up = 0
    var most: Real = 0
    for i in ids:
        up += Int(w.awake[i])
        most = max(most, sqrt((w.v[i] * w.v[i]).reduce_add()))
    print("  chain of", "hulls" if hulls else "boxes", "with", substeps, "substeps: awake", up)
    s.check(up == 0 and most < 0.01, String("a chain of ", "hulls" if hulls else "boxes", " over a step sleeps in 15 s, substeps ", substeps))
    _ = w^


def main() raises:
    var s = Suite("dim_flat_on_edge")
    leaning(s)
    crossing(s)
    tipping(s)
    for sub in [4, 8]:
        chain(s, False, sub)
        chain(s, True, sub)
    s.finish()
