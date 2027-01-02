# tier: integration
"""`World.max_mass_ratio` at its default of 10 (ROADMAP 17.107 step 4), the
same cases for `World[2]` and `World[3]`. dt = 1/60, gravity 10 along -y,
boxes of 0.5 m, the light ones of density 1.

  1. A box 3, 30, 300 or 3000 times as heavy on a light one: no centre is ever
     more than 0.01 below its place in 10 s. With the limit off the box of 300
     goes 0.13 down in 2D and 0.11 in 3D, and the one of 3000 through the
     light box.
  2. A box of 100 on a column of 3 light ones: never more than 0.03 (off:
     0.19).
  3. The reports (`events_on`) do not show the scaled mass: once the stacks of
     1 and 2 rest, the floor carries their weight within 0.5 %, each body the
     weight above it, and the net force on each is its own weight, within
     0.5 % of the load it carries, in the mean of 60 ticks (an awake 3D stack
     rocks by a few percent, with the limit off too). Awake and asleep. Before the correction the
     light box under the one of 300 read 30 times its weight.
  4. The same with a gravity scale of 2 on the light box and a force on it.
  5. Two free bodies of 300 : 1 that meet in flight keep their momentum:
     nothing holds them, so nothing is scaled.
  6. A box of 100 at 8 m/s pushes three light ones along the floor: nothing
     braces them against it, so every box moves bit for bit as with the limit
     off. Scaled, the heavy box went 3.4 m in place of 5.0. With a wall behind
     the three the limit does work: they are pressed less than half as far
     into each other.
  7. `MixedWorld`: a 3D box of 300 on a 2D box on a 2D floor: the same reports
     across the dimensions."""

from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3
from geometry.quat import Quat
from physics2d.dim_math import VT
from physics2d.dim_mixed import MixedWorld, Plane3
from physics2d.dim_world import BodyId, Shape3, World
from physics2d.motion import Motion
from physics2d.shape2d import Poly2, Rot2

comptime DT: Real = 1.0 / 60.0
comptime G: Real = 10


struct Pile[D: Int](Movable):
    """Boxes on a floor, the same in both dimensions; body 0 is the floor."""

    var w: World[Self.D]
    var ids: List[BodyId]

    def __init__(out self) raises:
        var g = VT[Self.D](0)
        g[1] = -G
        self.w = World[Self.D](g)
        self.ids = List[BodyId]()
        self.w.events_on = True
        self.box(0, -1, 20, Motion.static, 1)

    def box(mut self, x: Real, y: Real, half: Real, motion: Motion, density: Real) raises:
        var hy: Real = 1 if motion == Motion.static else half
        comptime if Self.D == 2:
            ref w = rebind[World[2]](self.w)
            self.ids.append(w.add_body(Poly2.box(half, hy), Vec2(x, y), Rot2.identity(), motion, density))
        else:
            ref w = rebind[World[3]](self.w)
            self.ids.append(w.add_body(Shape3.box(half, hy, half), Vec3(x, y, 0, 0), Quat.identity(), motion, density))

    def weight(self, i: Int) -> Real:
        return self.w.mass[self.ids[i].slot] * G * self.w.gravity_scale[self.ids[i].slot]


def column[D: Int](light: Int, heavy: Real) raises -> Pile[D]:
    var p = Pile[D]()
    for i in range(light + 1):
        p.box(0, Real(0.25) + Real(0.5) * Real(i), 0.25, Motion.dynamic, heavy if i == light else Real(1))
    return p^


def run_down[D: Int](mut p: Pile[D], ticks: Int) -> Real:
    """Steps, and returns how far a centre was ever below its place."""
    var worst: Real = 0
    for _ in range(ticks):
        p.w.step(DT)
        for i in range(1, len(p.ids)):
            worst = max(worst, Real(0.25) + Real(0.5) * Real(i - 1) - p.w.c[p.ids[i].slot][1])
    return worst


def reads_true[D: Int](mut s: Suite, mut p: Pile[D], name: String, push: Real = 0) raises:
    """Over the mean of 60 more ticks. `push`: a force along y on body 1."""
    var n = len(p.ids)
    var above = List[Real](length=n, fill=0)  # what body i carries
    var load: Real = 0
    for i in range(n - 1, 0, -1):
        above[i] = load
        load += p.weight(i) - (push if i == 1 else Real(0))
    var floor: Real = 0
    var net = List[Real](length=n, fill=0)
    var on_top = List[Real](length=n, fill=0)
    var f = VT[D](0)
    f[1] = push
    for _ in range(60):
        if push != 0:
            p.w.add_force(p.ids[1], f)
        p.w.step(DT)
        floor -= p.w.net_contact_force(p.ids[0])[1] / 60
        for i in range(1, n):
            net[i] += p.w.net_contact_force(p.ids[i])[1] / 60
            var ts = p.w.contacts_of(p.ids[i])
            for k in range(len(ts)):
                if ts[k].normal[1] > 0.5:
                    on_top[i] += ts[k].impulse / DT / 60
    s.check(abs(floor - load) < 0.005 * load, name + ": the floor carries " + String(floor) + ", the weight is " + String(load))
    var worst: Real = 0
    var worst_above: Real = 0
    for i in range(1, n):
        var own = p.weight(i) - (push if i == 1 else Real(0))
        worst = max(worst, abs(net[i] - own) / (own + above[i]))
        worst_above = max(worst_above, abs(on_top[i] - above[i]) / (own + above[i]))
    s.check(worst < 0.005, name + ": net force on a box against its weight, off by " + String(worst) + " of its load")
    s.check(worst_above < 0.005, name + ": what lies on a box against the weight above, off by " + String(worst_above) + " of its load")


def asleep[D: Int](p: Pile[D]) -> Bool:
    for i in range(1, len(p.ids)):
        if p.w.awake[p.ids[i].slot]:
            return False
    return True


def cases[D: Int](mut s: Suite) raises:
    var d = String(D) + "D "
    for heavy in [Real(3), Real(30), Real(300), Real(3000)]:
        var name = d + String(Int(heavy)) + " : 1"
        var p = column[D](1, heavy)
        for i in range(1, 3):
            p.w.can_sleep[p.ids[i].slot] = False
        var worst = run_down(p, 600)
        s.check(worst < 0.01, name + ": a centre at most 0.01 below its place, " + String(worst))
        reads_true(s, p, name)
    var c = column[D](3, 100)
    var low = run_down(c, 900)
    s.check(low < 0.03, d + "100 on three light boxes: at most 0.03 below, " + String(low))
    s.check(asleep(c), d + "100 on three light boxes: asleep after 15 s")
    reads_true(s, c, d + "100 on three light boxes, asleep")

    var q = column[D](1, 300)
    q.w.gravity_scale[q.ids[1].slot] = 2
    var f = VT[D](0)
    f[1] = 5
    for i in range(1, 3):
        q.w.can_sleep[q.ids[i].slot] = False
    for _ in range(600):
        q.w.add_force(q.ids[1], f)
        q.w.step(DT)
    reads_true(s, q, d + "gravity scale 2 and a force up on the light box", push=5)

    var fl = Pile[D]()
    fl.box(0, 50, 0.25, Motion.dynamic, 300)
    fl.box(2, 50, 0.25, Motion.dynamic, 1)
    var v = VT[D](0)
    v[0] = 5
    fl.w.v[fl.ids[1].slot] = v
    var before = fl.w.mass[1] * fl.w.v[1][0] + fl.w.mass[2] * fl.w.v[2][0]
    for _ in range(60):
        fl.w.step(DT)
    var after = fl.w.mass[1] * fl.w.v[1][0] + fl.w.mass[2] * fl.w.v[2][0]
    s.check(fl.w.v[2][0] > 4, d + "in flight: they met")
    s.check(abs(after - before) < 1e-4 * before, d + "in flight: momentum " + String(after) + " of " + String(before))


def pushed[D: Int](mut s: Suite) raises:
    var d = String(D) + "D "
    for wall in range(2):
        var xs = List[List[Real]]()
        var squeezed: List[Real] = [0, 0]
        for mode in range(2):
            var p = Pile[D]()
            p.w.max_mass_ratio = 10 if mode == 0 else 0
            for i in range(4):
                p.box(Real(-10) + Real(0.5) * Real(i) + (Real(0.5) if i > 0 else Real(0)), 0.25, 0.25, Motion.dynamic, 1 if i > 0 else Real(100))
            if wall == 1:
                p.box(-7.25, 1, 1, Motion.static, 1)
            p.w.v[p.ids[1].slot][0] = 8
            for _ in range(300):
                p.w.step(DT)
                # the wall's side is at x = -8.25, the last box's home 0.25 before it
                squeezed[mode] = max(squeezed[mode], p.w.c[p.ids[1].slot][0] + 10)
            var x = List[Real]()
            for i in range(1, 5):
                x.append(p.w.c[p.ids[i].slot][0])
            xs.append(x^)
        if wall == 0:
            var same = True
            for i in range(4):
                same = same and xs[0][i] == xs[1][i]
            s.check(same and xs[0][0] > -5.5, d + "100 pushes three light boxes: as with the limit off, the heavy one went " + String(xs[0][0] + 10))
        else:
            # room for the heavy box before the row is closed up: 0.5
            s.check(squeezed[0] - 0.5 < 0.5 * (squeezed[1] - 0.5), d + "the same against a wall: " + String(squeezed[0] - 0.5) + " m into the row, limit off " + String(squeezed[1] - 0.5))


def across(mut s: Suite) raises:
    """A 3D box of 300 on a 2D box on a 2D floor."""
    for sleepy in range(2):
        var name = String("3D box on a 2D one") + (String(", asleep") if sleepy == 1 else String(""))
        var w = MixedWorld(Vec3(0, -G, 0, 0))
        w.events_on = True
        var pl = w.add_plane(Plane3.from_view(Vec3(0, 0, 0, 0), Vec3(1, 0, 0, 0), Vec3(0, 1, 0, 0)))
        var floor = w.add_2d(Poly2.box(20, 1), Vec2(0, -1), Rot2.identity(), Motion.static, plane=pl)
        var low = w.add_2d(Poly2.box(0.25, 0.25), Vec2(0, 0.25), Rot2.identity(), Motion.dynamic, plane=pl)
        var top = w.add_3d(Shape3.box(0.25, 0.25, 0.25), Vec3(0, 0.75, 0, 0), Quat.identity(), Motion.dynamic, 300)
        var i2 = w.body(low).slot
        var i3 = w.body(top).slot
        w.w2s[pl].can_sleep[i2] = sleepy == 1
        w.w3.can_sleep[i3] = sleepy == 1
        for _ in range(900):
            w.step(DT)
        s.check(w.w3.awake[i3] == (sleepy == 0), name + ": as meant, asleep or not")
        var own2 = w.w2s[pl].mass[i2] * G
        var own3 = w.w3.mass[i3] * G
        var load = own2 + own3
        var on_floor = -w.net_contact_force(floor)[1]
        var on_low = w.net_contact_force(low)[1]
        var on_top = w.net_contact_force(top)[1]
        s.check(abs(on_floor - load) < 0.005 * load, name + ": the floor carries " + String(on_floor) + ", the weight is " + String(load))
        s.check(abs(on_low - own2) < 0.005 * load, name + ": net force on the 2D box " + String(on_low) + ", its weight " + String(own2))
        s.check(abs(on_top - own3) < 0.005 * load, name + ": net force on the 3D box " + String(on_top) + ", its weight " + String(own3))


def main() raises:
    var s = Suite("dim_mass_ratio")
    cases[2](s)
    cases[3](s)
    pushed[2](s)
    pushed[3](s)
    across(s)
    s.finish()
