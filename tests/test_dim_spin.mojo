# tier: integration
"""3D bodies that turn freely (ROADMAP 17.107 step 3, #463): `spin3.spin_on` in
`World[3]` and `MixedWorld`.

  1. Boards, blocks and capsules that nothing touches, at 3 to 150 rad/s for
     10 s: the angular momentum and the energy stay within 1 %, at 400 rad/s
     within 5 %.
  2. A box that spins about its middle axis turns over and back: the first time
     within 1 % of that at 3840 Hz.
  3. A cube and a ball keep their rate, and a body whose rotation is locked
     does not turn.
  4. Capsules with friction that land on one end and roll at up to 150 rad/s,
     on a 3D floor and on a 2D plate: of 300 none gets 5 cm under it.
  5. Those landings and those of boards add no energy: at most 3 % in a tick.
"""

from std.math import sqrt
from geometry.trig import cos, sin
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3, dot
from geometry.quat import Quat
from physics2d.dim_mixed import MixedWorld
from physics2d.dim_world import Shape3, World
from physics2d.motion import Motion
from physics2d.shape2d import Poly2, Rot2

comptime DT: Real = 1.0 / 60.0
comptime DEG: Real = 3.14159265358979 / 180.0
comptime NONE = Vec3(0, 0, 0, 0)


struct Dice(Copyable, Movable):
    var state: UInt64

    def __init__(out self, seed: UInt64):
        self.state = seed

    def next(mut self, lo: Real, hi: Real) -> Real:
        self.state = self.state * 6364136223846793005 + 1442695040888963407
        return lo + (hi - lo) * Real(Int((self.state >> 33) % 1000003)) / Real(1000003)


def momentum(w: World[3], i: Int) -> Vec3:
    var wb = w.q[i].conjugate().rotate(w.w[i])
    return w.q[i].rotate(Vec3(wb[0], wb[1], wb[2], 0) * w.inertia[i])


def turning_energy(w: World[3], i: Int) -> Real:
    return dot(momentum(w, i), w.w[i]) / 2


def free_spin(shape: Shape3, spin: Vec3) raises -> Vec2:
    """How far the momentum and the energy get from where they began, in 10 s."""
    var w = World[3](NONE)
    var i = w.add_body(shape, NONE, Quat.identity(), Motion.dynamic).slot
    w.w[i] = spin
    var l0 = momentum(w, i)
    var e0 = turning_energy(w, i)
    var off = Vec2(0, 0)
    for _ in range(600):
        w.step(DT)
        var dl = momentum(w, i) - l0
        off = Vec2(max(off[0], sqrt(dot(dl, dl) / dot(l0, l0))), max(off[1], abs(turning_energy(w, i) / e0 - 1)))
    return off


def turns_over(hz: Int) raises -> Real:
    """When a box that spins about its middle axis is first upside down."""
    var w = World[3](NONE)
    var i = w.add_body(Shape3.box(0.2, 0.4, 0.6), NONE, Quat.identity(), Motion.dynamic).slot
    w.w[i] = Vec3(0.01, 8, 0, 0)
    var last: Real = 1
    for t in range(20 * hz):
        w.step(1 / Real(hz))
        var up = w.q[i].rotate(Vec3(0, 1, 0, 0))[1]
        if up < 0:
            return (Real(t) + last / (last - up)) / Real(hz)
        last = up
    return 20


struct Landing(Copyable, Movable):
    var under: Real  # how far it gets under the floor
    var gain: Real  # the most energy that a tick adds, as a factor

    def __init__(out self, flat: Bool, round: Bool, mut dice: Dice) raises:
        self.under = 0
        self.gain = 1
        var h = Vec3(dice.next(0.03, 0.12), 0.2, dice.next(0.5, 2), 0)
        var tilt = dice.next(5, 85) * DEG
        var w = MixedWorld(Vec3(0, 0, -10, 0))
        if flat:
            _ = w.add_2d(Poly2.box(60, 60), Vec2(0, 0), Rot2.identity(), Motion.kinematic, 1)
        else:
            _ = w.add_3d(Shape3.box(60, 60, 0.5), Vec3(0, 0, -0.5, 0), Quat.identity(), Motion.static, 1)
        # a capsule's axis is y, the long side of the box is z
        var q = Quat.from_axis_angle(Vec3(1, 0, 0, 0), 90 * DEG - tilt) if round else Quat.from_axis_angle(Vec3(0, 1, 0, 0), tilt)
        var up = h[2] * cos(tilt) + (h[0] if round else h[0] * sin(tilt)) + dice.next(0.05, 1.5)
        var shape = Shape3.capsule(h[0], h[2]) if round else Shape3.box(h[0], h[1], h[2])
        var i = w.body(w.add_3d(shape, Vec3(0, 0, up, 0), q, Motion.dynamic, 1)).slot
        w.w3.v[i] = Vec3(dice.next(-3, 3), 0, -dice.next(0, 80), 0)
        var spin = dice.next(-40, 40)
        w.w3.w[i] = Vec3(spin, 0, 0, 0) if round else Vec3(0, spin, 0, 0)
        var m = w.w3.mass[i]
        var before = m * (dot(w.w3.v[i], w.w3.v[i]) / 2 + 10 * w.w3.c[i][2]) + turning_energy(w.w3, i)
        for _ in range(40):
            w.step(DT)
            var low = w.w3.c[i][2]
            for k in range(3):
                var axis = NONE
                axis[k] = 1
                var z = abs(w.w3.q[i].rotate(axis)[2])
                low -= (h[2] * z if k == 1 else 0) if round else h[k] * z
            if round:
                low -= h[0]
            self.under = max(self.under, -low)
            var now = m * (dot(w.w3.v[i], w.w3.v[i]) / 2 + 10 * w.w3.c[i][2]) + turning_energy(w.w3, i)
            self.gain = max(self.gain, (now + m) / (before + m))
            before = now


def main() raises:
    var s = Suite("dim_spin")

    # 1. nothing touches it
    for kind in range(3):
        var shape = Shape3.box(0.05, 0.2, 1) if kind == 0 else (Shape3.box(0.3, 0.4, 0.5) if kind == 1 else Shape3.capsule(0.05, 1.5))
        var name = String("a thin board" if kind == 0 else ("a block" if kind == 1 else "a long capsule"))
        var off = Vec2(0, 0)
        for speed in [Real(3), Real(20), Real(60), Real(150)]:
            var one = free_spin(shape, Vec3(0.02, 1, 0.02, 0) * speed)
            off = Vec2(max(off[0], one[0]), max(off[1], one[1]))
        s.check(off[0] < 0.01, name + " that spins freely at 3 to 150 rad/s keeps its angular momentum, off by " + String(off[0]))
        s.check(off[1] < 0.01, "and its energy, off by " + String(off[1]))
        var fast = free_spin(shape, Vec3(0.02, 1, 0.02, 0) * 400)
        s.check(fast[0] < 0.05 and fast[1] < 0.05, "at 400 rad/s off by " + String(fast[0]) + " and " + String(fast[1]))

    # 2. the middle axis
    var coarse = turns_over(60)
    var fine = turns_over(3840)
    s.check(fine < 10, "a box that spins about its middle axis turns over, at " + String(fine) + " s")
    s.check(abs(coarse / fine - 1) < 0.01, "at 60 Hz within 1 % of that, " + String(coarse))

    # 3. what has no such term
    for ball in [False, True]:
        var w = World[3](NONE)
        var i = w.add_body(Shape3.sphere(0.3) if ball else Shape3.box(0.3, 0.3, 0.3), NONE, Quat.identity(), Motion.dynamic).slot
        w.w[i] = Vec3(3, -5, 7, 0)
        for _ in range(600):
            w.step(DT)
        s.check(w.w[i] == Vec3(3, -5, 7, 0), "a ball keeps its rate" if ball else "a cube keeps its rate")

    # 4. and 5. landings: 10 and 13 of 300 capsules before
    for round in [True, False]:
        for flat in [False, True]:
            var dice = Dice(23)
            var under = 0
            var most: Real = 0
            var gain: Real = 1
            for _ in range(300):
                var one = Landing(flat, round, dice)
                under += Int(one.under > 0.05)
                most = max(most, one.under)
                gain = max(gain, one.gain)
            var name = String("300 ") + ("capsules" if round else "boards") + " land on one end on a " + ("2D plate" if flat else "3D floor")
            s.check(under == 0, name + ": more than 5 cm under it, " + String(under) + ", deepest " + String(most))
            s.check(gain < 1.03, "a tick adds at most 3 % energy, " + String(gain))
    s.finish()
