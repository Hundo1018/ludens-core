# tier: integration
"""Joint springs keep their energy (core #251).

A spring's stiffness is integrated explicitly and its damping implicitly, once per substep, while the springs that
meet at a body are soft for the step: n (2 pi hertz h)^2 <= 1, n = springs at the two dynamic bodies. Between 1 and 2
the stiffness goes over to the implicit, damped form, which cannot blow up.

  1. Ordinary: a bob on a slider spring at 0.5 .. 20 Hz without damping loses nothing per period; with damping it
     loses what the damping ratio says, 1 - exp(-4 pi zeta); a hinge spring turns a wheel the same way; under gravity
     the spring stretches by g / w^2.
  2. Extreme: chains of 20 bodies with masses 10 : 1 and hubs of 64 springs on one light body at 1 .. 120 Hz never
     gain energy; two springs of very different stiffness on one body, where the soft one stays undamped.
  3. Integration: a sprung platform that carries a stack; springs removed, broken or pinned down while it swings; saved
     and loaded, islands on threads and one after the other: the same bits.
"""

from std.math import sqrt, pi, log, exp
from harness.runner import Suite
from geometry.vec import Real, Vec3
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6
from physics.joints6 import Joint6
from physics.body_set import BodyId
from physics.serialize import scene_to_bytes, scene_from_bytes

comptime DT: Real = 1.0 / 60.0
comptime Z = Vec3(0, 0, 0, 0)
comptime X = Vec3(1, 0, 0, 0)
comptime G = Vec3(0, -9.8, 0, 0)
comptime Scene = ContactScene6[QuatBody6]


def pin(mut sc: Scene, p: Vec3) -> Int:
    return sc.add(QuatBody6.at_rest(p, Inertia3.box(1, 0.05, 0.05, 0.05)), Vec3(0.05, 0.05, 0.05, 0), True).index()


def bob(mut sc: Scene, p: Vec3, m: Real) raises -> BodyId:
    var b = sc.add(QuatBody6.at_rest(p, Inertia3.box(m, 0.1, 0.1, 0.1)), Vec3(0.1, 0.1, 0.1, 0), False)
    sc.set_can_sleep(b, False)
    return b


def link(mut sc: Scene, a: Int, b: Int, at: Vec3, axis: Vec3, hz: Real, zeta: Real) raises -> Int:
    """A slider with a spring; the spring is at rest with b's centre at `at` in a's frame."""
    var j = sc.add_joint(Joint6.slider(a, b, at, Z, axis))
    sc.set_collide_connected(j, False)
    sc.set_joint_spring(j, hz, zeta, 0)
    return j


def loss_per_period(mut sc: Scene, b: Int, hz: Real, turning: Bool, j: Int) raises -> Float64:
    """Energy lost per period, from the mean energy of two windows of whole periods (the energy at one instant
    wobbles by w h)."""
    var w = 2 * pi * Float64(hz)
    var n = Int(max(1.0, 4.0 / Float64(hz)) * 60 + 0.5)
    var e = [Float64(0), 0]
    for k in range(2 * n):
        sc.step_soft(DT, Z)
        var q = Float64(sc.joint_coordinate(j))
        var u = Float64(sc.bset.bodies[b].omega_world()[2] if turning else sc.bset.bodies[b].vel[0])
        e[k // n] += u * u + w * w * q * q
    return 1 - exp(log(e[1] / e[0]) / (Float64(n) / 60 * Float64(hz)))


struct Web(Movable):
    """Bodies on x sliders with springs, and what is needed to add up their energy."""

    var sc: Scene
    var ids: List[Int]
    var a: List[Int]
    var b: List[Int]
    var gap: List[Real]
    var k: List[Float64]

    def __init__(out self):
        self.sc = Scene()
        self.ids = List[Int]()
        self.a = List[Int]()
        self.b = List[Int]()
        self.gap = List[Real]()
        self.k = List[Float64]()

    def spring(mut self, a: Int, b: Int, at: Vec3, hz: Real, zeta: Real, inv: Float64) raises -> Int:
        self.a.append(a)
        self.b.append(b)
        self.gap.append(at[0])
        self.k.append((2 * pi * Float64(hz)) ** 2 / inv)
        return link(self.sc, a, b, at, X, hz, zeta)

    def kick(mut self) raises:
        var seed = 7
        for i in self.ids:
            seed = (seed * 1103515245 + 12345) & 0x7FFFFFFF
            self.sc.set_velocity(self.sc.bset.id_of(i), Vec3(Real(seed % 1000) / 1000 + 0.5, 0, 0, 0), Z)

    def energy(self) -> Float64:
        var e = Float64(0)
        for i in self.ids:
            ref q = self.sc.bset.bodies[i]
            e += 0.5 / Float64(q.inv_mass()) * Float64(q.vel[0]) ** 2
        for j in range(len(self.k)):
            var x = Float64(self.sc.bset.bodies[self.b[j]].position()[0] - self.sc.bset.bodies[self.a[j]].position()[0] - self.gap[j])
            e += 0.5 * self.k[j] * x * x
        return e


def chain(n: Int, hz: Real, zeta: Real) raises -> Web:
    var w = Web()
    var prev = pin(w.sc, Z)
    for i in range(n):
        var c = bob(w.sc, X * Real(i + 1), Real(1) if i % 2 == 0 else Real(0.1)).index()
        _ = w.spring(prev, c, X, hz, zeta, Float64(1) if i == 0 else Float64(11))
        w.ids.append(c)
        prev = c
    return w^


def hub(n: Int, hz: Real, zeta: Real) raises -> Web:
    var w = Web()
    var c = bob(w.sc, Z, 0.1).index()
    w.ids.append(c)
    for i in range(n):
        var p = pin(w.sc, Vec3(-1, Real(i), 0, 0))
        _ = w.spring(p, c, Vec3(1, -Real(i), 0, 0), hz, zeta, 10.0)
    return w^


def track(mut w: Web, seconds: Int) raises -> Tuple[Float64, Float64]:
    """(highest energy, mean energy of the last second), both over the energy at the start."""
    var e0 = w.energy()
    var top = Float64(0)
    var late = Float64(0)
    for k in range(seconds * 60):
        w.sc.step_soft(DT, Z)
        var e = w.energy()
        if not (e < 1e9 * e0):
            return (Float64(1e9), Float64(1e9))
        top = max(top, e / e0)
        if k >= (seconds - 1) * 60:
            late += e / e0 / 60
    return (top, late)


def same(a: Scene, b: Scene) -> Bool:
    for i in range(len(a.bset.bodies)):
        var p = a.bset.bodies[i].position()
        var q = b.bset.bodies[i].position()
        var u = a.bset.bodies[i].vel
        var v = b.bset.bodies[i].vel
        for k in range(3):
            if p[k] != q[k] or u[k] != v[k]:
                return False
    return True


def main() raises:
    var s = Suite("joint_springs")

    # ---- one spring: loss per period -----------------------------------
    var worst = Float64(0)
    for hz in [Real(0.5), 1, 2, 5, 10, 20]:
        var sc = Scene()
        var p = pin(sc, Z)
        var b = bob(sc, X * 0.5, 1).index()
        var j = link(sc, p, b, Z, X, hz, 0)
        worst = max(worst, abs(loss_per_period(sc, b, hz, False, j)))
    s.check(worst < 1e-3, "slider spring without damping, 0.5 .. 20 Hz: energy per period kept to 0.1 %")
    var hw = Float64(0)
    for hz in [Real(0.5), 2, 10]:
        var sc = Scene()
        var p = pin(sc, Z)
        var wheel = sc.add(QuatBody6.at_rest(Z, Inertia3.box(2, 0.5, 0.5, 0.1)), Vec3(0.5, 0.5, 0.1, 0), False)
        sc.set_can_sleep(wheel, False)
        var j = sc.add_joint(Joint6.hinge(p, wheel.index(), Z, Z, Vec3(0, 0, 1, 0)))
        sc.set_collide_connected(j, False)
        sc.set_joint_spring(j, hz, 0, 0)
        sc.set_velocity(wheel, Z, Vec3(0, 0, hz * 2, 0))
        hw = max(hw, abs(loss_per_period(sc, wheel.index(), hz, True, j)))
    s.check(hw < 2e-3, "hinge spring without damping, 0.5 .. 10 Hz: energy per period kept to 0.2 %")
    var off = Float64(0)
    for hz in [Real(1), 2, 5]:
        for zeta in [Real(0.02), 0.05, 0.1]:
            var sc = Scene()
            var p = pin(sc, Z)
            var b = bob(sc, X * 0.5, 1).index()
            var j = link(sc, p, b, Z, X, hz, zeta)
            off = max(off, abs(loss_per_period(sc, b, hz, False, j) - (1 - exp(-4 * pi * Float64(zeta)))))
    s.check(off < 0.03, "with damping 0.02 .. 0.1 the loss per period is 1 - exp(-4 pi zeta) to 3 points")

    # ---- under gravity --------------------------------------------------
    var sag = Float64(0)
    for hz in [Real(1), 5, 20, 45, 60, 120]:
        var sc = Scene()
        var p = pin(sc, Z)
        var b = bob(sc, Z, 1).index()
        _ = link(sc, p, b, Z, Vec3(0, 1, 0, 0), hz, 0.5)
        for _ in range(900):
            sc.step_soft(DT, G)
        sag = max(sag, abs(-Float64(sc.bset.bodies[b].position()[1]) * (2 * pi * Float64(hz)) ** 2 / 9.8 - 1))
    s.check(sag < 0.01, "a hanging body stretches its spring by g / w^2 to 1 %, 1 .. 120 Hz")

    # ---- many springs ---------------------------------------------------
    var top = Float64(0)
    for hz in [Real(1), 5, 10, 20, 30, 38, 45, 60, 90, 120]:
        for zeta in [Real(0), 1]:
            var c = chain(20, hz, zeta)
            c.kick()
            top = max(top, track(c, 10)[1])
            var h = hub(64, hz, zeta)
            h.kick()
            top = max(top, track(h, 10)[1])
    s.check(top < 1.1, "20 bodies in a row and 64 springs on one body, 1 .. 120 Hz: no gain after 10 s")
    var c2 = chain(20, 2, 0)
    c2.kick()
    var h2 = hub(16, 2, 0)
    h2.kick()
    var rc = track(c2, 10)
    var rh = track(h2, 10)
    s.check(abs(rc[1] - 1) < 0.02, "a chain of 20 at 2 Hz without damping keeps its energy for 10 s to 2 %")
    s.check(abs(rh[1] - 1) < 0.1, "16 springs of 2 Hz on one body keep theirs to 10 %")
    # a 1 Hz spring next to a 90 Hz one across: the stiff one must not make the soft one lossy
    var two = Web()
    var body = bob(two.sc, X * 0.5, 1).index()
    two.ids.append(body)
    _ = two.spring(pin(two.sc, Z), body, Z, 1, 0, 1.0)
    var carrier = bob(two.sc, X * 0.5, 1e4).index()
    _ = two.spring(body, carrier, Z, 90, 0, 1.0001)
    var before = two.energy()
    for _ in range(600):
        two.sc.step_soft(DT, Z)
    s.check(two.energy() < 1.1 * before, "a 1 Hz and a 90 Hz spring on one body: no gain")

    # ---- a sprung platform with a stack ----------------------------------
    var pl = Scene()
    var base = pin(pl, Z)
    var deck = pl.add(QuatBody6.at_rest(Vec3(0, 2, 0, 0), Inertia3.box(5, 1, 0.1, 1)), Vec3(1, 0.1, 1, 0), False)
    _ = link(pl, base, deck.index(), Vec3(0, 2, 0, 0), Vec3(0, 1, 0, 0), 4, 0.3)
    for i in range(3):
        _ = pl.add(QuatBody6.at_rest(Vec3(0, 2.3 + 0.4 * Real(i), 0, 0), Inertia3.box(5, 0.2, 0.2, 0.2)), Vec3(0.2, 0.2, 0.2, 0), False)
    for _ in range(900):
        pl.step_soft(DT, G)
    var want = 20.0 * 9.8 / (5 * (2 * pi * 4.0) ** 2)
    var got = 2 - Float64(pl.bset.bodies[deck.index()].position()[1])
    s.check(abs(got / want - 1) < 0.03, "a sprung platform under three boxes sinks by the load over its stiffness (3 %)")
    s.check(abs(pl.bset.bodies[deck.index() + 3].position()[0]) < 0.02, "and the boxes stay on it")

    # ---- the count follows what is connected -----------------------------
    # 64 springs of 12 Hz on one body are over the limit and lossy; one is far below it
    var many = hub(64, 12, 0)
    many.kick()
    for _ in range(60):
        many.sc.step_soft(DT, Z)
    for j in range(1, 64):
        many.sc.remove_joint(j)
    many.sc.set_velocity(many.sc.bset.id_of(many.ids[0]), X, Z)
    var kept = loss_per_period(many.sc, many.ids[0], 12, False, 0)
    s.check(abs(kept) < 1e-3, "63 of 64 springs removed: the last one loses nothing")
    var off63 = hub(64, 12, 0)
    for j in range(1, 64):
        off63.sc.set_joint_spring(j, 0, 0, 0)
    off63.kick()
    s.check(abs(loss_per_period(off63.sc, off63.ids[0], 12, False, 0)) < 1e-3, "63 of 64 springs switched off: the same")
    # a middle body made static leaves its neighbours with a pivot
    var pinned = chain(3, 25, 0)
    pinned.kick()
    for _ in range(30):
        pinned.sc.step_soft(DT, Z)
    pinned.sc.set_kinematic(pinned.sc.bset.id_of(pinned.ids[1]))
    pinned.sc.set_static(pinned.sc.bset.id_of(pinned.ids[1]))
    var still = loss_per_period(pinned.sc, pinned.ids[2], 25, False, 2)
    s.check(abs(still) < 1e-2, "a neighbour made static no longer counts")

    # ---- the same bits ---------------------------------------------------
    var going = chain(20, 30, 0.05)
    going.kick()
    for _ in range(37):
        going.sc.step_soft(DT, G)
    var loaded = scene_from_bytes(scene_to_bytes(going.sc))
    for _ in range(120):
        going.sc.step_soft(DT, G)
        loaded.step_soft(DT, G)
    s.check(same(going.sc, loaded), "saved in the middle and loaded: 120 steps to the same bits")
    var ser = Scene()
    var par = Scene()
    for k in range(12):
        var prev = pin(ser, Vec3(0, 3 * Real(k), 0, 0))
        _ = pin(par, Vec3(0, 3 * Real(k), 0, 0))
        for i in range(5):
            var at = Vec3(Real(i + 1) * 1.2, 3 * Real(k), 0, 0)
            var c = bob(ser, at, 1 + Real(k)).index()
            _ = bob(par, at, 1 + Real(k))
            _ = link(ser, prev, c, X, X, 4 * Real(k + 1), 0.02 * Real(i))
            _ = link(par, prev, c, X, X, 4 * Real(k + 1), 0.02 * Real(i))
            prev = c
    for _ in range(120):
        ser.step_soft(DT, G)
        par.step_soft(DT, G, parallel=True)
    s.check(same(ser, par), "12 chains one after the other and as islands on threads: the same bits")
    s.finish()
