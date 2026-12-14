# tier: integration
"""Floating-base ragdoll: reduced against maximal coordinates (ROADMAP 9.2,
audit follow-up 2026-12-14).

The same nine-body ragdoll (torso and two-segment arms and legs, eight
hinges whose axes point along x, y and z) is built twice:

  * `FloatingChain`: the torso is the 6-DOF free root, the limbs are a tree
    of revolute links (reduced coordinates, joints exact), stepped with 40
    substeps per frame;
  * `ContactScene6`: nine `QuatBody6` bodies joined by `Joint6.hinge`
    (maximal coordinates, soft constraints, `SolverConfig` defaults except
    `max_mass_ratio = 0`).

With the default `max_mass_ratio` (10) the 20 kg torso against 1.5 kg
forearms gets rescaled and the maximal side stops conserving momentum: in
scene A the centre of mass leaves the parabola by 2.4 mm and angular
momentum drifts 8 %; the fast tumble of scene C drifts by 3 cm and 6.8 %
(core #253). The checks below run on the unscaled solver.

It is thrown (v0, w0) under gravity while every joint is driven by a sine
torque, which the maximal side applies as an equal and opposite pair on the
two bodies. Collision between the parts is off, so the only forces are
gravity and the joints. Three throws (A: no spin, drives; B: slow tumble,
small drives; C: fast tumble, no drives). Checks over 2 s:

  1. the system's centre of mass follows the analytic parabola
     c0 + v0 t + g t^2 / 2 on both sides (joint forces are internal);
  2. angular momentum about the centre of mass stays at its start on both
     sides (gravity has no moment about the centre of mass);
  3. the two sides agree: every joint angle and the torso orientation
     stay close, and so does the angular momentum.

Scene construction is a function (`ragdoll`) so the same checks can run on
`World[3]` later (17.107).
"""

from std.math import sqrt, sin, pi, acos
from harness.runner import Suite
from geometry.vec import Real, Vec3, length, cross, dot
from geometry.quat import Quat
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6
from physics.joints6 import Joint6
from physics.chain import ChainLink
from physics.floating import FloatingChain
from physics.solver_config import SolverConfig

comptime DT: Real = 1.0 / 60.0
comptime SUB = 40
comptime FRAMES = 120
comptime G = Vec3(0, -9.8, 0, 0)
comptime ZERO = Vec3(0, 0, 0, 0)
comptime THICK: Real = 0.04


@fieldwise_init
struct Seg(Copyable, ImplicitlyCopyable, Movable):
    var parent: Int  # -1 = torso
    var pivot: Vec3  # joint position in the parent frame (torso frame = torso COM)
    var dir: Vec3  # unit direction of the segment from its joint
    var length: Real
    var mass: Real
    var axis: Vec3  # hinge axis (parent frame = child frame at q = 0)

    def com(self) -> Vec3:
        return self.dir * (self.length * 0.5)

    def half(self) -> Vec3:
        var h = self.length * 0.5
        return Vec3(
            h if abs(self.dir[0]) > 0.5 else THICK,
            h if abs(self.dir[1]) > 0.5 else THICK,
            h if abs(self.dir[2]) > 0.5 else THICK,
            0,
        )

    def inertia(self) -> Inertia3:
        var h = self.half()
        return Inertia3.box(self.mass, h[0], h[1], h[2])


comptime TORSO_M: Real = 20
comptime TORSO_H = Vec3(0.15, 0.25, 0.1, 0)
comptime START = Vec3(0, 5, 0, 0)


def ragdoll() -> List[Seg]:
    var X = Vec3(1, 0, 0, 0)
    var Y = Vec3(0, 1, 0, 0)
    var Z = Vec3(0, 0, 1, 0)
    var s = List[Seg]()
    s.append(Seg(-1, Vec3(0.2, 0.2, 0, 0), X, 0.3, 2.0, Z))  # 0 upper arm R
    s.append(Seg(0, Vec3(0.3, 0, 0, 0), X, 0.28, 1.5, Y))  # 1 lower arm R
    s.append(Seg(-1, Vec3(-0.2, 0.2, 0, 0), X * -1, 0.3, 2.0, Z))  # 2 upper arm L
    s.append(Seg(2, Vec3(-0.3, 0, 0, 0), X * -1, 0.28, 1.5, Y))  # 3 lower arm L
    s.append(Seg(-1, Vec3(0.1, -0.25, 0, 0), Y * -1, 0.42, 7.0, X))  # 4 thigh R
    s.append(Seg(4, Vec3(0, -0.42, 0, 0), Y * -1, 0.4, 4.0, X))  # 5 shin R
    s.append(Seg(-1, Vec3(-0.1, -0.25, 0, 0), Y * -1, 0.42, 7.0, Z))  # 6 thigh L
    s.append(Seg(6, Vec3(0, -0.42, 0, 0), Y * -1, 0.4, 4.0, X))  # 7 shin L
    return s^


def _joint_world(segs: List[Seg], i: Int) -> Vec3:
    """Joint i's world position at build (all frames aligned at q = 0)."""
    var p = segs[i].pivot
    var k = segs[i].parent
    while k >= 0:
        p = p + segs[k].pivot
        k = segs[k].parent
    return START + p


def _tau(j: Int, t: Real) -> Real:
    return sin(2 * pi * (0.7 + 0.15 * Real(j)) * t + 0.9 * Real(j))


def maximal(segs: List[Seg], v0: Vec3, w0: Vec3) raises -> ContactScene6[QuatBody6]:
    var sc = ContactScene6[QuatBody6]()
    var t = sc.add(QuatBody6.at_rest(START, Inertia3.box(TORSO_M, TORSO_H[0], TORSO_H[1], TORSO_H[2])), TORSO_H, False)
    sc.set_can_sleep(t, False)
    sc.set_filter(t.index(), 1, 0)
    sc.set_velocity(t, v0, w0)
    for i in range(len(segs)):
        var sg = segs[i]
        var c = _joint_world(segs, i) + sg.com()
        var id = sc.add(QuatBody6.at_rest(c, sg.inertia()), sg.half(), False)
        sc.set_can_sleep(id, False)
        sc.set_filter(id.index(), 1, 0)
        sc.set_velocity(id, v0 + cross(w0, c - START), w0)
        var a = 0 if sg.parent < 0 else sg.parent + 1
        var pc = START if sg.parent < 0 else _joint_world(segs, sg.parent) + segs[sg.parent].com()
        var jw = _joint_world(segs, i)
        var j = sc.add_joint(Joint6.hinge(a, id.index(), jw - pc, sg.com() * -1, sg.axis))
        sc.set_collide_connected(j, False)
    return sc^


def reduced(segs: List[Seg], v0: Vec3, w0: Vec3) raises -> FloatingChain:
    var f = FloatingChain(TORSO_M, ZERO, Vec3(Inertia3.box(TORSO_M, TORSO_H[0], TORSO_H[1], TORSO_H[2]).ix, Inertia3.box(TORSO_M, TORSO_H[0], TORSO_H[1], TORSO_H[2]).iy, Inertia3.box(TORSO_M, TORSO_H[0], TORSO_H[1], TORSO_H[2]).iz, 0))
    for i in range(len(segs)):
        var sg = segs[i]
        var ib = sg.inertia()
        _ = f.add_link_to(sg.parent, ChainLink.revolute(sg.axis, sg.pivot, sg.com(), sg.mass, Vec3(ib.ix, ib.iy, ib.iz, 0)))
    f.base_pos = START
    f.base_v = v0  # body frame = world at the identity start
    f.base_w = w0
    return f^


def _total_mass(segs: List[Seg]) -> Real:
    var m = TORSO_M
    for i in range(len(segs)):
        m += segs[i].mass
    return m


def com_l_maximal(sc: ContactScene6[QuatBody6]) -> Tuple[Vec3, Vec3]:
    """Centre of mass and angular momentum about it."""
    var mt = Real(0)
    var c = ZERO
    var p = ZERO
    for i in range(len(sc.bset.bodies)):
        ref b = sc.bset.bodies[i]
        var m = 1.0 / b.inv_mass()
        mt += m
        c = c + b.position() * m
        p = p + b.linear_velocity() * m
    c = c * (1.0 / mt)
    var l = ZERO
    for i in range(len(sc.bset.bodies)):
        ref b = sc.bset.bodies[i]
        var m = 1.0 / b.inv_mass()
        l = l + b.angular_momentum() + cross(b.position() - c, b.linear_velocity() * m)
    return (c, l)


def com_l_reduced(mut f: FloatingChain, mt: Real) raises -> Tuple[Vec3, Vec3]:
    var pl = f.momentum(G)
    var poses = f.fk()
    var c = (f.base_pos + f.base_rot.rotate(f.base_com)) * f.base_mass
    for i in range(f.n()):
        var qt = poses[i].to_quat_translation()
        c = c + (qt[1] + qt[0].rotate(f.chain.links[i].com)) * f.chain.links[i].mass
    c = c * (1.0 / mt)
    # momentum() is about the world origin: shift to the centre of mass
    return (c, pl[1] - cross(c, pl[0]))


def _angle(a: Quat, b: Quat) -> Real:
    var d = abs(a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z)
    return 2 * acos(min(d, Real(1)))


struct Run(Copyable, Movable):
    var com_m: Real
    var com_r: Real
    var l_m: Real
    var l_r: Real
    var l_diff: Real
    var q_diff: Real
    var q_span: Real
    var rot: Real

    def __init__(out self):
        self.com_m = 0
        self.com_r = 0
        self.l_m = 0
        self.l_r = 0
        self.l_diff = 0
        self.q_diff = 0
        self.q_span = 0
        self.rot = 0


def run(v0: Vec3, w0: Vec3, amp: Real, frames: Int, cfg: SolverConfig, sub: Int) raises -> Run:
    """Throw both ragdolls and return the worst numbers over `frames`."""
    var segs = ragdoll()
    var mt = _total_mass(segs)
    var sc = maximal(segs, v0, w0)
    var fc = reduced(segs, v0, w0)
    var m0 = com_l_maximal(sc)
    var r0 = com_l_reduced(fc, mt)
    var vc0 = fc.momentum(G)[0] * (1.0 / mt)
    var lscale = length(m0[1]) + 1.0  # + 1 kg m^2/s so a still start is not divided by 0
    var hm = DT / Real(cfg.substeps)
    var hr = DT / Real(sub)
    var o = Run()
    var taus = List[Real]()
    for _ in range(len(segs)):
        taus.append(0)
    for k in range(frames):
        var t = Real(k) * DT
        for j in range(len(segs)):
            var tj = amp * _tau(j, t)
            taus[j] = tj
            var a = 0 if segs[j].parent < 0 else segs[j].parent + 1
            var ax = sc.bset.bodies[a].rotation().rotate(segs[j].axis)
            sc.add_torque(sc.bset.id_of(j + 1), ax * tj)
            sc.add_torque(sc.bset.id_of(a), ax * -tj)
        sc.step(DT, G, cfg)
        for _ in range(sub):
            fc.step(hr, taus, G)
        var tt = Real(k + 1) * DT
        # semi-implicit Euler puts the centre of mass at g (t^2 + t h) / 2 for substep h
        var want_m = m0[0] + vc0 * tt + G * (0.5 * (tt * tt + tt * hm))
        var want_r = r0[0] + vc0 * tt + G * (0.5 * (tt * tt + tt * hr))
        var mm = com_l_maximal(sc)
        var rr = com_l_reduced(fc, mt)
        o.com_m = max(o.com_m, length(mm[0] - want_m))
        o.com_r = max(o.com_r, length(rr[0] - want_r))
        o.l_m = max(o.l_m, length(mm[1] - m0[1]) / lscale)
        o.l_r = max(o.l_r, length(rr[1] - r0[1]) / lscale)
        o.l_diff = max(o.l_diff, length(mm[1] - rr[1]) / lscale)
        for j in range(len(segs)):
            o.q_diff = max(o.q_diff, abs(sc.joint_coordinate(j) - fc.chain.q[j]))
            o.q_span = max(o.q_span, abs(fc.chain.q[j]))
        o.rot = max(o.rot, _angle(sc.bset.bodies[0].rotation(), fc.base_rot))
    return o^


def main() raises:
    var s = Suite("floating_ragdoll")
    var v0 = Vec3(1.0, 4.0, 0.5, 0)
    var spin = Vec3(0.8, 2.0, -1.2, 0)
    # max_mass_ratio 0: see the module docstring (core #253)
    var cfg = SolverConfig()
    cfg.max_mass_ratio = 0

    # Measured on x86-64 and skylake (largest of the two; not printed, FMA
    # moves the last digits):
    #   A: CoM 2.2e-5 / 2.4e-5 m, L drift 2.7e-4 / 4.3e-4, L gap 4.6e-4,
    #      joint gap 0.055 rad (span 1.58), torso 0.0078 rad; 16 substeps 0.046
    #   B: CoM 1.8e-5 / 8.3e-4 m, L drift 6.1e-5 / 1.3e-4, L gap 1.1e-4,
    #      joint gap 0.057 rad (span 0.64), torso 0.016 rad
    #   C: CoM 2.0e-5 / 6.5e-3 m (reduced: first-order Euler at 1/2400 s),
    #      L drift 2.6e-3 / 1.3e-3, L gap 3.5e-3, joint gap 4.9 rad (chaotic)
    # Mutations: no reaction torque on the parent fails 4 checks; reduced
    # link inertia x 1.1 fails A's joint angles (0.099 rad) and B's L gap
    # (3.1e-3).
    # A: no spin, joints driven to ~1.6 rad
    var a = run(v0, ZERO, 0.2, FRAMES, cfg, SUB)
    s.check(a.q_span > 1.0, "A: the torques swing the joints past 1 rad")
    s.check(a.com_m < 1e-3 and a.com_r < 1e-3, "A: centre of mass on the parabola within 1 mm, both sides")
    s.check(a.l_m < 5e-3 and a.l_r < 5e-3, "A: angular momentum about the centre of mass within 0.5 %, both sides")
    s.check(a.l_diff < 5e-3, "A: maximal and reduced angular momentum agree within 0.5 %")
    s.check(a.q_diff < 0.08, "A: every joint angle agrees within 0.08 rad over 2 s")
    s.check(a.rot < 0.05, "A: torso orientation agrees within 0.05 rad")
    # convergence: the gap is the soft constraints' step error, not a model difference
    var cfg16 = cfg.copy()
    cfg16.substeps = 16
    var a16 = run(v0, ZERO, 0.2, FRAMES, cfg16, 4 * SUB)
    s.check(a16.q_diff < a.q_diff, "A: the joint-angle gap shrinks with 16 substeps")

    # B: slow tumble plus small drives
    var b = run(v0, spin * 0.2, 0.05, FRAMES, cfg, SUB)
    s.check(b.com_m < 1e-3 and b.com_r < 2e-3, "B: centre of mass on the parabola (1 mm maximal, 2 mm reduced)")
    s.check(b.l_m < 5e-3 and b.l_r < 5e-3, "B: angular momentum about the centre of mass within 0.5 %, both sides")
    s.check(b.l_diff < 2e-3, "B: maximal and reduced angular momentum agree within 0.2 %")
    s.check(b.q_diff < 0.1 and b.rot < 0.05, "B: joint angles within 0.1 rad, torso within 0.05 rad")

    # C: fast tumble, joints free: the limbs fling out by ~3 rad and the
    # angles diverge (chaotic), but the conserved quantities still agree
    var c = run(v0, spin, 0, FRAMES, cfg, SUB)
    s.check(c.q_span > 2.0, "C: the tumble flings the limbs past 2 rad")
    s.check(c.com_m < 1e-3 and c.com_r < 1e-2, "C: centre of mass on the parabola (1 mm maximal, 1 cm reduced)")
    s.check(c.l_m < 1e-2 and c.l_r < 1e-2, "C: angular momentum about the centre of mass within 1 %, both sides")
    s.check(c.l_diff < 1.5e-2, "C: maximal and reduced angular momentum agree within 1.5 %")
    s.finish()
