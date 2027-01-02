# tier: integration
from std.math import atan2, round, sqrt
from geometry.trig import cos
from harness.runner import Suite
from geometry.vec import Real, Vec3
from geometry.quat import Quat
from geometry.motor import Motor3
from physics.rigid6 import Inertia3, QuatBody6, ScrewBody6
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig
from collision.collider_set import CompoundSpec


def _len(v: Vec3) -> Float64:
    return Float64(sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]))


comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)


def _run_quat_stack(steps: Int) -> ContactScene6[QuatBody6]:
    var sc = ContactScene6[QuatBody6]()
    var ground_i = Inertia3.box(1, 10, 1, 10)
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -1, 0, 0), ground_i), Vec3(10, 1, 10, 0), True)
    var bi = Inertia3.box(2, 0.25, 0.25, 0.25)
    _ = sc.add(QuatBody6.at_rest(Vec3(0, 0.35, 0, 0), bi), Vec3(0.25, 0.25, 0.25, 0), False)
    _ = sc.add(QuatBody6.at_rest(Vec3(0, 0.95, 0, 0), bi), Vec3(0.25, 0.25, 0.25, 0), False)
    var cfg = SolverConfig()
    for _ in range(steps):
        sc.step(DT, G, cfg)
    return sc^


def _run_screw_stack(steps: Int) -> ContactScene6[ScrewBody6]:
    var sc = ContactScene6[ScrewBody6]()
    var ground_i = Inertia3.box(1, 10, 1, 10)
    _ = sc.add(ScrewBody6.at_rest(Vec3(0, -1, 0, 0), ground_i), Vec3(10, 1, 10, 0), True)
    var bi = Inertia3.box(2, 0.25, 0.25, 0.25)
    _ = sc.add(ScrewBody6.at_rest(Vec3(0, 0.35, 0, 0), bi), Vec3(0.25, 0.25, 0.25, 0), False)
    _ = sc.add(ScrewBody6.at_rest(Vec3(0, 0.95, 0, 0), bi), Vec3(0.25, 0.25, 0.25, 0), False)
    var cfg = SolverConfig()
    for _ in range(steps):
        sc.step(DT, G, cfg)
    return sc^


def _corners(h: Vec3, top: Real = 1) -> List[Real]:
    """The corners of a box, its upper face smaller by `top`."""
    var out = List[Real]()
    for sx in [-1, 1]:
        for sy in [-1, 1]:
            for sz in [-1, 1]:
                var k = Real(1) if sy < 0 else top
                out.append(h[0] * Real(sx) * k)
                out.append(h[1] * Real(sy))
                out.append(h[2] * Real(sz) * k)
    return out^


def _add_floor(mut sc: ContactScene6[QuatBody6], kind: String) raises:
    """A floor at y = 0."""
    var g = QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 5, 1, 5))
    if kind == "box":
        _ = sc.add(g^, Vec3(5, 1, 5, 0), True)
    elif kind == "hull":
        _ = sc.add_hull(g^, _corners(Vec3(5, 1, 5, 0), 0.9), True)
    elif kind == "mesh":
        _ = sc.add_trimesh(g^, [-5, 0, -5, 5, 0, -5, 5, 0, 5, -5, 0, 5], [0, 2, 1, 0, 3, 2])
    else:
        _ = sc.add_heightfield(g^, List[Real](length=81, fill=0), 9, 9, 1, -4, -4)


def _falls(kind: String, floor: String, h: Vec3, angle: Real, first: Bool = False) raises -> Bool:
    """A body of half size `h`, leaning by `angle` on its lower edge: does it
    fall over (or swing back up)? It may not sleep: near the balance a large
    one starts too slowly to stay awake. `first`: it is added before the floor."""
    var sc = ContactScene6[QuatBody6]()
    if not first:
        _add_floor(sc, floor)
    var q = Quat.from_axis_angle(Vec3(0, 0, 1, 0), -angle)
    var b = QuatBody6.at_rest(q.rotate(Vec3(-h[0], h[1], 0, 0)) + Vec3(0.13, 0, 0.07, 0), Inertia3.box(1, h[0], h[1], h[2]))
    b.q = q
    if kind == "box":
        _ = sc.add(b^, h, False)
    elif kind == "box hull":
        _ = sc.add_hull(b^, _corners(h), False)
    elif kind == "wedge":
        _ = sc.add_hull(b^, _corners(h, 0.6), False)
    elif kind == "compound":
        var parts = CompoundSpec()
        var part = Vec3(h[0], h[1] * 0.5, h[2], 0)
        parts.box(part, Vec3(0, h[1] * 0.5, 0, 0))
        parts.box(part, Vec3(0, -h[1] * 0.5, 0, 0))
        _ = sc.add_compound(b^, parts, 1000, False)
    else:
        _ = sc.add_cylinder(b^, h[0], h[1], False)
    if first:
        _add_floor(sc, floor)
    var me = 0 if first else 1
    sc.set_can_sleep(sc.bset.id_of(me), False)
    for _ in range(240):
        sc.step_soft(DT, G)
    return abs(sc.bset.bodies[me].q.rotate(Vec3(0, 1, 0, 0))[1]) < 0.7


def _test_tipping(mut s: Suite) raises:
    """A thin body falls over when its middle is past its lower edge, so at
    atan(half thickness / half height), whatever it is made of and whatever it
    stands on (#328). With boxes grown by 1 cm before the contact was computed
    a domino, 2 cm x 20 cm, stood up again from 10.3 degrees on a box and from
    14 on terrain; its size gives 5.7. Tried 0.1 degrees to either side."""
    comptime D: Real = 0.1 * 0.017453293
    for h in [
        Vec3(0.5, 1, 0.5, 0), Vec3(0.1, 0.5, 0.25, 0), Vec3(0.05, 0.25, 0.12, 0), Vec3(0.02, 0.1, 0.05, 0),
        Vec3(0.01, 0.1, 0.05, 0), Vec3(0.004, 0.024, 0.012, 0),
    ]:
        var a = atan2(h[0], h[1])
        s.check(
            _falls("box", "box", h, a + D) and not _falls("box", "box", h, a - D),
            "a box " + String(h[0]) + " x " + String(h[1]) + " falls over at the angle of its size",
        )
    var domino = Vec3(0.01, 0.1, 0.05, 0)
    for kind in ["box", "box hull", "wedge", "compound", "cylinder"]:
        # a cylinder is a prism of 16 sides: put on one of its lower corners it
        # falls sideways, over the side between that corner and the next
        var a = atan2(domino[0] * (cos(Real(0.19634954)) if kind == "cylinder" else 1), domino[1])
        for floor in ["box", "hull", "mesh", "height field"]:
            s.check(
                _falls(kind, floor, domino, a + D) and not _falls(kind, floor, domino, a - D),
                String(kind) + " as a domino on a " + String(floor) + ": falls over at the angle of its size",
            )
            if kind == "box" or kind == "box hull":
                s.check(
                    _falls(kind, floor, domino, a + D, True) and not _falls(kind, floor, domino, a - D, True),
                    String(kind) + " as a domino, added before the " + String(floor) + ": at the same angle",
                )


def _test_tilted_rest(mut s: Suite) raises:
    """A box coming down flat, on its edge or on its corner stops at the
    surface, whether it was added after the floor or before it."""
    var h = Vec3(0.1, 0.1, 0.1, 0)
    var edge = Quat.from_axis_angle(Vec3(0, 0, 1, 0), 0.78539816)
    var corner = (Quat.from_axis_angle(Vec3(1, 0, 0, 0), 0.6154797) * edge).normalized()
    for floor in ["box", "hull", "mesh", "height field"]:
        for kind in ["box", "box hull"]:
            for q in [Quat.identity(), edge, corner]:
                var pose = "flat" if q.w == 1 else ("on its corner" if q.x != 0 else "on its edge")
                for v in [Real(0.5), Real(5), Real(50)]:
                    var low = Real(0)
                    comptime for k in range(3):
                        var ax = Vec3(0, 0, 0, 0)
                        ax[k] = 0.1
                        low += abs(q.rotate(ax)[1])
                    # reaches the floor within the first step
                    var b = QuatBody6.at_rest(Vec3(0.13, low + v * DT * 0.7, 0.07, 0), Inertia3.box(1, 0.1, 0.1, 0.1))
                    b.q = q
                    b.vel = Vec3(0, -v, 0, 0)
                    for first in [False, True]:
                        var sc = ContactScene6[QuatBody6]()
                        if not first:
                            _add_floor(sc, floor)
                        if kind == "box":
                            _ = sc.add(b.copy(), h, False)
                        else:
                            _ = sc.add_hull(b.copy(), _corners(h), False)
                        if first:
                            _add_floor(sc, floor)
                        for _ in range(3):
                            sc.step_soft(DT, Vec3(0, 0, 0, 0))
                        ref e = sc.bset.bodies[0 if first else 1]
                        var bottom = e.position()[1]
                        comptime for k in range(3):
                            var ax = Vec3(0, 0, 0, 0)
                            ax[k] = 0.1
                            bottom -= abs(e.q.rotate(ax)[1])
                        # it may come back up a little: by up to 1 % of the speed
                        s.check(
                            bottom > -1e-3 and bottom < 1e-3 + v * DT * 0.03,
                            String(kind) + " " + pose + (", added before the " if first else " on a ") + String(floor) + " at "
                            + String(v) + " m/s: stops at the surface (" + String(Int(round(bottom * 1000))) + " mm)",
                        )


def main() raises:
    var s = Suite("solver6")

    # Representation parity of the effective-mass term (frame conversion).
    var q = Quat.from_axis_angle(Vec3(0, 1, 0, 0), 0.7)
    var ib = Inertia3.box(2, 0.2, 0.3, 0.5)
    var qb = QuatBody6(Vec3(1, 2, 3, 0), q, Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0), ib)
    var sb = ScrewBody6(
        Motor3.from_quat_translation(q, Vec3(1, 2, 3, 0)),
        ScrewBody6.at_rest(Vec3(0, 0, 0, 0), ib).vel,
        ib,
    )
    var r = Vec3(0.3, 0.1, -0.2, 0)
    var n = Vec3(0.6, 0.8, 0, 0)
    s.almost(
        Float64(qb.angular_factor(r, n)),
        Float64(sb.angular_factor(r, n)),
        "angular factor parity",
        1e-5,
    )

    # Box stack dropping on static ground (quat representation):
    # settles with box centres near 0.25 / 0.75 and stays put.
    var sq240 = _run_quat_stack(240)
    var sq300 = _run_quat_stack(300)
    var y1_240 = Float64(sq240.bset.bodies[1].position()[1])
    var y1_300 = Float64(sq300.bset.bodies[1].position()[1])
    var y2_300 = Float64(sq300.bset.bodies[2].position()[1])
    s.check(abs(y1_300 - y1_240) < 5e-3, "quat: bottom box settled")
    s.check(y1_300 > 0.22 and y1_300 < 0.26, "quat: bottom box rest height")
    s.check(y2_300 > 0.70 and y2_300 < 0.78, "quat: top box rest height")
    s.check(_len(sq300.bset.bodies[1].vel) < 0.25, "quat: bounded rest velocity")

    # Same scene on the screw/GA representation.
    var ss240 = _run_screw_stack(240)
    var ss300 = _run_screw_stack(300)
    var z1_240 = Float64(ss240.bset.bodies[1].position()[1])
    var z1_300 = Float64(ss300.bset.bodies[1].position()[1])
    var z2_300 = Float64(ss300.bset.bodies[2].position()[1])
    s.check(abs(z1_300 - z1_240) < 5e-3, "screw: bottom box settled")
    s.check(z1_300 > 0.22 and z1_300 < 0.26, "screw: bottom box rest height")
    s.check(z2_300 > 0.70 and z2_300 < 0.78, "screw: top box rest height")

    # Cross-representation parity: same rest heights (compare by action).
    s.check(abs(y1_300 - z1_300) < 5e-3, "stack parity: bottom box")
    s.check(abs(y2_300 - z2_300) < 5e-3, "stack parity: top box")

    # The two boxes still stand after 1000 steps: the one-shot impulse step
    # that this scene used to run left its place at step 430 (#248).
    var sq1000 = _run_quat_stack(1000)
    var ss1000 = _run_screw_stack(1000)
    for i in range(1, 3):
        var want = Float64(0.25 + 0.5 * Real(i - 1))
        s.check(abs(Float64(sq1000.bset.bodies[i].position()[1]) - want) < 0.01, "quat: box " + String(i) + " within 1 cm of its height after 1000 steps")
        s.check(abs(Float64(ss1000.bset.bodies[i].position()[1]) - want) < 0.01, "screw: box " + String(i) + " within 1 cm of its height after 1000 steps")

    # The impact leaves no growing rocking and no tilt.
    var probe = Vec3(0.25, 0.25, 0.25, 0)
    var tilt_q = sq300.bset.bodies[1].q.rotate(probe) - probe
    s.check(_len(tilt_q) < 0.02, "quat: bounded resting tilt")
    # (test_softstep6 has the tight rest-quality gates.)
    var w300 = _len(sq300.bset.bodies[1].omega)
    s.check(w300 < 0.01, "quat: resting omega bounded")

    # A beam laid across another one (#325). Each is 4 m long and turned 45
    # degrees about its length, so they touch edge on edge in one point, above
    # the upper beam's centre of mass axis: nothing turns it, and it stays
    # where it was put. With the contact point at the ends of the edges it
    # turned at 2.3 rad/s and fell past the lower one within half a second.
    var beams = ContactScene6[QuatBody6]()
    var on_edge = Quat.from_axis_angle(Vec3(1, 0, 0, 0), 0.78539816)
    var beam = Vec3(2, 0.1, 0.1, 0)
    var lower = QuatBody6.at_rest(Vec3(0, 0, 0, 0), Inertia3.box(1, 2, 0.1, 0.1))
    lower.q = on_edge
    var upper = QuatBody6.at_rest(Vec3(0, 0.2828427 + 0.05, 0, 0), Inertia3.box(1, 2, 0.1, 0.1))
    upper.q = (Quat.from_axis_angle(Vec3(0, 1, 0, 0), 1.57079633) * on_edge).normalized()
    _ = beams.add(lower^, beam, True)
    var top = beams.add(upper^, beam, False)
    beams.set_can_sleep(top, False)
    var fastest = Float64(0)
    for _ in range(60):
        beams.step_soft(DT, G)
        fastest = max(fastest, _len(beams.bset.bodies[1].omega_world()))
    s.almost(Float64(beams.bset.bodies[1].position()[1]), 0.2828, "crossed beams: the upper one rests on the lower one", 5e-3)
    s.check(fastest < 0.05, "crossed beams: the upper one does not turn")

    _test_tipping(s)
    _test_tilted_rest(s)
    s.finish()
