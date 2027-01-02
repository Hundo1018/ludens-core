# tier: integration
"""A soft body on light boards on the floor (#515).

The floor's contact with a board far lighter than what lies on it is solved with a scaled mass (`max_mass_ratio`). The
weight of a soft body was not counted there: a 2 kg cube shook on a board of 0.1 kg and pressed one of 0.02 kg through
the floor.

  one       a board of 0.5, 0.1 and 0.02 kg, as box and as hull, from 4 starts each, 60 s
  two       the same on a second board: not pushed through and in place with the default 2 iterations, and at rest within
            10 s with 8
  free      a cube that hits a light board in the air: the total momentum stays
"""
from geometry.vec import Real, Vec3
from harness.runner import Suite
from physics.rigid6 import Inertia3, QuatBody6
from physics.softbody import SoftBody
from physics.solver6 import ContactScene6

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)
comptime SCENE = ContactScene6[QuatBody6]


def v(x: Real, y: Real, z: Real) -> Vec3:
    return Vec3(x, y, z, 0)


def cube(at: Vec3) raises -> SoftBody:
    """2 kg, 0.6 m, 5 particles a side."""
    var sb = SoftBody.box_lattice(at, v(0.3, 0.3, 0.3), 4, 2, 1e-4)
    sb.mu = 0.6
    return sb^


def board(mut sc: SCENE, y: Real, m: Real, h: Vec3, hull: Bool) raises:
    var b = QuatBody6.at_rest(v(0, y, 0), Inertia3.box(m, h[0], h[1], h[2]))
    if not hull:
        _ = sc.add(b^, h, False)
        return
    var pts = List[Real]()
    for k in range(8):
        pts.append(h[0] if k & 1 else -h[0])
        pts.append(h[1] if k & 2 else -h[1])
        pts.append(h[2] if k & 4 else -h[2])
    _ = sc.add_hull(b^, pts^, False)


def rest(mut s: Suite, boards: Int, hull: Bool, thick: Real, iters: Int) raises:
    var h = v(0.4, thick, 0.4)
    for m in [Real(0.5), Real(0.1), Real(0.02)]:
        var late = 0
        var through = 0
        var slid = 0
        for start in range(4):
            var sc = SCENE()
            _ = sc.add(QuatBody6.at_rest(v(0, -1, 0), Inertia3.box(1, 1, 1, 1)), v(30, 1, 30), True)
            for k in range(boards):
                board(sc, thick * Real(2 * k + 1), m, h, hull)
            _ = sc.add_soft(cube(v(0.01 * Real(start), 2 * thick * Real(boards) + 0.36, 0.005 * Real(start))))
            var asleep = -1
            var bad = False
            for k in range(3600):
                sc.step_soft(DT, G, iters=iters)
                if sc.softs[0].asleep and asleep < 0:
                    asleep = k
                # the particles' centres stay above the top board's top, and no board goes 5 mm into what is under it
                bad = bad or sc.softs[0].bottom_y() < sc.bset.bodies[boards].pos[1] + thick
                for b in range(boards):
                    var y = sc.bset.bodies[b + 1].pos[1]
                    var below = sc.bset.bodies[b].pos[1] + thick if b > 0 else Real(0)
                    bad = bad or y - thick < below - 0.005
            late += Int(asleep < 0 or asleep > 600)
            through += Int(bad)
            ref top = sc.bset.bodies[boards]
            slid += Int(max(abs(top.pos[0]), abs(top.pos[2])) > 0.03)
        s.check(
            (late == 0 or (boards > 1 and iters < 8)) and through == 0 and slid == 0,
            String(boards) + (" hull" if hull else " box") + " board(s) " + String(2 * thick) + " m thick of " + String(m)
            + " kg, " + String(iters) + " iterations: 60 s from 4 starts, in place" + ("" if boards > 1 and iters < 8 else ", at rest within 10 s"),
        )


def free(mut s: Suite) raises:
    for m in [Real(0.1), Real(0.02)]:
        var sc = SCENE()
        var h = v(0.05, 0.4, 0.4)
        var b = QuatBody6.at_rest(v(0.45, 0, 0), Inertia3.box(m, h[0], h[1], h[2]))
        _ = sc.add(b^, h, False)
        var sb = cube(v(0, 0, 0))
        sb.damp = 1
        for i in range(len(sb.pts)):
            sb.pts[i].v = v(3, 0, 0)
        _ = sc.add_soft(sb^)
        for _ in range(60):
            sc.step_soft(DT, v(0, 0, 0))
        var p = sc.bset.bodies[0].linear_velocity()[0] * m
        for q in sc.softs[0].pts:
            p += q.v[0] / q.w
        s.check(abs(p - 6) < 0.01 and sc.bset.bodies[0].linear_velocity()[0] > 2.9, "a cube at 3 m/s hits a board of " + String(m) + " kg in the air: the momentum stays 6 N s")


def main() raises:
    var s = Suite("soft_on_board")
    for hull in [False, True]:
        rest(s, 1, hull, 0.02, 2)
        rest(s, 1, hull, 0.05, 2)
        rest(s, 2, hull, 0.05, 2)
        rest(s, 2, hull, 0.05, 8)
    free(s)
    s.finish()
