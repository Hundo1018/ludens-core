# tier: integration
"""Loads on soft bodies come to rest (#507).

A particle and the rigid body it meets share the way out by their inverse masses, and the body answers in the same
substep, through the rigid solve. Before, the particle went all the way and the body followed one substep late: a stack
of slabs on a soft cube shook until it fell.

  stacks    1 to 5 slabs, 0.5 to 2.5 times the cube's weight, from 6 starts each; a light slab at the bottom; slabs
            overhanging the cube; one tall column; 5 to 150 kg on a 1 kg plate on a stiff block
  shapes    a ball, a capsule and a hull, each three times the cube's weight
  between   a cube on a heavy box on the floor pushes it no deeper; one thrown at a plate before a wall does not push the
            plate into the wall
  momentum  a soft cube hits a free box: the total stays
  locks     a body that may not move or turn along an axis does not
"""
from geometry.vec import Real, Vec3, length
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
    var sb = SoftBody.box_lattice(at, v(0.3, 0.3, 0.3), 4, 2, 1e-4)
    sb.mu = 0.6
    return sb^


def box(at: Vec3, m: Real, h: Vec3) -> QuatBody6:
    return QuatBody6.at_rest(at, Inertia3.box(m, h[0], h[1], h[2]))


def scene() raises -> SCENE:
    """The floor (body 0) and a soft cube on it."""
    var sc = SCENE()
    _ = sc.add(box(v(0, -1, 0), 1, v(1, 1, 1)), v(30, 1, 30), True)
    _ = sc.add_soft(cube(v(0, 0.33, 0)))
    return sc^


def rests(mut sc: SCENE, most: Int = 600) -> Int:
    """The step in which the cube falls asleep, -1 if it does not."""
    for k in range(most):
        sc.step_soft(DT, G)
        if sc.softs[0].asleep:
            return k
    return -1


def stacks(mut s: Suite) raises:
    var h = v(0.25, 0.1, 0.25)
    for n in range(1, 6):
        var late = 0
        var fell = 0
        for off in range(6):
            var sc = scene()
            for k in range(n):
                _ = sc.add(box(v(Real(off) * 1e-4, 0.82 + 0.21 * Real(k), 0), 1, h), h, False)
            late += Int(rests(sc) < 0)
            fell += Int(sc.bset.bodies[n].pos[1] < 0.6 + 0.2 * Real(n) - 0.05)
        s.check(late == 0 and fell == 0, String(n) + " slabs on a soft cube: at rest within 10 s from 6 starts, none falls")
    for c in range(2):
        var wide = Real(0.25) if c == 0 else Real(0.35)
        var g = v(wide, 0.1, wide)
        var sc = scene()
        for k in range(4):
            _ = sc.add(box(v(0, 0.82 + 0.21 * Real(k), 0), Real(0.5) if k == 0 and c == 0 else Real(1), g), g, False)
        s.check(rests(sc) > 0 and sc.bset.bodies[4].pos[1] > 1.3, ["4 slabs, the lowest half as heavy", "4 slabs that overhang the cube"][c] + ": at rest within 10 s")
    var sc = scene()
    var tall = v(0.25, 0.415, 0.25)
    _ = sc.add(box(v(0, 1.135, 0), 4, tall), tall, False)
    s.check(rests(sc) > 0 and sc.bset.bodies[1].pos[1] > 1.05, "a column of 4 kg: at rest within 10 s")
    for m in [Real(5), Real(15), Real(50), Real(150)]:
        var low = Real(9)
        var side = Real(0)
        for gap in range(2):
            var sc = SCENE()
            _ = sc.add(box(v(0, -1, 0), 1, v(1, 1, 1)), v(30, 1, 30), True)
            _ = sc.add_soft(SoftBody.box_lattice(v(0, 0.35, 0), v(0.6, 0.3, 0.6), 6, 50, 1e-7))
            var y = Real(0.815) + Real(0.01) * Real(gap)  # overlapping the block by 4 mm, or 6 mm above it
            var p = v(0.5, 0.1, 0.5)
            _ = sc.add(box(v(0, y, 0), 1, p), p, False)
            var c = v(0.25, 0.25, 0.25)
            _ = sc.add(box(v(0, y + 0.355, 0), m, c), c, False)
            for _ in range(600):
                sc.step_soft(DT, G)
            low = min(low, sc.bset.bodies[2].pos[1])
            side = max(side, abs(sc.bset.bodies[2].pos[0]))
        s.check(low > 1.1 and side < 0.25, String(Int(m)) + " kg on a 1 kg plate on a stiff soft block: still on it after 10 s")


def shapes(mut s: Suite) raises:
    for c in range(3):
        var sc = scene()
        if c == 0:
            _ = sc.add_sphere(QuatBody6.at_rest(v(0.02, 0.95, 0.01), Inertia3.sphere(6, 0.25)), 0.25, False)
        elif c == 1:
            var cap = QuatBody6.at_rest(v(0, 1.05, 0), Inertia3.capsule(6, 0.15, 0.2))
            _ = sc.add_capsule(cap^, 0.15, 0.2, False)
        else:
            var pts = List[Real]()
            for k in range(8):
                pts.append(Real(0.25) if k & 1 else Real(-0.25))
                pts.append(Real(0.15) if k & 2 else Real(-0.15))
                pts.append(Real(0.25) if k & 4 else Real(-0.25))
            _ = sc.add_hull(box(v(0.01, 0.9, 0), 6, v(0.25, 0.15, 0.25)), pts^, False)
        var fast = Real(0)
        for k in range(1200):
            sc.step_soft(DT, G)
            if k >= 1140:
                fast = max(fast, sc.softs[0].max_speed())
        s.check(fast < 0.02, ["a ball", "a capsule", "a hull"][c] + " of 6 kg on (or off) the cube: it is still after 19 s")


def between(mut s: Suite) raises:
    var sc = SCENE()
    _ = sc.add(box(v(0, -1, 0), 1, v(1, 1, 1)), v(30, 1, 30), True)
    var h = v(0.4, 0.1, 0.4)
    _ = sc.add(box(v(0, 0.1, 0), 5, h), h, False)
    _ = sc.add_soft(cube(v(0.01, 0.56, 0)))
    var low = Real(9)
    for _ in range(600):
        sc.step_soft(DT, G)
        low = min(low, sc.bset.bodies[1].pos[1])
    s.check(low > 0.098 and sc.softs[0].asleep and abs(sc.softs[0].bottom_y() - 0.25) < 0.005, "a cube on a box on the floor: both rest, the box less than 2 mm deep")
    for sp in [Real(10), Real(30)]:
        var w = SCENE()
        _ = w.add(box(v(0, -1, 0), 1, v(1, 1, 1)), v(30, 1, 30), True)
        _ = w.add(box(v(1.05, 1, 0), 1, v(1, 1, 1)), v(0.05, 1, 3), True)
        var p = v(0.05, 0.2, 0.2)
        _ = w.add(box(v(0.9, 0.2, 0), 0.3, p), p, False)
        _ = w.add_soft(cube(v(0, 0.36, 0)))
        for i in range(len(w.softs[0].pts)):
            w.softs[0].pts[i].v = v(sp, 0, 0)
        var far = Real(0)
        for _ in range(120):
            w.step_soft(DT, G, ccd=True)
            far = max(far, w.bset.bodies[2].pos[0])
        s.check(far < 0.98, "thrown at " + String(Int(sp)) + " m/s at a plate before a wall: the plate goes less than 3 cm into the wall")


def momentum(mut s: Suite) raises:
    for m in [Real(0.1), Real(2), Real(50)]:
        var sc = SCENE()
        var h = v(0.2, 0.2, 0.2)
        _ = sc.add(box(v(0.6, 0.05, 0.03), m, h), h, False)
        var sb = cube(v(0, 0, 0))
        sb.damp = 1
        for i in range(len(sb.pts)):
            sb.pts[i].v = v(3, 0, 0)
        _ = sc.add_soft(sb^)
        var p0 = sc.softs[0].momentum()
        var worst = Real(0)
        for _ in range(90):
            sc.step_soft(DT, v(0, 0, 0))
            worst = max(worst, length(sc.softs[0].momentum() + sc.bset.bodies[0].vel * m - p0))
        s.check(worst < 2e-3 * length(p0) and sc.bset.bodies[0].vel[0] > 0.05, "a soft cube of 2 kg hits a free box of " + String(m) + " kg: momentum kept to 0.2 %")


def locks(mut s: Suite) raises:
    var sc = scene()
    var h = v(0.25, 0.1, 0.25)
    var b = sc.add(box(v(0, 0.78, 0), 4, h), h, False)
    sc.set_axis_locks(b, True, False, True, True, True, True)
    for _ in range(300):
        sc.step_soft(DT, G)
    ref q = sc.bset.bodies[b.index()]
    s.check(q.pos[0] == 0 and q.pos[2] == 0 and length(q.omega) == 0 and abs(q.pos[1] - 0.79) < 0.02, "a slab that may only go up and down stays where it is across, level, and rests on the cube")


def main() raises:
    var s = Suite("loads on soft bodies")
    stacks(s)
    shapes(s)
    between(s)
    momentum(s)
    locks(s)
    s.finish()
