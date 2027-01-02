# tier: integration
"""Joints of `World[D]` (ROADMAP 17.107 step 3): one joint code, D = 2 and 3.

Every section runs in both dimensions unless it says otherwise.

  1. Loads: 2 kg on a weld, 1 m from the joint, reads 2 g in force and
     2 g x 1 m in torque; a ball joint and a rod read the weight.
  2. Hinge: a bar falls on its -0.5 rad limit and stays; a motor reaches
     3 rad/s; a capped motor gives cap / I; the angle counts whole turns.
  3. Slider: a 2 Hz spring has a 0.5 s period; the bar slides freely, stops
     at its end, does not leave the axis or turn; a tilted axis works.
  4. Rope: slack it does nothing, taut it holds. A rod is stiff both ways.
  5. Wheel: a car body on two driven wheels rests on its springs and moves
     off by its motor.
  6. Free flight: a joined, spinning pair keeps momentum, spin and (within
     1 %) energy.
  7. Gates of `test_solver_gates` (2.1, 2.2): a chain of 30 with 10 kg at
     the end; both modes of the double pendulum.
  8. Energy: a chain of unequal limbs never gains any over 20 s.
  9. The same scene in 2D and in 3D held to the plane by axis locks agrees,
     up to the difference of the two rotation updates.
 10. A plank bridge under falling boxes, a wrecked bridge (joints break), a
     loop of joints that cannot all be met.
 11. Sleep: a hanging chain sleeps as one and wakes as one; a moving
     kinematic body keeps what it holds awake.
 12. Filter: joined bodies overlap in peace; with `collide` they push.
 13. Bad input raises; stale ids are refused; a removed joint lets go; NaN
     in a body does not stay in the joint.
 14. `MixedWorld`: joints in its worlds are solved the same; a joined entity
     keeps its dimension.
 15. Long sliders (#307): thrown pairs that reach an end up to 8 m from
     both bodies stay on the axis; so do bodies of 1 cm to 0.1 mm; a motor
     off the centre of a light body reaches its speed and keeps it.
 16. A motor (#424) or a spring with 2 to 2000 times the weight of the body it
     drives holds it at an end of the travel or of the angle, not past it.
"""

from std.math import sqrt, isfinite
from geometry.trig import sin, cos
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3
from geometry.quat import Quat
from physics2d.shape2d import Poly2, Rot2, PI
from physics2d.dim_math import VT, BT, RotT, vdot, vlen, unit_axis, rot_identity, rot_rotate, wedge
from physics2d.dim_mixed import MixedWorld, Plane3, EntityId, DimChange
from physics2d.dim_joint import AxisDrive, JointDef
from physics2d.dim_world import World, BodyId, JointId, Shape3, ShapeT
from physics2d.motion import Motion

comptime DT: Real = 1.0 / 60
comptime G: Real = 10


def vec[D: Int](x: Real, y: Real) -> VT[D]:
    var v = VT[D](0)
    v[0] = x
    v[1] = y
    return v


def turn[D: Int](a: Real) -> RotT[D]:
    """A turn by `a` in the x-y plane."""
    comptime if D == 2:
        return rebind[RotT[D]](Rot2.from_angle(a))
    else:
        return rebind[RotT[D]](Quat.from_axis_angle(Vec3(0, 0, 1, 0), a))


def spin[D: Int](w: Real) -> BT[D]:
    var b = BT[D](0)
    b[0 if D == 2 else 2] = w
    return b


def spin_of[D: Int](w: BT[D]) -> Real:
    return w[0 if D == 2 else 2]


def z_axis[D: Int]() -> VT[D]:
    comptime if D == 2:
        return unit_axis[D](0)  # not used in 2D
    else:
        return unit_axis[D](2)


def box[D: Int](hx: Real, hy: Real) -> ShapeT[D]:
    comptime if D == 2:
        return rebind[ShapeT[D]](Poly2.box(hx, hy))
    else:
        return rebind[ShapeT[D]](Shape3.box(hx, hy, hy))


def make[D: Int](g: Real = -G) -> World[D]:
    return World[D](vec[D](0, g))


def solid[D: Int](mut w: World[D], hx: Real, hy: Real, p: VT[D], mass: Real, inertia: Real, angle: Real = 0) raises -> BodyId:
    """A box body with the given mass and the same inertia about every axis;
    it never sleeps."""
    var i = BT[D](0)
    comptime for k in range(D * (D - 1) // 2):
        i[k] = inertia
    var id = w.add_body_mass(box[D](hx, hy), p, turn[D](angle), Motion.dynamic, mass, i)
    w.can_sleep[id.slot] = False
    return id


def post[D: Int](mut w: World[D], p: VT[D]) raises -> BodyId:
    return w.add_body(box[D](0.05, 0.05), p, rot_identity[D](), Motion.static)


def run[D: Int](mut w: World[D], ticks: Int):
    for _ in range(ticks):
        w.step(DT)


def near(a: Real, b: Real, tol: Real) -> Bool:
    return abs(a - b) <= tol


def energy[D: Int](w: World[D]) -> Float64:
    var e: Float64 = 0
    for i in range(len(w.alive)):
        if w.alive[i] and w.motion[i] == Motion.dynamic:
            e += w._kinetic(i) + Float64(w.mass[i]) * Float64(G) * Float64(w.c[i][1])
    return e


def loads[D: Int](mut s: Suite, d: String) raises:
    var w = make[D]()
    var p = post(w, vec[D](0, 0))
    var b = solid(w, 0.1, 0.1, vec[D](1, 0), 2, 0.1)
    var j = w.add_joint(p, b, JointDef[D].weld(vec[D](0, 0)))
    run(w, 240)
    var r = w.joint_reaction(j)
    s.check(near(r[0][1], 20, 0.4), d + "weld, 2 kg at 1 m: force " + String(r[0][1]) + " N (20)")
    s.check(near(spin_of[D](r[1]), 20, 0.4), d + "weld, 2 kg at 1 m: torque " + String(spin_of[D](r[1])) + " N m (20)")
    s.check(w.joint_error(j) < 0.002 and near(w.c[b.slot][1], 0, 0.01), d + "weld: the load is within 1 cm of level: " + String(w.c[b.slot][1]) + ", gap " + String(w.joint_error(j)))

    var w2 = make[D]()
    var p2 = post(w2, vec[D](0, 0))
    var b2 = solid(w2, 0.1, 0.1, vec[D](0, -1), 2, 0.1)
    var j2 = w2.add_joint(p2, b2, JointDef[D].ball(vec[D](0, 0)))
    var b3 = solid(w2, 0.1, 0.1, vec[D](0, -2), 3, 0.1)
    var j3 = w2.add_joint(b2, b3, JointDef[D].rod(vec[D](0, -1), vec[D](0, -2)))
    run(w2, 240)
    s.check(near(w2.joint_reaction(j2)[0][1], 50, 0.5), d + "ball joint over 5 kg reads 50 N: " + String(w2.joint_reaction(j2)[0][1]))
    s.check(near(w2.joint_reaction(j3)[0][1], 30, 0.3), d + "rod over 3 kg reads 30 N: " + String(w2.joint_reaction(j3)[0][1]))
    s.check(w2.joint_error(j3) < 0.001, d + "rod keeps its length within 1 mm: " + String(w2.joint_error(j3)))


def hinge[D: Int](mut s: Suite, d: String) raises:
    var w = make[D]()
    var p = post(w, vec[D](0, 0))
    var b = solid(w, 0.5, 0.05, vec[D](0.5, 0), 1, 0.1)
    var j = w.add_joint(p, b, JointDef[D].hinge(vec[D](0, 0), z_axis[D](), AxisDrive(-0.5, 0.5)))
    var lowest: Real = 0
    for _ in range(300):
        w.step(DT)
        lowest = min(lowest, w.joint_coordinates(j)[1])
    s.check(near(w.joint_coordinates(j)[1], -0.5, 0.02), d + "hinge rests at its -0.5 rad limit: " + String(w.joint_coordinates(j)[1]))
    s.check(lowest > -0.55, d + "hinge: past the limit by less than 0.05 rad: " + String(lowest))

    var m = make[D](0)
    var q = post(m, vec[D](0, 0))
    var wheel = solid(m, 0.3, 0.3, vec[D](0, 0), 1, 0.5)
    var k = m.add_joint(q, wheel, JointDef[D].hinge(vec[D](0, 0), z_axis[D](), AxisDrive(speed=3, max_force=100)))
    run(m, 600)
    s.check(near(spin_of[D](m.w[wheel.slot]), 3, 0.03), d + "motor reaches 3 rad/s: " + String(spin_of[D](m.w[wheel.slot])))
    s.check(near(m.joint_coordinates(k)[1], 30, 0.3), d + "the angle counts turns, 10 s at 3 rad/s: " + String(m.joint_coordinates(k)[1]))
    m.set_joint_drives(k, AxisDrive(), AxisDrive(speed=-100, max_force=0.1))
    run(m, 60)
    s.check(near(spin_of[D](m.w[wheel.slot]), 2.8, 0.01), d + "a motor capped at 0.1 N m takes 0.2 rad/s in 1 s: " + String(spin_of[D](m.w[wheel.slot])))

    # position motor: holds 1 rad against gravity's 5 N m
    var h = make[D]()
    var o = post(h, vec[D](0, 0))
    var arm = solid(h, 0.5, 0.05, vec[D](0.5, 0), 1, 0.1)
    var a = h.add_joint(o, arm, JointDef[D].hinge(vec[D](0, 0), z_axis[D](), AxisDrive(hertz=8, zeta=1, rest=1, max_spring=50)))
    run(h, 300)
    var sag = 5 * cos(Real(1)) / (0.1 * (2 * PI * 8) * (2 * PI * 8))
    s.check(near(h.joint_coordinates(a)[1], 1 - sag, 0.002), d + "position motor stops at the spring's balance " + String(1 - sag) + ": " + String(h.joint_coordinates(a)[1]))


def slider[D: Int](mut s: Suite, d: String) raises:
    var w = make[D](0)
    var p = post(w, vec[D](0, 0))
    var b = solid(w, 0.1, 0.1, vec[D](0.2, 0), 1, 0.1)
    var j = w.add_joint(p, b, JointDef[D].slider(vec[D](0, 0), vec[D](1, 0), AxisDrive(hertz=2, zeta=0, rest=0.2)))
    # joined with travel 0 at x = 0.2; the spring wants 0.2 more
    var first = -1
    var last = -1
    var n = 0
    var had: Real = -0.2
    var side: Real = 0
    for t in range(600):
        w.step(DT)
        var x = w.joint_coordinates(j)[0] - 0.2
        if had < 0 and x >= 0:
            if first < 0:
                first = t
            last = t
            n += 1
        had = x
        side = max(side, abs(w.c[b.slot][1]))
    var period = Real(last - first) * DT / Real(n - 1)
    s.check(near(period, 0.5, 0.025), d + "2 Hz spring: period " + String(period) + " s (0.5)")
    s.check(side < 1e-4, d + "slider: no sideways drift: " + String(side))

    for tilt in [Real(0), Real(0.5)]:
        var f = make[D]()
        var o = post(f, vec[D](0.3, 0.7))
        var c = solid(f, 0.2, 0.05, vec[D](0.8, 0.2), 1, 0.1, 0.3)
        var down = vec[D](sin(tilt), -cos(tilt))
        var k = f.add_joint(o, c, JointDef[D].slider(vec[D](0.3, 0.7), down, AxisDrive(hi=1)))
        run(f, 18)
        var got = f.joint_coordinates(k)[0]
        var want = Real(0.5) * G * cos(tilt) * 0.3 * 0.3
        var name = d + "slider, axis " + String(tilt) + " rad off: "
        s.check(near(got, want, 0.03), name + "slides freely " + String(got) + " (" + String(want) + ")")
        run(f, 200)
        var at = f.c[c.slot] - vec[D](0.8, 0.2) - down
        s.check(near(f.joint_coordinates(k)[0], 1, 0.005) and vlen[D](at) < 0.005, name + "stops at 1 m: " + String(vlen[D](at)) + " m off")
        var along = rot_rotate[D](f.q[c.slot], vec[D](1, 0))
        s.check(near(along[1], sin(Real(0.3)), 2e-3), name + "does not turn: " + String(along[1]))


def long_slider[D: Int](mut s: Suite, d: String) raises:
    for reach in [Real(0.5), Real(8)]:
        # the pair of the issue, then thrown ones
        var worst: Real = 0
        var turned: Real = 0
        var ended = 0
        for i in range(25):
            var w = make[D](-9.81)
            var u = Real(i)
            var a = solid(w, 0.2, 0.1, vec[D](0, 0), 0.08, 0.0013)
            var b = solid(w, 0.1, 0.25, vec[D](0.7, 0.3), 0.1, 0.0024)
            var way = vec[D](0.6, 0.8) if i == 0 else vec[D](cos(u), sin(u))
            var j = w.add_joint(a, b, JointDef[D].slider(vec[D](0.35, 0.15), way, AxisDrive(-reach, reach)))
            var about = spin[D](5) if i == 0 else spin[D](7 * sin(3 * u))
            w.set_velocity(a, vec[D](4, 6) if i == 0 else vec[D](6 * sin(2 * u), 6 * cos(5 * u)), about)
            w.set_velocity(b, vec[D](-3, 7) if i == 0 else vec[D](6 * cos(7 * u), 6 * sin(4 * u)), about * -1.5)
            var far: Real = 0
            for t in range(180):
                w.step(DT)
                far = max(far, abs(w.joint_coordinates(j)[0]))
                if t > 20:
                    worst = max(worst, w.joint_error(j))
                    turned = max(turned, w.joint_turn_error(j))
            ended += Int(far > 0.99 * reach)
        var name = d + "slider with ends " + String(reach) + " m away: "
        s.check(ended >= 8, name + String(ended) + " of 25 thrown pairs reach one")
        s.check(worst < 0.01, name + "off the axis by at most " + String(worst) + " m (0.01)")
        s.check(turned < 0.01, name + "turned by at most " + String(turned) + " rad (0.01)")

    # 1 cm, 1 mm and 0.1 mm boxes, 0 g: thrown across the axis they stay on it
    for size in [Real(1e-2), Real(1e-3), Real(1e-4)]:
        var w = make[D](0)
        var p = post(w, vec[D](0, 0))
        var b = solid(w, size, size, vec[D](0, 0), 1, 0.67 * size * size)
        var j = w.add_joint(p, b, JointDef[D].slider(vec[D](0, 0), vec[D](1, 0)))
        w.set_velocity(b, vec[D](1, 1), spin[D](0))
        run(w, 60)
        var err = w.joint_error(j)
        s.check(err < 1e-3 and near(w.v[b.slot][0], 1, 0.01), d + "slider of a " + String(size) + " m box: " + String(err) + " m off the axis")

    var w = make[D](0)
    var p = post(w, vec[D](0, 0))
    var b = solid(w, 0.1, 0.1, vec[D](0.4, 0.5), 0.05, 0.0005)
    var j = w.add_joint(p, b, JointDef[D].slider(vec[D](0, 0), vec[D](1, 0), AxisDrive(speed=3, max_force=40)))
    var low = Real.max
    var high: Real = 0
    for t in range(60):
        w.step(DT)
        if t >= 2:
            low = min(low, w.v[b.slot][0])
            high = max(high, w.v[b.slot][0])
    s.check(low > 2.97 and high < 3.03, d + "motor 0.5 m off the centre: " + String(low) + " to " + String(high) + " m/s (3)")
    s.check(w.joint_error(j) < 1e-3, d + "and stays on the axis: " + String(w.joint_error(j)))


def pressed_on_an_end[D: Int](mut s: Suite, d: String) raises:
    """40 N or N m against an end: the body stays there."""
    for sprung in range(2):
        for turns in range(2):
            var worst: Real = 0
            var least = Real.max
            for m in [Real(2), 0.2, 0.04, 0.002]:
                for back in [Real(1), -1]:
                    var w = make[D](-9.81)
                    var p = post(w, vec[D](0, 0))
                    var b = solid(w, 0.2, 0.2, vec[D](0, 0), m, 0.027 * m)
                    var drive = AxisDrive(-0.3, 0.3, speed=3 * back, max_force=40)
                    if sprung == 1:
                        drive = AxisDrive(-0.3, 0.3, hertz=20, rest=5 * back, max_spring=40)
                    var j = w.add_joint(p, b, JointDef[D].hinge(vec[D](0, 0), z_axis[D](), drive) if turns == 1 else JointDef[D].slider(vec[D](0, 0), vec[D](1, 0), drive))
                    run(w, 60)
                    for _ in range(60):
                        w.step(DT)
                        var c = w.joint_coordinates(j)
                        var at = (c[1] if turns == 1 else c[0]) * back
                        worst = max(worst, at - 0.3)
                        least = min(least, at)
            var name = d + ("spring" if sprung == 1 else "motor") + " that presses on an end of the " + ("angle" if turns == 1 else "travel")
            s.check(least > 0.299 and worst < 1e-3, name + ": " + String(worst) + " past it, " + String(0.3 - least) + " short of it")


def rope[D: Int](mut s: Suite, d: String) raises:
    var w = make[D]()
    var p = post(w, vec[D](0, 5))
    var b = solid(w, 0.1, 0.1, vec[D](0, 4.5), 1, 0.1)
    var j = w.add_joint(p, b, JointDef[D].rope(vec[D](0, 5), vec[D](0, 4.5), 2))
    var u = make[D]()
    var ub = solid(u, 0.1, 0.1, vec[D](0, 4.5), 1, 0.1)
    run(w, 30)
    run(u, 30)
    s.check(w.c[b.slot][1] == u.c[ub.slot][1], d + "a slack rope does nothing, bit for bit")
    run(w, 400)
    s.check(near(w.c[b.slot][1], 3, 0.01) and near(w.joint_reaction(j)[0][1], 10, 0.1), d + "rope: taut at 2 m, y = " + String(w.c[b.slot][1]))
    w.set_velocity(b, vec[D](0, 6), BT[D](0))
    var peak: Real = 0
    for _ in range(60):
        w.step(DT)
        peak = max(peak, w.c[b.slot][1])
    s.check(near(peak, 3 + 1.8, 0.06), d + "thrown up it rises 1.8 m: " + String(peak - 3))


def car[D: Int](mut s: Suite, d: String) raises:
    var w = make[D]()
    comptime if D == 2:
        _ = w.add_body(box[D](50, 0.5), vec[D](0, -0.5), rot_identity[D](), Motion.static)
    else:
        _ = w.add_body(rebind[ShapeT[D]](Shape3.box(50, 0.5, 5)), vec[D](0, -0.5), rot_identity[D](), Motion.static)
    var body = solid(w, 1, 0.2, vec[D](0, 0.8), 10, 3)
    var up = vec[D](0, 1)
    var js = List[JointId]()
    for x in [Real(-0.7), Real(0.7)]:
        comptime if D == 2:
            var wh = w.add_body(rebind[ShapeT[D]](Poly2.circle(Vec2(0, 0), 0.3)), vec[D](x, 0.35), rot_identity[D](), Motion.dynamic, 4)
            w.friction[wh.slot] = 1
            js.append(w.add_joint(body, wh, JointDef[D].wheel(vec[D](x, 0.35), up, travel=AxisDrive(-0.2, 0.2, hertz=4, zeta=0.7))))
        else:
            for z in [Real(-0.4), Real(0.4)]:
                var at = vec[D](x, 0.35)
                at[2] = z
                var wh = w.add_body(rebind[ShapeT[D]](Shape3.sphere(0.3)), at, rot_identity[D](), Motion.dynamic, 8)
                w.friction[wh.slot] = 1
                js.append(w.add_joint(body, wh, JointDef[D].wheel(at, up, z_axis[D](), travel=AxisDrive(-0.2, 0.2, hertz=4, zeta=0.7))))
    run(w, 240)
    var y0 = w.c[body.slot][1]
    var carried: Real = 0
    for k in range(len(js)):
        carried -= w.joint_reaction(js[k])[0][1]
    s.check(near(carried, 100, 2), d + "car: the wheels carry its 100 N: " + String(carried))
    s.check(near(w.c[body.slot][0], 0, 0.01), d + "car: stands still: " + String(w.c[body.slot][0]))
    for k in range(len(js)):
        w.set_joint_drives(js[k], AxisDrive(-0.2, 0.2, hertz=4, zeta=0.7), AxisDrive(speed=-10, max_force=20))
    run(w, 300)
    s.check(near(w.v[body.slot][0], 3, 0.1), d + "car: 10 rad/s on 0.3 m wheels drives at 3 m/s: " + String(w.v[body.slot][0]))
    s.check(near(w.c[body.slot][1], y0, 0.05), d + "car: keeps its height: " + String(w.c[body.slot][1] - y0))


def flight[D: Int](mut s: Suite, d: String) raises:
    for kind in range(4):
        var w = make[D](0)
        var a = solid(w, 0.4, 0.1, vec[D](-0.5, 0), 1, 0.2)
        var b = solid(w, 0.4, 0.1, vec[D](0.5, 0), 3, 0.4)
        var o = vec[D](0, 0)
        var name: String
        if kind == 0:
            _ = w.add_joint(a, b, JointDef[D].weld(o))
            name = "weld"
        elif kind == 1:
            _ = w.add_joint(a, b, JointDef[D].hinge(o, z_axis[D]()))
            name = "hinge"
        elif kind == 2:
            _ = w.add_joint(a, b, JointDef[D].slider(o, vec[D](1, 0), AxisDrive(-0.3, 0.3)))
            name = "slider"
        else:
            _ = w.add_joint(a, b, JointDef[D].rod(vec[D](-0.5, 0), vec[D](0.5, 0)))
            name = "rod"
        w.set_velocity(a, vec[D](1, -2), spin[D](2))
        w.set_velocity(b, vec[D](1, 1), spin[D](2))
        var p0 = w.v[a.slot] * 1 + w.v[b.slot] * 3
        w.step(DT)
        var e1 = w._kinetic(a.slot) + w._kinetic(b.slot)
        def turning(w: World[D], a: BodyId, b: BodyId) -> Real:
            return spin_of[D](
                wedge[D](w.c[a.slot], w.v[a.slot]) + wedge[D](w.c[b.slot], w.v[b.slot]) * 3 + w.w[a.slot] * 0.2 + w.w[b.slot] * 0.4
            )
        var l0 = Real(-0.5 * -2 + 0.5 * 1 * 3 + 2 * 0.2 + 2 * 0.4)
        run(w, 600)
        var p = w.v[a.slot] * 1 + w.v[b.slot] * 3
        s.check(vlen[D](p - p0) < 1e-4, d + name + " in flight keeps its momentum: " + String(vlen[D](p - p0)))
        s.check(near(turning(w, a, b), l0, 0.01 * l0), d + name + " in flight keeps its spin " + String(l0) + ": " + String(turning(w, a, b)))
        var e = w._kinetic(a.slot) + w._kinetic(b.slot)
        s.check(e <= e1 * 1.001, d + name + " in flight gains no energy: " + String(e / e1))


def gates[D: Int](mut s: Suite, d: String) raises:
    var w = make[D](-9.8)
    var prev = post(w, vec[D](0, 20))
    var js = List[JointId]()
    for i in range(30):
        var m = Real(10) if i == 29 else Real(1)
        var x = Real(0.25) + Real(0.5) * Real(i)
        var b = solid(w, 0.22, 0.04, vec[D](x, 20), m, m * (0.44 * 0.44 + 0.08 * 0.08) / 12)
        js.append(w.add_joint(prev, b, JointDef[D].ball(vec[D](x - 0.25, 20))))
        prev = b
    var worst: Real = 0
    for _ in range(600):
        w.step(DT)
        for k in range(len(js)):
            worst = max(worst, w.joint_error(js[k]))
    var end: Real = 0
    for k in range(len(js)):
        end = max(end, w.joint_error(js[k]))
    s.check(worst < 0.15, d + "chain of 30 with 10 kg at the end: gap under 15 cm through the swing: " + String(worst))
    s.check(end < 0.06, d + "chain of 30: gap under 6 cm after 10 s: " + String(end))

    for mode in [1, 2]:
        var p = make[D](-9.8)
        var root = post(p, vec[D](0, 3))
        var t1 = Real(0.05)
        var t2 = t1 * sqrt(Real(2)) * (Real(1) if mode == 1 else Real(-1))
        var at1 = vec[D](sin(t1), 3 - cos(t1))
        var at2 = at1 + vec[D](sin(t2), -cos(t2))
        var b1 = solid(p, 0.05, 0.05, at1, 1, 0.01)
        var b2 = solid(p, 0.05, 0.05, at2, 1, 0.01)
        _ = p.add_joint(root, b1, JointDef[D].rod(vec[D](0, 3), at1))
        _ = p.add_joint(b1, b2, JointDef[D].rod(at1, at2))
        var lam = Float64(9.8) * (2 - sqrt(Float64(2)) if mode == 1 else 2 + sqrt(Float64(2)))
        var want = 2 * 3.14159265358979 / sqrt(lam)
        var had = Float64(at1[0])
        var first = 0.0
        var last = 0.0
        var n = 0
        for t in range(1800):
            p.step(DT)
            var x = Float64(p.c[b1.slot][0])
            if had < 0 and x >= 0:
                var when = (Float64(t) + had / (had - x)) / 60
                if n == 0:
                    first = when
                last = when
                n += 1
            had = x
        var period = (last - first) / Float64(n - 1)
        s.check(n >= 10 and abs(period / want - 1) < 0.01, d + "double pendulum mode " + String(mode) + ": period / analytic = " + String(period / want))


def conserve[D: Int](mut s: Suite, d: String) raises:
    var w = make[D]()
    var prev = post(w, vec[D](0, 0))
    var x: Real = 0
    for i in range(6):
        var m = Real(4) if i % 2 == 0 else Real(0.5)
        var half = Real(0.3) if i % 3 == 0 else Real(0.15)
        var b = solid(w, half, 0.05, vec[D](x + half, 0), m, m * half * half / 3)
        _ = w.add_joint(prev, b, JointDef[D].hinge(vec[D](x, 0), z_axis[D]()))
        x += 2 * half
        prev = b
    var scale = Float64(13.5) * Float64(G) * Float64(x)
    var top = energy(w)
    var start = top
    var high: Float64 = -1e30
    for _ in range(1200):
        w.step(DT)
        high = max(high, energy(w))
    s.check(high < start + 1e-3 * scale, d + "limb chain, 20 s: energy never above its start: " + String((high - start) / scale))


def plane_gap(substeps: Int) raises -> Tuple[Real, Real]:
    """How far a 5-link chain in 2D and the same in 3D held to the plane come
    apart in 1 s, and how far the 3D one leaves the plane."""
    var a = make[2]()
    var b = make[3]()
    a.substeps = substeps
    b.substeps = substeps
    var pa = post(a, vec[2](0, 0))
    var pb = post(b, vec[3](0, 0))
    var la = List[BodyId]()
    var lb = List[BodyId]()
    for i in range(5):
        var x = Real(0.4) * Real(i) + 0.2
        la.append(solid(a, 0.18, 0.05, vec[2](x, 0), 1, 0.02))
        lb.append(solid(b, 0.18, 0.05, vec[3](x, 0), 1, 0.02))
        b.set_axis_locks(lb[i], Vec3(0, 0, 1, 0), Vec3(1, 1, 0, 0))
        var qa = pa if i == 0 else la[i - 1]
        var qb = pb if i == 0 else lb[i - 1]
        var at = Real(0.4) * Real(i)
        var lim = AxisDrive(-1, 1)
        if i == 2:
            _ = a.add_joint(qa, la[i], JointDef[2].slider(vec[2](at, 0), vec[2](1, 0), AxisDrive(-0.1, 0.1)))
            _ = b.add_joint(qb, lb[i], JointDef[3].slider(vec[3](at, 0), vec[3](1, 0), AxisDrive(-0.1, 0.1)))
        else:
            _ = a.add_joint(qa, la[i], JointDef[2].hinge(vec[2](at, 0), angle=lim))
            _ = b.add_joint(qb, lb[i], JointDef[3].hinge(vec[3](at, 0), vec[3](0, 0) + unit_axis[3](2), lim))
    var worst: Real = 0
    var off: Real = 0
    for _ in range(60):
        a.step(DT)
        b.step(DT)
        for i in range(5):
            var p = a.c[la[i].slot]
            var q = b.c[lb[i].slot]
            worst = max(worst, max(abs(p[0] - q[0]), abs(p[1] - q[1])))
            off = max(off, abs(q[2]))
    return (worst, off)


def same_plane(mut s: Suite) raises:
    # `rot_integrate` turns by atan(x) in 2D and 2 atan(x / 2) in 3D for a
    # substep's angle x: apart by x^3 / 4, so a quarter at twice the substeps
    var four = plane_gap(4)
    var eight = plane_gap(8)
    s.check(four[0] < 1e-3, "the same chain in 2D and in 3D held to the plane: apart by " + String(four[0]) + " m in 1 s")
    s.check(eight[0] < 0.4 * four[0], "8 substeps: " + String(eight[0]) + " m, the rotation update's error")
    s.check(four[1] == 0 and eight[1] == 0, "and never leaves the plane: " + String(four[1]))


def bridge[D: Int](mut s: Suite, d: String, limit: Real) raises -> Int:
    """20 planks between two posts, 10 boxes dropped on them."""
    var w = make[D]()
    var prev = post(w, vec[D](-5.25, 0))
    var js = List[JointId]()
    for i in range(20):
        var x = Real(-4.75) + Real(0.5) * Real(i)
        var b = w.add_body(box[D](0.24, Real(0.1) if D == 2 else Real(0.24)), vec[D](x, 0), rot_identity[D](), Motion.dynamic, Real(5) if D == 2 else Real(2))
        var def_ = JointDef[D].hinge(vec[D](x - 0.25, 0), z_axis[D]())
        def_.break_force = limit
        js.append(w.add_joint(prev, b, def_))
        prev = b
    var far = post(w, vec[D](5.25, 0))
    var end = JointDef[D].hinge(vec[D](5, 0), z_axis[D]())
    end.break_force = limit
    js.append(w.add_joint(prev, far, end))
    for i in range(10):
        var bx = w.add_body(box[D](0.2, 0.2), vec[D](Real(-2.5) + Real(0.5) * Real(i), 2 + Real(i % 3)), rot_identity[D](), Motion.dynamic, 2)
        _ = bx
    var worst: Real = 0
    var broke = 0
    var bad = 0
    for _ in range(600):
        w.step(DT)
        broke += len(w.broken_joints)
        for k in range(len(js)):
            if w.joint_is_valid(js[k]):
                worst = max(worst, w.joint_error(js[k]))
        for i in range(len(w.alive)):
            if not isfinite(w.c[i][1]):
                bad += 1
    s.eqi(bad, 0, d + "bridge: all finite")
    if limit == Real.max:
        s.check(worst < 0.05, d + "bridge of 20 planks under 10 falling boxes: gap under 5 cm: " + String(worst))
    return broke


def loop[D: Int](mut s: Suite, d: String) raises:
    var w = make[D]()
    var p = post(w, vec[D](0, 0))
    var b = solid(w, 0.5, 0.1, vec[D](0.5, 0), 1, 0.1)
    _ = w.add_joint(p, b, JointDef[D].ball(vec[D](0, 0)))
    var far = post(w, vec[D](1, 0))
    _ = w.add_joint(b, far, JointDef[D].ball(vec[D](1, 0)))
    var wall = post(w, vec[D](3, 0))
    _ = w.add_joint(b, wall, JointDef[D].rope(vec[D](1, 0), vec[D](3, 0), 1))  # wants 1 m, there are 2
    run(w, 600)
    var fast: Real = vlen[D](w.v[b.slot])
    s.check(isfinite(fast) and fast < 0.05, d + "joints that cannot all be met: at rest, " + String(fast) + " m/s")
    s.check(vlen[D](w.c[b.slot] - vec[D](0.5, 0)) < 1.1, d + "and between them: " + String(w.c[b.slot][0]))


def sleep[D: Int](mut s: Suite, d: String) raises:
    var w = make[D]()
    var prev = post(w, vec[D](0, 10))
    var ids = List[BodyId]()
    for i in range(6):
        var b = w.add_body(box[D](0.05, 0.2), vec[D](0, 9.75 - Real(0.5) * Real(i)), rot_identity[D](), Motion.dynamic, 5)
        _ = w.add_joint(prev, b, JointDef[D].ball(vec[D](0, 10 - Real(0.5) * Real(i))))
        ids.append(b)
        prev = b
    run(w, 300)
    s.eqi(w.awake_count(), 0, d + "a hanging chain sleeps")
    var y = w.c[ids[5].slot][1]
    run(w, 60)
    s.check(w.c[ids[5].slot][1] == y, d + "asleep it does not move")
    w._wake(ids[5].slot)
    w.set_velocity(ids[5], vec[D](3, 0), BT[D](0))
    w.step(DT)
    s.eqi(w.awake_count(), 6, d + "pushed at one end, all of it wakes")
    run(w, 5)
    s.check(vlen[D](w.v[ids[0].slot]) > 0.001, d + "and the other end moves: " + String(vlen[D](w.v[ids[0].slot])))

    var k = make[D]()
    var lift = k.add_body(box[D](0.1, 0.1), vec[D](0, 5), rot_identity[D](), Motion.kinematic)
    var load = k.add_body(box[D](0.1, 0.1), vec[D](0, 4), rot_identity[D](), Motion.dynamic)
    _ = k.add_joint(lift, load, JointDef[D].rope(vec[D](0, 5), vec[D](0, 4), 1))
    run(k, 240)
    s.eqi(k.awake_count(), 0, d + "a load on a still lift sleeps")
    k.set_velocity(lift, vec[D](0, 0.02), BT[D](0))
    run(k, 300)
    s.check(near(k.c[load.slot][1], 4.1, 0.005), d + "a lift at 2 cm/s takes it along: " + String(k.c[load.slot][1]))


def filter[D: Int](mut s: Suite, d: String) raises:
    for touch in [False, True]:
        var w = make[D](0)
        var a = solid(w, 0.5, 0.5, vec[D](0, 0), 1, 0.2)
        var b = solid(w, 0.5, 0.5, vec[D](0.6, 0), 1, 0.2)
        var def_ = JointDef[D].weld(vec[D](0.3, 0))
        def_.collide = touch
        var j = w.add_joint(a, b, def_)
        run(w, 60)
        var moved = abs(w.c[b.slot][0] - 0.6) + abs(w.c[a.slot][0])
        if touch:
            s.check(moved > 0.01, d + "`collide`: overlapping welded boxes push: " + String(moved))
        else:
            s.check(moved == 0, d + "welded boxes overlap in peace")
            w.remove_joint(j)
            run(w, 60)
            s.check(w.c[b.slot][0] - w.c[a.slot][0] > 0.9, d + "without the joint they part: " + String(w.c[b.slot][0] - w.c[a.slot][0]))


def refusals[D: Int](mut s: Suite, d: String) raises:
    var w = make[D]()
    var p = post(w, vec[D](0, 0))
    var p2 = post(w, vec[D](1, 0))
    var b = solid(w, 0.1, 0.1, vec[D](0, -1), 1, 0.1)
    var o = vec[D](0, 0)
    var raised = 0
    var bad = List[JointDef[D]]()
    bad.append(JointDef[D].slider(o, VT[D](0)))
    bad.append(JointDef[D].slider(o, vec[D](1, 0), AxisDrive(1, -1)))
    bad.append(JointDef[D].hinge(vec[D](Real(0) / Real(0), 0)))
    bad.append(JointDef[D].rope(o, o, -1))
    bad.append(JointDef[D].rod(o, o))
    var on_weld = JointDef[D].weld(o)
    on_weld.angle = AxisDrive(speed=1, max_force=1)
    bad.append(on_weld^)
    var weak = JointDef[D].weld(o)
    weak.break_force = 0
    bad.append(weak^)
    for k in range(len(bad)):
        try:
            _ = w.add_joint(p, b, bad[k])
        except:
            raised += 1
    s.eqi(raised, len(bad), d + "every bad definition raises")
    raised = 0
    try:
        _ = w.add_joint(b, b, JointDef[D].weld(o))
    except:
        raised += 1
    try:
        _ = w.add_joint(p, p2, JointDef[D].weld(o))
    except:
        raised += 1
    var j = w.add_joint(p, b, JointDef[D].ball(o))
    try:
        w.remove_body(b)
    except:
        raised += 1
    s.eqi(raised, 3, d + "joined to itself, two static bodies, removing a joined body: all raise")
    run(w, 10)
    w.v[b.slot] = VT[D](Real(0) / Real(0))
    run(w, 5)
    s.check(isfinite(w.c[b.slot][1]) and isfinite(w.v[b.slot][1]), d + "NaN in a joined body is put right")
    run(w, 120)
    s.check(w.joint_error(j) < 0.01, d + "and the joint holds again: " + String(w.joint_error(j)))
    w.remove_joint(j)
    s.check(not w.joint_is_valid(j), d + "a removed joint's id is not valid")
    var j2 = w.add_joint(p, b, JointDef[D].ball(o))
    s.check(j2.slot == j.slot and not w.joint_is_valid(j) and w.joint_is_valid(j2), d + "nor when its slot is used again")
    w.remove_joint(j2)
    var y = w.c[b.slot][1]
    run(w, 60)
    s.check(w.c[b.slot][1] < y - 3, d + "let go, the body falls")
    w.remove_body(b)


def both[D: Int](mut s: Suite, d: String) raises:
    loads[D](s, d)
    hinge[D](s, d)
    slider[D](s, d)
    long_slider[D](s, d)
    pressed_on_an_end[D](s, d)
    rope[D](s, d)
    car[D](s, d)
    flight[D](s, d)
    gates[D](s, d)
    conserve[D](s, d)
    _ = bridge[D](s, d, Real.max)
    var broke = bridge[D](s, d + "weak ", 60)
    s.check(broke > 0, d + "a weak bridge breaks: " + String(broke) + " joints")
    loop[D](s, d)
    sleep[D](s, d)
    filter[D](s, d)
    refusals[D](s, d)


def mixed(mut s: Suite) raises:
    """Joints in the worlds of a `MixedWorld`: solved as in `World`, and an
    entity that has one keeps its dimension."""
    var m = MixedWorld(Vec3(0, -G, 0, 0))
    var alone = make[3]()
    var ids = List[EntityId]()
    var ones = List[BodyId]()
    for i in range(3):
        var p = Vec3(Real(i) * 0.6, 4, 3, 0)
        var kind = Motion.static if i == 0 else Motion.dynamic
        ids.append(m.add_3d(Shape3.box(0.25, 0.1, 0.1), p, Quat.identity(), kind))
        ones.append(alone.add_body(Shape3.box(0.25, 0.1, 0.1), p, Quat.identity(), kind))
    var js = List[JointId]()
    for i in range(2):
        var at = JointDef[3].ball(Vec3(Real(i) * 0.6 + 0.3, 4, 3, 0))
        js.append(m.w3.add_joint(m.entities[ids[i].index].body, m.entities[ids[i + 1].index].body, at))
        _ = alone.add_joint(ones[i], ones[i + 1], at)
    for _ in range(120):
        m.step(DT)
        alone.step(DT)
    s.check(m.w3.hash() == alone.hash(), "mixed: joined 3D bodies move as in a world of their own, bit for bit")
    s.check(m.lower(ids[2]) == DimChange.refused_joints, "mixed: a joined entity is not lowered")
    m.w3.remove_joint(js[1])
    s.check(m.lower(ids[2]) == DimChange.ok, "mixed: without the joint it is")
    var other = m.add_2d(Poly2.box(0.2, 0.2), Vec2(5, 5), Rot2.identity(), Motion.dynamic)
    var a = m.entities[ids[2].index].body
    var at = m.w2s[0].c[a.slot]
    var j = m.w2s[0].add_joint(a, m.entities[other.index].body, JointDef[2].rod(at, Vec2(5, 5)))
    for _ in range(60):
        m.step(DT)
    s.check(m.w2s[0].joint_error(j) < 0.01, "mixed: a rod on the plane holds: " + String(m.w2s[0].joint_error(j)))
    s.check(m.raise_up(ids[2]) == DimChange.refused_joints, "mixed: joined on the plane it is not raised")
    var turned = Plane3.from_view(Vec3(0, 0, 0, 0), Vec3(0.8, 0, 0.6, 0), Vec3(0, 1, 0, 0))
    s.check(m.move_plane(0, turned) == DimChange.refused_joints, "mixed: nor does the plane turn under it")


def main() raises:
    var s = Suite("dim_joint")
    both[2](s, "2D: ")
    both[3](s, "3D: ")
    same_plane(s)
    mixed(s)
    s.finish()
