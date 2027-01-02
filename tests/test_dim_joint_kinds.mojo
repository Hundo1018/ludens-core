# tier: integration
"""The other joints of `World[D]` (ROADMAP 17.107 step 3): gear, pulley,
cone and twist, universal, and the joint set axis by axis. The bounds are
those of `test_joint_kinds`, `test_joints_ext` and `test_joint_d6`; what
exists in 2D runs in both dimensions.
"""

from std.math import sqrt, isfinite
from geometry.trig import sin, cos
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3, dot, cross
from geometry.quat import Quat
from physics2d.shape2d import Poly2, Rot2, PI
from physics2d.dim_math import VT, BT, RotT, vdot, vlen, unit_axis, rot_identity, rot_rotate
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


def solid[D: Int](mut w: World[D], hx: Real, hy: Real, p: VT[D], mass: Real, inertia: Real, angle: Real = 0) raises -> BodyId:
    var i = BT[D](0)
    comptime for k in range(D * (D - 1) // 2):
        i[k] = inertia
    var s: ShapeT[D]
    comptime if D == 2:
        s = rebind[ShapeT[D]](Poly2.box(hx, hy))
    else:
        s = rebind[ShapeT[D]](Shape3.box(hx, hy, hy))
    var id = w.add_body_mass(s, p, turn[D](angle), Motion.dynamic, mass, i)
    w.can_sleep[id.slot] = False
    return id


def post[D: Int](mut w: World[D], p: VT[D]) raises -> BodyId:
    comptime if D == 2:
        return w.add_body(rebind[ShapeT[D]](Poly2.box(0.05, 0.05)), p, rot_identity[D](), Motion.static)
    else:
        return w.add_body(rebind[ShapeT[D]](Shape3.box(0.05, 0.05, 0.05)), p, rot_identity[D](), Motion.static)


def run[D: Int](mut w: World[D], ticks: Int):
    for _ in range(ticks):
        w.step(DT)


def gear[D: Int](mut s: Suite, d: String) raises:
    for belt in range(2):
        var ratio = Real(2) if belt == 0 else Real(-1.5)
        var w = World[D](VT[D](0))
        var g = post(w, vec[D](0, -5))
        var a = solid(w, 0.5, 0.5, vec[D](0, 0), 1, 1.0 / 6)
        var b = solid(w, 0.3, 0.3, vec[D](3, 0), 2, 0.12)
        _ = w.add_joint(g, a, JointDef[D].hinge(vec[D](0, 0), z_axis[D]()))
        _ = w.add_joint(g, b, JointDef[D].hinge(vec[D](3, 0), z_axis[D]()))
        var j = w.add_joint(a, b, JointDef[D].gear(ratio, z_axis[D](), z_axis[D]()))
        for _ in range(60):
            w.torque[a.slot] = spin[D](1)
            w.step(DT)
        var wa = spin_of[D](w.w[a.slot])
        var wb = spin_of[D](w.w[b.slot])
        var want = 1 / (Real(1) / 6 + ratio * ratio * 0.12)
        s.check(abs(wb / wa + ratio) < 1e-3, d + "gear " + String(ratio) + ": b turns -ratio times as fast: " + String(wb / wa))
        s.check(abs(wa / want - 1) < 0.01, d + "gear: the torque turns both: " + String(wa) + " for " + String(want))
        # 10 s with a load that jerks at b: the teeth stay in step, give by a
        # fraction of a degree under it and come back
        var give: Real = 0
        for t in range(600):
            w.torque[a.slot] = spin[D](2 * sin(Real(t) * 0.05))
            w.torque[b.slot] = spin[D](Real(5) if t % 40 < 5 else Real(0))
            w.step(DT)
            give = max(give, abs(w.joint_coordinates(j)[1]))
        s.check(give < 0.01, d + "gear: gives under a load of 5 N m by: " + String(give))
        run(w, 60)
        # at 17 rad/s the first-order turn of a substep falls short by a third of
        # its cube; taking that back all the time leaves a small constant lag
        s.check(abs(w.joint_coordinates(j)[1]) < 5e-3, d + "gear: in step at speed: " + String(w.joint_coordinates(j)[1]))
        w.set_velocity(a, VT[D](0), BT[D](0))
        w.set_velocity(b, VT[D](0), BT[D](0))
        run(w, 60)
        s.check(abs(w.joint_coordinates(j)[1]) < 1e-4, d + "gear: and exactly when stopped: " + String(w.joint_coordinates(j)[1]))
        w.set_joint_drives(j, AxisDrive(), AxisDrive())
        wa = spin_of[D](w.w[a.slot])
        for _ in range(60):
            w.torque[b.slot] = spin[D](1)
            w.step(DT)
        s.check(abs(spin_of[D](w.w[a.slot]) - wa) < 1e-3, d + "gear: taken out, b turns alone")


def pulley[D: Int](mut s: Suite, d: String) raises:
    var ga = vec[D](0, 5)
    var gb = vec[D](2, 5)
    var w = World[D](vec[D](0, -G))
    var a = solid(w, 0.1, 0.1, vec[D](0, 2), 1, 0.01)
    var b = solid(w, 0.1, 0.1, vec[D](2, 2), 3, 0.03)
    _ = w.add_joint(a, b, JointDef[D].pulley(vec[D](0, 2), vec[D](2, 2), ga, gb, 6))
    run(w, 30)
    var va = w.v[a.slot][1]
    s.check(abs(va / 0.5 - 0.5 * G) < 0.05, d + "pulley: 1 kg against 3 kg rises with g / 2: " + String(va / 0.5))
    s.check(abs(va + w.v[b.slot][1]) < 1e-3, d + "pulley: as fast as the other sinks")

    var t = World[D](vec[D](0, -G))
    a = solid(t, 0.1, 0.1, vec[D](0, 2), 1, 0.01)
    b = solid(t, 0.1, 0.1, vec[D](2, 3.5), 2, 0.02)
    var j = t.add_joint(a, b, JointDef[D].pulley(vec[D](0, 2), vec[D](2, 3.5), ga, gb, 6, 2))
    run(t, 120)
    s.check(abs(t.c[a.slot][1] - 2) < 0.01, d + "pulley: ratio 2 holds 2 kg with 1 kg: " + String(t.c[a.slot][1] - 2))
    s.check(abs(t.joint_reaction(j)[0][1] - 2 * G) < 0.1, d + "pulley: and carries its weight: " + String(t.joint_reaction(j)[0][1]))
    # a winch: the rope is drawn in at 0.5 m/s
    t.set_joint_drives(j, AxisDrive(speed=-0.5, max_force=200), AxisDrive())
    var y = t.c[a.slot][1] + 2 * t.c[b.slot][1]
    run(t, 60)
    s.check(abs(t.c[a.slot][1] + 2 * t.c[b.slot][1] - y - 0.5) < 0.02, d + "pulley: a motor draws the rope in")

    var l = World[D](vec[D](0, -G))
    a = solid(l, 0.1, 0.1, vec[D](0, 2), 1, 0.01)
    b = post(l, vec[D](2, 2))
    _ = l.add_joint(a, b, JointDef[D].pulley(vec[D](0, 2), vec[D](2, 2), ga, gb, 20))
    l.v[a.slot] = vec[D](0, 4)
    var peak: Real = 0
    for _ in range(60):
        l.step(DT)
        peak = max(peak, l.c[a.slot][1])
    s.check(abs(peak - 2.8) < 0.05, d + "pulley: slack it does not pull: " + String(peak))


def axes[D: Int](mut s: Suite, d: String) raises:
    """The joint that is set axis by axis."""
    var free = AxisDrive()
    var o = VT[D](0)
    var x = vec[D](1, 0)
    # all held is a weld, one turn free a hinge, one way free a slider: bit for bit
    for k in range(3):
        var h = List[UInt64]()
        for form in range(2):
            var w = World[D](vec[D](3, -G))
            var p = post(w, o)
            var b = solid(w, 0.5, 0.05, vec[D](0.5, 0), 1, 0.09)
            var def_: JointDef[D]
            if form == 0:
                def_ = JointDef[D].weld(o) if k == 0 else (
                    JointDef[D].hinge(o, z_axis[D]()) if k == 1 else JointDef[D].slider(o, x)
                )
            else:
                def_ = JointDef[D].by_axis(o)
                if k == 1:
                    def_.axes[3 if D == 2 else 5] = free
                elif k == 2:
                    def_.axes[0] = free
            _ = w.add_joint(p, b, def_)
            run(w, 120)
            h.append(w.hash())
            if k == 2 and form == 1:
                s.check(abs(w.v[b.slot][0] - 6) < 0.02, d + "axes: slides freely: " + String(w.v[b.slot][0]))
        s.check(h[0] == h[1], d + "axes: the same as weld, hinge, slider: " + String(k))
    # x and y free within limits, the turn held; pushed into each corner
    var w = World[D](o)
    var p = post(w, o)
    var b = solid(w, 0.1, 0.1, o, 1, 0.01)
    var box = JointDef[D].by_axis(o)
    box.axes[0] = AxisDrive(-0.2, 0.3)
    box.axes[1] = AxisDrive(-0.1, 0.4)
    var j = w.add_joint(p, b, box)
    var over: Real = 0
    for corner in range(4):
        var fx = Real(20) if corner % 2 == 0 else Real(-20)
        var fy = Real(15) if corner < 2 else Real(-15)
        for _ in range(120):
            w.force[b.slot] = vec[D](fx, fy)
            w.step(DT)
            over = max(over, w.joint_error(j))
        var want = vec[D](Real(0.3) if fx > 0 else Real(-0.2), Real(0.4) if fy > 0 else Real(-0.1))
        s.check(vlen[D](w.c[b.slot] - want) < 2e-3, d + "axes: stops in corner " + String(corner))
    s.check(over < 0.01, d + "axes: overshoot " + String(over))
    # a spring along each axis, 1 Hz and 2 Hz
    var v = World[D](o)
    p = post(v, o)
    b = solid(v, 0.1, 0.1, o, 1, 0.01)
    var soft = JointDef[D].by_axis(o)
    soft.axes[0] = AxisDrive(hertz=1, zeta=0)
    soft.axes[1] = AxisDrive(hertz=2, zeta=0)
    _ = v.add_joint(p, b, soft)
    v.v[b.slot] = vec[D](1, 1)
    var crossings_x = 0
    var crossings_y = 0
    for _ in range(300):
        var was = v.c[b.slot]
        v.step(DT)
        crossings_x += 1 if was[0] * v.c[b.slot][0] < 0 else 0
        crossings_y += 1 if was[1] * v.c[b.slot][1] < 0 else 0
    s.check(abs(crossings_x - 10) <= 1 and abs(crossings_y - 20) <= 1, d + "axes: each spring has its own period: " + String(crossings_x) + ", " + String(crossings_y))
    # nothing held at all
    var f = World[D](vec[D](0, -G))
    p = post(f, vec[D](0, 5))
    b = solid(f, 0.1, 0.1, o, 1, 0.01)
    var none = JointDef[D].by_axis(o)
    for k in range(6):
        none.axes[k] = free
    _ = f.add_joint(p, b, none)
    run(f, 30)
    s.check(abs(f.v[b.slot][1] + 0.5 * G) < 1e-3, d + "axes: all free, it falls freely")


def cone[D: Int](mut s: Suite, d: String) raises:
    """A bar hung 60 degrees off, held within 30."""
    var w = World[D](vec[D](0, -G))
    var p = post(w, VT[D](0))
    var b = solid(w, 0.5, 0.05, vec[D](sin(PI / 3), -cos(PI / 3)) * 0.5, 1, 0.09, PI / 3 - PI / 2)
    var def_ = JointDef[D].cone_twist(VT[D](0), vec[D](0, -1), PI / 6, vec[D](sin(PI / 3), -cos(PI / 3)))
    var j = w.add_joint(p, b, def_)
    var worst: Real = 0
    var apart: Real = 0
    for t in range(240):
        w.step(DT)
        if t >= 20:
            var u = rot_rotate[D](w.q[b.slot], unit_axis[D](0))
            worst = max(worst, abs(sqrt(max(Real(0), vdot[D](u, u) - u[1] * u[1]))))
        apart = max(apart, w.joint_error(j))
    s.check(apart < 0.01, d + "cone: the point holds: " + String(apart))
    s.check(worst < sin(PI / 6 + 0.035), d + "cone: inside 30 degrees after 1/3 s: sine " + String(worst))


def cone3(mut s: Suite) raises:
    """Whirled about: the cone from all sides, the twist by itself."""
    var w = World[3](Vec3(0, -G, 0, 0))
    var p = post(w, VT[3](0))
    var b = solid(w, 0.5, 0.05, Vec3(0, -0.5, 0, 0), 1, 0.09, -PI / 2)
    var j = w.add_joint(p, b, JointDef[3].cone_twist(VT[3](0), Vec3(0, -1, 0, 0), 0.5, twist=AxisDrive(-0.2, 0.2)))
    var swing: Real = 0
    var twist: Real = 0
    for t in range(600):
        var a = Real(t) * 0.1
        w.force[b.slot] = Vec3(cos(a), 0, sin(a), 0) * 30
        w.torque[b.slot] = w.q[b.slot].rotate(Vec3(1, 0, 0, 0)) * (Real(1) if t % 200 < 100 else Real(-1))
        w.step(DT)
        swing = max(swing, w.joint_swing(j))
        twist = max(twist, abs(w.joint_coordinates(j)[1]))
    s.check(swing > 0.49 and swing < 0.535, "cone: thrown round its rim: " + String(swing))
    s.check(twist > 0.19 and twist < 0.25, "cone: twist held within 0.2: " + String(twist))
    s.check(w.joint_turn_error(j) < 0.04, "cone: and reported: " + String(w.joint_turn_error(j)))


def cardan(beta: Real) raises -> Tuple[Real, Real, Real]:
    """(min, max) of output / input shaft speed over the second turn."""
    var w = World[3](VT[3](0))
    var g = post(w, Vec3(0, -5, 0, 0))
    var u = Vec3(cos(beta), sin(beta), 0, 0)
    var a = solid(w, 0.5, 0.05, Vec3(-0.5, 0, 0, 0), 1, 0.05)
    var b = solid(w, 0.5, 0.05, u * 0.5, 1, 0.05, beta)
    var x = Vec3(1, 0, 0, 0)
    _ = w.add_joint(g, a, JointDef[3].hinge(Vec3(-0.5, 0, 0, 0), x, AxisDrive(speed=2, max_force=1e4)))
    _ = w.add_joint(g, b, JointDef[3].hinge(u * 0.5, u))
    var z = Vec3(0, 0, 1, 0)
    var j = w.add_joint(a, b, JointDef[3].universal(VT[3](0), z, cross(u, z)))
    var lo: Real = 1e9
    var hi: Real = -1e9
    var per = Int(PI / DT)
    for t in range(2 * per):
        w.step(DT)
        if t >= per:
            var r = dot(w.w[b.slot], u) / dot(w.w[a.slot], x)
            lo = min(lo, r)
            hi = max(hi, r)
    return (lo, hi, w.joint_turn_error(j))


def turns3(mut s: Suite) raises:
    var c = cardan(PI / 6)
    s.check(abs(c[0] - cos(PI / 6)) < 0.01 and abs(c[1] - 1 / cos(PI / 6)) < 0.01, "universal: Cardan's speeds: " + String(c[0]) + " .. " + String(c[1]))
    s.check(c[2] < 2e-3, "universal: the cross stays square: " + String(c[2]))
    c = cardan(0)
    s.check(abs(c[0] - 1) < 1e-3 and abs(c[1] - 1) < 1e-3, "universal: straight shafts turn alike")
    # two turns free within limits, the third held
    var o = VT[3](0)
    var w = World[3](o)
    var p = post(w, o)
    var b = solid(w, 0.2, 0.2, o, 1, 0.1)
    var d = JointDef[3].by_axis(o)
    d.axes[3] = AxisDrive(-0.5, 0.5)
    d.axes[4] = AxisDrive(-0.3, 0.3)
    var j = w.add_joint(p, b, d)
    var over: Real = 0
    for t in range(600):
        w.torque[b.slot] = Vec3(5 * sin(Real(t) * 0.03), 5 * cos(Real(t) * 0.05), 3, 0)
        w.step(DT)
        over = max(over, w.joint_turn_error(j))
    var q = w.joint_axes(j)
    s.check(over < 0.02, "axes: turns stay within their limits: " + String(over))
    s.check(abs(q[5]) < 0.01, "axes: and the held one holds: " + String(q[5]))
    w.set_joint_axis(j, 3, AxisDrive(0.2, 0.2))
    run(w, 120)
    s.check(abs(w.joint_axes(j)[3] - 0.2) < 0.01, "axes: one is set to 0.2 rad while it runs")


def flight(mut s: Suite) raises:
    """Free flight: these joints make no momentum and no energy."""
    for k in range(4):
        var o = VT[3](0)
        var w = World[3](o)
        var a = solid(w, 0.5, 0.1, Vec3(-0.6, 0, 0, 0), 1, 0.08)
        var b = solid(w, 0.5, 0.1, Vec3(0.6, 0, 0, 0), 2, 0.17)
        var z = Vec3(0, 0, 1, 0)
        var d = JointDef[3].cone_twist(o, Vec3(1, 0, 0, 0), 0.8, twist=AxisDrive(-0.5, 0.5))
        if k == 1:
            d = JointDef[3].universal(o, z, Vec3(0, 1, 0, 0))
        elif k == 2:
            d = JointDef[3].by_axis(o)
            d.axes[0] = AxisDrive(-0.2, 0.2)
            d.axes[2] = AxisDrive(-0.1, 0.1)
            d.axes[4] = AxisDrive(-0.7, 0.7)
            d.axes[5] = AxisDrive(-0.7, 0.7)
        elif k == 3:
            d = JointDef[3].gear(3, Vec3(1, 0, 0, 0), Vec3(1, 0, 0, 0))
        var j = w.add_joint(a, b, d)
        w.set_velocity(a, Vec3(1, 2, 0, 0), Vec3(1, 2, 3, 0))
        w.set_velocity(b, Vec3(-0.5, 1, 1, 0), Vec3(-2, 1, 0, 0))
        var p0 = w.v[a.slot] + w.v[b.slot] * 2
        var e0 = w._kinetic(a.slot) + w._kinetic(b.slot)
        var most: Float64 = 0
        run(w, 2)
        for _ in range(600):
            w.step(DT)
            most = max(most, w._kinetic(a.slot) + w._kinetic(b.slot))
        var p = w.v[a.slot] + w.v[b.slot] * 2 - p0
        var names: List[String] = ["cone", "universal", "axes", "gear"]
        s.check(sqrt(dot(p, p)) < 1e-3, names[k] + ": momentum kept in flight: " + String(sqrt(dot(p, p))))
        s.check(most <= e0 * 1.001, names[k] + ": no energy made: " + String(most / e0))
        s.check(w.joint_error(j) < 0.01 and w.joint_turn_error(j) < 0.03, names[k] + ": holds: " + String(w.joint_error(j)) + ", " + String(w.joint_turn_error(j)))


def refusals(mut s: Suite) raises:
    var o2 = Vec2(0, 0)
    var o = VT[3](0)
    var x = Vec3(1, 0, 0, 0)
    s.check(JointDef[2].universal(o2, o2, o2).problem() != "", "bad: no universal joint in 2D")
    s.check(JointDef[3].universal(o, x, x).problem() != "", "bad: its axes are not parallel")
    s.check(JointDef[3].universal(o, x, o).problem() != "", "bad: nor 0")
    s.check(JointDef[3].gear(0, x, x).problem() != "", "bad: gear ratio 0")
    s.check(JointDef[3].gear(1, x, o).problem() != "", "bad: gear axis 0")
    s.check(JointDef[2].pulley(o2, o2, o2, o2, 5, -1).problem() != "", "bad: pulley ratio below 0")
    s.check(JointDef[3].cone_twist(o, x, -0.1).problem() != "", "bad: cone below 0")
    var d = JointDef[3].by_axis(o)
    d.axes[4] = AxisDrive(1, -1)
    s.check(d.problem() != "", "bad: an axis with lo > hi")
    var w = World[3](o)
    var p = post(w, o)
    var b = solid(w, 0.1, 0.1, Vec3(1, 0, 0, 0), 1, 0.01)
    var j = w.add_joint(p, b, JointDef[3].ball(o))
    var raised = 0
    try:
        w.set_joint_axis(j, 0, AxisDrive())
    except:
        raised += 1
    try:
        _ = w.joint_swing(j)
    except:
        raised += 1
    s.eqi(raised, 2, "bad: a ball joint has no axes to set and no cone")
    # a pulley drawn right up to its wheel, a cone turned inside out: finite
    var v = World[3](Vec3(0, -G, 0, 0))
    var a = solid(v, 0.1, 0.1, Vec3(0, 5, 0, 0), 1, 0.01)
    var c = solid(v, 0.1, 0.1, Vec3(2, 0, 0, 0), 9, 0.09)
    _ = v.add_joint(a, c, JointDef[3].pulley(Vec3(0, 5, 0, 0), Vec3(2, 0, 0, 0), Vec3(0, 5, 0, 0), Vec3(2, 5, 0, 0), 1))
    var e = solid(v, 0.1, 0.1, Vec3(5, 5, 0, 0), 1, 0.01)
    var q = post(v, Vec3(5, 5, 0, 0))
    _ = v.add_joint(q, e, JointDef[3].cone_twist(Vec3(5, 5, 0, 0), x, 0.2, -x, AxisDrive(-0.1, 0.1)))
    run(v, 300)
    s.check(isfinite(v.c[a.slot][1]) and isfinite(v.c[c.slot][1]) and isfinite(v.q[e.slot].w), "bad: impossible starts stay finite")
    var fast = sqrt(dot(v.v[a.slot], v.v[a.slot])) + sqrt(dot(v.v[c.slot], v.v[c.slot]))
    s.check(fast < 5, "bad: and calm: " + String(fast) + " m/s")


def both[D: Int](mut s: Suite, d: String) raises:
    gear[D](s, d)
    pulley[D](s, d)
    axes[D](s, d)
    cone[D](s, d)


def main() raises:
    var s = Suite("dim_joint_kinds")
    both[2](s, "2D: ")
    both[3](s, "3D: ")
    cone3(s)
    turns3(s)
    flight(s)
    refusals(s)
    s.finish()
