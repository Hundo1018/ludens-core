# tier: integration
"""Joined entities that change dimension (ROADMAP 17.107, design note case
row 3): everything joined together is lowered, raised and re-projected as
one, or not at all. A pose reached on the plane has to satisfy the 3D joints
when the entities are raised.
"""

from std.math import sqrt, isfinite, atan2
from geometry.trig import acos, cos, sin
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3, dot, cross
from geometry.quat import Quat
from physics2d.shape2d import Poly2, Rot2, PI
from physics2d.dim_math import rot_onto
from physics2d.dim_world import World, Shape3
from physics2d.motion import Motion
from physics2d.dim_joint import JointDef, AxisDrive, LINK_POINT, LINK_AXIS
from physics2d.dim_mixed import MixedWorld, MixedJointId, EntityId, Plane3, DimChange

comptime G: Real = 9.81
comptime DT: Real = 1.0 / 60.0
comptime LIMB: UInt32 = 2


struct Doll(Movable):
    """Eleven bodies, ten joints: welded neck, ball shoulders and hips,
    elbows that turn about z and knees that turn about x."""

    var parts: List[EntityId]
    var joints: List[MixedJointId]

    def __init__(out self, mut m: MixedWorld, at: Vec3, turned: Quat) raises:
        self.parts = List[EntityId]()
        self.joints = List[MixedJointId]()
        self.part(m, at, turned, Vec3(0, 0, 0, 0), Vec3(0.18, 0.15, 0.1, 0))  # 0 pelvis
        self.part(m, at, turned, Vec3(0, 0.42, 0, 0), Vec3(0.2, 0.25, 0.12, 0))  # 1 chest
        self.part(m, at, turned, Vec3(0, 0.82, 0, 0), Vec3(0.1, 0.12, 0.1, 0))  # 2 head
        self.joint(m, 0, 1, JointDef[3].ball(at + turned.rotate(Vec3(0, 0.16, 0, 0))))
        self.joint(m, 1, 2, JointDef[3].weld(at + turned.rotate(Vec3(0, 0.69, 0, 0))))
        for side in range(2):
            var x = Real(-1) if side == 0 else Real(1)
            var i = len(self.parts)
            self.part(m, at, turned, Vec3(x * 0.38, 0.58, 0, 0), Vec3(0.15, 0.05, 0.05, 0))
            self.part(m, at, turned, Vec3(x * 0.7, 0.58, 0, 0), Vec3(0.15, 0.04, 0.04, 0))
            self.part(m, at, turned, Vec3(x * 0.11, -0.4, 0, 0), Vec3(0.07, 0.22, 0.07, 0))
            self.part(m, at, turned, Vec3(x * 0.11, -0.86, 0, 0), Vec3(0.06, 0.22, 0.06, 0))
            self.joint(m, 1, i, JointDef[3].ball(at + turned.rotate(Vec3(x * 0.22, 0.58, 0, 0))))
            self.joint(
                m,
                i,
                i + 1,
                JointDef[3].hinge(
                    at + turned.rotate(Vec3(x * 0.54, 0.58, 0, 0)), turned.rotate(Vec3(0, 0, 1, 0)), AxisDrive(-2, 2)
                ),
            )
            self.joint(m, 0, i + 2, JointDef[3].ball(at + turned.rotate(Vec3(x * 0.11, -0.17, 0, 0))))
            self.joint(
                m,
                i + 2,
                i + 3,
                JointDef[3].hinge(
                    at + turned.rotate(Vec3(x * 0.11, -0.63, 0, 0)), turned.rotate(Vec3(1, 0, 0, 0)), AxisDrive(-0.1, 2)
                ),
            )

    def part(mut self, mut m: MixedWorld, at: Vec3, turned: Quat, p: Vec3, h: Vec3) raises:
        var id = m.add_3d(Shape3.box(h[0], h[1], h[2]), at + turned.rotate(p), turned, Motion.dynamic, 300)
        var i = m.body(id).slot
        m.w3.category[i] = LIMB  # limbs of a doll pass each other
        m.w3.mask[i] = ~LIMB
        self.parts.append(id)

    def joint(mut self, mut m: MixedWorld, a: Int, b: Int, d: JointDef[3]) raises:
        self.joints.append(m.add_joint(self.parts[a], self.parts[b], d))

    def worst(self, m: MixedWorld) raises -> Real:
        var e: Real = 0
        for k in range(len(self.joints)):
            if m.joint_is_valid(self.joints[k]):
                e = max(e, m.joint_error(self.joints[k]))
        return e

    def finite(self, m: MixedWorld) -> Bool:
        for k in range(len(self.parts)):
            var p = m.position3(self.parts[k])
            if not (isfinite(p[0]) and isfinite(p[1]) and isfinite(p[2])):
                return False
        return True

    def dim(self, m: MixedWorld) -> Int:
        """2 or 3 when all have it, else 0."""
        var d = m.dimension(self.parts[0])
        for k in range(len(self.parts)):
            if m.dimension(self.parts[k]) != d:
                return 0
        return d


def leaning() -> Quat:
    return (Quat.from_axis_angle(Vec3(0, 1, 0, 0), 0.6) * Quat.from_axis_angle(Vec3(0, 0, 1, 0), 0.4)).normalized()


def run(mut m: MixedWorld, ticks: Int):
    for _ in range(ticks):
        m.step(DT)


def round_trip(mut s: Suite) raises:
    var a = MixedWorld(Vec3(0, -G, 0, 0))
    var b = MixedWorld(Vec3(0, -G, 0, 0))
    var da = Doll(a, Vec3(0, 3, 0.3, 0), leaning())
    var db = Doll(b, Vec3(0, 3, 0.3, 0), leaning())
    for k in range(4):
        a.w3.set_velocity(a.body(da.parts[k * 2]), Vec3(1, 2, -1, 0) * Real(k), Vec3(3, -2, 1, 0))
        b.w3.set_velocity(b.body(db.parts[k * 2]), Vec3(1, 2, -1, 0) * Real(k), Vec3(3, -2, 1, 0))
    run(a, 7)
    run(b, 7)
    var before = a.w3.hash()
    s.check(a.lower(da.parts[4]) == DimChange.refused_joints, "one arm alone is not lowered")
    s.check(a.w3.hash() == before and da.dim(a) == 3, "and nothing changed")
    s.eqi(len(a.joined(da.parts[4])), 11, "eleven parts hang together")
    s.check(a.lower_joined(da.parts[4]) == DimChange.ok, "the whole doll is lowered")
    s.eqi(da.dim(a), 2, "all of it is 2D")
    s.check(a.lower_joined(da.parts[0]) == DimChange.already, "lowering it again does nothing")
    s.check(a.raise_up(da.parts[4]) == DimChange.refused_joints, "one arm alone is not raised")
    s.check(a.raise_joined(da.parts[9]) == DimChange.ok, "the whole doll is raised")
    s.eqi(da.dim(a), 3, "all of it is 3D")
    s.check(a.w3.hash() == before, "with the bits it had")
    run(a, 120)
    run(b, 120)
    s.check(a.w3.hash() == b.w3.hash(), "and it moves on as if nothing had happened, bit for bit")


def on_the_plane(mut s: Suite) raises:
    """It falls on a 2D floor, one joint is broken, it is raised."""
    var m = MixedWorld(Vec3(0, -G, 0, 0))
    _ = m.add_2d(Poly2.box(20, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static)
    var doll = Doll(m, Vec3(0, 2, 0.3, 0), leaning())
    s.check(m.lower_joined(doll.parts[0]) == DimChange.ok, "plane: lowered")
    run(m, 90)
    s.check(doll.worst(m) < 0.01, "plane: the joints hold: " + String(doll.worst(m)))
    m.w2s[0].joints[m.joint_records[doll.joints[3].slot].at.slot].break_force = 0.01
    m.step(DT)
    s.eqi(len(m.w2s[0].broken_joints), 1, "plane: an overloaded elbow breaks")
    s.eqi(len(m.joined(doll.parts[0])), 10, "plane: without one elbow ten parts are left")
    run(m, 90)
    s.check(doll.finite(m), "plane: finite")
    s.check(m.raise_joined(doll.parts[0]) == DimChange.ok, "plane: the ten are raised")
    s.eqi(m.dimension(doll.parts[4]), 2, "plane: the loose forearm stays")
    s.check(m.raise_up(doll.parts[4]) == DimChange.ok, "plane: and is raised alone")
    s.check(not m.joint_is_valid(doll.joints[3]), "plane: the broken joint stays broken")
    var valid = 0
    for k in range(len(doll.joints)):
        valid += 1 if m.joint_is_valid(doll.joints[k]) else 0
    s.eqi(valid, 9, "plane: the other nine are there")
    s.check(doll.worst(m) < 0.01, "plane: and hold in 3D from the first moment: " + String(doll.worst(m)))
    # a knee only turns about its axis: the axis is the same seen from both parts
    var qa = m.w3.q[m.body(doll.parts[5]).slot]
    var qb = m.w3.q[m.body(doll.parts[6]).slot]
    var off = cross(qa.rotate(Vec3(1, 0, 0, 0)), qb.rotate(Vec3(1, 0, 0, 0)))
    s.check(sqrt(dot(off, off)) < 0.05, "plane: the knee is not bent sideways: " + String(sqrt(dot(off, off))))
    var e: Real = 0
    for _ in range(120):
        m.step(DT)
        e = max(e, doll.worst(m))
    # of 120 dolls that start higher and turned otherwise the widest gap is 8.7 mm on average and 60 mm at most, and
    # 8.3 and 44 mm since the two ends of a contact are solved together (#344); this one went from under 20 to 20.2 mm
    s.check(e < 0.025 and doll.finite(m), "plane: nor later: " + String(e))


def all_or_none(mut s: Suite) raises:
    var m = MixedWorld(Vec3(0, -G, 0, 0))
    var doll = Doll(m, Vec3(0, 3, 0.3, 0), Quat.identity())
    var hand = m.position3(doll.parts[8])
    var block = m.add_2d(Poly2.box(0.1, 0.1), Vec2(hand[0], hand[1]), Rot2.identity(), Motion.static)
    var before = m.hash()
    s.check(m.lower_joined(doll.parts[0]) == DimChange.refused_overlap, "all or none: one hand has no place on the plane")
    s.check(m.hash() == before and doll.dim(m) == 3, "all or none: nothing was lowered")
    m.w2s[0].remove_body(m.body(block))
    s.check(m.lower_joined(doll.parts[0]) == DimChange.ok, "all or none: the place is free")
    var there = m.add_3d(Shape3.box(0.1, 0.1, 0.1), hand, Quat.identity(), Motion.static)
    before = m.hash()
    s.check(m.raise_joined(doll.parts[0]) == DimChange.refused_occupied, "all or none: one hand has no place in 3D")
    s.check(m.hash() == before and doll.dim(m) == 2, "all or none: nothing was raised")
    m.w3.remove_body(m.body(there))
    s.check(m.raise_joined(doll.parts[0]) == DimChange.ok, "all or none: the place is free again")
    # two joined to a third, one behind the other: their shadows coincide
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    var base = w.add_3d(Shape3.box(0.1, 0.1, 2), Vec3(0, 0, 0, 0), Quat.identity(), Motion.dynamic)
    var near = w.add_3d(Shape3.sphere(0.2), Vec3(1, 0, 1, 0), Quat.identity(), Motion.dynamic)
    var far = w.add_3d(Shape3.sphere(0.2), Vec3(1, 0, -1, 0), Quat.identity(), Motion.dynamic)
    _ = w.add_joint(base, near, JointDef[3].weld(Vec3(0, 0, 1, 0)))
    _ = w.add_joint(base, far, JointDef[3].weld(Vec3(0, 0, -1, 0)))
    s.check(w.lower_joined(base) == DimChange.refused_overlap, "all or none: shadows of one group overlap")
    var i = w.body(far).slot
    w.w3.mask[i] = 0
    s.check(w.lower_joined(base) == DimChange.ok, "all or none: unless the two may pass each other")


def kind(k: Int, at: Vec3, far: Vec3, axis: Vec3) -> JointDef[3]:
    if k == 0:
        return JointDef[3].weld(at)
    if k == 1:
        return JointDef[3].ball(at)
    if k == 2:
        return JointDef[3].hinge(at, axis)
    if k == 3:
        return JointDef[3].slider(at, axis, AxisDrive(-0.4, 0.6))
    if k == 4:
        return JointDef[3].wheel(at, Vec3(axis[1], axis[2], axis[0], 0), axis, AxisDrive(-0.3, 0.3))
    if k == 5:
        return JointDef[3].rod(at, far)
    if k == 6:
        return JointDef[3].rope(at, far, 1.3)
    var side = Vec3(axis[1], axis[2], axis[0], 0)
    side = side - axis * dot(side, axis)
    side = side / sqrt(dot(side, side))
    if k == 7:
        return JointDef[3].universal(at, axis, side)
    if k == 8:
        return JointDef[3].cone_twist(at, axis, 0.6, twist=AxisDrive(-0.4, 0.5))
    if k == 9:
        return JointDef[3].gear(2, axis, axis)
    if k == 10:
        return JointDef[3].pulley(at, far, at + Vec3(0.3, 1, 0.2, 0), far + Vec3(0.1, 1.2, -0.3, 0), 2.6)
    # axis by axis: the frame's x along `axis`
    var d = JointDef[3].by_axis(at, rot_onto[3](axis))
    d.axes[0] = AxisDrive(-0.2, 0.3)
    d.axes[5] = AxisDrive(-0.5, 0.5)
    if k == 11:  # a box to move in, a range about two axes
        d.axes[1] = AxisDrive(-0.1, 0.2)
        d.axes[2] = AxisDrive(-0.3, 0.1)
        d.axes[3] = AxisDrive(-0.6, 0.4)
    elif k == 12:  # a sheet to move on; free about one axis
        d.axes[1] = AxisDrive(-1, 1)
        d.axes[5] = AxisDrive()
    return d^


def every_kind(mut s: Suite) raises:
    """Each joint, its axis along the normal, in the plane or between, on
    three planes: thrown about for 2 s on the plane, then raised."""
    var names: List[String] = [
        "weld", "ball", "hinge", "slider", "wheel", "rod", "rope",
        "universal", "cone", "gear", "pulley", "box and range", "sheet",
    ]
    var o = Vec3(0, 0, 0, 0)
    for k in range(len(names)):
        var worst2: Real = 0
        var turn2: Real = 0
        var turn3: Real = 0
        var worst3: Real = 0
        var tilt: Real = 0
        var bad = 0
        for p in range(3):
            for ax in range(4):
                var pl = Plane3.xy(0)
                if p == 1:
                    pl = Plane3.xz(0)
                elif p == 2:
                    pl = Plane3.from_view(o, Vec3(0.8, 0.1, 0.6, 0), Vec3(0.1, 1, 0, 0))
                var axis = pl.n
                if ax == 1:
                    axis = pl.u
                elif ax == 2:
                    axis = -pl.n
                elif ax == 3:
                    axis = pl.n * 0.6 + pl.v * 0.8
                var m = MixedWorld(Vec3(0, -G, 0, 0))
                var plane = m.add_plane(pl)
                var ca = pl.from_plane(0, 0, 0.2)
                var cb = pl.from_plane(0.7, 0.3, 0.6)
                var a = m.add_3d(Shape3.box(0.2, 0.1, 0.15), ca, leaning(), Motion.dynamic)
                var b = m.add_3d(Shape3.box(0.1, 0.25, 0.1), cb, Quat.identity(), Motion.dynamic)
                var at = ca + (cb - ca) * 0.5
                var j = m.add_joint(a, b, kind(k, at, cb, axis))
                m.w3.set_velocity(m.body(a), Vec3(1, 2, 0.5, 0), Vec3(1, 0, 2, 0))
                run(m, 5)
                if m.lower_joined(a, plane) != DimChange.ok:
                    bad += 1
                    continue
                var i = m.body(a).slot
                var i2 = m.body(b).slot
                m.w2s[plane].set_velocity(m.body(a), Vec2(4, 6), 5)
                m.w2s[plane].set_velocity(m.body(b), Vec2(-3, 7), -8)
                for t in range(120):
                    m.step(DT)
                    if t > 20:
                        worst2 = max(worst2, m.joint_error(j))
                        turn2 = max(turn2, m.joint_turn_error(j))
                if not isfinite(m.w2s[plane].c[i][0]) or not isfinite(m.w2s[plane].c[i2][1]):
                    bad += 1
                if m.raise_joined(b) != DimChange.ok:
                    bad += 1
                    continue
                worst3 = max(worst3, m.joint_error(j))
                turn3 = max(turn3, m.joint_turn_error(j))
                run(m, 60)
                tilt = max(tilt, m.joint_error(j))
        s.eqi(bad, 0, names[k] + ": lowered and raised on 3 planes, 4 axes")
        # the pulley's rope snaps taut and whips a, tied off its centre, to
        # 35 rad/s: stretched 19 mm for a tick, 2 mm when tied at the centre
        s.check(worst2 < (Real(0.025) if k == 10 else Real(0.01)), names[k] + ": holds on the plane: " + String(worst2))
        s.check(worst3 < 0.01, names[k] + ": what it reached there is a pose of the 3D joint: " + String(worst3))
        s.check(tilt < 0.01, names[k] + ": holds afterwards: " + String(tilt))
        s.check(turn2 < 0.02, names[k] + ": holds the turn on the plane: " + String(turn2))
        s.check(turn3 < 0.02, names[k] + ": and reached a turn of the 3D joint: " + String(turn3))


def drives(mut s: Suite) raises:
    """A motor hinge whose axis points away from the plane's normal keeps
    its sense and counts its turns; springs and limits keep their place."""
    var o = Vec3(0, 0, 0, 0)
    for side in range(2):
        var m = MixedWorld(o)
        var a = m.add_3d(Shape3.box(0.1, 0.1, 0.1), o, Quat.identity(), Motion.static)
        var b = m.add_3d(Shape3.box(0.4, 0.1, 0.1), Vec3(0, 0, 0.5, 0), Quat.identity(), Motion.dynamic)
        var axis = Vec3(0, 0, Real(1) if side == 0 else Real(-1), 0)
        var d = "motor along the normal: " if side == 0 else "motor against the normal: "
        var j = m.add_joint(a, b, JointDef[3].hinge(o, axis, AxisDrive(speed=6, max_force=50)))
        run(m, 60)
        var q0 = m.joint_coordinates(j)[1]
        s.check(abs(q0 - 6) < 0.3, d + "6 rad in the first second: " + String(q0))
        s.check(m.lower_joined(b) == DimChange.ok, d + "lowered, with the static body it hangs on")
        s.check(abs(m.joint_coordinates(j)[1] - q0) < 1e-3, d + "the angle is the same number")
        run(m, 60)
        s.check(abs(m.joint_coordinates(j)[1] - q0 - 6) < 0.1, d + "6 more on the plane: " + String(m.joint_coordinates(j)[1]))
        m.set_joint_drives(j, AxisDrive(), AxisDrive(speed=-3, max_force=50))
        run(m, 60)
        s.check(abs(m.joint_coordinates(j)[1] - q0 - 3) < 0.2, d + "set to turn back: " + String(m.joint_coordinates(j)[1]))
        s.check(m.raise_joined(a) == DimChange.ok, d + "raised")
        var q1 = m.joint_coordinates(j)[1]
        run(m, 60)
        s.check(abs(m.joint_coordinates(j)[1] - q1 + 3) < 0.1, d + "goes on turning back in 3D: " + String(m.joint_coordinates(j)[1]))
    # a rod 1 m long, 0.8 m of it along the normal: 0.6 m on the plane
    var m = MixedWorld(Vec3(0, -G, 0, 0))
    var a = m.add_3d(Shape3.sphere(0.1), Vec3(0, 0, 0.8, 0), Quat.identity(), Motion.static)
    var b = m.add_3d(Shape3.sphere(0.1), Vec3(0.6, 0, 0, 0), Quat.identity(), Motion.dynamic)
    var j = m.add_joint(a, b, JointDef[3].rod(Vec3(0, 0, 0.8, 0), Vec3(0.6, 0, 0, 0)))
    s.check(m.lower_joined(b) == DimChange.ok, "slanted rod: lowered")
    var lo: Real = 9
    var hi: Real = 0
    for _ in range(240):
        m.step(DT)
        var p = m.w2s[0].c[m.body(b).slot] - m.w2s[0].c[m.body(a).slot]
        var l = sqrt(p[0] * p[0] + p[1] * p[1])
        lo = min(lo, l)
        hi = max(hi, l)
    s.check(lo > 0.59 and hi < 0.61, "slanted rod: swings at 0.6 m: " + String(lo) + " .. " + String(hi))
    s.check(abs(m.joint_coordinates(j)[0] - 1) < 0.01, "slanted rod: and is 1 m long all the time")
    # a rod along the normal: seen from the front it is a point, and holds like one
    var n = MixedWorld(Vec3(0, -G, 0, 0))
    var c = n.add_3d(Shape3.sphere(0.1), Vec3(0, 0, 1, 0), Quat.identity(), Motion.static)
    var d = n.add_3d(Shape3.sphere(0.1), Vec3(0, 0, 0, 0), Quat.identity(), Motion.dynamic)
    var k = n.add_joint(c, d, JointDef[3].rod(Vec3(0, 0, 1, 0), Vec3(0, 0, 0, 0)))
    s.check(n.lower_joined(d) == DimChange.ok, "rod along the normal: lowered")
    run(n, 240)
    var fell = -n.w2s[0].c[n.body(d).slot][1]
    s.check(fell < 0.1 and n.joint_error(k) < 0.01, "rod along the normal: holds the weight: " + String(fell) + " m lower")
    # spring on a slider in the plane: same place of rest in 2D and 3D
    var h = MixedWorld(Vec3(0, -G, 0, 0))
    var e = h.add_3d(Shape3.box(0.1, 0.1, 0.1), Vec3(0, 3, 0, 0), Quat.identity(), Motion.static)
    var f = h.add_3d(Shape3.box(0.1, 0.1, 0.1), Vec3(0, 2, 0, 0), Quat.identity(), Motion.dynamic)
    var sp = h.add_joint(e, f, JointDef[3].slider(Vec3(0, 2, 0, 0), Vec3(0, 1, 0, 0), AxisDrive(hertz=1, zeta=1)))
    run(h, 300)
    var rest = h.joint_coordinates(sp)[0]
    s.check(h.lower_joined(f) == DimChange.ok, "spring: lowered")
    var moved: Real = 0
    for _ in range(120):
        h.step(DT)
        moved = max(moved, abs(h.joint_coordinates(sp)[0] - rest))
    s.check(rest < -0.2 and moved < 1e-3, "spring: hangs " + String(-rest) + " m down and stays: " + String(moved))


def same_bits(mut s: Suite) raises:
    """Lowered and raised at once, each kind of joint goes on as if nothing
    had been: the warm start and the counted turns come back too."""
    var o = Vec3(0, 0, 0, 0)
    for k in range(13):
        var differ = 0
        for ax in range(3):
            var c = List[Vec3]()
            for form in range(2):
                var m = MixedWorld(Vec3(0, -G, 0, 0))
                var pl = m.planes[0]
                var axis = pl.n if ax == 0 else (pl.u if ax == 1 else pl.n * 0.6 + pl.v * 0.8)
                var a = m.add_3d(Shape3.box(0.2, 0.1, 0.15), Vec3(0, 0, 0.2, 0), leaning(), Motion.dynamic, 125)
                var b = m.add_3d(Shape3.box(0.1, 0.25, 0.1), Vec3(0.7, 0.3, 0.6, 0), Quat.identity(), Motion.dynamic, 125)
                _ = m.add_joint(a, b, kind(k, Vec3(0.35, 0.15, 0.4, 0), Vec3(0.7, 0.3, 0.6, 0), axis))
                m.w3.set_velocity(m.body(a), Vec3(1, 2, 0.5, 0), Vec3(3, 1, 2, 0))
                run(m, 40)
                if form == 1:
                    if m.lower_joined(a) != DimChange.ok or m.raise_joined(a) != DimChange.ok:
                        differ += 1
                run(m, 60)
                c.append(m.w3.c[m.body(a).slot] - o)
                c.append(m.w3.v[m.body(b).slot])
            for i in range(3):
                differ += 1 if c[0][i] != c[2][i] or c[1][i] != c[3][i] else 0
        s.eqi(differ, 0, "same bits: kind " + String(k))


def reach(mut m: MixedWorld, plane: Int, b: EntityId, torque: Real) raises -> Real:
    """Turns b by a steady torque for 3 s; its angle since it was lowered."""
    var i = m.body(b).slot
    var angle: Real = 0
    var was = m.w2s[plane].q[i]
    for _ in range(180):
        m.w2s[plane].torque[i] = torque
        m.step(DT)
        var d = was.inv_mul(m.w2s[plane].q[i])
        angle += atan2(d.s, d.c)
        was = m.w2s[plane].q[i]
    return angle


def ranges(mut s: Suite) raises:
    """How far b can turn on the plane is how far the 3D joint lets it."""
    var o = Vec3(0, 0, 0, 0)
    var x = Vec3(1, 0, 0, 0)
    var z = Vec3(0, 0, 1, 0)
    var names: List[String] = [
        "cone in the plane", "cone 30 degrees out of it", "cone along the normal", "cone along it, twist to the other side",
        "range about the normal", "universal in the plane", "universal, one axis along the normal", "cone wider than the tilt",
    ]
    # (the most it can turn one way and the other)
    var ups: List[Real] = [0.6, 0, 0.5, 0.4, 0.5, 0, 9, 9]
    var downs: List[Real] = [-0.6, 0, -0.4, -0.5, -0.3, 0, -9, -9]
    # both axes 60 degrees from the normal: cos 0.6 = cos t sin^2 60 + cos^2 60
    ups[1] = acos((cos(Real(0.6)) - 0.25) / 0.75)
    downs[1] = -ups[1]
    for k in range(len(names)):
        for way in range(2):
            var m = MixedWorld(o)
            var a = m.add_3d(Shape3.box(0.1, 0.1, 0.1), o, Quat.identity(), Motion.static)
            var b = m.add_3d(Shape3.box(0.4, 0.1, 0.1), Vec3(0, 0, 0.5, 0), Quat.identity(), Motion.dynamic)
            var d = JointDef[3].cone_twist(o, x, 0.6)
            if k == 1:
                d = JointDef[3].cone_twist(o, Vec3(sin(PI / 3), 0, cos(PI / 3), 0), 0.6)
            elif k == 2:
                d = JointDef[3].cone_twist(o, z, 0.6, twist=AxisDrive(-0.4, 0.5))
            elif k == 3:
                d = JointDef[3].cone_twist(o, -z, 0.6, twist=AxisDrive(-0.4, 0.5))
            elif k == 4:
                d = JointDef[3].by_axis(o)
                d.axes[3] = AxisDrive(-0.1, 0.1)
                d.axes[5] = AxisDrive(-0.3, 0.5)
            elif k == 5:
                d = JointDef[3].universal(o, x, Vec3(0, 1, 0, 0))
            elif k == 6:
                d = JointDef[3].universal(o, x, z)
            elif k == 7:
                d = JointDef[3].cone_twist(o, Vec3(sin(Real(0.2)), 0, cos(Real(0.2)), 0), 0.6)
            var j = m.add_joint(a, b, d)
            m.w3.can_sleep[m.body(b).slot] = False
            s.check(m.lower_joined(b) == DimChange.ok, names[k] + ": lowered")
            var got = reach(m, 0, b, Real(1) if way == 0 else Real(-1))
            var want = ups[k] if way == 0 else downs[k]
            var ok = abs(got) > 9 if abs(want) == 9 else abs(got - want) < 0.01
            s.check(ok, names[k] + ": turns to " + String(got) + " for " + String(want))
            s.check(m.raise_joined(b) == DimChange.ok, names[k] + ": raised")
            s.check(m.joint_turn_error(j) < 0.01, names[k] + ": there within the 3D joint: " + String(m.joint_turn_error(j)))


def settings(mut s: Suite) raises:
    """What can be set while the joint is on the plane."""
    var o = Vec3(0, 0, 0, 0)
    var m = MixedWorld(o)
    var a = m.add_3d(Shape3.box(0.1, 0.1, 0.1), o, Quat.identity(), Motion.static)
    var b = m.add_3d(Shape3.box(0.4, 0.1, 0.1), Vec3(0, 0, 0.5, 0), Quat.identity(), Motion.dynamic)
    m.w3.can_sleep[m.body(b).slot] = False
    var j = m.add_joint(a, b, JointDef[3].cone_twist(o, Vec3(1, 0, 0, 0), 0.6))
    s.check(m.lower_joined(b) == DimChange.ok, "settings: lowered")
    var raised = 0
    try:
        m.set_joint_drives(j, AxisDrive(), AxisDrive(-1, 1))
    except:
        raised += 1
    m.set_joint_drives(j, AxisDrive(), AxisDrive())
    s.check(abs(reach(m, 0, b, 1) - 0.6) < 0.01, "settings: the cone outlasts drives set to nothing")
    var n = MixedWorld(o)
    a = n.add_3d(Shape3.box(0.1, 0.1, 0.1), o, Quat.identity(), Motion.static)
    b = n.add_3d(Shape3.box(0.4, 0.1, 0.1), Vec3(0, 0, 0.5, 0), Quat.identity(), Motion.dynamic)
    n.w3.can_sleep[n.body(b).slot] = False
    j = n.add_joint(a, b, JointDef[3].by_axis(o))
    n.set_joint_axis(j, 5, AxisDrive(-0.3, 0.3))
    s.check(n.lower_joined(b) == DimChange.ok, "settings: lowered axis by axis")
    s.check(abs(reach(n, 0, b, 1) - 0.3) < 0.01, "settings: an axis set before")
    try:
        n.set_joint_axis(j, 5, AxisDrive())
    except:
        raised += 1
    try:
        n.set_joint_drives(j, AxisDrive(), AxisDrive())
    except:
        raised += 1
    s.eqi(raised, 3, "settings: what the plane does not have, and axes, are refused there")
    s.check(n.raise_joined(b) == DimChange.ok, "settings: raised")
    n.set_joint_axis(j, 5, AxisDrive(-0.8, 0.8))
    for _ in range(180):
        n.w3.torque[n.body(b).slot] = Vec3(0, 0, 1, 0)
        n.step(DT)
    var q = n.w3.q[n.body(b).slot]
    s.check(abs(2 * atan2(q.z, q.w) - 0.8) < 0.01, "settings: and set afterwards: " + String(2 * atan2(q.z, q.w)))


def sheet(mut s: Suite) raises:
    """A joint that holds one axis, askew to the plane, and leaves the other
    two: on the plane that is a line, with the ends the limits cut off."""
    var o = Vec3(0, 0, 0, 0)
    for k in range(3):
        var m = MixedWorld(o)
        var a = m.add_3d(Shape3.box(0.05, 0.05, 0.05), o, Quat.identity(), Motion.static)
        var b = m.add_3d(Shape3.box(0.1, 0.1, 0.1), Vec3(0, 0, 0.5, 0), Quat.identity(), Motion.dynamic, 125)
        m.w3.can_sleep[m.body(b).slot] = False
        # x held; x is 45 degrees up from the plane, over the plane's x
        var d = JointDef[3].by_axis(o, Quat.from_axis_angle(Vec3(0, 1, 0, 0), -PI / 4))
        d.axes[1] = AxisDrive(-0.3, 0.7)
        d.axes[2] = AxisDrive()
        if k == 1:  # the held axis along the normal: the whole plane is left
            d = JointDef[3].by_axis(o)
            d.axes[0] = AxisDrive(-0.2, 0.4)
            d.axes[1] = AxisDrive(-0.3, 0.7)
        elif k == 2:  # that frame upside down
            d = JointDef[3].by_axis(o, Quat.from_axis_angle(Vec3(1, 0, 0, 0), PI))
            d.axes[0] = AxisDrive(-0.2, 0.4)
            d.axes[1] = AxisDrive(-0.7, 0.3)
        var j = m.add_joint(a, b, d)
        s.check(m.lower_joined(b) == DimChange.ok, "sheet: lowered")
        for way in range(2):
            var i = m.body(b).slot
            var f = Real(20) if way == 0 else Real(-20)
            for _ in range(120):
                m.w2s[0].force[i] = Vec2(f, f)
                m.step(DT)
            var c = m.w2s[0].c[i]
            var want = Vec2(Real(0) if k == 0 else (Real(0.4) if way == 0 else Real(-0.2)), Real(0.7) if way == 0 else Real(-0.3))
            var off = sqrt((c[0] - want[0]) * (c[0] - want[0]) + (c[1] - want[1]) * (c[1] - want[1]))
            s.check(off < 0.01, "sheet " + String(k) + ": pushed to its end: off by " + String(off))
        s.check(m.raise_joined(b) == DimChange.ok, "sheet: raised")
        s.check(m.joint_error(j) < 0.01, "sheet: a place of the 3D joint: " + String(m.joint_error(j)))


def geared(mut s: Suite) raises:
    """A gear pair, one axis against the normal, and an Atwood machine go on
    alike on the plane."""
    var o = Vec3(0, 0, 0, 0)
    var z = Vec3(0, 0, 1, 0)
    for side in range(2):
        var m = MixedWorld(o)
        var g = m.add_3d(Shape3.box(0.1, 0.1, 0.1), Vec3(0, -5, 0, 0), Quat.identity(), Motion.static)
        var a = m.add_3d(Shape3.box(0.4, 0.4, 0.1), o, Quat.identity(), Motion.dynamic)
        var b = m.add_3d(Shape3.box(0.2, 0.2, 0.1), Vec3(3, 0, 1, 0), Quat.identity(), Motion.dynamic)
        var zb = z if side == 0 else -z
        _ = m.add_joint(g, a, JointDef[3].hinge(o, z, AxisDrive(speed=2, max_force=50)))
        _ = m.add_joint(g, b, JointDef[3].hinge(Vec3(3, 0, 1, 0), z))
        var j = m.add_joint(a, b, JointDef[3].gear(2, z, zb))
        run(m, 60)
        var w3 = m.w3.w[m.body(b).slot][2]
        s.check(m.lower_joined(b) == DimChange.ok, "geared: lowered")
        run(m, 60)
        var w2 = rebind[Real](m.w2s[0].w[m.body(b).slot])
        var want = Real(-4) if side == 0 else Real(4)
        s.check(abs(w3 - want) < 0.01 and abs(w2 - want) < 0.01, "geared: turns alike: " + String(w3) + ", " + String(w2))
        s.check(m.raise_joined(a) == DimChange.ok, "geared: raised")
        run(m, 60)
        s.check(abs(m.w3.w[m.body(b).slot][2] - want) < 0.01 and m.joint_turn_error(j) < 1e-3, "geared: and afterwards")
    # the wheels stand at other depths than the loads: slanted ropes
    var m = MixedWorld(Vec3(0, -10, 0, 0))
    var a = m.add_3d(Shape3.box(0.1, 0.1, 0.1), o, Quat.identity(), Motion.dynamic, 125)
    var b = m.add_3d(Shape3.box(0.1, 0.1, 0.1), Vec3(2, 0, 0, 0), Quat.identity(), Motion.dynamic, 125)
    var at_b = Vec3(2, 0, 0, 0)
    var l = Real(5) + sqrt(Real(5))
    var j = m.add_joint(a, b, JointDef[3].pulley(o, at_b, Vec3(0, 4, 3, 0), Vec3(2, 2, -1, 0), l))
    s.check(abs(m.joint_coordinates(j)[0] - l) < 1e-5, "geared: the rope is taut")
    s.check(m.lower_joined(b) == DimChange.ok, "geared: pulley lowered")
    s.check(abs(m.joint_coordinates(j)[0] - l) < 1e-5, "geared: and as long as before: " + String(m.joint_coordinates(j)[0]))
    run(m, 20)
    # equal weights: a's rope is less slanted, so a sinks
    var va = m.w2s[0].v[m.body(a).slot][1]
    var vb = m.w2s[0].v[m.body(b).slot][1]
    var pa = m.w2s[0].c[m.body(a).slot][1]
    var pb = m.w2s[0].c[m.body(b).slot][1]
    var ca = (4 - pa) / sqrt((4 - pa) * (4 - pa) + 9)
    var cb = (2 - pb) / sqrt((2 - pb) * (2 - pb) + 1)
    s.check(abs(va * ca + vb * cb) < 0.01 and abs(vb) > 0.05, "geared: the slants give the gearing: " + String(va) + ", " + String(vb))


def planes(mut s: Suite) raises:
    """The plane turns, moves along its normal and is taken away."""
    var m = MixedWorld(Vec3(0, -G, 0, 0))
    var doll = Doll(m, Vec3(0, 3, 0.3, 0), leaning())
    var plane = m.add_plane(Plane3.xy(0))
    s.check(m.lower_joined(doll.parts[0], plane) == DimChange.ok, "planes: lowered")
    run(m, 40)
    var was = m.position3(doll.parts[2])
    var turned = Plane3.from_view(Vec3(0, 0, 0.5, 0), Vec3(cos(Real(0.3)), 0, sin(Real(0.3)), 0), Vec3(0, 1, 0, 0))
    s.check(m.move_plane(plane, turned) == DimChange.ok, "planes: turns under the doll")
    var now = m.position3(doll.parts[2])
    var gone = now - was
    s.check(sqrt(dot(gone, gone)) < 1e-4, "planes: its head stays where it was in the world")
    s.eqi(len(m.joined(doll.parts[0])), 11, "planes: still in one piece")
    var e: Real = 0
    for _ in range(60):
        m.step(DT)
        e = max(e, doll.worst(m))
    s.check(e < 0.01, "planes: the joints hold on the turned plane: " + String(e))
    s.check(m.remove_plane(plane) == DimChange.ok, "planes: taken away")
    s.check(doll.dim(m) == 3 and doll.worst(m) < 0.01, "planes: the doll is 3D again: " + String(doll.worst(m)))
    # what was joined in 2D
    var a = m.add_2d(Poly2.box(0.2, 0.2), Vec2(10, 5), Rot2.identity(), Motion.dynamic)
    var b = m.add_2d(Poly2.box(0.2, 0.2), Vec2(11, 5), Rot2.identity(), Motion.dynamic)
    var j = m.add_joint(a, b, JointDef[2].ball(Vec2(10.5, 5)))
    s.check(m.raise_joined(a) == DimChange.refused_native_2d, "planes: entities made in 2D are not raised")
    s.check(m.move_plane(0, turned) == DimChange.refused_joints, "planes: a plane with a joint made on it does not turn")
    s.check(m.move_plane(0, Plane3.make(Vec3(1, 1, 0, 0), Quat.identity())) == DimChange.ok, "planes: but its origin moves")
    s.check(m.joint_error(j) < 1e-3, "planes: and the joint is in place")
    # two entities from 3D, joined on the plane
    var c = m.add_3d(Shape3.sphere(0.2), Vec3(20, 5, 0, 0), Quat.identity(), Motion.dynamic)
    var d = m.add_3d(Shape3.sphere(0.2), Vec3(21, 5, 0, 0), Quat.identity(), Motion.dynamic)
    s.check(m.lower(c) == DimChange.ok and m.lower(d) == DimChange.ok, "planes: two lowered one by one")
    var at = m.w2s[0].c[m.body(c).slot]
    var k = m.add_joint(c, d, JointDef[2].ball(at))
    s.check(m.raise_joined(c) == DimChange.refused_native_2d, "planes: a joint made in 2D is not raised")
    m.remove_joint(k)
    s.check(m.raise_joined(c) == DimChange.ok, "planes: without it they are")


def ids(mut s: Suite) raises:
    var m = MixedWorld(Vec3(0, -G, 0, 0))
    var a = m.add_3d(Shape3.sphere(0.2), Vec3(0, 5, 0, 0), Quat.identity(), Motion.dynamic)
    var b = m.add_3d(Shape3.sphere(0.2), Vec3(1, 5, 0, 0), Quat.identity(), Motion.dynamic)
    var c = m.add_2d(Poly2.box(0.2, 0.2), Vec2(5, 5), Rot2.identity(), Motion.dynamic)
    var plane = m.add_plane(Plane3.xy(2))
    var d = m.add_2d(Poly2.box(0.2, 0.2), Vec2(5, 5), Rot2.identity(), Motion.dynamic, 1, plane)
    var raised = 0
    try:
        _ = m.add_joint(a, c, JointDef[3].ball(Vec3(1, 5, 0, 0)))
    except:
        raised += 1
    try:
        _ = m.add_joint(c, d, JointDef[2].ball(Vec2(5, 5)))
    except:
        raised += 1
    try:
        _ = m.add_joint(a, b, JointDef[2].ball(Vec2(5, 5)))
    except:
        raised += 1
    try:
        _ = m.add_joint(a, EntityId(99), JointDef[3].ball(Vec3(1, 5, 0, 0)))
    except:
        raised += 1
    s.eqi(raised, 4, "ids: joints between dimensions, planes, or with nothing are refused")
    var j = m.add_joint(a, b, JointDef[3].ball(Vec3(0.5, 5, 0, 0)))
    m.request_lower_joined(b)
    s.eqi(m.dimension(a), 3, "ids: a request waits for the step")
    m.step(DT)
    s.check(m.dimension(a) == 2 and m.dimension(b) == 2, "ids: and takes the group")
    s.check(m.last_result(a) == DimChange.ok and m.last_result(b) == DimChange.ok, "ids: each has the result")
    m.request_raise_joined(a)
    m.step(DT)
    s.check(m.dimension(a) == 3 and m.dimension(b) == 3, "ids: raised by request")
    s.check(m.joint_is_valid(j), "ids: the joint keeps its id")
    s.check(m.lower_joined(EntityId(99)) == DimChange.refused_invalid, "ids: unknown entity")
    m.remove_joint(j)
    s.check(not m.joint_is_valid(j), "ids: removed")
    var alone = m.lower_joined(a)
    s.check(alone == DimChange.ok and m.dimension(b) == 3, "ids: without a joint it goes alone")
    # 500 made and removed: the list of joints does not grow
    var e = m.add_3d(Shape3.sphere(0.2), Vec3(3, 5, 0, 0), Quat.identity(), Motion.dynamic)
    for _ in range(500):
        var t = m.add_joint(b, e, JointDef[3].ball(Vec3(2, 5, 0, 0)))
        m.remove_joint(t)
        if m.joint_is_valid(t) or m.joint_is_valid(j):
            raised += 1
    s.eqi(raised, 4, "ids: an old id never names a new joint")
    s.check(len(m.joint_records) <= 65, "ids: records are used again: " + String(len(m.joint_records)))


def crowd(mut s: Suite) raises:
    """Eight dolls lowered onto two planes and raised again and again. The
    joints give 3.1 cm where the dolls hit the floor also when none of them
    changes its dimension."""
    var m = MixedWorld(Vec3(0, -G, 0, 0))
    _ = m.add_2d(Poly2.box(40, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static)
    var second = m.add_plane(Plane3.xy(4))
    _ = m.add_2d(Poly2.box(40, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static, 1, second)
    _ = m.add_3d(Shape3.box(40, 0.5, 10), Vec3(0, -0.5, 0, 0), Quat.identity(), Motion.static)
    var dolls = List[Doll]()
    for i in range(8):
        dolls.append(Doll(m, Vec3(Real(i) * 3 - 10, 2, Real(0.1) if i % 2 == 0 else Real(4.1), 0), leaning()))
    var changed = 0
    var refused = 0
    var split = 0
    var e: Real = 0
    for t in range(600):
        if t % 25 == 24:
            var i = (t // 25) % 8
            var code: DimChange
            if dolls[i].dim(m) == 3:
                code = m.lower_joined(dolls[i].parts[t % 11], 0 if i % 2 == 0 else second)
            else:
                code = m.raise_joined(dolls[i].parts[t % 11])
            if code == DimChange.ok:
                changed += 1
            else:
                refused += 1
        m.step(DT)
        for i in range(8):
            if dolls[i].dim(m) == 0:
                split += 1
            e = max(e, dolls[i].worst(m))
    var ok = True
    for i in range(8):
        ok = ok and dolls[i].finite(m)
    s.eqi(split, 0, "crowd: no doll is ever in two dimensions")
    s.check(changed >= 8, "crowd: " + String(changed) + " changes, " + String(refused) + " refused")
    s.check(ok and e < 0.05, "crowd: 80 joints hold through them: " + String(e))


def main() raises:
    var s = Suite("dim_joint_group")
    round_trip(s)
    on_the_plane(s)
    all_or_none(s)
    every_kind(s)
    drives(s)
    same_bits(s)
    ranges(s)
    settings(s)
    sheet(s)
    geared(s)
    planes(s)
    ids(s)
    crowd(s)
    s.finish()
