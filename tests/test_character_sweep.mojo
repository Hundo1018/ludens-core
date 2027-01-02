# tier: integration
"""ROADMAP 17.1 seam: the character controller's sweep backend.

`ShapeSweep` (exact capsule / box sweep) against `RaySweep` (rays from the
shape's leading surface, the raycast-controller approximation) on the same
scenes; each scene is built by a function so both backends get an identical
copy. A tolerance per check is the sampling error measured in the probe run
(written next to it), not a guess.

Ordinary: flat walk, 20-degree ramp, 60-degree ramp, 0.2 step, 0.6 block,
walking into a wall, a jump under a ceiling.
Integration: kinematic platform, pushing a light dynamic box, a bumpy
triangle-mesh floor, heightfield hills, a staircase, the box shape.
Extreme: a V-shaped crack between two walls, an 85-degree slope, a 20 m
fall, 30 m/s into a 0.1 m wall, 400 random sweeps against a cluttered scene
(rays never report a hit earlier than the true sweep), and the known limit:
a 5 mm ball fits between the rays."""

from harness.runner import Suite
from std.math import tan, sqrt
from geometry.trig import sin, cos
from geometry.vec import Real, Vec3, length, dot
from geometry.quat import Quat
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from gameplay.character import (
    CharacterControllerOf,
    CharacterConfig,
    CharacterSweep,
    ShapeSweep,
    RaySweep,
)
from collision.walk_scene import WalkFilter, WalkShape

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)
comptime ZERO = Vec3(0, 0, 0, 0)
comptime START_Y: Real = 0.92  # foot 0.02 above y = 0 (hh 0.6 + r 0.3)
comptime SCENE = ContactScene6[QuatBody6]


def _st(p: Vec3) -> QuatBody6:
    return QuatBody6.at_rest(p, Inertia3.box(1, 1, 1, 1))


def _floor() -> SCENE:
    var sc = SCENE()
    _ = sc.add(_st(Vec3(0, -1, 0, 0)), Vec3(40, 1, 40, 0), True)
    return sc^


def _wedge(x0: Real, length_x: Real, rise: Real) -> List[Real]:
    var v = List[Real]()
    for z in range(2):
        var zz = Real(z * 4 - 2)
        for p in [(x0, Real(0)), (x0 + length_x, Real(0)), (x0 + length_x, rise)]:
            v.append(p[0])
            v.append(p[1])
            v.append(zz)
    return v^


# ------------------------------------------------------------------ scenes
# id: 0 flat, 1 ramp20, 2 ramp60, 3 step02, 4 block06, 5 wall, 6 ceiling,
# 7 platform, 8 push, 9 mesh, 10 heightfield, 11 stairs, 12 crack,
# 13 slope85, 14 fall, 15 fast wall, 16 pole


def _scene(id: Int) raises -> SCENE:
    var sc = _floor()
    if id == 1:
        _ = sc.add_hull(_st(ZERO), _wedge(1, 4, 4 * tan(Real(0.349066))), True)
    elif id == 2:
        _ = sc.add_hull(_st(ZERO), _wedge(1, 2, 2 * tan(Real(1.047198))), True)
    elif id == 3:
        _ = sc.add(_st(Vec3(3, 0.1, 0, 0)), Vec3(1.5, 0.1, 2, 0), True)
    elif id == 4:
        _ = sc.add(_st(Vec3(3, 0.3, 0, 0)), Vec3(1.5, 0.3, 2, 0), True)
    elif id == 5:
        _ = sc.add(_st(Vec3(1.5, 1, 0, 0)), Vec3(0.2, 1, 3, 0), True)
    elif id == 6:
        _ = sc.add(_st(Vec3(0, 2.5, 0, 0)), Vec3(3, 0.5, 3, 0), True)
    elif id == 7:
        var pid = sc.add(_st(Vec3(0, 0.1, 0, 0)), Vec3(3, 0.1, 3, 0), False)
        sc.set_kinematic(pid)
        sc.set_velocity(pid, Vec3(1, 0, 0, 0), ZERO)
    elif id == 8:
        _ = sc.add(
            QuatBody6.at_rest(Vec3(1.2, 0.25, 0, 0), Inertia3.box(1, 0.25, 0.25, 0.25)),
            Vec3(0.25, 0.25, 0.25, 0),
            False,
        )
    elif id == 9:
        # bumpy triangle mesh over x in [-2, 10], z in [-3, 3], 0.5 m cells,
        # bumps up to 6 cm (walkable everywhere)
        var verts = List[Real]()
        var idx = List[Int]()
        var nx = 25
        var nz = 13
        for k in range(nz):
            for i in range(nx):
                var x = -2 + Real(i) * 0.5
                var z = -3 + Real(k) * 0.5
                verts.append(x)
                verts.append(0.03 + 0.03 * sin(x * 2.1) * cos(z * 1.7))
                verts.append(z)
        for k in range(nz - 1):
            for i in range(nx - 1):
                var a = k * nx + i
                idx.append(a)
                idx.append(a + nx)
                idx.append(a + 1)
                idx.append(a + 1)
                idx.append(a + nx)
                idx.append(a + nx + 1)
        _ = sc.add_trimesh(_st(ZERO), verts, idx)
    elif id == 10:
        var h = List[Real]()
        var n = 41
        for k in range(n):
            for i in range(n):
                var x = -10 + Real(i) * 0.5
                var z = -10 + Real(k) * 0.5
                h.append(0.4 * sin(x * 0.5) * cos(z * 0.4) + 0.4)
        _ = sc.add_heightfield(_st(ZERO), h, n, n, 0.5, -10, -10)
    elif id == 11:
        for k in range(6):
            var top = Real(k + 1) * 0.15
            _ = sc.add(_st(Vec3(2 + Real(k) * 0.4 + 2, top / 2, 0, 0)), Vec3(2, top / 2, 2, 0), True)
    elif id == 12:
        # two walls meeting at x = 2 in a 60-degree V opening toward -x
        var half_ang = Real(0.5235988)
        for sgn in [Real(-1), Real(1)]:
            var q = Quat.from_axis_angle(Vec3(0, 1, 0, 0), sgn * half_ang)
            var c = Vec3(2 - 1.5 * cos(half_ang), 1, sgn * 1.5 * sin(half_ang), 0)
            var b = QuatBody6.at_rest(c, Inertia3.box(1, 1, 1, 1))
            b.q = q
            _ = sc.add(b^, Vec3(1.5, 1, 0.1, 0), True)
    elif id == 13:
        _ = sc.add_hull(_st(ZERO), _wedge(1, 0.3, 0.3 * tan(Real(1.48353))), True)
    elif id == 15:
        _ = sc.add(_st(Vec3(3, 1.5, 0, 0)), Vec3(0.05, 1.5, 3, 0), True)
    elif id == 16:
        _ = sc.add_capsule(_st(Vec3(1.5, 1.5, 0.057, 0)), 0.02, 1.4, True)
    return sc^


@fieldwise_init
struct Run(Copyable, Movable):
    var pos: Vec3
    var grounded: Bool
    var top: Real  # highest capsule top over the run
    var min_x_wall: Real  # largest x of the capsule's front over the run
    var box_x: Real  # x of body 1 at the end (push scene)


def _drive[S: CharacterSweep](id: Int, box_rounding: Real = -1) raises -> Run:
    var sc = _scene(id)
    var start = Vec3(0, START_Y, 0, 0)
    var walk = Vec3(2, 0, 0, 0)
    var steps = 90
    var step_scene = False
    if id == 7:
        start = Vec3(0, START_Y + 0.2, 0, 0)
        walk = ZERO
        steps = 65
        step_scene = True
    elif id == 8:
        steps = 60
        step_scene = True
    elif id == 6:
        walk = ZERO
        steps = 64
    elif id == 9:
        start = Vec3(0, START_Y + 0.1, 0, 0)
        steps = 180
    elif id == 10:
        start = Vec3(-8, 2.0, -1, 0)
        walk = Vec3(2, 0, 0.5, 0)
        steps = 240
    elif id == 11:
        steps = 180
    elif id == 12:
        steps = 120
    elif id == 14:
        start = Vec3(5, 20, 5, 0)
        walk = ZERO
        steps = 180
    elif id == 15:
        walk = Vec3(30, 0, 0, 0)
        steps = 30
    elif id == 16:
        steps = 60
    var c = CharacterControllerOf[3, S](start, CharacterConfig.default(), box_rounding)
    var top = Real(-1e9)
    var front = Real(-1e9)
    for k in range(steps):
        var jump = Real(6) if (id == 6 and k == 3) else Real(0)
        c.update(sc, walk, jump, DT, G)
        if step_scene:
            sc.step_soft(DT, G)
        top = max(top, c.position[1] + 0.9)
        front = max(front, c.position[0] + 0.3)
    var bx = sc.bset.bodies[1].position()[0] if len(sc.bset.bodies) > 1 else Real(0)
    return Run(c.position, c.on_ground, top, front, bx)


def _fmt(v: Real) -> String:
    return String(Float64(Int(Float64(v) * 1e4)) / 1e4)


def _pair(mut s: Suite, id: Int, name: String, tol: Real, box_rounding: Real = -1) raises -> Tuple[Run, Run]:
    var a = _drive[ShapeSweep](id, box_rounding)
    var b = _drive[RaySweep](id, box_rounding)
    var d = length(a.pos - b.pos)
    s.check(
        d <= tol,
        name + ": landing within " + String(Float64(tol)) + " m (diff " + _fmt(d) + "; shape " + _fmt(a.pos[0]) + ", " + _fmt(a.pos[1])
        + " ray " + _fmt(b.pos[0]) + ", " + _fmt(b.pos[1]) + ")",
    )
    s.check(a.grounded == b.grounded, name + ": same grounded state")
    print("  " + name + ": diff " + _fmt(d) + " m (shape " + _fmt(a.pos[0]) + ", " + _fmt(a.pos[1]) + "; ray " + _fmt(b.pos[0]) + ", " + _fmt(b.pos[1]) + ")")
    return (a^, b^)


def _rng(mut state: UInt64) -> Real:
    state = state * 6364136223846793005 + 1442695040888963407
    return Real(Float64(state >> 11) / Float64(UInt64(1) << 53))


def main() raises:
    var s = Suite("character_sweep")

    # ---- ordinary ----
    _ = _pair(s, 0, "flat floor", 1e-4)
    var r1 = _pair(s, 1, "20-degree ramp", 0.02)
    s.check(r1[1].pos[1] > 1.2, "ray backend climbs the ramp too")
    var r2 = _pair(s, 2, "60-degree ramp", 0.02)
    s.check(r2[1].pos[0] < 1.2, "ray backend is stopped by the steep ramp")
    var r3 = _pair(s, 3, "0.2 step", 0.02)
    s.check(r3[1].pos[1] - 0.9 > 0.17, "ray backend steps up 0.2")
    var r4 = _pair(s, 4, "0.6 block", 0.02)
    s.check(r4[1].pos[0] < 1.3, "ray backend is blocked by 0.6")
    var r5 = _pair(s, 5, "wall", 0.02)
    s.check(r5[1].min_x_wall <= 1.3 + 1e-3, "ray backend never enters the wall (front " + _fmt(r5[1].min_x_wall) + ")")
    var r6 = _pair(s, 6, "jump under ceiling", 0.02)
    s.check(r6[1].top <= 2.0 + 1e-3, "ray backend: head stays under the ceiling (" + _fmt(r6[1].top) + ")")
    s.check(abs(r6[0].top - r6[1].top) <= 0.01, "same jump apex under the ceiling")

    # ---- integration ----
    var r7 = _pair(s, 7, "kinematic platform", 0.02)
    s.almost(Float64(r7[1].pos[0]), Float64(r7[0].pos[0]), "ray backend rides the platform as far", 0.02)
    # A capsule's side against a box face touches along a line; where on it
    # the push impulse lands is a free choice (the shape sweep's GJK takes
    # the face's top corner, the ray sweep the point level with the ray),
    # and the box then tips differently: compare what the push does, not
    # where a tumbling box ends up.
    var p8s = _drive[ShapeSweep](8)
    var p8r = _drive[RaySweep](8)
    s.check(p8s.box_x > 1.7 and p8r.box_x > 1.7, "both push the light box at least 0.5 m (" + _fmt(p8s.box_x) + ", " + _fmt(p8r.box_x) + ")")
    var r9 = _pair(s, 9, "bumpy triangle mesh", 0.03)
    s.check(r9[1].pos[0] > 5.5, "ray backend crosses the mesh")
    var r10 = _pair(s, 10, "heightfield hills", 0.05)
    s.check(r10[1].grounded, "ray backend ends on the hills")
    var r11 = _pair(s, 11, "staircase of 0.15 steps", 0.03)
    s.check(r11[1].pos[1] - 0.9 > 0.85, "ray backend climbs the stairs (foot " + _fmt(r11[1].pos[1] - 0.9) + ")")
    _ = _pair(s, 0, "box shape, flat floor", 1e-4, 0.02)
    _ = _pair(s, 3, "box shape, 0.2 step", 0.02, 0.02)
    _ = _pair(s, 5, "box shape, wall", 0.02, 0.02)
    # rounding 0 / 0.02 / 0.05 on the 0.2 step: 0.02 used to stop on the
    # step's corner with the shape sweep too (rise_to < skin rule), 0.05
    # used to sink at x = 0.87 (#266)
    var b0 = _pair(s, 3, "box shape r=0, 0.2 step", 0.02, 0.0)
    var b5 = _pair(s, 3, "box shape r=0.05, 0.2 step", 0.02, 0.05)
    s.check(b0[0].pos[0] > 2.9 and b5[0].pos[0] > 2.9, "box shape: the shape sweep climbs the 0.2 step at rounding 0 and 0.05")

    # #266: a rounded box cast down onto a floor at 301 places along x;
    # every hit normal must point up (one at x = 0.866 pointed down)
    var fl = _scene(3)
    var bad = 0
    var shp = ShapeSweep()
    for k in range(301):
        var at = Vec3(0.5 + Real(k) * 0.002, 0.91, 0, 0)
        var h = shp.cast(fl, WalkShape[3](Vec3(0, 1, 0, 0), 0.6, 0.3, 0.05, Quat.identity()), at, Vec3(0, -1, 0, 0), 0.27, WalkFilter.all())
        if not h.hit or h.normal[1] < 0.99:
            bad += 1
    s.eqi(bad, 0, "#266: shape_cast down onto the floor reports an up normal at all 301 places")

    # ---- extreme ----
    var r12 = _pair(s, 12, "V-shaped crack", 0.03)
    s.check(r12[1].pos[0] < 2, "ray backend stays out of the crack's apex")
    var r13 = _pair(s, 13, "85-degree slope", 0.02)
    s.check(r13[1].pos[1] < START_Y + 0.3, "ray backend does not climb 85 degrees")
    var r14 = _pair(s, 14, "20 m fall", 0.02)
    s.check(r14[1].grounded and abs(r14[1].pos[1] - 0.9) < 0.03, "ray backend lands on the floor")
    var r15 = _pair(s, 15, "30 m/s into a 0.1 m wall", 0.02)
    s.check(r15[1].min_x_wall <= 2.95 + 1e-3, "ray backend does not tunnel (front " + _fmt(r15[1].min_x_wall) + ")")

    # random sweeps: rays never hit earlier than the true sweep
    var sc = _floor()
    var st: UInt64 = 0x1234567
    for _ in range(40):
        var p = Vec3(_rng(st) * 16 - 8, _rng(st) * 4, _rng(st) * 16 - 8, 0)
        var k = Int(_rng(st) * 3)
        if k == 0:
            _ = sc.add(_st(p), Vec3(0.2 + _rng(st), 0.2 + _rng(st), 0.2 + _rng(st), 0), True)
        elif k == 1:
            _ = sc.add_sphere(_st(p), 0.2 + _rng(st) * 0.8, True)
        else:
            _ = sc.add_capsule(_st(p), 0.1 + _rng(st) * 0.4, 0.2 + _rng(st), True)
    var capsule = WalkShape[3](Vec3(0, 1, 0, 0), 0.6, 0.3, -1, Quat.identity())
    var shape = ShapeSweep()
    var ray = RaySweep()
    var f = WalkFilter.all()
    var both = 0
    var earlier = 0
    var ray_missed = 0
    var late = List[Real]()
    for _ in range(400):
        var a = Vec3(_rng(st) * 16 - 8, 0.5 + _rng(st) * 3, _rng(st) * 16 - 8, 0)
        var mid = a + Vec3(0, 0.6, 0, 0)
        var d = Vec3(_rng(st) * 2 - 1, _rng(st) * 2 - 1, _rng(st) * 2 - 1, 0)
        d = d / length(d)
        var hs = shape.cast(sc, capsule, mid, d, 4, f)
        var hr = ray.cast(sc, capsule, mid, d, 4, f)
        if hs.hit and hr.hit:
            both += 1
            if hr.t < hs.t - 1e-3:
                earlier += 1
            late.append(hr.t - hs.t)
        elif hs.hit and not hr.hit:
            ray_missed += 1
        elif hr.hit and not hs.hit:
            earlier += 1
    sort(late)
    var p50 = late[len(late) // 2] if len(late) > 0 else Real(0)
    var p95 = late[(len(late) * 95) // 100] if len(late) > 0 else Real(0)
    var worst = late[len(late) - 1] if len(late) > 0 else Real(0)
    print(
        "  random sweeps: " + String(both) + " hit by both, ray late p50 " + _fmt(p50) + " p95 " + _fmt(p95) + " worst " + _fmt(worst)
        + " m, rays missed " + String(ray_missed)
    )
    s.check(both > 100, "random sweeps: enough hits by both (" + String(both) + ")")
    s.eqi(earlier, 0, "random sweeps: the ray backend never hits earlier than the true sweep")
    s.check(
        p95 <= 0.01,
        "random sweeps: 95 % of ray hits within 1 cm of the true sweep (p50 " + _fmt(p50) + ", p95 " + _fmt(p95) + ", worst "
        + _fmt(worst) + " m, glancing)",
    )
    s.check(
        ray_missed * 20 <= both + ray_missed,
        "random sweeps: rays miss at most 5 % of true hits (" + String(ray_missed) + " of " + String(both + ray_missed) + ")",
    )

    # known limit: an obstacle smaller than the ray spacing. A capsule swept
    # 3 m along x toward a 5 mm ball placed at 42 points of its front (7
    # heights x 6 offsets across): the shape sweep hits every one, the rays
    # miss some.
    var dot_hits = 0
    var dot_ray_miss = 0
    for iy in range(7):
        for iz in range(6):
            var ps = _floor()
            var y = Real(0.15) + Real(iy) * 0.25
            var z = Real(-0.27) + Real(iz) * 0.108
            _ = ps.add_sphere(_st(Vec3(1.5, y, z, 0)), 0.005, True)
            var mid = Vec3(0, 1, 0, 0)
            var hs = shape.cast(ps, capsule, mid, Vec3(1, 0, 0, 0), 3, f)
            var hr = ray.cast(ps, capsule, mid, Vec3(1, 0, 0, 0), 3, f)
            if hs.hit and hs.body == 1:
                dot_hits += 1
                if not (hr.hit and hr.body == 1):
                    dot_ray_miss += 1
    print("  5 mm ball at 42 points: shape hits " + String(dot_hits) + ", rays miss " + String(dot_ray_miss))
    # 40 = every point within r + 5 mm of the capsule's profile seen along x
    # (at y = 0.15 the two outer offsets, |z| = 0.27 > 0.175, are outside)
    s.eqi(dot_hits, 40, "the shape sweep hits the 5 mm ball at the 40 points inside its profile")
    s.check(dot_ray_miss > 0, "known limit, recorded: the rays miss a 5 mm ball at " + String(dot_ray_miss) + " points")

    s.finish()
