# tier: integration
"""The functions of `World[D]` that move, push, wake and set up one body
(ROADMAP 17.103, 17.107 step 3), D = 2 and D = 3. They mean what they mean in
`ContactScene6`. dt = 1/60.

  1. `World[2]` given 300 random calls over 600 steps
     (`set_transform`, `set_velocity`, `move_to`, forces, impulses, filters,
     gravity scale, `drop_through`, tiles) has the recorded hash in every step.
     The recording is from when the separate 2D world `World2`, now deleted,
     gave the same hashes. With FMA only the places after half a second are
     compared, to 1 cm.
  2. `wake`, `is_sleeping`, `set_can_sleep`: the whole island, no other.
  3. `set_sleep_thresholds`: of one body, below 0 the world's again.
  4. `set_transform`: places the body's origin, keeps the velocity, wakes its
     island, what stood on it and what it comes to; the pose it has already
     wakes nobody. The lowest box of a tower of ten put beside it does not
     jump.
  5. `move_to`: a kinematic body is at the target after the step, centre of
     mass off the origin, turned by up to 2 rad. Sent to where it is, it is at
     rest and what stands on it sleeps, 50 m from the origin too.
  6. `add_force`, `add_torque`, `apply_impulse`, `apply_angular_impulse`: the
     change of speed is the one the mass says, for one step; locked axes stay
     still; static and kinematic bodies ignore them. Nothing at all wakes
     nobody. `wake=False` lets a body fall asleep under it, and a sleeper
     ignores it for good.
  7. `set_velocity`: 0 wakes nobody, the rest does.
  8. `set_filter`, `set_gravity_scale`, `drop_through`, `set_tile`: a sleeping
     body falls when they take its support away.
  9. Where a body is and how it is set up: `position` is the origin and
     `center` the centre of mass, `velocity_at` is that of a point that turns
     with the body, `body_count` and `id_of` follow a removal,
     `set_friction(0)` lets a box that sleeps on a slope slide, `set_damping`
     slows it, `set_restitution` throws it back, `set_one_way` lets it up
     through a platform and holds it from above. Bad values raise.
 10. A removed body and numbers that are not finite raise in every one of
     them, and nothing changes.
"""

from std.math import cos, inf, nan, sin
from std.time import perf_counter_ns
from geometry.vec import Real, Vec2, Vec3
from geometry.quat import Quat
from harness.runner import Suite
from scheduler.rng import Pcg32
from physics2d.shape2d import Poly2, Rot2
from physics2d.tile2d import TileGrid2, Tile
from physics2d.dim_joint import JointDef
from physics2d.dim_math import ang_speed, rot_rotate, vlen
from physics2d.dim_world import World, Shape3, BodyId, VT, BT, RotT, ShapeT, rot_identity
from physics2d.motion import Motion

comptime DT: Real = Real(1) / 60


def vec[D: Int](x: Real, y: Real, z: Real = 0) -> VT[D]:
    comptime if D == 2:
        return rebind[VT[D]](Vec2(x, y))
    else:
        return rebind[VT[D]](Vec3(x, y, z, 0))


def turn[D: Int](a: Real) -> RotT[D]:
    comptime if D == 2:
        return rebind[RotT[D]](Rot2(cos(a), sin(a)))
    else:
        return rebind[RotT[D]](Quat(0, 0, sin(a / 2), cos(a / 2)))


def spin[D: Int](a: Real) -> BT[D]:
    var out = BT[D](0)
    comptime if D == 2:
        out[0] = a
    else:
        out[2] = a
    return out


def box[D: Int](hx: Real, hy: Real, hz: Real) -> ShapeT[D]:
    comptime if D == 2:
        return rebind[ShapeT[D]](Poly2.box(hx, hy))
    else:
        return rebind[ShapeT[D]](Shape3.box(hx, hy, hz))


def crate[D: Int](mut w: World[D], x: Real, y: Real) raises -> BodyId:
    return w.add_body(box[D](0.5, 0.5, 0.5), vec[D](x, y), rot_identity[D](), Motion.dynamic)


def floor[D: Int](mut w: World[D]) raises -> BodyId:
    return w.add_body(box[D](60, 0.5, 5), vec[D](0, -0.5), rot_identity[D](), Motion.static)


def settle[D: Int](mut w: World[D], limit: Int) -> Int:
    """Steps until every body sleeps; returns how many are left awake."""
    var t = 0
    while w.awake_count() > 0 and t < limit:
        w.step(DT)
        t += 1
    return w.awake_count()


def steps[D: Int](mut w: World[D], n: Int):
    for _ in range(n):
        w.step(DT)


# ----------------------------------------------------------------------
# 1. against a recording


@no_inline
def square_minus(a: Real, b: Real) -> Real:
    return a * a - b


def built_with_fma() -> Bool:
    """True if this build rounds `a * a - b` once: 2^-24 is left of
    (1 + 2^-12)^2 - (1 + 2^-11), which is 0 when the square is rounded first."""
    var one: Real = 1 if perf_counter_ns() > 0 else 2  # not known to the compiler
    return square_minus(one + Real(1) / 4096, 1 + Real(1) / 2048) != 0


# what `check_random_calls` gave in both worlds, seeds 1 to 3
def recorded_steps() -> List[UInt64]:
    """The hashes of all steps, folded into one."""
    return [12328740952823717265, 508523232582450137, 17974640282277394398]


def recorded_half() -> List[Int]:
    """The x and y of the 20 bodies after 30 steps, mm."""
    return [
        -9876, 329, 8292, 853, 4433, 1815, 2108, 1395, -3073, 3818, -1144, 4740, 6866, 5740, -4429, 6740, -3428, 7740, 3440, 4334, -273, 9191, -8732, 10740, -5776, 11740, -7215, 12377, -2477, 6471, -3693, 14740, -5073, 15740, -158, 19302, -7525, 17740, -6562, 18740,
        -2674, 377, 4678, 974, -9929, 1740, 9094, 3561, -8441, 4396, 480, 4740, 5272, 5740, 7047, 6547, 4054, 7740, 5043, 8740, -1037, 9656, -469, 10884, -7491, 11740, 8275, 12740, 1021, 13740, 8525, 14740, 7430, 15965, -4398, 16740, 3451, 17611, 2730, 19532,
        -5590, 473, -5102, 2143, -3091, 3839, -1912, 2525, 3919, 3740, -8055, 4740, 8878, 5740, 6353, 6740, -3886, 7740, -8407, 8740, -3767, 9740, 8424, 10740, -5572, 11740, -1077, 12740, -4466, 13740, 9002, 14740, 6485, 15740, 8794, 16740, -804, 2013, 7854, 18740,
    ]


def check_random_calls(mut s: Suite) raises:
    var fma = built_with_fma()
    var all_steps = recorded_steps()
    var after_half = recorded_half()
    for seed in range(1, 4):
        var a = World[2](Vec2(0, -10))
        a.continuous = False  # recorded without the sweep
        var ia = List[BodyId]()
        var rng = Pcg32.seeded(UInt64(seed))

        def r(mut rng: Pcg32) -> Real:
            return Real(rng.next_f32())

        def add(mut a: World[2], mut ia: List[BodyId], shape: Poly2, pos: Vec2, motion: Motion) raises:
            ia.append(a.add_body(shape, pos, Rot2.identity(), motion))

        add(a, ia, Poly2.box(20, 0.5), Vec2(0, -0.5), Motion.static)
        add(a, ia, Poly2.box(2, 0.2), Vec2(-6, 2), Motion.kinematic)
        for k in range(20):
            var shape = Poly2.box(0.3 + r(rng) * 0.4, 0.3 + r(rng) * 0.4) if k % 3 > 0 else Poly2.circle(Vec2(0, 0), 0.2 + r(rng) * 0.4)
            add(a, ia, shape, Vec2(r(rng) * 20 - 10, 1 + Real(k)), Motion.dynamic)
        var g = TileGrid2(Vec2(4, 2), 1, 6, 2)
        for x in range(6):
            g.set(x, 0, Tile.one_way if x % 2 == 0 else Tile.solid)
        a.set_tiles(g^)
        for k in range(2, 22):
            a.set_can_sleep(ia[k], False)
        var steps_hash: UInt64 = 0
        var apart: Real = 0
        for t in range(600):
            if t % 2 == 0:
                var k = 2 + Int(rng.next_u32() % 20)
                var x = r(rng) * 2 - 1
                var y = r(rng) * 2 - 1
                var i = ia[k]
                var what = Int(rng.next_u32() % 11)
                if what == 0:
                    a.set_transform(i, Vec2(x * 10, 5 + y * 3), Rot2(cos(x * 3), sin(x * 3)))
                elif what == 1:
                    a.set_velocity(i, Vec2(x * 10, y * 10), x * 5)
                elif what == 2:
                    a.add_force(i, Vec2(x * 100, y * 100))
                elif what == 3:
                    a.add_torque(i, x * 50)
                elif what == 4:
                    a.apply_impulse(i, Vec2(x * 3, y * 3), a.c[i.slot] + Vec2(y, x) * 0.3)
                elif what == 5:
                    var mask: UInt32 = 0xFFFFFFFF if x > 0 else 1
                    var category: UInt32 = 1 if y > 0 else 3
                    a.set_filter(i, category, mask)
                elif what == 6:
                    a.set_gravity_scale(i, 1 + y)
                elif what == 7:
                    a.drop_through(i, 15)
                elif what == 8:
                    var kind = [Tile.empty, Tile.solid, Tile.one_way][k % 3]
                    a.set_tile(k % 6, t % 2, kind)
                elif what == 9:
                    a.wake(i)
                else:
                    a.add_force(ia[0], Vec2(5, 5))
            var target = Vec2(-6 + sin(Real(t) * 0.02) * 3, 2 + sin(Real(t) * 0.05))
            a.move_to(ia[1], target, Rot2.identity(), DT)
            a.step(DT)
            steps_hash = (steps_hash ^ a.hash()) * 0x100000001B3
            if t == 29:
                for k in range(20):
                    var at = a.c[ia[k + 2].slot]
                    for axis in range(2):
                        apart = max(apart, abs(at[axis] - Real(after_half[(seed - 1) * 40 + 2 * k + axis]) * 0.001))
        var tag = "300 random calls, seed " + String(seed)
        s.check(steps_hash == all_steps[seed - 1] or fma, tag + ": the hash over all steps, " + String(steps_hash))
        s.check(apart < 0.0105, tag + ": " + String(apart) + " m from the recorded places after half a second")


# ----------------------------------------------------------------------


def check_wake[D: Int](mut s: Suite, tag: String) raises:
    # 2
    var w = World[D](vec[D](0, -10))
    var ground = floor(w)
    var lift = w.add_body(box[D](0.5, 0.5, 0.5), vec[D](20, 3), rot_identity[D](), Motion.kinematic)
    var low = crate(w, 0, 0.5)
    var mid = crate(w, 0, 1.5)
    var top = crate(w, 0, 2.5)
    var other = crate(w, 5, 0.5)
    s.check(not w.is_sleeping(low), tag + "a new body is not asleep")
    s.eqi(settle(w, 240), 0, tag + "a tower and a box sleep")
    s.check(w.is_sleeping(low) and w.is_sleeping(top) and w.is_sleeping(other), tag + "is_sleeping says so")
    s.check(not w.is_sleeping(ground) and not w.is_sleeping(lift), tag + "a static and a kinematic body are never asleep")
    w.wake(ground)
    w.wake(lift)
    s.eqi(w.awake_count(), 0, tag + "waking those does nothing")
    w.wake(top)
    s.check(not w.is_sleeping(low) and not w.is_sleeping(mid) and not w.is_sleeping(top), tag + "wake: the whole tower")
    s.check(w.is_sleeping(other), tag + "wake: not the box beside it")
    steps(w, 28)
    w.wake(low)
    steps(w, 28)
    s.eqi(w.awake_count(), 3, tag + "wake on an awake body starts its half second anew")
    s.eqi(settle(w, 60), 0, tag + "then the tower sleeps again")
    w.set_can_sleep(mid, False)
    s.eqi(w.awake_count(), 3, tag + "set_can_sleep off wakes the tower")
    steps(w, 240)
    s.eqi(w.awake_count(), 3, tag + "and none of it sleeps in 4 s")
    w.set_can_sleep(mid, True)
    s.eqi(settle(w, 60), 0, tag + "set_can_sleep on: it sleeps again")


def check_thresholds[D: Int](mut s: Suite, tag: String) raises:
    # 3. four boxes that drift or turn slowly in free space
    var w = World[D](vec[D](0, 0))
    var ids = List[BodyId]()
    for k in range(4):
        ids.append(crate(w, Real(k) * 5, 0))
        w.set_velocity(ids[k], vec[D](0.1 if k < 3 else Real(0), 0), spin[D](0.1 if k == 3 else Real(0)))
    w.set_sleep_thresholds(ids[1], 0.2, -1)
    w.set_sleep_thresholds(ids[3], -1, 0.2)
    steps(w, 60)
    s.check(not w.is_sleeping(ids[0]) and w.is_sleeping(ids[1]) and not w.is_sleeping(ids[2]) and w.is_sleeping(ids[3]),
        tag + "at 0.1 m/s or 0.1 rad/s only the two with a threshold of 0.2 sleep")
    w.wake(ids[1])
    w.set_velocity(ids[1], vec[D](0.1, 0), BT[D](0))
    w.set_sleep_thresholds(ids[1], -1, -1)
    w.set_sleep_thresholds(ids[2], 0, 0)
    w.set_velocity(ids[2], vec[D](1e-3, 0), BT[D](0))
    steps(w, 60)
    s.check(not w.is_sleeping(ids[1]), tag + "below 0: the threshold of the world again")
    s.check(not w.is_sleeping(ids[2]), tag + "0: a body at 1 mm/s stays awake")


def check_transform[D: Int](mut s: Suite, tag: String) raises:
    # 4
    var w = World[D](vec[D](0, -10))
    _ = floor(w)
    var shelf = w.add_body(box[D](1, 0.1, 1), vec[D](0, 2.9), rot_identity[D](), Motion.static)
    var lift = w.add_body(box[D](1, 0.1, 1), vec[D](4, 2.9), rot_identity[D](), Motion.kinematic)
    var on_shelf = crate(w, 0, 3.5)
    var on_lift = crate(w, 4, 3.5)
    var low = crate(w, 8, 0.5)
    var top = crate(w, 8, 1.5)
    var idle = crate(w, 12, 0.5)
    s.eqi(settle(w, 240), 0, tag + "transform scene sleeps")
    w.set_transform(shelf, vec[D](0, 2.9), rot_identity[D]())
    w.set_transform(lift, vec[D](4, 2.9), rot_identity[D]())
    var angle = w.q[low.slot]
    w.set_transform(low, w.c[low.slot], angle)
    w.step(DT)
    s.eqi(w.awake_count(), 0, tag + "set_transform to the pose it has wakes nobody")
    w.set_transform(shelf, vec[D](0, 6), rot_identity[D]())
    s.check(not w.is_sleeping(on_shelf) and w.is_sleeping(on_lift), tag + "static shelf moved: the box on it wakes at once, no other")
    w.set_transform(lift, vec[D](12, 1.05), rot_identity[D]())
    s.check(not w.is_sleeping(on_lift), tag + "still kinematic shelf moved: the box on it wakes at once")
    w.step(DT)
    s.check(not w.is_sleeping(idle), tag + "and in the next step the box it was put into")
    w.set_transform(top, vec[D](16, 3), turn[D](0.3))
    s.check(not w.is_sleeping(low) and not w.is_sleeping(top), tag + "a sleeping box moved: its island wakes at once")
    s.check(vlen[D](w.c[top.slot] - vec[D](16, 3)) < 1e-6, tag + "and it is where it was put")
    w.set_transform(lift, vec[D](30, 5), rot_identity[D]())
    steps(w, 240)
    s.check(abs(w.c[on_shelf.slot][1] - 0.5) < 0.01 and abs(w.c[on_lift.slot][1] - 0.5) < 0.01, tag + "both boxes lie on the floor")
    s.eqi(w.awake_count(), 0, tag + "and everything sleeps again")
    # origin and centre of mass apart, moving
    var u = World[D](vec[D](0, 0))
    var odd: BodyId
    comptime if D == 2:
        odd = u.add_body(rebind[ShapeT[D]](Poly2.circle(Vec2(0.4, 0.3), 0.2)), vec[D](0, 0), rot_identity[D](), Motion.dynamic)
    else:
        odd = u.add_body(box[D](0.2, 0.3, 0.4), vec[D](0, 0), rot_identity[D](), Motion.dynamic)
    u.set_velocity(odd, vec[D](3, 1), spin[D](2))
    u.step(DT)
    u.set_transform(odd, vec[D](5, 6), turn[D](1))
    var arm = u.local_center[odd.slot]
    s.check(vlen[D](u.c[odd.slot] - rot_rotate[D](turn[D](1), arm) - vec[D](5, 6)) < 1e-6, tag + "set_transform places the origin, the centre of mass follows")
    s.check(abs(vlen[D](u.v[odd.slot]) - 3.1622777) < 1e-5 and abs(ang_speed[D](u.w[odd.slot]) - 2) < 1e-5, tag + "and keeps the velocity")
    # the impulses of its last contacts mean nothing at the new place
    var t = World[D](vec[D](0, -10))
    _ = floor(t)
    var ids = List[BodyId]()
    for k in range(10):
        ids.append(crate(t, 0, 0.5 + Real(k)))
    steps(t, 60)
    t.set_transform(ids[0], vec[D](5, 0.5), rot_identity[D]())
    var high: Real = 0
    for _ in range(30):
        t.step(DT)
        high = max(high, t.c[ids[0].slot][1])
    s.check(high < 0.505, tag + "the lowest box of a tower of ten put beside it does not jump: at most " + String(high))


def check_move_to[D: Int](mut s: Suite, tag: String) raises:
    # 5
    var far: Real = 0
    var askew: Real = 0
    var w = World[D](vec[D](0, -10))
    var p: BodyId
    comptime if D == 2:
        # centre of mass at (0.5, 0.25) of its frame
        p = w.add_body(rebind[ShapeT[D]](Poly2.circle(Vec2(0.5, 0.25), 0.5)), vec[D](1, 2), rot_identity[D](), Motion.kinematic)
    else:
        p = w.add_body(box[D](1, 0.2, 1), vec[D](1, 2), rot_identity[D](), Motion.kinematic)
    for k in range(24):
        var a = Real(k * k % 7) * 0.33 - 1  # up to 2 rad from one to the next
        var target = vec[D](sin(Real(k)) * 5, cos(Real(k)) * 5, Real(k % 3))
        w.move_to(p, target, turn[D](a), DT)
        w.step(DT)
        var arm = w.local_center[p.slot]
        far = max(far, vlen[D](w.c[p.slot] - rot_rotate[D](w.q[p.slot], arm) - target))
        askew = max(askew, vlen[D](rot_rotate[D](w.q[p.slot], vec[D](1, 0)) - rot_rotate[D](turn[D](a), vec[D](1, 0))))
    s.check(far < 1e-5 and askew < 1e-5, tag + "move_to: after the step it is at the target within " + String(far) + " m and " + String(askew) + " rad")
    # half a turn is further than one step can take it: it gets there anyway
    w.move_to(p, vec[D](0, 0), turn[D](0), DT)
    w.step(DT)
    for _ in range(3):
        w.move_to(p, vec[D](0, 0), turn[D](3.1), DT)
        w.step(DT)
    askew = vlen[D](rot_rotate[D](w.q[p.slot], vec[D](1, 0)) - rot_rotate[D](turn[D](3.1), vec[D](1, 0)))
    s.check(askew < 1e-5, tag + "move_to by 3.1 rad: there after at most 3 steps, off by " + String(askew))
    # sent to where it is, every step
    for x in [Real(0), 50.3]:
        var u = World[D](vec[D](0, -10))
        var lift = u.add_body(box[D](1, 0.2, 1), vec[D](x, 3), rot_identity[D](), Motion.kinematic)
        var goal = vec[D](x + 0.37, 3.21)
        var tilt = turn[D](0.05)
        for _ in range(10):
            u.move_to(lift, goal, tilt, DT)
            u.step(DT)
        var load = u.add_body(box[D](0.3, 0.3, 0.3), goal + vec[D](0, 0.5), tilt, Motion.dynamic)
        var t = 0
        while not u.is_sleeping(load) and t < 240:
            u.move_to(lift, goal, tilt, DT)
            u.step(DT)
            t += 1
        s.check(u.is_sleeping(load), tag + "a lift sent to where it is, " + String(x) + " m from the origin: the box on it sleeps after " + String(t) + " steps")
        u.move_to(lift, goal + vec[D](0.01, 0), tilt, DT)
        u.step(DT)
        s.check(not u.is_sleeping(load), tag + "sent on by 1 cm: it wakes")


def check_push[D: Int](mut s: Suite, tag: String) raises:
    # 6
    var w = World[D](vec[D](0, 0))
    var free = crate(w, 0, 0)
    var wall = w.add_body(box[D](0.5, 0.5, 0.5), vec[D](10, 0), rot_identity[D](), Motion.static)
    var lift = w.add_body(box[D](0.5, 0.5, 0.5), vec[D](20, 0), rot_identity[D](), Motion.kinematic)
    var rail = crate(w, 30, 0)
    w.set_axis_locks(rail, vec[D](1, 0), spin[D](1))
    var mass = w.mass[free.slot]
    var inertia = w.inertia[free.slot][0 if D == 2 else 2]
    w.add_force(free, vec[D](60, 0))
    w.add_force(free, vec[D](0, 120))
    w.add_torque(free, spin[D](60 * inertia))
    w.step(DT)
    var v = w.v[free.slot]
    s.check(abs(v[0] - 1 / mass) < 1e-5 and abs(v[1] - 2 / mass) < 1e-5, tag + "forces of one step add up: v = F dt / m")
    s.check(abs(ang_speed[D](w.w[free.slot]) - 1) < 1e-4, tag + "torque: w = T dt / I")
    w.step(DT)
    s.check(vlen[D](w.v[free.slot] - v) < 1e-6, tag + "and are gone in the next")
    w.set_velocity(free, vec[D](0, 0), BT[D](0))
    w.apply_impulse(free, vec[D](0, 2 * mass), w.c[free.slot] + vec[D](0.5, 0))
    s.check(abs(w.v[free.slot][1] - 2) < 1e-5 and abs(ang_speed[D](w.w[free.slot]) - mass / inertia) < 1e-3, tag + "impulse off the centre: v = J / m, w = r x J / I, at once")
    w.apply_angular_impulse(free, spin[D](-mass))
    s.check(ang_speed[D](w.w[free.slot]) < 1e-3, tag + "angular impulse takes the spin away")
    for id in [wall, lift]:
        w.add_force(id, vec[D](1e6, 0))
        w.add_torque(id, spin[D](1e6))
        w.apply_impulse(id, vec[D](1e6, 0), vec[D](0, 0))
        w.apply_angular_impulse(id, spin[D](1e6))
    w.add_force(rail, vec[D](600, 60))
    w.add_torque(rail, spin[D](600))
    w.apply_impulse(rail, vec[D](5, 0), vec[D](30, 3))
    w.apply_angular_impulse(rail, spin[D](5))
    w.step(DT)
    s.check(w.v[wall.slot][0] == 0 and w.v[lift.slot][0] == 0 and w.c[lift.slot][0] == 20, tag + "static and kinematic bodies ignore them")
    s.check(w.v[rail.slot][0] == 0 and ang_speed[D](w.w[rail.slot]) == 0 and w.v[rail.slot][1] > 0.5, tag + "locked axes stay still, the free one moves")
    # who wakes
    for how in range(4):
        var name = tag + ["add_force", "add_torque", "apply_impulse", "apply_angular_impulse"][how] + ": "

        def push(mut u: World[D], id: BodyId, how: Int, size: Real, wake: Bool) raises:
            if how == 0:
                u.add_force(id, vec[D](size, 0), wake)
            elif how == 1:
                u.add_torque(id, spin[D](size), wake)
            elif how == 2:
                u.apply_impulse(id, vec[D](size * DT, 0), u.c[id.slot], wake)
            else:
                u.apply_angular_impulse(id, spin[D](size * DT), wake)

        var u = World[D](vec[D](0, -10))
        _ = floor(u)
        var low = crate(u, 0, 0.5)
        var top = crate(u, 0, 1.5)
        var other = crate(u, 4, 0.5)
        s.eqi(settle(u, 240), 0, name + "three boxes sleep")
        push(u, top, how, 0, True)
        steps(u, 2)
        s.eqi(u.awake_count(), 0, name + "nothing at all wakes nobody")
        var before = u.hash()
        push(u, top, how, 5, False)
        steps(u, 2)
        s.check(u.awake_count() == 0 and u.hash() == before, name + "wake=False: a sleeper ignores it")
        u.wake(top)
        u.step(DT)
        s.check(vlen[D](u.v[top.slot]) < 0.02 and ang_speed[D](u.w[top.slot]) < 0.02, name + "also when it wakes later")
        s.eqi(settle(u, 60), 0, name + "they sleep again")
        push(u, top, how, 5, True)
        s.check(not u.is_sleeping(top) and not u.is_sleeping(low) and u.is_sleeping(other), name + "it wakes the island and no other")
        # pushed a little every step
        var slept = [False, False]
        for quiet in range(2):
            for _ in range(120):
                push(u, top, how, 0.1, quiet == 0)
                u.step(DT)
                slept[quiet] = slept[quiet] or u.is_sleeping(top)
        s.check(not slept[0] and slept[1], name + "a small push every step keeps it awake, with wake=False it falls asleep")
    # set_velocity
    var x = World[D](vec[D](0, -10))
    var ground = floor(x)
    var low = crate(x, 0, 0.5)
    var top = crate(x, 0, 1.5)
    s.eqi(settle(x, 240), 0, tag + "set_velocity: two boxes sleep")
    x.set_velocity(top, vec[D](0, 0), BT[D](0))
    x.set_velocity(ground, vec[D](3, 0), BT[D](0))
    x.step(DT)
    s.check(x.awake_count() == 0 and x.v[ground.slot][0] == 0, tag + "set_velocity: 0 wakes nobody, a static body ignores it")
    x.set_velocity(top, vec[D](0, 0), spin[D](0.5))
    s.check(not x.is_sleeping(top) and not x.is_sleeping(low), tag + "set_velocity: a spin wakes the island")
    x.set_axis_locks(top, vec[D](1, 0), BT[D](0))
    x.set_velocity(top, vec[D](3, 1), BT[D](0))
    s.check(x.v[top.slot][0] == 0 and x.v[top.slot][1] == 1, tag + "set_velocity: nothing along a locked axis")


def check_supports[D: Int](mut s: Suite, tag: String) raises:
    # 8. what holds a sleeping box is taken away by a setting
    for how in range(5):
        var name = tag + ["filter of the shelf", "filter of the box", "drop_through", "gravity scale", "sensor"][how] + ": "
        var w = World[D](vec[D](0, -10))
        _ = floor(w)
        var shelf = w.add_body(box[D](1, 0.1, 1), vec[D](0, 2.9), rot_identity[D](), Motion.static)
        w.one_way[shelf.slot] = how == 2
        w.set_filter(shelf, 2, 0xFFFFFFFF)
        var b = crate(w, 0, 3.5)
        var other = crate(w, 5, 0.5)
        s.eqi(settle(w, 240), 0, name + "two boxes sleep")
        steps(w, 30)
        if how == 0:
            w.set_filter(shelf, 4, 2)
        elif how == 1:
            w.set_filter(b, 1, 1)
        elif how == 2:
            w.drop_through(b, 20)
        elif how == 3:
            w.set_gravity_scale(b, 1)
            s.check(w.is_sleeping(b), name + "the value it has wakes nobody")
            w.set_gravity_scale(b, -1)
        else:
            w.set_sensor(shelf, True)
        s.check(not w.is_sleeping(b) and w.is_sleeping(other), name + "the box wakes at once, the other does not")
        steps(w, 90)
        var y = w.c[b.slot][1]
        s.check(y > 6 if how == 3 else abs(y - 0.5) < 0.01, name + "it " + ("rises" if how == 3 else "falls to the floor") + ", y = " + String(y))


def check_tiles(mut s: Suite) raises:
    # 8. tiles, 2D
    var w = World[2](Vec2(0, -10))
    _ = floor(w)
    var g = TileGrid2(Vec2(0, 2), 1, 8, 2)
    for x in range(8):
        g.set(x, 0, Tile.solid)
    w.set_tiles(g^)
    var ids = List[BodyId]()
    for x in [Real(1.5), 3.5, 6.5]:
        ids.append(w.add_body(Poly2.box(0.4, 0.4), Vec2(x, 3.4), Rot2.identity(), Motion.dynamic))
    s.eqi(settle(w, 240), 0, "tiles: three boxes sleep on a row")
    w.set_tile(1, 0, Tile.empty)
    s.check(not w.is_sleeping(ids[0]) and w.is_sleeping(ids[1]) and w.is_sleeping(ids[2]), "tiles: one taken away: the box on it wakes at once, no other")
    w.set_tile(3, 1, Tile.solid)
    s.check(not w.is_sleeping(ids[1]) and w.is_sleeping(ids[2]), "tiles: one put into a box wakes that box")
    w.set_tile(3, 1, Tile.empty)
    steps(w, 120)
    s.check(abs(w.c[ids[0].slot][1] - 0.4) < 0.01 and abs(w.c[ids[2].slot][1] - 3.4) < 0.01, "tiles: the first box fell through the hole, y = " + String(w.c[ids[0].slot][1]))
    var raised = False
    try:
        w.set_tile(8, 0, Tile.solid)
    except:
        raised = True
    s.check(raised, "tiles: a cell outside the grid raises")


def bad_call[D: Int](mut w: World[D], id: BodyId, k: Int) raises -> String:
    """The k-th call with a number that is not finite or out of range; the
    name of the function if it goes through."""
    var none = nan[DType.float32]()
    var endless = inf[DType.float32]()
    var q: RotT[D]
    comptime if D == 2:
        q = rebind[RotT[D]](Rot2(none, 0))
    else:
        q = rebind[RotT[D]](Quat(0, none, 0, 1))
    if k == 0:
        w.set_transform(id, vec[D](none, 0), rot_identity[D]())
        return "set_transform NaN place"
    if k == 1:
        w.set_transform(id, vec[D](0, 0), q)
        return "set_transform NaN angle"
    if k == 2:
        w.set_velocity(id, vec[D](0, endless), BT[D](0))
        return "set_velocity infinite"
    if k == 3:
        w.set_velocity(id, vec[D](0, 0), spin[D](none))
        return "set_velocity NaN spin"
    if k == 4:
        w.add_force(id, vec[D](none, 0))
        return "add_force"
    if k == 5:
        w.add_torque(id, spin[D](endless))
        return "add_torque"
    if k == 6:
        w.apply_impulse(id, vec[D](none, 0), vec[D](0, 0))
        return "apply_impulse"
    if k == 7:
        w.apply_impulse(id, vec[D](1, 0), vec[D](0, none))
        return "apply_impulse at NaN"
    if k == 8:
        w.apply_angular_impulse(id, spin[D](none))
        return "apply_angular_impulse"
    if k == 9:
        w.set_gravity_scale(id, none)
        return "set_gravity_scale"
    if k == 10:
        w.set_sleep_thresholds(id, none, 0)
        return "set_sleep_thresholds"
    if k == 11:
        w.set_sleep_thresholds(id, 0, endless)
        return "set_sleep_thresholds infinite"
    w.drop_through(id, -1)
    return "drop_through"


def bad_move[D: Int](mut w: World[D], id: BodyId, k: Int) raises -> String:
    var none = nan[DType.float32]()
    if k == 0:
        w.move_to(id, vec[D](none, 0), rot_identity[D](), DT)
        return "move_to NaN"
    if k == 1:
        w.move_to(id, vec[D](0, 0), rot_identity[D](), 0)
        return "move_to in no time"
    w.move_to(id, vec[D](0, 0), rot_identity[D](), none)
    return "move_to in NaN s"


def any_call[D: Int](mut w: World[D], id: BodyId, k: Int) raises -> String:
    """The k-th function with harmless values."""
    var o = vec[D](0, 0)
    if k == 0:
        w.wake(id)
    elif k == 1:
        _ = w.is_sleeping(id)
    elif k == 2:
        w.set_can_sleep(id, True)
    elif k == 3:
        w.set_sleep_thresholds(id, 1, 1)
    elif k == 4:
        w.set_transform(id, o, rot_identity[D]())
    elif k == 5:
        w.move_to(id, o, rot_identity[D](), DT)
    elif k == 6:
        w.set_velocity(id, o, BT[D](0))
    elif k == 7:
        w.add_force(id, o)
    elif k == 8:
        w.add_torque(id, BT[D](0))
    elif k == 9:
        w.apply_impulse(id, o, o)
    elif k == 10:
        w.apply_angular_impulse(id, BT[D](0))
    elif k == 11:
        w.set_filter(id, 1, 1)
    elif k == 12:
        w.set_gravity_scale(id, 1)
    else:
        w.drop_through(id, 1)
    return String(k)


def check_refusals[D: Int](mut s: Suite, tag: String) raises:
    # 9
    var w = World[D](vec[D](0, -10))
    _ = floor(w)
    var b = crate(w, 0, 0.5)
    var lift = w.add_body(box[D](0.5, 0.5, 0.5), vec[D](9, 4), rot_identity[D](), Motion.kinematic)
    var gone = crate(w, 4, 0.5)
    s.eqi(settle(w, 240), 0, tag + "refusals: two boxes sleep")
    w.remove_body(gone)
    var before = w.hash()
    var through = String("")
    for k in range(13):
        try:
            through += bad_call(w, b, k) + " "
        except:
            pass
    for k in range(3):
        try:
            through += bad_move(w, lift, k) + " "
        except:
            pass
    s.check(through == "", tag + "numbers that are not finite or out of range raise, went through: " + through)
    for id in [gone, BodyId(-1, 0), BodyId(99, 0)]:
        for k in range(14):
            try:
                through += any_call(w, id, k) + " "
            except:
                pass
    s.check(through == "", tag + "a removed body and one that never was raise, went through: " + through)
    for id in [b, w_floor()]:
        try:
            w.move_to(id, vec[D](0, 0), rot_identity[D](), DT)
            through += "move_to "
        except:
            pass
    s.check(through == "", tag + "move_to raises for a dynamic and a static body, went through: " + through)
    w.step(DT)
    s.check(w.hash() == before and w.awake_count() == 0, tag + "and none of these calls changed anything")


def w_floor() -> BodyId:
    """The floor is the first body of every scene here."""
    return BodyId(0, 0)


def check_state[D: Int](mut s: Suite, tag: String) raises:
    # 9
    var w = World[D](vec[D](0, 0))
    var a = crate(w, 1, 2)
    var b = crate(w, 5, 2)
    s.eqi(w.body_count(), 2, tag + "two bodies")
    s.check(w.id_of(a.slot) == a and a != b, tag + "id_of gives the handle of the slot")
    w.set_velocity(a, vec[D](3, 0), spin[D](2))
    s.check(vlen[D](w.velocity(a) - vec[D](3, 0)) == 0 and ang_speed[D](w.angular_velocity(a)) == 2, tag + "the velocities that were set")
    s.check(vlen[D](w.velocity_at(a, vec[D](1, 2.5)) - vec[D](2, 0)) < 1e-6, tag + "velocity_at the top: 3 - 2 x 0.5 m/s")
    s.check(vlen[D](w.velocity_at(a, vec[D](1.5, 2)) - vec[D](3, 1)) < 1e-6, tag + "velocity_at the side: 1 m/s upwards too")
    s.almost(Float64(w.body_mass(a)), 1, tag + "mass of a cube of density 1", tol=1e-5)
    comptime if D == 2:
        # a triangle whose centre of mass is at (1, 1) of its origin
        ref flat = rebind[World[2]](w)
        var t = flat.add_body(Poly2.polygon([Vec2(0, 0), Vec2(3, 0), Vec2(0, 3)]), Vec2(10, 0), Rot2(0, 1), Motion.dynamic)
        s.check(vlen[2](flat.position(t) - Vec2(10, 0)) < 1e-5, "2D: position is the origin of a triangle")
        s.check(vlen[2](flat.center(t) - Vec2(9, 1)) < 1e-5, "2D: center is its centre of mass, turned a quarter")
        flat.remove_body(t)
    w.remove_body(b)
    s.eqi(w.body_count(), 1, tag + "one is removed")
    var c = crate(w, 5, 2)
    s.check(c.slot == b.slot and c != b and w.id_of(c.slot) == c, tag + "the next one has the slot, not the handle")

    # on a slope of 0.3 rad friction 0.6 holds a box
    w = World[D](vec[D](0, -10))
    var floor_id = w.add_body(box[D](60, 0.5, 5), vec[D](0.5 * sin(Real(0.3)), -0.5 * cos(Real(0.3))), turn[D](0.3), Motion.static)
    var e = w.add_body(box[D](0.5, 0.5, 0.5), vec[D](-0.5 * sin(Real(0.3)), 0.5 * cos(Real(0.3))), turn[D](0.3), Motion.dynamic)
    _ = settle(w, 240)
    s.check(w.is_sleeping(e), tag + "a box sleeps on the slope")
    w.set_friction(floor_id, w.friction[floor_id.slot])
    s.check(w.is_sleeping(e), tag + "the friction it has already wakes nobody")
    w.set_friction(floor_id, 0)
    steps(w, 60)
    var fast = vlen[D](w.velocity(e))
    s.almost(Float64(fast), 10 * 0.29552, tag + "set_friction 0: the sleeper slides, m/s after a second", tol=0.06)
    w.set_damping(e, 5, 5)
    steps(w, 240)
    # v' = g sin - 5 v
    s.almost(Float64(vlen[D](w.velocity(e))), 10 * 0.29552 / 5, tag + "set_damping 5: the speed that is left", tol=0.01)

    w = World[D](vec[D](0, -10))
    _ = floor(w)
    var ball = crate(w, 0, 1.5)
    w.set_restitution(ball, 1)
    w.set_restitution(w.id_of(0), 1)
    var up: Real = 0
    for _ in range(60):
        w.step(DT)
        up = max(up, w.velocity(ball)[1])
    s.check(up > 3.5, tag + "set_restitution 1: falls 1 m and leaves at " + String(up) + " m/s")

    w = World[D](vec[D](0, -10))
    var stage = w.add_body(box[D](3, 0.1, 3), vec[D](0, 2), rot_identity[D](), Motion.static)
    w.set_one_way(stage, True)
    var jumper = crate(w, 0, 0.5)
    w.set_velocity(jumper, vec[D](0, 9), BT[D](0))
    steps(w, 180)
    s.almost(Float64(w.position(jumper)[1]), 2.6, tag + "set_one_way: up through the platform and on it", tol=0.02)
    w.set_one_way(stage, False)
    w.set_transform(jumper, vec[D](0, 0.5), rot_identity[D]())
    w.set_velocity(jumper, vec[D](0, 9), BT[D](0))
    var high: Real = 0
    for _ in range(60):
        w.step(DT)
        high = max(high, w.position(jumper)[1])
    s.check(high < 1.45, tag + "off again: it gets up to " + String(high))

    var bad = 0
    for k in range(9):
        try:
            if k == 0:
                w.set_friction(jumper, -1)
            elif k == 1:
                w.set_friction(jumper, nan[DType.float32]())
            elif k == 2:
                w.set_restitution(jumper, 1.5)
            elif k == 3:
                w.set_restitution(jumper, nan[DType.float32]())
            elif k == 4:
                w.set_damping(jumper, -1, 0)
            elif k == 5:
                w.set_damping(jumper, 0, inf[DType.float32]())
            elif k == 6:
                w.set_one_way(jumper, True)
            elif k == 7:
                _ = w.position(BodyId(jumper.slot, jumper.gen + 1))
            else:
                _ = w.add_body(box[D](1, 0, 1), vec[D](0, 0), rot_identity[D](), Motion.dynamic)
        except:
            bad += 1
    s.eqi(bad, 9, tag + "bad values, an old handle and a dynamic box without a volume raise")


def check[D: Int](mut s: Suite) raises:
    var tag = String(D) + "D "
    check_wake[D](s, tag)
    check_thresholds[D](s, tag)
    check_transform[D](s, tag)
    check_move_to[D](s, tag)
    check_push[D](s, tag)
    check_supports[D](s, tag)
    check_state[D](s, tag)
    check_refusals[D](s, tag)


def main() raises:
    var s = Suite("dim_body_calls")
    check_random_calls(s)
    check[2](s)
    check[3](s)
    check_tiles(s)
    s.finish()
