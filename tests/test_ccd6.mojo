# tier: integration
from std.math import sqrt
from harness.runner import Suite
from geometry.quat import Quat
from geometry.vec import Real, Vec3, length
from collision.manifold import Axes3
from collision.toi import swept_box_toi
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig
from physics.body_set import BodyId
from physics.ccd6 import CCD_BULLET

comptime DT: Real = 1.0 / 60.0


def _len(v: Vec3) -> Float64:
    return Float64(sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]))


def _id_axes() -> Axes3:
    var a = Axes3(fill=Vec3(0, 0, 0, 0))
    a[0] = Vec3(1, 0, 0, 0)
    a[1] = Vec3(0, 1, 0, 0)
    a[2] = Vec3(0, 0, 1, 0)
    return a^


def _rotz45_axes() -> Axes3:
    comptime C: Real = 0.7071067811865476
    var a = Axes3(fill=Vec3(0, 0, 0, 0))
    a[0] = Vec3(C, C, 0, 0)
    a[1] = Vec3(-C, C, 0, 0)
    a[2] = Vec3(0, 0, 1, 0)
    return a^


# --------------------------------------------------------------- HELD IN THE AIR
def _block(half: Vec3) -> List[Real]:
    var v = List[Real]()
    for x in [-half[0], half[0]]:
        for y in [-half[1], half[1]]:
            for z in [-half[2], half[2]]:
                v.append(x); v.append(y); v.append(z)
    return v^


def _obstacle(mut sc: ContactScene6[QuatBody6], kind: Int, half: Vec3, y: Real = 0) raises:
    """A block with its top at `y`: 0 a box, 1 a triangle mesh whose faces are cut into a 20 x 20 grid (top) or two
    triangles, 2 a hull."""
    var at = QuatBody6.at_rest(Vec3(0, y - half[1], 0, 0), Inertia3.box(1, 1, 1, 1))
    if kind == 0:
        _ = sc.add(at^, half, True)
        return
    var v = _block(half)
    if kind == 2:
        _ = sc.add_hull(at^, v^, True)
        return
    # sides and bottom of the corners 0 .. 7 (bits x y z)
    var ix: List[Int] = [0, 1, 5, 0, 5, 4, 0, 2, 3, 0, 3, 1, 4, 5, 7, 4, 7, 6, 0, 4, 6, 0, 6, 2, 1, 3, 7, 1, 7, 5]
    comptime N = 20
    for j in range(N + 1):
        for i in range(N + 1):
            v.append(half[0] * (2 * Real(i) / Real(N) - 1)); v.append(half[1]); v.append(half[2] * (2 * Real(j) / Real(N) - 1))
    for j in range(N):
        for i in range(N):
            var a = 8 + j * (N + 1) + i
            var c = a + N + 1
            ix.append(a); ix.append(c); ix.append(a + 1); ix.append(a + 1); ix.append(c); ix.append(c + 1)
    _ = sc.add_trimesh(at^, v^, ix^, local=True)


def _land_spinning(mut s: Suite) raises:
    """Bullets land spinning on each kind of floor. A clamp stops a body at a surface it would pass; one whose contact
    holds it already has to keep moving. Counts the runs in which a body with speed stays where it is for three steps,
    and those in which a body with flat sides is not asleep after 5 s."""
    var kinds: List[String] = ["cube", "slab", "hull", "capsule", "ball"]
    var floors: List[String] = ["a box", "a mesh", "a hull"]
    var cfg = SolverConfig()
    cfg.ccd = True
    for k in range(5):
        for f in range(3):
            var stuck = 0
            var awake = 0
            for run in range(8):
                var sc = ContactScene6[QuatBody6]()
                _obstacle(sc, f, Vec3(5, 0.5, 5, 0))
                var b = QuatBody6.at_rest(Vec3(0, 0.3, 0, 0), Inertia3.box(0.2, 0.05, 0.05, 0.05))
                b.set_velocity(
                    Vec3(0.3, -1 - Real(run % 3) * 4, 0.5, 0), Vec3(5 * Real(run % 4), 3 * Real(run % 5), 10 * Real(run % 7) - 20, 0)
                )
                var id: BodyId
                if k == 0:
                    id = sc.add(b^, Vec3(0.05, 0.05, 0.05, 0), False)
                elif k == 1:
                    id = sc.add(b^, Vec3(0.1, 0.03, 0.06, 0), False)
                elif k == 2:
                    id = sc.add_hull(b^, _block(Vec3(0.05, 0.05, 0.05, 0)), False)
                elif k == 3:
                    id = sc.add_capsule(b^, 0.05, 0.05, False)
                else:
                    id = sc.add_sphere(b^, 0.05, False)
                sc.set_ccd_mode(id, CCD_BULLET)
                var still = 0
                var was_stuck = False
                for _ in range(300):
                    var at = sc.pose(id).pos
                    sc.step(DT, Vec3(0, -9.8, 0, 0), cfg)
                    var speed = length(sc.bset.bodies[1].vel)
                    var held = speed > 0.3 and length(sc.pose(id).pos - at) < 0.02 * speed * DT
                    still = still + 1 if held else 0
                    was_stuck = was_stuck or still >= 3
                stuck += Int(was_stuck)
                awake += Int(not sc.is_sleeping(id))
            s.eqi(stuck, 0, "a spinning bullet " + kinds[k] + " on " + floors[f] + " is never held where it is")
            if k < 3:
                s.eqi(awake, 0, "and comes to rest")


def _pass_an_edge(mut s: Suite) raises:
    """Bodies that fly past a block's edge at 45 degrees and clear it by 3 to 39 mm keep going. (Within 2 mm counts as
    touching: `contact_gen` keeps a contact there.) Not balls and capsules past a hull: they meet it as boxes (#329)."""
    var kinds: List[String] = ["ball", "capsule", "box"]
    var blocks: List[String] = ["a box", "a mesh", "a hull"]
    comptime C: Real = 0.70710678
    var dir = Vec3(C, -C, 0, 0)
    var cfg = SolverConfig()
    cfg.ccd = True
    for k in range(3):
        for f in range(3):
            if f == 2 and k < 2:
                continue
            var off = 0
            for speed in [Real(20), 60, 200]:
                for g in range(7):
                    var sc = ContactScene6[QuatBody6]()
                    _obstacle(sc, f, Vec3(1, 1, 1, 0))
                    var at = Vec3(1, 0, 0, 0) + Vec3(C, C, 0, 0) * (0.1 + 0.003 + 0.006 * Real(g)) - dir * 2
                    var b = QuatBody6.at_rest(at, Inertia3.box(1, 0.1, 0.1, 0.1))
                    b.vel = dir * speed
                    var id: BodyId
                    if k == 0:
                        id = sc.add_sphere(b^, 0.1, False)
                    elif k == 1:
                        b.q = Quat.from_axis_angle(Vec3(1, 0, 0, 0), 1.5707963)
                        id = sc.add_capsule(b^, 0.1, 0.2, False)
                    else:
                        b.q = Quat.from_axis_angle(Vec3(0, 0, 1, 0), 0.78539816)
                        id = sc.add(b^, Vec3(0.1, 0.1, 0.1, 0), False)
                    var steps = Int(4 / speed / DT) + 2
                    for _ in range(steps):
                        sc.step(DT, Vec3(0, 0, 0, 0), cfg)
                    if length(sc.pose(id).pos - at - dir * (speed * Real(steps) * DT)) > 0.05:
                        off += 1
            s.eqi(off, 0, "a " + kinds[k] + " that clears the edge of " + blocks[f] + " flies on (21 passes)")


def _deflected(mut s: Suite) raises:
    """A body runs into a slope that sends it up, through a sheet 1 cm thick that its straight path passes by 1 m: no
    contact with the sheet was made when the tick began. It must stop below the sheet."""
    var kinds: List[String] = ["ball", "capsule", "box"]
    var sheets: List[String] = ["a box", "a mesh", "a hull"]
    var cfg = SolverConfig()
    cfg.ccd = True
    var half = Vec3(0.05, 0.05, 0.05, 0)
    for k in range(3):
        for f in range(3):
            var worst = Real(-1e30)
            var nearest = Real(1e30)
            for speed in [Real(60), 120, 240]:
                for run in range(8):
                    var sc = ContactScene6[QuatBody6]()
                    _obstacle(sc, f, Vec3(3, 0.005, 3, 0), y=1)
                    var slope = QuatBody6.at_rest(Vec3(1, -1, 0, 0), Inertia3.box(1, 1, 1, 1))
                    slope.q = Quat.from_axis_angle(Vec3(0, 0, 1, 0), 0.78539816)
                    _ = sc.add(slope^, Vec3(3, 0.5, 3, 0), True)
                    var b = QuatBody6.at_rest(Vec3(-2 - 0.17 * Real(run), 0, 0, 0), Inertia3.box(1, 0.05, 0.05, 0.05))
                    b.vel = Vec3(speed, 0, 0, 0)
                    var id: BodyId
                    if k == 0:
                        id = sc.add_sphere(b^, 0.05, False)
                    elif k == 1:
                        id = sc.add_capsule(b^, 0.05, 0.05, False)
                    else:
                        id = sc.add(b^, half, False)
                    var top = Real(-1e30)
                    for _ in range(30):
                        sc.step(DT, Vec3(0, 0, 0, 0), cfg)
                        top = max(top, sc.pose(id).pos[1])
                    worst = max(worst, top)
                    nearest = min(nearest, top)
            s.check(worst < 1, "a " + kinds[k] + " sent up by a slope stops below " + sheets[f])
            s.check(nearest > 0.5, "and gets there")


def main() raises:
    var s = Suite("ccd6")

    # 1. Bullet vs thin wall: 50 m/s covers 0.83 m per frame — far more than
    #    the 0.15 m combined thickness. Speculative margin must stop it AT the
    #    surface instead of tunnelling (no gravity, isolate the mechanism).
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(
        QuatBody6.at_rest(Vec3(0, 0, 0, 0), Inertia3.box(1, 0.05, 2, 2)),
        Vec3(0.05, 2, 2, 0),
        True,
    )
    var bullet = QuatBody6.at_rest(
        Vec3(-2.5, 0, 0, 0), Inertia3.box(1, 0.1, 0.1, 0.1)
    )
    bullet.vel = Vec3(50, 0, 0, 0)
    _ = sc.add(bullet, Vec3(0.1, 0.1, 0.1, 0), False)
    var max_x = Float64(-1e30)
    for _ in range(60):
        sc.step_soft(DT, Vec3(0, 0, 0, 0))
        var x = Float64(sc.bset.bodies[1].position()[0])
        if x > max_x:
            max_x = x
    var final_x = Float64(sc.bset.bodies[1].position()[0])
    print(
        "  bullet: max x =", max_x, "final x =", final_x,
        "final vx =", sc.bset.bodies[1].vel[0],
    )
    # Speculative-margin guarantees (Box2D-grade first-stage CCD): the bullet
    # may transiently overlap the wall band but must never tunnel through the
    # midplane, and must end up expelled to the surface with bounded speed.
    # (A true swept/TOI pass — Jolt LinearCast — is the follow-up refinement.)
    s.check(max_x < 0.0, "bullet never crosses the wall midplane")
    s.check(final_x < -0.14, "bullet ends outside the wall")
    s.check(
        abs(Float64(sc.bset.bodies[1].vel[0])) < 5.0,
        "bullet speed collapsed (50 -> <5 m/s, e=0 grade)",
    )

    # 2. Same bullet WITHOUT stepping soft margin would tunnel — sanity-check
    #    the test itself: one 0.83 m step jumps clean over the 0.15 m band.
    s.check(50.0 * Float64(DT) > 0.3, "test premise: per-frame travel >> wall")

    # 3. Non-regression: the speculative margin must not levitate a resting
    #    box or change its rest height.
    var one = ContactScene6[QuatBody6]()
    _ = one.add(
        QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 10, 1, 10)),
        Vec3(10, 1, 10, 0),
        True,
    )
    _ = one.add(
        QuatBody6.at_rest(Vec3(0, 0.3, 0, 0), Inertia3.box(2, 0.25, 0.25, 0.25)),
        Vec3(0.25, 0.25, 0.25, 0),
        False,
    )
    for _ in range(300):
        one.step_soft(DT, Vec3(0, -9.8, 0, 0))
    var y = Float64(one.bset.bodies[1].position()[1])
    print("  rest height with speculative margin:", y)
    s.check(abs(y - 0.25) < 0.005, "rest height unchanged by margin")
    s.check(_len(one.bset.bodies[1].vel) < 1e-3, "resting box still rests")

    # 4. A moderately fast drop lands without deep penetration or bounce:
    #    speculative contact catches it at the surface.
    var drop = ContactScene6[QuatBody6]()
    _ = drop.add(
        QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 10, 1, 10)),
        Vec3(10, 1, 10, 0),
        True,
    )
    var fast = QuatBody6.at_rest(
        Vec3(0, 3, 0, 0), Inertia3.box(2, 0.25, 0.25, 0.25)
    )
    fast.vel = Vec3(0, -20, 0, 0)  # 0.33 m per frame
    _ = drop.add(fast, Vec3(0.25, 0.25, 0.25, 0), False)
    var min_y = Float64(1e30)
    for _ in range(120):
        drop.step_soft(DT, Vec3(0, -9.8, 0, 0))
        var yy = Float64(drop.bset.bodies[1].position()[1])
        if yy < min_y:
            min_y = yy
    print("  fast drop: min y =", min_y)
    s.check(min_y > 0.2, "fast drop never sinks deep")
    s.check(
        abs(Float64(drop.bset.bodies[1].position()[1]) - 0.25) < 0.01,
        "fast drop settles at the surface",
    )

    # ---- swept/TOI second stage (4.1a) ----

    # 5. swept_box_toi against analytic times: unit cubes head-on, the gap
    #    between surfaces is 1.0 and the sweep covers 4.0 -> t = 0.25 exactly.
    var idax = _id_axes()
    var r_head = swept_box_toi(
        Vec3(0, 0, 0, 0), idax, Vec3(0.5, 0.5, 0.5, 0),
        Vec3(-2, 0, 0, 0), idax, Vec3(0.5, 0.5, 0.5, 0),
        Vec3(4, 0, 0, 0),
    )
    s.check(r_head.hit, "toi: head-on hits")
    s.almost(Float64(r_head.t), 0.25, "toi: head-on exact time", 1e-6)

    # 6. Offset flyby misses; started-overlapping reports t = 0.
    var r_miss = swept_box_toi(
        Vec3(0, 0, 0, 0), idax, Vec3(0.5, 0.5, 0.5, 0),
        Vec3(-2, 2, 0, 0), idax, Vec3(0.5, 0.5, 0.5, 0),
        Vec3(4, 0, 0, 0),
    )
    s.check(not r_miss.hit, "toi: offset flyby misses")
    var r_over = swept_box_toi(
        Vec3(0, 0, 0, 0), idax, Vec3(0.5, 0.5, 0.5, 0),
        Vec3(-0.5, 0, 0, 0), idax, Vec3(0.5, 0.5, 0.5, 0),
        Vec3(4, 0, 0, 0),
    )
    s.check(r_over.hit and r_over.t == 0, "toi: overlapping starts at t = 0")

    # 7. Rotated target (45 deg about z): projection radius grows to
    #    0.5*(cos45+sin45) = 0.70711, so contact is at center gap 1.20711.
    var r_rot = swept_box_toi(
        Vec3(0, 0, 0, 0), idax, Vec3(0.5, 0.5, 0.5, 0),
        Vec3(-3, 0, 0, 0), _rotz45_axes(), Vec3(0.5, 0.5, 0.5, 0),
        Vec3(4, 0, 0, 0),
    )
    s.check(r_rot.hit, "toi: rotated target hits")
    s.almost(Float64(r_rot.t), (3.0 - 1.2071067811865476) / 4.0,
             "toi: rotated target analytic time", 1e-5)

    # 8. Role symmetry: casting a against b with the negated displacement
    #    gives the same time (the relative sweep is one event).
    var r_sym = swept_box_toi(
        Vec3(-3, 0, 0, 0), _rotz45_axes(), Vec3(0.5, 0.5, 0.5, 0),
        Vec3(0, 0, 0, 0), idax, Vec3(0.5, 0.5, 0.5, 0),
        Vec3(-4, 0, 0, 0),
    )
    s.almost(Float64(r_sym.t), Float64(r_rot.t), "toi: symmetric roles", 1e-6)

    # 9. ZERO overshoot: the same 50 m/s bullet with the TOI stage may never
    #    cross the wall SURFACE (bullet center x = -0.15), not just the
    #    midplane — speculative-only transiently overshot ~8.5 cm here.
    var sw = ContactScene6[QuatBody6]()
    _ = sw.add(
        QuatBody6.at_rest(Vec3(0, 0, 0, 0), Inertia3.box(1, 0.05, 2, 2)),
        Vec3(0.05, 2, 2, 0),
        True,
    )
    var b2 = QuatBody6.at_rest(
        Vec3(-2.5, 0, 0, 0), Inertia3.box(1, 0.1, 0.1, 0.1)
    )
    b2.vel = Vec3(50, 0, 0, 0)
    _ = sw.add(b2, Vec3(0.1, 0.1, 0.1, 0), False)
    var max_sx = Float64(-1e30)
    for _ in range(60):
        sw.step_soft(DT, Vec3(0, 0, 0, 0), ccd=True)
        var x = Float64(sw.bset.bodies[1].position()[0])
        if x > max_sx:
            max_sx = x
    print(
        "  swept bullet: max x =", max_sx,
        "final vx =", sw.bset.bodies[1].vel[0],
    )
    s.check(max_sx <= -0.145, "swept: zero overshoot past the wall surface")
    s.check(max_sx > -0.30, "swept: bullet actually reached the wall")
    # Bias/warm-start energy gives a small rebound (the speculative-only
    # scenario above rebounds at ~4.3 m/s); the TOI stage must not be worse.
    s.check(
        abs(Float64(sw.bset.bodies[1].vel[0])) < 3.0,
        "swept: bullet speed collapsed (50 -> <3 m/s)",
    )

    # 10. Non-regression with ccd on: slow bodies take the bit-identical plain
    #     pose step, so rest height and the moderate-speed drop are unchanged.
    var one2 = ContactScene6[QuatBody6]()
    _ = one2.add(
        QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 10, 1, 10)),
        Vec3(10, 1, 10, 0),
        True,
    )
    _ = one2.add(
        QuatBody6.at_rest(Vec3(0, 0.3, 0, 0), Inertia3.box(2, 0.25, 0.25, 0.25)),
        Vec3(0.25, 0.25, 0.25, 0),
        False,
    )
    for _ in range(300):
        one2.step_soft(DT, Vec3(0, -9.8, 0, 0), ccd=True)
    var y2 = Float64(one2.bset.bodies[1].position()[1])
    print("  rest height with TOI stage:", y2)
    s.check(abs(y2 - 0.25) < 0.005, "swept: rest height unchanged")
    s.almost(y2, y, "swept: parity with speculative-only rest height", 1e-6)

    # Touching at t = 0 (ROADMAP 17.19): a bullet resting against a wall
    # and sliding along it, or leaving it, is no hit; moving deeper is.
    var ia = _id_axes()
    var touch = Vec3(0.3, 0, 0, 0)  # 0.25 + 0.05: face to face on x
    var slide = swept_box_toi(Vec3(0, 0, 0, 0), ia, Vec3(0.25, 1, 0.25, 0), touch, ia, Vec3(0.05, 0.05, 0.05, 0), Vec3(0, -0.2, 0, 0))
    var leave = swept_box_toi(Vec3(0, 0, 0, 0), ia, Vec3(0.25, 1, 0.25, 0), touch, ia, Vec3(0.05, 0.05, 0.05, 0), Vec3(0.2, 0, 0, 0))
    var into = swept_box_toi(Vec3(0, 0, 0, 0), ia, Vec3(0.25, 1, 0.25, 0), touch, ia, Vec3(0.05, 0.05, 0.05, 0), Vec3(-0.2, 0, 0, 0))
    print("touching at t=0: slide hit", slide.hit, " leave hit", leave.hit, " into hit", into.hit, "t", into.t)
    s.check(not slide.hit and not leave.hit and into.hit and into.t == 0, "touching: sliding or leaving is no hit, moving deeper is t = 0")
    var wall = ContactScene6[QuatBody6]()
    _ = wall.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 20, 0.5, 20)), Vec3(20, 0.5, 20, 0), True)
    _ = wall.add(QuatBody6.at_rest(Vec3(0, 1, 0, 0), Inertia3.box(1, 0.25, 1, 0.25)), Vec3(0.25, 1, 0.25, 0), True)
    var bl = wall.add(QuatBody6.at_rest(Vec3(-0.3, 1.5, 0, 0), Inertia3.box(0.2, 0.05, 0.05, 0.05)), Vec3(0.05, 0.05, 0.05, 0), False)
    wall.set_ccd_mode(bl, CCD_BULLET)
    var wcfg = SolverConfig()
    for _ in range(60):
        wall.step(DT, Vec3(0, -9.8, 0, 0), wcfg)
    print("bullet released touching a wall, after 1 s: y", wall.pose(bl).pos[1])
    s.check(abs(wall.pose(bl).pos[1] - 0.05) < 0.01, "a CCD bullet touching a wall falls to the floor (was frozen at y 1.5)")
    # A spinning CCD bullet landing: the swept box sees only the linear
    # travel, so clamping it would also freeze the rotation that the
    # contact uses to settle; it must come to rest (17.19).
    var spin = ContactScene6[QuatBody6]()
    _ = spin.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 50, 0.5, 50)), Vec3(50, 0.5, 50, 0), True)
    var sb = QuatBody6.at_rest(Vec3(0, 0.3, 0, 0), Inertia3.box(0.2, 0.05, 0.05, 0.05))
    sb.set_velocity(Vec3(0.3, -1, 0.5, 0), Vec3(5, 3, 40, 0))
    var sbi = spin.add(sb^, Vec3(0.05, 0.05, 0.05, 0), False)
    spin.set_ccd_mode(sbi, CCD_BULLET)
    var scfg = SolverConfig()
    scfg.ccd = True
    var slept_at = -1
    for k in range(300):
        spin.step(DT, Vec3(0, -9.8, 0, 0), scfg)
        if slept_at < 0 and spin.is_sleeping(sbi):
            slept_at = k
    print("spinning CCD bullet dropped on the floor: asleep at step", slept_at, " y", spin.pose(sbi).pos[1])
    s.check(slept_at >= 0 and abs(spin.pose(sbi).pos[1] - 0.05) < 0.005, "a spinning CCD bullet settles on the floor (was stuck above it)")
    _land_spinning(s)
    _pass_an_edge(s)
    _deflected(s)
    s.finish()
