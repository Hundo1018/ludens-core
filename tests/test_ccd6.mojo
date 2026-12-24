# tier: integration
from std.math import asin, atan2, sqrt
from harness.runner import Suite
from geometry.quat import Quat
from geometry.vec import Real, Vec3, dot, length, normalize
from collision.collider_set import CompoundSpec
from collision.manifold import Axes3, box_box_manifold
from collision.toi import swept_box_toi
from collision.world_query import desc_distance
from physics.ccd6 import TickStart, ca_fraction, ccd_advance
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig
from physics.body_set import BodyId, CcdMode
from scheduler.rng import SplitMix64, unit_vec3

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
    _ = sc.add_trimesh(at^, v, ix, local=True)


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
                sc.set_ccd_mode(id, CcdMode.bullet)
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


def _slanted(half: Vec3, turn: Quat) -> List[Real]:
    """The corners of a block that is turned in its body's frame: a box round them is larger than the block."""
    var v = _block(half)
    var out = List[Real]()
    for k in range(8):
        var p = turn.rotate(Vec3(v[3 * k], v[3 * k + 1], v[3 * k + 2], 0))
        for q in range(3):
            out.append(p[q])
    return out^


def _thin(mut s: Suite) raises:
    """A plate 4 cm thick, whichever way it lies in its body's frame, reaches the floor and rests on it. The size that
    the sweep takes for the thickness was that of the box round the corners: up to 38 cm here."""
    var half = Vec3(0.25, 0.02, 0.2, 0)
    var floors: List[String] = ["a box", "a mesh", "a hull"]
    var cfg = SolverConfig()
    cfg.ccd = True
    for f in range(3):
        var high = Real(-1e30)
        var low = Real(1e30)
        var awake = 0
        var gained = Real(0)
        for run in range(12):
            var axis = [Vec3(0, 0, 1, 0), Vec3(1, 0, 0, 0), normalize(Vec3(1, 1, 1, 0))][run // 4]
            var turn = Quat.from_axis_angle(axis, 0.2617994 * Real(run % 4))
            var sc = ContactScene6[QuatBody6]()
            _obstacle(sc, f, Vec3(2, 0.5, 2, 0))
            var b = QuatBody6.at_rest(Vec3(0, 1, 0, 0), Inertia3.box(1, 0.25, 0.1, 0.2))
            b.q = Quat.from_axis_angle(Vec3(1, 0, 0, 0), 0.05 * Real(run % 3)) * turn.conjugate()
            var id = sc.add_hull(b^, _slanted(half, turn), False)
            var i = id.index()
            var most = 9.8 * sc.pose(id).pos[1]
            for _ in range(240):
                sc.step(DT, Vec3(0, -9.8, 0, 0), cfg)
                ref o = sc.bset.bodies[i]
                var w = o.omega
                var spin = w[0] * w[0] * (0.1 * 0.1 + 0.2 * 0.2) + w[1] * w[1] * (0.25 * 0.25 + 0.2 * 0.2) + w[2] * w[2] * (0.25 * 0.25 + 0.1 * 0.1)
                gained = max(gained, 9.8 * o.pos[1] + 0.5 * dot(o.vel, o.vel) + spin / 6 - most)
            var y = sc.pose(id).pos[1]
            high = max(high, y)
            low = min(low, y)
            awake += Int(not sc.bset.sleeping[i])
        print("  a plate on", floors[f], ": centre at", low, "to", high, "| awake", awake, "of 12 | energy gained", gained)
        s.check(low > 0.019 and high < 0.0205, "a plate lies flat on " + floors[f])
        s.eqi(awake, 0, "and sleeps on " + floors[f])
        s.check(gained < 0.02, "and gains no energy on the way down to " + floors[f])


def _sunk(mut s: Suite) raises:
    """A plate 4 cm thick, pressed 1.7 cm into the floor, tilted and still going down at 1 m/s: its contacts push it
    out and it comes to rest. The bound on the centre held the whole pose there, for good, while the speed grew."""
    var floors: List[String] = ["a box", "a mesh", "a hull"]
    var kinds: List[String] = ["box", "hull"]
    var half = Vec3(0.25, 0.02, 0.2, 0)
    var cfg = SolverConfig()
    cfg.ccd = True
    for k in range(2):
        for f in range(3):
            var rng = SplitMix64.seeded(84)
            var awake = 0
            var fast = Real(0)
            var low = Real(1e30)
            var high = Real(-1e30)
            for _ in range(24):
                var sc = ContactScene6[QuatBody6]()
                _obstacle(sc, f, Vec3(2, 0.5, 2, 0))
                var b = QuatBody6.at_rest(Vec3(0, 0.003, 0, 0), Inertia3.box(1, 0.25, 0.02, 0.2))
                var axis = unit_vec3(rng)
                axis[1] = 0
                b.q = Quat.from_axis_angle(normalize(axis), 0.2 * rng.next_f32())
                b.vel = Vec3(0, -1, 0, 0)
                var id = sc.add(b^, half, False) if k == 0 else sc.add_hull(b^, _block(half), False)
                for _ in range(240):
                    sc.step(DT, Vec3(0, -9.8, 0, 0), cfg)
                    fast = max(fast, length(sc.bset.bodies[id.index()].vel))
                    low = min(low, sc.pose(id).pos[1])
                high = max(high, sc.pose(id).pos[1])
                awake += Int(not sc.bset.sleeping[id.index()])
            print("  a", kinds[k], "sunk into", floors[f], ": awake", awake, "of 24 | fastest", fast, "| lowest centre", low, "| rests at", high)
            s.check(awake == 0 and high < 0.0205, "a " + kinds[k] + " sunk into " + floors[f] + " gets out and rests")
            s.check(low > 0 and fast < 5, "its centre stays outside, and it is not thrown out")


def _thin_is_swept(mut s: Suite) raises:
    """What moves less than the thinnest part of a pair is not swept. A plate 4 cm thick is not as thick as the box
    round it, nor is a table as thick as it is high: at 30 m/s (12.5 cm in a substep) both stop on a mesh."""
    comptime H: Real = 1.0 / 240.0
    var sc = ContactScene6[QuatBody6]()
    _obstacle(sc, 1, Vec3(4, 0.5, 4, 0))
    var turn = Quat.from_axis_angle(Vec3(0, 0, 1, 0), 0.78539816)
    var plate = QuatBody6.at_rest(Vec3(-2, 0.05, 0, 0), Inertia3.box(1, 0.25, 0.1, 0.2))
    plate.q = turn.conjugate()
    var ids: List[BodyId] = [sc.add_hull(plate^, _slanted(Vec3(0.25, 0.02, 0.2, 0), turn), False)]
    var spec = CompoundSpec()
    spec.box(Vec3(0.5, 0.02, 0.5, 0), Vec3(0, 0, 0, 0))
    spec.box(Vec3(0.03, 0.4, 0.03, 0), Vec3(0, 0.42, 0, 0))
    ids.append(sc.add_compound(QuatBody6.at_rest(Vec3(2, 0.05, 0, 0), Inertia3.box(1, 1, 1, 1)), spec, 1000, False))
    var from_ = List[Real]()
    for id in ids:
        from_.append(sc.pose(id).pos[1])
        sc.bset.bodies[id.index()].vel = Vec3(0, -30, 0, 0)
    var start = TickStart()
    start.take(sc.bset, 0.02)
    ccd_advance(sc.bset, sc.colliders, start, H)
    var what: List[String] = ["a slanted plate", "a table on its top"]
    for k in range(2):
        var down = from_[k] - sc.pose(ids[k]).pos[1]
        print("  ", what[k], "3 cm above a mesh goes down by", down)
        s.check(down > 0.028 and down < 0.0301, what[k] + " stops at the mesh")


def _like_the_exact_sweep(mut s: Suite) raises:
    """2000 pairs of boxes that do not turn, up to 3 m of travel in the substep: `swept_box_toi` has the exact time at
    which they first touch. `ca_fraction` stops a pair before that time and within a millimetre of touching, and lets a
    pair go on only if it gets no more than 5 mm into each other."""
    comptime N = 2000
    comptime H: Real = 1.0 / 240.0
    var rng = SplitMix64.seeded(1746)
    var sc = ContactScene6[QuatBody6]()
    for _ in range(N):
        var ha = Vec3(rng.next_f32(), rng.next_f32(), rng.next_f32(), 0) * 0.45 + Vec3(0.05, 0.05, 0.05, 0)
        var hb = Vec3(rng.next_f32(), rng.next_f32(), rng.next_f32(), 0) * 0.45 + Vec3(0.05, 0.05, 0.05, 0)
        var way = unit_vec3(rng)
        var both = unit_vec3(rng) * rng.next_f32()
        var meet = (way + unit_vec3(rng) * (0.7 * rng.next_f32())) * (3 * rng.next_f32())
        var a = QuatBody6.at_rest(Vec3(0, 0, 0, 0), Inertia3.box(1, ha[0], ha[1], ha[2]))
        a.q = Quat.from_axis_angle(unit_vec3(rng), 3 * rng.next_f32())
        a.vel = (both + meet * 0.3) * (1 / H)
        _ = sc.add(a^, ha, False)
        var b = QuatBody6.at_rest(way * (length(ha) + length(hb) + 0.02), Inertia3.box(1, hb[0], hb[1], hb[2]))
        b.q = Quat.from_axis_angle(unit_vec3(rng), 3 * rng.next_f32())
        b.vel = (both - meet * 0.7) * (1 / H)
        _ = sc.add(b^, hb, False)
    var start = TickStart()
    start.take(sc.bset, 0.02)
    var stops = 0
    var late = 0
    var gap = Real(0)
    var hits = 0
    var deepest = Real(0)
    for k in range(N):
        ref a = sc.bset.bodies[2 * k]
        ref b = sc.bset.bodies[2 * k + 1]
        var ha = sc.colliders.half[2 * k]
        var hb = sc.colliders.half[2 * k + 1]
        var pa = sc.bset.pose3(2 * k)
        var pb = sc.bset.pose3(2 * k + 1)
        var exact = swept_box_toi(pa.position, pa.axes, ha, pb.position, pb.axes, hb, (b.vel - a.vel) * H)
        hits += Int(exact.hit)
        var t = ca_fraction(sc.bset, sc.colliders, start, 2 * k, 2 * k + 1, H)
        if t < 1:
            stops += 1
            late += Int(not exact.hit or t > exact.t + 1e-5)
            pa.position += a.vel * (H * t)
            pb.position += b.vel * (H * t)
            var d = desc_distance(sc.colliders, sc.colliders.kid(2 * k, 0), pa, sc.colliders.kid(2 * k + 1, 0), pb)
            gap = max(gap, 1 if d.overlap else d.dist)
        elif exact.hit:
            for q in range(65):
                var u = H * (exact.t + (1 - exact.t) * Real(q) / 64)
                var m = box_box_manifold(pa.position + a.vel * u, pa.axes, ha, pb.position + b.vel * u, pb.axes, hb)
                for p in range(m.count):
                    deepest = max(deepest, m.depths[p])
    print("  boxes that do not turn:", hits, "of", N, "meet,", stops, "are stopped")
    s.check(stops > 900 and hits > stops, "the exact sweep and the advancement both find the pairs that meet")
    s.eqi(late, 0, "none is stopped later than the first touch, or without one")
    s.check(gap < 0.00101, "each stops within a millimetre of touching")
    s.check(deepest < 0.0061, "a pair that goes on gets at most 5 mm into each other")


# --------------------------------------------------------------- TURNING ONLY
def _turned_into(mut s: Suite) raises:
    """A rod that only turns: its end comes to a plate of 2 mm across which it would swing in one substep. The time is
    exact: the corner at (l, r) is `gap` high when sin(angle + atan(r / l)) = gap / |(l, r)|."""
    comptime H: Real = 1.0 / 240.0
    var worst = Real(0)
    var past = 0
    var highest = Real(-1)
    for k in range(24):
        var l = Real([0.2, 0.5, 1.0][k % 3])
        var r = l * 0.02
        var gap = l * Real([0.1, 0.25, 0.4, 0.6][(k // 3) % 4])
        var both = k >= 12  # the plate comes too, so the rod is not alone in the pair
        var angle = asin(gap / sqrt(l * l + r * r)) - atan2(r, l)
        var turn = angle * 1.25 + 0.01 / l  # the whole substep: more than the 5 mm by which a pair may close
        var sc = ContactScene6[QuatBody6]()
        var plate = QuatBody6.at_rest(Vec3(0, gap + 0.001, 0, 0), Inertia3.box(1, 2, 0.001, 2))
        if both:
            plate.vel = Vec3(3, 0, 0, 0)  # along itself: the time stays the same
        _ = sc.add(plate^, Vec3(2, 0.001, 2, 0), not both)
        var rod = QuatBody6.at_rest(Vec3(0, 0, 0, 0), Inertia3.box(1, l, r, r))
        rod.set_velocity(Vec3(0, 0, 0, 0), Vec3(0, 0, turn / H, 0))
        _ = sc.add(rod^, Vec3(l, r, r, 0), False)
        var start = TickStart()
        start.take(sc.bset, 0.02)
        var t = ca_fraction(sc.bset, sc.colliders, start, 1, 0, H)
        past += Int(t * turn > angle + 1e-5)
        worst = max(worst, (angle - t * turn) * l)
        ccd_advance(sc.bset, sc.colliders, start, H)
        var ax = sc.bset.axes(1)
        highest = max(highest, abs(ax[0][1]) * l + abs(ax[1][1]) * r - gap)
    s.eqi(past, 0, "a rod that turns stops before its end is in the plate")
    s.check(worst < Real(2e-3), "and within 2 mm of it")
    s.check(highest < Real(1e-5), "the substep leaves it there")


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
    wall.set_ccd_mode(bl, CcdMode.bullet)
    var wcfg = SolverConfig()
    for _ in range(60):
        wall.step(DT, Vec3(0, -9.8, 0, 0), wcfg)
    print("bullet released touching a wall, after 1 s: y", wall.pose(bl).pos[1])
    s.check(abs(wall.pose(bl).pos[1] - 0.05) < 0.01, "a CCD bullet touching a wall falls to the floor (was frozen at y 1.5)")
    # A spinning CCD bullet landing: a clamp stops its rotation too, by
    # which the contact lets it settle; it must come to rest (17.19).
    var spin = ContactScene6[QuatBody6]()
    _ = spin.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 50, 0.5, 50)), Vec3(50, 0.5, 50, 0), True)
    var sb = QuatBody6.at_rest(Vec3(0, 0.3, 0, 0), Inertia3.box(0.2, 0.05, 0.05, 0.05))
    sb.set_velocity(Vec3(0.3, -1, 0.5, 0), Vec3(5, 3, 40, 0))
    var sbi = spin.add(sb^, Vec3(0.05, 0.05, 0.05, 0), False)
    spin.set_ccd_mode(sbi, CcdMode.bullet)
    var scfg = SolverConfig()
    scfg.ccd = True
    var slept_at = -1
    for k in range(300):
        spin.step(DT, Vec3(0, -9.8, 0, 0), scfg)
        if slept_at < 0 and spin.is_sleeping(sbi):
            slept_at = k
    print("spinning CCD bullet dropped on the floor: asleep at step", slept_at, " y", spin.pose(sbi).pos[1])
    s.check(slept_at >= 0 and abs(spin.pose(sbi).pos[1] - 0.05) < 0.005, "a spinning CCD bullet settles on the floor (was stuck above it)")
    _like_the_exact_sweep(s)
    _turned_into(s)
    _thin(s)
    _sunk(s)
    _thin_is_swept(s)
    _land_spinning(s)
    _pass_an_edge(s)
    _deflected(s)
    s.finish()
