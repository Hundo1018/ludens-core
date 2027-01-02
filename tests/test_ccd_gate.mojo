# tier: integration
"""ROADMAP 17.46: the cases of the original gate that test_ccd6 and
test_ccd_shapes did not cover, each against a control where one exists (CCD
off, or the same drive without the crack).

Integration:
  1. A car (17.4) at 60 m/s over a heightfield with a 0.2 m crack 3 m deep,
     and the same car dropped at 80 m/s onto it (1.33 m a step against a
     0.35 m chassis half height; a heightfield has no thickness to stop it
     late): the chassis never goes below the surface.
  2. Voronoi debris (17.5) of a 0.4 m cube fired at 200 m/s, spinning at
     134 and at 268 rad/s, at a 0.05 m wall:
     no fragment crosses it with CCD; with CCD off some do.
Extreme:
  3. A NaN velocity: the step goes on, the body is quarantined (counter),
     a bullet beside it still stops at the wall.
  4. Three thin walls inside one step (120 m/s, 2 m a step, walls 0.3 m
     apart): the bullet stops at the first.
  5. A wall of one triangle.
  6. Zero displacement: a CcdMode.bullet body at rest beside a wall is bit-for-
     bit the same with CCD on and off.
  7. A 1000-body train (boxes, spheres, capsules, hulls in turn, 0.3 m
     apart) at 600 m/s into a wall, and four of 300 with other spacings: none crosses it, every position finite,
     no body faster than 600 m/s.

Every wall is 100 m wide, so a body can only reach x > 0.05 through it (but see `_train`).
"""

from std.math import sqrt
from geometry.trig import sin, cos
from harness.runner import Suite
from geometry.vec import Real, Vec3, length
from geometry.quat import Quat
from geometry.polytope import Polytope
from geometry.fracture_cut import FragmentSet, scatter_seeds, voronoi_fracture
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6
from physics.fracture import FractureSet
from physics.body_set import CcdMode
from diag.counters import NAN_QUARANTINED
from gameplay.vehicle import Vehicle, VehicleConfig, VehicleInput, spawn_chassis
from gameplay.vehicle_wheel import RayWheel

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)
comptime ZERO = Vec3(0, 0, 0, 0)
comptime SCENE = ContactScene6[QuatBody6]


def _st(p: Vec3) -> QuatBody6:
    return QuatBody6.at_rest(p, Inertia3.box(1, 1, 1, 1))


def _cube_verts(h: Real) -> List[Real]:
    var v = List[Real]()
    for c in range(8):
        v.append(h if c & 1 else -h)
        v.append(h if c & 2 else -h)
        v.append(h if c & 4 else -h)
    return v^


def _fmt(v: Real) -> String:
    return String(Float64(Int(Float64(v) * 1e4)) / 1e4)


# ------------------------------------------------------------ 1. vehicle

comptime HF_X0: Real = -20
comptime HF_CELL: Real = 0.1
comptime HF_NX = 1801  # x in [-20, 160]
comptime HF_NZ = 101  # z in [-5, 5]
comptime CRACK_X: Real = 60  # the crack spans one cell from here


def _hf_height(x: Real) -> Real:
    return Real(-3) if (x >= CRACK_X and x < CRACK_X + HF_CELL) else Real(0)


def _terrain(crack: Bool) raises -> SCENE:
    var sc = SCENE()
    var h = List[Real]()
    for _ in range(HF_NZ):
        for i in range(HF_NX):
            h.append(_hf_height(HF_X0 + Real(i) * HF_CELL) if crack else Real(0))
    _ = sc.add_heightfield(_st(ZERO), h, HF_NX, HF_NZ, HF_CELL, HF_X0, -5)
    return sc^


def _drive(ccd: Bool, drop: Bool, crack: Bool = True) raises -> Tuple[Real, Real, Real, Real, Real]:
    """Lowest chassis-bottom height above the surface under it, the final x,
    the final up-dot, and the speed 1 s after and just before the chassis
    reaches the crack."""
    var sc = _terrain(crack)
    var cfg = VehicleConfig()
    var y0 = Real(30) if drop else Real(0.75)
    var id = spawn_chassis(sc, cfg, Vec3(0, y0, 0, 0))
    var v = Vehicle[RayWheel].attach(sc, id, cfg.copy(), RayWheel())
    if drop:
        sc.set_velocity(id, Vec3(0, -80, 0, 0), ZERO)
    else:
        sc.set_velocity(id, Vec3(60, 0, 0, 0), ZERO)
        v.sync_wheels(60)
    var lowest = Real(1e9)
    var hy = cfg.half[1]
    var before = Real(0)
    var after = Real(0)
    var t_cross = -1
    for k in range(150):
        v.update(sc, VehicleInput(0, 0.3, 0, 0), DT)
        sc.step_soft(DT, G, ccd=ccd)
        var p = sc.bset.bodies[id.index()].pos
        var vx = sc.bset.bodies[id.index()].vel[0]
        if t_cross < 0 and p[0] + cfg.half[0] < CRACK_X:
            before = vx
        elif t_cross < 0:
            t_cross = k
        if t_cross >= 0 and k == t_cross + 60:
            after = vx
        # the surface under the chassis: 0 except over the crack, where the
        # crack's edges (0) still bound a 4 m chassis from below
        lowest = min(lowest, p[1] - hy)
    var p = sc.bset.bodies[id.index()].pos
    return (lowest, p[0], v.up_dot(sc), after, before)


# ------------------------------------------------------------- 2. debris


def _debris(ccd: Bool, spin: Real, pattern: Int) raises -> Tuple[Int, Int]:
    """Fragments of a 0.4 m cube fired at 200 m/s, spinning at
    (0, 60, 120) rad/s times `spin`, at a 0.05 m wall at x = 0 (100 m wide):
    (count, how many ever had their centre past x = 0.05)."""
    var sc = SCENE()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, 0, 0, 0), Inertia3.box(1, 0.025, 50, 50)), Vec3(0.025, 50, 50, 0), True)
    var cube = Polytope.box(0, 0, 0, 0.2, 0.2, 0.2)
    var seeds = scatter_seeds(cube.bounds(), 12, pattern, 0.0, 0.0, 0.0, 0.0)
    var fs = FragmentSet(List[Polytope](), List[Int](), List[Int]())
    voronoi_fracture(cube, seeds, 0, 1e-6, fs)
    var set = FractureSet(2000, 0)
    var first = set.spawn(sc, fs, Vec3(-2.5, 0, 0, 0), Quat.identity(), Vec3(200, 0, 0, 0), Vec3(0, 60, 120, 0) * spin)
    var n = len(sc.bset.bodies) - 1
    _ = first
    var crossed = List[Bool](length=len(sc.bset.bodies), fill=False)
    for _ in range(40):
        sc.step_soft(DT, ZERO, ccd=ccd)
        for i in range(1, len(sc.bset.bodies)):
            if sc.bset.bodies[i].pos[0] > 0.05:
                crossed[i] = True
    var c = 0
    for i in range(1, len(crossed)):
        if crossed[i]:
            c += 1
    return (n, c)


# ------------------------------------------------------------- 4. walls


def _three_walls(ccd: Bool) raises -> Real:
    var sc = SCENE()
    for k in range(3):
        _ = sc.add(QuatBody6.at_rest(Vec3(Real(k) * 0.3, 0, 0, 0), Inertia3.box(1, 0.025, 50, 50)), Vec3(0.025, 50, 50, 0), True)
    var b = QuatBody6.at_rest(Vec3(-1.3, 0, 0, 0), Inertia3.box(1, 0.1, 0.1, 0.1))
    b.vel = Vec3(120, 0, 0, 0)
    var bi = sc.add_hull(b^, _cube_verts(0.1), False).index()
    var mx = Real(-1e9)
    for _ in range(20):
        sc.step_soft(DT, ZERO, ccd=ccd)
        mx = max(mx, sc.bset.bodies[bi].pos[0])
    return mx


def _triangle_wall(ccd: Bool) raises -> Real:
    var sc = SCENE()
    var v: List[Real] = [0, -3, -3, 0, 3, -3, 0, 0, 3]
    var ix: List[Int] = [0, 1, 2]
    _ = sc.add_trimesh(_st(ZERO), v, ix)
    var b = QuatBody6.at_rest(Vec3(-2.5, 0, 0, 0), Inertia3.box(1, 0.1, 0.1, 0.1))
    b.vel = Vec3(60, 0, 0, 0)
    var bi = sc.add(b^, Vec3(0.1, 0.1, 0.1, 0), False).index()
    var mx = Real(-1e9)
    for _ in range(40):
        sc.step_soft(DT, ZERO, ccd=ccd)
        mx = max(mx, sc.bset.bodies[bi].pos[0])
    return mx


# ------------------------------------------------------------ 6. at rest


def _rest(ccd: Bool) raises -> List[Vec3]:
    var sc = SCENE()
    _ = sc.add(_st(Vec3(0, -1, 0, 0)), Vec3(10, 1, 10, 0), True)
    _ = sc.add(_st(Vec3(0.3, 1, 0, 0)), Vec3(0.025, 1, 2, 0), True)
    var b = QuatBody6.at_rest(Vec3(0.17, 0.1, 0, 0), Inertia3.box(1, 0.1, 0.1, 0.1))
    var bi = sc.add_hull(b^, _cube_verts(0.1), False)
    sc.set_ccd_mode(bi, CcdMode.bullet)
    var out = List[Vec3]()
    for _ in range(120):
        sc.step_soft(DT, G, ccd=ccd)
        out.append(sc.bset.bodies[bi.index()].pos)
    return out^


# ------------------------------------------------------------- 7. train

comptime TRAIN = 1000
comptime TRAIN_SPEED: Real = 600


def _train(n: Int, ccd: Bool, gap: Real = 0.3, off: Real = 0) raises -> Tuple[Int, Int, Real]:
    """(bodies whose centre went through the wall, bodies with a non-finite
    position, the largest speed any body reached). The pile-up throws bodies
    sideways at up to 300 m/s, so in half a second some leave the 100 m of the
    wall and pass beside it: a body is through when its way from one step to
    the next meets the plane x = 0.05 within the wall."""
    var sc = SCENE()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, 0, 0, 0), Inertia3.box(1, 0.025, 50, 50)), Vec3(0.025, 50, 50, 0), True)
    for k in range(n):
        var b = QuatBody6.at_rest(Vec3(-0.5 - Real(k) * gap, off * Real(k % 3), off * Real(k % 2), 0), Inertia3.box(1, 0.1, 0.1, 0.1))
        b.vel = Vec3(TRAIN_SPEED, 0, 0, 0)
        var kind = k % 4
        if kind == 0:
            _ = sc.add(b^, Vec3(0.1, 0.1, 0.1, 0), False)
        elif kind == 1:
            _ = sc.add_sphere(b^, 0.1, False)
        elif kind == 2:
            _ = sc.add_capsule(b^, 0.08, 0.05, False)
        else:
            _ = sc.add_hull(b^, _cube_verts(0.1), False)
    var crossed = List[Bool](length=n, fill=False)
    var top = Real(0)
    var before = List[Vec3](capacity=n)
    for k in range(n):
        before.append(sc.bset.bodies[1 + k].pos)
    for _ in range(30):
        sc.step_soft(DT, ZERO, ccd=ccd)
        for k in range(n):
            var now = sc.bset.bodies[1 + k].pos
            if before[k][0] <= 0.05 and now[0] > 0.05:
                var at = before[k] + (now - before[k]) * ((0.05 - before[k][0]) / (now[0] - before[k][0]))
                if max(abs(at[1]), abs(at[2])) <= 50:
                    crossed[k] = True
                    if ccd:
                        print("  through the wall: body", k, "at", at[1], at[2], "from", before[k], "to", now)
            before[k] = now
            top = max(top, length(sc.bset.bodies[1 + k].vel))
    var c = 0
    var bad = 0
    for k in range(n):
        if crossed[k]:
            c += 1
        var p = sc.bset.bodies[1 + k].pos
        if not (p[0] == p[0] and p[1] == p[1] and p[2] == p[2]):
            bad += 1
    return (c, bad, top)


def main() raises:
    var s = Suite("ccd_gate")

    # 1. vehicle
    var cr = _drive(True, False)
    var cr0 = _drive(False, False)
    print("  car at 60 m/s over the crack: lowest chassis bottom", _fmt(cr[0]), "final x", _fmt(cr[1]), "up", _fmt(cr[2]),
        "| CCD off:", _fmt(cr0[0]), _fmt(cr0[1]))
    s.check(cr[0] > -0.05, "car over the crack: the chassis never goes below the surface (" + _fmt(cr[0]) + ")")
    var cf = _drive(True, False, False)
    print("  the same drive without the crack: final x", _fmt(cf[1]), "up", _fmt(cf[2]), "| speed 1 s after the crack", _fmt(cr[3]), "flat", _fmt(cf[3]))
    s.check(cr[1] > CRACK_X + 50, "car over the crack: crosses it (x " + _fmt(cr[1]) + ")")
    s.check(abs(cr[3] - cf[3]) < 1, "car over the crack: 1 s later within 1 m/s of the flat drive")
    s.check(cr[2] > cf[2] - 0.05, "car over the crack: as upright as on the flat")
    var dr = _drive(True, True)
    var dr0 = _drive(False, True)
    print("  car dropped at 80 m/s: lowest chassis bottom", _fmt(dr[0]), "up", _fmt(dr[2]), "| CCD off:", _fmt(dr0[0]))
    s.check(dr[0] > -0.05, "car dropped at 80 m/s onto the heightfield: stops on it (" + _fmt(dr[0]) + ")")

    # 2. debris
    var fewest = 1000
    var crossed = [0, 0]
    for pattern in [7, 8, 9]:
        for spin in [Real(1), 2]:
            var db = _debris(True, spin, pattern)
            fewest = min(fewest, db[0])
            crossed[0] += db[1]
            crossed[1] += _debris(False, spin, pattern)[1]
    print("  debris of six cubes: at least", fewest, "fragments each; crossed the wall with CCD", crossed[0], ", without", crossed[1])
    s.check(fewest >= 8, "the cubes broke into fragments (at least " + String(fewest) + " each)")
    s.eqi(crossed[0], 0, "no fragment crosses the wall with CCD")
    s.check(crossed[1] > 0, "control: fragments cross it without CCD (" + String(crossed[1]) + ")")

    # 3. NaN velocity
    var sn = SCENE()
    _ = sn.add(QuatBody6.at_rest(Vec3(0, 0, 0, 0), Inertia3.box(1, 0.025, 50, 50)), Vec3(0.025, 50, 50, 0), True)
    var nb = QuatBody6.at_rest(Vec3(-2.5, 0, 1, 0), Inertia3.box(1, 0.1, 0.1, 0.1))
    var nan = Real(0) / Real(0)
    nb.vel = Vec3(nan, 0, nan, 0)
    var ni = sn.add_hull(nb^, _cube_verts(0.1), False).index()
    var gb = QuatBody6.at_rest(Vec3(-2.5, 0, -1, 0), Inertia3.box(1, 0.1, 0.1, 0.1))
    gb.vel = Vec3(60, 0, 0, 0)
    var gi = sn.add_hull(gb^, _cube_verts(0.1), False).index()
    var gmx = Real(-1e9)
    for _ in range(30):
        sn.step_soft(DT, ZERO, ccd=True)
        gmx = max(gmx, sn.bset.bodies[gi].pos[0])
    var q = sn.counters.get(NAN_QUARANTINED)
    var np = sn.bset.bodies[ni].pos
    var finite = np[0] == np[0] and np[1] == np[1] and np[2] == np[2]
    print("  NaN velocity: quarantined", q, "times; its position finite", finite, "; the other bullet's largest x", _fmt(gmx))
    s.check(q > 0, "a NaN velocity is quarantined (counter " + String(q) + ")")
    s.check(finite, "the NaN body keeps a finite position")
    s.check(gmx < 0, "the bullet beside it still stops at the wall")

    # 4. three walls in one step
    var tw = _three_walls(True)
    var tw0 = _three_walls(False)
    print("  three walls 0.3 m apart at 2 m a step: largest x with CCD", _fmt(tw), ", without", _fmt(tw0))
    s.check(tw < 0, "the bullet stops at the first of three walls inside one step")
    # without the sweep the velocity-scaled speculative contact stops it
    # too; what makes the case hard is the step: 2 m, 40 x a wall's 0.05 m
    s.check(120 * DT > 40 * 0.05 - 1e-6, "the bullet moves 40 wall thicknesses a step")

    # 5. one triangle
    var tr = _triangle_wall(True)
    var tr0 = _triangle_wall(False)
    print("  one-triangle wall: largest x with CCD", _fmt(tr), ", without", _fmt(tr0))
    s.check(tr < 0, "a box bullet stops at a one-triangle wall")
    s.check(tr0 < 0, "without the sweep its speculative contact stops it too")

    # 6. zero displacement
    var ra = _rest(True)
    var rb = _rest(False)
    var same = True
    for k in range(len(ra)):
        if ra[k][0] != rb[k][0] or ra[k][1] != rb[k][1] or ra[k][2] != rb[k][2]:
            same = False
    s.check(same, "a CcdMode.bullet body at rest beside a wall: CCD on == off, bit for bit, 120 steps")

    # 7. 1000-body train; the control needs only 100 bodies to show crossings
    var t = _train(TRAIN, True)
    var t0 = _train(100, False)
    print("  1000-body train at 600 m/s: crossed", t[0], "| 100 bodies, CCD off: crossed", t0[0], "| largest speed", _fmt(t[2]), "off", _fmt(t0[2]))
    s.eqi(t[0], 0, "1000-body train at 600 m/s: none crosses the wall")
    s.eqi(t[1], 0, "1000-body train at 600 m/s: every position finite")
    s.check(t[2] < TRAIN_SPEED * 1.01 and t0[2] < TRAIN_SPEED * 1.01, "train: no body gets faster than the train was")
    # the pile-up is chaotic: other spacings and sideways offsets are other runs
    var more = 0
    for v in [(Real(0.31), Real(0.01)), (Real(0.28), Real(0.03)), (Real(0.35), Real(0.005)), (Real(0.3), Real(0.002))]:
        more += _train(300, True, v[0], v[1])[0]
    s.eqi(more, 0, "four 300-body trains, other spacings and offsets: none crosses")
    s.check(t0[0] > 0, "control: without CCD bodies of a 100-body train cross it")

    s.finish()
