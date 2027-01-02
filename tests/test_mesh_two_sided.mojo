# tier: integration
"""Triangle meshes block from both sides (ROADMAP 17.46, #273).

A `TriMesh` is a surface without thickness: whichever side of a triangle a
body's centre is on is the side it is pushed out to. Before, a sphere or a
capsule behind the winding met nothing, and a box or a hull was stopped while
shallow and pushed THROUGH once deep. Heightfields keep one solid side.

Every sheet scene runs with both windings of the same triangles and the two
must agree.

  1. Rest: six shapes on a 10 x 10-quad sheet.
  2. Fast: the same shapes falling at 3, 20 and 60 m/s, with and without CCD
     (1 m a step against a 0.2 m half height).
  3. Deep: the centre starts 0.9, 0.5 and 0.1 half heights from the sheet.
  4. Slide: 3 m/s across the seams without friction: no kick, no braking.
  5. Closed mesh: a ball rolls off the edge of a box made of 12 triangles as
     it does off a box collider: the triangles seen from behind (the side
     wall below the edge) must not brake it.
  6. A room: 24 mixed bodies inside a closed box mesh whose normals point
     out, shaken by turning gravity for 600 steps: none leaves.
  7. A heightfield is solid below, as before: a ball under it is not held up
     against its underside, a box sunk to 0.05 m above its centre comes up.
  8. A single triangle, hit off centre at 60 m/s from behind.
  9. Saved on the way to the edge of scene 5: after a load every shape goes
     on bit for bit (the edges' flags are computed again).
"""

from geometry.trig import sin, cos
from harness.runner import Suite
from geometry.vec import Real, Vec3, length
from collision.collider_set import CompoundSpec
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6
from physics.body_set import CcdMode
from physics.serialize import scene_from_bytes, scene_to_bytes

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)
comptime ZERO = Vec3(0, 0, 0, 0)
comptime H: Real = 0.2  # every shape's half height
comptime SHAPES = 6
comptime SCENE = ContactScene6[QuatBody6]


def _name(k: Int) -> String:
    var n: List[String] = ["box", "sphere", "capsule", "hull", "ellipsoid", "compound"]
    return n[k]


def _still(p: Vec3) -> QuatBody6:
    return QuatBody6.at_rest(p, Inertia3.box(1, 1, 1, 1))


def _cube_verts(h: Real) -> List[Real]:
    var v = List[Real]()
    for c in range(8):
        v.append(h if c & 1 else -h)
        v.append(h if c & 2 else -h)
        v.append(h if c & 4 else -h)
    return v^


def _spawn(mut sc: SCENE, k: Int, p: Vec3, vel: Vec3 = ZERO) raises -> Int:
    var b = QuatBody6.at_rest(p, Inertia3.box(1, H, H, H))
    b.vel = vel
    if k == 0:
        return sc.add(b^, Vec3(H, H, H, 0), False).index()
    if k == 1:
        return sc.add_sphere(b^, H, False).index()
    if k == 2:
        return sc.add_capsule(b^, H * 0.5, H * 0.5, False).index()
    if k == 3:
        return sc.add_hull(b^, _cube_verts(H), False).index()
    if k == 4:
        return sc.add_ellipsoid(b^, Vec3(H * 1.5, H, H * 1.5, 0), False).index()
    var sp = CompoundSpec()
    sp.box(Vec3(H, H, H, 0), Vec3(-H, 0, 0, 0))
    sp.box(Vec3(H, H, H, 0), Vec3(H, 0, 0, 0))
    return sc.add_compound(b^, sp, 100, False).index()


def _sheet(mut sc: SCENE, up: Bool, n: Int = 10, size: Real = 10) raises:
    """n x n quads in y = 0, wound to face up or down."""
    var v = List[Real]()
    var ix = List[Int]()
    for j in range(n + 1):
        for i in range(n + 1):
            v.append(-size / 2 + size * Real(i) / Real(n))
            v.append(0)
            v.append(-size / 2 + size * Real(j) / Real(n))
    for j in range(n):
        for i in range(n):
            var a = j * (n + 1) + i
            var b = a + 1
            var c = a + n + 1
            var d = c + 1
            var t: List[Int] = [a, c, b, b, c, d]
            for k in range(2):
                ix.append(t[3 * k])
                ix.append(t[3 * k + (1 if up else 2)])
                ix.append(t[3 * k + (2 if up else 1)])
    _ = sc.add_trimesh(_still(ZERO), v, ix)


def _box_mesh(h: Real) -> Tuple[List[Real], List[Int]]:
    """A closed cube of 12 triangles, normals out."""
    var ix: List[Int] = [
        0, 2, 3, 0, 3, 1, 4, 5, 7, 4, 7, 6, 0, 1, 5, 0, 5, 4,
        2, 6, 7, 2, 7, 3, 0, 4, 6, 0, 6, 2, 1, 3, 7, 1, 7, 5,
    ]
    return (_cube_verts(h), ix^)


def _fall(k: Int, up: Bool, y: Real, speed: Real, g: Vec3, ccd: Bool, steps: Int) raises -> Tuple[Real, Real]:
    """(lowest, final) centre height of shape `k`."""
    var sc = SCENE()
    _sheet(sc, up)
    var i = _spawn(sc, k, Vec3(0.13, y, 0.21, 0), Vec3(0, -speed, 0, 0))
    if ccd:
        sc.set_ccd_mode(sc.bset.id_of(i), CcdMode.bullet)
    var lo = y
    for _ in range(steps):
        sc.step_soft(DT, g, ccd=ccd)
        lo = min(lo, sc.bset.bodies[i].pos[1])
    return (lo, sc.bset.bodies[i].pos[1])


def _slide(k: Int, up: Bool) raises -> Tuple[Real, Real]:
    """(speed after 1 s, largest |vy|) sliding at 3 m/s without friction."""
    var sc = SCENE()
    _sheet(sc, up, 20)
    var i = _spawn(sc, k, Vec3(-2, H, 0.21, 0), Vec3(3, 0, 0, 0))
    sc.set_friction(0, 0)
    sc.set_friction(i, 0)
    var vy = Real(0)
    for _ in range(60):
        sc.step_soft(DT, G)
        vy = max(vy, abs(sc.bset.bodies[i].vel[1]))
    return (sc.bset.bodies[i].vel[0], vy)


def _roll_off(k: Int, mesh: Bool) raises -> List[Vec3]:
    """Shape `k` sent at 1.5 m/s over the top edge of a 1 m cube."""
    var sc = SCENE()
    if mesh:
        var m = _box_mesh(0.5)
        _ = sc.add_trimesh(_still(ZERO), m[0], m[1])
    else:
        _ = sc.add(_still(ZERO), Vec3(0.5, 0.5, 0.5, 0), True)
    var i = _spawn(sc, k, Vec3(0, 0.5 + H, 0, 0), Vec3(1.5, 0, 0, 0))
    sc.set_friction(0, 0)
    sc.set_friction(i, 0)
    var out = List[Vec3]()
    for _ in range(45):
        sc.step_soft(DT, G)
        out.append(sc.bset.bodies[i].pos)
    return out^


def _loaded(k: Int) raises -> Real:
    """How far shape `k` gets from where it would have been when it is saved and loaded before it leaves the edge; -1 when
    only other bits of the two scenes differ."""
    var sc = SCENE()
    var m = _box_mesh(0.5)
    _ = sc.add_trimesh(_still(ZERO), m[0], m[1])
    var i = _spawn(sc, k, Vec3(0, 0.5 + H, 0, 0), Vec3(1.5, 0, 0, 0))
    sc.set_friction(0, 0)
    sc.set_friction(i, 0)
    for _ in range(10):
        sc.step_soft(DT, G)
    var b = scene_from_bytes(scene_to_bytes(sc))
    var far = Real(0)
    var same = True
    for _ in range(35):
        sc.step_soft(DT, G)
        b.step_soft(DT, G)
        same = same and scene_to_bytes(sc) == scene_to_bytes(b)
        far = max(far, length(sc.bset.bodies[i].pos - b.bset.bodies[i].pos))
    return far if same or far > 0 else -1


def _room() raises -> Tuple[Int, Real]:
    """(bodies that left, largest |coordinate|) of 24 bodies in a 3 m room."""
    var sc = SCENE()
    var m = _box_mesh(1.5)
    _ = sc.add_trimesh(_still(ZERO), m[0], m[1])
    var ids = List[Int]()
    for n in range(24):
        var p = Vec3(Real(n % 3) * 0.9 - 0.9, Real(n // 9) * 0.9 - 0.9, Real((n // 3) % 3) * 0.9 - 0.9, 0)
        ids.append(_spawn(sc, n % SHAPES, p))
    var far = Real(0)
    var gone = 0
    for s in range(600):
        var a = Real(s) * 0.05
        sc.step_soft(DT, Vec3(cos(a) * 15, sin(a) * 15, sin(a * 0.7) * 15, 0), ccd=True)
    for i in ids:
        var p = sc.bset.bodies[i].pos
        var r = max(abs(p[0]), max(abs(p[1]), abs(p[2])))
        far = max(far, r)
        if not (r < 1.5):
            gone += 1
    return (gone, far)


def main() raises:
    var s = Suite("mesh_two_sided")

    for k in range(SHAPES):
        var a = _fall(k, True, 0.5, 0, G, False, 240)
        var b = _fall(k, False, 0.5, 0, G, False, 240)
        s.check(abs(a[1] - H) < 3e-3, _name(k) + " rests on the front")
        s.check(abs(b[1] - a[1]) < 1e-3, _name(k) + " rests on the back at the same height")

    for k in range(SHAPES):
        var worst = Real(1)
        for v in [Real(3), Real(20), Real(60)]:
            for ccd in [False, True]:
                worst = min(worst, _fall(k, False, 2.3, v, ZERO, ccd, 90)[0])
        print("  fast,", _name(k), "lowest centre", worst)
        s.check(worst > 0, _name(k) + " at 3 / 20 / 60 m/s from behind: the centre never crosses")

    for k in range(SHAPES):
        var ok = True
        for f in [Real(0.9), Real(0.5), Real(0.1)]:
            for up in [True, False]:
                var y = _fall(k, up, H * f, 0, ZERO, False, 240)[1]
                if not (y > H - 0.01):
                    ok = False
                    print("  deep,", _name(k), "start", f, "front" if up else "back", "ends at", y)
        s.check(ok, _name(k) + " starting deep comes out on its own side, both windings")

    for k in range(SHAPES):
        var a = _slide(k, True)
        var b = _slide(k, False)
        s.check(abs(b[0] - a[0]) < 5e-3 and b[0] > 2.99, _name(k) + " slides over the back at the front's speed")
        s.check(b[1] < max(a[1] * 1.01, 1e-3), _name(k) + " is not thrown up by a seam of the back")

    for k in range(3):
        var a = _roll_off(k, True)
        var b = _roll_off(k, False)
        var top = Real(0)
        for q in range(len(a)):
            top = max(top, a[q][1])
        var n = len(a) - 1
        print("  off the edge,", _name(k), "x after 0.75 s, mesh", a[n][0], "box collider", b[n][0], "highest", top)
        s.check(abs(a[n][0] - b[n][0]) < 0.01, _name(k) + " leaves a closed mesh's edge at the speed it leaves a box")
        s.check(top < 0.5 + H + 2e-3, _name(k) + " is not thrown up by the edge")

    for k in range(SHAPES):
        var far = _loaded(k)
        if far != 0:
            print("  loaded,", _name(k), "ends up to", far, "m away")
        s.check(far == 0, _name(k) + " goes over the edge after a load as without one")

    var r = _room()
    print("  room: left", r[0], "largest |coordinate|", r[1])
    s.eqi(r[0], 0, "a room seen from inside keeps its bodies")

    var hf = SCENE()
    _ = hf.add_heightfield(_still(ZERO), List[Real](length=36, fill=0), 6, 6, 1, -2.5, -2.5)
    var hb = _spawn(hf, 0, Vec3(0.13, 0.05, 0.21, 0))
    var hs = _spawn(hf, 1, Vec3(1.33, -1, 0.21, 0), Vec3(0, 12, 0, 0))
    var top = Real(-1)
    for _ in range(240):
        hf.step_soft(DT, G)
        top = max(top, hf.bset.bodies[hs].pos[1])
    s.check(abs(hf.bset.bodies[hb].pos[1] - H) < 3e-3, "heightfield: a sunk box comes up")
    s.check(top > 1, "heightfield: a ball thrown up from below is not stopped by the underside")

    var mx = Real(-1)
    for k in range(SHAPES):
        for ccd in [False, True]:
            for off in [Real(0), Real(0.7), Real(1.4)]:
                var sc = SCENE()
                var v: List[Real] = [0, -3, -3, 0, 3, -3, 0, 0, 3]
                var ix: List[Int] = [0, 1, 2]
                _ = sc.add_trimesh(_still(ZERO), v, ix)
                var i = _spawn(sc, k, Vec3(-2.5, off, -1, 0), Vec3(60, 0, 0, 0))
                for _ in range(60):
                    sc.step_soft(DT, ZERO, ccd=ccd)
                    mx = max(mx, sc.bset.bodies[i].pos[0])
    print("  one triangle from behind at 60 m/s: largest x", mx)
    s.check(mx < 0, "one triangle hit from behind at 60 m/s stops every shape")
    s.finish()
