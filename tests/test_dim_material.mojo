# tier: integration
"""Materials and axis locks of `World[D]` and `MixedWorld` (ROADMAP 17.107
step 3). dt = 1/60, gravity 10 m/s^2. Cases 1 to 6 are one program run with
D = 2 and D = 3; a slope is a tilted gravity on a level floor.

  1. Static friction 0.6, kinetic 0.3: at tan 0.45 a box at rest stays, one
     that slides goes on with g cos (tan - 0.3); at tan 0.65 it starts by
     itself. Without a static value the box at tan 0.45 slides.
  2. Combine modes for friction 0.2 on 0.8 (deceleration on a level floor):
     geometric mean 0.4 (default), average 0.5, minimum 0.2, product 0.16,
     maximum 0.8; where the two bodies disagree the higher mode wins. The
     same for restitution with minimum and maximum.
  3. Rolling resistance c: a ball of radius r rolling on a level floor
     decelerates with c g / (r (1 + I / m r^2)); on a slope it stays below
     tan = c / r and rolls above it.
  4. Surface velocity: a static belt carries a box up to its speed, turned
     half a turn it carries it the other way, and started under a sleeping
     box it wakes it.
  5. Axis locks: a locked axis keeps position and velocity 0 bit for bit
     under gravity, a hit at 50 m/s and a stack on top; a body hit along its
     locked axis stops the other like a wall, one hit along a free axis
     moves; a locked turn stays locked.
  6. Bad values raise and change nothing.
  7. 3D only: resistance to spin about the contact normal, and a body that
     may turn about one axis only.
  8. Lowering and raising keep friction, restitution, damping, gravity scale
     and the collision mask (they went back to the defaults), and map
     surface velocity and locks onto the plane and back. A lock that is
     oblique to the plane's axes refuses the lowering.
  9. The same rules in the rows between a 3D and a 2D body: static friction
     and a belt across the plane (section) and at its face, rolling
     resistance of a 3D ball on a 2D floor.
"""

from std.math import sqrt, nan
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3
from geometry.quat import Quat
from collision.material import Combine
from physics2d.shape2d import Poly2, Rot2, PI
from physics2d.dim_world import World, Shape3, BodyId, Material, VT, BT, ShapeT, RotT, rot_identity
from physics2d.motion import Motion
from physics2d.dim_mixed import MixedWorld, Plane3, DimChange

comptime DT: Real = Real(1) / 60


def vec[D: Int](x: Real, y: Real) -> VT[D]:
    comptime if D == 2:
        return rebind[VT[D]](Vec2(x, y))
    else:
        return rebind[VT[D]](Vec3(x, y, 0, 0))


def box[D: Int](hx: Real, hy: Real) -> ShapeT[D]:
    comptime if D == 2:
        return rebind[ShapeT[D]](Poly2.box(hx, hy))
    else:
        return rebind[ShapeT[D]](Shape3.box(hx, hy, hx))


def ball[D: Int](r: Real) -> ShapeT[D]:
    comptime if D == 2:
        return rebind[ShapeT[D]](Poly2.circle(Vec2(0, 0), r))
    else:
        return rebind[ShapeT[D]](Shape3.sphere(r))


def about_z[D: Int](w: Real) -> BT[D]:
    comptime if D == 2:
        return rebind[BT[D]](w)
    else:
        return rebind[BT[D]](Vec3(0, 0, w, 0))


def half_turn[D: Int]() -> RotT[D]:
    comptime if D == 2:
        return rebind[RotT[D]](Rot2.from_angle(PI))
    else:
        return rebind[RotT[D]](Quat(0, 0, 1, 0))


def slope[D: Int](tan: Real) -> VT[D]:
    var c = Real(1) / sqrt(1 + tan * tan)
    return vec[D](10 * tan * c, -10 * c)


def with_floor[D: Int](g: VT[D]) raises -> World[D]:
    var w = World[D](g)
    _ = w.add_body(box[D](200, 0.5), vec[D](0, -0.5), rot_identity[D](), Motion.static)
    return w^


def add[D: Int](mut w: World[D], s: ShapeT[D], x: Real, y: Real) raises -> BodyId:
    var id = w.add_body(s, vec[D](x, y), rot_identity[D](), Motion.dynamic)
    w.can_sleep[id.slot] = False
    return id


def run[D: Int](mut w: World[D], ticks: Int) raises:
    for _ in range(ticks):
        w.step(DT)


def slide_from[D: Int](tan: Real, mu_s: Real, v0: Real) raises -> Vec2:
    """Speed after 1 s and distance of a box on a slope."""
    var w = with_floor[D](slope[D](tan))
    var b = add[D](w, box[D](0.5, 0.25), 0, 0.25)
    for i in range(2):
        var id = BodyId(i, w.gen[i])
        var m = w.material(id)
        m.friction = 0.3
        m.static_friction = mu_s
        w.set_material(id, m)
    w.set_velocity(b, vec[D](v0, 0), about_z[D](0))
    run(w, 60)
    return Vec2(w.v[b.slot][0], w.c[b.slot][0])


def deceleration[D: Int](mode_floor: Combine, mode_box: Combine) raises -> Real:
    var w = with_floor[D](vec[D](0, -10))
    var b = add[D](w, box[D](0.5, 0.25), 0, 0.25)
    var f = BodyId(0, w.gen[0])
    var mf = w.material(f)
    mf.friction = 0.2
    mf.friction_combine = mode_floor
    w.set_material(f, mf)
    var mb = w.material(b)
    mb.friction = 0.8
    mb.friction_combine = mode_box
    w.set_material(b, mb)
    w.set_velocity(b, vec[D](10, 0), about_z[D](0))
    run(w, 30)
    return (10 - w.v[b.slot][0]) / 5  # over g x 0.5 s


def rebound[D: Int](mode: Combine) raises -> Real:
    """Upward speed after a ball (e = 0.9) falls on a floor (e = 0.3) at 5 m/s."""
    var w = with_floor[D](vec[D](0, 0))
    var b = add[D](w, ball[D](0.5), 0, 1)
    var f = BodyId(0, w.gen[0])
    var mf = w.material(f)
    mf.restitution = 0.3
    mf.restitution_combine = mode
    w.set_material(f, mf)
    var mb = w.material(b)
    mb.restitution = 0.9
    mb.restitution_combine = mode
    w.set_material(b, mb)
    w.set_velocity(b, vec[D](0, -5), about_z[D](0))
    run(w, 30)
    return w.v[b.slot][1] / 5


def rolling[D: Int](tan: Real, c: Real, v0: Real, ticks: Int) raises -> Vec2:
    var w = with_floor[D](slope[D](tan))
    var b = add[D](w, ball[D](0.5), 0, 0.5)
    var m = w.material(b)
    m.rolling = c
    w.set_material(b, m)
    w.set_velocity(b, vec[D](v0, 0), about_z[D](-v0 / 0.5))
    run(w, ticks)
    return Vec2(w.v[b.slot][0], w.c[b.slot][0])


def both[D: Int](mut s: Suite) raises:
    var d = String(D) + "D "
    # 1. static friction
    var stay = slide_from[D](0.45, 0.6, 0)
    s.check(abs(stay[1]) < 0.002 and abs(stay[0]) < 0.002, d + "tan 0.45 under static 0.6: a box at rest stays, moved " + String(stay[1]))
    var plain = slide_from[D](0.45, -1, 0)
    s.check(plain[0] > 1, d + "without a static value it slides, " + String(plain[0]) + " m/s after 1 s")
    var a = 10 * (Real(0.45) - 0.3) / sqrt(1 + Real(0.45) * Real(0.45))
    var go = slide_from[D](0.45, 0.6, 0.5)
    s.check(abs(go[0] - (0.5 + a)) < 0.02 * (0.5 + a), d + "a sliding box goes on under kinetic 0.3: " + String(go[0]) + " want " + String(0.5 + a))
    var over = slide_from[D](0.65, 0.6, 0)
    s.check(over[0] > 1, d + "tan 0.65 over static 0.6: it starts, " + String(over[0]) + " m/s after 1 s")

    # 2. combine modes
    var names = [String("geometric"), String("average"), String("minimum"), String("product"), String("maximum")]
    var modes = [Combine.geometric, Combine.average, Combine.minimum, Combine.multiply, Combine.maximum]
    var want = [Real(0.4), Real(0.5), Real(0.2), Real(0.16), Real(0.8)]
    for k in range(5):
        var got = deceleration[D](modes[k], modes[k])
        s.check(abs(got - want[k]) < 0.01, d + "friction 0.2 on 0.8, " + names[k] + ": " + String(got) + " want " + String(want[k]))
    s.check(abs(deceleration[D](Combine.minimum, Combine.maximum) - 0.8) < 0.01, d + "minimum against maximum: maximum wins")
    s.check(abs(deceleration[D](Combine.multiply, Combine.geometric) - 0.16) < 0.01, d + "product against the default: product wins")
    s.check(abs(rebound[D](Combine.maximum) - 0.9) < 0.01, d + "restitution, maximum: 0.9")
    s.check(abs(rebound[D](Combine.minimum) - 0.3) < 0.01, d + "restitution, minimum: 0.3")

    # 3. rolling resistance
    var k_i: Real = 0.5 if D == 2 else 0.4
    var dec = Real(0.02) * 10 / (0.5 * (1 + k_i))
    var r1 = rolling[D](0, 0.02, 3, 120)
    s.check(abs((3 - r1[0]) / 2 - dec) < 0.03 * dec, d + "a rolling ball slows with " + String((3 - r1[0]) / 2) + " m/s^2, want " + String(dec))
    var r0 = rolling[D](0, 0, 3, 120)
    s.check(abs(r0[0] - 3) < 0.01, d + "without it the ball keeps its speed, " + String(r0[0]))
    var r2 = rolling[D](0, 0.02, 0.5, 600)
    s.check(abs(r2[0]) < 1e-3, d + "it comes to rest and does not turn back, " + String(r2[0]))
    var hold = rolling[D](0.03, 0.02, 0, 300)
    s.check(abs(hold[1]) < 0.005, d + "tan 0.03 under c / r 0.04: the ball stays, moved " + String(hold[1]))
    var rolls = rolling[D](0.06, 0.02, 0, 300)
    s.check(rolls[0] > 0.3, d + "tan 0.06 over it: the ball rolls, " + String(rolls[0]) + " m/s")

    # 4. surface velocity
    for turn in range(2):
        var w = World[D](vec[D](0, -10))
        var f = w.add_body(
            box[D](200, 0.5), vec[D](0, -0.5), rot_identity[D]() if turn == 0 else half_turn[D](), Motion.static
        )
        var b = add[D](w, box[D](0.5, 0.25), 0, 0.25)
        w.can_sleep[b.slot] = True
        run(w, 120)
        s.check(not w.awake[b.slot], d + "the box sleeps on the stopped belt")
        w.set_surface_velocity(f, vec[D](2, 0))
        run(w, 120)
        var want_v: Real = 2 if turn == 0 else -2
        s.check(abs(w.v[b.slot][0] - want_v) < 0.02, d + "belt at 2 m/s, half turns " + String(turn) + ": the box moves at " + String(w.v[b.slot][0]))
        s.check(w.c[b.slot][1] > 0.24 and w.c[b.slot][1] < 0.26, d + "and stays on it")

    # 5. axis locks
    var w = with_floor[D](vec[D](0, -10))
    var held = add[D](w, box[D](0.5, 0.5), 0, 3)
    w.set_velocity(held, vec[D](1, 1), about_z[D](1))
    w.set_axis_locks(held, vec[D](0, 1), about_z[D](1))
    s.check(w.v[held.slot][1] == 0 and w.v[held.slot][0] == 1, d + "locking stops the motion along the axis and no other")
    var shot = add[D](w, ball[D](0.2), 0.1, 9)
    w.set_velocity(shot, vec[D](0, -50), about_z[D](0))
    w.set_velocity(held, vec[D](0, 0), about_z[D](0))
    var y0 = w.c[held.slot][1]
    for i in range(3):
        _ = add[D](w, box[D](0.4, 0.4), 0, Real(12 + i))
    var worst: Real = 0
    var turned: Real = 0
    for _ in range(300):
        w.step(DT)
        worst = max(worst, abs(w.c[held.slot][1] - y0), abs(w.v[held.slot][1]))
        comptime if D == 2:
            turned = max(turned, abs(rebind[Rot2](w.q[held.slot]).s), abs(rebind[Real](w.w[held.slot])))
        else:
            turned = max(turned, abs(w.w[held.slot][2]))
    s.check(worst == 0, d + "locked in y: gravity, a hit at 50 m/s and a stack move it by " + String(worst))
    s.check(turned == 0, d + "locked turn: it did not turn, " + String(turned))

    # hit along the free axis: like a body that only cannot turn; along the
    # locked one: it stays, and the other rebounds no more than from a wall
    # (at rest beside it, 1e-5 of its 10 m/s may be left)
    for axis in range(2):
        var got = List[Vec2]()
        for kind in range(2):
            var z = World[D](vec[D](0, 0))
            var wall = axis == 1 and kind == 1
            var still = z.add_body(box[D](0.5, 0.5), vec[D](0, 0), rot_identity[D](), Motion.static if wall else Motion.dynamic)
            if not wall:
                z.set_axis_locks(still, vec[D](0, Real(1) if kind == 0 else Real(0)), about_z[D](1))
            var hit = add[D](z, box[D](0.5, 0.5), Real(-3) if axis == 0 else Real(0), Real(0) if axis == 0 else Real(-3))
            z.set_velocity(hit, vec[D](10, 0) if axis == 0 else vec[D](0, 10), about_z[D](0))
            z.set_axis_locks(hit, vec[D](0, 0), about_z[D](1))  # neither turns: a turning box drags the other sideways
            run(z, 60)
            got.append(Vec2(z.v[still.slot][axis], z.v[hit.slot][axis]))
        if axis == 0:
            s.check(
                abs(got[0][0] - got[1][0]) < 1e-4 and abs(got[0][1] - got[1][1]) < 1e-4 and abs(got[0][0] + got[0][1] - 10) < 1e-4,
                d + "hit along its free axis: speeds " + String(got[0][0]) + ", " + String(got[0][1]) + ", without that lock " + String(got[1][0]) + ", " + String(got[1][1]),
            )
        else:
            s.check(
                got[0][0] == 0 and got[0][1] <= 1e-4 and got[0][1] >= got[1][1],
                d + "hit along its locked axis it stays, the other leaves with " + String(got[0][1]) + ", from a static wall " + String(got[1][1]),
            )

    # 6. bad values
    var bw = with_floor[D](vec[D](0, -10))
    var bb = add[D](bw, box[D](0.5, 0.5), 0, 0.5)
    var raised = 0
    for k in range(9):
        var m = bw.material(bb)
        if k == 0:
            m.friction = -1
        elif k == 1:
            m.friction = nan[DType.float32]()
        elif k == 2:
            m.restitution = 1.5
        elif k == 3:
            m.rolling = -0.1
        elif k == 4:
            m.static_friction = Real.max * 2
        elif k == 5:
            m.static_friction = nan[DType.float32]()
        elif k == 6:
            m.spinning = Real.max * 2
        elif k == 7:
            m.rolling = nan[DType.float32]()
        try:
            if k == 8:
                bw.set_surface_velocity(bb, vec[D](nan[DType.float32](), 0))
            else:
                bw.set_material(bb, m)
        except:
            raised += 1
    s.eqi(raised, 9, d + "nine bad values raise")
    s.check(bw.friction[bb.slot] == Real(0.6) and bw.restitution[bb.slot] == 0, d + "and leave the material as it was")
    bw.remove_body(bb)
    var gone = False
    try:
        bw.set_axis_locks(bb, vec[D](1, 0), about_z[D](0))
    except:
        gone = True
    s.check(gone, d + "a removed body raises")
    var again = add[D](bw, box[D](0.5, 0.5), 0, 0.5)
    s.check(again.slot == bb.slot and bw.material(again).static_friction < 0, d + "a new body in its slot starts with the default material")


def only_3d(mut s: Suite) raises:
    # 7. spin about the normal, one free turning axis
    var w = with_floor[3](Vec3(0, -10, 0, 0))
    var b = add[3](w, Shape3.sphere(0.5), 0, 0.5)
    var m = w.material(b)
    m.spinning = 0.01
    w.set_material(b, m)
    w.set_velocity(b, Vec3(0, 0, 0, 0), Vec3(0, 20, 0, 0))
    run(w, 60)
    var want = Real(0.01) * 10 / (Real(0.4) * 0.25)
    s.check(abs((20 - w.w[b.slot][1]) - want) < 0.03 * want, "3D a ball spinning on the spot loses " + String(20 - w.w[b.slot][1]) + " rad/s in 1 s, want " + String(want))

    var door = World[3](Vec3(0, 0, 0, 0))
    var leaf = add[3](door, Shape3.box(1, 1, 0.1), 0, 0)
    door.set_axis_locks(leaf, Vec3(1, 1, 1, 0), Vec3(1, 0, 1, 0))
    var bullet = door.add_body(Shape3.sphere(0.2), Vec3(0.8, 0.7, -3, 0), Quat.identity(), Motion.dynamic)
    door.set_velocity(bullet, Vec3(0, 0, 20, 0), Vec3(0, 0, 0, 0))
    var other: Real = 0
    for _ in range(60):
        door.step(DT)
        other = max(other, abs(door.w[leaf.slot][0]), abs(door.w[leaf.slot][2]))
        other = max(other, abs(door.c[leaf.slot][0]), abs(door.c[leaf.slot][2]))
    s.check(abs(door.w[leaf.slot][1]) > 0.5 and other == 0, "3D a door turns about its free axis only, " + String(door.w[leaf.slot][1]) + " rad/s, elsewhere " + String(other))


def changes(mut s: Suite) raises:
    # 8. lowering and raising
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    _ = w.add_2d(Poly2.box(50, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static)
    var id = w.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 5, 0, 0), Quat.identity(), Motion.dynamic)
    var b = w.body(id)
    var m = Material(friction=0.1, static_friction=0.2, friction_combine=Combine.minimum, restitution=0.7, restitution_combine=Combine.multiply, rolling=0.03, spinning=0.04)
    w.w3.set_material(b, m)
    w.w3.category[b.slot] = 4
    w.w3.mask[b.slot] = 0
    w.w3.gravity_scale[b.slot] = 0.5
    w.w3.lin_damp[b.slot] = 0.25
    w.w3.ang_damp[b.slot] = 0.75
    w.w3.can_sleep[b.slot] = False
    w.w3.set_surface_velocity(b, Vec3(1, 2, 3, 0))
    w.w3.set_axis_locks(b, Vec3(1, 0, 1, 0), Vec3(1, 1, 0, 0))
    s.check(w.lower(id) == DimChange.ok, "lowered")
    var j = w.body(id).slot
    s.check(w.w2s[0].material(w.body(id)) == m, "the material is the same on the plane")
    s.check(w.w2s[0].category[j] == 4 and w.w2s[0].mask[j] == 0, "category and mask are the same on the plane")
    s.check(w.w2s[0].gravity_scale[j] == 0.5 and w.w2s[0].lin_damp[j] == 0.25 and w.w2s[0].ang_damp[j] == 0.75 and not w.w2s[0].can_sleep[j], "gravity scale, damping and can_sleep too")
    s.check(w.w2s[0].surface[j][0] == 1 and w.w2s[0].surface[j][1] == 2, "the surface velocity is its part in the plane")
    s.check(w.w2s[0].free_lin[j][0] == 0 and w.w2s[0].free_lin[j][1] == 1 and w.w2s[0].free_ang[j] == 1, "x is locked on the plane, y and the turn are free")
    for _ in range(120):
        w.step(DT)
    s.check(w.w2s[0].c[j][1] < -2, "with mask 0 it falls through the 2D floor, y " + String(w.w2s[0].c[j][1]))
    w.w2s[0].gravity_scale[j] = 0.125
    s.check(w.raise_up(id) == DimChange.ok, "raised")
    var r = w.body(id)
    s.check(w.w3.material(r) == m and w.w3.mask[r.slot] == 0 and w.w3.gravity_scale[r.slot] == 0.125, "raised with its material, its mask and the gravity scale set on the plane")
    s.check(w.w3.surface[r.slot][2] == 3 and w.w3.free_lin[r.slot][2] == 0 and w.w3.free_ang[r.slot][0] == 0 and w.w3.free_ang[r.slot][2] == 1, "and the parts that left the plane")

    var o = MixedWorld(Vec3(0, 0, 0, 0))
    var c45 = sqrt(Real(0.5))
    var tilted = o.add_plane(Plane3.from_view(Vec3(0, 0, 0, 0), Vec3(c45, c45, 0, 0), Vec3(-c45, c45, 0, 0)))
    var e = o.add_3d(Shape3.sphere(0.5), Vec3(0, 0, 0, 0), Quat.identity(), Motion.dynamic)
    o.w3.set_axis_locks(o.body(e), Vec3(1, 0, 0, 0), Vec3(0, 0, 0, 0))
    s.check(o.lower(e, tilted) == DimChange.refused_locks, "x locked, plane axes at 45 degrees: refused")
    s.eqi(o.dimension(e), 3, "and still 3D")
    o.w3.set_axis_locks(o.body(e), Vec3(1, 1, 0, 0), Vec3(0, 0, 0, 0))
    s.check(o.lower(e, tilted) == DimChange.ok, "x and y locked: both plane axes are locked")
    var ej = o.body(e).slot
    s.check(o.w2s[tilted].free_lin[ej][0] == 0 and o.w2s[tilted].free_lin[ej][1] == 0, "neither axis of the plane is free")
    o.w2s[tilted].set_axis_locks(o.body(e), Vec2(0, 0), 0)
    s.check(o.raise_up(e) == DimChange.refused_locks, "freed on the oblique plane: no world axis to free, raising is refused")

    # a plane that moves keeps them too, and forces given before a change act after it
    var p = MixedWorld(Vec3(0, 0, 0, 0))
    var k = p.add_plane(Plane3.xy(0))
    var x = p.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 0, 0, 0), Quat.identity(), Motion.dynamic)
    p.w3.set_material(p.body(x), m)
    p.w3.mask[p.body(x).slot] = 2
    p.w3.set_axis_locks(p.body(x), Vec3(0, 1, 0, 0), Vec3(0, 0, 0, 0))
    p.w3.set_surface_velocity(p.body(x), Vec3(1, 2, 3, 0))
    p.w3.force[p.body(x).slot] = Vec3(60, 0, 0, 0)
    p.request_lower(x, k)
    p.step(DT)
    var xj = p.body(x).slot
    s.check(p.dimension(x) == 2 and abs(p.w2s[k].v[xj][0] - 1) < 1e-5, "60 N on 1 kg for one tick, lowered in that tick: 1 m/s, " + String(p.w2s[k].v[xj][0]))
    s.check(p.move_plane(k, Plane3.xz(0)) == DimChange.ok, "the plane turns from xy to xz")
    xj = p.body(x).slot
    s.check(p.w2s[k].material(p.body(x)) == m and p.w2s[k].mask[xj] == 2, "material and mask are kept when the plane turns")
    s.check(p.w2s[k].free_lin[xj][0] == 1 and p.w2s[k].free_lin[xj][1] == 1, "the y lock is along the new normal: both axes free")
    s.check(abs(p.w2s[k].surface[xj][0] - 1) < 1e-5 and abs(p.w2s[k].surface[xj][1] + 3) < 1e-5, "the surface velocity is its part in the new plane, " + String(p.w2s[k].surface[xj][0]) + ", " + String(p.w2s[k].surface[xj][1]))
    s.check(p.raise_up(x) == DimChange.ok, "raised")
    s.check(p.w3.free_lin[p.body(x).slot][1] == 0 and p.w3.surface[p.body(x).slot][1] == 2, "with the y lock and the y part of the surface velocity")
    s.check(p.w3.surface[p.body(x).slot][0] == 1 and p.w3.surface[p.body(x).slot][2] == 3, "and the other parts bit for bit")


def across(mut s: Suite) raises:
    # 9. rows between 3D and 2D
    for face in range(2):
        var name = String("face") if face == 1 else String("section")
        for fast in range(2):
            var tan: Real = 0.45
            var c = Real(1) / sqrt(1 + tan * tan)
            var g = Vec3(10 * tan * c, -10 * c, 0, 0) if face == 0 else Vec3(10 * tan * c, 0, -10 * c, 0)
            var w = MixedWorld(g)
            var f = w.add_2d(Poly2.box(50, Real(0.5) if face == 0 else Real(50)), Vec2(0, Real(-0.5) if face == 0 else Real(0)), Rot2.identity(), Motion.static)
            var at = Vec3(0, 0.5, 0, 0) if face == 0 else Vec3(0, 0, 0.5, 0)
            var e = w.add_3d(Shape3.box(0.5, 0.5, 0.5), at, Quat.identity(), Motion.dynamic)
            var mat = Material(friction=0.3, static_friction=0.6)
            w.w2s[0].set_material(w.body(f), mat)
            w.w3.set_material(w.body(e), mat)
            w.w3.set_velocity(w.body(e), Vec3(0.5 * Real(fast), 0, 0, 0), Vec3(0, 0, 0, 0))
            for _ in range(60):
                w.step(DT)
            var v = w.w3.v[0][0]
            if fast == 0:
                s.check(abs(w.w3.c[0][0]) < 0.003, name + ": a 3D box on a 2D slope stays under static friction, moved " + String(w.w3.c[0][0]))
            else:
                var want = Real(0.5) + 10 * (tan - 0.3) * c
                s.check(abs(v - want) < 0.03 * want, name + ": sliding it goes on under kinetic friction, " + String(v) + " want " + String(want))
        var bg = Vec3(0, -10, 0, 0) if face == 0 else Vec3(0, 0, -10, 0)
        var bw = MixedWorld(bg)
        var belt = bw.add_2d(Poly2.box(50, Real(0.5) if face == 0 else Real(50)), Vec2(0, Real(-0.5) if face == 0 else Real(0)), Rot2.identity(), Motion.static)
        bw.w2s[0].set_surface_velocity(bw.body(belt), Vec2(2, 0))
        _ = bw.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 0.5, 0, 0) if face == 0 else Vec3(0, 0, 0.5, 0), Quat.identity(), Motion.dynamic)
        for _ in range(120):
            bw.step(DT)
        if face == 1:
            # started under a sleeping box
            var sw = MixedWorld(bg)
            var sf = sw.add_2d(Poly2.box(50, 50), Vec2(0, 0), Rot2.identity(), Motion.static)
            _ = sw.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 0, 0.5, 0), Quat.identity(), Motion.dynamic)
            for _ in range(120):
                sw.step(DT)
            s.check(not sw.w3.awake[0], "the 3D box sleeps on the 2D floor")
            sw.w2s[0].set_surface_velocity(sw.body(sf), Vec2(2, 0))
            for _ in range(120):
                sw.step(DT)
            s.check(abs(sw.w3.v[0][0] - 2) < 0.03, "the belt wakes it and carries it at " + String(sw.w3.v[0][0]) + " m/s")
        # a 3D box locked along x stays on the belt
        var lw = MixedWorld(bg)
        var lf = lw.add_2d(Poly2.box(50, Real(0.5) if face == 0 else Real(50)), Vec2(0, Real(-0.5) if face == 0 else Real(0)), Rot2.identity(), Motion.static)
        lw.w2s[0].set_surface_velocity(lw.body(lf), Vec2(2, 0))
        var le = lw.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 0.5, 0, 0) if face == 0 else Vec3(0, 0, 0.5, 0), Quat.identity(), Motion.dynamic)
        lw.w3.set_axis_locks(lw.body(le), Vec3(1, 0, 0, 0), Vec3(1, 1, 1, 0))
        for _ in range(120):
            lw.step(DT)
        s.check(lw.w3.c[0][0] == 0 and abs(lw.w3.c[0][1 if face == 0 else 2] - 0.5) < 0.01, name + ": locked along x the belt does not move it")
        s.check(abs(bw.w3.v[0][0] - 2) < 0.03, name + ": a 2D belt carries a 3D box at " + String(bw.w3.v[0][0]) + " m/s")
        var rw = MixedWorld(bg)
        _ = rw.add_2d(Poly2.box(50, Real(0.5) if face == 0 else Real(50)), Vec2(0, Real(-0.5) if face == 0 else Real(0)), Rot2.identity(), Motion.static)
        var re = rw.add_3d(Shape3.sphere(0.5), Vec3(0, 0.5, 0, 0) if face == 0 else Vec3(0, 0, 0.5, 0), Quat.identity(), Motion.dynamic)
        var rm = rw.w3.material(rw.body(re))
        rm.rolling = 0.02
        rw.w3.set_material(rw.body(re), rm)
        rw.w3.set_velocity(rw.body(re), Vec3(3, 0, 0, 0), Vec3(0, 0, -6, 0) if face == 0 else Vec3(0, 6, 0, 0))
        for _ in range(120):
            rw.step(DT)
        var dec = (3 - rw.w3.v[0][0]) / 2
        var want_dec = Real(0.02) * 10 / (0.5 * Real(1.4))
        s.check(abs(dec - want_dec) < 0.05 * want_dec, name + ": a 3D ball rolling on a 2D floor slows with " + String(dec) + ", want " + String(want_dec))


def main() raises:
    var s = Suite("dim_material")
    both[2](s)
    both[3](s)
    only_3d(s)
    changes(s)
    across(s)
    s.finish()
