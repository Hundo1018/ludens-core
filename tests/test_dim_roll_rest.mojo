# tier: integration
"""Rolling resistance holds a body that joints and contacts hold at the same
time (ROADMAP 17.107, issue #381; `World._solve_turn`,
`MixedWorld._turn_rows`). dt = 1/60.

A chain of ten capsules on ball joints lies over a step. Its links hang on
their neighbours and lean on the rim, so what holds them is shared by joint,
friction and rolling rows. The rolling rows began every substep at zero: the
others had moved the links by then, and the chain crept for good, faster the
more rolling resistance it had (up to 296 mm in 10 s at 0.1). The turning of
the links is damped at 1 /s: one that hangs free turns about the line through
its two joints, and nothing else stops that.

  1. 3D world, rolling 0.03 and 0.1, 8 starts each: from 15 s to 25 s no link
     moves more than 5 mm, and at least 3 of 4 chains are asleep (0 or 1 of 8
     before). The others sway by less than that: a capsule on a rim is fed a
     little energy by the length of the substep (gone with 16 substeps). Of 96
     chains 7 swayed, by up to 1.8 mm, before bodies precessed (#463), and 5
     after; of the 8 below one sways by 3.8 mm.
  2. The same with the floor and the step 2D bodies of a mixed world, under
     the chain's cross-section (held in the plane: beside it there is no
     floor; 3 starts, these rested before too) and below the plane's face.
  3. A ball that is thrown leaves the floor with the turn it has: the impulse
     of the last tick does not go on without a load.
"""
from std.math import sqrt
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3
from geometry.quat import Quat
from physics2d.dim_joint import JointDef
from physics2d.dim_mixed import MixedWorld
from physics2d.dim_world import Material, Shape3, World
from physics2d.motion import Motion
from physics2d.shape2d import Poly2, Rot2

comptime DT: Real = 1.0 / 60.0
comptime LINKS = 10


def along(face: Bool, x: Real, up: Real, side: Real) -> Vec3:
    """The plane's normal is z: up is y over a cross-section, z over a face."""
    return Vec3(x, side, up, 0) if face else Vec3(x, up, side, 0)


def start(k: Int) -> Tuple[Real, Real]:
    return (-0.17 + 0.044 * Real(k), 0.004 + 0.0037 * Real((k * 7) % 11))


def settle_mixed(mut w: MixedWorld, ids: List[Int]) -> Tuple[Bool, Real]:
    var a = List[Vec3]()
    for t in range(1500):
        w.step(DT)
        if t == 899:
            for i in ids:
                a.append(w.w3.c[i])
    var most: Real = 0
    var awake = 0
    for k in range(len(ids)):
        var d = w.w3.c[ids[k]] - a[k]
        most = max(most, sqrt((d * d).reduce_add()))
        awake += Int(w.w3.awake[ids[k]])
    return (awake == 0, most)


def chain(mut w: MixedWorld, k: Int, roll: Real, face: Bool, held: Bool = False) raises -> List[Int]:
    var at = start(k)
    var ids = List[Int]()
    var last = w.add_3d(Shape3.sphere(0.01), Vec3(0, -90, -90, 0), Quat.identity(), Motion.static)
    for i in range(LINKS):
        var x = at[0] + Real(0.35) * Real(i)
        var b = w.add_3d(
            Shape3.capsule(0.08, 0.17), along(face, x, 1, at[1] * Real(i % 2)), Quat.from_axis_angle(Vec3(0, 0, 1, 0), 1.5707963), Motion.dynamic, 500
        )
        w.w3.set_material(w.body(b), Material(friction=0.6, rolling=roll))
        w.w3.ang_damp[w.body(b).slot] = 1
        if held:
            w.w3.set_axis_locks(w.body(b), Vec3(1, 1, 0, 0), Vec3(1, 1, 1, 0))
        ids.append(w.body(b).slot)
        if i > 0:
            _ = w.add_joint(last, b, JointDef[3].ball(along(face, x - 0.175, 1, at[1] / 2)))
        last = b
    return ids^


def judge(mut s: Suite, name: String, asleep: Int, runs: Int, worst: Real):
    s.check(worst < 0.005, name + ": no link moves more than 5 mm in 10 s, most " + String(round(Float64(worst * 1000), 2)) + " mm")
    s.check(asleep * 4 >= runs * 3, name + ": at least 3 of 4 chains sleep, " + String(asleep) + " of " + String(runs))


def in_3d(mut s: Suite) raises:
    for r in range(2):
        var roll = Real(0.03) if r == 0 else Real(0.1)
        var asleep = 0
        var worst: Real = 0
        for k in range(8):
            var w = MixedWorld(Vec3(0, -10, 0, 0))
            _ = w.add_3d(Shape3.box(20, 1, 20), Vec3(0, -1, 0, 0), Quat.identity(), Motion.static)
            _ = w.add_3d(Shape3.box(0.5, 0.25, 2), Vec3(1.5, 0.25, 0, 0), Quat.identity(), Motion.static)
            var ids = chain(w, k, roll, False)
            var got = settle_mixed(w, ids)
            asleep += Int(got[0])
            worst = max(worst, got[1])
        judge(s, "3D floor, rolling " + String(roll), asleep, 8, worst)


def on_2d(mut s: Suite) raises:
    for f in range(2):
        var face = f == 1
        var asleep = 0
        var worst: Real = 0
        var runs = 8 if face else 3
        for k in range(runs):
            var w = MixedWorld(Vec3(0, 0, -10, 0) if face else Vec3(0, -10, 0, 0))
            if face:
                # the plane's bodies are the floor; the step is a 3D box on it
                _ = w.add_2d(Poly2.box(20, 20), Vec2(0, 0), Rot2.identity(), Motion.static)
                _ = w.add_3d(Shape3.box(0.5, 2, 0.25), Vec3(1.5, 0, 0.25, 0), Quat.identity(), Motion.static)
            else:
                _ = w.add_2d(Poly2.box(20, 1), Vec2(0, -1), Rot2.identity(), Motion.static)
                _ = w.add_2d(Poly2.box(0.5, 0.25), Vec2(1.5, 0.25), Rot2.identity(), Motion.static)
            var ids = chain(w, k, 0.1, face, not face)
            var got = settle_mixed(w, ids)
            asleep += Int(got[0])
            worst = max(worst, got[1])
        judge(s, "2D floor, " + String("face" if face else "cross-section"), asleep, runs, worst)


def thrown(mut s: Suite) raises:
    var w = World[3](Vec3(0, -10, 0, 0))
    var f = w.add_body(Shape3.box(50, 1, 50), Vec3(0, -1, 0, 0), Quat.identity(), Motion.static)
    w.set_material(f, Material(friction=0.6, rolling=0.05))
    var b = w.add_body(Shape3.sphere(0.5), Vec3(0, 0.5, 0, 0), Quat.identity(), Motion.dynamic)
    w.set_material(b, Material(friction=0.6, rolling=0.05))
    w.set_velocity(b, Vec3(4, 0, 0, 0), Vec3(0, 0, -8, 0))
    for _ in range(30):
        w.step(DT)
    w.set_velocity(b, Vec3(4, 5, 0, 0), Vec3(0, 0, -8, 0))
    for _ in range(20):
        w.step(DT)
    s.check(abs(w.w[b.slot][2] + 8) < 1e-3, "a ball thrown up keeps its turn, " + String(w.w[b.slot][2]) + " rad/s")


def main() raises:
    var s = Suite("dim_roll_rest")
    in_3d(s)
    on_2d(s)
    thrown(s)
    s.finish()
