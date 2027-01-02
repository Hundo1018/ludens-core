# tier: integration
"""3-D water in an `EmbedWorld` (ROADMAP 17.97, slice 11). `test_flip_solids` has the water solver by itself.

  hover      a push that balances gravity leaves a body exactly where it is (`BodySet.set_push`).
  buoyancy   a sphere, a box, a turned box, a capsule, a hull and a plus sign of two boxes under water get rho g V.
  floats     boxes of 0.1 to 0.9 times the water's density float as deep as they should; one of 2 lies on the bottom, sleeps, and
             wakes when its water goes.
  corks      floats smaller than a cell or thin as one come up from the bottom and float as deep as Archimedes says.
  squeezed   bodies from 1/1000 of the water's density up, in a heap in small tanks with posts: none is shot out.
  raft       a flat hull: the water in the thin gap under it does not shoot up at it.
  save       saved and loaded at ticks 0, 50 and 300, every later tick hashes like the world that was not.
  extremes   20 m/s into the water, bodies larger than the tank, a tank without water, one full of solids, a tilted gravity, and
             50 floaters of mixed shapes: finite, and no particle outside the tank or deep in a body.
  origin     the world's origin moves and the water goes along.
  scene      a scene holds the tanks as they start; one is built at the place of its parent, and not below a turned one.
  undo       adding and removing a tank, back and forth, with `UndoLog` and `SnapshotUndo`; the water comes back as it was.
  level      `clear_level` takes the tanks along and what stays wakes; streaming leaves them.
  refused    bad tanks and cut-off blobs change nothing.

`PART=0..8` runs one part.
"""
from std.math import isfinite, nan
from std.os import getenv
from std.random import random_float64, seed
from harness.runner import Suite
from geometry.quat import Quat
from geometry.vec import Real, Vec3, length
from collision.world_query import point_distance
from embed.entities import EntityPose, NO_ENTITY
from embed.partition import set_streaming, stream
from embed.scene_io import SceneDoc, check_assets, export_scene, fill_scene, import_scene, scene_from_fields, scene_to_fields, validate_scene
from embed.stream_rows import StreamSpec
from embed.undo import EditLog, SnapshotUndo, UndoLog
from gameplay.large_world import WorldPos
from physics.serialize import BinWriter
from embed.water_tanks import TankSpec, WaterFill
from embed.world import EmbedWorld, pack_body, unpack_body
from collision.collider_set import CompoundSpec
from physics.rigid6 import Inertia3, QuatBody6

comptime DT: Float64 = 1.0 / 60.0
comptime G: Real = 9.8


def v(x: Real, y: Real, z: Real) -> Vec3:
    return Vec3(x, y, z, 0)


def basin(mut w: EmbedWorld, nx: Int, ny: Int, nz: Int, full: Int, cell: Real) raises:
    """A tank at the origin filled `full` cells high, with a floor and walls for the bodies."""
    var x = Real(nx) * cell
    var y = Real(ny) * cell
    var z = Real(nz) * cell
    _ = w.add_box(v(x / 2, -0.5, z / 2), v(x, 0.5, z), 1, True)
    for s in [Real(0), Real(1)]:
        _ = w.add_box(v(s * x + (2 * s - 1) * 0.5, y, z / 2), v(0.5, y, z), 1, True)
        _ = w.add_box(v(x / 2, y, s * z + (2 * s - 1) * 0.5), v(x, y, 0.5), 1, True)
    var fills = List[WaterFill]()
    if full > 0:
        fills.append(WaterFill(0, 0, 0, nx, full, nz))
    _ = w.add_water_tank(TankSpec(v(0, 0, 0), nx, ny, nz, cell, fills^))


def cube_points(h: Real) -> List[Vec3]:
    var out = List[Vec3]()
    for x in [-h, h]:
        for y in [-h, h]:
            for z in [-h, h]:
                out.append(v(x, y, z))
    return out^


def slot(h: Int64) -> Int:
    return unpack_body(h).index()


def finite(w: EmbedWorld) raises -> Bool:
    for h in w.bodies():
        var s = w.state(h)
        for a in range(3):
            if not isfinite(s.pos[a]) or not isfinite(s.vel[a]) or not isfinite(s.omega[a]):
                return False
    ref f = w.tanks[0].water
    for q in range(f.count()):
        if not isfinite(f.px[q] + f.py[q] + f.pz[q] + f.pu[q] + f.pv[q] + f.pw[q]):
            return False
    return True


def outside(w: EmbedWorld) -> Int:
    """Particles that are not in the tank."""
    ref f = w.tanks[0].water
    ref s = w.tanks[0].spec
    var n = 0
    for q in range(f.count()):
        if (
            f.px[q] < 0 or f.py[q] < 0 or f.pz[q] < 0
            or f.px[q] > Real(s.nx) * s.cell or f.py[q] > Real(s.ny) * s.cell or f.pz[q] > Real(s.nz) * s.cell
        ):
            n += 1
    return n


def mean_height(w: EmbedWorld) -> Real:
    ref f = w.tanks[0].water
    var sum = Float64(0)
    for q in range(f.count()):
        sum += Float64(f.py[q])
    return Real(sum / Float64(f.count()))


def deepest(w: EmbedWorld) raises -> Real:
    """How far inside a body a particle is at most, in cells."""
    var poses = w.scene.query_poses()
    var worst = Real(0)
    for p in w.water_points(0):
        for b in range(len(w.scene.bset)):
            if not w.scene.bset.is_removed(b) and not w.scene.bset.is_static(b):
                worst = max(worst, -point_distance(w.scene.colliders, b, poses[b], p).dist)
    return worst / w.tanks[0].spec.cell


def hover(mut s: Suite) raises:
    var w = EmbedWorld(DT, v(0, -G, 0))
    var h = w.add_box(v(0, 5, 0), v(0.2, 0.3, 0.4), 32, False)
    for _ in range(25):  # not so long that it sleeps
        w.scene.bset.set_push(slot(h), v(0, 32 * G, 0), v(0, 0, 0))
        w.physics_tick()
    s.almost(Float64(w.state(h).pos[1]), 5, "a push equal to its weight: after 25 ticks the box is where it was", tol=1e-5)
    w.physics_tick()
    s.check(w.state(h).vel[1] < -0.16, "without a new push it falls")


def buoyancy(mut s: Suite) raises:
    var worst = Real(0)
    var line = String()
    for kind in range(6):
        var w = EmbedWorld(DT, v(0, -G, 0))
        basin(w, 14, 16, 14, 14, 0.1)
        var at = v(0.71, 0.68, 0.72)
        var vol: Real
        var h: Int64
        # so heavy that the push hardly moves it, and without weight
        if kind == 0:
            h = w.add_sphere(at, 0.3, 1e6, False)
            vol = 0.1130973
        elif kind == 3:
            h = w.add_capsule(at, 0.25, 0.15, 1e6, False)
            vol = 0.1243547
        elif kind == 4:
            h = w.add_hull(at, cube_points(0.3), 1e6, False)
            vol = 0.216
        elif kind == 5:
            # a plus sign: the two bars share a cube of 0.2
            var plus = CompoundSpec()
            plus.box(v(0.3, 0.1, 0.1), v(0, 0, 0))
            plus.box(v(0.1, 0.3, 0.1), v(0, 0, 0))
            h = pack_body(w.scene.add_compound(QuatBody6.at_rest(at, Inertia3.box(Real(1), 1, 1, 1)), plus, 1e6 / 0.048, False))
            vol = 0.04
        else:
            h = w.add_box(at, v(0.3, 0.3, 0.3), 1e6, False)
            vol = 0.216
        if kind == 2 or kind == 3 or kind == 4:
            w.teleport(h, at, Quat.from_axis_angle(v(0.6, 0, 0.8), 0.6))
        w.scene.bset.gravity_scale[slot(h)] = 0
        w.scene.bset.any_props = True
        w.scene.bset.can_sleep[slot(h)] = False
        var push = Real(0)
        for t in range(150):
            if t < 90:
                w.physics_tick()
                continue
            w._step_tanks()
            push += w.scene.bset.spread_force[slot(h)][1] / 60
            w.scene.step(Real(DT), v(0, -G, 0), w.cfg)
        var r = push / (1000 * G * vol)
        line += " " + String(round(r, 3))
        worst = max(worst, abs(r - 1))
    print("  push over rho g V (sphere, box, turned box, capsule, hull, plus sign):" + line)
    s.check(worst < 0.03, "within 3 % of Archimedes for every shape")


def floats(mut s: Suite) raises:
    var w = EmbedWorld(DT, v(0, -G, 0))
    basin(w, 26, 14, 10, 8, 0.1)
    var hs = List[Int64]()
    for k in range(4):
        var rho = [Real(100), Real(300), Real(500), Real(900)][k]
        hs.append(w.add_box(v(0.35 + 0.62 * Real(k), 1.0 - rho / 1000 * 0.4, 0.5), v(0.2, 0.2, 0.2), 0.064 * rho, False))
    var sunk = w.add_box(v(1.3, 0.3, 0.2), v(0.1, 0.1, 0.1), 0.008 * 2000, False)
    for _ in range(600):
        w.physics_tick()
    var moved = Real(0.064 * 1.8) / (2.6 * 1.0) + Real(0.008) / 2.6
    var worst = Real(0)
    var line = String()
    for k in range(4):
        var rho = [Real(100), Real(300), Real(500), Real(900)][k]
        var want = 0.8 + moved + 0.2 - rho / 1000 * 0.4
        var got = w.state(hs[k]).pos[1]
        line += " " + String(round((got - want) * 10, 2))
        if rho < 200 or rho > 800:  # the others turn over to float on an edge
            worst = max(worst, abs(got - want) * 10)
        s.check(abs(got - want) < 0.05 + 0.04, "a box of " + String(Int(rho)) + " kg/m3 floats")
    print("  height of the floats less what it should be, in cells:" + line)
    s.check(worst < 0.5, "density 0.1 and 0.9: within half a cell")
    s.almost(Float64(w.state(sunk).pos[1]), 0.1, "density 2 lies on the bottom", tol=0.01)
    s.check(w.is_sleeping(sunk), "and sleeps there")
    var heavy = w.add_box(v(1.3, 3, 0.7), v(0.15, 0.15, 0.15), 0.027 * 8000, False)
    var woke = False
    for _ in range(120):
        w.physics_tick()
        woke = woke or not w.is_sleeping(sunk)
    s.check(woke, "8 kg/dm3 falling in beside it wakes it")
    for _ in range(400):
        w.physics_tick()
    s.check(w.is_sleeping(sunk) and w.is_sleeping(heavy), "both sleep again")
    w.remove_water_tank(0)
    s.check(not w.is_sleeping(sunk), "they wake when the water is taken away")
    for _ in range(200):
        w.physics_tick()
    s.check(w.state(hs[0]).pos[1] < 0.5, "and what floated has fallen")


def ball_depth(ratio: Real) -> Real:
    """How deep a ball of radius 1 floats at `ratio` times the water's density: d^2 (3 - d) = 4 ratio."""
    var lo = Real(0)
    var hi = Real(2)
    for _ in range(30):
        var d = (lo + hi) / 2
        if d * d * (3 - d) < 4 * ratio:
            lo = d
        else:
            hi = d
    return lo


def corks(mut s: Suite) raises:
    """In cells: balls 0.6 and 1 wide, a brick of 1 x 0.6 x 1, a board of 6 x 0.8 x 6, a stick of 8 x 1 x 1."""
    var worst = Real(0)
    var off = String()
    for rho in [Real(5), Real(800)]:
        for kind in range(5):
            var w = EmbedWorld(DT, v(0, -G, 0))
            basin(w, 16, 14, 16, 8, 0.1)
            var at = v(0.83, 0.3, 0.77)
            var h: Int64
            var volume: Real
            var bottom: Real  # below the centre, when it floats
            var deep: Real
            if kind < 2:
                var r = [Real(0.03), Real(0.05)][kind]
                volume = 4.18879 * r * r * r
                h = w.add_sphere(at, r, rho * volume, False)
                bottom = r
                deep = ball_depth(rho / 1000) * r
            else:
                var half = [v(0.05, 0.03, 0.05), v(0.3, 0.04, 0.3), v(0.4, 0.05, 0.05)][kind - 2]
                volume = 8 * half[0] * half[1] * half[2]
                h = w.add_box(at, half, rho * volume, False)
                bottom = half[1]
                deep = 2 * half[1] * rho / 1000
            var sum = Real(0)
            for t in range(600):
                w.physics_tick()
                if t >= 480:
                    sum += w.state(h).pos[1] / 120
            var surface = 0.8 + rho / 1000 * volume / (1.6 * 1.6)
            var d = (sum - (surface - deep + bottom)) / 0.1
            worst = max(worst, abs(d))
            off += " " + String(round(d, 2))
    print("  height of the corks less what it should be, in cells:" + off)
    s.check(worst < 0.5, "corks, boards and sticks of a cell or less rise from the bottom and float within half a cell of their place")


def heap(number: Int, ticks: Int) raises -> Tuple[Real, Real]:
    """Up to 10 balls, boxes and capsules of 0.001 to 8 times the water's density dropped into a small tank with up to 3
    posts, all at random; the fastest body and the fastest particle."""
    seed(number)
    var nx = 9 + Int(some(0, 14))
    var ny = 7 + Int(some(0, 9))
    var nz = 9 + Int(some(0, 14))
    var x = 0.1 * Real(nx)
    var y = 0.1 * Real(ny)
    var z = 0.1 * Real(nz)
    var w = EmbedWorld(DT, v(0, -G, 0))
    basin(w, nx, ny, nz, 0, 0.1)
    w.remove_water_tank(0)
    for _ in range(Int(some(0, 4))):
        var at = v(some(0, x), some(0, 0.7 * y), some(0, z))
        _ = w.add_box(at, v(some(0.03, 0.3), some(0.03, 0.3), some(0.03, 0.3)), 0, True)
    var dam = number % 3 == 0
    var t = w.add_water_tank(TankSpec(v(0, 0, 0), nx, ny, nz, 0.1, [WaterFill(0, 0, 0, nx // 2 if dam else nx, ny if dam else ny // 2 + 1, nz)]))
    var ids = List[Int64]()
    for _ in range(1 + Int(some(0, 10))):
        var at = v(some(0.2, x - 0.2), some(0.2, y + 0.6), some(0.2, z - 0.2))
        var rho = 1000 * Real(10) ** some(-3, 0.9)
        var a = some(0.05, 0.25)
        var b = some(0.05, 0.25)
        var c = some(0.05, 0.25)
        var kind = Int(some(0, 3))
        if kind == 0:
            ids.append(w.add_sphere(at, a, rho * 4.19 * a * a * a, False))
        elif kind == 1:
            ids.append(w.add_box(at, v(a, b, c), rho * 8 * a * b * c, False))
        else:
            ids.append(w.add_capsule(at, a, b, rho * 3.14 * a * a * (2 * b + 1.33 * a), False))
    var body = Real(0)
    var drop = Real(0)
    for _ in range(ticks):
        w.physics_tick()
        for h in ids:
            body = max(body, length(w.state(h).vel))
        ref f = w.tanks[t].water
        for q in range(f.count()):
            drop = max(drop, length(v(f.pu[q], f.pv[q], f.pw[q])))
    return (body, drop)


def some(lo: Real, hi: Real) -> Real:
    return Real(random_float64(Float64(lo), Float64(hi)))


def squeezed(mut s: Suite) raises:
    """These eight went wrong before small solids were covered by volume and `FlipWater._owed` had a bound: a body at up to
    120 m/s, a particle at up to 1,290. What falls 2 m goes 6 m/s."""
    var body = Real(0)
    var drop = Real(0)
    for number in [76, 77, 78, 118, 127, 204, 237, 242]:
        var r = heap(number, 120)
        body = max(body, r[0])
        drop = max(drop, r[1])
    print("  heaps: fastest body", round(body, 2), "m/s, fastest particle", round(drop, 2), "m/s")
    s.check(body < 10 and drop < 20, "nothing is shot out of a heap of light and heavy bodies in the water")

    var w = EmbedWorld(DT, v(0, -G, 0))
    basin(w, 20, 14, 20, 7, 0.1)
    var h = w.add_box(v(1, 0.86, 1), v(0.5, 0.15, 0.5), 3, False)
    _ = w.add_box(v(1, 1.17, 1), v(0.2, 0.15, 0.2), 60, False)
    var top = Real(0)
    for _ in range(600):
        w.physics_tick()
        top = max(top, w.state(h).pos[1])
    s.check(top < 1.2, "a raft of 3 kg with a crate of 60 kg on it does not take off (it went 4 km up)")


def raft(mut s: Suite) raises:
    var w = EmbedWorld(DT, v(0, -G, 0))
    basin(w, 12, 14, 12, 8, 0.1)
    var h = w.add_box(v(0.6, 0.83, 0.6), v(0.3, 0.12, 0.3), 0.0864 * 500, False)
    var top = Real(0)
    var up = Real(1)
    var speed = Real(0)
    for t in range(1300):
        w.physics_tick()
        var b = w.state(h)
        up = min(up, b.rot.rotate(v(0, 1, 0))[1])
        if t >= 300:
            speed = max(speed, length(b.vel))
            ref f = w.tanks[0].water
            for q in range(f.count()):
                top = max(top, length(v(f.pu[q], f.pv[q], f.pw[q])))
    print("  raft: fastest particle", round(top, 2), "m/s, the raft", round(speed, 3), "m/s, lowest cosine of its tilt", round(up, 4))
    s.check(top < 1.5, "the water in the gap under a flat hull does not shoot up at it")
    s.check(speed < 0.15 and up > 0.95, "and the raft lies still and level")
    # asleep in the water, then woken in the middle of a tick by what lands on it: the water carries it from the start
    var i = unpack_body(h).slot
    w.set_velocity(h, v(0, 0, 0), v(0, 0, 0))
    w.scene.bset.sleeping[i] = True
    var on = w.state(h).pos
    _ = w.add_sphere(on + v(0, 0.2, 0), 0.05, 0.05, False)
    var slept = 0
    speed = 0
    for _ in range(40):
        w.physics_tick()
        slept += Int(w.is_sleeping(h))
        speed = max(speed, length(w.state(h).vel))
    print("  asleep for", slept, "ticks, then hit: fastest", round(speed, 3), "m/s")
    s.check(slept > 2 and not w.is_sleeping(h) and speed < 0.1, "a sleeping raft that is hit does not fall for a tick")


def busy(hull: Bool = True) raises -> EmbedWorld:
    """Floats, a sunk body that falls asleep, a paddle, a second tank and one that was removed."""
    var w = EmbedWorld(DT, v(0, -G, 0))
    basin(w, 16, 12, 10, 6, 0.1)
    _ = w.add_box(v(0.4, 0.8, 0.5), v(0.15, 0.1, 0.2), 6, False)
    _ = w.add_sphere(v(0.9, 1.4, 0.4), 0.16, 5, False)
    if hull:  # a scene wants it from an asset
        _ = w.add_hull(v(1.2, 0.3, 0.7), cube_points(0.12), 40, False)
    var paddle = w.add_box(v(1.45, 0.5, 0.5), v(0.06, 0.3, 0.3), 1, False)
    w.set_kinematic(paddle)
    w.set_velocity(paddle, v(-0.05, 0, 0), v(0, 0.3, 0))
    var gone = w.add_water_tank(TankSpec(v(5, 0, 0), 4, 4, 4, 0.2, [WaterFill(0, 0, 0, 4, 2, 4)]))
    _ = w.add_water_tank(TankSpec(v(8, 0, 0), 6, 6, 6, 0.2, [WaterFill(0, 0, 0, 2, 6, 6)], density=800))
    w.remove_water_tank(gone)
    return w^


def save(mut s: Suite) raises:
    var a = busy()
    var twin = busy()
    var others = List[EmbedWorld]()
    var same = True
    var twins = True
    for t in range(360):
        if t == 0 or t == 50 or t == 300:
            var b = EmbedWorld(DT, v(0, -G, 0))
            b.load(a.save())
            others.append(b^)
        a.physics_tick()
        for k in range(len(others)):
            others[k].physics_tick()
            same = same and others[k].hash() == a.hash()
        if t < 60:
            twin.physics_tick()
            twins = twins and twin.hash() == a.hash()
    s.check(same, "loaded at ticks 0, 50 and 300, each hashes like the first at every tick to 360")
    s.check(twins, "two worlds made alike stay alike")
    s.check(a.water_tank_count() == 2 and others[2].water_tank_count() == 2, "and the removed tank stays removed")


def extremes(mut s: Suite) raises:
    var ok = True
    var out = 0
    var deep = Real(0)
    for kind in range(5):
        var w = EmbedWorld(DT, v(0, -G, 0) if kind != 4 else v(3, -G, 1))
        if kind == 0:
            basin(w, 12, 16, 12, 8, 0.1)
            var h = w.add_box(v(0.6, 2, 0.6), v(0.2, 0.2, 0.2), 200, False)
            w.set_velocity(h, v(0, -20, 0), v(5, 3, 1))
        elif kind == 1:
            basin(w, 8, 8, 8, 5, 0.1)
            _ = w.add_box(v(0.4, 1.6, 0.4), v(3, 0.9, 3), 4000, True)  # its underside is in the water
        elif kind == 2:
            basin(w, 8, 8, 8, 0, 0.1)
            _ = w.add_sphere(v(0.4, 0.6, 0.4), 0.2, 5, False)
        elif kind == 3:
            basin(w, 8, 8, 8, 5, 0.1)
            _ = w.add_box(v(0.4, 0.4, 0.4), v(0.45, 0.45, 0.45), 1, True)
        else:
            basin(w, 10, 10, 10, 5, 0.1)
            _ = w.add_sphere(v(0.5, 0.5, 0.5), 0.15, 5, False)
        for _ in range(180):
            w.physics_tick()
            deep = max(deep, deepest(w)) if kind == 0 else deep
        ok = ok and finite(w) and w.error == ""
        out += outside(w)
    s.check(ok, "20 m/s, a lid over the tank, no water, all solid, tilted gravity: finite")
    s.check(out == 0, "and no particle leaves the tank")
    s.check(deep < 0.5, "at 20 m/s no particle gets deeper than half a cell into the box")
    # and onto the bottom, which a box heavier than water reaches: only the tick it lands in can go deeper
    var late = 0
    for k in range(2):
        var w = EmbedWorld(DT, v(0, -G, 0))
        basin(w, 12, 16, 12, 8, 0.1)
        var h = w.add_box(v(0.6, 1.1, 0.6), v(0.2, 0.2, 0.2), 192, False)
        w.set_velocity(h, v(0, Real(-5) if k == 0 else Real(-20), 0), v(5, 3, 1))
        for _ in range(90):
            w.physics_tick()
            late += 1 if deepest(w) > 0.5 else 0
    s.check(late <= 1, "a box of 3 times the density thrown to the bottom: deeper for one tick at most")


def crowd(mut s: Suite) raises:
    var w = EmbedWorld(DT, v(0, -G, 0))
    basin(w, 24, 16, 24, 7, 0.1)
    for k in range(50):
        var at = v(0.2 + 0.28 * Real(k % 8), 0.9 + 0.3 * Real(k // 32), 0.25 + 0.6 * Real((k // 8) % 4))
        var rho = 100 + 45 * Real(k % 19)
        if k % 4 == 0:
            _ = w.add_box(at, v(0.12, 0.1, 0.14), 0.01344 * rho, False)
        elif k % 4 == 1:
            _ = w.add_sphere(at, 0.12, 0.0072 * rho, False)
        elif k % 4 == 2:
            _ = w.add_capsule(at, 0.09, 0.08, 0.0071 * rho, False)
        else:
            _ = w.add_hull(at, cube_points(0.11), 0.01065 * rho, False)
    var ok = True
    var deep = Real(0)
    var out = 0
    var iters = 0
    var solved = True
    var sunk = Real(1e9)
    for t in range(1800):
        w.physics_tick()
        iters += w.tanks[0].water.last.iters
        solved = solved and w.tanks[0].water.last.converged
        if t % 60 == 59:
            ok = ok and finite(w)
            deep = max(deep, deepest(w))
            out += outside(w)
            sunk = min(sunk, mean_height(w))
    s.check(sunk > 0.345, "and the water keeps its volume: its mean height never falls below the 0.35 m it started with")
    var low = Real(1e9)
    var fast = Real(0)
    for h in w.bodies():
        if not w.scene.bset.is_static(slot(h)):
            low = min(low, w.state(h).pos[1])
            fast = max(fast, length(w.state(h).vel))
    s.check(solved and iters < 30 * 1800, "the pressure converges in every tick, in under 30 iterations on average (80 with the diagonal alone)")
    print("  50 floaters after 30 s: lowest", round(low, 3), "m, fastest", round(fast, 3), "m/s, deepest particle", round(deep, 2), "cells")
    s.check(ok and out == 0, "50 mixed floaters for 30 s: finite, no particle outside")
    s.check(deep < 0.5, "no particle deeper than half a cell in a body")
    s.check(low > 0.4 and fast < 0.5, "they all float and are nearly at rest")


def origin(mut s: Suite) raises:
    var a = busy()
    for _ in range(20):
        a.physics_tick()
    var before = a.water_points(0)
    a.shift_origin(v(16, -8, 32))
    var after = a.water_points(0)
    var worst = Real(0)
    for q in range(len(before)):
        worst = max(worst, length(before[q] - v(16, -8, 32) - after[q]))
    s.check(worst < 1e-4, "the water is moved with the bodies")
    for _ in range(100):
        a.physics_tick()
    s.check(finite(a) and a.state(a.bodies()[5]).pos[1] > 8.4, "and what floats goes on floating")


def rows(doc: SceneDoc) raises -> String:
    var out = String()
    for f in scene_to_fields(doc):
        out += f.path + "=" + f.text + "\n"
    return out


def scene(mut s: Suite) raises:
    var a = busy(False)
    var doc = export_scene(a)
    var b = EmbedWorld(DT, v(0, -G, 0))
    import_scene(b, scene_from_fields(scene_to_fields(doc)))
    s.check(rows(export_scene(b)) == rows(doc) and len(doc.tanks) == 2, "out of a scene and back: the same rows, two tanks")
    s.check(b.tanks[1].spec.density == 800 and b.tanks[1].water.count() == a.tanks[2].water.count(), "with their water")
    for _ in range(30):
        a.physics_tick()
        b.physics_tick()
    s.check(rows(export_scene(a)) != rows(doc), "bodies have moved")
    var spec = export_scene(a).tanks[0].copy()
    s.check(len(spec.fills) == 1 and spec.fills[0].y1 == 6, "the tank of a running world is written as it started")
    var host = EmbedWorld(DT, v(0, -G, 0))
    var pose = EntityPose(v(10, 2, -3), Quat.identity())
    _ = fill_scene(host, doc, NO_ENTITY, pose, False)
    s.check(length(host.tanks[0].spec.lo - v(10, 2, -3)) < 1e-6, "added elsewhere, it is there")
    var no = 0
    try:
        check_assets(host, doc, Quat.from_axis_angle(v(0, 1, 0), 0.5))
    except:
        no += 1
    doc.tanks[0].cell = 0
    try:
        validate_scene(doc)
    except:
        no += 1
    s.check(no == 2, "a turned place and a cell of 0 are refused")


def tank_bytes(w: EmbedWorld, t: Int) raises -> List[UInt8]:
    """Everything a save holds of tank `t`: its water, and what rests in it."""
    var out = BinWriter()
    w.tanks[t].write(out)
    return out.b.copy()


def bodies_same(w: EmbedWorld, b0: List[Vec3]) raises -> Bool:
    var hs = w.bodies()
    for k in range(len(hs)):
        if any((w.state(hs[k]).pos - b0[k]).ne(0)):
            return False
    return len(hs) == len(b0)


def edits[L: EditLog, //, make: def() raises thin -> L](mut s: Suite, name: String) raises:
    var w = busy()
    var log = make()
    for _ in range(20):
        w.physics_tick()
    var h0 = w.hash()
    var t0 = tank_bytes(w, 0)
    var b0 = List[Vec3]()
    for b in w.bodies():
        b0.append(w.state(b).pos)
    log.begin(w, "remove")
    log.touch_water_tank(w, 0)
    w.remove_water_tank(0)
    log.commit(w)
    var h1 = w.hash()
    log.begin(w, "add")
    var t = w.add_water_tank(TankSpec(v(-9, 0, 0), 4, 4, 4, 0.1, [WaterFill(0, 0, 0, 4, 2, 4)]))
    log.created_water_tank(w, t)
    log.commit(w)
    var h2 = w.hash()
    log.begin(w, "both")
    var u = w.add_water_tank(TankSpec(v(-20, 0, 0), 4, 4, 4, 0.1, [WaterFill(0, 0, 0, 4, 2, 4)]))
    log.created_water_tank(w, u)
    log.touch_water_tank(w, u)
    w.remove_water_tank(u)
    log.abort(w)
    var ok = w.water_tank_count() == 2
    for _ in range(2):
        ok = ok and log.undo(w) and w.water_tank_count() == 1 and log.undo(w) and tank_bytes(w, 0) == t0
        ok = ok and bodies_same(w, b0)
        ok = ok and log.redo(w) and w.water_tank_count() == 1 and log.redo(w) and w.water_tank_count() == 2
    s.check(ok, name + ": there and back twice, the water as it was when its tank went")
    _ = log.undo(w)
    _ = log.undo(w)
    for _ in range(120):
        w.physics_tick()
    s.check(finite(w) and outside(w) == 0 and w.error == "", name + ": and it runs on")
    s.check(log.bytes() > w.tanks[0].water.count() * 24, name + ": its memory counts the water")
    s.check(h1 != h0 and h2 != h1, name + ": and the edits did something")


def new_log() raises -> UndoLog:
    return UndoLog()


def new_snapshots() raises -> SnapshotUndo:
    return SnapshotUndo()


def level(mut s: Suite) raises:
    var w = busy()
    var stays = w.bodies()[5]
    w.set_persistent(w.entity_of(stays), True)
    for _ in range(60):
        w.physics_tick()
    _ = w.clear_level()
    s.check(w.water_tank_count() == 0 and len(w.bodies()) == 1, "the tanks go with the level")
    var y = w.state(w.bodies()[0]).pos[1]
    for _ in range(30):
        w.physics_tick()
    s.check(w.state(w.bodies()[0]).pos[1] < y - 0.8, "and what floated in one and stays falls")

    var a = busy()
    set_streaming(a, StreamSpec(20, 30))
    for _ in range(5):
        _ = stream(a, [WorldPos(1, 0, 0)])
        a.physics_tick()
    var some = len(a.bodies())
    _ = stream(a, [WorldPos(500, 0, 0)])
    s.check(some > 5 and len(a.bodies()) < some and a.water_tank_count() == 2, "bodies are unloaded, tanks are not")
    for _ in range(30):
        a.physics_tick()
    _ = stream(a, [WorldPos(1, 0, 0)])
    for _ in range(120):
        a.physics_tick()
    s.check(len(a.bodies()) == some and finite(a) and outside(a) == 0, "they come back into the water")


def refused(mut s: Suite) raises:
    var w = busy()
    var h = w.hash()
    var bad = List[TankSpec]()
    var one: List[WaterFill] = [WaterFill(0, 0, 0, 2, 2, 2)]
    bad.append(TankSpec(v(nan[DType.float32](), 0, 0), 4, 4, 4, 0.1, one.copy()))
    bad.append(TankSpec(v(0, 0, 0), 1, 4, 4, 0.1, List[WaterFill]()))
    bad.append(TankSpec(v(0, 0, 0), 1 << 20, 1 << 20, 1 << 40, 0.1, one.copy()))
    bad.append(TankSpec(v(0, 0, 0), 4, 4, 4, 0, one.copy()))
    bad.append(TankSpec(v(0, 0, 0), 4, 4, 4, nan[DType.float32](), one.copy()))
    bad.append(TankSpec(v(0, 0, 0), 4, 4, 4, 0.1, one.copy(), density=0))
    bad.append(TankSpec(v(0, 0, 0), 4, 4, 4, 0.1, [WaterFill(0, 0, 0, 5, 2, 2)]))
    bad.append(TankSpec(v(0, 0, 0), 4, 4, 4, 0.1, [WaterFill(0, 0, 0, 2, 2, 2), WaterFill(1, 1, 1, 3, 3, 3)]))
    var n = 0
    for k in range(len(bad)):
        try:
            _ = w.add_water_tank(bad[k].copy())
        except:
            n += 1
    for t in [-1, 1, 3]:
        try:
            w.remove_water_tank(t)
        except:
            n += 1
    s.check(n == 11, "8 bad tanks and 3 numbers of no tank are refused")
    var blob = w.save()
    var cut = 0
    for less in [1, 4, 100, 5000]:
        var part = blob.copy()
        part.shrink(len(part) - less)
        try:
            w.load(part)
        except:
            cut += 1
    s.check(cut == 4, "a blob that ends early is refused")
    s.check(w.hash() == h, "and the world is as it was")


def main() raises:
    var s = Suite("world_water")
    var only = Int(getenv("PART", "-1"))
    if only < 0 or only == 0:
        hover(s)
        buoyancy(s)
    if only < 0 or only == 1:
        floats(s)
    if only < 0 or only == 2:
        raft(s)
    if only < 0 or only == 3:
        save(s)
    if only < 0 or only == 4:
        extremes(s)
        origin(s)
    if only < 0 or only == 5:
        crowd(s)
    if only < 0 or only == 6:
        refused(s)
    if only < 0 or only == 7:
        scene(s)
        edits[new_log](s, "UndoLog")
        edits[new_snapshots](s, "SnapshotUndo")
        level(s)
    if only < 0 or only == 8:
        corks(s)
        squeezed(s)
    s.finish()
