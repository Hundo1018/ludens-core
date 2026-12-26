# tier: integration
"""Cloth in an `EmbedWorld` (ROADMAP 17.97, slice 8).

  same       in a static scene the world's cloth is the `MeshCloth` one steps by hand, bit for bit.
  lands      on a turning box, a sphere, a capsule, a hull and a mesh floor: no vertex deeper than its thickness, and nothing
             that gives it energy.
  pins       a body that is removed lets go of its vertices, which weigh again, and the next body in its slot does not take them.
  teleport   100 m and a quarter turn, for a cloth on one body, on two, and on a body and the world: it goes along.
  apart      a pin that goes 1.3 to 100 times as far as the cloth reaches: after 4 s it moves by less than a tenth
             of that length per second.
  pushes     momentum of cloth and crate is kept; a covered crate sleeps; without `pushes` a crate does not know of the cloth.
  save       30 cloths and 200 bodies, torn, let go, teleported and removed on the way: saved and loaded at ticks 0, 50 and
             150, every later tick hashes like the world that was not.
  level      cloths on persistent bodies stay, the world is what `load(save())` gives, the others go.
  refused    bad meshes, pins, specs and blobs change nothing.
"""
from std.math import isfinite, nan
from harness.runner import Suite
from geometry.quat import Quat
from geometry.vec import Real, Vec3, dot, length
from collision.world_query import point_distance
from embed.cloths import ClothPin, ClothSpec
from embed.world import EmbedWorld, unpack_body
from physics.cloth import MeshCloth, grid_mesh

comptime DT: Float64 = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)


def v(x: Real, y: Real, z: Real) -> Vec3:
    return Vec3(x, y, z, 0)


struct Sheet(Copyable, Movable):
    var verts: List[Vec3]
    var tris: List[Int]

    def __init__(out self, n: Int, size: Real, at: Vec3):
        """A flat one of n x n cells, its middle at `at`."""
        var m = grid_mesh(n, n, size, size, at - v(size / 2, 0, size / 2))
        self.verts = List[Vec3]()
        for i in range(len(m[0]) // 3):
            self.verts.append(v(m[0][3 * i], m[0][3 * i + 1], m[0][3 * i + 2]))
        self.tris = m[1].copy()


def slot(h: Int64) -> Int:
    return unpack_body(h).index()


def fastest(w: EmbedWorld, c: Int) -> Real:
    var most = Real(0)
    for u in w.cloths[c].cloth.v:
        most = max(most, length(u))
    return most


def deepest(w: EmbedWorld, c: Int) -> Real:
    """How far below its thickness a vertex is from a collider, at most."""
    var poses = w.scene.query_poses()
    var worst = Real(0)
    ref cl = w.cloths[c].cloth
    for i in range(len(cl.x)):
        for b in range(len(w.scene.bset)):
            if not w.scene.bset.is_removed(b):
                worst = max(worst, cl.thickness - point_distance(w.scene.colliders, b, poses[b], cl.x[i]).dist)
    return worst


def energy(w: EmbedWorld, c: Int) -> Real:
    """Kinetic and potential, per kg."""
    var e = Real(0)
    ref cl = w.cloths[c].cloth
    for i in range(len(cl.x)):
        e += (dot(cl.v[i], cl.v[i]) / 2 + 9.8 * cl.x[i][1]) / cl.w[i]
    return e / cl.total_mass()


def mass(w: EmbedWorld, c: Int) -> Real:
    return w.cloths[c].cloth.total_mass()


def put(mut w: EmbedWorld, h: Int64, p: Vec3, q: Quat) raises:
    """As a host teleports a body."""
    w.scene.bset.bodies[slot(h)].pos = p
    w.scene.bset.bodies[slot(h)].q = q
    w.scene.bset.bodies[slot(h)].vel = v(0, 0, 0)
    w.scene.wake(unpack_body(h))


def yard(mut poles: List[Int64], mut crates: List[Int64]) raises -> EmbedWorld:
    """30 cloths among 200 bodies: flags, capes on moving crates, sheets that fall on crates, some weak, some that push."""
    var w = EmbedWorld(DT, G)
    _ = w.add_box(v(0, -0.5, 0), v(60, 0.5, 60), 0, True)
    for i in range(30):
        var x = Real(i % 6) * 4
        var z = Real(i // 6) * 4
        var pole = w.add_box(v(x, 2.5, z), v(0.05, 0.05, 0.05), 0, True)
        poles.append(pole)
        for k in range(5):
            crates.append(w.add_box(v(x + 0.3 * Real(k % 2), 0.3 + 0.45 * Real(k), z + 0.1 * Real(k)), v(0.2, 0.2, 0.2), 1, False))
        var spec = ClothSpec(0.3, thickness=0.02, drag=0.1, wind=v(1, 0, Real(i % 3)), pushes=i % 2 == 0)
        if i % 5 == 0:
            spec.break_force = 0.4
        if i % 7 == 0:
            spec.self_radius = 0.02
        var sh = Sheet(8, 1, v(x, 2.6, z))
        if i % 3 == 0:
            _ = w.add_cloth(sh.verts, sh.tris, [w.cloth_pin(0, pole), w.cloth_pin(8, pole)], spec)
        elif i % 3 == 1:
            _ = w.add_cloth(sh.verts, sh.tris, [w.cloth_pin(4, crates[len(crates) - 1]), ClothPin.point(76)], spec)
        else:
            _ = w.add_cloth(sh.verts, sh.tris, List[ClothPin](), spec)
    while len(w.scene.bset) < 201:
        crates.append(w.add_box(v(Real(len(w.scene.bset) % 10) * 2, 5, 22), v(0.2, 0.2, 0.2), 1, False))
    return w^


def shake(mut w: EmbedWorld, poles: List[Int64], crates: List[Int64], tick: Int) raises:
    """What a game does to them in passing, the same in every world."""
    if tick == 40:
        for i in range(0, 30, 9):
            w.despawn_entity(w.entity_of(poles[i]))
            _ = w.add_box(v(-5, 1 + Real(i) * 0.5, -5), v(0.2, 0.2, 0.2), 1, False)
    if tick == 60:
        for i in [3, 15, 21]:
            w.release_cloth(i, 0)
    if tick == 70:
        put(w, poles[12], v(-20, 5, 3), Quat.from_axis_angle(v(0, 1, 0), 1.5))
        put(w, crates[9], v(-25, 5, 3), Quat.identity())
    if tick == 80:
        for i in range(5, 30, 11):
            w.remove_cloth(i)
        w.set_cloth_wind(3, v(-3, 0, 0))


def main() raises:
    var s = Suite("world_cloths")

    # ---- same -------------------------------------------------------------------
    var w = EmbedWorld(DT, G)
    _ = w.add_box(v(0, 0, 0), v(0.3, 0.3, 0.3), 0, True)
    _ = w.add_box(v(0, -1, 0), v(5, 0.2, 5), 0, True)
    var sh = Sheet(12, 1.2, v(0.1, 0.8, 0.05))
    var c = w.add_cloth(sh.verts, sh.tris, [ClothPin.point(0)], ClothSpec(0.2, drag=0.1, wind=v(1, 0, 0)))
    var flat = List[Real]()
    for p in sh.verts:
        flat.append(p[0])
        flat.append(p[1])
        flat.append(p[2])
    var alone = MeshCloth(flat, sh.tris, 0.2)
    alone.drag = 0.1
    alone.wind = v(1, 0, 0)
    alone.pin(0)
    var differ = 0
    for _ in range(300):
        w.physics_tick()
        alone.step(w.scene, Real(DT), G)
        for i in range(len(alone.x)):
            differ += Int(alone.x[i] != w.cloths[c].cloth.x[i])
    s.eqi(differ, 0, "300 ticks in a static scene are those of a MeshCloth stepped by hand")
    s.eqi(len(w.cloth_points(c)), 169, "a point per vertex")
    s.eqi(w.cloth_torn(c), 0, "nothing tore")

    # ---- lands ------------------------------------------------------------------
    var names = ["turning box", "sphere", "capsule", "hull", "mesh floor"]
    for k in range(5):
        w = EmbedWorld(DT, G)
        if k == 0:
            var b = w.add_box(v(0, 0, 0), v(0.4, 0.1, 0.4), 0, True)
            w.set_kinematic(b)
            w.scene.bset.bodies[slot(b)].omega = v(0, 1, 0)
        elif k == 1:
            _ = w.add_sphere(v(0, 0, 0), 0.4, 0, True)
        elif k == 2:
            _ = w.add_capsule(v(0, 0, 0), 0.2, 0.3, 0, True)
        elif k == 3:
            _ = w.add_hull(v(0, 0, 0), [v(-0.4, 0, -0.4), v(0.4, 0, -0.4), v(0, 0, 0.5), v(0, 0.5, 0)], 1, True)
        else:
            _ = w.add_trimesh(v(0, 0, 0), [v(-3, 0, -3), v(3, 0.2, -3), v(-3, 0.1, 3), v(3, 0, 3)], [0, 2, 1, 1, 2, 3])
        sh = Sheet(16, 1.2, v(0.05, 1.2, 0.02))
        c = w.add_cloth(sh.verts, sh.tris, List[ClothPin](), ClothSpec(0.2, thickness=0.02))
        var deep = Real(0)
        var start = energy(w, c)
        var above = Real(0)
        var gain = Real(0)
        var before = energy(w, c)
        var top = Real(0)
        for _ in range(120):
            w.physics_tick()
            deep = max(deep, deepest(w, c))
            gain = max(gain, energy(w, c) - before)
            before = energy(w, c)
            above = max(above, before - start)
            top = max(top, fastest(w, c))
        print("  on a", names[k], ": deepest m", deep, " energy gained in a tick, at most, J/kg", gain, " fastest m/s", top)
        s.check(deep <= 0.02, String("no vertex is inside: ") + names[k])
        s.check(above < 1e-3 and gain < 0.02 * 9.8 * 1.2, String("landing gives it no energy: ") + names[k])

    # ---- pins -------------------------------------------------------------------
    w = EmbedWorld(DT, G)
    var pole = w.add_box(v(0, 3, 0), v(0.1, 0.1, 0.1), 0, True)
    sh = Sheet(6, 1, v(0.5, 3, 0))
    c = w.add_cloth(sh.verts, sh.tris, [w.cloth_pin(0, pole), w.cloth_pin(6, pole)], ClothSpec(0.5))
    s.check(mass(w, c) < 0.4999, "a held vertex carries no mass")
    for _ in range(30):
        w.physics_tick()
    s.check(length(w.cloth_points(c)[0] - sh.verts[0]) < 1e-5, "held where it was made")
    w.despawn_entity(w.entity_of(pole))
    var other = w.add_box(v(20, 3, 0), v(0.1, 0.1, 0.1), 0, True)
    s.eqi(slot(other), slot(pole), "the next body takes the slot")
    var x0 = w.cloth_points(c)[0]
    for _ in range(30):
        w.physics_tick()
    s.almost(Float64(mass(w, c)), 0.5, "let go, it weighs area x density again", 1e-5)
    s.check(w.cloth_points(c)[0][0] < 3, "it does not follow the next body in the slot")
    s.check(w.cloth_points(c)[0][1] < x0[1] - 0.5, "it falls")

    # ---- teleport ---------------------------------------------------------------
    var ways = ["one body", "two bodies", "a body and the world"]
    for k in range(3):
        w = EmbedWorld(DT, G)
        var a = w.add_box(v(-0.5, 3, 0), v(0.1, 0.1, 0.1), 0, True)
        var b = w.add_box(v(0.5, 3, 0), v(0.1, 0.1, 0.1), 0, True)
        sh = Sheet(10, 1, v(0, 3, 0))
        var pins: List[ClothPin] = [w.cloth_pin(0, a)]
        if k == 1:
            pins.append(w.cloth_pin(10, b))
        if k == 2:
            pins.append(ClothPin.point(10))
        c = w.add_cloth(sh.verts, sh.tris, pins, ClothSpec(0.2))
        for _ in range(60):
            w.physics_tick()
        var before = w.cloth_points(c)
        var q = Quat.from_axis_angle(v(0, 1, 0), 1.5707964)
        put(w, a, v(100, 3, 0) + q.rotate(v(-0.5, 0, 0)), q)
        if k == 1:
            put(w, b, v(100, 3, 0) + q.rotate(v(0.5, 0, 0)), q)
        w.physics_tick()
        var off = Real(0)
        if k < 2:
            var now = w.cloth_points(c)
            for i in range(len(now)):
                off = max(off, length(now[i] - (v(100, 3, 0) + q.rotate(before[i] - v(0, 3, 0)))))
        var most = fastest(w, c)
        for _ in range(60):
            w.physics_tick()
            most = max(most, fastest(w, c))
        print("  teleported, held by", ways[k], ": fastest m/s", most, " off its shape m", off)
        s.check(most < 20, String("no vertex is thrown by a teleport: ") + ways[k])
        if k < 2:
            s.check(off < 0.05, String("it goes along as it hung: ") + ways[k])

    # ---- apart ------------------------------------------------------------------
    for far in [Real(1.3), Real(2), Real(5), Real(100)]:
        w = EmbedWorld(DT, G)
        var a = w.add_box(v(-0.5, 3, 0), v(0.1, 0.1, 0.1), 0, True)
        _ = w.add_box(v(0, -0.5, 0), v(5, 0.5, 5), 0, True)
        sh = Sheet(10, 1, v(0, 3, 0))
        c = w.add_cloth(sh.verts, sh.tris, [w.cloth_pin(0, a), ClothPin.point(10)], ClothSpec(0.2))
        put(w, a, v(0.5 - far, 3, 0), Quat.identity())
        var most = Real(0)
        for t in range(300):
            var was = w.cloth_points(c)
            w.physics_tick()
            var now = w.cloth_points(c)
            for i in range(len(now)):
                if t >= 240:
                    most = max(most, length(now[i] - was[i]) / Real(DT))
        print("  pins", far, "times as far apart as the cloth reaches: after 4 s, fastest m/s", most)
        s.check(most < 0.1 * max(far, Real(5)), String("it comes to rest, pins apart by ") + String(far))

    # ---- pushes -----------------------------------------------------------------
    w = EmbedWorld(DT, v(0, 0, 0))
    var crate = w.add_box(v(0, 0, 0), v(0.3, 0.3, 0.3), 1, False)
    sh = Sheet(10, 1, v(0.1, 0.6, 0))
    c = w.add_cloth(sh.verts, sh.tris, List[ClothPin](), ClothSpec(0.2, friction=0, pushes=True))
    for i in range(len(w.cloths[c].cloth.v)):
        w.cloths[c].cloth.v[i] = v(0, -2, 0)
    w.cloths[c].cloth.damping = 1
    for _ in range(60):
        w.physics_tick()
    var p = w.scene.bset.bodies[slot(crate)].vel
    for i in range(len(w.cloths[c].cloth.v)):
        p = p + w.cloths[c].cloth.v[i] / w.cloths[c].cloth.w[i]
    print("  momentum after a push", p[1], " of -0.4; the crate's", w.scene.bset.bodies[slot(crate)].vel[1])
    s.check(length(p - v(0, -0.4, 0)) < 1e-4 and w.scene.bset.bodies[slot(crate)].vel[1] < -0.05, "momentum is kept to 1e-4 and the crate moves")

    var worlds = List[EmbedWorld]()
    for k in range(3):  # no cloth, one that does not push, one that does
        var u = EmbedWorld(DT, G)
        _ = u.add_box(v(0, -0.5, 0), v(5, 0.5, 5), 0, True)
        _ = u.add_box(v(0, 0.35, 0), v(0.3, 0.3, 0.3), 1, False)
        sh = Sheet(14, 1.4, v(0.05, 1.2, 0))
        if k > 0:
            _ = u.add_cloth(sh.verts, sh.tris, List[ClothPin](), ClothSpec(0.2, thickness=0.02, pushes=k == 2))
        worlds.append(u^)
    differ = 0
    for _ in range(600):
        for k in range(3):
            worlds[k].physics_tick()
        ref a = worlds[0].scene.bset.bodies[1]
        ref b = worlds[1].scene.bset.bodies[1]
        differ += Int(a.pos != b.pos or a.vel != b.vel or worlds[0].scene.bset.sleeping[1] != worlds[1].scene.bset.sleeping[1])
    s.eqi(differ, 0, "without `pushes` the crate moves as if there were no cloth")
    s.check(worlds[2].scene.bset.sleeping[1], "a covered crate sleeps")

    # ---- save -------------------------------------------------------------------
    var poles = List[Int64]()
    var crates = List[Int64]()
    var plain = yard(poles, crates)
    var copies = List[EmbedWorld]()
    var wrong = 0
    for t in range(220):
        if t == 0 or t == 50 or t == 150:
            var o = EmbedWorld(DT, G)
            o.load(plain.save())
            copies.append(o^)
        shake(plain, poles, crates, t)
        plain.physics_tick()
        var want = plain.hash()
        for k in range(len(copies)):
            shake(copies[k], poles, crates, t)
            copies[k].physics_tick()
            wrong += Int(copies[k].hash() != want)
    var torn = 0
    var bad = 0
    var most = Real(0)
    for k in range(len(plain.cloths)):
        torn += Int(plain.cloths[k].is_torn())
        bad += plain.cloths[k].cloth.health().nonfinite
        most = max(most, fastest(plain, k))
    print("  yard: bodies", len(plain.scene.bset), " cloths", plain.cloth_count(), " torn", torn, " fastest m/s", most)
    s.eqi(wrong, 0, "loaded at ticks 0, 50 and 150, every later tick hashes the same")
    s.check(torn > 2 and bad == 0 and most < 30, "some tore, all are finite")
    var bare = EmbedWorld(DT, G)
    var size = len(bare.save())
    sh = Sheet(2, 1, v(0, 1, 0))
    _ = bare.add_cloth(sh.verts, sh.tris, List[ClothPin](), ClothSpec(1))
    s.check(len(bare.save()) > size, "a cloth is in the save")

    # ---- level ------------------------------------------------------------------
    w = EmbedWorld(DT, G)
    _ = w.add_box(v(9, 9, 9), v(0.1, 0.1, 0.1), 0, True)
    var stay = w.add_box(v(0, 3, 0), v(0.1, 0.1, 0.1), 0, True)
    var goes = w.add_box(v(1, 3, 0), v(0.1, 0.1, 0.1), 0, True)
    w.set_persistent(w.entity_of(stay), True)
    sh = Sheet(6, 1, v(0, 3, 0))
    var none = w.add_cloth(sh.verts, sh.tris, List[ClothPin](), ClothSpec(0.2))
    var both = w.add_cloth(sh.verts, sh.tris, [w.cloth_pin(0, stay), w.cloth_pin(6, goes)], ClothSpec(0.2))
    var kept = w.add_cloth(sh.verts, sh.tris, [w.cloth_pin(0, stay), w.cloth_pin(6, stay)], ClothSpec(0.2))
    for _ in range(20):
        w.physics_tick()
    var held = w.cloth_points(kept)
    var m = w.clear_level()
    s.check(m.cloths[none] == -1 and m.cloths[both] == -1 and m.cloths[kept] == 0 and w.cloth_count() == 1, "only the cloth on persistent bodies stays")
    var same = True
    for i in range(len(held)):
        same = same and held[i] == w.cloth_points(0)[i]
    s.check(same, "it hangs as it did")
    var o = EmbedWorld(DT, G)
    o.load(w.save())
    wrong = 0
    for _ in range(60):
        w.physics_tick()
        o.physics_tick()
        wrong += Int(w.hash() != o.hash())
    s.eqi(wrong, 0, "after the change the world runs like load(save())")
    s.check(length(w.cloth_points(0)[0] - sh.verts[0]) < 1e-5, "its body still holds it")

    # ---- refused ----------------------------------------------------------------
    var h0 = w.hash()
    var no = 0
    var gone = goes
    sh = Sheet(2, 1, v(0, 0, 0))
    var specs = [ClothSpec(0), ClothSpec(nan[Real.dtype]()), ClothSpec(1, thickness=0), ClothSpec(1, max_stretch=0.5), ClothSpec(1, bend=-1)]
    for spec in specs:
        try:
            _ = w.add_cloth(sh.verts, sh.tris, List[ClothPin](), spec)
        except:
            no += 1
    s.eqi(no, 5, "bad specs are refused")
    no = 0
    var pins: List[List[ClothPin]] = [[ClothPin.point(9)], [ClothPin.point(-1)], [ClothPin.point(1), ClothPin.point(1)], [ClothPin.on(0, unpack_body(gone))]]
    for q in pins:
        try:
            _ = w.add_cloth(sh.verts, sh.tris, q, ClothSpec(1))
        except:
            no += 1
    s.eqi(no, 4, "pins on no vertex, twice on one and on a body that went are refused")
    no = 0
    var loose = sh.verts.copy()
    loose.append(v(5, 5, 5))
    var holed = sh.verts.copy()
    holed[3] = v(nan[Real.dtype](), 0, 0)
    for q in [loose^, holed^, List[Vec3]()]:
        try:
            _ = w.add_cloth(q, sh.tris, List[ClothPin](), ClothSpec(1))
        except:
            no += 1
    s.eqi(no, 3, "a vertex in no triangle, one that is not finite and no vertices are refused")
    no = 0
    for q in [-1, 5]:
        try:
            w.remove_cloth(q)
        except:
            no += 1
    try:
        w.release_cloth(0, 3)
    except:
        no += 1
    s.eqi(no, 3, "numbers of no cloth and a vertex that nothing holds are refused")
    var blob = w.save()
    var cut = 0
    for n in range(len(blob) - 1, len(blob) - 1200, -37):
        try:
            o.load(List[UInt8](Span(blob)[0:n]))
        except:
            cut += 1
    s.eqi(cut, 33, "a blob that ends early is refused")
    s.check(w.hash() == h0 and o.hash() == h0, "nothing changed")
    s.finish()
