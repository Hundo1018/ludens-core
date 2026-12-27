# tier: integration
"""Characters in an `EmbedWorld` (ROADMAP 17.97, slice 9).

  same       on slopes, steps, walls and gaps the world's character is the `Mover` one steps by hand, bit for bit.
  meets      two that walk at each other stop a skin apart; rays and overlaps find a character, its own do not.
  events     static and moving zones report it, and a ball that comes down on it.
  stale      what it stands on or rides is removed and another body takes the slot: it falls, and does not go along.
  teleport   100 m away it is there on the next tick, at rest.
  carried    its entity has a parent: it goes along and does not walk; what is on it as a child goes with it.
  crouch     under a roof it stays low and the capsule is as high as the character; it does not stand up there.
  crowd      200 characters and 200 bodies on a mesh floor: nobody deeper than 1 cm in it, and a world loaded at ticks 0, 50
             and 300 hashes like the one that was not in each of the next 100.
  level      a persistent character keeps its state; the world is what `load(save())` gives, the others go.
  refused    bad specs and damaged blobs change nothing.
  input      a press shorter than a tick still jumps, once.
"""
from std.math import nan
from harness.runner import Suite
from geometry.quat import Quat
from geometry.vec import Real, Vec3, length
from collision.collider_set import ShapeKind
from collision.world_query import point_distance
from embed.characters import CharacterSpec
from embed.entities import NO_ENTITY
from embed.world import EmbedWorld, pack_body, unpack_body
from gameplay.character import CharacterController
from gameplay.movement import Mover
from physics.fields import WaterVolume

comptime DT: Float64 = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)


def v(x: Real, y: Real, z: Real) -> Vec3:
    return Vec3(x, y, z, 0)


def course() raises -> EmbedWorld:
    """Ground with a gap, a ramp, four steps, a wall and a low roof."""
    var w = EmbedWorld(DT, G)
    _ = w.add_box(v(-5, -0.5, 0), v(10, 0.5, 10), 0, True)
    _ = w.add_box(v(16, -0.5, 0), v(10, 0.5, 10), 0, True)
    _ = w.add_box(v(5.5, -0.75, 0), v(0.5, 0.5, 10), 0, True)
    for z in [Real(-10), Real(10)]:
        _ = w.add_box(v(0, 1, z), v(30, 2, 0.2), 0, True)
    for x in [Real(-14), Real(25)]:
        _ = w.add_box(v(x, 1, 0), v(0.2, 2, 10), 0, True)
    for k in range(4):
        _ = w.add_box(v(1.5 + 0.4 * Real(k), 0.1 * Real(k + 1), 3), v(0.2, 0.1 * Real(k + 1), 1), 0, True)
    var ramp = w.add_box(v(-3, 0.2, -3), v(2, 0.2, 1), 0, True)
    w.teleport(ramp, v(-3, 0.2, -3), Quat.from_axis_angle(v(0, 0, 1), 0.4))
    _ = w.add_box(v(4.5, 1, 0), v(0.2, 1, 1), 0, True)
    _ = w.add_box(v(-6, 2.2, 4), v(2, 0.2, 2), 0, True)
    return w^


def test_same(mut s: Suite) raises:
    var walks: List[Vec3] = [v(3, 0, 0), v(3, 0, 1), v(-3, 0, -2), v(2, 0, 2.5), v(-4, 0, 3)]
    var differ = 0
    var moved = Real(0)
    var jumped = 0
    var low = Real(9)
    var high = Real(0)
    for k in range(len(walks)):
        var w = course()
        var alone = course()
        var at = v(0, 0.95, 0)
        var h = w.add_character(at)
        var m = Mover(CharacterController(at))
        for t in range(600):
            var wish = walks[k] if (t // 150) % 2 == 0 else -walks[(k + 1) % 5]
            var jump = t % 97 < 8
            w.set_character_input(h, wish, jump)
            m.update(alone.scene, wish, t % 97 == 0, jump, Real(DT), G, List[WaterVolume]())
            w.physics_tick()
            ref c = w.characters[0].mover
            differ += Int(c.cc.position != m.cc.position or c.cc.velocity != m.cc.velocity or c.mode != m.mode)
            differ += Int(w.state(h).pos != m.cc.position)
            jumped += Int(not c.cc.on_ground)
            moved = max(moved, length(m.cc.position - at))
            low = min(low, m.cc.position[1])
            high = max(high, m.cc.position[1])
    print("  farthest from the start m", moved, " ticks in the air", jumped, " heights", low, high)
    s.check(differ == 0 and moved > 6 and jumped > 100 and jumped < 2000 and low > 0.5 and high > 1.5, "the character of a world is the mover stepped by hand")


def test_meets(mut s: Suite) raises:
    var w = course()
    var a = w.add_character(v(-3, 0.95, 0))
    var b = w.add_character(v(0, 0.95, 0))
    w.set_character_input(a, v(4, 0, 0), False)
    w.set_character_input(b, v(-4, 0, 0), False)
    var least = Real(1e9)
    for _ in range(240):
        w.physics_tick()
        least = min(least, length(w.state(a).pos - w.state(b).pos))
    print("  two that meet: least distance m", least)
    s.check(least > 0.59 and least < 0.8, "they stop where their capsules meet")
    var hits = w.overlap_sphere(w.state(a).pos, 0.05, 0xFFFFFFFF)
    s.check(len(hits) == 1 and hits[0] == a, "an overlap finds the character")
    var steep = 0
    for _ in range(60):
        w.physics_tick()
        steep += Int(not w.characters[0].mover.cc.on_ground)
    s.eqi(steep, 0, "it stays on the ground, not on its own capsule")


def test_events(mut s: Suite) raises:
    """It walks along x through a static zone at 3 and a kinematic one at 6; a ball comes down on its head."""
    var w = EmbedWorld(DT, G)
    _ = w.add_box(v(0, -0.5, 0), v(40, 0.5, 40), 0, True)
    var h = w.add_character(v(0, 0.95, 0))
    var still = w.add_box(v(3, 1, 0), v(0.5, 1, 0.5), 0, True)
    var moving = w.add_box(v(6, 1, 0), v(0.5, 1, 0.5), 1, False)
    w.set_kinematic(moving)
    var ball = w.add_sphere(v(10, 6, 0), 0.2, 1, False)
    var over = w.add_box(v(3, 1, 0.8), v(0.5, 1, 0.5), 0, True)  # static, in the static zone: no event
    for z in [still, moving]:
        w.scene.set_sensor(unpack_body(z).index(), True)
    w.set_character_input(h, v(3, 0, 0), False)
    var began = [0, 0, 0]
    var ended = [0, 0, 0]
    var others = 0
    var first = [Real(0), Real(0)]
    for t in range(240):
        if t == 200:
            w.set_character_input(h, v(0, 0, 0), False)
            w.teleport(ball, w.state(h).pos + v(0, 3, 0), Quat.identity())
        w.physics_tick()
        for e in w.tick_events:
            if e.a != h and e.b != h:
                others += Int(e.a == still or e.b == still or e.a == over or e.b == over)
                continue
            var o = e.b if e.a == h else e.a
            for k in range(3):
                if o == [still, moving, ball][k]:
                    began[k] += Int(e.kind == 0)
                    ended[k] += Int(e.kind == 2)
                    if e.kind == 0 and k < 2:
                        first[k] = w.state(h).pos[0]
    print("  zones: entered at x", first[0], first[1], " ball began", began[2])
    s.check(began[0] == 1 and ended[0] == 1 and first[0] > 2.2 and first[0] < 2.31, "a static zone says when it comes and goes")
    s.check(began[1] == 1 and ended[1] == 1 and first[1] > 5.2 and first[1] < 5.31, "so does one that moves")
    s.check(began[2] > 0 and ended[2] > 0, "a ball that comes down on it says so")
    s.eqi(others, 0, "a zone says nothing about what is static")


def test_stale(mut s: Suite) raises:
    var w = EmbedWorld(DT, G)
    var lift = w.add_box(v(0, 2, 0), v(1, 0.1, 1), 1, False)
    w.set_kinematic(lift)
    var h = w.add_character(v(0, 3.05, 0))
    w.set_velocity(lift, v(1, 0, 0), v(0, 0, 0))
    for _ in range(60):
        w.physics_tick()
    var x = w.state(h).pos[0]
    s.check(w.characters[0].mover.cc.on_ground and x > 0.8, "a lift carries it")
    w.remove(lift)
    var other = w.add_box(v(50, 2, 0), v(1, 0.1, 1), 1, False)
    w.set_kinematic(other)
    w.set_velocity(other, v(0, 0, 30), v(0, 0, 0))
    s.check(unpack_body(other).index() == unpack_body(lift).index(), "the slot is used again")
    for _ in range(30):
        w.physics_tick()
    s.check(abs(w.state(h).pos[2]) < 0.01 and w.state(h).pos[1] < 2.5, "the lift is gone: it falls, and not with the new body")

    var u = EmbedWorld(DT, G)
    _ = u.add_box(v(0, -0.5, 0), v(20, 0.5, 20), 0, True)
    var car = u.add_box(v(0, 0.5, 0), v(1, 0.5, 2), 100, False)
    var d = u.add_character(v(5, 0.95, 0))
    u.ride(d, car, v(0, 1.2, 0))
    u.set_velocity(car, v(0, 0, 4), v(0, 0, 0))
    var off = Real(0)
    for _ in range(20):
        u.physics_tick()
        off = max(off, length(u.state(d).pos - u.state(car).pos - v(0, 1.2, 0)))
    s.check(off < 0.1, "it rides the car")
    var refused = 0
    try:
        u.ride(d, car, v(0, 1.2, 0))
    except:
        refused += 1
    u.remove(car)
    var stone = u.add_box(v(-9, 5, 0), v(0.5, 0.5, 0.5), 1, False)
    var at = u.state(d).pos
    for _ in range(120):
        u.physics_tick()
    s.check(refused == 1 and unpack_body(stone).index() == unpack_body(car).index() and abs(u.state(d).pos[0] - at[0]) < 0.01
            and abs(u.state(d).pos[1] - 0.91) < 0.03, "the car is gone: it lands on the ground")
    s.check(u.scene.colliders.mask[unpack_body(d).index()] == 0xFFFFFFFF, "...and its capsule touches things again")
    u.remove(d)
    u.physics_tick()
    s.eqi(len(u.characters), 0, "without its capsule there is no character")


def test_teleport(mut s: Suite) raises:
    var w = course()
    var h = w.add_character(v(0, 0.95, 0))
    w.set_character_input(h, v(3, 0, 0), False)
    for _ in range(30):
        w.physics_tick()
    w.teleport(h, v(-8, 4, -8), Quat.identity())
    var fast = Real(0)
    for _ in range(60):
        var was = w.state(h).pos
        w.physics_tick()
        fast = max(fast, length(w.state(h).pos - was) * 60)
    print("  teleported: fastest m/s", fast)
    s.check(fast < 9.8 + 3 and w.state(h).pos[2] < -7.9, "it is there, and walks and falls from there")


def test_input(mut s: Suite) raises:
    var w = course()
    var h = w.add_character(v(0, 0.95, 0))
    for _ in range(30):
        w.physics_tick()
    w.set_character_input(h, v(0, 0, 0), True)
    w.set_character_input(h, v(0, 0, 0), False)
    var ups = 0
    var top = Real(0)
    var was = False
    for _ in range(120):
        w.physics_tick()
        var up = not w.characters[0].mover.cc.on_ground
        ups += Int(up and not was)
        was = up
        top = max(top, w.state(h).pos[1])
    s.check(ups == 1 and top > 1.1, "a press shorter than a tick jumps once")
    var refused = 0
    try:
        w.set_character_input(h, v(nan[DType.float32](), 0, 0), False)
    except:
        refused += 1
    var crate = w.add_box(v(5, 5, 5), v(0.5, 0.5, 0.5), 1, False)
    try:
        w.set_character_input(crate, v(1, 0, 0), False)
    except:
        refused += 1
    s.eqi(refused, 2, "a speed that is not finite and a body that is no character are refused")


def test_carried(mut s: Suite) raises:
    var w = course()
    var ship = w.add_box(v(-8, 6, 0), v(1, 0.1, 1), 1, False)
    w.set_kinematic(ship)
    var h = w.add_character(v(-8, 7.05, 0))
    var hat = w.add_box(v(-8, 8.2, 0), v(0.2, 0.1, 0.2), 1, False)
    w.set_kinematic(hat)
    w.set_layer(hat, 1, 0)
    w.set_entity_parent(w.entity_of(hat), w.entity_of(h))
    w.set_character_input(h, v(0, 0, 2), False)
    var apart = Real(0)
    for _ in range(20):
        w.physics_tick()
        apart = max(apart, length(w.state(hat).pos - w.state(h).pos - v(0, 1.15, 0)))
    s.check(apart < 1e-4 and w.state(h).pos[2] > 0.5, "a child goes with a character that walks")
    w.set_entity_parent(w.entity_of(h), w.entity_of(ship))
    w.set_velocity(ship, v(1, 0.5, 0), v(0, 0, 0))
    var off = w.state(h).pos - w.state(ship).pos
    apart = 0
    for _ in range(60):
        w.physics_tick()
        apart = max(apart, length(w.state(h).pos - w.state(ship).pos - off))
        apart = max(apart, length(w.state(hat).pos - w.state(h).pos - v(0, 1.15, 0)))
    print("  carried: least hold m", apart)
    s.check(apart < 1e-3, "a character with a parent goes with it and does not walk")
    w.set_entity_parent(w.entity_of(h), NO_ENTITY)
    w.set_character_input(h, v(0, 0, 0), False)
    w.teleport(ship, v(50, 0, 50), Quat.identity())
    for _ in range(120):
        w.physics_tick()
    s.check(w.character_on_ground(h) and abs(w.state(h).pos[1] - 0.91) < 0.03, "let go, it falls and stands")


def test_crouch(mut s: Suite) raises:
    var w = EmbedWorld(DT, G)
    _ = w.add_box(v(0, -0.5, 0), v(10, 0.5, 10), 0, True)
    _ = w.add_box(v(3, 1.8, 0), v(1.5, 0.5, 3), 0, True)  # 1.3 m of room
    var h = w.add_character(v(0, 0.95, 0))
    for _ in range(10):
        w.physics_tick()
    s.check(w.crouch(h, 0.2), "it crouches")
    w.set_character_input(h, v(3, 0, 0), False)
    for _ in range(60):
        w.physics_tick()
    s.check(w.state(h).pos[0] > 2 and not w.crouch(h, 0.6), "it goes below the roof and cannot stand up there")
    var top = w.overlap_sphere(v(w.state(h).pos[0], 1.15, 0), 0.05, 0xFFFFFFFF)
    var mid = w.overlap_sphere(v(w.state(h).pos[0], 0.5, 0), 0.05, 0xFFFFFFFF)
    s.check(len(top) == 0 and len(mid) == 1, "the capsule is as high as the character")
    for _ in range(90):
        w.physics_tick()
    s.check(w.crouch(h, 0.6) and w.state(h).pos[1] > 0.9, "behind it, it can")


def crowd(n: Int) raises -> EmbedWorld:
    var w = EmbedWorld(DT, G)
    var verts = List[Vec3]()
    var tris = List[Int]()
    comptime M = 24
    for z in range(M + 1):
        for x in range(M + 1):
            var bump = Real(0.15) * Real((x * 7 + z * 5) % 4)
            if x == 0 or z == 0 or x == M or z == M:
                bump = 4
            verts.append(v(2 * Real(x) - M, bump, 2 * Real(z) - M))
    for z in range(M):
        for x in range(M):
            var a = z * (M + 1) + x
            tris.extend([a, a + M + 1, a + 1, a + 1, a + M + 1, a + M + 2])
    _ = w.add_trimesh(v(0, 0, 0), verts, tris)
    for k in range(n):
        var at = v(2 * Real(k % 20) - 19 + 0.03 * Real(k % 7), 1.6, 4 * Real(k // 20) - 18)
        _ = w.add_character(at)
        if k % 2 == 0:
            _ = w.add_box(at + v(1, 0.2, 1.9), v(0.25, 0.25, 0.25), 0.5 + Real(k % 5) * 4, False)
        else:
            _ = w.add_sphere(at + v(1, 0.2, 1.9), 0.3, 3, False)
    return w^


def drive(mut w: EmbedWorld, t: Int) raises:
    """Everybody walks somewhere else every so often, and jumps."""
    for k in range(len(w.characters)):
        if (t + 13 * k) % 40 == 0:
            var turn = (t * 31 + k * 17) % 8
            var wish: List[Vec3] = [v(3, 0, 0), v(2, 0, 2), v(0, 0, 3), v(-2, 0, 2), v(-3, 0, 0), v(-2, 0, -2), v(0, 0, -3), v(2, 0, -2)]
            w.characters[k].set_input(wish[turn], (t + k) % 3 == 0)


def test_crowd(mut s: Suite) raises:
    var w = crowd(200)
    var deepest = Real(0)
    var wrong = 0
    var others = List[EmbedWorld]()
    var walked = Real(0)
    for t in range(600):
        if t == 0 or t == 50 or t == 300:
            var u = EmbedWorld(DT, G)
            u.load(w.save())
            others.append(u^)
        drive(w, t)
        w.physics_tick()
        if t in [100, 150, 400]:
            _ = others.pop(0)
        for k in range(len(others)):
            drive(others[k], t)
            others[k].physics_tick()
            wrong += Int(others[k].hash() != w.hash())
        if t % 20 == 19:
            for c in w.characters:
                walked = max(walked, abs(c.mover.cc.position[0]))
                for sg in [Real(-0.6), Real(0.6)]:
                    deepest = max(deepest, 0.3 - point_distance(w.scene.colliders, 0, w.scene.query_poses()[0], c.mover.cc.position + v(0, sg, 0)).dist)
    print("  crowd: deepest in the floor m", deepest, " wrong hashes", wrong, " farthest x", walked)
    s.check(deepest < 0.01, "nobody is deeper than 1 cm in the floor")
    s.eqi(wrong, 0, "loaded worlds go on like the one that was saved")


def test_level(mut s: Suite) raises:
    var w = crowd(12)
    var tick = 0
    for _ in range(100):
        drive(w, tick)
        w.physics_tick()
        tick += 1
    var car = w.add_box(v(0, 3, 0), v(1, 0.3, 1), 50, False)
    var rider = pack_body(w.characters[3].id)
    var other = pack_body(w.characters[7].id)
    var left = pack_body(w.characters[9].id)
    w.ride(rider, car, v(0, 1.3, 0))
    w.ride(left, car, v(0.5, 1.3, 0))
    for h in [car, rider, other]:
        w.set_persistent(w.entity_of(h), True)
    var vel = w.characters[7].mover.cc.velocity
    var m = w.clear_level()
    s.eqi(len(w.characters), 2, "those that are not persistent go")
    var u = EmbedWorld(DT, G)
    u.load(w.save())
    s.check(u.hash() == w.hash(), "a cleared world is what load(save()) gives")
    s.check(w.characters[w.find_character(m.bodies[other])].mover.cc.velocity == vel, "it keeps its state")
    var off = Real(0)
    var wrong = 0
    for _ in range(60):
        w.physics_tick()
        u.physics_tick()
        wrong += Int(u.hash() != w.hash())
        off = max(off, length(w.state(m.bodies[rider]).pos - w.state(m.bodies[car]).pos))
    s.check(wrong == 0 and off < 1.31, "the one that rides goes on riding")


def test_refused(mut s: Suite) raises:
    var w = crowd(6)
    for t in range(20):
        drive(w, t)
        w.physics_tick()
    var h0 = w.hash()
    var refused = 0
    for k in range(5):
        var sp = CharacterSpec()
        if k == 0:
            sp.cfg.radius = 0
        elif k == 1:
            sp.cfg.half_height = nan[DType.float32]()
        elif k == 2:
            sp.move.jump_speed = -1
        elif k == 3:
            sp.cfg.max_slides = 0
        else:
            sp.move.max_jumps = -1
        try:
            _ = w.add_character(v(0, 5, 0), sp)
        except:
            refused += 1
    s.check(refused == 5 and w.hash() == h0, "bad specs are refused")
    var blob = w.save()
    var plain = EmbedWorld(DT, G)
    var taken = 0
    var tried = 0
    var start = len(blob) - 6 * 700
    for at in range(start, len(blob), 37):
        var cut = List[UInt8](capacity=at)
        for i in range(at):
            cut.append(blob[i])
        tried += 1
        try:
            plain.load(cut)
            taken += 1
        except:
            pass
    s.check(taken == 0 and tried > 100 and plain.hash() == EmbedWorld(DT, G).hash(), "cut blobs are refused and change nothing")


def main() raises:
    var s = Suite("world_characters")
    test_same(s)
    test_meets(s)
    test_events(s)
    test_stale(s)
    test_teleport(s)
    test_input(s)
    test_carried(s)
    test_crouch(s)
    test_crowd(s)
    test_level(s)
    test_refused(s)
    s.finish()
