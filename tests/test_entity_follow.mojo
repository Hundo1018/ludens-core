# tier: integration
"""Bodies below something that moves (ROADMAP 17.97, slice 3; docs/design/17.97-hierarchy-levels.md "切片 3 的做法").

A static or kinematic body with a parent keeps its place in the parent's frame; a dynamic one is moved by the solver
only. Checked against the parent's own pose (bit for bit after a tick), against a twin world without the child, and
against a loaded copy, never against a stored number."""

from std.math import nan, sqrt
from harness.runner import Suite
from geometry.vec import Real, Vec3, length
from geometry.quat import Quat
from embed.entities import EntityPose, NO_ENTITY
from embed.world import EmbedWorld

comptime ID = Quat(0, 0, 0, 1)
comptime ZERO = Vec3(0, 0, 0, 0)
comptime DT: Real = 1.0 / 60.0


def _world(g: Real = -9.81) raises -> EmbedWorld:
    var w = EmbedWorld(1.0 / 60.0, Vec3(0, g, 0, 0))
    _ = w.add_box(Vec3(0, -0.5, 0, 0), Vec3(50, 0.5, 50, 0), 0.0, True)
    return w^


def _tick(mut w: EmbedWorld, n: Int = 1) raises:
    for _ in range(n):
        _ = w.ticks_due(0.0)
        w.physics_tick()


def _same(a: EntityPose, b: EntityPose) -> Bool:
    return (
        a.pos[0] == b.pos[0] and a.pos[1] == b.pos[1] and a.pos[2] == b.pos[2]
        and a.rot.x == b.rot.x and a.rot.y == b.rot.y and a.rot.z == b.rot.z and a.rot.w == b.rot.w
    )


def _follows(w: EmbedWorld, e: Int64) raises -> Bool:
    """Is the body of `e` exactly where its parent and its local pose put it?"""
    return _same(w.entity_pose(e), w.entity_pose(w.entity_parent(e)).then(w.entity_local_pose(e)))


def _near(w: EmbedWorld, e: Int64) raises -> Bool:
    """`_follows` up to rounding: a body attached to something that stands still keeps the last bits of its own pose."""
    var a = w.entity_pose(e)
    var b = w.entity_pose(w.entity_parent(e)).then(w.entity_local_pose(e))
    return length(a.pos - b.pos) < 1e-4 and abs(abs(a.rot.x * b.rot.x + a.rot.y * b.rot.y + a.rot.z * b.rot.z + a.rot.w * b.rot.w) - 1) < 1e-5


def _box(mut w: EmbedWorld, p: Vec3, half: Real, fixed: Bool) raises -> Int64:
    return w.add_box(p, Vec3(half, half, half, 0), Real(0) if fixed else Real(1), fixed)


def _elevator(mut s: Suite) raises:
    """A static deck below a rising kinematic post, with a crate on the deck."""
    var w = _world()
    var post = _box(w, Vec3(0, 2, 0, 0), 0.3, True)
    w.set_kinematic(post)
    var deck = w.add_box(Vec3(3, 2, 0, 0), Vec3(1, 0.1, 1, 0), 0.0, True)
    var crate = _box(w, Vec3(3, 2.35, 0, 0), 0.25, False)
    var ed = w.entity_of(deck)
    w.set_entity_parent(ed, w.entity_of(post))
    _tick(w, 30)
    s.check(w.scene.bset.is_static(w._id(deck).index()), "a deck whose parent stands still stays static")
    w.set_velocity(post, Vec3(0.5, 1, 0, 0), ZERO)
    var exact = True
    var gap = Real(0)
    for _ in range(120):
        _tick(w)
        exact = exact and _follows(w, ed)
        gap = max(gap, abs(w.state(crate).pos[1] - w.state(deck).pos[1] - 0.35))
    s.check(exact, "the deck is at its place in the post's frame after every tick")
    s.check(abs(w.state(deck).pos[1] - 4) < 1e-3, "two metres up after two seconds")
    print("  crate on the deck: largest gap", gap)
    s.check(gap < 0.02 and abs(w.state(crate).pos[0] - w.state(deck).pos[0]) < 0.1, "the crate rides on it, carried along by friction")
    s.check(abs(w.state(deck).vel[1] - 1) < 1e-3, "the deck has the post's velocity, so contacts see it moving")
    w.set_velocity(post, ZERO, ZERO)
    _tick(w, 240)
    s.check(length(w.state(deck).vel) == 0 and w.is_sleeping(crate), "the post stops: the deck's velocity is exactly 0 and the crate falls asleep")


def _spin(mut s: Suite) raises:
    """post (kinematic, 10 rad/s) > arm (no body) > box > box: every level turns with it."""
    var w = _world()
    var post = _box(w, Vec3(0, 5, 0, 0), 0.2, True)
    w.set_kinematic(post)
    var arm = w.spawn_entity(w.entity_of(post), Vec3(2, 0, 0, 0), Quat.from_axis_angle(Vec3(0, 0, 1, 0), 0.7))
    var a = _box(w, Vec3(3, 5, 0, 0), 0.2, True)
    var b = _box(w, Vec3(4, 6, 1, 0), 0.2, True)
    w.set_entity_parent(w.entity_of(a), arm)
    w.set_entity_parent(w.entity_of(b), w.entity_of(a))
    w.set_velocity(post, ZERO, Vec3(0, 10, 0, 0))
    var exact = True
    var speed = Real(0)
    for _ in range(600):
        _tick(w)
        exact = exact and _follows(w, w.entity_of(a)) and _follows(w, w.entity_of(b))
        speed = max(speed, abs(length(w.state(a).vel) - 30))
    s.check(exact, "600 ticks at 10 rad/s through an entity without a body: both boxes exact every tick")
    print("  box 3 m out at 10 rad/s: speed off 30 m/s by at most", speed)
    s.check(speed < 0.5, "its velocity is the turning speed at its distance")


def _dynamic_parent(mut s: Suite, ccd: Bool) raises:
    """A thrown, tumbling box with a box welded on by hierarchy only; the twin world has no child."""
    var w = _world()
    var t = _world()
    w.cfg.ccd = ccd
    t.cfg.ccd = ccd
    var how = String(" (ccd)" if ccd else "")
    var p = _box(w, Vec3(0, 4, 0, 0), 0.5, False)
    var q = _box(t, Vec3(0, 4, 0, 0), 0.5, False)
    for h in range(2):
        if h == 0:
            w.set_velocity(p, Vec3(4, 2, 0, 0), Vec3(1, 3, 5, 0))
        else:
            t.set_velocity(q, Vec3(4, 2, 0, 0), Vec3(1, 3, 5, 0))
    var c = _box(w, Vec3(0.3, 4.4, 0, 0), 0.3, True)  # overlaps its parent
    var bump = _box(w, Vec3(-20, 0.4, 0, 0), 0.4, False)
    w.set_entity_parent(w.entity_of(c), w.entity_of(p))
    var exact = True
    var twin = True
    for _ in range(300):
        _tick(w)
        _tick(t)
        exact = exact and _follows(w, w.entity_of(c))
        twin = twin and _same(w.entity_pose(w.entity_of(p)), EntityPose(t.state(q).pos, t.state(q).rot))
    s.check(exact, "a box on a tumbling dynamic box: exact after each of 300 ticks, impacts included" + how)
    s.check(twin, "the parent moves bit for bit as without the child: the two do not collide with each other" + how)
    s.check(w.is_sleeping(p), "the parent still falls asleep" + how)
    # others do collide with the child
    var x = w.state(c).pos
    w.teleport(bump, Vec3(x[0], x[1] + 1.5, x[2], 0), ID)
    _tick(w, 120)
    s.check(w.state(bump).pos[1] > w.state(c).pos[1] + 0.3, "another body lands on the child" + how)


def _group(mut s: Suite) raises:
    """Static boxes under an entity without a body; the host moves that entity."""
    var w = _world()
    var root = w.spawn_entity(NO_ENTITY, ZERO, ID)
    var hs = List[Int64]()
    for i in range(20):
        var b = _box(w, Vec3(Real(i) * 1.1, 0.5, 5, 0), 0.5, True)
        w.set_entity_parent(w.entity_of(b), root)
        hs.append(b)
    var crate = _box(w, Vec3(0, 0.5, 6.0, 0), 0.5, False)
    _tick(w, 10)
    for k in range(60):
        w.set_entity_local_pose(root, Vec3(0, 0, Real(k + 1) * 0.02, 0), ID)
        _tick(w)
    var ok = True
    for h in hs:
        ok = ok and _follows(w, w.entity_of(h)) and abs(w.state(h).pos[2] - 6.2) < 1e-4
    s.check(ok, "all 20 arrive with the tick that follows each move")
    s.check(w.state(crate).pos[2] > 7.15 and abs(w.state(crate).pos[1] - 0.5) < 0.02, "a crate in the way is pushed along the floor")
    # placed at once
    _tick(w, 60)
    w.teleport_entity(root, Vec3(0, 0, -30, 0), ID)
    s.check(abs(w.state(hs[0]).pos[2] + 25) < 1e-5 and _follows(w, w.entity_of(hs[19])), "teleport_entity puts them there at once")
    var z = w.state(crate).pos
    _tick(w, 30)
    s.check(length(w.state(hs[0]).vel) == 0 and length(w.state(crate).pos - z) < 0.05, "and nothing is swept along the way")


def _teleports(mut s: Suite) raises:
    var w = _world(0)
    var p = _box(w, Vec3(0, 5, 0, 0), 0.5, False)
    var c = _box(w, Vec3(2, 5, 0, 0), 0.5, True)
    var free = _box(w, Vec3(0, 8, 0, 0), 0.5, False)
    var hang = _box(w, Vec3(0, 10, 0, 0), 0.5, True)
    var ec = w.entity_of(c)
    w.set_entity_parent(ec, w.entity_of(p))
    w.set_entity_parent(w.entity_of(free), w.entity_of(p))
    w.set_entity_parent(w.entity_of(hang), w.entity_of(free))
    var f0 = w.entity_pose(w.entity_of(free))
    var g0 = w.entity_pose(w.entity_of(hang))
    w.teleport(p, Vec3(100, 5, 0, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), 1.5707963))
    s.check(_follows(w, ec) and abs(w.state(c).pos[2] + 2) < 1e-4, "a teleported parent takes the box with it at once, turned")
    s.check(_same(f0, w.entity_pose(w.entity_of(free))) and _same(g0, w.entity_pose(w.entity_of(hang))), "a dynamic child stays, and so does what hangs on that")
    w.teleport_many([p], [Vec3(50, 5, 0, 0)], [ID])
    s.check(_follows(w, ec) and abs(w.state(c).pos[0] - 52) < 1e-4, "teleport_many too")
    w.teleport(c, Vec3(50, 7, 0, 0), ID)
    s.check(abs(w.entity_local_pose(ec).pos[1] - 2) < 1e-5, "a teleported child has a new place in the parent's frame")
    w.set_velocity(p, Vec3(200, 0, 0, 0), ZERO)
    var exact = True
    for _ in range(60):
        _tick(w)
        exact = exact and _follows(w, ec)
    s.check(exact and abs(w.state(c).pos[0] - 250) < 0.1, "at 200 m/s it keeps up")
    w.set_entity_local_pose(ec, Vec3(0, 3, 0, 0), ID)
    _tick(w)
    s.check(_follows(w, ec) and abs(w.state(c).pos[1] - 8) < 1e-3, "a new local pose for a following body is reached in the next tick")
    var bad = 0
    var h = w.hash()
    for k in range(4):
        try:
            if k == 0:
                w.teleport_entity(ec, Vec3(nan[DType.float32](), 0, 0, 0), ID)
            elif k == 1:
                w.teleport_entity(ec, ZERO, Quat(0, 0, 0, 0))
            elif k == 2:
                w.teleport_entity(Int64.max, ZERO, ID)
            else:
                w.set_entity_local_pose(w.entity_of(free), ZERO, ID)
        except:
            bad += 1
    s.check(bad == 4 and w.hash() == h, "a NaN, a zero quaternion, an unknown entity and a local pose for a dynamic body are refused, nothing changed")


def _changes(mut s: Suite) raises:
    """Detaching, new parents, and a dynamic body made kinematic."""
    var w = _world()
    var p = _box(w, Vec3(0, 5, 0, 0), 0.5, True)
    w.set_kinematic(p)
    w.set_velocity(p, Vec3(1, 0, 0, 0), ZERO)
    var c = _box(w, Vec3(0, 7, 0, 0), 0.5, True)
    var k = _box(w, Vec3(0, 9, 0, 0), 0.5, True)
    w.set_kinematic(k)
    var ec = w.entity_of(c)
    w.set_entity_parent(ec, w.entity_of(p))
    w.set_entity_parent(w.entity_of(k), w.entity_of(p))
    _tick(w, 30)
    w.set_entity_parent(ec, NO_ENTITY)
    w.set_entity_parent(w.entity_of(k), NO_ENTITY)
    var at = w.state(c).pos
    var kat = w.state(k).pos
    s.check(w.scene.bset.is_static(w._id(c).index()) and w.scene.bset.is_kinematic(w._id(k).index()), "detached: what was static is static again, what was kinematic stays so")
    _tick(w, 30)
    s.check(length(w.state(c).pos - at) == 0 and length(w.state(k).pos - kat) == 0, "and both stand still")
    w.set_entity_parent(ec, w.entity_of(p))
    s.check(length(w.state(c).pos - at) == 0, "a body keeps its world pose when attached again")
    _tick(w, 30)
    s.check(abs(w.state(c).pos[0] - at[0] - 0.5) < 1e-3, "from there it follows")
    var d = _box(w, Vec3(3, 5, 0, 0), 0.5, False)
    w.set_entity_parent(w.entity_of(d), w.entity_of(p))
    _tick(w, 10)
    var y = w.state(d).pos[1]
    s.check(y < 5, "a dynamic child falls")
    w.set_kinematic(d)
    _tick(w, 30)
    s.check(w.state(d).pos[1] == y and _follows(w, w.entity_of(d)), "made kinematic it follows from where it is")
    w.despawn_entity(w.entity_of(p))
    s.check(not w.is_alive(c) and not w.is_alive(d) and w.is_alive(k), "removing the parent removes the followers")
    _tick(w, 2)


def _made_dynamic(mut s: Suite) raises:
    """Followers made dynamic through the scene, which the world is not told: they are the solver's at once, not only from
    the next tick on."""
    var w = _world(0)
    var root = w.spawn_entity(NO_ENTITY, ZERO, ID)
    var shelf = _box(w, Vec3(2, 5, 0, 0), 0.5, True)
    var lift = _box(w, Vec3(-2, 5, 0, 0), 0.5, True)
    w.set_kinematic(lift)
    for h in [shelf, lift]:
        w.set_entity_parent(w.entity_of(h), root)
    w.set_entity_local_pose(root, Vec3(0, 0.1, 0, 0), ID)
    _tick(w)  # the shelf is kinematic from now on, as it has moved
    for h in [shelf, lift]:
        w.scene.set_dynamic(w._id(h))
        w.set_velocity(h, ZERO, ZERO)
    var es: List[Int64] = [w.entity_of(shelf), w.entity_of(lift)]
    w.set_entity_local_pose(root, Vec3(0, 3, 1, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), 0.5))
    s.check(_near(w, es[0]) and _near(w, es[1]), "the parent moves: the local pose of a body that stays is another one")
    var refused = 0
    for e in es:
        try:
            w.set_entity_local_pose(e, Vec3(1, 1, 1, 0), ID)
        except:
            refused += 1
    s.eqi(refused, 2, "and cannot be set")
    var v = _world()
    v.load(w.save())
    s.check(_same(v.entity_local_pose(es[0]), w.entity_local_pose(es[0])) and v.hash() == w.hash(), "a copy says the same")
    var above = _box(w, Vec3(2, 7, 0, 0), 0.5, True)
    w.set_entity_parent(w.entity_of(above), es[0])
    _tick(w, 3)
    s.check(w.scene.bset.is_static(w._id(above).index()), "a static body on one that stands still stays static")

    for h in [shelf, lift]:
        w.set_kinematic(h)
        w.scene.set_dynamic(w._id(h))
        w.teleport(h, w.state(h).pos + Vec3(0, 1, 0, 0), ID)
        w.set_kinematic(h)
    var at = w.state(shelf).pos
    _tick(w, 2)
    s.check(length(w.state(shelf).pos - at) == 0, "kinematic again before the next tick: it follows from where it is by now")
    w.set_entity_local_pose(root, Vec3(0, 4, 1, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), 0.5))
    _tick(w)
    s.check(abs(w.state(shelf).pos[1] - at[1] - 1) < 1e-5, "and goes along")
    w.set_entity_parent(es[0], NO_ENTITY)
    s.check(w.scene.bset.is_kinematic(w._id(shelf).index()), "let go it stays kinematic, as it was made last")

    # a static body that moved with its parent, made dynamic and then kinematic before the next tick
    var rack = _box(w, Vec3(4, 9, 0, 0), 0.5, True)
    var er = w.entity_of(rack)
    w.set_entity_parent(er, root)
    w.set_entity_local_pose(root, Vec3(0, 5, 1, 0), ID)
    _tick(w)
    w.scene.set_dynamic(w._id(rack))
    w.set_kinematic(rack)
    w.set_entity_parent(er, NO_ENTITY)
    s.check(w.scene.bset.is_kinematic(w._id(rack).index()), "let go it is not static again: the game made it kinematic")


def _shapes(mut s: Suite) raises:
    var w = _world()
    var p = _box(w, Vec3(0, 5, 0, 0), 0.5, True)
    w.set_kinematic(p)
    var v: List[Vec3] = [Vec3(-1, 0, -1, 0), Vec3(1, 0, -1, 0), Vec3(1, 0, 1, 0), Vec3(-1, 0, 1, 0)]
    var ix: List[Int] = [0, 2, 1, 0, 3, 2]
    var m = w.add_trimesh(Vec3(0, 2, 0, 0), v, ix)
    w.set_entity_parent(w.entity_of(m), w.entity_of(p))
    w.set_velocity(p, Vec3(0, 1, 0, 0), Vec3(0, 1, 0, 0))
    _tick(w, 60)
    var hit = w.raycast(Vec3(0.2, 3.9, 0.2, 0), Vec3(0, -1, 0, 0), 10)
    s.check(_follows(w, w.entity_of(m)) and hit.body == m and abs(hit.t - 0.9) < 1e-3, "a triangle mesh follows, and a ray finds it where it is")
    var hs = List[Real](length=9, fill=0)
    var f = w.add_heightfield(hs, 3, 3, 1.0, 20, 20)
    s.check(w.error.byte_length() == 0, "no error so far")
    w.set_entity_parent(w.entity_of(f), w.entity_of(p))
    _tick(w, 2)
    s.check(w.scene.bset.is_static(w._id(f).index()) and w.error.byte_length() > 0, "a heightfield cannot move: it stays, and the world's error says so")


def _level(mut s: Suite) raises:
    """A level: 1000 static boxes under a root that never moves. Nothing changes against the same world without a root."""
    var w = _world()
    var t = _world()
    var root = w.spawn_entity(NO_ENTITY, Vec3(0, 0, 0, 0), ID)
    for i in range(1000):
        var p = Vec3(Real(i % 40) - 20, 0.3, Real(i // 40) - 12, 0)
        w.set_entity_parent(w.entity_of(_box(w, p, 0.3, True)), root)
        _ = _box(t, p, 0.3, True)
    var a = List[Int64]()
    var b = List[Int64]()
    for i in range(30):
        a.append(_box(w, Vec3(Real(i % 6) * 1.7, 2 + Real(i), 0.4, 0), 0.3, False))
        b.append(_box(t, Vec3(Real(i % 6) * 1.7, 2 + Real(i), 0.4, 0), 0.3, False))
    _tick(w, 200)
    _tick(t, 200)
    var same = True
    for i in range(30):
        same = same and _same(EntityPose(w.state(a[i]).pos, w.state(a[i]).rot), EntityPose(t.state(b[i]).pos, t.state(b[i]).rot))
    var fixed = 0
    for i in range(len(w.scene.bset.bodies)):
        fixed += 1 if w.scene.bset.is_static(i) else 0
    s.eqi(fixed, 1001, "all of a level that stands still is static")
    s.check(same, "30 falling boxes: bit for bit as in the world without a root")


def _saves(mut s: Suite) raises:
    """Save in the middle of the motion; the copy and the original agree every tick after, through random changes."""
    var w = _world()
    var ps = List[Int64]()
    for i in range(12):
        var p = _box(w, Vec3(Real(i) * 3 - 18, 3, 0, 0), 0.4, i % 3 == 0)
        if i % 3 == 0:
            w.set_kinematic(p)
        w.set_velocity(p, Vec3(0.3, 0, 0.1, 0), Vec3(0, 2, 1, 0))
        var c = _box(w, Vec3(Real(i) * 3 - 17.5, 3.8, 0.2, 0), 0.2, True)
        w.set_entity_parent(w.entity_of(c), w.entity_of(p))
        var d = _box(w, Vec3(Real(i) * 3 - 17.5, 4.4, 0.2, 0), 0.2, True)
        w.set_entity_parent(w.entity_of(d), w.spawn_entity(w.entity_of(c), Vec3(0, 0.1, 0, 0), ID))
        ps.append(p)
        ps.append(c)
        ps.append(d)
    _tick(w, 37)
    var blob = w.save()
    var v = _world()
    v.load(blob)
    s.check(v.hash() == w.hash(), "save -> load -> hash is the same number")
    var same = True
    var exact = True
    var seed = 12345
    for _ in range(300):
        seed = (seed * 1103515245 + 12345) % 2147483648
        var i = (seed >> 8) % len(ps)
        var x = Real((seed >> 4) % 100) * 0.1 - 5
        for side in range(2):
            ref u = w if side == 0 else v
            var e = u.entity_of(ps[i])
            var what = (seed >> 16) % 5
            if what == 0:
                u.teleport(ps[i], Vec3(x, 6, x * 0.5, 0), ID)
            elif what == 1:
                u.set_entity_parent(e, NO_ENTITY)
            elif what == 2 and u.entity_parent(e) == NO_ENTITY and i >= 3:
                u.set_entity_parent(e, u.entity_of(ps[i - i % 3 - 3]))
            _tick(u)
        same = same and w.hash() == v.hash()
        for h in ps:
            var e = w.entity_of(h)
            if w.entity_parent(e) != NO_ENTITY and not w.scene.bset.is_dynamic(w._id(h).index()):
                exact = exact and _near(w, e)
    s.check(same, "300 ticks of random teleports, detaching and new parents: original and copy agree every tick")
    s.check(exact, "and every follower is at its place after every one of them")
    # saved between a change and the tick that carries it out
    var g = w.spawn_entity(NO_ENTITY, ZERO, Quat.from_axis_angle(Vec3(0, 1, 0, 0), 0.3))
    var still = _box(w, Vec3(20, 5, 0.7, 0), 0.3, True)
    var moves = _box(w, Vec3(22, 5, 0.7, 0), 0.3, True)
    w.set_entity_parent(w.entity_of(still), g)
    w.set_entity_parent(w.entity_of(moves), w.spawn_entity(g, Vec3(1, 0, 0, 0), ID))
    w.set_entity_local_pose(w.entity_parent(w.entity_of(moves)), Vec3(1, 0.1, 0, 0), ID)
    v.load(w.save())
    same = v.hash() == w.hash()
    for _ in range(5):
        _tick(w)
        _tick(v)
        same = same and v.hash() == w.hash()
    s.check(same and abs(v.state(moves).pos[1] - 5.1) < 1e-4, "saved between a move and its tick: the copy moves too")
    s.check(v.scene.bset.is_static(v._id(still).index()) and w.scene.bset.is_static(w._id(still).index()), "and what did not move is static in both")
    var refused = 0
    for cut in range(1, 200):
        var part = List[UInt8]()
        for i in range(len(blob) - cut):
            part.append(blob[i])
        try:
            v.load(part)
        except:
            refused += 1
    s.eqi(refused, 199, "a blob cut anywhere in the last 199 bytes is refused")


def _deep(mut s: Suite) raises:
    """A chain of 500 bodies, each the child of the one before."""
    var w = _world(0)
    var p = _box(w, Vec3(0, 10, 0, 0), 0.01, True)
    w.set_kinematic(p)
    w.set_velocity(p, Vec3(0, 0, 1, 0), Vec3(0, 0.5, 0, 0))
    var up = w.entity_of(p)
    for i in range(500):
        var e = w.entity_of(_box(w, Vec3(Real(i + 1) * 0.05, 10, 0, 0), 0.01, True))
        w.set_entity_parent(e, up)
        up = e
    var exact = True
    for _ in range(60):
        _tick(w)
        exact = exact and _follows(w, up)
    s.check(exact and abs(length(w.entity_pose(up).pos - w.state(p).pos) - 25) < 0.05, "the last of a chain of 500 bodies is exact and 25 m out")


def main() raises:
    var s = Suite("entity_follow")
    _elevator(s)
    _spin(s)
    _dynamic_parent(s, False)
    _dynamic_parent(s, True)
    _group(s)
    _teleports(s)
    _changes(s)
    _made_dynamic(s)
    _shapes(s)
    _level(s)
    _saves(s)
    _deep(s)
    s.finish()
