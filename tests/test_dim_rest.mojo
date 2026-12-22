# tier: integration
"""Bodies at rest are not computed again (ROADMAP 17.103, 17.107 step 3):
`World[D]` keeps static and sleeping bodies in two trees, and a step looks at
the bodies that move and at what is near them. dt = 1/60, gravity 10 m/s^2,
every case with D = 2 and D = 3.

  1. A layer of 1,000 boxes asleep: the step compares nothing. One ball over
     4,000 sleepers and 2,000 static boxes: at most 200 tree nodes and bodies
     a tick.
  2. A room where bodies fall, sleep, wake, are removed, replaced in the same
     slot and teleported, static ones too, with moving platforms, sensors,
     one-way platforms, joints, tiles, materials, axis locks and NaN: with
     the trees and with a loop over every resting body the hash and the
     events are the same every tick.
  3. In that room the contacts are in the order of the sweep: by the low x
     and the slot of the first body, then of the second; and the bodies of the
     step are in the order of their slots. What the solver sums up rounds the
     same whichever bodies rested.
  4. A static body moved or turned from outside is met where it is now, and
     not where it was. So is a new one in the slot and at the centre of a
     removed one.
  5. A static or sleeping body whose pose is NaN stops nothing and disturbs
     no other body; a finite pose brings it back. A moving ball at NaN and
     one at 3e38 m/s leave the floor finite and holding, with rolling friction
     and on a floor of the other dimension too.
  6. A hit wakes the whole island and no other. A member removed while the
     island sleeps is gone for good and does not keep the rest from waking.
     An island that touches the woken one wakes in the same tick; a body
     that only comes near wakes nothing.
  7. 1,000 islands woken in one tick: each once, none left asleep.
  8. A sensor that sleeps and wakes with the box that carries it reports a
     static body inside it once a tick, without an ENDED in between.
"""

from std.math import cos, isfinite, nan, sin
from geometry.vec import Real, Vec2, Vec3
from geometry.quat import Quat
from diag.counters import NAN_QUARANTINED
from harness.runner import Suite
from scheduler.rng import Pcg32
from physics2d.shape2d import Poly2, Rot2
from physics2d.tile2d import TileGrid2, TILE_ONE_WAY, TILE_SOLID
from collision.contact_events import EV_STAY
from physics2d.dim_joint import JointDef
from physics2d.dim_mixed import MixedWorld
from physics2d.dim_world import (
    World, Shape3, BodyId, Material, VT, BT, RotT, ShapeT, MOTION_DYNAMIC, MOTION_KINEMATIC, MOTION_STATIC, rot_identity,
)

comptime DT: Real = Real(1) / 60


def vec[D: Int](x: Real, y: Real, z: Real = 0) -> VT[D]:
    comptime if D == 2:
        return rebind[VT[D]](Vec2(x, y))
    else:
        return rebind[VT[D]](Vec3(x, y, z, 0))


def turn[D: Int](a: Real) -> RotT[D]:
    comptime if D == 2:
        return rebind[RotT[D]](Rot2(cos(a), sin(a)))
    else:
        return rebind[RotT[D]](Quat(0, 0, sin(a / 2), cos(a / 2)))


def spin[D: Int](a: Real) -> BT[D]:
    var out = BT[D](0)
    comptime if D == 2:
        out[0] = a
    else:
        out[2] = a
    return out


def box[D: Int](hx: Real, hy: Real, hz: Real) -> ShapeT[D]:
    comptime if D == 2:
        return rebind[ShapeT[D]](Poly2.box(hx, hy))
    else:
        return rebind[ShapeT[D]](Shape3.box(hx, hy, hz))


def ball[D: Int](r: Real) -> ShapeT[D]:
    comptime if D == 2:
        return rebind[ShapeT[D]](Poly2.circle(Vec2(0, 0), r))
    else:
        return rebind[ShapeT[D]](Shape3.sphere(r))


struct Room[D: Int](Movable):
    """Case 2. Two rooms made with the same seed do the same things."""

    var w: World[Self.D]
    var rng: Pcg32
    var loose: List[BodyId]  # dynamic, without joints
    var fixed: List[BodyId]  # static; the floor and the walls first
    var movers: List[BodyId]
    var t: Int
    var poison: Bool  # some bodies get a NaN velocity or place

    def __init__(out self, seed: Int, ratio: Real, poison: Bool) raises:
        self.w = World[Self.D](vec[Self.D](0, -10))
        self.w.events_on = True
        self.w.max_mass_ratio = ratio
        self.rng = Pcg32.seeded(UInt64(seed))
        self.loose = List[BodyId]()
        self.fixed = List[BodyId]()
        self.movers = List[BodyId]()
        self.t = 0
        self.poison = poison
        self.wall(0, -1, 0, 16, 1, 7)
        self.wall(-16, 10, 0, 1, 12, 7)
        self.wall(16, 10, 0, 1, 12, 7)
        comptime if Self.D == 3:
            self.wall(0, 10, -7, 16, 12, 1)
            self.wall(0, 10, 7, 16, 12, 1)
        for _ in range(30):
            self.fixed.append(self.w.add_body(self.some_shape(0.8), self.place(0, 8), turn[Self.D](self.r() * 3), MOTION_STATIC))
        # one-way platform
        var plate = self.w.add_body(box[Self.D](4, 0.2, 3), vec[Self.D](0, 3), rot_identity[Self.D](), MOTION_STATIC)
        self.w.one_way[plate.slot] = True
        # three kinematic bodies: to and fro, still, turning
        for k in range(3):
            self.movers.append(self.w.add_body(box[Self.D](1.5, 0.2, 2), vec[Self.D](Real(k) * 7 - 7, 5), rot_identity[Self.D](), MOTION_KINEMATIC))
        # sensors: static, kinematic, floating
        var zone = self.w.add_body(box[Self.D](3, 2, 3), vec[Self.D](5, 2), rot_identity[Self.D](), MOTION_STATIC)
        self.w.set_sensor(zone, True)
        self.movers.append(self.w.add_body(ball[Self.D](1), vec[Self.D](-5, 1), rot_identity[Self.D](), MOTION_KINEMATIC))
        self.w.set_sensor(self.movers[3], True)
        var cloud = self.w.add_body(ball[Self.D](1.5), vec[Self.D](-9, 1), rot_identity[Self.D](), MOTION_DYNAMIC)
        self.w.gravity_scale[cloud.slot] = 0
        self.w.set_sensor(cloud, True)
        # a chain from a wall, a pendulum on the still platform
        var up = self.fixed[1]
        for k in range(4):
            var at = vec[Self.D](-14.5 + Real(k) * 0.8, 9)
            var link = self.w.add_body(box[Self.D](0.35, 0.1, 0.1), at, rot_identity[Self.D](), MOTION_DYNAMIC, 20)
            _ = self.w.add_joint(up, link, JointDef[Self.D].hinge(vec[Self.D](-14.9 + Real(k) * 0.8, 9)))
            up = link
        var bob = self.w.add_body(ball[Self.D](0.3), vec[Self.D](0.8, 3.9), rot_identity[Self.D](), MOTION_DYNAMIC, 20)
        _ = self.w.add_joint(self.movers[1], bob, JointDef[Self.D].ball(vec[Self.D](0, 4.7)))
        comptime if Self.D == 2:
            var g = TileGrid2(Vec2(6, 5), 1, 8, 3)
            for x in range(8):
                g.set(x, 0, TILE_SOLID if x % 3 != 0 else TILE_ONE_WAY)
                if x % 4 == 0:
                    g.set(x, 1, TILE_SOLID)
            self.w.set_tiles(g^)
        for _ in range(60):
            self.drop()

    def r(mut self) -> Real:
        return Real(self.rng.next_f32())

    def wall(mut self, x: Real, y: Real, z: Real, hx: Real, hy: Real, hz: Real) raises:
        self.fixed.append(self.w.add_body(box[Self.D](hx, hy, hz), vec[Self.D](x, y, z), rot_identity[Self.D](), MOTION_STATIC))

    def place(mut self, low: Real, high: Real) -> VT[Self.D]:
        var x = self.r() * 26 - 13
        var y = low + self.r() * (high - low)
        return vec[Self.D](x, y, self.r() * 10 - 5)

    def some_shape(mut self, big: Real) -> ShapeT[Self.D]:
        var a = 0.15 + self.r() * (big - 0.15)
        var b = 0.15 + self.r() * (big - 0.15)
        return ball[Self.D](a) if self.rng.next_u32() % 3 == 0 else box[Self.D](a, b, a)

    def drop(mut self) raises:
        var id = self.w.add_body(self.some_shape(0.5), self.place(6, 14), turn[Self.D](self.r() * 3), MOTION_DYNAMIC, 0.5 + self.r() * 20)
        if self.rng.next_u32() % 4 == 0:
            self.w.restitution[id.slot] = 0.7
        self.loose.append(id)

    def act(mut self) raises:
        """One thing done to the room from outside."""
        var k = Int(self.rng.next_u32() % 16)
        var li = Int(self.rng.next_u32()) % len(self.loose)
        var first = 3 if Self.D == 2 else 5  # after the floor and the walls
        var fi = first + Int(self.rng.next_u32()) % (len(self.fixed) - first)
        var body = self.loose[li]
        var still = self.fixed[fi]
        var a = body.slot
        var f = still.slot
        if k == 0:
            self.w.remove_body(body)
            _ = self.loose.pop(li)
            self.drop()
        elif k == 1:
            var at = self.w.c[f]
            self.w.remove_body(still)
            self.fixed[fi] = self.w.add_body(self.some_shape(1), at, turn[Self.D](self.r() * 3), MOTION_STATIC)
        elif k == 2:
            self.w.c[f] = self.place(0, 8)
        elif k == 3:
            self.w.q[f] = turn[Self.D](self.r() * 3)
        elif k == 4:
            self.w.c[a] = self.place(2, 12)
        elif k == 5:
            self.w.set_velocity(body, vec[Self.D](self.r() * 60 - 30, self.r() * 20, self.r() * 10 - 5), spin[Self.D](self.r() * 20 - 10))
        elif k == 6 and self.w.awake[a]:
            if self.poison:
                self.w.v[a] = VT[Self.D](nan[DType.float32]())
        elif k == 7 and self.w.awake[a]:
            if self.poison:
                self.w.c[a] = VT[Self.D](nan[DType.float32]())
        elif k == 8:
            var m = Material(friction=self.r(), restitution=self.r() * 0.9)
            m.rolling = self.r() * 0.1
            self.w.set_material(body if self.rng.next_u32() % 2 == 0 else still, m)
        elif k == 9:
            self.w.set_surface_velocity(still, vec[Self.D](self.r() * 4 - 2, 0))
        elif k == 10:
            self.w.set_axis_locks(body, vec[Self.D](Real(self.rng.next_u32() % 2), 0), spin[Self.D](Real(self.rng.next_u32() % 2)))
        elif k == 11:
            self.w.category[a] = 1 << (self.rng.next_u32() % 3)
            self.w.mask[a] = 0xFFFFFFFF if self.rng.next_u32() % 2 == 0 else 3
        elif k == 12:
            self.w._wake(a)
        elif k == 13:
            self.w.drop_ticks[a] = 20
        elif k == 14:
            self.w.set_sensor(body if self.rng.next_u32() % 2 == 0 else still, self.rng.next_u32() % 4 == 0)
        else:
            self.w.force[a] = vec[Self.D](self.r() * 400 - 200, 300)

    def step(mut self) raises:
        """Four seconds each time: one with things happening, three quiet."""
        var moving = self.t % 240 < 120
        var s = sin(Real(self.t) * 0.05)
        self.w.set_velocity(self.movers[0], vec[Self.D](s * 2 if moving else Real(0), 0), BT[Self.D](0))
        self.w.set_velocity(self.movers[2], vec[Self.D](0, 0), spin[Self.D](1 if moving else Real(0)))
        self.w.set_velocity(self.movers[3], vec[Self.D](0, s if moving else Real(0)), BT[Self.D](0))
        if self.t % 240 < 60 and self.rng.next_u32() % 2 == 0:
            self.act()
        self.w.step(DT)
        self.t += 1

    def events_hash(self) -> UInt64:
        var h: UInt64 = 1469598103934665603
        for i in range(len(self.w.events)):
            var e = self.w.events[i]
            for x in [UInt64(e.kind), UInt64(e.a + 2), UInt64(e.b + 2), UInt64(e.feat), UInt64(Int(e.impulse * 1024))]:
                h = (h ^ x) * 1099511628211
        return h


def settle[D: Int](mut w: World[D], limit: Int) -> Int:
    """Steps until every body sleeps; returns how many are left awake."""
    var t = 0
    while w.awake_count() > 0 and t < limit:
        w.step(DT)
        t += 1
    return w.awake_count()


def in_sweep_order[D: Int](w: World[D]) -> Bool:
    """Contacts by the first body of the pair in the order (low x, slot),
    its tiles before its partners, then by the second body."""
    var pa: Real = -Real.MAX
    var ia = -1
    var pb: Real = -Real.MAX
    var ib = -1
    for k in range(len(w.contacts)):
        var ct = w.contacts[k]
        var a = ct.b
        var xb: Real = -Real.MAX
        var b = ct.cell
        if ct.a >= 0:
            a = ct.a
            b = ct.b
            if w.lo[b][0] < w.lo[a][0] or (w.lo[b][0] == w.lo[a][0] and b < a):
                swap(a, b)
            xb = w.lo[b][0]
        var xa = w.lo[a][0]
        if xa < pa or (xa == pa and a < ia) or (a == ia and (xb < pb or (xb == pb and b <= ib))):
            return False
        pa = xa
        ia = a
        pb = xb
        ib = b
    return True


def in_slot_order[D: Int](w: World[D]) -> Bool:
    for k in range(1, len(w._active)):
        if w._active[k - 1] >= w._active[k]:
            return False
    return True


def finite[D: Int](w: World[D], i: Int) -> Bool:
    var ok = True
    comptime for k in range(D):
        ok = ok and isfinite(w.c[i][k]) and isfinite(w.v[i][k])
    comptime for k in range(D * (D - 1) // 2):
        ok = ok and isfinite(w.w[i][k])
    return ok


def check_counts[D: Int](mut s: Suite, tag: String) raises:
    # 1. a layer asleep, and a ball that flies over a large one
    var w = World[D](vec[D](0, -10))
    var across = 100 if D == 3 else 2000
    var deep = 2000 // across
    for i in range(2000):
        _ = w.add_body(box[D](1.5, 0.5, 1.5), vec[D](Real(i % across) * 3 + 1.5, -0.5, Real(i // across) * 3 + 1.5), rot_identity[D](), MOTION_STATIC)
    var wide = 4000 // (40 if D == 3 else 1)
    for i in range(4000):
        _ = w.add_body(box[D](0.5, 0.5, 0.5), vec[D](Real(i % wide) * 1.2 + 1, 0.5, Real(i // wide) * 1.2 + 1), rot_identity[D](), MOTION_DYNAMIC)
    s.eqi(settle(w, 300), 0, tag + "4,000 boxes on 2,000 tiles all sleep")
    w.step(DT)
    s.eqi(w.pair_tests, 0, tag + "asleep: the step looks at no pair")
    s.eqi(w.contact_count(), 0, tag + "asleep: no contacts")
    var before = w.hash()
    var by = w.add_body(ball[D](0.3), vec[D](30, 2, Real(deep)), rot_identity[D](), MOTION_DYNAMIC)
    w.gravity_scale[by.slot] = 0
    w.set_velocity(by, vec[D](60, 0), BT[D](0))
    var most = 0
    for _ in range(60):
        w.step(DT)
        most = max(most, w.pair_tests)
    s.check(most <= 200, tag + "a ball at 60 m/s over them: at most 200 nodes and bodies a tick, got " + String(most))
    s.eqi(w.awake_count(), 1, tag + "the ball wakes nobody")
    w.remove_body(by)
    s.check(w.hash() == before, tag + "nothing at rest moved")
    w.broadphase = False
    var one = w.add_body(ball[D](0.3), vec[D](30, 2, Real(deep)), rot_identity[D](), MOTION_DYNAMIC)
    w.step(DT)
    s.check(w.pair_tests >= 6000, tag + "without the trees one body is compared with all, got " + String(w.pair_tests))
    w.remove_body(one)


def check_rooms[D: Int](mut s: Suite, tag: String) raises:
    # 2 and 3. the room with the trees and with a loop over the resting bodies
    for seed in range(1, 5):
        var ratio = Real(10) if seed % 2 == 1 else Real(0)
        var a = Room[D](seed, ratio, True)
        var b = Room[D](seed, ratio, True)
        b.w.broadphase = False
        var differ = -1
        var disorder = -1
        var slept = 0
        var woke = 0
        var was = List[Bool]()
        var bad = 0
        for t in range(480):
            a.step()
            b.step()
            if differ < 0 and (a.w.hash() != b.w.hash() or a.events_hash() != b.events_hash() or a.w.contact_count() != b.w.contact_count()):
                differ = t
            if disorder < 0 and not (in_sweep_order(a.w) and in_slot_order(a.w)):
                disorder = t
            for k in range(len(a.w.alive)):
                if k < len(was) and a.w.alive[k] and was[k] != a.w.awake[k]:
                    slept += Int(was[k])
                    woke += Int(not was[k])
            was = a.w.awake.copy()
        for k in range(len(a.w.alive)):
            bad += Int(a.w.alive[k] and not finite(a.w, k))
        var name = tag + "room " + String(seed) + ": "
        s.eqi(differ, -1, name + "trees and loop agree in hash, events and contacts for 480 ticks")
        s.eqi(disorder, -1, name + "contacts in the order of the sweep, bodies in the order of the slots")
        s.check(slept >= 30 and woke >= 10, name + "bodies fell asleep " + String(slept) + " times and woke " + String(woke) + " times")
        s.eqi(bad, 0, name + "every body finite at the end, " + String(a.w.counters.get(NAN_QUARANTINED)) + " put back")


def at(mut s: Suite, y: Real, want: Real, label: String) raises:
    s.check(abs(y - want) < 0.01, label + ", y = " + String(y))


def rest_height[D: Int](mut w: World[D], x: Real) raises -> Real:
    """Drops a ball at `x` and returns its height 2 s later."""
    var id = w.add_body(ball[D](0.25), vec[D](x, 4), rot_identity[D](), MOTION_DYNAMIC)
    for _ in range(120):
        w.step(DT)
    var y = w.c[id.slot][1]
    w.remove_body(id)
    return y


def check_moves[D: Int](mut s: Suite, tag: String) raises:
    # 4. static bodies moved, turned and replaced from outside
    var w = World[D](vec[D](0, -10))
    var shelf = w.add_body(box[D](1, 0.1, 1), vec[D](0, 2), rot_identity[D](), MOTION_STATIC)
    _ = w.add_body(box[D](20, 0.5, 5), vec[D](0, -0.5), rot_identity[D](), MOTION_STATIC)
    at(s, rest_height(w, 0), 2.35, tag + "the ball lies on the shelf")
    w.c[shelf.slot] = vec[D](8, 2)
    at(s, rest_height(w, 0), 0.25, tag + "shelf moved: the ball falls through where it was")
    at(s, rest_height(w, 8), 2.35, tag + "shelf moved: a ball lies on it where it is now")
    w.q[shelf.slot] = turn[D](1.5707964)
    at(s, rest_height(w, 8.5), 0.25, tag + "shelf turned upright: a ball beside it falls to the floor")
    w.q[shelf.slot] = rot_identity[D]()
    at(s, rest_height(w, 8.5), 2.35, tag + "shelf turned back: the ball lies on it")
    w.remove_body(shelf)
    var block = w.add_body(box[D](1, 0.6, 1), vec[D](8, 2), rot_identity[D](), MOTION_STATIC)
    s.eqi(block.slot, shelf.slot, tag + "the new body has the slot of the removed one")
    at(s, rest_height(w, 8), 2.85, tag + "a thicker body in its slot and at its centre: the ball lies on that")
    w.remove_body(block)
    at(s, rest_height(w, 8), 0.25, tag + "removed: nothing is left there")


def check_nan[D: Int](mut s: Suite, tag: String) raises:
    # 5. poses and speeds that are not numbers
    var none = nan[DType.float32]()
    var w = World[D](vec[D](0, -10))
    var floor = w.add_body(box[D](20, 0.5, 5), vec[D](0, -0.5), rot_identity[D](), MOTION_STATIC)
    var shelf = w.add_body(box[D](1, 0.1, 1), vec[D](0, 2), rot_identity[D](), MOTION_STATIC)
    var idle = w.add_body(box[D](0.5, 0.5, 0.5), vec[D](-6, 0.5), rot_identity[D](), MOTION_DYNAMIC)
    var near = w.add_body(box[D](0.5, 0.5, 0.5), vec[D](4, 0.5), rot_identity[D](), MOTION_DYNAMIC)
    s.eqi(settle(w, 300), 0, tag + "NaN scene at rest")
    w.c[shelf.slot] = VT[D](none)
    at(s, rest_height(w, 0), 0.25, tag + "static body at NaN: a ball falls through")
    w.c[shelf.slot] = vec[D](0, 2)
    at(s, rest_height(w, 0), 2.35, tag + "static body back at a finite place: it holds the ball")
    var place = w.c[idle.slot]
    w.c[idle.slot] = VT[D](none)
    at(s, rest_height(w, -6), 0.25, tag + "sleeping body at NaN: a ball falls through")
    s.check(not w.awake[near.slot], tag + "sleeping body at NaN: another sleeper stays asleep")
    w.c[idle.slot] = place
    var hit = w.add_body(ball[D](0.25), vec[D](-6, 3), rot_identity[D](), MOTION_DYNAMIC)
    var woke = False
    for _ in range(120):
        w.step(DT)
        woke = woke or w.awake[idle.slot]
    s.check(woke and w.c[hit.slot][1] > 1.2, tag + "sleeping body back at a finite place: the ball lands on it and wakes it, y = " + String(w.c[hit.slot][1]))
    s.eqi(Int(w.counters.get(NAN_QUARANTINED)), 0, tag + "a body at rest is not counted as put back")
    # one that moves: a ball met every body and turned the floor's spin into
    # NaN, after which boxes sank 0.37 m into it
    for kind in range(5):
        var what = ["ball at NaN", "ball with NaN spin", "box at NaN", "ball at 3e38 m/s", "heavy rolling ball at 3e38 m/s"][kind]
        var u = World[D](vec[D](0, -10))
        var ground = u.add_body(box[D](20, 0.5, 5), vec[D](0, -0.5), rot_identity[D](), MOTION_STATIC)
        var other = u.add_body(box[D](0.5, 0.5, 0.5), vec[D](4, 0.5), rot_identity[D](), MOTION_DYNAMIC)
        var dense: Real = 100 if kind == 4 else 1
        var odd = u.add_body(box[D](0.5, 0.5, 0.5) if kind == 2 else ball[D](0.5), vec[D](-4, 0.5), rot_identity[D](), MOTION_DYNAMIC, dense)
        if kind == 4:
            var rough = Material(friction=0.6)
            rough.rolling = 0.1
            rough.spinning = 0.1
            u.set_material(odd, rough)
        for _ in range(10):
            u.step(DT)
        if kind == 1:
            u.w[odd.slot] = BT[D](none)
        elif kind >= 3:
            u.v[odd.slot] = vec[D](0, -3e38)
        else:
            u.c[odd.slot] = VT[D](none)
        for _ in range(120):
            u.step(DT)
        s.check(finite(u, ground.slot), tag + what + ": the floor stays finite")
        at(s, u.c[other.slot][1], 0.5, tag + what + ": the floor still holds the other box")
        s.check(finite(u, odd.slot), tag + what + ": the body is finite again")
    _ = floor


def check_nan_mixed(mut s: Suite) raises:
    # 5. an infinite impulse on a floor of the other dimension; the ball meets
    # only the floor, since passing the other box at speed pushes it (#300).
    # `heavy`: its load is infinite too, so the rolling and spinning rows get
    # an infinite limit
    for kind in range(4):
        var heavy = kind >= 2
        var tag = "3D ball at 3e38 m/s on a 2D floor" if kind % 2 == 0 else "2D ball at 3e38 m/s on a 3D floor"
        if heavy:
            tag = "heavy rolling " + tag
        var dense: Real = 100 if heavy else 1
        var rough = Material(friction=0.6)
        if heavy:
            rough.rolling = 0.1
            rough.spinning = 0.1
        var w = MixedWorld(Vec3(0, -10, 0, 0))
        var y: Real
        if kind % 2 == 0:
            var floor = w.body(w.add_2d(Poly2.box(20, 0.5), Vec2(0, -0.5), Rot2.identity(), MOTION_STATIC)).slot
            var other = w.body(w.add_2d(Poly2.box(0.5, 0.5), Vec2(4, 0.5), Rot2.identity(), MOTION_DYNAMIC)).slot
            var ball = w.body(w.add_3d(Shape3.sphere(0.5), Vec3(-4, 0.5, 0, 0), Quat.identity(), MOTION_DYNAMIC, dense))
            w.w3.set_material(ball, rough)
            var odd = ball.slot
            w.w3.mask[odd] = 2
            w.w2s[0].category[floor] = 3
            w.step(DT)
            w.w3.v[odd] = Vec3(0, -3e38, 0, 0)
            for _ in range(120):
                w.step(DT)
            s.check(finite(w.w2s[0], floor), tag + ": the floor stays finite")
            y = w.w2s[0].c[other][1]
        else:
            var floor = w.body(w.add_3d(Shape3.box(20, 0.5, 5), Vec3(0, -0.5, 0, 0), Quat.identity(), MOTION_STATIC)).slot
            var other = w.body(w.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(4, 0.5, 0, 0), Quat.identity(), MOTION_DYNAMIC)).slot
            var ball = w.body(w.add_2d(Poly2.circle(Vec2(0, 0), 0.5), Vec2(-4, 0.5), Rot2.identity(), MOTION_DYNAMIC, dense))
            w.w2s[0].set_material(ball, rough)
            var odd = ball.slot
            w.w2s[0].mask[odd] = 2
            w.w3.category[floor] = 3
            w.step(DT)
            w.w2s[0].v[odd] = Vec2(0, -3e38)
            for _ in range(120):
                w.step(DT)
            s.check(finite(w.w3, floor), tag + ": the floor stays finite")
            y = w.w3.c[other][1]
        at(s, y, 0.5, tag + ": the floor still holds the other box")


def check_islands[D: Int](mut s: Suite, tag: String) raises:
    # 6. islands of three: two boxes and one across them
    var w = World[D](vec[D](0, -10))
    _ = w.add_body(box[D](40, 0.5, 5), vec[D](0, -0.5), rot_identity[D](), MOTION_STATIC)
    var ids = List[BodyId]()
    for k in range(4):
        var x = Real(k) * 8 - 12
        ids.append(w.add_body(box[D](0.5, 0.5, 0.5), vec[D](x - 1, 0.5), rot_identity[D](), MOTION_DYNAMIC, 5))
        ids.append(w.add_body(box[D](1.6, 0.2, 0.5), vec[D](x, 1.2), rot_identity[D](), MOTION_DYNAMIC, 5))
        ids.append(w.add_body(box[D](0.5, 0.5, 0.5), vec[D](x + 1, 0.5), rot_identity[D](), MOTION_DYNAMIC, 5))
    s.eqi(settle(w, 600), 0, tag + "four tables sleep")

    def awake_of(w: World[D], ids: List[BodyId], k: Int) -> Int:
        var n = 0
        for m in range(3):
            n += Int(w.is_valid(ids[k * 3 + m]) and w.awake[ids[k * 3 + m].slot])
        return n

    var puck = w.add_body(ball[D](0.2), vec[D](-15, 0.6), rot_identity[D](), MOTION_DYNAMIC, 0.5)
    w.gravity_scale[puck.slot] = 0
    w.set_velocity(puck, vec[D](6, 0), BT[D](0))
    var first = 0
    for _ in range(60):
        w.step(DT)
        if awake_of(w, ids, 0) > 0:
            first = awake_of(w, ids, 0)
            break
    s.eqi(first, 3, tag + "a hit on one leg wakes the whole table in the same tick")
    s.eqi(awake_of(w, ids, 1) + awake_of(w, ids, 2) + awake_of(w, ids, 3), 0, tag + "and no other table")
    # the board goes while the table sleeps: the legs were one island through
    # it. The new ball does not get its slot
    var tap = w.add_body(ball[D](0.2), vec[D](2, 0.6), rot_identity[D](), MOTION_DYNAMIC, 0.5)
    w.remove_body(ids[7])
    w.remove_body(puck)
    w.gravity_scale[tap.slot] = 0
    w.set_velocity(tap, vec[D](6, 0), BT[D](0))
    first = 0
    var ghost = 0
    for _ in range(60):
        w.step(DT)
        for k in range(len(w.contacts)):
            ghost += Int(w.contacts[k].a == ids[7].slot or w.contacts[k].b == ids[7].slot)
        if awake_of(w, ids, 2) > 0:
            first = awake_of(w, ids, 2)
            break
    s.eqi(first, 2, tag + "board removed while asleep: a hit still wakes both legs")
    s.eqi(ghost, 0, tag + "and nothing touches the removed board")
    s.eqi(awake_of(w, ids, 3), 0, tag + "and not the table beside it")


    # two islands side by side: moved there while both sleep
    var u = World[D](vec[D](0, -10))
    _ = u.add_body(box[D](40, 0.5, 5), vec[D](0, -0.5), rot_identity[D](), MOTION_STATIC)
    var left = u.add_body(box[D](0.5, 0.5, 0.5), vec[D](0, 0.5), rot_identity[D](), MOTION_DYNAMIC)
    var right = u.add_body(box[D](0.5, 0.5, 0.5), vec[D](9, 0.5), rot_identity[D](), MOTION_DYNAMIC)
    s.eqi(settle(u, 300), 0, tag + "two boxes sleep")
    var above = u.add_body(box[D](0.5, 0.1, 0.5), u.c[left.slot] + vec[D](0, 0.615), rot_identity[D](), MOTION_KINEMATIC)
    for _ in range(30):
        u.step(DT)
    s.check(not u.awake[left.slot], tag + "a platform 1.5 cm above a sleeper does not wake it")
    u.remove_body(above)
    u.c[right.slot] = u.c[left.slot] + vec[D](1.001, 0)
    var knock = u.add_body(ball[D](0.2), vec[D](-3, 0.6), rot_identity[D](), MOTION_DYNAMIC, 0.5)
    u.gravity_scale[knock.slot] = 0
    u.set_velocity(knock, vec[D](6, 0), BT[D](0))
    var t = 0
    while not u.awake[left.slot] and t < 60:
        u.step(DT)
        t += 1
    s.check(u.awake[left.slot] and u.awake[right.slot], tag + "a box put 1 mm from another sleeper wakes in the same tick as that one")


def check_carried[D: Int](mut s: Suite, tag: String) raises:
    # 8. a box with a sensor around it, beside a static post
    var w = World[D](vec[D](0, -10))
    w.events_on = True
    _ = w.add_body(box[D](20, 0.5, 5), vec[D](0, -0.5), rot_identity[D](), MOTION_STATIC)
    var post = w.add_body(box[D](0.2, 0.5, 0.2), vec[D](1.2, 0.5), rot_identity[D](), MOTION_STATIC)
    var crate = w.add_body(box[D](0.5, 0.5, 0.5), vec[D](0, 0.5), rot_identity[D](), MOTION_DYNAMIC)
    var zone = w.add_body(box[D](1.5, 0.4, 1.5), vec[D](0, 0.5), rot_identity[D](), MOTION_DYNAMIC)
    w.set_sensor(zone, True)
    _ = w.add_joint(crate, zone, JointDef[D].weld(vec[D](0, 0.5)))
    w.step(DT)
    var wrong = 0
    var slept = 0
    var woke = 0
    for t in range(240):
        if t == 120:
            var hit = w.add_body(ball[D](0.2), vec[D](-3, 0.5), rot_identity[D](), MOTION_DYNAMIC, 0.5)
            w.gravity_scale[hit.slot] = 0
            w.set_velocity(hit, vec[D](6, 0), BT[D](0))
        var was = w.awake[zone.slot]
        w.step(DT)
        slept += Int(was and not w.awake[zone.slot])
        woke += Int(w.awake[zone.slot] and not was)
        var seen = 0
        for k in range(len(w.events)):
            var e = w.events[k]
            if min(e.a, e.b) == post.slot and max(e.a, e.b) == zone.slot:
                seen += 1 if e.kind == EV_STAY else 100
        wrong += Int(seen != 1)
    s.check(slept >= 1 and woke == 1, tag + "a carried sensor falls asleep and is woken by a hit on the box")
    s.eqi(wrong, 0, tag + "and reports the post beside it once in every tick")


def check_storm[D: Int](mut s: Suite, tag: String) raises:
    # 7. a plate comes down on 1,000 sleepers at once
    var w = World[D](vec[D](0, -10))
    var side = 1000 if D == 2 else 32
    var span = Real(side) * 0.6 + 2
    _ = w.add_body(box[D](span, 0.5, span), vec[D](0, -0.5), rot_identity[D](), MOTION_STATIC)
    for i in range(1000):
        _ = w.add_body(box[D](0.5, 0.5, 0.5), vec[D](Real(i % side) * 1.2 - span + 2, 0.5, Real(i // side) * 1.2 - span + 2), rot_identity[D](), MOTION_DYNAMIC)
    s.eqi(settle(w, 300), 0, tag + "1,000 boxes sleep, each an island")
    var plate = w.add_body(box[D](span, 0.1, span), vec[D](0, 1.2), rot_identity[D](), MOTION_KINEMATIC)
    w.set_velocity(plate, vec[D](0, -1), BT[D](0))
    var woke = List[Int]()
    var last = 0
    for _ in range(12):
        w.step(DT)
        if w.awake_count() != last:
            woke.append(w.awake_count() - last)
            last = w.awake_count()
    s.eqi(len(woke), 1, tag + "they wake in one tick")
    s.eqi(last, 1000, tag + "all of them")
    var once = len(w.order) == 1001
    for k in range(1, len(w.order)):
        var a = w.order[k - 1]
        var b = w.order[k]
        once = once and a != b and (w.lo[a][0] < w.lo[b][0] or (w.lo[a][0] == w.lo[b][0] and a < b))
    s.check(once, tag + "each is in the sweep once and in order")


def main() raises:
    var s = Suite("dim_rest")
    check_counts[2](s, "2D: ")
    check_counts[3](s, "3D: ")
    check_rooms[2](s, "2D: ")
    check_rooms[3](s, "3D: ")
    check_moves[2](s, "2D: ")
    check_moves[3](s, "3D: ")
    check_nan[2](s, "2D: ")
    check_nan[3](s, "3D: ")
    check_nan_mixed(s)
    check_islands[2](s, "2D: ")
    check_islands[3](s, "3D: ")
    check_carried[2](s, "2D: ")
    check_carried[3](s, "3D: ")
    check_storm[2](s, "2D: ")
    check_storm[3](s, "3D: ")
    s.finish()
