# tier: integration
"""What wakes a sleeping body, and what it reports while it sleeps (ROADMAP
17.103, 17.107 step 3): `World[D]` with D = 2 and D = 3. dt = 1/60, gravity
10 m/s^2.

  1. A kinematic body at velocity 0 is a static body. One hall with static
     bodies and one with still kinematic bodies in their place (floor, walls,
     shelves, a one-way plate, the wall a chain hangs from) have the same hash
     and the same events in each of 420 ticks, with bodies at 60 m/s, rebound,
     and shelves moved, turned, removed and replaced. In at most 8 of 40
     such halls 7 or more of 54 bodies are awake although slow 13 s later (up
     to 31 while bodies side by side woke each other).
  2. A tower on a still platform sleeps within 2 s. All of it wakes in the
     tick the platform starts, rides along, and sleeps again after the stop.
     On a platform that moves at 0.1 mm/s or turns at 0.1 mrad/s it does not.
  3. The support of two sleeping boxes is removed, moved or turned: static,
     still kinematic, a tile, a sleeping body; long asleep, and before the
     step after the one they fell asleep in. Both wake in the next step and
     come down on the floor, 0.5 and 1.5 m high within 1 cm. What did not
     touch the support sleeps on, also inside the bounds of a tilted beam.
  4. A static body put into a sleeping box, or moved into it, pushes it out.
     A box that hangs from a static body follows it when that is moved.
  5. The pose or the velocity of a sleeping body written from outside: the
     whole island wakes, once. A NaN is put back.
  6. Gravity changed: everything wakes and falls the new way.
  7. Asleep, every contact of a tower of three reports the weight above it
     within 1 %, the same number as in its last live step, in events and in
     `net_contact_force`, whatever the length of the step; so does a joint.
     The same for entities of a `MixedWorld`. Contacts that ended while
     `events_on` was off do not come back.
  8. Boxes side by side, 0 to 20 mm apart, that come to rest one after the
     other: all sleep within 2 s of the last one and none wakes again. A box
     beside a wall that slides past it 1 mm away stays awake until the wall
     stops; it does not sleep and wake in turns.
"""

from std.math import isfinite, nan
from geometry.trig import cos, sin
from geometry.vec import Real, Vec2, Vec3
from geometry.quat import Quat
from diag.counters import NAN_QUARANTINED
from harness.runner import Suite
from scheduler.rng import Pcg32
from physics2d.shape2d import Poly2, Rot2
from physics2d.tile2d import TileGrid2, Tile
from collision.contact_events import ContactPhase
from physics2d.dim_joint import JointDef
from physics2d.dim_math import vlen
from physics2d.dim_mixed import MixedWorld
from physics2d.dim_world import World, Shape3, BodyId, VT, BT, RotT, ShapeT, rot_identity
from physics2d.motion import Motion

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


def crate[D: Int](mut w: World[D], x: Real, y: Real, half: Real = 0.5) raises -> BodyId:
    return w.add_body(box[D](half, half, half), vec[D](x, y), rot_identity[D](), Motion.dynamic)


def settle[D: Int](mut w: World[D], limit: Int) -> Int:
    """Steps until every body sleeps; returns how many are left awake."""
    var t = 0
    while w.awake_count() > 0 and t < limit:
        w.step(DT)
        t += 1
    return w.awake_count()


def events_hash[D: Int](w: World[D]) -> UInt64:
    var h: UInt64 = 1469598103934665603
    for i in range(len(w.events)):
        var e = w.events[i]
        for x in [UInt64(e.kind.code()), UInt64(e.a + 2), UInt64(e.b + 2), UInt64(e.feat), UInt64(Int(e.impulse * 65536))]:
            h = (h ^ x) * 1099511628211
    return h


struct Hall[D: Int](Movable):
    """Case 1. Halls of one seed do the same things; what does not move is
    static or a still kinematic body."""

    var w: World[Self.D]
    var rng: Pcg32
    var still: Motion
    var shelves: List[BodyId]
    var loose: List[BodyId]
    var t: Int

    def __init__(out self, seed: Int, still: Motion) raises:
        self.w = World[Self.D](vec[Self.D](0, -10))
        self.w.events_on = True
        self.rng = Pcg32.seeded(UInt64(seed))
        self.still = still
        self.shelves = List[BodyId]()
        self.loose = List[BodyId]()
        self.t = 0
        _ = self.w.add_body(box[Self.D](16, 1, 7), vec[Self.D](0, -1), rot_identity[Self.D](), still)
        var wall = self.w.add_body(box[Self.D](1, 12, 7), vec[Self.D](-16, 10), rot_identity[Self.D](), still)
        _ = self.w.add_body(box[Self.D](1, 12, 7), vec[Self.D](16, 10), rot_identity[Self.D](), still)
        comptime if Self.D == 3:
            _ = self.w.add_body(box[Self.D](16, 12, 1), vec[Self.D](0, 10, -7), rot_identity[Self.D](), still)
            _ = self.w.add_body(box[Self.D](16, 12, 1), vec[Self.D](0, 10, 7), rot_identity[Self.D](), still)
        for _ in range(20):
            self.shelves.append(self.w.add_body(self.some_shape(0.8), self.place(3, 8), turn[Self.D](self.r() * 3), still))
        var plate = self.w.add_body(box[Self.D](3, 0.2, 3), vec[Self.D](8, 2.5), rot_identity[Self.D](), still)
        self.w.one_way[plate.slot] = True
        # a zone clear of everything that does not move: a static sensor sees
        # still kinematic bodies and no static ones
        var zone = self.w.add_body(box[Self.D](3, 0.4, 3), vec[Self.D](-6, 1), rot_identity[Self.D](), Motion.static)
        self.w.set_sensor(zone, True)
        var up = wall
        for k in range(4):
            var link = self.w.add_body(box[Self.D](0.35, 0.1, 0.1), vec[Self.D](-14.5 + Real(k) * 0.8, 11), rot_identity[Self.D](), Motion.dynamic, 20)
            _ = self.w.add_joint(up, link, JointDef[Self.D].hinge(vec[Self.D](-14.9 + Real(k) * 0.8, 11)))
            up = link
        comptime if Self.D == 2:
            var g = TileGrid2(Vec2(1, 9), 1, 6, 1)
            for x in range(6):
                g.set(x, 0, Tile.solid if x % 3 != 0 else Tile.one_way)
            self.w.set_tiles(g^)
        for k in range(50):
            var id = self.w.add_body(self.some_shape(0.5), self.place(9, 16), turn[Self.D](self.r() * 3), Motion.dynamic, 0.5 + self.r() * 5)
            if k % 4 == 0:
                self.w.restitution[id.slot] = 0.7
            if k % 8 == 1:
                # fast enough for the sweep; a local first: `r` takes all of self
                var push = vec[Self.D](self.r() * 120 - 60, Real(-60) if Self.D == 2 else Real(-200))
                self.w.v[id.slot] = push
            self.loose.append(id)

    def r(mut self) -> Real:
        return Real(self.rng.next_f32())

    def place(mut self, low: Real, high: Real) -> VT[Self.D]:
        var x = self.r() * 26 - 13
        var y = low + self.r() * (high - low)
        return vec[Self.D](x, y, self.r() * 10 - 5)

    def some_shape(mut self, big: Real) -> ShapeT[Self.D]:
        var a = 0.15 + self.r() * (big - 0.15)
        var b = 0.15 + self.r() * (big - 0.15)
        return ball[Self.D](a) if self.rng.next_u32() % 3 == 0 else box[Self.D](a, b, a)

    def act(mut self) raises:
        var k = Int(self.rng.next_u32() % 5)
        var si = Int(self.rng.next_u32()) % len(self.shelves)
        var shelf = self.shelves[si]
        var body = self.loose[Int(self.rng.next_u32()) % len(self.loose)]
        if k == 0:
            var to = self.place(3, 8)
            self.w.c[shelf.slot] = to
        elif k == 1:
            var way = turn[Self.D](self.r() * 3)
            self.w.q[shelf.slot] = way
        elif k == 2:
            self.w.remove_body(shelf)
            var put = self.w.add_body(self.some_shape(0.8), self.place(3, 8), turn[Self.D](self.r() * 3), self.still)
            self.shelves[si] = put
        elif k == 3:
            self.w.set_velocity(body, vec[Self.D](self.r() * 80 - 40, self.r() * 30, self.r() * 10 - 5), spin[Self.D](self.r() * 20 - 10))
        else:
            var to = self.place(9, 12)
            self.w.c[body.slot] = to

    def step(mut self) raises:
        if self.t < 150 and self.t % 5 == 0:
            self.act()
        self.w.step(DT)
        self.t += 1


def idle_after[D: Int](seed: Int) raises -> Int:
    """How many bodies of a hall are awake although slow 13 s after the last
    push?"""
    var a = Hall[D](seed, Motion.static)
    for _ in range(420):
        a.step()
    for _ in range(780):
        a.w.step(DT)
    var idle = 0
    for i in range(len(a.w.alive)):
        idle += Int(a.w.alive[i] and a.w.motion[i] == Motion.dynamic and a.w.awake[i] and a.w.sleep_time[i] > 0)
    return idle


def check_same[D: Int](mut s: Suite, tag: String) raises:
    # 1. static against still kinematic
    var stopped = 0
    for seed in range(1, 4):
        var a = Hall[D](seed, Motion.static)
        var b = Hall[D](seed, Motion.kinematic)
        var hash_at = -1
        var events_at = -1
        var awake_at = -1
        for t in range(420):
            a.step()
            b.step()
            if hash_at < 0 and a.w.hash() != b.w.hash():
                hash_at = t
            if events_at < 0 and events_hash(a.w) != events_hash(b.w):
                events_at = t
            if awake_at < 0 and a.w.awake_count() != b.w.awake_count():
                awake_at = t
        var name = tag + "hall " + String(seed) + ", static against still kinematic: first tick that differs in "
        s.eqi(hash_at, -1, name + "hash")
        s.eqi(events_at, -1, name + "events")
        s.eqi(awake_at, -1, name + "bodies awake")
        stopped += a.w.sweep_hits
    s.check(stopped > 0, tag + "halls: fast bodies were stopped at the end of a tick " + String(stopped) + " times")
    # left alone, only what moves is awake: balls that roll, and what they
    # touch. One hall alone is chance: of 150, 9 to 12 are not quiet.
    var loud = 0
    for seed in range(1, 41):
        loud += Int(idle_after[D](seed) >= 7)
    s.check(loud <= 8, tag + "13 s later 7 or more of 54 bodies are awake although slow in " + String(loud) + " of 40 halls")


def check_platform[D: Int](mut s: Suite, tag: String) raises:
    # 2. a tower of five on a platform
    for turning in range(2):
        var how = tag + ("turning" if turning == 1 else "sliding") + " platform: "
        var w = World[D](vec[D](0, -10))
        _ = w.add_body(box[D](20, 0.5, 5), vec[D](0, -0.5), rot_identity[D](), Motion.static)
        var lift = w.add_body(box[D](1.5, 0.2, 1.5), vec[D](0, 2.8), rot_identity[D](), Motion.kinematic)
        var ids = List[BodyId]()
        for k in range(5):
            ids.append(crate(w, 0, 3.5 + Real(k)))
        s.eqi(settle(w, 120), 0, how + "a tower on it sleeps within 2 s")
        for _ in range(60):
            w.step(DT)
        # slower than any threshold, and still not at rest
        var slides = Real(1 - turning)
        var turns = Real(turning)
        w.v[lift.slot] = vec[D](1e-4 * slides, 0)
        w.w[lift.slot] = spin[D](1e-4 * turns)
        w.step(DT)
        s.eqi(w.awake_count(), 5, how + "all five wake in the tick it starts")
        var least = 5
        for _ in range(300):
            w.step(DT)
            least = min(least, w.awake_count())
        s.eqi(least, 5, how + "at 1e-4 a second they never sleep")
        w.v[lift.slot] = vec[D](0, 0)
        w.w[lift.slot] = BT[D](0)
        s.eqi(settle(w, 120), 0, how + "stopped: they sleep again within 2 s")
        # a ride of 1 m and back in 4 s, or a tenth of a turn and back
        var from_x = w.c[ids[4].slot][0] - w.c[lift.slot][0]
        for t in range(240):
            var rate = 0.5 * sin(Real(t) * DT * 1.5707964)
            w.v[lift.slot] = vec[D](rate * slides, 0)
            w.w[lift.slot] = spin[D](rate * turns * 0.2)
            w.step(DT)
            if t == 0:
                # at sin(0) = 0 nothing moves yet
                s.eqi(w.awake_count(), 0, how + "a speed of exactly 0 wakes nobody")
        w.v[lift.slot] = vec[D](0, 0)
        w.w[lift.slot] = BT[D](0)
        var off = abs(w.c[ids[4].slot][0] - w.c[lift.slot][0] - from_x)
        s.check(off < 0.05 and w.c[ids[4].slot][1] > 7.4, how + "the tower rode along, its top moved " + String(off) + " m over it")
        s.eqi(settle(w, 180), 0, how + "and sleeps after the ride")


struct Drop[D: Int](Movable):
    """Case 3: two boxes, one on the other, asleep on a support whose top is
    at y = 2, and bodies that sleep without touching it."""

    var w: World[Self.D]
    var support: BodyId
    var ids: List[BodyId]
    var others: List[BodyId]

    def __init__(out self, kind: Int) raises:
        """`kind`: 0 a static plank, 1 a still kinematic one, 2 a sleeping
        body, 3 tiles."""
        self.w = World[Self.D](vec[Self.D](0, -10))
        self.support = BodyId(-1, 0)
        self.ids = List[BodyId]()
        self.others = List[BodyId]()
        _ = self.w.add_body(box[Self.D](30, 0.5, 5), vec[Self.D](0, -0.5), rot_identity[Self.D](), Motion.static)
        if kind == 2:
            self.support = self.w.add_body(box[Self.D](1, 1, 1), vec[Self.D](1.5, 1), rot_identity[Self.D](), Motion.dynamic)
        elif kind < 2:
            self.support = self.w.add_body(
                box[Self.D](2, 0.1, 2), vec[Self.D](0, 1.9), rot_identity[Self.D](), Motion.static if kind == 0 else Motion.kinematic
            )
        self.ids.append(crate(self.w, 1.5, 2.5))
        self.ids.append(crate(self.w, 1.5, 3.5))
        # on a post of its own, 10 cm from the plank and 20 cm from the boxes
        _ = self.w.add_body(box[Self.D](0.5, 1, 0.5), vec[Self.D](2.6, 1), rot_identity[Self.D](), Motion.static)
        self.others.append(crate(self.w, 2.6, 2.4, 0.4))
        # on the floor, far away
        self.others.append(crate(self.w, -12, 0.5))


def settled_drop[D: Int](mut s: Suite, kind: Int, just: Bool, label: String) raises -> Drop[D]:
    var d = Drop[D](kind)
    comptime if D == 2:
        if kind == 3:
            var g = TileGrid2(Vec2(0, 1), 1, 2, 1)
            g.set(1, 0, Tile.solid)
            d.w.set_tiles(g^)
    s.eqi(settle(d.w, 240), 0, label + ": everything sleeps before")
    for _ in range(0 if just else 90):
        d.w.step(DT)
    return d^


def check_drop[D: Int](mut s: Suite, mut d: Drop[D], label: String) raises:
    """The support has just gone."""
    d.w.step(DT)
    s.check(d.w.awake[d.ids[0].slot] and d.w.awake[d.ids[1].slot], label + ": both boxes wake in the next step")
    var disturbed = 0
    for _ in range(240):
        for k in range(len(d.others)):
            disturbed += Int(d.w.awake[d.others[k].slot])
        d.w.step(DT)
    var y0 = d.w.c[d.ids[0].slot][1]
    var y1 = d.w.c[d.ids[1].slot][1]
    s.check(abs(y0 - 0.5) < 0.01 and abs(y1 - 1.5) < 0.01, label + ": they land on the floor, y = " + String(y0) + " and " + String(y1))
    s.eqi(d.w.awake_count(), 0, label + ": and sleep there")
    s.eqi(disturbed, 0, label + ": what did not touch it sleeps on")


def check_support[D: Int](mut s: Suite, tag: String) raises:
    # 3. the support goes
    var names = ["static plank", "still kinematic plank", "sleeping body", "tile"]
    for kind in range(4 if D == 2 else 3):
        for just in range(2):
            var label = tag + names[kind] + (" removed before the next step" if just == 1 else " removed")
            var d = settled_drop[D](s, kind, just == 1, label)
            if kind < 3:
                d.w.remove_body(d.support)
            else:
                comptime if D == 2:
                    d.w.set_tile(1, 0, Tile.empty)
            check_drop(s, d, label)
            if kind >= 2:
                continue
            label = tag + names[kind] + (" moved before the next step" if just == 1 else " moved")
            d = settled_drop[D](s, kind, just == 1, label)
            d.w.c[d.support.slot] = vec[D](-20, 5)
            check_drop(s, d, label)
            label = tag + names[kind] + (" turned before the next step" if just == 1 else " turned")
            d = settled_drop[D](s, kind, just == 1, label)
            d.w.q[d.support.slot] = turn[D](1.5707964)
            check_drop(s, d, label)
    # moved and set going in one step: it is not at rest any more, but it was
    var going = tag + "still kinematic plank moved and set going"
    var g = settled_drop[D](s, 1, False, going)
    g.w.c[g.support.slot] = vec[D](-20, 5)
    g.w.v[g.support.slot] = vec[D](0, 1)
    check_drop(s, g, going)
    # at NaN it holds nothing
    var lost = tag + "static plank at NaN"
    var n = settled_drop[D](s, 0, False, lost)
    n.w.c[n.support.slot] = VT[D](nan[DType.float32]())
    check_drop(s, n, lost)
    # a beam over the corner of a square of 4 m, a box asleep in the square
    var w = World[D](vec[D](0, -10))
    _ = w.add_body(box[D](30, 0.5, 5), vec[D](0, -0.5), rot_identity[D](), Motion.static)
    var beam = w.add_body(box[D](2.8, 0.1, 1), vec[D](0, 2.2), turn[D](0.7853982), Motion.static)
    var inside = crate(w, 1.3, 0.5)
    s.eqi(settle(w, 240), 0, tag + "a box under a tilted beam sleeps")
    w.c[beam.slot] = vec[D](0.05, 2.2)
    w.step(DT)
    s.check(not w.awake[inside.slot], tag + "the beam moves 5 cm: the box in its bounds, 60 cm from it, sleeps on")
    w.remove_body(beam)
    w.step(DT)
    s.check(not w.awake[inside.slot], tag + "the beam is removed: the box sleeps on")


def check_arrival[D: Int](mut s: Suite, tag: String) raises:
    # 4. a static body comes to where a box sleeps
    for how in range(3):
        var label = tag + ["a new static body", "a static body moved", "a kinematic body moved"][how] + " 10 cm into a sleeping box"
        var w = World[D](vec[D](0, -10))
        _ = w.add_body(box[D](30, 0.5, 5), vec[D](0, -0.5), rot_identity[D](), Motion.static)
        var block = w.add_body(box[D](0.5, 0.5, 0.5), vec[D](9, 4), rot_identity[D](), Motion.kinematic if how == 2 else Motion.static)
        var b = crate(w, 0, 0.5)
        s.eqi(settle(w, 240), 0, label + ": it sleeps before")
        for _ in range(30):
            w.step(DT)
        if how == 0:
            block = w.add_body(box[D](0.5, 0.5, 0.5), vec[D](-0.9, 0.5), rot_identity[D](), Motion.static)
        else:
            w.c[block.slot] = vec[D](-0.9, 0.5)
        w.step(DT)
        s.check(w.awake[b.slot], label + ": it wakes in the next step")
        for _ in range(180):
            w.step(DT)
        var gap = w.c[b.slot][0] - w.c[block.slot][0] - 1
        s.check(gap > -0.01, label + ": pushed out, " + String(gap) + " m between them")
    for how in range(2):
        var label = tag + "a box hangs from a " + ["static", "still kinematic"][how] + " body"
        var w = World[D](vec[D](0, -10))
        var hook = w.add_body(box[D](0.2, 0.2, 0.2), vec[D](0, 5), rot_identity[D](), Motion.kinematic if how == 1 else Motion.static)
        var bob = crate(w, 0, 3)
        w.ang_damp[bob.slot] = 2
        w.lin_damp[bob.slot] = 2
        _ = w.add_joint(hook, bob, JointDef[D].ball(vec[D](0, 5)))
        s.eqi(settle(w, 240), 0, label + " and sleeps")
        w.c[hook.slot] = vec[D](1, 5)
        w.step(DT)
        s.check(w.awake[bob.slot], label + ": wakes when that is moved")
        for _ in range(600):
            w.step(DT)
        s.check(abs(w.c[bob.slot][0] - 1) < 0.05, label + ": hangs under the new place, x = " + String(w.c[bob.slot][0]))


def check_written[D: Int](mut s: Suite, tag: String) raises:
    # 5. a sleeping body written to from outside
    for how in range(6):
        var what = ["place", "angle", "velocity", "spin", "NaN place", "NaN velocity"][how]
        var label = tag + what + " of the middle box written"
        var w = World[D](vec[D](0, -10))
        _ = w.add_body(box[D](30, 0.5, 5), vec[D](0, -0.5), rot_identity[D](), Motion.static)
        var ids = List[BodyId]()
        for k in range(3):
            ids.append(crate(w, 0, 0.5 + Real(k)))
        var other = crate(w, 4, 0.5)
        s.eqi(settle(w, 240), 0, label + ": the tower sleeps before")
        for _ in range(30):
            w.step(DT)
        var m = ids[1].slot
        if how == 0:
            w.c[m] = vec[D](-3, 4)
        elif how == 1:
            w.q[m] = turn[D](0.1)
        elif how == 2:
            w.v[m] = vec[D](2, 0)
        elif how == 3:
            w.w[m] = spin[D](1)
        elif how == 4:
            w.c[m] = VT[D](nan[DType.float32]())
        else:
            w.v[m] = VT[D](nan[DType.float32]())
        w.step(DT)
        s.eqi(w.awake_count(), 3, label + ": the tower wakes in the next step, and nothing else")
        s.eqi(settle(w, 600), 0, label + ": and sleeps again")
        s.check(not w.awake[other.slot] and isfinite(w.c[m][1]) and w.c[m][1] > 0.4, label + ": the box is at rest at y = " + String(w.c[m][1]))
        s.eqi(Int(w.counters.get(NAN_QUARANTINED)), 1 if how >= 4 else 0, label + ": put back once where it was NaN")
    # before the first step there is no earlier pose than the one it was added at
    var u = World[D](vec[D](0, -10))
    var fresh = crate(u, 3, 5)
    u.c[fresh.slot] = VT[D](nan[DType.float32]())
    u.step(DT)
    s.check(u.c[fresh.slot] == vec[D](3, 5), tag + "at NaN before the first step: put back where it was added")


def check_gravity[D: Int](mut s: Suite, tag: String) raises:
    # 6. gravity turns to the side
    var w = World[D](vec[D](0, -10))
    _ = w.add_body(box[D](30, 0.5, 5), vec[D](0, -0.5), rot_identity[D](), Motion.static)
    _ = w.add_body(box[D](0.5, 5, 5), vec[D](10, 5), rot_identity[D](), Motion.static)
    var a = crate(w, 0, 0.5)
    var b = crate(w, 4, 0.5)
    s.eqi(settle(w, 240), 0, tag + "two boxes sleep")
    w.gravity = vec[D](10, 0)
    w.step(DT)
    s.eqi(w.awake_count(), 2, tag + "gravity changed: both wake in the next step")
    s.eqi(settle(w, 600), 0, tag + "and sleep again")
    s.check(abs(w.c[b.slot][0] - 9) < 0.01 and abs(w.c[a.slot][0] - 8) < 0.01, tag + "against the wall, x = " + String(w.c[b.slot][0]) + " and " + String(w.c[a.slot][0]))


def push_y[D: Int](w: World[D], a: Int, b: Int) -> Real:
    """The upward force between two bodies in the last step's events; -1
    where they have no STAY."""
    for k in range(len(w.events)):
        var e = w.events[k]
        if e.kind == ContactPhase.stay and min(e.a, e.b) == a and max(e.a, e.b) == b:
            return e.force
    return -1


def check_forces[D: Int](mut s: Suite, tag: String) raises:
    # 7. what a sleeping tower weighs
    var w = World[D](vec[D](0, -10))
    w.events_on = True
    _ = w.add_body(box[D](30, 0.5, 5), vec[D](0, -0.5), rot_identity[D](), Motion.static)
    var ids = List[BodyId]()
    for k in range(3):
        ids.append(crate(w, 0, 0.5 + Real(k)))
    var hook = w.add_body(box[D](0.2, 0.2, 0.2), vec[D](6, 5), rot_identity[D](), Motion.static)
    var bob = crate(w, 6, 3)
    var rope = w.add_joint(hook, bob, JointDef[D].ball(vec[D](6, 5)))
    var live = [Real(0), 0, 0]
    var t = 0
    while w.awake_count() > 0 and t < 240:
        w.step(DT)
        t += 1
        for k in range(3):
            live[k] = push_y(w, k, k + 1)
    s.eqi(w.awake_count(), 0, tag + "a tower of three and a box on a joint sleep")
    var pull = w.joint_reaction(rope)[0][1]
    for step in range(3):
        # the first two are the steps after falling asleep
        w.step(DT)
        for k in range(3):
            var got = push_y(w, k, k + 1)
            s.check(got == live[k] and abs(got - Real(30 - 10 * k)) < 0.01 * Real(30 - 10 * k),
                tag + "asleep for " + String(step + 1) + " steps: contact " + String(k) + " holds " + String(got) + " N, as when last awake")
    s.eqi(w.awake_count(), 0, tag + "all of it still asleep")
    var worst: Real = 0
    var pull_off: Real = 0
    var impulse_off: Real = 0
    for k in range(40):
        var dt = [Real(1) / 120, Real(1) / 30, Real(1) / 60, Real(1) / 144][k % 4]
        w.step(dt)
        for m in range(3):
            worst = max(worst, abs(push_y(w, m, m + 1) - live[m]) / live[m])
        for q in range(len(w.events)):
            var e = w.events[q]
            impulse_off = max(impulse_off, abs(e.impulse - e.force * dt) / e.impulse)
        pull_off = max(pull_off, abs(w.joint_reaction(rope)[0][1] - pull) / abs(pull))
    s.check(worst < 1e-5, tag + "steps of 1/30 to 1/144 s: the forces change by " + String(worst) + " of their size")
    s.check(impulse_off < 1e-5, tag + "and impulse = force x step within " + String(impulse_off))
    s.check(pull_off < 1e-5, tag + "and the force of the sleeping joint by " + String(pull_off))
    var f = w.net_contact_force(ids[0])
    s.check(abs(f[1] - 10) < 0.1, tag + "net force of the contacts on the lowest box: " + String(f[1]) + " N, its own weight")
    s.check(len(w.contacts_of(ids[1])) == 2, tag + "the middle box has two contacts while it sleeps")
    # switched off, taken apart, switched on again
    w.events_on = False
    w.c[ids[2].slot] = vec[D](-6, 0.5)
    w.step(DT)
    s.eqi(settle(w, 240), 0, tag + "events off, the top box put on the floor: all sleep")
    w.events_on = True
    w.step(DT)
    s.check(push_y(w, 2, 3) == -1, tag + "events on again: the contact that ended meanwhile is not reported")


def check_forces_mixed(mut s: Suite) raises:
    # 7. the same of entities, a tower in 3D and one on the plane
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    w.events_on = True
    _ = w.add_3d(Shape3.box(5, 0.5, 5), Vec3(0, -0.5, 9, 0), Quat.identity(), Motion.static)
    _ = w.add_2d(Poly2.box(5, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static)
    var low3 = w.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 0.5, 9, 0), Quat.identity(), Motion.dynamic)
    var top3 = w.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 1.5, 9, 0), Quat.identity(), Motion.dynamic)
    var low2 = w.add_2d(Poly2.box(0.5, 0.5), Vec2(0, 0.5), Rot2.identity(), Motion.dynamic)
    var top2 = w.add_2d(Poly2.box(0.5, 0.5), Vec2(0, 1.5), Rot2.identity(), Motion.dynamic)
    var t = 0
    while w.w3.awake_count() + w.w2s[0].awake_count() > 0 and t < 240:
        w.step(DT)
        t += 1
    s.eqi(w.w3.awake_count() + w.w2s[0].awake_count(), 0, "mixed: a tower of two in 3D and one on the plane sleep")
    var worst: Real = 0
    var least = 100
    for k in range(20):
        w.step([DT, Real(1) / 120, Real(1) / 30][k % 3])
        for id in [low3, top3, low2, top2]:
            worst = max(worst, abs(w.net_contact_force(id)[1] - 10))
        var stay = 0
        for q in range(len(w.events)):
            stay += Int(w.events[q].kind == ContactPhase.stay)
        least = min(least, stay)
    s.check(worst < 0.1, "mixed: asleep, the contacts carry each box's weight of 10 N within " + String(worst))
    s.eqi(least, 4, "mixed: and every step reports the four of them")


def check_side[D: Int](mut s: Suite, tag: String) raises:
    # 8. side by side, touching without a push
    for gap in [Real(0), 0.002, 0.0049, 0.005, 0.0051, 0.006, 0.0099, 0.01, 0.0101, 0.02]:
        var w = World[D](vec[D](0, -10))
        _ = w.add_body(box[D](20, 0.5, 5), vec[D](0, -0.5), rot_identity[D](), Motion.static)
        for k in range(5):
            # dropped from different heights: they come to rest in turn
            _ = crate(w, Real(k) * (1 + gap), 0.5 + Real((k * 2) % 5) * 0.4)
        var last_fast = 0
        var asleep_at = -1
        var woken = 0
        var before = 5
        for t in range(480):
            w.step(DT)
            for k in range(1, 6):
                if vlen[D](w.v[k]) > 0.05:
                    last_fast = t
            var now = w.awake_count()
            if now == 0 and asleep_at < 0:
                asleep_at = t
            if now > before and t > last_fast:
                woken += 1  # and nothing moves
            before = now
        var name = tag + "boxes " + String(gap * 1000) + " mm apart: "
        s.check(asleep_at > last_fast and asleep_at - last_fast < 120, name + "all sleep, " + String(asleep_at - last_fast) + " steps after the last one moved")
        s.eqi(woken, 0, name + "steps in which one woke although none moved")
    # a wall slides past
    var w = World[D](vec[D](0, -10))
    _ = w.add_body(box[D](20, 0.5, 5), vec[D](0, -0.5), rot_identity[D](), Motion.static)
    var wall = w.add_body(box[D](0.5, 6, 2), vec[D](1.001, 1), rot_identity[D](), Motion.kinematic)
    var c = crate(w, 0, 0.5)
    w.set_velocity(wall, vec[D](0, 0.5), BT[D](0))
    var slept = 0
    for _ in range(300):
        w.step(DT)
        slept += Int(not w.awake[c.slot])
    s.eqi(slept, 0, tag + "a wall slides past 1 mm away: steps in which the box slept")
    w.set_velocity(wall, vec[D](0, 0), BT[D](0))
    s.eqi(settle(w, 60), 0, tag + "the wall stops: the box sleeps within 1 s")


def check[D: Int](mut s: Suite) raises:
    var tag = String(D) + "D "
    check_same[D](s, tag)
    check_platform[D](s, tag)
    check_support[D](s, tag)
    check_arrival[D](s, tag)
    check_written[D](s, tag)
    check_gravity[D](s, tag)
    check_forces[D](s, tag)
    check_side[D](s, tag)


def main() raises:
    var s = Suite("dim_sleep")
    check[2](s)
    check[3](s)
    check_forces_mixed(s)
    s.finish()
