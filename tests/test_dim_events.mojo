# tier: integration
"""Contact events and sensors of `World[D]` and `MixedWorld` (ROADMAP 17.107
step 3). dt = 1/60, gravity 10 m/s^2. Cases 1 to 6 run with D = 2 and D = 3.

  1. A ball that lands at 5 m/s: one BEGAN whose impulse is m v (1 + e) +
     m g dt, no second one while it rests, one ENDED with the peak when it is
     taken away.
  2. A tower of three: each STAY carries the weight above it, and the net
     force on the top box is its weight.
  3. Asleep: STAY with the impulse of the last step awake, no ENDED; a removed
     body ends its contacts, and a new body in its slot begins its own.
  4. A sensor reports a body that enters and leaves, once each, and the body
     moves bit for bit as without it; it obeys the collision mask, sees a
     sleeping body, and does not hold up a stack.
  5. A body that passes 5 cm away at 30 m/s reports nothing.
  6. 60 bodies for 5 s: every BEGAN is matched by an ENDED or still touching,
     no pair begins twice, and the hash is the same with events off.
  7. Tiles (2D): the grid is body -1 and `feat` the cell.
  8. 3D against 2D, through the plane and at its face: impulse, force and
     world coordinates, on a tilted plane too; sensors of either dimension;
     the collision mask holds between dimensions.
  9. Two entities that keep touching while both are lowered: STAY, not ENDED
     and BEGAN. A sensor in the way refuses neither lowering nor raising.
 10. 300 boards that turn past the rim of a free plate 1 cm thick: their
     contact is found again in every substep, with other points and another
     normal (#481). The pushes of each tick, by the events, are the change of
     momentum of the board.
 11. The same for 300 boards that turn on a 2D plate that moves, and on tiles
     (#419).
"""

from std.math import sqrt
from harness.runner import Suite
from geometry.vec import Real, Vec2, Vec3, dot
from geometry.quat import Quat
from collision.contact_events import ContactEvent, ContactPhase
from scheduler.rng import Pcg32
from physics2d.shape2d import Poly2, Rot2
from physics2d.tile2d import TileGrid2, Tile
from physics2d.dim_world import World, Shape3, BodyId, VT, BT, ShapeT, rot_identity, shape_place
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


def with_floor[D: Int]() raises -> World[D]:
    var w = World[D](vec[D](0, -10))
    w.events_on = True
    _ = w.add_body(box[D](100, 0.5), vec[D](0, -0.5), rot_identity[D](), Motion.static)
    return w^


def add[D: Int](mut w: World[D], s: ShapeT[D], x: Real, y: Real, motion: Motion = Motion.dynamic) raises -> BodyId:
    return w.add_body(s, vec[D](x, y), rot_identity[D](), motion)


def count(ev: List[ContactEvent], kind: ContactPhase, a: Int = -9, b: Int = -9) -> Int:
    var n = 0
    for i in range(len(ev)):
        if ev[i].kind == kind and (a == -9 or (ev[i].a == a and ev[i].b == b)):
            n += 1
    return n


def landing[D: Int](mut s: Suite, d: String, e: Real) raises:
    var w = with_floor[D]()
    var b = add(w, ball[D](0.25), 0, 0.25 + 0.5)
    w.restitution[b.slot] = e
    w.gravity_scale[b.slot] = 0
    w.can_sleep[b.slot] = False
    w.set_velocity(b, vec[D](0, -5), BT[D](0))
    var began = 0
    var ended = 0
    var hit: Real = 0
    var speed: Real = 0
    var up: Real = 0
    var peak: Real = 0
    for t in range(90):
        if t == 60:
            w.c[b.slot] = vec[D](0, 50)
        w.step(DT)
        for i in range(len(w.events)):
            var ev = w.events[i]
            if ev.kind == ContactPhase.began:
                began += 1
                hit = ev.impulse
                speed = ev.approach
                up = ev.normal[1]
            elif ev.kind == ContactPhase.ended:
                ended += 1
                peak = ev.peak
    var want = w.mass[b.slot] * 5 * (1 + e)
    s.check(began == 1 and ended == 1, d + "a ball that lands: " + String(began) + " began, " + String(ended) + " ended")
    s.check(abs(hit - want) < 0.01 * want, d + "restitution " + String(e) + ": impulse " + String(hit) + ", want " + String(want))
    s.check(abs(speed - 5) < 1e-3 and up == 1, d + "approach " + String(speed) + " m/s, the normal points from the floor to the ball")
    s.check(peak >= hit, d + "ENDED carries the peak, " + String(peak))


def both[D: Int](mut s: Suite) raises:
    var d = String(D) + "D "
    # 1.
    landing[D](s, d, 0)
    landing[D](s, d, 0.5)

    # 2.
    var w = with_floor[D]()
    for i in range(3):
        var id = add(w, box[D](0.5, 0.5), 0, 0.5 + Real(i))
        w.can_sleep[id.slot] = False
    for _ in range(300):
        w.step(DT)
    var mg = w.mass[1] * 10
    s.check(count(w.events, ContactPhase.stay) == 3 and len(w.events) == 3, d + "a tower of three: three STAY a tick")
    for i in range(len(w.events)):
        var ev = w.events[i]
        var want = Real(3 - ev.a) * mg
        s.check(abs(ev.force - want) < 0.01 * want, d + "force between " + String(ev.a) + " and " + String(ev.b) + ": " + String(ev.force) + ", want " + String(want))
    var net = w.net_contact_force(BodyId(3, w.gen[3]))
    s.check(abs(net[1] - mg) < 0.01 * mg and abs(net[0]) < 0.01 * mg, d + "net contact force on the top box " + String(net[1]) + ", its weight " + String(mg))
    s.eqi(len(w.contacts_of(BodyId(2, w.gen[2]))), 2, d + "the middle box touches two bodies")

    # 3.
    for i in range(1, 4):
        w.can_sleep[i] = True
    var ended = 0
    var began = 0
    var live = List[Real](length=3, fill=0)  # of the last step awake
    for _ in range(180):
        var awake = w.awake_count() > 0
        w.step(DT)
        ended += count(w.events, ContactPhase.ended)
        began += count(w.events, ContactPhase.began)
        if awake and len(w.events) == 3:
            for i in range(3):
                live[i] = w.events[i].impulse
    s.check(w.awake_count() == 0 and ended == 0 and began == 0, d + "the tower falls asleep without an ENDED or BEGAN")
    var kept = count(w.events, ContactPhase.stay) == 3
    for i in range(3):
        kept = kept and w.events[i].impulse == live[i] and live[i] > 0
    s.check(kept, d + "asleep: three STAY with the impulses of the last step awake")
    w._wake(1)
    w.step(DT)
    s.check(count(w.events, ContactPhase.stay) == 3 and len(w.events) == 3 and w.events[0].impulse > 0, d + "woken: STAY with impulse again")
    w.remove_body(BodyId(3, w.gen[3]))
    var fresh = add(w, box[D](0.5, 0.5), 0, 2.5)
    w.step(DT)
    s.check(fresh.slot == 3 and count(w.events, ContactPhase.ended, 2, 3) == 1, d + "a removed body ends its contact")
    var again = count(w.events, ContactPhase.began, 2, 3)
    for _ in range(10):
        w.step(DT)
        again += count(w.events, ContactPhase.began, 2, 3)
    s.eqi(again, 1, d + "a new body in its slot begins its own")

    # 4.
    var with_zone = with_floor[D]()
    var without = with_floor[D]()
    var zone = add(with_zone, box[D](1, 0.5), 0, 3, Motion.static)
    with_zone.set_sensor(zone, True)
    _ = add(without, box[D](1, 0.5), 50, 30, Motion.static)
    var p = add(with_zone, box[D](0.25, 0.25), 0.1, 6)
    var q = add(without, box[D](0.25, 0.25), 0.1, 6)
    var enter = 0
    var leave = 0
    var pushed: Real = 0
    var same = True
    for _ in range(200):
        with_zone.step(DT)
        without.step(DT)
        enter += count(with_zone.events, ContactPhase.began, zone.slot, p.slot)
        leave += count(with_zone.events, ContactPhase.ended, zone.slot, p.slot)
        for i in range(len(with_zone.events)):
            if with_zone.events[i].a == zone.slot:
                pushed = max(pushed, with_zone.events[i].impulse)
        for k in range(D):
            same = same and with_zone.c[p.slot][k] == without.c[q.slot][k]
    s.check(enter == 1 and leave == 1 and pushed == 0, d + "a sensor zone: entered " + String(enter) + ", left " + String(leave) + " times, impulse " + String(pushed))
    s.check(same, d + "the body moves bit for bit as without the zone")
    var low = add(with_zone, box[D](5, 0.5), 0, 0.5, Motion.static)
    with_zone.set_sensor(low, True)
    var seen = 0
    for _ in range(120):
        with_zone.step(DT)
        seen += count(with_zone.events, ContactPhase.began, p.slot, low.slot)
    s.check(seen == 1 and not with_zone.awake[p.slot] and count(with_zone.events, ContactPhase.stay, p.slot, low.slot) == 1, d + "a zone put over a sleeping body reports it and lets it sleep")
    with_zone.mask[low.slot] = 0
    with_zone.step(DT)
    s.eqi(count(with_zone.events, ContactPhase.ended, p.slot, low.slot), 1, d + "a mask of 0 ends it")
    s.check(not with_zone.overlaps(box_at[D](0, 3)), d + "a sensor does not occupy its place")

    # 5.
    var air = World[D](vec[D](0, 0))
    air.events_on = True
    _ = add(air, ball[D](0.5), 0, 0, Motion.static)
    var pass_by = add(air, ball[D](0.5), -10, 1.05)
    air.set_velocity(pass_by, vec[D](30, 0), BT[D](0))
    var any = 0
    for _ in range(60):
        air.step(DT)
        any += len(air.events)
    s.check(any == 0 and air.v[pass_by.slot][1] == 0, d + "a body that passes 5 cm away reports nothing, " + String(any))

    # 6.
    var on = with_floor[D]()
    var off = with_floor[D]()
    off.events_on = False
    for i in range(60):
        var sh = ball[D](0.3) if i % 3 == 0 else box[D](0.3, 0.2)
        var x = Real(i % 8) * 0.7 - 2.5 + Real(i % 5) * 0.03
        var y = Real(0.5) + Real(i // 8) * 0.8
        _ = add(on, sh, x, y)
        _ = add(off, sh, x, y)
    var open = Dict[Int, Int]()
    var bad = 0
    var total = 0
    for _ in range(300):
        on.step(DT)
        off.step(DT)
        for i in range(len(on.events)):
            var ev = on.events[i]
            var key = ev.a * 1000 + ev.b
            var have = open.get(key, 0)
            if (ev.kind == ContactPhase.began) == (have == 1):
                bad += 1
            open[key] = 0 if ev.kind == ContactPhase.ended else 1
            total += 1 if ev.kind == ContactPhase.began else 0
    s.check(bad == 0 and total > 60, d + "60 bodies: " + String(total) + " contacts began, none out of order")
    s.check(on.hash() == off.hash() and len(off.events) == 0, d + "the same hash with events off")


def box_at[D: Int](x: Real, y: Real) -> ShapeT[D]:
    comptime if D == 2:
        return rebind[ShapeT[D]](shape_place[2](Poly2.box(0.2, 0.2), Vec2(x, y), Rot2.identity()))
    else:
        return rebind[ShapeT[D]](shape_place[3](Shape3.box(0.2, 0.2, 0.2), Vec3(x, y, 0, 0), Quat.identity()))


def tiles(mut s: Suite) raises:
    # 7.
    var w = World[2](Vec2(0, -10))
    w.events_on = True
    var g = TileGrid2(Vec2(-4, -2), Real(1), 8, 2)
    for x in range(8):
        g.set(x, 1, Tile.solid)
    w.set_tiles(g^)
    var b = add(w, box[2](0.25, 0.25), 0.5, 1)
    var began = 0
    var cell = -1
    for _ in range(120):
        w.step(DT)
        for i in range(len(w.events)):
            if w.events[i].kind == ContactPhase.began:
                began += 1
                cell = w.events[i].feat
                s.check(w.events[i].a == -1 and w.events[i].b == b.slot, "the tile grid is body -1")
    s.check(began == 1 and cell == 8 + 4, "one BEGAN with the cell " + String(cell))


def across(mut s: Suite) raises:
    # 8.
    for face in range(2):
        for tilt in range(2):
            var name = (String("face") if face == 1 else String("section")) + (String(", tilted plane") if tilt == 1 else String(""))
            var c = Real(0.6) if tilt == 1 else Real(1)
            var k = Real(0.8) if tilt == 1 else Real(0)
            var u = Vec3(c, k, 0, 0)
            var v = Vec3(-k, c, 0, 0)
            var n = Vec3(0, 0, 1, 0)
            var up = n if face == 1 else v
            var w = MixedWorld(up * Real(-10))
            w.events_on = True
            var pl = w.add_plane(Plane3.from_view(Vec3(1, 2, 3, 0), u, v))
            var o = w.planes[pl].origin
            var f = w.add_2d(Poly2.box(50, 50 if face == 1 else Real(0.5)), Vec2(0, 0 if face == 1 else Real(-0.5)), Rot2.identity(), Motion.static, plane=pl)
            var e = w.add_3d(Shape3.sphere(0.5), o + up * Real(1), Quat.identity(), Motion.dynamic)
            w.w3.gravity_scale[0] = 0
            w.w3.set_velocity(w.body(e), up * Real(-5), Vec3(0, 0, 0, 0))
            var began = 0
            var hit = ContactEvent(0, 0, 0, .began)
            var m = w.w3.mass[0]
            for _ in range(30):
                w.step(DT)
                for i in range(len(w.events)):
                    if w.events[i].kind == ContactPhase.began:
                        began += 1
                        hit = w.events[i]
            s.check(began == 1 and hit.a == f.index and hit.b == e.index, name + ": a 3D ball lands on a 2D entity, " + String(began) + " BEGAN between the two entities")
            s.check(abs(hit.impulse - 5 * m) < 0.01 * 5 * m and abs(hit.approach - 5) < 1e-3, name + ": impulse " + String(hit.impulse) + ", want " + String(5 * m))
            var off = hit.point - o
            s.check(dot(hit.normal, up) > 0.999 and dot(off, off) < 0.02, name + ": normal and point in world coordinates")
            w.w3.gravity_scale[0] = 1
            w.w3.can_sleep[0] = False
            for _ in range(90):
                w.step(DT)
            var net = w.net_contact_force(e)
            s.check(abs(dot(net, up) - 10 * m) < 0.02 * 10 * m, name + ": resting, net force " + String(dot(net, up)) + ", weight " + String(10 * m))

            # masks between dimensions
            var x = MixedWorld(up * Real(-10))
            x.events_on = True
            var xp = x.add_plane(Plane3.from_view(Vec3(1, 2, 3, 0), u, v))
            _ = x.add_2d(Poly2.box(50, 50 if face == 1 else Real(0.5)), Vec2(0, 0 if face == 1 else Real(-0.5)), Rot2.identity(), Motion.static, plane=xp)
            var xe = x.add_3d(Shape3.sphere(0.5), o + up * Real(0.6), Quat.identity(), Motion.dynamic)
            x.w3.mask[x.body(xe).slot] = 0
            for _ in range(60):
                x.step(DT)
            s.check(dot(x.w3.c[0] - o, up) < -3 and len(x.events) == 0, name + ": with mask 0 a 3D body falls through the 2D entity")

    # sensors of either dimension
    for kind in range(2):
        var name = String("a 2D sensor and a 3D body") if kind == 0 else String("a 3D sensor and a 2D body")
        var w = MixedWorld(Vec3(0, -10, 0, 0))
        w.events_on = True
        var zone = w.add_2d(Poly2.box(1, 0.5), Vec2(0, 0), Rot2.identity(), Motion.static) if kind == 0 else w.add_3d(Shape3.box(1, 0.5, 1), Vec3(0, 0, 0, 0), Quat.identity(), Motion.static)
        if kind == 0:
            w.w2s[0].set_sensor(w.body(zone), True)
        else:
            w.w3.set_sensor(w.body(zone), True)
        var e = w.add_3d(Shape3.box(0.25, 0.25, 0.25), Vec3(0, 3, 0, 0), Quat.identity(), Motion.dynamic) if kind == 0 else w.add_2d(Poly2.box(0.25, 0.25), Vec2(0, 3), Rot2.identity(), Motion.dynamic)
        var began = 0
        var ended = 0
        for _ in range(90):
            w.step(DT)
            began += count(w.events, ContactPhase.began, zone.index, e.index)
            ended += count(w.events, ContactPhase.ended, zone.index, e.index)
        var y = w.w3.c[w.body(e).slot][1] if kind == 0 else w.w2s[0].c[w.body(e).slot][1]
        var free = Real(3) - Real(10) * (DT / 4) * (DT / 4) * 360 * 361 / 2  # 4 substeps a tick
        s.check(began == 1 and ended == 1, name + ": entered " + String(began) + ", left " + String(ended))
        s.check(abs(y - free) < 0.03, name + ": it falls freely, y " + String(y) + ", want " + String(free))

    # a 2D plate on the floor as a pressure plate for 3D bodies standing on the plane
    var top = MixedWorld(Vec3(0, 0, -10, 0))
    top.events_on = True
    var ground = top.add_2d(Poly2.box(50, 50), Vec2(0, 0), Rot2.identity(), Motion.static)
    var plate = top.add_2d(Poly2.box(1, 1), Vec2(5, 0), Rot2.identity(), Motion.static)
    top.w2s[0].set_sensor(top.body(plate), True)
    var walker = top.add_3d(Shape3.box(0.25, 0.25, 0.5), Vec3(0, 0, 0.5, 0), Quat.identity(), Motion.dynamic)
    top.w3.friction[0] = 0
    top.w3.set_velocity(top.body(walker), Vec3(5, 0, 0, 0), Vec3(0, 0, 0, 0))
    var on = 0
    var gone = 0
    var lost = 0
    for _ in range(120):
        top.step(DT)
        on += count(top.events, ContactPhase.began, plate.index, walker.index)
        gone += count(top.events, ContactPhase.ended, plate.index, walker.index)
        lost += count(top.events, ContactPhase.ended, ground.index, walker.index)
    s.check(on == 1 and gone == 1 and lost == 0, "a 3D box walks over a 2D pressure plate: on " + String(on) + ", off " + String(gone) + ", floor contact lost " + String(lost))
    s.check(abs(top.w3.c[0][2] - 0.5) < 0.01, "and the plate does not lift it")


def changes(mut s: Suite) raises:
    # 9.
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    w.events_on = True
    var f = w.add_2d(Poly2.box(50, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static)
    var a = w.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 0.5, 0, 0), Quat.identity(), Motion.dynamic)
    var b = w.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 1.5, 0, 0), Quat.identity(), Motion.dynamic)
    for _ in range(60):
        w.step(DT)
    s.check(count(w.events, ContactPhase.stay, a.index, b.index) == 1 and count(w.events, ContactPhase.stay, f.index, a.index) == 1, "two 3D boxes on a 2D floor touch")
    var broken = 0
    w.request_lower(a)
    w.request_lower(b)
    for _ in range(30):
        w.step(DT)
        broken += count(w.events, ContactPhase.ended) + count(w.events, ContactPhase.began)
    s.check(w.dimension(a) == 2 and w.dimension(b) == 2 and broken == 0, "both lowered: still touching, " + String(broken) + " ENDED or BEGAN")
    w.request_raise(b)
    w.step(DT)
    s.check(w.dimension(b) == 3 and count(w.events, ContactPhase.ended) == 0, "one raised again: still touching across the dimensions")

    var zone = w.add_2d(Poly2.box(1, 1), Vec2(10, 0), Rot2.identity(), Motion.static)
    w.w2s[0].set_sensor(w.body(zone), True)
    var c = w.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(10, 0.8, 0, 0), Quat.identity(), Motion.dynamic)
    s.check(w.lower(c) == DimChange.ok, "a 2D sensor does not refuse a lowering onto it")
    var zone3 = w.add_3d(Shape3.box(1, 1, 1), Vec3(10, 1, 0, 0), Quat.identity(), Motion.static)
    w.w3.set_sensor(w.body(zone3), True)
    s.check(w.raise_up(c) == DimChange.ok, "a 3D sensor does not refuse a raising into it")
    s.check(w.lower(zone3) == DimChange.ok, "a sensor is lowered onto bodies")
    s.check(w.w2s[0].sensor[w.body(zone3).slot], "and stays a sensor")


def turning(mut s: Suite) raises:
    # 10.
    var rng = Pcg32.seeded(481)
    var ticks = 0
    var again = 0
    var worst: Real = 0
    for _ in range(300):
        var h = Vec3(Real(rng.next_f32()) * 0.08 + 0.04, 0.25, Real(rng.next_f32()) * 1.5 + 0.5, 0)
        var tilt = Real(rng.next_f32()) * 0.6 + 0.02
        var w = World[3](Vec3(0, 0, 0, 0))
        w.events_on = True
        _ = w.add_body(Shape3.box(1, 3, 0.005), Vec3(1, 0, 0, 0), Quat.identity(), Motion.dynamic, Real(rng.next_f32()) * 50 + 1)
        var at = Vec3(h[2] * tilt - h[0] - Real(rng.next_f32()) * 0.1, 0, h[2] + 0.2, 0)
        var i = w.add_body(Shape3.box(h[0], h[1], h[2]), at, Quat.from_axis_angle(Vec3(0, 1, 0, 0), tilt), Motion.dynamic, 1).slot
        w.v[i] = Vec3(1, 0, -5 - Real(rng.next_f32()) * 70, 0)
        for _t in range(40):
            var was = w.v[i]
            w.step(DT)
            var push = Vec3(0, 0, 0, 0)
            for e in range(len(w._last)):
                push += w._last[e].push  # what the events are made of
            if dot(push, push) == 0:
                continue
            ticks += 1
            again += len(w._again)
            var miss = (w.v[i] - was) * w.mass[i] - push
            worst = max(worst, sqrt(dot(miss, miss)) / (w.mass[i] * 80))
    s.check(ticks > 1000 and again > 1000, "turning boards: " + String(ticks) + " ticks with a push, " + String(again) + " contacts found again")
    s.check(worst < 1e-4, "the events give all that the plate gave them, off by at most " + String(worst) + " of m * 80 m/s")

    # the same between the dimensions (#419): a 2D plate, and tiles
    for tiles in range(2):
        ticks = 0
        again = 0
        worst = 0
        for _ in range(300):
            var h = Vec3(Real(rng.next_f32()) * 0.08 + 0.04, 0.25, Real(rng.next_f32()) * 1.5 + 0.5, 0)
            var tilt = Real(rng.next_f32()) * 0.6 + 0.02
            var w = MixedWorld(Vec3(0, 0, 0, 0))
            w.events_on = True
            if tiles == 1:
                var g = TileGrid2(Vec2(0, -1), 0.5, 4, 4)
                for y in range(4):
                    for x in range(4):
                        g.set(x, y, Tile.solid)
                w.w2s[0].set_tiles(g^)
            else:
                _ = w.add_2d(Poly2.box(1, 1), Vec2(1, 0), Rot2.identity(), Motion.dynamic, Real(rng.next_f32()) * 50 + 1)
            var at = Vec3(h[2] * tilt - h[0] - Real(rng.next_f32()) * 0.1, 0, h[2] + 0.2, 0)
            var i = w.body(w.add_3d(Shape3.box(h[0], h[1], h[2]), at, Quat.from_axis_angle(Vec3(0, 1, 0, 0), tilt), Motion.dynamic, 1)).slot
            w.w3.v[i] = Vec3(1, 0, -5 - Real(rng.next_f32()) * 70, 0)
            for _t in range(40):
                var was = w.w3.v[i]
                w.step(DT)
                var push = Vec3(0, 0, 0, 0)
                for e in range(len(w._last)):
                    push += w._last[e].push
                if dot(push, push) == 0:
                    continue
                ticks += 1
                for k in range(len(w.faces)):
                    again += Int(w.faces[k].again)
                var miss = (w.w3.v[i] - was) * w.w3.mass[i] - push
                worst = max(worst, sqrt(dot(miss, miss)) / (w.w3.mass[i] * 80))
        var on = String("tiles") if tiles == 1 else String("a 2D plate")
        s.check(ticks > 1000 and again > 1000, "boards that turn on " + on + ": " + String(ticks) + " ticks with a push, " + String(again) + " points found again")
        # what is left is the limit on energy (`_limit_across`), which takes speed and is no push: without it 1e-5
        s.check(worst < 5e-3, "the events give all that " + on + " gave them, off by at most " + String(worst) + " of m * 80 m/s")


def main() raises:
    var s = Suite("dim_events")
    both[2](s)
    both[3](s)
    tiles(s)
    across(s)
    changes(s)
    turning(s)
    s.finish()
