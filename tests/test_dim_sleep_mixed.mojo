# tier: integration
"""Sleep across dimensions (ROADMAP 17.103 part 3, 17.107 step 3): 3D and 2D
entities of a `MixedWorld` that touch are one group, which sleeps and wakes as
one. dt = 1/60, gravity 10 m/s^2.

  1. Columns of 3D and 2D boxes in turn, 4 and 8 high, on a 2D and on a 3D
     floor: each column falls asleep in one tick, all within 3 s, and for 10 s
     no body wakes or moves by a bit. None is lower than in a column of 2D
     boxes alone (0.5 mm). The step then looks at no pair and has no 3D-2D
     contact.
  2. A 3D box that stands on a 2D plate at the plane's face sleeps in the tick
     in which the plate does. So do three bodies in a ring (a box on a plate,
     the plate beside a post, the box against the post), and a bar that
     crosses two planes with the 2D box that holds it in each.
     A plane that turns or goes elsewhere wakes its bodies and what they
     touch; one whose origin slides along itself, or one without bodies that
     turns in every tick (a camera's), wakes nobody.
  3. For each body of a sleeping column, and each thing that can be done to
     it (wake, velocity, pose, removal, lower or raise, filter, material): the
     whole column wakes in the next step, another column does not. What lost
     its support comes to rest where it belongs.
  4. A support of the other dimension, static or kinematic at rest, that is
     removed, moved, starts to move or lets things pass: what sleeps on it
     wakes in the next step and falls to the floor. A static body put against
     a sleeping one of the other dimension wakes it. In the plane, and at its
     face.
  5. Asleep, `net_contact_force` is what it was in the last awake step (1 %),
     also with another dt, and equals the weight; each contact is reported as
     staying, never as ended or begun.
  6. A hall with three planes, joints, sensors, platforms, bodies at 60 m/s,
     removal and entities lowered and raised: with the broadphase and without
     it the same hash and events every tick. Left alone for 20 s, nobody is
     below both sleep limits for 5 s without falling asleep, unless it touches
     one that still moves, directly or through others: a group sleeps as one,
     and a circle that rolls on a box keeps the box awake.
  7. `wake`, `is_sleeping`, `set_can_sleep` and `set_sleep_thresholds` by
     entity: the same in both dimensions, kept when the dimension changes,
     refused for an entity that is gone.
  8. A ball at 60 m/s past 1,000 sleeping entities wakes none of them, and a
     tick looks at 60 bodies at most.
"""

from std.math import isfinite
from geometry.trig import sin
from geometry.vec import Real, Vec2, Vec3, dot
from geometry.quat import Quat
from harness.runner import Suite
from scheduler.rng import Pcg32
from collision.contact_events import ContactPhase
from physics2d.shape2d import Poly2, Rot2
from physics2d.dim_joint import JointDef
from physics2d.dim_mixed import DimChange, EntityId, MixedWorld, Plane3
from physics2d.dim_world import Material, Shape3
from physics2d.motion import Motion

comptime DT: Real = Real(1) / 60


def up3() -> Quat:
    return Quat.identity()


def asleep(w: MixedWorld, e: EntityId) -> Bool:
    var en = w.entities[e.index]
    if en.dim == 3:
        return not w.w3.awake[en.body.slot]
    return not w.w2s[en.plane].awake[en.body.slot]


def there(w: MixedWorld, e: EntityId) -> Bool:
    """Is the entity's body still in its world?"""
    var en = w.entities[e.index]
    return w.w3.is_valid(en.body) if en.dim == 3 else w.w2s[en.plane].is_valid(en.body)


def awake_count(w: MixedWorld) -> Int:
    var n = w.w3.awake_count()
    for pk in range(len(w.w2s)):
        n += w.w2s[pk].awake_count()
    return n


def settle(mut w: MixedWorld, limit: Int) -> Int:
    """Steps until every body sleeps; returns how many are left awake."""
    var t = 0
    while awake_count(w) > 0 and t < limit:
        w.step(DT)
        t += 1
    return awake_count(w)


def height(w: MixedWorld, e: EntityId) -> Real:
    return w.position3(e)[1]


def crate3(mut w: MixedWorld, x: Real, y: Real, z: Real = 0, half: Real = 0.5) raises -> EntityId:
    return w.add_3d(Shape3.box(half, half, half), Vec3(x, y, z, 0), up3(), Motion.dynamic)


def crate2(mut w: MixedWorld, x: Real, y: Real, plane: Int = 0, half: Real = 0.5) raises -> EntityId:
    return w.add_2d(Poly2.box(half, half), Vec2(x, y), Rot2.identity(), Motion.dynamic, 1, plane)


def floor2(mut w: MixedWorld, plane: Int = 0) raises -> EntityId:
    return w.add_2d(Poly2.box(40, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static, 1, plane)


def floor3(mut w: MixedWorld) raises -> EntityId:
    return w.add_3d(Shape3.box(40, 0.5, 8), Vec3(0, -0.5, 0, 0), up3(), Motion.static)


def remove(mut w: MixedWorld, e: EntityId) raises:
    if w.dimension(e) == 3:
        w.w3.remove_body(w.body(e))
    else:
        w.w2s[w.plane_of(e)].remove_body(w.body(e))


def give_velocity(mut w: MixedWorld, e: EntityId, vx: Real, vy: Real) raises:
    if w.dimension(e) == 3:
        w.w3.set_velocity(w.body(e), Vec3(vx, vy, 0, 0), Vec3(0, 0, 0, 0))
    else:
        w.w2s[w.plane_of(e)].set_velocity(w.body(e), Vec2(vx, vy), 0)


def shift(mut w: MixedWorld, e: EntityId, dx: Real, dy: Real):
    """Writes the pose from outside."""
    var i = w.body(e).slot
    if w.dimension(e) == 3:
        w.w3.c[i] = w.w3.c[i] + Vec3(dx, dy, 0, 0)
    else:
        var pk = w.plane_of(e)
        w.w2s[pk].c[i] = w.w2s[pk].c[i] + Vec2(dx, dy)


def let_pass(mut w: MixedWorld, e: EntityId) raises:
    if w.dimension(e) == 3:
        w.w3.set_filter(w.body(e), 1, 0)
    else:
        w.w2s[w.plane_of(e)].set_filter(w.body(e), 1, 0)


def make_icy(mut w: MixedWorld, e: EntityId) raises:
    var m = Material(friction=0.05, restitution=0)
    if w.dimension(e) == 3:
        w.w3.set_material(w.body(e), m)
    else:
        w.w2s[w.plane_of(e)].set_material(w.body(e), m)


# ----------------------------------------------------------------------
# 1. columns


def sink_alone(high: Int) raises -> Real:
    """How far a column of 2D boxes alone is off at worst, asleep."""
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    _ = floor2(w)
    var ids = List[EntityId]()
    for h in range(high):
        ids.append(crate2(w, 0, Real(h) + 0.5))
    _ = settle(w, 600)
    var worst: Real = 0
    for h in range(high):
        worst = max(worst, abs(height(w, ids[h]) - (Real(h) + 0.5)))
    return worst


def check_columns(mut s: Suite, high: Int, on3: Bool) raises:
    var name = String(high) + " high on a " + ("3D" if on3 else "2D") + " floor: "
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    _ = floor3(w) if on3 else floor2(w)
    var cols = List[List[EntityId]]()
    for c in range(3):
        var col = List[EntityId]()
        for h in range(high):
            var x = Real(c) * 1.5 - 1.5
            col.append(crate3(w, x, Real(h) + 0.5) if (h + c) % 2 == 0 else crate2(w, x, Real(h) + 0.5))
        cols.append(col^)
    var apart = 0  # ticks after which part of a column slept and part did not
    var t = 0
    while awake_count(w) > 0 and t < 600:
        w.step(DT)
        t += 1
        for c in range(3):
            var n = 0
            for h in range(high):
                n += Int(asleep(w, cols[c][h]))
            apart += Int(n != 0 and n != high)
    s.check(awake_count(w) == 0 and t <= 180, name + "all asleep within 3 s (" + String(awake_count(w)) + " awake after " + String(t) + " ticks)")
    s.eqi(apart, 0, name + "a column falls asleep as one")
    var before = w.hash()
    var woke = 0
    for _ in range(600):
        w.step(DT)
        woke = max(woke, awake_count(w))
    s.check(woke == 0 and w.hash() == before, name + "10 s later no body woke or moved by a bit (" + String(woke) + " awake at most)")
    s.check(w.pair_tests == 0 and w.cross_contact_count() == 0 and w.w3.pair_tests == 0, name + "the step looks at no pair")
    var worst: Real = 0
    for c in range(3):
        for h in range(high):
            worst = max(worst, abs(height(w, cols[c][h]) - (Real(h) + 0.5)))
    var alone = sink_alone(high)
    s.check(worst < alone + 0.0005, name + "no body is lower than in a column of 2D boxes (" + String(worst) + " m against " + String(alone) + ")")


# ----------------------------------------------------------------------
# 2. groups


def check_same_tick(mut s: Suite, mut w: MixedWorld, ids: List[EntityId], name: String) raises:
    var split = 0
    var t = 0
    while awake_count(w) > 0 and t < 600:
        w.step(DT)
        t += 1
        var n = 0
        for k in range(len(ids)):
            n += Int(asleep(w, ids[k]))
        split += Int(n != 0 and n != len(ids))
    s.check(awake_count(w) == 0 and t <= 180, name + ": asleep within 3 s (" + String(awake_count(w)) + " awake after " + String(t) + " ticks)")
    s.eqi(split, 0, name + ": in the same tick")


def check_groups(mut s: Suite) raises:
    # a box on a plate that lies in a horizontal plane
    var a = MixedWorld(Vec3(0, -10, 0, 0))
    var top = a.add_plane(Plane3.xz(0))
    var plate = a.add_2d(Poly2.box(1, 1), Vec2(0, 0), Rot2.identity(), Motion.dynamic, 1, top)
    var box = crate3(a, 0, 0.5)
    check_same_tick(s, a, [plate, box], "a box on a plate")
    a.w3.set_velocity(a.body(box), Vec3(0, 1, 0, 0), Vec3(0, 0, 0, 0))
    a.step(DT)
    s.check(not asleep(a, plate), "a box on a plate: the plate wakes with the box")
    s.eqi(settle(a, 300), 0, "a box on a plate: asleep again")
    a.w2s[top].set_velocity(a.body(plate), Vec2(0.5, 0), 0)
    a.step(DT)
    s.check(not asleep(a, box), "a box on a plate: the box wakes with the plate")

    # a ring: the box stands on the plate and leans on the post, the plate touches the post
    var b = MixedWorld(Vec3(0, -10, 0, 0))
    var deck = b.add_plane(Plane3.xz(0))
    _ = b.add_3d(Shape3.box(10, 0.5, 10), Vec3(0, -1, 0, 0), up3(), Motion.static)
    var post = crate3(b, 1, 0)
    var under = b.add_2d(Poly2.box(0.5, 0.5), Vec2(0, 0), Rot2.identity(), Motion.dynamic, 1, deck)
    var over = crate3(b, 0.1, 0.4, 0, 0.4)
    check_same_tick(s, b, [post, under, over], "a ring of a box, a plate and a post")

    # one bar across two planes
    var c = MixedWorld(Vec3(0, -10, 0, 0))
    var far = c.add_plane(Plane3.xy(3))
    _ = floor2(c)
    _ = floor2(c, far)
    var near_box = crate2(c, 0, 0.5)
    var far_box = crate2(c, 0, 0.5, far)
    var bar = c.add_3d(Shape3.box(0.5, 0.2, 2), Vec3(0, 1.2, 1.5, 0), up3(), Motion.dynamic)
    var other = crate2(c, 5, 0.5, far)
    check_same_tick(s, c, [near_box, far_box, bar], "a bar across two planes")
    c.w2s[0].set_velocity(c.body(near_box), Vec2(0.3, 0), 0)
    c.step(DT)
    s.check(not asleep(c, bar) and not asleep(c, far_box), "a bar across two planes: a push in one plane wakes the box in the other")
    s.check(asleep(c, other), "a bar across two planes: a box that touches none of them sleeps on")
    s.eqi(settle(c, 300), 0, "a bar across two planes: asleep again")
    remove(c, far_box)
    c.step(DT)
    s.check(not asleep(c, bar) and not asleep(c, near_box), "a bar across two planes: one holder gone, bar and other holder wake")
    s.eqi(settle(c, 900), 0, "a bar across two planes: it comes to rest")
    # a 2D body holds a 3D body over its whole width, as a slab would
    s.check(abs(height(c, bar) - 1.2) < 0.005, "a bar across two planes: the other holder alone keeps it level (y = " + String(height(c, bar)) + ")")


def check_moved_planes(mut s: Suite) raises:
    """A plane that turns or goes elsewhere takes the 2D bodies out of their
    contacts; sliding its origin along itself changes only numbers."""
    for how in range(3):
        var w = MixedWorld(Vec3(0, -10, 0, 0))
        _ = floor3(w)
        var low = crate3(w, 0, 0.5)
        var top = crate2(w, 0, 1.5)
        var far = crate3(w, 8, 0.5)  # stands alone
        s.eqi(settle(w, 300), 0, "a plane that moves: at first all sleep")
        var r: DimChange
        if how == 0:
            r = w.move_plane(0, Plane3.make(Vec3(3, 1, 0, 0), up3()))
        elif how == 1:
            r = w.move_plane(0, Plane3.make(Vec3(0, 0, 0, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), 0.4)))
        else:
            r = w.move_plane(0, Plane3.xy(0.3))
        s.check(r == DimChange.ok, "a plane that moves: the move is accepted")
        w.step(DT)
        if how == 0:
            s.eqi(awake_count(w), 0, "a plane whose origin slides along it: all sleep on")
        else:
            var name = "a plane that turns" if how == 1 else "a plane that goes 0.3 m back"
            s.check(not asleep(w, low) and not asleep(w, top), name + ": its 2D body and what that touches wake")
            s.check(asleep(w, far), name + ": what touches none of its bodies sleeps on")
        s.eqi(settle(w, 300), 0, "a plane that moves: at rest again")
        s.check(abs(height(w, top) - 1.5) < 0.005, "a plane that moves: the 2D body stands where it stood (y = " + String(height(w, top)) + ")")

    # the plane that a camera looks at turns in every tick, with no body on it
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    var view = w.add_plane(Plane3.xy(1))
    _ = floor2(w)
    for k in range(4):
        for h in range(4):
            var x = Real(k) * 3
            _ = crate3(w, x, Real(h) + 0.5) if (h + k) % 2 == 0 else crate2(w, x, Real(h) + 0.5)
    var t = 0
    while awake_count(w) > 0 and t < 600:
        _ = w.move_plane(view, Plane3.make(Vec3(0, 0, 1, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), 0.01 * Real(t % 200))))
        w.step(DT)
        t += 1
    s.check(awake_count(w) == 0 and t <= 180, "an empty plane turns in every tick: the columns on another plane fall asleep all the same (" + String(t) + " ticks)")
    var woke = 0
    for k in range(120):
        _ = w.move_plane(view, Plane3.make(Vec3(0, 0, 1, 0), Quat.from_axis_angle(Vec3(0, 1, 0, 0), 0.01 * Real(k))))
        w.step(DT)
        woke = max(woke, awake_count(w))
    s.eqi(woke, 0, "an empty plane turns in every tick: nobody wakes")


# ----------------------------------------------------------------------
# 3. every body, everything done to it


struct Pair(Movable):
    """Two columns of four on one 2D floor, 3D and 2D in turn from below. The
    2D ones of the first were 3D once, so that they can be raised."""

    var w: MixedWorld
    var ids: List[EntityId]
    var others: List[EntityId]

    def __init__(out self) raises:
        self.w = MixedWorld(Vec3(0, -10, 0, 0))
        self.ids = List[EntityId]()
        self.others = List[EntityId]()
        _ = floor2(self.w)
        for h in range(4):
            self.ids.append(crate3(self.w, 0, Real(h) + 0.5))
            self.others.append(crate3(self.w, 4, Real(h) + 0.5))
        for h in [1, 3]:
            _ = self.w.lower(self.ids[h])
            _ = self.w.lower(self.others[h])


def check_everything(mut s: Suite) raises:
    var deeds = ["wake", "velocity", "pose", "removal", "other dimension", "filter", "material"]
    for d in range(len(deeds)):
        for m in range(4):
            var p = Pair()
            var left = settle(p.w, 300)
            for _ in range(30):
                p.w.step(DT)
            var name = deeds[d] + " of body " + String(m + 1) + " of 4: "
            var e = p.ids[m]
            if d == 0:
                if p.w.dimension(e) == 3:
                    p.w.w3.wake(p.w.body(e))
                else:
                    p.w.w2s[0].wake(p.w.body(e))
            elif d == 1:
                give_velocity(p.w, e, 0.2, 0)
            elif d == 2:
                shift(p.w, e, 0.02, 0)
            elif d == 3:
                remove(p.w, e)
            elif d == 4:
                var r = p.w.lower(e) if p.w.dimension(e) == 3 else p.w.raise_up(e)
                # its neighbours reach a fraction of a millimetre into it: not refused
                s.check(r == DimChange.ok, name + "done")
            elif d == 5:
                let_pass(p.w, e)
            else:
                make_icy(p.w, e)
            p.w.step(DT)
            var up = 0
            for k in range(4):
                up += Int(there(p.w, p.ids[k]) and not asleep(p.w, p.ids[k]))
            var still = 0
            for k in range(4):
                still += Int(asleep(p.w, p.others[k]))
            s.check(left == 0 and up == (3 if d == 3 else 4) and still == 4, name + String(up) + " of the column awake in the next step, " + String(4 - still) + " of the other")
            if d == 3 or d == 5:
                # those above come down by one
                var rest = settle(p.w, 400)
                var worst: Real = 0
                for k in range(4):
                    if k != m:
                        worst = max(worst, abs(height(p.w, p.ids[k]) - (Real(k) + 0.5 - Real(1 if k > m else 0))))
                if d == 3 or m == 3:
                    s.check(worst < 0.01 and (rest == 0 or d == 5), name + "the rest stands where it belongs, worst " + String(worst))


# ----------------------------------------------------------------------
# 4. supports of the other dimension


struct Shelf(Movable):
    """A shelf at y = 2, two boxes asleep on it and a floor under it. The
    shelf has the other dimension than the lower box; floors of both."""

    var w: MixedWorld
    var shelf: EntityId
    var ids: List[EntityId]
    var other: EntityId

    def __init__(out self, shelf3: Bool, motion: Motion) raises:
        self.w = MixedWorld(Vec3(0, -10, 0, 0))
        self.ids = List[EntityId]()
        _ = floor2(self.w)
        _ = floor3(self.w)
        if shelf3:
            self.shelf = self.w.add_3d(Shape3.box(2, 0.1, 1), Vec3(0, 1.9, 0, 0), up3(), motion)
            self.ids.append(crate2(self.w, 0, 2.5))
            self.ids.append(crate3(self.w, 0, 3.5))
        else:
            self.shelf = self.w.add_2d(Poly2.box(2, 0.1), Vec2(0, 1.9), Rot2.identity(), motion)
            self.ids.append(crate3(self.w, 0, 2.5))
            self.ids.append(crate2(self.w, 0, 3.5))
        self.other = crate3(self.w, 6, 0.5)


def check_shelves(mut s: Suite) raises:
    for kind in range(4):
        var shelf3 = kind % 2 == 0
        var motion = Motion.static if kind < 2 else Motion.kinematic
        for deed in range(5):
            if deed == 3 and kind < 2:
                continue  # a static body does not start to move
            var name = ("3D " if shelf3 else "2D ") + ("static" if kind < 2 else "kinematic") + " shelf "
            name += ["removed", "written elsewhere", "put elsewhere", "started", "let through"][deed]
            var p = Shelf(shelf3, motion)
            s.eqi(settle(p.w, 300), 0, name + ": asleep before")
            for _ in range(20):
                p.w.step(DT)
            if deed == 0:
                remove(p.w, p.shelf)
            elif deed == 1:
                shift(p.w, p.shelf, 10, 0)
            elif deed == 2:
                if shelf3:
                    p.w.w3.set_transform(p.w.body(p.shelf), Vec3(10, 1.9, 0, 0), up3())
                else:
                    p.w.w2s[0].set_transform(p.w.body(p.shelf), Vec2(10, 1.9), Rot2.identity())
            elif deed == 3:
                give_velocity(p.w, p.shelf, 6, 0)
            else:
                let_pass(p.w, p.shelf)
            p.w.step(DT)
            s.check(not asleep(p.w, p.ids[0]) and not asleep(p.w, p.ids[1]), name + ": both boxes wake in the next step")
            s.check(asleep(p.w, p.other), name + ": a box on the floor sleeps on")
            var left = settle(p.w, 600 if deed != 3 else 90)
            if deed == 3:
                # the shelf went from under them, or took them along
                s.check(height(p.w, p.ids[0]) < 2.6, name + ": they went along or down")
                continue
            var worst = max(abs(height(p.w, p.ids[0]) - 0.5), abs(height(p.w, p.ids[1]) - 1.5))
            s.check(left == 0 and worst < 0.01, name + ": they rest on the floor, off by " + String(worst))

    # what arrives beside a sleeping body
    for to3 in range(2):
        var p = MixedWorld(Vec3(0, -10, 0, 0))
        _ = floor2(p)
        _ = floor3(p)
        var e = crate2(p, 0, 0.5) if to3 == 1 else crate3(p, 0, 0.5)
        var lone = crate2(p, 5, 0.5) if to3 == 1 else crate3(p, 5, 0.5)
        _ = settle(p, 300)
        var name = "a static 3D body put into a sleeping 2D box: " if to3 == 1 else "a static 2D body put into a sleeping 3D box: "
        if to3 == 1:
            _ = p.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0.8, 0.5, 0, 0), up3(), Motion.static)
        else:
            _ = p.add_2d(Poly2.box(0.5, 0.5), Vec2(0.8, 0.5), Rot2.identity(), Motion.static)
        p.step(DT)
        s.check(not asleep(p, e) and asleep(p, lone), name + "it wakes in the next step, another does not")
        for _ in range(240):
            p.step(DT)
        s.check(p.position3(e)[0] < -0.17, name + "and is pushed out, to x = " + String(p.position3(e)[0]))

    # the face of a horizontal plane
    for kind in range(3):
        for deed in range(3):
            var w = MixedWorld(Vec3(0, -10, 0, 0))
            var deck = w.add_plane(Plane3.xz(2))
            _ = floor3(w)
            var motion = [Motion.static, Motion.kinematic, Motion.dynamic][kind]
            var hatch = w.add_2d(Poly2.box(1, 1), Vec2(0, 0), Rot2.identity(), motion, 1, deck)
            var lower_box = crate3(w, 0, 2.5)
            var upper_box = crate3(w, 0, 3.5)
            var other = crate3(w, 6, 0.5)
            var name = "a " + ["static", "kinematic", "dynamic"][kind] + " 2D hatch under a 3D box, " + ["removed", "slid away", "let through"][deed]
            s.eqi(settle(w, 300), 0, name + ": asleep before")
            s.check(abs(height(w, lower_box) - 2.5) < 0.005, name + ": the box stands on it")
            for _ in range(20):
                w.step(DT)
            if deed == 0:
                remove(w, hatch)
            elif deed == 1:
                w.w2s[deck].set_transform(w.body(hatch), Vec2(9, 0), Rot2.identity())
            else:
                let_pass(w, hatch)
            w.step(DT)
            s.check(not asleep(w, lower_box) and not asleep(w, upper_box) and asleep(w, other), name + ": both boxes wake in the next step, a third does not")
            var left = settle(w, 600)
            var worst = max(abs(height(w, lower_box) - 0.5), abs(height(w, upper_box) - 1.5))
            s.check(left == 0 and worst < 0.01, name + ": they rest on the floor, off by " + String(worst))


# ----------------------------------------------------------------------
# 5. what is reported asleep


def check_reports(mut s: Suite) raises:
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    w.events_on = True
    _ = floor2(w)
    var deck = w.add_plane(Plane3.xz(0))
    var ids = List[EntityId]()
    for h in range(4):
        ids.append(crate3(w, 0, Real(h) + 0.5) if h % 2 == 0 else crate2(w, 0, Real(h) + 0.5))
    ids.append(w.add_2d(Poly2.box(1, 1), Vec2(8, 0), Rot2.identity(), Motion.dynamic, 1, deck))
    ids.append(crate3(w, 8, 0.5))
    var weights = List[Real]()
    for k in range(len(ids)):
        var e = w.entities[ids[k].index]
        weights.append((w.w3.mass[e.body.slot] if e.dim == 3 else w.w2s[e.plane].mass[e.body.slot]) * 10)
    var last = List[Vec3](length=len(ids), fill=Vec3(0, 0, 0, 0))
    var t = 0
    while awake_count(w) > 0 and t < 600:
        w.step(DT)
        t += 1
        if awake_count(w) > 0:
            for k in range(len(ids)):
                last[k] = w.net_contact_force(ids[k])
    s.eqi(awake_count(w), 0, "reports: all asleep")
    var count = len(w.events)
    s.check(count >= 5, "reports: " + String(count) + " contacts at the end")
    var worst: Real = 0
    var weighed: Real = 0
    var ended = 0
    var begun = 0
    var lost = 0
    for n in range(120):
        # half of the steps are twice as long: a force stays, an impulse doubles
        w.step(DT if n % 2 == 0 else 2 * DT)
        lost = max(lost, abs(len(w.events) - count))
        for k in range(len(w.events)):
            ended += Int(w.events[k].kind == ContactPhase.ended)
            begun += Int(w.events[k].kind == ContactPhase.began)
        for k in range(len(ids)):
            var f = w.net_contact_force(ids[k])
            var d = f - last[k]
            for ax in range(3):
                worst = max(worst, abs(d[ax]) / weights[k])
            if k != 4:  # the plate has no weight along the plane's normal
                weighed = max(weighed, abs(f[1] - weights[k]) / weights[k])
    s.eqi(awake_count(w), 0, "reports: still asleep")
    s.check(ended == 0 and begun == 0 and lost == 0, "reports: every contact stays, " + String(ended) + " ended, " + String(begun) + " begun, count off by " + String(lost))
    s.check(worst < 0.01, "reports: force asleep against the last awake step, worst " + String(worst) + " of the weight")
    s.check(weighed < 0.01, "reports: force asleep against the weight, worst " + String(weighed))


# ----------------------------------------------------------------------
# 6. a hall


struct Hall(Movable):
    """Two halls made with the same seed do the same things. Three planes:
    z = 0 and z = 2 seen from the side, y = 1 seen from above."""

    var w: MixedWorld
    var rng: Pcg32
    var loose: List[EntityId]  # dynamic, without joints
    var fixed: List[EntityId]  # static, not the walls
    var movers: List[EntityId]  # kinematic
    var t: Int

    def __init__(out self, seed: Int) raises:
        self.w = MixedWorld(Vec3(0, -10, 0, 0))
        self.w.events_on = True
        self.rng = Pcg32.seeded(UInt64(seed))
        self.loose = List[EntityId]()
        self.fixed = List[EntityId]()
        self.movers = List[EntityId]()
        self.t = 0
        var back = self.w.add_plane(Plane3.xy(2))
        var deck = self.w.add_plane(Plane3.xz(1))
        _ = self.w.add_3d(Shape3.box(12, 0.5, 5), Vec3(0, -0.5, 1, 0), up3(), Motion.static)
        for side in range(2):
            var x = Real(-12.5) if side == 0 else Real(12.5)
            _ = self.w.add_3d(Shape3.box(0.5, 20, 5), Vec3(x, 19, 1, 0), up3(), Motion.static)
            _ = self.w.add_3d(Shape3.box(12, 20, 0.5), Vec3(0, 19, Real(-4.5) if side == 0 else Real(6.5), 0), up3(), Motion.static)
        for k in range(12):
            var pk = [0, back, deck][k % 3]
            if k < 6:
                self.fixed.append(self.w.add_3d(Shape3.box(1, 0.15, 1), Vec3(self.r(20) - 10, 1.5 + self.r(4), self.r(6) - 2, 0), self.tilt(), Motion.static))
            else:
                var at = Vec2(self.r(20) - 10, self.r(6) - 5 if pk == deck else 1 + self.r(4))
                self.fixed.append(self.w.add_2d(Poly2.box(1, 0.15), at, Rot2.from_angle(self.r(0.6) - 0.3), Motion.static, 1, pk))
        self.movers.append(self.w.add_3d(Shape3.box(1.5, 0.2, 3), Vec3(-6, 3, 1, 0), up3(), Motion.kinematic))
        self.movers.append(self.w.add_2d(Poly2.box(1.5, 0.2), Vec2(6, 3), Rot2.identity(), Motion.kinematic))
        self.movers.append(self.w.add_2d(Poly2.box(1.5, 1.5), Vec2(0, -1), Rot2.identity(), Motion.kinematic, 1, deck))
        # sensors of both dimensions
        var zone = self.w.add_3d(Shape3.box(2, 1, 2), Vec3(3, 1, 0, 0), up3(), Motion.static)
        self.w.w3.set_sensor(self.w.body(zone), True)
        var flat = self.w.add_2d(Poly2.box(2, 1), Vec2(-3, 1), Rot2.identity(), Motion.static)
        self.w.w2s[0].set_sensor(self.w.body(flat), True)
        # a pendulum in each dimension
        var hook3 = self.w.add_3d(Shape3.sphere(0.1), Vec3(-9, 7, 0.2, 0), up3(), Motion.static)
        var bob3 = self.w.add_3d(Shape3.box(0.4, 0.4, 0.4), Vec3(-8, 6, 0.2, 0), up3(), Motion.dynamic)
        _ = self.w.add_joint(hook3, bob3, JointDef[3].ball(Vec3(-9, 7, 0.2, 0)))
        var hook2 = self.w.add_2d(Poly2.circle(Vec2(0, 0), 0.1), Vec2(9, 7), Rot2.identity(), Motion.static)
        var bob2 = self.w.add_2d(Poly2.box(0.4, 0.4), Vec2(8, 6), Rot2.identity(), Motion.dynamic)
        _ = self.w.add_joint(hook2, bob2, JointDef[2].ball(Vec2(9, 7)))
        for k in range(48):
            self.drop(k % 2 == 0)

    def r(mut self, span: Real) -> Real:
        return Real(self.rng.next_f32()) * span

    def tilt(mut self) -> Quat:
        return Quat.from_euler(self.r(0.6) - 0.3, 0, self.r(0.6) - 0.3)

    def some(mut self, n: Int) -> Int:
        return Int(self.rng.next_u32()) % n

    def drop(mut self, in3: Bool) raises:
        var a = 0.15 + self.r(0.35)
        var b = 0.15 + self.r(0.35)
        var round = self.some(4) == 0
        var density = 0.5 + self.r(4)
        if in3:
            var s = Shape3.sphere(a) if round else Shape3.box(a, b, a)
            var at = Vec3(self.r(22) - 11, 4 + self.r(8), self.r(6) - 2, 0)
            self.loose.append(self.w.add_3d(s, at, Quat.from_euler(self.r(3), self.r(1), self.r(3)), Motion.dynamic, density))
        else:
            var pk = self.some(3)
            var s = Poly2.circle(Vec2(0, 0), a) if round else Poly2.box(a, b)
            var at = Vec2(self.r(22) - 11, self.r(8) - 5 if pk == 2 else 4 + self.r(8))
            self.loose.append(self.w.add_2d(s, at, Rot2.from_angle(self.r(3)), Motion.dynamic, density, pk))

    def act(mut self) raises:
        """One thing done from outside."""
        var li = self.some(len(self.loose))
        var fi = self.some(len(self.fixed))
        var e = self.loose[li]
        var f = self.fixed[fi]
        var k = self.some(12)
        if k == 0:
            remove(self.w, e)
            _ = self.loose.pop(li)
            self.drop(self.some(2) == 0)
        elif k == 1:
            give_velocity(self.w, e, self.r(120) - 60, self.r(20))
        elif k == 2:
            shift(self.w, f, self.r(2) - 1, self.r(1) - 0.5)
        elif k == 3:
            let_pass(self.w, f)
        elif k == 4:
            make_icy(self.w, e if self.some(2) == 0 else f)
        elif k == 5:
            if self.w.dimension(e) == 3:
                self.w.w3._wake(self.w.body(e).slot)
            else:
                self.w.w2s[self.w.plane_of(e)]._wake(self.w.body(e).slot)
        elif k == 6:
            give_velocity(self.w, e, 0, 4)
        elif k == 7:
            shift(self.w, e, 0, 0.5)
        elif self.w.dimension(e) == 3:
            self.w.request_lower(e, self.some(3))
        else:
            self.w.request_raise(e)

    def step(mut self) raises:
        """Five seconds each time: one with things happening, four quiet."""
        var moving = self.t % 300 < 60
        var v = sin(Real(self.t) * 0.1) * 2 if moving else Real(0)
        for k in range(3):
            give_velocity(self.w, self.movers[k], v, 0)
        if self.t % 300 < 60:
            self.act()
        self.w.step(DT)
        self.t += 1


def events_hash(w: MixedWorld) -> UInt64:
    var h: UInt64 = 1469598103934665603
    for i in range(len(w.events)):
        var e = w.events[i]
        for x in [UInt64(e.kind.code()), UInt64(e.a + 5), UInt64(e.b + 5), UInt64(e.feat), UInt64(Int(e.impulse * 1024))]:
            h = (h ^ x) * 1099511628211
    return h


struct Watch(Movable):
    """Who stays below both sleep limits in every tick, and awake."""

    var calm: List[List[Bool]]  # by world: 3D, then each plane; by body

    def __init__(out self, w: MixedWorld):
        self.calm = List[List[Bool]]()
        self.calm.append(List[Bool](length=len(w.w3.alive), fill=True))
        for pk in range(len(w.w2s)):
            self.calm.append(List[Bool](length=len(w.w2s[pk].alive), fill=True))

    def look(mut self, w: MixedWorld):
        for i in range(len(w.w3.alive)):
            var on = w.w3.alive[i] and w.w3.awake[i] and w.w3.motion[i] == Motion.dynamic
            on = on and dot(w.w3.v[i], w.w3.v[i]) < w.w3.lin_sleep_tol ** 2 and dot(w.w3.w[i], w.w3.w[i]) < w.w3.ang_sleep_tol ** 2
            self.calm[0][i] = self.calm[0][i] and on
        for pk in range(len(w.w2s)):
            ref p = w.w2s[pk]
            for i in range(len(p.alive)):
                var on = p.alive[i] and p.awake[i] and p.motion[i] == Motion.dynamic
                on = on and dot(p.v[i], p.v[i]) < p.lin_sleep_tol ** 2 and abs(p.w[i]) < p.ang_sleep_tol
                self.calm[pk + 1][i] = self.calm[pk + 1][i] and on

    def could_sleep(self, w: MixedWorld) -> Int:
        """How many of them touch nobody who moves, directly or through
        others."""
        var pairs = List[Array[Int, 4]]()  # world and body of each side, both dynamic
        for k in range(len(w.w3.contacts)):
            ref ct = w.w3.contacts[k]
            if ct.a >= 0 and ct.b >= 0 and w.w3.motion[ct.a] == Motion.dynamic and w.w3.motion[ct.b] == Motion.dynamic:
                pairs.append([0, ct.a, 0, ct.b])
        for pk in range(len(w.w2s)):
            ref p = w.w2s[pk]
            for k in range(len(p.contacts)):
                ref ct = p.contacts[k]
                if ct.a >= 0 and ct.b >= 0 and p.motion[ct.a] == Motion.dynamic and p.motion[ct.b] == Motion.dynamic:
                    pairs.append([pk + 1, ct.a, pk + 1, ct.b])
        for k in range(len(w.cross)):
            ref ct = w.cross[k]
            if w.w3.motion[ct.a] == Motion.dynamic and w.w2s[ct.plane].motion[ct.b] == Motion.dynamic:
                pairs.append([0, ct.a, ct.plane + 1, ct.b])
        for k in range(len(w.faces)):
            ref f = w.faces[k]
            if w.w3.motion[f.a] == Motion.dynamic and w.w2s[f.plane].motion[f.b] == Motion.dynamic:
                pairs.append([0, f.a, f.plane + 1, f.b])
        var moves = self.calm.copy()  # awake and not calm, or touching one that is
        for k in range(len(moves)):
            for i in range(len(moves[k])):
                var on = w.w3.awake[i] and w.w3.motion[i] == Motion.dynamic if k == 0 else w.w2s[k - 1].awake[i] and w.w2s[k - 1].motion[i] == Motion.dynamic
                moves[k][i] = on and not self.calm[k][i]
        var more = True
        while more:
            more = False
            for k in range(len(pairs)):
                var p = pairs[k].copy()
                if moves[p[0]][p[1]] != moves[p[2]][p[3]]:
                    moves[p[0]][p[1]] = True
                    moves[p[2]][p[3]] = True
                    more = True
        var n = 0
        for k in range(len(moves)):
            for i in range(len(moves[k])):
                n += Int(self.calm[k][i] and not moves[k][i])
        return n


def check_hall(mut s: Suite) raises:
    for seed in range(1, 5):
        var a = Hall(seed)
        var b = Hall(seed)
        b.w.broadphase = False
        for pk in range(3):
            b.w.w2s[pk].broadphase = False
        b.w.w3.broadphase = False
        var differ = -1
        var fell = 0
        var rose = 0
        var was = awake_count(a.w)
        var crossed = 0
        for t in range(600):
            a.step()
            b.step()
            if differ < 0 and (a.w.hash() != b.w.hash() or events_hash(a.w) != events_hash(b.w) or a.w.cross_contact_count() != b.w.cross_contact_count()):
                differ = t
            var now = awake_count(a.w)
            fell += max(was - now, 0)
            rose += max(now - was, 0)
            was = now
            crossed += a.w.cross_contact_count() + a.w.face_contact_count()
        var name = "hall " + String(seed) + ": "
        s.eqi(differ, -1, name + "with and without the broadphase the same hash, events and contacts for 600 ticks")
        s.check(fell >= 40 and rose >= 20 and crossed >= 500, name + String(fell) + " fell asleep, " + String(rose) + " woke, " + String(crossed) + " 3D-2D contacts")
        for _ in range(900):
            a.w.step(DT)
        var watch = Watch(a.w)
        for _ in range(300):
            a.w.step(DT)
            watch.look(a.w)
        s.eqi(watch.could_sleep(a.w), 0, name + "alone for 20 s: nobody was below both limits for the last 5 s, touched nobody who moves, and was awake (" + String(awake_count(a.w)) + " awake)")
        var bad = 0
        for k in range(len(a.loose)):
            var p = a.w.position3(a.loose[k])
            bad += Int(not (isfinite(p[0]) and isfinite(p[1]) and isfinite(p[2])))
        s.eqi(bad, 0, name + "every place finite")


# ----------------------------------------------------------------------
# 7. by entity


def refuses(mut w: MixedWorld, e: EntityId) -> Int:
    """How many of the four calls raise for `e`."""
    var n = 0
    try:
        w.wake(e)
    except:
        n += 1
    try:
        _ = w.is_sleeping(e)
    except:
        n += 1
    try:
        w.set_can_sleep(e, False)
    except:
        n += 1
    try:
        w.set_sleep_thresholds(e, 1, 1)
    except:
        n += 1
    return n


def count_sleeping(w: MixedWorld, ids: List[EntityId]) raises -> Int:
    var n = 0
    for k in range(len(ids)):
        n += Int(w.is_sleeping(ids[k]))
    return n


def check_by_entity(mut s: Suite) raises:
    for m in range(4):
        var p = Pair()
        var name = "body " + String(m + 1) + " of 4: "
        s.eqi(count_sleeping(p.w, p.ids), 0, name + "awake at first")
        _ = settle(p.w, 300)
        s.eqi(count_sleeping(p.w, p.ids) + count_sleeping(p.w, p.others), 8, name + "then all sleep")
        p.w.wake(p.ids[m])
        s.check(count_sleeping(p.w, p.ids) == 0 and count_sleeping(p.w, p.others) == 4, name + "wake() wakes its column at once, and not the other")
        s.eqi(settle(p.w, 40), 0, name + "asleep again 40 ticks later")
        # one that may not sleep keeps all of them awake, in either dimension
        p.w.set_can_sleep(p.ids[m], False)
        s.eqi(count_sleeping(p.w, p.ids), 0, name + "set_can_sleep(False) wakes its column at once")
        for _ in range(120):
            p.w.step(DT)
        s.check(count_sleeping(p.w, p.ids) == 0 and count_sleeping(p.w, p.others) == 4, name + "and keeps it awake")
        var r = p.w.lower(p.ids[m]) if p.w.dimension(p.ids[m]) == 3 else p.w.raise_up(p.ids[m])
        s.check(r == DimChange.ok, name + "its dimension changes")
        for _ in range(120):
            p.w.step(DT)
        s.eqi(count_sleeping(p.w, p.ids), 0, name + "in the other dimension too")
        p.w.set_can_sleep(p.ids[m], True)
        s.eqi(settle(p.w, 200), 0, name + "set_can_sleep(True): it sleeps")

    # thresholds: a body that drifts at 1 m/s and counts as quiet below 2
    var w = MixedWorld(Vec3(0, 0, 0, 0))
    var drift = List[EntityId]()
    for k in range(4):
        drift.append(crate3(w, 0, Real(k) * 3) if k % 2 == 0 else crate2(w, 0, Real(k) * 3))
        if k < 2:
            w.set_sleep_thresholds(drift[k], 2, 2)
        give_velocity(w, drift[k], 1, 0)
    s.check(w.lower(drift[0]) == DimChange.ok, "thresholds: the 3D one is lowered")
    for _ in range(20):
        w.step(DT)
    s.eqi(count_sleeping(w, drift), 0, "thresholds: nobody sleeps before 0.5 s")
    for _ in range(12):
        w.step(DT)
    s.check(w.is_sleeping(drift[0]) and w.is_sleeping(drift[1]) and not w.is_sleeping(drift[2]) and not w.is_sleeping(drift[3]), "thresholds: after 0.5 s those below their own do, the others do not")
    w.wake(drift[0])
    s.check(w.raise_up(drift[0]) == DimChange.ok, "thresholds: raised again")
    give_velocity(w, drift[0], 1, 0)
    for _ in range(32):
        w.step(DT)
    s.check(w.is_sleeping(drift[0]), "thresholds: kept in 3D")
    var refused = 0
    for bad in [Real(0) / Real(0), Real(1) / Real(0)]:
        try:
            w.set_sleep_thresholds(drift[2], bad, 1)
        except:
            refused += 1
        try:
            w.set_sleep_thresholds(drift[3], 1, bad)
        except:
            refused += 1
    s.eqi(refused, 4, "thresholds: NaN and infinity are refused")

    # static entities, and those that are gone
    var g = Pair()
    _ = settle(g.w, 300)
    var floor = EntityId(0)
    g.w.wake(floor)
    s.check(not g.w.is_sleeping(floor) and count_sleeping(g.w, g.ids) == 4, "a static entity does not sleep, and waking it wakes nobody")
    remove(g.w, g.ids[2])
    remove(g.w, g.ids[3])
    s.eqi(refuses(g.w, g.ids[2]), 4, "a removed 3D entity: all four calls are refused")
    s.eqi(refuses(g.w, g.ids[3]), 4, "a removed 2D entity: all four calls are refused")
    s.eqi(refuses(g.w, EntityId(-1)) + refuses(g.w, EntityId(9)), 8, "a number that is no entity: refused")


# ----------------------------------------------------------------------
# 8. past the sleeping


def check_flyby(mut s: Suite) raises:
    var w = MixedWorld(Vec3(0, -10, 0, 0))
    _ = w.add_3d(Shape3.box(300, 0.5, 8), Vec3(0, -0.5, 0, 0), up3(), Motion.static)
    _ = w.add_2d(Poly2.box(300, 0.5), Vec2(0, -0.5), Rot2.identity(), Motion.static)
    for k in range(250):
        var x = Real(k) * 2 - 250
        # 3D on 2D and 2D on 3D, with room between the pairs
        _ = crate3(w, x, 0.4, 0, 0.4)
        _ = crate2(w, x, 1.2, 0, 0.4)
        _ = crate2(w, x + 1, 0.4, 0, 0.4)
        _ = crate3(w, x + 1, 1.2, 0, 0.4)
    s.eqi(settle(w, 300), 0, "fly-by: 1,000 entities asleep")
    var ball3 = w.add_3d(Shape3.sphere(0.3), Vec3(-280, 2.4, 0, 0), up3(), Motion.dynamic)
    var ball2 = w.add_2d(Poly2.circle(Vec2(0, 0), 0.3), Vec2(-290, 3.2), Rot2.identity(), Motion.dynamic)
    w.w3.set_gravity_scale(w.body(ball3), 0)
    w.w2s[0].set_gravity_scale(w.body(ball2), 0)
    give_velocity(w, ball3, 60, 0)
    give_velocity(w, ball2, 60, 0)
    var woke = 0
    var most = 0
    for _ in range(540):
        w.step(DT)
        woke = max(woke, awake_count(w) - 2)
        most = max(most, w.pair_tests + w.w3.pair_tests + w.w2s[0].pair_tests)
    s.check(w.position3(ball3)[0] > 250 and w.position3(ball2)[0] > 240, "fly-by: both balls went past all of them")
    s.eqi(woke, 0, "fly-by: nobody woke")
    s.check(most <= 60, "fly-by: a tick looks at " + String(most) + " nodes and bodies at most")
    # lower: the first pair it meets wakes, as one
    var low = w.add_3d(Shape3.sphere(0.3), Vec3(-280, 1.2, 0, 0), up3(), Motion.dynamic)
    w.w3.set_gravity_scale(w.body(low), 0)
    give_velocity(w, low, 60, 0)
    var first = 0
    for _ in range(60):
        w.step(DT)
        if first == 0:
            first = awake_count(w) - 3
    s.eqi(first, 2, "a ball that hits them: the pair it hits first wakes, both of it")


# ----------------------------------------------------------------------


def main() raises:
    var s = Suite("dim_sleep_mixed")
    for high in [4, 8]:
        check_columns(s, high, False)
        check_columns(s, high, True)
    check_moved_planes(s)
    check_groups(s)
    check_everything(s)
    check_shelves(s)
    check_reports(s)
    check_hall(s)
    check_by_entity(s)
    check_flyby(s)
    s.finish()
