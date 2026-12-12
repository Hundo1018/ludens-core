# tier: integration
"""`islands.wake_island` skips its O(n) scan for an awake body (#180) and still wakes the same bodies.

The skip is exact while `BodySet.sleep_mixed` is False, which promises that every island label >= 0 is wholly asleep
or wholly awake. This test checks both halves in a crowded scene (a floor, 16 stacks of five boxes, one row of 48
touching boxes that is one island, 120 loose spheres) over 120 ticks with 12 random operations per tick:

* every `wake`, `teleport` and `set_can_sleep(off)` leaves `sleeping` and `sleep_timer` exactly as a full scan of the
  label does (the reference below is the old `wake_island`, with label -1 meaning no island);
* after every operation and every step, `sleep_mixed == False` implies the promise holds.

Operations: wake, teleport, teleport_many, set_can_sleep, freeze / unfreeze, set_kinematic / set_dynamic, add a body
(label -1 until the next step) and wake it at once, remove a body, apply_impulse, a NaN velocity (quarantine puts one
body to sleep inside an awake island; once, in the last ten ticks, because the quarantined bodies then keep
re-quarantining each other at the origin). Both paths of `wake_island` must be taken many times. A save / load round trip
through `EmbedWorld` starts with the flag set."""

from harness.runner import Suite
from geometry.vec import Real, Vec3
from geometry.quat import Quat
from physics.rigid6 import Inertia3, QuatBody6, Pose6
from physics.solver6 import ContactScene6
from physics.body_set import MOTION_REMOVED, MOTION_KINEMATIC, BodyId
from embed.world import EmbedWorld, unpack_body

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)


struct Rng:
    var s: UInt64

    def __init__(out self, seed: UInt64):
        self.s = seed

    def next(mut self) -> Int:
        self.s = self.s * 6364136223846793005 + 1442695040888963407
        return Int((self.s >> 33) & 0x7FFFFFFF)

    def below(mut self, n: Int) -> Int:
        return self.next() % n


def ref_wake(sc: ContactScene6[QuatBody6], i: Int, mut sl: List[Bool], mut tm: List[Real]):
    """The old full scan, on copies: wake `i` and every sleeping body carrying its label (none for -1)."""
    if not sc.bset.is_dynamic(i):
        return
    sl[i] = False
    tm[i] = 0
    var lbl = sc.bset.island[i]
    if lbl < 0:
        return
    for j in range(len(sc.bset.bodies)):
        if sc.bset.island[j] == lbl and sl[j]:
            sl[j] = False
            tm[j] = 0


def promise_holds(sc: ContactScene6[QuatBody6]) -> Bool:
    """Every label >= 0 has one sleep state across its members."""
    var n = len(sc.bset.bodies)
    var seen = List[Int](length=n, fill=-1)  # -1 unseen, 0 awake, 1 asleep
    for j in range(n):
        var l = sc.bset.island[j]
        if l < 0 or sc.bset.motion[j] == MOTION_REMOVED:
            continue
        var st = 1 if sc.bset.sleeping[j] else 0
        if seen[l] < 0:
            seen[l] = st
        elif seen[l] != st:
            return False
    return True


def same(sc: ContactScene6[QuatBody6], sl: List[Bool], tm: List[Real]) -> Bool:
    for j in range(len(sc.bset.bodies)):
        if sc.bset.sleeping[j] != sl[j] or sc.bset.sleep_timer[j] != tm[j]:
            return False
    return True


def build() -> ContactScene6[QuatBody6]:
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 120, 0.5, 120)), Vec3(120, 0.5, 120, 0), True)
    var bi = Inertia3.box(1, 0.5, 0.5, 0.5)
    for s in range(16):  # 16 stacks of five
        var x = Real(s % 8) * 6 - 21
        var z = Real(s // 8) * 6 - 6
        for k in range(5):
            _ = sc.add(QuatBody6.at_rest(Vec3(x, 0.5 + Real(k), z, 0), bi), Vec3(0.5, 0.5, 0.5, 0), False)
    var ri = Inertia3.box(1, 0.24, 0.24, 0.24)
    for k in range(48):  # one row of touching boxes: a single island
        _ = sc.add(
            QuatBody6.at_rest(Vec3(Real(k) * 0.48 - 11.52, 0.24, 30, 0), ri), Vec3(0.24, 0.24, 0.24, 0), False
        )
    var si = Inertia3.sphere(1, 0.3)
    for k in range(120):  # loose spheres, each its own island
        _ = sc.add_sphere(QuatBody6.at_rest(Vec3(Real(k % 20) * 2 - 60, 0.3, Real(k // 20) * 2 - 60, 0), si), 0.3, False)
    return sc^


def pick_live(sc: ContactScene6[QuatBody6], mut r: Rng) -> Int:
    var n = len(sc.bset.bodies)
    for _ in range(64):
        var i = 1 + r.below(n - 1)
        if sc.bset.motion[i] != MOTION_REMOVED:
            return i
    return -1


def two_stacks() raises -> ContactScene6[QuatBody6]:
    """A floor and two stacks of three boxes, stepped until all six sleep."""
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 20, 0.5, 20)), Vec3(20, 0.5, 20, 0), True)
    var bi = Inertia3.box(1, 0.5, 0.5, 0.5)
    for x in range(2):
        for k in range(3):
            _ = sc.add(QuatBody6.at_rest(Vec3(Real(x) * 5, 0.5 + Real(k), 0, 0), bi), Vec3(0.5, 0.5, 0.5, 0), False)
    for _ in range(300):
        sc.step_soft(DT, G)
    return sc^


def edge_cases(mut s: Suite) raises:
    # A: freeze and unfreeze a sleeping box before any step. It is awake again inside an island that is still asleep,
    # so waking it must wake its stack (the flag is set; an O(1) skip here would leave the stack asleep).
    var a = two_stacks()
    s.check(a.bset.sleeping[1] and a.bset.sleeping[2] and a.bset.sleeping[3], "A: the first stack sleeps")
    a.freeze(a.bset.id_of(3))
    a.unfreeze(a.bset.id_of(3))
    s.check(not a.bset.sleeping[3] and a.bset.sleep_mixed, "A: the unfrozen box is awake and the flag is set")
    a.wake(a.bset.id_of(3))
    s.check(not a.bset.sleeping[1] and not a.bset.sleeping[2], "A: waking it wakes the rest of its stack")
    s.check(a.bset.sleeping[4] and a.bset.sleeping[5] and a.bset.sleeping[6], "A: the other stack still sleeps")
    # B: after a step the flag is clear; waking an awake box is the O(1) path and wakes nobody else.
    a.step_soft(DT, G)
    s.check(not a.bset.sleep_mixed, "B: a step clears the flag")
    var before = a.bset.sleeping.copy()
    a.wake(a.bset.id_of(2))
    var same_sleep = True
    for j in range(len(before)):
        if before[j] != a.bset.sleeping[j]:
            same_sleep = False
    s.check(same_sleep, "B: waking an awake box changes no sleep state")
    # C: a frozen box that was asleep is labelled -1 after a step. Waking a body added since (label -1 too) does not
    # wake it: -1 is no island. Unfreezing it does.
    var c = two_stacks()
    c.freeze(c.bset.id_of(6))
    c.step_soft(DT, G)
    s.check(c.bset.island[6] == -1 and c.bset.sleeping[6], "C: the frozen box is labelled -1 and asleep")
    var nb = c.add_sphere(QuatBody6.at_rest(Vec3(10, 3, 0, 0), Inertia3.sphere(1, 0.3)), 0.3, False)
    c.wake(nb)
    s.check(c.bset.sleeping[6], "C: waking a new body leaves the frozen box asleep")
    c.unfreeze(c.bset.id_of(6))
    s.check(not c.bset.sleeping[6], "C: unfreezing wakes it")


def main() raises:
    var s = Suite("wake_island_fast")
    edge_cases(s)
    var sc = build()
    var r = Rng(180)
    var calls = 0
    var bad_calls = 0
    var fast = 0  # calls that took the O(1) path (awake body, flag clear)
    var slow = 0
    var broken = 0  # flag clear but the promise does not hold
    var checks = 0
    var frozen = List[Int]()
    var nan_inj = 0
    var nan = Float32(0.0) / Float32(0.0)
    for tick in range(120):
        for _ in range(12):
            var op = r.below(12)
            var i = pick_live(sc, r)
            if i < 0:
                continue
            var id = sc.bset.id_of(i)
            if op <= 2 or op == 9:  # compared operations
                var sl = sc.bset.sleeping.copy()
                var tm = sc.bset.sleep_timer.copy()
                ref_wake(sc, i, sl, tm)
                if sc.bset.is_dynamic(i) and not sc.bset.sleeping[i] and not sc.bset.sleep_mixed:
                    fast += 1
                else:
                    slow += 1
                if op == 0:
                    sc.wake(id)
                elif op == 1:
                    sl[i] = False
                    tm[i] = 0
                    sc.teleport(id, Pose6(sc.bset.bodies[i].position() + Vec3(0, 0.01, 0, 0), Quat.identity()))
                elif op == 2:
                    sc.set_can_sleep(id, False)
                else:  # add a body (label -1 until the next step) and wake it
                    var nb = sc.add_sphere(
                        QuatBody6.at_rest(Vec3(Real(r.below(100)) - 50, 4, Real(r.below(100)) - 50, 0), Inertia3.sphere(1, 0.3)),
                        0.3, False,
                    )
                    sl = sc.bset.sleeping.copy()
                    tm = sc.bset.sleep_timer.copy()
                    ref_wake(sc, nb.index(), sl, tm)
                    sc.wake(nb)
                calls += 1
                if not same(sc, sl, tm):
                    bad_calls += 1
            elif op == 3:
                sc.set_can_sleep(id, True)
            elif op == 4:
                if sc.bset.is_dynamic(i):
                    sc.freeze(id)
                    frozen.append(i)
            elif op == 5:
                if len(frozen) > 0:
                    var k = frozen.pop()
                    if sc.bset.motion[k] != MOTION_REMOVED:
                        sc.unfreeze(sc.bset.id_of(k))
            elif op == 6:
                if sc.bset.is_dynamic(i):
                    sc.set_kinematic(id)
                elif sc.bset.motion[i] == MOTION_KINEMATIC:
                    sc.set_dynamic(id)
            elif op == 7:
                if r.below(4) == 0:
                    sc.remove_body(id)
            elif op == 8:
                sc.apply_impulse(id, Vec3(0, 0.5, 0, 0), sc.bset.bodies[i].position())
            elif op == 10:
                if tick >= 110 and nan_inj == 0 and sc.bset.is_dynamic(i):
                    sc.set_velocity(id, Vec3(nan, 0, 0, 0), Vec3(0, 0, 0, 0))
                    nan_inj += 1
            else:  # teleport_many over three bodies
                var ids = List[BodyId]()
                var poses = List[Pose6]()
                for _ in range(3):
                    var j = pick_live(sc, r)
                    if j >= 0:
                        ids.append(sc.bset.id_of(j))
                        poses.append(Pose6(sc.bset.bodies[j].position(), Quat.identity()))
                sc.teleport_many(ids, poses)
            checks += 1
            if not sc.bset.sleep_mixed and not promise_holds(sc):
                broken += 1
        sc.step_soft(DT, G)
        checks += 1
        if not sc.bset.sleep_mixed and not promise_holds(sc):
            broken += 1
    var asleep = 0
    for j in range(len(sc.bset.bodies)):
        if sc.bset.sleeping[j]:
            asleep += 1
    s.check(bad_calls == 0, "every wake / teleport / set_can_sleep(off) equals the full scan (" + String(bad_calls) + " differ)")
    s.check(broken == 0, "sleep_mixed clear => every island wholly asleep or awake (" + String(broken) + " broken)")
    s.check(fast > 30, "the O(1) path ran (" + String(fast) + ")")
    s.check(slow > 30, "the scan path ran (" + String(slow) + ")")
    s.check(asleep > 0, "bodies fell asleep, so the scan had sleepers to wake")
    s.check(nan_inj > 0, "NaN quarantines happened")
    s.check(calls > 300 and checks > 1500, "the run made " + String(calls) + " compared calls and " + String(checks) + " promise checks")

    # A loaded world has labels from the file: the flag starts set and a step clears it.
    var w = EmbedWorld(1.0 / 60.0, G)
    var hs = List[Int64]()
    hs.append(w.add_box(Vec3(0, -0.5, 0, 0), Vec3(20, 0.5, 20, 0), 0.0, True))
    for k in range(3):
        hs.append(w.add_box(Vec3(0, 0.5 + Real(k), 0, 0), Vec3(0.5, 0.5, 0.5, 0), 1.0, False))
    for _ in range(400):
        w.physics_tick()
    s.check(w.is_sleeping(hs[3]), "the stack sleeps")
    s.check(not w.scene.bset.sleep_mixed, "after a step the flag is clear")
    var blob = w.save()
    var w2 = EmbedWorld(1.0 / 60.0, G)
    w2.load(blob)
    s.check(w2.scene.bset.sleep_mixed, "after load the flag is set")
    w2.scene.wake(w2.scene.bset.id_of(unpack_body(hs[3]).index()))
    var all_awake = not w2.is_sleeping(hs[1]) and not w2.is_sleeping(hs[2]) and not w2.is_sleeping(hs[3])
    s.check(all_awake, "waking the top box after load wakes the whole stack")
    s.finish()
