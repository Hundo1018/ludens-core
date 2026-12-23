# tier: unit
"""`TouchLog.advance`: which contacts began, went on and ended in a step
(ROADMAP 17.103). It walks two sorted lists; the first version looked every
key up in two dictionaries and is kept here to compare with.

  1. 2,000 random steps, for each of three ways the touches can come in
     (shuffled; most of them already in key order, as those of sleeping bodies
     are; all in key order): the same events with the same numbers in the same
     order, and the same touches, now in key order. Contacts come and go,
     come twice, are only near, belong to tile grids (bodies -1 and -7), and
     bodies are removed and their numbers used again.
  2. By hand: a key that comes three times is added up, and point, normal and
     slide come from the largest; one that is only near counts when it
     touched before; the peak is the largest since it began.
  3. No touches at all, and the same ones for ever.
"""

from geometry.vec import Real, Vec3
from harness.runner import Suite
from scheduler.rng import Pcg32
from collision.contact_events import ContactEvent, Touch, TouchLog, diff_events, pack_key, ContactPhase


struct DictLog(Movable):
    """The first version of `TouchLog`."""

    var keys: List[Int]
    var peaks: List[Real]
    var gone: List[Int]
    var gone_peaks: List[Real]

    def __init__(out self):
        self.keys = List[Int]()
        self.peaks = List[Real]()
        self.gone = List[Int]()
        self.gone_peaks = List[Real]()

    def forget(mut self, body: Int):
        var keys = List[Int]()
        var peaks = List[Real]()
        for i in range(len(self.keys)):
            var k = self.keys[i]
            if k >> 42 == body or (k >> 21) & 0x1FFFFF == body:
                self.gone.append(k)
                self.gone_peaks.append(self.peaks[i])
            else:
                keys.append(k)
                peaks.append(self.peaks[i])
        self.keys = keys^
        self.peaks = peaks^

    def advance(mut self, touches: List[Touch], dt: Real, mut events: List[ContactEvent]) -> List[Touch]:
        events.clear()
        for i in range(len(self.gone)):
            var k = self.gone[i]
            events.append(ContactEvent(k >> 42, (k >> 21) & 0x1FFFFF, k & 0x1FFFFF, ContactPhase.ended))
            events[i].peak = self.gone_peaks[i]
        self.gone.clear()
        self.gone_peaks.clear()
        var before = Dict[Int, Real]()
        for i in range(len(self.keys)):
            before[self.keys[i]] = self.peaks[i]
        var at = Dict[Int, Int]()
        var merged = List[Touch]()
        for i in range(len(touches)):
            var t = touches[i]
            var k = t.key()
            var m = at.get(k, -1)
            if m < 0:
                at[k] = len(merged)
                merged.append(t)
                continue
            var u = merged[m]
            if t.impulse > u.impulse:
                u.point = t.point
                u.normal = t.normal
                u.tvel = t.tvel
            u.impulse += t.impulse
            u.push = u.push + t.push
            u.approach = max(u.approach, t.approach)
            u.sure = u.sure or t.sure
            merged[m] = u
        var out = List[Touch]()
        var cur = List[Int]()
        for i in range(len(merged)):
            var k = merged[i].key()
            if merged[i].sure or k in before:
                at[k] = len(out)
                out.append(merged[i])
                cur.append(k)
        sort(cur)
        var first = len(events)
        diff_events(cur, self.keys, events)
        self.peaks.clear()
        for e in range(first, len(events)):
            var ev = events[e]
            var k = pack_key(ev.a, ev.b, ev.feat)
            var peak = before.get(k, Real(0))
            if ev.kind != ContactPhase.ended:
                var t = out[at.get(k, 0)]
                ev.impulse = t.impulse
                ev.force = t.impulse / dt
                ev.point = t.point
                ev.normal = t.normal
                ev.approach = t.approach
                ev.tvel = t.tvel
                peak = max(peak, t.impulse)
                self.peaks.append(peak)
            ev.peak = peak
            events[e] = ev
        self.keys = cur^
        for e in range(len(events)):
            if events[e].a >= 0x1FFFFF - 1023:
                events[e].a -= 0x200000
            if events[e].b >= 0x1FFFFF - 1023:
                events[e].b -= 0x200000
        return out^


def same(a: Vec3, b: Vec3) -> Bool:
    return a[0] == b[0] and a[1] == b[1] and a[2] == b[2]


def same_event(a: ContactEvent, b: ContactEvent) -> Bool:
    return (
        a.a == b.a and a.b == b.b and a.feat == b.feat and a.kind == b.kind and a.impulse == b.impulse and a.force == b.force
        and same(a.point, b.point) and same(a.normal, b.normal) and same(a.tvel, b.tvel) and a.approach == b.approach and a.peak == b.peak
    )


def same_touch(a: Touch, b: Touch) -> Bool:
    return (
        a.a == b.a and a.b == b.b and a.feat == b.feat and a.sensor == b.sensor and a.impulse == b.impulse and a.approach == b.approach
        and same(a.point, b.point) and same(a.normal, b.normal) and same(a.tvel, b.tvel) and same(a.push, b.push)
    )


def by_key(mut touches: List[Touch], first: Int):
    """Sorts `touches[first:]` by key, equal keys in the order they came in."""
    for i in range(first + 1, len(touches)):
        var t = touches[i]
        var j = i - 1
        while j >= first and touches[j].key() > t.key():
            touches[j + 1] = touches[j]
            j -= 1
        touches[j + 1] = t


def check_random(mut s: Suite) raises:
    # 1
    for order in range(3):
        var name = ["shuffled", "mostly in key order", "in key order"][order] + ": "
        var rng = Pcg32.seeded(UInt64(order + 5))

        def r(mut rng: Pcg32) -> Real:
            return Real(rng.next_f32())

        def v(mut rng: Pcg32) -> Vec3:
            return Vec3(r(rng), r(rng), r(rng), 0)

        var bodies = [-7, -1, 0, 1, 2, 3, 5, 8, 13, 40, 1000, 0x1FFFFF - 1024]
        var on = List[Bool](length=len(bodies) * len(bodies) * 2, fill=False)
        var a = DictLog()
        var b = TouchLog()
        var ea = List[ContactEvent]()
        var eb = List[ContactEvent]()
        var bad_events = 0
        var bad_touches = 0
        var disorder = 0
        var kinds = [0, 0, 0]
        for _ in range(2000):
            var chance = r(rng)
            var touches = List[Touch]()
            for i in range(len(bodies)):
                for j in range(2, len(bodies)):  # no grid is second
                    for feat in range(2):
                        var k = (i * len(bodies) + j) * 2 + feat
                        if bodies[i] >= bodies[j]:
                            continue
                        if r(rng) < 0.1 * chance:
                            on[k] = not on[k]
                        if not on[k]:
                            continue
                        for _ in range(1 + Int(r(rng) < 0.1) + Int(r(rng) < 0.05)):
                            var t = Touch(bodies[i], bodies[j], feat * 77, sensor=k % 9 == 0, sure=r(rng) < 0.7)
                            t.impulse = r(rng) if r(rng) < 0.8 else Real(0)
                            t.approach = r(rng)
                            t.point = v(rng)
                            t.normal = v(rng)
                            t.tvel = v(rng)
                            t.push = v(rng)
                            touches.append(t)
            if order < 2:
                for i in range(len(touches) - 1, 0, -1):
                    var j = Int(rng.next_u32() % UInt32(i + 1))
                    touches.swap_elements(i, j)
            if order > 0:
                by_key(touches, 0 if order == 2 else min(3, len(touches)))
            if r(rng) < 0.05:
                var gone = bodies[2 + Int(rng.next_u32() % 10)]
                a.forget(gone)
                b.forget(gone)
            var ta = a.advance(touches, 1.0 / 60, ea)
            var tb = b.advance(touches, 1.0 / 60, eb)
            by_key(ta, 0)
            bad_events += Int(len(ea) != len(eb))
            for i in range(min(len(ea), len(eb))):
                bad_events += Int(not same_event(ea[i], eb[i]))
                kinds[ea[i].kind.code()] += 1
            bad_touches += Int(len(ta) != len(tb))
            for i in range(min(len(ta), len(tb))):
                bad_touches += Int(not same_touch(ta[i], tb[i]))
                disorder += Int(i > 0 and tb[i - 1].key() >= tb[i].key())
        s.eqi(bad_events, 0, name + "2,000 random steps: every event as before, " + String(kinds[0]) + " began, " + String(kinds[1]) + " went on, " + String(kinds[2]) + " ended")
        s.eqi(bad_touches, 0, name + "and every touch")
        s.eqi(disorder, 0, name + "the touches come back in key order")


def touch(a: Int, b: Int, impulse: Real, sure: Bool = True) -> Touch:
    var t = Touch(a, b, 0, sensor=False, sure=sure)
    t.impulse = impulse
    t.point = Vec3(impulse, 0, 0, 0)
    t.push = Vec3(0, impulse, 0, 0)
    return t


def check_by_hand(mut s: Suite) raises:
    # 2
    var log = TouchLog()
    var ev = List[ContactEvent]()
    var out = log.advance([touch(4, 9, 2), touch(1, 2, 1), touch(4, 9, 5), touch(4, 9, 3), touch(3, 7, 0, False)], 0.5, ev)
    s.check(len(ev) == 2 and ev[0].a == 1 and ev[1].a == 4 and ev[1].kind == ContactPhase.began, "events in key order; one that is only near does not begin")
    s.check(ev[1].impulse == 10 and ev[1].force == 20 and ev[1].point[0] == 5 and out[1].push[1] == 10, "three of one key are added up, the point is that of the largest")
    _ = log.advance([touch(3, 7, 1), touch(4, 9, 0, False)], 0.5, ev)
    s.check(len(ev) == 3 and ev[0].kind == ContactPhase.ended and ev[1].kind == ContactPhase.began and ev[2].kind == ContactPhase.stay, "ended, began, and near goes on")
    s.check(ev[0].peak == 1 and ev[2].peak == 10 and ev[2].impulse == 0, "the peak is the largest since it began")
    log.forget(4)
    _ = log.advance([touch(3, 7, 4), touch(4, 9, 1)], 0.5, ev)
    s.check(len(ev) == 3 and ev[0].kind == ContactPhase.ended and ev[0].a == 4 and ev[0].peak == 10 and ev[2].kind == ContactPhase.began and ev[2].peak == 1,
        "a removed body ends first; a new one with its number begins anew")


def check_ends(mut s: Suite) raises:
    # 3
    var log = TouchLog()
    var ev = List[ContactEvent]()
    var none = List[Touch]()
    var out = log.advance(none, 1, ev)
    s.check(len(ev) == 0 and len(out) == 0, "nothing touches: no events")
    var one: List[Touch] = [touch(1, 2, 1), touch(1, 3, 1)]
    for _ in range(5):
        _ = log.advance(one, 1, ev)
    s.check(len(ev) == 2 and ev[0].kind == ContactPhase.stay and ev[1].kind == ContactPhase.stay, "the same two for ever go on")
    out = log.advance(none, 1, ev)
    s.check(len(ev) == 2 and ev[0].kind == ContactPhase.ended and ev[1].kind == ContactPhase.ended and len(out) == 0, "and end together")
    _ = log.advance(none, 1, ev)
    s.eqi(len(ev), 0, "once")


def main() raises:
    var s = Suite("touch_log")
    check_random(s)
    check_by_hand(s)
    check_ends(s)
    s.finish()
