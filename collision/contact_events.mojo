"""Contact events: began/stay/ended diff over two frames' contact sets
(audit cluster 2).

Pure set logic over `(a, b, feat)` keys -- no `Body6`, no `ColliderSet`, not
even collision geometry: whoever produced this step's contact set (brute
loop, any `BroadPhase` backend, a sensor overlap pass) hands over the keys
that touched, and this module says which of them are new, which persisted,
and which stopped. That is what lets sensors report overlap without ever
touching the impulse solver, and what will let 17.13 queries watch overlaps
without depending on physics at all.
"""

from geometry.vec import Real, Vec3

comptime EV_BEGAN = 0
comptime EV_STAY = 1
comptime EV_ENDED = 2


struct ContactEvent(Copyable, ImplicitlyCopyable, Movable):
    """One transition in the contact set. `kind` is `EV_BEGAN` / `EV_STAY` /
    `EV_ENDED`.

    `feat` is the triangle index for mesh contacts and 0 otherwise, the same
    sub-key the warm-start cache uses: a crate sliding along a floor genuinely
    begins and ends contact with each triangle in turn, and collapsing that to
    one event per body pair would report a single unbroken touch."""

    var a: Int
    var b: Int
    var feat: Int
    var kind: Int
    # ROADMAP 17.49 payload, filled by the solver that owns the contact
    # (`physics.solver6.ContactScene6._emit_events`); zero for sensors and
    # for an ENDED event's current-step fields.
    var impulse: Real  # normal impulse this step (N s), restitution included
    var force: Real  # impulse / the time it covers (N)
    var point: Vec3  # contact point carrying the largest share of `impulse`
    var normal: Vec3  # from a to b
    var approach: Real  # normal approach speed at contact prep (m/s, >= 0)
    var peak: Real  # largest per-step `impulse` since the contact began
    var tvel: Vec3  # relative velocity of b against a at `point`, normal part removed (m/s; 17.90)

    def __init__(out self, a: Int, b: Int, feat: Int, kind: Int):
        """A key-only event; the payload starts at zero."""
        self.a = a
        self.b = b
        self.feat = feat
        self.kind = kind
        self.impulse = 0
        self.force = 0
        self.point = Vec3(0, 0, 0, 0)
        self.normal = Vec3(0, 0, 0, 0)
        self.approach = 0
        self.peak = 0
        self.tvel = Vec3(0, 0, 0, 0)


def pack_key(a: Int, b: Int, feat: Int) -> Int:
    """(body, body, feature) packed into one Int so the frame-to-frame diff is
    a sorted-list merge. 21 bits each: 2M bodies, 2M triangles per mesh."""
    return (a << 42) | (b << 21) | feat


def _unpack_event(key: Int, kind: Int) -> ContactEvent:
    return ContactEvent(key >> 42, (key >> 21) & 0x1FFFFF, key & 0x1FFFFF, kind)


def diff_events(cur: List[Int], prev: List[Int], mut out: List[ContactEvent]):
    """Both `cur` and `prev` must already be sorted ascending (plain `sort()`
    on Int is a total order, so any correct sort gives the identical merge --
    the caller picks how; see `physics.solver6.ContactScene6._emit_events`).

    A sorted-merge diff: a key present only in `cur` began, a key present
    only in `prev` ended, a key in both stayed. Working from the derived
    current set rather than an incrementally maintained one means nothing
    has to be invalidated when a body is removed -- the solver already knows
    exactly which contacts exist this step, and `prev` is last step's answer
    to the same question."""
    var i = 0
    var j = 0
    while i < len(cur) or j < len(prev):
        if j >= len(prev) or (i < len(cur) and cur[i] < prev[j]):
            out.append(_unpack_event(cur[i], EV_BEGAN))
            i += 1
        elif i >= len(cur) or cur[i] > prev[j]:
            out.append(_unpack_event(prev[j], EV_ENDED))
            j += 1
        else:
            out.append(_unpack_event(cur[i], EV_STAY))
            i += 1
            j += 1


def impacts(events: List[ContactEvent], min_impulse: Real) -> List[ContactEvent]:
    """The BEGAN events whose impulse exceeds `min_impulse` (ROADMAP 17.49):
    the hits worth a sound or a damage rule, without a stateful filter."""
    var out = List[ContactEvent]()
    for i in range(len(events)):
        if events[i].kind == EV_BEGAN and events[i].impulse > min_impulse:
            out.append(events[i])
    return out^


struct Touch(Copyable, ImplicitlyCopyable, Movable):
    """One pair of bodies that touch in a step, before it is known whether
    they did in the last one (`TouchLog`). A body below 0 is a tile grid.
    `push` is the whole impulse on `b`, friction included."""

    var a: Int
    var b: Int
    var feat: Int
    var sensor: Bool
    var sure: Bool  # False: near, and touching only if the pair touched in the last step
    var impulse: Real
    var approach: Real
    var point: Vec3
    var normal: Vec3
    var tvel: Vec3
    var push: Vec3

    def __init__(out self, a: Int, b: Int, feat: Int, *, sensor: Bool, sure: Bool = True):
        self.a = a
        self.b = b
        self.feat = feat
        self.sensor = sensor
        self.sure = sure
        self.impulse = 0
        self.approach = 0
        self.point = Vec3(0, 0, 0, 0)
        self.normal = Vec3(0, 0, 0, 0)
        self.tvel = Vec3(0, 0, 0, 0)
        self.push = Vec3(0, 0, 0, 0)

    def key(self) -> Int:
        return pack_key(self.a & 0x1FFFFF, self.b & 0x1FFFFF, self.feat)

    def flipped(self) -> Self:
        var t = self
        t.a = self.b
        t.b = self.a
        t.normal = -self.normal
        t.tvel = -self.tvel
        t.push = -self.push
        return t


struct TouchLog(Movable):
    """What touched in the last step, and the diff against it."""

    var keys: List[Int]
    var peaks: List[Real]
    var gone: List[Int]  # keys of removed bodies: they end in the next step
    var gone_peaks: List[Real]

    def __init__(out self):
        self.keys = List[Int]()
        self.peaks = List[Real]()
        self.gone = List[Int]()
        self.gone_peaks = List[Real]()

    def forget(mut self, body: Int):
        """Body `body` was removed: its contacts end, and a new body with
        the same number begins its own."""
        var keys = List[Int](capacity=len(self.keys))
        var peaks = List[Real](capacity=len(self.keys))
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
        """Writes this step's events in key order (those of removed bodies
        first) and returns the touches that count, one per pair and
        feature: several of one key are added up."""
        events.clear()
        for i in range(len(self.gone)):
            events.append(_unpack_event(self.gone[i], EV_ENDED))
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
        var out = List[Touch](capacity=len(merged))
        var cur = List[Int](capacity=len(merged))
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
            if ev.kind != EV_ENDED:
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
            if events[e].a >= _GRID_FIRST:
                events[e].a -= 0x200000
            if events[e].b >= _GRID_FIRST:
                events[e].b -= 0x200000
        return out^


comptime _GRID_FIRST: Int = 0x1FFFFF - 1023
"""Packed body numbers from here up are the tile grids -1024 .. -1."""


def touches_of(touches: List[Touch], body: Int) -> List[Touch]:
    """The contacts of one body, each seen from it (`a` is the body, the
    normal points to the other). Sensor overlaps are included."""
    var out = List[Touch]()
    for i in range(len(touches)):
        if touches[i].a == body:
            out.append(touches[i])
        elif touches[i].b == body:
            out.append(touches[i].flipped())
    return out^


def net_push(touches: List[Touch], body: Int) -> Vec3:
    """Sum of the contact impulses on one body, friction included."""
    var sum = Vec3(0, 0, 0, 0)
    for i in range(len(touches)):
        if touches[i].b == body:
            sum = sum + touches[i].push
        elif touches[i].a == body:
            sum = sum - touches[i].push
    return sum
