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

from std.math import sqrt
from geometry.vec import Real, Vec3, dot

enum ContactPhase(Equatable, ImplicitlyCopyable, Writable):
    """What happened to a contact this step. `code` is the number in the C-ABI records (`EVENT_*`)."""

    case began
    case stay
    case ended

    def code(self) -> Int:
        match self:
            case .began:
                return 0
            case .stay:
                return 1
            case .ended:
                return 2

    @staticmethod
    def from_code(code: Int) -> Optional[Self]:
        match code:
            case 0:
                return Self.began
            case 1:
                return Self.stay
            case 2:
                return Self.ended
            case _:
                return None


struct ContactEvent(Copyable, ImplicitlyCopyable, Movable):
    """One transition in the contact set. `feat` is the triangle index for mesh contacts and 0 otherwise, the same
    sub-key the warm-start cache uses: a crate sliding along a floor genuinely
    begins and ends contact with each triangle in turn, and collapsing that to
    one event per body pair would report a single unbroken touch."""

    var a: Int
    var b: Int
    var feat: Int
    var kind: ContactPhase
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
    # who touched whom, as of this step, sensors and ENDED included
    var layer_a: UInt32  # `ColliderSet.category` of a and of b
    var layer_b: UInt32
    var material_a: Int  # surface material id of the touched triangle of a (`ColliderSet.material`); -1 for none
    var material_b: Int

    def __init__(out self, a: Int, b: Int, feat: Int, kind: ContactPhase):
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
        self.layer_a = 0
        self.layer_b = 0
        self.material_a = -1
        self.material_b = -1


def pack_key(a: Int, b: Int, feat: Int) -> Int:
    """(body, body, feature) packed into one Int so the frame-to-frame diff is
    a sorted-list merge. 21 bits each: 2M bodies, 2M triangles per mesh."""
    return (a << 42) | (b << 21) | feat


def _unpack_event(key: Int, kind: ContactPhase) -> ContactEvent:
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
            out.append(_unpack_event(cur[i], ContactPhase.began))
            i += 1
        elif i >= len(cur) or cur[i] > prev[j]:
            out.append(_unpack_event(prev[j], ContactPhase.ended))
            j += 1
        else:
            out.append(_unpack_event(cur[i], ContactPhase.stay))
            i += 1
            j += 1


def impacts(events: List[ContactEvent], min_impulse: Real) -> List[ContactEvent]:
    """The BEGAN events whose impulse exceeds `min_impulse` (ROADMAP 17.49):
    the hits worth a sound or a damage rule, without a stateful filter."""
    var out = List[ContactEvent]()
    for i in range(len(events)):
        if events[i].kind == ContactPhase.began and events[i].impulse > min_impulse:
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
    var extra: Vec3  # what `take_out` took from `push`, and from `impulse`
    var extra_impulse: Real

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
        self.extra = Vec3(0, 0, 0, 0)
        self.extra_impulse = 0

    def put_back(mut self):
        """Undoes `take_out`: what the solver computed."""
        self.push = self.push + self.extra
        self.impulse += self.extra_impulse
        self.extra = Vec3(0, 0, 0, 0)
        self.extra_impulse = 0

    def key(self) -> Int:
        return pack_key(self.a & 0x1FFFFF, self.b & 0x1FFFFF, self.feat)

    def add(mut self, o: Self):
        """Counts another touch of the same key in: point, normal and slide
        are those of the larger impulse."""
        if o.impulse > self.impulse:
            self.point = o.point
            self.normal = o.normal
            self.tvel = o.tvel
        self.impulse += o.impulse
        self.push = self.push + o.push
        self.extra = self.extra + o.extra
        self.extra_impulse += o.extra_impulse
        self.approach = max(self.approach, o.approach)
        self.sure = self.sure or o.sure

    def flipped(self) -> Self:
        var t = self
        t.a = self.b
        t.b = self.a
        t.normal = -self.normal
        t.tvel = -self.tvel
        t.push = -self.push
        t.extra = -self.extra
        return t


def take_out(mut touches: List[Touch], over: List[Vec3], gives: List[Bool], gravity: Vec3):
    """Takes the weight that scaled masses add out of the reports. A solver
    that lets a light body act as a heavier one (`max_mass_ratio`) holds it up
    with more than its weight: `over[i]` is that upward impulse of body i in
    this step, and what it rests on got it too. `gives[i]`: body i is dynamic.

    As `physics.solver6.ContactScene6._report_excess`: each touch that holds a
    body up against `gravity` is an edge from that body to the one that holds
    it. From the top down, what a body has too much (its own and what came
    from above) leaves through its edges, each in proportion to what it holds.
    An edge never gives more than it holds. In a ring of bodies that hold one
    another up the one with the lowest number goes first."""
    var g = sqrt(dot(gravity, gravity))
    var any = False
    for i in range(len(over)):
        any = any or (gives[i] and (over[i][0] != 0 or over[i][1] != 0 or over[i][2] != 0))
    if g == 0 or not any:
        return
    var up = gravity * (Real(-1) / g)
    var n = len(over)
    var nt = len(touches)
    var head = List[Int](length=n, fill=-1)  # first edge of a body, an edge is a touch
    var next = List[Int](length=nt, fill=-1)
    var holds = List[Real](length=nt, fill=0)
    var sum = List[Real](length=n, fill=0)
    var above = List[Int](length=n, fill=0)
    for k in range(nt):
        var t = touches[k]
        var s = dot(t.push, up)
        var top = t.b if s > 0 else t.a
        var low = t.a if s > 0 else t.b
        if t.sensor or s == 0 or top < 0 or not gives[top]:
            continue
        holds[k] = abs(s)
        next[k] = head[top]
        head[top] = k
        sum[top] += holds[k]
        if low >= 0 and gives[low]:
            above[low] += 1
    var queue = List[Int](capacity=n)
    for i in range(n):
        if gives[i] and above[i] == 0:
            queue.append(i)
    var much = over.copy()
    var done = List[Bool](length=n, fill=False)
    var at = 0
    var ring = 0
    while True:
        var i: Int
        if at < len(queue):
            i = queue[at]
            at += 1
        else:
            while ring < n and (done[ring] or not gives[ring]):
                ring += 1
            if ring == n:
                break
            i = ring
        if done[i]:
            continue
        done[i] = True
        var k = head[i]
        while k >= 0:
            var low = touches[k].a if touches[k].b == i else touches[k].b
            var part = much[i] * (holds[k] / sum[i])
            var size = dot(part, up)
            if size > holds[k]:
                part = part * (holds[k] / size)
            # `push` is the impulse on b
            var on_b = part if touches[k].b == i else -part
            touches[k].extra = on_b
            touches[k].push = touches[k].push - on_b
            touches[k].extra_impulse = min(dot(on_b, touches[k].normal), touches[k].impulse)
            touches[k].impulse -= touches[k].extra_impulse
            if low >= 0 and gives[low]:
                much[low] = much[low] + part
                above[low] -= 1
                if above[low] == 0:
                    queue.append(low)
            k = next[k]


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
        first) and returns the touches that count, in key order too, one per
        pair and feature: several of one key are added up.

        The contacts of sleeping bodies are those the last call returned, so
        they come in key order at the end of `touches`. Only what comes before
        that sorted end is sorted; then both are walked beside the keys of the
        last step. (`tests/test_touch_log.mojo` has the version with two
        dictionaries, which looked every contact up in each step.)"""
        events.clear()
        for i in range(len(self.gone)):
            _append_ended(events, self.gone[i], self.gone_peaks[i])
        self.gone.clear()
        self.gone_peaks.clear()
        var n = len(touches)
        var keys = List[Int](capacity=n)
        for i in range(n):
            keys.append(touches[i].key())
        var run = max(n - 1, 0)  # first of the sorted end
        while run > 0 and keys[run - 1] <= keys[run]:
            run -= 1
        var front = List[_Keyed](capacity=run)
        for i in range(run):
            front.append(_Keyed(keys[i], i))
        sort(front, _cmp_keyed)
        var out = List[Touch](capacity=n)
        var cur = List[Int](capacity=n)
        var peaks = List[Real](capacity=n)
        var p = 0  # in `front`
        var q = run  # in the sorted end
        var o = 0  # in the keys of the last step
        while p < run or q < n:
            var i = q
            if p < run and (q >= n or front[p].key <= keys[q]):
                i = front[p].i
                p += 1
            else:
                q += 1
            var k = keys[i]
            var t = touches[i]
            while True:
                if p < run and front[p].key == k:
                    t.add(touches[front[p].i])
                    p += 1
                elif q < n and keys[q] == k:
                    t.add(touches[q])
                    q += 1
                else:
                    break
            while o < len(self.keys) and self.keys[o] < k:
                _append_ended(events, self.keys[o], self.peaks[o])
                o += 1
            var before = o < len(self.keys) and self.keys[o] == k
            if not before and not t.sure:
                continue
            var ev = _unpack_event(k, ContactPhase.stay if before else ContactPhase.began)
            ev.a = t.a
            ev.b = t.b
            ev.impulse = t.impulse
            ev.force = t.impulse / dt
            ev.point = t.point
            ev.normal = t.normal
            ev.approach = t.approach
            ev.tvel = t.tvel
            ev.peak = max(self.peaks[o] if before else Real(0), t.impulse)
            o += Int(before)
            events.append(ev)
            out.append(t)
            cur.append(k)
            peaks.append(ev.peak)
        while o < len(self.keys):
            _append_ended(events, self.keys[o], self.peaks[o])
            o += 1
        self.keys = cur^
        self.peaks = peaks^
        return out^


@fieldwise_init
struct _Keyed(Copyable, ImplicitlyCopyable, Movable):
    var key: Int
    var i: Int


def _cmp_keyed(a: _Keyed, b: _Keyed) -> Bool:
    return a.key < b.key or (a.key == b.key and a.i < b.i)


def _append_ended(mut events: List[ContactEvent], key: Int, peak: Real):
    var ev = _unpack_event(key, ContactPhase.ended)
    if ev.a >= _GRID_FIRST:
        ev.a -= 0x200000
    if ev.b >= _GRID_FIRST:
        ev.b -= 0x200000
    ev.peak = peak
    events.append(ev)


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
