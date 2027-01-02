"""Ropes in an `EmbedWorld` (ROADMAP 17.97): `physics.rope.Rope` held by the world, with ends named by body handles.

The particles give the rope its shape: they hang, swing and lie on things, and push nothing. What the rope carries goes
through the solver: a rope between two bodies has a `JointKind.rope` joint, which keeps the two points at most the
rope's length apart and does nothing while the rope is slack. An end at a world point or a free end carries nothing.

An end whose body is gone is free from then on; a body that takes the slot later is not taken for it.
"""

from std.math import isfinite, pi
from std.sys import size_of

from embed.entities import LevelMap
from geometry.trig import cos, sin
from geometry.vec import Real, Vec3, cross, dot, length
from physics.body_set import BodyId
from physics.joints6 import Joint6, JointKind
from physics.rigid6 import QuatBody6
from physics.rope import Rope
from physics.serialize import BinReader, BinWriter
from physics.solver6 import ContactScene6
from collision.broadphase import BroadPhase
from collision.world_query import QueryIndex
from embed.world_error import WorldError

comptime MAX_ROPE_SEGMENTS = 4096


enum RopeHold(Equatable, ImplicitlyCopyable, Writable):
    """What holds an end of a rope."""

    case free
    case point  # a point of the world
    case body  # a point of a body

    def code(self) -> Int:
        match self:
            case .free:
                return 0
            case .point:
                return 1
            case .body:
                return 2

    @staticmethod
    def from_code(c: Int) raises WorldError -> Self:
        if c == 0:
            return .free
        if c == 1:
            return .point
        if c == 2:
            return .body
        raise Error("rope: an end is held by 0 (nothing), 1 (a world point) or 2 (a body)")


struct RopeEnd(ImplicitlyCopyable, Movable):
    var hold: RopeHold
    var id: BodyId
    var at: Vec3  # in the body's frame when a body holds it, else in the world (a free end starts there)

    def __init__(out self, hold: RopeHold, id: BodyId, at: Vec3):
        self.hold = hold
        self.id = id
        self.at = Vec3(at[0], at[1], at[2], 0)

    @staticmethod
    def free(p: Vec3) -> Self:
        return Self(.free, BodyId(-1, 0), p)

    @staticmethod
    def point(p: Vec3) -> Self:
        return Self(.point, BodyId(-1, 0), p)

    @staticmethod
    def on(id: BodyId, local: Vec3) -> Self:
        return Self(.body, id, local)


struct RopeSpec(ImplicitlyCopyable, Movable):
    """What a rope is made of; its ends are apart."""

    var length: Real
    var segments: Int
    var mass: Real
    var radius: Real  # of the particles against the colliders, 0 = goes through everything
    var compliance: Real  # 0 = does not stretch
    var break_tension: Real  # N, 0 = never breaks. The catch of a fall counts: 2 kg stopped from 2.5 m/s in 1/60 s is 300 N

    def __init__(
        out self, length: Real, segments: Int, mass: Real, radius: Real = 0, compliance: Real = 0, break_tension: Real = 0
    ):
        self.length = length
        self.segments = segments
        self.mass = mass
        self.radius = radius
        self.compliance = compliance
        self.break_tension = break_tension

    def check(self) raises WorldError:
        if not (self.length > 0) or not isfinite(self.length):
            raise Error("rope: the length must be finite and > 0")
        if self.segments < 1 or self.segments > MAX_ROPE_SEGMENTS:
            raise Error("rope: need 1 to " + String(MAX_ROPE_SEGMENTS) + " segments")
        if not (self.mass > 0) or not isfinite(self.mass):
            raise Error("rope: the mass must be finite and > 0")
        for v in [self.radius, self.compliance, self.break_tension]:
            if not (v >= 0) or not isfinite(v):
                raise Error("rope: radius, compliance and break tension must be finite and >= 0")


def laid(a: Vec3, b: Vec3, spec: RopeSpec, gravity: Vec3) -> List[Vec3]:
    """Where the particles start: on an arc from `a` to `b` whose chords have the length of a segment, hanging down; on a
    straight line when the ends are the rope's length apart or more. A slack rope laid straight would be compressed, and
    its particles fly apart in the first step."""
    var n = spec.segments
    var d = b - a
    var gap = length(d)
    var out = List[Vec3](capacity=n + 1)
    if gap >= spec.length or n < 2:
        for i in range(n + 1):
            out.append(a + d * (Real(i) / Real(n)))
        return out^
    var along = d / gap if gap > 1e-6 else Vec3(1, 0, 0, 0)
    var pull = gravity - along * dot(gravity, along)
    if length(pull) <= 1e-3 * length(gravity):  # the ends are above each other, or nothing pulls
        var side = Vec3(1, 0, 0, 0) if abs(along[0]) < 0.7 else Vec3(0, 0, 1, 0)
        pull = side - along * dot(side, along)
    var down = pull / length(pull)
    # n chords of an arc, each turned by t from the one before, span chord * sin(n t / 2) / sin(t / 2)
    var chord = spec.length / Real(n)
    var lo = Real(0)
    var hi = 2 * Real(pi) / Real(n)
    for _ in range(40):
        var t = (lo + hi) / 2
        if chord * sin(Real(n) * t / 2) > gap * sin(t / 2):
            lo = t
        else:
            hi = t
    var p = a
    out.append(p)
    for i in range(n):
        var t = (Real(n - 1) / 2 - Real(i)) * lo
        p = p + (along * cos(t) + down * sin(t)) * chord
        out.append(p)
    out[n] = b
    return out^


struct WorldRope(Copyable, Movable):
    var spec: RopeSpec
    var ends: List[RopeEnd]  # two
    var rope: Rope
    var joint: Int  # carries the load, -1 for none
    var alive: Bool

    def __init__[BP: BroadPhase](out self, mut sc: ContactScene6[QuatBody6, BP], a: RopeEnd, b: RopeEnd, spec: RopeSpec, gravity: Vec3) raises WorldError:
        """Laid between its ends (`laid`). Raises, with nothing changed, for a bad spec, a body that is not there, and a
        dynamic body on a rope whose other end is a world point: nothing would hold it."""
        spec.check()
        var ends = [a, b]
        var p = List[Vec3]()
        var movable = 0
        for e in ends:
            if not (isfinite(e.at[0]) and isfinite(e.at[1]) and isfinite(e.at[2])):
                raise Error("rope: an end is not finite")
            if e.hold != RopeHold.body:
                p.append(e.at)
                continue
            if not sc.bset.is_valid(e.id):
                raise WorldError(.stale, "rope: stale or unknown body handle")
            p.append(sc.bset.bodies[e.id.index()].act(e.at))
            movable += Int(sc.bset.is_dynamic(e.id.index()))
        if movable > 0 and (a.hold == RopeHold.point or b.hold == RopeHold.point):
            raise Error("rope: a world point cannot carry a body; hang the rope from a static one")
        self.spec = spec
        self.ends = [a, b]
        self.joint = -1
        self.alive = True
        self.rope = Rope(p[0], p[1], spec.segments, spec.mass, spec.compliance, spec.radius, spec.length)
        self._lay(p[0], p[1], gravity)
        if a.hold == RopeHold.body and b.hold == RopeHold.body and a.id != b.id and movable > 0:
            self.joint = sc.add_joint(Joint6.rope(a.id.index(), b.id.index(), a.at, b.at, spec.length))
            if spec.break_tension > 0:
                sc.set_joint_break(self.joint, spec.break_tension, Real.max)
            self._wake(sc)
        else:
            self._unjoin()
        for e in range(2):
            self._hold(e)

    def _hold(mut self, e: Int):
        """Tell the particles what holds end `e`."""
        var i = 0 if e == 0 else len(self.rope.x) - 1
        var held = self.ends[e].hold != RopeHold.free
        self.rope.w[i] = 0 if held else Real(len(self.rope.x)) / self.spec.mass
        self.rope.end_body[e] = self.ends[e].id.index() if self.ends[e].hold == RopeHold.body else -1
        self.rope.end_local[e] = self.ends[e].at

    def _wake[BP: BroadPhase](self, mut sc: ContactScene6[QuatBody6, BP]) raises WorldError:
        for e in self.ends:
            if e.hold == RopeHold.body and sc.bset.is_valid(e.id):
                sc.wake(e.id)

    def is_cut(self) -> Bool:
        for c in self.rope.cut:
            if c:
                return True
        return False

    def _unjoin(mut self):
        self.joint = -1
        self.rope.break_tension = self.spec.break_tension if self.spec.break_tension > 0 else Real.max

    def _snap(mut self):
        self.rope.cut[len(self.rope.cut) // 2] = True
        self._unjoin()

    def unload[BP: BroadPhase](mut self, mut sc: ContactScene6[QuatBody6, BP]) raises WorldError:
        """Take the load off: the bodies are not tied any more, and wake."""
        if self.joint < 0:
            return
        if sc.joints[self.joint].kind != JointKind.broken:
            sc.remove_joint(self.joint)
        self._unjoin()
        self._wake(sc)

    def cut[BP: BroadPhase](mut self, mut sc: ContactScene6[QuatBody6, BP], segment: Int) raises WorldError:
        if segment < 0 or segment >= len(self.rope.cut):
            raise Error("cut_rope: no such segment")
        self.rope.cut[segment] = True
        self.unload(sc)

    def settle[BP: BroadPhase](mut self, sc: ContactScene6[QuatBody6, BP]):
        """Let go of a body that is gone, and part when the joint has broken or was removed."""
        for e in range(2):
            if self.ends[e].hold == RopeHold.body and not sc.bset.is_valid(self.ends[e].id):
                self.ends[e] = RopeEnd.free(Vec3(0, 0, 0, 0))
                self._hold(e)
                self._unjoin()  # the joint went with the body
        if self.joint >= 0 and sc.joints[self.joint].kind == JointKind.broken:
            self._snap()

    def same_edit(self, o: Self) -> Bool:
        """Does an editor see the same rope? Where its particles are does not count."""
        if self.alive != o.alive:
            return False
        if not self.alive:
            return True
        for e in range(2):
            ref a = self.ends[e]
            ref b = o.ends[e]
            if a.hold != b.hold or a.id != b.id or (a.hold != RopeHold.free and a.at != b.at):
                return False
        return self.joint == o.joint and self.rope.cut == o.rope.cut

    def fit[BP: BroadPhase](mut self, sc: ContactScene6[QuatBody6, BP], dt: Real, gravity: Vec3):
        """Lay the particles anew when what holds an end is somewhere its speed cannot have brought it: it was teleported,
        or an undo put back a rope from another time. Dragged there within a tick they would get hundreds of m/s."""
        var last = len(self.rope.x) - 1
        var p = [self.rope.x[0], self.rope.x[last]]
        var far = False
        for e in range(2):
            if self.ends[e].hold != RopeHold.body:
                continue
            ref b = sc.bset.bodies[self.ends[e].id.index()]
            var q = b.act(self.ends[e].at)
            var speed = length(b.vel + cross(b.omega, q - b.pos))
            far = far or length(q - p[e]) > self.rope.rest[0] + 2 * speed * dt
            p[e] = q
        if not far:
            return
        for e in range(2):
            if self.ends[e].hold == RopeHold.free:  # it goes along as it hangs
                var by = p[1 - e] - self.rope.x[0 if e == 1 else last]
                for k in range(last + 1):
                    self.rope.x[k] = self.rope.x[k] + by
                    self.rope.v[k] = Vec3(0, 0, 0, 0)
                return
        self._lay(p[0], p[1], gravity)

    def _lay(mut self, a: Vec3, b: Vec3, gravity: Vec3):
        self.rope.x = laid(a, b, self.spec, gravity)
        self.rope.prev = self.rope.x.copy()
        for k in range(len(self.rope.v)):
            self.rope.v[k] = Vec3(0, 0, 0, 0)

    def bytes(self) -> Int:
        return size_of[Self]() + len(self.rope.x) * (2 * size_of[Vec3]() + 2 * size_of[Real]())

    def step[BP: BroadPhase](mut self, mut sc: ContactScene6[QuatBody6, BP], near: QueryIndex, dt: Real, gravity: Vec3) raises WorldError:
        """`near` indexes the bodies where they are now."""
        self.settle(sc)
        self.fit(sc, dt, gravity)
        self.rope.step_with(sc, near, dt, gravity, glide=True)
        if self.rope.health().nonfinite > 0:
            _ = self.rope.quarantine()

    def shift(mut self, d: Vec3):
        """The world's origin moved by `d`."""
        for i in range(len(self.rope.x)):
            self.rope.x[i] = self.rope.x[i] - d
            self.rope.prev[i] = self.rope.prev[i] - d
        for e in range(2):
            if self.ends[e].hold != RopeHold.body:
                self.ends[e].at = self.ends[e].at - d

    def kept(self, m: LevelMap, loose: Bool = False) raises WorldError -> Optional[Self]:
        """This rope with the bodies renumbered by `m`, or nothing when one of its ends is not on a body that is in `m`;
        with `loose` an end may also be free or at a point of the world."""
        if not self.alive:
            return None
        var out = self.copy()
        for e in range(2):
            var h = Int64(self.ends[e].id.slot) | (Int64(self.ends[e].id.gen) << 32)
            if loose and self.ends[e].hold != RopeHold.body:
                continue
            if self.ends[e].hold != RopeHold.body or h not in m.bodies:
                return None
            var now = m.bodies[h]
            out.ends[e].id = BodyId(Int(now & 0xFFFFFFFF), UInt32(now >> 32))
            out._hold(e)
        if self.joint >= 0:
            out.joint = m.joints[self.joint]
            if out.joint < 0:  # the host removed it since the last tick
                out._snap()
        return out^

    def write(self, mut w: BinWriter):
        w.wi(Int(self.alive))
        if not self.alive:
            return
        w.wf(self.spec.length)
        w.wi(self.spec.segments)
        w.wf(self.spec.mass)
        w.wf(self.spec.radius)
        w.wf(self.spec.compliance)
        w.wf(self.spec.break_tension)
        for e in self.ends:
            w.wi(e.hold.code())
            w.wi(e.id.slot)
            w.wi(Int(e.id.gen))
            w.wv(e.at)
        w.wi(self.joint)
        self.rope.write_state(w)

    def __init__(out self, *, gone: Bool):
        """The place of a rope that was removed: numbers of ropes are not used again."""
        self.spec = RopeSpec(1, 1, 1)
        self.ends = [RopeEnd.free(Vec3(0, 0, 0, 0)), RopeEnd.free(Vec3(0, 0, 0, 0))]
        self.rope = Rope(Vec3(0, 0, 0, 0), Vec3(1, 0, 0, 0), 1, 1)
        self.joint = -1
        self.alive = not gone

    @staticmethod
    def read[BP: BroadPhase](sc: ContactScene6[QuatBody6, BP], mut r: BinReader) raises WorldError -> Self:
        var out = Self(gone=True)
        var live = r.ri()
        if live == 0:
            return out^
        if live != 1:
            raise Error("load: bad rope")
        var length = r.rf()
        var segments = r.ri()
        var mass = r.rf()
        var radius = r.rf()
        var compliance = r.rf()
        out.spec = RopeSpec(length, segments, mass, radius, compliance, r.rf())
        out.spec.check()
        out.alive = True
        for e in range(2):
            var hold = RopeHold.from_code(r.ri())
            var slot = r.ri()
            var gen = r.ri()
            if gen < 0 or gen > Int(UInt32.max) or slot < -1 or slot >= len(sc.bset):
                raise Error("load: bad rope end")
            out.ends[e] = RopeEnd(hold, BodyId(slot, UInt32(gen)), r.rv())
        out.joint = r.ri()
        if out.joint < -1 or out.joint >= len(sc.joints):
            raise Error("load: bad rope joint")
        out.rope = Rope(Vec3(0, 0, 0, 0), Vec3(1, 0, 0, 0), segments, mass, compliance, radius, length)
        if out.joint < 0:
            out._unjoin()
        for e in range(2):
            out._hold(e)
        out.rope.read_state(r)
        return out^
