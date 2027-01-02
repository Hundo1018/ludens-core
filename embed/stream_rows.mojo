"""What an `EmbedWorld` keeps of the parts of it that are not loaded (ROADMAP 17.97, slice 10). `embed.partition` decides
what comes and goes; this is the state behind it, which `EmbedWorld.save` carries."""

from collision.collider_set import ColliderRow
from embed.entities import NO_ENTITY
from ecs.relations import CHILD_OF
from gameplay.large_world import WorldPos
from physics.serialize import BinReader, BinWriter
from std.math import isfinite
from std.memory import OwnedPointer
from embed.world_error import WorldError


@fieldwise_init
struct StreamSpec(Copyable, ImplicitlyCopyable, Movable):
    """When things come and go, by their distance to the nearest observer. What only moves freely and is small loads
    within `load_radius` and goes beyond `unload_radius`. Everything else, which can carry it, loads earlier and goes
    later: `gap` = the difference of the two is added once and twice (`embed.partition`)."""

    var load_radius: Float64
    var unload_radius: Float64
    var budget: Int  # bodies loaded per `stream` call at most, 0 = no limit; a group is never split
    var vertical: Bool  # the distance counts height; else only x and z

    def __init__(out self, load_radius: Float64, unload_radius: Float64):
        self = Self(load_radius, unload_radius, 0, False)

    def gap(self) -> Float64:
        return self.unload_radius - self.load_radius

    def check(self) raises WorldError:
        if not (self.load_radius > 0) or not (self.unload_radius > self.load_radius) or not isfinite(self.unload_radius):
            raise Error("streaming: need 0 < load radius < unload radius, both finite")
        if self.budget < 0:
            raise Error("streaming: the budget must be >= 0")


@fieldwise_init
struct WorldBox(Copyable, ImplicitlyCopyable, Movable):
    """A box in the world, f64."""

    var lo: WorldPos
    var hi: WorldPos

    def distance2(self, p: WorldPos, vertical: Bool) -> Float64:
        var x = max(self.lo.x - p.x, 0.0, p.x - self.hi.x)
        var y = max(self.lo.y - p.y, 0.0, p.y - self.hi.y) if vertical else 0.0
        var z = max(self.lo.z - p.z, 0.0, p.z - self.hi.z)
        return x * x + y * y + z * z

    def over(self, o: Self) -> Bool:
        """They overlap seen from above."""
        return self.lo.x <= o.hi.x and o.lo.x <= self.hi.x and self.lo.z <= o.hi.z and o.lo.z <= self.hi.z

    def width(self, vertical: Bool) -> Float64:
        var x = self.hi.x - self.lo.x
        var y = self.hi.y - self.lo.y if vertical else 0.0
        var z = self.hi.z - self.lo.z
        return (x * x + y * y + z * z) ** 0.5

    def finite(self) -> Bool:
        return (
            isfinite(self.lo.x) and isfinite(self.lo.y) and isfinite(self.lo.z)
            and isfinite(self.hi.x) and isfinite(self.hi.y) and isfinite(self.hi.z)
        )


enum GroupKind(Equatable, ImplicitlyCopyable, Writable):
    """Loaded in this order: what carries before what is carried."""

    case fixed  # nothing in it is moved by the solver
    case wide  # moved, but it also has bodies that are not, or is wider than the gap
    case small

    def code(self) -> Int:
        match self:
            case .fixed:
                return 0
            case .wide:
                return 1
            case .small:
                return 2

    @staticmethod
    def from_code(c: Int) -> Optional[Self]:
        if c == 0:
            return Self.fixed
        if c == 1:
            return Self.wide
        if c == 2:
            return Self.small
        return None


@fieldwise_init
struct ParcelLink(Copyable, ImplicitlyCopyable, Movable):
    """An edge between entity `mine` of a parcel (its place in the parcel) and one outside of it."""

    var rel: Int
    var mine: Int
    var outgoing: Bool  # `mine` is the source
    var parcel: Int  # the parcel the other one is in, -1 for the world
    var other: Int64  # its place in that parcel, or its handle


struct ParcelContents(Copyable, Movable):
    var origin: WorldPos  # of the world the bytes were saved from
    var bytes: List[UInt8]  # `EmbedWorld.save`
    var material: List[UInt32]  # by body: what `save` does not carry
    var links: List[ParcelLink]
    # where the vertices of its bodies are in the scene's tables, when it was in this scene: they are used again. Not saved
    var rows: List[ColliderRow]

    def __init__(out self, origin: WorldPos, var bytes: List[UInt8]):
        self.origin = origin
        self.bytes = bytes^
        self.material = List[UInt32]()
        self.links = List[ParcelLink]()
        self.rows = List[ColliderRow]()


struct Parcel(Copyable, Movable):
    """A group that is not loaded: a small world of its own, saved. Every call looks at the box of every parcel, so the
    rest is behind a pointer."""

    var id: Int
    var kind: GroupKind
    var box: WorldBox
    var bodies: Int
    var back: Bool  # loaded in this very call; `StreamState.settle` takes it off the list
    var has: OwnedPointer[ParcelContents]

    def __init__(out self, id: Int, kind: GroupKind, box: WorldBox, origin: WorldPos, var bytes: List[UInt8]):
        self.id = id
        self.kind = kind
        self.box = box
        self.bodies = 0
        self.back = False
        self.has = OwnedPointer(ParcelContents(origin, bytes^))

    def __init__(out self, *, copy: Self):
        self.id = copy.id
        self.kind = copy.kind
        self.box = copy.box
        self.bodies = copy.bodies
        self.back = copy.back
        self.has = OwnedPointer(copy.has[].copy())


@fieldwise_init
struct StreamEvent(Copyable, Movable):
    """A group came or went in the last `stream` call."""

    var tick: Int
    var parcel: Int  # given when it went, the same when it comes back
    var loaded: Bool
    # the handles and numbers it has now, or had until now; each in the same order both times
    var entities: List[Int64]
    var joints: List[Int]
    var ropes: List[Int]
    var cloths: List[Int]

    def handle(self, place: Int64) -> Int64:
        """Of its entity number `place`, or `NO_ENTITY`."""
        return self.entities[Int(place)] if place >= 0 and Int(place) < len(self.entities) else NO_ENTITY


struct StreamState(Copyable, Movable):
    var on: Bool
    var spec: StreamSpec
    var next_id: Int
    var parcels: List[Parcel]  # in the order of their ids
    # places that unloading left empty; only loading uses them again, so a number the host holds is not given out twice
    var joints: List[Int]
    var ropes: List[Int]
    var cloths: List[Int]
    var events: List[StreamEvent]  # of the last `stream` call

    def __init__(out self):
        self.on = False
        self.spec = StreamSpec(1, 2)
        self.next_id = 0
        self.parcels = List[Parcel]()
        self.joints = List[Int]()
        self.ropes = List[Int]()
        self.cloths = List[Int]()
        self.events = List[StreamEvent]()

    def is_empty(self) -> Bool:
        """Nothing to save."""
        return not self.on and self.next_id == 0

    def find(self, id: Int) -> Int:
        """The place of parcel `id`, -1 when it is loaded or never was."""
        var lo = 0
        var hi = len(self.parcels)
        while lo < hi:
            var m = (lo + hi) // 2
            if self.parcels[m].id < id:
                lo = m + 1
            else:
                hi = m
        return lo if lo < len(self.parcels) and self.parcels[lo].id == id else -1

    def settle(mut self, went: Dict[Int64, Tuple[Int, Int]], came: Dict[Int, Int]):
        """After a call: links name what went (handle -> parcel and place) by its parcel, and what came (parcel -> its
        event) by its handle; what came is off the list."""
        for ref p in self.parcels:
            for ref l in p.has[].links:
                if l.parcel < 0:
                    if case .some(to) = went.find(l.other):
                        l.parcel = to[0]
                        l.other = Int64(to[1])
                elif case .some(k) = came.find(l.parcel):
                    l.parcel = -1
                    l.other = self.events[k].handle(l.other)
        if len(came) > 0:
            var stay = List[Parcel](capacity=len(self.parcels) - len(came))
            var all_ = List[Parcel]()
            swap(all_, self.parcels)
            for var p in all_^:
                if not p.back:
                    stay.append(p^)
            self.parcels = stay^

    def bytes(self) -> Int:
        var n = 0
        for p in self.parcels:
            n += len(p.has[].bytes) + 4 * len(p.has[].material)
        return n

    def write(self, mut w: BinWriter):
        w.wi(Int(self.on) + 2 * Int(self.spec.vertical))
        _wd(w, self.spec.load_radius)
        _wd(w, self.spec.unload_radius)
        w.wi(self.spec.budget)
        w.wi(self.next_id)
        for l in [self.joints.copy(), self.ropes.copy(), self.cloths.copy()]:
            w.wi(len(l))
            for x in l:
                w.wi(x)
        w.wi(len(self.parcels))
        for p in self.parcels:
            w.wi(p.id)
            w.wi(p.kind.code())
            w.wi(p.bodies)
            for q in [p.box.lo, p.box.hi, p.has[].origin]:
                _wd(w, q.x)
                _wd(w, q.y)
                _wd(w, q.z)
            w.wi(len(p.has[].material))
            for m in p.has[].material:
                w.wi(Int(m))
            w.wi(len(p.has[].links))
            for l in p.has[].links:
                w.wi(l.rel)
                w.wi(l.mine)
                w.wi(Int(l.outgoing))
                w.wi(l.parcel)
                w.wi(Int(l.other))
            w.wi(len(p.has[].bytes))
            w.b.extend(p.has[].bytes.copy())

    @staticmethod
    def read(mut r: BinReader, joints: Int, ropes: Int, cloths: Int) raises WorldError -> Self:
        """`joints`, `ropes`, `cloths`: how many the world has."""
        var out = Self()
        var bits = _below(r, 4)
        out.on = bits & 1 != 0
        out.spec.vertical = bits & 2 != 0
        out.spec.load_radius = _rd(r)
        out.spec.unload_radius = _rd(r)
        out.spec.budget = r.ri()
        out.spec.check()
        out.next_id = _below(r, 1 << 53)
        for k in range(3):
            var most = [joints, ropes, cloths][k]
            var l = List[Int]()
            for _ in range(_count(r, 8)):
                l.append(_below(r, most))
            if k == 0:
                out.joints = l^
            elif k == 1:
                out.ropes = l^
            else:
                out.cloths = l^
        var last = -1
        for _ in range(_count(r, 8)):
            var id = _below(r, out.next_id)
            if id <= last:
                raise Error("load: unloaded parts out of order")
            last = id
            guard case .some(kind) = GroupKind.from_code(r.ri()) else:
                raise Error("load: bad kind of an unloaded part")
            var n = _below(r, 1 << 31)
            var at = List[WorldPos]()
            for _ in range(3):
                var x = _rd(r)
                var y = _rd(r)
                at.append(WorldPos(x, y, _rd(r)))
            var p = Parcel(id, kind, WorldBox(at[0], at[1]), at[2], List[UInt8]())
            if not p.box.finite() or not WorldBox(at[2], at[2]).finite():
                raise Error("load: an unloaded part is nowhere")
            p.bodies = n
            for _ in range(_count(r, 8)):
                p.has[].material.append(UInt32(_below(r, 1 << 32)))
            for _ in range(_count(r, 40)):
                var rel = _below(r, 1 << 28)
                if rel == CHILD_OF:
                    raise Error("load: an unloaded part has a parent outside of it")
                var mine = _below(r, 1 << 31)
                var outgoing = _below(r, 2) == 1
                var parcel = r.ri()
                if parcel < -1 or parcel >= out.next_id:
                    raise Error("load: bad link of an unloaded part")
                p.has[].links.append(ParcelLink(rel, mine, outgoing, parcel, Int64(r.ri())))
            var size = _count(r, 1)
            p.has[].bytes = List[UInt8](capacity=size)
            p.has[].bytes.extend(Span(r.d)[r.at : r.at + size])
            r.at += size
            out.parcels.append(p^)
        return out^


def _wd(mut w: BinWriter, x: Float64):
    w.wi(Int(x.to_bits()))


def _rd(mut r: BinReader) raises WorldError -> Float64:
    var u = UInt64(r.ri())
    return Pointer(to=u).unsafe_bitcast[Float64]()[]


def _below(mut r: BinReader, most: Int) raises WorldError -> Int:
    var n = r.ri()
    if n < 0 or n >= most:
        raise Error("load: bad number of an unloaded part")
    return n


def _count(mut r: BinReader, each: Int) raises WorldError -> Int:
    var n = r.ri()
    if n < 0 or n > (len(r.d) - r.at) // each:
        raise Error("load: length mismatch of an unloaded part")
    return n
