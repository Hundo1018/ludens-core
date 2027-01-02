"""The entities of an `EmbedWorld` (ROADMAP 17.97, slice 2; docs/design/17.97-hierarchy-levels.md).

`EntityLayer` is the ECS world behind `EmbedWorld`'s entity functions: entity ids, `CHILD_OF` edges, the local poses of
entities without a body, and which body slot belongs to which entity. The functions a host calls (`entity_of`,
`spawn_entity`, `despawn_entity`, ...) are on `EmbedWorldOf`, because removing an entity also removes bodies and joints.

A world has no entity layer until the host's first entity call; that call makes one entity per body, in slot order.
Bodies added later, by whatever path, are taken in by the next call that needs them, also in slot order. So a host that
uses no entities pays nothing, and its saves and hashes are the ones from before.

An entity with a body has no pose of its own: the solver's is read. An entity without one keeps a local pose (`Transform`,
scale 1). World poses are composed when asked for, so they cannot be out of date. A static or kinematic body with a
parent also keeps its place in the parent's frame (`BodyLocal`, slice 3); `EmbedWorld` moves it there every tick.

`dim` and `plane` follow docs/design/17.107-dimension-param.md, construction step 5: every entity carries them, and until
`World[D]` is behind `EmbedWorld` the only dimension is 3 and the only plane is -1.
"""

from std.math import isfinite, nan
from ecs.component import ComponentType
from ecs.entity import Entity
from ecs.relations import EdgeAt, MEMBER_OF
from ecs.sparse_backend import SparseSetBackend
from ecs.transform import Transform
from ecs.world import World
from geometry.quat import Quat
from geometry.vec import Real, Vec3
from physics.body_ref import RigidBodyRef
from physics.body_set import BodyId, BodySet
from physics.rigid6 import QuatBody6
from embed.world_error import WorldError

comptime NO_ENTITY: Int64 = -1  # no parent (a root), or no entity
comptime EV_SENT = 3  # `EntityEvent.kind` of an event the host sent; 0 .. 2 are the contact kinds (`EVENT_BEGAN` ..)


@fieldwise_init
struct EntityEvent(Copyable, ImplicitlyCopyable, Movable):
    """Something that happened to entity `target`. A contact is two of them, one for each side."""

    var target: Int64
    var other: Int64  # contact: the entity on the other side; -1 for a sent event, or when that body is gone
    var kind: Int
    var code: Int64  # contact: the feature id; sent: the host's
    var value: Int64  # contact: its place in the frame's contact list, where the impulse is; sent: the host's


struct LevelMap(Copyable, Movable):
    """What `clear_level` renumbered: old handle -> new handle of every entity, body, joint and rope that stayed."""

    var entities: Dict[Int64, Int64]
    var bodies: Dict[Int64, Int64]
    var joints: List[Int]  # by old index; -1 for a joint that went
    var ropes: List[Int]  # the same for ropes
    var cloths: List[Int]  # and for cloths

    def __init__(out self):
        self.entities = Dict[Int64, Int64]()
        self.bodies = Dict[Int64, Int64]()
        self.joints = List[Int]()
        self.ropes = List[Int]()
        self.cloths = List[Int]()


struct EntityWalk(Movable):
    """The deliveries of one tick's events, handed out one at a time by `EmbedWorldOf.next_event`: `ev` reaches `at`."""

    var ev: EntityEvent
    var at: Int64  # the entity it reaches now: the target, then each ancestor, then `NO_ENTITY`, the world itself
    var queue: List[EntityEvent]
    var next_ev: Int
    var path: List[Int64]
    var next_at: Int

    def __init__(out self):
        self.ev = EntityEvent(-1, -1, 0, 0, 0)
        self.at = NO_ENTITY
        self.queue = List[EntityEvent]()
        self.next_ev = 0
        self.path = List[Int64]()
        self.next_at = 0

    def stop(mut self):
        """The event goes no further up. The other side of a contact is another event."""
        self.next_at = len(self.path)


@fieldwise_init
struct EntityTags(ComponentType):
    """64 yes / no marks; what each one means is the host's. Only entities that have one carry the component."""

    comptime ID: Int = 5
    var bits: UInt64


@fieldwise_init
struct EntityPersistent(ComponentType):
    """The entity and everything below it stay when the level is replaced (slice 5)."""

    comptime ID: Int = 6


@fieldwise_init
struct EntityDim(ComponentType):
    """The dimension an entity lives in and the plane it is on (-1 for a 3D entity)."""

    comptime ID: Int = 3
    var dim: Int
    var plane: Int


@fieldwise_init
struct BodyLocal(ComponentType):
    """Where a static or kinematic body is in its parent's frame."""

    comptime ID: Int = 4
    var local: EntityPose
    var at: EntityPose  # the world pose `local` gave when the body was last placed: another one now means it has to move
    var fixed: Bool  # static before it was carried, and static again when let go


@fieldwise_init
struct EntityPose(Copyable, ImplicitlyCopyable, Movable):
    var pos: Vec3
    var rot: Quat

    @no_inline
    def then(self, local: Self) -> Self:
        """The world pose of something at `local` in this frame. Not inlined: with fused multiply-add (arm, macOS) each
        inlined copy may round differently, and "has it moved" compares results of different callers bit for bit."""
        return Self(self.pos + self.rot.rotate(local.pos), self.rot * local.rot)

    def same(self, o: Self) -> Bool:
        """Bit for bit (a NaN is never the same)."""
        return (
            self.pos[0] == o.pos[0] and self.pos[1] == o.pos[1] and self.pos[2] == o.pos[2]
            and self.rot.x == o.rot.x and self.rot.y == o.rot.y and self.rot.z == o.rot.z and self.rot.w == o.rot.w
        )

    def finite(self) -> Bool:
        return (
            isfinite(self.pos[0]) and isfinite(self.pos[1]) and isfinite(self.pos[2])
            and isfinite(self.rot.x) and isfinite(self.rot.y) and isfinite(self.rot.z) and isfinite(self.rot.w)
        )

    def local_of(self, world: Self) -> Self:
        """`world` seen from this frame (the inverse of `then`)."""
        var inv = self.rot.conjugate()
        return Self(inv.rotate(world.pos - self.pos), inv * world.rot)


comptime NOWHERE = EntityPose(Vec3(nan[Real.dtype](), 0, 0, 0), Quat(0, 0, 0, 1))
"""No body was ever placed here: the same as no pose, itself included."""


def _put_pose(mut out: List[UInt64], p: EntityPose):
    for v in [p.pos[0], p.pos[1], p.pos[2], p.rot.x, p.rot.y, p.rot.z, p.rot.w]:
        out.append(UInt64(Float64(v).to_bits()))


def pack_entity(e: Entity) -> Int64:
    return Int64(e.id) | (Int64(e.gen) << 32)


struct FollowPlan(Movable):
    """The carried bodies and everything above them, parents first, in arrays: derived from the layer, never saved."""

    var ok: Bool  # still what the layer says
    var quiet: Bool  # nothing here moved in the last tick, and nothing was changed since
    var ent: List[Entity]
    var up: List[Int]  # index of the parent here, -1 for the top of a chain
    var slot: List[Int]  # body slot, -1 for an entity without one
    var carried: List[Bool]  # follows `up`; otherwise a body is where the solver has it
    var local: List[EntityPose]
    var at: List[EntityPose]  # `BodyLocal.at` of a carried body
    var pose: List[EntityPose]  # scratch of `EmbedWorld._place`
    var base: List[Int]  # the body slot the chain hangs on, -1 for none
    var index: Dict[Int, Int]  # entity id -> index, for entities without a body

    def __init__(out self):
        self.ok = False
        self.quiet = False
        self.ent = List[Entity]()
        self.up = List[Int]()
        self.slot = List[Int]()
        self.carried = List[Bool]()
        self.local = List[EntityPose]()
        self.at = List[EntityPose]()
        self.pose = List[EntityPose]()
        self.base = List[Int]()
        self.index = Dict[Int, Int]()


struct EntityLayer(Movable):
    comptime Backend = SparseSetBackend[Transform, RigidBodyRef, EntityDim, BodyLocal, EntityTags, EntityPersistent]
    var on: Bool
    var ecs: World[Self.Backend]
    var of_slot: List[Entity]  # body slot -> its entity, Entity(-1, -1) for none
    var plan: FollowPlan
    var sent: List[EntityEvent]  # sent by the host and not taken by `entity_events` yet

    def __init__(out self):
        self.plan = FollowPlan()
        self.sent = List[EntityEvent]()
        self.on = False
        self.ecs = World[Self.Backend]()
        self.of_slot = List[Entity]()

    def unpack(self, h: Int64) -> Entity:
        """`Entity(-1, -1)` for a value that was never a handle."""
        if h < 0:
            return Entity(-1, -1)
        return Entity(Int(h & 0xFFFFFFFF), Int(h >> 32))

    def body(self, e: Entity) -> BodyId:
        """The body of a live entity, or a `BodyId` with slot -1."""
        if self.ecs.has[RigidBodyRef](e):
            return self.ecs.get[RigidBodyRef](e).id
        return BodyId(-1, 0)

    def slot_entity(self, slot: Int) -> Entity:
        """The entity last linked to body slot `slot`. That body may be gone, and another one in its place (`entity_of`)."""
        return self.of_slot[slot] if slot < len(self.of_slot) else Entity(-1, -1)

    def entity_of(self, id: BodyId) -> Entity:
        """The entity of body `id`, `Entity(-1, -1)` when it has none yet."""
        var e = self.slot_entity(id.index())
        return e if e.id >= 0 and self.body(e).gen == id.gen else Entity(-1, -1)

    def spawn(mut self, dim: Int, plane: Int) -> Entity:
        var e = self.ecs.spawn()
        self.ecs.set(e, EntityDim(dim, plane))
        return e

    def adopt(mut self, id: BodyId):
        """Make the entity of a body that has none."""
        var e = self.spawn(3, -1)
        self.link(e, id)

    def link(mut self, e: Entity, id: BodyId):
        self.ecs.set(e, RigidBodyRef(id))
        while len(self.of_slot) <= id.index():
            self.of_slot.append(Entity(-1, -1))
        self.of_slot[id.index()] = e

    def unlink(mut self, slot: Int):
        if slot < len(self.of_slot):
            self.of_slot[slot] = Entity(-1, -1)

    def set_local(mut self, e: Entity, p: EntityPose):
        self.ecs.set(e, Transform.at(p.pos).with_rotation(p.rot))
        if self.plan.ok:
            var k = self.plan.index.get(e.id, -1)
            if k >= 0:
                self.plan.local[k] = p
                self.plan.quiet = False

    def tags(self, e: Entity) -> UInt64:
        return self.ecs.get[EntityTags](e).bits if self.ecs.has[EntityTags](e) else 0

    def set_tags(mut self, e: Entity, bits: UInt64):
        if bits != 0:
            self.ecs.set(e, EntityTags(bits))
        elif self.ecs.has[EntityTags](e):
            self.ecs.remove[EntityTags](e)

    def set_carried(mut self, e: Entity, b: BodyLocal):
        self.ecs.set(e, b)
        self.plan.ok = False

    def follows(self, e: Entity, bset: BodySet[QuatBody6]) -> Bool:
        """Whether the body of `e` goes where its parent goes. One that was made dynamic through the scene does not, also
        before the world takes note of that (`EmbedWorld._make_plan`)."""
        return self.ecs.has[BodyLocal](e) and not bset.is_dynamic(self.body(e).index())

    def make_plan(mut self) raises WorldError:
        var out = FollowPlan()
        var n = len(self.ecs.backend.gens)
        var where = List[Int](length=n, fill=-1)
        for e in self.ecs.query1[BodyLocal]():
            var chain = List[Entity]()
            var x = e
            while x.id >= 0 and where[x.id] < 0:
                chain.append(x)
                if self.ecs.has[RigidBodyRef](x) and not self.ecs.has[BodyLocal](x):
                    break  # what is above a body the solver moves does not matter
                x = self.ecs.parent_of(x)
            for k in reversed(range(len(chain))):
                var c = chain[k]
                var i = len(out.ent)
                where[c.id] = i
                var s = self.body(c).slot
                var hangs = self.ecs.has[BodyLocal](c)
                var up = -1
                if s < 0 or hangs:
                    var p = self.ecs.parent_of(c)
                    up = where[p.id] if p.id >= 0 else -1
                out.ent.append(c)
                out.up.append(up)
                out.slot.append(s)
                out.carried.append(hangs)
                out.pose.append(NOWHERE)
                if hangs:
                    var b = self.ecs.get[BodyLocal](c)
                    out.local.append(b.local)
                    out.at.append(b.at)
                else:
                    out.at.append(NOWHERE)
                    if s < 0:
                        var t = self.ecs.get[Transform](c)
                        out.local.append(EntityPose(t.translation, t.rotation))
                        out.index[c.id] = i
                    else:
                        out.local.append(NOWHERE)
                out.base.append(out.base[up] if up >= 0 else (s if not hangs else -1))
        out.ok = True
        self.plan = out^

    def world_pose(self, e: Entity, bset: BodySet[QuatBody6]) -> EntityPose:
        """Where the local poses put `e`: from the nearest ancestor (or `e` itself) whose pose is only the solver's, or
        the root, down. For a carried body this is where it belongs, which is where it is except between a change of
        a pose above it and the next tick."""
        var chain = List[EntityPose]()
        var at = e
        try:
            while at.id >= 0:
                if self.follows(at, bset):
                    chain.append(self.ecs.get[BodyLocal](at).local)
                else:
                    var id = self.body(at)
                    if id.slot >= 0:
                        ref b = bset.bodies[id.index()]
                        chain.append(EntityPose(b.position(), b.rotation()))
                        break
                    var t = self.ecs.get[Transform](at)
                    chain.append(EntityPose(t.translation, t.rotation))
                at = self.ecs.parent_of(at)
        except:
            debug_assert(False, "EntityLayer: the relation indexes disagree")
        var p = chain[len(chain) - 1]
        for i in reversed(range(len(chain) - 1)):
            p = p.then(chain[i])
        return p

    def shift(mut self, d: Vec3, bset: BodySet[QuatBody6]) raises WorldError:
        """The world's origin moved by `d`, the bodies already have. A carried body that was where its parent has it is
        there still: what `local` gives now is its place, although the last bits of the body may be others."""
        for e in self.ecs.query1[Transform]():
            if self.ecs.parent_of(e).id < 0:
                var t = self.ecs.get[Transform](e)
                self.set_local(e, EntityPose(t.translation - d, t.rotation))
        for e in self.ecs.query1[BodyLocal]():
            var b = self.ecs.get[BodyLocal](e)
            var up = self.ecs.parent_of(e)
            if up.id >= 0 and self.follows(e, bset):
                b.at = self.world_pose(e, bset)
            else:
                b.at.pos = b.at.pos - d
            self.ecs.set(e, b)
        self.plan.ok = False

    def _live_events(self) -> Int:
        """How many of `sent` will be delivered: an event whose target was removed since is dropped, and is not saved."""
        var n = 0
        for v in self.sent:
            n += Int(self.ecs.is_alive(self.unpack(v.target)))
        return n

    def is_plain(self, bset: BodySet[QuatBody6]) -> Bool:
        """Would a fresh layer, made from these bodies alone, hold the same entities? Then nothing needs saving."""
        if not self.on:
            return True
        var n = self.ecs.backend.counter
        if n != self.ecs.entity_count() or not self.ecs.rels.is_empty():
            return False
        if self._live_events() > 0 or len(self.ecs.query1[EntityTags]()) > 0 or self.ecs.backend.gen_new != 0:
            return False
        if len(self.ecs.query1[EntityPersistent]()) > 0 or len(self.ecs.backend.retired.next) > 0:
            return False
        var k = 0
        for slot in range(len(bset.bodies)):
            if bset.is_removed(slot):
                continue
            var e = self.slot_entity(slot)
            if e.id < 0:
                if k < n:
                    return False  # taken in now it would get id n, in a fresh layer k
            elif e.id != k or e.gen != 0 or self.body(e).gen != bset.id_of(slot).gen:
                return False
            k += 1
        return k >= n

    def kept(self, keep: List[Entity], ids: List[BodyId]) raises WorldError -> Self:
        """A new layer with only the live entities `keep`, entity `keep[k]` with id k and, unless `ids[k].slot` is -1, the
        body `ids[k]`; parents come before their children. Relations and events not taken yet stay when both ends do, in
        the same order. Every id, those not used yet included, gets a generation this layer never gave out."""
        var gen = self.ecs.backend.gen_new
        for g in self.ecs.backend.gens:
            gen = max(gen, g)
        for g in self.ecs.backend.retired.next.values():
            gen = max(gen, g)
        gen += 1
        if gen >= 1 << 31:
            raise Error("the level: out of entity generations")
        var out = Self()
        out.on = True
        out.ecs.backend.gen_new = gen
        var to = Dict[Int, Int]()
        for k in range(len(keep)):
            var e = keep[k]
            to[e.id] = k
            var d = self.ecs.get[EntityDim](e)
            var x = out.spawn(d.dim, d.plane)
            out.set_tags(x, self.tags(e))
            if self.ecs.has[EntityPersistent](e):
                out.ecs.set(x, EntityPersistent())
            if ids[k].slot >= 0:
                out.link(x, ids[k])
                if self.ecs.has[BodyLocal](e):
                    out.ecs.set(x, self.ecs.get[BodyLocal](e))
            else:
                var t = self.ecs.get[Transform](e)
                out.set_local(x, EntityPose(t.translation, t.rotation))
        var edges = List[EdgeAt]()
        for g in self.ecs.rels.edges():
            if g.src.id not in to or g.dst.id not in to:
                continue
            # its place among the targets that stay
            var at = 0
            for t in self.ecs.rels.targets(g.rel, g.src):
                if t.id == g.dst.id:
                    break
                if t.id in to:
                    at += 1
            edges.append(EdgeAt(g.rel, Entity(to[g.src.id], gen), Entity(to[g.dst.id], gen), at, -1))
        out.ecs.rels.restore(edges)
        for v in self.sent:
            var e = self.unpack(v.target)
            if e.id in to and self.ecs.is_alive(e):
                out.sent.append(EntityEvent(pack_entity(Entity(to[e.id], gen)), NO_ENTITY, EV_SENT, v.code, v.value))
        return out^

    # ------------------------------------------------------------------ bytes

    def to_words(self, bset: BodySet[QuatBody6]) -> List[UInt64]:
        """The layer as 64-bit words: planes of the level (none yet), ids and generations, free list, one record per live
        entity in id order, edges, events sent and not taken yet, and, when there are any, the ids whose entity came back
        (undo) after a later one had them, with the generation to go on from."""
        var out = List[UInt64]()
        ref be = self.ecs.backend
        out.append(0)  # planes: they belong to the level (17.107); a 3D world has none
        out.append(UInt64(be.gen_new))
        out.append(UInt64(len(be.gens)))
        for g in be.gens:
            out.append(UInt64(g))
        out.append(UInt64(len(be.free_ids)))
        for id in be.free_ids:
            out.append(UInt64(id))
        for id in range(len(be.gens)):
            var e = Entity(id, be.gens[id])
            if not self.ecs.is_alive(e):
                continue
            var d = self.ecs.get[EntityDim](e)
            out.append(UInt64(d.dim))
            out.append(UInt64(d.plane + 1))
            out.append(UInt64(1 if self.ecs.has[EntityPersistent](e) else 0))
            out.append(self.tags(e))
            var b = self.body(e)
            out.append(UInt64(b.slot + 1))  # 0: no body, a local pose follows
            if b.slot >= 0:
                out.append(UInt64(b.gen))
                if not self.follows(e, bset):
                    out.append(0)
                    continue
                var h = self.ecs.get[BodyLocal](e)
                # 1: carried, + 2: static when let go, + 4: its parent has moved since it was placed
                out.append(UInt64(1 + (2 if h.fixed else 0) + (0 if self.world_pose(e, bset).same(h.at) else 4)))
                _put_pose(out, h.local)
                continue
            var t = self.ecs.get[Transform](e)
            _put_pose(out, EntityPose(t.translation, t.rotation))
        var edges = self.ecs.rels.edges()
        out.append(UInt64(len(edges)))
        for g in edges:
            out.append(UInt64(g.rel))
            out.append(UInt64(g.src.id))
            out.append(UInt64(g.dst.id))
            out.append(UInt64(g.fwd_at))
        out.append(UInt64(self._live_events()))
        for v in self.sent:
            if not self.ecs.is_alive(self.unpack(v.target)):
                continue
            out.append(UInt64(v.target))
            out.append(UInt64(v.code))
            out.append(UInt64(v.value))
        var later = be.retired.ids()
        if len(later) > 0:
            out.append(UInt64(len(later)))
            for id in later:
                out.append(UInt64(id))
                out.append(UInt64(be.retired.next.get(id, 0)))
        return out^

    @staticmethod
    def from_words(w: List[UInt64], bset: BodySet[QuatBody6]) raises WorldError -> Self:
        """The layer `to_words` wrote, for the bodies loaded with it. Raises on anything `to_words` cannot write."""
        var out = Self()
        out.on = True
        var r = _Reader(w)
        if r.count(0) != 0:
            raise Error("load: the level has planes, which this world cannot hold yet (ROADMAP 17.107)")
        var fresh = r.below(1 << 31)
        var n = r.count(1)
        var gens = List[Int]()
        for _ in range(n):
            gens.append(r.below(1 << 31))
        var nf = r.count(1)
        var free = List[Int]()
        for _ in range(nf):
            free.append(r.below(n))
        var ids = gens.copy()
        var carried = List[Entity]()
        var moved = List[Bool]()
        out.ecs.backend.restore_ids(gens^, free^)
        out.ecs.backend.gen_new = fresh
        for id in range(n):
            var e = Entity(id, ids[id])
            if not out.ecs.is_alive(e):
                continue
            var dim = r.below(1 << 31)
            var plane = r.below(1 << 31) - 1
            check_dim(dim, plane, "load")
            out.ecs.set(e, EntityDim(dim, plane))
            if r.below(2) == 1:
                out.ecs.set(e, EntityPersistent())
            out.set_tags(e, r.word())
            var slot = r.below(len(bset.bodies) + 1) - 1
            if slot >= 0:
                if out.slot_entity(slot).id >= 0:
                    raise Error("load: two entities have the same body")
                out.link(e, BodyId(slot, UInt32(r.below(1 << 32))))
                var kind = r.below(8)
                if kind == 0:
                    continue
                if kind & 1 == 0:
                    raise Error("load: entity part has a value out of range")
                carried.append(e)
                moved.append(kind & 4 != 0)
                var p = r.pose()
                out.ecs.set(e, BodyLocal(p, NOWHERE, kind & 2 != 0))
                continue
            out.set_local(e, r.pose())
        var m = r.count(4)
        var edges = List[EdgeAt]()
        for _ in range(m):
            var rel = r.below(1 << 30)
            var src = r.below(n)
            var dst = r.below(n)
            var at = r.below(m)
            var a = Entity(src, ids[src])
            var b = Entity(dst, ids[dst])
            if not out.ecs.is_alive(a) or not out.ecs.is_alive(b):
                raise Error("load: a relation names a dead entity")
            edges.append(EdgeAt(rel, a, b, at, -1))
        out.ecs.rels.restore(edges)
        for _ in range(r.count(3)):
            var target = Int64(r.word())
            if not out.ecs.is_alive(out.unpack(target)):
                raise Error("load: an event names a dead entity")
            var code = Int64(r.word())
            var value = Int64(r.word())
            out.sent.append(EntityEvent(target, NO_ENTITY, EV_SENT, code, value))
        if r.at != len(w):
            var last = -1
            for _ in range(r.count(2)):
                var id = r.below(n)
                if id <= last:
                    raise Error("load: entity part has a value out of range")
                last = id
                out.ecs.backend.restore_next(id, r.below(1 << 31))
            if last < 0:
                raise Error("load: entity part length mismatch")
        if r.at != len(w):
            raise Error("load: entity part length mismatch")
        for k in range(len(carried)):
            if out.ecs.parent_of(carried[k]).id < 0:
                raise Error("load: a carried body has no parent")
            if not moved[k]:
                var h = out.ecs.get[BodyLocal](carried[k])
                h.at = out.world_pose(carried[k], bset)
                out.ecs.set(carried[k], h)
        return out^


def check_dim(dim: Int, plane: Int, what: String) raises WorldError:
    if dim == 2:
        raise Error(what + ": dimension 2 needs the 2D world behind EmbedWorld (ROADMAP 17.107 step 5)")
    if dim != 3:
        raise Error(what + ": the dimension must be 2 or 3")
    if plane != -1:
        raise Error(what + ": a 3D entity is on no plane (-1)")


struct _Reader(Movable):
    var w: List[UInt64]
    var at: Int

    def __init__(out self, w: List[UInt64]):
        self.w = w.copy()
        self.at = 0

    def word(mut self) raises WorldError -> UInt64:
        if self.at >= len(self.w):
            raise Error("load: entity part truncated")
        self.at += 1
        return self.w[self.at - 1]

    def below(mut self, end: Int) raises WorldError -> Int:
        var v = self.word()
        if v >= UInt64(end):
            raise Error("load: entity part has a value out of range")
        return Int(v)

    def count(mut self, words_each: Int) raises WorldError -> Int:
        """A number of records; what is left must be able to hold them (so a damaged count allocates nothing)."""
        var left = len(self.w) - self.at
        return self.below(left // max(words_each, 1) + 1)

    def pose(mut self) raises WorldError -> EntityPose:
        var v = List[Real]()
        for _ in range(7):
            v.append(self.real())
        var q = Quat(v[3], v[4], v[5], v[6])
        if not (abs(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w - 1) < 1e-3):
            raise Error("load: an entity's rotation is not a unit quaternion")
        return EntityPose(Vec3(v[0], v[1], v[2], 0), q)

    def real(mut self) raises WorldError -> Real:
        var bits = self.word()
        var v = Pointer(to=bits).unsafe_bitcast[Float64]()[]
        if not isfinite(v) or not isfinite(Real(v)):
            raise Error("load: an entity's pose is not finite")
        return Real(v)
