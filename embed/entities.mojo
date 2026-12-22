"""The entities of an `EmbedWorld` (ROADMAP 17.97, slice 2; docs/design/17.97-hierarchy-levels.md).

`EntityLayer` is the ECS world behind `EmbedWorld`'s entity functions: entity ids, `CHILD_OF` edges, the local poses of
entities without a body, and which body slot belongs to which entity. The functions a host calls (`entity_of`,
`spawn_entity`, `despawn_entity`, ...) are on `EmbedWorldOf`, because removing an entity also removes bodies and joints.

A world has no entity layer until the host's first entity call; that call makes one entity per body, in slot order.
Bodies added later, by whatever path, are taken in by the next call that needs them, also in slot order. So a host that
uses no entities pays nothing, and its saves and hashes are the ones from before.

An entity with a body has no pose of its own: the solver's is read. An entity without one keeps a local pose (`Transform`,
scale 1). World poses are composed when asked for, so they cannot be out of date.

`dim` and `plane` follow docs/design/17.107-dimension-param.md, construction step 5: every entity carries them, and until
`World[D]` is behind `EmbedWorld` the only dimension is 3 and the only plane is -1.
"""

from std.math import isfinite
from ecs.component import ComponentType
from ecs.entity import Entity
from ecs.relations import EdgeAt
from ecs.sparse_backend import SparseSetBackend
from ecs.transform import Transform
from ecs.world import World
from geometry.quat import Quat
from geometry.vec import Real, Vec3
from physics.body_ref import RigidBodyRef
from physics.body_set import BodyId, BodySet
from physics.rigid6 import QuatBody6

comptime NO_ENTITY: Int64 = -1  # no parent (a root), or no entity


@fieldwise_init
struct EntityDim(ComponentType):
    """The dimension an entity lives in and the plane it is on (-1 for a 3D entity)."""

    comptime ID: Int = 3
    var dim: Int
    var plane: Int


@fieldwise_init
struct EntityPose(Copyable, ImplicitlyCopyable, Movable):
    var pos: Vec3
    var rot: Quat

    def then(self, local: Self) -> Self:
        """The world pose of something at `local` in this frame."""
        return Self(self.pos + self.rot.rotate(local.pos), self.rot * local.rot)

    def local_of(self, world: Self) -> Self:
        """`world` seen from this frame (the inverse of `then`)."""
        var inv = self.rot.conjugate()
        return Self(inv.rotate(world.pos - self.pos), inv * world.rot)


def pack_entity(e: Entity) -> Int64:
    return Int64(e.id) | (Int64(e.gen) << 32)


struct EntityLayer(Movable):
    comptime Backend = SparseSetBackend[Transform, RigidBodyRef, EntityDim]
    var on: Bool
    var ecs: World[Self.Backend]
    var of_slot: List[Entity]  # body slot -> its entity, Entity(-1, -1) for none

    def __init__(out self):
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
        return self.of_slot[slot] if slot < len(self.of_slot) else Entity(-1, -1)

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

    def is_plain(self, bset: BodySet[QuatBody6]) -> Bool:
        """Would a fresh layer, made from these bodies alone, hold the same entities? Then nothing needs saving."""
        if not self.on:
            return True
        var n = self.ecs.backend.counter
        if n != self.ecs.entity_count() or not self.ecs.rels.is_empty():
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

    # ------------------------------------------------------------------ bytes

    def to_words(self) -> List[UInt64]:
        """The layer as 64-bit words: planes of the level (none yet), ids and generations, free list, one record per live
        entity in id order, edges."""
        var out = List[UInt64]()
        ref be = self.ecs.backend
        out.append(0)  # planes: they belong to the level (17.107); a 3D world has none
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
            var b = self.body(e)
            out.append(UInt64(b.slot + 1))  # 0: no body, a local pose follows
            if b.slot >= 0:
                out.append(UInt64(b.gen))
                continue
            var t = self.ecs.get[Transform](e)
            for v in [t.translation[0], t.translation[1], t.translation[2], t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w]:
                out.append(UInt64(Float64(v).to_bits()))
        var edges = self.ecs.rels.edges()
        out.append(UInt64(len(edges)))
        for g in edges:
            out.append(UInt64(g.rel))
            out.append(UInt64(g.src.id))
            out.append(UInt64(g.dst.id))
            out.append(UInt64(g.fwd_at))
        return out^

    @staticmethod
    def from_words(w: List[UInt64], bset: BodySet[QuatBody6]) raises -> Self:
        """The layer `to_words` wrote, for the bodies loaded with it. Raises on anything `to_words` cannot write."""
        var out = Self()
        out.on = True
        var r = _Reader(w)
        if r.count(0) != 0:
            raise Error("load: the level has planes, which this world cannot hold yet (ROADMAP 17.107)")
        var n = r.count(1)
        var gens = List[Int]()
        for _ in range(n):
            gens.append(r.below(1 << 31))
        var nf = r.count(1)
        var free = List[Int]()
        for _ in range(nf):
            free.append(r.below(n))
        var ids = gens.copy()
        out.ecs.backend.restore_ids(gens^, free^)
        for id in range(n):
            var e = Entity(id, ids[id])
            if not out.ecs.is_alive(e):
                continue
            var dim = r.below(1 << 31)
            var plane = r.below(1 << 31) - 1
            check_dim(dim, plane, "load")
            out.ecs.set(e, EntityDim(dim, plane))
            var slot = r.below(len(bset.bodies) + 1) - 1
            if slot >= 0:
                if out.slot_entity(slot).id >= 0:
                    raise Error("load: two entities have the same body")
                out.link(e, BodyId(slot, UInt32(r.below(1 << 32))))
                continue
            var v = List[Real]()
            for _ in range(7):
                v.append(r.real())
            var q = Quat(v[3], v[4], v[5], v[6])
            if not (abs(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w - 1) < 1e-3):
                raise Error("load: an entity's rotation is not a unit quaternion")
            out.set_local(e, EntityPose(Vec3(v[0], v[1], v[2], 0), q))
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
        if r.at != len(w):
            raise Error("load: entity part length mismatch")
        return out^


def check_dim(dim: Int, plane: Int, what: String) raises:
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

    def word(mut self) raises -> UInt64:
        if self.at >= len(self.w):
            raise Error("load: entity part truncated")
        self.at += 1
        return self.w[self.at - 1]

    def below(mut self, end: Int) raises -> Int:
        var v = self.word()
        if v >= UInt64(end):
            raise Error("load: entity part has a value out of range")
        return Int(v)

    def count(mut self, words_each: Int) raises -> Int:
        """A number of records; what is left must be able to hold them (so a damaged count allocates nothing)."""
        var left = len(self.w) - self.at
        return self.below(left // max(words_each, 1) + 1)

    def real(mut self) raises -> Real:
        var bits = self.word()
        var v = Pointer(to=bits).unsafe_bitcast[Float64]()[]
        if not isfinite(v) or not isfinite(Real(v)):
            raise Error("load: an entity's pose is not finite")
        return Real(v)
