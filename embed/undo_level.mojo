"""An open transaction of `embed.undo.UndoLog` (ROADMAP 17.43): what was named to it, as it was before the edit, and the
columns of the whole world that an edit of one body can change elsewhere, from when it was opened."""

from collision.collider_set import ShapeKind
from collision.trimesh import BLOCK_CORNERS
from ecs.entity import Entity
from embed.entities import pack_entity
from embed.characters import WorldCharacter
from embed.cloths import WorldCloth
from embed.water_tanks import WorldTank
from embed.ropes import RopeHold, WorldRope
from embed.undo_rows import (
    due_of, entity_row, EntityRow, field_of, Ground, has_part, joint_at_rest, LOST, MeshPart, Rest, slot_row, SlotRow,
    Tables,
)
from embed.world import EmbedWorld, pack_body, unpack_body
from physics.body_image import read_flags
from physics.body_set import BodyId
from physics.joint_ext import JointRow
from physics.joints6 import JointKind
from embed.world_error import WorldError


@fieldwise_init
struct BodyBefore(Copyable, Movable):
    var handle: Int64
    var existed: Bool
    var row: SlotRow  # of a body that did not exist: as it was when it was named, never read
    var part: Int  # its place in `Level.parts`, -1 for none


@fieldwise_init
struct JointBefore(Copyable, Movable):
    var slot: Int
    var row: JointRow


@fieldwise_init
struct RopeBefore(Copyable, Movable):
    var number: Int
    var rope: WorldRope  # of a rope that did not exist: one that is gone


@fieldwise_init
struct ClothBefore(Copyable, Movable):
    var number: Int
    var cloth: WorldCloth  # of a cloth that did not exist: one that is gone


@fieldwise_init
struct TankBefore(Copyable, Movable):
    var number: Int
    var tank: WorldTank  # of a tank that did not exist: one that is gone


@fieldwise_init
struct EntityBefore(Copyable, ImplicitlyCopyable, Movable):
    var e: Entity
    var existed: Bool
    var row: EntityRow  # of an entity that did not exist: as it was when it was named, never read
    var due: UInt64  # `due_of`


struct Level(Movable):
    """What was named between a `begin` and its `commit` or `abort`, as it was."""

    var name: String
    var merge_key: Int
    var bodies: List[BodyBefore]
    var body_at: Dict[Int64, Int]  # handle -> index in `bodies`
    var slot_was: Dict[Int, Int64]  # slot -> the handle of the named body that was in it
    var parts: List[MeshPart]
    var grounds: List[Ground]
    var ground_at: Dict[Int64, Int]  # handle -> index in `grounds`
    var joints: List[JointBefore]
    var joint_at: Dict[Int, Int]
    var ropes: List[RopeBefore]
    var cloths: List[ClothBefore]
    var cloth_at: Dict[Int, Int]
    var tanks: List[TankBefore]
    var tank_at: Dict[Int, Int]
    var rope_at: Dict[Int, Int]
    var characters: Dict[Int64, WorldCharacter]  # of the named bodies that are one, by handle
    var ents: List[EntityBefore]
    var ent_at: Dict[Int64, Int]
    # the world when the transaction was opened
    var tick: Int
    var loads: Int
    var flags: Int
    var rest: Rest
    var kinds: List[JointKind]  # of every joint: finds the joints that went with a body and were not named
    var tables: Tables
    var watch: Int  # `RelationStore.watch`: the edges

    def __init__(out self, mut world: EmbedWorld, var name: String, merge_key: Int):
        self.name = name^
        self.merge_key = merge_key
        self.bodies = List[BodyBefore]()
        self.body_at = Dict[Int64, Int]()
        self.slot_was = Dict[Int, Int64]()
        self.parts = List[MeshPart]()
        self.grounds = List[Ground]()
        self.ground_at = Dict[Int64, Int]()
        self.joints = List[JointBefore]()
        self.joint_at = Dict[Int, Int]()
        self.ropes = List[RopeBefore]()
        self.cloths = List[ClothBefore]()
        self.cloth_at = Dict[Int, Int]()
        self.tanks = List[TankBefore]()
        self.tank_at = Dict[Int, Int]()
        self.rope_at = Dict[Int, Int]()
        self.characters = Dict[Int64, WorldCharacter]()
        self.ents = List[EntityBefore]()
        self.ent_at = Dict[Int64, Int]()
        self.tick = world.tick
        self.loads = world.loads
        self.flags = read_flags(world.scene)
        self.rest = Rest(world)
        self.kinds = List[JointKind](capacity=len(world.scene.joints))
        for j in world.scene.joints:
            self.kinds.append(j.kind)
        self.tables = Tables(world)
        self.watch = world.ents.ecs.rels.watch()

    def names_nothing(self) -> Bool:
        return len(self.bodies) + len(self.grounds) + len(self.joints) + len(self.ropes) + len(self.cloths) + len(self.tanks) + len(self.ents) == 0

    def add_body(mut self, world: EmbedWorld, h: Int64, existed: Bool) raises WorldError:
        if h in self.body_at:
            return
        var i = unpack_body(h).index()
        var row = slot_row(world, i)
        var part = -1
        if existed and has_part(row.shape.shape):
            part = len(self.parts)
            self.parts.append(MeshPart(world, i))
        self.body_at[h] = len(self.bodies)
        var dug = existed and row.shape.shape == ShapeKind.heightfield
        self.bodies.append(BodyBefore(h, existed, row^, part))
        if existed:
            self.slot_was[i] = h
            var k = world.find_character(h)
            if k >= 0:
                self.characters[h] = world.characters[k].copy()
            for r in range(len(world.ropes)):  # they let go of it when it is removed
                for e in world.ropes[r].ends:
                    if world.ropes[r].alive and e.hold == RopeHold.body and e.id == unpack_body(h):
                        self.add_rope(world, r, True)
            for c in range(len(world.cloths)):
                for p in world.cloths[c].pins:
                    if world.cloths[c].alive and p.id == unpack_body(h):
                        self.add_cloth(world, c, True)
                        break
            for c in world.characters:  # who rides it gets off when it is removed
                if c.rides() and c.seat == unpack_body(h) and world.scene.bset.is_valid(c.id):
                    self.add_body(world, pack_body(c.id), True)
        if dug:
            ref f = world.scene.colliders.fields[field_of(world, h)]
            self.add_ground(world, h, List(range(f.nbx * f.nbz)))

    def add_entity(mut self, world: EmbedWorld, e: Entity, existed: Bool) raises WorldError:
        """An entity and its body."""
        self._keep_entity(EntityBefore(e, existed, entity_row(world, e), due_of(world, e)))
        var id = world.ents.body(e)
        if id.slot >= 0 and world.scene.bset.is_valid(id):
            self.add_body(world, pack_body(id), existed)

    def _keep_entity(mut self, var x: EntityBefore):
        if pack_entity(x.e) in self.ent_at:
            return
        if x.row.slot >= 0 and self.is_new(pack_body(BodyId(x.row.slot, x.row.gen))):
            x.existed = False  # the world made it for a body that this transaction added
        self.ent_at[pack_entity(x.e)] = len(self.ents)
        self.ents.append(x)

    def is_behind(self, world: EmbedWorld) raises WorldError -> Bool:
        """Is a named entity still in the ECS although its body, or that of one above it, was removed through the scene? It
        goes when the world looks at its entities the next time."""
        for x in self.ents:
            var e = x.e
            while world.ents.ecs.is_alive(e):
                var id = world.ents.body(e)
                if id.slot >= 0 and not world.scene.bset.is_valid(id):
                    return True
                e = world.ents.ecs.parent_of(e)
                if pack_entity(e) in self.ent_at:
                    break  # looked at by itself
        return False

    def _ground(mut self, h: Int64, nx: Int, nz: Int) -> Int:
        var k = self.ground_at.get(h, -1)
        if k < 0:
            k = len(self.grounds)
            self.ground_at[h] = k
            self.grounds.append(Ground(h, nx, nz))
        return k

    def add_ground(mut self, world: EmbedWorld, h: Int64, blocks: List[Int]):
        """Keep the heights of those `blocks` of heightfield `h` that are not kept yet."""
        ref f = world.scene.colliders.fields[field_of(world, h)]
        var k = self._ground(h, f.nx, f.nz)
        for b in blocks:
            if self.grounds[k].take(b):
                f.read_block(b, self.grounds[k].h)

    def add_joint(mut self, world: EmbedWorld, slot: Int, existed: Bool) raises WorldError:
        var row = joint_at_rest(world, slot)
        if not existed:
            row.joint.kind = JointKind.broken
        self.joint_at[slot] = len(self.joints)
        self.joints.append(JointBefore(slot, row^))
        for r in range(len(world.ropes)):  # it parts when its joint goes
            if existed and world.ropes[r].alive and world.ropes[r].joint == slot:
                self.add_rope(world, r, True)

    def add_rope(mut self, world: EmbedWorld, r: Int, existed: Bool):
        """The rope without its joint."""
        if r in self.rope_at:
            return
        var rope = world.ropes[r].copy() if existed else WorldRope(gone=True)
        rope.settle(world.scene)  # an earlier edit in the same tick can have removed what holds it
        self.rope_at[r] = len(self.ropes)
        self.ropes.append(RopeBefore(r, rope^))

    def add_cloth(mut self, world: EmbedWorld, c: Int, existed: Bool) raises WorldError:
        if c in self.cloth_at:
            return
        var cloth = world.cloths[c].copy() if existed else WorldCloth.gone()
        cloth.settle(world.scene)
        self.cloth_at[c] = len(self.cloths)
        self.cloths.append(ClothBefore(c, cloth^))

    def add_tank(mut self, world: EmbedWorld, t: Int, existed: Bool) raises WorldError:
        if t in self.tank_at:
            return
        self.tank_at[t] = len(self.tanks)
        self.tanks.append(TankBefore(t, world.tanks[t].copy() if existed else WorldTank.gone()))

    def absorb(mut self, var inner: Level):
        """A transaction inside this one was committed: what it named belongs to this one now. For what both named, this
        one has the older state."""
        for b in inner.bodies:
            if b.handle in self.body_at:
                continue
            self.body_at[b.handle] = len(self.bodies)
            self.bodies.append(b.copy())
            if b.existed:
                self.slot_was[unpack_body(b.handle).index()] = b.handle
            if case .some(c) = inner.characters.find(b.handle):
                self.characters[b.handle] = c.copy()
            if b.part >= 0:
                self.bodies[len(self.bodies) - 1].part = len(self.parts)
                self.parts.append(inner.parts[b.part].copy())
        for g in inner.grounds:
            var k = self._ground(g.handle, g.nx, g.nz)
            for i in range(len(g.blocks)):
                if self.grounds[k].take(g.blocks[i]):
                    for c in range(i * BLOCK_CORNERS, (i + 1) * BLOCK_CORNERS):
                        self.grounds[k].h.append(g.h[c])
        for j in inner.joints:
            if j.slot not in self.joint_at:
                self.joint_at[j.slot] = len(self.joints)
                self.joints.append(j.copy())
        for r in inner.ropes:
            if r.number not in self.rope_at:
                self.rope_at[r.number] = len(self.ropes)
                self.ropes.append(r.copy())
        for c in inner.cloths:
            if c.number not in self.cloth_at:
                self.cloth_at[c.number] = len(self.cloths)
                self.cloths.append(c.copy())
        for t in inner.tanks:
            if t.number not in self.tank_at:
                self.tank_at[t.number] = len(self.tanks)
                self.tanks.append(t.copy())
        for x in inner.ents:
            self._keep_entity(x)

    def is_new(self, h: Int64) -> Bool:
        """Body `h` was made in this transaction."""
        var k = self.body_at.get(h, -1)
        return k >= 0 and not self.bodies[k].existed

    def then_in(self, world: EmbedWorld, slot: Int) -> Int64:
        """The body that was in `slot`. One that was removed without being named is not known: then it is the one that was
        added there since, which an undo removes too, or `LOST`."""
        var h = self.slot_was.get(slot, LOST)
        ref b = world.scene.bset
        if h == LOST and slot < len(b) and not b.is_removed(slot):
            return pack_body(b.id_of(slot))
        return h
