"""World partition for `EmbedWorld` (ROADMAP 17.97, slice 10; docs/design/17.97-hierarchy-levels.md).

What is far from every observer is taken out of the world and kept as bytes, and comes back when an observer is near:

    set_streaming(world, StreamSpec(load_radius=60, unload_radius=90))
    world.set_persistent(player, True)            # it, and what hangs on it, never goes
    ...
    stream(world, [world.world_position(body)])   # between ticks
    for e in world.stream.events: ...             # which came and went, under which handles

The unit is a **group**: everything tied together by parents, joints, ropes, the pins of a cloth or a seat. Standing on
something or touching it does not tie. A group comes back as it went, to the bit: poses, velocities, joint settings, the
shapes of ropes and cloths, what characters were doing, tags, user data, groups (`add_to_group`, also with entities outside
of it). It has new handles, and maybe other numbers for its joints, ropes and cloths, which `StreamEvent` lists; no contacts and is awake. Contacts and sleep are of what it touched, which may be another.

Distances are from an observer to the box round the group, over the ground (x, z) unless `StreamSpec.vertical`. With L and U
the two radii and gap = U - L:

| group | loads at | goes beyond |
|---|---|---|
| `small`: only bodies the solver moves, not wider than the gap | L | U |
| the others | U + gap | U + 2 gap |

What a small group rests on is at most its width further away than the group, so it is loaded whenever the group is. A
`fixed` group also stays, or comes, while one that is `wide` and is there lies over it.

Never unloaded: groups with a persistent entity, a drive, a welded fragment of the fractured object, or a compound or other
shape that a save does not hold. Soft bodies of the scene and water tanks belong to no group: a tank is there, and runs, wherever the viewers are. An `UndoLog` refuses to go past an
unload, as past any removal it was not told of: an editor that edits does not stream."""

from collision.collider_set import ColliderRow, ShapeKind
from ecs.entity import Entity
from ecs.relations import EdgeAt
from ecs.transform import Transform
from embed.entities import BodyLocal, EntityPersistent, EntityPose, LevelMap, NO_ENTITY, pack_entity
from embed.ropes import RopeHold
from embed.scene_io import SceneDoc, check_assets, fill_scene, validate_scene
from embed.stream_rows import GroupKind, Parcel, ParcelLink, StreamEvent, StreamSpec, WorldBox
from embed.world import EmbedWorld, pack_body, unpack_body
from gameplay.large_world import WorldPos
from geometry.quat import Quat
from geometry.vec import Real, Vec3
from physics.body_image import body_flags, read_flags, read_image, settle_flags, write_image
from physics.body_set import BodyId
from physics.contact6 import ContactRule
from physics.joint_ext import JointRow
from physics.joints6 import JointKind
from physics.rigid6 import Inertia3, QuatBody6
from embed.world_error import WorldError


struct Group(Copyable, Movable):
    # roots of the entity trees in it: the first, and the others. Most groups are one body, and they are found anew every call
    var top: Entity
    var more: List[Entity]
    var ropes: List[Int]
    var cloths: List[Int]
    var bodies: Int
    var solver: Bool  # has something that the solver moves
    var still: Bool  # has a body that it does not
    var pinned: Bool
    var lo: Vec3
    var hi: Vec3

    def __init__(out self):
        self.top = Entity(-1, 0)
        self.more = List[Entity]()
        self.ropes = List[Int]()
        self.cloths = List[Int]()
        self.bodies = 0
        self.solver = False
        self.still = False
        self.pinned = False
        self.lo = Vec3(Real.max, Real.max, Real.max, 0)
        self.hi = Vec3(-Real.max, -Real.max, -Real.max, 0)

    def tops(self) -> List[Entity]:
        var out = List[Entity]()
        if self.top.id >= 0:
            out.append(self.top)
            out.extend(self.more.copy())
        return out^

    def take(mut self, lo: Vec3, hi: Vec3):
        for k in range(3):
            self.lo[k] = min(self.lo[k], lo[k])
            self.hi[k] = max(self.hi[k], hi[k])

    def box(self, origin: WorldPos) -> WorldBox:
        return WorldBox(WorldPos.from_local(self.lo, origin), WorldPos.from_local(self.hi, origin))

    def kind(self, spec: StreamSpec, box: WorldBox) -> GroupKind:
        if not self.solver:
            return .fixed
        return .wide if self.still or box.width(spec.vertical) > spec.gap() else .small


def set_streaming(mut world: EmbedWorld, spec: StreamSpec) raises WorldError:
    """Let `stream` decide what is loaded, by `spec`. Can be called again to change it."""
    spec.check()
    if world.water_on:
        raise Error("set_streaming: the world has a 2-D water tank")
    world._sync_entities()
    world.stream.spec = spec
    world.stream.on = True


def stop_streaming(mut world: EmbedWorld) raises WorldError:
    """Load everything, and leave it loaded."""
    world.stream.events.clear()
    var ids = List[Int]()
    for p in world.stream.parcels:
        ids.append(p.id)
    _attach_all(world, ids)
    world.stream.on = False


def groups_of(mut world: EmbedWorld) raises WorldError -> List[Group]:
    """The groups that are loaded, in the order of their first entity; ropes and cloths that hang on no body come last."""
    world._sync_entities()
    ref ecs = world.ents.ecs
    ref sc = world.scene
    var n = len(ecs.backend.gens)
    var up = List[Int](capacity=n)
    for i in range(n):
        up.append(i)
    var top = List[Bool](length=n, fill=False)
    var alive = List[Entity](capacity=len(sc.bset.bodies))
    for id in range(n):
        var e = Entity(id, ecs.backend.gens[id])
        if not ecs.is_alive(e):
            continue
        alive.append(e)
        var p = ecs.parent_of(e)
        if p.id < 0:
            top[id] = True
        else:
            _join(up, id, p.id)

    def ent(slot: Int) {imm} -> Int:
        return world.ents.of_slot[slot].id

    var held = List[Bool](length=n, fill=False)
    for j in sc.joints:
        if j.kind != JointKind.broken:
            _join(up, ent(j.a), ent(j.b))
    for d in sc.drives:
        _join(up, ent(d.a), ent(d.b))
        held[ent(d.a)] = True
    if world.fracture_on:
        for f in range(len(world.fracture.bid)):
            if world.fracture.alive[f] and world.fracture.nbond[f] > 0:
                held[ent(world.fracture.bid[f].index())] = True
    var rope_at = List[Int](length=len(world.ropes), fill=-1)
    for k in range(len(world.ropes)):
        ref r = world.ropes[k]
        if not r.alive:
            continue
        for e in r.ends:
            if e.hold == RopeHold.body and sc.bset.is_valid(e.id):
                if rope_at[k] >= 0:
                    _join(up, rope_at[k], ent(e.id.index()))
                rope_at[k] = ent(e.id.index())
    var cloth_at = List[Int](length=len(world.cloths), fill=-1)
    for k in range(len(world.cloths)):
        ref c = world.cloths[k]
        if not c.alive:
            continue
        for p in c.pins:
            if p.on_body() and sc.bset.is_valid(p.id):
                if cloth_at[k] >= 0:
                    _join(up, cloth_at[k], ent(p.id.index()))
                cloth_at[k] = ent(p.id.index())
    var walks = List[Bool](length=n, fill=False)
    for c in world.characters:
        if sc.bset.is_valid(c.id):
            walks[ent(c.id.index())] = True
            if c.rides() and sc.bset.is_valid(c.seat):
                _join(up, ent(c.id.index()), ent(c.seat.index()))

    var out = List[Group](capacity=len(alive))
    var place = List[Int](length=n, fill=-1)
    for e in alive:
        var r = _find(up, e.id)
        if place[r] < 0:
            place[r] = len(out)
            out.append(Group())
        ref g = out[place[r]]
        if top[e.id]:
            if g.top.id < 0:
                g.top = e
            else:
                g.more.append(e)
        g.pinned = g.pinned or held[e.id] or ecs.has[EntityPersistent](e)
        var id = world.ents.body(e)
        if id.slot < 0:
            var p = world.ents.world_pose(e, sc.bset).pos
            g.take(p, p)
            continue
        var i = id.index()
        g.bodies += 1
        var solver = sc.bset.is_dynamic(i) or walks[e.id]
        g.solver = g.solver or solver
        g.still = g.still or not solver
        var shape = sc.colliders.shape[i]
        g.pinned = g.pinned or shape == ShapeKind.sdf
        var bb = sc.colliders.fat_aabb(i, sc.bset.pose3(i), Vec3(0, 0, 0, 0), 0, 0)
        g.take(bb.min, bb.max)
    for k in range(len(world.ropes)):
        ref r = world.ropes[k]
        if not r.alive:
            continue
        if rope_at[k] < 0:
            out.append(Group())
        ref g = out[place[_find(up, rope_at[k])] if rope_at[k] >= 0 else len(out) - 1]
        g.ropes.append(k)
        g.solver = True
        for x in r.rope.x:
            g.take(x, x)
    for k in range(len(world.cloths)):
        ref c = world.cloths[k]
        if not c.alive:
            continue
        if cloth_at[k] < 0:
            out.append(Group())
        ref g = out[place[_find(up, cloth_at[k])] if cloth_at[k] >= 0 else len(out) - 1]
        g.cloths.append(k)
        g.solver = True
        for x in c.cloth.x:
            g.take(x, x)
    return out^


def _find(mut up: List[Int], i: Int) -> Int:
    var r = i
    while up[r] != r:
        up[r] = up[up[r]]
        r = up[r]
    return r


def _join(mut up: List[Int], a: Int, b: Int):
    var x = _find(up, a)
    var y = _find(up, b)
    if x != y:
        up[max(x, y)] = min(x, y)


def _near(box: WorldBox, observers: List[WorldPos], vertical: Bool) -> Float64:
    var d = Float64.max
    for o in observers:
        d = min(d, box.distance2(o, vertical))
    return d


def stream(mut world: EmbedWorld, observers: List[WorldPos]) raises WorldError:
    """Unload what every observer has left and load what one has come near, by the world's `StreamSpec`. Between ticks.
    `world.stream.events` has what came and went. Without an observer nothing does."""
    if not world.stream.on:
        raise Error("stream: call set_streaming first")
    for o in observers:
        if not WorldBox(o, o).finite():
            raise Error("stream: an observer must be at a finite place")
    world.stream.events.clear()
    if len(observers) == 0:
        return
    var spec = world.stream.spec
    var gap = spec.gap()
    var near2 = spec.load_radius * spec.load_radius
    var far2 = spec.unload_radius * spec.unload_radius
    var early2 = (spec.unload_radius + gap) * (spec.unload_radius + gap)
    var late2 = (spec.unload_radius + 2 * gap) * (spec.unload_radius + 2 * gap)
    var here = groups_of(world)

    # which of the parcels come
    var wide = List[WorldBox]()  # that will be there
    var boxes = List[WorldBox](capacity=len(here))
    var kinds = List[GroupKind](capacity=len(here))
    var goes = List[Bool](capacity=len(here))
    for g in here:
        var box = g.box(world.origin)
        var kind = g.kind(spec, box)
        # what fell out of the world (not finite) is not there to be loaded again: the solver has quarantined it
        var go = not g.pinned and box.finite() and _near(box, observers, spec.vertical) > (far2 if kind == .small else late2)
        boxes.append(box)
        kinds.append(kind)
        goes.append(go)
        if kind == .wide and not go:
            wide.append(box)
    var keys = List[Tuple[Int, Float64, Int]]()
    for p in world.stream.parcels:
        var d = _near(p.box, observers, spec.vertical)
        if d <= (near2 if p.kind == .small else early2):
            keys.append((p.kind.code(), d, p.id))
            if p.kind == .wide:
                wide.append(p.box)
    if len(wide) > 0:
        for p in world.stream.parcels:
            if p.kind == .fixed and _near(p.box, observers, spec.vertical) > early2 and _over_any(p.box, wide):
                keys.append((0, _near(p.box, observers, spec.vertical), p.id))

    var out = List[Int]()
    for k in range(len(here)):
        if goes[k] and not (kinds[k] == .fixed and _over_any(boxes[k], wide)):
            out.append(k)
    _detach_all(world, here, kinds, boxes, out)

    def before(a: Tuple[Int, Float64, Int], b: Tuple[Int, Float64, Int]) -> Bool:
        if a[0] != b[0]:
            return a[0] < b[0]
        if a[1] != b[1]:
            return a[1] < b[1]
        return a[2] < b[2]

    sort(keys, before)
    var loaded = 0
    var ids = List[Int]()
    for k in keys:
        var n = world.stream.parcels[world.stream.find(k[2])].bodies
        if spec.budget > 0 and loaded > 0 and loaded + n > spec.budget:
            break  # the rest waits, so that nothing comes before what carries it
        ids.append(k[2])
        loaded += n
    _attach_all(world, ids)


def _over_any(box: WorldBox, wide: List[WorldBox]) -> Bool:
    for w in wide:
        if box.over(w):
            return True
    return False


def store_scene(mut world: EmbedWorld, doc: SceneDoc, at: WorldPos, rot: Quat = Quat.identity()) raises WorldError -> List[Int]:
    """Add the scene `doc` with its frame at `at`, `rot` in the world without loading it: `stream` will, group by group.
    Returns the parcels. Groups with a persistent entity are loaded at once. The scene's material rows are applied, its
    settings are not. Raises, with nothing changed, for a bad document or place."""
    if not world.stream.on:
        raise Error("store_scene: call set_streaming first")
    if not WorldBox(at, at).finite():
        raise Error("store_scene: the place must be finite")
    var n = rot.x * rot.x + rot.y * rot.y + rot.z * rot.z + rot.w * rot.w
    if not abs(n - 1) <= 1e-3:
        raise Error("store_scene: the rotation must be a unit quaternion")
    validate_scene(doc)
    check_assets(world, doc, rot)
    var there = EmbedWorld(world.dt, world.gravity)
    there.assets = world.assets.copy()
    there.origin = at
    _ = fill_scene(there, doc, NO_ENTITY, EntityPose(Vec3(0, 0, 0, 0), rot), True)
    there.stream.spec = world.stream.spec
    there.stream.next_id = world.stream.next_id
    var stay = List[Int]()
    var out = List[Int]()
    var groups = groups_of(there)
    var kinds = List[GroupKind]()
    var boxes = List[WorldBox]()
    var all_ = List[Int]()
    for g in groups:
        boxes.append(g.box(at))
        kinds.append(g.kind(world.stream.spec, boxes[len(all_)]))
        if g.pinned:
            stay.append(there.stream.next_id + len(all_))
        out.append(there.stream.next_id + len(all_))
        all_.append(len(all_))
    _detach_all(there, groups, kinds, boxes, all_)
    world.stream.next_id = there.stream.next_id
    for ref p in there.stream.parcels:
        p.has[].rows.clear()  # of the other scene
        world.stream.parcels.append(p.copy())
    for m in doc.materials:
        if m.mu >= 0:
            world.set_material_friction(m.id, m.mu)
        if m.hertz > 0:
            world.set_material_softness(m.id, m.hertz, m.zeta)
    _attach_all(world, stay)
    return out^


def _detach_all(mut world: EmbedWorld, groups: List[Group], kinds: List[GroupKind], boxes: List[WorldBox], which: List[Int]) raises WorldError:
    """Take `groups[k]` for every k of `which` out of the world, each into a new parcel."""
    if len(which) == 0:
        return
    var went = Dict[Int64, Tuple[Int, Int]]()
    var tops = List[Entity]()
    for k in which:
        _detach(world, groups[k], kinds[k], boxes[k], went)
        tops.extend(groups[k].tops())
    # what was used last is used first again: from the end, so that a group that comes back finds the order it had
    tops.reverse()
    world._despawn_trees(tops, wake=False)
    world._drop_characters()
    world.stream.settle(went, Dict[Int, Int]())


def _detach(mut world: EmbedWorld, g: Group, kind: GroupKind, box: WorldBox, mut went: Dict[Int64, Tuple[Int, Int]]) raises WorldError:
    """Put a copy of `g` into a new parcel and take its ropes and cloths; its entities are left for the caller."""
    var keep = List[Entity]()
    for t in g.tops():
        keep.extend(world.ents.ecs.rels.subtree(t))
    var id = world.stream.next_id
    var handles = List[Int64](capacity=len(keep))
    for k in range(len(keep)):
        handles.append(pack_entity(keep[k]))
        went[handles[k]] = (id, k)
    var map = LevelMap()
    var part = world.part(keep, g.ropes, g.cloths, True, map)
    part.tick = 0
    var p = Parcel(id, kind, box, world.origin, part.save())
    p.bodies = g.bodies
    p.has[].material = part.material.copy()
    for e in keep:
        var b = world.ents.body(e)
        if b.slot >= 0:
            p.has[].rows.append(world.scene.colliders.row(b.index()))
        _links_of(world, e, went, p)
    var joints = List[Int]()
    for k in range(len(map.joints)):
        if map.joints[k] >= 0:
            joints.append(k)
    for k in reversed(joints):
        world.stream.joints.append(k)
    for k in reversed(g.ropes):
        world.remove_rope(k)
        world.stream.ropes.append(k)
    for k in reversed(g.cloths):
        world.remove_cloth(k)
        world.stream.cloths.append(k)
    world.stream.next_id += 1
    world.stream.parcels.append(p^)
    world.stream.events.append(StreamEvent(world.tick, id, False, handles^, joints^, g.ropes.copy(), g.cloths.copy()))


def _links_of(world: EmbedWorld, e: Entity, went: Dict[Int64, Tuple[Int, Int]], mut p: Parcel) raises WorldError:
    """The edges between `e` and what is not in the parcel. One to a parcel made before this is in that one's links."""
    ref rels = world.ents.ecs.rels
    var k = went[pack_entity(e)][1]
    for rel in rels.rel_ids:
        for o in rels.targets(rel, e):
            if pack_entity(o) not in went:
                p.has[].links.append(ParcelLink(rel, k, True, -1, pack_entity(o)))
        for o in rels.sources(rel, e):
            if pack_entity(o) not in went:
                p.has[].links.append(ParcelLink(rel, k, False, -1, pack_entity(o)))


def _attach_all(mut world: EmbedWorld, ids: List[Int]) raises WorldError:
    if len(ids) == 0:
        return
    world._sync_entities()
    var came = Dict[Int, Int]()
    var why = String()
    for id in ids:
        try:
            _attach(world, id, came)
        except e:  # a damaged save; what came before it stays
            why = String(e)
            break
        came[id] = len(world.stream.events) - 1
    world.stream.settle(Dict[Int64, Tuple[Int, Int]](), came)
    if why:
        raise Error("stream: part " + String(ids[len(came)]) + " cannot be loaded: " + why)


def _attach(mut world: EmbedWorld, id: Int, came: Dict[Int, Int]) raises WorldError:
    """Put parcel `id` into the world. `came`: the parcels that this call has put in before, and their events. Raises
    before the first change."""
    var at_ = world.stream.find(id)
    var part = EmbedWorld(world.dt, world.gravity)
    part.load(world.stream.parcels[at_].has[].bytes)
    for l in world.stream.parcels[at_].has[].links:
        if l.mine < 0 or l.mine >= part.entity_count():
            raise Error("a link of an entity it does not have")
    if len(part.scene.drives) > 0 or len(part.scene.softs) > 0 or not part.stream.is_empty():
        raise Error("it has what a part cannot have")
    var p = Parcel(id, .fixed, WorldBox(world.origin, world.origin), world.origin, List[UInt8]())
    swap(p, world.stream.parcels[at_])
    world.stream.parcels[at_].back = True
    var d = Vec3(
        Real(world.origin.x - p.has[].origin.x), Real(world.origin.y - p.has[].origin.y), Real(world.origin.z - p.has[].origin.z), 0
    )
    if d != Vec3(0, 0, 0, 0):
        part.shift_origin(d)
    var map = LevelMap()
    var ids = List[BodyId](capacity=len(part.scene.bset))
    var flags = read_flags(world.scene)
    for i in range(len(part.scene.bset)):
        var im = read_image(part.scene, i, True)
        var last: Optional[ColliderRow] = None
        if i < len(p.has[].rows):
            last = p.has[].rows[i]
        im.shape = _shape_data(world, part, im.shape, last)
        var now = world.scene.add_sphere(QuatBody6.at_rest(Vec3(0, 0, 0, 0), Inertia3(1, 1, 1, 1)), 1, im.row.motion != .dynamic)
        write_image(world.scene, now, im, True)
        if part.scene.colliders.round_radius(i) > 0:
            world.scene.colliders.set_round_radius(now.index(), part.scene.colliders.round_radius(i))
        flags |= body_flags(world.scene, now.index())
        ids.append(now)
        var h = pack_body(now)
        var was = pack_body(part.scene.bset.id_of(i))
        map.bodies[was] = h
        if part.get_user(was) != 0:
            world.set_user(h, part.get_user(was))
        if part.asset_of(i) != 0:
            world._set_asset(now, part.asset_of(i))
        if i < len(p.has[].material) and p.has[].material[i] != 0:
            world.set_material(h, p.has[].material[i])
    for r in part.scene.rules:
        if r.body >= 0:
            _ = world.scene.add_contact_rule(ContactRule(ids[r.body].index(), r.effect))
    var rows = List[JointRow]()
    for c in range(len(part.scene.joints)):
        var row = part.scene.joint_row(c)
        row.joint.a = ids[row.joint.a].index()
        row.joint.b = ids[row.joint.b].index()
        var at = -1
        while at < 0 and len(world.stream.joints) > 0:
            at = world.stream.joints.pop()
            if world.scene.joints[at].kind != JointKind.broken:
                at = -1  # the host put a joint there
        if at < 0:
            at = world.scene.add_joint(row.joint)
        rows.append(row)
        map.joints.append(at)
    world.scene.set_joint_rows(map.joints, rows)
    for c in range(len(rows)):  # a joint goes on with the impulses it had
        world.scene.joints[map.joints[c]] = rows[c].joint
        world.scene.jext[map.joints[c]] = rows[c].ext
    settle_flags(world.scene, flags | read_flags(world.scene))
    var ropes = List[Int]()
    for r in part.ropes:
        var kept = r.kept(map, True)
        if not kept:
            raise Error("stream: a rope lost its body")
        if len(world.stream.ropes) > 0:
            ropes.append(world.stream.ropes.pop())
            world.ropes[ropes[len(ropes) - 1]] = kept.take()
        else:
            ropes.append(len(world.ropes))
            world.ropes.append(kept.take())
    var cloths = List[Int]()
    for c in part.cloths:
        var kept = c.kept(map, True)
        if not kept:
            raise Error("stream: a cloth lost its body")
        if len(world.stream.cloths) > 0:
            cloths.append(world.stream.cloths.pop())
            world.cloths[cloths[len(cloths) - 1]] = kept.take()
        else:
            cloths.append(len(world.cloths))
            world.cloths.append(kept.take())
    for c in part.characters:
        var kept = c.kept(map)
        if kept:
            world._put_character(kept.take())
    var now = _attach_entities(world, part, ids)
    _tie(world, p, now, came)
    world.stream.events.append(StreamEvent(world.tick, id, True, now^, map.joints.copy(), ropes^, cloths^))


def _shape_data(mut world: EmbedWorld, part: EmbedWorld, row: ColliderRow, last: Optional[ColliderRow]) -> ColliderRow:
    """`row` of the parcel's scene with its vertices in the world's tables: where they were before, when they still are
    there, or over an edited or moved mesh that nobody uses any more."""
    if not last:
        return world.scene.colliders.copy_geometry(part.scene.colliders, row)
    var was = last.value()
    var free = True
    if row.shape == ShapeKind.trimesh or row.shape == ShapeKind.heightfield:
        for j in range(len(world.scene.bset)):
            if world.scene.colliders.mesh_id[j] == was.mesh_id and world.scene.colliders.shape[j] == was.shape and not world.scene.bset.is_removed(j):
                free = False
    if not free:
        return world.scene.colliders.copy_geometry(part.scene.colliders, row)
    if world.scene.colliders.same_data(was, part.scene.colliders, row):
        var out = row
        out.hull_id = was.hull_id
        out.mesh_id = was.mesh_id
        return out
    return world.scene.colliders.copy_geometry(part.scene.colliders, row, was)


def _attach_entities(mut world: EmbedWorld, part: EmbedWorld, ids: List[BodyId]) raises WorldError -> List[Int64]:
    """One new entity for each of `part`, in the order of their ids. Returns the handles."""
    var out = List[Int64]()
    var es = List[Entity]()
    ref from_ = part.ents.ecs
    if not part.ents.on:  # only bodies, each by itself
        for id in ids:
            world.ents.adopt(id)
            out.append(pack_entity(world.ents.entity_of(id)))
        return out^
    for k in range(len(from_.backend.gens)):
        var e = Entity(k, from_.backend.gens[k])
        if not from_.is_alive(e):
            raise Error("stream: a parcel with a hole")
        var x = world.ents.spawn(part.entity_dim(pack_entity(e)), part.entity_plane(pack_entity(e)))
        es.append(x)
        out.append(pack_entity(x))
        world.ents.set_tags(x, part.ents.tags(e))
        if from_.has[EntityPersistent](e):
            world.ents.ecs.set(x, EntityPersistent())
        var b = part.ents.body(e)
        if b.slot >= 0:
            world.ents.link(x, ids[b.index()])
            if from_.has[BodyLocal](e):
                world.ents.set_carried(x, from_.get[BodyLocal](e))
        else:
            var t = from_.get[Transform](e)
            world.ents.set_local(x, EntityPose(t.translation, t.rotation))
    var filled = Dict[Int, List[Int]]()  # relation and source -> the places its targets had, of those that are in
    for g in from_.rels.edges():
        var key = g.rel * len(es) + g.src.id
        if key not in filled:
            filled[key] = List[Int]()
        var at = 0
        for x in filled[key]:
            at += Int(x < g.fwd_at)
        filled[key].append(g.fwd_at)
        world.ents.ecs.rels.insert(EdgeAt(g.rel, es[g.src.id], es[g.dst.id], at, -1))
    world.ents.plan.ok = False
    return out^


def _tie(mut world: EmbedWorld, p: Parcel, now: List[Int64], came: Dict[Int, Int]) raises WorldError:
    """Put back the edges between parcel `p`, whose entities are `now`, and the rest: what is loaded at once, what is not
    when it comes."""
    for l in p.has[].links:
        var other = l.other
        if l.parcel >= 0:
            if case .some(k) = came.find(l.parcel):
                other = world.stream.events[k].handle(l.other)
            else:
                var at = world.stream.find(l.parcel)
                if at >= 0:
                    world.stream.parcels[at].has[].links.append(ParcelLink(l.rel, Int(l.other), not l.outgoing, -1, now[l.mine]))
                continue
        if other != NO_ENTITY and world.entity_alive(other):
            var a = world.ents.unpack(now[l.mine])
            var b = world.ents.unpack(other)
            world.ents.ecs.relate(l.rel, a if l.outgoing else b, b if l.outgoing else a)
