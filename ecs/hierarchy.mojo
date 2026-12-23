"""Derived parents-first ordering for transform propagation.

`Hierarchy` is an out-of-world helper rebuilt each pass from the world's nodes (whatever component marks one, e.g.
`Transform`) and its `CHILD_OF` edges (`World.set_parent`): a parents-first order, so a single linear walk computes
every world matrix. The world refuses cycles and deletes children with their parent, so neither can occur here.

`reparent` is `World.set_parent` for a world that propagates with `propagate_dirty`: it also marks the child's
transform, since nothing in the child itself changed."""

from .world import World
from .storage import StorageBackend
from .entity import Entity
from .component import ComponentType
from .transform import Transform


struct Hierarchy(Movable, Deinitable):
    var order: List[Entity]  # entities, every parent before its children
    var parent_of: List[Int]  # id -> parent id (-1 = root); sized max_id + 1

    def __init__(out self):
        self.order = List[Entity]()
        self.parent_of = List[Int]()

    @staticmethod
    def build[B: StorageBackend](w: World[B]) raises -> Hierarchy:
        """Order the world's `Transform` nodes (the matrix path)."""
        return Self.build_for[Transform](w)

    @staticmethod
    def build_for[T: ComponentType, B: StorageBackend](w: World[B]) raises -> Hierarchy:
        """Order the world's `T` nodes parents-first — `T` is whatever component
        marks a hierarchy node (e.g. `Transform` or `MotorTransform`). A node
        whose parent has no `T` is a root. Linear in the nodes, whatever order
        parents and children were spawned in."""
        var h = Hierarchy()
        var tes = w.query1[T]()
        var n = len(tes)
        if n == 0:
            return h^
        var max_id = 0
        for i in range(n):
            max_id = max(max_id, tes[i].id)

        var at = List[Int](length=max_id + 1, fill=-1)  # id -> index in tes, -1 once emitted
        h.parent_of = List[Int](length=max_id + 1, fill=-1)
        for i in range(n):
            at[tes[i].id] = i
        if not w.rels.is_empty():
            for i in range(n):
                var p = w.rels.parent_of(tes[i]).id
                if p >= 0 and p <= max_id and at[p] >= 0:
                    h.parent_of[tes[i].id] = p

        h.order = List[Entity](capacity=n)
        var up = List[Int]()  # the ancestors still to emit, nearest first
        for i in range(n):
            var id = tes[i].id
            while id >= 0 and at[id] >= 0:
                up.append(id)
                id = h.parent_of[id]
            while len(up) > 0:
                var x = up.pop()
                h.order.append(tes[at[x]])
                at[x] = -1
        return h^


def reparent[B: StorageBackend](mut w: World[B], child: Entity, parent: Entity) raises:
    """`World.set_parent`, keeping the child's local pose: its world pose changes at the next propagation. A
    `parent` of `Entity(-1, -1)` (what `parent_of` gives for a root) makes it a root."""
    if parent.id < 0:
        w.clear_parent(child)
    else:
        w.set_parent(child, parent)
    if w.has[Transform](child):
        var t = w.get[Transform](child)
        t.world_dirty = True
        w.set(child, t)
