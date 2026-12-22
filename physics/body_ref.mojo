"""The component that links an ECS entity to a scene body, shared by `gameplay.runtime` and `embed.entities`."""

from ecs.component import ComponentType
from .body_set import BodyId


@fieldwise_init
struct RigidBodyRef(ComponentType):
    """Links an entity to a scene body. `id` is a stable `BodyId` (slot +
    generation, `physics.body_set`): after the body is removed, the id this
    component held reads `is_valid() == False` on `scene.bset` -- the same
    stale-handle contract `ecs.entity.Entity` already gives every other
    component."""

    comptime ID: Int = 2  # Transform is 0; 1 is free
    var id: BodyId
