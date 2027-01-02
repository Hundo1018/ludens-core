"""Replacing the level of a world (ROADMAP 17.97, slice 5; docs/design/17.97-hierarchy-levels.md).

A level is a scene under one root entity. `change_level` keeps the persistent entities (`EmbedWorld.set_persistent`: a
player, what they carry), removes everything else and adds the new scene under a new root, in one call and in the same
world. The result is the world that a new one would be with the same persistent entities and the same scene, bit for
bit: what stays goes through the snapshot encoding (`EmbedWorld.clear_level`), so nothing of the old level is left in an
order, a cache or a sleeping flag.

The scene's gravity, step and solver settings are not applied: they are the host's, as with `EmbedWorld.load`. Its material
rows are, over what the table holds.
"""

from embed.entities import EntityPose, LevelMap, NO_ENTITY
from embed.scene_io import SceneDoc, check_assets, fill_scene, validate_scene
from embed.world import EmbedWorld
from gameplay.level_flow import LevelDirector, LoadLevel
from gameplay.objectives import ObjectiveLog
from geometry.quat import Quat
from geometry.vec import Vec3
from embed.world_error import WorldError


struct LevelChange(Movable):
    var root: Int64  # the entity of the new level; `despawn_entity` unloads it
    var spawned: List[Int64]  # the entity of each `SceneDoc.entities`, or of each body when the scene lists none
    var kept: LevelMap  # old -> new handles of what stayed

    def __init__(out self, root: Int64, var spawned: List[Int64], var kept: LevelMap):
        self.root = root
        self.spawned = spawned^
        self.kept = kept^


def instantiate(mut world: EmbedWorld, doc: SceneDoc, parent: Int64 = NO_ENTITY) raises WorldError -> List[Int64]:
    """Add the scene `doc` to `world` below `parent`, whose frame its poses are in. Returns the entity of each
    `doc.entities`, or of each body when it lists none. Raises, with nothing changed, for a bad document or parent."""
    validate_scene(doc)
    var at = EntityPose(Vec3(0, 0, 0, 0), Quat.identity())
    if parent != NO_ENTITY:
        at = world.entity_pose(parent)
    check_assets(world, doc, at.rot)
    return fill_scene(world, doc, parent, at, True)


def change_level(mut world: EmbedWorld, doc: SceneDoc) raises WorldError -> LevelChange:
    """Replace everything that is not persistent by `doc`. Raises, with nothing changed, for a bad document and where
    `clear_level` does. Every handle from before is stale; `kept` has the new ones."""
    validate_scene(doc)
    check_assets(world, doc)
    var kept = world.clear_level()
    var root = world.spawn_entity(NO_ENTITY, Vec3(0, 0, 0, 0), Quat.identity())
    var spawned = instantiate(world, doc, root)
    return LevelChange(root, spawned^, kept^)


def load_level(mut world: EmbedWorld, mut director: LevelDirector, cmd: LoadLevel, doc: SceneDoc, mut log: ObjectiveLog) raises WorldError -> LevelChange:
    """What a host does with a `LoadLevel` command once it has read the level's scene: change the level, then report it,
    which releases the gameplay events held since the request. A bad scene raises and leaves the old level and the
    director as they were, still loading, so the host can try another file. Placing the player at `cmd.spawn` is the
    host's (`teleport_entity` with the handle from `kept`)."""
    if director.can_save() or cmd.level != director.pending:
        raise Error("load_level: level " + String(cmd.level) + " was not requested")
    var out = change_level(world, doc)
    director.loaded(cmd.level, log)
    return out^
