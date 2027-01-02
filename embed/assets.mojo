"""Shape assets: the hulls, triangle meshes and height fields a world makes bodies from by id (ROADMAP 17.12, 17.97).

A scene file does not hold vertices, it names the asset they are in. The host gives a world the contents of the ids it is
going to use (`EmbedWorld.define_hull`, `define_trimesh`, `define_heightfield`) and makes bodies of them
(`EmbedWorld.add_asset`, `embed.scene_io.import_scene`). The table is the host's, like its settings: `EmbedWorld.save` has the
asset id of each body and the vertices it was made with, but not the table, and `load` leaves the table as it is.

`place_asset` is the one way from an asset to a body, for the first one and for one read back from a scene: both get the same
bits for the same asset, mass and pose.
"""

from std.math import isfinite

from collision.broadphase import BroadPhase
from collision.collider_set import CompoundSpec
from geometry.quat import Quat
from geometry.vec import Real, Vec3
from physics.body_set import BodyId
from physics.mass_props import hull_mass
from physics.rigid6 import Inertia3, Pose6, QuatBody6, placed_vertices
from physics.solver6 import ContactScene6
from embed.world_error import WorldError


enum AssetKind(Equatable, ImplicitlyCopyable, Writable):
    case hull
    case mesh
    case heightfield

    def word(self) -> String:
        """How a scene file names it."""
        match self:
            case .hull:
                return "hull"
            case .mesh:
                return "mesh"
            case .heightfield:
                return "heightfield"


struct ShapeAsset(Copyable, Movable):
    """What one id stands for. `hull_asset`, `mesh_asset` and `field_asset` make one, checked."""

    var kind: AssetKind
    var values: List[Real]  # hull and mesh: x, y, z per vertex; height field: the heights, row-major by z
    var tris: List[Int]  # mesh: three vertices per triangle
    var volume: Real  # hull
    var nx: Int  # height field, as for `EmbedWorld.add_heightfield`
    var nz: Int
    var cell: Real
    var ox: Real
    var oz: Real

    def __init__(out self, kind: AssetKind, var values: List[Real]):
        self.kind = kind
        self.values = values^
        self.tris = List[Int]()
        self.volume = 0
        self.nx = 0
        self.nz = 0
        self.cell = 0
        self.ox = 0
        self.oz = 0

    def same(self, o: Self) -> Bool:
        return (
            self.kind == o.kind and self.values == o.values and self.tris == o.tris and self.nx == o.nx and self.nz == o.nz
            and self.cell == o.cell and self.ox == o.ox and self.oz == o.oz
        )


def _flat(who: String, verts: List[Vec3]) raises WorldError -> List[Real]:
    var out = List[Real](capacity=3 * len(verts))
    for v in verts:
        if not (isfinite(v[0]) and isfinite(v[1]) and isfinite(v[2])):
            raise Error(who + ": vertices must be finite")
        out.append(v[0])
        out.append(v[1])
        out.append(v[2])
    return out^


def hull_asset(who: String, verts: List[Vec3]) raises WorldError -> ShapeAsset:
    """The convex hull of 4 to 4096 points. `who` opens the message of an error."""
    if len(verts) < 4 or len(verts) > 4096:
        raise Error(who + ": need 4 to 4096 vertices")
    var out = ShapeAsset(AssetKind.hull, _flat(who, verts))
    out.volume = hull_mass(out.values, Real(1))[0]
    if not (out.volume > Real(1e-12)):
        raise Error(who + ": the vertices span no volume")
    return out^


def mesh_asset(who: String, verts: List[Vec3], tris: List[Int]) raises WorldError -> ShapeAsset:
    if len(verts) < 3 or len(tris) < 3 or len(tris) % 3 != 0:
        raise Error(who + ": need >= 3 vertices and a multiple of 3 indices")
    var out = ShapeAsset(AssetKind.mesh, _flat(who, verts))
    for i in tris:
        if i < 0 or i >= len(verts):
            raise Error(who + ": an index is outside the vertex list")
    out.tris = tris.copy()
    return out^


def field_asset(who: String, heights: List[Real], nx: Int, nz: Int, cell: Real, ox: Real, oz: Real) raises WorldError -> ShapeAsset:
    if nx < 2 or nz < 2 or len(heights) != nx * nz:
        raise Error(who + ": need nx, nz >= 2 and nx * nz heights")
    if not (cell > 0) or not isfinite(cell) or not isfinite(ox) or not isfinite(oz):
        raise Error(who + ": cell must be > 0 and the origin finite")
    for h in heights:
        if not isfinite(h):
            raise Error(who + ": heights must be finite")
    var out = ShapeAsset(AssetKind.heightfield, heights.copy())
    out.nx = nx
    out.nz = nz
    out.cell = cell
    out.ox = ox
    out.oz = oz
    return out^


def turned(q: Quat) -> Bool:
    return q.x != 0 or q.y != 0 or q.z != 0


def place_asset[BP: BroadPhase](
    mut sc: ContactScene6[QuatBody6, BP], a: ShapeAsset, pos: Vec3, rot: Quat, mass: Real, is_static: Bool
) raises WorldError -> BodyId:
    """A body of `a` with the asset's frame at `pos`, `rot`. A hull's own origin is its centre of mass, so its pose is not
    the one given; `mass` is its mass to the bit. A mesh and a height field are static, and a height field cannot turn."""
    var b = QuatBody6.at_rest(pos, Inertia3.box(Real(1), 1, 1, 1))
    b.q = rot
    match a.kind:
        case .hull:
            var spec = CompoundSpec()
            spec.hull(a.values, Vec3(0), Quat.identity())
            var id = sc.add_compound(b, spec, (mass if not is_static else Real(1)) / a.volume, is_static)
            if not is_static:
                # density * volume is `mass` but for a rounding, and a scene that was read back would add another one
                sc.bset.bodies[id.index()].inertia.mass = mass
            return id
        case .mesh:
            return sc.add_trimesh(b, placed_vertices(b, a.values), a.tris)
        case .heightfield:
            if turned(rot):
                raise Error("a height field cannot be turned")
            if pos[1] == 0:
                return sc.add_heightfield(b, a.values, a.nx, a.nz, a.cell, a.ox + pos[0], a.oz + pos[2])
            var up = List[Real](capacity=len(a.values))
            for h in a.values:
                up.append(h + pos[1])
            return sc.add_heightfield(b, up, a.nx, a.nz, a.cell, a.ox + pos[0], a.oz + pos[2])
