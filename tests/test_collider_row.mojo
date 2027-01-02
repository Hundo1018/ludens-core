# tier: component  (override: diag.bytes only writes the module's save bytes, it is not a second package under test)
"""One collider as a row, and its shape's own data copied to another set (ROADMAP 17.43): what an undo step keeps.

  1. Every per-collider list of `ColliderSet` is a field of `ColliderRow`, or named below with the reason it is not. A
     list added to the set and forgotten here fails.
  2. `row` / `set_row` are exact for all nine kinds of shape and invalidate the narrow phase's reuse cache.
  3. `copy_geometry` gives another set the same shape bit for bit: vertices, faces, tree, block bounds, edge flags,
     materials, children of a compound with their hulls. Changing the copy leaves the original alone, and back.
  4. `same_data` finds one changed number in any table.
  5. `surface` / `set_surface` hold what can be edited in place on a mesh or heightfield: edge flags and materials.
"""

from collision.collider_set import ColliderRow, ColliderSet, CompoundSpec, ShapeKind
from geometry.quat import Quat
from geometry.sdf_grid import SdfGrid
from geometry.vec import Real, Vec3
from harness.columns import field_names, list_columns
from harness.runner import Suite

comptime KINDS = 9
# not in the row: the shapes' own tables, reached through hull_id / mesh_id, and `carrier`, which the world sets every tick
comptime TABLES = "hulls meshes fields sdfs kid_desc kid_pos kid_rot comp_first comp_n"
comptime DERIVED = "carrier"


def word(v: Real) -> UInt64:
    return UInt64(Float64(v).to_bits())


def put(mut out: List[UInt64], v: Vec3):
    out.append(word(v[0]))
    out.append(word(v[1]))
    out.append(word(v[2]))


def put_all(mut out: List[UInt64], v: List[Real]):
    out.append(UInt64(len(v)))
    for x in v:
        out.append(word(x))


def hull_words(cs: ColliderSet, k: Int, mut out: List[UInt64]):
    ref h = cs.hulls[k]
    put_all(out, h.v)
    put_all(out, h.f)
    put_all(out, h.fo)
    out.append(word(h.round_r))


def words(cs: ColliderSet, r: ColliderRow) -> List[UInt64]:
    """Everything the row says about the shape, the ids of its tables' rows left out and what is behind them put in."""
    var out = List[UInt64]()
    out.append(UInt64(r.shape.code()))
    put(out, r.half)
    put(out, r.world_aabb.min)
    put(out, r.world_aabb.max)
    out.append(UInt64(r.category))
    out.append(UInt64(r.mask))
    out.append(UInt64(r.sensor))
    if r.shape == ShapeKind.hull:
        hull_words(cs, r.hull_id, out)
    elif r.shape == ShapeKind.trimesh:
        ref m = cs.meshes[r.mesh_id]
        put_all(out, m.v)
        for i in m.idx:
            out.append(UInt64(i))
        put_all(out, m.nrm)
        for a in m.active:
            out.append(UInt64(a))
        for a in m.convex:
            out.append(UInt64(a))
        for a in m.flat:
            out.append(UInt64(a))
        for a in m.material:
            out.append(UInt64(a))
        out.append(UInt64(m.default_active))
        out.append(UInt64(m.bvh.root))
        for n in m.bvh.nodes:
            put(out, n.box.min)
            put(out, n.box.max)
            out.append(UInt64(n.left + 1))
            out.append(UInt64(n.right + 1))
            out.append(UInt64(n.proxy + 1))
    elif r.shape == ShapeKind.heightfield:
        ref f = cs.fields[r.mesh_id]
        put_all(out, f.h)
        for i in [f.nx, f.nz, f.nbx, f.nbz]:
            out.append(UInt64(i))
        for v in [f.cell, f.ox, f.oz, f.active_cos]:
            out.append(word(v))
        put_all(out, f.bmin)
        put_all(out, f.bmax)
        for a in f.material:
            out.append(UInt64(a))
    elif r.shape == ShapeKind.sdf:
        ref g = cs.sdfs[r.mesh_id]
        out.append(UInt64(g.res))
        put(out, g.origin)
        out.append(word(g.cell))
        put_all(out, g.values)
    elif r.shape == ShapeKind.compound:
        var n = cs.comp_n[r.mesh_id]
        out.append(UInt64(n))
        for k in range(cs.comp_first[r.mesh_id], cs.comp_first[r.mesh_id] + n):
            var d = cs.kid_desc[k]
            out.append(UInt64(d.kind.code()))
            put(out, d.half)
            put(out, cs.kid_pos[k])
            var q = cs.kid_rot[k]
            for v in [q.x, q.y, q.z, q.w]:
                out.append(word(v))
            if d.hid >= 0:
                hull_words(cs, d.hid, out)
    return out^


def tetra(s: Real) -> List[Real]:
    return [s, s, s, -s, -s, s, -s, s, -s, s, -s, -s]


def ground(mut cs: ColliderSet, bump: Real) raises -> Int:
    """A 20 x 18 heightfield: more than one 16 x 16 block each way."""
    var h = List[Real]()
    for z in range(18):
        for x in range(20):
            h.append(bump * Real((x * 7 + z * 3) % 5))
    return cs.add_heightfield(h, 20, 18, 0.5, -3, 2)


def wedge(mut cs: ColliderSet) raises -> Int:
    var v: List[Real] = [0, 0, 0, 4, 0, 0, 4, 0.5, 4, 0, 1, 4, 2, 3, 2]
    return cs.add_trimesh(v, [0, 2, 1, 0, 3, 2, 0, 1, 4])


def nine(mut cs: ColliderSet) raises:
    """One collider of every kind, in kind order, each with edits the constructor does not make."""
    _ = cs.add(Vec3(1, 2, 3, 0))
    _ = cs.add_sphere(0.75)
    _ = cs.add_capsule(0.25, 0.5)
    var h = cs.add_hull(tetra(0.5))
    cs.hulls[cs.hull_id[h]].round_r = 0.125
    var m = wedge(cs)
    cs.set_active_angle(m, 2.0)
    cs.set_materials(m, [3, 0, 9])
    var g = ground(cs, 0.25)
    _ = cs.deform_heightfield(g, 1, 4, 2, -0.7)
    cs.set_active_angle(g, 0.3)
    var ids = List[Int](length=cs.fields[cs.mesh_id[g]].ntri(), fill=1)
    ids[5] = 4
    cs.set_materials(g, ids)
    var grid = SdfGrid(4, Vec3(-1, -1, -1, 0), 0.5)
    for i in range(64):
        grid.values[i] = Real(i % 9) - 4
    _ = cs.add_sdf(grid^)
    _ = cs.add_ellipsoid(Vec3(0.5, 1, 1.5, 0))
    var spec = CompoundSpec()
    spec.box(Vec3(0.5, 0.5, 0.5, 0), Vec3(1, 0, 0, 0), Quat(0, 0.6, 0, 0.8))
    spec.hull(tetra(0.25), Vec3(-1, 0, 0, 0))
    spec.sphere(0.3, Vec3(0, 1, 0, 0))
    _ = cs.add_compound(spec)
    for i in range(KINDS):
        cs.set_filter(i, UInt32(1 << i), UInt32(0xFF00 + i))
    cs.set_sensor(2, True)


def others(mut cs: ColliderSet) raises:
    """Shapes that are there already, so ids do not happen to agree."""
    _ = cs.add_hull(tetra(1))
    _ = cs.add_hull(tetra(2))
    _ = wedge(cs)
    _ = ground(cs, 1)
    _ = cs.add_sdf(SdfGrid(2, Vec3(0, 0, 0, 0), 1))
    var spec = CompoundSpec()
    spec.hull(tetra(1), Vec3(0, 0, 0, 0))
    _ = cs.add_compound(spec)


def tables() -> List[String]:
    var out = List[String]()
    for x in String(TABLES).split(" "):
        out.append(String(x))
    return out^


def test_columns(mut s: Suite):
    var row = field_names[ColliderRow]()
    var known = tables()
    var lists = list_columns[ColliderSet]()
    var missing = String()
    var held = 0
    for name in lists:
        if name in row:
            held += 1
        elif name not in known and name != DERIVED:
            missing += " " + name
    s.check(missing == "", "every per-collider list is in the row or listed as left out:" + missing)
    s.eqi(held, len(row), "every field of the row is a list of the set")
    s.eqi(len(lists), len(row) + len(known) + 1, "the lists left out exist")


def test_rows(mut s: Suite) raises:
    var a = ColliderSet()
    nine(a)
    var kinds = 0
    var exact = 0
    for i in range(KINDS):
        kinds += Int(a.shape[i].code() == i)
        var before = words(a, a.row(i))
        var r = a.row(i)
        # another shape in the slot, then the row back: the table rows are still there
        _ = a.add(Vec3(9, 9, 9, 0), i)
        var differs = words(a, a.row(i)) != before
        var e = a.epoch
        a.set_row(i, r)
        exact += Int(differs and words(a, a.row(i)) == before and a.epoch != e)
    s.eqi(kinds, KINDS, "the set has one of each kind")
    s.eqi(exact, KINDS, "kinds whose row came back exactly, with a new epoch")


def test_copies(mut s: Suite) raises:
    var a = ColliderSet()
    nine(a)
    var b = ColliderSet()
    others(b)
    var same = 0
    for i in range(KINDS):
        var r = b.copy_geometry(a, a.row(i))
        var j = b.add(Vec3(1, 1, 1, 0))
        b.set_row(j, r)
        same += Int(words(b, b.row(j)) == words(a, a.row(i)))
    s.eqi(same, KINDS, "kinds copied to another set bit for bit")
    # a set that only keeps shapes, without a collider of its own
    var shelf = ColliderSet()
    var rows = List[ColliderRow]()
    for i in range(KINDS):
        rows.append(shelf.copy_geometry(a, a.row(i)))
    s.eqi(len(shelf.shape), 0, "copying geometry adds no collider")
    s.check(shelf.geometry_bytes() > 2000 and ColliderSet().geometry_bytes() == 0, "geometry_bytes counts what is kept")
    var was = List[List[UInt64]]()
    for i in range(KINDS):
        was.append(words(a, a.row(i)))
    _ = a.deform_heightfield(ShapeKind.heightfield.code(), 1, 4, 2, 5)
    a.set_materials(ShapeKind.trimesh.code(), List[Int]())
    a.hulls[a.hull_id[ShapeKind.hull.code()]].v[0] = 77
    a.sdfs[a.mesh_id[ShapeKind.sdf.code()]].values[3] = 77
    a.kid_pos[a.comp_first[a.mesh_id[ShapeKind.compound.code()]]] = Vec3(7, 7, 7, 0)
    var kept = 0
    var changed = 0
    for i in range(KINDS):
        kept += Int(words(shelf, rows[i]) == was[i])
        changed += Int(words(a, a.row(i)) != was[i])
    s.eqi(changed, 5, "the originals were edited")
    s.eqi(kept, KINDS, "the copies stay what they were")


def test_same_data(mut s: Suite) raises:
    var a = ColliderSet()
    nine(a)
    var shelf = ColliderSet()
    others(shelf)
    var rows = List[ColliderRow]()
    var same = 0
    for i in range(KINDS):
        rows.append(shelf.copy_geometry(a, a.row(i)))
        same += Int(a.same_data(a.row(i), shelf, rows[i]))
    s.eqi(same, KINDS, "kinds whose copy has the same data as the original")
    var n = ColliderSet()
    var none = 0
    for i in range(KINDS):
        none += Int(n.same_data(a.row(i), shelf, rows[i]))
    s.eqi(none, 4, "a set without the row has not (four kinds are all in the row)")
    var other = rows[ShapeKind.hull.code()]
    other.hull_id = 0
    s.check(not a.same_data(a.row(ShapeKind.hull.code()), shelf, other), "another hull is another hull")
    # one number changed in each table
    var kept = 0
    for k in range(12):
        var b = ColliderSet()
        nine(b)
        if k == 0:
            b.hulls[b.hull_id[ShapeKind.hull.code()]].v[4] += 0.25
        elif k == 1:
            b.meshes[b.mesh_id[ShapeKind.trimesh.code()]].v[4] += 0.25
        elif k == 2:
            b.meshes[b.mesh_id[ShapeKind.trimesh.code()]].active[1] ^= 1
        elif k == 3:
            b.meshes[b.mesh_id[ShapeKind.trimesh.code()]].material[1] = 5
        elif k == 4:
            b.fields[b.mesh_id[ShapeKind.heightfield.code()]].h[40] += 0.25
        elif k == 5:
            b.fields[b.mesh_id[ShapeKind.heightfield.code()]].active_cos = 0.5
        elif k == 6:
            b.sdfs[b.mesh_id[ShapeKind.sdf.code()]].values[9] += 0.25
        elif k == 7:
            b.kid_pos[b.comp_first[b.mesh_id[ShapeKind.compound.code()]] + 2] = Vec3(7, 7, 7, 0)
        elif k == 8:
            b.hulls[b.kid_desc[b.comp_first[b.mesh_id[ShapeKind.compound.code()]] + 1].hid].v[3] += 0.25
        elif k == 9:
            b.hulls[b.hull_id[ShapeKind.hull.code()]].round_r += 0.25
        elif k == 10:
            b.kid_rot[b.comp_first[b.mesh_id[ShapeKind.compound.code()]] + 2].y += 0.25
        else:
            b.kid_desc[b.comp_first[b.mesh_id[ShapeKind.compound.code()]] + 2].half[2] += 0.25
        for i in range(KINDS):
            kept += Int(b.same_data(b.row(i), shelf, rows[i]))
    s.eqi(kept, 12 * (KINDS - 1), "one number changed: that shape differs and no other")


def test_surface(mut s: Suite) raises:
    var a = ColliderSet()
    nine(a)
    var ok = 0
    for i in [ShapeKind.trimesh.code(), ShapeKind.heightfield.code()]:
        var before = words(a, a.row(i))
        var sf = a.surface(i)
        s.check(sf == a.surface(i), "a surface equals itself, kind " + String(i))
        a.set_active_angle(i, -1)
        s.check(sf != a.surface(i), "edge flags are part of it, kind " + String(i))
        a.set_surface(i, sf)
        a.set_materials(i, List[Int]())
        s.check(sf != a.surface(i), "materials are part of it, kind " + String(i))
        var e = a.epoch
        a.set_surface(i, sf)
        ok += Int(words(a, a.row(i)) == before and a.epoch != e)
    s.eqi(ok, 2, "surfaces put back exactly, with a new epoch")
    s.check(a.surface(ShapeKind.box.code()) == a.surface(ShapeKind.hull.code()), "a shape without a surface has an empty one")
    var r = a.row(ShapeKind.trimesh.code())
    var was = a.surface(ShapeKind.trimesh.code())
    _ = a.add(Vec3(1, 1, 1, 0), ShapeKind.trimesh.code())
    s.check(a.surface_of(r) == was and a.surface(ShapeKind.trimesh.code()) != was, "with another shape in the slot the row still finds it")
    var f = a.row(ShapeKind.heightfield.code())
    s.check(r.same_geometry(r) and not r.same_geometry(f), "row 0 of the meshes is not row 0 of the heightfields")


def main() raises:
    var s = Suite("collider_row")
    test_columns(s)
    test_rows(s)
    test_copies(s)
    test_same_data(s)
    test_surface(s)
    s.finish()
