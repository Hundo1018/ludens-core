# tier: component  (override: diag.bytes only writes the module's save bytes, it is not a second package under test)
"""Byte differences of single fields (ROADMAP 17.43): what an undo step keeps of an edited row.

  1. One changed field is one record, named by its path; writing it back leaves the other fields as they are now.
  2. Equal rows give nothing. Values are compared as bytes: 0.0 and -0.0 differ, a NaN equals the same NaN.
  3. Fields can be left out by path or by the struct they are in; a name that matches nothing is an error.
  4. Joining the steps of a drag keeps the first old and the last new value of every field any of them changed, and
     drops a field that came back to where it was.
  5. Flipping one byte of any field finds exactly that field; 2000 random pairs of rows go back and forth bit for bit.
"""

from std.math import nan
from ecs.field_diff import FieldDiffs, RowFields
from ecs.schema import schema_of
from harness.runner import Suite


@fieldwise_init
struct Turn(Copyable, ImplicitlyCopyable, Movable):
    var x: Float32
    var w: Float32


@fieldwise_init
struct Place(Copyable, ImplicitlyCopyable, Movable):
    var pos: SIMD[DType.float32, 4]
    var turn: Turn


@fieldwise_init
struct Row(Copyable, ImplicitlyCopyable, Movable):
    var small: UInt8
    var place: Place
    var big: Int64
    var on: Bool
    var f: Float32
    var wide: Float64


def row() -> Row:
    return Row(3, Place(SIMD[DType.float32, 4](1, 2, 3, 0), Turn(0.5, 0.75)), -7, True, 1.5, 2.25)


def same(a: Row, b: Row, f: RowFields) -> Bool:
    var d = FieldDiffs()
    return d.record(f, a, b).n == 0


def next(mut s: UInt64) -> UInt64:
    s ^= s << 13
    s ^= s >> 7
    s ^= s << 17
    return s


def random_row(mut s: UInt64) -> Row:
    var r = row()
    if next(s) & 1 == 0:
        r.small = UInt8(next(s) & 3)
    if next(s) & 1 == 0:
        r.place.pos[Int(next(s) & 3)] = Float32(next(s) & 7)
    if next(s) & 1 == 0:
        r.place.turn.x = Float32(next(s) & 7) - 3
    if next(s) & 1 == 0:
        r.place.turn.w = Float32(next(s) & 7)
    if next(s) & 1 == 0:
        r.big = Int64(next(s))
    if next(s) & 1 == 0:
        r.on = next(s) & 1 == 0
    if next(s) & 1 == 0:
        r.wide = Float64(next(s) & 1023) / 8
    return r


def main() raises:
    var s = Suite("field_diff")
    var f = RowFields(schema_of[Row]())
    s.check(len(f.path) == 8, "a row of 6 fields with 2 nested structs has 8 fields to compare: " + String(len(f.path)))

    # 1. one field
    var a = row()
    var b = a
    b.place.turn.x = 9
    var d = FieldDiffs()
    var rec = d.record(f, a, b)
    s.check(rec.n == 1 and f.path[Int(d.field[rec.first])] == "place.turn.x", "one edit is one record with its path")
    s.check(len(d.old) == 4 and len(d.new) == 4, "it holds the 4 bytes before and the 4 after")
    var now = b
    now.big = 1234  # something else moved on since
    d.write(f, rec, now, redo=False)
    s.check(now.place.turn.x == 0.5 and now.big == 1234, "undo writes that field and leaves the rest")
    d.write(f, rec, now, redo=True)
    s.check(now.place.turn.x == 9 and now.big == 1234, "redo too")

    # 2. bytes, not values
    s.check(same(a, a, f), "equal rows give no record")
    var z = a
    z.f = 0.0
    var mz = a
    mz.f = -0.0
    s.check(not same(z, mz, f), "0.0 and -0.0 are different")
    var n1 = a
    n1.f = nan[DType.float32]()
    s.check(same(n1, n1, f) and not same(n1, a, f), "a NaN is the same as itself and different from a number")

    # 3. fields left out
    var no_place = RowFields(schema_of[Row](), ["place", "on"])
    b.on = False
    b.wide = 5
    s.check(len(no_place.path) == 4, "leaving out a struct leaves out its fields")
    var d3 = FieldDiffs()
    var r3 = d3.record(no_place, a, b)
    s.check(r3.n == 1 and no_place.path[Int(d3.field[r3.first])] == "wide", "only the fields kept are compared")
    var refused = False
    try:
        _ = RowFields(schema_of[Row](), ["plaice"])
    except:
        refused = True
    s.check(refused, "a name that is no field is an error")
    refused = False
    try:
        _ = RowFields(schema_of[Row](), ["pla"])
    except:
        refused = True
    s.check(refused, "nor is the start of a name")

    # 4. a drag
    var p0 = row()
    var p1 = p0
    p1.place.pos[0] = 10
    p1.f = 3
    var p2 = p1
    p2.place.pos[0] = 20
    p2.small = 99
    var p3 = p2
    p3.f = p0.f  # back to where it was
    var ab = FieldDiffs()
    var ra = ab.record(f, p0, p1)
    var bc = FieldDiffs()
    var rb = bc.record(f, p1, p2)
    var cd = FieldDiffs()
    var rc = cd.record(f, p2, p3)
    var one = FieldDiffs()
    var r1 = one.join(f, ab, ra, bc, rb)
    var all = FieldDiffs()
    var r2 = all.join(f, one, r1, cd, rc)
    s.check(r1.n == 3 and r2.n == 2, "joined: 3 fields, then 2 because one came back: " + String(r1.n) + " " + String(r2.n))
    var back = p3
    all.write(f, r2, back, redo=False)
    s.check(same(back, p0, f), "undo of the joined step is the state before the drag")
    all.write(f, r2, back, redo=True)
    s.check(same(back, p3, f), "and redo the state after it")
    var gone = FieldDiffs()
    var cancel = FieldDiffs()
    var rx = cancel.record(f, p1, p0)
    s.check(gone.join(f, ab, ra, cancel, rx).n == 0 and len(gone.old) == 0, "a change and its opposite join to nothing")

    # 5. every byte of every field, and random rows
    var found = 0
    var total = 0
    for i in range(len(f.path)):
        for k in range(f.size[i]):
            var x = row()
            var y = x
            var at = Pointer(to=y).unsafe_bitcast[UInt8]().unsafe_offset(f.offset[i] + k)
            at[] ^= 1
            var dd = FieldDiffs()
            var rr = dd.record(f, x, y)
            total += 1
            if rr.n == 1 and Int(dd.field[rr.first]) == i:
                found += 1
    s.check(found == total and total == 46, "one flipped byte is found in its field: " + String(found) + " of " + String(total))
    var seed = UInt64(88172645463325252)
    var good = 0
    var store = FieldDiffs()
    for _ in range(2000):
        var x = random_row(seed)
        var y = random_row(seed)
        var rr = store.record(f, x, y)
        var u = y
        store.write(f, rr, u, redo=False)
        var v = x
        store.write(f, rr, v, redo=True)
        if same(u, x, f) and same(v, y, f):
            good += 1
    s.check(good == 2000, "2000 random pairs in one store: " + String(good) + " go back and forth")
    s.finish()
