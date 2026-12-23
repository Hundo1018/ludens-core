"""Byte differences of single fields (ROADMAP 17.43): what an undo step keeps of an edited row.

A row is any plain-data struct: a component, the columns of one body, a joint. Its fields come from the reflection
schema (17.11), so a field added to the struct is compared without a list to update. A step stores (field, bytes
before, bytes after) for the fields that changed and nothing for the others. Undo writes those bytes back, so what
the simulation did to the other fields in the meantime stays.

    var f = RowFields(schema_of[Row]())
    var d = FieldDiffs()
    var rec = d.record(f, before, after)
    d.write(f, rec, now, redo=False)     # `now` has the old values of the fields that changed

Many rows, of different types, share one `FieldDiffs`; the span of a record says where its fields start. `join` makes
one record of two that follow each other: a drag that is undone in one step.
"""

from .schema import TypeSchema


struct RowFields(Copyable, Movable):
    """The fields of one row type that are compared, in the order of the schema."""

    var path: List[String]
    var offset: List[Int]
    var size: List[Int]

    def __init__(out self, schema: TypeSchema):
        self.path = List[String]()
        self.offset = List[Int]()
        self.size = List[Int]()
        for f in schema.fields:
            self._add(f.name, f.offset, f.size)

    def __init__(out self, schema: TypeSchema, skip: List[String]) raises:
        """Without the fields named in `skip`: a path, or a struct for every field in it. Raises for a name that matches
        nothing."""
        self.path = List[String]()
        self.offset = List[Int]()
        self.size = List[Int]()
        var used = List[Bool](length=len(skip), fill=False)
        for f in schema.fields:
            var out_ = False
            for k in range(len(skip)):
                if f.name == skip[k] or f.name.startswith(skip[k] + "."):
                    used[k] = True
                    out_ = True
            if not out_:
                self._add(f.name, f.offset, f.size)
        for k in range(len(skip)):
            if not used[k]:
                raise Error("RowFields: " + schema.name + " has no field '" + skip[k] + "'")

    def _add(mut self, name: String, offset: Int, size: Int):
        self.path.append(name)
        self.offset.append(offset)
        self.size.append(size)


@fieldwise_init
struct DiffSpan(Copyable, ImplicitlyCopyable, Movable):
    """The changed fields of one row in a `FieldDiffs`."""

    var first: Int
    var n: Int
    var byte: Int  # where their bytes start


struct FieldDiffs(Copyable, Defaultable, Movable):
    var field: List[UInt16]  # index into the `RowFields` of the row's type, ascending within a record
    var old: List[UInt8]
    var new: List[UInt8]

    def __init__(out self):
        self.field = List[UInt16]()
        self.old = List[UInt8]()
        self.new = List[UInt8]()

    def bytes(self) -> Int:
        return 2 * len(self.field) + len(self.old) + len(self.new)

    def record[T: AnyType](
        mut self, f: RowFields, before: T, after: T, also: List[Bool] = List[Bool]()
    ) -> DiffSpan:
        """Append the fields of `f` whose bytes differ, and those marked in `also` (one mark per field, or none at all)
        even when they do not. `T` must be the type `f` was made from."""
        var out = DiffSpan(len(self.field), 0, len(self.old))
        var a = Pointer(to=before).unsafe_bitcast[UInt8]()
        var b = Pointer(to=after).unsafe_bitcast[UInt8]()
        for i in range(len(f.offset)):
            var at = f.offset[i]
            var differs = len(also) > 0 and also[i]
            for k in range(f.size[i]):
                if a.unsafe_offset(at + k)[] != b.unsafe_offset(at + k)[]:
                    differs = True
                    break
            if not differs:
                continue
            self.field.append(UInt16(i))
            for k in range(f.size[i]):
                self.old.append(a.unsafe_offset(at + k)[])
                self.new.append(b.unsafe_offset(at + k)[])
            out.n += 1
        return out

    def write[T: AnyType](self, f: RowFields, s: DiffSpan, mut row: T, redo: Bool):
        """Put the old (or with `redo` the new) bytes of the record's fields into `row`."""
        var p = Pointer(to=row).unsafe_bitcast[UInt8]()
        var byte = s.byte
        for i in range(s.first, s.first + s.n):
            var j = Int(self.field[i])
            for k in range(f.size[j]):
                p.unsafe_offset(f.offset[j] + k)[] = self.new[byte + k] if redo else self.old[byte + k]
            byte += f.size[j]

    def join(mut self, f: RowFields, a: FieldDiffs, sa: DiffSpan, b: FieldDiffs, sb: DiffSpan) -> DiffSpan:
        """Append the change `sa` followed by `sb` of the same row: per field the old bytes of the first and the new
        bytes of the last. A field that ends as it began is left out."""
        var out = DiffSpan(len(self.field), 0, len(self.old))
        var i = 0
        var j = 0
        var ai = sa.byte
        var bj = sb.byte
        while i < sa.n or j < sb.n:
            var fa = Int(a.field[sa.first + i]) if i < sa.n else len(f.size)
            var fb = Int(b.field[sb.first + j]) if j < sb.n else len(f.size)
            var g = min(fa, fb)
            var size = f.size[g]
            var differs = False
            for k in range(size):
                var x = a.old[ai + k] if fa == g else b.old[bj + k]
                var y = b.new[bj + k] if fb == g else a.new[ai + k]
                self.old.append(x)
                self.new.append(y)
                differs = differs or x != y
            if differs:
                self.field.append(UInt16(g))
                out.n += 1
            else:
                self.old.shrink(len(self.old) - size)
                self.new.shrink(len(self.new) - size)
            if fa == g:
                i += 1
                ai += size
            if fb == g:
                j += 1
                bj += size
        return out
