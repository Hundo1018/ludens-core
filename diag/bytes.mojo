"""Numbers as little-endian bytes, and the FNV-1a hash: the one place for both (ROADMAP 17.110).

Every binary format of the engine (snapshots, captures, save sections, caches, .vdb / .abc files, transfer blobs) writes
numbers least significant byte first, whatever the machine. The width is that of the value's type: an `Int` or a
`UInt64` is 8 bytes, a `Float32` its 4-byte IEEE pattern.

    put(out, 7)                                     # Int: 8 bytes
    put(out, UInt32(7))                             # 4 bytes
    var n = take[DType.int](data, at, "save: truncated")
    var x = take[DType.float32](data, at, "save: truncated")
"""

from std.sys import size_of

comptime FNV_OFFSET = UInt64(0xCBF29CE484222325)
comptime _FNV_PRIME = UInt64(0x100000001B3)


def put[T: DType, //](mut out: List[UInt8], v: Scalar[T]):
    out.extend(Span(v.as_bytes[endian=.little]()))


def put_at[T: DType, //](mut out: List[UInt8], pos: Int, v: Scalar[T]):
    """Overwrite the bytes at `pos`, for a size that is known only after what it counts."""
    var b = v.as_bytes[endian=.little]()
    for k in range(len(b)):
        out[pos + k] = b[k]


def peek[T: DType](data: Span[UInt8, _], pos: Int) -> Optional[Scalar[T]]:
    """The number at `pos`, or None when it is not wholly inside `data`."""
    comptime n = size_of[Scalar[T]]()
    if pos < 0 or pos > len(data) - n:
        return None
    var b = Array[UInt8, n](fill=0)
    for k in range(n):
        b[k] = data[pos + k]
    return Scalar[T].from_bytes[endian=.little](b)


def take[T: DType](data: Span[UInt8, _], mut pos: Int, truncated: StaticString) raises -> Scalar[T]:
    """The number at `pos`, and `pos` moved past it. Raises `truncated` when it is not wholly inside `data`."""
    if case .some(v) = peek[T](data, pos):
        pos += size_of[Scalar[T]]()
        return v
    raise Error(truncated)


def fold(h: UInt64, v: UInt64) -> UInt64:
    """One step of FNV-1a with a whole number in place of a byte. Start from `FNV_OFFSET`."""
    return (h ^ v) * _FNV_PRIME


def fnv1a(data: Span[UInt8, _], start: UInt64 = FNV_OFFSET) -> UInt64:
    """64-bit FNV-1a of the bytes."""
    var h = start
    for b in data:
        h = fold(h, UInt64(b))
    return h
