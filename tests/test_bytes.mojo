# tier: unit
"""`diag.bytes`: byte order and width, reads at the end of the data, and FNV-1a against the values published with the
algorithm (Fowler, Noll, Vo; the test vectors of draft-eastlake-fnv)."""

from harness.runner import Suite
from diag.bytes import FNV_OFFSET, fnv1a, fold, peek, put, put_at, take


def main() raises:
    var s = Suite("bytes")

    var b = List[UInt8]()
    put(b, UInt32(0x01020304))
    put(b, -2)
    put(b, Float32(1))
    put(b, Float64(-2))
    put(b, Int32(-1))
    var want: List[UInt8] = [
        4, 3, 2, 1,  # least significant byte first
        0xFE, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,  # an Int is 8 bytes, two's complement
        0, 0, 0x80, 0x3F,  # IEEE 754 patterns
        0, 0, 0, 0, 0, 0, 0, 0xC0,
        0xFF, 0xFF, 0xFF, 0xFF,
    ]
    s.check(b == want, "bytes of a UInt32, an Int, a Float32, a Float64 and an Int32")

    var at = 0
    s.check(
        take[DType.uint32](b, at, "cut") == 0x01020304 and take[DType.int](b, at, "cut") == -2 and take[DType.float32](b, at, "cut") == 1
        and take[DType.float64](b, at, "cut") == -2 and take[DType.int32](b, at, "cut") == -1 and at == len(b),
        "read back, and the position is at the end",
    )
    var said = String()
    try:
        _ = take[DType.uint8](b, at, "cut")
    except e:
        said = String(e)
    s.check(said == "cut" and at == len(b), "one byte more raises the caller's text and does not move")

    var n = len(b)
    s.check(
        Bool(peek[DType.uint64](b, n - 8)) and not peek[DType.uint64](b, n - 7) and not peek[DType.uint64](b, n) and not peek[DType.uint64](b, -1)
        and not peek[DType.uint64](b, Int.max) and not peek[DType.uint64](b, Int.min) and not peek[DType.uint8](List[UInt8](), 0),
        "peek: the last place that fits, and none outside, far out included",
    )

    put_at(b, 4, 7)
    s.check(peek[DType.int](b, 4).value() == 7 and b[3] == 1 and b[12] == 0, "put_at changes its 8 bytes only")

    s.check(fnv1a(List[UInt8]()) == 0xCBF29CE484222325, "FNV-1a of nothing")
    s.check(fnv1a("a".as_bytes()) == 0xAF63DC4C8601EC8C, "FNV-1a of `a`")
    s.check(fnv1a("foobar".as_bytes()) == 0x85944171F73967E8, "FNV-1a of `foobar`")
    s.check(fnv1a("bar".as_bytes(), fnv1a("foo".as_bytes())) == 0x85944171F73967E8, "in two parts")
    s.check(fold(FNV_OFFSET, UInt64(ord("a"))) == 0xAF63DC4C8601EC8C, "one step is one byte")
    s.finish()
