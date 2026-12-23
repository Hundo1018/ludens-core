# tier: unit
"""`FrameArena` contract: typed bump allocation, alignment, `reset()` reuse,
and the raise+count overflow policy (see `diag/arena.mojo` module docstring
for why arena overflow raises instead of dropping like the other three
diag containers)."""

from harness.runner import Suite
from diag.arena import FrameArena


def main() raises:
    var s = Suite("diag_arena")

    # --- ordinary: alloc a typed span, write through it, read it back ---
    var arena = FrameArena(256)
    var floats = arena.alloc[Float32](4)
    for i in range(4):
        floats[i] = Float32(i) * 2.0
    s.check(len(floats) == 4, "ordinary: span length matches request")
    var sum_ok = True
    for i in range(4):
        if floats[i] != Float32(i) * 2.0:
            sum_ok = False
    s.check(sum_ok, "ordinary: values written survive through the span")
    s.eqi(arena.used(), 16, "ordinary: 4 x float32 bumps offset by 16 bytes")

    # --- alignment: a smaller type after a larger one must still round-trip ---
    var arena2 = FrameArena(256)
    _ = arena2.alloc[UInt8](1)  # misalign the offset at 1 byte
    var ints = arena2.alloc[Int64](2)  # must round up to 8-byte alignment
    ints[0] = 111
    ints[1] = 222
    s.eqi(Int(ints[0]), 111, "alignment: first Int64 correct after realignment")
    s.eqi(Int(ints[1]), 222, "alignment: second Int64 correct")

    # --- reset() reuse: bump pointer goes back to zero, old span is scratch ---
    arena2.reset()
    s.eqi(arena2.used(), 0, "reset: offset back to zero")
    var reused = arena2.alloc[Int64](1)
    reused[0] = 999
    s.eqi(Int(reused[0]), 999, "reset: freshly allocated span writable again")

    # --- extreme: exactly-full allocation succeeds, one more overflows ---
    var tight = FrameArena(16)
    var exact = tight.alloc[Int64](2)  # exactly 16 bytes, exactly fills it
    exact[0] = 1
    exact[1] = 2
    s.eqi(tight.used(), 16, "exactly-full: bump offset equals capacity")
    s.eqi(tight.overflow_count, 0, "exactly-full: no overflow yet")
    var raised = False
    try:
        _ = tight.alloc[Int64](1)
    except:
        raised = True
    s.check(raised, "overflow: alloc past capacity raises")
    s.eqi(tight.overflow_count, 1, "overflow: exactly one overflow counted")

    # --- extreme: zero-capacity arena -- any nonzero alloc overflows ---
    var empty = FrameArena(0)
    var raised0 = False
    try:
        _ = empty.alloc[UInt8](1)
    except:
        raised0 = True
    s.check(raised0, "zero capacity: any alloc overflows")
    s.eqi(empty.overflow_count, 1, "zero capacity: overflow counted")
    # a zero-length alloc on a zero-capacity arena is legal (needs 0 bytes).
    var zero_len = empty.alloc[UInt8](0)
    s.eqi(len(zero_len), 0, "zero-length alloc on zero-capacity arena succeeds")

    # --- parity: FrameArena vs List-per-frame produce IDENTICAL content for
    #     the same synthetic fill (`benchmarks/bench_diag.mojo` prices the
    #     two; this is the correctness half of that seam -- see
    #     `docs/CATEGORY.md` §2 for why a swap seam needs both) ---
    comptime N = 500
    var via_list = List[Int64](capacity=N)
    for i in range(N):
        via_list.append(Int64(i * i))
    var arena3 = FrameArena(N * 8 + 64)
    var via_arena = arena3.alloc[Int64](N)
    for i in range(N):
        via_arena[i] = Int64(i * i)
    var parity_ok = True
    for i in range(N):
        if via_list[i] != via_arena[i]:
            parity_ok = False
    s.check(parity_ok, "parity: arena-filled and List-filled content agree")

    # --- host block (ROADMAP 17.75): the arena carves the host's memory and
    #     leaves it alone on destruction ---
    var host = List[UInt8](capacity=64)
    for _ in range(64):
        host.append(0xAB)
    var block = Span[UInt8, MutUnsafeUntrackedOrigin](
        unsafe_ptr=host.unsafe_ptr().unsafe_origin_cast[MutUnsafeUntrackedOrigin](), length=64
    )
    var hosted = FrameArena.from_block(block)
    s.eqi(hosted.capacity, 64, "host block: capacity is the block length")
    var hv = hosted.alloc[Int32](4)
    for i in range(4):
        hv[i] = Int32(100 + i)
    s.check(Int(host[0]) == 100 and Int(host[4]) == 101, "host block: writes land in the host's memory")
    var hraised = False
    try:
        _ = hosted.alloc[Int64](7)  # 16 used + 56 > 64
    except:
        hraised = True
    s.check(hraised and hosted.overflow_count == 1, "host block: overflow raises and counts, as for an owned arena")
    _ = hosted^
    s.check(Int(host[0]) == 100 and len(host) == 64, "host block: still intact after the arena is gone (not freed by it)")

    # --- scratch (ROADMAP 17.79): never raises, spills what does not fit,
    #     and holds the whole frame from the next reset on ---
    var sc = FrameArena(0)
    var sizes = [3, 1000, 0, 17, 5000]
    var ok = True
    var aligned = True
    for frame in range(3):
        sc.reset()
        var a = sc.scratch[Bool](sizes[0], True)
        var b = sc.scratch[Int64](sizes[1], -7)
        var c = sc.scratch[Float32](sizes[2], 1)
        var d = sc.scratch[UInt8](sizes[3], 9)
        var e = sc.scratch[SIMD[DType.float32, 4]](sizes[4], SIMD[DType.float32, 4](1, 2, 3, 4))
        aligned = aligned and Int(b.unsafe_ptr()) % 8 == 0 and Int(e.unsafe_ptr()) % 16 == 0
        # writes to one span reach no other
        for i in range(len(b)):
            b[i] = Int64(i)
        for i in range(len(d)):
            d[i] = 200
        for i in range(len(a)):
            ok = ok and a[i]
        for i in range(len(b)):
            ok = ok and b[i] == Int64(i)
        for i in range(len(e)):
            ok = ok and e[i][0] == 1 and e[i][3] == 4
        ok = ok and len(c) == 0
        if frame == 0:
            s.eqi(sc.capacity, 0, "scratch: a zero-capacity arena serves the first frame from spilled blocks")
        if frame == 1:
            s.check(sc.capacity >= 88000, "scratch: the reset after a spill makes room for the whole frame")
    s.check(ok, "scratch: spans keep their fill and do not overlap, spilled or not")
    s.check(aligned, "scratch: spans are aligned for their element type, spilled or not")
    var settled = sc.capacity
    sc.reset()
    _ = sc.scratch[Int64](10, 0)
    sc.reset()
    s.eqi(sc.capacity, settled, "scratch: a smaller frame does not change the block")
    s.eqi(sc.overflow_count, 0, "scratch: a spill of an arena that can grow is not an overflow")
    var hostb = List[UInt8](length=64, fill=0xAB)
    var hs = FrameArena.from_block(
        Span[UInt8, MutUnsafeUntrackedOrigin](unsafe_ptr=hostb.unsafe_ptr().unsafe_origin_cast[MutUnsafeUntrackedOrigin](), length=64)
    )
    for _ in range(2):
        hs.reset()
        var big = hs.scratch[Int64](100, 5)
        s.check(big[0] == 5 and big[99] == 5, "scratch: a host block that is too small still serves the request")
    s.check(hs.capacity == 64 and hs.overflow_count == 2, "scratch: a host block never grows and counts each spill")
    s.eqi(Int(hostb[63]), 0xAB, "scratch: the spill does not write into the host's block")

    s.finish()
