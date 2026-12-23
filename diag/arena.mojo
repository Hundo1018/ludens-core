"""`FrameArena`: a bump allocator over one allocation, reset per frame (Phase 17.34).

The seam this exists to measure: a naive per-frame scratch buffer is
`List[T]()` built fresh (or `.clear()`-ed and re-`.append()`-ed) every frame,
which either reallocates as it grows or, if pre-sized, still pays a
zero-initialization / element-by-element append cost every frame. `FrameArena`
allocates ONE raw byte buffer up front, then hands out typed sub-spans of it
with a bump pointer; `reset()` just sets the bump pointer back to zero -- no
reallocation, no per-element work, the backing bytes are simply reused
(and left with stale bytes from the previous frame, which is fine: `alloc[T]`
returns UNINITIALIZED memory the caller is expected to write into immediately,
exactly like `List.append`'s destination slot before the append writes it).
`benchmarks/bench_diag.mojo` prices this against `List`-per-frame across an
N sweep (64..65536 records) -- see that file for where the crossover is.

Mechanics, verified on Mojo 1.1.0 / modular 26.6.0
(probed 2026-09-27 on Mojo 1.1.0): a
single `Allocation[UInt8]` backs the whole arena; `alloc[T](n)` rounds the
current bump offset up to `align_of[T]()`, carves out `n * size_of[T]()` bytes
via `unsafe_offset` + `unsafe_bitcast[T]()`, and returns them as a `Span[T]`.
`size_of`/`align_of` live in `std.sys`, not `std.memory`, and are easy to miss
(the compiler's own fixit says so) since neither this package nor any other
in the engine had needed them before.

Origin note: the returned `Span[T]` is declared `MutUnsafeUntrackedOrigin` (per the
`mojo-syntax` skill: "use `UnsafeUntrackedOrigin` if lifetime is managed
explicitly"), not tied to `origin_of(self)`. That is a deliberate, documented
unsafety: `Allocation.unsafe_ptr()` returns a pointer whose tracked origin is
the `Allocation`'s OWN internal field (one level deeper than `self`), which
does not unify with `origin_of(self)` at the type level, and there is no
byte-range-scoped origin to ask for once you've bitcast into the middle of a
buffer anyway -- the same unsafety `unsafe_bitcast`/`unsafe_offset` already
opted into. The caller-facing contract is the same as any frame-scratch
allocator (alloca, a stack arena, etc.): a `Span` returned by `alloc[T]` is
valid only until the next `reset()`, and never held past the frame that
produced it. `pixi run build`'s 0-warnings gate does not catch this class of
misuse; it is a documentation/discipline contract, the same as it would be in
C++.

Overflow policy differs from `LogRing`/`DrawQueue`/`TraceBuffer`: those three
drop-and-count because "drop the newest item, keep going" is a sensible
recovery for a queue. A bump allocator has no such move -- the caller asked
for N elements and there is no safe smaller Span to hand back instead. So
`alloc[T]` both counts the overflow (`overflow_count`, mirroring
`diag.counters.ARENA_OVERFLOW`) AND raises, giving the immediate caller a
chance to catch it and fall back (e.g. skip this frame's batch), while still
leaving the failure visible in `overflow_count` for whoever is watching
`diag` -- "never silent" from `docs/ARCHITECTURE.md` §2 without pretending a
100-element request can be silently served from 4 spare bytes.
"""

from std.sys import size_of, align_of
from std.memory import Layout, Allocation, alloc, dealloc


def _align_up(x: Int, a: Int) -> Int:
    return (x + a - 1) & ~(a - 1)


struct FrameArena(Movable):
    """One `capacity`-byte block, bump-allocated by `alloc[T]`, reset by
    `reset()`. Not parameterized on a single element type: one arena instance
    can carve out spans of different `T`s across a frame (debug-draw scratch,
    batched-query scratch, ...), which is the point of a byte-granular arena
    over a `List[T]`-per-purpose scheme.

    The block is either the arena's own allocation (`FrameArena(capacity)`)
    or memory the host supplies (`FrameArena.from_block(block)`, ROADMAP 17.75):
    an embedding engine with its own frame allocator hands the arena a region
    and keeps ownership of it -- the arena never frees a host block, and the
    host must keep it alive while the arena is in use."""

    var _alloc: Allocation[UInt8]
    var _block: Span[UInt8, MutUnsafeUntrackedOrigin]
    var capacity: Int
    var offset: Int
    var overflow_count: Int
    var _owned: Bool  # the block is the arena's own, so `reset` may replace it by a larger one
    var _spill: List[List[UInt8]]  # `scratch` requests that did not fit since the last `reset`
    var _demand: Int  # bytes `scratch` / `alloc` were asked for since the last `reset`

    def __init__(out self, capacity: Int):
        self._owned = True
        self._spill = List[List[UInt8]]()
        self._demand = 0
        self._alloc = alloc(Layout[UInt8](length=max(capacity, 1)))
        self._block = Span[UInt8, MutUnsafeUntrackedOrigin](
            unsafe_ptr=self._alloc.unsafe_ptr().unsafe_origin_cast[MutUnsafeUntrackedOrigin](),
            length=capacity,
        )
        self.capacity = capacity
        self.offset = 0
        self.overflow_count = 0

    @staticmethod
    def from_block(block: Span[UInt8, MutUnsafeUntrackedOrigin]) -> Self:
        """An arena over host memory: `block` is used as-is, never freed by
        the arena. Only a one-byte placeholder is allocated of its own."""
        var a = Self(0)
        a._owned = False
        a._block = block
        a.capacity = len(block)
        return a^

    def __deinit__(deinit self):
        dealloc(self._alloc^)

    def reset(mut self):
        """Bump the arena back to empty. O(1): does not touch the bytes. If `scratch` had to spill since the last
        reset, the spilled blocks are freed here and an arena that owns its block replaces it by one that holds the whole
        frame (Box2D v3's per-step arena grows the same way), so a steady load allocates nothing from the next frame on."""
        self.offset = 0
        if len(self._spill) > 0:
            self._spill.clear()
            if self._owned:
                var want = _align_up(self._demand + self._demand // 2, 4096)
                var fresh = alloc(Layout[UInt8](length=want))
                swap(self._alloc, fresh)
                dealloc(fresh^)
                self._block = Span[UInt8, MutUnsafeUntrackedOrigin](
                    unsafe_ptr=self._alloc.unsafe_ptr().unsafe_origin_cast[MutUnsafeUntrackedOrigin](), length=want
                )
                self.capacity = want
        self._demand = 0

    def _take(mut self, need: Int, align: Int) -> Pointer[UInt8, MutUnsafeUntrackedOrigin]:
        """`need` bytes at an address that is a multiple of `align`, valid until the next `reset`: from the block, or
        spilled when they do not fit."""
        self._demand = _align_up(self._demand, align) + need
        var base = Int(self._block.unsafe_ptr())
        var start = _align_up(base + self.offset, align) - base
        if start + need <= self.capacity:
            self.offset = start + need
            return self._block.unsafe_ptr().unsafe_offset(start)
        if not self._owned:
            self.overflow_count += 1
        self._spill.append(List[UInt8](capacity=need + align))
        var q = self._spill[len(self._spill) - 1].unsafe_ptr().unsafe_origin_cast[MutUnsafeUntrackedOrigin]()
        return q.unsafe_offset(-Int(q) & (align - 1))

    def scratch[T: TrivialRegisterPassable](mut self, n: Int, fill: T) -> Span[T, MutUnsafeUntrackedOrigin]:
        """`n` elements set to `fill`, valid until the next `reset`. Never raises: what does not fit is allocated on its
        own and freed at the next `reset`. On a host block (which cannot grow) each such request counts in
        `overflow_count`."""
        var p = self._take(max(n, 0) * size_of[T](), align_of[T]())
        var out = Span[T, MutUnsafeUntrackedOrigin](unsafe_ptr=p.unsafe_bitcast[T](), length=max(n, 0))
        for i in range(len(out)):
            out[i] = fill
        return out

    def used(self) -> Int:
        return self.offset

    def alloc[T: AnyType](mut self, n: Int) raises -> Span[T, MutUnsafeUntrackedOrigin]:
        """Carve `n` uninitialized, `align_of[T]()`-aligned elements of `T` out
        of the arena's remaining space. Raises (and counts
        `overflow_count`) if `n` elements do not fit in what's left before the
        next `reset()`. Alignment is relative to the block's start, which is
        at least 16-byte aligned for the arena's own allocation; a host block
        must be aligned for the widest `T` it will serve."""
        var need = n * size_of[T]()
        var start = _align_up(self.offset, align_of[T]())
        if n < 0 or start + need > self.capacity:
            self.overflow_count += 1
            raise Error(
                "FrameArena: out of space (need "
                + String(need)
                + " bytes at offset "
                + String(start)
                + ", capacity "
                + String(self.capacity)
                + ")"
            )
        self.offset = start + need
        var p = self._block.unsafe_ptr().unsafe_offset(start).unsafe_bitcast[
            T
        ]().unsafe_origin_cast[MutUnsafeUntrackedOrigin]()
        return Span[T, MutUnsafeUntrackedOrigin](unsafe_ptr=p, length=n)


struct ScratchList[T: Copyable & Deinitable](Movable, Sized):
    """A list whose memory comes from a `FrameArena`, for a step's temporaries of unknown length: it doubles by taking a
    larger piece of the arena, so it dies with the arena's next `reset`. Built without an arena it owns ordinary heap
    memory (a worker task has no arena of its own). Elements must need no destructor: in an arena none runs."""

    var _p: Pointer[Self.T, MutUnsafeUntrackedOrigin]
    var _n: Int
    var _cap: Int
    var _arena: Optional[Pointer[FrameArena, MutUnsafeUntrackedOrigin]]
    var _heap: List[Self.T]

    def __init__(out self):
        self._heap = List[Self.T]()
        self._p = self._heap.unsafe_ptr().unsafe_origin_cast[MutUnsafeUntrackedOrigin]()
        self._n = 0
        self._cap = 0
        self._arena = None

    def __init__(out self, mut arena: FrameArena, capacity: Int):
        """`arena` must stay where it is, and not be reset, while the list is used."""
        self._heap = List[Self.T]()
        self._n = 0
        self._cap = max(capacity, 4)
        self._p = arena._take(self._cap * size_of[Self.T](), align_of[Self.T]()).unsafe_bitcast[Self.T]()
        self._arena = Pointer(to=arena).unsafe_origin_cast[MutUnsafeUntrackedOrigin]()

    def __len__(self) -> Int:
        return self._n

    def __getitem__(self, i: Int) -> ref[MutUnsafeUntrackedOrigin] Self.T:
        debug_assert(0 <= i and i < self._n, "ScratchList: index out of range")
        return self._p.unsafe_offset(i)[]

    def append(mut self, var v: Self.T):
        if not self._arena:
            self._heap.append(v^)
            self._p = self._heap.unsafe_ptr().unsafe_origin_cast[MutUnsafeUntrackedOrigin]()
            self._n += 1
            return
        if self._n == self._cap:
            self._cap *= 2
            var q = self._arena.value()[]._take(self._cap * size_of[Self.T](), align_of[Self.T]()).unsafe_bitcast[Self.T]()
            for i in range(self._n):
                q.unsafe_offset(i).unsafe_write(self._p.unsafe_offset(i)[].copy())
            self._p = q
        self._p.unsafe_offset(self._n).unsafe_write(v^)
        self._n += 1

    def to_list(self) -> List[Self.T]:
        var out = List[Self.T](capacity=self._n)
        for i in range(self._n):
            out.append(self[i].copy())
        return out^
