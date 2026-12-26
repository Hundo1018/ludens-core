"""`LocalList`: a list whose first N elements lie in the list itself (#308).

For the temporaries of a function that runs once per pair of bodies: corners of
a face, a clipped polygon. A `List` is a heap allocation each; this is none
until there are more than N elements, and unlike a `FrameArena` it needs no
block passed in, so a worker task can use it too. (As the small vector of LLVM and
the static array of Jolt, with an overflow.)

It is as large as N elements, and a move copies those in use: choose N for the
usual case, and pass it as `items()` (a `Span`), not by value."""


struct LocalList[T: Copyable & Deinitable, N: Int](Copyable, Movable, Sized):
    """See the module. Elements must need no destructor (as in `ScratchList`): none runs for those in place."""

    var _here: Array[Self.T, Self.N]
    var _heap: List[Self.T]  # all of them, once there are more than N
    var _n: Int

    def __init__(out self):
        self._here = Array[Self.T, Self.N](uninitialized=True)
        self._heap = List[Self.T]()
        self._n = 0

    def __init__(out self, *, copy: Self):
        self._here = Array[Self.T, Self.N](uninitialized=True)
        self._n = copy._n
        if self._n <= Self.N:
            self._heap = List[Self.T]()
            for i in range(self._n):
                self._here.unsafe_ptr().unsafe_offset(i).unsafe_write(copy._here.unsafe_ptr().unsafe_offset(i)[].copy())
        else:
            self._heap = copy._heap.copy()

    def __len__(self) -> Int:
        return self._n

    def in_place(self) -> Bool:
        """Whether nothing is on the heap."""
        return self._n <= Self.N

    def items(ref self) -> Span[Self.T, origin_of(self)]:
        """The elements, valid until the next `append`, `clear` or move."""
        var p = self._here.unsafe_ptr() if self._n <= Self.N else self._heap.unsafe_ptr()
        return Span[Self.T, origin_of(self)](unsafe_ptr=p.unsafe_origin_cast[origin_of(self)](), length=self._n)

    def __getitem__(ref self, i: Int) -> ref[self] Self.T:
        debug_assert(0 <= i and i < self._n, "LocalList: index out of range")
        var p = self._here.unsafe_ptr() if self._n <= Self.N else self._heap.unsafe_ptr()
        return p.unsafe_origin_cast[origin_of(self)]().unsafe_offset(i)[]

    def append(mut self, var v: Self.T):
        if self._n < Self.N:
            self._here.unsafe_ptr().unsafe_offset(self._n).unsafe_write(v^)
        else:
            if self._n == Self.N:
                self._heap.clear()
                for i in range(Self.N):
                    self._heap.append(self._here.unsafe_ptr().unsafe_offset(i)[].copy())
            self._heap.append(v^)
        self._n += 1

    def shrink(mut self, n: Int):
        """Keep the first `n`."""
        debug_assert(0 <= n and n <= self._n, "LocalList: shrink to more than there are")
        if self._n > Self.N:
            if n <= Self.N:
                for i in range(n):
                    self._here.unsafe_ptr().unsafe_offset(i).unsafe_write(self._heap[i].copy())
                self._heap.clear()
            else:
                self._heap.shrink(n)
        self._n = n

    def clear(mut self):
        self._n = 0
        self._heap.clear()

    def to_list(self) -> List[Self.T]:
        var out = List[Self.T](capacity=self._n)
        for i in range(self._n):
            out.append(self[i].copy())
        return out^
