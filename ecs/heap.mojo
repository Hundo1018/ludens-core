"""Values on the heap behind type-erased pointers: the one place in `ecs/` that allocates and frees by hand (issue #370).

A backend stores one container per component type of its pack `*CTs`. The containers have different types, and a struct
cannot have a field per type of a variadic pack, so they live on the heap. `HeapSlots` owns them: `add` moves a value
in, `at` gives its typed pointer, and the destructor runs each value's own destructor and frees it. A backend needs no
destructor of its own.

`Heap[T]` owns one value of a known type, for state that has to change through a read-only owner.

The pointers carry no lifetime: reading one does not keep its owner alive. A method of the owner is safe, because `self`
lives until it returns; other code must use the owner once more after the last use of the pointer.
"""

from std.memory import alloc, Layout

comptime HeapPtr[T: AnyType] = type_of(alloc[T](Layout[T](length=1)).unsafe_leak())
comptime Slot = HeapPtr[NoneType]


def _new[T: Movable & Deinitable](var value: T) -> HeapPtr[T]:
    # `alloc` gives a linear `Allocation`; a list of erased pointers cannot hold one, so the pointer is taken out and
    # `_drop` is the matching free.
    var p = alloc[T](Layout[T](length=1)).unsafe_leak()
    p.unsafe_write(value^)
    return p


def _drop[T: Movable & Deinitable](p: Slot):
    var t = p.unsafe_bitcast[T]()
    t.unsafe_deinit_pointee()
    t.unsafe_free()


@fieldwise_init
struct _Owned(Copyable, ImplicitlyCopyable, Movable):
    var ptr: Slot
    var drop: def(Slot) thin -> None  # destroys the value and frees it


struct HeapSlots(Movable, Sized, Deinitable):
    """Heap values of different types, by position. `at[T](i)` is unchecked: `T` must be the type given to add `i`."""

    var owned: List[_Owned]

    def __init__(out self, capacity: Int = 0):
        self.owned = List[_Owned](capacity=capacity)

    def __deinit__(deinit self):
        for o in self.owned:
            o.drop(o.ptr)

    def __len__(self) -> Int:
        return len(self.owned)

    def add[T: Movable & Deinitable](mut self, var value: T):
        self.owned.append(_Owned(_new(value^).unsafe_bitcast[NoneType](), _drop[T]))

    @always_inline
    def at[T: AnyType](self, i: Int) -> HeapPtr[T]:
        return self.owned[i].ptr.unsafe_bitcast[T]()


struct Heap[T: Movable & Deinitable](Movable, Deinitable):
    """Owns one `T` at an address that does not change when the owner moves. The value can change through `ptr` even when
    the owner is read-only."""

    var ptr: HeapPtr[Self.T]

    def __init__(out self, var value: Self.T):
        self.ptr = _new(value^)

    def __deinit__(deinit self):
        _drop[Self.T](self.ptr.unsafe_bitcast[NoneType]())
