# tier: unit
"""`ecs/heap.mojo` (issue #370): every value added is destroyed exactly once, with its own destructor, wherever the owner
moved to, and addresses survive the move."""
from ecs.heap import Heap, HeapPtr, HeapSlots
from harness.runner import Suite


struct Counted(Copyable, Movable):
    """Adds 1 to `live` for every value that exists and takes it off when that value is destroyed."""

    var live: HeapPtr[Int]

    def __init__(out self, live: HeapPtr[Int]):
        self.live = live
        live[] += 1

    def __init__(out self, *, copy: Self):
        self.live = copy.live
        self.live[] += 1

    def __deinit__(deinit self):
        self.live[] -= 1


def _filled(n: Heap[Int]) -> HeapSlots:
    var s = HeapSlots()  # no capacity: the lists inside grow
    for i in range(100):
        if i % 3 == 0:
            s.add(Counted(n.ptr))
        elif i % 3 == 1:
            var many = List[Counted]()
            for _ in range(i):
                many.append(Counted(n.ptr))
            s.add(many^)
        else:
            s.add(i)
    return s^


def main() raises:
    var s = Suite("ecs_heap")
    var n = Heap(0)

    var want = 0
    for i in range(100):
        want += 1 if i % 3 == 0 else (i if i % 3 == 1 else 0)

    def _round(n: Heap[Int], want: Int) -> Bool:
        var a = _filled(n)
        var at = Int(a.at[Int](50))
        var held = n.ptr[] == want and len(a) == 100
        var owners = List[HeapSlots]()
        owners.append(a^)
        for _ in range(20):  # the list grows and moves its elements
            owners.append(HeapSlots())
        var p = owners[0].at[Int](50)
        var ok = held and n.ptr[] == want and Int(p) == at and p[] == 50
        return ok and len(owners) == 21  # the owners live until here; the pointer does not keep them

    s.check(_round(n, want), "100 values of three types: alive while the owner lives, same addresses after it moved")
    s.check(n.ptr[] == 0, "each destroyed once with the owner")

    def _empty() -> Int:
        var e = HeapSlots(0)
        return len(e)

    s.check(_empty() == 0, "an empty owner is destroyed without touching anything")

    def _one(n: Heap[Int]) -> Int:
        var h = Heap(Counted(n.ptr))
        var moved = h^
        var live = moved.ptr[].live[]
        _ = moved^
        return live

    s.check(_one(n) == 1 and n.ptr[] == 0, "Heap[T]: moved and destroyed once")

    _ = n^
    s.finish()
