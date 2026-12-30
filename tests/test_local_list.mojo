# tier: unit
"""`LocalList` against `List`: the first N elements in place, the rest on the
heap; copies and moves are independent (#308)."""

from harness.runner import Suite
from diag.local_list import LocalList
from geometry.vec import Vec3


def _same(a: LocalList[Int, 4], b: List[Int]) -> Bool:
    if len(a) != len(b):
        return False
    for i in range(len(b)):
        if a[i] != b[i]:
            return False
    var k = 0
    for x in a.items():
        if x != b[k]:
            return False
        k += 1
    return k == len(b)


def _sum(xs: Span[Vec3, _]) -> Vec3:
    var s = Vec3(0, 0, 0, 0)
    for x in xs:
        s += x
    return s


def _moved(var a: LocalList[Int, 4]) -> LocalList[Int, 4]:
    a.append(-1)
    return a^


def main() raises:
    var s = Suite("local_list")
    var a = LocalList[Int, 4]()
    var b = List[Int]()
    s.check(_same(a, b), "empty")
    var ok = True
    for i in range(300):  # across the place where it leaves the stack, and further growth
        a.append(i * i)
        b.append(i * i)
        ok = ok and _same(a, b)
        if i < 6:
            s.check(a.in_place() == (i < 4), "in place up to 4, " + String(i + 1))
    s.check(ok, "300 appends equal List's")
    for i in range(len(b)):
        a[i] = -a[i]
        b[i] = -b[i]
    s.check(_same(a, b), "written through the index")

    for n in [0, 1, 3, 4, 5, 9]:
        var x = LocalList[Int, 4]()
        var y = List[Int]()
        for i in range(n):
            x.append(10 + i)
            y.append(10 + i)
        var c = x.copy()
        if n > 0:
            c[0] = 99
        c.append(7)
        s.check(_same(x, y), "a copy does not touch the original, " + String(n))
        s.check(len(c) == n + 1 and c[n] == 7, "a copy keeps its length, " + String(n))
        var m = _moved(x^)
        y.append(-1)
        s.check(_same(m, y), "moved in and out, " + String(n))
        m.clear()
        s.check(len(m) == 0, "clear, " + String(n))
        m.append(3)
        s.check(len(m) == 1 and m[0] == 3, "used again after clear, " + String(n))

    # shrink across the border between in place and heap, then grow again
    ok = True
    for n in range(10):
        for keep in range(n + 1):
            var x = LocalList[Int, 4]()
            for k in range(n):
                x.append(10 * n + k)
            x.shrink(keep)
            ok = ok and len(x) == keep and x.in_place() == (keep <= 4)
            x.append(-1)
            x.append(-2)
            var l = x.to_list()
            ok = ok and len(l) == keep + 2 and l[keep] == -1 and l[keep + 1] == -2
            for k in range(keep):
                ok = ok and l[k] == 10 * n + k and x[k] == l[k]
    s.check(ok, "shrink from 0-9 to every size, then two more, as a List")

    # many alive at once, in a List that moves them as it grows
    var many = List[LocalList[Int, 4]]()
    for i in range(50):
        var x = LocalList[Int, 4]()
        for k in range(i % 9):
            x.append(100 * i + k)
        many.append(x^)
    ok = True
    for i in range(50):
        ok = ok and len(many[i]) == i % 9
        for k in range(i % 9):
            ok = ok and many[i][k] == 100 * i + k
    s.check(ok, "50 lists moved by their List")

    var v = LocalList[Vec3, 2]()
    v.append(Vec3(1, 2, 3, 0))
    s.check(_sum(v.items())[1] == 2, "a span of the elements in place")
    v.append(Vec3(1, 2, 3, 0))
    v.append(Vec3(1, 2, 3, 0))
    s.check(_sum(v.items())[2] == 9, "a span of the elements on the heap")
    s.finish()
