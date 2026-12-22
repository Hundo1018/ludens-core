# tier: integration
"""`KeyIndex` and `sort_keys` (ROADMAP 17.79), the contact-key lookup and sort that allocate nothing per step, against
`Dict` and the standard `sort`."""

from std.collections import Dict
from harness.runner import Suite
from scheduler.rng import Pcg32, Rng
from physics.contact6 import KeyIndex, sort_keys
from diag.arena import FrameArena


def _below(mut rng: Pcg32, n: Int) -> Int:
    return Int(rng.next_u64() % UInt64(n))


def main() raises:
    var s = Suite("key_index")
    var ix = KeyIndex()
    s.eqi(ix.get(5, -1), -1, "an index that was never filled finds nothing")
    ix.reset(0)
    s.eqi(ix.get(0, -1), -1, "key 0 is not in an empty index (slots are zero-filled)")

    var extreme = [0, -1, Int.MAX, Int.MIN, 1 << 32, (1 << 62) + 1]
    ix.reset(len(extreme))
    for i in range(len(extreme)):
        ix.put(extreme[i], i)
    var ok = True
    for i in range(len(extreme)):
        ok = ok and ix.get(extreme[i], -1) == i
    s.check(ok, "extreme keys: 0, -1, the largest and smallest Int")
    ix.put_first(0, 99)
    s.eqi(ix.get(0, -1), 0, "put_first keeps the first value")
    ix.put(0, 99)
    s.eqi(ix.get(0, -1), 99, "put replaces it")
    ix.reset(len(extreme))
    s.eqi(ix.get(0, -1), -1, "reset empties it")

    # 400 steps of one index whose load jumps between 0 and 3000 keys, each checked against a fresh Dict; the keys
    # are packed pairs with few distinct low bits, as contact keys are, so many collide in the low bits
    var rng = Pcg32.seeded(4242)
    var bad = 0
    var looked = 0
    for step in range(400):
        var n = _below(rng, 3000) if step % 7 == 0 else _below(rng, 40)
        ix.reset(n)
        var d = Dict[Int, Int]()
        var first = step % 2 == 0
        for i in range(n):
            var k = (_below(rng, 64) << 42) | (_below(rng, 64) << 21) | (_below(rng, 4) << 12)
            if first:
                ix.put_first(k, i)
                if k not in d:
                    d[k] = i
            else:
                ix.put(k, i)
                d[k] = i
        for _ in range(100):
            var k = (_below(rng, 64) << 42) | (_below(rng, 64) << 21) | (_below(rng, 4) << 12)
            looked += 1
            if ix.get(k, -1) != d.get(k, -1):
                bad += 1
        for e in d.items():
            looked += 1
            if ix.get(e.key, -1) != e.value:
                bad += 1
    s.eqi(bad, 0, "400 random refills find what a Dict finds")
    s.check(looked > 40000, "the comparison looked up more than 40000 keys")

    # sort_keys: random, sorted, reversed, all equal, two sorted runs, lengths 0 to 600
    var arena = FrameArena(0)
    var wrong = 0
    for step in range(300):
        arena.reset()
        var n = step if step < 5 else _below(rng, 600)
        var a = List[Int]()
        for i in range(n):
            var v = _below(rng, 1000) - 500
            if step % 5 == 1:
                v = i
            elif step % 5 == 2:
                v = n - i
            elif step % 5 == 3:
                v = 7
            elif step % 5 == 4:
                v = i if i < n // 2 else i - n // 2
            a.append(v)
        var b = a.copy()
        sort(b)
        sort_keys(a, arena.scratch[Int](n, 0))
        for i in range(n):
            if a[i] != b[i]:
                wrong += 1
    s.eqi(wrong, 0, "300 lists come out as the standard sort orders them")
    s.finish()
