"""Black-box blob for crash / invariant reports (ROADMAP 17.73).

When an invariant fails, the host wants one byte blob to upload: the last
log lines, every counter, the latest snapshot and the tail of the input
recording. Because the simulation is deterministic, a clean process can
restore the snapshot and re-run the inputs to the failing tick
(`test_ops` does exactly that).

Layout: magic "LDBB", version 1, then length-prefixed sections (log text,
counters as i64, snapshot bytes, input-tail bytes, the failing tick), then
an FNV-1a 64 checksum of everything before it. `unpack` raises on a bad
magic, unknown version, truncation or checksum mismatch.
"""

from diag.bytes import fnv1a, put, take
from ecs.schema import read_text

comptime BB_MAGIC = 0x42424C44  # "LDBB"
comptime BB_VERSION = 1


struct BlackBox(Copyable, Movable):
    var log: String
    var counters: List[Int]
    var snapshot: List[UInt8]
    var inputs: List[UInt8]
    var tick: Int

    def __init__(out self, log: String, counters: List[Int], snapshot: List[UInt8], inputs: List[UInt8], tick: Int):
        self.log = log
        self.counters = counters.copy()
        self.snapshot = snapshot.copy()
        self.inputs = inputs.copy()
        self.tick = tick


def _get(b: Span[UInt8, _], mut at: Int) raises -> Int:
    return take[DType.int](b, at, "blackbox: truncated")


def pack(bb: BlackBox) -> List[UInt8]:
    var b = List[UInt8]()
    put(b, BB_MAGIC)
    put(b, BB_VERSION)
    var lb = bb.log.as_bytes()
    put(b, len(lb))
    b.extend(lb)
    put(b, len(bb.counters))
    for c in bb.counters:
        put(b, c)
    put(b, len(bb.snapshot))
    b.extend(Span(bb.snapshot))
    put(b, len(bb.inputs))
    b.extend(Span(bb.inputs))
    put(b, bb.tick)
    put(b, fnv1a(b))
    return b^


def _bytes(b: Span[UInt8, _], mut at: Int) raises -> List[UInt8]:
    var n = _get(b, at)
    if n < 0 or n > len(b) - at:
        raise Error("blackbox: truncated section")
    at += n
    return List(b[at - n : at])


def unpack(b: List[UInt8]) raises -> BlackBox:
    if len(b) < 24:
        raise Error("blackbox: truncated")
    var end = len(b) - 8
    var body = Span(b)[:end]
    var at = 0
    if _get(body, at) != BB_MAGIC:
        raise Error("blackbox: bad magic")
    var ver = _get(body, at)
    if ver != BB_VERSION:
        raise Error("blackbox: unknown version " + String(ver))
    if fnv1a(body) != take[DType.uint64](b, end, "blackbox: truncated"):
        raise Error("blackbox: checksum mismatch")
    var text = _bytes(body, at)
    var tp = 0
    var log = read_text(text, tp, len(text), "blackbox")
    var nc = _get(body, at)
    if nc < 0 or nc > 1 << 20:
        raise Error("blackbox: corrupt counter count")
    var counters = List[Int]()
    for _ in range(nc):
        counters.append(_get(body, at))
    var snap = _bytes(body, at)
    var inputs = _bytes(body, at)
    var tick = _get(body, at)
    return BlackBox(log, counters, snap, inputs, tick)
