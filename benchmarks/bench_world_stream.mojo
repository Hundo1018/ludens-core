"""Loading and unloading parts of an `EmbedWorld` (ROADMAP 17.97, slice 10; `embed.partition`).

A square of ground tiles (8 x 8 m) with crates on them, 10 bodies per tile, of which an observer has about 1,000 in range.
  small    a world of only what is in range, no partition
  whole    all 10,000 bodies resident
  parted   10,000 bodies, partition on, `stream` called every tick; the observer walks 3 m/s
and the time to take bodies out and to bring them back. Times of ticks and of `stream` are medians.
"""
from std.time import perf_counter_ns
from embed.partition import set_streaming, stream
from embed.stream_rows import StreamSpec, StreamState
from embed.world import EmbedWorld, unpack_body
from gameplay.large_world import WorldPos
from geometry.vec import Real, Vec3

comptime DT: Float64 = 1.0 / 60.0
comptime TICKS = 60


def field(side: Int) raises -> EmbedWorld:
    var w = EmbedWorld(DT, Vec3(0, -9.8, 0, 0))
    var o = -Real(side) * 4
    for i in range(side):
        for j in range(side):
            var c = Vec3(o + Real(i) * 8 + 4, 0, o + Real(j) * 8 + 4, 0)
            _ = w.add_box(c - Vec3(0, 0.5, 0, 0), Vec3(4, 0.5, 4, 0), 0, True)
            for k in range(9):
                _ = w.add_box(c + Vec3(Real(k % 3) * 2 - 2, 0.5, Real(k // 3) * 2 - 2, 0), Vec3(0.5, 0.5, 0.5, 0), 1, False)
    return w^


def ms(t0: Int) -> Float64:
    return Float64(perf_counter_ns() - t0) / 1.0e6


struct Row(Movable):
    """One world and the times of its ticks and `stream` calls."""

    var name: String
    var moves: Bool
    var ticks: List[Float64]
    var streams: List[Float64]
    var events: Int
    var bodies: Int  # summed over the ticks

    def __init__(out self, name: String, moves: Bool):
        self.name = name
        self.moves = moves
        self.ticks = []
        self.streams = []
        self.events = 0
        self.bodies = 0

    def step(mut self, mut w: EmbedWorld, t: Int) raises:
        if self.moves:
            var t0 = perf_counter_ns()
            stream(w, [WorldPos(Float64(t) * 0.05, 0, 0)])
            self.streams.append(ms(t0))
            self.events += len(w.stream.events)
        # everything awake: the cost of what is there, not of what sleeps
        for h in w.bodies():
            if not w.scene.bset.is_static(unpack_body(h).index()):
                w.apply_impulse(h, Vec3(0, 0, 0, 0))
        self.bodies += len(w.bodies())
        var t0 = perf_counter_ns()
        w.physics_tick()
        self.ticks.append(ms(t0))

    def show(self):
        var part = median(self.streams)
        var worst = Float64(0)
        for x in self.streams:
            worst = max(worst, x)
        print(
            "|", self.name, "|", self.bodies // TICKS, "|", round(median(self.ticks), 3), "|", round(part, 3), "|", round(worst, 3), "|",
            self.events, "|",
        )


def median(xs: List[Float64]) -> Float64:
    if len(xs) == 0:
        return 0
    var s = xs.copy()
    sort(s)
    return s[len(s) // 2]


def main() raises:
    print("| world | bodies, mean | tick (ms) | `stream` (ms) | slowest `stream` (ms) | groups moved |")
    print("|---|---:|---:|---:|---:|---:|")
    var whole = field(32)
    var parted = field(32)
    set_streaming(parted, StreamSpec(39, 43))
    stream(parted, [WorldPos(0, 0, 0)])
    # the same bodies in the same places, and nothing else
    var small = EmbedWorld(DT, Vec3(0, -9.8, 0, 0))
    small.load(parted.save())
    small.stream = StreamState()
    for _ in range(10):
        small.physics_tick()
        whole.physics_tick()
        parted.physics_tick()
    var a = Row("only what is in range", False)
    var b = Row("all 10,240 resident", False)
    var c = Row("10,240, partition on", True)
    # one tick of each in turn, so that a busy machine slows all three alike
    for t in range(TICKS):
        a.step(small, t)
        b.step(whole, t)
        c.step(parted, t)
    a.show()
    b.show()
    c.show()
    print()
    print("| 10,240 bodies in 10,240 groups | total (ms) | per body (us) |")
    print("|---|---:|---:|")
    var all_ = field(32)
    set_streaming(all_, StreamSpec(300, 340))
    var t0 = perf_counter_ns()
    stream(all_, [WorldPos(1.0e5, 0, 0)])
    var out = ms(t0)
    var size = all_.stream.bytes()
    print("| unload all |", round(out, 1), "|", round(out * 1000 / 10240, 2), "|")
    t0 = perf_counter_ns()
    stream(all_, [WorldPos(0, 0, 0)])
    out = ms(t0)
    print("| load all |", round(out, 1), "|", round(out * 1000 / 10240, 2), "|")
    print()
    print("An unloaded body takes", size // 10240, "bytes.")
