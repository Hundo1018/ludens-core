"""A tiny benchmarking harness: collect timed rows, render a Markdown table.

Callers time their own workloads with `perf_counter_ns` (and `keep()` from
`std.benchmark` to stop the optimizer deleting the work), then record a row with
`BenchTable.add(...)`. `BenchTable.report()` produces a GitHub-flavored Markdown
table — readable in a terminal and writable to a report file with `save()`.

This pairs with `harness.runner.Suite`: tests assert correctness, benchmarks
record timings. There is no `mojo test`/bench CLI in this nightly, so bench files
are plain programs run with `mojo run -I build`.
"""

from std.time import perf_counter_ns
from std.benchmark import keep


def now() -> Int:
    """Monotonic timestamp in nanoseconds as an `Int` (perf_counter returns UInt)."""
    return Int(perf_counter_ns())


def measure[F: def () -> None](body: F, warmup: Int = 3, reps: Int = 20) -> Int:
    """Hardened timing: run `body` `warmup` times to warm caches/branch predictors,
    then `reps` times and return the **min** wall-clock ns (min rejects scheduler
    noise better than mean). Pin the process to a P-core (`taskset -c`) for stable
    numbers. Callers divide by the op count for ns/op."""
    for _ in range(warmup):
        body()
    var best = Int.max
    for _ in range(reps):
        var t0 = now()
        body()
        var t1 = now()
        keep(t1)
        if t1 - t0 < best:
            best = t1 - t0
    return best


def _fmt2(x: Float64) -> String:
    """Round to two decimals as a string (no float formatting in this nightly)."""
    var neg = x < 0
    var v = -x if neg else x
    var scaled = Int(v * 100.0 + 0.5)
    var whole = scaled // 100
    var frac = scaled % 100
    var fs = String(frac)
    if frac < 10:
        var padded = "0" + fs
        fs = padded^
    var sign = "-" if neg else ""
    return sign + String(whole) + "." + fs


def _round_i(x: Float64) -> String:
    return String(Int(x + 0.5))


@fieldwise_init
struct BenchRow(Copyable, Movable):
    var variant: String
    var n: Int
    var op: String
    var total_ns: Int
    var iters: Int

    def ns_per_op(self) -> Float64:
        if self.iters == 0:
            return 0
        return Float64(self.total_ns) / Float64(self.iters)

    def mops(self) -> Float64:
        var npo = self.ns_per_op()
        if npo == 0:
            return 0
        return 1000.0 / npo  # ops per ns * 1e9 / 1e6 = Mops/s


struct BenchTable(Movable):
    var title: String
    var rows: List[BenchRow]

    def __init__(out self, var title: String):
        self.title = title^
        self.rows = List[BenchRow]()

    def add(
        mut self,
        variant: String,
        n: Int,
        op: String,
        total_ns: Int,
        iters: Int,
    ):
        self.rows.append(BenchRow(variant, n, op, total_ns, iters))

    def report(self) -> String:
        var out = String("### ") + self.title + "\n\n"
        out += "| variant | N | op | ns/op | Mops/s | total ms |\n"
        out += "|---|---:|---|---:|---:|---:|\n"
        for ref r in self.rows:
            out += "| " + r.variant + " | " + String(r.n) + " | " + r.op
            out += " | " + _fmt2(r.ns_per_op())
            out += " | " + _fmt2(r.mops())
            out += " | " + _fmt2(Float64(r.total_ns) / 1.0e6) + " |\n"
        out += "\n"
        return out^

    def print_report(self):
        print(self.report())


@fieldwise_init
struct ABResult(Copyable, Movable):
    """`measure_ab`'s answer: each variant's minimum ns over the rounds, and
    the spread of the per-round ratio b/a (max/min - 1), which is the noise
    estimate a caller compares the ratio against (ROADMAP 17.83)."""

    var a_ns: Int
    var b_ns: Int
    var ratio_lo: Float64
    var ratio_hi: Float64
    var rounds: Int
    var b_slower: Int
    """Rounds in which `b` took longer than `a`."""

    def ratio(self) -> Float64:
        """The ratio b / a of the per-variant minima (> 1: b is slower)."""
        return Float64(self.b_ns) / Float64(max(self.a_ns, 1))

    def resolved(self) -> Bool:
        """True when every round agrees on which side is slower -- the only
        case in which the ratio is a finding rather than noise."""
        return self.ratio_lo > 1.0 or self.ratio_hi < 1.0

    def agreeing(self) -> Int:
        """Rounds that agree with the majority on which side is slower. One
        scheduler stall on a shared runner flips one round, so a check that
        must hold on CI asks for all but a few rounds instead of `resolved`."""
        return max(self.b_slower, self.rounds - self.b_slower)


def measure_ab[FA: def () -> None, FB: def () -> None](
    a: FA, b: FB, rounds: Int = 15, warmup: Int = 3
) -> ABResult:
    """Interleaved A/B timing in ONE process: each round runs `a` then `b`
    back to back (alternating which goes first), so frequency scaling,
    thermal state and neighbours hit both sides alike. Cross-process numbers
    on the same machine move by about +-15 % (ROADMAP 17.10); a ratio from
    interleaved rounds does not carry that drift. Returns the minima and the
    range of per-round ratios b/a."""
    for _ in range(warmup):
        a()
        b()
    var best_a = Int.max
    var best_b = Int.max
    var lo = Float64.max
    var hi = Float64(0)
    var b_slower = 0
    for r in range(rounds):
        var ta: Int
        var tb: Int
        if r % 2 == 0:
            var t0 = now()
            a()
            var t1 = now()
            b()
            var t2 = now()
            ta = t1 - t0
            tb = t2 - t1
        else:
            var t0 = now()
            b()
            var t1 = now()
            a()
            var t2 = now()
            tb = t1 - t0
            ta = t2 - t1
        keep(ta + tb)
        best_a = min(best_a, ta)
        best_b = min(best_b, tb)
        var q = Float64(tb) / Float64(max(ta, 1))
        lo = min(lo, q)
        hi = max(hi, q)
        if tb > ta:
            b_slower += 1
    return ABResult(best_a, best_b, lo, hi, rounds, b_slower)
