"""Cachegrind instruction-count probe (ROADMAP 17.83).

Wall-clock gates need a fixed host; instruction counts do not depend on the
machine's load. This script compiles `benchmarks/probes/icount_probe.mojo`
(a fixed 40-box workload), runs it under
`valgrind --tool=cachegrind --cache-sim=no` several times and reports the
instruction count ("I refs") and its spread across runs.

    pixi run icount                 # 3 runs, print counts and spread
    pixi run icount -- --runs 5
    pixi run icount -- --selftest   # parser check + detects an injected +10 %
    pixi run icount -- --check      # CI: median of the runs against the baseline file
    pixi run icount -- --update     # write the median to the baseline file

The selftest builds the probe with -D STEPS=66 (+10 % steps) and requires
its count to exceed the baseline by more than 5 x the measured spread.

`--check` compares the median with `benchmarks/probes/icount_baseline.txt`
(the count CI measured, and a tolerance). A count above the baseline by more
than the tolerance is a regression; one below it by more than the tolerance
also fails, because a stale baseline would let a later regression of the same
size through unseen. Either way the fix for an intended change is `--update`
with the count CI printed (valgrind and libc versions move the count, so the
baseline is CI's, not a local machine's).
"""

import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PROBE = "benchmarks/probes/icount_probe.mojo"
BASELINE = os.path.join(ROOT, "benchmarks/probes/icount_baseline.txt")


def cpu_flags():
    cpu = os.environ.get("LUDENS_TARGET_CPU", "")
    if not cpu and os.uname().machine == "x86_64":
        cpu = "x86-64"
    return ["--target-cpu", cpu] if cpu else []


def build(out, steps=None):
    cmd = ["mojo", "build"] + cpu_flags() + ["-I", "build"]
    if steps is not None:
        cmd += ["-D", "STEPS=%d" % steps]
    cmd += [PROBE, "-o", out]
    r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, check=False)
    if r.returncode != 0:
        sys.stderr.write(r.stdout + r.stderr)
        raise SystemExit("icount: build failed")


def parse_irefs(text):
    m = re.search(r"I\s+refs:\s+([\d,]+)", text)
    if not m:
        raise ValueError("no 'I refs' line in cachegrind output")
    return int(m.group(1).replace(",", ""))


def count(binary):
    with tempfile.TemporaryDirectory() as d:
        r = subprocess.run(
            ["valgrind", "--tool=cachegrind", "--cache-sim=no", "--cachegrind-out-file=" + os.path.join(d, "cg.out"), binary],
            cwd=ROOT, capture_output=True, text=True,
            check=False,
        )
        if r.returncode != 0:
            sys.stderr.write(r.stderr[-2000:])
            raise SystemExit("icount: valgrind run failed")
        return parse_irefs(r.stderr)


def measure(binary, runs):
    return [count(binary) for _ in range(runs)]


def read_baseline(path):
    """Return (count, tolerance) from `count N` and `tolerance X` lines."""
    vals = {}
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.split("#", 1)[0].strip()
            if line:
                k, v = line.split()
                vals[k] = v
    return int(vals["count"]), float(vals["tolerance"])


def verdict(measured, base, tol):
    """0 inside the band, 1 regression (above), 2 stale baseline (below)."""
    rel = (measured - base) / base
    if rel > tol:
        return 1
    if rel < -tol:
        return 2
    return 0


def write_baseline(path, measured, tol):
    with open(path, "w", encoding="utf-8") as f:
        f.write("# Instruction count of benchmarks/probes/icount_probe.mojo under cachegrind, as CI\n")
        f.write("# (ubuntu-24.04, apt valgrind) measured it; written by `pixi run icount -- --update`.\n")
        f.write("# ROADMAP 17.83. The check fails outside count * (1 +- tolerance).\n")
        f.write("count %d\n" % measured)
        f.write("tolerance %g\n" % tol)


def main():
    runs = 3
    if "--runs" in sys.argv:
        runs = int(sys.argv[sys.argv.index("--runs") + 1])
    with tempfile.TemporaryDirectory() as d:
        base = os.path.join(d, "probe")
        build(base)
        c = measure(base, runs)
        spread = max(c) - min(c)
        print("icount: %s instructions over %d runs, spread %d (%.2e relative)" % (c[0], runs, spread, spread / c[0]))
        for v in c:
            print("  %d" % v)
        med = sorted(c)[len(c) // 2]
        if "--update" in sys.argv:
            tol = read_baseline(BASELINE)[1] if os.path.exists(BASELINE) else 0.02
            write_baseline(BASELINE, med, tol)
            print("icount: baseline set to %d" % med)
        if "--check" in sys.argv:
            base, tol = read_baseline(BASELINE)
            v = verdict(med, base, tol)
            rel = 100.0 * (med - base) / base
            print("icount check: median %d vs baseline %d (%+.2f %%, tolerance %.1f %%)" % (med, base, rel, 100 * tol))
            if v == 1:
                raise SystemExit("icount check: FAIL, more instructions than the baseline allows; "
                                 "if intended, run `pixi run icount -- --update` with CI's count")
            if v == 2:
                raise SystemExit("icount check: FAIL, fewer instructions than the baseline; "
                                 "update the baseline (`pixi run icount -- --update`) so a later regression is seen")
            print("icount check: PASS")
        if "--selftest" in sys.argv:
            assert parse_irefs("==1== I   refs:      1,234,567\n") == 1234567
            assert verdict(102, 100, 0.02) == 0 and verdict(98, 100, 0.02) == 0
            assert verdict(103, 100, 0.02) == 1 and verdict(97, 100, 0.02) == 2
            with tempfile.TemporaryDirectory() as bd:
                bp = os.path.join(bd, "b.txt")
                write_baseline(bp, 12345, 0.03)
                assert read_baseline(bp) == (12345, 0.03)
            slow = os.path.join(d, "probe66")
            build(slow, 66)
            s = count(slow)
            delta = s - max(c)
            print("icount selftest: +10 %% steps -> %d instructions (+%.2f %%), %.0f x the spread" % (s, 100.0 * (s - c[0]) / c[0], delta / max(spread, 1)))
            if delta <= 5 * max(spread, 1):
                raise SystemExit("icount selftest: injected regression not separated from the spread")
            print("icount selftest: PASS")


if __name__ == "__main__":
    main()
