"""Instruction cost of trace spans in a solver step (ROADMAP 17.10).

Wall-clock A/B on a shared host moves by tens of percent per round
(`benchmarks/bench_trace.mojo`), while the spans of one step cost a few
hundred nanoseconds. Cachegrind instruction counts do not depend on load, so
this script measures the overhead as instructions:

  compiled out   built without -D LUDENS_TRACE (the default build)
  disabled       built with -D LUDENS_TRACE, TraceBuffer.enabled = False
  enabled        built with -D LUDENS_TRACE, TraceBuffer.enabled = True

Each variant is built at STEPS=S and STEPS=0 from
`benchmarks/probes/trace_icount.mojo`; the difference is the steps' count.

    python3 scripts/trace_icount.py                  # N=256, 30 steps
    python3 scripts/trace_icount.py --n 1024 --steps 10

Needs `pixi run build` first and valgrind on PATH.
"""

import argparse
import os
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from icount import ROOT, count  # noqa: E402
from target_flags import target_flags  # noqa: E402

PROBE = "benchmarks/probes/trace_icount.mojo"
VARIANTS = [
    ("compiled out", False, 1),
    ("disabled", True, 0),
    ("enabled", True, 1),
]


def build(out, trace, enabled, n, steps):
    cmd = ["mojo", "build"] + target_flags() + ["-I", "build"]
    if trace:
        cmd += ["-D", "LUDENS_TRACE"]
    cmd += ["-D", "TRACE_ENABLED=%d" % enabled, "-D", "N=%d" % n, "-D", "STEPS=%d" % steps, PROBE, "-o", out]
    r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, check=False)
    if r.returncode != 0:
        sys.stderr.write(r.stdout + r.stderr)
        raise SystemExit("trace_icount: build failed")


def step_count(name, trace, enabled, n, steps, d):
    tag = name.replace(" ", "_")
    full = os.path.join(d, tag + "_s")
    zero = os.path.join(d, tag + "_0")
    build(full, trace, enabled, n, steps)
    build(zero, trace, enabled, n, 0)
    return count(full) - count(zero)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
    ap.add_argument("--n", type=int, default=256)
    ap.add_argument("--steps", type=int, default=30)
    a = ap.parse_args()
    with tempfile.TemporaryDirectory() as d:
        counts = [(name, step_count(name, t, e, a.n, a.steps, d)) for name, t, e in VARIANTS]
    base = counts[0][1]
    print("| variant | instructions per step | vs compiled out |")
    print("|---|---:|---:|")
    for name, c in counts:
        per = c / a.steps
        print("| %s | %d | %+.4f %% |" % (name, round(per), 100.0 * (c - base) / base))
    print("\n%d resting boxes, %d steps (cachegrind, steps only)" % (a.n, a.steps))


if __name__ == "__main__":
    main()
