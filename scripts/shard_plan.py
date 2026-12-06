#!/usr/bin/env python3
"""Pick one CI shard's test files, balanced by each file's time in an earlier run (ROADMAP 17.81).

    printf '%s\\n' tests/test_*.mojo | python3 scripts/shard_plan.py --shard 2/6 --times build/test_times.txt
    python3 scripts/shard_plan.py --selftest

Reads the suite's files (one per line, in suite order) on stdin and prints the files of shard i, in suite order.
Assignment: longest file first to the shard with the least time so far (ties: lower shard index, then file name),
so every shard gets about the same time. A file missing from --times counts as the median of the known times;
no usable --times file falls back to every N-th file from i. Deterministic: the same input gives the same plan.
--times lines: `<file> <milliseconds>`; later lines win. --cached lists files whose output CI reuses: they count 0.
"""
import argparse
import statistics
import sys
from pathlib import Path


def load_times(path):
    times = {}
    if path and Path(path).is_file():
        for line in Path(path).read_text().splitlines():
            parts = line.split()
            if len(parts) == 2 and parts[1].isdigit():
                times[parts[0]] = int(parts[1])
    return times


def plan(files, n, times):
    """Shard index (0-based) of each file."""
    known = [times[f] for f in files if f in times]
    if not known:
        return {f: k % n for k, f in enumerate(files)}
    nonzero = [t for t in known if t > 0]
    default = int(statistics.median(nonzero)) if nonzero else 1
    load = [0] * n
    count = [0] * n
    out = {}
    for f in sorted(files, key=lambda f: (-times.get(f, default), f)):
        # equal loads (files that cost nothing) go to the shard with fewer files
        s = min(range(n), key=lambda j: (load[j], count[j], j))
        out[f] = s
        load[s] += times.get(f, default)
        count[s] += 1
    return out


def selftest():
    files = [f"t{k}" for k in range(10)]
    fails = 0
    # round robin without times
    p = plan(files, 3, {})
    fails += [p[f] for f in files] != [k % 3 for k in range(10)]
    # every file exactly once, balanced: one 100 and nine 10 over 2 shards -> 100 | 90
    t = {"t0": 100, **{f"t{k}": 10 for k in range(1, 10)}}
    p = plan(files, 2, t)
    loads = [sum(t[f] for f in files if p[f] == s) for s in range(2)]
    fails += sorted(loads) != [90, 100]
    fails += sorted(p) != sorted(files)
    # unknown files take the median and the plan is deterministic
    p1 = plan(files + ["new"], 4, t)
    p2 = plan(files + ["new"], 4, t)
    fails += p1 != p2 or "new" not in p1
    # files that cost nothing (reused outputs) still spread over every shard
    p = plan(files, 5, {f: 0 for f in files})
    fails += sorted(sum(1 for f in files if p[f] == s) for s in range(5)) != [2] * 5
    print("shard_plan selftest:", "ok" if not fails else f"{fails} failed")
    return fails == 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--shard")
    ap.add_argument("--times")
    ap.add_argument("--cached", help="file listing tests whose output is reused (they cost no time)")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        sys.exit(0 if selftest() else 1)
    i, n = (int(x) for x in a.shard.split("/"))
    files = [line.strip() for line in sys.stdin if line.strip()]
    times = load_times(a.times)
    if a.cached and Path(a.cached).exists():
        for line in Path(a.cached).read_text().splitlines():
            if line.strip():
                times[line.strip()] = 0
    p = plan(files, n, times)
    for f in files:
        if p[f] == i - 1:
            print(f)


if __name__ == "__main__":
    main()
