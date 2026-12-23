#!/usr/bin/env python3
"""Compare a platform's gate output with the x86-64 golden by tolerance (ROADMAP 17.76).

Only linux x86-64 keeps a golden (`tests/golden/test_stdout.txt`) and compares it bit for bit (`golden.sh
compare`). Other platforms (linux-aarch64, darwin-arm64) run the same suite and compare their normalized output
with that golden here:

- sections pair by their `--- tests/<file> ---` header, lines by position; a section the golden has and the run
  lacks fails, a section only the run has is listed and allowed (as `golden.sh compare`);
- a line's text with its numbers masked (its "shape") must match;
- integers (counts, hashes) must match exactly;
- a float pair passes when |a - b| <= --abs or |a - b| / max(|a|, |b|) <= --rel (default 1e-3 and 1e-2);
- integers, hex hashes, inf and nan must match exactly;
- a line listed in the skip file (`tests/platform_lines.txt`: section TAB shape) is compared by shape
  only: chaotic or diverging quantities whose value depends on FMA (aarch64 contracts a*b+c, x86-64 does not);
  an entry whose shape starts with `* ` is not compared at all (a solver that converges on one platform and
  not on the other prints different words), only counted.

Usage:
  python3 scripts/golden_tol.py compare GOLDEN NORMALIZED_RUN [--skip FILE] [--abs A] [--rel R]
  python3 scripts/golden_tol.py skiplist GOLDEN NORMALIZED_RUN [--skip FILE] [--abs A] [--rel R]
      print the skip entries that would make the run pass (the old ones plus the new failures), sorted
  python3 scripts/golden_tol.py --selftest

NORMALIZED_RUN is `bash scripts/golden.sh normalize build/agent_gate.log` (timing lines dropped).
A failing compare prints, for each failing line, the skip entry that would let it through; add it to the skip file
only when the difference is a platform one (the x86-64 golden did not change), never to hide a regression.
"""

import argparse
import re
import sys

# hex hashes (8+ digits with a letter), inf / nan, then decimal numbers
NUM = re.compile(r"\b0x[0-9a-f]+\b|\b(?=[0-9a-f]*[a-f])[0-9a-f]{8,}\b|[-+]?(?:inf|nan)\b|[-+]?(?:\d+\.\d*|\.\d+|\d+)(?:[eE][-+]?\d+)?")
FLOAT = re.compile(r"^[-+]?(?:\d+\.\d*|\.\d+|\d+[eE][-+]?\d+|\d+\.\d*[eE][-+]?\d+|\.\d+[eE][-+]?\d+)$")
DEFAULT_SKIP = "tests/platform_lines.txt"


def sections(lines):
    out, cur = {}, None
    order = []
    for line in lines:
        line = line.rstrip("\n")
        m = re.match(r"^--- (.*) ---$", line)
        if m:
            cur = m.group(1)
            out[cur] = []
            order.append(cur)
        elif cur is not None:
            out[cur].append(line)
    return order, out


def shape(line):
    return NUM.sub("#", line)


def line_ok(a, b, abs_tol, rel_tol):
    """(ok, reason) for golden line a against run line b."""
    if a == b:
        return True, ""
    if shape(a) != shape(b):
        return False, "text"
    for x, y in zip(NUM.findall(a), NUM.findall(b), strict=True):
        if x == y:
            continue
        if not (FLOAT.match(x) and FLOAT.match(y)):
            return False, f"exact token {x} -> {y}"
        fx, fy = float(x), float(y)
        d = abs(fx - fy)
        if d <= abs_tol:
            continue
        rel = d / max(abs(fx), abs(fy))
        if rel > rel_tol:
            return False, f"{x} -> {y} (relative {rel:.3g})"
    return True, ""


def load_skip(path):
    skip = set()
    if not path:
        return skip
    try:
        with open(path, encoding="utf-8") as f:
            for raw in f:
                raw = raw.rstrip("\n")
                if not raw or raw.startswith("#"):
                    continue
                sec, _, shp = raw.partition("\t")
                skip.add((sec, shp))
    except FileNotFoundError:
        pass
    return skip


def compare(golden_lines, run_lines, skip, abs_tol, rel_tol):
    """Returns (failures, new_sections, skipped). failures: list of (section, golden line, run line, reason)."""
    gorder, g = sections(golden_lines)
    rorder, r = sections(run_lines)
    fails, skipped = [], 0
    for sec in gorder:
        if sec not in r:
            fails.append((sec, "", "", "section missing from the run"))
            continue
        ga, rb = g[sec], r[sec]
        if len(ga) != len(rb):
            fails.append((sec, "", "", f"{len(ga)} golden lines, {len(rb)} in the run"))
            continue
        for a, b in zip(ga, rb, strict=True):
            if (sec, "* " + shape(a)) in skip or ((sec, shape(a)) in skip and shape(a) == shape(b)):
                skipped += a != b
                continue
            ok, why = line_ok(a, b, abs_tol, rel_tol)
            if not ok:
                fails.append((sec, a, b, why))
    new = [s for s in rorder if s not in g]
    return fails, new, skipped


def read(path):
    with open(path, encoding="utf-8") as f:
        return f.readlines()


def selftest():
    golden = ["--- tests/test_a.mojo ---", "x 1.0 n 3", "chaos 7.0e21", "[PASS] a - 2 / 2 checks",
              "--- tests/test_b.mojo ---", "hash 123", "[PASS] b - 1 / 1 checks"]
    t = 0

    def check(cond, label):
        nonlocal t
        t += 1
        if not cond:
            print(f"selftest FAIL: {label}")
            sys.exit(1)

    run = list(golden)
    check(compare(golden, run, set(), 1e-3, 1e-2)[0] == [], "identical passes")
    run = [ln.replace("x 1.0", "x 1.005") for ln in golden]
    check(compare(golden, run, set(), 1e-3, 1e-2)[0] == [], "1.0 -> 1.005 within 1e-2 relative")
    run = [ln.replace("x 1.0", "x 1.5") for ln in golden]
    check(len(compare(golden, run, set(), 1e-3, 1e-2)[0]) == 1, "1.0 -> 1.5 fails")
    run = [ln.replace("n 3", "n 4") for ln in golden]
    check("exact" in compare(golden, run, set(), 1e-3, 1e-2)[0][0][3], "an integer must match exactly")
    run = [ln.replace("chaos 7.0e21", "chaos -3.5e21") for ln in golden]
    check(len(compare(golden, run, set(), 1e-3, 1e-2)[0]) == 1, "diverged value fails without a skip entry")
    skip = {("tests/test_a.mojo", "chaos #")}
    check(compare(golden, run, skip, 1e-3, 1e-2)[0] == [], "a skip entry lets the value through")
    run2 = [ln.replace("chaos 7.0e21", "chaos was 7.0e21") for ln in golden]
    check(len(compare(golden, run2, skip, 1e-3, 1e-2)[0]) == 1, "a skip entry still compares the text")
    run = [ln.replace("x 1.0", "x 1.0004") for ln in golden]
    check(compare(golden, run, set(), 1e-3, 0.0)[0] == [], "absolute tolerance")
    check(len(compare(golden, golden[:4], set(), 1e-3, 1e-2)[0]) == 1, "a missing section fails")
    f, new, _ = compare(golden, golden + ["--- tests/test_c.mojo ---", "[PASS] c - 1 / 1 checks"], set(), 1e-3, 1e-2)
    check(f == [] and new == ["tests/test_c.mojo"], "a new section is listed and allowed")
    check(len(compare(golden, golden[:2] + golden[3:], set(), 1e-3, 1e-2)[0]) == 1, "a line count change fails")
    check(len(compare(golden, [ln.replace("hash 123", "hash 124") for ln in golden], set(), 1e-3, 1e-2)[0]) == 1,
          "a hash change fails")
    hx = ["--- tests/test_h.mojo ---", "host hash 72bd980cbb65fa20 v inf ok True"]
    check(len(compare(hx, [hx[0], "host hash cc56e32a9e6ef198 v inf ok True"], set(), 1e-3, 1e-2)[0]) == 1,
          "a hex hash change fails")
    check(len(compare(hx, [hx[0], "host hash 72bd980cbb65fa20 v 3.5 ok True"], set(), 1e-3, 1e-2)[0]) == 1,
          "inf -> a number fails")
    star = {("tests/test_h.mojo", "* " + shape(hx[1]))}
    check(compare(hx, [hx[0], "host hash cc56e32a9e6ef198 v 3.5 ok False"], star, 1e-3, 1e-2)[0] == [],
          "a '* ' entry skips the line")
    print(f"golden_tol selftest: {t} / {t} checks")


def main():
    if "--selftest" in sys.argv[1:]:
        selftest()
        return 0
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("cmd", choices=["compare", "skiplist"])
    ap.add_argument("golden")
    ap.add_argument("run")
    ap.add_argument("--skip", default=DEFAULT_SKIP)
    ap.add_argument("--abs", type=float, default=1e-3)
    ap.add_argument("--rel", type=float, default=1e-2)
    a = ap.parse_args()
    skip = load_skip(a.skip)
    fails, new, skipped = compare(read(a.golden), read(a.run), skip, a.abs, a.rel)
    if a.cmd == "skiplist":
        entries = set(skip)
        entries.update((sec, ("* " if why == "text" else "") + shape(g)) for sec, g, _, why in fails if g)
        for sec, shp in sorted(entries):
            print(f"{sec}\t{shp}")
        hard = [f for f in fails if not f[1]]
        for sec, _, _, why in hard:
            print(f"# not skippable: {sec}: {why}", file=sys.stderr)
        return 1 if hard else 0
    for sec in new:
        print(f"GOLDEN new section (allowed): {sec}")
    for sec, g, r, why in fails:
        print(f"GOLDEN {sec}: {why}")
        if g:
            print(f"  golden: {g}\n  run:    {r}\n  skip entry if this is a platform difference: {sec}\t{shape(g)}")
    print(f"GOLDEN tolerance compare (abs {a.abs:g}, rel {a.rel:g}): {len(fails)} failing, "
          f"{skipped} platform lines differ (skip file), {len(new)} new sections")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
