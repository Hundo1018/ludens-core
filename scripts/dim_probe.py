"""ROADMAP 17.107 probe: one rigid-body world over the dimension `D`
(`physics2d/dim_world.mojo`), against a recording for D = 2 and `solver6` for D = 3.

    pixi run python3 scripts/dim_probe.py              # wall clock + instruction counts
    pixi run python3 scripts/dim_probe.py --no-time    # instruction counts only
    pixi run python3 scripts/dim_probe.py --bodies 500 --ticks 300
    pixi run python3 scripts/dim_probe.py --wasm       # only: native reference build against wasm64 on node

Needs `pixi run build` first. Wall clock: `dim_world_main` pinned to one core
(best of 5, runs interleaved). Instruction counts: cachegrind "I refs" of
`dim_world_icount` with `--ticks` steps minus the same program with 0 steps,
so scene construction is not counted; these do not depend on the host load.
`--wasm` builds `dim_world_wasm.mojo` through ludens-wasm-rt (LUDENS_WASM_RT,
default ../ludens-wasm-rt, at the rev in tools/wasm/wasm_rt.rev) as the native
reference build and as wasm64, and compares the four hashes (World[2],
World[3] at 100 and 500 bodies, 300 ticks).
Exit 1 when `World[2]`'s hash differs from `RECORDED` or its instruction
count exceeds `--limit` (default 1.2) times the recorded one: that of the
separate 2D world (17.106) on the day it was deleted. Only the default
`--bodies` and `--ticks` are recorded.
"""

import argparse
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PROBES = "benchmarks/probes"
# (bodies, ticks) -> (instructions of `World2`, the hash of both), --target-cpu x86-64
RECORDED = {(500, 300): (2351409013, "d5c7482b901258fc")}


def cpu_flags():
    cpu = os.environ.get("LUDENS_TARGET_CPU", "")
    if not cpu and os.uname().machine == "x86_64":
        cpu = "x86-64"
    return ["--target-cpu", cpu] if cpu else []


def build(src, out):
    cmd = ["mojo", "build"] + cpu_flags() + ["-I", "build", "-I", PROBES, os.path.join(PROBES, src), "-o", out]
    r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, check=False)
    if r.returncode != 0:
        sys.stderr.write(r.stdout + r.stderr)
        raise SystemExit("dim_probe: build of %s failed" % src)


def irefs(binary, which, bodies, ticks):
    """(instructions, printed hash) of one run under cachegrind."""
    with tempfile.TemporaryDirectory() as d:
        r = subprocess.run(
            ["valgrind", "--tool=cachegrind", "--cache-sim=no", "--cachegrind-out-file=" + os.path.join(d, "cg.out"),
             binary, which, str(bodies), str(ticks)],
            cwd=ROOT, capture_output=True, text=True, check=False,
        )
    if r.returncode != 0:
        sys.stderr.write(r.stderr[-2000:])
        raise SystemExit("dim_probe: valgrind run failed")
    m = re.search(r"I\s+refs:\s+([\d,]+)", r.stderr)
    if not m:
        raise SystemExit("dim_probe: no 'I refs' line in cachegrind output")
    return int(m.group(1).replace(",", "")), r.stdout.strip().splitlines()[-1]


NODE_JS = """
import { readFileSync } from "node:fs";
const { instantiate } = await import(process.argv[2]);
const rt = await instantiate(readFileSync(process.argv[3]));
for (const d of [2n, 3n]) for (const n of [100n, 500n]) {
  const h = BigInt.asUintN(64, rt.exports.dw_hash(d, n, 300n)).toString(16).padStart(16, "0");
  console.log(String(d), String(n), h);
}
"""


def wasm():
    """Native reference build against wasm64 on node; 0 when all hashes match."""
    rt = os.path.abspath(os.environ.get("LUDENS_WASM_RT", os.path.join(ROOT, "..", "ludens-wasm-rt")))
    manifest = os.path.join(rt, "pixi.toml")
    if not os.path.isfile(manifest):
        raise SystemExit("dim_probe: ludens-wasm-rt not found at %s (set LUDENS_WASM_RT)" % rt)
    mojo = "pixi run --manifest-path '%s' mojo" % os.path.join(ROOT, "pixi.toml")
    names = {"2": "World[2]", "3": "World[3]"}
    with tempfile.TemporaryDirectory() as d:
        ref = os.path.join(d, "ref")
        mod = os.path.join(d, "dw.wasm")
        for target, out in (("native", ref), ("wasm64", mod)):
            subprocess.run(
                ["pixi", "run", "--manifest-path", manifest, "python3", "-m", "ludens_wasm_rt.build_wasm", "--target", target,
                 "--lib", ".", os.path.join(PROBES, "dim_world_wasm.mojo"), "-I", "build", "-I", PROBES, "-o", out,
                 "--export", "dw_*", "--mojo", mojo],
                cwd=ROOT, check=True, stdout=subprocess.DEVNULL,
            )
        js = os.path.join(d, "run.mjs")
        with open(js, "w", encoding="utf-8") as f:
            f.write(NODE_JS)
        native = subprocess.run([ref], capture_output=True, text=True, check=True).stdout.split("\n")
        node = subprocess.run(
            ["pixi", "run", "--manifest-path", manifest, "node", js, os.path.join(rt, "ludens_wasm_rt", "host.mjs"), mod],
            capture_output=True, text=True, check=True,
        ).stdout.split("\n")
    rows = lambda lines: [ln.split() for ln in lines if len(ln.split()) == 3 and ln.split()[0] in names]
    a, b = rows(native), rows(node)
    print("## native reference build against wasm64 (node), 300 ticks")
    print()
    print("| program | bodies | native | wasm64 | |")
    print("|---|---:|---|---|---|")
    ok = len(a) == 4 and len(b) == 4
    for x, y in zip(a, b, strict=False):
        same = x == y
        ok = ok and same
        print("| %s | %s | %s | %s | %s |" % (names[x[0]], x[1], x[2], y[2], "same" if same else "DIFFERENT"))
    print()
    print("dim_probe --wasm: %s" % ("ok" if ok else "FAILED"))
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--bodies", type=int, default=500)
    ap.add_argument("--ticks", type=int, default=300)
    ap.add_argument("--limit", type=float, default=1.2)
    ap.add_argument("--no-time", action="store_true", help="skip the wall-clock bench")
    ap.add_argument("--no-3d", action="store_true", help="skip the D = 3 / solver6 instruction counts")
    ap.add_argument("--wasm", action="store_true", help="only compare the native reference build with wasm64")
    a = ap.parse_args()
    if a.wasm:
        return wasm()

    with tempfile.TemporaryDirectory() as d:
        if not a.no_time:
            bench = os.path.join(d, "bench")
            build("dim_world_main.mojo", bench)
            cmd = [bench]
            if hasattr(os, "sched_getaffinity"):
                cmd = ["taskset", "-c", str(sorted(os.sched_getaffinity(0))[-1])] + cmd
            subprocess.run(cmd, cwd=ROOT, check=True)
            print()
        ic = os.path.join(d, "icount")
        build("dim_world_icount.mojo", ic)
        programs = ["d2"] + ([] if a.no_3d else ["s6", "d3"])
        names = {"d2": "World[2]", "s6": "solver6", "d3": "World[3]"}
        steps = {}
        hashes = {}
        print("## instruction counts, %d bodies, %d ticks (cachegrind, scene construction subtracted)" % (a.bodies, a.ticks))
        print()
        print("| program | instructions | per tick | hash |")
        print("|---|---:|---:|---|")
        for p in programs:
            base, _ = irefs(ic, p, a.bodies, 0)
            full, h = irefs(ic, p, a.bodies, a.ticks)
            steps[p] = full - base
            hashes[p] = h
            print("| %s | %d | %d | %s |" % (names[p], steps[p], steps[p] // a.ticks, h))
        ok = True
        was = RECORDED.get((a.bodies, a.ticks))
        if was:
            r2 = steps["d2"] / was[0]
            ok = hashes["d2"] == was[1] and r2 <= a.limit
            print("| World[2] / recorded | %.4f | | %s |" % (r2, "same" if hashes["d2"] == was[1] else "DIFFERENT"))
        if not a.no_3d:
            print("| World[3] / solver6 | %.4f | | |" % (steps["d3"] / steps["s6"]))
        print()
        print("dim_probe: %s" % (("ok (limit %.2f)" if ok else "FAILED (limit %.2f)") % a.limit if was else "nothing recorded for these --bodies and --ticks"))
        return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
