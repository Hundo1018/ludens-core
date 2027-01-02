"""World[2] per-tick cost and hash, native reference build vs wasm64 on node (ROADMAP 17.106).

    python3 scripts/world2d_wasm_bench.py                 # build both, run, markdown table on stdout
    python3 scripts/world2d_wasm_bench.py --reuse --reps 5

Builds tools/wasm/world2d_bench.mojo twice through scripts/wasm.sh: `--target native` (x86-64, no FMA, the
wasm64 defines; the reference build the wasm gate compares against) and wasm64. Each run is pinned to one core
(taskset) when taskset exists; the table gives the median of --reps runs and whether the hashes match. Needs
`pixi run build` and ludens-wasm-rt (LUDENS_WASM_RT, default ../ludens-wasm-rt).
"""

from __future__ import annotations

import argparse
import os
import shutil
import statistics
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
RT = Path(os.environ.get("LUDENS_WASM_RT", ROOT.parent / "ludens-wasm-rt")).resolve()
ENTRY = "tools/wasm/world2d_bench.mojo"
WASM = ROOT / "build" / "w2bench.wasm"
REF = ROOT / "build" / "w2bench_ref"
NODE_JS = """
import { readFileSync } from "node:fs";
const { instantiate } = await import(process.argv[2]);
const rt = await instantiate(readFileSync(process.argv[3]));
const n = BigInt(process.argv[4]), t = BigInt(process.argv[5]);
const h = BigInt.asUintN(64, rt.exports.w2_hash(n, t)).toString(16);
const ms = rt.exports.w2_ms(n, t);
console.log(h, ms);
"""


def pin() -> list[str]:
    return ["taskset", "-c", "0"] if shutil.which("taskset") else []


def build() -> None:
    env = dict(os.environ, LUDENS_WASM_ENTRY=ENTRY, LUDENS_WASM_EXPORT="w2_*", LUDENS_WASM_RT=str(RT))
    subprocess.run(["bash", "scripts/wasm.sh", str(WASM)], cwd=ROOT, env=env, check=True, stdout=subprocess.DEVNULL)
    subprocess.run(["bash", "scripts/wasm.sh", "--native", str(REF)], cwd=ROOT, env=env, check=True, stdout=subprocess.DEVNULL)


def native(n: int) -> tuple[str, float]:
    out = subprocess.run(pin() + [str(REF)], capture_output=True, text=True, check=True).stdout.split("\n")
    for line in out:
        parts = line.split()
        if len(parts) == 4 and parts[0] == str(n):
            return parts[3].removeprefix("0x"), float(parts[2])
    raise SystemExit(f"no line for n={n} in native output")


def node(n: int, ticks: int) -> tuple[str, float]:
    js = ROOT / "build" / "w2bench_run.mjs"
    js.write_text(NODE_JS)
    cmd = ["pixi", "run", "--manifest-path", str(RT / "pixi.toml")] + pin()
    cmd += ["node", str(js), str(RT / "ludens_wasm_rt" / "host.mjs"), str(WASM), str(n), str(ticks)]
    h, ms = subprocess.run(cmd, capture_output=True, text=True, check=True).stdout.split()[-2:]
    return h, float(ms)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--reps", type=int, default=3)
    ap.add_argument("--reuse", action="store_true", help="keep build/w2bench* if present")
    a = ap.parse_args()
    if not (a.reuse and WASM.exists() and REF.exists()):
        build()
    print("| N | native ms/tick | node ms/tick | node / native | hash native | hash node |")
    print("|---:|---:|---:|---:|---|---|")
    ok = True
    for n in (500, 2000):
        nat = [native(n) for _ in range(a.reps)]
        wsm = [node(n, 300) for _ in range(a.reps)]
        mn = statistics.median(x[1] for x in nat)
        mw = statistics.median(x[1] for x in wsm)
        same = nat[0][0] == wsm[0][0]
        ok = ok and same
        print(f"| {n} | {mn:.3f} | {mw:.3f} | {mw / mn:.2f} | {nat[0][0]} | {wsm[0][0]} |")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
