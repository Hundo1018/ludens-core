"""Grid tools (`nav.grid`) per-call cost and hash, native reference build vs wasm64 on node (ROADMAP 17.109).

    python3 scripts/grid_wasm_bench.py                 # build both, run, markdown table on stdout
    python3 scripts/grid_wasm_bench.py --reuse --reps 5

Builds tools/wasm/grid_bench.mojo twice through scripts/wasm.sh: `--target native` (x86-64, no FMA, the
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
ENTRY = "tools/wasm/grid_bench.mojo"
WASM = ROOT / "build" / "gridbench.wasm"
REF = ROOT / "build" / "gridbench_ref"
CASES = [
    "2D 256x256 A* axis neighbours", "2D 256x256 A* all neighbours", "2D 256x256 flow axis neighbours",
    "2D 256x256 flow all neighbours", "2D 256x256 field of view r 16", "3D 64^3 A* axis neighbours",
    "3D 64^3 A* all neighbours", "3D 64^3 flow axis neighbours", "3D 64^3 flow all neighbours",
    "3D 64^3 field of view r 8", "2D 256x256 JPS all neighbours, one cost", "3D 64^3 field of view r 24, 3 % walls",
    "3D 64^3 JPS all neighbours, one cost",
]
REPS = 3
NODE_JS = """
import { readFileSync } from "node:fs";
const { instantiate } = await import(process.argv[2]);
const rt = await instantiate(readFileSync(process.argv[3]));
const c = BigInt(process.argv[4]), r = BigInt(process.argv[5]);
const h = BigInt.asUintN(64, rt.exports.grid_hash(c, r)).toString(16);
const ms = rt.exports.grid_ms(c, r);
console.log(h, ms);
"""


def pin() -> list[str]:
    return ["taskset", "-c", "0"] if shutil.which("taskset") else []


def build() -> None:
    env = dict(os.environ, LUDENS_WASM_ENTRY=ENTRY, LUDENS_WASM_EXPORT="grid_*", LUDENS_WASM_RT=str(RT))
    subprocess.run(["bash", "scripts/wasm.sh", str(WASM)], cwd=ROOT, env=env, check=True, stdout=subprocess.DEVNULL)
    subprocess.run(["bash", "scripts/wasm.sh", "--native", str(REF)], cwd=ROOT, env=env, check=True, stdout=subprocess.DEVNULL)


def native() -> dict[int, tuple[str, float]]:
    out = subprocess.run(pin() + [str(REF)], capture_output=True, text=True, check=True).stdout.split("\n")
    got = {}
    for line in out:
        parts = line.split()
        if len(parts) == 3:
            got[int(parts[0])] = (parts[2].removeprefix("0x"), float(parts[1]))
    return got


def node(case: int) -> tuple[str, float]:
    js = ROOT / "build" / "gridbench_run.mjs"
    js.write_text(NODE_JS)
    cmd = ["pixi", "run", "--manifest-path", str(RT / "pixi.toml")] + pin()
    cmd += ["node", str(js), str(RT / "ludens_wasm_rt" / "host.mjs"), str(WASM), str(case), str(REPS)]
    h, ms = subprocess.run(cmd, capture_output=True, text=True, check=True).stdout.split()[-2:]
    return h, float(ms)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--reps", type=int, default=3)
    ap.add_argument("--reuse", action="store_true", help="keep build/gridbench* if present")
    a = ap.parse_args()
    if not (a.reuse and WASM.exists() and REF.exists()):
        build()
    print("| case | native ms | node ms | node / native | hash native | hash node |")
    print("|---|---:|---:|---:|---|---|")
    ok = True
    nat = [native() for _ in range(a.reps)]
    for c, name in enumerate(CASES):
        wsm = [node(c) for _ in range(a.reps)]
        mn = statistics.median(x[c][1] for x in nat)
        mw = statistics.median(x[1] for x in wsm)
        same = nat[0][c][0] == wsm[0][0]
        ok = ok and same
        print(f"| {name} | {mn:.2f} | {mw:.2f} | {mw / mn:.2f} | {nat[0][c][0]} | {wsm[0][0]} |")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
