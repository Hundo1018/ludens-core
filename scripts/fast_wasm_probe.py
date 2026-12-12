#!/usr/bin/env python3
"""What the wasm64 route would gain from FMA (ROADMAP 17.105 `Fast`): the same benchmarks/bench_*.mojo, as wasm64, run as
players run them.

Each bench's `main` is wrapped in a one-export entry (`fk_run`) and built through ludens-wasm-rt twice:
  * ref: the current pipeline (no relaxed-simd; bit-identical with the native x86-64 build);
  * relaxed: llc gets `+relaxed-simd` and `-fp-contract=fast`, so vector a*b+c may become f32x4.relaxed_madd
    (wasm has no scalar FMA; a scalar a*b+c stays two instructions).
Then four ways to run them:
  * node / ref and node / relaxed (V8, the browser engine);
  * w2c / ref: wasm2c -> clang -O3 -march=x86-64 -ffp-contract=off (the native shells' current flags, docs/native-shell.md
    of ludens-engine), memory64 range checks patched out as there;
  * w2c / fma: the same C with -march=haswell -ffp-contract=fast (clang fuses the a*b+c wasm2c wrote as separate
    statements, and simde lowers simd128 through AVX2).
Rounds alternate the four; each row keeps its fastest ns/op. Prints one markdown table per bench and writes
build/fast_wasm/report.json.

    pixi run python3 scripts/fast_wasm_probe.py [--rounds 3] [bench_noise bench_hair_muscle ...]
    LUDENS_WASM_RT=/path/to/ludens-wasm-rt   (default ../ludens-wasm-rt)
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
from wasm_probe_platform import fix_w2c_decls, patch_range_check  # noqa: E402

RT = Path(os.environ.get("LUDENS_WASM_RT", ROOT.parent / "ludens-wasm-rt")).resolve()
OUT = ROOT / "build/fast_wasm"
BENCHES = ["bench_noise", "bench_hair_muscle", "bench_skin_k", "bench_anim", "bench_anim_runtime", "bench_ga",
           "bench_tween", "bench_spline", "bench_sph", "bench_world2d", "bench_rigid6", "bench_collision"]
VARIANTS = ["node/ref", "node/relaxed", "w2c/ref", "w2c/fma"]
ROW = re.compile(r"^\| (.+?) \| (\d+) \| (\S+) \| ([\d.]+) \|", re.M)

ENTRY = '''from {mod} import main as bench_main


@export
def fk_run() abi("C") -> Int32:
    try:
        bench_main()
        return 0
    except e:
        print("fk_run:", e)
        return -1


def main() raises:
    bench_main()
'''

RELAXED = '''import sys
import ludens_wasm_rt.build_wasm as bw

bw.LLC_ATTRS += ",+relaxed-simd"
_run = bw.run


def run(cmd, what, *a, **k):
    if what == "llc":
        cmd = [cmd[0], "-fp-contract=fast", *cmd[1:]]
    return _run(cmd, what, *a, **k)


bw.run = run
sys.exit(bw.main(sys.argv[1:]))
'''

HOST = '''#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "module.h"
struct w2c_env { int unused; };
static w2c_fk* g;
u64 w2c_env_host_now_ns(struct w2c_env* e) {
  (void)e;
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ((u64)ts.tv_sec * 1000000000ull + (u64)ts.tv_nsec) & 0x7fffffffffffffffull;
}
void w2c_env_host_write(struct w2c_env* e, u32 fd, u64 p, u64 n) {
  (void)e;
  wasm_rt_memory_t* m = w2c_fk_memory(g);
  if (p + n <= m->size) { ssize_t r = write(fd == 2 ? 2 : 1, m->data + p, (size_t)n); (void)r; }
}
int main(void) {
  wasm_rt_init();
  static w2c_fk inst;
  struct w2c_env env = {0};
  g = &inst;
  wasm2c_fk_instantiate(&inst, &env);
  u32 rc = w2c_fk_fk_run(&inst);
  wasm2c_fk_free(&inst);
  wasm_rt_free();
  return rc ? 1 : 0;
}
'''

NODE = '''import { readFileSync } from "node:fs";
import { pathToFileURL } from "node:url";
const [hostPath, wasmPath] = process.argv.slice(2);
const { instantiate } = await import(pathToFileURL(hostPath).href);
const rt = await instantiate(readFileSync(wasmPath), { libs: [], host: {} });
process.exitCode = rt.exports.fk_run() === 0 ? 0 : 1;
'''


def sh(cmd: list[str], cwd: Path = ROOT, timeout: float | None = None) -> str:
    p = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True, check=False, timeout=timeout)
    if p.returncode:
        raise RuntimeError(f"{' '.join(cmd[:6])} ...: exit {p.returncode}\n{(p.stdout + p.stderr)[-1500:]}")
    return p.stdout


def rt_cmd(*args: str) -> list[str]:
    return ["pixi", "run", "--manifest-path", str(RT / "pixi.toml"), *args]


def build_wasm(entry: Path, out: Path, relaxed: bool) -> str:
    drv = ["python3", str(OUT / "relaxed_build.py")] if relaxed else ["python3", "-m", "ludens_wasm_rt.build_wasm"]
    log = sh(rt_cmd(*drv, "--target", "wasm64", "--lib", ".", str(entry), "-I", "build", "-I", "benchmarks",
                    "-o", str(out), "--export", "fk_*", "--mojo", f"pixi run --manifest-path '{ROOT}/pixi.toml' mojo"))
    m = re.search(r"fma: (\d+) contractible", log)
    return m.group(1) if m else "?"


def w2c(wasm: Path, d: Path, wabt: Path, clang: str, flags: list[str]) -> Path:
    d.mkdir(parents=True, exist_ok=True)
    c = d / "module.c"
    sh([str(wabt / "bin/wasm2c"), "--enable-memory64", "--enable-tail-call", "-n", "fk", str(wasm), "-o", str(c)])
    fix_w2c_decls(c)
    patch_range_check(c)
    (d / "host.c").write_text(HOST)
    base = [clang, "-O3", *flags, f"-I{d}", f"-I{wabt / 'include'}", "-w"]
    rtc = wabt / "share/wabt/wasm2c"
    objs = []
    for src in (c, rtc / "wasm-rt-impl.c", rtc / "wasm-rt-mem-impl.c", d / "host.c"):
        objs.append(d / (src.stem + ".o"))
        sh([*base, "-c", str(src), "-o", str(objs[-1])])
    exe = d / "run"
    sh([clang, *map(str, objs), "-lm", "-lpthread", "-o", str(exe)])
    return exe


def rows(text: str) -> dict[str, float]:
    return {f"{m.group(1).strip()} | {m.group(2)} | {m.group(3)}": float(m.group(4)) for m in ROW.finditer(text)}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("benches", nargs="*", default=BENCHES)
    ap.add_argument("--rounds", type=int, default=3)
    ap.add_argument("--timeout", type=float, default=600.0)
    a = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "relaxed_build.py").write_text(RELAXED)
    (OUT / "run_export.mjs").write_text(NODE)
    wabt = Path(sh(["pixi", "exec", "-s", "wabt", "-s", "simde", "sh", "-c", "echo $CONDA_PREFIX"]).strip().splitlines()[-1])
    clang = sh(rt_cmd("which", "clang")).strip().splitlines()[-1]
    node = sh(rt_cmd("which", "node")).strip().splitlines()[-1]
    host_mjs = RT / "ludens_wasm_rt/host.mjs"
    report = {"wasm_rt": sh(["git", "rev-parse", "HEAD"], cwd=RT).strip(), "benches": {}}
    for b in a.benches:
        d = OUT / b
        d.mkdir(parents=True, exist_ok=True)
        entry = d / "fk_entry.mojo"
        entry.write_text(ENTRY.format(mod=b))
        try:
            pairs = build_wasm(entry, d / "ref.wasm", False)
            build_wasm(entry, d / "relaxed.wasm", True)
            relaxed_ops = sh([str(wabt / "bin/wasm-objdump"), "-d", str(d / "relaxed.wasm")]).count("relaxed_madd")
            exes = {
                "node/ref": [node, str(OUT / "run_export.mjs"), str(host_mjs), str(d / "ref.wasm")],
                "node/relaxed": [node, str(OUT / "run_export.mjs"), str(host_mjs), str(d / "relaxed.wasm")],
                "w2c/ref": [str(w2c(d / "ref.wasm", d / "w2c_ref", wabt, clang, ["-march=x86-64", "-ffp-contract=off"]))],
                "w2c/fma": [str(w2c(d / "ref.wasm", d / "w2c_fma", wabt, clang, ["-march=haswell", "-ffp-contract=fast"]))],
            }
        except (RuntimeError, subprocess.TimeoutExpired) as e:
            print(f"\n### {b}: build failed\n{str(e)[-600:]}", flush=True)
            report["benches"][b] = {"error": str(e)[-600:]}
            continue
        best: dict[str, dict[str, float]] = {v: {} for v in VARIANTS}
        try:
            for _ in range(a.rounds):
                for v in VARIANTS:
                    for k, ns in rows(sh(exes[v], timeout=a.timeout)).items():
                        best[v][k] = min(ns, best[v].get(k, math.inf))
        except (RuntimeError, subprocess.TimeoutExpired) as e:
            print(f"\n### {b}: run failed\n{str(e)[-600:]}", flush=True)
            report["benches"][b] = {"error": str(e)[-600:]}
            continue
        keys = [k for k in best["node/ref"] if all(k in best[v] for v in VARIANTS)]
        print(f"\n### {b} (contractible mul+add pairs {pairs}, relaxed_madd in module {relaxed_ops})\n")
        print("| row | node ref ns/op | node relaxed gain | w2c ref ns/op | w2c fma gain |\n|---|---:|---:|---:|---:|")
        for k in keys:
            nr, nx, wr, wf = (best[v][k] for v in VARIANTS)
            print(f"| {k} | {nr:.2f} | {nr / nx:.2f}x | {wr:.2f} | {wr / wf:.2f}x |", flush=True)
        report["benches"][b] = {"pairs": pairs, "relaxed_madd": relaxed_ops, "rows": {k: [best[v][k] for v in VARIANTS] for k in keys}}
    (OUT / "report.json").write_text(json.dumps(report, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
