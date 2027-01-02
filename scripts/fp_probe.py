"""Floating-point factor probe (ROADMAP 17.76, 17.96).

Which compiler / target factors change simulation bits? Compiles
`benchmarks/probes/fp_probe.mojo` (three scenes, 300 steps) for each variant,
runs it, and compares each scene's state hash with the x86-64 reference.

With the flags of scripts/target_flags.py (`--fp-mode contract=off`) nothing
does: not the CPU model, not its FMA unit, not the optimisation level. The
probe fails if a variant differs. The last row is the C-ABI speed variant
(`pixi run capi-fast`), which leaves the contraction on; its drift is printed,
not judged. A target the host cannot run is skipped.

    pixi run fp-probe
    pixi run fp-probe -- --selftest         # parser / drift check on synthetic data
"""

import os
import subprocess
import sys
import tempfile

from target_flags import target_flags

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PROBE = "benchmarks/probes/fp_probe.mojo"

SAME = [
    ("x86-64 (reference)", target_flags("x86-64")),
    ("x86-64 -O0", [*target_flags("x86-64"), "-O0"]),
    ("x86-64 -O1", [*target_flags("x86-64"), "-O1"]),
    ("haswell (AVX2, FMA unit)", target_flags("haswell")),
    ("skylake", target_flags("skylake")),
    ("skylake-avx512", target_flags("skylake-avx512")),
    ("native host CPU", target_flags("")),
]
FREE = ("skylake with implicit FMA (capi-fast)", ["--target-cpu", "skylake"])


def parse(text):
    """{scene: (hash, [floats])}"""
    out = {}
    lines = text.strip().split("\n")
    for i, l in enumerate(lines):
        if l.startswith("HASH "):
            _, name, h = l.split()
            vals = [float(x) for x in lines[i + 1].split()[1:]]
            out[name] = (int(h), vals)
    return out


def run(flags, d):
    exe = os.path.join(d, "fp")
    b = subprocess.run(["mojo", "build"] + flags + ["-I", "build", PROBE, "-o", exe], cwd=ROOT, capture_output=True, text=True, check=False)
    if b.returncode != 0:
        return None, b.stderr.strip().split("\n")[-1]
    r = subprocess.run([exe], cwd=ROOT, capture_output=True, text=True, check=False)
    if r.returncode != 0:
        return None, "run failed: " + r.stderr.strip()[-200:]
    return parse(r.stdout), ""


def drift(res, ref, scene):
    h, vals = res[scene]
    rh, rvals = ref[scene]
    if h == rh:
        return 0.0
    return max(abs(a - b) for a, b in zip(vals, rvals, strict=True))


def cell(res, ref, scene):
    return "identical" if res[scene][0] == ref[scene][0] else "differs, max drift %.2e" % drift(res, ref, scene)


def main():
    if "--selftest" in sys.argv:
        p = parse("HASH a 42\na 1.0 2.5\nHASH b 7\nb 3.0\n")
        assert p["a"] == (42, [1.0, 2.5]) and p["b"] == (7, [3.0])
        q = {"a": (43, [1.0, 2.0]), "b": (7, [3.0])}
        assert cell(q, p, "a") == "differs, max drift 5.00e-01" and cell(q, p, "b") == "identical"
        print("fp-probe selftest: 2 / 2")
        return
    scenes = ("pile", "roll", "tower")
    ref, failed = None, []
    print("| variant | " + " | ".join(scenes) + " |")
    print("|---|---|---|---|")
    with tempfile.TemporaryDirectory() as d:
        for name, flags in [*SAME, FREE]:
            res, err = run(flags, d)
            if res is None:
                print("| %s | skipped: %s | | |" % (name, err[:60]))
                continue
            ref = ref or res
            cells = [cell(res, ref, s) for s in scenes]
            if name != FREE[0] and any(c != "identical" for c in cells):
                failed.append(name)
            print("| %s | %s |" % (name, " | ".join(cells)))
    if failed:
        sys.exit("fp-probe: other bits than the reference: " + ", ".join(failed))
    print("fp-probe: every build with the flags of scripts/target_flags.py has the same bits")


if __name__ == "__main__":
    main()
