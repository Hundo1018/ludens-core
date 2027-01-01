"""Floating-point flag policy check (ROADMAP 17.84; policy text in
docs/ARCHITECTURE.md §6).

    pixi run flag-policy                 # check the repository
    pixi run flag-policy -- --selftest   # each rule fires on a planted violation

The simulation's bits depend on the toolchain version and on whether the
compiler may fuse `a * b + c` (`pixi run fp-probe`, 17.76, 17.96). Goldens and
bitwise parity tests are only meaningful while those stay fixed, so drift in
any of them is a policy change that must be made on purpose. Rules:

  R1  pixi.toml pins `mojo` and `modular` with `==` (no ranges).
  R2  scripts/target_flags.py turns the contraction off and pins the x86-64
      target CPU, and docs/ARCHITECTURE.md §6 names the same target.
  R3  no script, pixi task or CI workflow passes fast-math or an explicit
      -O level to mojo, except scripts/fp_probe.py (the probe that measures
      what those flags change).
  R4  a script or pixi task that names a `--target-cpu` itself is listed in
      OWN_TARGET with the reason; everything else takes target_flags.
"""

import argparse
import re
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PROBE_EXEMPT = {"scripts/fp_probe.py", "scripts/flag_policy.py"}
TARGET_FLAGS = "scripts/target_flags.py"
OWN_TARGET = {
    TARGET_FLAGS: "defines the flags",
    "scripts/flag_policy.py": "this check",
    "scripts/fp_probe.py": "measures what the flags change",
    "scripts/numeric_cost_probe.py": "measures what the flags cost",
}
OWN_TARGET_TASKS = {"capi-fast"}  # pixi.toml: the speed variant, not bit-identical by design
PIN = re.compile(r'^\s*(mojo|modular)\s*=\s*"([^"]*)"', re.M)
TARGET = re.compile(r'\("Linux", "x86_64"\): "([A-Za-z0-9_-]+)"')
NO_CONTRACT = re.compile(r'"--fp-mode", "contract=off"')
CPU_FLAG = re.compile(r"""--target-cpu(?:["'],\s*["']|[ =])[A-Za-z0-9]""")
TASK = re.compile(r"^([A-Za-z0-9_-]+)\s*=")
DOC_TARGET = re.compile(r"pinned x86-64 target: `([A-Za-z0-9_-]+)`")
BAD_FLAG = re.compile(r"(fast[-_]math|ffast-math|[\"'\s]-O[0-3]\b)")
MOJO_LINE = re.compile(r"\bmojo\b")


def check(root: Path) -> list[str]:
    problems = []
    pixi = (root / "pixi.toml").read_text(encoding="utf-8")
    pins = dict(PIN.findall(pixi))
    for name in ("mojo", "modular"):
        v = pins.get(name)
        if v is None or not v.startswith("=="):
            problems.append(f"R1 pixi.toml: {name} is not pinned with == (got {v!r})")
    tf = (root / TARGET_FLAGS).read_text(encoding="utf-8")
    targets = TARGET.findall(tf)
    doc = (root / "docs/ARCHITECTURE.md").read_text(encoding="utf-8")
    dt = DOC_TARGET.findall(doc)
    if not targets:
        problems.append(f"R2 {TARGET_FLAGS}: no pinned x86-64 CPU")
    elif not dt:
        problems.append("R2 docs/ARCHITECTURE.md: §6 does not name the pinned x86-64 target")
    elif dt[0] != targets[0]:
        problems.append(f"R2 target drift: {TARGET_FLAGS} pins {targets[0]}, ARCHITECTURE.md §6 says {dt[0]}")
    if not NO_CONTRACT.search(tf):
        problems.append(f"R2 {TARGET_FLAGS}: `--fp-mode contract=off` is gone")
    files = [root / "pixi.toml"]
    files += sorted((root / "scripts").glob("*.sh")) + sorted((root / "scripts").glob("*.py"))
    files += sorted((root / ".github/workflows").glob("*.yml"))
    for f in files:
        rel = f.relative_to(root).as_posix()
        if not f.exists():
            continue
        for n, line in enumerate(f.read_text(encoding="utf-8").splitlines(), 1):
            if line.lstrip().startswith("#"):
                continue
            task = TASK.match(line) if rel == "pixi.toml" else None
            if CPU_FLAG.search(line) and rel not in OWN_TARGET and not (task and task[1] in OWN_TARGET_TASKS):
                problems.append(f"R4 {rel}:{n}: names its own --target-cpu; take it from {TARGET_FLAGS}: {line.strip()}")
            if rel in PROBE_EXEMPT:
                continue
            if MOJO_LINE.search(line) and BAD_FLAG.search(line):
                problems.append(f"R3 {rel}:{n}: fast-math / explicit -O level passed to mojo: {line.strip()}")
    return problems


def selftest() -> int:
    good_pixi = 'mojo = "==1.3.0"\nmodular = "==26.8.0"\n'
    good_tf = 'FP_MODE = ["--fp-mode", "contract=off"]\nCPU = {("Linux", "x86_64"): "x86-64"}\n'
    good_doc = "## 6. Precision\n\nThe pinned x86-64 target: `x86-64`.\n"
    cases = {
        "clean": (good_pixi, good_tf, good_doc, "", None),
        "range pin": ('mojo = ">=1.3.0"\nmodular = "==26.8.0"\n', good_tf, good_doc, "", "R1"),
        "no target": (good_pixi, good_tf.replace("x86_64", "s390x"), good_doc, "", "R2"),
        "contraction on": (good_pixi, good_tf.replace("contract=off", "contract=fast"), good_doc, "", "R2"),
        "doc drift": (good_pixi, good_tf, good_doc.replace("x86-64`", "haswell`"), "", "R2"),
        "fast math": (good_pixi, good_tf, good_doc, "mojo build --fast-math tests/x.mojo\n", "R3"),
        "O0": (good_pixi, good_tf, good_doc, 'cmd = ["mojo", "run", "-O0", f]\n', "R3"),
        "comment ok": (good_pixi, good_tf, good_doc, "# mojo run -O0 is what fp_probe measures\n", None),
        "own target": (good_pixi, good_tf, good_doc, 'cmd = ["mojo", "run", "--target-cpu", "haswell", f]\n', "R4"),
        "capi-fast ok": (good_pixi + 'capi-fast = { cmd = "mojo build --target-cpu skylake" }\n', good_tf, good_doc, "", None),
        "task target": (good_pixi + 'capi = { cmd = "mojo build --target-cpu skylake" }\n', good_tf, good_doc, "", "R4"),
    }
    failed = 0
    for name, (pixi, tf, doc, extra, want) in cases.items():
        with tempfile.TemporaryDirectory() as d:
            r = Path(d)
            (r / "scripts").mkdir()
            (r / "docs").mkdir()
            (r / ".github/workflows").mkdir(parents=True)
            (r / "pixi.toml").write_text(pixi)
            (r / TARGET_FLAGS).write_text(tf)
            (r / "docs/ARCHITECTURE.md").write_text(doc)
            (r / "scripts/tool.py").write_text(extra)
            got = check(r)
            ok = (not got) if want is None else (len(got) == 1 and got[0].startswith(want))
            print(f"  {'ok ' if ok else 'BAD'} {name}: {got}")
            failed += 0 if ok else 1
    print("flag-policy selftest:", "PASS" if failed == 0 else f"FAIL ({failed})")
    return 1 if failed else 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    problems = check(ROOT)
    for p in problems:
        print("flag-policy:", p)
    print("flag-policy:", "PASS" if not problems else f"FAIL ({len(problems)} problems)")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
