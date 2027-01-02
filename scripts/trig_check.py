"""Everything takes sin / cos / acos / asin from geometry.trig, not std.math (ROADMAP 17.89, #75, 17.96).

    pixi run trig-check [-- --selftest]

libm's results differ between glibc, musl and a browser, so one call to `std.math.sin` in the engine
breaks bit-identity between a native build and the wasm module. In a test it makes macOS print other last digits than
the golden, which Linux recorded. Only the module itself and its test, which compares the two, may import them.
"""

import re
import sys
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
# every engine package of the layer table, so that a new one is not missed (physics2d was, #468)
with open(ROOT / "scripts/arch_layers.toml", "rb") as _f:
    PACKAGES = sorted(tomllib.load(_f)["layers"])
PROGRAMS = ["examples", "tests", "tools"]
ALLOWED = {"geometry/trig.mojo", "tests/test_trig.mojo"}
IMPORT = re.compile(r"^\s*from\s+std\.math\s+import\s+(.+)$", re.M)
NAMES = {"sin", "cos", "sincos", "acos", "asin"}
QUALIFIED = re.compile(r"\bstd\.math\.(sin|cos|acos|asin)\b")


def violations(text: str) -> list[str]:
    bad = []
    for m in IMPORT.finditer(text):
        names = {n.strip().split(" as ")[0] for n in m.group(1).split(",")}
        bad += sorted(names & NAMES)
    bad += [m.group(1) for m in QUALIFIED.finditer(text)]
    return bad


def selftest() -> int:
    cases = [
        ("from std.math import sqrt, cos\n", ["cos"]),
        ("    from std.math import sin as s\n", ["sin"]),
        ("from std.math import sqrt, floor\nfrom geometry.trig import sin, cos\n", []),
        ("x = std.math.sin(1.0)\n", ["sin"]),
        ("from std.math import atan2, acos\n", ["acos"]),
    ]
    missing = [d.name for d in ROOT.iterdir() if (d / "__init__.mojo").exists() and d.name not in {*PACKAGES, "harness"}]
    ok = all(violations(t) == want for t, want in cases) and not missing
    print(f"[{'PASS' if ok else 'FAIL'}] trig-check selftest - {len(cases)} cases, packages not looked at: {missing or 'none'}")
    return 0 if ok else 1


def main() -> int:
    if "--selftest" in sys.argv:
        return selftest()
    bad = []
    for pk in PACKAGES + PROGRAMS:
        for f in sorted((ROOT / pk).rglob("*.mojo")):
            rel = f.relative_to(ROOT).as_posix()
            if rel in ALLOWED:
                continue
            v = violations(f.read_text(encoding="utf-8"))
            if v:
                bad.append(f"{rel}: std.math {', '.join(v)}")
    if bad:
        print("trig-check: use geometry.trig:\n  " + "\n  ".join(bad))
        return 1
    print("trig-check: OK (no std.math sin / cos / acos / asin)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
