#!/usr/bin/env python3
"""Keys for reusing a test file's output in CI when none of its inputs changed (ROADMAP 17.81).

    printf '%s\\n' tests/test_*.mojo | python3 scripts/test_cache.py keys --flags "$(python3 scripts/target_flags.py)"
    python3 scripts/test_cache.py --selftest

Prints `<file> <key>` per input line, or `<file> -` when the file must always run. The key is a SHA-256 over:
the toolchain lock (pixi.lock), the runner (scripts/run_tests.sh, scripts/build_engine.sh), the compile flags,
the test file, and every file under each package the test reaches (its `from P` / `import P` lines, closed over the
packages' own imports). Determinism makes this safe: the same toolchain, flags and source give the same output
(repro-probe: two builds of one commit give identical .mojoc).

A test always runs (key `-`) when it may read anything else: it opens files, starts processes, reads the
environment or names a path outside its packages (test_capi, test_python_binding, test_vdb_file, ...).
"""
import argparse
import hashlib
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
IMP = re.compile(r"^\s*(?:from|import)\s+([A-Za-z_]\w*)", re.M)
SHARED = ["pixi.lock", "scripts/run_tests.sh", "scripts/build_engine.sh", "scripts/test_cache.py"]
UNCACHEABLE = re.compile(
    r"open\(|subprocess|external_call|getenv|Path\(|std\.os\b|from os\b|import os\b|argv"
    r"|\"(?:tests|python|scripts|embed|bindings|tools|build|examples|benchmarks|data)/"
)
VERSION = b"test-cache v1\n"


def packages(root):
    layers = (root / "scripts/arch_layers.toml").read_text().split("[infrastructure]")[0]
    return set(re.findall(r"^(\w+) = \d+$", layers, re.M)) | {"harness"}


def package_deps(root, pkgs, read):
    deps = {}
    for p in pkgs:
        s = set()
        for f in sorted((root / p).rglob("*.mojo")):
            s |= {m for m in IMP.findall(read(f)) if m in pkgs and m != p}
        deps[p] = s
    return deps


def closure(start, deps):
    out, todo = set(), list(start)
    while todo:
        x = todo.pop()
        if x not in out:
            out.add(x)
            todo += deps.get(x, ())
    return out


class Keys:
    def __init__(self, root=ROOT, flags="", override=None):
        self.root = root
        self.override = override or {}
        self.pkgs = packages(root)
        self.deps = package_deps(root, self.pkgs, self.read)
        self.pkg_hash = {}
        h = hashlib.sha256(VERSION + flags.encode() + b"\n")
        for f in SHARED:
            h.update(f.encode() + b"\0" + self.read_bytes(root / f) + b"\0")
        self.shared = h.digest()

    def read_bytes(self, path):
        rel = str(path.relative_to(self.root))
        if rel in self.override:
            return self.override[rel].encode()
        return path.read_bytes() if path.is_file() else b""

    def read(self, path):
        return self.read_bytes(path).decode(errors="ignore")

    def package(self, p):
        if p not in self.pkg_hash:
            h = hashlib.sha256()
            for f in sorted(x for x in (self.root / p).rglob("*") if x.is_file() and "__pycache__" not in x.parts):
                h.update(str(f.relative_to(self.root)).encode() + b"\0" + self.read_bytes(f) + b"\0")
            self.pkg_hash[p] = h.digest()
        return self.pkg_hash[p]

    def key(self, test):
        src = self.read(self.root / test)
        if UNCACHEABLE.search(src):
            return "-"
        h = hashlib.sha256(self.shared + test.encode() + b"\0" + src.encode())
        for p in sorted(closure({m for m in IMP.findall(src) if m in self.pkgs}, self.deps)):
            h.update(p.encode() + self.package(p))
        return h.hexdigest()


def selftest():
    fails = 0
    t = "tests/test_aabb.mojo"  # imports geometry (and harness) only
    base = Keys().key(t)
    fails += base == "-"
    fails += Keys().key(t) != base  # stable
    g = sorted((ROOT / "geometry").rglob("*.mojo"))[0].relative_to(ROOT)
    fails += Keys(override={str(g): (ROOT / g).read_text() + "\n"}).key(t) == base  # its package changed
    gp = sorted((ROOT / "gameplay").rglob("*.mojo"))[0].relative_to(ROOT)
    fails += Keys(override={str(gp): (ROOT / gp).read_text() + "\n"}).key(t) != base  # an unrelated package
    fails += Keys(flags="-D OTHER=1").key(t) == base  # flags
    fails += Keys(override={"pixi.lock": "x"}).key(t) == base  # toolchain
    fails += Keys(override={t: (ROOT / t).read_text() + "\n"}).key(t) == base  # the test itself
    fails += Keys().key("tests/test_capi.mojo") != "-"  # starts processes
    fails += Keys().key("tests/test_python_binding.mojo") != "-"
    print("test_cache selftest:", "ok" if not fails else f"{fails} failed")
    return fails == 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", nargs="?")
    ap.add_argument("--flags", default="")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        sys.exit(0 if selftest() else 1)
    if a.cmd != "keys":
        sys.exit(__doc__)
    k = Keys(flags=a.flags)
    for line in sys.stdin:
        t = line.strip()
        if t:
            print(t, k.key(t))


if __name__ == "__main__":
    main()
