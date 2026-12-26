"""Keep the numbers of enums that are stored or sent (issue #371).

An enum's `code()` gives the number that goes into snapshots, scene files, hashes, GPU records and the C-ABI, so a case
must keep its number. `scripts/enum_codes.txt` records every one of them. The check fails when a recorded case has another
number, is gone, or is not recorded, when two cases of an enum have the same number, and when `from_code` is not the
inverse of `code`.

    python3 scripts/enum_codes.py             # check; exit 1 when something differs
    python3 scripts/enum_codes.py --update    # record new cases and drop those that are gone; never changes a number
    python3 scripts/enum_codes.py --selftest
    python3 build/deps/ludens-core/scripts/enum_codes.py .    # another repository: its enums, its scripts/enum_codes.txt

To renumber a case on purpose, delete its line and run --update; the diff then shows it. A line `# shared: NAME` in the
table lets the cases of enum NAME share numbers (its number is only unique together with another one); --update keeps it.
"""
import argparse
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SKIP = {"build", "build64", ".pixi", ".git", ".campaign", "node_modules", "tests", "benchmarks", "experiments", "examples"}


def blocks(text, head):
    """(match of `head`, the indented lines below it) for each line that matches."""
    lines = text.split("\n")
    for i, line in enumerate(lines):
        m = re.match(head, line)
        if not m:
            continue
        depth = len(line) - len(line.lstrip())
        body = []
        for x in lines[i + 1:]:
            if x.strip() and len(x) - len(x.lstrip()) <= depth and not x.lstrip().startswith(")"):
                break
            body.append(x)
        yield m, "\n".join(body)


def code_of(body, cases):
    """{case: number} of a `code` body; None when the function has a form this script does not know."""
    arms = dict.fromkeys(cases)
    for names, number in re.findall(r"case\s+((?:\.\w+(?:\([^)]*\))?\s*\|?\s*)+):\s*return\s+(-?\d+)\b", body):
        for n in re.findall(r"\.(\w+)", names):
            arms[n] = int(number)
    default = re.search(r"case\s+_\s*:\s*return\s+(-?\d+)\b", body)
    line = re.search(r"^\s*return\s+(-?\d+)\s+if\s+self\s*==\s*\.(\w+)\s+else\s+(-?\d+)\s*$", body, re.M)
    if line:
        arms = {c: int(line[1]) if c == line[2] else int(line[3]) for c in cases}
    if default:
        arms = {c: int(default[1]) if v is None else v for c, v in arms.items()}
    return None if None in arms.values() else arms


def enums(text):
    """(enum name, {case: number} or None, {number: case} of from_code or None) of each enum with a `code`."""
    # a number may be a named constant of the same file
    for name, n in re.findall(r"^comptime (\w+)(?:\s*:\s*\w+)? = (-?\d+)\s*(?:#.*)?$", text, re.M):
        text = re.sub(rf"\breturn {name}\b", f"return {n}", text)
    for m, body in blocks(text, r"^enum (\w+)"):
        cases = re.findall(r"^    case (\w+)", body, re.M)
        fns = {f[1]: b for f, b in blocks(body, r"^    def (code|from_code)\(")}
        if "code" not in fns:
            continue
        back = {}
        for n, c in re.findall(r"case\s+(-?\d+)\s*:\s*return\s+(?:\w+)?\.(\w+)", fns.get("from_code", "")):
            back[int(n)] = c
        yield m[1], code_of(fns["code"], cases), back or None


def scan(root, shared=()):
    found, errors = {}, []
    for f in sorted(root.rglob("*.mojo")):
        rel = f.relative_to(root)
        if SKIP & set(rel.parts):
            continue
        for name, codes, back in enums(f.read_text()):
            where = f"{rel}:{name}"
            if codes is None:
                errors.append(f"{where}: `code()` is not a `match` that returns one number per case")
                continue
            if len(set(codes.values())) < len(codes) and name not in shared:
                errors.append(f"{where}: two cases have the same number")
            for n, c in (back or {}).items():
                if codes.get(c) != n:
                    errors.append(f"{where}: from_code({n}) is .{c}, but .{c}.code() is {codes.get(c)}")
            for c in codes if back else ():
                if codes[c] not in back:
                    errors.append(f"{where}: from_code does not know {codes[c]} (.{c})")
            for c, n in codes.items():
                found[f"{name}.{c}"] = n if f"{name}.{c}" not in found else errors.append(f"{where}.{c}: another enum has this name") or n
    return found, errors


def read(table):
    rows = (line.split(" = ") for line in table.read_text().split("\n") if " = " in line and not line.startswith("#"))
    return {k: int(v) for k, v in rows}


def compare(found, table):
    out = []
    for k in sorted(found.keys() | table.keys()):
        if k not in table:
            out.append(f"{k} = {found[k]} is not recorded: run scripts/enum_codes.py --update")
        elif k not in found:
            out.append(f"{k} (recorded as {table[k]}) is gone: files that hold {table[k]} can no longer be read; if that is meant, --update")
        elif found[k] != table[k]:
            out.append(f"{k} is {found[k]}, recorded as {table[k]}: stored files would be read wrongly")
    return out


def selftest():
    text = """
enum A(Equatable):
    case x
    case y(Int)

    def code(self) -> Int:
        \"\"\"Doc.\"\"\"
        match self:
            case .x:
                return 3
            case .y(_):
                return 5

    @staticmethod
    def from_code(code: Int) raises -> Self:
        match code:
            case 3:
                return .x
            case 5:
                return .y(0)
            case _:
                raise Error("no")

enum B:
    case p
    case q

    def code(self) -> Int:
        return 1 if self == .q else 0

comptime FOUR = 4

enum D:
    case s

    def code(self) -> Int:
        match self:
            case .s:
                return FOUR

enum C:
    case r

    def code(self) -> Int:
        return self.other()
"""
    got = list(enums(text))
    assert got == [("A", {"x": 3, "y": 5}, {3: "x", 5: "y"}), ("B", {"p": 0, "q": 1}, None), ("D", {"s": 4}, None), ("C", None, None)], got
    assert compare({"A.x": 3}, {"A.x": 3}) == []
    assert len(compare({"A.x": 4, "A.n": 1}, {"A.x": 3, "A.y": 5})) == 3
    print("enum_codes selftest ok")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("root", nargs="?", type=Path, default=ROOT)
    ap.add_argument("--update", action="store_true")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    path = a.root / "scripts/enum_codes.txt"
    shared = re.findall(r"^# shared: (\w+)$", path.read_text(), re.M) if path.exists() else []
    table = read(path) if path.exists() else {}
    found, errors = scan(a.root, shared)
    if a.update and not errors:
        table = {k: table.get(k, n) for k, n in found.items()}
        path.write_text("# Written by scripts/enum_codes.py --update. The number of each enum case that is stored or sent.\n"
                         + "".join(f"# shared: {x}\n" for x in shared)
                         + "".join(f"{k} = {n}\n" for k, n in sorted(table.items())))
    errors += compare(found, table)
    print("\n".join(errors) if errors else f"enum_codes: {len(found)} cases of {len({k.split('.')[0] for k in found})} enums keep their numbers")
    return bool(errors)


if __name__ == "__main__":
    sys.exit(main())
