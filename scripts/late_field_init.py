"""Find constructors that hit the Mojo 1.3.0 uninitialized-field bug.

Mojo 1.3.0 runs the destructor of a field that has no value yet when, in `def __init__(out self, ...)`, the field gets
its first value after a loop that contains another loop. The destructor reads garbage: a wrong free, a crash, or
nothing visible. Measured on 600 random constructors: 167 of 199 with a nested loop before the first value were wrong
(42 of them never write `self` in the loops), 0 of 197 with single loops only, 0 of 201 without loops. Local variables,
named results and fields given a value again after a move are not affected. 1.2.0 and 1.4.0.dev2026122205 run the
smallest one correctly. Fix: give the field a value before the loops.

    python3 scripts/late_field_init.py [DIR_OR_FILE...]   # default: this repository; exit 1 when a constructor matches
    python3 scripts/late_field_init.py --selftest

Fields whose declared type is a plain number, a Bool or a Vec3 have no destructor and are not reported.
"""
import re
import sys
from pathlib import Path

SKIP = {"build", "build64", ".pixi", ".git", ".campaign", "node_modules"}
PLAIN = re.compile(r"^(Int|UInt|Bool|Real|Scalar|Vec3|Float|SIMD|DType|Byte)\w*(\[.*\])?$")


def indent(line):
    return len(line) - len(line.lstrip())


def code_lines(text):
    """The lines without comments and docstrings (blanked, so that numbers stay)."""
    out, doc = [], False
    for raw in text.split("\n"):
        if doc or '"""' in raw:
            doc = doc != (raw.count('"""') % 2 == 1)
            out.append("")
        else:
            out.append(re.sub(r"\s#.*$|^#.*$", "", raw).rstrip())
    return out


def constructors(lines):
    """(line of `def`, name of self, [(line, text)], {field: type})."""
    fields = {}
    i = 0
    while i < len(lines):
        if re.match(r"^\s*struct\b", lines[i]):
            fields = {}
        f = re.match(r"^    var (\w+)\s*:\s*(.+)$", lines[i])
        if f:
            fields[f[1]] = f[2].strip()
        if re.match(r"^\s*def __init__\b", lines[i]):
            head, j = lines[i], i
            while not lines[j].endswith(":") and j + 1 < len(lines):
                j += 1
                head += " " + lines[j].strip()
            m = re.search(r"\bout (\w+)\b", head)
            body, k = [], j + 1
            while k < len(lines) and (not lines[k].strip() or indent(lines[k]) > indent(lines[i])):
                if lines[k].strip():
                    body.append((k + 1, lines[k]))
                k += 1
            if m:
                yield i + 1, m[1], body, fields
            i = k
        else:
            i += 1


def findings(text):
    """[(line of the constructor, line of the nested loop, [(field, line of its first value)])]"""
    out = []
    for start, me, body, fields in constructors(code_lines(text)):
        nested_at = None
        assigned, late = set(), []
        for n, (num, line) in enumerate(body):
            m = re.match(rf"\s*{me}\.(\w+)(\s*:[^=]+)?\s*=[^=]", line)
            if m and m[1] not in assigned:
                assigned.add(m[1])
                if nested_at and not PLAIN.match(fields.get(m[1], "?")):
                    late.append((m[1], num))
            if nested_at is None and re.match(r"\s*(for|while)\b", line):
                for k, t in body[n + 1:]:
                    if indent(t) <= indent(line):
                        break
                    if re.match(r"\s*(for|while)\b", t):
                        nested_at = k
                        break
        if late:
            out.append((start, nested_at, late))
    return out


def files(args):
    for a in map(Path, args):
        if a.is_file():
            yield a
        else:
            yield from (p for p in sorted(a.rglob("*.mojo")) if not SKIP & set(p.relative_to(a).parts))


BAD = """struct A:
    var a: List[Int]
    var b: D
    def __init__(out self, n: Int):
        self.a = List[Int]()
        for i in range(n):
            for o in range(n):
                self.a.append(i)
        self.b = D(2)
"""


def selftest():
    cases = {
        "inner write": (BAD, 1),
        "write before the inner loop": (BAD.replace("            for o in range(n):\n                self.a.append(i)", "            self.a.append(i)\n            for o in range(n):\n                pass"), 1),
        "inner while": (BAD.replace("for o in range(n)", "while o < n"), 1),
        "value first": (BAD.replace("        self.b = D(2)\n", "").replace("        for i in", "        self.b = D(2)\n        for i in"), 0),
        "one loop": (BAD.replace("            for o in range(n):\n    ", ""), 0),
        "plain field": (BAD.replace("b: D", "b: Int"), 0),
        "loops that do not write self": (BAD.replace("self.a.append", "q.append"), 1),
        "nested loop in an if": (BAD.replace("        for i in range(n):\n            for o in range(n):\n                self", "        if n:\n            for i in range(n):\n                for o in range(n):\n                    self"), 1),
        "two loops in a row": (BAD.replace("            for o in range(n):\n                self.a.append(i)", "            self.a.append(i)\n        for o in range(n):\n            self.a.append(o)"), 0),
    }
    for name, (text, want) in cases.items():
        assert len(findings(text)) == want, (name, findings(text))
    print(f"late_field_init selftest: {len(cases)} cases ok")


def main():
    if "--selftest" in sys.argv:
        return selftest()
    n = 0
    for p in files(sys.argv[1:] or [Path(__file__).resolve().parent.parent]):
        for start, loop, late in findings(p.read_text()):
            n += 1
            names = ", ".join(f"{f} ({k})" for f, k in late)
            print(f"{p}:{start}: nested loop at line {loop}, fields first set after it: {names}")
    print(f"late_field_init: {n} constructor(s)")
    sys.exit(1 if n else 0)


if __name__ == "__main__":
    main()
