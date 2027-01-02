"""Draw the Dzhanibekov drift curves of `benchmarks/bench_rigid6.mojo` as one SVG (ROADMAP 1.3 / 4.1).

The bench's third table gives |E/E0 - 1| and |L/L0 - 1| for the four spin
integrators at 1, 2, 5 x 10^k steps up to 1e6. This script reads that table
from one or two saved bench outputs and draws the energy error of all four
integrators on one log-log chart (solid: the first file, dashed: the second,
e.g. the default f32 build and `pixi run build-f64`). No plotting library is
needed; the SVG is written by hand.

    pixi run mojo run $(python3 scripts/target_flags.py) -I build benchmarks/bench_rigid6.mojo > f32.md
    pixi run mojo run $(python3 scripts/target_flags.py) -I build64 benchmarks/bench_rigid6.mojo > f64.md
    python3 scripts/drift_plot.py f32.md f64.md -o docs/figures/dzhanibekov-drift.svg
"""

import argparse
import math
import sys

TITLE = "### Dzhanibekov drift curve to 1e6 steps"
NAMES = ["Euler", "RK2", "Midpoint", "LGVCI"]
COLORS = ["#d1495b", "#edae49", "#00798c", "#7b4fa0"]
FLOOR = 1e-16  # zero error is drawn at the floor of the log axis


def read_curve(path):
    """Return (steps, energy[4][n], momentum[4][n]) from a bench output."""
    with open(path, encoding="utf-8") as f:
        lines = f.read().splitlines()
    try:
        start = next(i for i, ln in enumerate(lines) if ln.startswith(TITLE))
    except StopIteration:
        raise SystemExit("drift_plot: no '%s' table in %s" % (TITLE, path)) from None
    steps, e, m = [], [[] for _ in NAMES], [[] for _ in NAMES]
    for ln in lines[start + 1:]:
        if not ln.startswith("| "):
            if steps:
                break
            continue
        cells = [c.strip() for c in ln.strip("|").split("|")]
        if not cells[0].isdigit():
            continue
        steps.append(int(cells[0]))
        for k in range(4):
            e[k].append(float(cells[1 + k]))
            m[k].append(float(cells[5 + k]))
    if not steps:
        raise SystemExit("drift_plot: the table in %s has no rows" % path)
    return steps, e, m


def svg(curves, labels, title):
    w, h, left, right, top, bottom = 760, 460, 70, 170, 40, 50
    pw, ph = w - left - right, h - top - bottom
    xs = [s for c in curves for s in c[0]]
    ys = [max(v, FLOOR) for c in curves for row in c[1] for v in row]
    x0, x1 = math.log10(min(xs)), math.log10(max(xs))
    y0, y1 = math.floor(math.log10(min(ys))), math.ceil(math.log10(max(ys)))

    def px(s):
        return left + (math.log10(s) - x0) / (x1 - x0) * pw

    def py(v):
        return top + (y1 - math.log10(max(v, FLOOR))) / (y1 - y0) * ph

    out = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" font-family="sans-serif" font-size="12">' % (w, h),
           '<rect width="100%" height="100%" fill="white"/>',
           '<text x="%d" y="22" font-size="14">%s</text>' % (left, title)]
    for d in range(int(y0), int(y1) + 1, 2):
        y = py(10.0 ** d)
        out.append('<line x1="%d" y1="%.1f" x2="%d" y2="%.1f" stroke="#ddd"/>' % (left, y, left + pw, y))
        out.append('<text x="%d" y="%.1f" text-anchor="end">1e%d</text>' % (left - 6, y + 4, d))
    for d in range(int(math.ceil(x0)), int(x1) + 1):
        x = px(10.0 ** d)
        out.append('<line x1="%.1f" y1="%d" x2="%.1f" y2="%d" stroke="#ddd"/>' % (x, top, x, top + ph))
        out.append('<text x="%.1f" y="%d" text-anchor="middle">1e%d</text>' % (x, top + ph + 16, d))
    out.append('<rect x="%d" y="%d" width="%d" height="%d" fill="none" stroke="#333"/>' % (left, top, pw, ph))
    out.append('<text x="%d" y="%d" text-anchor="middle">steps (dt = 0.001)</text>' % (left + pw / 2, h - 12))
    out.append('<text transform="translate(16,%d) rotate(-90)" text-anchor="middle">|E/E0 - 1|</text>' % (top + ph / 2))
    for ci, (steps, e, _m) in enumerate(curves):
        dash = "" if ci == 0 else ' stroke-dasharray="6,4"'
        for k in range(4):
            pts = " ".join("%.1f,%.1f" % (px(s), py(v)) for s, v in zip(steps, e[k], strict=True))
            out.append('<polyline points="%s" fill="none" stroke="%s" stroke-width="2"%s/>' % (pts, COLORS[k], dash))
    ly = top + 10
    for ci, lab in enumerate(labels):
        for k in range(4):
            dash = "" if ci == 0 else ' stroke-dasharray="6,4"'
            x = left + pw + 14
            out.append('<line x1="%d" y1="%d" x2="%d" y2="%d" stroke="%s" stroke-width="2"%s/>' % (x, ly, x + 24, ly, COLORS[k], dash))
            out.append('<text x="%d" y="%d">%s, %s</text>' % (x + 30, ly + 4, NAMES[k], lab))
            ly += 18
        ly += 8
    out.append("</svg>")
    return "\n".join(out) + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
    ap.add_argument("outputs", nargs="+", help="saved bench_rigid6 outputs (at most two)")
    ap.add_argument("--labels", default="f32,f64", help="comma-separated label per output")
    ap.add_argument("-o", "--out", required=True)
    a = ap.parse_args()
    if len(a.outputs) > 2:
        sys.exit("drift_plot: at most two outputs (solid and dashed)")
    curves = [read_curve(p) for p in a.outputs]
    labels = a.labels.split(",")[: len(curves)]
    with open(a.out, "w", encoding="utf-8") as f:
        f.write(svg(curves, labels, "Dzhanibekov tumble: energy error of four spin integrators"))
    print("drift_plot: wrote %s" % a.out)


if __name__ == "__main__":
    main()
