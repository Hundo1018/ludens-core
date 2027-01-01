# tier: component  (override: diag.bytes only writes the module's save bytes, it is not a second package under test)
"""Compile-time adjoint generation (architecture law v3).

`physics/adjoint.mojo` describes one integration step as a small program and
derives its reverse pass by a `comptime` walk. The claim is that the generated
adjoint is the hand-written one — not close to it, the same numbers — and that
its backward sweep needs one bit per step rather than one node per operation.

ORDINARY    the generated gradient matches the hand-written adjoint bit for
            bit, and both match central finite differences.
INTEGRATION the generated PRIMAL matches `diffsim.rollout_ctrl` in BOTH
            coordinates. The y comparison is the one that matters: gravity, the
            ground spring, the damper and the contact branch only ever touch vy,
            and x never reads vy, so every gradient with respect to these
            controls is blind to all four. Comparing x alone passes with the
            wrong gravity in place -- which is how the first version of this
            file passed while the program folded drag onto the wrong term.
EXTREME     no controls, one control, burst of one, a rollout long enough that
            contact fires on most steps, all-zero controls, and the compile-time
            introspection itself — a program containing a non-linear multiply
            must be reported as non-linear.
PRODUCTS    programs that multiply registers (17.84): the generated gradient is
            the tape's, bit for bit, for a flight with drag |v|^2 v and for 24
            programs made at random at compile time, which overwrite registers
            they read, square them, branch and pick.

WHAT X CANNOT SEE. The controls add to vx; gravity, the spring and the damper
add to vy; and x integrates vx while y integrates vy. The two halves never meet,
so no gradient of x with respect to u depends on gravity at all — and neither
does any gradient of y, which is identically zero. An earlier version of this
file checked only x-gradients and passed twice over while the module had the
wrong gravity constant AND folded drag onto the wrong term. The primal y is the
only observable here that can see any of it.
"""

from harness.runner import Suite
from harness.target import FUSED_PRODUCTS
from geometry.vec import Real
from geometry.field import RealF, DualReal, DualBatch, Tape, RevReal, rev_seed
from harness.adjoint_cases import DRAG_PROGRAM, drag_generated, drag_rollout, run_program
from std.math import isfinite
from physics.diffsim import rollout_ctrl, rollout_ctrl_adjoint, DiffState2
from harness.gradcheck import GradProblem, gradcheck, default_steps
from physics.adjoint import (
    rollout_generated, op, concat, program_is_linear, program_marks,
    marks_before, program_values, values_before, eval_program, adjoint_program, STEP_PROGRAM, STEP_IS_LINEAR, STEP_BITS,
    OP_ADD, OP_MUL, OP_MARK, OP_MULC, R_X, R_Y,
    OP_MOV, OP_SUB, OP_ADDC, OP_SELECT,
)


def _controls(n: Int, scale: Real) -> List[Real]:
    var u = List[Real](capacity=n)
    for k in range(n):
        u.append(scale * (Real(0.3) + Real(k % 5) * 0.11))
    return u^


struct Landing(GradProblem):
    """Final x (or y) of `rollout_ctrl` w.r.t. the controls; the gradient is
    the generated adjoint's; the schedule is diffsim's contact-step hash."""

    var burst: Int
    var dt: Real
    var n: Int
    var use_y: Bool

    def __init__(out self, n: Int, burst: Int, dt: Real, use_y: Bool):
        self.n = n
        self.burst = burst
        self.dt = dt
        self.use_y = use_y

    def dim(self) -> Int:
        return self.n

    def _run(self, x: List[Float64]) -> DiffState2[RealF]:
        var u = List[RealF]()
        for v in x:
            u.append(RealF(Real(v)))
        return rollout_ctrl[RealF](u, self.burst, self.dt)

    def value(self, x: List[Float64]) -> Float64:
        var s = self._run(x)
        return Float64(s.y.v) if self.use_y else Float64(s.x.v)

    def gradient(self, x: List[Float64], mut g: List[Float64]):
        var u = List[Real]()
        for v in x:
            u.append(Real(v))
        var gg = List[Real]()
        _ = rollout_generated(u, self.burst, self.dt, gg, R_Y if self.use_y else R_X)
        for k in range(self.n):
            g[k] = Float64(gg[k])

    def schedule(self, x: List[Float64]) -> UInt64:
        return self._run(x).schedule


def _drag(mut s: Suite):
    comptime NV = program_values(DRAG_PROGRAM)
    s.check(not program_is_linear(materialize[DRAG_PROGRAM]()), "the flight with drag has products")
    s.eqi(NV, 8, "of which it keeps 8 numbers a step: 2 squares and 3 products")
    var dt = Real(1.0) / 240
    var same = True
    var apart = 0.0
    var bounced = 0
    var worst = 0.0
    for fl in range(6):
        # x, y, vx, vy, k; the last one starts under the ground, the one
        # before it has no drag at all
        var start: Array[Real, 5] = [0, 1 + Real(fl) * 0.3, 3 - Real(fl) * 0.5, Real(fl) - 2, 0.004 * Real(fl)]
        if fl == 4:
            start[4] = 0
        if fl == 5:
            start[1] = -0.05
        var steps = 1 if fl == 0 else 300 * fl
        var g = Array[Real, 5](fill=0)
        var x = drag_generated(start, steps, dt, g)
        var t = Tape()
        var rs = List[RevReal]()
        for i in range(5):
            rs.append(rev_seed(t, start[i]))
        var r = drag_rollout(rs, steps, dt)
        var tg = t.grad(r.idx)
        same = same and isfinite(x)
        apart = max(apart, abs(Float64(r.v - x)) / (1e-3 + abs(Float64(x))))
        for i in range(5):
            same = same and isfinite(g[i])
            apart = max(apart, abs(Float64(tg[rs[i].idx] - g[i])) / (1e-3 + abs(Float64(g[i]))))
            # and forward mode, which shares nothing with either
            var ds = List[DualReal]()
            for j in range(5):
                ds.append(DualReal(start[j], Real(1) if j == i else Real(0)))
            var f = Float64(drag_rollout(ds, steps, dt).b)
            worst = max(worst, abs(f - Float64(g[i])) / (1e-3 + abs(f)))
        if g[1] != 0:
            bounced += 1
    s.check(same, "6 flights: values and gradients are finite")
    # The unrolled program rounds a product and a sum once where the machine
    # can; a tape's operations are apart, so there the two are only close.
    s.check(apart <= (1e-3 if FUSED_PRODUCTS else 0.0), "value and gradient equal to the tape's, bit for bit without fused products")
    s.check(bounced >= 3, "the ground is part of it: the height it starts at matters")
    s.check(worst < 2e-3, "and forward mode agrees")


comptime RREG = 7
comptime ROPS = 18


def _random_program(seed: Int) -> List[Int]:
    var x = UInt64(seed * 7919 + 13)
    var parts = List[List[Int]]()
    var marks = 0
    var r = List[Int]()
    for _ in range(ROPS):
        r.clear()
        for _ in range(4):
            x = x * 6364136223846793005 + 1442695040888963407
            r.append(Int(x >> 40))
        var code = r[0] % 8
        if code == OP_SELECT and marks == 0:
            code = OP_MARK
        if code == OP_MARK:
            marks += 1
        var b = r[3] % (3 if code == OP_MULC or code == OP_ADDC else RREG)
        parts.append(op(code, r[1] % RREG, r[2] % RREG, b))
    return concat(parts)


def _random_case[seed: Int](mut same: Bool, mut squares: Int, mut in_place: Int, mut values: Int, mut moved: Int):
    comptime P = _random_program(seed)
    var prog = materialize[P]()
    for i in range(ROPS):
        if prog[4 * i] == OP_MUL:
            squares += Int(prog[4 * i + 2] == prog[4 * i + 3])
            in_place += Int(prog[4 * i + 1] == prog[4 * i + 2] or prog[4 * i + 1] == prog[4 * i + 3])
    var c: Array[Real, 3] = [0.7, -0.4, 0.9]
    comptime STEPS = 1 + seed % 3
    var reg = Array[Real, RREG](fill=0)
    var t = Tape()
    var rr = List[RevReal]()
    for i in range(RREG):
        reg[i] = Real((i * 37 + seed * 11) % 19) / 19 - 0.5
        rr.append(rev_seed(t, reg[i]))
    var into = List[Int]()
    for i in range(RREG):
        into.append(rr[i].idx)
    var bits = List[Bool]()
    var vals = List[Real]()
    for _ in range(STEPS):
        eval_program[P, RREG, 3](reg, c, bits, vals)
        run_program(prog, [0.7, -0.4, 0.9], rr)
    comptime NV = program_values(P)
    comptime NB = program_marks(P)
    values += NV
    same = same and len(vals) == STEPS * NV and len(bits) == STEPS * NB
    for out in range(RREG):
        var adj = Array[Real, RREG](fill=0)
        adj[out] = 1
        for k in range(STEPS, 0, -1):
            adjoint_program[P, RREG, 3](adj, c, bits, k * NB, vals, k * NV)
        var g = t.grad(rr[out].idx)
        same = same and reg[out] == rr[out].v and isfinite(reg[out])
        for i in range(RREG):
            same = same and adj[i] == g[into[i]] and isfinite(adj[i])
            moved += Int(adj[i] != 0)


def _random(mut s: Suite):
    var same = True
    var squares = 0
    var in_place = 0
    var values = 0
    var moved = 0
    comptime for seed in range(24):
        var was = same
        _random_case[seed](same, squares, in_place, values, moved)
        if was and not same:
            print("  first program that differs: seed", seed)
    print("  24 random programs: squares", squares, " products written over an operand", in_place, " values a step", values, " derivatives not 0", moved, "of", 24 * RREG * RREG)
    s.check(same, "24 random programs, 1 to 3 steps, every output: the tape's value and gradient, bit for bit")
    s.check(squares > 0 and in_place > 0 and moved > 150, "with squares, products written over an operand, and gradients that are not 0")


def main() raises:
    var s = Suite("adjoint")

    comptime NOPS = len(STEP_PROGRAM) // 4
    print("  program: linear", STEP_IS_LINEAR, " bits/step", STEP_BITS,
          " ops", NOPS)
    s.check(STEP_IS_LINEAR, "the step program is linear in the registers")
    s.eqi(STEP_BITS, 1, "so its checkpoint is ONE bit per step")

    # ---- ORDINARY: generated == hand-written, bit for bit ----
    var burst = 20
    var dt = Real(1.0) / 120.0
    var u = _controls(6, 1.0)
    var gh = List[Real]()
    var gg = List[Real]()
    var xh = rollout_ctrl_adjoint(u, burst, dt, gh)
    var rg = rollout_generated(u, burst, dt, gg)
    print("  primal — hand", xh, " generated", rg[0])
    s.check(rg[0] == xh, "the generated primal is bit-identical to the hand one")
    var exact = True
    for k in range(len(u)):
        if gg[k] != gh[k]:
            exact = False
    s.check(exact, "and so is every gradient component")

    # ---- INTEGRATION: the primal really is diffsim's step ----
    var uf = List[RealF](capacity=len(u))
    for k in range(len(u)):
        uf.append(RealF(u[k]))
    var base = rollout_ctrl[RealF](uf, burst, dt)
    print("  vs diffsim primal — x", base.x.v, " y", base.y.v,
          " | generated x", rg[0], " y", rg[1])
    s.check(
        abs(Float64(base.x.v - rg[0])) < 1e-5,
        "the generated program reproduces diffsim's x",
    )
    s.check(
        abs(Float64(base.y.v - rg[1])) < 1e-5,
        "and its y -- which is what pins gravity, the spring and the damper",
    )

    # X gradient against central differences
    var u64 = List[Float64]()
    for k in range(len(u)):
        u64.append(Float64(u[k]))
    var rx = gradcheck(Landing(len(u), burst, dt, False), u64, default_steps())
    print("  x gradient vs central differences: best error", rx.best_error, "at h", rx.best_step)
    s.check(rx.passed(1e-3), "the x gradient matches central differences (gradcheck)")

    # The Y gradient is identically zero here, and that is a STRUCTURAL fact
    # rather than a coincidence: a control adds to vx, and y is driven only by
    # vy. Asserting it is worth doing -- an adjoint that leaked a coupling
    # between the two would show up as a non-zero entry -- but it must not be
    # mistaken for a check on gravity or the spring, which no gradient with
    # respect to these controls can reach. The primal y above is what does that.
    var gy = List[Real]()
    _ = rollout_generated(u, burst, dt, gy, R_Y)
    var worst_y = Real(0)
    for k in range(len(u)):
        worst_y = max(worst_y, abs(gy[k]))
    var ry = gradcheck(Landing(len(u), burst, dt, True), u64, default_steps())
    print("  largest |d(y)/du| — generated", worst_y, " gradcheck best error vs differences", ry.best_error)
    s.check(
        Float64(worst_y) == 0.0,
        "d(y)/du is exactly zero: the adjoint invents no coupling between the"
        " horizontal controls and the vertical state",
    )
    s.check(
        ry.passed(1e-3),
        "and central differences agree that there is none",
    )

    # forward-mode dual on the same problem, as a third opinion
    var ud = List[DualReal](capacity=len(u))
    for k in range(len(u)):
        ud.append(DualReal(u[k], Real(1) if k == 2 else Real(0)))
    var sd = rollout_ctrl[DualReal](ud, burst, dt)
    print("  forward dual d(x)/d(u[2]):", sd.x.b, " generated:", gg[2])
    s.check(
        abs(Float64(sd.x.b - gg[2])) < 1e-4,
        "and forward-mode duals agree with the generated reverse pass",
    )

    # ---- EXTREME ----
    var g0 = List[Real]()
    var e0 = List[Real]()
    var r0 = rollout_generated(e0, burst, dt, g0)
    s.eqi(len(g0), 0, "no controls yields an empty gradient")
    s.check(
        Float64(r0[0]) == 0.0,
        "and no horizontal motion, since only a control can start it",
    )

    var u1 = _controls(1, 1.0)
    var g1 = List[Real]()
    var gh1 = List[Real]()
    var r1 = rollout_generated(u1, burst, dt, g1)
    var xh1 = rollout_ctrl_adjoint(u1, burst, dt, gh1)
    s.check(g1[0] == gh1[0], "a single control matches the hand adjoint")
    s.check(r1[0] == xh1, "and so does its primal")

    var gb = List[Real]()
    var ghb = List[Real]()
    var rb = rollout_generated(u, 1, dt, gb)
    var xhb = rollout_ctrl_adjoint(u, 1, dt, ghb)
    var b_exact = True
    for k in range(len(u)):
        if gb[k] != ghb[k]:
            b_exact = False
    s.check(b_exact, "a burst of one still matches exactly")
    s.check(rb[0] == xhb, "primal too")

    # long enough that the ball is resting on the ground for most of it, so the
    # contact branch is taken on the majority of steps
    var ulong = _controls(20, 1.0)
    var gl = List[Real]()
    var ghl = List[Real]()
    var rl = rollout_generated(ulong, 40, dt, gl)
    _ = rollout_ctrl_adjoint(ulong, 40, dt, ghl)
    var l_exact = True
    for k in range(len(ulong)):
        if gl[k] != ghl[k]:
            l_exact = False
    print("  long rollout (800 steps) final y:", rl[1])
    s.check(l_exact, "800 steps with contact active still match exactly")
    s.check(
        Float64(rl[1]) < 0.05,
        "and the ball really is on the ground, so the branch was exercised",
    )

    var uz = List[Real](capacity=4)
    for _ in range(4):
        uz.append(0)
    var gz = List[Real]()
    var ghz = List[Real]()
    var rz = rollout_generated(uz, burst, dt, gz)
    _ = rollout_ctrl_adjoint(uz, burst, dt, ghz)
    s.check(
        Float64(rz[0]) == 0.0, "zero controls leave the ball on the y axis"
    )
    var z_exact = True
    for k in range(4):
        if gz[k] != ghz[k]:
            z_exact = False
    s.check(z_exact, "and the gradient is still exact there")
    s.check(Float64(gz[0]) > 0, "a control at rest still moves the landing point")

    # ---- EXTREME: the compile-time introspection itself ----
    var nonlin = List[List[Int]]()
    nonlin.append(op(OP_ADD, 4, 0, 1))
    nonlin.append(op(OP_MUL, 5, 4, 2))
    var np = concat(nonlin)
    s.check(
        not program_is_linear(np),
        "a variable-times-variable product makes a program non-linear",
    )
    s.check(STEP_IS_LINEAR, "and the step program is not that")

    var two = List[List[Int]]()
    two.append(op(OP_MARK, 0, 1, 0))
    two.append(op(OP_MULC, 4, 1, 0))
    two.append(op(OP_MARK, 0, 3, 0))
    two.append(op(OP_ADD, 5, 4, 3))
    var tp = concat(two)
    s.eqi(program_marks(tp), 2, "two marks are counted as two bits")
    s.eqi(marks_before(tp, 0), 0, "no marks precede the first instruction")
    s.eqi(marks_before(tp, 2), 1, "one precedes the third")
    s.eqi(
        marks_before(tp, 3), 2,
        "and two precede the fourth -- which is how a SELECT gets a fixed bit"
        " index instead of 'the most recent one'",
    )
    s.eqi(program_values(np), 2, "a product keeps two numbers")
    s.eqi(values_before(np, 1), 0, "none before it")
    s.eqi(program_values(tp), 0, "a linear program keeps none")

    # ---- PRODUCTS ----
    _drag(s)
    _random(s)

    s.finish()
