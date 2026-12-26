"""A program with products for the generated adjoint (`physics/adjoint.mojo`),
and the same computation over any coefficient, for `test_adjoint` and
`bench_diffsim` (ROADMAP 17.84).

A ball flies through air whose drag grows with the square of the speed times
the velocity, a = -k |v|^2 v, over ground that is a spring: with |v|^2 and k in
registers every step has six products. The gradient is the one of the landing
place with respect to where and how fast it starts and to k itself."""

from geometry.vec import Real
from geometry.field import SolverField
from physics.adjoint import (
    op, concat, eval_program, adjoint_program, program_marks, program_values,
    OP_MOV, OP_ADD, OP_SUB, OP_MULC, OP_ADDC, OP_MARK, OP_SELECT, OP_MUL,
)

comptime DRAG_NREG = 19  # x, y, vx, vy, k, then scratch
comptime DRAG_NCONST = 3  # dt, -g dt, -stiffness dt


def _drag_program() -> List[Int]:
    var p = List[List[Int]]()
    p.append(op(OP_MUL, 5, 2, 2))  # vx^2
    p.append(op(OP_MUL, 6, 3, 3))  # vy^2
    p.append(op(OP_ADD, 7, 5, 6))
    p.append(op(OP_MUL, 8, 4, 7))  # k |v|^2
    p.append(op(OP_MULC, 9, 8, 0))  # ... dt
    p.append(op(OP_MUL, 10, 9, 2))
    p.append(op(OP_MUL, 11, 9, 3))
    p.append(op(OP_SUB, 12, 2, 10))  # vx
    p.append(op(OP_SUB, 13, 3, 11))
    p.append(op(OP_ADDC, 14, 13, 1))  # vy after drag and gravity
    p.append(op(OP_MARK, 0, 1, 0))  # under the ground
    p.append(op(OP_MULC, 15, 1, 2))
    p.append(op(OP_ADD, 16, 14, 15))
    p.append(op(OP_SELECT, 3, 16, 14))
    p.append(op(OP_MOV, 2, 12, 0))
    p.append(op(OP_MULC, 17, 2, 0))
    p.append(op(OP_MULC, 18, 3, 0))
    p.append(op(OP_ADD, 0, 0, 17))
    p.append(op(OP_ADD, 1, 1, 18))
    return concat(p)


comptime DRAG_PROGRAM = _drag_program()


def drag_consts(dt: Real) -> Array[Real, DRAG_NCONST]:
    var c = Array[Real, DRAG_NCONST](fill=dt)
    c[1] = -9.8 * dt
    c[2] = -400 * dt
    return c^


def drag_generated(start: Array[Real, 5], steps: Int, dt: Real, mut grad: Array[Real, 5]) -> Real:
    """The landing place, and its gradient by the generated reverse pass."""
    var c = drag_consts(dt)
    var reg = Array[Real, DRAG_NREG](fill=0)
    for i in range(5):
        reg[i] = start[i]
    comptime NB = program_marks(DRAG_PROGRAM)
    comptime NV = program_values(DRAG_PROGRAM)
    var bits = List[Bool](capacity=steps * NB)
    var vals = List[Real](capacity=steps * NV)
    for _ in range(steps):
        eval_program[DRAG_PROGRAM, DRAG_NREG, DRAG_NCONST](reg, c, bits, vals)
    var x = reg[0]
    var adj = Array[Real, DRAG_NREG](fill=0)
    adj[0] = 1
    for k in range(steps, 0, -1):
        adjoint_program[DRAG_PROGRAM, DRAG_NREG, DRAG_NCONST](adj, c, bits, k * NB, vals, k * NV)
    for i in range(5):
        grad[i] = adj[i]
    return x


def run_program[F: SolverField](prog: List[Int], consts: List[Real], mut reg: List[F]):
    """What `eval_program` does, one instruction after another, over any
    coefficient. A copy is an addition of 0, so that a tape has a node for it
    and sums adjoints in the order the generated pass does."""
    var last = List[Bool]()
    for i in range(len(prog) // 4):
        var d = prog[4 * i + 1]
        var a = prog[4 * i + 2]
        var b = prog[4 * i + 3]
        var code = prog[4 * i]
        if code == OP_MOV:
            reg[d] = reg[a] + F.zero()
        elif code == OP_ADD:
            reg[d] = reg[a] + reg[b]
        elif code == OP_SUB:
            reg[d] = reg[a] - reg[b]
        elif code == OP_MULC:
            reg[d] = reg[a] * F.const(consts[b])
        elif code == OP_ADDC:
            reg[d] = reg[a] + F.const(consts[b])
        elif code == OP_MUL:
            reg[d] = reg[a] * reg[b]
        elif code == OP_MARK:
            last.append(reg[a].value() < 0)
        elif code == OP_SELECT:
            reg[d] = (reg[a] if last[len(last) - 1] else reg[b]) + F.zero()


def drag_rollout[F: SolverField](start: List[F], steps: Int, dt: Real) -> F:
    var c = drag_consts(dt)
    var cl = List[Real]()
    for i in range(DRAG_NCONST):
        cl.append(c[i])
    var reg = start.copy()
    while len(reg) < DRAG_NREG:
        reg.append(F.zero())
    var prog = materialize[DRAG_PROGRAM]()
    for _ in range(steps):
        run_program(prog, cl, reg)
    return reg[0]
