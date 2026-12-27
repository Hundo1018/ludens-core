# tier: integration
"""Tall stacks of touching boxes stand and fall asleep (#256).

A soft contact's stiffness follows one body's mass, not the load it carries,
so a tall column was an elastic one that buckled under its own weight: 2 x 2
columns of 16 boxes fell within 6 s."""
from harness.runner import Suite
from geometry.vec import Real, Vec3, length
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)


def _scene(nx: Int, ny: Int, gap: Real) -> ContactScene6[QuatBody6]:
    """`nx` x `nx` columns of `ny` 1 kg boxes on a 0.5 m grid."""
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 50, 0.5, 50)), Vec3(50, 0.5, 50, 0), True)
    var h = (0.5 - gap) / 2
    for k in range(nx * nx * ny):
        var at = Vec3(Real(k % nx) * 0.5, 0.25 + Real(k // (nx * nx)) * 0.5, Real((k // nx) % nx) * 0.5, 0)
        _ = sc.add(QuatBody6.at_rest(at, Inertia3.box(1, 0.25, 0.25, 0.25)), Vec3(h, 0.249, h, 0), False)
    return sc^


def _stands(mut s: Suite, name: String, nx: Int, ny: Int, gap: Real, cfg: SolverConfig):
    var sc = _scene(nx, ny, gap)
    var slept = -1
    for t in range(600):
        sc.step(DT, G, cfg)
        var awake = False
        for b in range(1, len(sc.bset.bodies)):
            awake = awake or not sc.bset.sleeping[b]
        if not awake:
            slept = t
            break
    var drift = Real(0)
    var sunk = Real(0)
    for b in range(1, len(sc.bset.bodies)):
        var k = b - 1
        var p = sc.bset.bodies[b].pos
        drift = max(drift, length(Vec3(p[0] - Real(k % nx) * 0.5, 0, p[2] - Real((k // nx) % nx) * 0.5, 0)))
        sunk = max(sunk, 0.25 + Real(k // (nx * nx)) * 0.5 - p[1])
    print("  ", name, ": all asleep at step", slept, "drift m", drift, "top lower by m", sunk)
    s.check(slept >= 0, name + ": asleep within 10 s")
    s.check(drift < 0.05, name + ": nothing moved 5 cm sideways")


def main() raises:
    var s = Suite("tall_stacks")
    var cfg = SolverConfig()
    _stands(s, "one column of 16", 1, 16, 0.002, cfg)
    _stands(s, "one column of 24", 1, 24, 0.002, cfg)
    _stands(s, "2 x 2 x 12", 2, 12, 0.002, cfg)
    _stands(s, "2 x 2 x 16", 2, 16, 0.002, cfg)
    _stands(s, "2 x 2 x 16 touching", 2, 16, 0, cfg)
    _stands(s, "2 x 2 x 16, 1 cm apart", 2, 16, 0.01, cfg)
    _stands(s, "4 x 4 x 16", 4, 16, 0.002, cfg)
    var fine = SolverConfig()
    fine.substeps = 8
    _stands(s, "2 x 2 x 24, 8 substeps", 2, 24, 0.002, fine)
    _stands(s, "one column of 32, 8 substeps", 1, 32, 0.002, fine)
    var col = SolverConfig()
    col.colored = True
    _stands(s, "2 x 2 x 16 coloured", 2, 16, 0.002, col)
    var par = SolverConfig()
    par.parallel = True
    _stands(s, "2 x 2 x 16 islands in parallel", 2, 16, 0.002, par)

    # what carries only itself hardly changes
    var off = SolverConfig()
    off.stiffen_loaded = False
    var a = _scene(3, 1, 0.1)
    var b = _scene(3, 1, 0.1)
    for k in range(1, 10):
        a.bset.bodies[k].vel = Vec3(1, 0, Real(k) * 0.1, 0)
        b.bset.bodies[k].vel = Vec3(1, 0, Real(k) * 0.1, 0)
    for _ in range(20):
        a.step(DT, Vec3(0, -9.8, 0, 0), cfg)
        b.step(DT, Vec3(0, -9.8, 0, 0), off)
    var far = Real(0)
    for k in range(1, 10):
        far = max(far, length(a.bset.bodies[k].pos - b.bset.bodies[k].pos))
    print("   boxes on the floor, with and without: at most m apart", far)
    s.check(far < 1e-3, "boxes that carry nothing slide as before")

    # a softness the game set is kept: a soft box under a load still sinks
    var soft = _scene(1, 3, 0.002)
    var plain = _scene(1, 3, 0.002)
    soft.set_contact_softness(1, 5, 1)
    for _ in range(300):
        soft.step(DT, G, cfg)
        plain.step(DT, G, cfg)
    var gave = plain.bset.bodies[3].pos[1] - soft.bset.bodies[3].pos[1]
    print("   a column on a 5 Hz box is lower by m", gave)
    s.check(gave > 0.01, "the game's own softness wins")
    s.finish()
