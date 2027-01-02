# tier: integration
"""Why the particle level set of `test_levelset_particles` neither keeps its volume nor converges (ROADMAP 17.60, #94).

That test sets a vortex on a disk of water and lets the water solver run: a disk that turns freely with p = 0 on its
surface. The pressure that holds it together falls towards the centre (p < 0 inside), so at the surface it grows
outwards: the liquid is pushed towards the air, which is Taylor's unstable case (Taylor 1950). A wave of wave number k
grows as exp(t sqrt(k a)), a the acceleration, so a finer grid has faster growing waves and the answer after 1 s depends
on rounding, step and grid. Ebin (1987) proved for this very case, a rigidly turning 2-D disk, that the flow does not
depend continuously on its start: there is nothing for a scheme to converge to.

`held` is the usual test of a level set (Enright et al. 2002, section 5): the same vortex, given at every step, only
carries phi. The disk is then only turned, and its volume must stay.

  held       with particles the volume, sampled 4 x 4 per cell, stays within 3 % at 32^2 and 64^2 cells; without them
             more than half of it is lost
  cause      a difference of 1e-4 dx in the first phi shrinks when the vortex is held, and grows more than tenfold in the
             water solver at 64^2 cells, where the pressure is negative
  2-D, 3-D   held, the middle plane of the extruded 3-D disk has the 2-D disk's cells (the free runs of
             `test_levelset_particles3` have 40 and 48; 1e-2 dx in the first phi moves the 2-D 48 to 40 .. 45)

The numbers of the free runs are not printed: they differ between CPUs.
"""
from harness.runner import Suite
from geometry.vec import Real
from std.math import sqrt
from geometry.trig import cos, sin
from physics.mac_levelset import LevelSetWater2
from physics.mac_levelset3 import LevelSetWater3
from physics.mac_levelset_particles import LevelSetParticles
from physics.mac_levelset_particles3 import LevelSetParticles3

comptime PI: Real = 3.141592653589793


def vortex(mut ls: LevelSetWater2):
    """The stream function 0.6 sin^2(pi x) sin^2(pi y), as velocities on the faces."""
    var n = ls.n
    var k = Real(1.2) * PI
    for j in range(n):
        for i in range(n + 1):
            var x = PI * Real(i) * ls.dx
            var y = PI * (Real(j) + 0.5) * ls.dx
            ls.u[j * (n + 1) + i] = k * sin(x) * sin(x) * sin(y) * cos(y)
    for j in range(n + 1):
        for i in range(n):
            var x = PI * (Real(i) + 0.5) * ls.dx
            var y = PI * Real(j) * ls.dx
            ls.v[j * n + i] = -k * sin(x) * cos(x) * sin(y) * sin(y)


def disk(n: Int, eps: Real = 0) raises -> LevelSetWater2:
    """A disk of radius 0.15 m in the middle, phi off by up to eps dx in a fixed pattern."""
    var ls = LevelSetWater2(n, Real(1) / Real(n), 0)
    for j in range(n):
        for i in range(n):
            var x = (Real(i) + 0.5) * ls.dx - 0.5
            var y = (Real(j) + 0.5) * ls.dx - 0.5
            ls.phi[j * n + i] = sqrt(x * x + y * y) - 0.15 + eps * ls.dx * (Real((j * 104729 + i * 7919) % 101) / 50 - 1)
    vortex(ls)
    return ls^


def area(ls: LevelSetWater2) -> Real:
    """The liquid's area, phi sampled 4 x 4 per cell."""
    var h = ls.dx / 4
    var c = 0
    for j in range(4 * ls.n):
        for i in range(4 * ls.n):
            c += Int(ls._sample(ls.phi, ls.n, ls.n, 1, (Real(i) + 0.5) * h, (Real(j) + 0.5) * h, 0, 0.5, 0.5, 0) < 0)
    return Real(c) * h * h


def held(n: Int, particles: Bool) raises -> Real:
    """The area after 1 s of the held vortex, over the first one."""
    var ls = disk(n)
    var a0 = area(ls)
    var parts = LevelSetParticles(ls.dx)
    if particles:
        parts.seed(ls, 3)
    var steps = 240 * n // 32
    var dt = Real(1) / Real(steps)
    for s in range(steps):
        ls._advect(dt)
        vortex(ls)
        if s % 5 == 4:
            ls._redistance()
        if particles:
            parts.advect(ls, dt)
            _ = parts.correct(ls)
    return area(ls) / a0


def growth(free: Bool, mut lowest: Real) raises -> Real:
    """How much a difference of 1e-4 dx in the first phi has grown near the surface after 0.6 s at 64^2 cells."""
    var a = disk(64)
    var b = disk(64, 1e-4)
    var dt = Real(1) / 480
    for s in range(288):
        if free:
            a.step(dt)
            b.step(dt)
            for q in a.p:
                lowest = min(lowest, q)
        else:
            a._advect(dt)
            b._advect(dt)
            vortex(a)
            vortex(b)
            if s % 5 == 4:
                a._redistance()
                b._redistance()
    var most = Real(0)
    for c in range(len(a.phi)):
        if abs(a.phi[c]) < 2 * a.dx:
            most = max(most, abs(a.phi[c] - b.phi[c]))
    return most / (1e-4 * a.dx)


def hold(mut a: LevelSetWater2, mut b: LevelSetWater3):
    """The vortex on both grids."""
    vortex(a)
    for k in range(b.n):
        for q in range(len(a.u)):
            b.u[k * len(a.u) + q] = a.u[q]
        for q in range(len(a.v)):
            b.v[k * len(a.v) + q] = a.v[q]


def planes(n: Int, mut cells3: Int) raises -> Int:
    """Liquid cells after 1 s of the held vortex: returns the 2-D disk's, and sets those of the 3-D middle plane."""
    var a = disk(n)
    var b = LevelSetWater3(n, a.dx, 0)
    for k in range(n):
        for c in range(n * n):
            b.phi[k * n * n + c] = a.phi[c]
    var pa = LevelSetParticles(a.dx)
    var pb = LevelSetParticles3(a.dx)
    pa.seed(a, 3)
    pb.seed(b, 3)
    var steps = 180 * n // 24
    var dt = Real(1) / Real(steps)
    hold(a, b)
    for s in range(steps):
        a._advect(dt)
        b._advect(dt)
        hold(a, b)
        if s % 5 == 4:
            a._redistance()
            b._redistance()
        pa.advect(a, dt)
        pb.advect(b, dt)
        _ = pa.correct(a)
        _ = pb.correct(b)
    var cells2 = 0
    for c in range(n * n):
        cells2 += Int(a.phi[c] < 0)
        cells3 += Int(b.phi[(n // 2) * n * n + c] < 0)
    return cells2


def main() raises:
    var s = Suite("levelset_vortex")
    var p32 = held(32, True)
    var p64 = held(64, True)
    var bare = held(64, False)
    print("  held vortex, area after 1 s over the first: particles 32^2", p32, " 64^2", p64, "| no particles 64^2", bare)
    s.check(abs(p32 - 1) < 0.03 and abs(p64 - 1) < 0.03, "particles keep the area within 3 %")
    s.check(bare < 0.5, "without them more than half is lost")
    var lowest = Real(0)
    var calm = growth(False, lowest)
    var wild = growth(True, lowest)
    s.check(calm < 1, "held: a small difference shrinks")
    s.check(wild > 10 and lowest < -0.5, "a free disk: it grows more than tenfold, under negative pressure")
    var c3 = 0
    var c2 = planes(24, c3)
    print("  held, liquid cells at 24^2: 2-D", c2, " 3-D middle plane", c3)
    s.check(abs(c2 - c3) <= 1, "2-D and the middle plane of 3-D agree")
    s.finish()
