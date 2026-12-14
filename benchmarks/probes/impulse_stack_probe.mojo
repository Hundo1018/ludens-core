"""Legacy impulse step on box stacks of 1..10 (core issue #248).

Each stack: 0.5 m boxes of 2 kg, 2 cm gaps, dt = 1/60, 1000 steps of
`ContactScene6.step(dt, g, iters)` with iters 8 and 32. Prints the largest
height error and the first step any box is more than 10 cm off its stacked
height (-1: never).

Run: `pixi run mojo run --target-cpu x86-64 -I build benchmarks/probes/impulse_stack_probe.mojo`.
"""

from geometry.vec import Real, Vec3
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)


def main() raises:
    for n in [1, 2, 3, 4, 5, 6, 8, 10]:
        for it in [8, 32]:
            var sc = ContactScene6[QuatBody6]()
            _ = sc.add(QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 10, 1, 10)), Vec3(10, 1, 10, 0), True)
            for i in range(n):
                _ = sc.add(QuatBody6.at_rest(Vec3(0, 0.3 + 0.52 * Real(i), 0, 0), Inertia3.box(2, 0.25, 0.25, 0.25)), Vec3(0.25, 0.25, 0.25, 0), False)
            var first_bad = -1
            for t in range(1000):
                sc.step(DT, G, it)
                if first_bad < 0:
                    for i in range(n):
                        var p = sc.bset.bodies[i + 1].position()
                        if abs(Float64(p[1]) - (0.25 + 0.5 * Float64(i))) > 0.1:
                            first_bad = t
                            break
            var herr = Float64(0)
            for i in range(n):
                herr = max(herr, abs(Float64(sc.bset.bodies[i + 1].position()[1]) - (0.25 + 0.5 * Float64(i))))
            print("boxes", n, "iters", it, "height err after 1000", herr, "first step off by >10cm", first_bad)
