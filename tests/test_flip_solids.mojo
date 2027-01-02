# tier: integration
"""Rigid bodies in FLIP water (ROADMAP 17.97, `physics.flip_water.FlipWater[D].step_with`), solver alone, in 2-D and 3-D.

Written before the code: the limits are those of docs/design/17.97-hierarchy-levels.md, slice 11, items 2 to 6.
"""

from std.math import sqrt
from std.os import getenv
from geometry.trig import cos, sin
from harness.runner import Suite
from geometry.vec import Real, Vec3, dot, length
from numerics.box_poisson import BoxPoisson
from physics.flip_water import FlipWater, FluidBody, FluidSolids

comptime G: Real = 9.8


struct Shapes(FluidSolids, Movable):
    """Boxes (turned about z) and balls."""

    var c: List[Vec3]
    var half: List[Vec3]  # (radius, 0, 0) for a ball
    var turn: List[Real]
    var solid: Bool  # 3-D

    def __init__(out self, solid: Bool):
        self.solid = solid
        self.c = List[Vec3]()
        self.half = List[Vec3]()
        self.turn = List[Real]()

    def add(mut self, c: Vec3, half: Vec3, turn: Real = 0):
        self.c.append(c)  # z = 0 in 2-D
        self.half.append(half)
        self.turn.append(turn)

    def lo(self, k: Int) -> Vec3:
        var r = length(self.half[k])
        return self.c[k] - Vec3(r, r, r, 0)

    def hi(self, k: Int) -> Vec3:
        var r = length(self.half[k])
        return self.c[k] + Vec3(r, r, r, 0)

    def probe(self, k: Int, p: Vec3) -> Tuple[Real, Vec3]:
        var d = p - self.c[k]
        var h = self.half[k]
        if h[1] == 0:
            var l = length(d)
            return (l - h[0], d / l if l > 0 else Vec3(0, 1, 0, 0))
        var cs = cos(self.turn[k])
        var sn = sin(self.turn[k])
        var q = Vec3(cs * d[0] + sn * d[1], cs * d[1] - sn * d[0], d[2], 0)
        var out = Vec3(0)
        var inner = Real(-1e30)
        var axis = 0
        for a in range(3):
            var e = abs(q[a]) - h[a]
            if e > inner:
                inner = e
                axis = a
            if e > 0:
                out[a] = e if q[a] > 0 else -e
        var n: Vec3
        var dist: Real
        if inner > 0:
            dist = length(out)
            n = out / dist
        else:
            dist = inner
            n = Vec3(0)
            n[axis] = 1 if q[axis] > 0 else -1
        return (dist, Vec3(cs * n[0] - sn * n[1], sn * n[0] + cs * n[1], n[2], 0))


    def volume(self, k: Int) -> Real:
        var h = self.half[k]
        if h[1] == 0:
            return Real(3.14159265) * h[0] * h[0] * (4 * h[0] / 3 if self.solid else 1)
        return 4 * h[0] * h[1] * (2 * h[2] if self.solid else 1)

    def widths(self, k: Int) -> Vec3:
        var h = self.half[k]
        return Vec3(h[0], h[0], h[0], 0) * 2 if h[1] == 0 else h * 2


def tank[D: Int](nx: Int, ny: Int, nz: Int, dx: Real, level: Real) raises -> FlipWater[D]:
    var w = FlipWater[D](nx, ny, nz if D == 3 else 1, dx, G)
    w.fill_box(0, 0, 0, Real(nx) * dx, level, Real(nz) * dx)
    return w^


def clear_inside[D: Int](mut w: FlipWater[D], shapes: Shapes):
    """Drop the particles that start inside a shape."""
    var n = 0
    for q in range(w.count()):
        var inside = False
        for k in range(len(shapes.c)):
            inside = inside or shapes.probe(k, Vec3(w.px[q], w.py[q], w.pz[q], 0))[0] < 0
        if inside:
            continue
        w.px[n] = w.px[q]
        w.py[n] = w.py[q]
        w.pz[n] = w.pz[q]
        n += 1
    w.px.shrink(n)
    w.py.shrink(n)
    w.pz.shrink(n)
    w.pu.shrink(n)
    w.pv.shrink(n)
    w.pw.shrink(n)


def top_speed[D: Int](w: FlipWater[D]) -> Real:
    var m = Real(0)
    for q in range(w.count()):
        m = max(m, Real(sqrt(w.pu[q] * w.pu[q] + w.pv[q] * w.pv[q] + w.pw[q] * w.pw[q])))
    return m


def level_of[D: Int](w: FlipWater[D], x0: Real, x1: Real) -> Real:
    """Mean height of the highest particle per column in [x0, x1), plus half a particle spacing."""
    var cols = List[Real](length=w.nx * w.nz, fill=0)
    for q in range(w.count()):
        var c = min(Int(w.pz[q] / w.dx), w.nz - 1) * w.nx + Int(w.px[q] / w.dx)
        cols[c] = max(cols[c], w.py[q])
    var s = Real(0)
    var n = 0
    for k in range(w.nz):
        for i in range(w.nx):
            var x = (Real(i) + 0.5) * w.dx
            if x >= x0 and x < x1:
                s += cols[k * w.nx + i]
                n += 1
    return s / Real(n) + 0.25 * w.dx


def box_body[D: Int](c: Vec3, half: Vec3, density: Real) -> FluidBody:
    var m = density * (4 * half[0] * half[1] if D == 2 else 8 * half[0] * half[1] * half[2])
    var iz = 3 / (m * (half[0] * half[0] + half[1] * half[1]))
    if D == 2:
        return FluidBody(c, inv_mass=1 / m, iz=Vec3(0, 0, iz, 0))
    return FluidBody(
        c, inv_mass=1 / m, ix=Vec3(3 / (m * (half[1] * half[1] + half[2] * half[2])), 0, 0, 0),
        iy=Vec3(0, 3 / (m * (half[0] * half[0] + half[2] * half[2])), 0, 0), iz=Vec3(0, 0, iz, 0),
    )


def still[D: Int](mut s: Suite) raises:
    """Fixed bodies under still water: nothing moves, each feels rho g V."""
    var name = String(D) + "-D "
    var dx = Real(0.05)
    var z = Real(0.407) if D == 3 else Real(0)
    var shapes = Shapes(D == 3)
    shapes.add(Vec3(0.413, 0.367, z, 0), Vec3(0.15, 0.15, 0.15, 0))
    shapes.add(Vec3(1.012, 0.379, z, 0), Vec3(0.15, 0.15, 0.15, 0), 0.5)
    shapes.add(Vec3(1.587, 0.391, z, 0), Vec3(0.15, 0, 0, 0))
    var w = tank[D](40, 20, 16, dx, 0.8)
    clear_inside(w, shapes)
    var t = Real(0)
    var push = List[Vec3](length=3, fill=Vec3(0))
    var conv = True
    while t < 2:
        var bodies = List[FluidBody]()
        for k in range(3):
            bodies.append(FluidBody(shapes.c[k]))
        w.step_with(shapes, bodies, 0.01)
        conv = conv and w.last.converged
        t += 0.01
        for k in range(3):
            push[k] += bodies[k].impulse / 2
    var box = Real(0.09) if D == 2 else Real(0.027)
    var ball = Real(0.0706858) if D == 2 else Real(0.0141372)
    var vol = [box, box, ball]
    var worst = Real(0)
    for k in range(3):
        var want = 1000 * G * vol[k]
        print(name, "solid", k, " push / (rho g V)", push[k][1] / want, " sideways", push[k][0] / want, push[k][2] / want)
        worst = max(worst, length(push[k] - Vec3(0, want, 0, 0)) / want)
    var fast = top_speed(w)
    print(name, "still water with solids after 2 s: top speed", fast)
    s.check(conv, name + "every pressure solve converges")
    s.check(worst < 0.03, name + "box, turned box and ball feel rho g V within 3 %")
    s.check(fast < 0.02, name + "still water stays still round them (< 2 cm/s)")


def floats[D: Int](mut s: Suite) raises:
    """A box of each density let go at the surface."""
    var name = String(D) + "-D "
    var dx = Real(0.05)
    var half = Vec3(0.15, 0.15, 0.15, 0)
    var ratios = [Real(0.01), Real(0.1), Real(0.3), Real(0.5), Real(0.9)]
    var worst = Real(0)
    var wild = Real(0)
    for r in range(len(ratios)):
        var shapes = Shapes(D == 3)
        shapes.add(Vec3(0.41, 0.6, Real(0.41) if D == 3 else Real(0), 0), half)
        var w = tank[D](16, 20, 16, dx, 0.6)
        clear_inside(w, shapes)
        var body = List[FluidBody]()
        body.append(box_body[D](shapes.c[0], half, 1000 * ratios[r]))
        var t = Real(0)
        var y = Real(0)
        while t < 10:
            w.step_with(shapes, body, 1.0 / 60.0)
            t += 1.0 / 60.0
            wild = max(wild, length(body[0].vel))
            if t > 8:
                y += body[0].pos[1] / 120
            # keep the shape in the tank and upright: this measures the draught
            body[0].vel[0] = 0
            body[0].vel[2] = 0
            body[0].omega = Vec3(0)
        # where the surface ends up: the water plus what the box pushes aside
        var area = Real(0.64) if D == 3 else Real(0.8)
        var vol = Real(w.count()) * (dx / 2) ** D
        var under = ratios[r] * (Real(0.09) if D == 2 else Real(0.027))
        var level = (vol + under) / area
        var draught = level - (y - 0.15)
        print(name, "density", ratios[r], " draught", draught, " expected", 0.3 * ratios[r], " off by", (draught - 0.3 * ratios[r]) / dx, "cells")
        if ratios[r] > 0.05:  # 0.01 draws 0.06 cells: it only has to stay on the water
            worst = max(worst, abs(draught - 0.3 * ratios[r]) / dx)
        else:
            s.check(abs(draught) < dx, name + "a float of density 0.01 rests on the surface")
    print(name, "fastest float", wild)
    s.check(worst < 0.5, name + "floats sit at density ratio x height, within half a cell")
    s.check(wild < 3, name + "no float runs away, 0.01 included")


def level_above[D: Int](w: FlipWater[D], y0: Real) -> Real:
    """The level if all water above y0 (no solid up there) lay flat: the volume of its particles over the area."""
    var n = 0
    for q in range(w.count()):
        n += 1 if w.py[q] > y0 else 0
    var area = Real(w.nx) * w.dx * (Real(w.nz) * w.dx if D == 3 else Real(1))
    return y0 + Real(n) * (w.dx / 2) ** D / area


def displaced[D: Int](mut s: Suite) raises:
    """A box pushed under at 0.2 m/s lifts the water by V / A, and the level is still right 30 s later."""
    var name = String(D) + "-D "
    var dx = Real(0.05)
    var half = Vec3(0.2, 0.15, 0.2, 0)
    var shapes = Shapes(D == 3)
    shapes.add(Vec3(0.41, 0.76, Real(0.39) if D == 3 else Real(0), 0), half)
    var w = tank[D](16, 24, 16, dx, 0.6)
    var body = List[FluidBody]()
    body.append(FluidBody(shapes.c[0], vel=Vec3(0, -0.2, 0, 0)))
    var before = level_above(w, 0.5)
    var t = Real(0)
    var mid = Real(0)
    var end = Real(0)
    var n = 0
    var m = 0
    while t < 32:
        body[0].vel[1] = -0.2 if t < 2.3 else 0  # down to 0.30 m, its top 0.15 m under
        w.step_with(shapes, body, 1.0 / 60.0)
        t += 1.0 / 60.0
        if t > 4 and t <= 5:
            mid += level_above(w, 0.5)
            n += 1
        if t > 31:
            end += level_above(w, 0.5)
            m += 1
    mid /= Real(n)
    end /= Real(m)
    var rise = (Real(0.12) if D == 2 else Real(0.048)) / (Real(0.8) if D == 2 else Real(0.64))
    print(name, "level", before, " after 4 s +", mid - before, " after 31 s +", end - before, " V / A", rise)
    s.check(abs((mid - before) / rise - 1) < 0.1, name + "the level rises by V / A within 10 %")
    s.check(abs(end - before - rise) < 0.5 * dx, name + "and is within half a cell of it 30 s later")


def wall_push[D: Int](w: FlipWater[D], dt: Real) -> Real:
    """The x impulse of the side walls on the water in the last step."""
    var sum = Float64(0)
    for k in range(w.nz):
        for j in range(w.ny):
            sum += Float64(w.pressure(0, j, k)) - Float64(w.pressure(w.nx - 1, j, k))
    return Real(sum) * dt * w.density * (w.dx if D == 2 else w.dx * w.dx)


def even_exchange[D: Int](mut s: Suite) raises:
    """What a solid covers of a side face and what is open to the water add up to one, so a sideways push on the solid is
    exactly what the water loses. Sides on a grid plane, a hair off it, between planes, turned; boxes and balls."""
    var name = String(D) + "-D "
    var dx = Real(0.05)
    var worst = Real(0)
    var seen = 0
    for ball in range(2):
        for off in [Real(0), Real(1e-6), Real(-1e-6), Real(0.001), Real(-0.001), Real(0.0125), Real(0.03)]:
            for turned in range(3):
                var shapes = Shapes(D == 3)
                var c = Vec3(0.4 + off, 0.4 - off, 0.4 + off if D == 3 else Real(0), 0)
                shapes.add(c, Vec3(0.15, 0, 0, 0) if ball == 1 else Vec3(0.15, 0.15, 0.15, 0), Real(0.3) * Real(turned))
                var w = tank[D](16, 16, 16, dx, 0.7)
                var bodies = List[FluidBody]()
                bodies.append(FluidBody(c))
                var cut = w._cover(shapes, bodies)
                for e in cut.covers:
                    if e.axis != 1:
                        cut.open[e.axis][e.face] += e.s
                        seen += 1
                for a in range(D):
                    if a != 1:
                        for v in cut.open[a]:
                            worst = max(worst, abs(v - 1))
    print(name, "covered side faces", seen, " open + covered off by", worst)
    s.check(seen > 1000 and worst < 1e-5, name + "a side face is as closed to the water as it is covered by the solid")


def thrown[D: Int](mut s: Suite, fine: Int, limit: Real) raises:
    """A box thrown sideways at 2 m/s under water: what it loses, the water and the walls get. The grid's share is exact
    (`even_exchange`), and `FlipWater._owed` hands the particles what their weights miss of it: 3 to 19 % without."""
    var name = String(D) + "-D "
    var dx = Real(0.05) / Real(fine)
    var half = Vec3(0.15, 0.15, 0.15, 0)
    var shapes = Shapes(D == 3)
    shapes.add(Vec3(0.41, 0.37, Real(0.41) if D == 3 else Real(0), 0), half)
    var w = tank[D](32 * fine, 20 * fine, 16 * fine, dx, 0.7)
    clear_inside(w, shapes)
    var body = List[FluidBody]()
    body.append(box_body[D](shapes.c[0], half, 1000))
    body[0].vel = Vec3(2, 0, 0, 0)
    var mass = 1 / body[0].inv_mass
    var m = Real(1000) * (dx / 2) ** D
    var walls = Real(0)
    var worst = Real(0)
    var dt = Real(0.004) / Real(fine)
    for _ in range(100 * fine):
        w.step_with(shapes, body, dt)
        walls += wall_push(w, dt)
        var water = Real(0)
        for q in range(w.count()):
            water += w.pu[q] * m
        worst = max(worst, abs(water + mass * body[0].vel[0] - 2 * mass - walls) / (2 * mass))
    print(name, "box of", 6 * fine, "cells thrown: speed 2 ->", body[0].vel[0])
    s.check(body[0].vel[0] < 1.5 and body[0].vel[0] > 0, name + "the water slows a thrown box")
    s.check(worst < limit, name + "momentum of box + water - walls changes < " + String(Int(limit * 100 + 0.5)) + " %")


def toss[D: Int](off: Real, turn: Real, speed: Real, ratio: Real, dt: Real, ball: Bool, half: Real = 0.15) raises -> Real:
    """The worst momentum error of a body thrown under water, over 0.4 s or until it reaches the wall."""
    var dx = Real(0.05)
    var shapes = Shapes(D == 3)
    shapes.add(Vec3(0.41 + off, 0.37 - off, Real(0.41) + off if D == 3 else Real(0), 0), Vec3(half, 0, 0, 0) if ball else Vec3(half, half, half, 0), turn)
    var w = tank[D](32, 20, 16, dx, 0.7)
    clear_inside(w, shapes)
    var body = List[FluidBody]()
    body.append(box_body[D](shapes.c[0], Vec3(half, half, half, 0), 1000 * ratio))
    body[0].vel = Vec3(speed, 0, 0, 0)
    var mass = 1 / body[0].inv_mass
    var m = Real(1000) * (dx / 2) ** D
    var walls = Real(0)
    var worst = Real(0)
    for _ in range(Int(0.4 / dt)):
        if body[0].pos[0] + body[0].vel[0] * dt > 1.34:
            break
        w.step_with(shapes, body, dt)
        walls += wall_push(w, dt)
        var water = Real(0)
        for q in range(w.count()):
            water += w.pu[q] * m
        worst = max(worst, abs(water + mass * body[0].vel[0] - speed * mass - walls) / (speed * mass))
    return worst


def throws(mut s: Suite) raises:
    """Light and slow (the water it stirs outweighs it), heavy and fast, a tick of 1/60 s, turned, off the grid, round."""
    var worst = Real(0)
    for k in range(3):
        for ball in range(2):
            var off = 0.0083 * Real(k)
            var turn = 0.35 * Real(k)
            worst = max(worst, toss[2](off, turn, 0.5, 0.3, 0.004, ball == 1))
            worst = max(worst, toss[2](off, turn, 0.5, 0.3, 1.0 / 60, ball == 1))
            worst = max(worst, toss[2](off, turn, 8, 3, 0.004, ball == 1))
            worst = max(worst, toss[2](off, turn, 2, 1, 1.0 / 60, ball == 1))
    worst = max(worst, toss[3](0.01, 0.4, 0.5, 0.3, 1.0 / 60, False))
    worst = max(worst, toss[3](0.01, 0.4, 2, 1, 1.0 / 60, True))
    s.check(worst < 0.01, "26 throws from 0.5 to 8 m/s, 0.3 to 3 times the water's density: momentum kept within 1 %")


def small_throws(mut s: Suite) raises:
    """The same with boxes and balls of 0.8 and 2 cells, which are covered by volume."""
    var worst = Real(0)
    var all = String()
    for half in [Real(0.02), Real(0.05)]:
        for ball in range(2):
            for k in range(2):
                var off = 0.0083 * Real(k)
                for e in [
                    toss[2](off, 0.35 * Real(k), 0.5, 0.3, 1.0 / 60, ball == 1, half),
                    toss[2](off, 0.35 * Real(k), 2, 3, 1.0 / 60, ball == 1, half),
                    toss[3](off, 0.35 * Real(k), 2, 0.3, 1.0 / 60, ball == 1, half),
                ]:
                    worst = max(worst, e)
                    all += " " + String(round(e, 3))
    print("momentum error of small throws:" + all)
    s.check(worst < 0.03, "24 throws of bodies of 0.8 and 2 cells: momentum kept within 3 %")


def let_go[D: Int](mut s: Suite) raises:
    """A light ball held in still water and let go: in theory (Lamb, the water round it moves with 1 / (D - 1) of what it
    displaces) it starts up with g (1 - r) / (r + 1 / (D - 1)), r its density over the water's. At 8 places in a cell."""
    var name = String(D) + "-D "
    var low = Real(1e9)
    var high = Real(0)
    var dx = Real(0.1)
    for cells in [Real(0.6), Real(1), Real(1.5), Real(2)]:
        for ratio in [Real(0.001), Real(0.3)]:
            var theory = G * (1 - ratio) / (ratio + 1 / Real(D - 1))
            for k in range(8):
                var c = Vec3(0.8 + 0.1 * Real(k) / 8, 0.7 + 0.1 * Real(k * 3 % 8) / 8, 0.8 + 0.1 * Real(k * 5 % 8) / 8 if D == 3 else Real(0), 0)
                var shapes = Shapes(D == 3)
                shapes.add(c, Vec3(cells * dx / 2, 0, 0, 0))
                var w = tank[D](16, 16, 16, dx, 1.4)
                clear_inside(w, shapes)
                var held = List[FluidBody]()
                held.append(FluidBody(c))
                for _ in range(3):
                    w.step_with(shapes, held, 1.0 / 60)
                var m = 1000 * ratio * shapes.volume(0)
                var inertia = m * (cells * dx / 2) ** 2 * Real(0.4 if D == 3 else 0.5)
                var turn = 1 / inertia
                var flat = turn if D == 3 else Real(0)
                var body = List[FluidBody]()
                body.append(FluidBody(c, inv_mass=1 / m, ix=Vec3(flat, 0, 0, 0), iy=Vec3(0, flat, 0, 0), iz=Vec3(0, 0, turn, 0)))
                w.step_with(shapes, body, 1.0 / 60)
                var got = body[0].vel[1] * 60 / theory
                low = min(low, got)
                high = max(high, got)
    print(name, "small ball let go under water: its first acceleration over the theory's, from", round(low, 2), "to", round(high, 2))
    s.check(low > 0.5 and high < 1.3, name + "a ball of 0.6 to 2 cells starts up as fast as in theory, within 50 %")


def dam_break[D: Int](mut s: Suite) raises:
    """A dam break carries a crate off."""
    var name = String(D) + "-D "
    var dx = Real(0.05)
    var dam = tank[D](48, 20, 8, dx, 0)
    dam.fill_box(0, 0, 0, 0.6, 0.8, 0.4)
    var crate = Shapes(D == 3)
    crate.add(Vec3(1.21, 0.16, Real(0.2) if D == 3 else Real(0), 0), Vec3(0.15, 0.15, 0.12, 0))
    var b2 = List[FluidBody]()
    b2.append(box_body[D](crate.c[0], crate.half[0], 400))
    var t = Real(0)
    var inside = True
    while t < 0.8:
        dam.step_with(crate, b2, 0.005)
        t += 0.005
        if b2[0].pos[1] < 0.15:  # a floor
            b2[0].pos[1] = 0.15
            b2[0].vel[1] = max(b2[0].vel[1], 0)
        if b2[0].pos[0] > 2.25:  # and the far wall
            b2[0].pos[0] = 2.25
            b2[0].vel[0] = min(b2[0].vel[0], 0)
        b2[0].omega = Vec3(0)
    for q in range(dam.count()):
        var at = b2[0].to_shape(Vec3(dam.px[q], dam.py[q], dam.pz[q], 0))
        inside = inside and crate.probe(0, at)[0] > -0.5 * dx
    print(name, "dam break: crate moved", b2[0].pos[0] - 1.21, "m, now", b2[0].vel[0], "m/s")
    s.check(b2[0].pos[0] > 1.4 and inside, name + "a dam break carries a crate off, no particle left inside it")


def paddle[D: Int](mut s: Suite) raises:
    """A plate two cells thick moving at 1 m/s piles the water up in front of it."""
    var name = String(D) + "-D "
    var dx = Real(0.05)
    var shapes = Shapes(D == 3)
    shapes.add(Vec3(0.3, 0.4, Real(0.2) if D == 3 else Real(0), 0), Vec3(0.05, 0.6, 0.3, 0))
    var w = tank[D](48, 20, 8, dx, 0.5)
    clear_inside(w, shapes)
    var body = List[FluidBody]()
    body.append(FluidBody(shapes.c[0], vel=Vec3(1, 0, 0, 0)))
    for _ in range(100):
        w.step_with(shapes, body, 0.005)
    var front = level_of(w, 0.9, 1.05)
    var back = level_of(w, 0.5, 0.7)
    print(name, "paddle: water in front", front, " behind", back, " far ahead", level_of(w, 2.2, 2.4))
    s.check(front > 0.6 and back < 0.45, name + "a moving plate piles water up in front and leaves less behind")


def extreme[D: Int](mut s: Suite) raises:
    var name = String(D) + "-D "
    var dx = Real(0.05)
    var z = Real(0.4) if D == 3 else Real(0)
    var ok = True
    # 20 m/s into the surface; half outside the tank; bigger than the tank; an empty tank; density 0.001 under water
    for what in range(5):
        var shapes = Shapes(D == 3)
        var half = Vec3(0.15, 0.15, 0.15, 0)
        var c = Vec3(0.4, 0.8, z, 0)
        if what == 1:
            c = Vec3(0.8, 0.3, z, 0)
        elif what == 2:
            half = Vec3(2, 2, 2, 0)
        elif what == 4:
            c = Vec3(0.4, 0.25, z, 0)
        shapes.add(c, half, 0.3)
        var w = tank[D](16, 16, 16, dx, Real(0.5) if what != 3 else Real(0))
        var body = List[FluidBody]()
        body.append(box_body[D](c, half, Real(1) if what == 4 else Real(500)))
        if what == 0:
            body[0].vel = Vec3(0, -20, 0, 0)
        for _ in range(60):
            w.step_with(shapes, body, 0.004)
            var v = length(body[0].vel) + length(body[0].omega) + top_speed(w)
            ok = ok and v < 200  # False for NaN too
        for q in range(w.count()):
            ok = ok and w.px[q] > 0 and w.px[q] < 0.8 and w.py[q] > 0 and w.py[q] < 0.8
        print(name, "extreme", what, " body", body[0].vel[0], body[0].vel[1], " water top speed", top_speed(w))
    s.check(ok, name + "fast entry, half outside, filling the tank, no water, density 0.001: all finite, water in the tank")


def shut_in(mut s: Suite) raises:
    """A row of 40 cells with air at its end, two cells and one cell shut in by solids, all with more in them than fits:
    without `balance` there is no solution, and the row's part of it is lost too."""
    var op = BoxPoisson[2](43, 1, 1)
    for i in range(42):
        if i == 39 or i == 41:
            continue
        op.grids[0].w[1][op.slot(i, 0, 0)] = 1
        op.grids[0].w[0][op.slot(i + 1, 0, 0)] = 1
    op.grids[0].leak[op.slot(39, 0, 0)] = 1
    for i in range(43):
        op.rhs[op.slot(i, 0, 0)] = 0.05 if i == 40 else 0.25
    op.balance()
    op.finish()
    var r = op.solve(1e-5, 200)
    # the row: x falls by 0.25 more in every cell towards the air
    var worst = Real(0)
    for q in range(40):
        worst = max(worst, abs(op.x[op.slot(q, 0, 0)] - 0.25 * Real(40 * 41 - q * (q + 1)) / 2))
    var alone = op.slot(42, 0, 0)
    s.check(r.converged and worst < 0.01, "water shut in by solids does not keep the rest of it from spreading")
    s.check(
        abs(op.x[op.slot(41, 0, 0)] - op.x[op.slot(40, 0, 0)] - 0.1) < 1e-4 and op.x[alone] == 0 and op.rhs[alone] == 0,
        "it evens out inside its pocket, and a lone cell stays",
    )


def main() raises:
    var s = Suite("flip_solids")
    var only = Int(getenv("PART", "-1"))
    if only < 0 or only == 0:
        still[2](s)
        still[3](s)
        extreme[2](s)
        extreme[3](s)
    if only < 0 or only == 1:
        floats[2](s)
        floats[3](s)
    if only < 0 or only == 2:
        displaced[2](s)
        displaced[3](s)
    if only < 0 or only == 3:
        even_exchange[2](s)
        even_exchange[3](s)
        thrown[2](s, 1, 0.01)
        thrown[2](s, 2, 0.01)
        thrown[3](s, 1, 0.01)
        throws(s)
        small_throws(s)
        let_go[2](s)
        let_go[3](s)
        dam_break[2](s)
        dam_break[3](s)
        paddle[2](s)
        paddle[3](s)
    shut_in(s)
    s.finish()
