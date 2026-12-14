# tier: unit  (override: exercises the physics articulated-body code alone; numerics.dense (the shared dense solve) and collision (chain's ground contact) are its internal wiring, not a second package under test)
"""Exact inverse dynamics: tau = ID(q, qd, qdd).

The load-bearing check is the ROUND TRIP. Forward dynamics solves
qdd = H⁻¹(tau − C) with a dense mass matrix; inverse dynamics recovers tau by
a single O(n) Newton-Euler sweep with no matrix at all. They are different
code paths through different algebra, so tau → qdd → tau agreeing to float
precision is strong evidence both are right — much stronger than either
against a hand-computed case, which would only exercise one configuration.

Run over chains, a branching tree and a forest, because the backward sweep's
parent accumulation is where a topology bug hides: a serial chain has one
child per link and never exercises the "several children fold into one parent"
path at all.
"""

from std.math import sqrt
from harness.runner import Suite
from scheduler.rng import SplitMix64, Rng
from geometry.vec import Real, Vec3
from physics.chain import Chain, ChainLink

comptime G = Vec3(0, -9.8, 0, 0)


def _link(axis: Vec3, pivot: Vec3) -> ChainLink:
    """A unit-length rod: joint at its top, COM half a length below.

    `ChainLink` takes (axis, PIVOT, COM, ...) — passing the rod offset as the
    third argument silently makes it the centre of mass and leaves every pivot
    at zero, which collapses the whole chain onto one frame. That produced a
    degenerate single pendulum that still satisfied self-consistent checks."""
    return ChainLink.revolute(
        axis, pivot, Vec3(0, -0.5, 0, 0), 1.0, Vec3(1.0 / 12.0, 1e-6, 1.0 / 12.0, 0)
    )


def _serial(n: Int) -> Chain:
    var c = Chain()
    for _ in range(n):
        c.add_link(_link(Vec3(0, 0, 1, 0), Vec3(0, -1, 0, 0)))
    return c^


def _tree() raises -> Chain:
    """Y shape: two children under one parent — exercises the fold."""
    var c = Chain()
    var root = c.add_link_to(-1, _link(Vec3(0, 0, 1, 0), Vec3(0, -1, 0, 0)))
    _ = c.add_link_to(root, _link(Vec3(1, 0, 0, 0), Vec3(0, -1, 0, 0)))
    _ = c.add_link_to(root, _link(Vec3(0, 1, 0, 0), Vec3(0, -1, 0, 0)))
    return c^


def _forest() raises -> Chain:
    """Two independent roots in one Chain."""
    var c = Chain()
    var a = c.add_link_to(-1, _link(Vec3(0, 0, 1, 0), Vec3(0, -1, 0, 0)))
    _ = c.add_link_to(a, _link(Vec3(1, 0, 0, 0), Vec3(0, -1, 0, 0)))
    var b = c.add_link_to(-1, _link(Vec3(0, 1, 0, 0), Vec3(0, -1, 0, 0)))
    _ = c.add_link_to(b, _link(Vec3(0, 0, 1, 0), Vec3(0, -1, 0, 0)))
    return c^


def _roundtrip(mut c: Chain, mut rng: SplitMix64) raises -> Real:
    """Worst |tau − ID(FD(tau))| over random states and torques."""
    var n = len(c.links)
    var worst = Real(0)
    for _ in range(20):
        for i in range(n):
            c.q[i] = Real(rng.next_f32()) * 2 - 1
            c.qd[i] = Real(rng.next_f32()) * 2 - 1
        var tau = List[Real]()
        for _ in range(n):
            tau.append(Real(rng.next_f32()) * 4 - 2)
        var qdd = c.dynamics(tau, G)
        var tau2 = c.inverse_dynamics(qdd, G)
        for i in range(n):
            var e = abs(tau[i] - tau2[i])
            if e > worst:
                worst = e
    return worst


def _potential(c: Chain, g: Vec3) -> Float64:
    """V = -sum m g . c over the links (world COM from forward kinematics)."""
    var poses = c.fk()
    var v = Float64(0)
    for i in range(len(c.links)):
        var qt = poses[i].to_quat_translation()
        var com = qt[1] + qt[0].rotate(c.links[i].com)
        v -= Float64(c.links[i].mass) * (Float64(g[0]) * Float64(com[0]) + Float64(g[1]) * Float64(com[1]) + Float64(g[2]) * Float64(com[2]))
    return v


def _h_at(mut c: Chain, k: Int, d: Real) raises -> List[Real]:
    var q0 = c.q[k]
    c.q[k] = q0 + d
    var h = c.mass_matrix()
    c.q[k] = q0
    return h^


def _v_at(mut c: Chain, k: Int, d: Real, g: Vec3) -> Float64:
    var q0 = c.q[k]
    c.q[k] = q0 + d
    var v = _potential(c, g)
    c.q[k] = q0
    return v


def lagrange_tau(mut c: Chain, qdd: List[Real], g: Vec3, eps: Real) raises -> List[Float64]:
    """tau from the Euler-Lagrange equations with every derivative a central
    finite difference: tau = H qdd + (dH/dt) qd - 1/2 qd' (dH/dq) qd + dV/dq.

    It uses only `mass_matrix` (CRBA) and forward kinematics, so it shares no
    arithmetic with the Newton-Euler sweep of `inverse_dynamics`: the
    Coriolis, centrifugal and gravity terms come out of differentiating the
    energy, not out of a recursion."""
    var n = len(c.links)
    var h = c.mass_matrix()
    var dh = List[List[Float64]]()  # dH/dq_k, row-major
    var dv = List[Float64]()
    for k in range(n):
        var hp = _h_at(c, k, eps)
        var hm = _h_at(c, k, -eps)
        var row = List[Float64]()
        for e in range(n * n):
            row.append((Float64(hp[e]) - Float64(hm[e])) / (2 * Float64(eps)))
        dh.append(row^)
        dv.append((_v_at(c, k, eps, g) - _v_at(c, k, -eps, g)) / (2 * Float64(eps)))
    var tau = List[Float64]()
    for i in range(n):
        var t = dv[i]
        for j in range(n):
            t += Float64(h[i * n + j]) * Float64(qdd[j])
            for k in range(n):
                var qj = Float64(c.qd[j])
                var qk = Float64(c.qd[k])
                t += dh[k][i * n + j] * qk * qj  # (dH/dt) qd
                t -= 0.5 * dh[i][j * n + k] * qj * qk  # dT/dq_i
        tau.append(t)
    return tau^


def _fd_check(mut c: Chain, mut rng: SplitMix64) raises -> Float64:
    """Worst |ID - Lagrange FD| / (|tau| + 1) over random states."""
    var n = len(c.links)
    var worst = Float64(0)
    for _ in range(10):
        var qdd = List[Real]()
        for i in range(n):
            c.q[i] = Real(rng.next_f32()) * 2 - 1
            c.qd[i] = Real(rng.next_f32()) * 4 - 2
            qdd.append(Real(rng.next_f32()) * 4 - 2)
        var tid = c.inverse_dynamics(qdd, G)
        var tfd = lagrange_tau(c, qdd, G, 1e-2)
        for i in range(n):
            worst = max(worst, abs(Float64(tid[i]) - tfd[i]) / (abs(tfd[i]) + 1))
    return worst


def main() raises:
    var s = Suite("inverse_dynamics")
    var rng = SplitMix64.seeded(101)

    # 1. round trip on a serial chain
    var c2 = _serial(2)
    var w2 = _roundtrip(c2, rng)
    var c8 = _serial(8)
    var w8 = _roundtrip(c8, rng)
    print("  worst round-trip error: n=2", w2, " n=8", w8)
    s.check(w2 < 1e-3, "2-link chain: tau -> qdd -> tau round trips")
    s.check(w8 < 1e-2, "8-link chain: tau -> qdd -> tau round trips")

    # 2. branching tree and forest — the parent-fold path
    var t = _tree()
    var wt = _roundtrip(t, rng)
    var f = _forest()
    var wf = _roundtrip(f, rng)
    print("  worst round-trip error: tree", wt, " forest", wf)
    s.check(wt < 1e-3, "branching tree round trips")
    s.check(wf < 1e-3, "forest round trips")

    # 3. gravity compensation: at rest, ID(0) is the torque that HOLDS the
    #    pose, so applying it must produce zero acceleration.
    var g = _serial(3)
    g.q[0] = 0.4
    g.q[1] = -0.7
    g.q[2] = 0.2
    var zero_qdd = List[Real]()
    for _ in range(3):
        zero_qdd.append(0)
    var hold = g.inverse_dynamics(zero_qdd, G)
    var acc = g.dynamics(hold, G)
    var worst_hold = Real(0)
    for i in range(3):
        if abs(acc[i]) > worst_hold:
            worst_hold = abs(acc[i])
    print("  residual acceleration under holding torque:", worst_hold)
    s.check(worst_hold < 1e-3, "ID(qdd=0) is the torque that holds the pose")
    var nonzero = False
    for i in range(3):
        if abs(hold[i]) > 1e-3:
            nonzero = True
    s.check(nonzero, "the holding torque is not trivially zero")

    # 4. linearity in qdd: ID(a) - ID(0) must be linear, since H is
    #    configuration-dependent but NOT acceleration-dependent. A bug that
    #    leaked a velocity term into the qdd path would break this and pass
    #    the round trip.
    var lc = _serial(4)
    for i in range(4):
        lc.q[i] = Real(rng.next_f32()) - 0.5
        lc.qd[i] = Real(rng.next_f32()) - 0.5
    var z4 = List[Real]()
    var a4 = List[Real]()
    var two_a4 = List[Real]()
    for i in range(4):
        z4.append(0)
        var v = Real(i + 1) * 0.3
        a4.append(v)
        two_a4.append(2 * v)
    var t0 = lc.inverse_dynamics(z4, G)
    var t1 = lc.inverse_dynamics(a4, G)
    var t2 = lc.inverse_dynamics(two_a4, G)
    var worst_lin = Real(0)
    for i in range(4):
        # (ID(2a) - ID(0)) must equal 2*(ID(a) - ID(0))
        var e = abs((t2[i] - t0[i]) - 2 * (t1[i] - t0[i]))
        if e > worst_lin:
            worst_lin = e
    print("  worst linearity-in-qdd error:", worst_lin)
    s.check(worst_lin < 1e-3, "ID is affine in qdd (H is acceleration-free)")

    # 5. finite differences: the Euler-Lagrange torque with dH/dq and dV/dq
    #    by central differences (eps 1e-2) against the Newton-Euler sweep, on
    #    the serial chain, the tree and the forest. Worst relative error
    #    |ID - FD| / (|tau| + 1), not printed (FMA moves the digits):
    #    f32 x86-64 / skylake: 2-link 1.3e-4 / 6.5e-5, 8-link 5.1e-4 / 5.4e-4,
    #    tree 2.3e-4, forest 1.7e-4. f64 build: 3.7e-5 .. 1.6e-4 at eps 1e-2
    #    and 3.7e-9 .. 1.6e-8 at eps 1e-4 (falls as eps^2: truncation of the
    #    differences, not a model error). Scaling the 1/2 dT/dq term to 0.45
    #    fails all four (2.4e-2 .. 2.8e-1).
    var fd2 = _serial(2)
    var fd8 = _serial(8)
    var fdt = _tree()
    var fdf = _forest()
    var e2 = _fd_check(fd2, rng)
    var e8 = _fd_check(fd8, rng)
    var et = _fd_check(fdt, rng)
    var ef = _fd_check(fdf, rng)
    s.check(e2 < 1e-3, "2-link chain: ID matches the finite-difference Euler-Lagrange torque")
    s.check(e8 < 1e-3, "8-link chain: ID matches the finite-difference Euler-Lagrange torque")
    s.check(et < 1e-3, "branching tree: ID matches the finite-difference Euler-Lagrange torque")
    s.check(ef < 1e-3, "forest: ID matches the finite-difference Euler-Lagrange torque")

    s.finish()
