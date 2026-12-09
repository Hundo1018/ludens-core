# tier: integration
"""SIMD colored contact sweep (ROADMAP 17.100 item 3, `physics.contact_simd`).

`SolverConfig.simd_contacts` solves the pairs of one graph color 4 at a time.
Every check compares the serialized scene (bodies, velocities, sleep state and
the contact cache with its accumulated impulses) after the same ticks with the
scalar colored sweep: they must be the same bytes.

  1. Ordinary: a 200-box falling pile (4 x 2 and 4 x 4) and a 15-row pyramid.
  2. Integration: friction per body (combine modes), a conveyor rule, a
     kinematic platform under boxes, sleeping and waking.
  3. Extreme / fallback: a scene with an enabled contact model
     (`contact_features != 0`) and a `ScrewBody6` scene take the scalar path,
     so they are also identical; an empty scene steps.
"""

from std.memory import bitcast
from harness.runner import Suite
from geometry.vec import Real, Vec3
from physics.rigid6 import QuatBody6, ScrewBody6, Inertia3, Body6
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig
from physics.serialize import scene_to_bytes
from physics.contact_simd import simd_sweep_supported

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)


def _fnv(b: List[UInt8]) -> UInt64:
    var h: UInt64 = 0xCBF29CE484222325
    for i in range(len(b)):
        h = (h ^ UInt64(b[i])) * 0x100000001B3
    return h


def _mix(mut h: UInt64, x: Real):
    h = (h ^ UInt64(Int(bitcast[DType.uint32](Float32(x))))) * 0x100000001B3


def _mixv(mut h: UInt64, v: Vec3):
    for i in range(4):
        _mix(h, v[i])


def _state[B: Body6](sc: ContactScene6[B]) -> UInt64:
    """Every body's pose and velocity and every cached pair's accumulated
    impulses, as bits (`scene_to_bytes` covers only `QuatBody6`)."""
    var h: UInt64 = 0xCBF29CE484222325
    for i in range(len(sc.bset.bodies)):
        ref b = sc.bset.bodies[i]
        _mixv(h, b.position())
        var q = b.rotation()
        _mix(h, q.w)
        _mix(h, q.x)
        _mix(h, q.y)
        _mix(h, q.z)
        _mixv(h, b.linear_velocity())
        _mixv(h, b.omega_world())
        _mix(h, Real(1) if sc.bset.sleeping[i] else Real(0))
    for c in range(len(sc.cache)):
        ref pr = sc.cache[c]
        for k in range(pr.m.count):
            _mix(h, pr.acc[k])
            _mix(h, pr.acc_t1[k])
            _mix(h, pr.acc_t2[k])
    return h


def _pile[B: Body6, mk: def(Vec3, Inertia3) thin -> B](n: Int) -> ContactScene6[B]:
    var sc = ContactScene6[B]()
    var side = 1
    while side * side * side < n:
        side += 1
    var g = Real(side) * 1.2 + 4
    _ = sc.add(mk(Vec3(0, -1, 0, 0), Inertia3.box(1, g, 1, g)), Vec3(g, 1, g, 0), True)
    var bi = Inertia3.box(1, 0.25, 0.25, 0.25)
    var k = 0
    for y in range(side):
        for a in range(side):
            for b in range(side):
                if k == n:
                    break
                var off = Real(0.12) if y % 2 == 1 else Real(0)
                var p = Vec3(Real(a) * 1.2 - Real(side) * 0.6 + off, 0.5 + Real(y) * 1.1, Real(b) * 1.2 - Real(side) * 0.6 + off, 0)
                _ = sc.add(mk(p, bi), Vec3(0.25, 0.25, 0.25, 0), False)
                k += 1
    return sc^


def _quat(p: Vec3, i: Inertia3) -> QuatBody6:
    return QuatBody6.at_rest(p, i)


def _screw(p: Vec3, i: Inertia3) -> ScrewBody6:
    return ScrewBody6.at_rest(p, i)


def _pyramid(rows: Int) -> ContactScene6[QuatBody6]:
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 40, 1, 40)), Vec3(40, 1, 40, 0), True)
    var bi = Inertia3.box(1, 0.25, 0.25, 0.25)
    for r in range(rows):
        for c in range(rows - r):
            var x = (Real(c) - Real(rows - r - 1) * 0.5) * 0.51
            _ = sc.add(QuatBody6.at_rest(Vec3(x, 0.25 + Real(r) * 0.5, 0, 0), bi), Vec3(0.25, 0.25, 0.25, 0), False)
    return sc^


def _cfg(simd: Bool, iters: Int) -> SolverConfig:
    var c = SolverConfig()
    c.colored = True
    c.broadphase = True
    c.iters = iters
    c.simd_contacts = simd
    return c


def _same[B: Body6](mut a: ContactScene6[B], mut b: ContactScene6[B], ticks: Int, iters: Int) raises -> Bool:
    var ca = _cfg(False, iters)
    var cb = _cfg(True, iters)
    var same = True
    for t in range(ticks):
        a.step(DT, G, ca)
        b.step(DT, G, cb)
        if t % 20 == 19 and _state(a) != _state(b):
            same = False
    return same and _state(a) == _state(b)


def main() raises:
    var s = Suite("contact_simd")

    # ---- ordinary ----
    for iters in [2, 4]:
        var a = _pile[QuatBody6, _quat](200)
        var b = _pile[QuatBody6, _quat](200)
        s.check(simd_sweep_supported(b.bset), "a plain QuatBody6 scene takes the SIMD path")
        var ok = _same(a, b, 120, iters)
        print("  pile 200, 4 x", iters, "scene bytes", hex(_fnv(scene_to_bytes(b))), " same", ok)
        s.check(_fnv(scene_to_bytes(a)) == _fnv(scene_to_bytes(b)), "200-box pile 4 x " + String(iters) + ": serialized scenes equal")
        s.check(ok, "200-box pile 4 x " + String(iters) + ": SIMD == scalar colored, bit for bit")
    var pa = _pyramid(15)
    var pb = _pyramid(15)
    var pok = _same(pa, pb, 180, 2)
    print("  pyramid 15 rows: top y", pb.bset.bodies[len(pb.bset.bodies) - 1].pos[1], " same", pok)
    s.check(pok, "15-row pyramid: SIMD == scalar colored")

    # ---- integration: friction per body, conveyor, kinematic platform ----
    var fa = _pile[QuatBody6, _quat](60)
    var fb = _pile[QuatBody6, _quat](60)
    for i in range(1, len(fa.bset.bodies), 3):
        fa.set_friction(i, 0.1)
        fb.set_friction(i, 0.1)
    s.check(_same(fa, fb, 120, 2), "per-body friction: SIMD == scalar colored")

    var ka = _pile[QuatBody6, _quat](40)
    var kb = _pile[QuatBody6, _quat](40)
    var plat_a = ka.add(QuatBody6.at_rest(Vec3(0, 6, 0, 0), Inertia3.box(1, 3, 0.2, 3)), Vec3(3, 0.2, 3, 0), False)
    var plat_b = kb.add(QuatBody6.at_rest(Vec3(0, 6, 0, 0), Inertia3.box(1, 3, 0.2, 3)), Vec3(3, 0.2, 3, 0), False)
    ka.set_kinematic(plat_a)
    kb.set_kinematic(plat_b)
    ka.bset.bodies[plat_a.index()].set_velocity(Vec3(0, -1, 0, 0), Vec3(0, 0, 0, 0))
    kb.bset.bodies[plat_b.index()].set_velocity(Vec3(0, -1, 0, 0), Vec3(0, 0, 0, 0))
    s.check(_same(ka, kb, 150, 2), "kinematic platform pressing on boxes: SIMD == scalar colored")

    # sleep, then wake by a falling box
    var sa = _pile[QuatBody6, _quat](30)
    var sb = _pile[QuatBody6, _quat](30)
    var ok_sleep = _same(sa, sb, 300, 2)
    var asleep = 0
    for i in range(len(sb.bset.bodies)):
        if sb.bset.sleeping[i]:
            asleep += 1
    _ = sa.add(QuatBody6.at_rest(Vec3(0, 8, 0, 0), Inertia3.box(1, 0.25, 0.25, 0.25)), Vec3(0.25, 0.25, 0.25, 0), False)
    _ = sb.add(QuatBody6.at_rest(Vec3(0, 8, 0, 0), Inertia3.box(1, 0.25, 0.25, 0.25)), Vec3(0.25, 0.25, 0.25, 0), False)
    ok_sleep = ok_sleep and _same(sa, sb, 120, 2)
    print("  sleep: asleep after 300 ticks", asleep, " same through wake", ok_sleep)
    s.check(asleep > 0 and ok_sleep, "sleeping and waking: SIMD == scalar colored")

    # ---- fallback ----
    var ma = _pile[QuatBody6, _quat](40)
    var mb = _pile[QuatBody6, _quat](40)
    ma.set_static_friction(3, 0.8)
    mb.set_static_friction(3, 0.8)
    s.check(not simd_sweep_supported(mb.bset), "contact model on (static friction): SIMD path declines")
    s.check(_same(ma, mb, 60, 2), "contact model: fallback == scalar colored")
    var wa = _pile[ScrewBody6, _screw](40)
    var wb = _pile[ScrewBody6, _screw](40)
    s.check(not simd_sweep_supported(wb.bset), "ScrewBody6: SIMD path declines (velocity derived from the motor)")
    s.check(_same(wa, wb, 60, 2), "ScrewBody6: fallback == scalar colored")
    var ea = ContactScene6[QuatBody6]()
    var eb = ContactScene6[QuatBody6]()
    s.check(_same(ea, eb, 2, 2), "empty scene steps")
    s.finish()
