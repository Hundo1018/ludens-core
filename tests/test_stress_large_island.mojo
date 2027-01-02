# tier: stress
"""One island of 10,000 boxes (ROADMAP 17.19, extreme row).

A 25 x 25 x 16 block of 1 kg boxes, 0.5 m each, with the default settings.
On 2026-12-14 the block 2 mm apart crept for 5 s, reached 6.9 m/s and did not
fall asleep. Without `stiffen_loaded` (#256) its top now sinks 10 cm.

  touching    boxes side by side without a gap
  2 mm apart  then a 50 kg box at 10 m/s hits an upper corner of the pile
              that sleeps: it must wake, stay finite, stay above the floor and gain no energy

A tick takes about 1 s while the pile is awake, so this runs at night only.
"""
from harness.runner import Suite
from std.math import isfinite
from geometry.vec import Real, Vec3, length
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig

comptime NX = 25
comptime NY = 16
comptime N = NX * NX * NY
comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)


def _home(k: Int) -> Vec3:
    return Vec3(Real(k % NX) * 0.5, 0.25 + Real(k // (NX * NX)) * 0.5, Real((k // NX) % NX) * 0.5, 0)


def _pile(gap: Real) -> ContactScene6[QuatBody6]:
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 50, 0.5, 50)), Vec3(50, 0.5, 50, 0), True)
    var h = (0.5 - gap) / 2
    for k in range(N):
        _ = sc.add(QuatBody6.at_rest(_home(k), Inertia3.box(1, 0.25, 0.25, 0.25)), Vec3(h, 0.249, h, 0), False)
    return sc^


def _energy(sc: ContactScene6[QuatBody6]) -> Float64:
    """Kinetic energy plus m g y of every moving body, in J."""
    var e = Float64(0)
    for b in range(1, len(sc.bset.bodies)):
        ref o = sc.bset.bodies[b]
        e += Float64(o.kinetic_energy()) + Float64(o.inertia.mass) * 9.8 * Float64(o.pos[1])
    return e


def _settle(mut s: Suite, name: String, mut sc: ContactScene6[QuatBody6], cfg: SolverConfig, limit: Int):
    var slept = -1
    var one = True
    for t in range(limit):
        sc.step(DT, G, cfg)
        one = one and sc.island_count() == 1
        var awake = 0
        for b in range(1, N + 1):
            awake += 0 if sc.bset.sleeping[b] else 1
        if awake == 0:
            slept = t
            break
    var drift = Real(0)
    var sunk = Real(0)
    for k in range(N):
        var d = sc.bset.bodies[k + 1].pos - _home(k)
        drift = max(drift, length(Vec3(d[0], 0, d[2], 0)))
        sunk = max(sunk, -d[1])
    print("  ", name, ": all asleep at step", slept, "drift m", drift, "top lower by m", sunk)
    s.check(one, name + ": one island on every step")
    s.check(slept >= 0, name + ": all 10,000 asleep in time")
    s.check(drift < 0.05, name + ": nothing moved 5 cm sideways")
    # the boxes start 2 mm above each other, so the top layer falls 3.2 cm; without `stiffen_loaded` it is 10 cm
    s.check(sunk < 0.07, name + ": the top is at most 7 cm lower")


def main() raises:
    var s = Suite("stress_large_island")
    var cfg = SolverConfig()
    cfg.broadphase = True

    var near = _pile(0.002)
    _settle(s, "2 mm apart", near, cfg, 200)
    var top = Real(NY) * 0.5
    var shot = QuatBody6.at_rest(Vec3(-1.5, top - 0.5, 0.5, 0), Inertia3.box(50, 0.4, 0.4, 0.4))
    shot.vel = Vec3(10, 0, 0, 0)
    _ = near.add(shot^, Vec3(0.4, 0.4, 0.4, 0), False)
    var e0 = _energy(near)
    var gain = Float64(-1e9)
    var woke = 0
    var fine = True
    var low = Real(1)
    for _ in range(45):
        near.step(DT, G, cfg)
        for b in range(1, N + 1):
            var p = near.bset.bodies[b].pos
            fine = fine and isfinite(p[0]) and isfinite(p[1]) and isfinite(p[2])
            low = min(low, p[1])
        var awake = 0
        for b in range(1, N + 1):
            awake += 0 if near.bset.sleeping[b] else 1
        woke = max(woke, awake)
        gain = max(gain, _energy(near) - e0)
    var moved = 0
    for k in range(N):
        moved += 1 if length(near.bset.bodies[k + 1].pos - _home(k)) > 0.25 else 0
    print("   hit by 50 kg at 10 m/s: woke", woke, "moved over 25 cm", moved, "lowest centre", low,
          "projectile speed", length(near.bset.bodies[N + 1].vel), "energy gained at most J", gain,
          "of 2500, in the end", _energy(near) - e0)
    s.check(woke > 0, "hit: the sleeping pile wakes")
    s.check(fine, "hit: every position stays finite")
    s.check(low > 0.2, "hit: no box is pushed 5 cm into the floor")
    # 2500 J come in with the projectile; a contact may only take energy out
    s.check(gain < 25, "hit: the total energy never rises by 1 % of the projectile's")
    s.check(moved > 0 and moved < N // 10, "hit: boxes at the corner move, 90 % of the pile stays within 25 cm")

    var tight = _pile(0)
    _settle(s, "touching", tight, cfg, 600)
    s.finish()
