# tier: integration
"""Rollback with fast bullets and a changing population (ROADMAP 17.16: CCD, same-tick spawn and removal, clock drift).

Three players on a floor with 5 cm walls fire 400 m/s bullets (6.7 m per tick, swept by CCD). A bullet that touches a crate
destroys it, and a new crate appears elsewhere in the same tick; bullets end after 20 ticks; one button throws twelve
shards at once. A shot that arrives late means the rollback crosses spawns and removals that did not happen the first
time, in slots that other bodies have used since. Every strategy must end at the world of the offline run, handles
included.
"""

from std.math import isfinite
from geometry.trig import sin
from harness.runner import Suite
from diag.bytes import put
from geometry.vec import Real, Vec3, length
from physics.body_set import BodyId
from physics.body_set import CcdMode
from physics.rigid6 import Inertia3, QuatBody6
from physics.serialize import scene_to_bytes, scene_from_bytes
from physics.solver6 import ContactScene6
from collision.contact_events import ContactPhase
from scheduler.rng import SplitMix64, range_f
from gameplay.netcode import (
    ClockSync, PlayerInput, InputLog, NetSim, NetPeer, LockstepPeer, RollbackPeer, SnapshotServer, SnapshotClient, SimLink,
    run_offline, fnv_bodies, get_int,
)

comptime NP = 3
comptime CRATES = 14
comptime T = 240
comptime DT: Real = 1.0 / 60.0
comptime FIRE: UInt8 = 2
comptime BURST: UInt8 = 4


struct RangeSim(NetSim):
    var scene: ContactScene6[QuatBody6]
    var t: Int
    var rng: SplitMix64
    var men: List[BodyId]
    var crates: List[BodyId]
    var shots: List[BodyId]
    var born: List[Int]
    var broken: Int
    var fired: Int
    var through: Int  # bullets found on the far side of a wall
    var most: Int  # largest number of bodies alive at once
    var swept: Bool

    def __init__(out self, swept: Bool = True) raises:
        self.scene = ContactScene6[QuatBody6]()
        self.scene.events_on = True
        self.t = 0
        self.rng = SplitMix64.seeded(5)
        self.men = List[BodyId]()
        self.crates = List[BodyId]()
        self.shots = List[BodyId]()
        self.born = List[Int]()
        self.broken = 0
        self.fired = 0
        self.through = 0
        self.most = 0
        self.swept = swept
        _ = self.scene.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 7, 0.5, 7)), Vec3(7, 0.5, 7, 0), True)
        for w in range(4):
            var s = Real(1) if w % 2 == 0 else Real(-1)
            var c = Vec3(6 * s, 2, 0, 0) if w < 2 else Vec3(0, 2, 6 * s, 0)
            var h = Vec3(0.025, 2, 6, 0) if w < 2 else Vec3(6, 2, 0.025, 0)
            _ = self.scene.add(QuatBody6.at_rest(c, Inertia3.box(1, 1, 1, 1)), h, True)
        for p in range(NP):
            self.men.append(self.scene.add(
                QuatBody6.at_rest(Vec3(Real(p) * 2 - 2, 0.4, -3, 0), Inertia3.box(2, 0.4, 0.4, 0.4)), Vec3(0.4, 0.4, 0.4, 0), False
            ))
            self.scene.set_filter(self.men[p].index(), 2, 0xFFFFFFFF)
        for _ in range(CRATES):
            self._crate()

    def _crate(mut self) raises:
        var at = Vec3(Real(range_f(self.rng, -5, 5)), 0.5, Real(range_f(self.rng, -1, 5)), 0)
        self.crates.append(self.scene.add(QuatBody6.at_rest(at, Inertia3.box(1, 0.3, 0.3, 0.3)), Vec3(0.3, 0.3, 0.3, 0), False))

    def _shot(mut self, at: Vec3, v: Vec3) raises:
        var id = self.scene.add_sphere(QuatBody6.at_rest(at, Inertia3.sphere(0.05, 0.05)), 0.05, False)
        self.scene.set_velocity(id, v, Vec3(0, 0, 0, 0))
        self.scene.set_ccd_mode(id, CcdMode.bullet if self.swept else CcdMode.off)
        self.scene.set_filter(id.index(), 4, 0xFFFFFFFD)  # not the players: it starts inside one
        self.shots.append(id)
        self.born.append(self.t)
        self.fired += 1

    def players(self) -> Int:
        return NP

    def tick(self) -> Int:
        return self.t

    def step(mut self, inputs: List[PlayerInput]) raises:
        for p in range(NP):
            var inp = inputs[p]
            var id = self.men[p]
            ref b = self.scene.bset.bodies[id.index()]
            var v = Vec3(Real(Int(inp.mx)) / 127 * 5, b.linear_velocity()[1], Real(Int(inp.mz)) / 127 * 5, 0)
            var at = b.position()
            self.scene.wake(id)
            self.scene.set_velocity(id, v, Vec3(0, 0, 0, 0))
            if inp.buttons & FIRE != 0:
                var a = Real(self.t) * 0.37 + Real(p) * 2
                self._shot(at, Vec3(sin(a) * 400, 0, sin(a + 1.5708) * 400, 0))
            if inp.buttons & BURST != 0:
                for k in range(12):
                    var a = Real(k) * 0.5236
                    self._shot(at + Vec3(sin(a) * 0.3, 0.7, sin(a + 1.5708) * 0.3, 0), Vec3(sin(a) * 20, 5, sin(a + 1.5708) * 20, 0))
        self.scene.step_soft(DT, Vec3(0, -9.8, 0, 0))
        self.t += 1
        # crates hit this tick, each once, in crate order
        var hit = List[Bool](length=len(self.crates), fill=False)
        for e in self.scene.events:
            if e.kind != ContactPhase.began:
                continue
            for k in range(len(self.crates)):
                var c = self.crates[k].index()
                if (e.a == c and self._is_shot(e.b)) or (e.b == c and self._is_shot(e.a)):
                    hit[k] = True
        for k in range(len(hit) - 1, -1, -1):
            if hit[k]:
                self.scene.remove_body(self.crates[k])
                _ = self.crates.pop(k)
                self.broken += 1
                self._crate()  # the same tick, usually in the slot just freed
        for k in range(len(self.shots) - 1, -1, -1):
            var at = self.scene.bset.bodies[self.shots[k].index()].position()
            if (abs(at[0]) > 6.1 or abs(at[2]) > 6.1) and at[1] < 4:
                self.through += 1
            if self.t - self.born[k] >= 20:
                self.scene.remove_body(self.shots[k])
                _ = self.shots.pop(k)
                _ = self.born.pop(k)
        self.most = max(self.most, NP + len(self.crates) + len(self.shots))

    def _is_shot(self, i: Int) -> Bool:
        for s in self.shots:
            if s.index() == i:
                return True
        return False

    def valid(self) -> Bool:
        """Every handle the game holds names a living body."""
        for l in [self.men.copy(), self.crates.copy(), self.shots.copy()]:
            for id in l:
                if not self.scene.bset.is_valid(id):
                    return False
        return True

    def save(self) -> List[UInt8]:
        var out = List[UInt8]()
        put(out, self.t)
        put(out, Int(self.rng.state >> 1))  # an Int is signed: the state goes in two parts
        put(out, Int(self.rng.state & 1))
        put(out, self.broken)
        put(out, self.fired)
        put(out, self.through)
        for l in [self.men.copy(), self.crates.copy(), self.shots.copy()]:
            put(out, len(l))
            for id in l:
                put(out, id.slot)
                put(out, Int(id.gen))
        for b in self.born:
            put(out, b)
        out.extend(scene_to_bytes(self.scene))
        return out^

    def load(mut self, data: List[UInt8]) raises:
        var pos = 0
        self.t = get_int(data, pos)
        self.rng.state = UInt64(get_int(data, pos)) << 1
        self.rng.state |= UInt64(get_int(data, pos))
        self.broken = get_int(data, pos)
        self.fired = get_int(data, pos)
        self.through = get_int(data, pos)
        self.men = _ids(data, pos)
        self.crates = _ids(data, pos)
        self.shots = _ids(data, pos)
        self.born = List[Int]()
        for _ in range(len(self.shots)):
            self.born.append(get_int(data, pos))
        var rest = List[UInt8](capacity=len(data) - pos)
        for k in range(pos, len(data)):
            rest.append(data[k])
        self.scene = scene_from_bytes(rest^)
        self.scene.events_on = True

    def hash(self) -> UInt64:
        var h = fnv_bodies(self.scene, self.t)
        for l in [self.men.copy(), self.crates.copy(), self.shots.copy()]:
            h = (h ^ UInt64(len(l))) * 0x100000001B3
            for id in l:
                h = (h ^ UInt64(id.slot)) * 0x100000001B3
                h = (h ^ UInt64(id.gen)) * 0x100000001B3
        return (h ^ UInt64(self.broken)) * 0x100000001B3


def _ids(data: List[UInt8], mut pos: Int) raises -> List[BodyId]:
    var out = List[BodyId]()
    var n = get_int(data, pos)
    for _ in range(n):
        var s = get_int(data, pos)
        out.append(BodyId(s, UInt32(get_int(data, pos))))
    return out^


def script(p: Int, t: Int) -> PlayerInput:
    var a = Real(t) * 0.05 + Real(p) * 2.1
    var b = UInt8(0)
    if (t + p * 3) % 7 == 0 and t % 60 < 45:  # taps: repeat-last prediction is wrong at both edges
        b |= FIRE
    if t % 97 == 10 + 20 * p:
        b |= BURST
    return PlayerInput(t, p, Int8(Int(sin(a) * 120)), Int8(Int(sin(a * 0.7 + 1) * 120)), b)


def links(lat: Int, jit: Int, loss: Real, seed: UInt64) -> List[SimLink]:
    var out = List[SimLink]()
    for k in range(NP * NP):
        out.append(SimLink(lat, jit, loss, seed + UInt64(k) * 7919))
    return out^


def mesh[P: NetPeer](mut a: P, mut b: P, mut c: P, mut ls: List[SimLink]) raises:
    """Run three peers to tick T and let late corrections land."""
    for f in range(T + 200):
        if f < T:
            a.submit(script(0, f))
            b.submit(script(1, f))
            c.submit(script(2, f))
        for to in range(NP):
            if to != 0:
                ls[to].send(f, a.outgoing(to))
            if to != 1:
                ls[NP + to].send(f, b.outgoing(to))
            if to != 2:
                ls[2 * NP + to].send(f, c.outgoing(to))
        for src in range(NP):
            for m in ls[src * NP].deliver(f):
                a.receive(src, m)
            for m in ls[src * NP + 1].deliver(f):
                b.receive(src, m)
            for m in ls[src * NP + 2].deliver(f):
                c.receive(src, m)
        var target = min(f + 1, T)
        a.update(target)
        b.update(target)
        c.update(target)


@fieldwise_init
struct Drifted(Movable):
    var ahead: Int  # largest clock difference between two peers in the second half
    var held: Int  # frames on which a peer could not show the tick its clock was at
    var waits: Int
    var exact: Bool


def drift(sync: Bool, want: UInt64, lat: Int, jit: Int, loss: Real) raises -> Drifted:
    """Three rollback peers with clocks of 1.00, 1.03 and 0.98 ticks per frame; the third starts 15 frames late."""
    var ps = List[RollbackPeer[RangeSim]]()
    for p in range(NP):
        ps.append(RollbackPeer[RangeSim](RangeSim(), p, 10))
    var ls = links(lat, jit, loss, 77)
    var rate: List[Real] = [1, 1.03, 0.98]
    var part: List[Real] = [0, 0, -15]
    var clk: List[Int] = [0, 0, 0]
    var skip: List[Int] = [0, 0, 0]
    var out = Drifted(0, 0, 0, False)
    for f in range(T + 260):
        for p in range(NP):
            part[p] += rate[p]
            while part[p] >= 1:
                part[p] -= 1
                if skip[p] > 0:
                    skip[p] -= 1
                elif clk[p] < T:
                    ps[p].submit(script(p, clk[p]))
                    clk[p] += 1
            for q in range(NP):
                if q != p:
                    ls[p * NP + q].send(f, ps[p].outgoing(q))
        for p in range(NP):
            for q in range(NP):
                for m in ls[q * NP + p].deliver(f):
                    ps[p].receive(q, m)
            if sync and skip[p] == 0:
                skip[p] = ps[p].sync.wait()
                out.waits += skip[p]
            ps[p].update(clk[p])
            if ps[p].sim_tick() < clk[p]:
                out.held += 1
        var hi = max(clk[0], max(clk[1], clk[2]))
        var lo = min(clk[0], min(clk[1], clk[2]))
        if f > T // 2 and hi < T:
            out.ahead = max(out.ahead, hi - lo)
    out.exact = True
    for p in range(NP):
        out.exact = out.exact and ps[p].world_hash() == want and ps[p].too_deep == 0 and ps[p].desync_tick < 0
    return out^


def main() raises:
    var s = Suite("netcode_churn")
    var log = InputLog(NP)
    for t in range(T):
        for p in range(NP):
            _ = log.put(script(p, t))
    var base = RangeSim()
    run_offline(base, log, T)
    var want = base.hash()
    s.check(base.fired > 60 and base.broken > 10 and base.most > 30, "the script fires, destroys and respawns")
    s.check(base.broken < base.fired, "a crate goes only when a bullet touches it")
    s.check(len(base.scene.bset.bodies) < base.fired, "slots are used again")
    s.eqi(base.through, 0, "no bullet gets through a 5 cm wall at 6.7 m per tick")
    var loose = RangeSim(False)
    run_offline(loose, log, T)
    s.check(loose.through > 0, "without the sweep they do")

    # save, load and go on, at every tenth tick: the same world and valid handles
    var again = RangeSim()
    for t in range(10, T + 1, 10):
        run_offline(again, log, t)
        var bytes = again.save()
        var other = RangeSim()
        other.load(bytes)
        again = other^
    s.check(again.hash() == want and again.valid(), "a load every tenth tick changes nothing")

    for seed in range(3):
        var l0 = LockstepPeer[RangeSim](RangeSim(), 0)
        var l1 = LockstepPeer[RangeSim](RangeSim(), 1)
        var l2 = LockstepPeer[RangeSim](RangeSim(), 2)
        var ll = links(4, 3, 0.1, 11 + UInt64(seed))
        mesh(l0, l1, l2, ll)
        s.check(l0.world_hash() == want and l1.world_hash() == want and l2.world_hash() == want, "lockstep == offline, links " + String(seed))
        var r0 = RollbackPeer[RangeSim](RangeSim(), 0, 12)
        var r1 = RollbackPeer[RangeSim](RangeSim(), 1, 12)
        var r2 = RollbackPeer[RangeSim](RangeSim(), 2, 12)
        var rl = links(4, 3, 0.1, 22 + UInt64(seed))
        mesh(r0, r1, r2, rl)
        s.check(r0.world_hash() == want and r1.world_hash() == want and r2.world_hash() == want, "rollback == offline, links " + String(seed))
        s.check(r0.sim.valid() and r0.rollbacks > 20 and r0.too_deep == 0, "it rolled back across spawns, handles valid")
        s.check(r0.desync_tick < 0 and r1.desync_tick < 0 and r2.desync_tick < 0, "no desync reported")
    # a 2-tick ring under 6 ticks of latency
    var t0 = RollbackPeer[RangeSim](RangeSim(), 0, 2)
    var t1 = RollbackPeer[RangeSim](RangeSim(), 1, 2)
    var t2 = RollbackPeer[RangeSim](RangeSim(), 2, 2)
    var tl = links(6, 0, 0, 33)
    mesh(t0, t1, t2, tl)
    s.check(t0.world_hash() == want and t1.world_hash() == want and t2.world_hash() == want, "2-tick ring, 6 ticks of latency: still exact")

    # snapshots whose size changes from one to the next, as deltas over lossy links
    var srv = SnapshotServer[RangeSim](RangeSim(), 3)
    var cs = List[SnapshotClient[RangeSim]]()
    for p in range(NP):
        cs.append(SnapshotClient[RangeSim](RangeSim(), p))
    var up = links(3, 2, 0.1, 55)
    var down = links(3, 2, 0.1, 66)
    var sizes_differ = False
    var before = 0
    for f in range(T + 200):
        for p in range(NP):
            if f < T:
                cs[p].submit(script(p, f))
            up[p].send(f, cs[p].outgoing(NP))
            for m in up[p].deliver(f):
                srv.receive(p, m)
        srv.update(min(f + 1, T))
        var size = len(srv.sim.save()) if f % 10 == 0 else before
        sizes_differ = sizes_differ or (before > 0 and size != before)
        before = size
        for p in range(NP):
            down[p].send(f, srv.outgoing(p))
            for m in down[p].deliver(f):
                cs[p].receive(NP, m)
    s.check(sizes_differ, "snapshot sizes change with the population")
    s.check(srv.world_hash() == want, "snapshot server == offline")
    for p in range(NP):
        s.check(cs[p].world_hash() == want and cs[p].sim.valid(), "snapshot client " + String(p) + " == offline, handles valid")

    # clocks that differ
    for k in range(2):
        var name = " (latency 2)" if k == 0 else " (latency 4, jitter, loss)"
        var plain = drift(False, want, 2 if k == 0 else 4, 0 if k == 0 else 2, Real(0) if k == 0 else Real(0.1))
        var kept = drift(True, want, 2 if k == 0 else 4, 0 if k == 0 else 2, Real(0) if k == 0 else Real(0.1))
        s.check(plain.exact and kept.exact, "clocks 1.00 / 1.03 / 0.98, one 15 frames late: exact with and without sync" + name)
        s.check(plain.ahead > 15, "without sync the clocks drift more than 15 ticks apart" + name)
        s.check(kept.ahead <= (4 if k == 0 else 6), "with sync at most latency + 2 (plain link) or latency + jitter" + name)
        s.check(kept.held < plain.held // 3, "and the fast peers are held back less than a third as often" + name)
    var even = ClockSync(2, 4)
    for t in range(40):
        even.sample(1, t + 5, t, t - 5)  # equal clocks, 5 ticks each way
    s.eqi(even.wait(), 0, "equal clocks: no wait, whatever the latency")
    for t in range(40, 50):
        even.sample(1, t + 11, t, t + 1)  # we are 6 ahead: 5 + 6 against 5 - 6
    s.eqi(even.wait(), 6, "six ticks ahead: wait six")
    s.eqi(even.wait(), 0, "and only once")
    for t in range(50, 60):
        even.sample(1, t - 1, t, t - 11)
    s.eqi(even.wait(), 0, "behind: no wait")
    var three = ClockSync(3, 4)
    for t in range(10, 14):
        three.sample(1, t + 6, t, t + 6)
        if t < 13:
            three.sample(2, t + 6, t, t + 6)  # node 2 sees the same lead, one sample short
    s.eqi(three.wait(), 6, "two nodes see six: wait six")
    for t in range(14, 18):
        three.sample(2, t, t, t)
    s.eqi(three.wait(), 0, "the other node's old samples do not ask for it again")
    even.sample(1, 1000, 3, 2)
    even.sample(7, 1000, 3, 2)
    s.eqi(even.count[0] + even.count[1], 0, "a stale message and an unknown node are ignored")
    s.finish()
