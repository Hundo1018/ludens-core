# tier: integration
"""Fracture decided by the hits themselves (ROADMAP 17.49): `FractureSet.break_by_impacts` reads the contact events of
a step, and the events say which layers and surface materials touched.

The welds are given a strength no hit here reaches, so every break comes from the rule."""

from std.math import nan
from harness.runner import Suite
from geometry.vec import Real, Vec3, length
from geometry.quat import Quat
from geometry.polytope import Polytope
from geometry.fracture_cut import FragmentSet, scatter_seeds, voronoi_fracture
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6
from physics.body_set import BodyId
from physics.fracture import FractureSet, ImpactRule
from collision.contact_events import ContactEvent, ContactPhase

comptime G = Vec3(0, -9.8, 0, 0)
comptime O = Vec3(0, 0, 0, 0)
comptime HARD: Real = 1e12


def _ground(mut sc: ContactScene6[QuatBody6]) raises -> BodyId:
    return sc.add(QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 40, 1, 40)), Vec3(40, 1, 40, 0), True)


def _wall(mut sc: ContactScene6[QuatBody6], mut fr: FractureSet, x: Real, ground: BodyId) raises -> Int:
    """A 3 x 2 x 0.3 m wall in Voronoi pieces, standing on and welded to the ground at `x`."""
    var src = Polytope.box(0, 1.0, 0, 1.5, 1.0, 0.15)
    var seeds = scatter_seeds(src.bounds(), 40, 5, 0.0, 1.0, -0.15, 0.5)
    var fs = FragmentSet(List[Polytope](), List[Int](), List[Int]())
    voronoi_fracture(src, seeds, 0, 1e-5, fs)
    var at = Vec3(x, 0, 0, 0)
    var first = fr.spawn(sc, fs, at, Quat.identity(), O, O)
    _ = fr.bond_neighbors(sc, first, HARD)
    _ = fr.anchor(sc, first, ground, at, Quat.identity(), 0.0, -1.0, 0.0, 0.0, 1e-6, HARD)
    return first


def _shoot(mut sc: ContactScene6[QuatBody6], x: Real, speed: Real, mass: Real):
    _ = sc.add_sphere(
        QuatBody6(Vec3(x, 1.0, -1.5, 0), Quat.identity(), Vec3(0, 0, speed, 0), O, Inertia3.sphere(mass, 0.3)), 0.3, False
    )


def _fly(speed: Real, mass: Real, rule: ImpactRule, dt: Real, second_wall: Bool = False) raises -> List[Int]:
    """Bonds broken in [the wall that is hit, the other wall], and the seams that broke with no hit
    of that step within `reach`."""
    var sc = ContactScene6[QuatBody6]()
    var g = _ground(sc)
    var fr = FractureSet(2000, 0)
    _ = _wall(sc, fr, 0, g)
    var split = len(fr.bond_live)
    if second_wall:
        _ = _wall(sc, fr, 3.01, g)
    sc.events_on = True
    _shoot(sc, 0, speed, mass)
    var out: List[Int] = [0, 0, 0]
    for _ in range(Int(0.5 / dt)):
        sc.step_soft(dt, G)
        var n = fr.break_by_impacts(sc, sc.events.copy(), rule)
        var m = fr.poll(sc)
        if n != m:
            raise Error("poll must report exactly what the rule broke")
        for e in fr.events:
            var bond = e.row()[1]
            out[0 if bond < split else 1] += 1
            var j = sc.joints[fr.bond_joint[bond]]
            var p = sc.bset.bodies[j.b].act(j.lb)
            var near = False
            for h in sc.events:
                near = near or (h.impulse > 0 and h.approach >= rule.min_approach and length(p - h.point) < rule.reach)
            if not near:
                out[2] += 1
    return out^


def case_wall(mut s: Suite) raises:
    var rule = ImpactRule(2000, 0.4, 0.8, 1)
    var soft = _fly(2, 1, rule, 1.0 / 60)
    s.eqi(soft[0], 0, "a 1 kg ball at 2 m/s breaks no seam")
    var some = _fly(20, 20, rule, 1.0 / 60)
    print("  20 kg at 20 m/s: seams broken", some[0])
    s.check(some[0] > 0 and some[2] == 0, "20 kg at 20 m/s breaks seams, none beyond `reach` of a hit")
    var hard = _fly(50, 100, rule, 1.0 / 60, True)
    s.check(hard[0] > 0, "100 kg at 50 m/s breaks seams near the hit")
    s.check(some[0] < hard[0], "the lighter hit breaks fewer")
    s.eqi(hard[1], 0, "the wall standing 1 cm beside it is another structure and keeps every seam")
    var tough = _fly(50, 100, ImpactRule(1e9, 0.4, 0.8, 1), 1.0 / 60)
    s.eqi(tough[0], 0, "no seam breaks when the toughness is beyond the hit")
    var fine = _fly(50, 100, rule, 1.0 / 240)
    print("  seams broken: 60 Hz", hard[0], " 240 Hz", fine[0])
    s.check(fine[0] > 0, "the same hit breaks the wall at 240 Hz")


def _pair(mut sc: ContactScene6[QuatBody6], mut fr: FractureSet, at: Vec3 = O) raises:
    """Two 1 m cubes floating side by side, one seam at `at`."""
    var fs = FragmentSet(List[Polytope](), List[Int](), List[Int]())
    voronoi_fracture(Polytope.box(0, 0, 0, 1, 0.5, 0.5), [-0.5, 0.0, 0.0, 0.5, 0.0, 0.0], 0, 1e-5, fs)
    var first = fr.spawn(sc, fs, at, Quat.identity(), O, O)
    if fr.bond_neighbors(sc, first, HARD) != 1:
        raise Error("one seam expected")


def _hit(body: Int, at: Vec3, impulse: Real, approach: Real = 5) -> ContactEvent:
    var ev = ContactEvent(body, 99, 0, ContactPhase.began)
    ev.point = at
    ev.impulse = impulse
    ev.approach = approach
    return ev


def _broken(events: List[ContactEvent], rule: ImpactRule) raises -> Int:
    var sc = ContactScene6[QuatBody6]()
    var fr = FractureSet(100, 0)
    _pair(sc, fr)
    return fr.break_by_impacts(sc, events, rule)


def case_limits(mut s: Suite) raises:
    var r = ImpactRule(100, 0.5, 1.5, 1)  # seam area 1 m^2: 100 N s
    s.eqi(_broken([_hit(0, O, 99)], r), 0, "99 N s on a 100 N s seam: holds")
    s.eqi(_broken([_hit(0, O, 101)], r), 1, "101 N s: breaks")
    s.eqi(_broken([_hit(0, O, 60), _hit(1, O, 60)], r), 1, "two hits of 60 N s in one step add up")
    s.eqi(_broken([_hit(0, Vec3(-1, 0, 0, 0), 190)], r), 0, "1 m away half arrives: 190 N s holds")
    s.eqi(_broken([_hit(0, Vec3(-1, 0, 0, 0), 210)], r), 1, "1 m away half arrives: 210 N s breaks")
    s.eqi(_broken([_hit(0, Vec3(-1.5, 0, 0, 0), 1e9)], r), 0, "at `reach` nothing arrives")
    s.eqi(_broken([_hit(0, O, 101), _hit(0, Vec3(-4, 0, 0, 0), 1e4)], r), 1, "a hit beyond `reach` does not take away from a near one")
    s.eqi(_broken([_hit(0, O, 1e9, 0.5)], r), 0, "slower than `min_approach` is not a hit")
    s.eqi(_broken([_hit(50, O, 1e9)], r), 0, "a hit on another body does nothing")
    s.eqi(_broken([_hit(0, O, nan[DType.float32]().cast[Real.dtype]())], r), 0, "a NaN impulse is ignored")
    s.eqi(_broken(List[ContactEvent](), r), 0, "no events, nothing breaks")
    var gone = _hit(0, O, 1e9)
    gone.kind = ContactPhase.ended
    s.eqi(_broken([gone], r), 0, "a contact that ended is not a hit")
    s.eqi(_broken([_hit(0, O, 101)], ImpactRule(100, 0.5, 0.5, 0)), 1, "reach == radius: a sharp edge, no division by zero")

    var sc = ContactScene6[QuatBody6]()
    var fr = FractureSet(100, 0)
    _pair(sc, fr)
    s.eqi(fr.break_by_impacts(sc, [_hit(0, O, 1e9)], r), 1, "the seam breaks once")
    s.eqi(fr.break_by_impacts(sc, [_hit(0, O, 1e9)], r), 0, "and not again before `poll`")
    s.eqi(fr.poll(sc), 1, "`poll` reports it")
    s.eqi(fr.break_by_impacts(sc, [_hit(0, O, 1e9)], r), 0, "and not again after")

    var two = ContactScene6[QuatBody6]()
    var both = FractureSet(100, 0)
    _pair(two, both)
    _pair(two, both, Vec3(0, 1.01, 0, 0))
    s.eqi(both.break_by_impacts(two, [_hit(0, Vec3(0, 0.5, 0, 0), 1e9)], r), 1, "two structures 1 cm apart: only the one that was hit breaks")
    s.check(both.poll(two) == 1 and both.events[0].row()[1] == 0, "and it is the right one")

    var bad: List[ImpactRule] = [
        ImpactRule(0, 1, 1, 0),
        ImpactRule(1, -1, 1, 0),
        ImpactRule(1, 2, 1, 0),
        ImpactRule(1, 1, 1, -1),
        ImpactRule(nan[DType.float32]().cast[Real.dtype](), 1, 1, 0),
    ]
    var refused = 0
    for b in bad:
        try:
            _ = _broken([_hit(0, O, 1)], b)
        except:
            refused += 1
    s.eqi(refused, len(bad), "rules that make no sense are refused")


def case_resting(mut s: Suite) raises:
    """10 t resting on the welded wall for 2 s: the weight arrives as an impulse every step and is not a hit."""
    var sc = ContactScene6[QuatBody6]()
    var g = _ground(sc)
    var fr = FractureSet(2000, 0)
    _ = _wall(sc, fr, 0, g)
    sc.events_on = True
    _ = sc.add(QuatBody6.at_rest(Vec3(0, 2.25, 0, 0), Inertia3.box(10000, 1.5, 0.25, 0.15)), Vec3(1.5, 0.25, 0.15, 0), False)
    var broken = 0
    var most = Real(0)
    for _ in range(120):
        sc.step_soft(1.0 / 60, G)
        for e in sc.events:
            most = max(most, e.impulse)
        broken += fr.break_by_impacts(sc, sc.events.copy(), ImpactRule(200, 0.4, 0.8, 0.5))
        _ = fr.poll(sc)
    s.check(most > 200, "the weight passes impulses that would break a seam")
    s.eqi(broken, 0, "a resting load is not a hit")


def case_layers(mut s: Suite) raises:
    """A box falls on a two-triangle floor whose triangles have different materials."""
    var sc = ContactScene6[QuatBody6]()
    var verts: List[Real] = [-5, 0, -5, -5, 0, 5, 5, 0, 5, 5, 0, -5]
    var tris: List[Int] = [0, 1, 2, 0, 2, 3]
    var floor = sc.add_trimesh(QuatBody6.at_rest(O, Inertia3.box(1, 5, 1, 5)), verts, tris)
    sc.set_triangle_materials(floor, [7, 9])
    sc.set_filter(floor.index(), 4, 0xFFFFFFFF)
    var a = sc.add(QuatBody6.at_rest(Vec3(-3, 0.5, 3, 0), Inertia3.box(1, 0.2, 0.2, 0.2)), Vec3(0.2, 0.2, 0.2, 0), False)
    _ = sc.add(QuatBody6.at_rest(Vec3(3, 0.5, -3, 0), Inertia3.box(1, 0.2, 0.2, 0.2)), Vec3(0.2, 0.2, 0.2, 0), False)
    sc.set_can_sleep(a, False)
    sc.set_filter(a.index(), 2, 0xFFFFFFFF)
    sc.events_on = True
    var seen = 0
    var ended = 0
    var right = True
    for k in range(120):
        if k == 90:
            sc.bset.bodies[a.index()].vel = Vec3(0, 20, 0, 0)
        sc.step_soft(1.0 / 60, G)
        for e in sc.events:
            var on_a = e.a == floor.index()
            var other = e.b if on_a else e.a
            var lf = e.layer_a if on_a else e.layer_b
            var lo = e.layer_b if on_a else e.layer_a
            var mf = e.material_a if on_a else e.material_b
            var mo = e.material_b if on_a else e.material_a
            right = right and lf == 4 and mo == -1
            right = right and lo == UInt32(2 if other == a.index() else 1) and mf == (7 if other == a.index() else 9)
            seen += 1
            if e.kind == ContactPhase.ended and other == a.index():
                ended += 1
    s.check(seen > 100 and right, "every event names both layers and the material of the touched triangle")
    s.check(ended > 0, "ENDED events included")


def main() raises:
    var s = Suite("impact_fracture")
    case_limits(s)
    case_wall(s)
    case_resting(s)
    case_layers(s)
    s.finish()
