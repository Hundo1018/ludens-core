# tier: integration
"""A fast body meets what it touches and nothing else (#294).

A mover passes a target with a side clearance from 1 to 40 cm, at 20, 50 and
100 m/s, for every pair of box, sphere, capsule, hull, ellipsoid, cylinder
and compound, and for each of them past a cube made of triangles and one
that is a distance field: it must pass as if
the target were not there. The same paths moved 5 cm the other way do touch,
and must give an impulse, so that rejecting everything does not pass.

A floor of four flush tiles, one compound, under a plank whose corner is
1 cm above it: coming down, the plank turns when the corner lands, so all
four tiles stay in the contact list; sliding along, none more than 2 cm
away from the plank does."""

from harness.runner import Suite
from geometry.vec import Real, Vec3, length
from geometry.quat import Quat
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6
from collision.collider_set import CompoundSpec
from collision.contact_gen import try_compound_pair, RawContact
from collision.manifold import StepMotion, Approach
from diag.arena import ScratchList
from geometry.sdf_grid import SdfGrid

comptime O = Vec3(0, 0, 0, 0)


def _wedge(h: Real) -> List[Real]:
    """A cube of half size `h` with one edge cut off (its +x side stays whole at y < 0.4 h)."""
    return [
        -h, -h, -h, h, -h, -h, -h, h, -h, h, 0.4 * h, -h, 0.4 * h, h, -h,
        -h, -h, h, h, -h, h, -h, h, h, h, 0.4 * h, h, 0.4 * h, h, h,
    ]


def _cube_field(h: Real) -> SdfGrid:
    """The exact distance to a cube of half size `h` at the nodes, 5 cm apart (its faces lie on nodes)."""
    var g = SdfGrid(81, Vec3(-2, -2, -2, 0), 0.05)
    for k in range(81):
        for j in range(81):
            for i in range(81):
                var q = abs(g.node(i, j, k)) - Vec3(h, h, h, 0)
                var o = max(q, O)
                g.values[(k * 81 + j) * 81 + i] = length(o) + min(max(q[0], max(q[1], q[2])), 0)
    return g^


def _add(mut sc: ContactScene6[QuatBody6], kind: String, at: Vec3, vel: Vec3, h: Real) raises -> Int:
    """A body of 20 kg that reaches `h` to each side in x (and z)."""
    var b = QuatBody6(at, Quat.identity(), vel, O, Inertia3.box(20, h, h, h))
    if kind == "mesh":
        var v = List[Real]()
        for c in range(8):
            for bit in [4, 2, 1]:
                v.append(h if c & bit else -h)
        var tris: List[Int] = [0, 1, 3, 0, 3, 2, 4, 6, 7, 4, 7, 5, 0, 4, 5, 0, 5, 1, 2, 3, 7, 2, 7, 6, 0, 2, 6, 0, 6, 4, 1, 5, 7, 1, 7, 3]
        return sc.add_trimesh(b^, v, tris).index()
    if kind == "ellipsoid":
        return sc.add_ellipsoid(b^, Vec3(h, 0.8 * h, 0.9 * h, 0), False).index()
    if kind == "cylinder":
        return sc.add_cylinder(b^, h, h, False, 16).index()
    if kind == "compound":
        var c = CompoundSpec()
        c.box(Vec3(h, h, 0.5 * h, 0), Vec3(0, 0, -0.5 * h, 0))
        c.sphere(h, O)
        return sc.add_compound(b^, c, 20 / (8 * h * h * h), False).index()
    if kind == "sdf":
        return sc.add_sdf(b^, _cube_field(h)).index()
    if kind == "box":
        return sc.add(b^, Vec3(h, h, h, 0), False).index()
    if kind == "sphere":
        return sc.add_sphere(b^, h, False).index()
    if kind == "capsule":
        return sc.add_capsule(b^, h, h, False).index()
    return sc.add_hull(b^, _wedge(h), False).index()


def _pass(target: String, mover: String, speed: Real, clearance: Real, both: Bool) raises -> Tuple[Real, Vec3]:
    """The summed impulse and the change of the mover's velocity. With `both`, each body does half the motion."""
    var sc = ContactScene6[QuatBody6]()
    sc.events_on = True
    var v = Vec3(0, 0, speed, 0)
    var share = Real(0.5) if both else Real(1)
    _ = _add(sc, target, O, v * (share - 1), 0.5)
    var m = _add(sc, mover, Vec3(0.8 + clearance, 0, -1.5, 0), v * share, 0.3)
    var total = Real(0)
    for _ in range(12):
        sc.step_soft(1.0 / 60, O)
        for e in sc.events:
            total += e.impulse
    return (total, sc.bset.bodies[m].vel - v * share)


def _tiles_met(tilt: Real, turn: Real, go: Vec3) raises -> Int:
    """How many of the four tiles have a contact with the plank that moves by `go` in the step."""
    var sc = ContactScene6[QuatBody6]()
    var c = CompoundSpec()
    for x in range(4):
        c.box(Vec3(0.5, 0.5, 0.5, 0), Vec3(Real(x) - 1.5, -0.5, 0, 0))
    var one = Inertia3.box(1, 1, 1, 1)
    var f = sc.add_compound(QuatBody6.at_rest(O, one), c, 1, True).index()
    var q = Quat.from_axis_angle(Vec3(0, 1, 0, 0), turn) * Quat.from_axis_angle(Vec3(0, 0, 1, 0), tilt)
    var half = Vec3(1.2, 0.1, 0.3, 0)
    var b = sc.add(QuatBody6(O, q, O, O, one), half, False).index()
    var at = sc.bset.pose3(b)
    at.position = Vec3(0, 0.01, 0, 0)
    for k in range(3):
        at.position[1] += abs(at.axes[k][1]) * half[k]
    var floor = sc.bset.pose3(f)
    var out = ScratchList[RawContact]()
    var move = Approach(StepMotion(floor.position, O, O), StepMotion(at.position, go, O))
    try_compound_pair(sc.colliders, f, b, floor, at, 0.6, out, move, 0.02)
    return len(out)


def main() raises:
    var s = Suite("near_miss")
    var kinds: List[String] = ["box", "sphere", "capsule", "hull", "ellipsoid", "cylinder", "compound"]
    var speeds: List[Real] = [20, 50, 100]
    var gaps: List[Real] = [0.01, 0.05, 0.2, 0.4]
    var targets = kinds.copy()
    targets.append("mesh")
    targets.append("sdf")
    for t in targets:
        for m in kinds:
            var touched = 0
            var bent = 0
            var missed = 0
            for v in speeds:
                for both in [False, True]:
                    if both and (t == "mesh" or t == "sdf"):  # these do not move
                        continue
                    for g in gaps:
                        var r = _pass(t, m, v, g, both)
                        if r[0] != 0:
                            touched += 1
                        if r[1][0] != 0 or r[1][1] != 0 or r[1][2] != 0:
                            bent += 1
                    if not (_pass(t, m, v, -0.05, both)[0] > 0):
                        missed += 1
            s.check(touched == 0 and bent == 0, m + " passing " + t + ": near misses give no impulse, velocity unchanged")
            s.eqi(missed, 0, m + " overlapping the path of " + t + " by 5 cm: always a hit")
    for tilt in [Real(0.05), 0.1, 0.2]:
        for turn in [Real(0), 0.4]:
            var how = String(" (tilted ", tilt, ", turned ", turn, " rad)")
            s.eqi(_tiles_met(tilt, turn, Vec3(0, -0.3, 0, 0)), 4, "a plank landing on a tile keeps the flush ones" + how)
            s.check(_tiles_met(tilt, turn, Vec3(0.3, 0, 0, 0)) <= 2, "a plank sliding over them has none far ahead" + how)
    s.finish()
