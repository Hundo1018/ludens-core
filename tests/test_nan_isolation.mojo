# tier: integration
"""#216: a body that goes non-finite is quarantined alone.

Before the fix a NaN box's fat AABB read as overlapping every other box
(`AABB.overlaps` compares with `>`, false for NaN), so the box was paired with
all 120 loose spheres 20 m away; the sphere-box narrowphase made NaN contacts
and every sphere was quarantined with it (121 in one step). Now a non-finite
fat box stays out of the pair search on both paths (brute and broadphase).

Checks: the 288-body scene of the issue, brute and broadphase (one quarantine;
every sphere and row box bit for bit the same as a run without the NaN); a NaN
sphere touching another sphere; Inf linear velocity, NaN angular velocity and a
NaN position; ten NaN bodies at once in a packed crowd; every dynamic body
NaN at once."""

from harness.runner import Suite
from geometry.vec import Real, Vec3
from geometry.quat import Quat
from physics.rigid6 import Inertia3, QuatBody6, Pose6
from physics.solver6 import ContactScene6
from diag.counters import NAN_QUARANTINED

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)
comptime FIRST_ROW = 81  # body indices: 0 ground, 1..80 stacks, 81..128 row, 129.. spheres
comptime FIRST_SPHERE = 129


def _nan() -> Real:
    return Real(0.0) / Real(0.0)


def _inf() -> Real:
    return Real(1.0) / Real(0.0)


def issue_scene() -> ContactScene6[QuatBody6]:
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 120, 0.5, 120)), Vec3(120, 0.5, 120, 0), True)
    var bi = Inertia3.box(1, 0.5, 0.5, 0.5)
    for s in range(16):
        var x = Real(s % 8) * 6 - 21
        var z = Real(s // 8) * 6 - 6
        for k in range(5):
            _ = sc.add(QuatBody6.at_rest(Vec3(x, 0.5 + Real(k), z, 0), bi), Vec3(0.5, 0.5, 0.5, 0), False)
    var ri = Inertia3.box(1, 0.24, 0.24, 0.24)
    for k in range(48):
        _ = sc.add(QuatBody6.at_rest(Vec3(Real(k) * 0.48 - 11.52, 0.24, 30, 0), ri), Vec3(0.24, 0.24, 0.24, 0), False)
    var si = Inertia3.sphere(1, 0.3)
    for k in range(120):
        _ = sc.add_sphere(QuatBody6.at_rest(Vec3(Real(k % 20) * 2 - 60, 0.3, Real(k // 20) * 2 - 60, 0), si), 0.3, False)
    return sc^


def _bits_equal(a: Vec3, b: Vec3) -> Bool:
    for k in range(3):
        if a[k].to_bits() != b[k].to_bits():
            return False
    return True


def issue_case(mut s: Suite, bp: Bool) raises:
    var tag = String(" (broadphase)") if bp else String(" (brute)")
    var sc = issue_scene()
    var ref_sc = issue_scene()
    for _ in range(10):
        sc.step_soft(DT, G, broadphase=bp)
        ref_sc.step_soft(DT, G, broadphase=bp)
    sc.set_velocity(sc.bset.id_of(3), Vec3(_nan(), 0, 0, 0), Vec3(0, 0, 0, 0))
    for _ in range(60):
        sc.step_soft(DT, G, broadphase=bp)
        ref_sc.step_soft(DT, G, broadphase=bp)
    s.check(sc.counters.get(NAN_QUARANTINED) == 1, "one NaN box: one quarantine in 60 steps" + tag)
    var same = True
    var finite = True
    for i in range(FIRST_ROW, len(sc.bset.bodies)):
        var p = sc.bset.bodies[i].position()
        if not _bits_equal(p, ref_sc.bset.bodies[i].position()):
            same = False
        if not (p[0] == p[0] and p[1] == p[1] and p[2] == p[2]):
            finite = False
    s.check(same, "row boxes and 120 spheres: same bits as the run without the NaN" + tag)
    s.check(finite, "row boxes and spheres finite" + tag)
    var stack_ok = True
    for i in range(1, FIRST_ROW):
        if i == 3:
            continue
        var p = sc.bset.bodies[i].position()
        if not (p[1] > -0.01 and p[1] < 5.0):
            stack_ok = False
    s.check(stack_ok, "the other 79 stack boxes stay on the ground" + tag)


def touching_spheres(mut s: Suite) raises:
    """A NaN sphere resting against another sphere: the neighbour stays finite."""
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 10, 0.5, 10)), Vec3(10, 0.5, 10, 0), True)
    var si = Inertia3.sphere(1, 0.3)
    var a = sc.add_sphere(QuatBody6.at_rest(Vec3(0, 0.3, 0, 0), si), 0.3, False)
    var b = sc.add_sphere(QuatBody6.at_rest(Vec3(0.6, 0.3, 0, 0), si), 0.3, False)
    for _ in range(5):
        sc.step_soft(DT, G)
    sc.set_velocity(a, Vec3(_nan(), _nan(), _nan(), 0), Vec3(0, 0, 0, 0))
    for _ in range(30):
        sc.step_soft(DT, G)
    var pb = sc.bset.bodies[b.index()].position()
    s.check(sc.counters.get(NAN_QUARANTINED) == 1, "touching NaN sphere: one quarantine")
    s.check(pb[0] == pb[0] and abs(pb[1] - 0.3) < 0.01, "the touching sphere stays finite on the ground")


def kinds_of_bad(mut s: Suite) raises:
    """Inf linear velocity, NaN angular velocity, NaN position: each one body."""
    for kind in range(3):
        var sc = issue_scene()
        for _ in range(5):
            sc.step_soft(DT, G)
        var id = sc.bset.id_of(FIRST_SPHERE + 7)
        if kind == 0:
            sc.set_velocity(id, Vec3(_inf(), 0, 0, 0), Vec3(0, 0, 0, 0))
        elif kind == 1:
            sc.set_velocity(id, Vec3(0, 0, 0, 0), Vec3(0, _nan(), 0, 0))
        else:
            sc.bset.bodies[id.index()].set_pose(Pose6(Vec3(_nan(), 0.3, 0, 0), Quat.identity()))
        for _ in range(20):
            sc.step_soft(DT, G)
        var name = String("Inf linear velocity")
        if kind == 1:
            name = "NaN angular velocity"
        elif kind == 2:
            name = "NaN position"
        s.check(sc.counters.get(NAN_QUARANTINED) == 1, name + ": one quarantine")


def crowd(mut s: Suite) raises:
    """400 spheres packed in a 20 x 20 square, every sphere touching four; ten
    of them NaN at once. Exactly ten quarantines; no other sphere non-finite."""
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 40, 0.5, 40)), Vec3(40, 0.5, 40, 0), True)
    var si = Inertia3.sphere(1, 0.25)
    for k in range(400):
        _ = sc.add_sphere(QuatBody6.at_rest(Vec3(Real(k % 20) * 0.5 - 5, 0.25, Real(k // 20) * 0.5 - 5, 0), si), 0.25, False)
    for _ in range(3):
        sc.step_soft(DT, G, broadphase=True)
    for k in range(10):
        sc.set_velocity(sc.bset.id_of(1 + k * 37), Vec3(_nan(), 0, 0, 0), Vec3(0, 0, 0, 0))
    for _ in range(20):
        sc.step_soft(DT, G, broadphase=True)
    s.check(sc.counters.get(NAN_QUARANTINED) == 10, "ten NaN spheres in a packed crowd: ten quarantines")
    var finite = True
    for i in range(1, len(sc.bset.bodies)):
        var p = sc.bset.bodies[i].position()
        if not (p[0] == p[0] and p[1] == p[1] and p[2] == p[2]):
            finite = False
    s.check(finite, "every sphere finite after the step")


def all_bad(mut s: Suite) raises:
    """Every dynamic body NaN at once: each quarantined once, the world keeps stepping."""
    var sc = issue_scene()
    var n = len(sc.bset.bodies)
    for i in range(1, n):
        sc.set_velocity(sc.bset.id_of(i), Vec3(_nan(), 0, 0, 0), Vec3(0, 0, 0, 0))
    for _ in range(10):
        sc.step_soft(DT, G, broadphase=True)
    s.check(sc.counters.get(NAN_QUARANTINED) == Int64(n - 1), "every dynamic body NaN: n - 1 quarantines")


def main() raises:
    var s = Suite("nan_isolation")
    issue_case(s, False)
    issue_case(s, True)
    touching_spheres(s)
    kinds_of_bad(s)
    crowd(s)
    all_bad(s)
    s.finish()
