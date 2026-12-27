# tier: integration
"""Scene-wide switches: in the snapshot, and off again with the last body that asked for them (#440, #441).

`set_load_stiffness` changes what the next step computes, so a scene that is saved and loaded must carry on bit for bit
with it, whatever other blocks the snapshot has. A scene without it keeps its format and its bytes. The contact stream
goes back to every pair when the last body with `set_contact_reporting` is removed, as when its flag is taken off."""

from harness.runner import Suite
from geometry.vec import Real, Vec3
from physics.body_set import CcdMode
from physics.contact6 import ContactRule
from physics.rigid6 import Inertia3, QuatBody6
from physics.serialize import keep_bodies, scene_from_bytes, scene_from_string, scene_to_bytes, scene_to_string
from physics.solver6 import BodyId, ContactScene6

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)


def _box(mut sc: ContactScene6[QuatBody6], x: Real, y: Real, m: Real, fixed: Bool = False) raises -> BodyId:
    return sc.add(QuatBody6.at_rest(Vec3(x, y, 0, 0), Inertia3.box(m, 0.25, 0.25, 0.25)), Vec3(0.25, 0.25, 0.25, 0), fixed)


def _scene(on: Bool, blocks: Int) raises -> ContactScene6[QuatBody6]:
    """1, 50 and 400 kg on each other, all with a 30 Hz contact. The bits of `blocks`: a freed slot, a rule, a cylinder."""
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 20, 0.5, 5)), Vec3(20, 0.5, 5, 0), True)
    var gone = _box(sc, 9, 9, 1)
    for k in range(3):
        var masses: List[Real] = [1, 50, 400]
        var id = _box(sc, 0.01 * Real(k), 0.25 + 0.5 * Real(k), masses[k])
        sc.set_contact_softness(id.index(), 30, 10)
    sc.set_load_stiffness(on)
    if blocks & 1:
        sc.remove_body(gone)
    if blocks & 2:
        _ = sc.add_contact_rule(ContactRule(0, .friction(0.4)))
    if blocks & 4:
        _ = sc.add_cylinder(QuatBody6.at_rest(Vec3(5, 0.5, 0, 0), Inertia3.box(1, 0.3, 0.5, 0.3)), 0.3, 0.5, False, 12)
    for _ in range(3):
        sc.step_soft(DT, G)
    return sc^


def _refused(var bytes: List[UInt8]) -> Bool:
    try:
        _ = scene_from_bytes(bytes^)
    except:
        return True
    return False


def in_snapshot(mut s: Suite) raises:
    for blocks in range(8):
        var name = " (blocks " + String(blocks) + ")"
        var a = _scene(True, blocks)
        var b = scene_from_bytes(scene_to_bytes(a))
        var t = scene_from_string(scene_to_string(a))
        s.eqi(Int(scene_to_bytes(a)[0]), 12, "a scene with the switch on is format 12" + name)
        s.check(b.bset.load_stiffness and t.bset.load_stiffness, "the switch comes back" + name)
        var same = scene_to_bytes(a) == scene_to_bytes(b)
        for _ in range(60):
            a.step_soft(DT, G)
            b.step_soft(DT, G)
            t.step_soft(DT, G)
            same = same and scene_to_bytes(a) == scene_to_bytes(b) and scene_to_bytes(a) == scene_to_bytes(t)
        s.check(same, "60 steps after the load are bit-identical" + name)
        var off = _scene(False, blocks)
        s.check(Int(scene_to_bytes(off)[0]) < 12, "without it the format is an older one" + name)
        off.set_load_stiffness(True)
        off.set_load_stiffness(False)
        s.check(scene_to_bytes(off) == scene_to_bytes(_scene(False, blocks)), "switched off again: the bytes from before" + name)

    var a = _scene(True, 7)
    var some: List[Int] = [0, 2, 3]
    s.check(keep_bodies(a, some^).bset.load_stiffness, "a scene of some of the bodies has it too")

    var bytes = scene_to_bytes(_scene(True, 0))
    var cuts = 0
    for cut in range(len(bytes) - 40, len(bytes)):
        var part = List[UInt8]()
        for i in range(cut):
            part.append(bytes[i])
        cuts += Int(_refused(part^))
    s.eqi(cuts, 40, "a cut inside the blocks is refused")
    var bad = bytes.copy()
    bad[len(bad) - 8] = 7
    s.check(_refused(bad^), "a switch that is neither on nor off is refused")


def _events(mut sc: ContactScene6[QuatBody6]) -> Int:
    var n = 0
    for _ in range(60):
        sc.step_soft(DT, G)
        n += len(sc.events)
    return n


def after_removal(mut s: Suite) raises:
    var sc = ContactScene6[QuatBody6]()
    sc.events_on = True
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 20, 0.5, 5)), Vec3(20, 0.5, 5, 0), True)
    var first = _box(sc, 3, 5, 1)
    var second = _box(sc, 6, 50, 1)
    _ = _box(sc, -3, 0.6, 1)
    sc.set_contact_reporting(first, True)
    sc.set_contact_reporting(second, True)
    sc.set_ccd_mode(first, CcdMode.bullet)
    sc.remove_body(first)
    s.check(sc.bset.any_report, "one of two reported bodies removed: still only the other one")
    s.check(not sc.bset.any_bullet, "the only bullet removed: no bullets")
    s.eqi(_events(sc), 0, "and the box that is not reported lands without an event")
    sc.remove_body(second)
    s.check(not sc.bset.any_report, "the last reported body removed: no filter")
    _ = _box(sc, -6, 0.6, 1)
    s.check(_events(sc) > 0, "and the next box that lands sends its event")


def main() raises:
    var s = Suite("snapshot_switches")
    in_snapshot(s)
    after_removal(s)
    s.finish()
