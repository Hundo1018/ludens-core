# tier: integration
"""A snapshot keeps the contact rules (ROADMAP 17.26, 17.43).

A belt, an ice patch and a one-way platform are state the next step reads, so a scene that is saved and loaded must
carry on bit for bit with them. A scene without rules keeps the formats, and the bytes, it had before."""

from harness.runner import Suite
from geometry.vec import Real, Vec3
from physics.contact6 import ContactRule, RULE_CONVEYOR, RULE_FRICTION, RULE_ONE_WAY
from physics.rigid6 import Inertia3, QuatBody6
from physics.serialize import keep_bodies, scene_from_bytes, scene_from_string, scene_to_bytes, scene_to_string
from physics.solver6 import BodyId, ContactScene6

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)
comptime O = Vec3(0, 0, 0, 0)


def _box(mut sc: ContactScene6[QuatBody6], c: Vec3, h: Vec3, fixed: Bool, v: Vec3 = O) raises -> BodyId:
    var b = QuatBody6.at_rest(c, Inertia3.box(1, h[0], h[1], h[2]))
    b.vel = v
    return sc.add(b^, h, fixed)


def _scene(scaled: Bool, freed: Bool) raises -> ContactScene6[QuatBody6]:
    """A belt with a crate, ice with a sliding crate and a platform a crate jumps through. `freed`: a slot, and the rule
    of the body that was in it, freed before. `scaled`: a heavy crate on a light one, so the mass-scale block is there."""
    var sc = ContactScene6[QuatBody6]()
    var belt = _box(sc, Vec3(0, -0.5, 0, 0), Vec3(20, 0.5, 5, 0), True)
    var gone = _box(sc, Vec3(0, -50, 0, 0), Vec3(1, 1, 1, 0), True)
    var ice = _box(sc, Vec3(0, -0.5, 20, 0), Vec3(20, 0.5, 5, 0), True)
    var plat = _box(sc, Vec3(10, 2, 0, 0), Vec3(1, 0.1, 1, 0), True)
    _ = sc.add_contact_rule(ContactRule(RULE_CONVEYOR, belt.index(), Vec3(2, 0, 0.5, 0), 0))
    _ = sc.add_contact_rule(ContactRule(RULE_FRICTION, gone.index(), O, 0.25))
    _ = sc.add_contact_rule(ContactRule(RULE_FRICTION, ice.index(), O, 0))
    _ = sc.add_contact_rule(ContactRule(RULE_ONE_WAY, plat.index(), Vec3(0, 1, 0, 0), 0.05))
    _ = _box(sc, Vec3(0, 0.2, 0, 0), Vec3(0.2, 0.2, 0.2, 0), False)
    _ = _box(sc, Vec3(0, 0.2, 20, 0), Vec3(0.2, 0.2, 0.2, 0), False, Vec3(1, 0, 0, 0))
    _ = _box(sc, Vec3(10, 0.3, 0, 0), Vec3(0.2, 0.2, 0.2, 0), False, Vec3(-2, 8, 0, 0))
    if scaled:
        _ = _box(sc, Vec3(-5, 0.2, 20, 0), Vec3(0.2, 0.2, 0.2, 0), False)
        _ = sc.add(QuatBody6.at_rest(Vec3(-5, 0.9, 20, 0), Inertia3.box(1000, 0.5, 0.5, 0.5)), Vec3(0.5, 0.5, 0.5, 0), False)
    if freed:
        sc.remove_body(gone)
    for _ in range(12):
        sc.step_soft(DT, G)
    return sc^


def _refused(var bytes: List[UInt8]) -> Bool:
    try:
        _ = scene_from_bytes(bytes^)
    except:
        return True
    return False


def main() raises:
    var s = Suite("snapshot_rules")
    for k in range(4):
        var scaled = k & 1 == 1
        var freed = k & 2 == 2
        var name = String(" (freed slot " if freed else " (no freed slot ") + ("and scaled masses)" if scaled else "and equal masses)")
        var sc = _scene(scaled, freed)
        s.eqi(Int(scene_to_bytes(sc)[0]), 10, "a scene with rules is format 10" + name)
        var b = scene_from_bytes(scene_to_bytes(sc))
        var t = scene_from_string(scene_to_string(sc))
        var same = len(b.rules) == len(sc.rules) and len(t.rules) == len(sc.rules)
        for r in range(len(sc.rules)):
            same = same and b.rules[r].body == sc.rules[r].body and t.rules[r].body == sc.rules[r].body
        s.check(same, "every rule comes back at its index" + name)
        var bits = scene_to_bytes(sc) == scene_to_bytes(b)
        for _ in range(60):
            sc.step_soft(DT, G)
            b.step_soft(DT, G)
            t.step_soft(DT, G)
            bits = bits and scene_to_bytes(sc) == scene_to_bytes(b) and scene_to_bytes(sc) == scene_to_bytes(t)
        s.check(bits, "60 steps after the load are bit-identical" + name)

    # without rules: the older formats
    var plain = ContactScene6[QuatBody6]()
    var ground = _box(plain, Vec3(0, -0.5, 0, 0), Vec3(20, 0.5, 5, 0), True)
    var old = scene_to_bytes(plain)
    s.eqi(Int(old[0]), 7, "no rules: format 7")
    var r = plain.add_contact_rule(ContactRule(RULE_FRICTION, ground.index(), O, 0.3))
    s.eqi(len(scene_to_bytes(plain)) - len(old), 24 + 32, "one rule: two empty counts, one count, kind, body, direction, value")
    plain.remove_contact_rule(r)
    s.check(scene_to_bytes(plain) == old, "the last rule removed: the bytes from before")

    # what is free, and tier 0, are written one way whatever was there before
    var gone = List[List[UInt8]]()
    for rule in [ContactRule(RULE_FRICTION, 1, O, 0.5), ContactRule(RULE_CONVEYOR, 1, Vec3(3, 0, 0, 0), 0)]:
        var x = _scene(False, False)
        x.set_contact_rule(1, rule)
        x.remove_contact_rule(1)
        gone.append(scene_to_bytes(x))
        x = _scene(False, False)
        x.set_contact_rule(1, rule)
        x.remove_body(BodyId(1, 0))
        gone.append(scene_to_bytes(x))
    s.check(gone[0] == gone[2] and gone[1] == gone[3], "a free index does not tell which rule was there")
    var tiered = List[List[UInt8]]()
    for k in range(6):
        var x = _scene(False, False)
        x.set_tier_table([8, 4], [1, 1], [1, 2])
        var of = List[Int](length=len(x.bset), fill=0)
        if k == 1:
            x.set_body_tiers(of)
        elif k > 1:
            of[4] = 1
            of[6] = Int(k == 5)
            x.set_body_tiers([0, 0, 0, 0, 1] if k == 2 else of^)
        if k > 3:
            x.remove_body(BodyId(6, 0))
        tiered.append(scene_to_bytes(x))
    s.check(tiered[0] == tiered[1], "tier 0 for all bodies, or no tiers")
    s.check(tiered[2] == tiered[3], "tiers for the first bodies, or for all with 0 after those")
    s.check(tiered[4] == tiered[5], "a removed last body with another tier, or without")

    # a rule follows its body into a scene of some bodies
    var sc = _scene(False, True)
    var some: List[Int] = [3, 2]
    var kept = keep_bodies(sc, some^)
    s.eqi(len(kept.rules), 2, "keep_bodies takes the rules of the kept bodies")
    s.check(kept.rules[0].kind == RULE_FRICTION and kept.rules[0].body == 1 and kept.rules[1].kind == RULE_ONE_WAY and kept.rules[1].body == 0, "renumbered to where their bodies are")

    # damaged
    var one = ContactScene6[QuatBody6]()
    _ = _box(one, Vec3(0, -0.5, 0, 0), Vec3(20, 0.5, 5, 0), True)
    _ = one.add_contact_rule(ContactRule(RULE_FRICTION, 0, O, 0.3))
    var bytes = scene_to_bytes(one)
    var cuts = 0
    for cut in range(len(bytes) - 56, len(bytes)):
        var part = List[UInt8]()
        for i in range(cut):
            part.append(bytes[i])
        cuts += Int(_refused(part^))
    s.eqi(cuts, 56, "a cut inside the blocks is refused")
    var bad = 0
    var n = len(bytes)
    for at in [n - 40, n - 32, n - 24, n - 4]:  # count, kind, body, value (4 bytes of 0xFF: a NaN)
        var c = bytes.copy()
        for i in range(4):
            c[at + i] = 0xFF
        bad += Int(_refused(c^))
    s.eqi(bad, 4, "a wrong count, kind, body and a NaN are refused")
    s.finish()
