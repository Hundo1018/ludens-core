# tier: integration
"""A snapshot keeps the mass scales of `SolverConfig.max_mass_ratio` (ROADMAP 17.16).

A light body under (or holding) a heavy one is solved with a larger mass, and when it leaves the heavy one the impulses it
inherits shrink by old scale / new scale. A world that is saved, loaded and then loses the heavy body in the next step
must shrink them by the same factor as the world that was never saved."""

from harness.runner import Suite
from geometry.vec import Real, Vec3
from physics.joints6 import JointKind, Joint6
from physics.rigid6 import Inertia3, QuatBody6
from physics.serialize import scene_from_bytes, scene_from_string, scene_to_bytes, scene_to_string
from physics.solver6 import BodyId, ContactScene6

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)


def _box(mut sc: ContactScene6[QuatBody6], x: Real, y: Real, m: Real, h: Real, fixed: Bool = False) raises -> BodyId:
    return sc.add(QuatBody6.at_rest(Vec3(x, y, 0, 0), Inertia3.box(m, h, h, h)), Vec3(h, h, h, 0), fixed)


def _let_go(mut sc: ContactScene6[QuatBody6], heavy: BodyId, kind: Int) raises:
    if kind == 0:
        sc.remove_body(heavy)
    else:
        sc.joints[1].kind = JointKind.broken


def _same(a: ContactScene6[QuatBody6], b: ContactScene6[QuatBody6]) -> Bool:
    return scene_to_bytes(a) == scene_to_bytes(b)


def main() raises:
    var s = Suite("snapshot_scales")

    # 1000 kg on 1 kg, resting and hanging, three offsets; the heavy one goes right after the load
    for kind in range(2):
        var name = " (resting)" if kind == 0 else " (hanging)"
        var scaled = True
        var binary = True
        var text = True
        for k in range(3):
            var sc = ContactScene6[QuatBody6]()
            var heavy: BodyId
            if kind == 0:
                _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 5, 0.5, 5)), Vec3(5, 0.5, 5, 0), True)
                _ = _box(sc, 0, 0.2, 1, 0.2)
                heavy = _box(sc, Real(k) * 0.03, 0.9, 1000, 0.5)
            else:
                var top = _box(sc, 0, 5, 1, 0.1, True)
                var link = _box(sc, Real(k) * 0.1, 4, 1, 0.1)
                heavy = _box(sc, 0, 3, 1000, 0.3)
                _ = sc.add_joint(Joint6.ball(top.index(), link.index(), Vec3(0, -0.5, 0, 0), Vec3(0, 0.5, 0, 0)))
                _ = sc.add_joint(Joint6.ball(link.index(), heavy.index(), Vec3(0, -0.5, 0, 0), Vec3(0, 0.5, 0, 0)))
            for _ in range(25):
                sc.step_soft(DT, G)
            scaled = scaled and min(sc.bset.cscale[0], min(sc.bset.cscale[1], sc.bset.cscale[2])) < 0.02
            var b = scene_from_bytes(scene_to_bytes(sc))
            var t = scene_from_string(scene_to_string(sc))
            binary = binary and _same(sc, b)
            text = text and _same(sc, t)
            _let_go(sc, heavy, kind)
            _let_go(b, heavy, kind)
            _let_go(t, heavy, kind)
            for _ in range(30):
                sc.step_soft(DT, G)
                b.step_soft(DT, G)
                t.step_soft(DT, G)
                binary = binary and _same(sc, b)
                text = text and _same(sc, t)
        s.check(scaled, "the light body's mass is scaled when the snapshot is taken" + name)
        s.check(binary, "binary: 30 steps after the heavy body is let go are bit-identical" + name)
        s.check(text, "text: the same" + name)

    # nothing scaled: the older formats, and their bytes, stay
    var plain = ContactScene6[QuatBody6]()
    _ = plain.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 5, 0.5, 5)), Vec3(5, 0.5, 5, 0), True)
    _ = _box(plain, 0, 0.2, 1, 0.2)
    var second = _box(plain, 0, 0.6, 1, 0.2)
    for _ in range(25):
        plain.step_soft(DT, G)
    s.eqi(Int(scene_to_bytes(plain)[0]), 7, "equal masses: format 7")
    plain.remove_body(second)
    s.eqi(Int(scene_to_bytes(plain)[0]), 8, "and a freed slot: format 8")

    # damaged: every cut inside the new block, and scales no step can give
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 5, 0.5, 5)), Vec3(5, 0.5, 5, 0), True)
    _ = _box(sc, 0, 0.2, 1, 0.2)
    _ = _box(sc, 0, 0.9, 1000, 0.5)
    for _ in range(25):
        sc.step_soft(DT, G)
    var bytes = scene_to_bytes(sc)
    s.eqi(Int(bytes[0]), 9, "a scaled body: format 9")
    var refused = 0
    for cut in range(len(bytes) - 28, len(bytes)):  # handle count 8, scale count 8, one entry 12
        var part = List[UInt8]()
        for i in range(cut):
            part.append(bytes[i])
        try:
            _ = scene_from_bytes(part^)
        except:
            refused += 1
    s.eqi(refused, 28, "a cut inside the block is refused")
    refused = 0
    for bad in [Real(0), Real(-0.5), Real(1), Real(7), Real(0) / Real(0)]:
        sc.bset.cscale[1] = bad
        if bad == 1:
            sc.bset.cscale[1] = 1.5
        try:
            _ = scene_from_bytes(scene_to_bytes(sc))
        except:
            refused += 1
    s.eqi(refused, 5, "zero, negative, above one and NaN are refused")
    s.finish()
