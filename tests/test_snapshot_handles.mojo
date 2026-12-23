# tier: integration
"""Body handles across a save and a load (issue: a snapshot dropped the generation of reused slots).

A `BodyId` is a slot and a generation. A load must give back the generations: a handle to a live body stays valid, a
handle to a removed body stays dead (it must not name the body that took its slot), and the next reuse of a slot gives
the handle the unsaved world gives."""

from harness.runner import Suite
from geometry.vec import Real, Vec3
from embed.world import EmbedWorld
from physics.rigid6 import Inertia3, QuatBody6
from physics.serialize import scene_from_bytes, scene_from_string, scene_to_bytes, scene_to_string
from physics.solver6 import ContactScene6


def _box(mut w: EmbedWorld, x: Real) raises -> Int64:
    return w.add_box(Vec3(x, 3, 0, 0), Vec3(0.5, 0.5, 0.5, 0), 1.0, False)


def _reload(w: EmbedWorld) raises -> EmbedWorld:
    var v = EmbedWorld(1.0 / 60.0, Vec3(0, -9.81, 0, 0))
    v.load(w.save())
    return v^


def main() raises:
    var s = Suite("snapshot_handles")
    var w = EmbedWorld(1.0 / 60.0, Vec3(0, -9.81, 0, 0))
    _ = w.add_box(Vec3(0, -0.5, 0, 0), Vec3(20, 0.5, 20, 0), 0.0, True)
    var old = _box(w, 0)
    var other = _box(w, 5)
    w.remove(old)
    var hole = _reload(w)
    s.check(not hole.is_alive(old) and hole.is_alive(other), "a removed body's handle stays dead after a load (slot empty)")
    s.check(_box(hole, 0) == old + (Int64(1) << 32), "the empty slot is reused with the next generation")
    var new = _box(w, 0)
    w.set_user(new, 42)
    var v = _reload(w)
    s.check(v.is_alive(new) and not v.is_alive(old), "slot reused: the new handle lives, the old one stays dead")
    s.check(v.get_user(new) == 42 and v.find_user(42) == new, "user data of a body in a reused slot comes back")
    s.check(v.hash() == w.hash(), "save -> load -> hash is the same number")

    # 200 rounds of removing and adding on both; every handle and hash stays equal
    var same = True
    var hs = w.bodies()
    for k in range(200):
        var h = hs[1 + k % 2]
        w.remove(h)
        v.remove(h)
        if k % 7 == 0:
            v = _reload(v)
        var a = _box(w, Real(k % 3))
        same = same and a == _box(v, Real(k % 3)) and not v.is_alive(h)
        hs = w.bodies()
        same = same and hs == v.bodies()
    s.check(same and w.hash() == v.hash(), "200 rounds of remove and add, reloaded every 7th: same handles, same hash")
    s.check(Int(hs[1] >> 32) + Int(hs[2] >> 32) == 201, "the generations count every reuse")

    # an undo puts a body back under its old handle; the generation it used up stays used after a load too
    var u = EmbedWorld(1.0 / 60.0, Vec3(0, -9.81, 0, 0))
    var b = _box(u, 0)
    u.remove(b)
    u.reserve_slot(b)
    s.check(_box(u, 0) == b, "a reserved slot gives the old handle back")
    var x = _reload(u)
    u.remove(b)
    x.remove(b)
    s.check(_box(u, 0) == _box(x, 0), "after a load the next reuse gives the handle the unsaved world gives")

    # remove then put back: the world is the one before the remove, byte for byte, however often; a generation counts as
    # used only once a body was given it
    var z = EmbedWorld(1.0 / 60.0, Vec3(0, -9.81, 0, 0))
    var zs = List[Int64]()
    for k in range(5):
        zs.append(_box(z, Real(k) * 2))
    z.remove(zs[2])
    zs[2] = _box(z, 4)  # slot 2 on its second life, the others on their first
    var before = z.save()
    var equal = True
    for k in range(50):
        var h = zs[k % 5]
        z.remove(h)
        if k % 3 == 0:
            z = _reload(z)  # loaded while the slot is empty: its generation is one above the highest given out
        z.reserve_slot(h)
        equal = equal and _box(z, Real(k % 5) * 2) == h and z.save() == before
    s.check(equal, "50 removes put back, every third loaded while empty: the same snapshot each time")
    z.remove(zs[2])
    var later = _box(z, 4)
    s.check(later != zs[2] and not z.is_alive(zs[2]), "after them a new body in the slot does not get the old handle")
    z.remove(later)
    z.reserve_slot(zs[2])
    s.check(_box(z, 4) == zs[2] and z.save() != before, "a slot that did give out a newer handle keeps that")
    z.remove(zs[2])
    s.check(_box(z, 4) == later + (Int64(1) << 32), "and the next body gets the generation after the newest one")

    # the scene's own two encodings
    var sc = ContactScene6[QuatBody6]()
    var one = sc.add_sphere(QuatBody6.at_rest(Vec3(0, 1, 0, 0), Inertia3.sphere(1, 0.5)), 0.5, False)
    var plain = scene_to_bytes(sc)
    sc.remove_body(one)
    var two = sc.add_sphere(QuatBody6.at_rest(Vec3(0, 1, 0, 0), Inertia3.sphere(1, 0.5)), 0.5, False)
    var bytes = scene_to_bytes(sc)
    var from_b = scene_from_bytes(bytes.copy())
    var from_s = scene_from_string(scene_to_string(sc))
    s.check(from_b.bset.is_valid(two) and not from_b.bset.is_valid(one), "binary: the generation comes back")
    s.check(from_s.bset.is_valid(two) and not from_s.bset.is_valid(one), "text: the generation comes back")
    var refused = 0
    for cut in range(len(plain), len(bytes)):
        var part = List[UInt8]()
        for i in range(cut):
            part.append(bytes[i])
        try:
            _ = scene_from_bytes(part^)
        except:
            refused += 1
    s.check(len(bytes) > len(plain) and refused == len(bytes) - len(plain), "a snapshot cut inside the generations is refused")

    # an empty slot whose next generation is not the one after the highest it gave out: a later body would get the handle
    # of an earlier one
    sc.remove_body(two)
    s.check(sc.bset.generation[0] == 2 and sc.bset.gen_hwm[0] == 1, "two bodies were in the slot; it waits with the third generation")
    var third = scene_from_bytes(scene_to_bytes(sc))
    s.check(third.bset.generation[0] == 2 and third.bset.gen_hwm[0] == 1, "and still does after a load")
    sc.bset.gen_hwm[0] = 5
    try:
        _ = scene_from_bytes(scene_to_bytes(sc))
        s.check(False, "an empty slot that would give out an old generation is refused")
    except e:
        s.check("empty slot" in String(e), "an empty slot that would give out an old generation is refused")
    s.finish()
