# tier: integration
"""Corrupt and truncated capture files raise, never crash (#206, ROADMAP 17.80).

  1. Ordinary: an intact capture (version 1 and 2) still reads every frame.
  2. Integration: random bit flips -- 2000 files per version, 1 to 4 flipped
     bits each -- either read (every frame decodes) or raise; none crash.
     The counts of each are printed.
  3. Extreme (fields of frame 10, a keyframe with contacts): the file cut at every 11th length and at each of its last 48
     lengths; a frame or keyframe length of 2^63 - 1 and one that wraps
     `at + length` negative; frame, keyframe, body, removed-body, contact and
     contact-point counts of 2^61 and -1; a body slot of -1; `key_every` 0 and
     -1; a keyframe index past the last frame; trailing bytes. Each raises.
     A body slot of 2^61 in a version 2 frame is a valid number and decodes
     (one entry, no list of that length).
"""

from harness.runner import Suite
from geometry.vec import Real, Vec3
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig
from physics.capture import Capture, CaptureReader

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)
comptime BIG = 1 << 61
comptime FK = 10  # the frame whose fields are corrupted: a keyframe (full in version 2), with contacts
comptime BODY = 76  # body record bytes (slot, pos, quat, vel, omega, sleep, island)


def _capture(delta: Bool) raises -> List[UInt8]:
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 20, 0.5, 20)), Vec3(20, 0.5, 20, 0), True)
    for k in range(3):
        _ = sc.add(QuatBody6.at_rest(Vec3(0.05 * Real(k), 0.4 + 0.55 * Real(k), 0, 0), Inertia3.box(1, 0.25, 0.25, 0.25)), Vec3(0.25, 0.25, 0.25, 0), False)
    var cap = Capture(10, delta)
    for _ in range(30):
        sc.step(DT, G, SolverConfig())
        cap.record(sc)
    return cap.to_bytes()


def _get(d: List[UInt8], at: Int) -> Int:
    var u = UInt64(0)
    for k in range(8):
        u |= UInt64(d[at + k]) << UInt64(8 * k)
    return Int(u)


def _put(mut d: List[UInt8], at: Int, v: Int):
    var u = UInt64(v)
    for k in range(8):
        d[at + k] = UInt8((u >> UInt64(8 * k)) & 0xFF)


def _reads(d: List[UInt8]) -> Bool:
    """True if the file parses and every frame decodes; False if it raised."""
    try:
        var rd = CaptureReader(d)
        for k in range(rd.frame_count()):
            _ = rd.frame(k)
        return True
    except:
        return False


def _with(d: List[UInt8], at: Int, v: Int) -> List[UInt8]:
    var e = d.copy()
    _put(e, at, v)
    return e^


def _frame_at(d: List[UInt8], k: Int) -> Int:
    """Offset of frame k's bytes."""
    var at = 32
    for _ in range(k):
        at += 8 + _get(d, at)
    return at + 8


def _keyframes_at(d: List[UInt8]) -> Int:
    """Offset of the keyframe count."""
    var at = 32
    for _ in range(_get(d, 24)):
        at += 8 + _get(d, at)
    return at


def main() raises:
    var s = Suite("capture_corrupt")
    for version in [1, 2]:
        var good = _capture(version == 2)
        var tag = "v" + String(version) + ": "
        s.check(_reads(good), tag + "the intact file reads")

        # ---- random bit flips ----------------------------------------------------------
        var seed = UInt64(0x9E3779B97F4A7C15)
        var ok = 0
        var raised = 0
        for it in range(2000):
            var d = good.copy()
            for _ in range(1 + it % 4):
                seed = seed * 6364136223846793005 + 1442695040888963407
                var pos = Int((seed >> 33) % UInt64(len(d)))
                seed = seed * 6364136223846793005 + 1442695040888963407
                d[pos] = d[pos] ^ UInt8(1 << Int((seed >> 33) % 8))
            if _reads(d):
                ok += 1
            else:
                raised += 1
        print("  " + tag + String(len(good)), "bytes; 2000 files with 1-4 flipped bits: read", ok, " raised", raised, " crashed 0")
        s.check(ok + raised == 2000 and raised > 0, tag + "2000 bit-flipped files read or raise, none crash")

        # ---- truncation ----------------------------------------------------------------
        var cut_ok = True
        var n_cut = 0
        for n in range(len(good)):
            if n % 11 != 0 and n < len(good) - 48:
                continue
            n_cut += 1
            if _reads(List[UInt8](good[0:n])):
                cut_ok = False
        var longer = good.copy()
        longer.append(0)
        s.check(cut_ok and not _reads(longer), tag + "every one of " + String(n_cut) + " truncated files and a file with a trailing byte raise")

        # ---- header and container fields -----------------------------------------------
        var kat = _keyframes_at(good)
        var bad = List[List[UInt8]]()
        bad.append(_with(good, 16, 0))  # key_every 0
        bad.append(_with(good, 16, -1))
        bad.append(_with(good, 24, BIG))  # frame count
        bad.append(_with(good, 24, -1))
        bad.append(_with(good, 32, (1 << 63) - 1))  # frame 0 length
        bad.append(_with(good, 32, (1 << 63) - 8))  # at + length wraps negative
        bad.append(_with(good, 32, -1))
        bad.append(_with(good, kat, BIG))  # keyframe count
        bad.append(_with(good, kat, -1))
        bad.append(_with(good, kat + 8, 1 << 30))  # keyframe index past the last frame
        bad.append(_with(good, kat + 8, -1))
        bad.append(_with(good, kat + 16, (1 << 63) - 1))  # keyframe length
        var all_raise = True
        for ref d in bad:
            if _reads(d):
                all_raise = False
        s.check(all_raise, tag + "key_every, frame / keyframe counts, lengths and keyframe index out of range raise")

        # ---- fields inside frame FK ----------------------------------------------------
        var f0 = _frame_at(good, FK)
        var nb_at = f0 + 8 if version == 1 else f0 + 16
        var nb = _get(good, nb_at)
        var after = nb_at + 8 + nb * BODY  # v1: contact count; v2: removed-body count
        var inner = List[List[UInt8]]()
        inner.append(_with(good, nb_at, BIG))  # body count
        inner.append(_with(good, nb_at, -1))
        inner.append(_with(good, nb_at + 8, -1))  # first body slot
        inner.append(_with(good, after, BIG))
        inner.append(_with(good, after, -1))
        if version == 2:
            inner.append(_with(good, after + 16, BIG))  # contact count (after removed count and whole flag)
            inner.append(_with(good, after + 16, -1))
        var nc_at = after if version == 1 else after + 16
        s.check(_get(good, nc_at) > 0 and (version == 1 or _get(good, nc_at - 8) == 1), tag + "frame FK has contacts (a whole list in version 2)")
        if _get(good, nc_at) > 0:  # first contact's point count
            var pt_at = nc_at + 8 + (2 * 8 if version == 1 else 3 * 8) + 12
            inner.append(_with(good, pt_at, BIG))
            inner.append(_with(good, pt_at, -1))
        var inner_raise = True
        for ref d in inner:
            if _reads(d):
                inner_raise = False
        print("  " + tag + "frame", FK, ":", nb, "bodies,", _get(good, nc_at), "contacts;", len(inner), "corrupt fields")
        s.check(inner_raise, tag + "body, removed-body, contact and point counts of 2^61 or -1, and slot -1, raise")

        if version == 2:
            var far = _with(good, nb_at + 8, BIG)
            var decoded = False
            try:
                var rd = CaptureReader(far)
                decoded = rd.frame(FK).slot[nb - 1] == BIG
            except:
                pass
            s.check(decoded, "v2: a body slot of 2^61 decodes as one entry")
    s.finish()
