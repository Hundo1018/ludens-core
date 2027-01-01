"""Scene serialization: exact save/load of a `ContactScene6[QuatBody6]`.

The format is a flat stream of space-separated INTEGER tokens (version tag
first); every float is stored as its raw f32 bit pattern (`to_bits`), so a
round trip is exact and a loaded scene continues BIT-IDENTICALLY -- which
requires saving everything dynamical, including the cross-frame warm-start
cache (`ContactConstraint` impulse accumulators + manifolds), joint accumulators, and
(audit F20) the contact-event stream's own state (`events_on`/
`_prev_keys`), so events continue identically too, not just rigid/soft
state.

`physics.solver6.write_state`/`read_state` decide WHICH fields make up a
snapshot and in what order (the solver's job, F5): they live next to
`ContactScene6` and walk its fields directly, so a new per-body list cannot
be added to the scene and forgotten here the way this module used to be
able to (it used to re-implement `add` by appending to each of
`ContactScene6`'s lists by hand). This module decides only HOW each field
is encoded, by implementing `physics.state_io.StateWriter`/`StateReader` --
it no longer touches scene lists directly at all.

The on-disk format is fixed at f32 bit patterns deliberately, independent of
`geometry.vec.WorldType`: it is a wire format, not the world's compute dtype,
and changing it would break every saved scene. `_fbits`/`_TextReader.rf`
assert at comptime that `WorldType == DType.float32`, so a future switch to
f64 fails the build here instead of silently truncating precision on
save/load.

Truncated or corrupt input raises (F20): `_TextReader` bounds-checks every
token read instead of indexing past the end, and `read_state` range-checks
every body/joint index it reads.
"""

from geometry.quat import Quat
from geometry.vec import Real, Vec3, WorldType, dot
from physics.contact6 import ContactEffect, ContactRule
from physics.rigid6 import Pose6, QuatBody6
from physics.softbody import SFace
from physics.solver6 import ContactScene6, StatePick, read_state, write_state, write_state_of
from collision.broadphase import BroadPhase
from collision.bp_dbvh import DbvhBroadPhase
from collision.collider_set import ShapeKind
from physics.state_io import StateWriter, StateReader

comptime _VERSION = 7
comptime _VERSION_HANDLES = 8
comptime _VERSION_SCALES = 9
comptime _VERSION_RULES = 10
comptime _VERSION_ROUNDS = 11
comptime _VERSION_SOFTS = 13
comptime _VERSION_SWITCHES = 12
"""Format 13 (#231) is format 12, whose switches may then all be off, followed by what format 7 leaves out of the soft
bodies (`_write_softs`): written when the scene has one.

Format 12 (#440) is format 7 followed by the handle block, the mass-scale block, the contact rules and the cylinders,
each of which may be empty here, and the scene-wide switches (`_write_switches`): written when one is on.

Format 11 (ROADMAP 17.43) is format 7 followed by the handle block, the mass-scale block and the contact rules, each
of which may be empty here, and the cylinders (`_write_rounds`): written when the scene has one.

Format 10 (ROADMAP 17.43) is format 7 followed by the handle block and the mass-scale block, each of which may be
empty here, and the contact rules (`_write_rules`): written when the scene has a rule.

Format 9 (ROADMAP 17.16) is format 7 followed by the handle block, which may be empty here, and the mass-scale block
(`_write_scales`): written when some body's mass was scaled in the last step (`SolverConfig.max_mass_ratio`).

Format 8 is format 7 followed by the handle block (`_write_handles`), written only when a body slot has been freed
at least once; a scene that never removed a body is written as 7, byte for byte as before. Both are read.

7 since ROADMAP 17.19 (active edges on by default): a mesh's flags and a
heightfield's active angle are written when they differ from what
`ColliderSet.add_trimesh` / `add_heightfield` set on load
(`ACTIVE_ANGLE_DEFAULT`), instead of when they differ from every edge
active; the layout is unchanged but an omitted entry now means the default.
6 since ROADMAP 17.19 (5): each cached contact pair carries its held report
load (`hold_jn` per point, `hold_jf`, `hold_span`, `hold_excess`,
`hold_excess_up`), so a loaded sleeping pair keeps reporting its resting load.
5 since ROADMAP 17.45 / 17.53: after the 17.50 contact-model block, the
kinematic meshes (body index, body-frame vertices, pose last placed at),
each mesh / heightfield's surface data (heightfield active-edge angle,
per-triangle material ids) and the material friction table -- without them
a restored kinematic platform mesh stopped following its body and a
heightfield lost its active-edge angle. Each joint also carries its
`ratio` (17.47 gear / pulley) after its accumulated impulses, and each
joint ext its D6 axis modes, ranges and row impulses after `acc_cone`.
4 since ROADMAP 17.48: after the island labels, per body the 17.29
gravity override, the 17.31 frozen motion type, the 17.48 parameters
(damping, gravity scale, locks, speed caps, accumulated force / torque,
sleep thresholds), each triangle mesh's 17.45 active-edge flags, the 17.29
joint break thresholds, the 17.2 angular drives and the 17.49 contact-report
flags and event peaks and the 17.47 joint exts, each block behind a
presence flag or count (a scene using none of them adds nine tokens).
3 since ROADMAP 17.85 / 17.16: the stream ends with the tier phase clock
(`step_index`), the tier table, the per-body tier plan and the island
labels. 2 since ROADMAP
17.0g-2: each body's fixed-size fields grew by
five tokens (`motion`, `friction`, `friction_combine`, `restitution_combine`,
`can_sleep` -- `physics.solver6.write_state`'s docstring), so a v1 snapshot
would silently misalign every read past that point rather than fail
cleanly. The version check below turns that into an explicit, early
rejection instead."""


def _fbits(f: Real) -> Int:
    comptime assert WorldType == DType.float32, (
        "physics/serialize.mojo's on-disk format is fixed at f32 bit"
        " patterns; a WorldType switch needs an explicit format migration,"
        " not a silent bit-width change"
    )
    return Int(Float32(f).to_bits())


struct _TextWriter(StateWriter, Movable, Deinitable):
    """Concrete `StateWriter`: accumulates the space-separated token stream
    `write_state` describes into `s`."""

    var s: String

    def __init__(out self):
        self.s = String()

    def wi(mut self, i: Int):
        self.s += String(i) + " "

    def wf(mut self, f: Real):
        self.s += String(_fbits(f)) + " "

    def wv(mut self, v: Vec3):
        self.wf(v[0])
        self.wf(v[1])
        self.wf(v[2])


struct _TextReader(StateReader, Movable, Deinitable):
    """Concrete `StateReader`: a bounds-checked cursor over the token
    stream. Every read raises instead of indexing past the end when the
    input is truncated (F20 -- the previous `_Reader.i` didn't)."""

    var toks: List[String]
    var at: Int

    def __init__(out self, data: String):
        self.toks = List[String]()
        for t in data.split(" "):
            if t.byte_length() > 0:
                self.toks.append(String(t))
        self.at = 0

    def ri(mut self) raises -> Int:
        if self.at >= len(self.toks):
            raise Error(
                "physics.serialize: truncated snapshot (expected another"
                " token at position " + String(self.at) + ")"
            )
        var v = atol(self.toks[self.at])
        self.at += 1
        return v

    def rf(mut self) raises -> Real:
        comptime assert WorldType == DType.float32, (
            "physics/serialize.mojo's on-disk format is fixed at f32 bit"
            " patterns; a WorldType switch needs an explicit format"
            " migration, not a silent bit-width change"
        )
        var u = UInt32(self.ri())
        return Real(Pointer(to=u).unsafe_bitcast[Float32]()[])

    def rv(mut self) raises -> Vec3:
        var x = self.rf()
        var y = self.rf()
        var z = self.rf()
        return Vec3(x, y, z, 0)


def _handles_differ[BP: BroadPhase](sc: ContactScene6[QuatBody6, BP]) -> Bool:
    for i in range(len(sc.bset.generation)):
        if sc.bset.generation[i] != 0 or sc.bset.gen_hwm[i] != 0:
            return True
    return sc.bset.gen_new != 0


def _write_handles[W: StateWriter, BP: BroadPhase](sc: ContactScene6[QuatBody6, BP], mut out: W):
    """Every slot whose generation is not that of a fresh slot: slot, generation, highest generation given out
    (`BodySet.gen_hwm`), the one an empty slot waits with counted in: for an empty slot both numbers are the same.
    Without it a `BodyId` held across a load went stale, and one of a removed body named the body that took its slot. The
    generation a new slot starts with (`BodySet.gen_new`), when it is not 0, is the entry one past the last slot."""
    var fresh = Int(sc.bset.gen_new)
    var n = 1 if fresh != 0 else 0
    for i in range(len(sc.bset.generation)):
        if sc.bset.generation[i] != 0 or sc.bset.gen_hwm[i] != 0:
            n += 1
    out.wi(n)
    for i in range(len(sc.bset.generation)):
        if sc.bset.generation[i] != 0 or sc.bset.gen_hwm[i] != 0:
            out.wi(i)
            out.wi(Int(sc.bset.generation[i]))
            out.wi(Int(max(sc.bset.generation[i], sc.bset.gen_hwm[i])))
    if fresh != 0:
        out.wi(len(sc.bset.generation))
        out.wi(fresh)
        out.wi(fresh)


def _read_handles[R: StateReader, BP: BroadPhase](mut sc: ContactScene6[QuatBody6, BP], mut r: R, least: Int) raises:
    var n = r.ri()
    var slots = len(sc.bset.generation)
    if n < least or n > slots + 1:
        raise Error("physics.serialize: corrupt snapshot (handle count)")
    var last = -1
    for _ in range(n):
        var i = r.ri()
        var g = r.ri()
        var hwm = r.ri()
        if i <= last or i > slots or g < 0 or g > hwm or hwm < 1 or hwm > 0xFFFFFFFF:
            raise Error("physics.serialize: corrupt snapshot (body generation)")
        last = i
        if i == slots:
            if g != hwm:
                raise Error("physics.serialize: corrupt snapshot (generation of new slots)")
            sc.bset.gen_new = UInt32(g)
            continue
        sc.bset.generation[i] = UInt32(g)
        if sc.bset.is_removed(i):
            if g != hwm:
                raise Error("physics.serialize: corrupt snapshot (generation of an empty slot)")
            hwm -= 1
        sc.bset.gen_hwm[i] = UInt32(hwm)


def _scales_differ[BP: BroadPhase](sc: ContactScene6[QuatBody6, BP]) -> Bool:
    for c in sc.bset.cscale:
        if c != 1:
            return True
    return False


def _write_scales[W: StateWriter, BP: BroadPhase](sc: ContactScene6[QuatBody6, BP], mut out: W):
    """Every body whose last step's mass scale is not 1: slot, scale (`BodySet.cscale`). The next step shrinks the
    impulses it inherits by old scale / new scale; without the old one a body that left a heavy stack right after a load
    kept impulses sized for the stack."""
    var n = 0
    for c in sc.bset.cscale:
        if c != 1:
            n += 1
    out.wi(n)
    for i in range(len(sc.bset.cscale)):
        if sc.bset.cscale[i] != 1:
            out.wi(i)
            out.wf(sc.bset.cscale[i])


def _read_scales[R: StateReader, BP: BroadPhase](mut sc: ContactScene6[QuatBody6, BP], mut r: R, least: Int) raises:
    var bodies = len(sc.bset.bodies)
    var n = r.ri()
    if n < least or n > bodies:
        raise Error("physics.serialize: corrupt snapshot (mass-scale count)")
    sc.bset.cscale = List[Real](length=bodies, fill=1)
    var last = -1
    for _ in range(n):
        var i = r.ri()
        var c = r.rf()
        if i <= last or i >= bodies or not (c > 0 and c < 1):
            raise Error("physics.serialize: corrupt snapshot (mass scale)")
        sc.bset.cscale[i] = c
        last = i


def _write_rules[W: StateWriter, BP: BroadPhase](sc: ContactScene6[QuatBody6, BP], mut out: W):
    """`ContactScene6.rules`: count, then per entry kind, body (-1 in a free one), direction, value. Free entries are
    written so that a rule keeps its index."""
    out.wi(len(sc.rules))
    for ref r in sc.rules:
        var p = r.effect.parts()
        out.wi(p[0])
        out.wi(r.body)
        out.wv(p[1])
        out.wf(p[2])


def _read_rules[R: StateReader, BP: BroadPhase](mut sc: ContactScene6[QuatBody6, BP], mut r: R, least: Int) raises:
    var n = r.ri()
    if n < least:
        raise Error("physics.serialize: corrupt snapshot (contact rule count)")
    for k in range(n):
        var kind = r.ri()
        var body = r.ri()
        var dir = r.rv()
        var value = r.rf()
        guard case .some(effect) = ContactEffect.from_parts(kind, dir, value) else:
            raise Error("physics.serialize: corrupt snapshot (contact rule kind)")
        if body < -1 or body >= len(sc.bset.bodies) or (body < 0 and k == n - 1) or (body >= 0 and sc.bset.is_removed(body)):
            raise Error("physics.serialize: corrupt snapshot (contact rule body)")
        if not (dot(dir, dir) < Real.max and abs(value) < Real.max):
            raise Error("physics.serialize: corrupt snapshot (contact rule value)")
        sc.rules.append(ContactRule(body, effect))


def _rounds[BP: BroadPhase](sc: ContactScene6[QuatBody6, BP]) -> List[Int]:
    """The bodies that are cylinders."""
    var out = List[Int]()
    for i in range(len(sc.bset.bodies)):
        if sc.colliders.round_radius(i) > 0:
            out.append(i)
    return out^


def _write_rounds[W: StateWriter, BP: BroadPhase](sc: ContactScene6[QuatBody6, BP], mut out: W):
    """Every body that is a cylinder: slot, radius (`HullShape.round_r`). Its vertices are in format 7, where it is a
    prism: loaded as one it rolled over its edges."""
    var ids = _rounds(sc)
    out.wi(len(ids))
    for i in ids:
        out.wi(i)
        out.wf(sc.colliders.round_radius(i))


def _read_rounds[R: StateReader, BP: BroadPhase](mut sc: ContactScene6[QuatBody6, BP], mut r: R, least: Int) raises:
    var n = r.ri()
    if n < least:
        raise Error("physics.serialize: corrupt snapshot (cylinder count)")
    var last = -1
    for _ in range(n):
        var i = r.ri()
        var x = r.rf()
        if i <= last or i >= len(sc.bset.bodies) or sc.colliders.shape[i] != ShapeKind.hull or not (x > 0 and x < Real.max):
            raise Error("physics.serialize: corrupt snapshot (cylinder)")
        sc.colliders.set_round_radius(i, x)
        last = i


def _write_switches[W: StateWriter, BP: BroadPhase](sc: ContactScene6[QuatBody6, BP], mut out: W):
    """The switches of the whole scene that the next step reads and format 7 has no place for."""
    out.wi(1 if sc.bset.load_stiffness else 0)


def _read_switches[R: StateReader, BP: BroadPhase](mut sc: ContactScene6[QuatBody6, BP], mut r: R, least: Int) raises:
    var on = r.ri()
    if on < least or on > 1:
        raise Error("physics.serialize: corrupt snapshot (switches)")
    if on == 1:
        sc.set_load_stiffness(True)


def _write_softs[W: StateWriter, BP: BroadPhase](sc: ContactScene6[QuatBody6, BP], mut out: W):
    """Per soft body: its outside (`SoftBody.faces`, without which bodies pass between its particles) and its sleep:
    asleep, time at rest, the bodies it touched, the bodies of its group and where they and the particles were."""
    out.wi(len(sc.softs))
    for s in range(len(sc.softs)):
        ref soft = sc.softs[s]
        out.wi(len(soft.faces))
        for f in soft.faces:
            out.wi(f.a)
            out.wi(f.b)
            out.wi(f.c)
        out.wi(1 if soft.asleep else 0)
        out.wf(soft.still)
        out.wi(len(soft.touched))
        for b in soft.touched:
            out.wi(b)
        out.wi(len(soft.near))
        for k in range(len(soft.near)):
            out.wi(soft.near[k])
            out.wv(soft.near_at[k].pos)
            var q = soft.near_at[k].rot
            out.wf(q.w)
            out.wf(q.x)
            out.wf(q.y)
            out.wf(q.z)
        out.wi(len(soft.mark))
        for x in soft.mark:
            out.wv(x)


def _read_softs[R: StateReader, BP: BroadPhase](mut sc: ContactScene6[QuatBody6, BP], mut r: R) raises:
    if r.ri() != len(sc.softs):
        raise Error("physics.serialize: corrupt snapshot (soft-body count)")
    var nb = len(sc.bset.bodies)
    for s in range(len(sc.softs)):
        ref soft = sc.softs[s]
        var np = len(soft.pts)
        var nf = r.ri()
        if nf < 0:
            raise Error("physics.serialize: corrupt snapshot (soft-body face count)")
        soft.faces.clear()
        for _ in range(nf):
            var a = r.ri()
            var b = r.ri()
            var c = r.ri()
            if min(a, min(b, c)) < 0 or max(a, max(b, c)) >= np:
                raise Error("physics.serialize: corrupt snapshot (soft-body face)")
            soft.faces.append(SFace(a, b, c))
        var asleep = r.ri()
        soft.still = r.rf()
        if asleep < 0 or asleep > 1 or not (soft.still >= 0 and soft.still < Real.max):
            raise Error("physics.serialize: corrupt snapshot (soft-body sleep)")
        soft.asleep = asleep == 1
        var nt = r.ri()
        if nt < 0 or nt > nb:
            raise Error("physics.serialize: corrupt snapshot (soft-body contacts)")
        for _ in range(nt):
            soft.touched.append(_body_index(r, nb))
        var nn = r.ri()
        if nn < 0 or nn > nb:
            raise Error("physics.serialize: corrupt snapshot (soft-body group)")
        for _ in range(nn):
            soft.near.append(_body_index(r, nb))
            var p = r.rv()
            var w = r.rf()
            var x = r.rf()
            var y = r.rf()
            var z = r.rf()
            soft.near_at.append(Pose6(p, Quat(x, y, z, w)))
        var nm = r.ri()
        if nm != 0 and nm != np:
            raise Error("physics.serialize: corrupt snapshot (soft-body rest places)")
        for _ in range(nm):
            soft.mark.append(r.rv())


def _body_index[R: StateReader](mut r: R, n: Int) raises -> Int:
    var b = r.ri()
    if b < 0 or b >= n:
        raise Error("physics.serialize: corrupt snapshot (body of a soft body)")
    return b


def _write_all[W: StateWriter, BP: BroadPhase](sc: ContactScene6[QuatBody6, BP], mut w: W):
    """The version and everything after it, in the lowest format that holds the scene."""
    var version = _VERSION
    if _handles_differ(sc):
        version = _VERSION_HANDLES
    if _scales_differ(sc):
        version = _VERSION_SCALES
    if len(sc.rules) > 0:
        version = _VERSION_RULES
    if len(_rounds(sc)) > 0:
        version = _VERSION_ROUNDS
    if sc.bset.load_stiffness:
        version = _VERSION_SWITCHES
    if len(sc.softs) > 0:
        version = _VERSION_SOFTS
    w.wi(version)
    write_state(sc, w)
    if version >= _VERSION_HANDLES:
        _write_handles(sc, w)
    if version >= _VERSION_SCALES:
        _write_scales(sc, w)
    if version >= _VERSION_RULES:
        _write_rules(sc, w)
    if version >= _VERSION_ROUNDS:
        _write_rounds(sc, w)
    if version >= _VERSION_SWITCHES:
        _write_switches(sc, w)
    if version >= _VERSION_SOFTS:
        _write_softs(sc, w)


def _read_all[R: StateReader, BP: BroadPhase](mut r: R) raises -> ContactScene6[QuatBody6, BP]:
    var version = r.ri()
    if version < _VERSION or version > _VERSION_SOFTS:
        raise Error("scene format version mismatch")
    var sc = ContactScene6[QuatBody6, BP]()
    read_state(sc, r)
    # a block that only the version's own block brings along may be empty
    if version >= _VERSION_HANDLES:
        _read_handles(sc, r, 1 if version == _VERSION_HANDLES else 0)
    if version >= _VERSION_SCALES:
        _read_scales(sc, r, 1 if version == _VERSION_SCALES else 0)
    if version >= _VERSION_RULES:
        _read_rules(sc, r, 1 if version == _VERSION_RULES else 0)
    if version >= _VERSION_ROUNDS:
        _read_rounds(sc, r, 1 if version == _VERSION_ROUNDS else 0)
    if version >= _VERSION_SWITCHES:
        _read_switches(sc, r, 1 if version == _VERSION_SWITCHES else 0)
    if version >= _VERSION_SOFTS:
        _read_softs(sc, r)
    return sc^


def scene_to_string[BP: BroadPhase](sc: ContactScene6[QuatBody6, BP]) raises -> String:
    var w = _TextWriter()
    _write_all(sc, w)
    return w.s.copy()


def scene_from_string[BP: BroadPhase = DbvhBroadPhase[3]](data: String) raises -> ContactScene6[QuatBody6, BP]:
    var r = _TextReader(data)
    return _read_all[BP=BP](r)


struct BinWriter(StateWriter, Movable, Deinitable):
    """Fixed-width binary `StateWriter` (ROADMAP 17.16): ints as 8 bytes,
    floats as their 4-byte f32 bit pattern, little-endian. Fixed widths keep
    every field at the same offset from one snapshot to the next while the
    scene's shape is unchanged, which is what makes an XOR delta against the
    previous snapshot mostly zeros (`gameplay.netcode.delta_encode`)."""

    var b: List[UInt8]

    def __init__(out self):
        self.b = List[UInt8]()

    def wi(mut self, i: Int):
        var u = UInt64(i)
        for k in range(8):
            self.b.append(UInt8((u >> UInt64(8 * k)) & 0xFF))

    def wf(mut self, f: Real):
        var u = UInt32(_fbits(f))
        for k in range(4):
            self.b.append(UInt8((u >> UInt32(8 * k)) & 0xFF))

    def wv(mut self, v: Vec3):
        self.wf(v[0])
        self.wf(v[1])
        self.wf(v[2])


struct BinReader(StateReader, Movable, Deinitable):
    var d: List[UInt8]
    var at: Int

    def __init__(out self, var data: List[UInt8]):
        self.d = data^
        self.at = 0

    def ri(mut self) raises -> Int:
        if self.at + 8 > len(self.d):
            raise Error("physics.serialize: truncated binary snapshot")
        var u = UInt64(0)
        for k in range(8):
            u |= UInt64(self.d[self.at + k]) << UInt64(8 * k)
        self.at += 8
        return Int(u)

    def rf(mut self) raises -> Real:
        if self.at + 4 > len(self.d):
            raise Error("physics.serialize: truncated binary snapshot")
        var u = UInt32(0)
        for k in range(4):
            u |= UInt32(self.d[self.at + k]) << UInt32(8 * k)
        self.at += 4
        return Real(Pointer(to=u).unsafe_bitcast[Float32]()[])

    def rv(mut self) raises -> Vec3:
        var x = self.rf()
        var y = self.rf()
        var z = self.rf()
        return Vec3(x, y, z, 0)


def scene_to_bytes[BP: BroadPhase](sc: ContactScene6[QuatBody6, BP]) -> List[UInt8]:
    """Exact binary snapshot (same fields and guarantees as `scene_to_string`)."""
    var w = BinWriter()
    _write_all(sc, w)
    return w.b.copy()


def scene_from_bytes[BP: BroadPhase = DbvhBroadPhase[3]](var data: List[UInt8]) raises -> ContactScene6[QuatBody6, BP]:
    var r = BinReader(data^)
    return _read_all[BP=BP](r)


def keep_bodies[BP: BroadPhase](sc: ContactScene6[QuatBody6, BP], var slots: List[Int]) raises -> ContactScene6[QuatBody6, BP]:
    """A new scene with only the live bodies `slots`, body `slots[k]` in slot k, their contact rules, and the joints and
    drives between them: what a snapshot of just those bodies loads as. It starts cold and awake (`StatePick`). Every
    slot, those not used yet included, gets a generation that `sc` never gave out, so no `BodyId` of `sc` names a body of
    the new scene. Counters and logs are not in a snapshot and so not in the result."""
    var gen = sc.bset.gen_new
    for i in range(len(sc.bset.generation)):
        gen = max(gen, sc.bset.generation[i], sc.bset.gen_hwm[i])
    if gen == UInt32.max:
        raise Error("keep_bodies: out of body generations")
    gen += 1
    var pick = StatePick(sc, slots^)
    var w = BinWriter()
    write_state_of(sc, pick, w)
    var r = BinReader(w.b.copy())
    var out = ContactScene6[QuatBody6, BP]()
    read_state(out, r)
    for i in _rounds(sc):
        if pick.to[i] >= 0:
            out.colliders.set_round_radius(pick.to[i], sc.colliders.round_radius(i))
    for rule in sc.rules:
        if rule.body >= 0 and pick.to[rule.body] >= 0:
            _ = out.add_contact_rule(ContactRule(pick.to[rule.body], rule.effect))
    for i in range(len(out.bset.generation)):
        out.bset.generation[i] = gen
        out.bset.gen_hwm[i] = gen
    out.bset.gen_new = gen
    if sc.bset.load_stiffness:
        out.set_load_stiffness(True)
    return out^
