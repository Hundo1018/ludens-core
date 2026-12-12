# tier: integration
"""Corrupt and truncated scene snapshots raise, never crash (#207).

`scene_from_bytes` restores capture keyframes (`capture.verify`) and save
games (`gameplay/save.mojo`), so a damaged file must give an `Error`.

  1. Ordinary: three intact snapshots (A: boxes, sphere, capsule, hull,
     compound, ball joint, angular drive; B: triangle mesh, heightfield, boxes,
     soft body; C: hinge with limits, motor, spring and break thresholds, a
     D6 joint with locked and limited axes) load and step on.
  2. Integration: 250 files per scene with 1 to 4 flipped bits; each one
     either loads and takes 10 steps, or raises. None crash. The counts are
     printed.
  3. Extreme: each snapshot cut at every 17th length and each of its last 32
     lengths; the body count set to 2^61 and to -1; the version set to 0.
     Each raises.
"""

from harness.runner import Suite
from geometry.vec import Real, Vec3
from geometry.quat import Quat
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig
from physics.joints6 import Joint6, AngularDrive
from physics.joint_ext import MOTOR_VELOCITY, D6_LOCKED, D6_LIMITED
from physics.softbody import SoftBody
from physics.serialize import scene_to_bytes, scene_from_bytes
from collision.collider_set import CompoundSpec

comptime DT: Real = 1.0 / 60.0
comptime G = Vec3(0, -9.8, 0, 0)


def _box(mut sc: ContactScene6[QuatBody6], p: Vec3, h: Real = 0.25) -> Int:
    return sc.add(QuatBody6.at_rest(p, Inertia3.box(1, h, h, h)), Vec3(h, h, h, 0), False).index()


def _scene(kind: Int) raises -> ContactScene6[QuatBody6]:
    var sc = ContactScene6[QuatBody6]()
    if kind != 1:
        _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 20, 0.5, 20)), Vec3(20, 0.5, 20, 0), True)
    if kind == 0:
        for k in range(3):
            _ = _box(sc, Vec3(0.05 * Real(k), 0.4 + 0.55 * Real(k), 0, 0))
        _ = sc.add_sphere(QuatBody6.at_rest(Vec3(2, 0.3, 0, 0), Inertia3.sphere(1, 0.3)), 0.3, False)
        _ = sc.add_capsule(QuatBody6.at_rest(Vec3(-2, 0.6, 0, 0), Inertia3.sphere(1, 0.3)), 0.2, 0.3, False)
        var hv: List[Real] = [-0.3, -0.3, -0.3, 0.3, -0.3, -0.3, -0.3, 0.3, -0.3, 0.3, 0.3, -0.3,
                              -0.3, -0.3, 0.3, 0.3, -0.3, 0.3, -0.3, 0.3, 0.3, 0.3, 0.3, 0.3]
        _ = sc.add_hull(QuatBody6.at_rest(Vec3(0, 0.4, 2, 0), Inertia3.box(1, 0.3, 0.3, 0.3)), hv^, False)
        _ = sc.add_joint(Joint6.ball(1, 2, Vec3(0, 0.25, 0, 0), Vec3(0, -0.25, 0, 0)))
        _ = sc.add_drive(AngularDrive.make(2, 3, Quat.identity(), 2, 1, 10))
        var spec = CompoundSpec()
        spec.box(Vec3(0.2, 0.1, 0.1, 0), Vec3(0, 0, 0, 0))
        spec.sphere(0.15, Vec3(0.3, 0, 0, 0))
        _ = sc.add_compound(QuatBody6.at_rest(Vec3(-2, 0.5, 2, 0), Inertia3.box(1, 0.3, 0.3, 0.3)), spec, 100, False)
    elif kind == 1:
        var mv: List[Real] = [-5, 0, -5, 5, 0, -5, 5, 0, 5, -5, 0, 5]
        var mi: List[Int] = [0, 2, 1, 0, 3, 2]
        _ = sc.add_trimesh(QuatBody6.at_rest(Vec3(0, 0, 0, 0), Inertia3.box(0, 1, 1, 1)), mv, mi)
        var hh = List[Real]()
        for k in range(16):
            hh.append(0.05 * Real(k % 3))
        _ = sc.add_heightfield(QuatBody6.at_rest(Vec3(8, 0, 0, 0), Inertia3.box(0, 1, 1, 1)), hh, 4, 4, 1.0)
        _ = _box(sc, Vec3(0, 0.5, 0, 0))
        _ = _box(sc, Vec3(9, 0.8, 1, 0))
        _ = sc.add_soft(SoftBody.box_lattice(Vec3(2, 0.5, 0, 0), Vec3(0.2, 0.2, 0.2, 0), 3, 1.0, 0))
    else:
        var a = _box(sc, Vec3(0, 1.5, 0, 0))
        var b = _box(sc, Vec3(0.6, 1.5, 0, 0))
        var c = _box(sc, Vec3(1.2, 1.5, 0, 0))
        var h = sc.add_joint(Joint6.hinge(a, b, Vec3(0.3, 0, 0, 0), Vec3(-0.3, 0, 0, 0), Vec3(0, 0, 1, 0)))
        sc.set_joint_limits(h, -0.5, 0.5)
        sc.set_joint_motor(h, MOTOR_VELOCITY, 1.0, 5.0)
        sc.set_joint_spring(h, 2, 0.5, 0)
        sc.set_joint_break(h, 1e4, 1e4)
        var d = sc.add_joint(Joint6.d6(b, c, Vec3(0.3, 0, 0, 0), Vec3(-0.3, 0, 0, 0)))
        for ax in range(6):
            sc.set_d6_axis(d, ax, D6_LOCKED if ax < 3 else D6_LIMITED, -0.2, 0.2)
    for _ in range(20):
        sc.step(DT, G, SolverConfig())
    return sc^


def _loads(var d: List[UInt8]) -> Bool:
    """True if the snapshot loads and steps 10 times, False if it raised."""
    try:
        var sc = scene_from_bytes(d^)
        for _ in range(10):
            sc.step(DT, G, SolverConfig())
        return True
    except:
        return False


def _with(d: List[UInt8], at: Int, v: Int) -> List[UInt8]:
    var e = d.copy()
    var u = UInt64(v)
    for k in range(8):
        e[at + k] = UInt8((u >> UInt64(8 * k)) & 0xFF)
    return e^


def main() raises:
    var s = Suite("snapshot_corrupt")
    var names: List[String] = ["A (rigid shapes, joint, drive, compound)", "B (mesh, heightfield, soft body)", "C (hinge ext, D6)"]
    for kind in range(3):
        var good = scene_to_bytes(_scene(kind))
        var tag = names[kind] + ": "
        s.check(_loads(good.copy()), tag + "the intact snapshot loads and steps")
        var seed = UInt64(0xD1B54A32D192ED03) + UInt64(kind)
        var ok = 0
        var raised = 0
        for it in range(250):
            var d = good.copy()
            for _ in range(1 + it % 4):
                seed = seed * 6364136223846793005 + 1442695040888963407
                var pos = Int((seed >> 33) % UInt64(len(d)))
                seed = seed * 6364136223846793005 + 1442695040888963407
                d[pos] = d[pos] ^ UInt8(1 << Int((seed >> 33) % 8))
            if _loads(d^):
                ok += 1
            else:
                raised += 1
        print("  " + tag + String(len(good)), "bytes; 250 files with 1-4 flipped bits: loaded and stepped", ok, " raised", raised, " crashed 0")
        s.check(ok + raised == 250 and raised > 0, tag + "250 bit-flipped snapshots load or raise, none crash")
        var cut_ok = True
        var n_cut = 0
        for n in range(len(good)):
            if n % 17 != 0 and n < len(good) - 32:
                continue
            n_cut += 1
            if _loads(List[UInt8](good[0:n])):
                cut_ok = False
        s.check(cut_ok, tag + "all " + String(n_cut) + " truncated snapshots raise")
        s.check(
            not _loads(_with(good, 8, 1 << 61)) and not _loads(_with(good, 8, -1)) and not _loads(_with(good, 0, 0)),
            tag + "body count 2^61 / -1 and version 0 raise",
        )
    s.finish()
