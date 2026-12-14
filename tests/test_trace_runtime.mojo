# tier: unit  (override: runs tests/probes/trace_on_probe.mojo as a subprocess; the probe steps a physics scene)
"""Trace switches that need `-D LUDENS_TRACE` (ROADMAP 17.80).

The test suite builds without tracing, where every span is compiled out, so
this test runs `tests/probes/trace_on_probe.mojo` with `-D LUDENS_TRACE` and
`-D ASSERT=all` in a subprocess and passes if the probe does. The probe
checks the run-time `enabled` switch on a real solver step, nesting across
a mid-span toggle, ring mode, counter (`C`) events in the Chrome export and
the `TRACE_DROPPED` counter. For the on/off parity of 17.10 this file
steps a falling 64-box pile in the default (untraced) build and hands the
snapshot hash to the probe in `TRACE_PARITY_HASH`; the probe runs the same
scene traced and compares.
"""

from std.python import Python
from harness.runner import Suite
from geometry.vec import Real, Vec3
from physics.rigid6 import QuatBody6, Inertia3
from physics.solver6 import ContactScene6
from physics.solver_config import SolverConfig
from physics.serialize import scene_to_bytes


def _pile_hash() raises -> UInt64:
    """Same scene as `_pile_hash` in tests/probes/trace_on_probe.mojo."""
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -0.5, 0, 0), Inertia3.box(1, 6, 0.5, 6)), Vec3(6, 0.5, 6, 0), True)
    for i in range(64):
        var x = Real(i % 4) * 0.55 - 0.8 + Real((i // 16) % 2) * 0.1
        var z = Real((i // 4) % 4) * 0.55 - 0.8
        _ = sc.add(QuatBody6.at_rest(Vec3(x, 0.3 + Real(i // 16) * 0.5, z, 0), Inertia3.box(1, 0.2, 0.2, 0.2)), Vec3(0.2, 0.2, 0.2, 0), False)
    var cfg = SolverConfig()
    for _ in range(120):
        sc.step(1.0 / 60.0, Vec3(0, -9.8, 0, 0), cfg)
    var h: UInt64 = 14695981039346656037
    for b in scene_to_bytes(sc):
        h = (h ^ UInt64(b)) * 1099511628211
    return h


def main() raises:
    var s = Suite("trace_runtime")
    var sp = Python.import_module("subprocess")
    var os = Python.import_module("os")
    var platform = Python.import_module("platform")
    # the same CPU choice as scripts/run_tests.sh: LUDENS_TARGET_CPU if set,
    # x86-64 on x86-64, neoverse-n1 on linux-aarch64, the host CPU elsewhere.
    # It must match the CPU this file was built for: the probe compares its
    # snapshot hash with the one computed here, and FMA changes the bits.
    var args = Python.list("mojo", "run")
    var cpu = String(os.environ.get("LUDENS_TARGET_CPU", ""))
    var machine = String(platform.machine())
    if cpu == "" and machine == "x86_64":
        cpu = "x86-64"
    elif cpu == "" and machine == "aarch64" and String(platform.system()) == "Linux":
        cpu = "neoverse-n1"
    if cpu != "":
        _ = args.append("--target-cpu")
        _ = args.append(cpu)
    for a in ["-D", "LUDENS_TRACE", "-D", "ASSERT=all", "-I", "build", "tests/probes/trace_on_probe.mojo"]:
        _ = args.append(a)
    var env = os.environ.copy()
    env["TRACE_PARITY_HASH"] = String(_pile_hash())
    var r = sp.run(args, capture_output=True, text=True, env=env)
    # indented so the probe's own "[PASS]" line is not read as a suite result
    for line in String(r.stdout).strip().split("\n"):
        print("  probe:", line)
    if Int(py=r.returncode) != 0:
        print(String(r.stderr))
    s.check(Int(py=r.returncode) == 0, "the -D LUDENS_TRACE probe passes")
    s.finish()
