# tier: integration  (override: drives the f32 and f64 builds as subprocesses; the probe it runs exercises physics only)
"""The f64 world scalar (ROADMAP 17.8): the whole engine builds with
`WorldType = float64`, and the f64 and f32 builds agree in a small world.

1. `scripts/build_f64.sh` precompiles every package into build64/ (about a
   minute) -- the parameterisation is real, not just declared.
2. `benchmarks/large_world/probe.mojo` under build64/ reports float64, and a
   0.5 m/s body 1e7 m out travels 0.5 m to within 1 um (f32 cannot move it
   at all there, see test_large_world).
3. Small world: f32 and f64 builds give the same slow-mover travel (< 10 um)
   and a settling stack's top box within 2 mm after 4 s (stacking contact
   resolution amplifies rounding differences; 0.9 mm measured).
4. `test_diff_boxes_grad`, `test_diff_restitution`, `test_diff_joints` and `test_impact_time` run again with 64-bit numbers: the
   gradients of the differentiable solver against differences too small for f32 (17.84).
"""

from std.python import Python, PythonObject
from harness.runner import Suite


def mojo_run(sp: PythonObject, flags: PythonObject, *args: String) raises -> PythonObject:
    """`mojo run` with the flags this test itself was compiled with (scripts/target_flags.py)."""
    var cmd = Python.list("mojo", "run")
    cmd.extend(flags)
    for a in args:
        cmd.append(a)
    return sp.run(cmd, capture_output=True, text=True)


def probe(sp: PythonObject, flags: PythonObject, build: String, mode: String, d: String) raises -> List[String]:
    var r = mojo_run(sp, flags, "-I", build, "benchmarks/large_world/probe.mojo", mode, d)
    if Int(py=r.returncode) != 0:
        raise Error("probe failed (" + build + "): " + String(r.stderr))
    var lines = List(String(r.stdout).strip().split("\n"))
    var out = List[String]()
    for f in String(lines[len(lines) - 1]).split(" "):
        out.append(String(f))
    return out^


def main() raises:
    var s = Suite("world_f64")
    var sp = Python.import_module("subprocess")
    Python.add_to_path("scripts")
    var flags = Python.import_module("target_flags").target_flags()
    var r = sp.run(Python.list("bash", "scripts/build_f64.sh"), capture_output=True, text=True)
    s.check(Int(py=r.returncode) == 0, "every package precompiles with WorldType = float64")
    if Int(py=r.returncode) != 0:
        print(String(r.stdout), String(r.stderr))
        s.finish()
        return
    var far = probe(sp, flags, "build64", "slow", "10000000")
    s.check(far[0] == "float64", "build64 runs with a float64 world scalar")
    s.check(Float64(far[1]) < 1e-6, "f64: 0.5 m/s body at 1e7 m travels 0.5 m (error " + far[1] + " m)")
    var s32 = probe(sp, flags, "build", "slow", "0")
    var s64 = probe(sp, flags, "build64", "slow", "0")
    s.check(s32[0] == "float32" and Float64(s32[1]) < 1e-5 and Float64(s64[1]) < 1e-5, "small world: both builds move the slow body 0.5 m (f32 " + s32[1] + ", f64 " + s64[1] + ")")
    var k32 = probe(sp, flags, "build", "stack", "0")
    var k64 = probe(sp, flags, "build64", "stack", "0")
    var dp = Float64(0)
    for i in range(1, 4):
        dp = max(dp, abs(Float64(k32[i]) - Float64(k64[i])))
    # Printed to the nanometre: the f64 side varies in its last bits between
    # runs (~4e-17 m observed), which is noise, not a behaviour change.
    print("  settling stack, top box |f32 - f64|:", Int(dp * 1e9 + 0.5), "nm")
    for name in ["test_diff_boxes_grad", "test_diff_restitution", "test_diff_joints", "test_impact_time"]:
        var g = mojo_run(sp, flags, "-I", "build64", "tests/" + String(name) + ".mojo")
        if Int(py=g.returncode) != 0:
            print(String(g.stdout), String(g.stderr))
        s.check(Int(py=g.returncode) == 0 and "64 bits" in String(g.stdout), "gradients are the derivative to 1e-6 (" + String(name) + " with 64-bit numbers)")
    s.check(dp < 2e-3, "small world: f32 and f64 stacks agree within 2 mm")
    s.finish()
