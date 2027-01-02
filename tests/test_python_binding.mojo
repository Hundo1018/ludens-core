# tier: integration
"""Python bindings, tested as a client would use them (ROADMAP 17.21).

1. `python/build_wheel.py` builds the wheel (library + bundled Mojo runtime,
   RUNPATH rewritten to `$ORIGIN`).
2. A fresh venv (system python3 when present) installs it with
   `pip install --no-index`: no repo path, no `-I build`.
3. `python/tests/client_check.py` runs with that venv's python, from a temp
   directory, with `env -i PATH=/usr/bin:/bin`. It checks its own isolation
   (no module or mapped library from under the repo root) plus bindings,
   errors, CVars and hot reload, and prints the scenario's results.
4. Here: every client check passed, and the Python-driven world hashes equal
   to the same scenario run natively on `EmbedWorld` (the scenario of
   test_capi, so Python == C == Mojo). Also: the ctypes prototype table
   names exactly the functions of `embed/ludens.h`.
"""

from std.python import Python, PythonObject
from harness.runner import Suite
from gameplay.movement import MoveModel
from geometry.vec import Real, Vec3
from geometry.quat import Quat
from nav.heightfield import NavBakeConfig
from embed.entities import NO_ENTITY
from embed.characters import CharacterSpec
from embed.partition import set_streaming, store_scene, stream
from embed.stream_rows import StreamSpec
from embed.water_tanks import TankSpec, WaterFill
from gameplay.large_world import WorldPos
from embed.scene_io import export_scene
from embed.cloths import ClothPin, ClothSpec
from embed.ropes import RopeEnd, RopeSpec
from embed.world import EmbedWorld, EVENT_BEGAN, EVENT_ENDED
from embed.navigation import EmbedNav


def _v(x: Real, y: Real, z: Real) -> Vec3:
    return Vec3(x, y, z, 0)


def native_abi8() raises -> UInt64:
    """The 0.8 scene of client_check.py and tests/capi/host.c (same as test_capi's native_abi8)."""
    var w = EmbedWorld(1.0 / 60.0, _v(0, -9.8, 0))
    _ = w.add_box(_v(0, -0.5, 0), _v(20, 0.5, 20), 0, True)
    w.set_material_friction(0, 0.25)
    w.set_material_softness(0, 30, 0.5)
    _ = w.add_capsule(_v(0, 2, 0), 0.25, 0.5, 1, False)
    var kin = w.add_box(_v(3, 0.5, 0), _v(0.5, 0.5, 0.5), 1, False)
    w.set_kinematic(kin)
    w.set_velocity(kin, _v(-1, 0, 0), _v(0, 0, 0))
    var ja = w.add_box(_v(-2, 3, 0), _v(0.25, 0.25, 0.25), 0, True)
    var jb = w.add_box(_v(-2, 2, 0), _v(0.25, 0.25, 0.25), 1, False)
    var jc = w.add_box(_v(-2, 1, 0), _v(0.25, 0.25, 0.25), 1, False)
    var jd = w.add_box(_v(-1, 1, 0), _v(0.25, 0.25, 0.25), 1, False)
    var je = w.add_box(_v(-1, 2, 0), _v(0.25, 0.25, 0.25), 1, False)
    _ = w.add_ball_joint(ja, jb, _v(0, -0.5, 0), _v(0, 0.5, 0))
    _ = w.add_distance_joint(jb, jc, _v(0, -0.25, 0), _v(0, 0.25, 0), 0.5)
    _ = w.add_hinge_joint(jc, jd, _v(0.5, 0, 0), _v(-0.5, 0, 0), _v(0, 0, 1))
    var weld = w.add_weld_joint(jd, je, _v(0, 0.5, 0), _v(0, -0.5, 0))
    for _ in range(120):
        w.physics_tick()
    w.remove_joint(weld)
    for _ in range(60):
        w.physics_tick()
    return w.hash()


def native_characters() raises -> UInt64:
    """The 0.14 block of tests/capi/host.c against EmbedWorld."""
    var w = EmbedWorld(1.0 / 60.0, _v(0, -9.8, 0))
    _ = w.add_box(_v(0, -0.5, 0), _v(20, 0.5, 20), 0, True)
    _ = w.add_box(_v(2, 0.125, 0), _v(1, 0.125, 1), 0, True)
    var car = w.add_box(_v(-3, 0.5, 0), _v(1, 0.5, 1), 2, False)
    var a = w.add_character(_v(0, 1, 0))
    var sp = CharacterSpec()
    sp.cfg.radius = 0.25
    sp.cfg.half_height = 0.5
    sp.move.model = MoveModel.accel
    sp.move.jump_speed = 4
    sp.move.max_jumps = 2
    var b = w.add_character(_v(0, 1, 3), sp)
    w.set_character_input(a, _v(3, 0, 0), False)
    w.set_character_input(b, _v(0, 0, -2), True)
    for _ in range(40):
        w.physics_tick()
    _ = w.crouch(a, 0.25)
    for _ in range(20):
        w.physics_tick()
    w.ride(b, car, _v(0, 1.25, 0))
    w.set_velocity(car, _v(2, 0, 0), _v(0, 0, 0))
    for _ in range(30):
        w.physics_tick()
    w.get_off(b, _v(0, 1, 2))
    for _ in range(30):
        w.physics_tick()
    return w.hash()


def native_water() raises -> UInt64:
    """The 0.16 block of tests/capi/host.c against EmbedWorld."""
    var w = EmbedWorld(1.0 / 60.0, _v(0, -9.8, 0))
    _ = w.add_box(_v(0.75, -0.25, 0.75), _v(2, 0.25, 2), 0, True)
    _ = w.add_box(_v(0.5, 1, 0.75), _v(0.1875, 0.125, 0.25), 12, False)
    _ = w.add_sphere(_v(1.125, 0.75, 0.75), 0.1875, 60, False)
    _ = w.add_water_tank(TankSpec(_v(0, 0, 0), 12, 12, 12, 0.125, [WaterFill(0, 0, 0, 12, 5, 12)]))
    var gone = w.add_water_tank(TankSpec(_v(8, 0, 0), 4, 4, 4, 0.25, [WaterFill(0, 0, 0, 2, 4, 4), WaterFill(2, 0, 0, 4, 1, 4)], 800))
    for _ in range(30):
        w.physics_tick()
    w.remove_water_tank(gone)
    for _ in range(60):
        w.physics_tick()
    return w.hash()


def native_stream() raises -> UInt64:
    """The 0.15 block of tests/capi/host.c against EmbedWorld."""
    var w = EmbedWorld(1.0 / 60.0, _v(0, -9.8, 0))
    var part = EmbedWorld(1.0 / 60.0, _v(0, -9.8, 0))
    _ = part.add_box(_v(0, -0.5, 0), _v(4, 0.5, 4), 0, True)
    _ = part.add_box(_v(0, 0.5, 0), _v(0.5, 0.5, 0.5), 1, False)
    var crates = List[Int64]()
    for i in range(10):
        _ = w.add_box(_v(Real(8 * i), -0.5, 0), _v(4, 0.5, 4), 0, True)
        crates.append(w.add_box(_v(Real(8 * i), 0.5, 0), _v(0.5, 0.5, 0.5), 1, False))
    var top = w.add_box(_v(64, 1.5, 0), _v(0.5, 0.5, 0.5), 1, False)
    _ = w.add_ball_joint(crates[8], top, _v(0, 0.5, 0), _v(0, -0.5, 0))
    set_streaming(w, StreamSpec(10, 14, 6, False))
    _ = store_scene(w, export_scene(part), WorldPos(200, 0, 0))
    for t in range(200):
        stream(w, [WorldPos(Float64(t) * 0.5, 0, 0)])
        w.physics_tick()
        if t == 60:
            w.shift_origin(_v(32, 0, 0))
    stream(w, [WorldPos(200, 0, 0), WorldPos(0, 0, 0)])
    for _ in range(30):
        w.physics_tick()
    return w.hash()


def native_cloths() raises -> UInt64:
    """The 0.13 block of tests/capi/host.c against EmbedWorld."""
    var w = EmbedWorld(1.0 / 60.0, _v(0, -9.8, 0))
    var verts = List[Vec3]()
    var tris = List[Int]()
    for j in range(7):
        for i in range(7):
            verts.append(_v(0.25 * Real(i) - 0.75, 0, 0.25 * Real(j) - 0.75))
            if i < 6 and j < 6:
                var a = 7 * j + i
                for k in [a, a + 7, a + 1, a + 1, a + 7, a + 8]:
                    tris.append(k)
    w.define_trimesh(5, verts, tris)
    var pole = w.add_box(_v(0, 3, -0.75), _v(1, 0.1, 0.1), 0, True)
    var ball = w.add_sphere(_v(0, 1, 0), 0.25, 1, False)
    var at = List[Vec3]()
    for v in verts:
        at.append(v + _v(4, 2, 0))
    _ = w.add_cloth_asset(5, _v(0, 2.75, 0), Quat.identity(), [w.cloth_pin(0, pole), w.cloth_pin(6, pole)],
                          ClothSpec(0.25, 0.0625, wind=_v(0, 0, 3), drag=0.5))
    _ = w.add_cloth_asset(5, _v(0, 2, 0), Quat.identity(), [ClothPin.point(42), ClothPin.point(48)],
                          ClothSpec(0.25, 0.0625, 0.5, 1e-6, 1e-3, 1.5, 4, pushes=True))
    _ = w.add_cloth(at, tris, List[ClothPin](), ClothSpec(0.5, 0.03125))
    _ = ball
    for _ in range(60):
        w.physics_tick()
    w.release_cloth(0, 6)
    w.set_cloth_wind(0, _v(2, 0, 0))
    w.remove_cloth(2)
    for _ in range(30):
        w.physics_tick()
    return w.hash()


def native_ropes() raises -> UInt64:
    """The 0.12 block of tests/capi/host.c against EmbedWorld."""
    var w = EmbedWorld(1.0 / 60.0, _v(0, -9.8, 0))
    var beam = w.add_box(_v(0, 5, 0), _v(0.5, 0.1, 0.5), 0, True)
    var crate = w.add_box(_v(1, 4, 0), _v(0.25, 0.25, 0.25), 2, False)
    var heavy = w.add_box(_v(-1, 4, 0), _v(0.25, 0.25, 0.25), 2, False)
    _ = w.add_rope(w.rope_end(beam, _v(0, -0.1, 0)), w.rope_end(crate, _v(0, 0.25, 0)), RopeSpec(2, 10, 0.25))
    _ = w.add_rope(w.rope_end(beam, _v(0, -0.1, 0)), w.rope_end(heavy, _v(0, 0.25, 0)), RopeSpec(2, 10, 0.25, 0, 0, 5))
    _ = w.add_rope(RopeEnd.point(_v(3, 3, 0)), RopeEnd.free(_v(4, 3, 0)), RopeSpec(1.5, 6, 0.25, 0.0625, 1e-6))
    for _ in range(60):
        w.physics_tick()
    w.cut_rope(0, 3)
    for _ in range(30):
        w.physics_tick()
    return w.hash()


def native_assets() raises -> UInt64:
    """The 0.11 block of tests/capi/host.c and of client_check.py against EmbedWorld."""
    var w = EmbedWorld(1.0 / 60.0, _v(0, -9.8, 0))
    var cv = List[Vec3]()
    for i in range(8):
        cv.append(_v(Real(0.7) if i & 1 else Real(-0.3), Real(0.4) if i & 2 else Real(-0.4), Real(0.25) if i & 4 else Real(-0.25)))
    var ground = List[Real]()
    for i in range(25):
        ground.append(0.125 * Real(i % 3))
    var rock = UInt64(0x9C1D22AA5E0B7F31)
    w.define_hull(rock, cv)
    w.define_trimesh(2, [_v(-2, 0, -2), _v(2, 0.5, -2), _v(2, 0.5, 2), _v(-2, 0, 2)], [0, 2, 1, 0, 3, 2])
    w.define_heightfield(3, ground, 5, 5, 2, -4, -4)
    _ = w.add_asset(3, _v(0, 0, 0), Quat.identity(), 0, True)
    _ = w.add_asset(2, _v(1, 1, 0), Quat.identity(), 0, True)
    for i in range(4):
        _ = w.add_asset(rock, _v(0.25 * Real(i), 2.5 + Real(i), 0), Quat(0, 0.6, 0, 0.8), 1.5, False)
    for _ in range(120):
        w.physics_tick()
    return w.hash()


def native_abi10() raises -> UInt64:
    """The entity scene of client_check.py (same as test_capi's native_abi10)."""
    var w = EmbedWorld(1.0 / 60.0, _v(0, -9.8, 0))
    _ = w.add_box(_v(0, -0.5, 0), _v(20, 0.5, 20), 0, True)
    var cart = w.add_box(_v(0, 0.5, 0), _v(1, 0.25, 0.5), 5, False)
    var crate = w.add_box(_v(4, 0.5, 0), _v(0.5, 0.5, 0.5), 1, False)
    var ce = w.entity_of(cart)
    var xe = w.entity_of(crate)
    var s45 = Real(0.70710678)
    var level = w.spawn_entity(NO_ENTITY, _v(10, 0, 0), Quat.identity())
    var mount = w.spawn_entity(ce, _v(0, 0.5, 0), Quat(0, s45, 0, s45))
    _ = w.spawn_entity(mount, _v(1, 0, 0), Quat.identity())
    w.set_entity_parent(xe, level)
    w.set_velocity(cart, _v(1, 0, 0), _v(0, 0, 0))
    for _ in range(60):
        w.physics_tick()
    return w.hash()


struct Native:
    """The parity scenario of client_check.py (same as the C host of test_capi)."""

    var w: EmbedWorld
    var player: Int64
    var began: Int
    var ended: Int

    def __init__(out self) raises:
        self.w = EmbedWorld(1.0 / 60.0, _v(0, -9.8, 0))
        _ = self.w.add_box(_v(0, -0.5, 0), _v(20, 0.5, 20), 0, True)
        for i in range(4):
            for k in range(2):
                _ = self.w.add_box(_v(-3 + 2 * Real(i), 0.25 + 0.51 * Real(k), 2), _v(0.25, 0.25, 0.25), 1, False)
        for i in range(3):
            _ = self.w.add_sphere(_v(-2 + 2 * Real(i), 1 + 0.5 * Real(i), -2), 0.3, 0.5, False)
        self.player = self.w.add_box(_v(0, 0.4, 0), _v(0.4, 0.4, 0.4), 2, False)
        self.began = 0
        self.ended = 0

    def tick(mut self) raises:
        var vx: Real = 0
        var vz: Real = 0
        var k = (self.w.tick // 60) % 4
        match k:
            case 0:
                vx = 3
            case 1:
                vz = 3
            case 2:
                vx = -3
            case _:
                vz = -3
        var st = self.w.state(self.player)
        self.w.set_velocity(self.player, _v(vx, st.vel[1], vz), _v(0, 0, 0))
        self.w.physics_tick()
        for e in self.w.tick_events:
            if Int(e.kind) == EVENT_BEGAN:
                self.began += 1
            elif Int(e.kind) == EVENT_ENDED:
                self.ended += 1


def _run(sp: PythonObject, cmd: PythonObject, cwd: String, env: PythonObject) raises -> PythonObject:
    return sp.run(cmd, capture_output=True, text=True, cwd=cwd, env=env)


def main() raises:
    var s = Suite("python_binding")
    var sp = Python.import_module("subprocess")
    var os = Python.import_module("os")
    var shutil = Python.import_module("shutil")
    var bi = Python.import_module("builtins")
    var repo = String(os.getcwd())
    var tmp = String(Python.import_module("tempfile").mkdtemp(prefix="ludens_pyclient_"))
    var work = tmp + "/work"
    _ = os.makedirs(work)

    # 1. wheel (Linux only: on another OS the builder must say so, ROADMAP 17.76). The rest needs that wheel, so its
    # checks count apart: one golden serves every OS.
    var r = sp.run(Python.list("python3", "python/build_wheel.py", "--out", tmp + "/dist"), capture_output=True, text=True)
    var plat = String(Python.import_module("sys").platform)
    var built = Int(py=r.returncode) == 0
    var linux = plat.startswith("linux")
    s.check(built if linux else (not built and "Linux only" in String(r.stderr)), "build_wheel.py builds on Linux and refuses elsewhere with a message")
    if not (linux and built):
        if linux:
            print(String(r.stderr))
        else:
            s.skip_device("the wheel is Linux only, this is " + plat)
        _ = shutil.rmtree(tmp)
        s.finish()
        return
    s.begin_device()
    var whl = String(r.stdout).strip()
    var size = Int(py=os.path.getsize(whl))
    s.check(size > 0 and size < 16 * 1024 * 1024, "wheel size " + String(size // 1024) + " kB (< 16 MB)")

    # 2. clean venv + client install
    var py = String("/usr/bin/python3") if Bool(py=os.path.exists("/usr/bin/python3")) else String("python3")
    var clean = Python.dict()
    clean["PATH"] = "/usr/bin:/bin"
    clean["HOME"] = work
    r = _run(sp, Python.list(py, "-m", "venv", tmp + "/venv"), work, clean)
    s.check(Int(py=r.returncode) == 0, "fresh venv created with " + py)
    r = _run(sp, Python.list(tmp + "/venv/bin/python", "-m", "pip", "install", "--no-index", "-q", whl), work, clean)
    s.check(Int(py=r.returncode) == 0, "pip install --no-index of the wheel " + String(r.stderr).strip())

    # 3. client checks
    _ = shutil.copyfile("python/tests/client_check.py", work + "/client_check.py")
    r = _run(sp, Python.list(tmp + "/venv/bin/python", "client_check.py", repo, work), work, clean)
    var out = String(r.stdout)
    var ok = 0
    var failed = 0
    var kv = Python.dict()
    for line in out.split("\n"):
        var l = String(line)
        if l.startswith("check ok "):
            ok += 1
        elif l.startswith("check FAIL "):
            failed += 1
            print("  client:", l)
        else:
            var parts = List(l.split(" "))
            if len(parts) >= 2:
                var vals = Python.list()
                for p in parts[1:]:
                    _ = vals.append(String(p))
                kv[String(parts[0])] = vals
    if Int(py=r.returncode) != 0 and failed == 0:
        print(String(r.stderr))
    s.eqi(failed, 0, "client checks: " + String(ok) + " passed in the installed environment")
    s.check(ok >= 43, "client ran the full check list (" + String(ok) + ")")
    s.eqi(Int(py=r.returncode), 0, "client_check.py exit status")

    # 4. parity with the native run
    var nat = Native()
    for _ in range(120):
        var n = nat.w.ticks_due(1.0 / 60.0)
        for _ in range(n):
            nat.tick()
    for _ in range(120):
        nat.tick()
    s.check(String(kv.get("hash", Python.list("?"))[0]) == String(nat.w.hash()), "Python-driven world hash == native Mojo run (" + String(nat.w.hash()) + ")")
    s.check(String(kv.get("began", Python.list("?", "?", "?"))[0]) == String(nat.began), "Python subscriber BEGAN count == native")
    s.check(String(kv.get("began", Python.list("?", "?", "?"))[2]) == String(nat.ended), "Python subscriber ENDED count == native")
    s.check(String(kv.get("abi8_hash", Python.list("?"))[0]) == String(native_abi8()),
            "0.8: the Python abi8 scene (capsule, kinematic, materials, four joints) hashes like the native run")
    s.check(String(kv.get("asset_hash", Python.list("?"))[0]) == String(native_assets()),
            "0.11: hulls, a mesh and terrain made of assets in Python hash like the native run")
    s.check(String(kv.get("rope_hash", Python.list("?"))[0]) == String(native_ropes()), "0.12: ropes in Python hash like the native run")
    s.check(String(kv.get("cloth_hash", Python.list("?"))[0]) == String(native_cloths()), "0.13: cloths in Python hash like the native run")
    s.check(String(kv.get("character_hash", Python.list("?"))[0]) == String(native_characters()), "0.14: characters in Python hash like the native run")
    s.check(String(kv.get("stream_hash", Python.list("?"))[0]) == String(native_stream()), "0.15: a partitioned world in Python hashes like the native run")
    s.check(String(kv.get("water_hash", Python.list("?"))[0]) == String(native_water()), "0.16: bodies in 3-D water in Python hash like the native run")
    s.check(String(kv.get("abi10_hash", Python.list("?"))[0]) == String(native_abi10()),
            "0.10: the Python entity scene (cart, mount, turret, crate under a level root) hashes like the native run")
    var st = nat.w.state(nat.player)
    s.almost(Float64(String(kv["player"][0])), Float64(st.pos[0]), "player x", tol=2e-6)

    var raw = List[Real]()
    for x in [-5, 0, -5, 5, 0, -5, 5, 0, 5, -5, 0, 5]:
        raw.append(Real(x))
    for x in [-0.2, 0.0, -5.0, 0.2, 0.0, -5.0, 0.2, 0.0, 3.0, -0.2, 0.0, 3.0, -0.2, 2.0, -5.0, 0.2, 2.0, -5.0, 0.2, 2.0, 3.0, -0.2, 2.0, 3.0]:
        raw.append(Real(x))
    var vs = List[Vec3]()
    for i in range(12):
        vs.append(_v(raw[3 * i], raw[3 * i + 1], raw[3 * i + 2]))
    var ts = List[Int]()
    for t in [0, 2, 1, 0, 3, 2, 8, 10, 9, 8, 11, 10, 4, 5, 9, 4, 9, 8, 6, 7, 11, 6, 11, 10, 5, 6, 10, 5, 10, 9, 7, 4, 8, 7, 8, 11]:
        ts.append(t)
    var nav = EmbedNav(vs, ts, NavBakeConfig.default())
    var path = nav.find_path(_v(-3, 0, -3), _v(3, 0, -3))
    s.eqi(Int(String(kv["nav_points"][0])), len(path.points), "Python nav path point count == native")
    s.almost(Float64(String(kv["nav_points"][2])), Float64(path.length()), "Python nav path length == native", tol=2e-3)

    # 5. prototype table == header
    var re = Python.import_module("re")
    var pathlib = Python.import_module("pathlib")
    var header = pathlib.Path("embed/ludens.h").read_text()
    var declared = bi.set(re.findall("\\b(ld_[a-z_0-9]+)\\(", header))
    var bound = bi.set(re.findall("\"(ld_[a-z_0-9]+)\": \\(", pathlib.Path("python/ludens/_capi.py").read_text()))
    s.check(Bool(py=declared == bound), "ctypes PROTOTYPES name exactly the header's functions " + String(bi.sorted(declared ^ bound)))
    _ = shutil.rmtree(tmp)
    s.finish()
