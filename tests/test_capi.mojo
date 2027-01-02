# tier: integration
"""C-ABI embedding boundary (ROADMAP 12.1).

Builds `embed/capi.mojo` into a shared library, compiles the C host
`tests/capi/host.c` against `embed/ludens.h`, runs it, and checks:

- parity: the C host's world (systems as C callbacks, contacts through a
  C subscriber) hashes equal to the same scenario run natively on
  `EmbedWorld` with the logic written in Mojo;
- the documented status code of every error path;
- the v0.x freeze: every line of `embed/abi_v0.txt` is still in the header,
  and the library exports exactly the functions the header declares;
- ABI 0.4 (17.78): two worlds stepped at once on two C threads hash like
  one alone, a world bound to a thread refuses others (LD_ERR_THREAD),
  layers filter a masked raycast, user values map bodies back;
- generated bindings (17.78): `bindings/rust/ludens_sys.rs` is what
  `scripts/gen_bindings.py` makes from the header today, and a Rust host
  (`tests/capi/host.rs`) built on it hashes equal to the C host.

Needs `gcc`, `nm` and `rustc` on PATH (the test fails, not skips, without
them: the boundary is the deliverable).
"""

from std.python import Python, PythonObject
from harness.runner import Suite
from gameplay.movement import MoveModel
from geometry.vec import Real, Vec3
from geometry.quat import Quat
from nav.heightfield import NavBakeConfig
from embed.entities import NO_ENTITY
from embed.levels import change_level, instantiate
from embed.scene_io import export_scene
from embed.characters import CharacterSpec
from embed.partition import set_streaming, store_scene, stream
from embed.stream_rows import StreamSpec
from embed.water_tanks import TankSpec, WaterFill
from gameplay.large_world import WorldPos
from embed.cloths import ClothPin, ClothSpec
from embed.ropes import RopeEnd, RopeSpec
from embed.world import (
    EmbedWorld,
    ABI_MAJOR,
    ABI_MINOR,
    LD_ERR_HANDLE,
    LD_ERR_ARG,
    LD_ERR_STALE,
    LD_ERR_BUFFER,
    LD_ERR_FORMAT,
    LD_ERR_CALLBACK,
    LD_ERR_STATE,
    LD_ERR_THREAD,
    EVENT_BEGAN,
    EVENT_ENDED,
)
from embed.navigation import EmbedNav


def _v(x: Real, y: Real, z: Real) -> Vec3:
    return Vec3(x, y, z, 0)


struct Native:
    """The C host's scenario, written against EmbedWorld directly."""

    var w: EmbedWorld
    var player: Int64
    var began: Int
    var ended: Int
    var events: Int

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
        self.events = 0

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
        self.events += len(self.w.tick_events)


def native_abi8() raises -> UInt64:
    """The 0.8 block of tests/capi/host.c against EmbedWorld: capsule, kinematic, materials, four joints, one removed."""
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


def native_abi9() raises -> UInt64:
    """The 0.9 block of tests/capi/host.c against EmbedWorld."""
    var w = EmbedWorld(1.0 / 60.0, _v(0, -9.8, 0))
    _ = w.add_box(_v(0, -0.5, 0), _v(20, 0.5, 20), 0, True)
    var cube = List[Vec3]()
    for i in range(8):
        cube.append(_v(-0.5 + Real(i & 1), -0.5 + Real((i >> 1) & 1), -0.5 + Real((i >> 2) & 1)))
    _ = w.add_hull(_v(0, 2, 0), cube, 1, False)
    var ramp = List[Vec3]()
    for q in [_v(-1, 0, -1), _v(1, 0.5, -1), _v(1, 0.5, 1), _v(-1, 0, 1)]:
        ramp.append(q)
    var rtris: List[Int] = [0, 2, 1, 0, 3, 2]
    _ = w.add_trimesh(_v(4, 0.01, 0), ramp, rtris)
    var bump: List[Real] = [0, 0.25, 0, 0.25, 0.5, 0.25, 0, 0.25, 0]
    _ = w.add_heightfield(bump, 3, 3, 1, -6, -1)
    _ = w.add_sphere(_v(4, 2, 0), 0.25, 1, False)
    var pivot = w.add_box(_v(-3, 5, 0), _v(0.1, 0.1, 0.1), 0, True)
    var arm = w.add_box(_v(-2, 5, 0), _v(0.5, 0.1, 0.1), 1, False)
    var hj = w.add_hinge_joint(pivot, arm, _v(0, 0, 0), _v(-1, 0, 0), _v(0, 0, 1))
    w.set_joint_limits(hj, -0.25, 0.25)
    w.set_joint_spring(hj, 2, 0.5, 0)
    var axle = w.add_box(_v(6, 3, -1), _v(0.1, 0.1, 0.1), 0, True)
    var wheel = w.add_box(_v(6, 3, 0), _v(0.5, 0.5, 0.1), 1, False)
    var mj = w.add_hinge_joint(axle, wheel, _v(0, 0, 1), _v(0, 0, 0), _v(0, 0, 1))
    w.set_joint_motor(mj, .velocity, 2, 100, 5, 1)
    var hook = w.add_box(_v(8, 5, 0), _v(0.1, 0.1, 0.1), 0, True)
    var load = w.add_box(_v(8, 4, 0), _v(0.25, 0.25, 0.25), 50, False)
    var bj = w.add_ball_joint(hook, load, _v(0, -0.5, 0), _v(0, 0.5, 0))
    w.set_joint_break(bj, 100, 100)
    for _ in range(120):
        w.physics_tick()
    return w.hash()


def native_abi10() raises -> UInt64:
    """The 0.10 block of tests/capi/host.c against EmbedWorld."""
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


def native_assets() raises -> UInt64:
    """The 0.11 block of tests/capi/host.c against EmbedWorld."""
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


def native_level() raises -> UInt64:
    """The level block of tests/capi/host.c against EmbedWorld."""
    var a = EmbedWorld(1.0 / 60.0, _v(0, -9.8, 0))
    _ = a.add_box(_v(0, -0.5, 0), _v(20, 0.5, 20), 0, True)
    var b = a.add_box(_v(3, 0.5, 0), _v(0.5, 0.5, 0.5), 1, False)
    var r = a.spawn_entity(NO_ENTITY, _v(1, 0, 0), Quat.identity())
    a.set_entity_parent(a.entity_of(b), r)
    a.set_entity_tags(r, 6)
    var doc = export_scene(a)
    var w = EmbedWorld(1.0 / 60.0, _v(0, -9.8, 0))
    _ = instantiate(w, doc)
    var me = w.add_box(_v(0, 0.9, 0), _v(0.4, 0.4, 0.4), 2, False)
    var tail = w.add_sphere(_v(0, 0.5, 1), 0.2, 1, False)
    w.set_entity_parent(w.entity_of(tail), w.entity_of(me))
    _ = w.add_ball_joint(me, tail, _v(0, 0, 0.5), _v(0, 0.4, -0.5))
    var mount = w.spawn_entity(w.entity_of(me), _v(0, 1, 0), Quat.identity())
    w.set_persistent(w.entity_of(me), True)
    for _ in range(30):
        w.physics_tick()
    var got = change_level(w, doc)
    w.send_event(got.kept.entities[mount], 7, 0)
    for _ in range(60):
        w.physics_tick()
        var walk = w.entity_events(0)  # as the C library does: a sent event is gone once it was handed out
        while w.next_event(walk):
            pass
    return w.hash()


def _sh(sp: PythonObject, cmd: PythonObject) raises -> String:
    var r = sp.run(cmd, capture_output=True, text=True)
    if Int(py=r.returncode) != 0:
        raise Error("command failed: " + String(cmd) + "\n" + String(r.stdout) + String(r.stderr))
    return String(r.stdout)


def main() raises:
    var s = Suite("capi")
    var sp = Python.import_module("subprocess")
    var tempfile = Python.import_module("tempfile")
    var bi = Python.import_module("builtins")
    var tmp = String(tempfile.mkdtemp(prefix="ludens_capi_"))
    var lib = tmp + "/libludens.so"
    var host = tmp + "/host"

    # the library is compiled for the CPU this test is (scripts/run_tests.sh): LUDENS_TARGET_CPU if set, x86-64 on
    # x86_64 (17.89 / #75), neoverse-n1 on linux-aarch64, the host otherwise; another target rounds differently and
    # the C-vs-native hashes below differ (seen on the arm runner: 0.8 scene)
    var plat = Python.import_module("platform")
    var cpu_name = String(Python.import_module("os").environ.get("LUDENS_TARGET_CPU", ""))
    if cpu_name == "" and String(plat.machine()) == "x86_64":
        cpu_name = "x86-64"
    elif cpu_name == "" and String(plat.system()) == "Linux" and String(plat.machine()) == "aarch64":
        cpu_name = "neoverse-n1"
    var cpu = Python.list("--target-cpu", cpu_name) if cpu_name != "" else Python.list()
    var build_cmd = Python.list("mojo", "build", "--emit", "shared-lib")
    build_cmd.extend(cpu)
    build_cmd.extend(Python.list("-I", "build", "-o", lib, "embed/capi.mojo"))
    _ = _sh(sp, build_cmd)
    _ = _sh(
        sp,
        Python.list(
            "gcc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-pthread", "-Iembed", "tests/capi/host.c",
            "-L" + tmp, "-lludens", "-lm", "-Wl,-rpath," + tmp, "-o", host,
        ),
    )
    var out = _sh(sp, Python.list(host))
    var gen = _sh(sp, Python.list("python3", "scripts/gen_bindings.py", "--check"))
    var host_rs = tmp + "/host_rs"
    _ = _sh(
        sp,
        Python.list(
            "rustc", "--edition", "2021", "-O", "tests/capi/host.rs", "-L", tmp, "-l", "ludens",
            "-C", "link-arg=-Wl,-rpath," + tmp, "-o", host_rs,
        ),
    )
    out = out + _sh(sp, Python.list(host_rs))
    var kv = Python.dict()
    for line in out.split("\n"):
        var parts = List(line.split(" "))
        if len(parts) >= 2:
            kv[String(parts[0])] = Python.list()
            for p in parts[1:]:
                _ = kv[String(parts[0])].append(String(p))

    def get(kv: PythonObject, key: String, i: Int) raises -> String:
        return String(kv[key][i])

    # --- version
    s.eqi(Int(get(kv, "abi", 0)), (ABI_MAJOR << 16) | ABI_MINOR, "ld_abi_version == ABI_MAJOR << 16 | ABI_MINOR")

    # --- parity: C callbacks vs native Mojo logic
    var nat = Native()
    for _ in range(120):
        var n = nat.w.ticks_due(1.0 / 60.0)
        for _ in range(n):
            nat.tick()
    for _ in range(120):
        nat.tick()
    s.eqi(Int(get(kv, "tick", 0)), nat.w.tick, "C host and native both at tick 240")
    var c_hash = String(bi.str(bi.int(get(kv, "hash", 0), 16)))
    var native_hash = String(nat.w.hash())
    s.check(c_hash == native_hash, "world hash: C host (systems + subscriber as C callbacks) == native Mojo run")
    s.eqi(Int(get(kv, "pre", 0)), 240, "PRE system called once per tick")
    s.eqi(Int(get(kv, "pre", 2)), 240, "POST system called once per tick")
    s.eqi(Int(get(kv, "began", 0)), nat.began, "subscriber saw the native run's BEGAN count")
    s.eqi(Int(get(kv, "began", 2)), nat.ended, "subscriber saw the native run's ENDED count")
    s.eqi(Int(get(kv, "began", 4)), nat.began, "buffered events (ld_world_get_events) carry the same BEGAN count")
    s.eqi(Int(get(kv, "began", 6)), nat.events, "buffered event total == native event total")
    s.eqi(Int(get(kv, "evex", 0)), nat.events, "ld_world_get_events_ex returns the same number of events")
    s.eqi(Int(get(kv, "evex", 1)), 0, "ld_contact_event_ex repeats tick / a / b / kind / feature of ld_contact_event")
    s.check(Int(get(kv, "evex", 2)) > 0, "some events carry a normal impulse (" + get(kv, "evex", 2) + ")")
    s.check(Int(get(kv, "evex", 3)) > 0, "ld_body_set_material shows up as material_a / material_b (" + get(kv, "evex", 3) + ")")
    s.eqi(Int(get(kv, "evex", 4)), nat.events, "LD_EVENT_FLAG_PERSISTENT is set exactly on STAY events")
    s.check(Int(get(kv, "evex", 5)) > 0, "some contacts report a tangential velocity (" + get(kv, "evex", 5) + ")")
    s.eqi(Int(get(kv, "evex", 6)), 104, "sizeof(ld_contact_event_ex) == 104")
    s.check(Int(get(kv, "fracture", 0)) >= 4, "ld_world_add_fracture_box made fragments (" + get(kv, "fracture", 0) + ")")
    s.eqi(Int(get(kv, "fracture", 1)), Int(get(kv, "fracture", 0)), "ld_world_get_fragments returns every fragment")
    s.eqi(Int(get(kv, "fracture", 2)), 1, "the first fragment handle is fragment 0")
    s.check(Int(get(kv, "fracture", 3)) > 0, "a falling fractured box breaks welds and reports events (" + get(kv, "fracture", 3) + ")")
    s.eqi(Int(get(kv, "fracture", 4)), 1, "fracture events name live fragment bodies")
    s.eqi(Int(get(kv, "fracture", 5)), LD_ERR_STATE, "a world with a fractured object refuses to save")
    s.eqi(Int(get(kv, "fracture_second", 0)), LD_ERR_ARG, "a second fractured object is refused")
    s.check(Int(get(kv, "water", 0)) > 100, "ld_world_add_water filled the tank with particles (" + get(kv, "water", 0) + ")")
    s.eqi(Int(get(kv, "water", 1)), 1, "a dam break turns particles into bubbles and reports events")
    s.eqi(Int(get(kv, "water", 2)), 1, "bubble events are finite, inside the tank and in tick order")
    s.eqi(Int(get(kv, "water", 3)), LD_ERR_STATE, "a world with a water tank refuses to save")
    s.eqi(Int(get(kv, "water_second", 0)), LD_ERR_ARG, "a second water tank is refused")
    s.eqi(Int(get(kv, "water_bad", 0)), LD_ERR_ARG, "a tank under 2 x 2 cells is refused")
    s.eqi(Int(get(kv, "frame", 0)), Int(get(kv, "frame", 2)), "ld_world_frame_size == 24 + 72 per body")
    s.eqi(Int(get(kv, "frame", 1)), Int(get(kv, "frame", 0)), "ld_world_export_frame writes exactly frame_size bytes")
    s.eqi(Int(get(kv, "frame", 3)), 0x3146444C, "frame magic is LDF1")
    s.eqi(Int(get(kv, "frame", 4)), 1, "frame header body count == ld_world_body_count")
    s.eqi(Int(get(kv, "frame", 5)), 1, "frame records repeat ld_world_get_bodies handles and poses bit for bit")
    s.eqi(Int(get(kv, "frame", 6)), 1, "a short frame buffer is refused with LD_ERR_BUFFER")
    s.check(nat.began > 0, "scenario has contacts beginning (" + String(nat.began) + ")")
    var st = nat.w.state(nat.player)
    s.almost(Float64(get(kv, "player", 0)), Float64(st.pos[0]), "player x (C printout, 6 decimals)", tol=2e-6)
    s.almost(Float64(get(kv, "player", 2)), Float64(st.pos[2]), "player z", tol=2e-6)
    s.eqi(Int(get(kv, "bodies", 0)), 13, "13 live bodies")

    # --- queries
    var ray = nat.w.raycast(_v(0, 5, -2), _v(0, -1, 0), 20)
    s.eqi(Int(get(kv, "ray", 0)), 1, "raycast down onto the middle sphere hits")
    s.check(Int(get(kv, "ray", 2)) == Int(ray.body), "C raycast hit body == native")
    s.almost(Float64(get(kv, "ray", 4)), Float64(ray.t), "C raycast t == native", tol=1e-4)
    s.eqi(Int(get(kv, "ray_miss", 0)), 0, "raycast up into empty space misses (0)")
    s.eqi(Int(get(kv, "get_bodies", 0)), 13, "get_bodies returns the live count")
    s.eqi(Int(get(kv, "get_bodies", 2)), LD_ERR_BUFFER, "get_bodies with capacity count-1 -> LD_ERR_BUFFER")
    s.eqi(Int(get(kv, "last_pose_is_player", 0)), 1, "get_bodies handles and poses line up")

    # --- 0.7 transfer
    s.eqi(Int(get(kv, "xfer", 1)), 1, "transfer_save writes exactly transfer_size bytes")
    s.eqi(Int(get(kv, "xfer", 3)), LD_ERR_BUFFER, "transfer_save into a buffer one byte short -> LD_ERR_BUFFER")
    s.eqi(Int(get(kv, "xfer", 5)), 0, "transfer_load with the names in another order -> LD_OK")
    s.eqi(Int(get(kv, "xfer", 7)), 1, "transfer: save, run 60, load, run 60: same hash")
    s.eqi(Int(get(kv, "xfer", 9)), -106, "missing registered name -> LD_ERR_XFER_REGISTRATION")
    s.eqi(Int(get(kv, "xfer", 11)), -106, "no names at all -> LD_ERR_XFER_REGISTRATION")
    s.eqi(Int(get(kv, "xfer", 13)), -101, "truncated blob -> LD_ERR_XFER_TRUNCATED")
    s.eqi(Int(get(kv, "xfer", 15)), -103, "other format version -> LD_ERR_XFER_VERSION")
    s.eqi(Int(get(kv, "xfer", 17)), -102, "damaged magic -> LD_ERR_XFER_MAGIC")

    # --- save / load
    s.check(get(kv, "save", 0) == get(kv, "save", 2), "save writes ld_world_save_size bytes")
    s.eqi(Int(get(kv, "save", 4)), LD_ERR_BUFFER, "save into a short buffer -> LD_ERR_BUFFER")
    s.eqi(Int(get(kv, "load", 0)), 0, "load of own blob -> LD_OK")
    s.eqi(Int(get(kv, "replay_equal", 0)), 1, "save, run 60, load, run 60: same hash")
    s.eqi(Int(get(kv, "load_garbage", 0)), LD_ERR_FORMAT, "corrupted magic -> LD_ERR_FORMAT")
    s.eqi(Int(get(kv, "load_short", 0)), LD_ERR_FORMAT, "truncated blob -> LD_ERR_FORMAT")

    # --- error paths
    s.eqi(Int(get(kv, "null_world", 0)), LD_ERR_HANDLE, "NULL world -> LD_ERR_HANDLE")
    s.eqi(Int(get(kv, "remove", 0)), 0, "remove body -> LD_OK")
    s.eqi(Int(get(kv, "remove", 2)), LD_ERR_STALE, "remove twice -> LD_ERR_STALE")
    s.eqi(Int(get(kv, "slot_reused", 0)), 1, "next body reuses the slot")
    s.eqi(Int(get(kv, "slot_reused", 2)), 0, "old handle to the reused slot reads dead (generation)")
    s.eqi(Int(get(kv, "slot_reused", 4)), 1, "new handle alive")
    s.eqi(Int(get(kv, "stale_velocity", 0)), LD_ERR_STALE, "set_velocity on stale handle -> LD_ERR_STALE")
    s.eqi(Int(get(kv, "nan_box", 0)), LD_ERR_ARG, "NaN position -> LD_ERR_ARG")
    s.eqi(Int(get(kv, "msg_len_ok", 0)), 1, "last_error copies a NUL-terminated message and returns its length")
    s.eqi(Int(get(kv, "zero_mass", 0)), LD_ERR_ARG, "dynamic body with mass 0 -> LD_ERR_ARG")
    s.eqi(Int(get(kv, "bad_phase", 0)), LD_ERR_ARG, "unknown system phase -> LD_ERR_ARG")
    s.eqi(Int(get(kv, "null_out", 0)), LD_ERR_ARG, "NULL output pointer -> LD_ERR_ARG")
    # ABI 0.3 (17.80): capture of 25 ticks, recording stops at capture_end
    s.eqi(Int(get(kv, "capture_bad", 0)), LD_ERR_ARG, "capture_begin(0) -> LD_ERR_ARG")
    s.eqi(Int(get(kv, "capture_read_all", 0)), 1, "capture_read copies capture_size bytes")
    s.eqi(Int(get(kv, "capture_frames", 0)), 25, "25 ticks captured, none after capture_end")
    s.eqi(Int(get(kv, "capture_small", 0)), LD_ERR_BUFFER, "capture_read into 8 bytes -> LD_ERR_BUFFER")
    s.eqi(Int(get(kv, "bad_dt", 0)), 1, "create with dt 0 -> LD_ERR_ARG")
    s.eqi(Int(get(kv, "callback_fail", 0)), LD_ERR_CALLBACK, "system returning non-zero -> LD_ERR_CALLBACK")
    s.eqi(Int(get(kv, "callback_fail", 2)), 2, "step stops before the failing tick's physics (2 ticks done)")
    s.eqi(Int(get(kv, "destroy_inside", 0)), LD_ERR_STATE, "destroy from inside a callback -> LD_ERR_STATE")
    s.eqi(Int(get(kv, "destroy", 0)), 0, "destroy -> LD_OK")

    # --- generated Rust bindings (17.78)
    print("  " + gen.strip() + ";  rust host hash", get(kv, "rs_hash", 0), " c host hash", get(kv, "hash", 0))
    s.check("up to date" in gen, "bindings/rust/ludens_sys.rs matches the header")
    s.check(get(kv, "rs_hash", 0) == get(kv, "hash", 0) and get(kv, "rs_pre", 0) == get(kv, "pre", 0) and get(kv, "rs_destroy", 0) == "0", "the Rust host on the generated bindings hashes equal to the C host")

    # --- ABI 0.4 (17.78): threads, layers, user values
    s.eqi(Int(get(kv, "two_worlds_parallel", 0)), 1, "two worlds stepped at once on two threads hash like one stepped alone")
    s.eqi(Int(get(kv, "thread_refused", 0)), LD_ERR_THREAD, "a bound world called from another thread -> LD_ERR_THREAD")
    s.check(Int(get(kv, "thread_refused", 2)) >= 0 and Int(get(kv, "thread_refused", 4)) >= 0, "the owning thread works; after unbinding any thread does")
    s.eqi(Int(get(kv, "thread_refused", 6)), LD_ERR_ARG, "bind_thread flag other than 0 / 1 -> LD_ERR_ARG")
    s.check(get(kv, "mask_ray", 0) == "1" and get(kv, "mask_ray", 1) == "1" and get(kv, "mask_ray", 3) == "0", "raycast mask: all -> near layer 1 box, mask 2 -> far box, mask 4 -> miss")
    s.check(get(kv, "user", 0) == "1" and get(kv, "user", 2) == "1" and Int(get(kv, "user", 4)) == LD_ERR_STALE, "user value set, read back, found; an unknown value -> LD_ERR_STALE")
    # 0.8 (17.97): what EmbedWorld already had, from C
    var h8 = String(bi.str(bi.int(get(kv, "abi8", 0), 16)))
    s.check(h8 == String(native_abi8()), "0.8: capsule, kinematic, materials, ball / distance / hinge / weld joints, one removed: C host hash == native (" + h8 + ")")
    s.check(get(kv, "abi8", 2) == "0" and get(kv, "abi8", 3) == "1" and get(kv, "abi8", 4) == "2" and get(kv, "abi8", 5) == "3" and get(kv, "abi8", 7) == "4",
            "0.8: joints get indices 0..3 in order; ld_world_joint_count counts the removed one too")
    s.check(get(kv, "abi8", 9) == "0" and get(kv, "abi8", 10) == "0" and get(kv, "abi8", 11) == "0" and get(kv, "abi8", 12) == "0" and get(kv, "abi8", 14) == "1",
            "0.8: material friction / softness, set_kinematic, joint_remove return LD_OK; the capsule handle is valid")
    s.check(Int(get(kv, "abi8_err", 0)) == LD_ERR_STALE and Int(get(kv, "abi8_err", 1)) == LD_ERR_ARG and Int(get(kv, "abi8_err", 2)) == LD_ERR_ARG
            and Int(get(kv, "abi8_err", 3)) == LD_ERR_ARG and Int(get(kv, "abi8_err", 4)) == LD_ERR_STALE
            and Int(get(kv, "abi8_err", 5)) == LD_ERR_ARG and Int(get(kv, "abi8_err", 6)) == LD_ERR_ARG,
            "0.8 errors: joint to a removed body -> STALE; negative rest, negative radius, unknown joint, bad material id, negative stiffness -> ARG; kinematic on a removed body -> STALE")
    s.check(Int(get(kv, "poses_err", 0)) == LD_ERR_STALE and Int(get(kv, "poses_err", 1)) == LD_ERR_ARG
            and Int(get(kv, "poses_err", 2)) == LD_ERR_ARG and Int(get(kv, "poses_err", 3)) == LD_ERR_ARG and get(kv, "poses_err", 4) == "2",
            "ld_world_set_poses: a removed body -> STALE; a NaN position, a zero quaternion, a turned heightfield -> ARG")
    # names and scene rows that are not UTF-8 (#498)
    s.check(Int(get(kv, "not_utf8", 1)) == LD_ERR_STATE and Int(get(kv, "not_utf8", 3)) == LD_ERR_ARG
            and Int(get(kv, "not_utf8", 5)) == LD_ERR_ARG and get(kv, "not_utf8", 7) == "1",
            "names and scene rows that are not UTF-8 -> an error code, and the world is unchanged")
    # 0.9 (17.97): what the scene already had, from C
    var h9 = String(bi.str(bi.int(get(kv, "abi9", 0), 16)))
    s.check(h9 == String(native_abi9()), "0.9: hull, mesh, heightfield, limited / sprung hinge, motor, breakable joint: C host hash == native (" + h9 + ")")
    s.check(get(kv, "abi9", 2) == "0" and get(kv, "abi9", 3) == "0" and get(kv, "abi9", 4) == "0" and get(kv, "abi9", 5) == "0",
            "0.9: set_limits / set_spring / set_motor / set_break return LD_OK")
    s.check(Int(get(kv, "abi9", 7)) >= 2 and get(kv, "abi9", 7) == get(kv, "abi9", 8) and get(kv, "abi9", 9) == "1" and Int(get(kv, "abi9", 11)) == LD_ERR_BUFFER,
            "0.9 overlap_sphere: a null buffer counts, a big one gets the same count and the hull, cap 0 -> LD_ERR_BUFFER")
    s.check(get(kv, "abi9", 13) == "1" and abs(Float64(get(kv, "abi9", 14)) - 4.5) < 1e-3 and get(kv, "abi9", 16) == "1" and get(kv, "abi9", 18) == "1",
            "0.9: a sphere swept down from y 5 hits the ground at t 4.5; overlap_box finds the mesh ramp; the heightfield handle is valid")
    s.check(Int(get(kv, "abi9_err", 0)) == LD_ERR_ARG and Int(get(kv, "abi9_err", 1)) == LD_ERR_ARG and Int(get(kv, "abi9_err", 2)) == LD_ERR_ARG
            and Int(get(kv, "abi9_err", 3)) == LD_ERR_ARG and Int(get(kv, "abi9_err", 4)) == LD_ERR_ARG and Int(get(kv, "abi9_err", 5)) == LD_ERR_ARG,
            "0.9 errors: flat hull, index past the vertices, nx below 2, unknown joint, zero quaternion, negative radius -> LD_ERR_ARG ("
            + get(kv, "abi9_err", 0) + " " + get(kv, "abi9_err", 1) + " " + get(kv, "abi9_err", 2) + " " + get(kv, "abi9_err", 3) + " "
            + get(kv, "abi9_err", 4) + " " + get(kv, "abi9_err", 5) + ")")

    # 0.10 (17.97): entities from C
    var h10 = String(bi.str(bi.int(get(kv, "abi10", 0), 16)))
    s.check(h10 == String(native_abi10()), "0.10: a cart with a mount and a turret, a crate under a level root: C host hash == native (" + h10 + ")")
    s.check(get(kv, "abi10", 1) == "0" and get(kv, "abi10", 3) == "0" and get(kv, "abi10", 4) == "0", "0.10: set_parent and get_pose return LD_OK")
    s.check(abs(Float64(get(kv, "abi10", 6))) < 2e-3 and abs(Float64(get(kv, "abi10", 7)) - 0.5) < 2e-3
            and abs(Float64(get(kv, "abi10", 8)) + 1.0) < 2e-3 and get(kv, "abi10", 10) == "1.0000",
            "0.10: the turret rides the cart, 0.5 m up and 1 m along the mount's x ("
            + get(kv, "abi10", 6) + " " + get(kv, "abi10", 7) + " " + get(kv, "abi10", 8) + ")")
    s.check(get(kv, "abi10_tree", 1) == "2" and get(kv, "abi10_tree", 3) == "1" and get(kv, "abi10_tree", 4) == "1"
            and Int(get(kv, "abi10_tree", 5)) == LD_ERR_BUFFER and get(kv, "abi10_tree", 6) == "1" and get(kv, "abi10_tree", 8) == "2",
            "0.10: parent, children (count, fill, short buffer) and body of an entity")
    s.check(get(kv, "abi10_tree", 10) == "3" and get(kv, "abi10_tree", 11) == "-1" and get(kv, "abi10_tree", 13) == "6" and get(kv, "abi10_tree", 14) == "6"
            and get(kv, "abi10_tree", 16) == "5" and get(kv, "abi10_tree", 18) == "1",
            "0.10: 3 bodies and 3 plain entities, all 3D with plane -1; lowering is refused (5), raising a 3D entity is already done (1)")
    s.check(get(kv, "abi10_load", 0) == "0" and get(kv, "abi10_load", 2) == "1" and get(kv, "abi10_load", 4) == "1",
            "0.10: a load gives the same hash and the same parent under the same handles")
    s.check(Int(get(kv, "abi10_err", 0)) == LD_ERR_ARG and Int(get(kv, "abi10_err", 1)) == LD_ERR_ARG and Int(get(kv, "abi10_err", 2)) == LD_ERR_STALE
            and Int(get(kv, "abi10_err", 3)) == LD_ERR_ARG and Int(get(kv, "abi10_err", 4)) == LD_ERR_ARG and Int(get(kv, "abi10_err", 5)) == LD_ERR_ARG
            and Int(get(kv, "abi10_err", 6)) == LD_ERR_STALE and Int(get(kv, "abi10_err", 7)) == LD_ERR_ARG,
            "0.10 errors: cycle, dim 2, zero quaternion, local pose of a body, unknown space, null output -> ARG; unknown parent or entity -> STALE")
    s.check(get(kv, "abi10_follow", 0) == "0" and get(kv, "abi10_follow", 1) == "0" and get(kv, "abi10_follow", 2) == "0"
            and abs(Float64(get(kv, "abi10_follow", 4)) - 6.0) < 1e-3 and abs(Float64(get(kv, "abi10_follow", 5)) - 60.0) < 0.01
            and abs(Float64(get(kv, "abi10_follow", 7)) + 35.0) < 1e-3 and Int(get(kv, "abi10_follow", 9)) == LD_ERR_STALE,
            "0.10: a static deck reaches its parent's new place in one tick, moving, and goes with a teleported root")
    s.check(get(kv, "abi10_events", 0) == "b1m1n1r1w1b2m2n2|r9w9|n3r3w3" and get(kv, "abi10_events", 5) == "0"
            and Int(get(kv, "abi10_events", 7)) == LD_ERR_ARG,
            "0.10: events go from the target up to the world, stop where a subscriber says, and one sent by a subscriber waits a tick ("
            + get(kv, "abi10_events", 0) + ")")
    s.check(get(kv, "abi10_events", 2) == "1" and get(kv, "abi10_events", 3) == "2", "0.10: the ball's landing reaches its root, and the world once per side ("
            + get(kv, "abi10_events", 2) + ", " + get(kv, "abi10_events", 3) + ")")
    s.check(Int(get(kv, "abi10_events_err", 0)) == LD_ERR_CALLBACK and Int(get(kv, "abi10_events_err", 1)) == LD_ERR_STALE
            and Int(get(kv, "abi10_events_err", 2)) == LD_ERR_ARG and Int(get(kv, "abi10_events_err", 3)) == LD_ERR_ARG
            and Int(get(kv, "abi10_events_err", 4)) == LD_ERR_STALE,
            "0.10: a failing subscriber fails the step; bad subscriptions and targets are refused")
    s.check(get(kv, "abi10_tags", 0) == "0" and get(kv, "abi10_tags", 1) == "0" and get(kv, "abi10_tags", 2) == "1" and get(kv, "abi10_tags", 4) == "1"
            and get(kv, "abi10_tags", 6) == "1" and Int(get(kv, "abi10_tags", 8)) == LD_ERR_ARG and Int(get(kv, "abi10_tags", 10)) == LD_ERR_BUFFER
            and Int(get(kv, "abi10_tags", 11)) == LD_ERR_STALE,
            "0.10: 64 tag bits, listed in id order")
    s.check(get(kv, "abi10_groups", 0) == "0" and get(kv, "abi10_groups", 1) == "0" and Int(get(kv, "abi10_groups", 2)) == LD_ERR_ARG
            and get(kv, "abi10_groups", 4) == "1" and get(kv, "abi10_groups", 6) == "0" and get(kv, "abi10_groups", 8) == "1"
            and Int(get(kv, "abi10_groups", 10)) == LD_ERR_STALE and Int(get(kv, "abi10_groups", 11)) == LD_ERR_STALE,
            "0.10: groups")
    var ha = String(bi.str(bi.int(get(kv, "abi11", 0), 16)))
    s.check(ha == String(native_assets()), "0.11: hulls, a mesh and terrain made of assets: C host hash == native (" + ha + ")")
    s.check(get(kv, "abi11", 2) == "1" and get(kv, "abi11", 4) == "0" and get(kv, "abi11", 6) == "0" and get(kv, "abi11", 7) == "1"
            and get(kv, "abi11", 9) == "6", "0.11: ...and == the world its scene makes; the asset of a body")
    s.check(Int(get(kv, "abi11", 11)) == LD_ERR_ARG and Int(get(kv, "abi11", 12)) == LD_ERR_ARG and get(kv, "abi11", 13) == "1",
            "0.11: a scene whose assets are not defined is refused and changes nothing")
    s.check(Int(get(kv, "abi11_err", 1)) == LD_ERR_ARG and get(kv, "abi11_err", 3) == "0" and Int(get(kv, "abi11_err", 5)) == LD_ERR_ARG
            and Int(get(kv, "abi11_err", 7)) == LD_ERR_ARG and Int(get(kv, "abi11_err", 9)) == LD_ERR_ARG and Int(get(kv, "abi11_err", 11)) == LD_ERR_ARG
            and Int(get(kv, "abi11_err", 13)) == LD_ERR_ARG and Int(get(kv, "abi11_err", 15)) == LD_ERR_STALE and Int(get(kv, "abi11_err", 17)) == LD_ERR_ARG,
            "0.11: an asset in use, id 0, null, an undefined id, a dynamic mesh, turned terrain, a removed body")
    var hr = String(bi.str(bi.int(get(kv, "abi12", 0), 16)))
    s.check(hr == String(native_ropes()), "0.12: ropes that carry, part and are cut: C host hash == native (" + hr + ")")
    s.check(get(kv, "abi12", 2) == "0" and get(kv, "abi12", 3) == "1" and get(kv, "abi12", 4) == "2" and get(kv, "abi12", 6) == "0"
            and get(kv, "abi12", 7) == "1" and get(kv, "abi12", 9) == "11" and get(kv, "abi12", 10) == "11" and get(kv, "abi12", 12) == "3"
            and get(kv, "abi12", 14) == "1", "0.12: numbers, which one parted, points, count, the same through a scene")
    s.check(get(kv, "abi12_kept", 0) == "0" and Int(get(kv, "abi12_kept", 1)) == LD_ERR_STALE and get(kv, "abi12_kept", 2) == "1",
            "0.12: a rope between persistent bodies stays in a level change")
    s.check(Int(get(kv, "abi12_err", 1)) == LD_ERR_ARG and Int(get(kv, "abi12_err", 2)) == LD_ERR_ARG and Int(get(kv, "abi12_err", 3)) == LD_ERR_ARG
            and Int(get(kv, "abi12_err", 5)) == LD_ERR_STALE and Int(get(kv, "abi12_err", 7)) == LD_ERR_BUFFER
            and Int(get(kv, "abi12_err", 9)) == LD_ERR_ARG and get(kv, "abi12_err", 11) == "0" and Int(get(kv, "abi12_err", 12)) == LD_ERR_STALE
            and Int(get(kv, "abi12_err", 13)) == LD_ERR_STALE and get(kv, "abi12_err", 15) == "1",
            "0.12: a bad length, hold and world point, a removed body, a short buffer, a bad segment, a removed rope; nothing changed")
    var hc = String(bi.str(bi.int(get(kv, "abi13", 0), 16)))
    s.check(hc == String(native_cloths()), "0.13: cloths that hang, tear, push and are let go: C host hash == native (" + hc + ")")
    s.check(get(kv, "abi13", 2) == "0" and get(kv, "abi13", 3) == "1" and get(kv, "abi13", 4) == "2" and get(kv, "abi13", 6) == "0"
            and Int(get(kv, "abi13", 7)) > 0 and get(kv, "abi13", 9) == "49" and get(kv, "abi13", 10) == "49" and get(kv, "abi13", 12) == "2",
            "0.13: numbers, which one tore, points, count")
    s.check(Int(get(kv, "abi13_scene", 1)) == LD_ERR_STATE and get(kv, "abi13_scene", 3) == "0" and get(kv, "abi13_scene", 5) == "1",
            "0.13: a scene refuses a cloth without an asset; the rest go through one and run the same")
    s.check(get(kv, "abi13_kept", 0) == "0" and Int(get(kv, "abi13_kept", 1)) == LD_ERR_STALE and get(kv, "abi13_kept", 2) == "1",
            "0.13: a cloth on a persistent body stays in a level change")
    var hw = String(bi.str(bi.int(get(kv, "abi14", 0), 16)))
    s.check(hw == String(native_characters()), "0.14: characters that walk, jump, crouch and ride: C host hash == native (" + hw + ")")
    s.check(get(kv, "abi14", 2) == "0" and get(kv, "abi14", 3) == "1" and get(kv, "abi14", 5) == "1" and get(kv, "abi14", 7) == "5"
            and get(kv, "abi14", 8) == "0" and get(kv, "abi14", 9) == "1" and get(kv, "abi14", 11) == "2", "0.14: mode, ground, crouch, riding, count")
    s.check(Int(get(kv, "abi14_scene", 1)) == LD_ERR_STATE and get(kv, "abi14_scene", 3) == "0" and get(kv, "abi14_scene", 5) == "1",
            "0.14: a scene refuses a character that rides; the others go through one and run the same")
    s.check(get(kv, "abi14_kept", 0) == "1" and get(kv, "abi14_kept", 1) == "1", "0.14: a persistent character stays in a level change")
    var args = True
    for i in range(1, 7):
        args = args and Int(get(kv, "abi14_err", i)) == LD_ERR_ARG
    s.check(args and Int(get(kv, "abi14_err", 8)) == LD_ERR_STALE and Int(get(kv, "abi14_err", 9)) == LD_ERR_STALE and get(kv, "abi14_err", 11) == "1",
            "0.14: a bad radius, model and wish, a box, riding nobody's car, a removed one; nothing changed")
    var pw = String(bi.str(bi.int(get(kv, "abi15", 0), 16)))
    s.check(pw == String(native_stream()), "0.15: a partitioned world with a moved origin: C host hash == native (" + pw + ")")
    s.check(get(kv, "abi15", 2) == "32" and get(kv, "abi15", 4) == "1" and get(kv, "abi15", 6) == "1",
            "0.15: the origin, a body's place in the world, one stored scene of two groups")
    s.check(get(kv, "abi15_events", 1) == get(kv, "abi15_events", 3) and get(kv, "abi15_events", 5) == "1",
            "0.15: what went came back with as many entities and joints, and nothing twice: went "
            + get(kv, "abi15_events", 1) + ", came " + get(kv, "abi15_events", 3))
    var ww = String(bi.str(bi.int(get(kv, "abi16", 0), 16)))
    s.check(ww == String(native_water()), "0.16: bodies in 3-D water: C host hash == native (" + ww + ")")
    s.check(get(kv, "abi16", 2) == "0" and get(kv, "abi16", 3) == "1" and get(kv, "abi16", 5) == "1" and get(kv, "abi16", 7) == "5760"
            and get(kv, "abi16", 8) == "5760" and get(kv, "abi16", 10) == "1" and get(kv, "abi16", 12) == "1",
            "0.16: numbers, count, 8 particles a cell, all in the tank, the box floats and the ball sinks")
    s.check(get(kv, "abi16_scene", 0) == "1" and get(kv, "abi16_scene", 1) == "5760", "0.16: the tank goes through a scene")
    var no = True
    for i in range(1, 7):
        no = no and Int(get(kv, "abi16_err", i)) == LD_ERR_ARG
    s.check(no and Int(get(kv, "abi16_err", 8)) == LD_ERR_BUFFER and Int(get(kv, "abi16_err", 10)) == LD_ERR_STALE
            and Int(get(kv, "abi16_err", 11)) == LD_ERR_STALE and get(kv, "abi16_err", 13) == "1",
            "0.16: no spec, no fills, cell 0, NaN, overlapping and outside boxes, a small buffer, a removed tank; nothing changed")
    var bad = 0
    for i in range(1, 7):
        bad += Int(Int(get(kv, "abi15_err", i)) == LD_ERR_ARG)
    s.check(bad == 6 and Int(get(kv, "abi15_err", 8)) == LD_ERR_STATE and Int(get(kv, "abi15_err", 9)) == LD_ERR_STATE
            and get(kv, "abi15_err", 11) == "1", "0.15: bad radii, observer, shift, event, list and rotation; a call before its time; nothing changed")
    var refused = True
    for i in [1, 2, 3, 4, 5, 6, 7]:
        refused = refused and Int(get(kv, "abi13_err", i)) == LD_ERR_ARG
    s.check(refused and Int(get(kv, "abi13_err", 9)) == LD_ERR_STALE and Int(get(kv, "abi13_err", 11)) == LD_ERR_BUFFER
            and Int(get(kv, "abi13_err", 13)) == LD_ERR_ARG and Int(get(kv, "abi13_err", 14)) == LD_ERR_ARG
            and Int(get(kv, "abi13_err", 16)) == LD_ERR_STALE and Int(get(kv, "abi13_err", 17)) == LD_ERR_STALE and get(kv, "abi13_err", 19) == "1",
            "0.13: no spec, thickness 0, a bad index, vertex, asset and turn, null pins, a removed body, a short buffer, a free vertex, bad wind,"
            " a removed cloth; nothing changed")
    var hl = String(bi.str(bi.int(get(kv, "abi10_level", 0), 16)))
    s.check(hl == String(native_level()), "0.10: level A -> A with a persistent player, 60 ticks: C host hash == native (" + hl + ")")
    s.check(get(kv, "abi10_level", 2) == "3" and get(kv, "abi10_level", 3) == "3" and Int(get(kv, "abi10_level", 5)) == LD_ERR_BUFFER
            and get(kv, "abi10_level", 7) == "1" and get(kv, "abi10_level", 9) == "0" and get(kv, "abi10_level", 10) == "0" and get(kv, "abi10_level", 11) == "1",
            "0.10: a scene is exported, instantiated and loaded as a level; the persistent mark is set and read")
    s.check(get(kv, "abi10_level", 13) == "1" and Int(get(kv, "abi10_level", 15)) == LD_ERR_ARG and Int(get(kv, "abi10_level", 16)) == LD_ERR_BUFFER
            and Int(get(kv, "abi10_level", 17)) == LD_ERR_STALE, "0.10: cut rows, a short buffer and an unknown parent change nothing")
    s.check(get(kv, "abi10_kept", 1) == "1" and get(kv, "abi10_kept", 3) == "1" and get(kv, "abi10_kept", 5) == "0"
            and Int(get(kv, "abi10_kept", 7)) == LD_ERR_STALE and Int(get(kv, "abi10_kept", 8)) == LD_ERR_STALE and get(kv, "abi10_kept", 10) == "0"
            and get(kv, "abi10_kept", 11) == "0" and get(kv, "abi10_kept", 13) == "1" and get(kv, "abi10_kept", 15) == "m7",
            "0.10: old handles map to new ones or are stale, and a subscription goes along with its entity")
    s.check(get(kv, "abi10_clear", 0) == "0" and get(kv, "abi10_clear", 2) == "2" and get(kv, "abi10_clear", 4) == "0", "0.10: clearing the level leaves the player")
    s.check(get(kv, "abi10_despawn", 1) == "1" and get(kv, "abi10_despawn", 3) == "0" and get(kv, "abi10_despawn", 5) == "0"
            and get(kv, "abi10_despawn", 6) == "0" and get(kv, "abi10_despawn", 7) == "1" and get(kv, "abi10_despawn", 9) == "0"
            and Int(get(kv, "abi10_despawn", 11)) == LD_ERR_STALE and Int(get(kv, "abi10_despawn", 13)) == LD_ERR_HANDLE,
            "0.10: the refused calls changed nothing; despawning the cart removes its body, mount and turret, not the crate")

    # --- navigation parity
    var vs = List[Vec3]()
    var raw = List[Real]()
    for x in [-5, 0, -5, 5, 0, -5, 5, 0, 5, -5, 0, 5]:
        raw.append(Real(x))
    for x in [-0.2, 0.0, -5.0, 0.2, 0.0, -5.0, 0.2, 0.0, 3.0, -0.2, 0.0, 3.0]:
        raw.append(Real(x))
    for x in [-0.2, 2.0, -5.0, 0.2, 2.0, -5.0, 0.2, 2.0, 3.0, -0.2, 2.0, 3.0]:
        raw.append(Real(x))
    for i in range(12):
        vs.append(_v(raw[3 * i], raw[3 * i + 1], raw[3 * i + 2]))
    var ts = List[Int]()
    for t in [0, 2, 1, 0, 3, 2, 8, 10, 9, 8, 11, 10, 4, 5, 9, 4, 9, 8, 6, 7, 11, 6, 11, 10, 5, 6, 10, 5, 10, 9, 7, 4, 8, 7, 8, 11]:
        ts.append(t)
    var nav = EmbedNav(vs, ts, NavBakeConfig.default())
    var path = nav.find_path(_v(-3, 0, -3), _v(3, 0, -3))
    s.eqi(Int(get(kv, "nav_bake", 0)), 0, "nav bake -> LD_OK")
    s.eqi(Int(get(kv, "nav_points", 0)), len(path.points), "C path point count == native")
    s.almost(Float64(get(kv, "nav_points", 2)), Float64(path.length()), "C path length == native", tol=2e-3)
    s.check(path.length() > 12.6, "path goes around the wall (straight line is 6 m, wall end detour >= 12.6 m)")
    s.eqi(Int(get(kv, "nav_small", 0)), LD_ERR_BUFFER, "path into a 1-point buffer -> LD_ERR_BUFFER")
    s.eqi(Int(get(kv, "nav_bad_index", 0)), LD_ERR_ARG, "triangle index out of range -> LD_ERR_ARG")
    s.eqi(Int(get(kv, "nav_destroy", 0)), 0, "nav destroy -> LD_OK")

    # --- v0.x freeze
    var header = String(Python.import_module("pathlib").Path("embed/ludens.h").read_text())
    var frozen = String(Python.import_module("pathlib").Path("embed/abi_v0.txt").read_text())
    var missing = 0
    var frozen_lines = 0
    for line in frozen.split("\n"):
        var l = String(line).strip()
        if l.byte_length() == 0 or l.startswith("#"):
            continue
        frozen_lines += 1
        if not header.__contains__(String(l)):
            missing += 1
            print("  frozen line missing from ludens.h:", l)
    s.check(frozen_lines >= 35, "abi_v0.txt lists the frozen declarations (" + String(frozen_lines) + ")")
    s.eqi(missing, 0, "every frozen declaration still in ludens.h verbatim")
    var re = Python.import_module("re")
    var declared = bi.set(re.findall("\\b(ld_[a-z_0-9]+)\\(", header))
    # ELF: the dynamic symbol table; Mach-O (macOS) has none by that name --
    # `nm -g -U` lists defined globals there, with a leading underscore
    var darwin = String(Python.import_module("sys").platform) == "darwin"
    var syms = _sh(sp, Python.list("nm", "-g", "-U", lib) if darwin else Python.list("nm", "-D", "--defined-only", lib))
    var exported = bi.set()
    for line in syms.split("\n"):
        var parts = List(String(line).split(" "))
        if len(parts) == 3 and String(parts[1]) == "T":
            var raw = String(parts[2])
            var name = String(raw[byte=1:]) if darwin and raw.startswith("_") else raw
            _ = exported.add(name)
    var extra = bi.sorted(exported - declared)
    var undeclared = bi.sorted(declared - exported)
    s.eqi(Int(py=len(extra)), 0, "library exports nothing beyond the header " + String(extra))
    s.eqi(Int(py=len(undeclared)), 0, "every header function is exported " + String(undeclared))
    _ = Python.import_module("shutil").rmtree(tmp)
    s.finish()
