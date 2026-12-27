"""Client-side checks for the installed `ludens` wheel (ROADMAP 17.21).

Run by tests/test_python_binding.mojo with the python of a fresh venv the
wheel was pip-installed into, from a temp working directory, with a minimal
environment:

    python client_check.py FORBIDDEN_PREFIX WORKDIR

FORBIDDEN_PREFIX is the repository root: no module or shared library may be
loaded from under it. Prints `key value` lines (compared by the Mojo test
against native runs) and `check <ok|FAIL> <label>` lines; exits non-zero if
any check failed.
"""

import math
import os
import sys
import textwrap

import ludens
from ludens import BEGAN, ENDED, POST, PRE

FORBIDDEN = os.path.realpath(sys.argv[1]) + os.sep
WORK = sys.argv[2]
failures = 0


def check(cond, label):
    global failures
    print("check %s %s" % ("ok" if cond else "FAIL", label))
    if not cond:
        failures += 1


def raises(exc_type, fn):
    try:
        fn()
    except exc_type as e:
        return e
    return None


# ---------------------------------------------------------------- isolation
check(not os.path.realpath(ludens.__file__).startswith(FORBIDDEN), "ludens imported from the venv, not the repo: " + ludens.__file__)
check(os.path.dirname(ludens.library_path) == os.path.dirname(ludens.__file__), "libludens.so loaded from the installed package")
check(ludens.abi_version() == (0, 16), "abi_version == (0, 16)")


# ------------------------------------------------- parity scenario (test_capi)
def build_scene(w):
    w.add_box((0, -0.5, 0), (20, 0.5, 20), mass=0, static=True)
    for i in range(4):
        for k in range(2):
            w.add_box((-3 + 2.0 * i, 0.25 + 0.51 * k, 2), (0.25, 0.25, 0.25), mass=1)
    for i in range(3):
        w.add_sphere((-2 + 2.0 * i, 1 + 0.5 * i, -2), 0.3, mass=0.5)
    return w.add_box((0, 0.4, 0), (0.4, 0.4, 0.4), mass=2)


VX = (3.0, 0.0, -3.0, 0.0)
VZ = (0.0, 3.0, 0.0, -3.0)
counts = {"pre": 0, "post": 0, "began": 0, "ended": 0}

with ludens.World(1.0 / 60.0, (0, -9.8, 0)) as w:
    player = build_scene(w)

    @w.system(PRE)
    def drive(world, dt, tick):
        k = (tick // 60) % 4
        vy = player.state().vel[1]
        player.set_velocity((VX[k], vy, VZ[k]))
        counts["pre"] += 1

    @w.system(POST)
    def post(world, dt, tick):
        counts["post"] += 1

    def on_contact(world, ev):
        counts["began" if ev.kind == BEGAN else "ended"] += 1

    w.subscribe_contacts(on_contact, kinds=(BEGAN, ENDED))
    buffered = 0
    for _ in range(120):
        w.step(1.0 / 60.0)
        buffered += sum(1 for e in w.events() if e.kind == BEGAN)
    w.step_ticks(120)
    buffered += sum(1 for e in w.events() if e.kind == BEGAN)
    print("tick", w.tick)
    print("hash", w.hash())
    print("began", counts["began"], "ended", counts["ended"])
    st = player.state()
    print("player %.6f %.6f %.6f" % st.pos)
    check(counts["pre"] == 240 and counts["post"] == 240, "PRE / POST Python systems ran once per tick")
    check(buffered == counts["began"], "events() BEGAN count == subscriber count")

    hit = w.raycast((0, 5, -2), (0, -1, 0), 20)
    check(hit is not None and hit.body.alive and abs(hit.t - 4.4) < 0.1, "raycast hits the middle sphere (t=%.4f)" % (hit.t if hit else -1))
    check(w.raycast((0, 5, 0), (0, 1, 0), 20) is None, "raycast into empty space -> None")
    bodies, poses = w.bodies()
    check(len(bodies) == 13 and bodies[-1] == player and poses[-1][:3] == st.pos, "bodies() handles and poses line up")
    import ctypes

    buf = (ctypes.c_float * (7 * 13))()
    check(w.poses_into(buf) == 13 and tuple(buf[7 * 12 : 7 * 12 + 3]) == st.pos, "poses_into fills a caller buffer")
    # ABI 0.2: bulk pose write, counters
    moved = [(float(i), 5.0, 0.0, 0.0, 0.0, 0.0, 1.0) for i in range(len(bodies))]
    check(w.set_poses(bodies, moved) == len(bodies), "set_poses writes every pose in one call")
    _, back = w.bodies()
    check(all(abs(back[i][0] - float(i)) < 1e-6 and abs(back[i][1] - 5.0) < 1e-6 for i in range(len(back))), "set_poses round-trips through get_bodies")
    cn = w.counters()
    check(isinstance(cn, dict) and "nan_quarantined" in cn and all(v >= 0 for v in cn.values()), "counters() names every counter")

    # ABI 0.3: physics capture
    w.capture_begin(30)
    w.step_ticks(45)
    w.capture_end()
    cap = w.capture_bytes()
    w.step_ticks(5)
    import struct

    magic, version, key_every, frames = struct.unpack("<4q", cap[:32])
    check(magic == 0x5041434C and version == 2 and key_every == 30 and frames == 45, "capture_bytes: 45 frames recorded, recording stops at capture_end")
    check(isinstance(raises(ludens.ArgumentError, lambda: w.capture_begin(0)), ludens.ArgumentError), "capture_begin(0) -> ArgumentError")

    # save / load replay
    blob = w.save()
    w.step_ticks(60)
    ha = w.hash()
    w.load(blob)
    w.step_ticks(60)
    check(w.hash() == ha, "save, run 60, load, run 60: same hash")
    check(isinstance(raises(ludens.FormatError, lambda: w.load(b"garbage")), ludens.FormatError), "load(garbage) -> FormatError")

    # transfer (ABI 0.7)
    tb = w.transfer_save(["zone", "sensor"])
    w.step_ticks(60)
    hc = w.hash()
    w.transfer_load(tb, ["sensor", "zone"])
    w.step_ticks(60)
    check(w.hash() == hc, "transfer_save, run 60, transfer_load (names in another order), run 60: same hash")
    e = raises(ludens.TransferError, lambda: w.transfer_load(tb, ["zone"]))
    check(isinstance(e, ludens.TransferError) and e.code == -106 and e.reason == "registered names differ", "missing name -> TransferError(registered names differ)")
    e = raises(ludens.TransferError, lambda: w.transfer_load(tb[:-1], ["zone", "sensor"]))
    check(isinstance(e, ludens.TransferError) and e.reason == "truncated", "truncated blob -> TransferError(truncated)")
    check(isinstance(raises(ludens.ArgumentError, lambda: w.transfer_save(["a\nb"])), ludens.ArgumentError), "a name with a newline -> ArgumentError")
    w.transfer_load(tb, ["zone", "sensor"])  # back to the state before the replay above

    # errors
    victim = w.add_sphere((5, 3, 5), 0.2)
    victim.remove()
    check(isinstance(raises(ludens.StaleBodyError, victim.remove), ludens.StaleBodyError), "remove twice -> StaleBodyError")
    check(not victim.alive, "removed body reads dead")
    e = raises(ludens.ArgumentError, lambda: w.add_box((math.nan, 0, 0), (1, 1, 1)))
    check(e is not None and "finite" in str(e), "NaN position -> ArgumentError with the engine's message")
    check(raises(ludens.ArgumentError, lambda: w.add_box((0, 0), (1, 1, 1))) is not None, "2-element position -> ArgumentError")

    class Boom(RuntimeError):
        pass

    def bad(world, dt, tick):
        raise Boom("from a system")

    sid = w.add_system(bad)
    t0 = w.tick
    err = raises(Boom, lambda: w.step_ticks(5))
    check(err is not None and isinstance(err.__cause__, ludens.CallbackError), "Python exception in a system re-raised from step (cause CallbackError)")
    check(w.tick == t0, "failing PRE system stops the step before physics")
    w.remove_system(sid)
    check(w.step_ticks(2) == 2, "world steps again after the failing system is removed")

    def destroy_inside(world, dt, tick):
        world.close()

    sid = w.add_system(destroy_inside)
    err = raises(ludens.StateError, lambda: w.step_ticks(1))
    check(err is not None, "close() from inside a system -> StateError (world stays valid)")
    w.remove_system(sid)

check(isinstance(raises(ludens.HandleError, lambda: w.tick), ludens.HandleError), "use after close -> HandleError")
check(raises(ludens.ArgumentError, lambda: ludens.World(dt=0)) is not None, "World(dt=0) -> ArgumentError")


# --------------------------------------------------------- entities (0.10): the scene of test_capi's native_abi10
with ludens.World(dt=1.0 / 60.0, gravity=(0, -9.8, 0)) as w:
    w.add_box((0, -0.5, 0), (20, 0.5, 20), mass=0, static=True)
    cart = w.add_box((0, 0.5, 0), (1, 0.25, 0.5), mass=5)
    crate = w.add_box((4, 0.5, 0), (0.5, 0.5, 0.5), mass=1)
    s45 = 0.70710678
    level = w.spawn_entity((10, 0, 0))
    mount = w.spawn_entity((0, 0.5, 0), (0, s45, 0, s45), parent=cart.entity)
    turret = w.spawn_entity((1, 0, 0), parent=mount)
    crate.entity.parent = level
    cart.set_velocity((1, 0, 0))
    w.step_ticks(60)
    print("abi10_hash %d" % w.hash())
    at, rot = turret.pose()
    base = cart.state().pos
    check(math.dist(at, (base[0], base[1] + 0.5, base[2] - 1.0)) < 2e-3, "a turret on a turned mount rides the cart")
    check(turret.local_pose()[0] == (1, 0, 0) and turret.parent == mount and level.parent is None, "local pose and parent")
    check(level.children() == [crate.entity] and crate.entity.body == crate and mount.body is None, "children and body")
    check(cart.entity.dim == 3 and cart.entity.plane is None and len(w.entities()) == 6, "dimension and the list of entities")
    check(cart.entity.request_lower() == ludens.DIM_REFUSED_INVALID and cart.entity.request_raise() == ludens.DIM_ALREADY, "dimension requests return a code")
    level.set_local_pose((0, 3, 0))
    check(level.pose()[0] == (0, 3, 0), "an entity without a body is placed with set_local_pose")

    deck = w.add_box((12, 5, 0), (0.5, 0.1, 0.5), mass=0, static=True)
    deck.entity.parent = level
    level.set_local_pose((0, 4, 0))
    w.step_ticks(1)
    check(math.dist(deck.state().pos, (12, 6, 0)) < 1e-5, "a static body follows the entity it hangs on")
    level.teleport((0, 3, -50))
    check(math.dist(deck.state().pos, (12, 5, -50)) < 1e-5, "and is teleported with it")

    heard = []

    def hear(name, answer=0):
        def fn(_w, ev):
            heard.append((name, ev.code, ev.at))
            return answer

        return fn

    turret.subscribe(hear("turret"), kinds=(ludens.SENT,))
    on_mount = mount.subscribe(hear("mount", ludens.STOP), kinds=(ludens.SENT,))
    w.subscribe_world(hear("world"), kinds=(ludens.SENT,))
    turret.send(4)
    w.step_ticks(1)
    w.unsubscribe_entity(on_mount)
    turret.send(5, -1)
    w.step_ticks(1)
    check(
        heard == [("turret", 4, turret), ("mount", 4, mount), ("turret", 5, turret), ("world", 5, None)],
        "an event climbs from its target until a subscriber stops it",
    )

    def bad(_w, _ev):
        raise KeyError("from a subscriber")

    mount.subscribe(bad, kinds=(ludens.SENT,))
    mount.send(1)
    check(raises(KeyError, lambda: w.step_ticks(1)) is not None, "an exception in an entity subscriber reaches the caller")
    turret.tags = 1 << 63 | 2
    crate.entity.tags = 2
    check(turret.tags == 1 << 63 | 2 and {e.handle for e in w.entities_tagged(2)} == {turret.handle, crate.entity.handle}, "tags")
    crate.entity.join(level)
    turret.join(level)
    check(level.members() == [crate.entity, turret] and turret.groups() == [level], "groups")
    turret.leave(level)
    check(level.members() == [crate.entity] and turret.parent == mount, "leaving a group does not touch the parent")

    def loop():
        cart.entity.parent = turret

    check(raises(ludens.ArgumentError, loop) is not None, "a parent loop -> ArgumentError")
    check(raises(ludens.ArgumentError, lambda: w.spawn_entity((0, 0, 0), dim=2, plane=0)) is not None, "dim 2 -> ArgumentError until the 2D world is there")
    cart.entity.despawn()
    check(not (cart.alive or mount.alive or turret.alive) and crate.alive, "despawn takes the subtree with its bodies")
    check(raises(ludens.StaleBodyError, turret.pose) is not None, "a despawned entity -> StaleBodyError")


# ---------------------------------------------------------------- navigation
verts = [(-5, 0, -5), (5, 0, -5), (5, 0, 5), (-5, 0, 5),
         (-0.2, 0, -5), (0.2, 0, -5), (0.2, 0, 3), (-0.2, 0, 3),
         (-0.2, 2, -5), (0.2, 2, -5), (0.2, 2, 3), (-0.2, 2, 3)]
tris = [(0, 2, 1), (0, 3, 2), (8, 10, 9), (8, 11, 10), (4, 5, 9), (4, 9, 8), (6, 7, 11), (6, 11, 10),
        (5, 6, 10), (5, 10, 9), (7, 4, 8), (7, 8, 11)]
with ludens.NavMesh(verts, tris) as nav:
    path = nav.find_path((-3, 0, -3), (3, 0, -3), max_points=2)
    length = sum(math.dist(path[i - 1], path[i]) for i in range(1, len(path)))
    print("nav_points %d len %.3f" % (len(path), length))
    check(nav.poly_count > 0, "navmesh has polygons")
check(raises(ludens.ArgumentError, lambda: ludens.NavMesh(verts, [(0, 1, 99)])) is not None, "triangle index out of range -> ArgumentError")


# ------------------------------------------------------------------- cvars
reg = ludens.CVarRegistry()
seen = []
reg.define("game.speed", 1.5, min=0.0, max=10.0, help="player speed scale", on_change=lambda cv, o, n: seen.append((o, n)))
reg.define("game.god", False)
reg.define("game.lives", 3, min=0)
check(reg.exec("game.speed 2.5") == "2.5" and seen == [(1.5, 2.5)], "console `name value` sets and notifies")
check(reg.exec("game.god on") == "1" and reg["game.god"] is True, "bool cvar parses `on`")
check(raises(ludens.ArgumentError, lambda: reg.set("game.speed", 11)) is not None and reg["game.speed"] == 2.5, "out-of-range set rejected, value kept")
check(raises(ludens.ArgumentError, lambda: reg.set("game.lives", "2.5")) is not None, "int cvar rejects 2.5")
check(raises(ludens.ArgumentError, lambda: reg.exec("nope 1")) is not None, "unknown cvar rejected")
bad_cfg = "game.lives 5\ngame.speed fast\n"
check(raises(ludens.ArgumentError, lambda: reg.load(bad_cfg)) is not None and reg["game.lives"] == 3, "config with a bad line applies nothing")
dumped = reg.dump()
reg2 = ludens.CVarRegistry()
reg2.define("game.speed", 1.5, min=0.0, max=10.0)
reg2.define("game.god", False)
reg2.define("game.lives", 3, min=0)
reg2.load(dumped)
values = lambda text: [l.split("#")[0].strip() for l in text.splitlines()]
check(values(reg2.dump()) == values(dumped) and reg2["game.speed"] == 2.5, "dump -> load round-trips")


def tuned_run(change):
    with ludens.World() as tw:
        reg = ludens.bind_world(tw)
        build_scene(tw)
        tw.step_ticks(60)
        if change == "cvar":
            reg.exec("physics.iterations 1")
            reg.exec("physics.gravity_y -3.0")
        elif change == "direct":
            tw.set_solver(1, 4)
            tw.set_gravity((0, -3.0, 0))
        tw.step_ticks(60)
        return tw.hash()


plain = tuned_run(None)
via_cvar = tuned_run("cvar")
direct = tuned_run("direct")
with ludens.World() as tw:
    build_scene(tw)
    tw.step_ticks(120)
    unbound = tw.hash()
check(via_cvar == direct, "live cvar change at tick 60 == direct set_solver / set_gravity at tick 60")
check(via_cvar != plain, "the cvar change had an effect")
check(plain == unbound, "binding cvars with defaults does not change the simulation")


# --------------------------------------------------------------- hot reload
src_v1 = textwrap.dedent("""
    def system(world, dt, tick, state):
        state["calls"] = state.get("calls", 0) + 1
        p = world.body(state["player"])
        p.set_velocity((2.0, p.state().vel[1], 0.0))
""")
src_v2 = textwrap.dedent("""
    def system(world, dt, tick, state):
        state["calls"] = state.get("calls", 0) + 1
        p = world.body(state["player"])
        p.set_velocity((0.0, p.state().vel[1], -2.0))
""")
src_broken = "def system(world, dt, tick, state)\n    pass\n"
src_v3 = src_v2 + textwrap.dedent("""
    def migrate(state):
        state["migrated"] = True
""")
mod = os.path.join(WORK, "hot_sys.py")
open(mod, "w").write(src_v1)
with ludens.World() as hw:
    hp = build_scene(hw)
    hs = ludens.HotSystem(hw, mod)
    hs.state["player"] = hp.handle
    hw.step_ticks(60)
    open(mod, "w").write(src_v2)
    hw.step_ticks(60)
    hot_hash = hw.hash()
    check(hs.reloads == 1 and hs.failures == 0, "edit picked up: 1 reload")
    check(hs.state["calls"] == 120, "state dict survives the reload (120 calls)")
    open(mod, "w").write(src_broken)
    hw.step_ticks(10)
    check(hs.failures == 1 and "SyntaxError" in (hs.last_error or "") and hs.state["calls"] == 130, "syntax error keeps the old function running")
    open(mod, "w").write(src_v3)
    hw.step_ticks(1)
    check(hs.reloads == 2 and hs.state.get("migrated") is True and hs.last_error is None, "fixed edit reloads and runs migrate(state)")

with ludens.World() as rw:
    rp = build_scene(rw)

    def switched(world, dt, tick):
        vx, vz = (2.0, 0.0) if tick < 60 else (0.0, -2.0)
        rp.set_velocity((vx, rp.state().vel[1], vz))

    rw.add_system(switched)
    rw.step_ticks(120)
    check(rw.hash() == hot_hash, "hot reload at tick 60 == switching functions at tick 60 (same hash)")


# ---------------------------------------------------------------- host mapping (0.4)
import threading

with ludens.World() as mw:
    near = mw.add_box((2, 0, 0), (0.5, 0.5, 0.5), mass=0, static=True)
    far = mw.add_box((4, 0, 0), (0.5, 0.5, 0.5), mass=0, static=True)
    near.set_layer(1, 0xFFFFFFFF)
    far.set_layer(2, 0xFFFFFFFF)
    h_all = mw.raycast((0, 0, 0), (1, 0, 0))
    h_2 = mw.raycast((0, 0, 0), (1, 0, 0), mask=2)
    h_none = mw.raycast((0, 0, 0), (1, 0, 0), mask=4)
    check(h_all.body == near and h_2.body == far and h_none is None, "raycast mask selects layers: all -> near, 2 -> far, 4 -> none")
    near.user = 1001
    far.user = 1002
    check(mw.find_user(1002) == far and near.user == 1001 and mw.find_user(7) is None, "user values attach to bodies and map back")
    blob = mw.save()
    with ludens.World() as lw:
        lw.load(blob)
        check(lw.find_user(1001) is not None and lw.find_user(1001).user == 1001, "user values survive save / load")
    far.remove()
    check(mw.find_user(1002) is None, "a removed body's user value is gone")
    mw.bind_thread()
    seen = []
    t = threading.Thread(target=lambda: seen.append(raises(ludens.ThreadError, lambda: mw.tick)))
    t.start()
    t.join()
    check(seen[0] is not None and mw.tick == 0, "a bound world refuses other threads (ThreadError), works on its own")
    mw.bind_thread(False)
    seen2 = []
    t2 = threading.Thread(target=lambda: seen2.append(mw.tick))
    t2.start()
    t2.join()
    check(seen2 == [0], "after unbinding another thread may use it")

with ludens.World() as ua, ludens.World() as ub:
    pa = build_scene(ua)
    pb = build_scene(ub)
    for i, b in enumerate(ub.bodies()[0]):
        b.user = 5000 + i
    ua.step_ticks(60)
    ub.step_ticks(60)
    check(pa.state() == pb.state(), "user values do not change the simulation")


# ---------------------------------------------------------------- units (ABI 0.5)
def scaled_scene(w, k):
    w.add_box((0, -0.5 * k, 0), (20 * k, 0.5 * k, 20 * k), mass=0, static=True)
    out = []
    for i in range(4):
        for j in range(2):
            out.append(w.add_box(((-3 + 2.0 * i) * k, (0.25 + 0.51 * j) * k, 2 * k), (0.25 * k, 0.25 * k, 0.25 * k), mass=1))
    return out


K = 128.0
with ludens.World(1.0 / 60.0, (0, -9.8, 0)) as m1, ludens.World(1.0 / 60.0, (0, -9.8 * K, 0)) as mk, ludens.World(1.0 / 60.0, (0, -9.8 * K, 0)) as mn:
    b1 = scaled_scene(m1, 1.0)
    bk = scaled_scene(mk, K)
    bn = scaled_scene(mn, K)
    mk.set_unit_scale(K)
    for wv in (m1, mk, mn):
        wv.step_ticks(120)
    same = all(tuple(x * K for x in a.state().pos) == tuple(b.state().pos) for a, b in zip(b1, bk, strict=True))
    drift = max(abs(a.state().pos[1] * K - b.state().pos[1]) / K for a, b in zip(b1, bn, strict=True))
    check(same, "a world in units of 1/128 m with set_unit_scale(128) is the metre world x 128, bit for bit")
    check(drift > 0, "without set_unit_scale the same world differs (by %.2g m)" % drift)
    check(raises(ludens.LudensError, lambda: mk.set_unit_scale(0)) is not None, "set_unit_scale(0) is rejected")


# ---------------------------------------------------------------- ABI 0.6 (17.90)
with ludens.World(dt=1 / 60, gravity=(0, -9.81, 0)) as fw:
    ground = fw.add_box((0, -1, 0), (20, 1, 20), mass=0, static=True)
    frags = fw.add_fracture_box((0, 3, 0), (0.5, 0.5, 0.5), pieces=10, seed=2, stress=2.0e3)
    check(len(frags) >= 4, "add_fracture_box returns fragment handles (%d)" % len(frags))
    broken = 0
    for _ in range(90):
        fw.step_ticks(1)
        broken += len(fw.fracture_events())
    check(broken > 0, "a falling fractured box reports broken welds (%d)" % broken)
    frame = fw.export_frame()
    check(frame[:4] == b"LDF1" and len(frame) == 24 + 72 * (len(frags) + 1), "export_frame has the LDF1 header and one record per body")
with ludens.World(dt=1 / 60, gravity=(0, -9.81, 0)) as ww:
    check(ww.add_water(80, 24, 0.025, (0.0, 0.0, 0.25, 0.5), seed=5) > 100, "add_water fills the tank with particles")
    bubbles = 0
    for _ in range(90):
        ww.step_ticks(1)
        bubbles += len(ww.bubble_events())
    check(bubbles > 0, "a dam break reports bubble events (%d)" % bubbles)
    check(raises(ludens.LudensError, lambda: ww.save()) is not None, "a world with a tank refuses to save")
with ludens.World(dt=1 / 60, gravity=(0, -9.81, 0)) as mw:
    mw.add_box((0, -1, 0), (20, 1, 20), mass=0, static=True)
    ball = mw.add_sphere((0, 0.6, 0), 0.5, mass=1.0)
    ball.material = 9
    check(ball.material == 9, "Body.material round-trips")
    seen = []
    for _ in range(60):
        mw.step_ticks(1)
        seen += mw.events_ex()
    check(any(e.material_a == 9 or e.material_b == 9 for e in seen), "events_ex carries the body's material id")
    check(any(e.normal_impulse > 0 for e in seen), "events_ex carries a normal impulse")

# ---------------------------------------- 0.8 (17.97): the abi8 scene of test_capi / test_python_binding
with ludens.World(dt=1 / 60, gravity=(0, -9.8, 0)) as jw:
    jw.add_box((0, -0.5, 0), (20, 0.5, 20), mass=0, static=True)
    jw.set_material_friction(0, 0.25)
    jw.set_material_softness(0, 30, 0.5)
    cap = jw.add_capsule((0, 2, 0), 0.25, 0.5, mass=1)
    kin = jw.add_box((3, 0.5, 0), (0.5, 0.5, 0.5), mass=1)
    kin.set_kinematic()
    kin.set_velocity((-1, 0, 0))
    ja = jw.add_box((-2, 3, 0), (0.25, 0.25, 0.25), mass=0, static=True)
    jb = jw.add_box((-2, 2, 0), (0.25, 0.25, 0.25), mass=1)
    jc = jw.add_box((-2, 1, 0), (0.25, 0.25, 0.25), mass=1)
    jd = jw.add_box((-1, 1, 0), (0.25, 0.25, 0.25), mass=1)
    je = jw.add_box((-1, 2, 0), (0.25, 0.25, 0.25), mass=1)
    idx = [jw.add_ball_joint(ja, jb, (0, -0.5, 0), (0, 0.5, 0)),
           jw.add_distance_joint(jb, jc, (0, -0.25, 0), (0, 0.25, 0), 0.5),
           jw.add_hinge_joint(jc, jd, (0.5, 0, 0), (-0.5, 0, 0), (0, 0, 1)),
           jw.add_weld_joint(jd, je, (0, 0.5, 0), (0, -0.5, 0))]
    jw.step_ticks(120)
    jw.remove_joint(idx[3])
    jw.step_ticks(60)
    check(idx == [0, 1, 2, 3] and jw.joint_count == 4, "joints get indices 0..3; joint_count counts the removed one")
    print("abi8_hash", jw.hash())
    je.remove()
    check(raises(ludens.StaleBodyError, lambda: jw.add_ball_joint(je, ja, (0, 0, 0), (0, 0, 0))) is not None,
          "a joint to a removed body raises StaleBodyError")
    check(raises(ludens.ArgumentError, lambda: jw.add_distance_joint(ja, jb, (0, 0, 0), (0, 0, 0), -1)) is not None,
          "a negative rest length raises ArgumentError")

# ---------------------------------------- 0.11: shape assets (test_python_binding's native_assets)
ROCK = 0x9C1D22AA5E0B7F31


def asset_world():
    out = ludens.World(dt=1 / 60, gravity=(0, -9.8, 0))
    out.define_hull(ROCK, [(0.7 if i & 1 else -0.3, 0.4 if i & 2 else -0.4, 0.25 if i & 4 else -0.25) for i in range(8)])
    out.define_trimesh(2, [(-2, 0, -2), (2, 0.5, -2), (2, 0.5, 2), (-2, 0, 2)], [0, 2, 1, 0, 3, 2])
    out.define_heightfield(3, [0.125 * (i % 3) for i in range(25)], 5, 5, 2, origin=(-4, -4))
    return out


with asset_world() as aw, asset_world() as bw, ludens.World(dt=1 / 60, gravity=(0, -9.8, 0)) as nw:
    aw.add_asset(3, (0, 0, 0), static=True)
    aw.add_asset(2, (1, 1, 0), static=True)
    for i in range(4):
        rock = aw.add_asset(ROCK, (0.25 * i, 2.5 + i, 0), (0, 0.6, 0, 0.8), mass=1.5)
    rows = aw.export_scene()
    bw.instantiate(rows)
    aw.step_ticks(120)
    bw.step_ticks(120)
    print("asset_hash", aw.hash())
    check(aw.hash() == bw.hash(), "hulls, a mesh and terrain made of assets go through a scene")
    check(rock.asset == ROCK and ("body.5.asset", "@9c1d22aa5e0b7f31") in rows, "the asset of a body, and of its row")
    h = nw.hash()
    err = raises(ludens.ArgumentError, lambda: nw.instantiate(rows))
    check(err is not None and "@0000000000000003" in str(err) and nw.hash() == h, "a scene whose assets are not defined is refused, by name")
    check(raises(ludens.ArgumentError, lambda: aw.define_hull(ROCK, [(0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1)])) is not None,
          "other contents for an asset in use are refused")

# ---------------------------------------- 0.12: ropes (test_python_binding's native_ropes)
with ludens.World(dt=1 / 60, gravity=(0, -9.8, 0)) as rw, ludens.World(dt=1 / 60, gravity=(0, -9.8, 0)) as sw:
    beam = rw.add_box((0, 5, 0), (0.5, 0.1, 0.5), mass=0, static=True)
    crate = rw.add_box((1, 4, 0), (0.25, 0.25, 0.25), mass=2)
    heavy = rw.add_box((-1, 4, 0), (0.25, 0.25, 0.25), mass=2)
    r0 = rw.add_rope((beam, (0, -0.1, 0)), (crate, (0, 0.25, 0)), 2, 10, 0.25)
    r1 = rw.add_rope((beam, (0, -0.1, 0)), (heavy, (0, 0.25, 0)), 2, 10, 0.25, break_tension=5)
    r2 = rw.add_rope((ludens.ROPE_POINT, (3, 3, 0)), (ludens.ROPE_FREE, (4, 3, 0)), 1.5, 6, 0.25, radius=0.0625, compliance=1e-6)
    sw.instantiate(rw.export_scene())
    for wx in (rw, sw):
        wx.step_ticks(60)
        check((wx.rope_is_cut(r0), wx.rope_is_cut(r1)) == (False, True), "the rope with a break tension parted, the other holds")
        wx.cut_rope(r0, 3)
        wx.step_ticks(30)
    print("rope_hash", rw.hash())
    check(rw.hash() == sw.hash() and rw.rope_count == 3, "ropes go through a scene")
    pts = rw.rope_points(r2)
    check(len(pts) == 7 and pts[0] == (3, 3, 0), "the points of a rope")
    check(raises(ludens.ArgumentError, lambda: rw.add_rope((ludens.ROPE_POINT, (0, 0, 0)), (crate, (0, 0, 0)), 1, 4, 1)) is not None,
          "a crate on a world point is refused")
    rw.remove_rope(r2)
    check(raises(ludens.LudensError, lambda: rw.rope_points(r2)) is not None and rw.rope_count == 2, "a removed rope is gone")
    for b in (beam, crate):
        b.entity.persistent = True
    rw.clear_level()
    check((rw.kept_rope(r0), rw.kept_rope(r1)) == (0, None), "a rope between persistent bodies stays")

# ---------------------------------------- 0.13: cloths (test_python_binding's native_cloths)
with ludens.World(dt=1 / 60, gravity=(0, -9.8, 0)) as cw, ludens.World(dt=1 / 60, gravity=(0, -9.8, 0)) as sw:
    sheet = [(0.25 * i - 0.75, 0, 0.25 * j - 0.75) for j in range(7) for i in range(7)]
    faces = [k for j in range(6) for i in range(6) for a in [7 * j + i] for k in (a, a + 7, a + 1, a + 1, a + 7, a + 8)]
    cw.define_trimesh(5, sheet, faces)
    sw.define_trimesh(5, sheet, faces)
    pole = cw.add_box((0, 3, -0.75), (1, 0.1, 0.1), mass=0, static=True)
    ball = cw.add_sphere((0, 1, 0), 0.25, mass=1)
    c0 = cw.add_cloth_asset(5, (0, 2.75, 0), pins=[(0, pole), (6, pole)], density=0.25, thickness=0.0625, wind=(0, 0, 3), drag=0.5)
    c1 = cw.add_cloth_asset(5, (0, 2, 0), pins=[42, 48], density=0.25, thickness=0.0625, friction=0.5, stretch=1e-6, max_stretch=1.5,
                            break_force=4, pushes=True)
    sw.instantiate(cw.export_scene())
    check(sw.cloth_count == 2, "cloths of an asset go through a scene")
    c2 = cw.add_cloth([(x + 4, y + 2, z) for x, y, z in sheet], faces, density=0.5, thickness=0.03125)
    check(raises(ludens.LudensError, cw.export_scene) is not None, "a cloth without an asset cannot go in a scene")
    cw.step_ticks(60)
    check(cw.cloth_torn(c0) == 0 and cw.cloth_torn(c1) > 0, "the weak cloth tears, the other does not")
    cw.release_cloth(c0, 6)
    cw.set_cloth_wind(c0, (2, 0, 0))
    cw.remove_cloth(c2)
    cw.step_ticks(30)
    print("cloth_hash", cw.hash())
    check(len(cw.cloth_points(c0)) == 49 and cw.cloth_count == 2, "the points of a cloth")
    check(raises(ludens.LudensError, lambda: cw.cloth_points(c2)) is not None, "a removed cloth is gone")
    check(raises(ludens.ArgumentError, lambda: cw.add_cloth(sheet, faces, [49], density=1)) is not None, "a pin past the vertices is refused")
    pole.entity.persistent = True
    cw.clear_level()
    check((cw.kept_cloth(c0), cw.kept_cloth(c1)) == (0, None), "a cloth on a persistent body stays")

# ---------------------------------------- 0.14: characters (test_python_binding's native_characters)
with ludens.World(dt=1 / 60, gravity=(0, -9.8, 0)) as cw, ludens.World(dt=1 / 60, gravity=(0, -9.8, 0)) as sw:
    floor = cw.add_box((0, -0.5, 0), (20, 0.5, 20), mass=0, static=True)
    cw.add_box((2, 0.125, 0), (1, 0.125, 1), mass=0, static=True)
    car = cw.add_box((-3, 0.5, 0), (1, 0.5, 1), mass=2)
    a = cw.add_character((0, 1, 0))
    b = cw.add_character((0, 1, 3), radius=0.25, half_height=0.5, move_model=1, jump_speed=4, max_jumps=2)
    a.set_input((3, 0, 0))
    b.set_input((0, 0, -2), jump=True)
    cw.step_ticks(40)
    check((a.mode, a.on_ground) == ("walk", True) and a.ground is not None and cw.character_count == 2, "a character walks")
    check(a.crouch(0.25), "and crouches")
    cw.step_ticks(20)
    b.ride(car, (0, 1.25, 0))
    car.set_velocity((2, 0, 0))
    cw.step_ticks(30)
    check(b.mode == "drive" and b.ground is None and raises(ludens.LudensError, cw.export_scene) is not None, "one that rides cannot go in a scene")
    b.get_off((0, 1, 2))
    cw.step_ticks(30)
    print("character_hash", cw.hash())
    sw.instantiate(cw.export_scene())
    check(sw.character_count == 2 and cw.character(a.handle) == a, "characters go through a scene")
    check(raises(ludens.ArgumentError, lambda: cw.character(floor)) is not None, "a box is no character")
    check(raises(ludens.ArgumentError, lambda: cw.add_character((0, 1, 0), radius=0)) is not None, "no radius is refused")
    check(raises(ludens.ArgumentError, lambda: cw.add_character((0, 1, 0), size=1)) is not None, "an unknown field is refused")

# ---------------------------------------- 0.15: partition (test_python_binding's native_stream)
with ludens.World(dt=1 / 60, gravity=(0, -9.8, 0)) as pw, ludens.World(dt=1 / 60, gravity=(0, -9.8, 0)) as part:
    part.add_box((0, -0.5, 0), (4, 0.5, 4), mass=0, static=True)
    part.add_box((0, 0.5, 0), (0.5, 0.5, 0.5), mass=1)
    crates = []
    for i in range(10):
        pw.add_box((8 * i, -0.5, 0), (4, 0.5, 4), mass=0, static=True)
        crates.append(pw.add_box((8 * i, 0.5, 0), (0.5, 0.5, 0.5), mass=1))
    top = pw.add_box((64, 1.5, 0), (0.5, 0.5, 0.5), mass=1)
    pw.add_ball_joint(crates[8], top, (0, 0.5, 0), (0, -0.5, 0))
    check(raises(ludens.StateError, lambda: pw.stream([(0, 0, 0)])) is not None, "stream before set_streaming is refused")
    pw.set_streaming(10, 14, budget=6)
    check(pw.store_scene(part.export_scene(), (200, 0, 0)) == 2 and pw.unloaded_count == 2, "a scene is stored in two groups")
    had, ok_events = {}, True
    for t in range(200):
        for e in pw.stream([(t * 0.5, 0, 0)]):
            ok_events &= all(x.alive == e.loaded for x in e.entities)
            if e.loaded:
                ok_events &= had.pop(e.parcel) == (len(e.entities), len(e.joints))
            else:
                had[e.parcel] = (len(e.entities), len(e.joints))
        pw.step_ticks(1)
        if t == 60:
            pw.shift_origin((32, 0, 0))
    check(ok_events, "what comes back has as many entities and joints, all alive")
    pw.stream([(200, 0, 0), (0, 0, 0)])
    pw.step_ticks(30)
    print("stream_hash", pw.hash())
    check(pw.origin == (32.0, 0.0, 0.0) and any(pw.world_position(b)[0] == 200 for b in pw.bodies()[0]), "places in the world")
    check(raises(ludens.StateError, pw.export_scene) is not None, "a half-loaded world does not export")
    pw.stop_streaming()
    check(pw.unloaded_count == 0 and len(pw.bodies()[0]) == 23, "stopping loads everything")
    check(raises(ludens.ArgumentError, lambda: pw.set_streaming(5, 5)) is not None, "equal radii are refused")

# ---------------------------------------- 0.16: 3-D water (test_python_binding's native_water)
with ludens.World(dt=1 / 60, gravity=(0, -9.8, 0)) as ww, ludens.World(dt=1 / 60, gravity=(0, -9.8, 0)) as sw:
    ww.add_box((0.75, -0.25, 0.75), (2, 0.25, 2), mass=0, static=True)
    raft = ww.add_box((0.5, 1, 0.75), (0.1875, 0.125, 0.25), mass=12)
    ball = ww.add_sphere((1.125, 0.75, 0.75), 0.1875, mass=60)
    pool = ww.add_water_tank((0, 0, 0), (12, 12, 12), 0.125, [((0, 0, 0), (12, 5, 12))])
    oil = ww.add_water_tank((8, 0, 0), (4, 4, 4), 0.25, [((0, 0, 0), (2, 4, 4)), ((2, 0, 0), (4, 1, 4))], density=800)
    ww.step_ticks(30)
    ww.remove_water_tank(oil)
    ww.step_ticks(60)
    print("water_hash", ww.hash())
    check(raft.state().pos[1] > 0.5 and ball.state().pos[1] < 0.3, "the raft floats, the ball sinks")
    drops = ww.water_points(pool)
    check(len(drops) == 5760 and all(0 <= x <= 1.5 and 0 <= y and 0 <= z <= 1.5 for x, y, z in drops), "the water stays in its tank")
    sw.instantiate(ww.export_scene())
    check(ww.water_tank_count == 1 and sw.water_tank_count == 1 and len(sw.water_points(0)) == 5760, "a tank goes through a scene")
    check(raises(ludens.StaleBodyError, lambda: ww.water_points(oil)) is not None, "a removed tank is refused")
    check(raises(ludens.ArgumentError, lambda: ww.add_water_tank((0, 0, 0), (4, 4, 4), 0, [])) is not None, "a cell of 0 is refused")
    check(raises(ValueError, lambda: ww.add_water_tank((0, 0, 0), (4, 4), 0.1, [])) is not None, "two counts are refused")

# ---------------------------------------- 0.10: levels
with ludens.World(dt=1 / 60, gravity=(0, -9.8, 0)) as la, ludens.World(dt=1 / 60, gravity=(0, -9.8, 0)) as lw:
    la.add_box((0, -0.5, 0), (20, 0.5, 20), mass=0, static=True)
    lr = la.spawn_entity((1, 0, 0))
    la.add_box((3, 0.5, 0), (0.5, 0.5, 0.5), mass=1).entity.parent = lr
    rows = la.export_scene()
    first = lw.instantiate(rows)
    me = lw.add_box((0, 0.9, 0), (0.4, 0.4, 0.4), mass=2)
    tail = lw.add_sphere((0, 0.5, 1), 0.2, mass=1)
    tail.entity.parent = me.entity
    jt = lw.add_ball_joint(me, tail, (0, 0, 0.5), (0, 0.4, -0.5))
    me.entity.persistent = True
    mee = me.entity
    lw.step_ticks(30)
    y = me.state().pos[1]
    root, spawned = lw.change_level(rows)
    check(len(first) == len(spawned) == 3 and root.children() != [] and lw.kept(first[0]) is None, "a level comes in, the old one is gone")
    check(lw.kept(me).state().pos[1] == y and lw.kept(mee).persistent and lw.kept(jt) == 0 and lw.kept(5) is None and not mee.alive,
          "the player stays under new handles")
    h = lw.hash()
    check(raises(ludens.ArgumentError, lambda: lw.change_level(rows[:-1])) is not None and lw.hash() == h, "a bad scene changes nothing")
    check(la.export_scene() == rows and lw.step_ticks(10) == 10, "rows of the same world are the same")
    lw.clear_level()
    check(len(lw.entities()) == 2, "clear_level leaves the player")

# ---------------------------------------- 0.9 (17.97): queries, hull, mesh, heightfield, joint ext
with ludens.World(dt=1 / 60, gravity=(0, -9.8, 0)) as qw:
    qw.add_box((0, -0.5, 0), (20, 0.5, 20), mass=0, static=True)
    cube = [(-0.5 + (i & 1), -0.5 + ((i >> 1) & 1), -0.5 + ((i >> 2) & 1)) for i in range(8)]
    hb = qw.add_hull((0, 2, 0), cube, mass=1)
    qw.add_trimesh((4, 0.01, 0), [(-1, 0, -1), (1, 0.5, -1), (1, 0.5, 1), (-1, 0, 1)], [0, 2, 1, 0, 3, 2])
    qw.add_heightfield([0, 0.25, 0, 0.25, 0.5, 0.25, 0, 0.25, 0], 3, 3, 1.0, origin=(-6, -1))
    pv = qw.add_box((-3, 5, 0), (0.1, 0.1, 0.1), mass=0, static=True)
    arm = qw.add_box((-2, 5, 0), (0.5, 0.1, 0.1), mass=1)
    hj = qw.add_hinge_joint(pv, arm, (0, 0, 0), (-1, 0, 0), (0, 0, 1))
    qw.set_joint_limits(hj, -0.25, 0.25)
    qw.set_joint_spring(hj, 2, 0.5, 0)
    qw.step_ticks(120)
    found = qw.overlap_sphere((0, 0.5, 0), 0.75)
    check(any(b.handle == hb.handle for b in found), "overlap_sphere finds the settled hull")
    hit = qw.sweep_sphere((-10, 5, 0), 0.5, (0, -1, 0), 10)
    check(hit is not None and abs(hit[1] - 4.5) < 1e-3, "sweep_sphere down from y 5 hits the ground at t 4.5")
    check(raises(ludens.ArgumentError, lambda: qw.set_joint_limits(99, 0, 1)) is not None, "limits on an unknown joint raise ArgumentError")

# ---------------------------------------------------------------- isolation again# ---------------------------------------------------------------- isolation again
maps = open("/proc/self/maps").read().splitlines()
leaked = sorted({l.split()[-1] for l in maps if l.split()[-1].startswith(FORBIDDEN)})
check(not leaked, "no shared library mapped from the repository: %s" % leaked[:3])
mods = sorted(n for n, m in sys.modules.items() if getattr(m, "__file__", None) and os.path.realpath(m.__file__).startswith(FORBIDDEN))
check(not mods, "no module imported from the repository: %s" % mods[:3])

print("failures", failures)
sys.exit(1 if failures else 0)
