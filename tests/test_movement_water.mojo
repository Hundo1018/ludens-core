# tier: integration
"""A character at the bottom of the water (#543), in 2D and 3D.

Standing on the bottom, a wish upward swims up like it does from the middle
of the water; no wish stays down without bobbing; a wish too weak for the
net weight does not lift.
"""

from collision.walk_scene import WalkScene, WalkV
from gameplay.character import CharacterControllerOf
from gameplay.movement import MoveConfig, MoveMode, MoverOf
from gameplay.world_walk import WorldWalk
from geometry.quat import Quat
from geometry.vec import Real, Vec2, Vec3
from harness.runner import Suite
from physics.fields import WaterVolume
from physics.rigid6 import Inertia3, QuatBody6
from physics.solver6 import ContactScene6
from physics2d.dim_world import World
from physics2d.motion import Motion
from physics2d.shape2d import Poly2, Rot2

comptime DT: Real = 1.0 / 60.0


@fieldwise_init
struct Swim(Copyable, ImplicitlyCopyable, Movable):
    var end: Real  # height of the centre at the end
    var low: Real  # lowest and highest centre while there was no wish
    var high: Real
    var mode: MoveMode


def up[D: Int](y: Real) -> WalkV[D]:
    var v = WalkV[D](0)
    v[1] = y
    return v


def swim[W: WalkScene](mut sc: W, start: Real, wish: Real, buoyancy: Real, ticks: Int) -> Swim:
    """One second still, then `ticks` of `wish` upward. The floor is at 0,
    the surface at 4."""
    var cfg = MoveConfig.default()
    cfg.buoyancy = buoyancy
    var m = MoverOf[W.Dim](CharacterControllerOf[W.Dim](up[W.Dim](start)), cfg)
    var water: List[WaterVolume] = [WaterVolume(Vec3(-20, -5, -20, 0), Vec3(20, 4, 20, 0), 1000, 0, 0)]
    var lo = start
    var hi = start
    for t in range(60 + ticks):
        m.update(sc, up[W.Dim](wish if t >= 60 else Real(0)), False, False, DT, up[W.Dim](-9.8), water)
        if t < 60:
            lo = min(lo, m.cc.position[1])
            hi = max(hi, m.cc.position[1])
    return Swim(m.cc.position[1], lo, hi, m.mode)


def courses[W: WalkScene](mut s: Suite, mut sc: W, tag: String) raises:
    var bottom = swim(sc, 0.92, 2, 0.95, 120)
    var middle = swim(sc, 1.92, 2, 0.95, 120)
    print(" ", tag, "swimming up 2 s: from the bottom", bottom.end, " from the middle", middle.end)
    s.check(bottom.end > 3.5, tag + ": a swimmer on the bottom swims up")
    s.check(middle.end > 3.5, tag + ": and so does one in the middle")
    var still = swim(sc, 0.92, 0, 0.95, 240)
    s.check(still.high - still.low < 0.02 and abs(still.end - 0.91) < 0.02, tag + ": with no wish it stays on the bottom")
    # 0.2 m/s x 2 1/s = 0.4 m/s^2 of thrust against 4.9 m/s^2 of weight
    var weak = swim(sc, 0.92, 0.2, 0.5, 120)
    s.check(abs(weak.end - 0.91) < 0.02, tag + ": a wish weaker than the weight does not lift")
    var down = swim(sc, 0.92, -2, 0.95, 120)
    s.check(abs(down.end - 0.91) < 0.02, tag + ": a wish downward stays on the bottom")


def main() raises:
    var s = Suite("movement_water")
    var sc = ContactScene6[QuatBody6]()
    _ = sc.add(QuatBody6.at_rest(Vec3(0, -1, 0, 0), Inertia3.box(1, 1, 1, 1)), Vec3(30, 1, 30, 0), True)
    courses(s, sc, "3D")
    var w = World[2](Vec2(0, -9.8))
    _ = w.add_body(Poly2.box(30, 1), Vec2(0, -1), Rot2.identity(), Motion.static)
    var ww = WorldWalk(w)
    courses(s, ww, "2D")
    _ = w^
    s.finish()
