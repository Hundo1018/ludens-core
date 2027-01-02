"""A `World[2]` as the world a character walks in (ROADMAP 17.107 step 4).

    var m = walker(w, Vec2(2, 3))
    every tick:
        walk(m, w, Vec2(wish_x, 0), jump_pressed, jump_held, down_held, dt)
        w.step(dt)

`m` is `gameplay.movement.MoverOf[2]`, the same program as the 3D character.
The world also holds the character as a kinematic body (`m.cc.own`), so
crates and balls it walks into meet it.

What only a 2D world has:

  * tiles: `cc.ground_cell` is the cell stood on;
  * one-way floors (one-way tiles and `World.set_one_way` bodies): passed from
    below, stood on from above; down and jump drops through (`MoverOf.drop_ticks`).
"""

from collision.walk_scene import WalkFilter, WalkHit, WalkPush, WalkScene, WalkShape
from geometry.trig import cos
from geometry.vec import Real, Vec2
from physics2d.dim_world import World
from physics2d.distance2d import distance
from physics2d.motion import Motion
from physics2d.query2d import Hit2, cast_shape, overlap_tiles, raycast
from physics2d.shape2d import Poly2, Rot2, Xf2, dot2
from physics2d.tile2d import Tile
from .character import CharacterConfig, CharacterControllerOf
from .movement import MoveConfig, MoverOf


def _placed(s: WalkShape[2], at: Vec2) -> Poly2:
    """The shape of a character in the world."""
    if s.is_box():
        var core = Poly2.box(s.radius - s.rounding, s.half_height + s.radius - s.rounding)
        core.radius = s.rounding
        return core.transformed(Xf2(at, Rot2(s.axis[1], -s.axis[0])))
    if s.half_height == 0:
        return Poly2.circle(at, s.radius)
    var h = s.axis * s.half_height
    return Poly2.capsule(at - h, at + h, s.radius)


struct WorldWalk[origin: Origin[mut=True]](Movable, WalkScene):
    comptime Dim = 2
    var w: Pointer[World[2], Self.origin]

    def __init__(out self, ref [Self.origin] w: World[2]):
        self.w = Pointer(to=w)

    def _hit(self, h: Hit2, dist: Real) -> WalkHit[2]:
        if not h.hit:
            return WalkHit[2]()
        var out = WalkHit[2](h.body.slot, h.fraction * dist, h.point, h.normal, h.fraction <= 0)
        out.cell = h.cell
        if h.cell >= 0:
            out.one_way = self.w[].tiles.kinds[h.cell] == Tile.one_way
        else:
            out.one_way = self.w[].one_way[h.body.slot]
        return out

    def walk_cast(self, s: WalkShape[2], at: Vec2, d: Vec2, dist: Real, f: WalkFilter) -> WalkHit[2]:
        return self._hit(cast_shape(self.w[], _placed(s, at), d * dist, f.mask, f.own, True, not f.through), dist)

    def walk_overlaps(self, s: WalkShape[2], at: Vec2, f: WalkFilter) -> List[WalkPush[2]]:
        """One-way floors never push: they are passed from below."""
        ref w = self.w[]
        var out = List[WalkPush[2]]()
        var sh = _placed(s, at)
        for cell in overlap_tiles(w, sh):
            var r = distance(sh, w.tiles.cell_shape(cell % w.tiles.width, cell // w.tiles.width))
            if r.distance < 0 and r.core_distance > 0:
                out.append(WalkPush[2](-r.normal, -r.distance))
        for i in range(len(w.alive)):
            if not w.alive[i] or w.sensor[i] or w.one_way[i] or i == f.own or (w.category[i] & f.mask) == 0:
                continue
            var r = distance(sh, w.world_shape[i])
            if r.distance < 0 and r.core_distance > 0:
                out.append(WalkPush[2](-r.normal, -r.distance))
        return out^

    def walk_ray(self, o: Vec2, d: Vec2, dist: Real, f: WalkFilter) -> WalkHit[2]:
        return self._hit(raycast(self.w[], o, d * dist, f.mask, f.own, True, not f.through), dist)

    def walk_rays(self, o: List[Vec2], d: Vec2, dist: Real, f: WalkFilter) -> List[WalkHit[2]]:
        var out = List[WalkHit[2]](capacity=len(o))
        for p in o:
            out.append(self.walk_ray(p, d, dist, f))
        return out^

    def walk_bodies(self) -> Int:
        return len(self.w[].alive)

    def walk_alive(self, body: Int) -> Bool:
        return self.w[].alive[body]

    def walk_point(self, body: Int, local: Vec2) -> Vec2:
        try:
            var id = self.w[].id_of(body)
            return self.w[].position(id) + self.w[].rotation(id).rotate(local)
        except:
            return local

    def walk_dynamic(self, body: Int) -> Bool:
        return self.w[].motion[body] == Motion.dynamic

    def walk_moves(self, body: Int) -> Bool:
        return self.w[].alive[body] and self.w[].motion[body] != Motion.static

    def walk_velocity(self, body: Int, p: Vec2) -> Vec2:
        try:
            return self.w[].velocity_at(self.w[].id_of(body), p)
        except:
            return Vec2(0, 0)

    def walk_turn(self, body: Int, up: Vec2) -> Real:
        return 0

    def walk_shove(mut self, body: Int, d: Vec2, speed: Real, share: Real, at: Vec2) -> Bool:
        if not self.walk_dynamic(body):
            return False
        var rel = speed - dot2(self.walk_velocity(body, at), d)
        if rel <= 0:
            return False
        try:
            var id = self.w[].id_of(body)
            self.w[].apply_impulse(id, d * (rel * share * self.w[].body_mass(id)), at)
        except:
            return False
        return True


def platformer_body() -> CharacterConfig:
    """A 0.6 m wide, 1.2 m tall capsule that walks slopes up to 50 degrees
    and takes no steps of its own (a tile is a wall, not a stair)."""
    return CharacterConfig(0.3, 0.3, cos(Real(0.8726646)), 0, 0.01, 0.15, 4, 1, 0xFFFFFFFF)


def platformer_move() -> MoveConfig:
    """60 m/s^2 on the ground and half of it in the air, jumps at 8 m/s, 6
    ticks of coyote time and of jump buffer."""
    var m = MoveConfig.default()
    m.model = .accel
    m.accel = 60
    m.decel = 60
    m.air_control = 0.5
    m.jump_speed = 8
    return m


def walker(
    mut w: World[2], at: Vec2, cfg: CharacterConfig = platformer_body(), move: MoveConfig = platformer_move()
) raises -> MoverOf[2]:
    """A character at `at` (its centre) and the kinematic body that stands for
    it in `w`. It falls at most 20 m/s (`cc.max_fall`)."""
    if not (cfg.radius > 0) or not (cfg.half_height >= 0):
        raise Error("walker: need radius > 0 and half_height >= 0")
    var m = MoverOf[2](CharacterControllerOf[2](at, cfg), move)
    var id = w.add_body(_placed(m.cc.shape(cfg.half_height), Vec2(0, 0)), at, Rot2.identity(), Motion.kinematic)
    m.cc.own = id.slot
    m.cc.max_fall = 20
    return m^


def walk(
    mut m: MoverOf[2], mut w: World[2], wish: Vec2, jump_pressed: Bool, jump_held: Bool, down_held: Bool, dt: Real
) raises:
    """One tick of a `walker`, before `w.step(dt)`."""
    if not (dt > 0):
        return
    var g = w.gravity
    var scene = WorldWalk(w)
    m.update(scene, wish, jump_pressed, jump_held, dt, g, [], down_held)
    w.move_to(w.id_of(m.cc.own), m.cc.position, Rot2.identity(), dt)
