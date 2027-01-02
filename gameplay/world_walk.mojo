"""A `World[D]` as the world a character walks in (ROADMAP 17.107 step 4).

    var m = walker(w, Vec2(2, 3))
    every tick:
        walk(m, w, Vec2(wish_x, 0), jump_pressed, jump_held, down_held, dt)
        w.step(dt)

The same in a `World[3]` with `Vec3`. `m` is a `gameplay.movement.MoverOf[D]`,
one program for both. The world also holds the character as a kinematic body
(`m.cc.own`), so crates and balls it walks into meet it.

One-way bodies (`World.set_one_way`) are passed from below and stood on from
above; down and jump drops through (`MoverOf.drop_ticks`). What only a 2D world
has is tiles: `cc.ground_cell` is the cell stood on.
"""

from collision.walk_scene import WalkFilter, WalkHit, WalkPush, WalkScene, WalkShape, WalkV
from geometry.trig import cos
from geometry.vec import Real, Vec2, Vec3
from physics2d.dim_math import RotT, VT, rot_identity, rot_rotate, vdot
from physics2d.dim_query import Hit, cast_shape, push_out, raycast
from physics2d.dim_world import ShapeT, World
from physics2d.motion import Motion
from physics2d.shape2d import Poly2, Rot2, Xf2
from physics2d.shape3d import Shape3
from physics2d.tile2d import Tile
from .character import CharacterConfig, CharacterControllerOf
from .movement import MoveConfig, MoverOf


def _placed[D: Int](s: WalkShape[D], at: VT[D]) -> ShapeT[D]:
    """The shape of a character in the world."""
    comptime if D == 2:
        return rebind[ShapeT[D]](_placed2(rebind[WalkShape[2]](s), rebind[Vec2](at)))
    else:
        var out: Shape3
        if s.is_box():
            out = Shape3.rounded_box(s.radius, s.half_height + s.radius, s.radius, s.rounding)
        else:
            out = Shape3.capsule(s.radius, s.half_height)
        return rebind[ShapeT[D]](out.placed(rebind[Vec3](at), s.orient))


def _placed2(s: WalkShape[2], at: Vec2) -> Poly2:
    if s.is_box():
        var core = Poly2.box(s.radius - s.rounding, s.half_height + s.radius - s.rounding)
        core.radius = s.rounding
        return core.transformed(Xf2(at, Rot2(s.axis[1], -s.axis[0])))
    if s.half_height == 0:
        return Poly2.circle(at, s.radius)
    var h = s.axis * s.half_height
    return Poly2.capsule(at - h, at + h, s.radius)


struct WorldWalk[D: Int, origin: Origin[mut=True]](Movable, WalkScene):
    comptime Dim = Self.D
    var w: Pointer[World[Self.D], Self.origin]

    def __init__(out self, ref [Self.origin] w: World[Self.D]):
        self.w = Pointer(to=w)

    def _hit(self, h: Hit[Self.D], dist: Real) -> WalkHit[Self.D]:
        if not h.hit:
            return WalkHit[Self.D]()
        var out = WalkHit[Self.D](h.body.slot, h.fraction * dist, h.point, h.normal, h.fraction <= 0)
        out.cell = h.cell
        if h.cell >= 0:
            out.one_way = self.w[].tiles.kinds[h.cell] == Tile.one_way
        else:
            out.one_way = self.w[].one_way[h.body.slot]
        return out

    def walk_cast(self, s: WalkShape[Self.D], at: WalkV[Self.D], d: WalkV[Self.D], dist: Real, f: WalkFilter) -> WalkHit[Self.D]:
        return self._hit(cast_shape[Self.D](self.w[], _placed[Self.D](s, at), d * dist, f.mask, f.own, True, not f.through), dist)

    def walk_overlaps(self, s: WalkShape[Self.D], at: WalkV[Self.D], f: WalkFilter) -> List[WalkPush[Self.D]]:
        """One-way floors never push: they are passed from below."""
        var out = List[WalkPush[Self.D]]()
        for p in push_out[Self.D](self.w[], _placed[Self.D](s, at), f.mask, f.own):
            out.append(WalkPush[Self.D](p.normal, p.depth))
        return out^

    def walk_ray(self, o: WalkV[Self.D], d: WalkV[Self.D], dist: Real, f: WalkFilter) -> WalkHit[Self.D]:
        return self._hit(raycast[Self.D](self.w[], o, d * dist, f.mask, f.own, True, not f.through), dist)

    def walk_rays(self, o: List[WalkV[Self.D]], d: WalkV[Self.D], dist: Real, f: WalkFilter) -> List[WalkHit[Self.D]]:
        var out = List[WalkHit[Self.D]](capacity=len(o))
        for p in o:
            out.append(self.walk_ray(p, d, dist, f))
        return out^

    def walk_bodies(self) -> Int:
        return len(self.w[].alive)

    def walk_alive(self, body: Int) -> Bool:
        return self.w[].alive[body]

    def walk_point(self, body: Int, local: WalkV[Self.D]) -> WalkV[Self.D]:
        try:
            var id = self.w[].id_of(body)
            return self.w[].position(id) + rot_rotate[Self.D](self.w[].rotation(id), local)
        except:
            return local

    def walk_dynamic(self, body: Int) -> Bool:
        return self.w[].motion[body] == Motion.dynamic

    def walk_moves(self, body: Int) -> Bool:
        return self.w[].alive[body] and self.w[].motion[body] != Motion.static

    def walk_velocity(self, body: Int, p: WalkV[Self.D]) -> WalkV[Self.D]:
        try:
            return self.w[].velocity_at(self.w[].id_of(body), p)
        except:
            return WalkV[Self.D](0)

    def walk_turn(self, body: Int, up: WalkV[Self.D]) -> Real:
        comptime if Self.D == 2:
            return 0
        else:
            return vdot[3](rebind[Vec3](self.w[].w[body]), rebind[Vec3](up))

    def walk_shove(mut self, body: Int, d: WalkV[Self.D], speed: Real, share: Real, at: WalkV[Self.D]) -> Bool:
        if not self.walk_dynamic(body):
            return False
        var rel = speed - vdot[Self.D](self.walk_velocity(body, at), d)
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


def body_of[D: Int]() -> CharacterConfig:
    """What `walker` takes when it is given none: a platformer's in 2D."""
    return platformer_body() if D == 2 else CharacterConfig.default()


def move_of[D: Int]() -> MoveConfig:
    return platformer_move() if D == 2 else MoveConfig.default()


def walker[D: Int](
    mut w: World[D], at: VT[D], cfg: CharacterConfig = body_of[D](), move: MoveConfig = move_of[D]()
) raises -> MoverOf[D]:
    """A character at `at` (its centre) and the kinematic body that stands for
    it in `w`. It falls at most 20 m/s in 2D (`cc.max_fall`)."""
    if not (cfg.radius > 0) or not (cfg.half_height >= 0):
        raise Error("walker: need radius > 0 and half_height >= 0")
    var m = MoverOf[D](CharacterControllerOf[D](at, cfg), move)
    var id = w.add_body(_placed[D](m.cc.shape(cfg.half_height), VT[D](0)), at, rot_identity[D](), Motion.kinematic)
    m.cc.own = id.slot
    comptime if D == 2:
        m.cc.max_fall = 20
    return m^


def walk[D: Int](
    mut m: MoverOf[D], mut w: World[D], wish: VT[D], jump_pressed: Bool, jump_held: Bool, down_held: Bool, dt: Real
) raises:
    """One tick of a `walker`, before `w.step(dt)`."""
    if not (dt > 0):
        return
    var g = w.gravity
    var scene = WorldWalk[D](w)
    m.update(scene, wish, jump_pressed, jump_held, dt, g, [], down_held)
    var turn = rot_identity[D]()
    comptime if D == 3:  # its body stands along its up as well
        turn = rebind[RotT[D]](m.cc.shape(m.cc.cfg.half_height).orient)
    w.move_to(w.id_of(m.cc.own), m.cc.position, turn, dt)
