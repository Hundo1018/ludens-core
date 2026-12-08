"""A 2D platformer character on `physics2d.World2` (ROADMAP 17.106).

    var c = Character2(w, Vec2(2, 3))
    every tick:
        c.update(w, wish_x, jump_pressed, jump_held, down_held, dt)
        w.step(dt)

The character is a vertical capsule moved by move-and-slide: it casts its
shape along the tick's displacement (`physics2d.query2d.cast_shape`),
stops `skin` short of what it hits, keeps the part of the motion along
the surface and casts again (up to 4 times). The world also holds it as a
kinematic body, so crates and balls it walks into are pushed by the
solver, and it pushes what it casts into with `push_force`.

  * ground: after moving, a short downward cast; a surface whose normal is
    within `max_slope` of up is ground. Walking on ground moves along the
    slope's tangent at the walk speed, and a character that was grounded
    is pulled down up to `snap` to stay on a slope or a step down.
    Steeper surfaces are walls (no climbing them by walking).
  * one-way platforms (one-way tiles and `World2.set_one_way` bodies):
    passed from below; stood on from above; down + jump drops through for
    `drop_ticks` ticks.
  * moving platforms: standing on a kinematic body carries the character
    by the body's velocity at its feet.
  * jump feel: `gameplay.jump_feel.JumpFeel` (coyote time, buffer,
    variable height, multi-jumps), the rules of `gameplay.movement.Mover`.

A value type with no wall clock: the same inputs give the same positions.
"""

from std.math import sqrt
from geometry.vec import Real, Vec2
from geometry.trig import cos
from physics2d.shape2d import Poly2, dot2, len2, cross_sv
from physics2d.world2d import World2, BodyId2, MOTION_KINEMATIC, MOTION_DYNAMIC
from physics2d.tile2d import TILE_ONE_WAY
from physics2d.distance2d import distance
from physics2d.query2d import cast_shape, overlap_tiles
from .jump_feel import JumpFeel, JumpConfig


@fieldwise_init
struct CharConfig2(Copyable, ImplicitlyCopyable, Movable):
    var radius: Real
    var half_height: Real  # centre to the top of the capsule
    var speed: Real  # m/s at full wish
    var accel: Real  # m/s^2 on the ground
    var air_accel: Real  # m/s^2 in the air
    var max_fall: Real  # m/s
    var max_slope: Real  # radians
    var skin: Real  # gap kept to surfaces
    var snap: Real  # how far a grounded character is pulled down to stay grounded
    var push_force: Real  # N on a dynamic body the character moves into
    var drop_ticks: Int
    var jump: JumpConfig

    @staticmethod
    def default() -> Self:
        return Self(0.3, 0.6, 6, 60, 30, 20, Real(0.8726646), 0.01, 0.15, 200, 12, JumpConfig.default())


struct Character2(Copyable, Movable):
    var cfg: CharConfig2
    var body: BodyId2
    var pos: Vec2  # capsule centre
    var vel: Vec2
    var on_ground: Bool
    var ground_normal: Vec2
    var ground_body: BodyId2  # slot -1: a tile or nothing
    var ground_cell: Int
    var ground_one_way: Bool
    var drop: Int
    var jump: JumpFeel
    var mask: UInt32  # what blocks the character
    var cos_slope: Real

    def __init__(out self, mut w: World2, pos: Vec2, cfg: CharConfig2 = CharConfig2.default()) raises:
        if not (cfg.radius > 0) or not (cfg.half_height > cfg.radius):
            raise Error("Character2: need radius > 0 and half_height > radius")
        self.cfg = cfg
        var h = cfg.half_height - cfg.radius
        self.body = w.add_capsule(pos, Vec2(0, -h), Vec2(0, h), cfg.radius, MOTION_KINEMATIC)
        self.pos = pos
        self.vel = Vec2(0, 0)
        self.on_ground = False
        self.ground_normal = Vec2(0, 1)
        self.ground_body = BodyId2(-1, 0)
        self.ground_cell = -1
        self.ground_one_way = False
        self.drop = 0
        self.jump = JumpFeel(cfg.jump)
        self.mask = 0xFFFFFFFF
        self.cos_slope = cos(cfg.max_slope)

    def shape(self) -> Poly2:
        var h = self.cfg.half_height - self.cfg.radius
        return Poly2.capsule(self.pos + Vec2(0, -h), self.pos + Vec2(0, h), self.cfg.radius)

    def feet(self) -> Vec2:
        return self.pos - Vec2(0, self.cfg.half_height)

    def update(
        mut self, mut w: World2, wish_x: Real, jump_pressed: Bool, jump_held: Bool, down_held: Bool, dt: Real
    ) raises:
        """One tick before `w.step(dt)`. `wish_x` in [-1, 1] (clamped; not
        finite = 0)."""
        if not (dt > 0):
            return
        var wish = wish_x if wish_x == wish_x else Real(0)
        wish = min(max(wish, Real(-1)), Real(1))
        var grounded = self.on_ground
        var pressed = jump_pressed
        # moving platform under the feet
        var carry = Vec2(0, 0)
        if grounded and w.is_valid(self.ground_body) and w.motion[self.ground_body.slot] == MOTION_KINEMATIC:
            var gb = self.ground_body
            var r = self.feet() - w.center(gb)
            carry = (w.velocity(gb) + cross_sv(w.angular_velocity(gb), r)) * dt
        # down + jump on a one-way platform drops through
        if grounded and self.ground_one_way and down_held and pressed:
            self.drop = self.cfg.drop_ticks
            pressed = False
            grounded = False
            self.on_ground = False
        var vx = self.vel[0]
        var vy = self.vel[1]
        var target = wish * self.cfg.speed
        var a = (self.cfg.accel if grounded else self.cfg.air_accel) * dt
        if vx < target:
            vx = min(vx + a, target)
        elif vx > target:
            vx = max(vx - a, target)
        if grounded:
            vy = 0
        else:
            vy = max(vy + w.gravity[1] * dt, -self.cfg.max_fall)
        var jr = self.jump.tick(grounded, pressed, jump_held, vy)
        vy = jr.vy
        if jr.fired:
            grounded = False
            self.on_ground = False
        var d: Vec2
        if grounded:
            var n = self.ground_normal
            d = Vec2(n[1], -n[0]) * (vx * dt)
        else:
            d = Vec2(vx, vy) * dt
        d = d + carry
        self._depenetrate(w)
        var v = self._slide(w, d, Vec2(vx, vy), dt)
        self.vel = v
        self._probe(w, grounded)
        if self.on_ground and self.vel[1] < 0:
            self.vel = Vec2(self.vel[0], 0)
        self.jump.end(self.vel[1])
        if self.drop > 0:
            self.drop -= 1
        w.move_to(self.body, self.pos, dt)

    def _depenetrate(mut self, w: World2) raises:
        """Push out of solid tiles and static / kinematic bodies the
        character overlaps (a platform moved into it)."""
        for _ in range(2):
            var moved = False
            var sh = self.shape()
            for cell in overlap_tiles(w, sh):
                var x = cell % w.tiles.width
                var y = cell // w.tiles.width
                var r = distance(sh, w.tiles.cell_shape(x, y))
                if r.distance < 0 and r.core_distance > 0:
                    self.pos = self.pos - r.normal * (self.cfg.skin - r.distance)
                    sh = self.shape()
                    moved = True
            for i in range(w.slots()):
                if not w.alive[i] or i == self.body.slot or w.motion[i] == MOTION_DYNAMIC or w.one_way[i]:
                    continue
                if (w.category[i] & self.mask) == 0:
                    continue
                var r = distance(sh, w.world_shape[i])
                if r.distance < 0 and r.core_distance > 0:
                    self.pos = self.pos - r.normal * (self.cfg.skin - r.distance)
                    sh = self.shape()
                    moved = True
            if not moved:
                return

    def _slide(mut self, mut w: World2, d_in: Vec2, v_in: Vec2, dt: Real) raises -> Vec2:
        var d = d_in
        var vx = v_in[0]
        var vy = v_in[1]
        for _ in range(4):
            var dl = len2(d)
            if dl < Real(1e-7):
                break
            var h = cast_shape(w, self.shape(), d, self.mask, self.body.slot, True, self.drop == 0)
            if not h.hit:
                self.pos = self.pos + d
                break
            var n = h.normal
            self.pos = self.pos + d * h.fraction + n * self.cfg.skin
            if h.body.slot >= 0 and w.motion[h.body.slot] == MOTION_DYNAMIC:
                w.apply_impulse(h.body, -n * (self.cfg.push_force * dt), h.point)
            var walkable = n[1] >= self.cos_slope
            if not walkable and n[1] > 0 and n[1] < self.cos_slope:
                # a too-steep slope is a wall: no climbing it by walking
                n = Vec2(Real(1) if n[0] > 0 else Real(-1), 0)
            var rem = d * (1 - h.fraction)
            var into = dot2(rem, n)
            if into < 0:
                rem = rem - n * into
            if walkable:
                if vy < 0:
                    vy = 0
            elif n[1] < -0.5:
                if vy > 0:
                    vy = 0
            elif vx * n[0] < 0:
                vx = 0
            d = rem
        return Vec2(vx, vy)

    def _probe(mut self, w: World2, was_grounded: Bool) raises:
        self.on_ground = False
        self.ground_body = BodyId2(-1, 0)
        self.ground_cell = -1
        self.ground_one_way = False
        if self.vel[1] > Real(1e-4):
            return
        var reach = self.cfg.skin * 2
        if was_grounded:
            reach += self.cfg.snap
        var h = cast_shape(w, self.shape(), Vec2(0, -reach), self.mask, self.body.slot, True, self.drop == 0)
        if not h.hit or h.normal[1] < self.cos_slope:
            return
        self.on_ground = True
        self.ground_normal = h.normal
        self.ground_body = h.body
        self.ground_cell = h.cell
        if h.cell >= 0:
            self.ground_one_way = w.tiles.kinds[h.cell] == TILE_ONE_WAY
        elif h.body.slot >= 0:
            self.ground_one_way = w.one_way[h.body.slot]
        # keep the feet `skin` above the ground both ways: a fall that ends
        # inside the skin (the slide cast missed by less than one step) is
        # lifted back, so every landing rests at the same height
        var gap = h.fraction * reach
        self.pos = self.pos - Vec2(0, gap - self.cfg.skin)
