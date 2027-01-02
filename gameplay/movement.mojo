"""Movement modes and velocity models for the kinematic character
(ROADMAP 17.67).

`CharacterController.update` takes a desired horizontal velocity and sets
it directly; it has one mode (walking / airborne), no jump feel and no
external velocity. `MoverOf[D]` wraps it, one program for D = 2 and 3
(`Mover` is D = 3; in 2D the wish has an x and, for water, ladders and
flying, a y):

  * modes: WALK, FALL, SWIM, FLY. Swimming starts when more than
    `swim_enter` of the capsule's height is under a `WaterVolume` surface
    and stops below `swim_exit` (the gap is the hysteresis that stops a
    character bobbing at the surface from flickering between modes); in the
    water gravity is scaled by `1 - buoyancy`, vertical wish moves the
    swimmer and `water_drag` damps it. FLY ignores gravity.
  * velocity models (a seam, `MoveConfig.model`): MoveModel.direct sets the
    wish velocity (the controller's old behaviour); MoveModel.accel moves toward
    it at `accel` (`decel` when there is no wish; times `air_control` in the
    air); MoveModel.quake is Quake's PM_Friction + PM_Accelerate (friction on
    the ground, then add speed along the wish direction up to the wish
    speed). On flat ground all three settle at the wish speed.
  * jump feel, counted in ticks so it replays exactly: coyote time (a jump
    pressed up to `coyote_ticks` after leaving the ground still jumps), a
    jump buffer (a press up to `buffer_ticks` before landing jumps on
    landing), variable height (releasing while rising multiplies the
    upward speed by `jump_cut` once), and `max_jumps` (2 = double jump).
  * external velocity (`add_velocity`): knockback, jump pads, wind; added
    to the move each tick and decaying at `ext_decay` per second, never
    overwritten by walking.
  * moving platforms: the controller already carries the position; `heading`
    (yaw, radians) now also turns with the platform's angular velocity.
  * ladders (`Mover.ladders`, `Ladder` = a box volume and the direction
    its face looks out of): inside one, pushing toward the face climbs at
    the ladder's speed, pushing away climbs down, nothing holds still;
    gravity is off. Climbing past the top pulls up onto the ledge behind
    (the ledge climb's motion);
    reaching the ground going down, or jumping, lets go (a jump pushes off
    along the face direction).
  * sliding (`slide_angle` > 0): on ground steeper than `slide_angle`
    (but still walkable) the character slides downhill like a block with
    kinetic friction `slide_friction`: along the slope it gains
    g (sin a - mu cos a) per second; the wish is ignored until the ground
    flattens.
  * gliding (`glide_sink` > 0): holding jump while falling caps the sink
    speed at `glide_sink` and steers toward the wish with air control.
  * walls (`moves.slide_speed`, `moves.jump_out` > 0; #175): pushing into a
    wall while falling slides down it at `slide_speed` at most (MoveMode.wall);
    a jump in the air within `reach` of a wall leaves it at `jump_out`
    along its normal, and the wish does not steer for `lock_ticks`. The jump's
    coyote ticks and buffer hold for walls too. A one-way floor's side and a
    dynamic body are no walls.
  * dash (`moves.dash_speed` > 0; #175): `dash_ticks` at a constant velocity
    along the wish (else the way it last went) without gravity
    (MoveMode.dash), then `dash_cooldown` ticks without; `air_dashes` until
    the ground is touched again. A game that makes the dash safe gives the
    actor an effect with an `immune_if` tag (`gameplay.rules`) while the mode
    is `dash`.
  * the vertical is the controller's `up` (17.67; `cc.set_up`): jumps,
    the swim / fly wish, external vertical velocity and platform yaw are
    measured along it. Water volumes stay axis-aligned boxes with a +y
    surface.

`Mover` is a value type (copy = snapshot) and uses no wall clock.
"""

from collision.walk_scene import WalkScene, WalkV
from std.math import sqrt, isfinite, exp
from geometry.trig import cos
from geometry.vec import Real, WorldType, dot, length
from physics.fields import WaterVolume
from .character import CharacterControllerOf


enum MoveMode(Equatable, ImplicitlyCopyable, Writable):
    """What the character is doing. `code` is the number the replay hash mixes in."""

    case walk
    case fall
    case swim
    case fly
    case climb  # pulling up onto a ledge or vaulting a low wall (17.67)
    case drive  # riding a vehicle seat (17.67)
    case ladder  # on a ladder volume (17.67)
    case slide  # sliding down a steep slope (17.67)
    case glide  # gliding: falling with the sink speed capped (17.67)
    case wall  # sliding down a wall (#175)
    case dash  # dashing (#175)

    def code(self) -> Int:
        match self:
            case .walk:
                return 0
            case .fall:
                return 1
            case .swim:
                return 2
            case .fly:
                return 3
            case .climb:
                return 4
            case .drive:
                return 5
            case .ladder:
                return 6
            case .slide:
                return 7
            case .glide:
                return 8
            case .wall:
                return 9
            case .dash:
                return 10

    @staticmethod
    def from_code(c: Int) -> Optional[Self]:
        """The case with this `code`; nothing for a number that is none."""
        match c:
            case 0:
                return Self.walk
            case 1:
                return Self.fall
            case 2:
                return Self.swim
            case 3:
                return Self.fly
            case 4:
                return Self.climb
            case 5:
                return Self.drive
            case 6:
                return Self.ladder
            case 7:
                return Self.slide
            case 8:
                return Self.glide
            case 9:
                return Self.wall
            case 10:
                return Self.dash
            case _:
                return None


@fieldwise_init
struct LadderOf[D: Int](Copyable, ImplicitlyCopyable, Movable):
    """A climbable volume: axis-aligned box `lo`..`hi`, `face` the unit
    horizontal direction its climbable side looks out of, `speed` m/s."""

    var lo: WalkV[Self.D]
    var hi: WalkV[Self.D]
    var face: WalkV[Self.D]
    var speed: Real


comptime Ladder = LadderOf[3]


enum MoveModel(Equatable, ImplicitlyCopyable, Writable):
    case direct
    case accel
    case quake

    def code(self) -> Int:
        match self:
            case .direct:
                return 0
            case .accel:
                return 1
            case .quake:
                return 2

    @staticmethod
    def from_code(c: Int) -> Optional[Self]:
        """The case with this `code`; nothing for a number that is none."""
        match c:
            case 0:
                return Self.direct
            case 1:
                return Self.accel
            case 2:
                return Self.quake
            case _:
                return None


def _finite[w: SIMDLength, //](v: SIMD[WorldType, w]) -> Bool:
    for k in range(Int(w)):
        if not isfinite(v[k]):
            return False
    return True


@fieldwise_init
struct MoveConfig(Copyable, ImplicitlyCopyable, Movable):
    var model: MoveModel
    var accel: Real  # m/s^2 (.accel); 1/s x wish speed (MoveModel.quake)
    var decel: Real  # m/s^2 braking with no wish (MoveModel.accel)
    var friction: Real  # 1/s ground friction (MoveModel.quake)
    var air_control: Real  # fraction of accel in the air
    var jump_speed: Real
    var jump_cut: Real  # upward speed kept when jump is released while rising
    var coyote_ticks: Int
    var buffer_ticks: Int
    var max_jumps: Int
    var swim_enter: Real
    var swim_exit: Real
    var buoyancy: Real  # fraction of gravity cancelled in the water
    var water_drag: Real  # 1/s on vertical speed in the water
    var ext_decay: Real  # 1/s

    @staticmethod
    def default() -> Self:
        return Self(.direct, 20, 20, 6, 0.3, 5, 0.5, 6, 6, 1, 0.6, 0.4, 0.95, 2, 3)


@fieldwise_init
struct WallDash(Copyable, ImplicitlyCopyable, Movable):
    """Wall slide, wall jump and dash (#175). Times are in ticks."""

    var slide_speed: Real  # m/s down a wall pushed into; 0 = no wall slide
    var jump_out: Real  # m/s away from the wall; 0 = no wall jump
    var reach: Real  # m from the skin to a wall that still counts
    var lock_ticks: Int  # how long a wall jump's sideways speed ignores the wish
    var dash_speed: Real  # m/s; 0 = no dash
    var dash_ticks: Int
    var dash_cooldown: Int  # from the end of one dash to the next
    var air_dashes: Int  # dashes between two touches of the ground
    var dash_keep: Real  # fraction of the dash's velocity kept at its end
    var dash_any: Bool  # along the whole wish, not only its horizontal part

    @staticmethod
    def off() -> Self:
        """Every move off; the rest at usual values."""
        return Self(0, 0, 0.1, 10, 0, 9, 12, 1, 0.66, False)


def _toward[D: Int](v: WalkV[D], target: WalkV[D], step: Real) -> WalkV[D]:
    var d = target - v
    var l = length(d)
    if l <= step or l == 0:
        return target
    return v + d * (step / l)


def _beside[D: Int](p: WalkV[D], lo: WalkV[D], hi: WalkV[D], r: Real) -> Bool:
    """`p` within `lo`..`hi`, grown by `r`, in every horizontal direction."""
    for ax in range(0, D, 2):
        if p[ax] < lo[ax] - r or p[ax] > hi[ax] + r:
            return False
    return True


comptime Mover = MoverOf[3]


struct MoverOf[D: Int](Copyable, Movable):
    comptime V = WalkV[Self.D]
    var cc: CharacterControllerOf[Self.D]
    var cfg: MoveConfig
    var mode: MoveMode
    var vel: Self.V  # horizontal model velocity
    var ext: Self.V  # external velocity, decaying
    var air_ticks: Int  # ticks since last on the ground
    var press_ticks: Int  # ticks since jump was last pressed (large = none pending)
    var jumps: Int  # jumps used since last grounded
    var rising_jump: Bool  # a jump is rising and has not been cut yet
    var heading: Real
    var mode_changes: Int
    # ROADMAP 17.67: ledge climb / vault (climb_height 0 = off) and driving
    var climb_height: Real  # highest ledge (above the foot) the character pulls up onto
    var climb_time: Real  # seconds a climb or vault takes
    var vault_depth: Real  # an obstacle thinner than this is vaulted, not climbed
    var climb_from: Self.V
    var climb_mid: Self.V
    var climb_to: Self.V
    var climb_t: Real
    var climbs: Int
    var vaults: Int
    var drive_body: Int
    var drive_seat: Self.V  # seat point in the vehicle body's frame
    # ROADMAP 17.67: ladders, sliding, gliding (all off by default)
    var ladders: List[LadderOf[Self.D]]
    var ladder: Optional[Int]  # the ladder being climbed
    var slide_angle: Real  # radians; 0 = no sliding mode
    var slide_friction: Real
    var glide_sink: Real  # m/s; 0 = no gliding
    var drop_ticks: Int  # how long a drop through a one-way floor lasts
    # wall slide, wall jump and dash (#175)
    var moves: WallDash
    var wall: Self.V  # horizontal unit normal of the wall last touched
    var wall_ticks: Int  # ticks since
    var lock: Int  # ticks left in which a wall jump ignores the wish
    var look: Self.V  # unit horizontal direction of the last wish; zero = none yet
    var dash_dir: Self.V
    var dash_left: Int  # ticks left of the dash
    var dash_wait: Int  # ticks until the next may start
    var dashes: Int  # dashes in the air since the ground

    def __init__(out self, var cc: CharacterControllerOf[Self.D], cfg: MoveConfig = MoveConfig.default()):
        self.cc = cc^
        self.cfg = cfg
        self.mode = .fall
        self.vel = Self.V(0)
        self.ext = Self.V(0)
        self.air_ticks = 1 << 30
        self.press_ticks = 1 << 30
        self.jumps = 0
        self.rising_jump = False
        self.heading = 0
        self.mode_changes = 0
        self.climb_height = 0
        self.climb_time = 0.5
        self.vault_depth = 0.5
        self.climb_from = Self.V(0)
        self.climb_mid = Self.V(0)
        self.climb_to = Self.V(0)
        self.climb_t = 0
        self.climbs = 0
        self.vaults = 0
        self.drive_body = -1
        self.drive_seat = Self.V(0)
        self.ladders = List[LadderOf[Self.D]]()
        self.ladder = None
        self.slide_angle = 0
        self.slide_friction = 0.2
        self.glide_sink = 0
        self.drop_ticks = 12
        self.moves = WallDash.off()
        self.wall = Self.V(0)
        self.wall_ticks = 1 << 30
        self.lock = 0
        self.look = Self.V(0)
        self.dash_dir = Self.V(0)
        self.dash_left = 0
        self.dash_wait = 0
        self.dashes = 0

    def add_velocity(mut self, dv: Self.V):
        if _finite(dv):
            self.ext = self.ext + dv

    def enter_vehicle[W: WalkScene](mut self, sc: W, body: Int, seat_local: Self.V) raises where W.Dim == Self.D:
        """Ride body `body` at `seat_local` (its frame): MoveMode.drive until
        `exit_vehicle`; the character follows the seat and does not collide."""
        if body < 0 or body >= sc.walk_bodies() or not sc.walk_alive(body):
            raise Error("Mover.enter_vehicle: body out of range")
        self.drive_body = body
        self.drive_seat = seat_local
        self._set_mode(.drive)
        self.cc.position = rebind[Self.V](sc.walk_point(body, rebind[WalkV[W.Dim]](seat_local)))
        self.cc.on_ground = False
        self.cc._leave_ground()

    def exit_vehicle[W: WalkScene](mut self, sc: W, exit_local: Self.V) raises where W.Dim == Self.D:
        """Leave the vehicle at `exit_local` (its frame) with its velocity
        there; the character falls from there (MoveMode.fall)."""
        if self.mode != .drive:
            raise Error("Mover.exit_vehicle: not driving")
        var at = rebind[Self.V](sc.walk_point(self.drive_body, rebind[WalkV[W.Dim]](exit_local)))
        self.cc.teleport(at)
        self.cc.velocity = rebind[Self.V](sc.walk_velocity(self.drive_body, rebind[WalkV[W.Dim]](at)))
        self.drive_body = -1
        self._set_mode(.fall)

    def _try_ledge[W: WalkScene](mut self, sc: W, dir: Self.V) -> Bool where W.Dim == Self.D:
        """Blocked by a wall along `dir`: find its top; pull up onto it when
        it is above a step and at most `climb_height` above the foot, or
        vault it when it is thinner than `vault_depth` and the ground behind
        is at foot level. The landing must fit the capsule."""
        var cc = self.cc.copy()
        var up = cc.up
        var wall = cc._cast(sc, cc.position, dir, cc.cfg.radius + 0.25)
        if not wall.hit or cc._walkable(wall.normal):
            return False
        var foot = cc.foot()
        var ahead = wall.t + cc.cfg.radius + 0.1
        var o = foot + up * (self.climb_height + 0.05) + dir * ahead
        var top = cc._ray(sc, o, -up, self.climb_height + 0.05)
        if not top.hit or not cc._walkable(top.normal):
            return False
        var top_h = dot(top.point - foot, up)
        if top_h <= cc.cfg.step_height or top_h > self.climb_height:
            return False
        var lift = cc.cfg.half_height + cc.cfg.radius + cc.cfg.skin
        var dest = top.point + up * lift
        var vault = False
        # vault: the wall ends within vault_depth and the ground behind is low
        var o2 = o + dir * self.vault_depth
        var behind = cc._ray(sc, o2, -up, self.climb_height + 0.05 + cc.cfg.step_height)
        if behind.hit and cc._walkable(behind.normal) and dot(behind.point - foot, up) < cc.cfg.step_height:
            var d2 = behind.point + up * lift
            if len(cc._penetrations(sc, d2, cc.cfg.half_height, cc.cfg.skin)) == 0:
                dest = d2
                vault = True
        if not vault and len(cc._penetrations(sc, dest, cc.cfg.half_height, cc.cfg.skin)) > 0:
            return False
        self.climb_from = cc.position
        self.climb_mid = cc.position + up * (top_h + cc.cfg.skin * 2)
        self.climb_to = dest
        self.climb_t = 0
        if vault:
            self.vaults += 1
            # up and over the top, then down behind it
            self.climb_mid = self.climb_mid + dir * (ahead + self.vault_depth * 0.5)
        else:
            self.climbs += 1
        self._set_mode(.climb)
        self.cc.velocity = Self.V(0)
        self.vel = Self.V(0)
        return True

    def _climb_step(mut self, dt: Real):
        self.climb_t += dt
        var u = min(self.climb_t / self.climb_time, Real(1))
        if u < 0.5:
            self.cc.position = self.climb_from + (self.climb_mid - self.climb_from) * (u * 2)
        else:
            self.cc.position = self.climb_mid + (self.climb_to - self.climb_mid) * ((u - 0.5) * 2)
        if u >= 1:
            self._set_mode(.fall)
            self.cc.on_ground = False

    def _ladder_at(self) -> Optional[Int]:
        """The ladder whose volume the character stands in: its centre
        within the box horizontally (grown by the radius), its foot between
        the bottom and the top (a centre test let go 0.6 m below the top,
        leaving the character hanging on the ledge edge)."""
        var p = self.cc.position
        var f = self.cc.foot()[1]
        var r = self.cc.cfg.radius
        for i in range(len(self.ladders)):
            ref l = self.ladders[i]
            if _beside[Self.D](p, l.lo, l.hi, r) and f >= l.lo[1] - r and f <= l.hi[1]:
                return i
        return None

    def _ladder_step[W: WalkScene](mut self, mut sc: W, wish: Self.V, jump_pressed: Bool, dt: Real, gravity: Self.V) where W.Dim == Self.D:
        var l = self.ladders[self.ladder.value()]
        var wl = length(self.cc._h(wish))
        var into = Real(0)
        if wl > 1e-6:
            into = min(max(dot(self.cc._h(wish) / wl, -l.face), Real(-1)), Real(1)) * min(wl, Real(1))
        if jump_pressed:
            self.ladder = None
            self._set_mode(.fall)
            self.cc.velocity = l.face * 3 + self.cc.up * (self.cfg.jump_speed * 0.5)
            self.cc.on_ground = False
            self.cc.update(sc, l.face * 3, 0, dt, gravity)
            return
        var foot = self._vy(self.cc.foot())
        if into > 0 and foot >= l.hi[1] - 0.05:
            # over the top: the ledge climb (MoveMode.climb) lifts the foot just
            # above the top and moves the capsule past the wall face onto it
            # (walking forward left its lower half hooked on the edge)
            var lift = self.cc.up * (l.hi[1] - foot + 0.02)
            # forward until the capsule clears the wall: from the centre to
            # the volume's far side along -face, plus the radius
            var into_dir = -l.face
            var far = Real(0)
            for ax in range(Self.D):
                far += (l.hi[ax] if into_dir[ax] > 0 else l.lo[ax]) * into_dir[ax]
            var fwd = far - dot(self.cc.position, into_dir) + self.cc.cfg.radius + 0.05
            self.climb_from = self.cc.position
            self.climb_mid = self.cc.position + lift
            self.climb_to = self.climb_mid + into_dir * fwd
            self.climb_t = 0
            self.ladder = None
            self.cc.velocity = Self.V(0)
            self._set_mode(.climb)
            return
        if into < 0 and self.cc.on_ground:
            self.ladder = None
            self._set_mode(.walk)
            self.cc.update(sc, Self.V(0), 0, dt, gravity)
            return
        self.cc.velocity = self._with_vy(Self.V(0), into * l.speed)
        # standing at the foot of the ladder the controller keeps a grounded
        # character's vertical speed at zero unless it is given a jump speed
        var up = into * l.speed if self.cc.on_ground and into > 0 else Real(0)
        self.cc.update(sc, Self.V(0), up, dt, Self.V(0))
        # left the volume sideways or below it: let go
        if self._ladder_at() != self.ladder:
            self.ladder = None
            self._set_mode(.fall)

    def _set_mode(mut self, m: MoveMode):
        if m != self.mode:
            self.mode = m
            self.mode_changes += 1

    def _submerged(self, waters: List[WaterVolume]) -> Real:
        var foot = self.cc.foot()[1]
        var height = 2 * (self.cc.cfg.half_height + self.cc.cfg.radius)
        var p = self.cc.position
        var best = Real(0)
        for w in waters:
            if p[0] < w.lo[0] or p[0] > w.hi[0] or foot > w.hi[1]:
                continue
            comptime if Self.D == 3:
                if p[2] < w.lo[2] or p[2] > w.hi[2]:
                    continue
            best = max(best, min(max((w.hi[1] - foot) / height, Real(0)), Real(1)))
        return best

    def _vy(self, v: Self.V) -> Real:
        """Component of `v` along the controller's up axis."""
        return self.cc._v(v)

    def _with_vy(self, v: Self.V, s: Real) -> Self.V:
        """`v` with its up component replaced by `s` (exact for +y: the
        other components pass through unchanged)."""
        return self.cc._h(v) + self.cc.up * s

    def _wall_at[W: WalkScene](self, sc: W, d: Self.V) -> Optional[Tuple[Real, Self.V]] where W.Dim == Self.D:
        """The wall within reach along the unit horizontal `d`: how far, and
        its horizontal unit normal."""
        var h = self.cc._cast(sc, self.cc.position, d, self.cc.cfg.skin + self.moves.reach)
        if not h.hit or h.one_way or abs(self._vy(h.normal)) > 0.2:
            return None
        if h.body >= 0 and h.body < sc.walk_bodies() and sc.walk_dynamic(h.body):
            return None
        var n = self.cc._h(h.normal)
        var l = length(n)
        if l < 1e-6 or dot(n, d) >= 0:
            return None
        return (h.t, n / l)

    def _wall_around[W: WalkScene](self, sc: W) -> Optional[Self.V] where W.Dim == Self.D:
        """The nearest wall within reach on any side: 2 directions in 2D, 8 in 3D."""
        var up = self.cc.up
        var a = Self.V(0)
        var b = Self.V(0)
        comptime if Self.D == 2:
            a[0] = up[1]
            a[1] = -up[0]
        else:
            a[0 if abs(up[0]) < 0.9 else 1] = 1
            a = self.cc._h(a)
            a = a / length(a)
            b[0] = up[1] * a[2] - up[2] * a[1]
            b[1] = up[2] * a[0] - up[0] * a[2]
            b[2] = up[0] * a[1] - up[1] * a[0]
        comptime HALF: Real = 0.70710678
        var best = Real.max
        var found: Optional[Self.V] = None
        for k in range(2 if Self.D == 2 else 8):
            var d = a if k < 2 else b
            if k >= 4:
                d = (a + b) * HALF if k < 6 else (a - b) * HALF
            if k % 2 == 1:
                d = -d
            if case .some(w) = self._wall_at(sc, d):
                if w[0] < best:
                    best = w[0]
                    found = w[1]
        return found

    def _touch_wall[W: WalkScene](mut self, sc: W, wish: Self.V, grounded: Bool) -> Bool where W.Dim == Self.D:
        """Keeps `wall` and `wall_ticks`; true when the wish pushes into a
        wall within reach."""
        if self.moves.slide_speed <= 0 and self.moves.jump_out <= 0:
            return False
        if grounded:
            self.wall_ticks = 1 << 30
            return False
        self.wall_ticks += 1
        var w = self.cc._h(wish)
        var l = length(w)
        if l > 1e-6:
            if case .some(hit) = self._wall_at(sc, w / l):
                self.wall = hit[1]
                self.wall_ticks = 0
                return True
        return False

    def _wall_jump[W: WalkScene](mut self, sc: W) -> Bool where W.Dim == Self.D:
        """Leaves a wall within reach, or one left at most the coyote ticks ago."""
        if self.moves.jump_out <= 0:
            return False
        if self.wall_ticks > 0:
            if case .some(n) = self._wall_around(sc):
                self.wall = n
            elif self.wall_ticks > self.cfg.coyote_ticks:
                return False
        self.vel = self.wall * self.moves.jump_out
        self.cc.velocity = self._with_vy(self.cc.velocity, self.cfg.jump_speed)
        self.lock = self.moves.lock_ticks
        self.wall_ticks = 1 << 30
        self.press_ticks = 1 << 30
        self.jumps = max(self.jumps, 1)
        self.rising_jump = True
        return True

    def _start_dash(mut self, wish: Self.V, grounded: Bool):
        """A dash if one is due and there is a way to go."""
        if self.moves.dash_speed <= 0 or self.dash_left > 0 or self.dash_wait > 0:
            return
        if self.mode == .swim or self.mode == .fly or (not grounded and self.dashes >= self.moves.air_dashes):
            return
        var d = wish if self.moves.dash_any else self.cc._h(wish)
        var l = length(d)
        d = d / l if l > 1e-6 else self.look
        if length(d) == 0:
            return
        if not grounded:
            self.dashes += 1
        self.dash_dir = d
        self.dash_left = self.moves.dash_ticks
        self.lock = 0
        self.rising_jump = False

    def _dash_step[W: WalkScene](mut self, mut sc: W, dt: Real) where W.Dim == Self.D:
        """One tick of a dash: a constant velocity, no gravity."""
        var v = self.dash_dir * self.moves.dash_speed
        var vy = self._vy(v)
        var grounded = self.cc.on_ground
        self._set_mode(.dash)
        self.vel = self.cc._h(v)
        self.cc.velocity = self._with_vy(self.cc.velocity, vy)
        # the fall limit is for falling
        var limit = self.cc.max_fall
        self.cc.max_fall = 0
        self.cc.update(sc, self.vel + self.cc._h(self.ext), max(vy, Real(0)) if grounded else Real(0), dt, Self.V(0))
        self.cc.max_fall = limit
        self.air_ticks = 0 if grounded else self.air_ticks + 1
        self.press_ticks += 1
        self.ext = self.ext * exp(-self.cfg.ext_decay * dt)
        self.dash_left -= 1
        if self.dash_left <= 0:
            self.vel = self.vel * self.moves.dash_keep
            self.cc.velocity = self.cc.velocity * self.moves.dash_keep
            self.dash_wait = self.moves.dash_cooldown

    def _model(mut self, wish: Self.V, grounded: Bool, dt: Real):
        var w = self.cc._h(wish)
        if self.cfg.model == .direct:
            self.vel = w
            return
        var ctrl = Real(1) if grounded else self.cfg.air_control
        if self.cfg.model == .accel:
            if length(w) > 0:
                self.vel = _toward[Self.D](self.vel, w, self.cfg.accel * ctrl * dt)
            elif grounded:
                self.vel = _toward[Self.D](self.vel, Self.V(0), self.cfg.decel * dt)
            return
        # .quake: friction, then accelerate along the wish direction
        if grounded:
            var sp = length(self.vel)
            if sp > 0:
                var drop = sp * self.cfg.friction * dt
                self.vel = self.vel * (max(sp - drop, Real(0)) / sp)
        var ws = length(w)
        if ws > 0:
            var dir = w / ws
            var add = ws - dot(self.vel, dir)
            if add > 0:
                self.vel = self.vel + dir * min(self.cfg.accel * ctrl * dt * ws, add)

    def update[W: WalkScene](
        mut self, mut sc: W, wish_in: Self.V, jump_pressed: Bool, jump_held: Bool,
        dt: Real, gravity: Self.V, waters: List[WaterVolume], down_held: Bool = False,
        dash_pressed: Bool = False,
    ) where W.Dim == Self.D:
        """One tick. `wish_in` is the desired velocity (horizontal; its
        component along `cc.up` is used only when swimming or flying); non-finite input counts as no
        wish. `dt = 0` changes nothing."""
        if not (dt > 0):
            return
        var wish = wish_in
        if not (_finite(wish)):
            wish = Self.V(0)
        if self.mode == .drive:
            self.cc.position = rebind[Self.V](sc.walk_point(self.drive_body, rebind[WalkV[W.Dim]](self.drive_seat)))
            self.cc.velocity = rebind[Self.V](sc.walk_velocity(self.drive_body, rebind[WalkV[W.Dim]](self.cc.position)))
            return
        if self.mode == .climb:
            self._climb_step(dt)
            return
        if self.mode == .ladder:
            self._ladder_step(sc, wish, jump_pressed, dt, gravity)
            return
        if len(self.ladders) > 0 and self.mode != .fly:
            if case .some(li) = self._ladder_at():
                var wl0 = length(self.cc._h(wish))
                if wl0 > 1e-6 and dot(self.cc._h(wish) / wl0, -self.ladders[li].face) > 0.5:
                    self.ladder = li
                    self._set_mode(.ladder)
                    self._ladder_step(sc, wish, False, dt, gravity)
                    return
        # down + jump falls through a one-way floor instead of jumping
        var pressed = jump_pressed
        if pressed and down_held and self.cc.on_ground and self.cc.ground_one_way:
            self.cc.drop = self.drop_ticks
            self.cc.on_ground = False
            pressed = False
        var grounded = self.cc.on_ground
        # dash, then the walls (#175)
        var along = self.cc._h(wish)
        if length(along) > 1e-6:
            self.look = along / length(along)
        if grounded:
            self.dashes = 0
            self.lock = 0
        if self.dash_wait > 0:
            self.dash_wait -= 1
        if dash_pressed:
            self._start_dash(wish, grounded)
        if self.dash_left > 0:
            var can_jump = grounded or (self.jumps == 0 and self.air_ticks <= self.cfg.coyote_ticks) or max(self.jumps, 1) < self.cfg.max_jumps
            if not (pressed and can_jump):
                if pressed:
                    self.press_ticks = -1  # kept for the buffer
                self._dash_step(sc, dt)
                return
            self.dash_left = 0
            self.dash_wait = self.moves.dash_cooldown
        var at_wall = self._touch_wall(sc, wish, grounded)
        if (pressed or self.press_ticks < self.cfg.buffer_ticks) and not grounded and self.mode != .swim and self.mode != .fly:
            if self.jumps > 0 or self.air_ticks >= self.cfg.coyote_ticks:
                if self._wall_jump(sc):
                    pressed = False
                    at_wall = False
        # ledge climb / vault when walking or falling into a wall
        if self.climb_height > 0 and self.lock == 0 and self.mode != .fly and self.mode != .swim:
            var wl = length(self.cc._h(wish))
            if wl > 1e-6 and self._try_ledge(sc, self.cc._h(wish) / wl):
                return
        # mode
        var sub = self._submerged(waters)
        if self.mode == .fly:
            pass
        elif self.mode == .swim:
            if sub < self.cfg.swim_exit:
                self._set_mode(MoveMode.walk if grounded else MoveMode.fall)
        elif sub > self.cfg.swim_enter:
            self._set_mode(.swim)
        elif grounded and self.slide_angle > 0 and dot(self.cc.ground_normal, self.cc.up) < cos(self.slide_angle):
            self._set_mode(.slide)
        elif at_wall and not pressed and self.moves.slide_speed > 0 and self._vy(self.cc.velocity) <= 0:
            self._set_mode(.wall)
        elif not grounded and self.glide_sink > 0 and jump_held and not self.rising_jump and self._vy(self.cc.velocity) <= 0:
            self._set_mode(.glide)
        else:
            self._set_mode(MoveMode.walk if grounded else MoveMode.fall)
        # jump bookkeeping (ticks)
        if grounded:
            self.air_ticks = 0
            self.jumps = 0
        else:
            self.air_ticks += 1
        if pressed:
            self.press_ticks = 0
        else:
            self.press_ticks += 1
        # horizontal model (a slide ignores the wish: the slope drives it)
        if self.mode == .slide:
            var n = self.cc.ground_normal
            var c = dot(n, self.cc.up)
            var gt = gravity - n * dot(gravity, n)  # gravity along the slope
            var dl = length(gt)
            if dl > 0:
                var down = gt / dl  # unit downhill along the slope
                var sa = sqrt(max(Real(1) - c * c, Real(0)))
                var a = length(gravity) * (sa - self.slide_friction * c)
                var hd = self.cc._h(down)
                var hl = length(hd)
                if hl > 0:
                    hd = hd / hl
                    # speed along the slope = horizontal speed / horizontal share
                    var s_along = dot(self.vel, hd) / max(hl, Real(1e-6))
                    s_along = max(s_along + a * dt, Real(0))
                    self.vel = hd * (s_along * hl)
        elif self.lock > 0:
            self.lock -= 1
        else:
            self._model(wish, grounded, dt)
        var walk = self.vel + self.cc._h(self.ext)
        var g = gravity
        var jump = Real(0)
        match self.mode:
            case .swim:
                g = gravity * (1 - self.cfg.buoyancy)
                var vy = self._vy(self.cc.velocity) * exp(-self.cfg.water_drag * dt) + self._vy(wish) * (1 - exp(-self.cfg.water_drag * dt))
                self.cc.velocity = self._with_vy(self.cc.velocity, vy)
                self.rising_jump = False
                # the controller zeroes the vertical speed of a standing character:
                # a stroke upward that beats the weight leaves the bottom (#543)
                var lift = vy + self._vy(g) * dt
                if grounded and self._vy(wish) > 0 and lift > 0:
                    jump = lift
            case .glide:
                # gravity integrated here and the sink speed clamped, so the
                # controller (given no gravity) never exceeds it
                var vy = max(self._vy(self.cc.velocity) + self._vy(gravity) * dt, -self.glide_sink)
                self.cc.velocity = self._with_vy(self.cc.velocity, vy)
                g = Self.V(0)
            case .wall:
                var vy = max(self._vy(self.cc.velocity) + self._vy(gravity) * dt, -self.moves.slide_speed)
                self.cc.velocity = self._with_vy(self.cc.velocity, vy)
                self.rising_jump = False
                g = Self.V(0)
            case .fly:
                g = Self.V(0)
                self.cc.velocity = self._with_vy(self.cc.velocity, self._vy(wish))
                if grounded and self._vy(wish) > 0:
                    jump = self._vy(wish)
            case .walk | .fall | .climb | .drive | .ladder | .slide | .dash:
                var ground_ok = grounded or self.air_ticks <= self.cfg.coyote_ticks
                var pending = self.press_ticks <= self.cfg.buffer_ticks
                var fire = False
                if pending and self.jumps == 0 and ground_ok:
                    self.jumps = 1  # from the ground, or within coyote time
                    fire = True
                elif pressed and (self.jumps >= 1 or not ground_ok) and max(self.jumps, 1) < self.cfg.max_jumps:
                    self.jumps = max(self.jumps, 1) + 1  # an air jump needs a fresh press
                    fire = True
                if fire:
                    self.press_ticks = 1 << 30
                    self.rising_jump = True
                    if grounded:
                        jump = self.cfg.jump_speed
                    else:
                        self.cc.velocity = self._with_vy(self.cc.velocity, self.cfg.jump_speed)
                elif self.rising_jump and not jump_held and self._vy(self.cc.velocity) > 0:
                    self.cc.velocity = self._with_vy(self.cc.velocity, self._vy(self.cc.velocity) * self.cfg.jump_cut)
                    self.rising_jump = False
        # external vertical velocity
        var ev = self._vy(self.ext)
        if ev != 0:
            if grounded and ev > 0 and jump == 0:
                jump = ev
            elif not grounded:
                self.cc.velocity = self._with_vy(self.cc.velocity, self._vy(self.cc.velocity) + ev * dt * self.cfg.ext_decay)
        var gb = self.cc.ground_body
        self.cc.update(sc, walk, jump, dt, g)
        # a static wall stopped the slide: the model velocity loses its part
        # into the wall, so the next tick does not push into it at full speed
        # (#185); a dynamic body keeps it, the push needs it
        var wn = self.cc._h(self.cc.wall_normal)
        var wl = length(wn)
        if wl > 1e-6:
            wn = wn / wl
            var into = dot(self.vel, wn)
            if into < 0:
                self.vel = self.vel - wn * into
        if grounded and gb >= 0 and gb < sc.walk_bodies() and sc.walk_moves(gb):
            self.heading += sc.walk_turn(gb, rebind[WalkV[W.Dim]](self.cc.up)) * dt
        if self._vy(self.cc.velocity) <= 0:
            self.rising_jump = False
        self.ext = self.ext * exp(-self.cfg.ext_decay * dt)
