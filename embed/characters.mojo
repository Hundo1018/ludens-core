"""Characters in an `EmbedWorld` (ROADMAP 17.97): a `gameplay.movement.Mover` and the kinematic capsule that stands for it.

The capsule is a body like any other: its handle names the character, rays, sensors and other characters find it, and
removing it removes the character. Before each tick of the scene the mover takes its step from the input the host set, and
the capsule gets the velocity that brings it to the same place.

The bodies a character stands on or rides are kept by handle: when one is removed the character falls, and a body that
takes the slot later is not taken for it. A character whose entity has a parent goes where the parent goes and does not
walk; it falls from there when the parent is taken away.
"""

from std.math import isfinite
from std.sys import size_of

from collision.broadphase import BroadPhase
from collision.collider_set import ShapeKind
from gameplay.character import CharacterConfig, CharacterController
from gameplay.movement import Ladder, MoveConfig, MoveMode, MoveModel, Mover
from geometry.quat import Quat
from geometry.vec import cross, dot, length, Real, Vec3
from physics.body_set import BodyId
from physics.fields import WaterVolume
from physics.rigid6 import Inertia3, Pose6, QuatBody6
from physics.serialize import BinReader, BinWriter
from physics.solver6 import ContactScene6

from .entities import LevelMap
from embed.world_error import WorldError

comptime MAX_TICKS = 1 << 30
comptime MAX_LADDERS = 1 << 16


def _nobody() -> BodyId:
    return BodyId(-1, 0)


struct CharacterSpec(Copyable, Movable):
    """What a character is made with: the capsule and how it steps (`cfg`), how it moves (`move`), and what a `Mover` can do
    besides, all off by default (`climb_height`, `slide_angle`, `glide_sink`)."""

    var cfg: CharacterConfig
    var move: MoveConfig
    var climb_height: Real
    var climb_time: Real
    var vault_depth: Real
    var slide_angle: Real
    var slide_friction: Real
    var glide_sink: Real

    def __init__(out self, cfg: CharacterConfig = CharacterConfig.default(), move: MoveConfig = MoveConfig.default()):
        self.cfg = cfg
        self.move = move
        self.climb_height = 0
        self.climb_time = 0.5
        self.vault_depth = 0.5
        self.slide_angle = 0
        self.slide_friction = 0.2
        self.glide_sink = 0

    def numbers(self) -> List[Real]:
        """Every one that is not a count, in a fixed order (saves, scene files, the C-ABI)."""
        return [
            self.cfg.radius, self.cfg.half_height, self.cfg.max_slope_cos, self.cfg.step_height, self.cfg.skin,
            self.cfg.snap_distance, self.cfg.push_strength, self.move.accel, self.move.decel, self.move.friction,
            self.move.air_control, self.move.jump_speed, self.move.jump_cut, self.move.swim_enter, self.move.swim_exit,
            self.move.buoyancy, self.move.water_drag, self.move.ext_decay, self.climb_height, self.climb_time,
            self.vault_depth, self.slide_angle, self.slide_friction, self.glide_sink,
        ]

    def counts(self) -> List[Int]:
        """The others, in a fixed order."""
        return [
            self.cfg.max_slides, Int(self.cfg.mask), self.move.model.code(), self.move.coyote_ticks,
            self.move.buffer_ticks, self.move.max_jumps,
        ]

    @staticmethod
    def of(n: List[Real], c: List[Int]) raises WorldError -> Self:
        """From `numbers` and `counts`; raises when they are no character's."""
        if len(n) != 24 or len(c) != 6:
            raise Error("character: a spec has 24 numbers and 6 counts")
        guard case .some(model) = MoveModel.from_code(c[2]) else:
            raise Error("character: the move model must be 0, 1 or 2")
        if c[1] < 0 or c[1] > 0xFFFFFFFF:
            raise Error("character: bad collision mask")
        var out = Self(
            CharacterConfig(n[0], n[1], n[2], n[3], n[4], n[5], c[0], n[6], UInt32(c[1])),
            MoveConfig(model, n[7], n[8], n[9], n[10], n[11], n[12], c[3], c[4], c[5], n[13], n[14], n[15], n[16], n[17]),
        )
        out.climb_height = n[18]
        out.climb_time = n[19]
        out.vault_depth = n[20]
        out.slide_angle = n[21]
        out.slide_friction = n[22]
        out.glide_sink = n[23]
        out.check()
        return out^

    def check(self) raises WorldError:
        for x in self.numbers():
            if not isfinite(x) or x < 0:
                raise Error("character: every number of a spec must be finite and >= 0")
        if not (self.cfg.radius > 0 and self.cfg.half_height > 0 and self.climb_time > 0) or self.cfg.max_slope_cos > 1:
            raise Error("character: radius, half height and climb time must be > 0, and the cosine of the slope <= 1")
        if self.cfg.max_slides < 1 or self.cfg.max_slides > 64:
            raise Error("character: 1 to 64 slides")
        for n in [self.move.coyote_ticks, self.move.buffer_ticks, self.move.max_jumps]:
            if n < 0 or n > MAX_TICKS:
                raise Error("character: bad count of ticks or jumps")


struct WorldCharacter(Copyable, Movable):
    var id: BodyId  # its capsule
    var mover: Mover
    var wish: Vec3  # the velocity the host wants, until it says otherwise
    var pressed: Bool  # jump, for the next tick only
    var held: Bool  # jump, until it is let go
    var ground: BodyId  # what `mover` has the slots of
    var seat: BodyId
    var layer: UInt32  # what its capsule collides with when it does not ride

    def __init__(out self, id: BodyId, var mover: Mover):
        self.id = id
        self.mover = mover^
        self.mover.cc.own = id.index()
        self.wish = Vec3(0, 0, 0, 0)
        self.pressed = False
        self.held = False
        self.ground = _nobody()
        self.seat = _nobody()
        self.layer = 0xFFFFFFFF

    @staticmethod
    def made(id: BodyId, at: Vec3, spec: CharacterSpec) -> Self:
        var m = Mover(CharacterController(Vec3(at[0], at[1], at[2], 0), spec.cfg), spec.move)
        m.climb_height = spec.climb_height
        m.climb_time = spec.climb_time
        m.vault_depth = spec.vault_depth
        m.slide_angle = spec.slide_angle
        m.slide_friction = spec.slide_friction
        m.glide_sink = spec.glide_sink
        return Self(id, m^)

    def spec(self) -> CharacterSpec:
        """What would make it again, as it is now."""
        var out = CharacterSpec(self.mover.cc.cfg, self.mover.cfg)
        out.climb_height = self.mover.climb_height
        out.climb_time = self.mover.climb_time
        out.vault_depth = self.mover.vault_depth
        out.slide_angle = self.mover.slide_angle
        out.slide_friction = self.mover.slide_friction
        out.glide_sink = self.mover.glide_sink
        return out^

    def rides(self) -> Bool:
        return self.mover.mode == .drive

    def set_input(mut self, wish: Vec3, jump: Bool) raises WorldError:
        """The velocity wanted and whether jump is down, until the next call. A press is seen by one tick, also when it is
        let go before that."""
        if not (isfinite(wish[0]) and isfinite(wish[1]) and isfinite(wish[2])):
            raise Error("character: the velocity must be finite")
        self.wish = Vec3(wish[0], wish[1], wish[2], 0)
        self.pressed = self.pressed or (jump and not self.held)
        self.held = jump

    def _put(mut self, at: Vec3):
        """The host moved its capsule: it is there now, at rest."""
        self.mover.cc.teleport(at)
        self.mover.vel = Vec3(0, 0, 0, 0)
        self.mover.ext = Vec3(0, 0, 0, 0)
        self.mover.ladder = None
        if self.mover.mode != .fly:
            self.mover._set_mode(.fall)
        self.ground = _nobody()

    def step[BP: BroadPhase](mut self, mut sc: ContactScene6[QuatBody6, BP], dt: Real, gravity: Vec3) raises WorldError:
        """Before the scene's tick. The capsule must be alive."""
        var i = self.id.index()
        if not sc.bset.is_valid(self.ground):
            self.mover.cc.ground_body = -1
            self.ground = _nobody()
        if self.rides() and not sc.bset.is_valid(self.seat):
            self.mover.drive_body = -1
            self.mover._set_mode(.fall)
            self._off(sc)
        var at = sc.bset.bodies[i].position()
        if not self.rides() and at != self.mover.cc.position:
            self._put(at)
        self.mover.update(sc, self.wish, self.pressed, self.held, dt, gravity, List[WaterVolume]())
        self.pressed = False
        self.ground = sc.bset.id_of(self.mover.cc.ground_body) if self.mover.cc.ground_body >= 0 else _nobody()
        sc.bset.bodies[i].set_velocity((self.mover.cc.position - at) / dt, Vec3(0, 0, 0, 0))

    def settle[BP: BroadPhase](mut self, mut sc: ContactScene6[QuatBody6, BP]):
        """After the scene's tick: the capsule is where the character is, to the bit, so that a place of its own is one the
        host gave it. It stands along the character's axis; how it is turned about that is the host's."""
        var i = self.id.index()
        if self.rides() and sc.bset.is_valid(self.seat):
            self.mover.cc.position = sc.bset.bodies[self.seat.index()].act(self.mover.drive_seat)
        var q = sc.bset.bodies[i].rotation()
        var now = q.rotate(Vec3(0, 1, 0, 0))
        var to = self.mover.cc._axis()
        if abs(dot(now, to)) < 1 - 1e-5:
            var h = now + to if dot(now, to) >= 0 else now - to  # an axis has no sign
            h = h / length(h)
            var c = cross(now, h)
            q = (Quat(c[0], c[1], c[2], dot(now, h)) * q).normalized()
        sc.bset.bodies[i].set_pose(Pose6(self.mover.cc.position, q))

    def carried[BP: BroadPhase](mut self, sc: ContactScene6[QuatBody6, BP]):
        """After a tick in which its parent moved it."""
        self.pressed = False
        self._put(sc.bset.bodies[self.id.index()].position())

    def ride[BP: BroadPhase](mut self, mut sc: ContactScene6[QuatBody6, BP], body: BodyId, seat: Vec3) raises WorldError:
        """Sit at `seat`, in the body's frame. The capsule touches nothing until it gets off."""
        if self.rides():
            raise Error("character: it rides already")
        if body == self.id:
            raise Error("character: it cannot ride itself")
        if not (isfinite(seat[0]) and isfinite(seat[1]) and isfinite(seat[2])):
            raise Error("character: the seat must be finite")
        self.mover.enter_vehicle(sc, body.index(), Vec3(seat[0], seat[1], seat[2], 0))
        self.seat = body
        self.ground = _nobody()
        var i = self.id.index()
        self.layer = sc.colliders.mask[i]
        sc.set_filter(i, sc.colliders.category[i], 0)
        self.settle(sc)

    def get_off[BP: BroadPhase](mut self, mut sc: ContactScene6[QuatBody6, BP], at: Vec3) raises WorldError:
        """Leave the seat for `at`, in the body's frame, with the speed the body has there."""
        if not self.rides() or not sc.bset.is_valid(self.seat):
            raise Error("character: it rides nothing")
        if not (isfinite(at[0]) and isfinite(at[1]) and isfinite(at[2])):
            raise Error("character: the place must be finite")
        self.mover.exit_vehicle(sc, Vec3(at[0], at[1], at[2], 0))
        self._off(sc)

    def _off[BP: BroadPhase](mut self, mut sc: ContactScene6[QuatBody6, BP]) raises WorldError:
        self.seat = _nobody()
        sc.set_filter(self.id.index(), sc.colliders.category[self.id.index()], self.layer)
        self.settle(sc)

    def crouch[BP: BroadPhase](mut self, mut sc: ContactScene6[QuatBody6, BP], half_height: Real) raises WorldError -> Bool:
        """Another height, the feet where they are. False, with nothing changed, when there is no room to stand up."""
        if not (half_height > 0) or not isfinite(half_height):
            raise Error("character: the half height must be finite and > 0")
        if self.rides():
            raise Error("character: it rides")
        if not self.mover.cc.set_half_height(sc, half_height):
            return False
        var i = self.id.index()
        sc.colliders.half[i][1] = half_height
        sc.colliders.epoch += 1
        sc.bset.bodies[i].inertia = Inertia3.capsule(1, self.mover.cc.cfg.radius, half_height)  # as `add_character` makes it
        self.settle(sc)
        return True

    def same_edit(self, o: Self) -> Bool:
        """Does an editor see the same character? Where it is and how it moves does not count."""
        return (
            self.id == o.id and self.spec().numbers() == o.spec().numbers() and self.spec().counts() == o.spec().counts()
            and self.rides() == o.rides() and self.seat == o.seat and self.mover.drive_seat == o.mover.drive_seat
            and self.wish == o.wish and self.held == o.held and self.pressed == o.pressed
        )

    def shift(mut self, d: Vec3):
        """The world's origin moved by `d`."""
        ref m = self.mover
        m.cc.position = m.cc.position - d
        m.climb_from = m.climb_from - d
        m.climb_mid = m.climb_mid - d
        m.climb_to = m.climb_to - d
        for k in range(len(m.ladders)):
            m.ladders[k].lo = m.ladders[k].lo - d
            m.ladders[k].hi = m.ladders[k].hi - d

    def kept(self, m: LevelMap) raises WorldError -> Optional[Self]:
        """This character after `clear_level` renumbered the bodies, or nothing when its capsule went."""
        var id = _moved(self.id, m)
        if id.slot < 0:
            return None
        var out = self.copy()
        out.id = id
        out.mover.cc.own = id.slot
        out.ground = _moved(self.ground, m)
        out.seat = _moved(self.seat, m)
        out.mover.cc.ground_body = out.ground.slot
        out.mover.drive_body = out.seat.slot
        return out^

    def bytes(self) -> Int:
        return size_of[Self]() + len(self.mover.ladders) * size_of[Ladder]()

    def write[BP: BroadPhase](self, sc: ContactScene6[QuatBody6, BP], mut w: BinWriter):
        ref m = self.mover
        ref c = m.cc
        w.wi(self.id.slot)
        w.wi(Int(self.id.gen))
        for n in self.spec().numbers():
            w.wf(n)
        for n in self.spec().counts():
            w.wi(n)
        w.wv(self.wish)
        w.wi(Int(self.pressed) + 2 * Int(self.held))
        w.wi(Int(self.layer))
        for b in [self.ground, self.seat]:
            var there = sc.bset.is_valid(b)
            w.wi(b.slot if there else -1)
            w.wi(Int(b.gen) if there else 0)
        w.wi(m.mode.code())
        w.wi(Int(c.on_ground) + 2 * Int(c.hit_ceiling) + 4 * Int(c.crushed) + 8 * Int(m.rising_jump))
        for v in [
            c.position, c.velocity, c.ground_normal, c.wall_normal, c.lie, c.up, m.vel, m.ext, m.climb_from, m.climb_mid,
            m.climb_to, m.drive_seat,
        ]:
            w.wv(v)
        for x in [c.box_rounding, c._orient.x, c._orient.y, c._orient.z, c._orient.w, m.heading, m.climb_t]:
            w.wf(x)
        for n in [
            c.pushed, m.air_ticks, m.press_ticks, m.jumps, m.mode_changes, m.climbs, m.vaults, m.ladder.or_else(-1),
            len(m.ladders),
        ]:
            w.wi(n)
        for l in m.ladders:
            w.wv(l.lo)
            w.wv(l.hi)
            w.wv(l.face)
            w.wf(l.speed)

    @staticmethod
    def read[BP: BroadPhase](sc: ContactScene6[QuatBody6, BP], mut r: BinReader) raises WorldError -> Self:
        var id = _read_id(sc, r)
        if id.slot < 0 or sc.colliders.shape[id.slot] != ShapeKind.capsule:
            raise Error("load: a character without its capsule")
        var n = List[Real]()
        for _ in range(24):
            n.append(r.rf())
        var k = List[Int]()
        for _ in range(6):
            k.append(r.ri())
        var out = Self.made(id, Vec3(0, 0, 0, 0), CharacterSpec.of(n, k))
        out.wish = r.rv()
        var keys = _bits(r, 4)
        out.pressed = keys & 1 != 0
        out.held = keys & 2 != 0
        out.layer = UInt32(_bits(r, 1 << 32))
        out.ground = _read_id(sc, r)
        out.seat = _read_id(sc, r)
        ref m = out.mover
        ref c = m.cc
        c.ground_body = out.ground.slot
        m.drive_body = out.seat.slot
        guard case .some(mode) = MoveMode.from_code(r.ri()) else:
            raise Error("load: bad mode of a character")
        m.mode = mode
        var on = _bits(r, 16)
        c.on_ground = on & 1 != 0
        c.hit_ceiling = on & 2 != 0
        c.crushed = on & 4 != 0
        m.rising_jump = on & 8 != 0
        c.position = r.rv()
        c.velocity = r.rv()
        c.ground_normal = r.rv()
        c.wall_normal = r.rv()
        c.lie = r.rv()
        c.up = r.rv()
        m.vel = r.rv()
        m.ext = r.rv()
        m.climb_from = r.rv()
        m.climb_mid = r.rv()
        m.climb_to = r.rv()
        m.drive_seat = r.rv()
        c.box_rounding = r.rf()
        var x = r.rf()
        var y = r.rf()
        var z = r.rf()
        c._orient = Quat(x, y, z, r.rf())
        m.heading = r.rf()
        m.climb_t = r.rf()
        c.pushed = _bits(r, 1 << 40)
        m.air_ticks = _bits(r, 1 << 40)
        m.press_ticks = _bits(r, 1 << 40)
        m.jumps = _bits(r, 1 << 40)
        m.mode_changes = _bits(r, 1 << 40)
        m.climbs = _bits(r, 1 << 40)
        m.vaults = _bits(r, 1 << 40)
        var on_ladder = r.ri()
        var ladders = _bits(r, MAX_LADDERS)
        if on_ladder < -1 or on_ladder >= ladders or (m.mode == .ladder) != (on_ladder >= 0):
            raise Error("load: bad ladder of a character")
        for _ in range(ladders):
            var lo = r.rv()
            var hi = r.rv()
            var face = r.rv()
            m.ladders.append(Ladder(lo, hi, face, r.rf()))
        if on_ladder >= 0:
            m.ladder = on_ladder
        return out^


def _moved(id: BodyId, m: LevelMap) raises WorldError -> BodyId:
    var h = Int64(id.slot) | (Int64(id.gen) << 32)
    if id.slot < 0 or h not in m.bodies:
        return _nobody()
    var now = m.bodies[h]
    return BodyId(Int(now & 0xFFFFFFFF), UInt32(now >> 32))


def _bits(mut r: BinReader, below: Int) raises WorldError -> Int:
    var n = r.ri()
    if n < 0 or n >= below:
        raise Error("load: bad number of a character")
    return n


def _read_id[BP: BroadPhase](sc: ContactScene6[QuatBody6, BP], mut r: BinReader) raises WorldError -> BodyId:
    var slot = r.ri()
    var gen = _bits(r, 1 << 32)
    if slot == -1:
        return _nobody()
    var id = BodyId(slot, UInt32(gen))
    if not sc.bset.is_valid(id):
        raise Error("load: a character names a body that is not there")
    return id
