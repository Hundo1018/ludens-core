"""Jump feel, counted in ticks (ROADMAP 17.106): coyote time, jump buffer,
variable height and multi-jumps, as one value type a controller calls
once per tick.

The rules are `gameplay.movement.Mover`'s (ROADMAP 17.67), taken out so
the 2D controller (`gameplay.character2d`) uses the same ones:

  * coyote time: a jump pressed up to `coyote_ticks` after leaving the
    ground still jumps from the ground;
  * jump buffer: a press up to `buffer_ticks` before landing jumps on
    landing;
  * variable height: releasing the button while rising multiplies the
    upward speed by `jump_cut`, once;
  * `max_jumps` (2 = double jump): an air jump needs a fresh press.

Counting in ticks (not seconds) makes a replay with the same inputs jump
on the same tick.
"""

from geometry.vec import Real


@fieldwise_init
struct JumpConfig(Copyable, ImplicitlyCopyable, Movable):
    var jump_speed: Real
    var jump_cut: Real
    var coyote_ticks: Int
    var buffer_ticks: Int
    var max_jumps: Int

    @staticmethod
    def default() -> Self:
        return Self(8, 0.5, 6, 6, 1)


@fieldwise_init
struct JumpResult(Copyable, ImplicitlyCopyable, Movable):
    var fired: Bool  # a jump started this tick
    var from_ground: Bool  # ... from the ground or within coyote time
    var vy: Real  # the vertical speed after this tick's jump rules


struct JumpFeel(Copyable, Movable):
    var cfg: JumpConfig
    var air_ticks: Int  # ticks since last on the ground
    var press_ticks: Int  # ticks since jump was last pressed (large = none pending)
    var jumps: Int  # jumps used since last grounded
    var rising: Bool  # a jump is rising and has not been cut yet

    def __init__(out self, cfg: JumpConfig = JumpConfig.default()):
        self.cfg = cfg
        self.air_ticks = 1 << 30
        self.press_ticks = 1 << 30
        self.jumps = 0
        self.rising = False

    def tick(mut self, grounded: Bool, pressed: Bool, held: Bool, vy: Real) -> JumpResult:
        """Apply this tick's input; `vy` is the vertical speed before it."""
        if grounded:
            self.air_ticks = 0
            self.jumps = 0
        else:
            self.air_ticks += 1
        if pressed:
            self.press_ticks = 0
        else:
            self.press_ticks += 1
        var ground_ok = grounded or self.air_ticks <= self.cfg.coyote_ticks
        var pending = self.press_ticks <= self.cfg.buffer_ticks
        var fire = False
        var from_ground = False
        if pending and self.jumps == 0 and ground_ok:
            self.jumps = 1
            fire = True
            from_ground = True
        elif pressed and (self.jumps >= 1 or not ground_ok) and max(self.jumps, 1) < self.cfg.max_jumps:
            self.jumps = max(self.jumps, 1) + 1
            fire = True
        if fire:
            self.press_ticks = 1 << 30
            self.rising = True
            return JumpResult(True, from_ground, self.cfg.jump_speed)
        if self.rising and not held and vy > 0:
            self.rising = False
            return JumpResult(False, False, vy * self.cfg.jump_cut)
        return JumpResult(False, False, vy)

    def end(mut self, vy: Real):
        """After the move: a jump that stopped rising can no longer be cut."""
        if vy <= 0:
            self.rising = False
