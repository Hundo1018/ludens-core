"""Body identity (audit finding F5): `BodyId`, the `BodyMotion`
constants, and `BodySet`.

Before this, a body was a raw `Int` index into 6 parallel `List`s living
directly on `ContactScene6` (`bodies`, `statics`, `sleeping`, `sleep_timer`,
`island`, `restitution` -- the other 7 of the original 13 moved to
`collision/collider_set.mojo` in 17.0e). Nothing stopped a new per-body list
from being appended in one call site and forgotten in another --
`physics/serialize.mojo` used to re-implement registration by appending to
each list by hand, which is exactly that failure mode. `BodySet.push` is the
ONE append site every per-body attribute grows through, so a forgotten list
is a compile error (a missing field access), not a silent misalignment.

`BodyId` (slot + generation) is a stable handle: gameplay code (character
controller ground/platform refs, interpolation buffers, kinematic platform
handles -- ROADMAP 17.1/17.7/17.24) can hold one across frames. A `remove`
bumps the slot's generation, so a `BodyId` captured before the remove reads
as invalid (`is_valid`) afterwards instead of silently aliasing whatever
`push` later reuses that slot for -- the same stale-handle contract
`ecs.entity.Entity`/`ecs.world.World` already use (audit F14's precedent).

When this module landed (17.0g-1, a behaviour-preserving refactor),
`ContactScene6` did not expose body removal; `BodySet.remove`/`is_valid`
existed and were tested here with no scene-level caller. ROADMAP 17.0i
added `ContactScene6.remove_body` (`physics/solver6.mojo`), which calls
`BodySet.remove`; `ColliderSet` keeps "collider `i` == body `i`" by
overwriting a reused slot through `ColliderSet.add`'s `at` parameter.
`physics/fracture.mojo` removes bodies through it.
"""

from geometry.quat import Quat
from geometry.vec import Real, Vec3
from collision.manifold import Axes3
from collision.collider_set import Pose3
from .rigid6 import Body6, Inertia3, Pose6
from collision.material import Combine
from .solver_config import ConeModel

enum CcdMode(Equatable, ImplicitlyCopyable, Writable):
    """When continuous collision sweeps one body (ROADMAP 17.46). `code` is the number in snapshots."""

    case auto  # when the step's cfg.ccd is on
    case off  # never clamped (still an obstacle for others)
    case bullet  # always, even with cfg.ccd off, every candidate

    def code(self) -> Int:
        match self:
            case .auto:
                return 0
            case .off:
                return 1
            case .bullet:
                return 2

    @staticmethod
    def from_code(code: Int) -> Optional[Self]:
        match code:
            case 0:
                return Self.auto
            case 1:
                return Self.off
            case 2:
                return Self.bullet
            case _:
                return None


enum BodyMotion(Equatable, ImplicitlyCopyable, Writable):
    """What moves a body."""

    case static
    case dynamic
    # a tombstoned slot: `BodySet.remove` sets this so the body is not
    # integrated, not collided, and not placed in an island -- like static, but
    # also excluded from `is_valid`
    case removed
    # ROADMAP 17.24: infinite mass for impulses (never receives one, never gets
    # gravity), but its pose still integrates every substep from a velocity the
    # CALLER sets (`ContactScene6.set_velocity` / `move_to`) -- an elevator or
    # a moving platform
    case kinematic

    def code(self) -> Int:
        """The number `physics/serialize.mojo` writes: never renumbered."""
        match self:
            case .static:
                return 0
            case .dynamic:
                return 1
            case .removed:
                return 2
            case .kinematic:
                return 3

    @staticmethod
    def from_code(code: Int) -> Optional[Self]:
        """None for a number no case has."""
        match code:
            case 0:
                return Self.static
            case 1:
                return Self.dynamic
            case 2:
                return Self.removed
            case 3:
                return Self.kinematic
            case _:
                return None


@fieldwise_init
struct BodyId(Copyable, ImplicitlyCopyable, Movable, Equatable, Writable):
    """A stable handle into a `BodySet`: the slot plus the generation the
    slot had when this id was issued. `index()` gives the raw slot for
    callers that still need a plain `Int` (e.g. `ColliderSet`, whose index
    space is defined to track body slots 1:1 -- see `collision/collider_set
    .mojo`'s docstring)."""

    var slot: Int
    var gen: UInt32

    def index(self) -> Int:
        return self.slot

    def __eq__(self, other: Self) -> Bool:
        return self.slot == other.slot and self.gen == other.gen

    def __ne__(self, other: Self) -> Bool:
        return not (self == other)

    def write_to[W: Writer](self, mut w: W):
        w.write("BodyId(", self.slot, ",", self.gen, ")")


@fieldwise_init
struct BodyRow[B: Body6](Copyable, Movable):
    """One body: its place in the per-body lists of `BodySet` (ROADMAP 17.43). Not here: `sleeping`, `sleep_timer` and
    `island`, which belong to the whole island, the slot's generation, `cscale` and `struck`, which every step sets, and `spread_force` and
    `spread_torque`, which the step they are set for clears.
    `test_body_image` fails when `BodySet` has a list that is neither here nor in that list of exceptions."""

    var body: Self.B
    var motion: BodyMotion
    var restitution: Real
    var can_sleep: Bool
    var friction: Real
    var friction_combine: Combine
    var restitution_combine: Combine
    var grav_on: Bool
    var grav: Vec3
    var frozen_motion: Int  # `BodyMotion.code`, -1: not frozen; rows are compared byte by byte (17.43)
    var lin_damping: Real
    var ang_damping: Real
    var gravity_scale: Real
    var locks: Int
    var max_lin: Real
    var max_ang: Real
    var force: Vec3
    var torque: Vec3
    var sleep_lin: Real
    var sleep_ang: Real
    var report: Bool
    var ccd_mode: CcdMode
    var static_friction: Real
    var rolling: Real
    var spinning: Real
    var contact_hertz: Real
    var contact_zeta: Real
    var adhesion: Real


struct BodySet[B: Body6](Movable, Deinitable, Sized):
    """Per-body SoA: `bodies`, `motion`, `sleeping`, `sleep_timer`, `island`, `restitution`,
    plus the generation counter and free list backing `BodyId`.

    Dense index == slot: `remove` tombstones and frees the slot for the next
    `push` to reuse, rather than compacting the lists. Compaction would
    renumber every OTHER body's index on every removal, which is exactly the
    instability `BodyId` exists to avoid for every per-body side table keyed
    by slot (today `ColliderSet`; more arrive with gameplay code), so it
    isn't done here -- a `BodySet` grows without bound only in slot count,
    not in the lists' live length, since removed slots are reused."""

    var bodies: List[Self.B]
    var motion: List[BodyMotion]
    var sleeping: List[Bool]
    var sleep_timer: List[Real]
    var island: List[Int]  # island label per body (last step; -1 = static)
    # #180: False only while every island label >= 0 is wholly asleep or wholly
    # awake and no body labelled -1 sleeps -- the state `islands.refresh_islands`
    # leaves and `islands.update_sleep` keeps. Then waking an awake body's
    # island wakes nobody else, and `islands.wake_island` skips its O(n) scan.
    # Every write that sets ONE body's `sleeping` (or relabels `island`)
    # outside those two functions must set this to True.
    var sleep_mixed: Bool
    var restitution: List[Real]  # per-body coefficient (default combine: max)
    var can_sleep: List[Bool]  # ROADMAP 17.25: false = never auto-sleeps
    # ROADMAP 17.23 per-body materials. `friction < 0` is the "unset" sentinel
    # (never negative once explicitly set -- `eff_friction` substitutes the
    # step's `cfg.default_friction` for it), so a body that never calls
    # `set_friction` behaves EXACTLY like today's single shared `mu`, not
    # like an explicit friction of 0.
    var friction: List[Real]
    var friction_combine: List[Combine]
    var restitution_combine: List[Combine]
    var generation: List[UInt32]
    # ROADMAP 17.27: a per-body gravity replacing the step's global one
    # (gravity zones). `grav_on` false = use the global gravity; the solver
    # only looks at `grav` when `any_grav` is set, so scenes without zones
    # take exactly the old path.
    var grav_on: List[Bool]
    var grav: List[Vec3]
    var any_grav: Bool
    # ROADMAP 17.31: a frozen body is temporarily static; this keeps
    # the motion type it had (None = not frozen). Its velocity fields are
    # untouched while frozen, so unfreezing resumes exactly where it was.
    var frozen_motion: List[Optional[BodyMotion]]
    # ROADMAP 17.48 per-body parameters. Every default is the old behaviour,
    # and the solver only reads them when `any_props` is set, so a scene that
    # never calls a 17.48 setter takes exactly the old path (golden identity).
    var lin_damping: List[Real]  # 1/s, implicit v *= 1 / (1 + c dt) per step
    var ang_damping: List[Real]
    var gravity_scale: List[Real]  # multiplies whichever gravity the body feels
    var locks: List[Int]  # bits 0..2 linear x/y/z, bits 3..5 angular x/y/z (world axes)
    var max_lin: List[Real]  # m/s cap, <= 0 = none
    var max_ang: List[Real]  # rad/s cap, <= 0 = none
    var force: List[Vec3]  # accumulated this step (N), consumed and cleared by the next step
    var torque: List[Vec3]  # accumulated this step (N m)
    var sleep_lin: List[Real]  # per-body sleep thresholds, < 0 = use SolverConfig's
    var sleep_ang: List[Real]
    var any_props: Bool
    # A force and a torque that act evenly over the whole of the next step, substep by substep as gravity does (what
    # water does to a float). Empty unless `set_push` was called since the last step, so nothing of it is saved.
    var spread_force: List[Vec3]
    var spread_torque: List[Vec3]
    # ROADMAP 17.49: once any body is flagged, contact events are reported
    # only for pairs touching a flagged body (PhysX eNOTIFY_* per actor).
    var report: List[Bool]
    var any_report: Bool
    # ROADMAP 17.46: per-body CCD mode (physics.ccd6 CcdMode.auto / CcdMode.off /
    # CcdMode.bullet); `any_bullet` turns the CCD stage on for the flagged
    # bodies even when the step's cfg.ccd is off
    var ccd_mode: List[CcdMode]
    var any_bullet: Bool
    # ROADMAP 17.50 contact model: per-body static friction (< 0 = same as
    # the kinetic `friction`), rolling and spin resistance (m: the torque
    # cap per unit normal force), and the scene's friction cone (0 pyramid,
    # 1 elliptic, set from SolverConfig each step). `any_contact_model` is
    # False until one of them is used, and the solver reads none of them
    # then, so a default scene is bit-identical to before.
    var static_friction: List[Real]
    var rolling: List[Real]
    var spinning: List[Real]
    # per-body contact softness (hertz <= 0: the step's cfg.hertz / zeta)
    # and adhesion (N: the pull a touching contact may hold)
    var contact_hertz: List[Real]
    var contact_zeta: List[Real]
    var adhesion: List[Real]
    var cone: ConeModel
    var block: Bool  # ROADMAP 17.50: `ContactSolve.block`
    var struck: List[Bool]  # took a blow in this step (`contact6._strike`)
    var blow_iters: Int  # `SolverConfig.blow_iters`
    var block_hit_speed: Real  # `SolverConfig.block_hit_speed`, 0 = never
    # ROADMAP 17.19: contact mass ratio limit of the current step (0 = off)
    # and each body's contact / joint inverse-mass scale (<= 1), set by `step`
    var mass_ratio: Real
    var cscale: List[Real]
    var any_contact_model: Bool
    # ROADMAP 17.19 opt-in: a pair's softness frequency is scaled by sqrt of its
    # mass ratio, so the soft-contact sag (M g / (m_eff w^2)) stays load-independent
    var load_stiffness: Bool
    var free: List[Int]
    # ROADMAP 17.43: a one-shot request that the next `push` take exactly this free slot and give it this
    # generation (undo of a remove restores the body's old BodyId). -1 = none.
    var reuse_slot: Int
    var reuse_gen: UInt32
    # The highest generation a slot has given to a body. `remove` always moves a slot past it, so rewinding a slot's
    # generation for an undo can never hand a later body a generation an older handle already holds. The one an empty
    # slot waits with counts from the moment `push` gives it out: a body removed and put back leaves no trace here.
    var gen_hwm: List[UInt32]
    var gen_new: UInt32  # generation of a slot that never held a body; above 0 once the bodies were renumbered (`keep_bodies`)

    def __init__(out self):
        self.bodies = List[Self.B]()
        self.motion = List[BodyMotion]()
        self.sleeping = List[Bool]()
        self.sleep_timer = List[Real]()
        self.island = List[Int]()
        self.sleep_mixed = True
        self.restitution = List[Real]()
        self.can_sleep = List[Bool]()
        self.friction = List[Real]()
        self.friction_combine = List[Combine]()
        self.restitution_combine = List[Combine]()
        self.generation = List[UInt32]()
        self.grav_on = List[Bool]()
        self.grav = List[Vec3]()
        self.any_grav = False
        self.frozen_motion = List[Optional[BodyMotion]]()
        self.lin_damping = List[Real]()
        self.ang_damping = List[Real]()
        self.gravity_scale = List[Real]()
        self.locks = List[Int]()
        self.max_lin = List[Real]()
        self.max_ang = List[Real]()
        self.force = List[Vec3]()
        self.torque = List[Vec3]()
        self.sleep_lin = List[Real]()
        self.sleep_ang = List[Real]()
        self.any_props = False
        self.spread_force = List[Vec3]()
        self.spread_torque = List[Vec3]()
        self.report = List[Bool]()
        self.any_report = False
        self.ccd_mode = List[CcdMode]()
        self.any_bullet = False
        self.static_friction = List[Real]()
        self.rolling = List[Real]()
        self.spinning = List[Real]()
        self.contact_hertz = List[Real]()
        self.contact_zeta = List[Real]()
        self.adhesion = List[Real]()
        self.cone = .pyramidal
        self.block = False
        self.blow_iters = 0
        self.block_hit_speed = 0
        self.struck = List[Bool]()
        self.mass_ratio = 0
        self.cscale = List[Real]()
        self.any_contact_model = False
        self.load_stiffness = False
        self.free = List[Int]()
        self.reuse_slot = -1
        self.reuse_gen = 0
        self.gen_hwm = List[UInt32]()
        self.gen_new = 0

    def __len__(self) -> Int:
        return len(self.bodies)

    def _take_free_slot(mut self) -> Int:
        """Pop the LOWEST free slot (not just any -- deterministic reuse
        order, so slot-reuse tests aren't flaky and a saved scene's body
        indices don't depend on removal order)."""
        var best = 0
        for i in range(1, len(self.free)):
            if self.free[i] < self.free[best]:
                best = i
        var slot = self.free[best]
        var last = len(self.free) - 1
        self.free[best] = self.free[last]
        _ = self.free.pop()
        return slot

    def free_index(self, slot: Int) -> Int:
        """Position of `slot` in the free list, or -1."""
        for i in range(len(self.free)):
            if self.free[i] == slot:
                return i
        return -1

    def _take_slot(mut self, slot: Int) -> Int:
        var i = self.free_index(slot)
        var last = len(self.free) - 1
        self.free[i] = self.free[last]
        _ = self.free.pop()
        return slot

    def push(mut self, var b: Self.B, motion: BodyMotion) -> BodyId:
        """The ONE append site: every per-body list grows here, in lockstep,
        so a per-body attribute added later cannot be forgotten by a call
        site the way `physics/serialize.mojo` used to be able to (F5)."""
        if len(self.free) > 0:
            var slot: Int
            var regen = False
            if self.reuse_slot >= 0 and self.free_index(self.reuse_slot) >= 0:
                slot = self._take_slot(self.reuse_slot)
                regen = True
            else:
                slot = self._take_free_slot()
            self.reuse_slot = -1
            self.bodies[slot] = b^
            self.motion[slot] = motion
            self._fresh(slot)
            if regen:
                self.generation[slot] = self.reuse_gen
            self.gen_hwm[slot] = max(self.gen_hwm[slot], self.generation[slot])
            return BodyId(slot, self.generation[slot])
        var slot = len(self.bodies)
        self.bodies.append(b^)
        self.motion.append(motion)
        self.sleeping.append(False)
        self.sleep_timer.append(0)
        self.island.append(-1)
        self.restitution.append(0)
        self.can_sleep.append(True)
        self.friction.append(-1)
        self.friction_combine.append(Combine.average)
        self.restitution_combine.append(Combine.maximum)
        self.grav_on.append(False)
        self.grav.append(Vec3(0, 0, 0, 0))
        self.frozen_motion.append(None)
        self.lin_damping.append(0)
        self.ang_damping.append(0)
        self.gravity_scale.append(1)
        self.locks.append(0)
        self.max_lin.append(0)
        self.max_ang.append(0)
        self.force.append(Vec3(0, 0, 0, 0))
        self.torque.append(Vec3(0, 0, 0, 0))
        self.sleep_lin.append(-1)
        self.sleep_ang.append(-1)
        self.report.append(False)
        self.ccd_mode.append(.auto)
        self.static_friction.append(-1)
        self.rolling.append(0)
        self.spinning.append(0)
        self.contact_hertz.append(0)
        self.contact_zeta.append(0)
        self.adhesion.append(0)
        self.generation.append(self.gen_new)
        self.gen_hwm.append(self.gen_new)
        self.struck.append(False)
        return BodyId(slot, self.gen_new)

    def _fresh(mut self, slot: Int):
        """What a new body starts with, apart from the body itself and its motion type."""
        self.sleeping[slot] = False
        self.sleep_timer[slot] = 0
        self.island[slot] = -1
        self.restitution[slot] = 0
        self.can_sleep[slot] = True
        self.friction[slot] = -1
        self.friction_combine[slot] = .average
        self.restitution_combine[slot] = .maximum
        self.grav_on[slot] = False
        self.grav[slot] = Vec3(0, 0, 0, 0)
        self.frozen_motion[slot] = None
        self.lin_damping[slot] = 0
        self.ang_damping[slot] = 0
        self.gravity_scale[slot] = 1
        self.locks[slot] = 0
        self.max_lin[slot] = 0
        self.max_ang[slot] = 0
        self.force[slot] = Vec3(0, 0, 0, 0)
        self.torque[slot] = Vec3(0, 0, 0, 0)
        self.sleep_lin[slot] = -1
        self.sleep_ang[slot] = -1
        self.report[slot] = False
        self.ccd_mode[slot] = .auto
        self.static_friction[slot] = -1
        self.rolling[slot] = 0
        self.spinning[slot] = 0
        self.contact_hertz[slot] = 0
        self.contact_zeta[slot] = 0
        self.adhesion[slot] = 0

    def remove(mut self, id: BodyId):
        """Tombstone the slot (`removed`) and bump its generation, so
        a `BodyId` captured before this call reads `is_valid() == False`
        afterwards instead of silently aliasing whatever `push` later
        reuses the slot for. A stale `id` is a programmer error (the caller
        held a handle past its body's lifetime), so it terminates loudly
        under `-D ASSERT=all` rather than corrupting a live body's state
        (docs/ARCHITECTURE.md S2)."""
        debug_assert(self.is_valid(id), "BodySet.remove: stale BodyId")
        var slot = id.slot
        self.motion[slot] = .removed
        # nothing of the body stays, so a snapshot does not depend on what is gone (17.43)
        self._fresh(slot)
        self.bodies[slot].set_pose(Pose6(Vec3(0, 0, 0, 0), Quat.identity()))
        self.bodies[slot].set_velocity(Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0))
        self.bodies[slot].set_inertia(Inertia3(1, 1, 1, 1))
        self.generation[slot] = max(self.generation[slot], self.gen_hwm[slot]) + 1
        self.free.append(slot)

    def refresh_flagged(mut self):
        """`any_report` and `any_bullet` mean "some live body is flagged"."""
        self.any_report = False
        self.any_bullet = False
        for i in range(len(self.report)):
            if not self.is_removed(i):
                self.any_report = self.any_report or self.report[i]
                self.any_bullet = self.any_bullet or self.ccd_mode[i] == .bullet

    # ---------------------------------------------------------------- rows (undo, ROADMAP 17.43)

    def row(self, i: Int) -> BodyRow[Self.B]:
        return BodyRow[Self.B](
            self.bodies[i].copy(), self.motion[i], self.restitution[i], self.can_sleep[i], self.friction[i],
            self.friction_combine[i], self.restitution_combine[i], self.grav_on[i], self.grav[i],
            self.frozen_motion[i].value().code() if self.frozen_motion[i] else -1, self.lin_damping[i], self.ang_damping[i], self.gravity_scale[i], self.locks[i],
            self.max_lin[i], self.max_ang[i], self.force[i], self.torque[i], self.sleep_lin[i], self.sleep_ang[i],
            self.report[i], self.ccd_mode[i], self.static_friction[i], self.rolling[i], self.spinning[i],
            self.contact_hertz[i], self.contact_zeta[i], self.adhesion[i],
        )

    def set_row(mut self, i: Int, r: BodyRow[Self.B]):
        """Make body `i` what `r` says. The scene-wide flags (`any_props`, ...) are the caller's."""
        self.bodies[i] = r.body.copy()
        self.motion[i] = r.motion
        self.restitution[i] = r.restitution
        self.can_sleep[i] = r.can_sleep
        self.friction[i] = r.friction
        self.friction_combine[i] = r.friction_combine
        self.restitution_combine[i] = r.restitution_combine
        self.grav_on[i] = r.grav_on
        self.grav[i] = r.grav
        self.frozen_motion[i] = BodyMotion.from_code(r.frozen_motion)
        self.lin_damping[i] = r.lin_damping
        self.ang_damping[i] = r.ang_damping
        self.gravity_scale[i] = r.gravity_scale
        self.locks[i] = r.locks
        self.max_lin[i] = r.max_lin
        self.max_ang[i] = r.max_ang
        self.force[i] = r.force
        self.torque[i] = r.torque
        self.sleep_lin[i] = r.sleep_lin
        self.sleep_ang[i] = r.sleep_ang
        self.report[i] = r.report
        self.ccd_mode[i] = r.ccd_mode
        self.static_friction[i] = r.static_friction
        self.rolling[i] = r.rolling
        self.spinning[i] = r.spinning
        self.contact_hertz[i] = r.contact_hertz
        self.contact_zeta[i] = r.contact_zeta
        self.adhesion[i] = r.adhesion

    def is_valid(self, id: BodyId) -> Bool:
        """False for an out-of-range slot, a stale generation, or a
        tombstoned (already-removed) slot -- the one check gameplay code
        should run before trusting a `BodyId` it has held across frames."""
        if id.slot < 0 or id.slot >= len(self.generation):
            return False
        if self.generation[id.slot] != id.gen:
            return False
        return self.motion[id.slot] != .removed

    def is_static(self, i: Int) -> Bool:
        return self.motion[i] == .static

    def is_dynamic(self, i: Int) -> Bool:
        """True only for `dynamic` -- the gate for everything that
        needs a FINITE mass: gravity, receiving an impulse, contributing an
        inverse-mass term to a Gauss-Seidel denominator, joining a dynamic
        island. `kinematic` (infinite mass, ROADMAP 17.24) reads
        `False` here even though it moves -- see `moves`."""
        return self.motion[i] == .dynamic

    def is_kinematic(self, i: Int) -> Bool:
        return self.motion[i] == .kinematic

    def is_removed(self, i: Int) -> Bool:
        return self.motion[i] == .removed

    def moves(self, i: Int) -> Bool:
        """True for `dynamic` OR `kinematic` -- the gate for
        everything that needs the body's CURRENT velocity/pose read (contact
        relative-velocity, `velocity_at`, pose integration) regardless of
        whether it has finite mass. A kinematic body reads `True` here (its
        velocity carries into contacts, its pose advances every substep) and
        `False` from `is_dynamic` (it never receives the impulse response)
        -- that split is the whole of 17.24's solver-side behaviour."""
        return self.motion[i] == .dynamic or self.motion[i] == .kinematic

    def eff_friction(self, i: Int, default_mu: Real) -> Real:
        """Body `i`'s friction coefficient, or `default_mu` (the step's
        `cfg.default_friction`) if it never called `set_friction` -- the
        substitution that makes the unset case bit-identical to today's
        single shared `mu` (`combine`'s docstring has the exact identity)."""
        return self.friction[i] if self.friction[i] >= 0 else default_mu

    def eff_static(self, i: Int, default_mu: Real) -> Real:
        """Body `i`'s static friction (17.50), or its kinetic one."""
        return self.static_friction[i] if self.static_friction[i] >= 0 else self.eff_friction(i, default_mu)

    def id_of(self, i: Int) -> BodyId:
        """The current `BodyId` for live slot `i` -- for a caller that only
        has the raw index (e.g. a loop over `range(len(bset))`) and wants a
        handle it can hold past this step."""
        return BodyId(i, self.generation[i])

    # -- solver-facing predicates and the collision seam value (F11 split) --
    # These used to be private methods on `ContactScene6`; the constraint
    # modules (`contact6`, `joints6`, `islands`, `ccd6`, `soft_couple`) are
    # free functions over a `BodySet`, so the predicates live with the data.

    def inactive(self, i: Int) -> Bool:
        """Does this body need its VELOCITY/POSE handled? Static bodies never
        move, sleeping bodies are frozen. A kinematic body reads `False` here
        even at zero velocity -- its pose integrates on the same `not
        inactive(i)` gate a dynamic body's does. A removed body (17.0i) reads
        `True`: `remove` clears `sleeping`, and without this the pose loop
        would keep advancing a despawned body along its last velocity."""
        return self.is_static(i) or self.is_removed(i) or self.sleeping[i]

    def impulse_inert(self, i: Int) -> Bool:
        """Does body `i` never receive an impulse this step -- static,
        kinematic (17.24: infinite mass), or a still-sleeping dynamic body.
        Differs from `inactive` only for kinematic, so `impulse_inert(a) and
        impulse_inert(b)` is the right "skip this pair entirely" test even
        with a kinematic side: a stationary kinematic next to a sleeping
        dynamic body must behave exactly like a static one (the 17.24 parity
        test). For dynamic or static bodies it equals `inactive`."""
        return not self.is_dynamic(i) or self.sleeping[i]

    def axes(self, i: Int) -> Axes3:
        """World-frame box axes of body `i`: the unit axes rotated by its orientation.

        They used to be `act(unit) - act(0)`, which rounds against the
        position: a box 1 km out had axes off by ~1e-4, and a scene scaled
        by 2^k was not scaled bit for bit (the 17.75 `UnitScale` residual)."""
        var q = self.bodies[i].rotation()
        var out = Array[Vec3, 3](fill=Vec3(0, 0, 0, 0))
        out[0] = q.rotate(Vec3(1, 0, 0, 0))
        out[1] = q.rotate(Vec3(0, 1, 0, 0))
        out[2] = q.rotate(Vec3(0, 0, 1, 0))
        return out^

    def pose3(self, i: Int) -> Pose3:
        """The seam value: everything `ColliderSet` needs from body `i`'s
        transform, and nothing else -- collision never sees a `Body6`."""
        return Pose3(self.bodies[i].position(), self.axes(i))

    def set_push(mut self, i: Int, force: Vec3, torque: Vec3):
        """A force (N) and a torque (N m, world axes) on body `i` for the next step only. Unlike `ContactScene6.add_force`,
        which acts all at once before the first substep, it is spread over the substeps, so a push that balances gravity
        leaves the body exactly where it is; and it does not wake a body or restart its sleep timer."""
        if len(self.spread_force) < len(self.bodies):
            self.spread_force.resize(len(self.bodies), Vec3(0, 0, 0, 0))
            self.spread_torque.resize(len(self.bodies), Vec3(0, 0, 0, 0))
        self.spread_force[i] = force
        self.spread_torque[i] = torque

    def clear_pushes(mut self):
        self.spread_force.clear()
        self.spread_torque.clear()

    def free_part(self, i: Int, v: Vec3) -> Vec3:
        """`v` without what lies along the locked linear axes of body `i`."""
        var out = v
        for a in range(3):
            if (self.locks[i] >> a) & 1:
                out[a] = 0
        return out

    def apply_locks(mut self, i: Int):
        """Take the velocity along the locked axes of body `i` away. Whatever advances a pose calls it first."""
        var w = self.bodies[i].omega_world()
        for a in range(3):
            if (self.locks[i] >> (a + 3)) & 1:
                w[a] = 0
        self.bodies[i].set_velocity(self.free_part(i, self.bodies[i].linear_velocity()), w)

    def gravity_for(self, i: Int, g: Vec3) -> Vec3:
        """The gravity body `i` feels: its override, or the step's `g`."""
        var out = g
        if self.any_grav and self.grav_on[i]:
            out = self.grav[i]
        if self.any_props:
            out = out * self.gravity_scale[i]
        return out
