"""A 2D rigid-body world (ROADMAP 17.106): circles, capsules and convex
polygons, static / kinematic / dynamic bodies, a tile grid, sleeping
islands, one-way tiles and drop-through.

    var w = World2(Vec2(0, -10))
    var ground = w.add_box(Vec2(0, -1), 20, 1, Motion.static)
    var crate = w.add_box(Vec2(0, 2), 0.5, 0.5, Motion.dynamic)
    for _ in range(60):
        w.step(1.0 / 60.0)
    var p = w.position(crate)

Why a world of its own and not the 3D solver with axis locks: the
measurement in `docs/design/17.106-2d-physics.md` (`bench_2d_axislock`
against `bench_world2d`).

The step is Box2D v3's soft step: collide once at the start of the step
(speculative contacts, a margin that grows with the pair's speed so fast
bodies find their contact before they reach it), then `substeps` times:
gravity and forces into velocities, warm start, one solve with a soft
position bias, integrate positions, one relax solve without the bias. Then
restitution, sleep and a NaN guard. Contacts are processed in the
broadphase's sorted order, which depends only on the bodies, so the same
calls give the same bits on native x86-64 and wasm64 (`hash`).

Body ids are slot + generation (`BodyId2`); a removed body's id raises.
"""

from std.math import sqrt, isfinite
from std.memory import bitcast
from geometry.vec import Real, Vec2
from diag.counters import Counters, NAN_QUARANTINED
from .shape2d import (
    Poly2,
    core_arm,
    core_reach,
    Rot2,
    Xf2,
    MassData2,
    mass_of,
    dot2,
    cross2,
    cross_sv,
    right_perp,
    len2,
    PI,
)
from .collide2d import Manifold2, collide, SPECULATIVE, LINEAR_SLOP
from .dim_math import kinetic, rebound_passes, SolverAim, PAIR_EVEN, PAIR_ROUNDS, PAIR_IMPACT
from .flyby import circle_passes, circle_passes_tile
from .gain import root, shrink_gain
from .motion import Motion
from .tile2d import TileGrid2, Tile, collide_tile, ONE_WAY_TOLERANCE


comptime _TILE_BIT = 1 << 31


@fieldwise_init
struct BodyId2(Copyable, ImplicitlyCopyable, Movable, Equatable, Writable):
    var slot: Int
    var gen: UInt32

    def __eq__(self, other: Self) -> Bool:
        return self.slot == other.slot and self.gen == other.gen

    def __ne__(self, other: Self) -> Bool:
        return not (self == other)

    def write_to[W: Writer](self, mut w: W):
        w.write("BodyId2(", self.slot, ",", self.gen, ")")


@fieldwise_init
struct SolverPoint2(Copyable, ImplicitlyCopyable, Movable):
    var ra: Vec2  # anchor relative to A's centre (world orientation at prepare)
    var rb: Vec2
    var adjusted_sep: Real
    var normal_impulse: Real
    var tangent_impulse: Real
    var max_normal_impulse: Real
    var normal_mass: Real
    var tangent_mass: Real
    var rel_vel: Real
    var id: UInt32
    var aim: SolverAim  # of this substep


@fieldwise_init
struct Contact2(Copyable, ImplicitlyCopyable, Movable):
    """A touching (or speculative) pair. `a` / `b` are body slots, -1 for
    the tile grid (static ground). The normal points from A to B."""

    var a: Int
    var b: Int
    var cell: Int  # tile cell for a tile contact, else -1
    var key: Int
    var normal: Vec2
    var first: Int  # into World2.points
    var count: Int
    var friction: Real
    var restitution: Real
    var static_pair: Bool


@fieldwise_init
struct _Soft(Copyable, ImplicitlyCopyable, Movable):
    var bias_rate: Real
    var mass_scale: Real
    var impulse_scale: Real

    @staticmethod
    def make(hertz: Real, zeta: Real, h: Real) -> Self:
        if hertz == 0:
            return Self(0, 1, 0)
        var omega = Real(2) * PI * hertz
        var a1 = Real(2) * zeta + h * omega
        var a2 = h * omega * a1
        var a3 = Real(1) / (Real(1) + a2)
        return Self(omega / a1, a2 * a3, a3)


struct World2(Movable):
    var gravity: Vec2
    var substeps: Int
    var contact_hertz: Real
    var contact_zeta: Real
    var max_push: Real  # m/s, the most the position bias may push apart
    var restitution_threshold: Real
    var lin_sleep_tol: Real
    var ang_sleep_tol: Real
    var time_to_sleep: Real
    var counters: Counters
    var tiles: TileGrid2

    # per body (slot)
    var alive: List[Bool]
    var gen: List[UInt32]
    var motion: List[Motion]
    var shape: List[Poly2]  # body frame (origin = body position)
    var local_center: List[Vec2]
    var c: List[Vec2]  # world centre of mass
    var q: List[Rot2]
    var v: List[Vec2]
    var w: List[Real]
    var inv_m: List[Real]
    var inv_i: List[Real]
    var mass: List[Real]
    var inertia: List[Real]
    var density: List[Real]
    var friction: List[Real]
    var restitution: List[Real]
    var gravity_scale: List[Real]
    var lin_damp: List[Real]
    var ang_damp: List[Real]
    var fixed_rot: List[Bool]
    var category: List[UInt32]
    var mask: List[UInt32]
    var force: List[Vec2]
    var torque: List[Real]
    var awake: List[Bool]
    var can_sleep: List[Bool]
    var sleep_time: List[Real]
    var island: List[Int]
    var drop_ticks: List[Int]
    var one_way: List[Bool]  # a platform that stops bodies only from above
    var c0: List[Vec2]
    var q0: List[Rot2]
    var turn: List[Real]  # how far its turning can carry a corner in this tick
    var lo: List[Vec2]
    var hi: List[Vec2]
    var free: List[Int]

    # step state
    var order: List[Int]  # broadphase order (insertion-sorted by lo.x)
    var contacts: List[Contact2]
    var points: List[SolverPoint2]
    var prev_contacts: List[Contact2]
    var prev_points: List[SolverPoint2]
    var prev_index: Dict[Int, Int]
    var world_shape: List[Poly2]
    var uf: List[Int]
    var step_count: Int

    def __init__(out self, gravity: Vec2 = Vec2(0, -10)):
        self.gravity = gravity
        self.substeps = 4
        self.contact_hertz = 30
        self.contact_zeta = 10
        self.max_push = 3
        self.restitution_threshold = 1
        self.lin_sleep_tol = 0.05
        self.ang_sleep_tol = Real(2) * PI / Real(180)
        self.time_to_sleep = 0.5
        self.counters = Counters()
        self.tiles = TileGrid2()
        self.alive = List[Bool]()
        self.gen = List[UInt32]()
        self.motion = List[Motion]()
        self.shape = List[Poly2]()
        self.local_center = List[Vec2]()
        self.c = List[Vec2]()
        self.q = List[Rot2]()
        self.v = List[Vec2]()
        self.w = List[Real]()
        self.inv_m = List[Real]()
        self.inv_i = List[Real]()
        self.mass = List[Real]()
        self.inertia = List[Real]()
        self.density = List[Real]()
        self.friction = List[Real]()
        self.restitution = List[Real]()
        self.gravity_scale = List[Real]()
        self.lin_damp = List[Real]()
        self.ang_damp = List[Real]()
        self.fixed_rot = List[Bool]()
        self.category = List[UInt32]()
        self.mask = List[UInt32]()
        self.force = List[Vec2]()
        self.torque = List[Real]()
        self.awake = List[Bool]()
        self.can_sleep = List[Bool]()
        self.sleep_time = List[Real]()
        self.island = List[Int]()
        self.drop_ticks = List[Int]()
        self.one_way = List[Bool]()
        self.c0 = List[Vec2]()
        self.q0 = List[Rot2]()
        self.turn = List[Real]()
        self.lo = List[Vec2]()
        self.hi = List[Vec2]()
        self.free = List[Int]()
        self.order = List[Int]()
        self.contacts = List[Contact2]()
        self.points = List[SolverPoint2]()
        self.prev_contacts = List[Contact2]()
        self.prev_points = List[SolverPoint2]()
        self.prev_index = Dict[Int, Int]()
        self.world_shape = List[Poly2]()
        self.uf = List[Int]()
        self.step_count = 0

    # ------------------------------------------------------------------
    # bodies

    def body_count(self) -> Int:
        """Live bodies."""
        var n = 0
        for i in range(len(self.alive)):
            if self.alive[i]:
                n += 1
        return n

    def slots(self) -> Int:
        return len(self.alive)

    def is_valid(self, id: BodyId2) -> Bool:
        return id.slot >= 0 and id.slot < len(self.alive) and self.alive[id.slot] and self.gen[id.slot] == id.gen

    def _check(self, id: BodyId2, what: String) raises -> Int:
        if not self.is_valid(id):
            raise Error("World2." + what + ": invalid or removed body " + String(id))
        return id.slot

    def id_of(self, slot: Int) -> BodyId2:
        return BodyId2(slot, self.gen[slot])

    def add_body(mut self, shape: Poly2, pos: Vec2, rot: Rot2, motion: Motion, density: Real = 1) raises -> BodyId2:
        """A body whose `shape` is given in its own frame, placed with its
        origin at `pos`. Mass and inertia come from `density` (kg / m^2)."""
        if not (density > 0) or not isfinite(density):
            raise Error("World2.add_body: density must be finite and > 0")
        if not isfinite(pos[0]) or not isfinite(pos[1]):
            raise Error("World2.add_body: position is not finite")
        if shape.count < 1:
            raise Error("World2.add_body: empty shape")
        var md = mass_of(shape, density)
        var slot: Int
        if len(self.free) > 0:
            slot = self.free.pop()
            self.gen[slot] += 1
        else:
            slot = len(self.alive)
            self.alive.append(True)
            self.gen.append(0)
            self.motion.append(.static)
            self.shape.append(shape)
            self.local_center.append(Vec2(0, 0))
            self.c.append(Vec2(0, 0))
            self.q.append(Rot2.identity())
            self.v.append(Vec2(0, 0))
            self.w.append(0)
            self.inv_m.append(0)
            self.inv_i.append(0)
            self.mass.append(0)
            self.inertia.append(0)
            self.density.append(0)
            self.friction.append(0)
            self.restitution.append(0)
            self.gravity_scale.append(0)
            self.lin_damp.append(0)
            self.ang_damp.append(0)
            self.fixed_rot.append(False)
            self.category.append(0)
            self.mask.append(0)
            self.force.append(Vec2(0, 0))
            self.torque.append(0)
            self.awake.append(True)
            self.can_sleep.append(True)
            self.sleep_time.append(0)
            self.island.append(-1)
            self.drop_ticks.append(0)
            self.one_way.append(False)
            self.c0.append(Vec2(0, 0))
            self.q0.append(Rot2.identity())
            self.turn.append(0)
            self.lo.append(Vec2(0, 0))
            self.hi.append(Vec2(0, 0))
            self.world_shape.append(shape)
            self.uf.append(slot)
            self.order.append(slot)
        self.alive[slot] = True
        self.motion[slot] = motion
        self.shape[slot] = shape
        self.local_center[slot] = md.center
        self.q[slot] = rot
        self.c[slot] = pos + rot.rotate(md.center)
        self.v[slot] = Vec2(0, 0)
        self.w[slot] = 0
        self.density[slot] = density
        self.mass[slot] = md.mass
        self.inertia[slot] = md.inertia
        self.friction[slot] = 0.6
        self.restitution[slot] = 0
        self.gravity_scale[slot] = 1
        self.lin_damp[slot] = 0
        self.ang_damp[slot] = 0
        self.fixed_rot[slot] = False
        self.category[slot] = 1
        self.mask[slot] = 0xFFFFFFFF
        self.force[slot] = Vec2(0, 0)
        self.torque[slot] = 0
        self.awake[slot] = motion != Motion.static
        self.can_sleep[slot] = True
        self.sleep_time[slot] = 0
        self.island[slot] = -1
        self.drop_ticks[slot] = 0
        self.one_way[slot] = False
        self._update_mass(slot)
        self._refresh_shape(slot)
        return BodyId2(slot, self.gen[slot])

    def add_circle(mut self, pos: Vec2, r: Real, motion: Motion, density: Real = 1) raises -> BodyId2:
        if not (r > 0):
            raise Error("World2.add_circle: radius must be > 0")
        return self.add_body(Poly2.circle(Vec2(0, 0), r), pos, Rot2.identity(), motion, density)

    def add_box(mut self, pos: Vec2, hx: Real, hy: Real, motion: Motion, density: Real = 1, angle: Real = 0) raises -> BodyId2:
        if not (hx > 0) or not (hy > 0):
            raise Error("World2.add_box: half extents must be > 0")
        return self.add_body(Poly2.box(hx, hy), pos, Rot2.from_angle(angle), motion, density)

    def add_capsule(mut self, pos: Vec2, a: Vec2, b: Vec2, r: Real, motion: Motion, density: Real = 1) raises -> BodyId2:
        """A capsule: the segment a-b (body frame) swept by radius `r`."""
        if not (r > 0) or len2(b - a) < Real(1e-6):
            raise Error("World2.add_capsule: need r > 0 and a != b")
        return self.add_body(Poly2.capsule(a, b, r), pos, Rot2.identity(), motion, density)

    def add_polygon(mut self, pos: Vec2, verts: List[Vec2], motion: Motion, density: Real = 1) raises -> BodyId2:
        return self.add_body(Poly2.polygon(verts), pos, Rot2.identity(), motion, density)

    def remove_body(mut self, id: BodyId2) raises:
        var i = self._check(id, "remove_body")
        self.alive[i] = False
        self.awake[i] = False
        self.free.append(i)

    def _update_mass(mut self, i: Int):
        if self.motion[i] == Motion.dynamic:
            self.inv_m[i] = Real(1) / self.mass[i]
            self.inv_i[i] = Real(0) if self.fixed_rot[i] or self.inertia[i] <= 0 else Real(1) / self.inertia[i]
        else:
            self.inv_m[i] = 0
            self.inv_i[i] = 0

    def _origin(self, i: Int) -> Vec2:
        return self.c[i] - self.q[i].rotate(self.local_center[i])

    def _refresh_shape(mut self, i: Int):
        self.world_shape[i] = self.shape[i].transformed(Xf2(self._origin(i), self.q[i]))

    # ------------------------------------------------------------------
    # properties

    def position(self, id: BodyId2) raises -> Vec2:
        """The body origin (what `add_*` placed), not the centre of mass."""
        var i = self._check(id, "position")
        return self._origin(i)

    def center(self, id: BodyId2) raises -> Vec2:
        return self.c[self._check(id, "center")]

    def rotation(self, id: BodyId2) raises -> Rot2:
        return self.q[self._check(id, "rotation")]

    def velocity(self, id: BodyId2) raises -> Vec2:
        return self.v[self._check(id, "velocity")]

    def angular_velocity(self, id: BodyId2) raises -> Real:
        return self.w[self._check(id, "angular_velocity")]

    def body_mass(self, id: BodyId2) raises -> Real:
        return self.mass[self._check(id, "body_mass")]

    def body_inertia(self, id: BodyId2) raises -> Real:
        return self.inertia[self._check(id, "body_inertia")]

    def is_awake(self, id: BodyId2) raises -> Bool:
        return self.awake[self._check(id, "is_awake")]

    def world_shape_of(self, id: BodyId2) raises -> Poly2:
        return self.world_shape[self._check(id, "world_shape_of")]

    def set_transform(mut self, id: BodyId2, pos: Vec2, rot: Rot2) raises:
        var i = self._check(id, "set_transform")
        if not isfinite(pos[0]) or not isfinite(pos[1]):
            raise Error("World2.set_transform: position is not finite")
        self.q[i] = rot
        self.c[i] = pos + rot.rotate(self.local_center[i])
        self._refresh_shape(i)
        self._wake(i)

    def set_velocity(mut self, id: BodyId2, v: Vec2, w: Real = 0) raises:
        var i = self._check(id, "set_velocity")
        if not isfinite(v[0]) or not isfinite(v[1]) or not isfinite(w):
            raise Error("World2.set_velocity: not finite")
        if self.motion[i] == Motion.static:
            return
        self.v[i] = v
        self.w[i] = Real(0) if self.fixed_rot[i] else w
        self._wake(i)

    def move_to(mut self, id: BodyId2, target: Vec2, dt: Real) raises:
        """Kinematic: set the velocity that reaches `target` (body origin)
        after one step of `dt` (a moving platform)."""
        var i = self._check(id, "move_to")
        if self.motion[i] != Motion.kinematic:
            raise Error("World2.move_to: body is not kinematic")
        if not (dt > 0):
            raise Error("World2.move_to: dt must be > 0")
        self.v[i] = (target - self._origin(i)) / dt
        self._wake(i)

    def set_friction(mut self, id: BodyId2, mu: Real) raises:
        if not (mu >= 0):
            raise Error("World2.set_friction: must be >= 0")
        self.friction[self._check(id, "set_friction")] = mu

    def set_restitution(mut self, id: BodyId2, e: Real) raises:
        if not (e >= 0) or e > 1:
            raise Error("World2.set_restitution: must be in [0, 1]")
        self.restitution[self._check(id, "set_restitution")] = e

    def set_gravity_scale(mut self, id: BodyId2, s: Real) raises:
        if not isfinite(s):
            raise Error("World2.set_gravity_scale: not finite")
        self.gravity_scale[self._check(id, "set_gravity_scale")] = s

    def set_damping(mut self, id: BodyId2, linear: Real, angular: Real) raises:
        if not (linear >= 0) or not (angular >= 0):
            raise Error("World2.set_damping: must be >= 0")
        var i = self._check(id, "set_damping")
        self.lin_damp[i] = linear
        self.ang_damp[i] = angular

    def set_fixed_rotation(mut self, id: BodyId2, on: Bool) raises:
        var i = self._check(id, "set_fixed_rotation")
        self.fixed_rot[i] = on
        if on:
            self.w[i] = 0
        self._update_mass(i)

    def set_density(mut self, id: BodyId2, density: Real) raises:
        if not (density > 0) or not isfinite(density):
            raise Error("World2.set_density: must be finite and > 0")
        var i = self._check(id, "set_density")
        var origin = self._origin(i)
        var md = mass_of(self.shape[i], density)
        self.density[i] = density
        self.mass[i] = md.mass
        self.inertia[i] = md.inertia
        self.local_center[i] = md.center
        self.c[i] = origin + self.q[i].rotate(md.center)
        self._update_mass(i)

    def set_filter(mut self, id: BodyId2, category: UInt32, mask: UInt32) raises:
        """Two bodies collide when each one's category is in the other's mask."""
        var i = self._check(id, "set_filter")
        self.category[i] = category
        self.mask[i] = mask

    def set_can_sleep(mut self, id: BodyId2, on: Bool) raises:
        var i = self._check(id, "set_can_sleep")
        self.can_sleep[i] = on
        if not on:
            self._wake(i)

    def drop_through(mut self, id: BodyId2, ticks: Int) raises:
        """Ignore one-way tiles for the next `ticks` steps (down + jump)."""
        if ticks < 0:
            raise Error("World2.drop_through: ticks must be >= 0")
        var i = self._check(id, "drop_through")
        self.drop_ticks[i] = ticks
        self._wake(i)

    def set_one_way(mut self, id: BodyId2, on: Bool) raises:
        """A static or kinematic platform that other bodies pass from below
        and stand on from above (the body-shaped form of a one-way tile)."""
        var i = self._check(id, "set_one_way")
        if on and self.motion[i] == Motion.dynamic:
            raise Error("World2.set_one_way: only static or kinematic bodies can be one-way")
        self.one_way[i] = on

    def add_force(mut self, id: BodyId2, f: Vec2) raises:
        """Applied at the centre of mass, whole at the start of the next
        step (`World.add_force`), then cleared."""
        var i = self._check(id, "add_force")
        self.force[i] = self.force[i] + f
        self._wake(i)

    def add_torque(mut self, id: BodyId2, t: Real) raises:
        var i = self._check(id, "add_torque")
        self.torque[i] = self.torque[i] + t
        self._wake(i)

    def apply_impulse(mut self, id: BodyId2, j: Vec2, at: Vec2) raises:
        """An impulse (N s) at world point `at`."""
        var i = self._check(id, "apply_impulse")
        if self.motion[i] != Motion.dynamic:
            return
        self.v[i] = self.v[i] + j * self.inv_m[i]
        self.w[i] = self.w[i] + self.inv_i[i] * cross2(at - self.c[i], j)
        self._wake(i)

    def wake(mut self, id: BodyId2) raises:
        self._wake(self._check(id, "wake"))

    def _wake(mut self, i: Int):
        if self.motion[i] == Motion.static:
            return
        if not self.awake[i]:
            var isl = self.island[i]
            if isl >= 0:
                for k in range(len(self.alive)):
                    if self.alive[k] and not self.awake[k] and self.island[k] == isl:
                        self.awake[k] = True
                        self.sleep_time[k] = 0
            self.awake[i] = True
        self.sleep_time[i] = 0

    def set_tiles(mut self, var grid: TileGrid2):
        self.tiles = grid^
        for i in range(len(self.alive)):
            if self.alive[i]:
                self._wake(i)

    def set_tile(mut self, x: Int, y: Int, kind: Tile) raises:
        """Change one cell and wake the bodies near it."""
        self.tiles.set(x, y, kind)
        var lo = self.tiles.origin + Vec2(Real(x - 1), Real(y - 1)) * self.tiles.cell
        var hi = lo + Vec2(3, 3) * self.tiles.cell
        for i in range(len(self.alive)):
            if self.alive[i] and self.hi[i][0] >= lo[0] and self.lo[i][0] <= hi[0] and self.hi[i][1] >= lo[1] and self.lo[i][1] <= hi[1]:
                self._wake(i)

    # ------------------------------------------------------------------
    # step

    def step(mut self, dt: Real):
        if not (dt > 0):
            return
        self._collide(dt)
        var h = dt / Real(self.substeps)
        var inv_h = Real(1) / h
        var hz = min(self.contact_hertz, Real(0.25) * Real(self.substeps) / dt)
        var soft = _Soft.make(hz, self.contact_zeta, h)
        var static_soft = _Soft.make(Real(2) * hz, self.contact_zeta, h)
        self._prepare()
        var given = self._energies()  # and what gravity and forces add
        var pushed = List[Bool](capacity=len(self.contacts))
        for k in range(len(self.contacts)):
            var push = False
            for p in range(self.contacts[k].first, self.contacts[k].first + self.contacts[k].count):
                push = push or self.points[p].normal_impulse > 0
            pushed.append(push)
        for k in range(self.substeps):
            self._integrate_velocities(h, dt if k == 0 else 0, given)
            self._warm_start()
            self._solve(inv_h, soft, static_soft, True)
            self._integrate_positions(h)
            self._solve(inv_h, soft, static_soft, False)
        self._restitution()
        self._limit_gain(given, pushed)
        self._finalize(dt)
        self.step_count += 1

    def _aabbs(mut self, dt: Real):
        for i in range(len(self.alive)):
            if not self.alive[i]:
                continue
            self._refresh_shape(i)
            var b = self.world_shape[i].bounds()
            var lo = b[0]
            var hi = b[1]
            self.turn[i] = 0
            if self.awake[i]:
                var far = core_reach(self.shape[i], len2(max(hi - self.c[i], self.c[i] - lo)))
                self.turn[i] = min(abs(self.w[i]) * dt, Real(1)) * far
                var d = self.v[i] * dt
                lo = min(lo, lo + d)
                hi = max(hi, hi + d)
            var m = Vec2(SPECULATIVE + self.turn[i], SPECULATIVE + self.turn[i])
            self.lo[i] = lo - m
            self.hi[i] = hi + m

    def _sort_order(mut self):
        # insertion sort by (lo.x, slot): near O(n) frame to frame
        var n = len(self.order)
        for k in range(1, n):
            var key = self.order[k]
            var kx = self.lo[key][0]
            var j = k - 1
            while j >= 0:
                var o = self.order[j]
                var ox = self.lo[o][0]
                if ox < kx or (ox == kx and o < key):
                    break
                self.order[j + 1] = o
                j -= 1
            self.order[j + 1] = key

    def _pair_ok(self, i: Int, j: Int) -> Bool:
        var mi = self.motion[i]
        var mj = self.motion[j]
        if mi != Motion.dynamic and mj != Motion.dynamic:
            return False
        var si = mi == Motion.static or (mi == Motion.dynamic and not self.awake[i])
        var sj = mj == Motion.static or (mj == Motion.dynamic and not self.awake[j])
        if si and sj:
            return False
        if (self.category[i] & self.mask[j]) == 0 or (self.category[j] & self.mask[i]) == 0:
            return False
        return True

    def _speculative(self, i: Int, j: Int, dt: Real) -> Real:
        var dv = self.v[j] - self.v[i] if j >= 0 else -self.v[i]
        return SPECULATIVE + len2(dv) * dt + self.turn[i] + (self.turn[j] if j >= 0 else 0)

    def _on_the_way(self, i: Int, dt: Real) -> Vec2:
        """The mean velocity of body i in the tick when nothing touches it."""
        if self.motion[i] != Motion.dynamic:
            return self.v[i]
        var dv = self.gravity * self.gravity_scale[i] * (dt * Real(self.substeps + 1) / Real(2 * self.substeps)) + self.force[i] * (self.inv_m[i] * dt)
        return self.v[i] + dv

    def _passes(self, i: Int, j: Int, m: Manifold2, dt: Real) -> Bool:
        """Is body i a circle that goes by body j in this tick? A one-way
        body keeps its contact: of a row of them the next one does not hold
        what comes to its corner."""
        if self.one_way[j]:
            return False
        return circle_passes(self.world_shape[i], self.c[i], self._on_the_way(i, dt), m, self.world_shape[j], self.c[j], self._on_the_way(j, dt), self.w[j], dt)

    def _one_way_ok(self, a: Int, b: Int, m: Manifold2) -> Bool:
        """A contact with a one-way platform holds only when it pushes the
        other body up and that body was above the platform at the step start."""
        var up = m.normal if self.one_way[a] else -m.normal  # platform -> other
        var other = b if self.one_way[a] else a
        if up[1] < Real(0.7) or self.drop_ticks[other] > 0:
            return False
        for k in range(m.count):
            if m.point(k).separation < -ONE_WAY_TOLERANCE:
                # it was above and turned in, as in `_stood_on_row`
                return ((min(a, b) << 32) | (max(a, b) + 1)) in self.prev_index
        return True

    def _stood_on_row(self, i: Int, y: Int, x0: Int, x1: Int) -> Bool:
        """`dim_world.World._stood_on_row`: did a cell of row y hold body i up
        in the last tick?"""
        for x in range(x0, x1 + 1):
            var cell = y * self.tiles.width + x
            var kind = self.tiles.kinds[cell]
            if kind != Tile.one_way and kind != Tile.solid:
                continue
            var was = self.prev_index.get((i << 32) | _TILE_BIT | cell, -1)
            if was >= 0 and self.prev_contacts[was].normal[1] > Real(0.7):
                return True
        return False

    def _add_contact(mut self, a: Int, b: Int, cell: Int, key: Int, m: Manifold2):
        var fr_a = self.friction[a] if a >= 0 else self.tiles.friction
        var fr_b = self.friction[b] if b >= 0 else self.tiles.friction
        var re_a = self.restitution[a] if a >= 0 else self.tiles.restitution
        var re_b = self.restitution[b] if b >= 0 else self.tiles.restitution
        var static_pair = a < 0 or b < 0 or self.motion[a] != Motion.dynamic or self.motion[b] != Motion.dynamic
        var first = len(self.points)
        for k in range(m.count):
            var cp = m.point(k)
            var ca = self.c[a] if a >= 0 else cp.point
            var cb = self.c[b] if b >= 0 else cp.point
            var ra = cp.point - ca
            var rb = cp.point - cb
            self.points.append(SolverPoint2(ra, rb, cp.separation - dot2(rb - ra, m.normal), 0, 0, 0, 0, 0, 0, cp.id, SolverAim(0, 1, 0)))
        self.contacts.append(
            Contact2(a, b, cell, key, m.normal, first, m.count, sqrt(fr_a * fr_b), max(re_a, re_b), static_pair)
        )

    def _collide(mut self, dt: Real):
        # keep last step's contacts for warm starting
        swap(self.prev_contacts, self.contacts)
        swap(self.prev_points, self.points)
        self.contacts.clear()
        self.points.clear()
        self.prev_index.clear()
        for k in range(len(self.prev_contacts)):
            self.prev_index[self.prev_contacts[k].key] = k
        self._aabbs(dt)
        self._sort_order()
        var n = len(self.order)
        var has_tiles = self.tiles.width > 0 and self.tiles.height > 0
        var woke = False
        for oi in range(n):
            var i = self.order[oi]
            if not self.alive[i]:
                continue
            # tiles
            if has_tiles and self.motion[i] == Motion.dynamic and self.awake[i]:
                var c0 = self.tiles.cell_of(self.lo[i])
                var c1 = self.tiles.cell_of(self.hi[i])
                var y0 = max(c0[1], 0)
                var y1 = min(c1[1], self.tiles.height - 1)
                var x0 = max(c0[0], 0)
                var x1 = min(c1[0], self.tiles.width - 1)
                var spec = self._speculative(i, -1, dt)
                var one_way = self.drop_ticks[i] == 0
                for y in range(y0, y1 + 1):
                    var depth = Real(-1)  # not looked up yet
                    for x in range(x0, x1 + 1):
                        if self.tiles.kinds[y * self.tiles.width + x] == Tile.empty:
                            continue
                        if depth < 0:
                            depth = Real.max if one_way and self._stood_on_row(i, y, x0, x1) else ONE_WAY_TOLERANCE
                        var m = collide_tile(self.tiles, x, y, self.world_shape[i], spec, one_way, depth)
                        if m.count > 0 and not circle_passes_tile(
                            self.tiles, x, y, self.world_shape[i], self.c[i], self._on_the_way(i, dt), m, self.lo[i], self.hi[i], spec, one_way, dt
                        ):
                            var cell = y * self.tiles.width + x
                            self._add_contact(-1, i, cell, (i << 32) | _TILE_BIT | cell, m)
            # bodies after i in x order
            var hx = self.hi[i][0]
            for oj in range(oi + 1, n):
                var j = self.order[oj]
                if self.lo[j][0] > hx:
                    break
                if not self.alive[j]:
                    continue
                if self.lo[j][1] > self.hi[i][1] or self.hi[j][1] < self.lo[i][1]:
                    continue
                if not self._pair_ok(i, j):
                    continue
                var a = min(i, j)
                var b = max(i, j)
                var m = collide(self.world_shape[a], self.world_shape[b], self._speculative(a, b, dt))
                if m.count == 0 or self._passes(a, b, m, dt) or self._passes(b, a, m, dt):
                    continue
                if (self.one_way[a] or self.one_way[b]) and not self._one_way_ok(a, b, m):
                    continue
                var sleep_a = self.motion[a] == Motion.dynamic and not self.awake[a]
                var sleep_b = self.motion[b] == Motion.dynamic and not self.awake[b]
                if sleep_a or sleep_b:
                    # touching now, or reached within this tick (as
                    # `dim_world.World`; test_dim_extreme 9)
                    var dvn = self.v[b] - self.v[a]
                    var closing = min(dvn[0] * m.normal[0] + dvn[1] * m.normal[1], Real(0)) * dt
                    var touching = False
                    for k in range(m.count):
                        if m.point(k).separation + closing < LINEAR_SLOP:
                            touching = True
                    if not touching:
                        continue
                    if self.motion[a] == Motion.dynamic and not self.awake[a]:
                        self._wake(a)
                        woke = True
                    if self.motion[b] == Motion.dynamic and not self.awake[b]:
                        self._wake(b)
                        woke = True
                self._add_contact(a, b, -1, (a << 32) | (b + 1), m)
        if woke:
            # bodies just woken need their contacts with each other and the tiles
            swap(self.prev_contacts, self.contacts)
            swap(self.prev_points, self.points)
            self._collide(dt)
            return

    @always_inline
    def _vel(self, i: Int) -> Tuple[Vec2, Real]:
        if i < 0:
            return (Vec2(0, 0), Real(0))
        return (self.v[i], self.w[i])

    def _prepare(mut self):
        for i in range(len(self.alive)):
            self.c0[i] = self.c[i]
            self.q0[i] = self.q[i]
        for k in range(len(self.contacts)):
            var ct = self.contacts[k]
            var a = ct.a
            var b = ct.b
            var ma = self.inv_m[a] if a >= 0 else Real(0)
            var ia = self.inv_i[a] if a >= 0 else Real(0)
            var mb = self.inv_m[b] if b >= 0 else Real(0)
            var ib = self.inv_i[b] if b >= 0 else Real(0)
            var n = ct.normal
            var t = right_perp(n)
            var old = self.prev_index.get(ct.key, -1)
            var va = self._vel(a)
            var vb = self._vel(b)
            for p in range(ct.first, ct.first + ct.count):
                var sp = self.points[p]
                var rna = cross2(sp.ra, n)
                var rnb = cross2(sp.rb, n)
                var kn = ma + mb + ia * rna * rna + ib * rnb * rnb
                sp.normal_mass = Real(1) / kn if kn > 0 else Real(0)
                var rta = cross2(sp.ra, t)
                var rtb = cross2(sp.rb, t)
                var kt = ma + mb + ia * rta * rta + ib * rtb * rtb
                sp.tangent_mass = Real(1) / kt if kt > 0 else Real(0)
                var dv = (vb[0] + cross_sv(vb[1], sp.rb)) - (va[0] + cross_sv(va[1], sp.ra))
                sp.rel_vel = dot2(n, dv)
                if old >= 0:
                    var oc = self.prev_contacts[old]
                    for q in range(oc.first, oc.first + oc.count):
                        if self.prev_points[q].id == sp.id:
                            sp.normal_impulse = self.prev_points[q].normal_impulse
                            sp.tangent_impulse = self.prev_points[q].tangent_impulse
                self.points[p] = sp

    def _integrate_velocities(mut self, h: Real, push: Real, mut given: List[Float64]):
        """`push` as in `World._integrate_velocities`."""
        for i in range(len(self.alive)):
            if not self.alive[i] or not self.awake[i] or self.motion[i] != Motion.dynamic:
                continue
            var dv = self.gravity * self.gravity_scale[i] * h + self.force[i] * (self.inv_m[i] * push)
            given[i] += Float64(self.mass[i] * dot2(dv, self.v[i] + dv * Real(0.5)))
            var v = self.v[i] + dv
            var w = self.w[i] + push * self.inv_i[i] * self.torque[i]
            v = v * (Real(1) / (Real(1) + h * self.lin_damp[i]))
            w = w * (Real(1) / (Real(1) + h * self.ang_damp[i]))
            self.v[i] = v
            self.w[i] = w

    def _apply(mut self, a: Int, b: Int, ra: Vec2, rb: Vec2, j: Vec2):
        if a >= 0:
            self.v[a] = self.v[a] - j * self.inv_m[a]
            self.w[a] = self.w[a] - self.inv_i[a] * cross2(ra, j)
        if b >= 0:
            self.v[b] = self.v[b] + j * self.inv_m[b]
            self.w[b] = self.w[b] + self.inv_i[b] * cross2(rb, j)

    def _warm_start(mut self):
        for k in range(len(self.contacts)):
            var ct = self.contacts[k]
            var t = right_perp(ct.normal)
            for p in range(ct.first, ct.first + ct.count):
                var sp = self.points[p]
                var j = ct.normal * sp.normal_impulse + t * sp.tangent_impulse
                self._apply(ct.a, ct.b, sp.ra, sp.rb, j)

    def _solve(mut self, inv_h: Real, soft: _Soft, static_soft: _Soft, use_bias: Bool):
        """`World._solve_rows`."""
        var k = 0
        while k < len(self.contacts):
            var first = k
            var a = self.contacts[k].a
            var b = self.contacts[k].b
            var points = 0
            var hit = False
            while k < len(self.contacts) and self.contacts[k].a == a and self.contacts[k].b == b:
                points += self.contacts[k].count
                hit = self._solve_normals(k, inv_h, soft, static_soft, use_bias) or hit
                k += 1
            if hit and points > 1:
                self._even_out(first, k)
            for i in range(first, k):
                self._solve_friction(i)

    @always_inline
    def _solve_normals(mut self, k: Int, inv_h: Real, soft: _Soft, static_soft: _Soft, use_bias: Bool) -> Bool:
        """`World._solve_normals`."""
        var ct = self.contacts[k]
        var a = ct.a
        var b = ct.b
        var n = ct.normal
        var s = static_soft if ct.static_pair else soft
        # current anchors: rotate by the rotation since prepare
        var dca = Vec2(0, 0)
        var dcb = Vec2(0, 0)
        var dqa = Rot2.identity()
        var dqb = Rot2.identity()
        if a >= 0:
            dca = self.c[a] - self.c0[a]
            dqa = self.q[a].mul(Rot2(self.q0[a].c, -self.q0[a].s))
        if b >= 0:
            dcb = self.c[b] - self.c0[b]
            dqb = self.q[b].mul(Rot2(self.q0[b].c, -self.q0[b].s))
        var hit = False
        for p in range(ct.first, ct.first + ct.count):
            var sp = self.points[p]
            var ta = sp.ra
            var tb = sp.rb
            if a >= 0 and self.shape[a].radius > 0:
                ta = core_arm(self.world_shape[a], ta, n)
            if b >= 0 and self.shape[b].radius > 0:
                tb = core_arm(self.world_shape[b], tb, -n)
            var pra = dqa.rotate(ta)
            var prb = dqb.rotate(tb)
            var d = (dcb - dca) + (prb - tb) - (pra - ta)
            var sep = dot2(d, n) + sp.adjusted_sep + dot2(sp.rb - sp.ra, n)
            var aim = SolverAim(0, 1, 0)
            if sep > 0:
                aim.bias = sep * inv_h
            elif use_bias:
                aim = SolverAim(max(s.bias_rate * sep, -self.max_push), s.mass_scale, s.impulse_scale)
            var va = self._vel(a)
            var vb = self._vel(b)
            var dv = (vb[0] + cross_sv(vb[1], sp.rb)) - (va[0] + cross_sv(va[1], sp.ra))
            var vn = dot2(dv, n)
            var imp = -sp.normal_mass * aim.mass_scale * (vn + aim.bias) - aim.impulse_scale * sp.normal_impulse
            var new_imp = max(sp.normal_impulse + imp, Real(0))
            imp = new_imp - sp.normal_impulse
            sp.normal_impulse = new_imp
            sp.max_normal_impulse = max(sp.max_normal_impulse, imp)
            sp.aim = aim
            self._apply(a, b, sp.ra, sp.rb, n * imp)
            self.points[p] = sp
            hit = hit or abs(imp) > PAIR_IMPACT * sp.normal_mass
        return hit

    def _even_out(mut self, first: Int, end: Int):
        """`World._even_out`."""
        for _ in range(PAIR_ROUNDS):
            var load: Real = 0
            var most: Real = 0
            for k in range(first, end):
                var ct = self.contacts[k]
                for p in range(ct.first, ct.first + ct.count):
                    var sp = self.points[p]
                    var va = self._vel(ct.a)
                    var vb = self._vel(ct.b)
                    var dv = (vb[0] + cross_sv(vb[1], sp.rb)) - (va[0] + cross_sv(va[1], sp.ra))
                    var vn = dot2(dv, ct.normal)
                    var imp = -sp.normal_mass * sp.aim.mass_scale * (vn + sp.aim.bias) - sp.aim.impulse_scale * sp.normal_impulse
                    var new_imp = max(sp.normal_impulse + imp, Real(0))
                    imp = new_imp - sp.normal_impulse
                    load += new_imp
                    most = max(most, abs(imp))
                    self.points[p].normal_impulse = new_imp
                    self._apply(ct.a, ct.b, sp.ra, sp.rb, ct.normal * imp)
            if not (most > PAIR_EVEN * load):
                return

    @always_inline
    def _solve_friction(mut self, k: Int):
        """`World._solve_friction`."""
        var ct = self.contacts[k]
        var t = right_perp(ct.normal)
        for p in range(ct.first, ct.first + ct.count):
            var sp = self.points[p]
            var va = self._vel(ct.a)
            var vb = self._vel(ct.b)
            var dv = (vb[0] + cross_sv(vb[1], sp.rb)) - (va[0] + cross_sv(va[1], sp.ra))
            var vt = dot2(dv, t)
            var imp = -sp.tangent_mass * vt
            var max_f = ct.friction * sp.normal_impulse
            var new_imp = min(max(sp.tangent_impulse + imp, -max_f), max_f)
            imp = new_imp - sp.tangent_impulse
            sp.tangent_impulse = new_imp
            self._apply(ct.a, ct.b, sp.ra, sp.rb, t * imp)
            self.points[p] = sp

    def _integrate_positions(mut self, h: Real):
        for i in range(len(self.alive)):
            if not self.alive[i] or not self.awake[i] or self.motion[i] == Motion.static:
                continue
            self.c[i] = self.c[i] + self.v[i] * h
            if self.w[i] != 0:
                self.q[i] = self.q[i].integrate(h * self.w[i])

    def _restitution(mut self):
        for k in range(len(self.contacts)):
            var ct = self.contacts[k]
            if ct.restitution == 0:
                continue
            var n = ct.normal
            for _ in range(rebound_passes(ct.count)):
                for p in range(ct.first, ct.first + ct.count):
                    var sp = self.points[p]
                    if sp.rel_vel > -self.restitution_threshold or sp.max_normal_impulse == 0:
                        continue
                    var va = self._vel(ct.a)
                    var vb = self._vel(ct.b)
                    var dv = (vb[0] + cross_sv(vb[1], sp.rb)) - (va[0] + cross_sv(va[1], sp.ra))
                    var vn = dot2(dv, n)
                    var imp = -sp.normal_mass * (vn + ct.restitution * sp.rel_vel)
                    var new_imp = max(sp.normal_impulse + imp, Real(0))
                    imp = new_imp - sp.normal_impulse
                    sp.normal_impulse = new_imp
                    self._apply(ct.a, ct.b, sp.ra, sp.rb, n * imp)
                    self.points[p] = sp

    def _energies(self) -> List[Float64]:
        var e = List[Float64](length=len(self.alive), fill=0)
        for i in range(len(self.alive)):
            if self.alive[i] and self.awake[i] and self.motion[i] == Motion.dynamic:
                e[i] = kinetic[2](self.mass[i], self.inertia[i], self.q0[i], self.v[i], self.w[i])
        return e^

    def _limit_gain(mut self, given: List[Float64], pushed: List[Bool]):
        """`World._limit_gain`."""
        var tol = Float64(self.lin_sleep_tol) * Float64(self.lin_sleep_tol)
        var n = len(self.alive)
        var now = self._energies()
        var bodies = List[Int](capacity=n)
        var some = False
        for i in range(n):
            if not self.alive[i] or not self.awake[i] or self.motion[i] != Motion.dynamic:
                continue
            bodies.append(i)
            some = some or (now[i] > 0.5 * Float64(self.mass[i]) * tol and now[i] > given[i])
        if not some:
            return
        var parent = List[Int](length=n, fill=0)
        for i in range(n):
            parent[i] = i
        var fixed = List[Bool](length=n, fill=False)
        var driven = List[Bool](length=n, fill=False)
        var touched = List[Bool](length=n, fill=False)
        for k in range(len(self.contacts)):
            var ct = self.contacts[k]
            var hit = pushed[k]
            for p in range(ct.first, ct.first + ct.count):
                hit = hit or self.points[p].max_normal_impulse > 0
            if not hit:
                continue
            var da = ct.a >= 0 and self.motion[ct.a] == Motion.dynamic
            var db = ct.b >= 0 and self.motion[ct.b] == Motion.dynamic
            var i = ct.a if da else ct.b
            touched[i] = True
            if da and db:
                var ra = root(parent, ct.a)
                var rb = root(parent, ct.b)
                if ra != rb:
                    parent[max(ra, rb)] = min(ra, rb)
            else:
                fixed[i] = True
                var o = ct.b if da else ct.a
                if o >= 0 and self.motion[o] == Motion.kinematic and not (dot2(self.v[o], self.v[o]) == 0 and self.w[o] == 0):
                    driven[i] = True
        for k in range(len(bodies)):
            driven[bodies[k]] = driven[bodies[k]] or self.torque[bodies[k]] != 0
        shrink_gain[2](bodies, given, parent, touched, fixed, driven, tol, self.mass, self.inertia, self.q0, self.v, self.w)

    def _find(mut self, i: Int) -> Int:
        var r = i
        while self.uf[r] != r:
            r = self.uf[r]
        var k = i
        while self.uf[k] != r:
            var nxt = self.uf[k]
            self.uf[k] = r
            k = nxt
        return r

    def _finalize(mut self, dt: Real):
        var n = len(self.alive)
        # NaN guard: put the body back where the step started, at rest
        for i in range(n):
            if not self.alive[i] or not self.awake[i]:
                continue
            var ok = isfinite(self.c[i][0]) and isfinite(self.c[i][1]) and isfinite(self.v[i][0]) and isfinite(self.v[i][1])
            ok = ok and isfinite(self.w[i]) and isfinite(self.q[i].c) and isfinite(self.q[i].s)
            if not ok:
                self.c[i] = self.c0[i]
                self.q[i] = self.q0[i]
                self.v[i] = Vec2(0, 0)
                self.w[i] = 0
                self.counters.incr(NAN_QUARANTINED)
        for i in range(n):
            self.force[i] = Vec2(0, 0)
            self.torque[i] = 0
            if self.drop_ticks[i] > 0:
                self.drop_ticks[i] -= 1
            self.uf[i] = i
        # sleep timers
        for i in range(n):
            if not self.alive[i] or not self.awake[i] or self.motion[i] == Motion.static:
                continue
            var fast = dot2(self.v[i], self.v[i]) > self.lin_sleep_tol * self.lin_sleep_tol
            fast = fast or abs(self.w[i]) > self.ang_sleep_tol
            if fast or not self.can_sleep[i] or self.motion[i] == Motion.kinematic:
                self.sleep_time[i] = 0
            else:
                self.sleep_time[i] += dt
        # islands over dynamic pairs that touch, pushing or not (as
        # `dim_world.World`: the gap that wakes a sleeper is LINEAR_SLOP); a
        # moving kinematic body keeps what touches it awake
        for k in range(len(self.contacts)):
            var ct = self.contacts[k]
            if ct.a < 0 or ct.b < 0:
                continue
            var touching = False
            for p in range(ct.first, ct.first + ct.count):
                ref sp = self.points[p]
                if sp.normal_impulse > 0 or sp.adjusted_sep + dot2(sp.rb - sp.ra, ct.normal) < 2 * LINEAR_SLOP:
                    touching = True
                    break
            if not touching:
                continue
            var da = self.motion[ct.a] == Motion.dynamic
            var db = self.motion[ct.b] == Motion.dynamic
            if da and db:
                var ra = self._find(ct.a)
                var rb = self._find(ct.b)
                if ra != rb:
                    self.uf[max(ra, rb)] = min(ra, rb)
            elif da and self.motion[ct.b] == Motion.kinematic and self.sleep_time[ct.b] == 0:
                self.sleep_time[ct.a] = 0
            elif db and self.motion[ct.a] == Motion.kinematic and self.sleep_time[ct.a] == 0:
                self.sleep_time[ct.b] = 0
        # an island sleeps when every body in it has been slow long enough
        var min_sleep = List[Real](length=n, fill=Real.max)
        for i in range(n):
            if self.alive[i] and self.awake[i] and self.motion[i] == Motion.dynamic:
                var r = self._find(i)
                min_sleep[r] = min(min_sleep[r], self.sleep_time[i])
        for i in range(n):
            if self.alive[i] and self.awake[i] and self.motion[i] == Motion.dynamic:
                var r = self._find(i)
                if min_sleep[r] >= self.time_to_sleep:
                    self.awake[i] = False
                    self.island[i] = (self.step_count << 32) + r
                    self.v[i] = Vec2(0, 0)
                    self.w[i] = 0
            elif self.alive[i] and self.motion[i] == Motion.kinematic and self.sleep_time[i] > self.time_to_sleep:
                pass
        for i in range(n):
            if self.alive[i]:
                self._refresh_shape(i)

    # ------------------------------------------------------------------
    # diagnostics

    def awake_count(self) -> Int:
        var k = 0
        for i in range(len(self.alive)):
            if self.alive[i] and self.awake[i] and self.motion[i] == Motion.dynamic:
                k += 1
        return k

    def contact_count(self) -> Int:
        return len(self.contacts)

    def hash(self) -> UInt64:
        """FNV-1a over every live body's centre, rotation and velocities
        (float32 bits): the native vs wasm64 determinism check."""
        var h: UInt64 = 0xCBF29CE484222325
        for i in range(len(self.alive)):
            if not self.alive[i]:
                continue
            for x in [self.c[i][0], self.c[i][1], self.q[i].c, self.q[i].s, self.v[i][0], self.v[i][1], self.w[i]]:
                var bits = UInt64(bitcast[DType.uint32, 1](Float32(x)))
                for _ in range(4):
                    h = (h ^ (bits & 0xFF)) * 0x100000001B3
                    bits >>= 8
        return h
