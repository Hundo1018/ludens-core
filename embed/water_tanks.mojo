"""3-D water in an `EmbedWorld` (ROADMAP 17.97): `physics.flip_water` tanks that push the world's bodies and are pushed.

A tank is a box of cells at a place in the world. Its water never leaves the box, whose sides are no colliders: what a body
is to be stopped by has to be a body. The water of a tank has the y part of the world's gravity.

The water steps before the bodies do. It is given the bodies where they are, with the speeds that brought them there, solves
for its pressure and for their speeds at once, and hands every awake dynamic body what the pressure gave it; gravity and
contacts stay with the bodies' own solver. A static, kinematic or sleeping body is solid to the water and is not pushed.
A sleeping one wakes when the push on it is no longer what it was when it fell asleep.

Limits: a solid thinner than a cell does not hold the water back; ropes, cloths, soft bodies and sensors do not touch it; a
character's capsule moves the water and is not moved by it.
"""

from std.math import ceil, isfinite
from std.sys import size_of

from geometry.vec import Real, Vec3, length
from collision.broadphase import BroadPhase
from collision.collider_set import ColliderSet, Pose3, ShapeKind
from collision.world_query import point_distance
from physics.body_set import BodyId
from physics.flip_water import FlipWater, FluidBody, FluidSolids
from physics.mass_props import hull_mass
from physics.rigid6 import InvInertiaW, QuatBody6
from physics.serialize import BinReader, BinWriter
from physics.solver6 import ContactScene6
from embed.world_error import WorldError

comptime MAX_TANK_CELLS = 1 << 21
comptime TANK_WAKE: Real = 0.5  # m/s^2: a change of the push on a sleeping body, over its mass, that wakes it
comptime _FINE = 24
comptime _SETTLE = 30  # ticks
comptime _MAX_SUBSTEPS = 4
comptime _PI: Real = 3.14159265358979


struct WaterFill(ImplicitlyCopyable, Movable):
    """Water that a tank starts with: the cells from `lo` up to, not with, `hi`."""

    var x0: Int
    var y0: Int
    var z0: Int
    var x1: Int
    var y1: Int
    var z1: Int

    def __init__(out self, x0: Int, y0: Int, z0: Int, x1: Int, y1: Int, z1: Int):
        self.x0 = x0
        self.y0 = y0
        self.z0 = z0
        self.x1 = x1
        self.y1 = y1
        self.z1 = z1

    def cells(self) -> Int:
        return (self.x1 - self.x0) * (self.y1 - self.y0) * (self.z1 - self.z0)

    def meets(self, o: Self) -> Bool:
        return (
            self.x0 < o.x1 and o.x0 < self.x1 and self.y0 < o.y1 and o.y0 < self.y1 and self.z0 < o.z1 and o.z0 < self.z1
        )


struct TankSpec(Copyable, Movable):
    """A tank as it is made."""

    var lo: Vec3  # its lowest corner in the world
    var nx: Int
    var ny: Int
    var nz: Int
    var cell: Real  # m
    var density: Real  # kg / m^3
    var fills: List[WaterFill]

    def __init__(out self, lo: Vec3, nx: Int, ny: Int, nz: Int, cell: Real, var fills: List[WaterFill], density: Real = 1000):
        self.lo = Vec3(lo[0], lo[1], lo[2], 0)
        self.nx = nx
        self.ny = ny
        self.nz = nz
        self.cell = cell
        self.density = density
        self.fills = fills^

    def check(self) raises WorldError:
        for v in [self.lo[0], self.lo[1], self.lo[2]]:
            if not isfinite(v):
                raise Error("water tank: its corner must be finite")
        for n in [self.nx, self.ny, self.nz]:
            if n < 2 or n > MAX_TANK_CELLS:
                raise Error("water tank: need 2 or more cells per axis")
        if self.nx * self.ny > MAX_TANK_CELLS or self.nx * self.ny * self.nz > MAX_TANK_CELLS:
            raise Error("water tank: more than " + String(MAX_TANK_CELLS) + " cells")
        if not (self.cell > 0) or not isfinite(self.cell):
            raise Error("water tank: the cell size must be finite and > 0")
        if not (self.density > 0) or not isfinite(self.density):
            raise Error("water tank: the density must be finite and > 0")
        for k in range(len(self.fills)):
            ref f = self.fills[k]
            if (
                f.x0 < 0 or f.y0 < 0 or f.z0 < 0 or f.x1 > self.nx or f.y1 > self.ny or f.z1 > self.nz
                or f.x0 >= f.x1 or f.y0 >= f.y1 or f.z0 >= f.z1
            ):
                raise Error("water tank: a filled box is empty or not in the tank")
            for j in range(k):
                if f.meets(self.fills[j]):
                    raise Error("water tank: two filled boxes overlap")


@fieldwise_init
struct _Rest(ImplicitlyCopyable, Movable):
    """The push on a body, per second, as it was `_SETTLE` ticks after it fell asleep. The water gets there by itself: until
    then it was solved together with the body, and now it meets a solid."""

    var id: BodyId
    var force: Vec3
    var torque: Vec3
    var age: Int


struct _SceneSolids[BP: BroadPhase, origin: Origin[mut=False]](FluidSolids):
    """Bodies of the scene in the tank's frame."""

    var scene: Pointer[ContactScene6[QuatBody6, Self.BP], Self.origin]
    var corner: Vec3
    var body: List[Int]
    var low: List[Vec3]
    var high: List[Vec3]
    var vol: List[Real]

    def __init__(out self, ref [Self.origin] scene: ContactScene6[QuatBody6, Self.BP], corner: Vec3):
        self.scene = Pointer(to=scene)
        self.corner = corner
        self.body = List[Int]()
        self.low = List[Vec3]()
        self.high = List[Vec3]()
        self.vol = List[Real]()

    def lo(self, k: Int) -> Vec3:
        return self.low[k]

    def hi(self, k: Int) -> Vec3:
        return self.high[k]

    def probe(self, k: Int, p: Vec3) -> Tuple[Real, Vec3]:
        var q = self.scene[].closest_point(self.body[k], p + self.corner)
        return (q.dist, q.normal)

    def volume(self, k: Int) -> Real:
        return self.vol[k]

    def widths(self, k: Int) -> Vec3:
        ref cs = self.scene[].colliders
        var i = self.body[k]
        var h = cs.half[i]
        if cs.shape[i] == ShapeKind.sphere:
            return Vec3(2 * h[0], 2 * h[0], 2 * h[0], 0)
        if cs.shape[i] == ShapeKind.capsule:
            return Vec3(2 * h[0], 2 * h[0], 2 * (h[0] + h[1]), 0)
        return h * 2


def _shape_volume(kind: ShapeKind, h: Vec3, verts: List[Real]) -> Real:
    """0 for a shape that is not solid all through."""
    if kind == ShapeKind.box:
        return 8 * h[0] * h[1] * h[2]
    if kind == ShapeKind.sphere:
        return Real(4.0 / 3.0) * _PI * h[0] * h[0] * h[0]
    if kind == ShapeKind.capsule:
        return _PI * h[0] * h[0] * (2 * h[1] + Real(4.0 / 3.0) * h[0])
    if kind == ShapeKind.ellipsoid:
        return Real(4.0 / 3.0) * _PI * h[0] * h[1] * h[2]
    if kind == ShapeKind.hull:
        return hull_mass(verts, 1)[0]
    return 0


def _union_volume(cs: ColliderSet, i: Int) -> Real:
    """Volume of a compound whose children may overlap, counted in its own frame on `_FINE`^3 cells of the box around it."""
    var pose = Pose3(Vec3(0, 0, 0, 0), [Vec3(1, 0, 0, 0), Vec3(0, 1, 0, 0), Vec3(0, 0, 1, 0)])
    var h = cs.half[i] * (Real(1) / _FINE)
    var size = min(h[0], min(h[1], h[2])) * 2
    var sum = Real(0)
    for z in range(_FINE):
        for y in range(_FINE):
            for x in range(_FINE):
                var p = Vec3(Real(2 * x + 1 - _FINE) * h[0], Real(2 * y + 1 - _FINE) * h[1], Real(2 * z + 1 - _FINE) * h[2], 0)
                sum += min(max(0.5 - point_distance(cs, i, pose, p).dist / size, Real(0)), Real(1))
    return sum * 8 * h[0] * h[1] * h[2]


struct WorldTank(Copyable, Movable):
    var spec: TankSpec
    var water: FlipWater[3]
    var rest: List[_Rest]  # sleeping bodies it touches, by slot
    var alive: Bool
    # not state: volumes of hulls (>= 0) and compounds (-1 - row) by row of the collider set, for as long as the set has the same shapes
    var _vol: Dict[Int, Real]
    var _epoch: Int

    def __init__(out self, var spec: TankSpec) raises WorldError:
        spec.check()
        self.water = FlipWater[3](spec.nx, spec.ny, spec.nz, spec.cell, density=spec.density)
        self.rest = List[_Rest]()
        self.alive = True
        self._vol = Dict[Int, Real]()
        self._epoch = -1
        var c = spec.cell
        var more = Real(0.1) * c  # the number of particles must not hang on how a corner rounds
        for f in spec.fills:
            self.water.fill_box(
                Real(f.x0) * c, Real(f.y0) * c, Real(f.z0) * c, Real(f.x1) * c + more, Real(f.y1) * c + more, Real(f.z1) * c + more
            )
        self.spec = spec^

    @staticmethod
    def gone() raises WorldError -> Self:
        """The place of a tank that was removed: numbers of tanks are not used again."""
        var out = Self(TankSpec(Vec3(0, 0, 0, 0), 2, 2, 2, 1, List[WaterFill]()))
        out.alive = False
        return out^

    def bytes(self) -> Int:
        """Memory it takes, for the budget of an undo log."""
        ref f = self.water
        var numbers = 6 * f.count() + len(f.u) + len(f.v) + len(f.w) + len(f.p)
        return (
            size_of[Self]() + numbers * size_of[Real]() + len(f.mark) * size_of[Int]() + len(self.rest) * size_of[_Rest]()
            + len(self.spec.fills) * size_of[WaterFill]()
        )

    def shift(mut self, d: Vec3):
        """The world's origin moved by `d`. The water is kept in the tank's own frame."""
        self.spec.lo = self.spec.lo - d

    def points(self) -> List[Vec3]:
        """Where its particles are in the world."""
        var out = List[Vec3](capacity=self.water.count())
        for q in range(self.water.count()):
            out.append(self.spec.lo + Vec3(self.water.px[q], self.water.py[q], self.water.pz[q], 0))
        return out^

    def _volume[BP: BroadPhase](mut self, sc: ContactScene6[QuatBody6, BP], i: Int) raises WorldError -> Real:
        ref cs = sc.colliders
        var kind = cs.shape[i]
        var compound = kind == ShapeKind.compound
        if not compound and kind != ShapeKind.hull:
            return _shape_volume(kind, cs.half[i], List[Real]())
        if self._epoch != cs.epoch:
            self._vol.clear()
            self._epoch = cs.epoch
        var row = -1 - cs.mesh_id[i] if compound else cs.hull_id[i]
        if row in self._vol:
            return self._vol[row]
        var out: Real
        if not compound:
            out = _shape_volume(kind, cs.half[i], cs.hulls[row].v)
        elif cs.comp_n[cs.mesh_id[i]] == 1:
            # `EmbedWorld.add_hull` makes one of these
            var kid = cs.kid_desc[cs.comp_first[cs.mesh_id[i]]]
            if kid.kind == ShapeKind.hull:
                out = _shape_volume(kid.kind, kid.half, cs.hulls[kid.hid].v)
            else:
                out = _shape_volume(kid.kind, kid.half, List[Real]())
        else:
            out = _union_volume(cs, i)
        self._vol[row] = out
        return out

    def step[BP: BroadPhase](mut self, mut sc: ContactScene6[QuatBody6, BP], dt: Real, gravity: Vec3) raises WorldError:
        """One tick, before the scene's."""
        if self.water.count() == 0:
            return
        var corner = self.spec.lo
        var top = Vec3(Real(self.spec.nx), Real(self.spec.ny), Real(self.spec.nz), 0) * self.spec.cell
        self.water.gravity = -gravity[1]
        var solids = _SceneSolids(sc, corner)
        var bodies = List[FluidBody]()
        var fastest = Real(0)
        for i in range(len(sc.bset)):
            if sc.bset.is_removed(i) or sc.colliders.is_sensor(i):
                continue
            var box = sc.colliders.fat_aabb(i, sc.bset.pose3(i), Vec3(0, 0, 0, 0), 0)
            var lo = box.min - corner
            var hi = box.max - corner
            # written so that a place that is not a number is not in the tank
            if not (lo[0] < top[0] and lo[1] < top[1] and lo[2] < top[2] and hi[0] > 0 and hi[1] > 0 and hi[2] > 0):
                continue
            ref b = sc.bset.bodies[i]
            var body = FluidBody(b.position() - corner)
            if not sc.bset.inactive(i):
                body.vel = b.linear_velocity()
                body.omega = b.omega_world()
                fastest = max(fastest, length(body.vel))
            if not sc.bset.impulse_inert(i):
                var iw = InvInertiaW.of(b.rotation(), b.get_inertia())
                body.inv_mass = b.inv_mass()
                body.ix = iw.r0
                body.iy = iw.r1
                body.iz = iw.r2
                body.fall = sc.bset.gravity_for(i, gravity) - Vec3(0, gravity[1], 0, 0)
            solids.body.append(i)
            solids.low.append(lo)
            solids.high.append(hi)
            solids.vol.append(self._volume(sc, i) if sc.bset.is_dynamic(i) else Real(0))
            bodies.append(body)
        var h = min(self.water.max_dt(2), 2 * self.spec.cell / fastest if fastest > 0 else Real(1e30))
        var steps = min(max(Int(ceil(dt / h)) if h > dt / _MAX_SUBSTEPS else _MAX_SUBSTEPS, 1), _MAX_SUBSTEPS)
        for _ in range(steps):
            self.water.step_with(solids, bodies, dt / Real(steps))
        var slots = solids.body.copy()
        var across = List[Real](capacity=len(slots))
        for k in range(len(slots)):
            across.append(length(solids.high[k] - solids.low[k]))
        var rest = List[_Rest]()
        for k in range(len(slots)):
            var i = slots[k]
            if not sc.bset.is_dynamic(i):
                continue
            ref w = bodies[k]
            # also for one that sleeps: something may wake it later in this tick
            sc.bset.set_push(i, w.impulse / dt, w.spin / dt)
            if not sc.bset.sleeping[i]:
                continue
            var now = _Rest(sc.bset.id_of(i), w.impulse / dt, w.spin / dt, 0)
            for r in self.rest:
                if r.id == now.id:
                    now.age = min(r.age + 1, _SETTLE)
                    if now.age == _SETTLE:
                        now = _Rest(r.id, r.force, r.torque, _SETTLE)
            ref b = sc.bset.bodies[i]
            var turned = InvInertiaW.of(b.rotation(), b.get_inertia()).apply(w.spin / dt - now.torque)
            if length(w.impulse / dt - now.force) * b.inv_mass() > TANK_WAKE or length(turned) * across[k] > 4 * TANK_WAKE:
                sc.wake(now.id)
            else:
                rest.append(now)
        self.rest = rest^

    def write(self, mut w: BinWriter):
        w.wi(Int(self.alive))
        if not self.alive:
            return
        w.wv(self.spec.lo)
        w.wi(self.spec.nx)
        w.wi(self.spec.ny)
        w.wi(self.spec.nz)
        w.wf(self.spec.cell)
        w.wf(self.spec.density)
        w.wi(len(self.spec.fills))
        for f in self.spec.fills:
            for v in [f.x0, f.y0, f.z0, f.x1, f.y1, f.z1]:
                w.wi(v)
        w.wi(len(self.rest))
        for r in self.rest:
            w.wi(r.id.slot)
            w.wi(Int(r.id.gen))
            w.wv(r.force)
            w.wv(r.torque)
            w.wi(r.age)
        ref f = self.water
        w.wi(f.count())
        for q in range(f.count()):
            w.wf(f.px[q])
            w.wf(f.py[q])
            w.wf(f.pz[q])
            w.wf(f.pu[q])
            w.wf(f.pv[q])
            w.wf(f.pw[q])
        for v in f.u:
            w.wf(v)
        for v in f.v:
            w.wf(v)
        for v in f.w:
            w.wf(v)
        for v in f.p:
            w.wf(v)

    @staticmethod
    def read[BP: BroadPhase](sc: ContactScene6[QuatBody6, BP], mut r: BinReader) raises WorldError -> Self:
        var live = r.ri()
        if live == 0:
            return Self.gone()
        if live != 1:
            raise Error("load: bad water tank")
        var lo = r.rv()
        var nx = r.ri()
        var ny = r.ri()
        var nz = r.ri()
        var cell = r.rf()
        var density = r.rf()
        var nf = r.ri()
        if nf < 0 or nf > len(r.d) - r.at:
            raise Error("load: bad water tank")
        var fills = List[WaterFill](capacity=nf)
        for _ in range(nf):
            var x0 = r.ri()
            var y0 = r.ri()
            var z0 = r.ri()
            var x1 = r.ri()
            var y1 = r.ri()
            fills.append(WaterFill(x0, y0, z0, x1, y1, r.ri()))
        var spec = TankSpec(lo, nx, ny, nz, cell, fills^, density)
        spec.check()
        if nx * ny * nz > len(r.d) - r.at:
            raise Error("load: bad water tank size")
        var out = Self(spec^)
        var ns = r.ri()
        if ns < 0 or ns > len(sc.bset):
            raise Error("load: bad water tank bodies")
        for _ in range(ns):
            var slot = r.ri()
            var gen = r.ri()
            if slot < 0 or slot >= len(sc.bset) or gen < 0 or gen > Int(UInt32.max):
                raise Error("load: bad water tank body")
            var force = r.rv()
            var torque = r.rv()
            var age = r.ri()
            if age < 0 or age > _SETTLE:
                raise Error("load: bad water tank body")
            out.rest.append(_Rest(BodyId(slot, UInt32(gen)), force, torque, age))
        ref f = out.water
        if r.ri() != f.count():
            raise Error("load: bad water tank particles")
        for q in range(f.count()):
            f.px[q] = _inside(r.rf(), nx, cell)
            f.py[q] = _inside(r.rf(), ny, cell)
            f.pz[q] = _inside(r.rf(), nz, cell)
            f.pu[q] = r.rf()
            f.pv[q] = r.rf()
            f.pw[q] = r.rf()
        for q in range(len(f.u)):
            f.u[q] = r.rf()
        for q in range(len(f.v)):
            f.v[q] = r.rf()
        for q in range(len(f.w)):
            f.w[q] = r.rf()
        for q in range(len(f.p)):
            f.p[q] = r.rf()
        return out^


def _inside(x: Real, n: Int, cell: Real) raises WorldError -> Real:
    if not (x >= 0 and x <= Real(n) * cell):
        raise Error("load: a water particle is not in its tank")
    return x
