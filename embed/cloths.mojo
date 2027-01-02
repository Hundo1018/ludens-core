"""Cloth in an `EmbedWorld` (ROADMAP 17.97): `physics.cloth.MeshCloth` held by the world, with its fixed vertices named by body handles.

The mesh as it is given is the shape in which nothing pulls. A pinned vertex stays where it was made, in the world or on a
body, and takes no force to the body: hang loads from ropes and joints. Vertices push dynamic bodies when the cloth is
made to (`ClothSpec.pushes`). Cloths do not touch each other or ropes.

A vertex whose body is gone is let go and has its own mass again; a body that takes the slot later is not taken for it.
"""

from std.math import isfinite
from std.sys import size_of

from embed.entities import LevelMap
from geometry.quat import Quat
from geometry.vec import Real, Vec3, cross, dot, length
from collision.broadphase import BroadPhase
from collision.world_query import QueryIndex
from physics.body_set import BodyId
from physics.cloth import MeshCloth
from physics.rigid6 import QuatBody6
from physics.serialize import BinReader, BinWriter
from physics.solver6 import ContactScene6
from embed.world_error import WorldError

comptime MAX_CLOTH_VERTICES = 65536
comptime CLOTH_WAKE_SPEED: Real = 0.05  # m/s that a cloth has to give a sleeping body in one tick to wake it


struct ClothSpec(ImplicitlyCopyable, Movable):
    """What a cloth is made of."""

    var density: Real  # kg / m^2
    var thickness: Real  # how far vertices stay from colliders
    var friction: Real
    var stretch: Real  # compliance along the edges, 0 = does not stretch
    var bend: Real  # compliance across them
    var max_stretch: Real  # edge length over its length at rest that is never passed, 0 = no cap
    var break_force: Real  # N along an edge that tears it, 0 = never
    var self_radius: Real  # how far vertices stay from the cloth's own triangles, 0 = goes through itself
    var drag: Real  # of the air
    var wind: Vec3
    var pushes: Bool  # do its vertices push dynamic bodies?

    def __init__(
        out self, density: Real, thickness: Real = 0.01, friction: Real = 0.3, stretch: Real = 0, bend: Real = 1e-3,
        max_stretch: Real = 0, break_force: Real = 0, self_radius: Real = 0, drag: Real = 0,
        wind: Vec3 = Vec3(0, 0, 0, 0), pushes: Bool = False,
    ):
        self.density = density
        self.thickness = thickness
        self.friction = friction
        self.stretch = stretch
        self.bend = bend
        self.max_stretch = max_stretch
        self.break_force = break_force
        self.self_radius = self_radius
        self.drag = drag
        self.wind = Vec3(wind[0], wind[1], wind[2], 0)
        self.pushes = pushes

    def numbers(self) -> List[Real]:
        return [
            self.density, self.thickness, self.friction, self.stretch, self.bend, self.max_stretch, self.break_force,
            self.self_radius, self.drag,
        ]

    @staticmethod
    def of(n: List[Real], wind: Vec3, pushes: Bool) -> Self:
        """From what `numbers` gives."""
        return Self(n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7], n[8], wind, pushes)

    def check(self) raises WorldError:
        if not (self.density > 0) or not isfinite(self.density):
            raise Error("cloth: the density must be finite and > 0")
        if not (self.thickness > 0):
            raise Error("cloth: the thickness must be > 0")
        for v in self.numbers():
            if not (v >= 0) or not isfinite(v):
                raise Error("cloth: its numbers must be finite and >= 0")
        if self.max_stretch != 0 and self.max_stretch < 1:
            raise Error("cloth: the stretch cap must be 0 or >= 1")
        if not _finite(self.wind):
            raise Error("cloth: the wind must be finite")


@fieldwise_init
struct ClothPin(ImplicitlyCopyable, Movable):
    """A vertex that is held, by a body or by the world."""

    var vertex: Int
    var id: BodyId  # slot -1: the world
    var at: Vec3  # in the body's frame, or in the world
    var placed: Bool  # `at` is given; else a new cloth puts there where the vertex is made

    @staticmethod
    def point(vertex: Int) -> Self:
        return Self(vertex, BodyId(-1, 0), Vec3(0, 0, 0, 0), False)

    @staticmethod
    def on(vertex: Int, id: BodyId) -> Self:
        return Self(vertex, id, Vec3(0, 0, 0, 0), False)

    def on_body(self) -> Bool:
        return self.id.slot >= 0


@fieldwise_init
struct ClothFrame(ImplicitlyCopyable, Movable):
    """Where a body is, or a mesh."""

    var pos: Vec3
    var rot: Quat

    def act(self, p: Vec3) -> Vec3:
        return self.pos + self.rot.rotate(p)

    def to_local(self, p: Vec3) -> Vec3:
        return self.rot.conjugate().rotate(p - self.pos)

    def same(self, o: Self) -> Bool:
        ref a = self.rot
        ref b = o.rot
        return self.pos == o.pos and a.x == b.x and a.y == b.y and a.z == b.z and a.w == b.w


def _finite(v: Vec3) -> Bool:
    return isfinite(v[0]) and isfinite(v[1]) and isfinite(v[2])


def cloth_mesh_error(values: List[Real], tris: List[Int]) -> String:
    """Why no cloth can be made of a mesh (x, y, z per vertex), or nothing."""
    var verts = List[Vec3](capacity=len(values) // 3)
    for i in range(len(values) // 3):
        verts.append(Vec3(values[3 * i], values[3 * i + 1], values[3 * i + 2], 0))
    try:
        _ = _mesh(verts, tris, ClothSpec(1))
    except e:
        return String(e)
    return ""


def _mesh(verts: List[Vec3], tris: List[Int], spec: ClothSpec) raises WorldError -> MeshCloth:
    """Nothing held yet. Every vertex must have mass: one without would hang in the air for ever."""
    spec.check()
    if len(verts) < 3 or len(verts) > MAX_CLOTH_VERTICES:
        raise Error("cloth: need 3 to " + String(MAX_CLOTH_VERTICES) + " vertices")
    var flat = List[Real](capacity=3 * len(verts))
    for v in verts:
        if not _finite(v):
            raise Error("cloth: vertices must be finite")
        flat.append(v[0])
        flat.append(v[1])
        flat.append(v[2])
    var out = MeshCloth(flat, tris, spec.density, spec.stretch, spec.bend)
    for w in out.w:
        if not (w > 0) or not isfinite(w):
            raise Error("cloth: a vertex is in no triangle with an area")
    out.thickness = spec.thickness
    out.friction = spec.friction
    out.set_max_stretch(spec.max_stretch)
    out.set_self_collision(spec.self_radius)
    if spec.break_force > 0:
        out.break_force = spec.break_force
    out.drag = spec.drag
    out.wind = spec.wind
    return out^


struct WorldCloth(Copyable, Movable):
    var spec: ClothSpec
    var rest: List[Vec3]  # the vertices as they were given; read for the distances between them, so `shift` leaves them
    var asset: UInt64  # the mesh it was made from, 0 for none
    var mesh: ClothFrame  # where that mesh was put
    var pins: List[ClothPin]
    var made: List[ClothFrame]  # by pin: its body's pose when the cloth was made
    var last: List[ClothFrame]  # by pin: its body's pose after the latest step
    var cloth: MeshCloth
    var free: List[Real]  # inverse mass of each vertex when nothing holds it
    var edge: Real  # mean edge length
    var alive: Bool

    def __init__[BP: BroadPhase](
        out self, sc: ContactScene6[QuatBody6, BP], verts: List[Vec3], tris: List[Int], pins: List[ClothPin], spec: ClothSpec
    ) raises WorldError:
        """Raises for a bad mesh, spec or pin."""
        self = Self(_mesh(verts, tris, spec), verts, spec)
        for p in pins:
            if p.vertex < 0 or p.vertex >= len(verts):
                raise Error("cloth: a pin names a vertex that is not there")
            for o in self.pins:
                if o.vertex == p.vertex:
                    raise Error("cloth: a vertex is pinned twice")
            if p.on_body() and not sc.bset.is_valid(p.id):
                raise WorldError(.stale, "cloth: stale or unknown body handle")
            if not _finite(p.at):
                raise Error("cloth: a pin must be at a finite place")
            var pin = p
            if not p.placed:
                pin.at = self.rest[p.vertex]
                if p.on_body():
                    pin.at = sc.bset.bodies[p.id.index()].to_local(pin.at)
            elif p.on_body():
                self.cloth.x[p.vertex] = sc.bset.bodies[p.id.index()].act(p.at)
            else:
                self.cloth.x[p.vertex] = p.at
            pin.at[3] = 0
            self.pins.append(pin)
        self._start(sc)

    def __init__(out self, var cloth: MeshCloth, verts: List[Vec3], spec: ClothSpec):
        """Nothing held."""
        self.spec = spec
        self.rest = List[Vec3](capacity=len(verts))
        self.asset = 0
        self.mesh = _nowhere()
        self.pins = List[ClothPin]()
        self.made = List[ClothFrame]()
        self.last = List[ClothFrame]()
        self.free = cloth.w.copy()
        self.edge = 0
        self.alive = True
        for v in verts:
            self.rest.append(Vec3(v[0], v[1], v[2], 0))
        for r in cloth.rest:
            self.edge += r / Real(len(cloth.rest))
        self.cloth = cloth^

    @staticmethod
    def gone() raises WorldError -> Self:
        """The place of a cloth that was removed: numbers of cloths are not used again."""
        var v: List[Vec3] = [Vec3(0, 0, 0, 0), Vec3(1, 0, 0, 0), Vec3(0, 0, 1, 0)]
        var spec = ClothSpec(1)
        var out = Self(_mesh(v.copy(), [0, 1, 2], spec), v.copy(), spec)
        out.alive = False
        return out^

    def _start[BP: BroadPhase](mut self, sc: ContactScene6[QuatBody6, BP]):
        """Hold the pinned vertices, from where their bodies are now."""
        self._hold()
        self._mark(sc)
        self.made = self.last.copy()

    def _hold(mut self):
        """Tell the mesh which vertices are held."""
        self.cloth.w = self.free.copy()
        self.cloth.att_vert.clear()
        self.cloth.att_body.clear()
        self.cloth.att_local.clear()
        for p in self.pins:
            self.cloth.w[p.vertex] = 0
            if p.on_body():
                self.cloth.att_vert.append(p.vertex)
                self.cloth.att_body.append(p.id.index())
                self.cloth.att_local.append(p.at)

    def _mark[BP: BroadPhase](mut self, sc: ContactScene6[QuatBody6, BP]):
        self.last.clear()
        for p in self.pins:
            if p.on_body():
                ref b = sc.bset.bodies[p.id.index()]
                self.last.append(ClothFrame(b.pos, b.q))
            else:
                self.last.append(_nowhere())

    def is_torn(self) -> Bool:
        return self.cloth.torn_count() > 0

    def settle[BP: BroadPhase](mut self, sc: ContactScene6[QuatBody6, BP]):
        """Let go of bodies that are gone."""
        var pins = List[ClothPin]()
        var made = List[ClothFrame]()
        var last = List[ClothFrame]()
        for k in range(len(self.pins)):
            if not self.pins[k].on_body() or sc.bset.is_valid(self.pins[k].id):
                pins.append(self.pins[k])
                made.append(self.made[k])
                last.append(self.last[k])
        if len(pins) == len(self.pins):
            return
        self.pins = pins^
        self.made = made^
        self.last = last^
        self._hold()

    def release(mut self, vertex: Int) raises WorldError:
        for k in range(len(self.pins)):
            if self.pins[k].vertex == vertex:
                _ = self.pins.pop(k)
                _ = self.made.pop(k)
                _ = self.last.pop(k)
                self._hold()
                return
        raise Error("release_cloth: nothing holds that vertex")

    def set_wind(mut self, wind: Vec3) raises WorldError:
        if not _finite(wind):
            raise Error("cloth: the wind must be finite")
        self.spec.wind = Vec3(wind[0], wind[1], wind[2], 0)
        self.cloth.wind = self.spec.wind

    def fit[BP: BroadPhase](mut self, sc: ContactScene6[QuatBody6, BP], dt: Real):
        """Take the cloth along when a body that holds it is somewhere its speed cannot have brought it: it was
        teleported. Each vertex goes by the mean of what the pins went by, the nearer ones in the rest shape counting
        more, so a cloth on one body keeps its shape."""
        var far = False
        for p in self.pins:
            if p.on_body():
                ref b = sc.bset.bodies[p.id.index()]
                var q = b.act(p.at)
                var speed = length(b.vel + cross(b.omega, q - b.pos))
                far = far or length(q - self.cloth.x[p.vertex]) > self.edge + 2 * speed * dt
        if not far:
            return
        for i in range(len(self.cloth.x)):
            var x = self.cloth.x[i]
            var by = Vec3(0, 0, 0, 0)
            var sum = Real(0)
            for k in range(len(self.pins)):
                ref p = self.pins[k]
                var d = self.rest[i] - self.rest[p.vertex]
                var w = 1 / (dot(d, d) + Real(1e-6))
                sum += w
                if p.on_body():
                    ref b = sc.bset.bodies[p.id.index()]
                    by = by + (ClothFrame(b.pos, b.q).act(self.last[k].to_local(x)) - x) * w
            self.cloth.x[i] = x + by / sum
            self.cloth.prev[i] = self.cloth.x[i]
            self.cloth.v[i] = Vec3(0, 0, 0, 0)

    def _overstretched(self) -> Bool:
        """Are pins further apart than the cloth reaches? It does not pull bodies, so they can be. No shape meets its edge
        lengths then, and what the solver moves in search of one is no motion: at 2 times its length a cloth would shake with
        tens of m/s for ever. One that is made to stretch may do so 4 times before that is said of it."""
        if len(self.pins) < 2:
            return False
        ref c = self.cloth
        var cap = Real(1.5) if self.spec.stretch == 0 else Real(4)
        for e in range(len(c.ea)):
            if not c.torn[e] and length(c.x[c.eb[e]] - c.x[c.ea[e]]) > cap * c.rest[e]:
                return True
        return False

    def step[BP: BroadPhase](mut self, mut sc: ContactScene6[QuatBody6, BP], near: QueryIndex, dt: Real, gravity: Vec3):
        """`near` indexes the bodies where they are now."""
        self.settle(sc)
        self.fit(sc, dt)
        var damping = self.cloth.damping
        if self._overstretched():
            self.cloth.damping = 0  # no velocity is kept from one substep to the next
        if self.spec.pushes:
            self.cloth.step_two_way_with(sc, near, dt, gravity, glide=True, wake_speed=CLOTH_WAKE_SPEED)
        else:
            self.cloth.step_with(sc, near, dt, gravity, glide=True)
        self.cloth.damping = damping
        if self.cloth.health().nonfinite > 0:
            _ = self.cloth.quarantine()
        self._mark(sc)

    def same_edit(self, o: Self) -> Bool:
        """Does an editor see the same cloth? Where its vertices are does not count."""
        if self.alive != o.alive:
            return False
        if not self.alive:
            return True
        if len(self.pins) != len(o.pins):
            return False
        for k in range(len(self.pins)):
            ref a = self.pins[k]
            ref b = o.pins[k]
            if a.vertex != b.vertex or a.id != b.id or a.at != b.at:
                return False
        return self.spec.wind == o.spec.wind and self.cloth.torn == o.cloth.torn

    def shift(mut self, d: Vec3):
        """The world's origin moved by `d`."""
        for i in range(len(self.cloth.x)):
            self.cloth.x[i] = self.cloth.x[i] - d
            self.cloth.prev[i] = self.cloth.prev[i] - d
        self.mesh.pos = self.mesh.pos - d
        for k in range(len(self.pins)):
            if self.pins[k].on_body():
                self.made[k].pos = self.made[k].pos - d
                self.last[k].pos = self.last[k].pos - d
            else:
                self.pins[k].at = self.pins[k].at - d

    def kept(self, m: LevelMap, loose: Bool = False) -> Optional[Self]:
        """This cloth with the bodies renumbered by `m`, or nothing unless it hangs on bodies that are all in `m`; with
        `loose` it may also hang on nothing or on points of the world."""
        if not self.alive or (len(self.pins) == 0 and not loose):
            return None
        var out = self.copy()
        for k in range(len(self.pins)):
            var h = Int64(self.pins[k].id.slot) | (Int64(self.pins[k].id.gen) << 32)
            if loose and not self.pins[k].on_body():
                continue
            if not self.pins[k].on_body() or h not in m.bodies:
                return None
            var now = m.bodies.get(h, 0)
            out.pins[k].id = BodyId(Int(now & 0xFFFFFFFF), UInt32(now >> 32))
        out._hold()
        return out^

    def mesh_now[BP: BroadPhase](self, sc: ContactScene6[QuatBody6, BP]) -> ClothFrame:
        """Where the mesh is to be put for the cloth to be made again: where it was, taken along by the first body that holds
        it."""
        for k in range(len(self.pins)):
            if self.pins[k].on_body():
                ref b = sc.bset.bodies[self.pins[k].id.index()]
                var now = ClothFrame(b.pos, b.q)
                if now.same(self.made[k]):
                    break  # to the bit
                return ClothFrame(now.act(self.made[k].to_local(self.mesh.pos)), now.rot * self.made[k].rot.conjugate() * self.mesh.rot)
        return self.mesh

    def bytes(self) -> Int:
        ref c = self.cloth
        return (
            size_of[Self]() + len(c.x) * (4 * size_of[Vec3]() + 2 * size_of[Real]()) + len(c.tris) * size_of[Int]()
            + (len(c.ea) + len(c.ba)) * 4 * size_of[Int]()
        )

    def write(self, mut w: BinWriter):
        w.wi(Int(self.alive))
        if not self.alive:
            return
        for n in self.spec.numbers():
            w.wf(n)
        w.wv(self.spec.wind)
        w.wi(Int(self.spec.pushes))
        w.wi(len(self.rest))
        for v in self.rest:
            w.wv(v)
        w.wi(len(self.cloth.tris))
        for i in self.cloth.tris:
            w.wi(i)
        w.wi(Int(self.asset & 0xFFFFFFFF))
        w.wi(Int(self.asset >> 32))
        _put_frame(w, self.mesh)
        w.wi(len(self.pins))
        for k in range(len(self.pins)):
            w.wi(self.pins[k].vertex)
            w.wi(self.pins[k].id.slot)
            w.wi(Int(self.pins[k].id.gen))
            w.wv(self.pins[k].at)
            _put_frame(w, self.made[k])
            _put_frame(w, self.last[k])
        self.cloth.write_state(w)

    @staticmethod
    def read[BP: BroadPhase](sc: ContactScene6[QuatBody6, BP], mut r: BinReader) raises WorldError -> Self:
        var live = r.ri()
        if live == 0:
            return Self.gone()
        if live != 1:
            raise Error("load: bad cloth")
        var n = List[Real]()
        for _ in range(9):
            n.append(r.rf())
        var wind = r.rv()
        var spec = ClothSpec.of(n, wind, r.ri() == 1)
        var nv = r.ri()
        if nv < 3 or nv > MAX_CLOTH_VERTICES or nv > len(r.d) - r.at:
            raise Error("load: bad cloth size")
        var verts = List[Vec3](capacity=nv)
        for _ in range(nv):
            verts.append(r.rv())
        var nt = r.ri()
        if nt < 3 or nt > len(r.d) - r.at:
            raise Error("load: bad cloth size")
        var tris = List[Int](capacity=nt)
        for _ in range(nt):
            tris.append(r.ri())
        var out = Self(_mesh(verts, tris, spec), verts, spec)
        var low = UInt64(r.ri())
        out.asset = low | (UInt64(r.ri()) << 32)
        out.mesh = _get_frame(r)
        var np = r.ri()
        if np < 0 or np > nv:
            raise Error("load: bad cloth pins")
        var seen = List[Bool](length=nv, fill=False)
        for _ in range(np):
            var vertex = r.ri()
            var slot = r.ri()
            var gen = r.ri()
            if vertex < 0 or vertex >= nv or seen[vertex] or gen < 0 or gen > Int(UInt32.max) or slot < -1 or slot >= len(sc.bset):
                raise Error("load: bad cloth pin")
            seen[vertex] = True
            out.pins.append(ClothPin(vertex, BodyId(slot, UInt32(gen)), r.rv(), False))
            out.made.append(_get_frame(r))
            out.last.append(_get_frame(r))
        out._hold()
        out.cloth.read_state(r)
        return out^


def _nowhere() -> ClothFrame:
    return ClothFrame(Vec3(0, 0, 0, 0), Quat.identity())


def _put_frame(mut w: BinWriter, f: ClothFrame):
    w.wv(f.pos)
    w.wf(f.rot.x)
    w.wf(f.rot.y)
    w.wf(f.rot.z)
    w.wf(f.rot.w)


def _get_frame(mut r: BinReader) raises WorldError -> ClothFrame:
    var pos = r.rv()
    var x = r.rf()
    var y = r.rf()
    var z = r.rf()
    return ClothFrame(pos, Quat(x, y, z, r.rf()))
