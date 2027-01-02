"""Kinematic capsule character controller (ROADMAP 17.1), one program over
the dimension (17.107): `CharacterControllerOf[D]`, D = 2 or 3.
`CharacterController` is D = 3.

A character is not a rigid body: players expect it to stop dead against a
wall, walk up gentle slopes and small steps without bouncing, stay glued to
the ground over bumps, ride moving platforms, and never be launched by the
solver. The controller therefore moves a capsule by SWEEPING it through the
world (any `collision.walk_scene.WalkScene` of the same dimension:
`ContactScene6` in 3D, `gameplay.world_walk.WorldWalk` in 2D) and never
enters the contact solver itself (the Unity CharacterController / Jolt
CharacterVirtual / Godot CharacterBody3D shape).

One `update(sc, walk_velocity, jump, dt, gravity)` does, in order:
1. gravity / jump on the vertical velocity (zeroed while grounded);
2. platform inheritance: while standing on a kinematic or dynamic body, add
   that body's surface velocity at the foot point;
3. move-and-slide: sweep along the remaining displacement, stop a skin short of
   the hit, remove the component into the surface, repeat (`max_slides`);
   a steep surface hit while grounded first tries a STEP: up by
   `step_height`, across, back down, accepted only if it lands on walkable
   ground;
4. depenetration: push out of anything still overlapped (spawned inside a
   wall, squeezed by a platform);
5. ground probe: a short downward sweep decides `on_ground` (normal within
   `max_slope`), the ground body, and snaps the capsule down onto it when
   walking over small drops so it does not go airborne on every bump;
6. ceiling: an upward hit zeroes upward velocity.
Dynamic bodies hit during the slide receive an impulse along the push
direction (`push_strength`), which is the controller's half of two-way
interaction; the other half (a body shoving the character) is step 4.

The capsule is vertical: centre `position`, segment half-length `half_height`,
radius `radius`; its bottom is `position.y - half_height - radius`. It can
lie along a horizontal axis (`set_lying`, ROADMAP 17.67; then its bottom is
`position.y - radius`), and `half_height = 0` makes it a sphere.

Box option (ROADMAP 17.53): `CharacterController(p, cfg, box_rounding=r)`
with r >= 0 sweeps an axis-aligned box of half extents (radius,
half_height + radius, radius) instead -- the same footprint and height,
with a flat bottom that stands level on a ledge up to its edge (a capsule's
round bottom rests on the edge and sinks below the ledge top) -- through
`shape_cast` / `shape_penetrations`.
Its edges are rounded by r so an overlap up to r deep has a push-out
direction; the default -1 keeps the capsule.

Sweep seam (ROADMAP 17.1): every sweep goes through a compile-time
`CharacterSweep`. `ShapeSweep` (the default, `CharacterController`) is the
exact shape sweep (the scene's `walk_cast`); `RaySweep`
(`CharacterControllerOf[3, RaySweep]`, 3D only) approximates it the way raycast
controllers do (Unity's 2D raycast-controller pattern, Godot's ray-based
kinematic bodies before its shape motion test): rays along the move from
points sampled on the shape's leading surface. Each hit point is then timed
exactly against the moving capsule / box, with the normal from that point
to the shape, and a finer square of rays is cast around the first hit, so
a step's corner between two rays still comes out right. What it cannot see
is an obstacle smaller than the ray spacing (a 5 mm ball). It is 10-26x
slower per update than the shape sweep (`bench_character_sweep`); the
parity on the same scenes is `tests/test_character_sweep.mojo`.

A floor that holds from above only (a one-way tile or body, 2D worlds) sets
`ground_one_way`; `drop` ticks of it let the character fall through.
`max_fall` caps the fall speed (0: no cap). The same courses walked in both
dimensions are compared in `tests/test_character_dims.mojo`.
"""

from std.math import sqrt, acos
from collision.walk_scene import WalkFilter, WalkHit, WalkPush, WalkScene, WalkShape, WalkV
from geometry.trig import cos, sin
from geometry.vec import Real, Vec3, dot, length, cross
from geometry.quat import Quat
from geometry.ray_capsule import closest_on_segment, ray_capsule

comptime _EPS: Real = 1e-6


@always_inline
def _up[D: Int]() -> WalkV[D]:
    var u = WalkV[D](0)
    u[1] = 1
    return u


def _standing(up: Vec3) -> Quat:
    """The rotation that takes +y to `up`; the identity for +y."""
    var c = up[1]
    if c > 1 - 1e-7:
        return Quat.identity()
    if c < -1 + 1e-7:
        return Quat.from_axis_angle(Vec3(1, 0, 0, 0), Real(3.141592653589793))
    var ax = cross(_up[3](), up)
    return Quat.from_axis_angle(ax / length(ax), acos(c))


# ------------------------------------------------------------- sweep seam


trait CharacterSweep(Copyable, Defaultable, Deinitable, ImplicitlyCopyable, Movable):
    """How a controller sweeps its shape through the scene (ROADMAP 17.1)."""

    def cast[W: WalkScene](
        self, sc: W, s: WalkShape[W.Dim], at: WalkV[W.Dim], d: WalkV[W.Dim], dist: Real, f: WalkFilter
    ) -> WalkHit[W.Dim]:
        """First hit of `s`, centred at `at`, moved `dist` along unit `d`."""
        ...


struct ShapeSweep(CharacterSweep):
    """The exact sweep of the scene (the default)."""

    def __init__(out self):
        pass

    def cast[W: WalkScene](
        self, sc: W, s: WalkShape[W.Dim], at: WalkV[W.Dim], d: WalkV[W.Dim], dist: Real, f: WalkFilter
    ) -> WalkHit[W.Dim]:
        return sc.walk_cast(s, at, d, dist, f)


def _capsule_time(h: WalkHit[3], a: Vec3, b: Vec3, r: Real, d: Vec3, dist: Real) -> WalkHit[3]:
    """When the capsule moving along `d` reaches the hit point, with the
    contact normal from that point toward the capsule's axis."""
    if not h.hit:
        return WalkHit[3]()
    guard case .some(t) = ray_capsule(h.point, -d, a, b, r) else:
        return WalkHit[3]()
    if t > dist:
        return WalkHit[3]()
    var out = h
    out.t = t
    var c = closest_on_segment(a + d * t, b + d * t, h.point)
    var n = c - h.point
    var nl = length(n)
    if nl > _EPS and t > 0:
        n = n / nl
        # a face hit squarely keeps the face's own normal (no tilt from
        # where the sample point happened to fall)
        out.normal = h.normal if dot(n, h.normal) > 0.9995 else n
        # the contact point is where the capsule touches, not where the ray
        # happened to land on a face (a push applies its impulse there)
        out.point = c - out.normal * r
    return out


def _box_time(h: WalkHit[3], half: Vec3, orient: Quat, at: Vec3, d: Vec3, dist: Real) -> WalkHit[3]:
    """`_capsule_time` for a box: the ray from the hit point backwards
    along the move against the box (slab test in its frame)."""
    if not h.hit:
        return WalkHit[3]()
    var inv = orient.conjugate()
    var o = inv.rotate(h.point - at)
    var dl = inv.rotate(-d)
    # rays cast from the box's own edges land exactly on its side planes:
    # a 0.1 mm tolerance keeps those points on the box, not a hair outside
    var tol = Real(1e-4)
    var inside = True
    for k in range(3):
        if abs(o[k]) > half[k]:
            inside = False
    if inside:
        var z = h
        z.t = 0
        return z
    var tmin = Real(0)
    var tmax = dist
    var axis = -1
    var sgn = Real(0)
    for k in range(3):
        if abs(dl[k]) < 1e-12:
            if o[k] < -half[k] - tol or o[k] > half[k] + tol:
                return WalkHit[3]()
        else:
            var t1 = (-half[k] - o[k]) / dl[k]
            var t2 = (half[k] - o[k]) / dl[k]
            var s = Real(-1)
            if t1 > t2:
                var tmp = t1
                t1 = t2
                t2 = tmp
                s = Real(1)
            if t1 > tmin:
                tmin = t1
                axis = k
                sgn = s
            tmax = min(tmax, t2)
            if tmin > tmax:
                return WalkHit[3]()
    if axis < 0:
        return WalkHit[3]()
    var out = h
    out.t = tmin
    var nl = Vec3(0, 0, 0, 0)
    nl[axis] = sgn
    # the box face that touches q faces -normal of the obstacle
    out.normal = -orient.rotate(nl)
    if dot(out.normal, h.normal) > 0.9995:
        out.normal = h.normal
    return out


def _fib_dir(i: Int, n: Int) -> Vec3:
    """Direction `i` of `n` spread evenly over the unit sphere (Fibonacci
    lattice)."""
    var z = 1 - (2 * Real(i) + 1) / Real(n)
    var rr = sqrt(max(Real(0), 1 - z * z))
    var phi = Real(2.399963229728653) * Real(i)  # golden angle
    return Vec3(rr * cos(phi), z, rr * sin(phi), 0)


struct RaySweep(CharacterSweep):
    """Raycast approximation of the sweep (ROADMAP 17.1). Samples:
    `sphere_dirs` Fibonacci directions on each end hemisphere of a capsule,
    `ring_dirs` directions around its axis at `rings` heights of the
    cylinder; `face_grid` x `face_grid` points on each face of a box. Only
    points whose outward normal faces the move are cast. Each ray starts
    `inset` behind its point along the move, so a point already touching a
    surface still reports it (t = 0)."""

    var sphere_dirs: Int
    var ring_dirs: Int
    var rings: Int
    var face_grid: Int
    var refine_grid: Int
    var refine_levels: Int
    var inset: Real

    def __init__(out self):
        self.sphere_dirs = 256
        self.ring_dirs = 32
        self.rings = 5
        self.face_grid = 5
        self.refine_grid = 5
        self.refine_levels = 2
        self.inset = 0.05

    def rays_per_cast(self) -> Int:
        """Upper bound on rays one capsule sweep casts (about half are
        kept, those facing the move)."""
        return 1 + self.sphere_dirs + self.ring_dirs * self.rings

    def cast[W: WalkScene](
        self, sc: W, s: WalkShape[W.Dim], at: WalkV[W.Dim], d: WalkV[W.Dim], dist: Real, f: WalkFilter
    ) -> WalkHit[W.Dim]:
        comptime assert W.Dim == 3, "the ray sweep samples 3D shapes"
        var s3 = rebind[WalkShape[3]](s)
        var c = rebind[Vec3](at)
        var way = rebind[Vec3](d)
        if s3.is_box():
            var half = Vec3(s3.radius, s3.half_height + s3.radius, s3.radius, 0)
            return rebind[WalkHit[W.Dim]](self._box(sc, half, s3.orient, c, way, dist, f))
        var h = s3.axis * s3.half_height
        return rebind[WalkHit[W.Dim]](self._capsule(sc, c - h, c + h, s3.radius, way, dist, f))

    def _rays[W: WalkScene](self, sc: W, pts: List[Vec3], d: Vec3, dist: Real, f: WalkFilter) -> List[WalkHit[3]]:
        """One ray along `d` from each of `pts`, started `inset` behind it."""
        var origins = List[WalkV[W.Dim]](capacity=len(pts))
        for p in pts:
            origins.append(rebind[WalkV[W.Dim]](p - d * self.inset))
        return rebind_var[List[WalkHit[3]]](sc.walk_rays(origins, rebind[WalkV[W.Dim]](d), dist + self.inset, f))

    def _finish(self, var best: WalkHit[3]) -> WalkHit[3]:
        if best.hit:
            best.start_solid = best.t <= 0
        return best

    def _patch(self, p0: Vec3, n0: Vec3, w: Real) -> List[Vec3]:
        """A `refine_grid` x `refine_grid` square of points of half-width
        `w` in the plane through `p0` square to `n0`."""
        var t0 = cross(n0, Vec3(1, 0, 0, 0))
        if length(t0) < 0.1:
            t0 = cross(n0, Vec3(0, 0, 1, 0))
        t0 = t0 / length(t0)
        var t1 = cross(n0, t0)
        var m = max(2, self.refine_grid)
        var out = List[Vec3](capacity=m * m)
        for i in range(m):
            for j in range(m):
                var a = w * (2 * Real(i) / Real(m - 1) - 1)
                var b = w * (2 * Real(j) / Real(m - 1) - 1)
                out.append(p0 + t0 * a + t1 * b)
        return out^

    def _capsule[W: WalkScene](
        self, sc: W, a: Vec3, b: Vec3, r: Real, d: Vec3, dist: Real, f: WalkFilter
    ) -> WalkHit[3]:
        var ax = b - a
        var al = length(ax)
        var axis = ax / al if al > _EPS else Vec3(0, 1, 0, 0)
        var pts = List[Vec3]()
        # the support point along the move: the exact leading point, which
        # alone decides a flat surface square to the move (a floor below)
        pts.append((b if dot(d, axis) >= 0 else a) + d * r)
        for i in range(self.sphere_dirs):
            var u = _fib_dir(i, self.sphere_dirs)
            if dot(u, d) <= 0:
                continue
            var c = dot(u, axis)
            if al <= _EPS:
                pts.append(a + u * r)
            elif c >= 0:
                pts.append(b + u * r)
            else:
                pts.append(a + u * r)
        if al > _EPS:
            # two unit vectors across the axis
            var t0 = cross(axis, Vec3(1, 0, 0, 0))
            if length(t0) < 0.1:
                t0 = cross(axis, Vec3(0, 0, 1, 0))
            t0 = t0 / length(t0)
            var t1 = cross(axis, t0)
            for k in range(self.ring_dirs):
                var ang = Real(6.283185307179586) * Real(k) / Real(self.ring_dirs)
                var u = t0 * cos(ang) + t1 * sin(ang)
                if dot(u, d) <= 0:
                    continue
                for j in range(self.rings):
                    var s = Real(j) / Real(max(1, self.rings - 1))
                    pts.append(a + ax * s + u * r)
        # Every ray hit is a point q on an obstacle's surface; the capsule
        # reaches q exactly when the ray from q backwards along the move
        # enters the capsule (`ray_capsule`). The earliest such time over
        # all hits is the answer, with the normal from q to the capsule's
        # axis, so an edge between two rays (a step's corner) still gives
        # the rounded normal the shape sweep would.
        var best = WalkHit[3]()
        var best_k = -1
        var hits = self._rays(sc, pts, d, dist, f)
        for k in range(len(hits)):
            var h = _capsule_time(hits[k], a, b, r, d, dist)
            if h.hit and (not best.hit or h.t < best.t):
                best = h
                best_k = k
        # local refinement: a finer square of rays around the point whose
        # hit came first, projected back onto the capsule; repeat
        var w = r * sqrt(Real(12.566370614359172) / Real(max(1, self.sphere_dirs)))
        for _ in range(self.refine_levels):
            if best_k < 0:
                break
            var p0 = pts[best_k]
            var sp = closest_on_segment(a, b, p0)
            var n0 = p0 - sp
            var nl = length(n0)
            if nl < _EPS:
                break
            n0 = n0 / nl
            var patch = self._patch(p0, n0, w)
            pts = List[Vec3](capacity=len(patch) + 1)
            pts.append(p0)
            for q in patch:
                var sq = closest_on_segment(a, b, q)
                var e = q - sq
                var el = length(e)
                if el < _EPS:
                    continue
                if dot(e, d) > 0:
                    pts.append(sq + e * (r / el))
            hits = self._rays(sc, pts, d, dist, f)
            best_k = 0
            for k in range(len(hits)):
                var h = _capsule_time(hits[k], a, b, r, d, dist)
                if h.hit and h.t < best.t:
                    best = h
                    best_k = k
            w = w * 2 / Real(max(2, self.refine_grid))
        return self._finish(best)

    def _box[W: WalkScene](
        self, sc: W, half: Vec3, orient: Quat, at: Vec3, d: Vec3, dist: Real, f: WalkFilter
    ) -> WalkHit[3]:
        var g = max(2, self.face_grid)
        var pts = List[Vec3]()
        var dl = orient.conjugate().rotate(d)  # move in the box frame
        for axis_i in range(3):
            for sgn in [Real(-1), Real(1)]:
                if sgn * dl[axis_i] <= _EPS:
                    continue
                var ua = (axis_i + 1) % 3
                var ub = (axis_i + 2) % 3
                for i in range(g):
                    for j in range(g):
                        var pl = Vec3(0, 0, 0, 0)
                        pl[axis_i] = sgn * half[axis_i]
                        pl[ua] = half[ua] * (2 * Real(i) / Real(g - 1) - 1)
                        pl[ub] = half[ub] * (2 * Real(j) / Real(g - 1) - 1)
                        pts.append(pl)
        var world = List[Vec3](capacity=len(pts))
        for p in pts:
            world.append(at + orient.rotate(p))
        var best = WalkHit[3]()
        var best_k = -1
        var hits = self._rays(sc, world, d, dist, f)
        for k in range(len(hits)):
            var h = _box_time(hits[k], half, orient, at, d, dist)
            if h.hit and (not best.hit or h.t < best.t):
                best = h
                best_k = k
        # local refinement on the box surface around the first hit
        var w = Real(0)
        for k in range(3):
            w = max(w, half[k] / Real(g - 1))
        var m = max(2, self.refine_grid)
        for _ in range(self.refine_levels):
            if best_k < 0:
                break
            var p0 = pts[best_k]
            var patch = List[Vec3]()
            patch.append(p0)
            for i in range(m):
                for j in range(m):
                    for k in range(m):
                        var q = p0 + Vec3(
                            w * (2 * Real(i) / Real(m - 1) - 1),
                            w * (2 * Real(j) / Real(m - 1) - 1),
                            w * (2 * Real(k) / Real(m - 1) - 1),
                            0,
                        )
                        # onto the box surface: clamp inside, then push the
                        # largest-ratio coordinate out to its face
                        var bi = 0
                        var br = Real(-1)
                        for c in range(3):
                            q[c] = max(-half[c], min(half[c], q[c]))
                            var ratio = abs(q[c]) / half[c] if half[c] > 0 else Real(1)
                            if ratio > br:
                                br = ratio
                                bi = c
                        q[bi] = half[bi] if q[bi] >= 0 else -half[bi]
                        var nl = Vec3(0, 0, 0, 0)
                        nl[bi] = Real(1) if q[bi] > 0 else Real(-1)
                        if dot(nl, dl) > _EPS:
                            patch.append(q)
            world = List[Vec3](capacity=len(patch))
            for p in patch:
                world.append(at + orient.rotate(p))
            hits = self._rays(sc, world, d, dist, f)
            pts = patch^
            best_k = 0
            for k in range(len(hits)):
                var h = _box_time(hits[k], half, orient, at, d, dist)
                if h.hit and h.t < best.t:
                    best = h
                    best_k = k
            w = w * 2 / Real(m)
        return self._finish(best)


@fieldwise_init
struct CharacterConfig(Copyable, ImplicitlyCopyable, Movable):
    var radius: Real
    var half_height: Real  # half of the segment between the hemisphere centres
    var max_slope_cos: Real  # cos(max walkable slope)
    var step_height: Real
    var skin: Real  # gap kept to surfaces
    var snap_distance: Real  # how far down the ground is followed
    var max_slides: Int
    var push_strength: Real  # fraction of the character speed handed to a pushed body
    var mask: UInt32

    @staticmethod
    def default() -> Self:
        return Self(0.3, 0.6, cos(Real(0.785398)), 0.3, 0.01, 0.25, 4, 1.0, 0xFFFFFFFF)


comptime CharacterController = CharacterControllerOf[3, ShapeSweep]
"""The controller with the exact shape sweep (every caller before 17.1's
seam); `CharacterControllerOf[3, RaySweep]` is the raycast approximation."""


struct CharacterControllerOf[D: Int, S: CharacterSweep = ShapeSweep](Copyable, Movable):
    comptime V = WalkV[Self.D]
    var cfg: CharacterConfig
    var position: Self.V
    var velocity: Self.V
    var on_ground: Bool
    var ground_normal: Self.V
    var ground_body: Int
    var ground_cell: Int  # the tile stood on; -1 = none
    var ground_one_way: Bool
    var drop: Int  # ticks left of falling through one-way floors
    var hit_ceiling: Bool
    var wall_normal: Self.V  # last steep static surface the slide stopped against this update; zero = none (#185)
    var pushed: Int  # dynamic bodies pushed during the last update
    var box_rounding: Real  # < 0: capsule; >= 0: rounded box (17.53)
    var crushed: Bool  # squeezed between surfaces below and above this update (17.67)
    var lie: Self.V  # unit horizontal capsule axis when lying (17.67); zero = upright
    var up: Self.V  # unit up axis (17.67); gravity need not point along -y
    var _orient: Quat  # rotation taking +y to `up` (identity for +y)
    var sweep: Self.S  # the sweep backend (17.1 seam)
    var max_fall: Real  # m/s; 0 = no limit
    var own: Int  # the slot of the body that stands for the character in the scene (17.97), which it does not run into; -1 = none

    def __init__(
        out self, position: Self.V, cfg: CharacterConfig = CharacterConfig.default(), box_rounding: Real = -1, sweep: Self.S = Self.S()
    ):
        self.cfg = cfg
        self.sweep = sweep
        self.max_fall = 0
        self.own = -1
        self.box_rounding = box_rounding
        self.crushed = False
        self.lie = Self.V(0)
        self.position = position
        self.velocity = Self.V(0)
        self.on_ground = False
        self.ground_normal = _up[Self.D]()
        self.ground_body = -1
        self.ground_cell = -1
        self.ground_one_way = False
        self.drop = 0
        self.hit_ceiling = False
        self.wall_normal = Self.V(0)
        self.pushed = 0
        self.up = _up[Self.D]()
        self._orient = Quat.identity()

    def set_up(mut self, up: Self.V) raises:
        """Use `up` (normalised) as the character's vertical: the capsule or
        box stands along it, steps, slopes, snapping, jumps and gravity are
        measured along it (ROADMAP 17.67; planets, wall-walking). +y keeps
        the results bit for bit."""
        var l = length(up)
        if not (l > 0):
            raise Error("CharacterController.set_up: up must be non-zero")
        var u = up / l
        self.up = u
        comptime if Self.D == 3:
            self._orient = _standing(rebind[Vec3](u))
        self.ground_normal = u

    def _h(self, v: Self.V) -> Self.V:
        """`v` without its component along `up`."""
        return v - self.up * dot(v, self.up)

    def _v(self, v: Self.V) -> Real:
        """Component of `v` along `up`."""
        return dot(v, self.up)

    # ---------------------------------------------------------------- shape

    def _axis(self) -> Self.V:
        """The capsule segment's direction: `up`, or the lying axis."""
        return self.lie if self._lying() else self.up

    def _filter(self) -> WalkFilter:
        return WalkFilter(self.cfg.mask, self.own, self.drop > 0)

    def _lying(self) -> Bool:
        return dot(self.lie, self.lie) > 0

    def foot(self) -> Self.V:
        if self._lying():
            return self.position - self.up * self.cfg.radius
        return self.position - self.up * (self.cfg.half_height + self.cfg.radius)

    def _walkable(self, n: Self.V) -> Bool:
        return self._v(n) >= self.cfg.max_slope_cos

    def is_box(self) -> Bool:
        return self.box_rounding >= 0

    def shape(self, half_height: Real, shrink: Real = 0) -> WalkShape[Self.D]:
        """The character's shape with this half height, its radius `shrink`
        less."""
        return WalkShape[Self.D](self._axis(), half_height, self.cfg.radius - shrink, self.box_rounding, self._orient)

    def _penetrations[W: WalkScene](
        self, sc: W, at: Self.V, half_height: Real, shrink: Real
    ) -> List[WalkPush[Self.D]] where W.Dim == Self.D:
        return rebind_var[List[WalkPush[Self.D]]](
            sc.walk_overlaps(rebind[WalkShape[W.Dim]](self.shape(half_height, shrink)), rebind[WalkV[W.Dim]](at), self._filter())
        )

    def _cast[W: WalkScene](self, sc: W, at: Self.V, d: Self.V, dist: Real) -> WalkHit[Self.D] where W.Dim == Self.D:
        return rebind[WalkHit[Self.D]](
            self.sweep.cast(
                sc, rebind[WalkShape[W.Dim]](self.shape(self.cfg.half_height)), rebind[WalkV[W.Dim]](at),
                rebind[WalkV[W.Dim]](d), dist, self._filter(),
            )
        )

    def _ray[W: WalkScene](self, sc: W, o: Self.V, d: Self.V, dist: Real) -> WalkHit[Self.D] where W.Dim == Self.D:
        return rebind[WalkHit[Self.D]](sc.walk_ray(rebind[WalkV[W.Dim]](o), rebind[WalkV[W.Dim]](d), dist, self._filter()))

    def set_lying[W: WalkScene](mut self, sc: W, axis: Self.V) raises -> Bool where W.Dim == Self.D:
        """Lie down along horizontal `axis` (crawling, a prone or four-legged
        body; ROADMAP 17.67), or stand back up with a zero axis, keeping the
        foot in place. Refused (False) when the new pose would overlap
        something: standing up in a crawl space. A box character cannot lie."""
        if self.is_box():
            raise Error("CharacterController.set_lying: a box character cannot lie down")
        var foot = self.foot()
        var l = length(axis)
        var new_lie = Self.V(0)
        if l > 0:
            new_lie = self._h(axis) / l
            if abs(length(new_lie) - 1) > 1e-3:
                raise Error("CharacterController.set_lying: the axis must be horizontal")
        var old = self.lie
        self.lie = new_lie
        var c = foot + self.up * self.cfg.radius
        if not self._lying():
            c = foot + self.up * (self.cfg.half_height + self.cfg.radius)
        if len(self._penetrations(sc, c, self.cfg.half_height, self.cfg.skin)) > 0:
            self.lie = old
            return False
        self.position = c
        return True

    def set_half_height[W: WalkScene](mut self, sc: W, h: Real) -> Bool where W.Dim == Self.D:
        """Crouch / stand: change the capsule height keeping the foot fixed.
        Growing is refused (returns False) when the taller capsule would
        overlap something -- standing up under a low ceiling."""
        var foot = self.foot()
        var c = foot + self.up * h + self.up * self.cfg.radius
        if self._lying():
            c = foot + self.up * self.cfg.radius
        if h > self.cfg.half_height:
            if len(self._penetrations(sc, c, h, self.cfg.skin)) > 0:
                return False
        self.cfg.half_height = h
        self.position = c
        return True

    # ---------------------------------------------------------------- steps

    def _push[W: WalkScene](mut self, mut sc: W, h: WalkHit[Self.D], blocked: Self.V, dt: Real) where W.Dim == Self.D:
        if h.body < 0 or not sc.walk_dynamic(h.body):
            return
        # Velocity-level push: bring the body's speed along the push
        # direction up to the character's (times push_strength); an impulse
        # proportional to the blocked displacement is too small to beat
        # friction and the box never moves.
        var d = self._h(-h.normal)
        var dl = length(d)
        if dl < _EPS:
            return
        d = d / dl
        if sc.walk_shove(
            h.body, rebind[WalkV[W.Dim]](d), dot(self.velocity, d), self.cfg.push_strength, rebind[WalkV[W.Dim]](h.point)
        ):
            self.pushed += 1

    def _slide[W: WalkScene](mut self, mut sc: W, disp: Self.V, dt: Real, allow_step: Bool) where W.Dim == Self.D:
        var remaining = disp
        for _ in range(self.cfg.max_slides):
            var dist = length(remaining)
            if dist < _EPS:
                return
            var d = remaining / dist
            var h = self._cast(sc, self.position, d, dist + self.cfg.skin)
            if not h.hit:
                self.position += remaining
                return
            var travel = max(Real(0), h.t - self.cfg.skin)
            self.position += d * travel
            remaining -= d * travel
            var n = h.normal
            if self._v(n) < -0.5 and self._v(remaining) > 0:
                self.hit_ceiling = True
            # a steep wall while grounded and walking: try a step first
            if (
                allow_step
                and self.on_ground
                and not self._walkable(n)
                and self._v(n) > -0.5
                and dot(self._h(remaining), self._h(remaining)) > _EPS
            ):
                if self._try_step(sc, remaining):
                    return
            self._push(sc, h, remaining, dt)
            if not self._walkable(n) and self._v(n) > -0.5 and (h.body < 0 or not sc.walk_dynamic(h.body)):
                self.wall_normal = n
            var rise = self._v(remaining)
            var into = dot(remaining, n)
            if into < 0:
                remaining -= n * into
            # never let a steep slope lift the character: it slides, it does
            # not climb (walkable slopes keep their vertical component). The
            # rise it already had (a jump) is kept: a wall normal a few 1e-4
            # off horizontal must not stop the jump (#185).
            if not self._walkable(n) and self._v(remaining) > 0 and self._v(n) > 0:
                if rise > 0:
                    if self._v(remaining) > rise:
                        remaining = self._h(remaining) + self.up * rise
                else:
                    remaining = self._h(remaining)

    def _try_step[W: WalkScene](mut self, sc: W, remaining: Self.V) -> Bool where W.Dim == Self.D:
        var up = self._cast(sc, self.position, self.up, self.cfg.step_height)
        var rise = self.cfg.step_height if not up.hit else max(Real(0), up.t - self.cfg.skin)
        if rise < self.cfg.skin:
            return False
        var raised = self.position + self.up * rise
        var horiz = self._h(remaining)
        var hl = length(horiz)
        var hd = horiz / hl
        var across = self._cast(sc, raised, hd, hl + self.cfg.skin)
        var moved = raised + hd * (hl if not across.hit else max(Real(0), across.t - self.cfg.skin))
        if across.hit and length(moved - raised) < _EPS:
            return False
        var down = self._cast(sc, moved, -self.up, rise + self.cfg.snap_distance)
        if not down.hit:
            return False
        var landed = moved - self.up * max(Real(0), down.t - self.cfg.skin)
        # Judge the step by the SUPPORTING SURFACE's height above the current
        # foot, not by how far the capsule rose: a rounded bottom resting on a
        # 0.5 m box's edge has risen less than 0.3 m, but the box is 0.5 m.
        var surf = self._surface(sc, down)
        var rise_to = surf[1] - self._v(self.foot())
        if not self._walkable(surf[0]) or rise_to <= 0:
            return False
        if rise_to > self.cfg.step_height + self.cfg.skin:
            return False
        self.position = landed
        return True

    def _depenetrate[W: WalkScene](mut self, sc: W) where W.Dim == Self.D:
        """Push out of overlaps. Squeezed between a surface below and one
        above (a lift rising into a ceiling, ROADMAP 17.67) there is no
        room: the vertical part of the push is dropped, so the character
        is never shoved through either surface, and `crushed` reports it
        for the game to act on (damage, respawn). Without this a lift
        rising into a 0.5 m ceiling pushed the character up through it."""
        # sides seen over all iterations: squeezed, the pushes alternate
        # (up out of the lift into the ceiling, then back down) and never
        # show both sides in one iteration
        var below = False
        var above = False
        for _ in range(4):
            var pens = self._penetrations(sc, self.position, self.cfg.half_height, 0)
            if len(pens) == 0:
                return
            var push = Self.V(0)
            for k in range(len(pens)):
                push += pens[k].normal * (pens[k].depth + self.cfg.skin * 0.5)
                var nu = self._v(pens[k].normal)
                if nu > 0.5:
                    below = True
                elif nu < -0.5:
                    above = True
            if below and above:
                self.crushed = True
                push = self._h(push)
            self.position += push

    def _surface[W: WalkScene](self, sc: W, h: WalkHit[Self.D]) -> Tuple[Self.V, Real] where W.Dim == Self.D:
        """Normal and height of the SURFACE under a hit, not of the contact.
        A rounded bottom resting on an edge reports the edge's diagonal
        normal and a contact point below the surface; a short ray down just
        past the edge, AWAY from the capsule axis (where the supporting
        surface continues), finds the top face and its height."""
        if self._walkable(h.normal):
            return (h.normal, self._v(h.point))
        var toward = self._h(self.position - h.point)
        var tl = length(toward)
        if tl < _EPS:
            return (h.normal, self._v(h.point))
        var o = h.point - toward * (0.02 / tl) + self.up * 0.05
        var r = self._ray(sc, o, -self.up, 0.1)
        if r.hit and self._walkable(r.normal):
            return (r.normal, self._v(r.point))
        return (h.normal, self._v(h.point))

    def _leave_ground(mut self):
        self.ground_body = -1
        self.ground_cell = -1
        self.ground_one_way = False

    def _probe_ground[W: WalkScene](mut self, sc: W, snap: Bool) where W.Dim == Self.D:
        if self._v(self.velocity) > _EPS:
            # moving up (a jump): never grounded, or the jump is undone
            self.on_ground = False
            self.ground_normal = self.up
            self._leave_ground()
            return
        var h = self._cast(sc, self.position, -self.up, self.cfg.snap_distance + self.cfg.skin * 2)
        var n = self._surface(sc, h)[0] if h.hit else self.up
        if h.hit and self._walkable(n):
            self.on_ground = True
            self.ground_normal = n
            self.ground_body = h.body
            self.ground_cell = h.cell
            self.ground_one_way = h.one_way
            if snap and h.t > self.cfg.skin:
                self.position -= self.up * (h.t - self.cfg.skin)
        else:
            self.on_ground = False
            self.ground_normal = self.up
            self._leave_ground()

    # ---------------------------------------------------------------- update

    def update[W: WalkScene](
        mut self,
        mut sc: W,
        walk: Self.V,
        jump_speed: Real,
        dt: Real,
        gravity: Self.V,
    ) where W.Dim == Self.D:
        """Advance the character by one step. `walk` is the desired horizontal
        velocity; `jump_speed > 0` jumps if grounded."""
        self.hit_ceiling = False
        self.wall_normal = Self.V(0)
        self.pushed = 0
        self.crushed = False
        var was_grounded = self.on_ground
        var vy = self._v(self.velocity)
        var jumped = False
        if was_grounded:
            vy = 0
            if jump_speed > 0:
                vy = jump_speed
                jumped = True
        else:
            vy += self._v(gravity) * dt
            if self.max_fall > 0:
                vy = max(vy, -self.max_fall)
        self.velocity = self._h(walk) + self.up * vy
        var disp = self.velocity * dt
        # ride what we stand on
        if was_grounded and self.ground_body >= 0 and self.ground_body < sc.walk_bodies():
            if sc.walk_moves(self.ground_body):
                disp += rebind[Self.V](sc.walk_velocity(self.ground_body, rebind[WalkV[W.Dim]](self.foot()))) * dt
        # walking along the ground: follow its slope instead of pushing into it
        if was_grounded and not jumped:
            var into = dot(disp, self.ground_normal)
            if into < 0:
                disp -= self.ground_normal * into
        self._slide(sc, disp, dt, was_grounded)
        self._depenetrate(sc)
        self._probe_ground(sc, was_grounded and not jumped)
        if self.hit_ceiling and self._v(self.velocity) > 0:
            self.velocity = self._h(self.velocity)
        if self.on_ground and self._v(self.velocity) < 0:
            self.velocity = self._h(self.velocity)
        if self.drop > 0:
            self.drop -= 1

    def teleport(mut self, p: Self.V):
        self.position = p
        self.velocity = Self.V(0)
        self.on_ground = False
        self._leave_ground()
