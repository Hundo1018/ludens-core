"""Entities that each have their own dimension (ROADMAP 17.107, step 2).

`MixedWorld` holds one 3D world and one 2D world per plane, all `World[D]`.
Plane 0 is z = 0 (normal +z); `add_plane` adds others of any orientation
(`Plane3.xy`, `Plane3.xz`, `Plane3.make`, `Plane3.from_view` for the plane a
camera looks at). 2D entities of different planes do not touch each other.
`lower` takes a plane; without one it uses the default plane
(`set_default_plane`). A 3D entity can be lowered to the plane and raised
back:

    var w = MixedWorld(Vec3(0, -10, 0, 0))
    var e = w.add_3d(Shape3.box(0.5, 0.5, 0.5), Vec3(0, 2, 0, 0), Quat.identity(), Motion.dynamic)
    if w.lower(e) == DimChange.ok:      # now a 2D body: the box's shadow on z = 0
        w.step(1.0 / 60.0)
    _ = w.raise_up(e)             # a 3D box again

Lowering takes the shadow: the shape projected along the normal (a sphere
gives a circle of the same radius, a box the convex hull of its 8 projected
corners, a hexagon when it is tilted, a convex polyhedron that of its corners
with at most 8 of them left, `few_corners`). The shadow keeps the body's mass; its
inertia is the 3D inertia tensor's component about the normal. The in-plane
position, velocity and the spin about the normal go on in 2D. What leaves
the plane is stored: the original shape, the z position, the orientation,
the z velocity and the two other spin components.

Raising puts the stored values back, turned about the normal by the angle
the body turned in 2D. When the body did not turn, nothing is computed and
the stored bits are used as they are, so `lower` followed at once by
`raise_up` restores the 3D world's `hash()`.

A request that cannot be done is refused: the result code says why, the
state does not change, and `refused` and the 3D world's
`diag.counters` bank (`DIM_REQUEST_REFUSED`) count it (design note
`docs/design/17.107-dimension-param.md`, case table rows 5 and 6):

  * `lower`: the shadow would overlap a body already on the plane, or the
    cross-section of a 3D body that is passing through the plane;
  * `raise_up`: the place in 3D is taken by another body; or the entity was
    made in 2D (those cannot become 3D yet).

`request_lower` / `request_raise` queue the change: it is applied, in the
order asked, when the next `step` starts (row 9), and `last_result` gives its
result code. `lower` / `raise_up` do it at once and are for calls between
steps. Gravity and forces act on a
lowered entity with their in-plane components only (row 13).

A 3D body meets a 2D body in one of two ways (rows 7 and 8). Each pair has
its own (`_meet`): a plank can lie on one plate and pass beside the next.

It lies on it. The 2D body is a plate without thickness (`dim_over.mojo` has
the points and their normals). Away from the plate's rim the 3D body is
stopped along the plane's normal, and the 2D body takes no impulse: it has no
motion that way, whatever the two masses. On the rim the normal is that of
the two shapes, so a plank slides and tips over it as over a thin 3D plate's,
and the 2D body takes the part of the impulse that is in the plane. With no
2D body under it the 3D body goes on through the plane. Friction acts on
both, or on the 3D body alone when the 2D body is static.

It is beside it, in the plane. The contact is found in 2D between the 3D
body's cross-section on the plane (`section_of`: what of the shape lies in
the plane, not its shadow) and the 2D body, and solved inside the same
substeps as the two worlds' own contacts (`step` runs both worlds' phases
side by side). The impulse lies in the plane. The 3D body answers as a 2D
body of that cross-section would: its in-plane velocity changes, and the
torque about the normal acts through its 3D inverse inertia; its motion along
the normal is not touched. If the cross-section already overlaps the 2D body,
they separate in the plane at no more than `max_push`.

A 3D body that reaches less than `FACE_DEPTH` past the plane is not beside
anything. One that reaches farther lies on a 2D body when

  * the plate is nowhere deeper than `FACE_DEPTH` in it,
  * its surface leaves the plane there at less than 75 degrees, and
  * gravity presses it on the plane (within 45 degrees of the normal), or it
    comes along the normal, faster than 0.1 m/s and than in the plane, and
    did not stand on the 2D body in the last tick.

So on a plane seen from the side, and without gravity, what leans through the
plane stands on the 2D bodies with its cross-section, unless it swings down on them
(`_tips_on`). What hangs in front of the floor that it stands on, below the
floor's top, does not swing down on the next block or tile of that floor
(`_foot`, #427), nor what hangs in front of the floor that its cross-section
falls to (`_falls_to`, #457), and nothing swings down on an edge that gravity
presses it on.
A pair that lay on each other in the last tick goes on doing so while the second holds, however deep
the plate is, until the way out in the plane is the shorter one. In a gap that
is narrower than the body, that way leads into the next 2D body: it goes on
lying on both, and one that rims hold from opposite sides comes down on them.

The tile map of a plane (`w2s[plane].set_tiles`) meets 3D bodies as 2D bodies
that do not move (`_meet_map`, `tests/test_dim_tiles.mojo`): beside the solid
cells a 3D body stands on them with its cross-section, as a 2D body does, and
seen from above it lies on all cells under it as on one plate with holes
(`dim_tiles.mojo`). One-way cells stop what comes down in the plane, and hold
like solid ones where gravity presses on the plane. In `events` and
`contacts_of` the map is -1 - plane.

Fast bodies: after a step, a 3D body that moved far is put at the first place
on its way where its core touches a 2D body or a solid cell, and a 2D body at
the first where it touches a static 3D body, as `World._sweep` does with the
static bodies of a world (`_sweep_across`, `tests/test_dim_cross_sweep.mojo`).
`World.continuous` turns it off for the bodies of that world.

`max_mass_ratio` holds across dimensions (`_cross_mass`): a light 2D body
under a heavy 3D body, or the reverse, acts with at least the heavier mass /
`max_mass_ratio` in all its contact rows, if something holds the group.

A group that touches across the dimensions ends a tick with no more kinetic
energy than it may have, as one inside a world does (`_limit_across`).

The 3D-2D rows start each tick from last tick's impulses of the same pair,
from the nearest point on the 3D body (`match_points`).

Beside a 2D body, a 3D body is held over its whole width along the normal,
as by a slab: each contact point of a box becomes two, at the ends of the
line through it along the normal that is inside the box, so a 3D box on a 2D
floor is not tipped out of the plane by what stands on it.
A box that leans out of the plane with an edge of it below its cross-section
is carried by that edge and by the far end: held on both sides of the edge, it
stayed balanced on it (#319).

Broadphase: a moving 3D body looks for 2D bodies in each plane's tree of
static bodies and among its moving ones, which are sorted by the low end of
their bounds along the plane's first axis; a moving 2D body looks for 3D
bodies in the 3D world's tree of static ones. A pair of which neither side
moves is not looked at. (`MixedWorld.broadphase = False` tests every pair;
same contacts, `tests/test_dim_broad.mojo`.)

Sleep: what touches across the dimensions is one group, which falls asleep
in one tick and wakes as one, as in `World`. `step` first parts every
world's bodies into moving ones and those at rest, then wakes across all
worlds until no more wake (`_rouse`), and only then looks for contacts.
Each pair at rest across the dimensions is kept as a `_Tie` with its last
impulses: the pair wakes when one side is gone, was put elsewhere or holds
differently, and `net_contact_force` and `events` go on reporting it. `wake`,
`is_sleeping`, `set_can_sleep` and `set_sleep_thresholds` take an entity of
either dimension (`tests/test_dim_sleep_mixed.mojo`).

Materials (`dim_world.Material`: static friction, combine modes, rolling and
spinning resistance), surface velocity and axis locks work in these rows as
in a world's own. An entity keeps them, its damping, gravity scale and
collision filter when its dimension or its plane changes (`_Rules`,
`_Locks`); a lock the other dimension cannot express refuses the change
(`DimChange.refused_locks`).

`events_on` fills `events` with the contacts of every world and between
them, by entity and in world coordinates. The collision filter holds between
the dimensions too.

`add_joint` joins two entities of the same dimension (2D: on one plane).
Everything joined together, static bodies included, changes its dimension
together or not at all: `lower` and `raise_up` refuse an entity that has a
joint (`DimChange.refused_joints`), `lower_joined` and `raise_joined` take the
whole group. On the plane a 3D joint allows the poses it allows in 3D among
those with the bodies' heights and turns about the normal (`joint_down`): a
hinge about the normal stays a hinge, one about an axis in the plane is
stiff until it is raised. A `MixedJointId` names the joint in either
dimension. Limits about an axis that is not the normal stop the 2D angle where
the 3D joint would stop. Two of a group whose shadows overlap refuse the change like any
others, unless a joint or their collision filters let them pass each other.
A joint made in 2D stays 2D: its entities are not raised, and its plane does
not turn, while it is there.

A triangle mesh or height field (`mesh`, `field`; static or kinematic) meets
2D bodies with the line segments that the plane cuts from it
(`ground_section`). It has no shadow and is not lowered.
Where a face that turns is nearly parallel to the plane, the edge of the
section is faster than anything moves: `_edge_speeds` and `_taken` keep 2D
bodies on their side of it (ROADMAP 17.107, #446).

A pair of a 3D and a 2D body rebounds as one within a world does; the energy
limit of `World._restitution` holds for a group across the worlds
(`_rebound_across`).
"""

from std.math import atan, round, sqrt, isfinite
from diag.bytes import fold
from geometry.vec import Real, Vec2, Vec3, dot, cross, normalize, tangent_basis
from geometry.quat import Quat, slerp
from geometry.aabb import AABB
from collision.contact_events import ContactEvent, Touch, TouchLog, take_out, touches_of, net_push
from diag.counters import DIM_REQUEST_REFUSED
from collision.collider_set import ShapeKind
from collision.trimesh import HeightField, TriMesh
from .shape2d import Poly2, Rot2, cross2, cross_sv, dot2, left_perp, len2, right_perp
from .capsule3 import capsule_chord, capsule_section, capsule_shadow
from .ground_section import CutPlane, GroundSection, covers, side_left
from .hull3 import Hull3
from .hull_plane import few_corners, hull_chord, hull_extent, hull_section_points, hull_shadow_points
from .collide2d import Manifold2, collide, SPECULATIVE, LINEAR_SLOP
from .distance2d import distance, CAST_TOLERANCE
from .gain import GAIN_SLACK, join, root
from .dim_math import kinetic, push_both, rebound_passes, rub_both, SolverAim, PAIR_EVEN, PAIR_ROUNDS, PAIR_IMPACT
from .dim_world import (
    World,
    Shape3,
    BodyId,
    JointId,
    shape_collide,
    man_count,
    man_sep,
    Place,
    ISLAND_GAP,
    Material,
    PairMaterial,
    Rebounds,
    STICK_SPEED,
    MANIFOLD_MAX,
    Anchored,
    match_points,
    rot_integrate,
    shape_core_arm,
    shape_place,
    way_along,
    shape_inner_radius,
    shape_inset,
    shape_ball,
    shape_bounds,
    ball_center_outside,
    rot_delta,
    rot_log,
    rot_rotate,
    SWEEP_INSET,
    SWEEP_MIN_MOVE,
    SWEEP_MIN_TURN,
    rot_between,
    ang_speed,
    Soft,
    _mix,
    _SweepHit,
)
from .motion import Motion

from .dim_joint import Joint, JointDef, AxisDrive, joint_down, joint_up
from .dim_over import (
    Above,
    OverPoint,
    Plate,
    PlateHit,
    points_over,
    plate_cast,
    plate_gap,
    farthest_on,
    nearest_on,
    FACE_DEPTH,
    OVER_MAX,
    STEEPEST,
)
from .flyby import flies_past, outside
from .dim_tiles import CellMark, TileSheet, fewest, fewest_low, near_cell
from .tile2d import ALL_AROUND, ONE_WAY_TOLERANCE, Tile, TileGrid2, collide_tile, flat_way, holds, solid_for_cast


enum DimChange(Equatable, ImplicitlyCopyable, Writable):
    """What became of a request to change a dimension or a plane."""

    case ok
    case already  # already in the requested dimension; nothing done
    case refused_overlap  # lower: the shadow overlaps a body on the plane
    case refused_occupied  # raise_up: the place in 3D is taken
    case refused_native_2d  # raise_up: the entity was made in 2D
    case refused_invalid  # no such entity or plane; lower: a mesh or height field, whose shadow is not one convex shape
    case refused_in_use  # remove_plane: the default plane, or entities made in 2D are on it
    case refused_locks  # an axis lock has no equal in the other dimension (`_locks_down`, `_locks_up`)
    case refused_joints  # the entity is joined to another

    def code(self) -> UInt8:
        """The `LD_DIM_*` number of the C-ABI."""
        match self:
            case .ok:
                return 0
            case .already:
                return 1
            case .refused_overlap:
                return 2
            case .refused_occupied:
                return 3
            case .refused_native_2d:
                return 4
            case .refused_invalid:
                return 5
            case .refused_in_use:
                return 6
            case .refused_locks:
                return 7
            case .refused_joints:
                return 8


comptime _HULL_EPS: Real = 1e-6
comptime _TURN: Real = 6.283185307179586
comptime _WALL_PART: Real = 0.25  # a wall holds this much of a capsule's radius to both sides of the place where they touch
comptime _HOLD = 8  # points that hold a hull on a 2D body
comptime RIM_GAP: Real = 0.001  # m that the sweep leaves between a body's core and a rim that stops it
comptime _CORE_DEEP: Real = 1.75  # sqrt(3): this many insets is the corner of a core from the corner of its body at most
comptime _ALONG: Real = 1e-5  # the part of a motion along a surface that rounding may turn into it
comptime _APART: Real = -0.48  # cos 118.7 degrees: rims that push a body from directions this far apart, as three around it do, wedge it


def shadow_of(s: Shape3, q: Quat) raises -> Poly2:
    """The shadow on z = 0 of a shape with orientation `q`, relative to the
    projection of its centre: a circle for a sphere, a 2D capsule for a
    capsule, the convex hull of the
    projected corners for a box (counter-clockwise, 4 or 6 vertices) and for a
    convex polyhedron (`few_corners`: at most 8). One
    seen edge-on, whose shadow is thinner than `LINEAR_SLOP`, gives a capsule
    of that radius about the line (row 10)."""
    if s.kind == ShapeKind.sphere:
        return Poly2.circle(Vec2(0, 0), s.r)
    if s.kind == ShapeKind.capsule:
        return capsule_shadow(s, q.rotate(Vec3(0, 1, 0, 0)))
    if s.kind == ShapeKind.hull:
        return _convex_or_capsule(hull_shadow_points(s.poly(), q), True, True)
    var pts = List[Vec2]()
    for k in range(8):
        var sx = Real(1) if (k & 1) != 0 else Real(-1)
        var sy = Real(1) if (k & 2) != 0 else Real(-1)
        var sz = Real(1) if (k & 4) != 0 else Real(-1)
        var p = q.rotate(Vec3(sx * s.h[0], sy * s.h[1], sz * s.h[2], 0))
        pts.append(Vec2(p[0], p[1]))
    return _convex_or_capsule(pts, True)


def _convex_or_capsule(pts: List[Vec2], point_ok: Bool, many: Bool = False) raises -> Poly2:
    """The convex hull of `pts` as a polygon. When the hull is thinner than
    `LINEAR_SLOP` (a line): a capsule of that radius about the two points
    farthest apart (row 10). When even those are closer than `LINEAR_SLOP`:
    a circle of that radius if `point_ok`, else nothing (count 0). `many`: it
    may have more corners than a polygon can (`few_corners`)."""
    var hull = _hull(pts)
    var thin = len(hull) < 3
    if not thin:
        # width of the hull: the smallest, over its edges, of the farthest
        # vertex's distance from the edge
        var width: Real = 1e30
        for i in range(len(hull)):
            var e0 = hull[i]
            var t = hull[(i + 1) % len(hull)] - e0
            var far: Real = 0
            for j in range(len(hull)):
                far = max(far, cross2(t, hull[j] - e0))
            width = min(width, far / len2(t))
        thin = width < LINEAR_SLOP
    if thin:
        var a = pts[0]
        var b = pts[0]
        var best: Real = -1
        for i in range(len(pts)):
            for j in range(i + 1, len(pts)):
                var d = len2(pts[j] - pts[i])
                if d > best:
                    best = d
                    a = pts[i]
                    b = pts[j]
        if best < LINEAR_SLOP:
            return Poly2.circle(Vec2(0, 0), LINEAR_SLOP) if point_ok else Poly2()
        return Poly2.capsule(a, b, LINEAR_SLOP)
    return few_corners(hull) if many else Poly2.polygon(hull)


def _core_through(core: Poly2, ball: Poly2, over: Bool, plate: Poly2) -> Bool:
    """Is the cross-section of a core in the plate? Not where the centre of
    the body, unless it is `over` the plane, is in it."""
    if not over and not ball_center_outside[2](ball, plate):
        return False
    var m = collide(plate, core, Real(0))
    for p in range(m.count):
        if m.point(p).separation < -LINEAR_SLOP:
            return True
    return False


def section_of(s: Shape3, q: Quat, z: Real) raises -> Poly2:
    """The cross-section on z = 0 of a shape with orientation `q` whose
    centre is at height `z`, relative to the projection of its centre: what
    of the shape lies in the plane. A sphere gives a circle of radius
    sqrt(r^2 - z^2); a box the convex polygon the plane cuts from it (3 to 6
    vertices); a capsule a rounded polygon near its own (`capsule_section`). `count == 0` when the shape does not pass through the plane
    (touching it does not count)."""
    if s.kind == ShapeKind.sphere:
        var r2 = s.r * s.r - z * z
        if not (r2 > 0):
            return Poly2()
        return Poly2.circle(Vec2(0, 0), sqrt(r2))
    if s.kind == ShapeKind.capsule:
        return capsule_section(s, q.rotate(Vec3(0, 1, 0, 0)), z)
    if s.kind == ShapeKind.hull:
        var cut = hull_section_points(s.poly(), q, z)
        return _convex_or_capsule(cut, False, True) if len(cut) > 1 else Poly2()
    var corner = List[Vec3]()
    var below = 0
    var above = 0
    for k in range(8):
        var sx = Real(1) if (k & 1) != 0 else Real(-1)
        var sy = Real(1) if (k & 2) != 0 else Real(-1)
        var sz = Real(1) if (k & 4) != 0 else Real(-1)
        var p = q.rotate(Vec3(sx * s.h[0], sy * s.h[1], sz * s.h[2], 0))
        p = Vec3(p[0], p[1], p[2] + z, 0)
        corner.append(p)
        if p[2] < 0:
            below += 1
        elif p[2] > 0:
            above += 1
    if below == 0 or above == 0:
        return Poly2()
    var pts = List[Vec2]()
    # the 12 edges: corners that differ in one bit
    for k in range(8):
        var a = corner[k]
        if a[2] == 0:
            pts.append(Vec2(a[0], a[1]))
        for bit in range(3):
            var m = k | (1 << bit)
            if m == k:
                continue
            var b = corner[m]
            if (a[2] < 0 and b[2] > 0) or (a[2] > 0 and b[2] < 0):
                var t = a[2] / (a[2] - b[2])
                pts.append(Vec2(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
    if len(pts) < 2:
        return Poly2()
    return _convex_or_capsule(pts, False)


def _hull(pts: List[Vec2]) -> List[Vec2]:
    """Convex hull (monotone chain), counter-clockwise, collinear and
    repeated points dropped."""
    var n = len(pts)
    var idx = List[Int]()
    for i in range(n):
        idx.append(i)
    # insertion sort by (x, y)
    for k in range(1, n):
        var key = idx[k]
        var j = k - 1
        while j >= 0:
            var o = idx[j]
            if pts[o][0] < pts[key][0] or (pts[o][0] == pts[key][0] and pts[o][1] <= pts[key][1]):
                break
            idx[j + 1] = o
            j -= 1
        idx[j + 1] = key
    var h = List[Vec2]()
    for i in range(n):
        var p = pts[idx[i]]
        while len(h) >= 2 and cross2(h[len(h) - 1] - h[len(h) - 2], p - h[len(h) - 1]) <= _HULL_EPS:
            _ = h.pop()
        h.append(p)
    var lower = len(h) + 1
    for i in range(n - 2, -1, -1):
        var p = pts[idx[i]]
        while len(h) >= lower and cross2(h[len(h) - 1] - h[len(h) - 2], p - h[len(h) - 1]) <= _HULL_EPS:
            _ = h.pop()
        h.append(p)
    _ = h.pop()  # the first point again
    return h^


def inertia_about_z(inertia_body: Vec3, q: Quat) -> Real:
    """The value n . I n for n = +z: the component about the plane normal of the
    inertia tensor whose body-frame diagonal is `inertia_body`."""
    var e0 = q.rotate(Vec3(1, 0, 0, 0))
    var e1 = q.rotate(Vec3(0, 1, 0, 0))
    var e2 = q.rotate(Vec3(0, 0, 1, 0))
    return inertia_body[0] * e0[2] * e0[2] + inertia_body[1] * e1[2] * e1[2] + inertia_body[2] * e2[2] * e2[2]


@fieldwise_init
struct _Pose3(Copyable, ImplicitlyCopyable, Movable):
    var pos: Vec3
    var q: Quat
    var vel: Vec3
    var ang: Vec3


struct _Rules(Copyable, ImplicitlyCopyable, Movable):
    """What a game set on a body besides its shape, mass and motion: an
    entity keeps it when its dimension or its plane changes. Vectors are 3D
    (world axes; the surface velocity in the 3D body's frame)."""

    var material: Material
    var gravity_scale: Real
    var lin_damp: Real
    var ang_damp: Real
    var category: UInt32
    var mask: UInt32
    var can_sleep: Bool
    var sleep_lin: Real
    var sleep_ang: Real
    var fixed_rot: Bool
    var one_way: Bool
    var sensor: Bool

    def __init__[D: Int](out self, w: World[D], i: Int):
        self.material = w._material(i)
        self.gravity_scale = w.gravity_scale[i]
        self.lin_damp = w.lin_damp[i]
        self.ang_damp = w.ang_damp[i]
        self.category = w.category[i]
        self.mask = w.mask[i]
        self.can_sleep = w.can_sleep[i]
        self.sleep_lin = w.sleep_lin[i]
        self.sleep_ang = w.sleep_ang[i]
        self.fixed_rot = w.fixed_rot[i]
        self.one_way = w.one_way[i]
        self.sensor = w.sensor[i]

    def put[D: Int](self, mut w: World[D], i: Int):
        w._surface[i] = self.material
        w.friction[i] = self.material.friction
        w.restitution[i] = self.material.restitution
        if not self.material.plain():
            w._rich = True
        w.gravity_scale[i] = self.gravity_scale
        w.lin_damp[i] = self.lin_damp
        w.ang_damp[i] = self.ang_damp
        w.category[i] = self.category
        w.mask[i] = self.mask
        w.can_sleep[i] = self.can_sleep
        w.sleep_lin[i] = self.sleep_lin
        w.sleep_ang[i] = self.sleep_ang
        w.one_way[i] = self.one_way
        w.sensor[i] = self.sensor
        w._sensors = w._sensors or self.sensor
        if self.fixed_rot:
            w.fixed_rot[i] = True
            w._update_mass(i)


struct _Locks(Copyable, Equatable, ImplicitlyCopyable, Movable):
    """Axis locks: 1 on the free axes, 0 on the locked ones. In 3D the
    world's x, y, z; on a plane `lin` is (u, v, -) and `ang` (-, -, turn)."""

    var lin: Vec3
    var ang: Vec3

    def __init__(out self):
        self.lin = Vec3(1, 1, 1, 0)
        self.ang = Vec3(1, 1, 1, 0)

    def __init__(out self, w: World[3], i: Int):
        self = Self()
        for k in range(3):
            self.lin[k] = w.free_lin[i][k]
            self.ang[k] = w.free_ang[i][k]

    def __init__(out self, w: World[2], i: Int):
        self = Self()
        self.lin[0] = w.free_lin[i][0]
        self.lin[1] = w.free_lin[i][1]
        self.ang[2] = w.free_ang[i]

    def any(self) -> Bool:
        return not (self == Self())

    def put(self, mut w: World[3], i: Int):
        if self.any():
            w._set_free(i, self.lin, self.ang, True)

    def put(self, mut w: World[2], i: Int):
        if self.any():
            w._set_free(i, Vec2(self.lin[0], self.lin[1]), self.ang[2], True)


comptime _AXIS_EPS: Real = 1e-4


def _locks_down(l: _Locks, pl: Plane3, mut out: _Locks) -> Bool:
    """The locks of a 3D body as its shadow on `pl` has them. A locked world
    axis leaves the shadow no motion along that axis' part in the plane: a
    part along u or v locks that one, two different parts lock both. One
    part between u and v would need a lock along neither: False. An axis
    along the normal locks nothing (the plane holds that motion already). A
    turn about an axis that is not in the plane being locked locks the turn."""
    out = _Locks()
    var oblique = List[Vec2]()
    for k in range(3):
        var pu = pl.u[k]
        var pv = pl.v[k]
        if l.lin[k] == 0:
            var has_u = abs(pu) > _AXIS_EPS
            var has_v = abs(pv) > _AXIS_EPS
            if has_u and has_v:
                oblique.append(Vec2(pu, pv))
            elif has_u:
                out.lin[0] = 0
            elif has_v:
                out.lin[1] = 0
        if l.ang[k] == 0 and abs(pl.n[k]) > _AXIS_EPS:
            out.ang[2] = 0
    for k in range(len(oblique)):
        if out.lin[0] == 0 or out.lin[1] == 0:
            out.lin = Vec3(0, 0, 1, 0)
        elif k > 0 and abs(cross2(oblique[0], oblique[k])) > _AXIS_EPS:
            out.lin = Vec3(0, 0, 1, 0)
    return len(oblique) == 0 or (out.lin[0] == 0 and out.lin[1] == 0)


def _locks_up(stored: _Locks, now: _Locks, pl: Plane3, mut out: _Locks) -> Bool:
    """The 3D locks of an entity lowered with `stored` whose 2D body has
    `now`. Unchanged on the plane: `stored`. Changed: each plane axis sets
    the world axis it lies on, the others keep what was stored; False when a
    changed one lies on no world axis."""
    out = stored
    var was = _Locks()
    _ = _locks_down(stored, pl, was)
    if was == now:
        return True
    for p in range(3):
        var changed = now.ang[2] != was.ang[2] if p == 2 else now.lin[p] != was.lin[p]
        if not changed:
            continue
        var d = pl.u if p == 0 else (pl.v if p == 1 else pl.n)
        var on = -1
        for k in range(3):
            if abs(d[k]) > 1 - _AXIS_EPS:
                on = k
        if on < 0:
            return False
        if p == 2:
            out.ang[on] = now.ang[2]
        else:
            out.lin[on] = now.lin[p]
    return True


@fieldwise_init
struct _Moved(Copyable, Movable):
    """One 2D entity of a plane at the plane's new place (`move_plane`)."""

    var entity: Int
    var lowered: Bool  # lowered from 3D: a new shadow; else made in 2D: the centre is projected
    var shape: Poly2  # lowered: the new shadow, own frame
    var placed: Poly2  # in the new plane's coordinates
    var pos: Vec2
    var vel: Vec2
    var is_static: Bool
    var p3: _Pose3
    var q_rel: Quat
    var rules: _Rules
    var locks3: _Locks  # lowered: in 3D and on the new plane
    var locks2: _Locks
    var surface: Vec3  # lowered: surface velocity, 3D body frame
    var force: Vec3  # lowered: applied since the last step, world axes
    var torque: Vec3


@fieldwise_init
struct EntityId(Copyable, ImplicitlyCopyable, Movable):
    var index: Int


@fieldwise_init
struct MixedJointId(Copyable, ImplicitlyCopyable, Movable):
    """A joint of a `MixedWorld`, whatever its dimension is now."""

    var slot: Int
    var gen: Int


@fieldwise_init
struct _JointRecord(Copyable, Movable):
    var used: Bool
    var gen: Int
    var native: Int  # the dimension it was made in
    var dim: Int  # and where it is now: `at` in `w3` or `w2s[plane]`
    var plane: Int
    var at: JointId
    # lowered: the 3D joint, and what the 2D joint started with
    var full: Joint[3]
    var start: Joint[2]
    var sign: Real


@fieldwise_init
struct _Lowering(Copyable, Movable):
    """What `lower` found out about one entity before anything changes."""

    var entity: Int
    var e: _Entity
    var shadow: Poly2
    var placed: Poly2
    var locks2: _Locks
    var rules: _Rules
    var force: Vec3
    var torque: Vec3


@fieldwise_init
struct _Raising(Copyable, Movable):
    var entity: Int
    var p3: _Pose3
    var placed: Shape3
    var locks: _Locks


struct Plane3(Copyable, ImplicitlyCopyable, Movable):
    """A plane that 2D entities live on: an origin and a right-handed frame
    (u, v in the plane, n = u x v the normal). Plane coordinates of a point
    are (x along u, y along v, height along n)."""

    var origin: Vec3
    var u: Vec3
    var v: Vec3
    var n: Vec3
    var q: Quat  # turns the frame (x, y, z) into (u, v, n)
    var flat: Bool  # (u, v, n) is (x, y, z): orientations need no change

    def __init__(out self, origin: Vec3, u: Vec3, v: Vec3, n: Vec3, q: Quat, flat: Bool):
        self.origin = origin
        self.u = u
        self.v = v
        self.n = n
        self.q = q
        self.flat = flat

    @staticmethod
    def xy(z: Real = 0) -> Self:
        """The plane z = `z` seen from +z (side view when gravity is -y)."""
        return Self(Vec3(0, 0, z, 0), Vec3(1, 0, 0, 0), Vec3(0, 1, 0, 0), Vec3(0, 0, 1, 0), Quat.identity(), True)

    @staticmethod
    def xz(y: Real = 0) -> Self:
        """The plane y = `y` seen from +y (top view when gravity is -y):
        u = +x, v = -z, n = +y, with exact axes."""
        var q = Quat.from_axis_angle(Vec3(1, 0, 0, 0), Real(-0.5) * Real(3.14159265358979323846))
        return Self(Vec3(0, y, 0, 0), Vec3(1, 0, 0, 0), Vec3(0, 0, -1, 0), Vec3(0, 1, 0, 0), q, False)

    @staticmethod
    def make(origin: Vec3, q: Quat) -> Self:
        """The xy plane turned by `q` and moved to `origin`."""
        var qn = q.normalized()
        return Self(
            origin, qn.rotate(Vec3(1, 0, 0, 0)), qn.rotate(Vec3(0, 1, 0, 0)), qn.rotate(Vec3(0, 0, 1, 0)), qn, False
        )

    @staticmethod
    def from_view(target: Vec3, right: Vec3, up: Vec3) -> Self:
        """The plane a camera looks at: through `target`, u = the camera's
        right, v = its up (made perpendicular to right), normal = right x up,
        which points from the target toward the camera."""
        var u = normalize(right)
        var v = normalize(up - u * dot(up, u))
        var n = cross(u, v)
        return Self(target, u, v, n, _quat_from_axes(u, v, n), False)

    @always_inline
    def dir_to_plane(self, d: Vec3) -> Vec3:
        return Vec3(dot(d, self.u), dot(d, self.v), dot(d, self.n), 0)

    @always_inline
    def to_plane(self, p: Vec3) -> Vec3:
        """(x, y, height) of a world point."""
        return self.dir_to_plane(p - self.origin)

    @always_inline
    def dir_from_plane(self, x: Real, y: Real, h: Real) -> Vec3:
        return self.u * x + self.v * y + self.n * h

    @always_inline
    def from_plane(self, x: Real, y: Real, h: Real) -> Vec3:
        return self.origin + self.dir_from_plane(x, y, h)

    def rel(self, q: Quat) -> Quat:
        """A world orientation seen in the plane's frame."""
        if self.flat:
            return q
        return self.q.conjugate() * q

    def world(self, q_rel: Quat) -> Quat:
        if self.flat:
            return q_rel
        return self.q * q_rel


def _quat_from_axes(u: Vec3, v: Vec3, n: Vec3) -> Quat:
    """The rotation that turns (x, y, z) into the right-handed frame
    (u, v, n): the rotation matrix with those columns, as a quaternion."""
    var tr = u[0] + v[1] + n[2]
    if tr > 0:
        var k = sqrt(tr + Real(1)) * Real(2)
        return Quat((v[2] - n[1]) / k, (n[0] - u[2]) / k, (u[1] - v[0]) / k, Real(0.25) * k).normalized()
    if u[0] > v[1] and u[0] > n[2]:
        var k = sqrt(Real(1) + u[0] - v[1] - n[2]) * Real(2)
        return Quat(Real(0.25) * k, (v[0] + u[1]) / k, (n[0] + u[2]) / k, (v[2] - n[1]) / k).normalized()
    if v[1] > n[2]:
        var k = sqrt(Real(1) + v[1] - u[0] - n[2]) * Real(2)
        return Quat((v[0] + u[1]) / k, Real(0.25) * k, (n[1] + v[2]) / k, (n[0] - u[2]) / k).normalized()
    var k = sqrt(Real(1) + n[2] - u[0] - v[1]) * Real(2)
    return Quat((n[0] + u[2]) / k, (n[1] + v[2]) / k, Real(0.25) * k, (u[1] - v[0]) / k).normalized()


struct _Entity(Copyable, ImplicitlyCopyable, Movable):
    var dim: Int  # the dimension it is in now
    var native: Int  # the dimension it was made in
    var body: BodyId  # in `w3` when dim == 3, in `w2s[plane]` when dim == 2
    var plane: Int  # the plane it is on when dim == 2
    # what left the plane when a 3D entity was lowered (plane frame)
    var shape: Shape3
    var motion: Motion
    var z: Real  # height along the normal
    var q_rel: Quat  # orientation in the plane's frame
    var vz: Real  # velocity along the normal
    var wx: Real  # spin about u
    var wy: Real  # spin about v
    var mass: Real
    var inertia: Vec3
    # the 3D state as it was, and what the 2D body started with: a quantity
    # the 2D step did not change comes back with these bits (rule 6)
    var c3: Vec3
    var q: Quat
    var v3: Vec3
    var w3: Vec3
    var c2: Vec2
    var v2: Vec2
    var w2: Real
    var locks: _Locks  # its 3D axis locks
    var surface: Vec3  # its surface velocity in the 3D body's frame
    var surface2: Vec2  # and the part of it the 2D body started with
    var last: Optional[DimChange]  # result of its last applied request

    def __init__(out self, dim: Int, body: BodyId):
        self.dim = dim
        self.native = dim
        self.body = body
        self.plane = 0
        self.shape = Shape3.sphere(1)
        self.motion = Motion.dynamic
        self.z = 0
        self.q_rel = Quat.identity()
        self.vz = 0
        self.wx = 0
        self.wy = 0
        self.mass = 0
        self.inertia = Vec3(0, 0, 0, 0)
        self.c3 = Vec3(0, 0, 0, 0)
        self.q = Quat.identity()
        self.v3 = Vec3(0, 0, 0, 0)
        self.w3 = Vec3(0, 0, 0, 0)
        self.c2 = Vec2(0, 0)
        self.v2 = Vec2(0, 0)
        self.w2 = 0
        self.locks = _Locks()
        self.surface = Vec3(0, 0, 0, 0)
        self.surface2 = Vec2(0, 0)
        self.last = None


@fieldwise_init
struct _Request(Copyable, ImplicitlyCopyable, Movable):
    var index: Int  # entity
    var dim: Int  # the dimension asked for
    var plane: Int  # for dim == 2
    var joined: Bool  # with everything joined to it


struct _Group(Copyable, ImplicitlyCopyable, Movable):
    """Bodies that touch, of any world (`MixedWorld._limit_across`)."""

    var across: Bool  # a contact between the dimensions is in it
    var fixed: Bool  # by a static body
    var driven: Bool  # something does work on it
    var quick: Bool
    var mass: Float64
    var may: Float64  # the energy it may have, and has
    var now: Float64
    var base: Vec3  # its momentum, after `settle` what its velocities are measured from
    var over: Bool  # a 3D body lies on a 2D one in it
    var falls: Float64  # the energy of its velocities along `n`, if they stay
    var held: Int  # directions along which planes hold it: none, `n`, all but `n`, all
    var n: Vec3
    var scale: Real

    def __init__(out self):
        self.across = False
        self.fixed = False
        self.driven = False
        self.quick = False
        self.mass = 0
        self.may = 0
        self.now = 0
        self.base = Vec3(0, 0, 0, 0)
        self.over = False
        self.falls = 0
        self.held = 0
        self.n = Vec3(0, 0, 0, 0)
        self.scale = 1

    def add(mut self, mass: Real, v: Vec3, may: Float64, now: Float64):
        self.mass += Float64(mass)
        self.base = self.base + v * mass
        self.may += may
        self.now += now
        if self.slides():
            self.falls += 0.5 * Float64(mass) * Float64(dot(v, self.n)) * Float64(dot(v, self.n))

    def slides(self) -> Bool:
        """All its contacts between the dimensions are beside the bodies of one
        plane. Those have no force along the normal: a box that falls along a
        wall must not be slowed for what a crate that presses it gained."""
        return self.held == 1 and not self.over

    def shrink(self, v: Vec3) -> Vec3:
        var d = v - self.base
        var stays = self.n * dot(d, self.n) if self.slides() else Vec3(0, 0, 0, 0)
        return self.base + stays + (d - stays) * self.scale

    def hold(mut self, n: Vec3):
        """It has a contact between the dimensions in the plane of normal n."""
        if self.held == 0:
            self.held = 1
            self.n = n
        elif self.held == 1:
            var c = cross(self.n, n)
            var size = dot(c, c)
            if size > 1e-6:
                self.held = 2
                self.n = c / sqrt(size)
        elif self.held == 2 and abs(dot(self.n, n)) > 1e-3:
            self.held = 3

    def settle(mut self):
        """`scale`: what its velocities relative to `base` are multiplied by."""
        if self.driven or not (self.now > self.may * (1 + GAIN_SLACK)):
            return
        var p = self.base
        if self.fixed or self.held == 3:
            p = Vec3(0, 0, 0, 0)
        elif self.held == 1:
            p = p - self.n * dot(self.n, p)
        elif self.held == 2:
            p = self.n * dot(self.n, p)
        self.base = p * Real(1 / self.mass)
        var whole = 0.5 * self.mass * Float64(dot(self.base, self.base)) + self.falls
        var inner = self.now - whole
        if inner > 0:
            self.scale = Real(sqrt(min(max(self.may - whole, Float64(0)) / inner, Float64(1))))


comptime MIXED_MASS_RATIO: Real = 10
"""`World.max_mass_ratio` of every world a `MixedWorld` makes. A lowered
plate 1 mm thick weighs 0.0004 kg; with the option off, 0.5 kg bodies on it
pressed it 0.33 to 0.49 m into the floor (`tests/test_dim_crowd.mojo`)."""


@fieldwise_init
struct _Taken(Copyable, ImplicitlyCopyable, Movable):
    """2D body `b` whose centre is past the section of the mesh of 3D body `a`,
    because the mesh came through the plane there. It belongs to the front or
    the back, and is let out to that side (`_sweep_moving_grounds`)."""

    var plane: Int
    var a: Int
    var b: Int
    var front: Bool
    var gen_a: UInt32
    var gen_b: UInt32


@fieldwise_init
struct _CrossPoint(Anchored, Copyable, ImplicitlyCopyable, Movable):
    var ra: Vec2  # from the 3D body's projected centre
    var rb: Vec2  # from the 2D body's centre
    var adjusted_sep: Real
    var sweeps: Real  # how much faster the edge of the section comes than the 3D body's surface does there (`_edge_speeds`)
    var normal_impulse: Real
    var tangent_impulse: Real
    var normal_mass: Real
    var tangent_mass: Real
    var on_a: Vec3  # the point in the 3D body's frame (`match_points`)
    var ha: Real  # height of the point above the 3D body's centre, along the plane's normal
    var stick: Bool  # it has the pair's static friction this tick
    var approach: Real  # closing speed when the tick began
    var total: Real  # normal and tangent impulse of the tick so far
    var total_t: Real
    var aim: SolverAim  # of this substep
    var ends: Bool  # this and the next point are the two ends of one line along the plane's normal: solved together
    var with_end: Real  # how much an impulse at the one end changes the speed along the contact's normal at the other
    var with_end_t: Real  # the same along its tangent
    var rel_vel: Real  # speed along the normal when the tick began, for a pair with restitution; negative: closing
    var struck: Bool  # it took an impulse in this tick

    @always_inline
    def anchor(self) -> Vec3:
        return self.on_a


@fieldwise_init
struct _Face(Anchored, Copyable, ImplicitlyCopyable, Movable):
    """3D body `a` held by 2D body `b` of `plane`, which it lies on, at one
    point (`points_over`). The rows of a pair follow each other. The 2D body
    takes the part of the impulse that is in the plane: it has no motion along
    the plane's normal."""

    var plane: Int
    var a: Int
    var b: Int  # -1: the tile map
    var cell: Int  # of the map, -1 for a body
    var side: Int  # ABOVE, BELOW: of the plane, where the 3D body lies
    var r: Vec3  # from the 3D body's centre to the point, world axes
    var normal: Vec3  # from the 2D body into the 3D body; the plane's away from the rim
    var level: Bool  # `normal` is the plane's: n2 is 0, and the tangents are its axes
    var n2: Vec2  # the normal's part in the plane, plane axes
    var t1: Vec3  # the directions of friction, world axes, and their parts in the plane
    var t2: Vec3
    var s1: Vec2
    var s2: Vec2
    var sep: Real  # distance along the normal at collide
    var normal_impulse: Real
    var normal_mass: Real
    var rb: Vec2  # from the 2D body's centre to the point, plane axes
    var mat: PairMaterial
    var belt: Vec2  # surface velocity of the 2D body relative to the 3D body's, plane axes
    var stick: Bool
    var turn: Vec3  # accumulated impulses of the rolling and spin rows, world axes
    var held_still: Bool  # the 2D body does not move: it takes no impulse
    var scale_a: Real  # contact mass scale of each body in this tick (`World._cs`)
    var scale_b: Real
    var tangent_impulse: Vec2  # along t1 and t2
    var tangent_mass: Vec2
    var on_a: Vec3  # the point in the 3D body's frame (`match_points`)
    var gen_a: UInt32  # generations of the two slots, so a reused slot is not taken for the old body
    var gen_b: UInt32
    var arm: Vec3  # the part of `r` that goes round when the 3D body turns (`shape_core_arm`)
    var ca: Vec3  # where the two were when the point was found (`_find_faces_again`)
    var qa: Quat
    var cb: Vec2
    var qb: Rot2
    var given: Real  # in the first row of a pair: the impulse of the points that it had before in this tick
    var push: Vec3  # and that as a push on the 2D body, in the world
    var again: Bool  # the points of the pair are those of the last substep
    var approach: Real  # closing speed when the tick began
    var total: Real  # normal and tangent impulse of the tick so far
    var total_t: Vec2
    var struck: Bool  # it took an impulse in this tick
    var swept: Bool  # the first row of a pair: the sweep put the 3D body on the 2D body in this tick

    @always_inline
    def anchor(self) -> Vec3:
        return self.on_a

    @always_inline
    def of_pair(self, plane: Int, a: Int, b: Int) -> Bool:
        return self.b == b and self.a == a and self.plane == plane

    def same_pair(self, o: Self) -> Bool:
        return self.b == o.b and self.a == o.a and self.plane == o.plane

    def pushes(self, pl: Plane3) -> Vec3:
        """The impulse of the tick so far on the 2D body, in the world."""
        if self.level:
            return pl.dir_from_plane(self.total_t[0], self.total_t[1], 0) - self.normal * self.total
        return self.t1 * self.total_t[0] + self.t2 * self.total_t[1] - self.normal * self.total


struct _LaysOn(Copyable, Movable):
    """A 3D body that turns fast on the tiles of `s.plane`: what `_over_tiles`
    was asked when the tick began."""

    var s: _Slice
    var sides: Int
    var rest: Int
    var sunk: Bool
    var cells: List[CellMark]

    def __init__(out self, s: _Slice, sides: Int, rest: Int, sunk: Bool, cells: List[CellMark]):
        self.s = s
        self.sides = sides
        self.rest = rest
        self.sunk = sunk
        self.cells = cells.copy()


def _lowest_edge(s: Shape3, at: Vec3, n: Vec3, down: Vec3, ends: Vec2) -> Optional[Real]:
    """The h between `ends` at which `s` reaches farthest along `down` from
    the line `at` + h n, if that is an edge between them: more than LINEAR_SLOP
    farther than next to either end."""
    var lo = ends[0] + LINEAR_SLOP
    var hi = ends[1] - LINEAR_SLOP
    var a = _chord(s, at + n * lo, down)[1]
    var b = _chord(s, at + n * hi, down)[1]
    # how far it reaches is a concave function of h: it must rise from both ends
    comptime RISE: Real = 1e-6
    if not (_chord(s, at + n * (lo + LINEAR_SLOP), down)[1] > a + RISE and _chord(s, at + n * (hi - LINEAR_SLOP), down)[1] > b + RISE):
        return None
    for _ in range(24):
        var m0 = lo + (hi - lo) * Real(0.382)
        var m1 = lo + (hi - lo) * Real(0.618)
        if _chord(s, at + n * m0, down)[1] < _chord(s, at + n * m1, down)[1]:
            lo = m0
        else:
            hi = m1
    var h = Real(0.5) * (lo + hi)
    if _chord(s, at + n * h, down)[1] - max(a, b) > LINEAR_SLOP:
        return h
    return None


def _chord(s: Shape3, x: Vec3, n: Vec3) -> Vec2:
    """Where the line x + t n is inside the placed shape `s`: (t0, t1), or
    (0, 0) when it misses it or `s` is a sphere."""
    if s.kind == ShapeKind.sphere:
        return Vec2(0, 0)
    if s.kind == ShapeKind.capsule:
        return capsule_chord(s, x, n).or_else(Vec2(0, 0))
    if s.kind == ShapeKind.hull:
        var c = hull_chord(s, x - s.c, n)
        return Vec2(c.t0, c.t1) if c.t0 < c.t1 else Vec2(0, 0)
    var t0: Real = -1e30
    var t1: Real = 1e30
    var d = x - s.c
    for k in range(3):
        var ax = s.a0 if k == 0 else (s.a1 if k == 1 else s.a2)
        var e = dot(ax, d)
        var f = dot(ax, n)
        if abs(f) < 1e-6:
            if abs(e) > s.h[k]:
                return Vec2(0, 0)
        else:
            var ta = (-s.h[k] - e) / f
            var tb = (s.h[k] - e) / f
            t0 = max(t0, min(ta, tb))
            t1 = min(t1, max(ta, tb))
    if not (t1 > t0) or t0 < -1e29 or t1 > 1e29:
        return Vec2(0, 0)
    return Vec2(t0, t1)


def _extent(s: Shape3, n: Vec3) -> Real:
    """How far the placed shape reaches from its centre along the unit vector n."""
    if s.kind == ShapeKind.sphere:
        return s.r
    if s.kind == ShapeKind.hull:
        return hull_extent(s, n)
    return abs(dot(s.a0, n)) * s.h[0] + abs(dot(s.a1, n)) * s.h[1] + abs(dot(s.a2, n)) * s.h[2] + s.round()


@always_inline
def _toward(n: Vec3, z: Real) -> Vec3:
    """From height z back to the plane with the normal n."""
    return -n if z > 0 else n


def _either(s: Shape3, n: Vec3) -> Real:
    """The farther of the two sides along n."""
    var e = _extent(s, n)
    return max(e, _extent(s, -n)) if s.kind == ShapeKind.hull else e


def _straight(s: Shape3, z: Real, at: Vec2, pl: Plane3, normal: Vec2, chord: Vec2) -> Vec2:
    """Where a wall along the plane's normal touches the side of a placed
    capsule: from which height to which, in `chord`, the part of it that is
    inside the capsule there. The capsule's centre is at height `z`, the wall at
    `at` with its `normal`. A capsule in the plane touches it at the height of
    its axis, an upright one all along its straight side."""
    var up = dot(s.a1, pl.n)
    var along = dot(s.a1, pl.u) * -normal[1] + dot(s.a1, pl.v) * normal[0]
    var c = pl.to_plane(s.c)
    var off = dot2(at - Vec2(c[0], c[1]), left_perp(normal))
    var lo = -s.h[1]
    var hi = s.h[1]
    if abs(along) * s.h[1] > _WALL_PART * s.r:
        var mid = off / along
        var far = _WALL_PART * s.r / abs(along)
        lo = min(max(mid - far, lo), hi)
        hi = min(max(mid + far, lo), hi)
    var z0 = min(max(z + min(up * lo, up * hi), chord[0]), chord[1])
    var z1 = min(max(z + max(up * lo, up * hi), chord[0]), chord[1])
    return Vec2(z0, z1)


@fieldwise_init
struct _Moving(Copyable, ImplicitlyCopyable, Movable):
    """The velocities of a 3D body and a 2D body (0: the tile map) while one of
    their contacts is solved: read before its points and written back after
    them (`MixedWorld._moving`, `_moved`)."""

    var va: Vec3
    var wa: Vec3
    var vb: Vec2
    var wb: Real

    @always_inline
    def apart(self, pl: Plane3, r3: Vec3, rb: Vec2) -> Vec2:
        """Velocity in the plane of the 2D body's point `rb` from its centre
        against the 3D body's `r3` from its own."""
        var v3 = self.va + cross(self.wa, r3)
        return self.vb + cross_sv(self.wb, rb) - Vec2(dot(v3, pl.u), dot(v3, pl.v))


@fieldwise_init
struct _Cross(Copyable, ImplicitlyCopyable, Movable):
    """A contact between the cross-section of 3D body `a` and 2D body `b`
    of plane `plane`; the normal (in the plane) points from a to b. The tile
    map is b = -1, with one row for each cell."""

    var plane: Int
    var a: Int  # slot in w3
    var b: Int  # slot in w2s[plane], -1 for the tile map
    var cell: Int  # of the map, -1 for a body
    var normal: Vec2
    var first: Int
    var count: Int
    var mat: PairMaterial
    var belt: Vec2  # surface velocity of b relative to a's, plane axes
    var turn: Vec3  # accumulated impulses of the rolling and spin rows, world axes
    var static_pair: Bool
    var gen_a: UInt32  # generations of the two slots, so a reused slot is not taken for the old body
    var gen_b: UInt32
    var scale_a: Real  # contact mass scales of this tick (`World._cs`)
    var scale_b: Real
    var lifts: Bool  # an edge below the cross-section carries the weight of a, and pushes a up as it sets it upright
    var faced: Bool  # `_sweep_moving_solids` has put the two apart in this tick

    @always_inline
    def of_pair(self, plane: Int, a: Int, b: Int) -> Bool:
        return self.b == b and self.a == a and self.plane == plane


@always_inline
def _cross_key(plane: Int, a: Int, b: Int) -> Int:
    """The rows are in the order of these; the tile map (-1) is the last 2D
    partner of a 3D body."""
    return (plane << 48) | (a << 24) | (b & 0xFFFFFF)


# how a 3D body meets a 2D one in a tick (`MixedWorld._meet`)
enum Meets(Equatable, ImplicitlyCopyable, Writable):
    """How a 3D body meets a 2D one."""

    case apart
    case across  # beside it in the plane, with its cross-section (`_Cross`)
    case face  # it lies on it, or is above it (`_Face`)


# sides of a plane that a 3D body may lie on (`_Slice.sides`)
comptime ABOVE = 1
comptime BELOW = 2
comptime STOOD = -1  # with these, how a pair met in the last tick (`MixedWorld._met`): across, and it held

comptime _STEEP: Real = 3.7320508  # tangent of 75 degrees (`STEEPEST`)
comptime _RISE: Real = _STEEP * FACE_DEPTH
comptime COS_QUARTER: Real = 0.96891242  # of a quarter of a radian: the w of a quaternion that turns by half of one
comptime EDGE_SPEED: Real = 30
"""In m/s: `_edge_speeds` takes no edge for faster. The edge of a face parallel to
the plane has no speed at all; what it takes in all the same is let out again."""
comptime _UNDERFOOT: Real = 0.08
"""How far below a cross-section the floor is still the one under the body. A
body that turns on one corner has that corner a little past the plane, below
the floor's top, while its cross-section is off the floor."""
comptime _TURNS: Real = 0.5  # radians per tick
comptime _FLAT: Real = 0.866  # a surface this near to the plane lies on what it touches
comptime _COMES: Real = 0.1  # m/s: a 3D body slower than this does not come along a plane's normal


@fieldwise_init
struct _Slice(Copyable, ImplicitlyCopyable, Movable):
    """3D body `a` as `plane` sees it in this tick."""

    var plane: Int
    var a: Int
    var across: Bool  # it reaches FACE_DEPTH past the plane, or is a sensor: its cross-section meets others
    var aside: Bool  # it does, and gravity does not press it on the plane: less than 45 degrees from it (seen from the side), or 0
    var comes: Real  # and it moves along the normal at this speed; 0 when slower than `_COMES`
    var tips: Int  # and its turning brings parts of it to the plane along the normal: the sides on which they may lie on a 2D body
    var sides: Int  # ABOVE, BELOW: where parts of it may lie on a 2D body
    var centre: Vec3  # of the body, plane coordinates
    var side: Int  # the one of its centre
    var placed: Poly2  # the cross-section, plane coordinates
    var v: Vec2  # the body's velocity in the plane
    var half: Vec2  # of its shadow's bounds, about `centre`
    var foot: Real  # how far down along gravity from its centre it stands on a 2D body with its cross-section; `Real.max` when it does not

    def misses(self) -> Bool:
        return not self.across and self.sides == 0


@fieldwise_init
struct _Tie(Copyable, ImplicitlyCopyable, Movable):
    """3D body `a` and 2D body `b` of `plane` (-1: its tile map) rest against
    each other. One of them may be static. When one is not as it was any more,
    the other wakes."""

    var plane: Int
    var a: Int
    var b: Int
    var gen_a: UInt32
    var gen_b: UInt32
    var lies: Int  # the side of the plane on which a lies on b, or 0


def _is_in(a: Poly2, b: Poly2) -> Bool:
    """Do the two overlap by more than a body may sink?"""
    var m = collide(a, b, Real(0))
    for k in range(m.count):
        if m.point(k).separation < -FACE_DEPTH:
            return True
    return False


def _arrives(z: Real, by: Real, ext: Real) -> Real:
    """The part of a move `by` along a plane's normal after which a body at
    height z that reaches `ext` to either side is at the plane."""
    var left = abs(z) - ext
    var falls = -by if z > 0 else by
    if left <= 0 or falls <= 0:
        return 0
    return min(left / falls, Real(1))


def _leaves(z: Real, by: Real, ext: Real) -> Real:
    """The part of a move `by` along a plane's normal after which a body at
    height z, inside `ext` to either side of the plane, is `ext` away from it.
    """
    return ((ext if by > 0 else -ext) - z) / by


def _slab(pl: Plane3, lo: Vec2, hi: Vec2, thick: Real) -> AABB[3]:
    """The box in space of a rectangle of a plane, `thick` to either side."""
    var mid = (lo + hi) * Real(0.5)
    var half = (hi - lo) * Real(0.5)
    var c = pl.from_plane(mid[0], mid[1], 0)
    var h = Vec3(0, 0, 0, 0)
    for k in range(3):
        h[k] = abs(pl.u[k]) * half[0] + abs(pl.v[k]) * half[1] + abs(pl.n[k]) * thick
    return AABB[3](c - h, c + h)


@fieldwise_init
struct _Touched(Copyable, ImplicitlyCopyable, Movable):
    """A cell of a tile map that the cross-section of a 3D body touches, the
    normal from the body to the cell."""

    var cell: Int
    var m: Manifold2

    def gap(self) -> Real:
        """Between the two where they are nearest, below 0 as deep as they are
        in each other."""
        return min(self.m.p0.separation, self.m.point(self.m.count - 1).separation)


@fieldwise_init
struct _Landed(Copyable, ImplicitlyCopyable, Movable):
    """3D body `a` came down on 2D body `b`, or on the tile map (-1), inside a
    tick, from this side of the plane, and no contact holds it there yet
    (`MixedWorld._sweep_across`)."""

    var plane: Int
    var a: Int
    var b: Int
    var side: Int
    var gen_a: UInt32
    var gen_b: UInt32


@fieldwise_init
struct _Move(Copyable, Movable):
    """The way of a 3D body in this tick in the axes of a plane, in its final
    orientation (`MixedWorld._move`)."""

    var plane: Int
    var a: Int
    var at: Vec3  # its centre when the tick began
    var go: Vec3
    var z: Real  # the height at which it ends
    var q: Quat
    var body: Shape3  # where the tick began
    var inner: Real  # `shape_inner_radius`
    var past: Real  # with its centre nearer to the plane than this, it goes through it
    var deep: Bool  # it began the tick deep in a 2D body


@fieldwise_init
struct _Way(Copyable, Movable):
    """What `MixedWorld._sweep_plates` asks of every plate on a `_Move`."""

    var came: Vec3  # how the body moved, before anything cut its way
    var rims: Bool  # does it go on along the rims that its core touches already?
    var core: Shape3  # the part of the body that no plate gets into
    var ball: Shape3  # and its middle
    var ext: Real  # of the core along the normal
    var above: Bool  # it was above the plane when the tick began
    var enters: Bool  # it comes down on what it meets, for the first time
    var crosses: Bool  # its core may meet a plate
    var pressed: Bool  # gravity presses it on the plane
    var wedged: Bool  # rims hold it from opposite sides while it goes through the plane
    var side: Int  # of the plane, where its centre was
    var least: Real  # what goes along a surface that it touches does not go into it


struct _CellsNear(Copyable, Movable):
    """The cells of a tile map that a circle can touch on its way."""

    var x0: Int
    var y0: Int
    var x1: Int
    var y1: Int
    var first: Vec2  # the middle of cell (0, 0), from where the circle's centre starts
    var cell: Real
    var go: Vec2
    var far2: Real

    def __init__(out self, g: TileGrid2, start: Vec2, go: Vec2, r: Real):
        var c0 = g.cell_of(min(start, start + go) - r)
        var c1 = g.cell_of(max(start, start + go) + r)
        self.x0 = max(c0[0], 0)
        self.y0 = max(c0[1], 0)
        self.x1 = min(c1[0], g.width - 1)
        self.y1 = min(c1[1], g.height - 1)
        self.first = g.origin + g.cell * Real(0.5) - start
        self.cell = g.cell
        self.go = go
        var far = r + g.cell * Real(0.7072)
        self.far2 = far * far

    @always_inline
    def has(self, x: Int, y: Int) -> Bool:
        var p = self.first + Vec2(Real(x), Real(y)) * self.cell
        var l = dot2(self.go, self.go)
        var d = p - self.go * (min(max(dot2(p, self.go) / l, Real(0)), Real(1)) if l > 0 else Real(0))
        return dot2(d, d) <= self.far2


def _marked(slots: List[Int], n: Int) -> List[Bool]:
    """For each of n slots whether it is in the list; empty when that is."""
    var out = List[Bool](length=n if len(slots) > 0 else 0, fill=False)
    for k in range(len(slots)):
        out[slots[k]] = True
    return out^


def _resting_near[D: Int](w: World[D], broadphase: Bool, tree: Place, box: AABB[D], mut out: List[Int]) -> Int:
    """Appends the static or the sleeping bodies of `w` whose bounds overlap
    `box`. Returns how many nodes or bodies it looked at."""
    if not broadphase:
        for j in range(len(w.alive)):
            if w._at[j] == tree and box.overlaps(w._box(j)):
                out.append(j)
        return len(w.alive)
    if tree == Place.static:
        return w._statics.query_region(box, out)
    return w._sleepers.query_region(box, out)


def _changed[D: Int](w: World[D]) -> List[Bool]:
    """Marks the bodies that were put elsewhere since the last step, or hold
    others differently now. Empty when there is none."""
    var out = List[Bool]()
    if len(w._places) + len(w._stirred) == 0:
        return out^
    out.resize(len(w.alive), False)
    for k in range(len(w._places)):
        out[w._places[k].body] = True
    for k in range(len(w._stirred)):
        out[w._stirred[k]] = True
    return out^


def _find_root(mut parent: List[Int], i: Int) -> Int:
    var r = i
    while parent[r] != r:
        parent[r] = parent[parent[r]]
        r = parent[r]
    return r


def _living_pairs[D: Int](w: World[D], mut out: List[Tuple[Int, Int]]):
    for k in range(len(w.joints)):
        if w.joints[k].alive:
            out.append((w.joints[k].a, w.joints[k].b))


def _is_past(a: Poly2, platform: Poly2) -> Bool:
    """Is `a` too deep in a one-way platform to be held by it?"""
    var m = collide(a, platform, Real(0))
    for k in range(m.count):
        if m.point(k).separation < -ONE_WAY_TOLERANCE:
            return True
    return False


def _overlap[D: Int](a: World[D].S, b: World[D].S) -> Bool:
    """`World.overlaps` for two placed shapes."""
    var m = shape_collide[D](a, b, Real(0))
    for k in range(man_count[D](m)):
        if man_sep[D](m, k) < -LINEAR_SLOP:
            return True
    return False


struct MixedWorld(Movable):
    var w3: World[3]
    var planes: List[Plane3]  # planes[0] is z = 0
    var w2s: List[World[2]]  # one 2D world per plane
    var gravity: Vec3
    var entities: List[_Entity]
    var refused: Int  # requests refused so far
    var cross: List[_Cross]  # this tick's 3D-2D contacts
    var cross_points: List[_CrossPoint]
    var prev_cross: List[_Cross]  # last tick's, for warm starting
    var prev_cross_points: List[_CrossPoint]
    var prev_cross_index: Dict[Int, Int]  # `_cross_key` -> index in prev_cross
    var prev_faces: List[_Face]  # last tick's, for warm starting
    var plane_alive: List[Bool]  # False once `remove_plane` took the plane; indices are not reused
    var broadphase: Bool  # False: every 3D body against every 2D body of the plane (same contacts, for comparison)
    var pair_tests: Int  # tree nodes and bodies the last step looked at to find 3D-2D pairs
    var ties: List[_Tie]  # 3D and 2D bodies at rest against each other
    var _tied: Bool  # the lists below are those of `ties`
    var _tie_first3: List[Int]  # per 3D body, and per plane and 2D body: its first entry in `_tie_next`, -1 for none
    var _tie_first2: List[List[Int]]
    var _tie_next: List[Int]
    var prev_face_index: Dict[Int, Int]  # `_cross_key` -> the pair's first row in prev_faces; -2 - side for one of `_woken`
    var _woken: List[Tuple[Int, Int]]  # the pairs that woke in this step: `_cross_key`, and the side on which one lay on the other or 0
    var _lay3: List[Bool]  # per 3D body: it lay on a 2D body in the last tick
    var joint_records: List[_JointRecord]
    var _free_records: List[Int]
    var _sweep_at: Int  # look for records of broken joints when there are this many
    var pending: List[_Request]  # applied when the next step starts
    var softs: List[Soft]  # per plane: contact softness, static softness (this tick)
    var default: Int  # the plane `lower` uses when none is given
    var events_on: Bool  # fill `events` every step
    var events: List[ContactEvent]  # of the last step, world coordinates; body numbers are entity indices, -1 - plane a tile grid
    var _sensed: List[Touch]  # sensor overlaps between the dimensions: 3D slot, 2D slot, plane
    var _last: List[Touch]
    var _last_dt: Real
    var _log: TouchLog
    var faces: List[_Face]  # this tick's contacts along a plane's normal
    var sweep_hits: Int  # bodies `_sweep_across` has stopped since the world was made
    var _landed: List[_Landed]  # in the last tick
    var _taken: List[_Taken]
    var _grounds: List[Int]  # the 3D bodies that are meshes or height fields
    var _bounces: Bool  # a pair of a 3D and a 2D body will rebound in this tick
    var _cross_pushed: List[Bool]  # per `cross` and per `faces`: it began the tick with an impulse
    var _face_pushed: List[Bool]
    var _on_tiles: List[_LaysOn]  # in this tick
    var _laid: List[Tuple[Int, CellMark]]  # in this tick: `_cross_key` of a 3D body and a tile map, and a cell that its cross-section touches
    var _deep3: List[Int]  # 3D bodies that began this tick deep in a 2D one, and per plane the 2D bodies deep in a static 3D one
    var _deep2: List[List[Int]]

    def __init__(out self, gravity: Vec3):
        self.w3 = World[3](gravity)
        self.w3.max_mass_ratio = MIXED_MASS_RATIO
        self.planes = List[Plane3]()
        self.w2s = List[World[2]]()
        self.gravity = gravity
        self.entities = List[_Entity]()
        self.refused = 0
        self.cross = List[_Cross]()
        self.cross_points = List[_CrossPoint]()
        self.prev_cross = List[_Cross]()
        self.prev_cross_points = List[_CrossPoint]()
        self.prev_cross_index = Dict[Int, Int]()
        self.prev_faces = List[_Face]()
        self.plane_alive = List[Bool]()
        self.broadphase = True
        self.pair_tests = 0
        self.ties = List[_Tie]()
        self._tied = False
        self._tie_first3 = List[Int]()
        self._tie_first2 = List[List[Int]]()
        self._tie_next = List[Int]()
        self.prev_face_index = Dict[Int, Int]()
        self._woken = List[Tuple[Int, Int]]()
        self._lay3 = List[Bool]()
        self.joint_records = List[_JointRecord]()
        self._free_records = List[Int]()
        self._sweep_at = 64
        self.pending = List[_Request]()
        self.softs = List[Soft]()
        self.default = 0
        self.events_on = False
        self.events = List[ContactEvent]()
        self._sensed = List[Touch]()
        self._last = List[Touch]()
        self._last_dt = 1
        self._log = TouchLog()
        self.faces = List[_Face]()
        self.sweep_hits = 0
        self._landed = List[_Landed]()
        self._taken = List[_Taken]()
        self._grounds = List[Int]()
        self._cross_pushed = List[Bool]()
        self._face_pushed = List[Bool]()
        self._on_tiles = List[_LaysOn]()
        self._bounces = False
        self._laid = List[Tuple[Int, CellMark]]()
        self._deep3 = List[Int]()
        self._deep2 = List[List[Int]]()
        _ = self.add_plane(Plane3.xy(0))

    def add_plane(mut self, plane: Plane3) -> Int:
        """Another plane with its own 2D world; gravity acts on it with its
        in-plane components (row 13). 2D entities of different planes do not
        touch each other. Returns the plane's index."""
        self.planes.append(plane)
        self.plane_alive.append(True)
        var w2 = World[2](Vec2(dot(self.gravity, plane.u), dot(self.gravity, plane.v)))
        w2.max_mass_ratio = MIXED_MASS_RATIO
        self.w2s.append(w2^)
        return len(self.planes) - 1

    def _plane_ok(self, plane: Int) -> Bool:
        return plane >= 0 and plane < len(self.planes) and self.plane_alive[plane]

    def plane_count(self) -> Int:
        return len(self.planes)

    def default_plane(self) -> Int:
        """The plane `lower` and `request_lower` use when none is given:
        plane 0 (z = 0) until `set_default_plane`."""
        return self.default

    def set_default_plane(mut self, plane: Int) -> Bool:
        """Make `plane` the default, e.g. the plane the camera looks at
        (`Plane3.from_view`). Entities already 2D stay on their plane.
        False, and nothing changes, when the plane does not exist."""
        if not self._plane_ok(plane):
            return False
        self.default = plane
        return True

    def hull(mut self, var h: Hull3) -> Shape3:
        """A shape for `add_3d`, for as many bodies as wanted (`World.hull`)."""
        return self.w3.hull(h^)

    def mesh(mut self, var m: TriMesh) raises -> Shape3:
        """A shape for `add_3d`, static or kinematic (`World.mesh`). 2D bodies
        meet the line that their plane cuts from it, from both sides."""
        return self.w3.mesh(m^)

    def field(mut self, var h: HeightField) raises -> Shape3:
        """A shape for `add_3d`, static or kinematic (`World.field`). 2D
        bodies meet the line that their plane cuts from it, from outside of
        the ground."""
        return self.w3.field(h^)

    def add_3d(mut self, shape: Shape3, pos: Vec3, rot: Quat, motion: Motion, density: Real = 1) raises -> EntityId:
        var b = self.w3.add_body(shape, pos, rot, motion, density)
        var e = _Entity(3, b)
        e.shape = shape
        e.motion = motion
        if shape.is_ground():
            self._grounds.append(b.slot)
        self.entities.append(e)
        return EntityId(len(self.entities) - 1)

    def add_2d(
        mut self, shape: Poly2, pos: Vec2, rot: Rot2, motion: Motion, density: Real = 1, plane: Int = 0
    ) raises -> EntityId:
        """An entity made on a plane (plane coordinates). It cannot be
        raised to 3D."""
        if not self._plane_ok(plane):
            raise Error("MixedWorld.add_2d: no such plane")
        var b = self.w2s[plane].add_body(shape, pos, rot, motion, density)
        var e = _Entity(2, b)
        e.motion = motion
        e.plane = plane
        self.entities.append(e)
        return EntityId(len(self.entities) - 1)

    def dimension(self, id: EntityId) -> Int:
        """2 or 3; 0 for an id that names no entity."""
        if id.index < 0 or id.index >= len(self.entities):
            return 0
        return self.entities[id.index].dim

    def plane_of(self, id: EntityId) -> Int:
        """The plane a 2D entity is on; -1 for a 3D entity or an unknown id."""
        if id.index < 0 or id.index >= len(self.entities) or self.entities[id.index].dim != 2:
            return -1
        return self.entities[id.index].plane

    def body(self, id: EntityId) -> BodyId:
        """The entity's body in `w3` (dimension 3) or `w2s[plane_of(id)]`
        (dimension 2)."""
        return self.entities[id.index].body

    def _refuse(mut self, code: DimChange) -> DimChange:
        self.refused += 1
        self.w3.counters.incr(DIM_REQUEST_REFUSED)
        return code

    def lower(mut self, id: EntityId, on: Int = -1) raises -> DimChange:
        """3D -> 2D: replace the body by its shadow on plane `on` (the
        default plane when negative). Refused where the shadow would overlap
        a body, a section or a solid tile of the plane."""
        return self._lower_from(id, on, False)

    def lower_joined(mut self, id: EntityId, on: Int = -1) raises -> DimChange:
        """`lower` for the entity and everything joined to it, all or none."""
        return self._lower_from(id, on, True)

    def _lower_from(mut self, id: EntityId, on: Int, whole: Bool) raises -> DimChange:
        var plane = on if on >= 0 else self.default
        if id.index < 0 or id.index >= len(self.entities) or not self._plane_ok(plane):
            return self._refuse(DimChange.refused_invalid)
        var e = self.entities[id.index]
        if e.dim == 2:
            return DimChange.already
        if e.shape.is_ground():
            return self._refuse(DimChange.refused_invalid)
        if not self.w3.has_joints(e.body):
            return self._lower_group([id], plane)
        if not whole:
            return self._refuse(DimChange.refused_joints)
        var group = self.joined(id)
        if len(group) == 0:
            return self._refuse(DimChange.refused_joints)
        return self._lower_group(group, plane)

    def _lower_group(mut self, ids: List[EntityId], plane: Int) raises -> DimChange:
        """Everything is checked before anything changes."""
        var pl = self.planes[plane]
        var slots = List[Int](capacity=len(ids))
        for k in range(len(ids)):
            slots.append(self.entities[ids[k].index].body.slot)
        var plan = List[_Lowering](capacity=len(ids))
        for k in range(len(ids)):
            var e = self.entities[ids[k].index]
            var i = slots[k]
            var c = self.w3.c[i]
            var q = self.w3.q[i]
            var pc = pl.to_plane(c)
            var locks2 = _Locks()
            e.locks = _Locks(self.w3, i)
            if not _locks_down(e.locks, pl, locks2):
                return self._refuse(DimChange.refused_locks)
            e.surface = self.w3.surface[i]
            e.q_rel = pl.rel(q)
            var shadow = shadow_of(e.shape, e.q_rel)
            e.c2 = Vec2(pc[0], pc[1])
            var placed = shape_place[2](shadow, e.c2, Rot2.identity())
            var rules = _Rules(self.w3, i)
            if not rules.sensor:
                if self.w2s[plane].overlaps(placed) or self._overlaps_section(plane, placed, slots):
                    return self._refuse(DimChange.refused_overlap)
                if self._overlaps_tiles(plane, placed, Vec2(0, 0)):
                    return self._refuse(DimChange.refused_overlap)
                for o in range(k):
                    if plan[o].rules.sensor or self.w3._pass_each_other(slots[o], i):
                        continue
                    if _overlap[2](plan[o].placed, placed):
                        return self._refuse(DimChange.refused_overlap)
            var pv = pl.dir_to_plane(self.w3.v[i])
            var pw = pl.dir_to_plane(self.w3.w[i])
            e.z = pc[2]
            e.vz = pv[2]
            e.wx = pw[0]
            e.wy = pw[1]
            e.mass = self.w3.mass[i]
            e.inertia = self.w3.inertia[i]
            e.c3 = c
            e.q = q
            e.v3 = self.w3.v[i]
            e.w3 = self.w3.w[i]
            e.v2 = Vec2(pv[0], pv[1])
            e.w2 = pw[2]
            e.dim = 2
            e.plane = plane
            plan.append(_Lowering(ids[k].index, e, shadow, placed, locks2, rules, self.w3.force[i], self.w3.torque[i]))

        var records = self._take_joints(3, 0, slots)
        for k in range(len(plan)):
            var e = plan[k].e
            var b = self.w2s[plane].add_body_mass(
                plan[k].shadow, e.c2, Rot2.identity(), e.motion, e.mass, inertia_about_z(e.inertia, e.q_rel)
            )
            self.w2s[plane].v[b.slot] = e.v2
            self.w2s[plane].w[b.slot] = e.w2
            e.surface2 = self._put_rules(
                plane, b.slot, e.q_rel, plan[k].rules, plan[k].locks2, e.surface, plan[k].force, plan[k].torque
            )
            e.body = b
            self.w3._wake(slots[k])  # its island wakes (row 9)
            self.entities[plan[k].entity] = e
        # the last goes first, so that raising them gives each its slot again
        for k in reversed(range(len(plan))):
            self.w3.remove_body(BodyId(slots[k], self.w3.gen[slots[k]]))
        self._put_joints_down(records, plane, ids, slots)
        return DimChange.ok

    def _put_rules(
        mut self, plane: Int, j: Int, q_rel: Quat, rules: _Rules, locks: _Locks, surface: Vec3, force: Vec3, torque: Vec3
    ) -> Vec2:
        """Gives 2D body `j`, just made at angle 0, what its 3D body had.
        Returns its surface velocity."""
        var pl = self.planes[plane]
        rules.put(self.w2s[plane], j)
        locks.put(self.w2s[plane], j)
        var ps = q_rel.rotate(surface)
        var s2 = Vec2(ps[0], ps[1])
        if s2[0] != 0 or s2[1] != 0:
            self.w2s[plane].surface[j] = s2
            self.w2s[plane]._rich = True
        var pf = pl.dir_to_plane(force)
        self.w2s[plane].force[j] = Vec2(pf[0], pf[1])
        self.w2s[plane].torque[j] = dot(torque, pl.n)
        return s2

    def _surface3(self, e: _Entity) -> Vec3:
        """The surface velocity a lowered entity has in its 3D body's frame."""
        var s2 = self.w2s[e.plane].surface[e.body.slot]
        if s2[0] == e.surface2[0] and s2[1] == e.surface2[1]:
            return e.surface
        var ps = e.q_rel.rotate(e.surface)
        return e.q_rel.conjugate().rotate(Vec3(s2[0], s2[1], ps[2], 0))

    def _overlaps_section(self, plane: Int, placed: Poly2, ignore: List[Int]) raises -> Bool:
        """Does a 2D shape in plane coordinates penetrate the cross-section
        of a 3D body passing through that plane (slots `ignore` excepted)?
        Those cross-sections are on the plane too (row 5)."""
        return self._overlaps_section_on(self.planes[plane], placed, ignore, False)

    def _overlaps_section_on(self, pl: Plane3, placed: Poly2, ignore: List[Int], dynamic_only: Bool) raises -> Bool:
        var pb = placed.bounds()
        for i in range(len(self.w3.alive)):
            if not self.w3.alive[i] or self.w3.sensor[i]:
                continue
            if self.w3.shape[i].is_ground():
                # whatever moves it: nothing pushes a body out from deep in it
                if self._in_ground(pl, i, placed):
                    return True
                continue
            if dynamic_only and self.w3.motion[i] != Motion.dynamic:
                continue
            var pc = pl.to_plane(self.w3.c[i])
            var reach = _reach(self.w3.shape[i])
            if abs(pc[2]) >= reach or i in ignore:
                continue
            if pc[0] - reach > pb[1][0] or pc[0] + reach < pb[0][0] or pc[1] - reach > pb[1][1] or pc[1] + reach < pb[0][1]:
                continue
            var section = section_of(self.w3.shape[i], pl.rel(self.w3.q[i]), pc[2])
            if section.count == 0:
                continue
            var m = collide(placed, shape_place[2](section, Vec2(pc[0], pc[1]), Rot2.identity()), Real(0))
            for k in range(m.count):
                if m.point(k).separation < -LINEAR_SLOP:
                    return True
        return False

    def _in_ground(self, pl: Plane3, i: Int, placed: Poly2) -> Bool:
        """Does a 2D shape on a plane penetrate the section of the mesh or
        field i?"""
        var b = placed.bounds()
        var cut = GroundSection()
        cut.cut(self.w3.world_shape[i], CutPlane(pl.origin, pl.u, pl.v, pl.n), b[0], b[1])
        var mid = Vec2(0, 0)
        for k in range(placed.count):
            mid = mid + placed.vert(k) * (Real(1) / Real(placed.count))
        return cut.pierces(placed, mid, LINEAR_SLOP) or covers(self.w3.world_shape[i], pl.from_plane(mid[0], mid[1], 0))

    def _overlaps_tiles(self, plane: Int, placed: Poly2, by: Vec2) -> Bool:
        """Does a 2D shape in plane coordinates penetrate a solid cell or a
        slope of the plane's tile map, moved by `by`? One-way cells let through
        what is in them already."""
        if not self._has_tiles(plane):
            return False
        ref g = self.w2s[plane].tiles
        var at = shape_place[2](placed, Vec2(0, 0) - by, Rot2.identity())
        var b = at.bounds()
        var c0 = g.cell_of(b[0])
        var c1 = g.cell_of(b[1])
        for y in range(max(c0[1], 0), min(c1[1], g.height - 1) + 1):
            for x in range(max(c0[0], 0), min(c1[0], g.width - 1) + 1):
                var kind = g.get(x, y)
                if kind == Tile.empty or kind == Tile.one_way:
                    continue
                if _overlap[2](at, g.cell_shape(x, y)):
                    return True
        return False

    def _pose3(self, e: _Entity) -> _Pose3:
        """Where an entity lowered from 3D is in the world now: what
        `raise_up` gives it back."""
        var pl = self.planes[e.plane]
        var i = e.body.slot
        var c2 = self.w2s[e.plane].c[i]
        var r = self.w2s[e.plane].q[i]
        var v2 = self.w2s[e.plane].v[i]
        var wn = self.w2s[e.plane].w[i]
        var turned = r.c != 1 or r.s != 0
        var q = e.q
        var wx = e.wx
        var wy = e.wy
        if turned:
            # turned by the angle of r about the normal: half-angle from (cos, sin)
            var ch = sqrt(max((Real(1) + r.c) * Real(0.5), Real(0)))
            var sh = sqrt(max((Real(1) - r.c) * Real(0.5), Real(0)))
            if r.s < 0:
                sh = -sh
            q = pl.world(Quat(0, 0, sh, ch) * e.q_rel).normalized()
            wx = r.c * e.wx - r.s * e.wy
            wy = r.s * e.wx + r.c * e.wy
        # a quantity the 2D step did not change comes back with its old bits
        var pos = e.c3
        if c2[0] != e.c2[0] or c2[1] != e.c2[1]:
            pos = pl.from_plane(c2[0], c2[1], e.z)
        var vel = e.v3
        if v2[0] != e.v2[0] or v2[1] != e.v2[1]:
            vel = pl.dir_from_plane(v2[0], v2[1], e.vz)
        var ang = e.w3
        if turned or wn != e.w2:
            ang = pl.dir_from_plane(wx, wy, wn)
        return _Pose3(pos, q, vel, ang)

    def raise_up(mut self, id: EntityId) raises -> DimChange:
        """2D -> 3D for an entity that was lowered: the original shape and
        what was stored, turned by the angle it turned on the plane."""
        return self._raise_from(id, False)

    def raise_joined(mut self, id: EntityId) raises -> DimChange:
        """`raise_up` for the entity and everything joined to it, all or
        none. A joint made in 2D has no 3D form: refused
        (`DimChange.refused_native_2d`)."""
        return self._raise_from(id, True)

    def _raise_from(mut self, id: EntityId, whole: Bool) raises -> DimChange:
        if id.index < 0 or id.index >= len(self.entities):
            return self._refuse(DimChange.refused_invalid)
        var e = self.entities[id.index]
        if e.dim == 3:
            return DimChange.already
        if e.native == 2:
            return self._refuse(DimChange.refused_native_2d)
        if not self.w2s[e.plane].has_joints(e.body):
            return self._raise_group([id], e.plane)
        if not whole:
            return self._refuse(DimChange.refused_joints)
        var group = self.joined(id)
        if len(group) == 0:
            return self._refuse(DimChange.refused_joints)
        for k in range(len(group)):
            if self.entities[group[k].index].native == 2:
                return self._refuse(DimChange.refused_native_2d)
        if self._has_flat_joint(e.plane, group):
            return self._refuse(DimChange.refused_native_2d)
        return self._raise_group(group, e.plane)

    def _raise_group(mut self, ids: List[EntityId], plane: Int) raises -> DimChange:
        var pl = self.planes[plane]
        var slots = List[Int](capacity=len(ids))
        for k in range(len(ids)):
            slots.append(self.entities[ids[k].index].body.slot)
        var plan = List[_Raising](capacity=len(ids))
        for k in range(len(ids)):
            var e = self.entities[ids[k].index]
            var i = slots[k]
            var locks = _Locks()
            if not _locks_up(e.locks, _Locks(self.w2s[plane], i), pl, locks):
                return self._refuse(DimChange.refused_locks)
            var p3 = self._pose3(e)
            var placed = shape_place[3](e.shape, p3.pos, p3.q)
            if not self.w2s[plane].sensor[i]:
                if self.w3.overlaps(placed):
                    return self._refuse(DimChange.refused_occupied)
                for o in range(k):
                    if self.w2s[plane].sensor[slots[o]] or self.w2s[plane]._pass_each_other(slots[o], i):
                        continue
                    if _overlap[3](plan[o].placed, placed):
                        return self._refuse(DimChange.refused_occupied)
            plan.append(_Raising(ids[k].index, p3, placed, locks))

        var records = self._take_joints(2, plane, slots)
        for k in range(len(plan)):
            var e = self.entities[plan[k].entity]
            var i = slots[k]
            var b = self.w3.add_body_mass(e.shape, plan[k].p3.pos, plan[k].p3.q, e.motion, e.mass, e.inertia)
            self.w3.v[b.slot] = plan[k].p3.vel
            self.w3.w[b.slot] = plan[k].p3.ang
            _Rules(self.w2s[plane], i).put(self.w3, b.slot)
            plan[k].locks.put(self.w3, b.slot)
            var surface = self._surface3(e)
            if dot(surface, surface) > 0:
                self.w3.surface[b.slot] = surface
                self.w3._rich = True
            var f2 = self.w2s[plane].force[i]
            self.w3.force[b.slot] = pl.dir_from_plane(f2[0], f2[1], 0)
            self.w3.torque[b.slot] = pl.n * self.w2s[plane].torque[i]
            self.w2s[plane]._wake(i)
            e.body = b
            e.dim = 3
            self.entities[plan[k].entity] = e
        for k in reversed(range(len(plan))):
            self.w2s[plane].remove_body(BodyId(slots[k], self.w2s[plane].gen[slots[k]]))
        for k in range(len(records)):
            var r = self.joint_records[records[k][0]].copy()
            var j = joint_up(r.full, r.start, records[k][1], r.sign, pl.u, pl.v, pl.n)
            j.a = self._moved_slot(ids, slots, records[k][1].a)
            j.b = self._moved_slot(ids, slots, records[k][1].b)
            self.joint_records[records[k][0]].at = self.w3._put_joint(j^)
            self.joint_records[records[k][0]].dim = 3
        return DimChange.ok

    # ------------------------------------------------------------------
    # joints

    def add_joint(mut self, a: EntityId, b: EntityId, d: JointDef[3]) raises -> MixedJointId:
        """Joins two 3D entities; `d` in world coordinates."""
        _ = self._checked_pair(a, b, 3)
        return self._record(3, 0, self.w3.add_joint(self.body(a), self.body(b), d))

    def add_joint(mut self, a: EntityId, b: EntityId, d: JointDef[2]) raises -> MixedJointId:
        """Joins two entities on one plane; `d` in the plane's coordinates."""
        var plane = self._checked_pair(a, b, 2)
        return self._record(2, plane, self.w2s[plane].add_joint(self.body(a), self.body(b), d))

    def _checked_pair(self, a: EntityId, b: EntityId, dim: Int) raises -> Int:
        if self.dimension(a) != dim or self.dimension(b) != dim or self.plane_of(a) != self.plane_of(b):
            raise Error("MixedWorld.add_joint: both entities must be " + String(dim) + "D, and on one plane")
        return self.plane_of(a)

    def _record(mut self, dim: Int, plane: Int, at: JointId) -> MixedJointId:
        if len(self._free_records) == 0 and len(self.joint_records) >= self._sweep_at:
            for k in range(len(self.joint_records)):
                if self.joint_records[k].used and not self._joint_lives(k):
                    self._free_record(k)
            self._sweep_at = max(64, 2 * (len(self.joint_records) - len(self._free_records)))
        var r = _JointRecord(True, 0, dim, dim, plane, at, Joint[3](), Joint[2](), 1)
        if len(self._free_records) == 0:
            self.joint_records.append(r^)
            return MixedJointId(len(self.joint_records) - 1, 0)
        var k = self._free_records.pop()
        r.gen = self.joint_records[k].gen + 1
        self.joint_records[k] = r^
        return MixedJointId(k, self.joint_records[k].gen)

    def _free_record(mut self, k: Int):
        self.joint_records[k].used = False
        self._free_records.append(k)

    def _joint_lives(self, k: Int) -> Bool:
        if self.joint_records[k].dim == 3:
            return self.w3.joint_is_valid(self.joint_records[k].at)
        return self.w2s[self.joint_records[k].plane].joint_is_valid(self.joint_records[k].at)

    def joint_is_valid(self, id: MixedJointId) -> Bool:
        """False once the joint was removed or broke."""
        if id.slot < 0 or id.slot >= len(self.joint_records) or self.joint_records[id.slot].gen != id.gen:
            return False
        return self.joint_records[id.slot].used and self._joint_lives(id.slot)

    def _checked_joint(self, id: MixedJointId, what: String) raises -> Int:
        if not self.joint_is_valid(id):
            raise Error("MixedWorld." + what + ": invalid, broken or removed joint")
        return id.slot

    def remove_joint(mut self, id: MixedJointId) raises:
        var k = self._checked_joint(id, "remove_joint")
        if self.joint_records[k].dim == 3:
            self.w3.remove_joint(self.joint_records[k].at)
        else:
            self.w2s[self.joint_records[k].plane].remove_joint(self.joint_records[k].at)
        self._free_record(k)

    def set_joint_drives(mut self, id: MixedJointId, travel: AxisDrive, angle: AxisDrive) raises:
        """`World.set_joint_drives`, in the sense the joint was made with.
        Raises for a coordinate the joint does not have on its plane."""
        var k = self._checked_joint(id, "set_joint_drives")
        if self.joint_records[k].dim == 3:
            self.w3.set_joint_drives(self.joint_records[k].at, travel, angle)
        else:
            if self.joint_records[k].native == 3 and len(self.joint_records[k].full.axes) > 0:
                raise Error("MixedWorld.set_joint_drives: this joint is set axis by axis: use set_joint_axis")
            var turned = angle if self.joint_records[k].sign > 0 else angle.flipped()
            if self.joint_records[k].sign == 0:
                # the angle on the plane is another one, with limits of its own
                if angle.acts():
                    raise Error("MixedWorld.set_joint_drives: on its plane the joint has no such free coordinate")
                turned = self.w2s[self.joint_records[k].plane].joints[self.joint_records[k].at.slot].angle
            self.w2s[self.joint_records[k].plane].set_joint_drives(self.joint_records[k].at, travel, turned)

    def set_joint_axis(mut self, id: MixedJointId, axis: Int, drive: AxisDrive) raises:
        """`World.set_joint_axis`. Raises for a 3D joint while it is on a
        plane: raise its entities first."""
        var k = self._checked_joint(id, "set_joint_axis")
        if self.joint_records[k].dim != self.joint_records[k].native:
            raise Error("MixedWorld.set_joint_axis: the joint is on a plane")
        if self.joint_records[k].dim == 3:
            self.w3.set_joint_axis(self.joint_records[k].at, axis, drive)
        else:
            self.w2s[self.joint_records[k].plane].set_joint_axis(self.joint_records[k].at, axis, drive)

    def joint_coordinates(self, id: MixedJointId) raises -> Tuple[Real, Real]:
        """`World.joint_coordinates`, in the sense the joint was made with."""
        var k = self._checked_joint(id, "joint_coordinates")
        if self.joint_records[k].dim == 3:
            return self.w3.joint_coordinates(self.joint_records[k].at)
        var q = self.w2s[self.joint_records[k].plane].joint_coordinates(self.joint_records[k].at)
        return (q[0], q[1] * self.joint_records[k].sign)

    def joint_error(self, id: MixedJointId) raises -> Real:
        var k = self._checked_joint(id, "joint_error")
        if self.joint_records[k].dim == 3:
            return self.w3.joint_error(self.joint_records[k].at)
        return self.w2s[self.joint_records[k].plane].joint_error(self.joint_records[k].at)

    def joint_turn_error(self, id: MixedJointId) raises -> Real:
        var k = self._checked_joint(id, "joint_turn_error")
        if self.joint_records[k].dim == 3:
            return self.w3.joint_turn_error(self.joint_records[k].at)
        return self.w2s[self.joint_records[k].plane].joint_turn_error(self.joint_records[k].at)

    def joined(self, id: EntityId) -> List[EntityId]:
        """The entity and all that joints connect it to, directly or through
        others, by index. Empty for an unknown id, or when a joint leads to a
        body that is no entity."""
        var out = List[EntityId]()
        var dim = self.dimension(id)
        if dim == 0:
            return out^
        var plane = self.plane_of(id)
        var pairs = List[Tuple[Int, Int]]()
        if dim == 3:
            _living_pairs[3](self.w3, pairs)
        else:
            _living_pairs[2](self.w2s[plane], pairs)
        var seen = Dict[Int, Bool]()
        seen[self.entities[id.index].body.slot] = True
        var again = len(pairs) > 0
        while again:
            again = False
            for k in range(len(pairs)):
                var a = pairs[k][0]
                var b = pairs[k][1]
                if (a in seen) != (b in seen):
                    seen[a] = True
                    seen[b] = True
                    again = True
        for ei in range(len(self.entities)):
            var e = self.entities[ei]
            if e.dim != dim or (dim == 2 and e.plane != plane) or e.body.slot not in seen:
                continue
            if self.w3.is_valid(e.body) if dim == 3 else self.w2s[plane].is_valid(e.body):
                out.append(EntityId(ei))
        if len(out) != len(seen):
            out.clear()
        return out^

    def _records_of(self, dim: Int, plane: Int) -> Dict[Int, Int]:
        """Joint slot in that world -> its record."""
        var out = Dict[Int, Int]()
        for k in range(len(self.joint_records)):
            ref r = self.joint_records[k]
            if r.used and r.dim == dim and (dim == 3 or r.plane == plane) and self._joint_lives(k):
                out[r.at.slot] = k
        return out^

    def _has_flat_joint(self, plane: Int, ids: List[EntityId]) -> Bool:
        """Has one of these entities a joint that was made on the plane?"""
        var records = self._records_of(2, plane)
        for k in range(len(self.w2s[plane].joints)):
            ref j = self.w2s[plane].joints[k]
            if not j.alive:
                continue
            var r = records.get(k, -1)
            if r >= 0 and self.joint_records[r].native == 3:
                continue
            for i in range(len(ids)):
                var slot = self.entities[ids[i].index].body.slot
                if j.a == slot or j.b == slot:
                    return True
        return False

    def _take_joints(mut self, dim: Int, plane: Int, slots: List[Int]) -> List[Tuple[Int, Joint[2]]]:
        """Takes the joints of these bodies out of their world. Returns, by
        record, the record and (from a plane) the joint; from 3D the joint is
        in the record's `full`. A 3D joint made without `add_joint` gets a
        record here."""
        var out = List[Tuple[Int, Joint[2]]]()
        var n = len(self.w3.joints) if dim == 3 else len(self.w2s[plane].joints)
        if n == 0:
            return out^
        var records = self._records_of(dim, plane)
        var taken = List[Tuple[Int, Int]]()  # record, joint slot
        for k in range(n):
            var alive = self.w3.joints[k].alive if dim == 3 else self.w2s[plane].joints[k].alive
            if not alive or (self.w3.joints[k].a if dim == 3 else self.w2s[plane].joints[k].a) not in slots:
                continue
            var r = records.get(k, -1)
            if r < 0:
                r = self._record(dim, plane, JointId(k, self.w3.joints[k].gen if dim == 3 else self.w2s[plane].joints[k].gen)).slot
            taken.append((r, k))
        # by record: in both dimensions the joints are then solved in one order
        for i in range(1, len(taken)):
            var k = i
            while k > 0 and taken[k - 1][0] > taken[k][0]:
                taken.swap_elements(k - 1, k)
                k -= 1
        for i in range(len(taken)):
            var r = taken[i][0]
            if dim == 3:
                self.joint_records[r].full = self.w3.joints[taken[i][1]].copy()
                out.append((r, Joint[2]()))
            else:
                out.append((r, self.w2s[plane].joints[taken[i][1]].copy()))
        for i in reversed(range(len(taken))):
            if dim == 3:
                self.w3._drop_joint(taken[i][1])
            else:
                self.w2s[plane]._drop_joint(taken[i][1])
        return out^

    def _moved_slot(self, ids: List[EntityId], slots: List[Int], old: Int) -> Int:
        """Where the body that was in slot `old` is now."""
        for k in range(len(slots)):
            if slots[k] == old:
                return self.entities[ids[k].index].body.slot
        return -1

    def _put_joints_down(
        mut self, records: List[Tuple[Int, Joint[2]]], plane: Int, ids: List[EntityId], slots: List[Int]
    ):
        """The 3D joints in the records' `full`, whose bodies had `slots`, as
        joints of plane `plane`, on which their entities just got new bodies."""
        var pl = self.planes[plane]
        for k in range(len(records)):
            var r = records[k][0]
            var ea = -1
            var eb = -1
            for i in range(len(slots)):
                if slots[i] == self.joint_records[r].full.a:
                    ea = ids[i].index
                elif slots[i] == self.joint_records[r].full.b:
                    eb = ids[i].index
            var a = self.entities[ea]
            var b = self.entities[eb]
            var down = joint_down(
                self.joint_records[r].full,
                Vec3(a.c2[0], a.c2[1], a.z, 0),
                a.q_rel,
                Vec3(b.c2[0], b.c2[1], b.z, 0),
                b.q_rel,
                pl.origin,
                pl.u,
                pl.v,
                pl.n,
            )
            var j = down[0].copy()
            j.a = a.body.slot
            j.b = b.body.slot
            self.joint_records[r].start = j.copy()
            self.joint_records[r].sign = down[1]
            self.joint_records[r].dim = 2
            self.joint_records[r].plane = plane
            self.joint_records[r].at = self.w2s[plane]._put_joint(j^)

    def position3(self, id: EntityId) -> Vec3:
        """The entity's centre in the world: what `raise_up` would give a
        lowered one; for one made in 2D the point of the plane."""
        var e = self.entities[id.index]
        if e.dim == 3:
            return self.w3.c[e.body.slot]
        if e.native == 3:
            return self._pose3(e).pos
        var c = self.w2s[e.plane].c[e.body.slot]
        return self.planes[e.plane].from_plane(c[0], c[1], 0)

    def move_plane(mut self, plane: Int, to: Plane3) raises -> DimChange:
        """Puts plane `plane` at `to` (another origin, another direction, or
        both). Its entities stay where they are in the world and are
        projected onto the new place: an entity lowered from 3D gets the
        shadow of its 3D shape there (and is raised later to where it is in
        the world, not to where the plane went), an entity made in 2D keeps
        its shape and angle and its centre is projected, and so does the
        tile map. If two of them would then overlap, or one would overlap a
        cell of the map or the new plane's section of a moving 3D body, a mesh
        or a height field, the move is refused and nothing changes. Sliding
        the origin within the plane only renumbers coordinates and is never
        refused. 3D joints are lowered anew; a joint made on the plane
        refuses the move (`DimChange.refused_joints`): the distance between what it
        joins would change."""
        if not self._plane_ok(plane):
            return self._refuse(DimChange.refused_invalid)
        for k in range(3):
            if not (isfinite(to.origin[k]) and isfinite(to.u[k]) and isfinite(to.v[k]) and isfinite(to.n[k])):
                return self._refuse(DimChange.refused_invalid)
        var old = self.planes[plane]
        var same_set = dot(to.origin - old.origin, old.n) == 0
        for k in range(3):
            if to.u[k] != old.u[k] or to.v[k] != old.v[k] or to.n[k] != old.n[k]:
                same_set = False
        if same_set:
            # the same plane with another origin: every coordinate shifts by one vector, nothing else changes
            var d3 = to.to_plane(old.origin)
            var d = Vec2(d3[0], d3[1])
            for ei in range(len(self.entities)):
                var e = self.entities[ei]
                if e.dim == 2 and e.plane == plane and not self.w2s[plane]._shape_fits(e.body.slot):
                    self.w2s[plane]._leave(e.body.slot)  # written to since the last step
            for ei in range(len(self.entities)):
                var e = self.entities[ei]
                if e.dim != 2 or e.plane != plane:
                    continue
                var j = e.body.slot
                var unmoved = self.w2s[plane].c[j][0] == e.c2[0] and self.w2s[plane].c[j][1] == e.c2[1]
                self.w2s[plane]._shift(j, d)
                if e.native == 3 and unmoved:
                    e.c2 = self.w2s[plane].c[j]  # still "not moved by the 2D step": raised with its old bits
                    self.entities[ei] = e
            self.planes[plane] = to
            self.w2s[plane]._shift_map(d)
            return DimChange.ok
        var on = List[EntityId]()
        var slots = List[Int]()
        for ei in range(len(self.entities)):
            if self.entities[ei].dim == 2 and self.entities[ei].plane == plane:
                on.append(EntityId(ei))
                slots.append(self.entities[ei].body.slot)
        if self._has_flat_joint(plane, on):
            return self._refuse(DimChange.refused_joints)
        var moved = List[_Moved]()
        for ei in range(len(self.entities)):
            var e = self.entities[ei]
            if e.dim != 2 or e.plane != plane:
                continue
            var j = e.body.slot
            var is_static = self.w2s[plane].motion[j] == Motion.static
            if e.native == 3:
                var p3 = self._pose3(e)
                var pc = to.to_plane(p3.pos)
                var q_rel = to.rel(p3.q)
                var shadow = shadow_of(e.shape, q_rel)
                var pos = Vec2(pc[0], pc[1])
                var pv = to.dir_to_plane(p3.vel)
                var locks3 = _Locks()
                var locks2 = _Locks()
                if not _locks_up(e.locks, _Locks(self.w2s[plane], j), old, locks3) or not _locks_down(locks3, to, locks2):
                    return self._refuse(DimChange.refused_locks)
                var f2 = self.w2s[plane].force[j]
                moved.append(
                    _Moved(
                        ei,
                        True,
                        shadow,
                        shape_place[2](shadow, pos, Rot2.identity()),
                        pos,
                        Vec2(pv[0], pv[1]),
                        is_static,
                        p3,
                        q_rel,
                        _Rules(self.w2s[plane], j),
                        locks3,
                        locks2,
                        self._surface3(e),
                        old.dir_from_plane(f2[0], f2[1], 0),
                        old.n * self.w2s[plane].torque[j],
                    )
                )
            else:
                var c = self.w2s[plane].c[j]
                var v = self.w2s[plane].v[j]
                var pc = to.to_plane(old.from_plane(c[0], c[1], 0))
                var pv = to.dir_to_plane(old.dir_from_plane(v[0], v[1], 0))
                var pos = Vec2(pc[0], pc[1])
                var origin = pos - self.w2s[plane].q[j].rotate(self.w2s[plane].local_center[j])
                moved.append(
                    _Moved(
                        ei,
                        False,
                        self.w2s[plane].shape[j],
                        shape_place[2](self.w2s[plane].shape[j], origin, self.w2s[plane].q[j]),
                        pos,
                        Vec2(pv[0], pv[1]),
                        is_static,
                        _Pose3(Vec3(0, 0, 0, 0), Quat.identity(), Vec3(0, 0, 0, 0), Vec3(0, 0, 0, 0)),
                        Quat.identity(),
                        _Rules(self.w2s[plane], j),
                        _Locks(),
                        _Locks(),
                        Vec3(0, 0, 0, 0),
                        Vec3(0, 0, 0, 0),
                        Vec3(0, 0, 0, 0),
                    )
                )
        var map_by = Vec2(0, 0)
        if self._has_tiles(plane):
            ref g = self.w2s[plane].tiles
            var mid = g.origin + Vec2(Real(g.width), Real(g.height)) * (g.cell * Real(0.5))
            var there = to.to_plane(old.from_plane(mid[0], mid[1], 0))
            map_by = Vec2(there[0], there[1]) - mid
        if not same_set:
            for a in range(len(moved)):
                var ba = moved[a].placed.bounds()
                if moved[a].rules.sensor:
                    continue
                if not moved[a].is_static and self._overlaps_tiles(plane, moved[a].placed, map_by):
                    return self._refuse(DimChange.refused_overlap)
                if not moved[a].is_static and self._overlaps_section_on(to, moved[a].placed, List[Int](), True):
                    return self._refuse(DimChange.refused_overlap)
                for b in range(a + 1, len(moved)):
                    if moved[b].rules.sensor or (moved[a].is_static and moved[b].is_static):
                        continue
                    if self.w2s[plane]._pass_each_other(slots[a], slots[b]):
                        continue
                    var bb = moved[b].placed.bounds()
                    if bb[0][0] > ba[1][0] or bb[1][0] < ba[0][0] or bb[0][1] > ba[1][1] or bb[1][1] < ba[0][1]:
                        continue
                    var m = collide(moved[a].placed, moved[b].placed, Real(0))
                    for k in range(m.count):
                        if m.point(k).separation < -LINEAR_SLOP:
                            return self._refuse(DimChange.refused_overlap)
        # commit: lowered entities get a new body (their shadow changed), the others move in place
        var records = self._take_joints(2, plane, slots)
        for k in range(len(records)):
            ref r = self.joint_records[records[k][0]]
            r.full = joint_up(r.full, r.start, records[k][1], r.sign, old.u, old.v, old.n)
            r.full.a = records[k][1].a
            r.full.b = records[k][1].b
        self.planes[plane] = to
        for k in range(len(moved)):
            if moved[k].lowered:
                self.w2s[plane].remove_body(self.entities[moved[k].entity].body)
        for k in range(len(moved)):
            var mv = moved[k].copy()
            var e = self.entities[mv.entity]
            if mv.lowered:
                var pc = to.to_plane(mv.p3.pos)
                var pv = to.dir_to_plane(mv.p3.vel)
                var pw = to.dir_to_plane(mv.p3.ang)
                e.z = pc[2]
                e.q_rel = mv.q_rel
                e.vz = pv[2]
                e.wx = pw[0]
                e.wy = pw[1]
                e.c3 = mv.p3.pos
                e.q = mv.p3.q
                e.v3 = mv.p3.vel
                e.w3 = mv.p3.ang
                e.c2 = mv.pos
                e.v2 = mv.vel
                e.w2 = pw[2]
                var nb = self.w2s[plane].add_body_mass(mv.shape, mv.pos, Rot2.identity(), e.motion, e.mass, inertia_about_z(e.inertia, mv.q_rel))
                self.w2s[plane].v[nb.slot] = e.v2
                self.w2s[plane].w[nb.slot] = e.w2
                e.locks = mv.locks3
                e.surface = mv.surface
                e.surface2 = self._put_rules(plane, nb.slot, mv.q_rel, mv.rules, mv.locks2, mv.surface, mv.force, mv.torque)
                e.body = nb
                self.entities[mv.entity] = e
            else:
                var j = e.body.slot
                self.w2s[plane].c[j] = mv.pos
                self.w2s[plane].c0[j] = mv.pos
                self.w2s[plane].v[j] = mv.vel
                self.w2s[plane]._refresh_shape(j)
                if not same_set and not mv.is_static:
                    self.w2s[plane]._wake(j)
        self._put_joints_down(records, plane, on, slots)
        self.w2s[plane].gravity = Vec2(dot(self.gravity, to.u), dot(self.gravity, to.v))
        self._forget_contacts(plane)
        self.w2s[plane]._shift_map(map_by)
        self.w2s[plane]._new_map = self.w2s[plane]._new_map or self._has_tiles(plane)
        return DimChange.ok

    def _forget_contacts(mut self, plane: Int):
        """Drops last tick's 3D-2D contacts of `plane`, which goes elsewhere.
        The 3D bodies that had one are not at rest any more; those asleep on a
        body of the plane have a tie, which the next step breaks."""
        var kept = 0
        for k in range(len(self.cross)):
            if self.cross[k].plane == plane:
                self.w3._wake(self.cross[k].a)
            else:
                self.cross[kept] = self.cross[k]
                kept += 1
        self.cross.shrink(kept)
        kept = 0
        for k in range(len(self.faces)):
            if self.faces[k].plane == plane:
                self.w3._wake(self.faces[k].a)
            else:
                self.faces[kept] = self.faces[k]
                kept += 1
        self.faces.shrink(kept)

    def remove_plane(mut self, plane: Int) raises -> DimChange:
        """Takes plane `plane` away. Its entities lowered from 3D are raised
        first; if the place of one of them is taken nothing changes
        (`DimChange.refused_occupied`). The default plane and a plane with entities
        made in 2D on it are refused (`DimChange.refused_in_use`): move or change
        the default, or remove those entities, first. The index is not used
        again."""
        if not self._plane_ok(plane):
            return self._refuse(DimChange.refused_invalid)
        if plane == self.default:
            return self._refuse(DimChange.refused_in_use)
        var on = List[Int]()
        for ei in range(len(self.entities)):
            var e = self.entities[ei]
            if e.dim != 2 or e.plane != plane:
                continue
            if e.native == 2:
                return self._refuse(DimChange.refused_in_use)
            var p3 = self._pose3(e)
            if not self.w2s[plane].sensor[e.body.slot] and self.w3.overlaps(shape_place[3](e.shape, p3.pos, p3.q)):
                return self._refuse(DimChange.refused_occupied)
            on.append(ei)
        for k in range(len(on)):
            var r = self.raise_joined(EntityId(on[k]))
            if r != DimChange.ok and r != DimChange.already:  # already: raised with one before it
                # two of them would overlap each other in 3D, or a joint was
                # made on the plane: put back what was raised
                for b in range(k):
                    _ = self.lower_joined(EntityId(on[b]), plane)
                return r
        self.plane_alive[plane] = False
        self.w2s[plane].set_tiles(TileGrid2())
        return DimChange.ok

    def request_lower(mut self, id: EntityId, on: Int = -1):
        """Ask for `lower(id, on)` when the next `step` starts (row 9). The
        default plane is the one at the time of the request."""
        self.pending.append(_Request(id.index, 2, on if on >= 0 else self.default, False))

    def request_raise(mut self, id: EntityId):
        """Ask for `raise_up(id)` when the next `step` starts."""
        self.pending.append(_Request(id.index, 3, 0, False))

    def request_lower_joined(mut self, id: EntityId, on: Int = -1):
        """Ask for `lower_joined(id, on)` when the next `step` starts."""
        self.pending.append(_Request(id.index, 2, on if on >= 0 else self.default, True))

    def request_raise_joined(mut self, id: EntityId):
        self.pending.append(_Request(id.index, 3, 0, True))

    def pending_count(self) -> Int:
        """Requests waiting for the next `step`."""
        return len(self.pending)

    def last_result(self, id: EntityId) -> Optional[DimChange]:
        """Result of the entity's last applied request; None when it had
        none (or the id is unknown)."""
        if id.index < 0 or id.index >= len(self.entities):
            return None
        return self.entities[id.index].last

    def _apply_pending(mut self):
        # in the order asked; a refused request is not retried
        for k in range(len(self.pending)):
            var r = self.pending[k]
            var code: DimChange
            var id = EntityId(r.index)
            var group = self.joined(id) if r.joined else List[EntityId]()
            try:
                if r.dim == 2:
                    code = self.lower_joined(id, r.plane) if r.joined else self.lower(id, r.plane)
                else:
                    code = self.raise_joined(id) if r.joined else self.raise_up(id)
            except:
                code = self._refuse(DimChange.refused_invalid)
            for g in range(len(group)):
                self.entities[group[g].index].last = code
            if r.index >= 0 and r.index < len(self.entities):
                self.entities[r.index].last = code
        self.pending.clear()

    def face_contact_count(self) -> Int:
        """Points where a 3D body is held by a 2D entity along a plane's
        normal this tick."""
        return len(self.faces)

    def cross_contact_count(self) -> Int:
        """3D-2D contacts found by the last `step`, all planes."""
        return len(self.cross)

    # ------------------------------------------------------------------
    # which 3D and 2D bodies meet

    def _filter_ok(self, pk: Int, i: Int, j: Int) -> Bool:
        """The collision filter between 3D body i and 2D body j."""
        return (self.w3.category[i] & self.w2s[pk].mask[j]) != 0 and (self.w2s[pk].category[j] & self.w3.mask[i]) != 0

    def _slice(self, pk: Int, i: Int, dt: Real) -> _Slice:
        """How 3D body i can meet the 2D bodies of plane pk in this tick."""
        var pl = self.planes[pk]
        var pc = pl.to_plane(self.w3.c[i])
        var side = ABOVE if pc[2] > 0 else BELOW
        var out = _Slice(pk, i, False, False, 0, 0, 0, pc, side, Poly2(), Vec2(0, 0), Vec2(0, 0), Real.max)
        if self.w3.shape[i].is_ground():
            var b = self.w3.world_shape[i].bounds()
            var half = (b[1] - b[0]) * Real(0.5)
            var off = pl.to_plane((b[0] + b[1]) * Real(0.5))
            out.across = abs(off[2]) <= dot(half, abs(pl.n)) + LINEAR_SLOP
            var pv = pl.dir_to_plane(self.w3.v[i])
            out.v = Vec2(pv[0], pv[1])
            return out
        var zone = self.w3.sensor[i]
        var lies = not zone and self.w3.motion[i] == Motion.dynamic
        var far = abs(pc[2])
        var reach = _reach(self.w3.shape[i])
        ref ws = self.w3.world_shape[i]
        var ext = _extent(ws, _toward(pl.n, pc[2]))
        if far < reach and (zone or ext - far >= FACE_DEPTH or (lies and ext > far and (self._stood(pk, i) or self._stays_in(pk, i, pc[2])))):
            var section: Poly2
            try:
                section = section_of(self.w3.shape[i], pl.rel(self.w3.q[i]), pc[2])
            except:
                return out
            if section.count == 0:
                return out
            out.across = True
            out.placed = shape_place[2](section, Vec2(pc[0], pc[1]), Rot2.identity())
            var pv = pl.dir_to_plane(self.w3.v[i])
            out.v = Vec2(pv[0], pv[1])
            if lies:
                var g = self.w3.gravity
                var down = dot(g, pl.n)
                out.aside = Real(2) * down * down <= dot(g, g)
                out.comes = pv[2] if abs(pv[2]) > _COMES else 0
                if not out.aside or out.comes != 0 or (i < len(self._lay3) and self._lay3[i]):
                    out.sides = _shallow_sides(ws, pl.n, pc[2], i < len(self._lay3) and self._lay3[i])
                # one whose centre is in the plane and moves in it stays in it, as a 2D body does
                if out.aside and self.w3.shape[i].kind != ShapeKind.sphere:
                    var turn = cross(self.w3.w[i], pl.n)
                    if sqrt(dot(turn, turn)) * reach > _COMES:
                        out.tips = _shallow_sides(ws, pl.n, pc[2], False)
        elif lies and pc[2] != 0 and far - ext > -FACE_DEPTH:
            # no point of it can be nearer than this at the end of the tick
            var w = self.w3.w[i]
            var down = dot(self.w3.v[i], pl.n) * (Real(1) if side == ABOVE else Real(-1)) - sqrt(dot(w, w)) * reach
            if far - ext + min(down, Real(0)) * dt <= SPECULATIVE + Real(1e-3):
                # the centre of a thin one that is pressed in passes the plane first: it still lies where it lay
                out.sides = ABOVE | BELOW if i < len(self._lay3) and self._lay3[i] else side
        if out.sides | out.tips != 0:
            out.half = Vec2(_either(ws, pl.u), _either(ws, pl.v)) + LINEAR_SLOP
        return out

    def _stays_in(self, pk: Int, i: Int, z: Real) -> Bool:
        """Does the plane cut 3D body i, its centre at height z, and does the
        body stay in it? With gravity in the plane and no speed along the
        normal nothing takes it out, and it did not lie on the side of
        anything there. A thin plate that hopped while it was parallel to the
        plane touched nothing for one tick, and counted as lying on the side
        of the floor when it came back."""
        var g = self.w3.gravity
        var n = self.planes[pk].n
        var down = dot(g, n)
        if dot(g, g) == 0 or Real(2) * down * down > dot(g, g) or abs(dot(self.w3.v[i], n)) > _COMES:
            return False
        return not (i < len(self._lay3) and self._lay3[i]) and _extent(self.w3.world_shape[i], _toward(n, z)) > abs(z)

    def _stood(self, pk: Int, i: Int) -> Bool:
        """Was 3D body i held with its cross-section in the last tick, on a
        plane that gravity does not press it on? Then it stands for as long as
        the plane cuts it. A plate less than two `FACE_DEPTH` thick that turned
        until it was parallel to the plane counted as lying on the side of the
        floor that it stood on, and was pushed out of the plane."""
        var g = self.w3.gravity
        var down = dot(g, self.planes[pk].n)
        if Real(2) * down * down > dot(g, g):
            return False
        # the rows are in the order of their keys
        var key = _cross_key(pk, i, 0)
        var a = 0
        var b = len(self.prev_cross)
        while a < b:
            var mid = (a + b) // 2
            if _cross_key(self.prev_cross[mid].plane, self.prev_cross[mid].a, self.prev_cross[mid].b) < key:
                a = mid + 1
            else:
                b = mid
        if a >= len(self.prev_cross):
            return False
        ref c = self.prev_cross[a]
        return c.plane == pk and c.a == i and c.gen_a == self.w3.gen[i]

    def _footprint(self, s: _Slice, fast: Real, dt: Real) -> AABB[2]:
        """Where in its plane a 2D body no faster than `fast` has to be for
        the 3D body of `s` to meet it in this tick."""
        if self.w3.shape[s.a].is_ground():
            var pl = self.planes[s.plane]
            var b = self.w3.world_shape[s.a].bounds()
            var half = (b[1] - b[0]) * Real(0.5)
            var mid = pl.to_plane((b[0] + b[1]) * Real(0.5))
            var r = Vec2(dot(half, abs(pl.u)), dot(half, abs(pl.v))) + SPECULATIVE + (fast + len2(s.v)) * dt + self.w3.turn[s.a]
            return AABB[2](Vec2(mid[0], mid[1]) - r, Vec2(mid[0], mid[1]) + r)
        var at = Vec2(s.centre[0], s.centre[1])
        var shadow = AABB[2](at - s.half, at + s.half)
        if not s.across:
            return shadow
        var b = s.placed.bounds()
        var m = (SPECULATIVE + (fast + len2(s.v)) * dt + self.w3.turn[s.a]) * Real(1.001) + Real(1e-5)
        if s.sides | s.tips == 0:
            return AABB[2](b[0] - m, b[1] + m)
        return AABB[2](min(b[0] - m, shadow.min), max(b[1] + m, shadow.max))

    def _around(self, pk: Int, j: Int, dt: Real) -> AABB[3]:
        """The box in space of all that 2D body j can meet in this tick."""
        var pl = self.planes[pk]
        var b = self.w2s[pk].world_shape[j].bounds()
        var m = (SPECULATIVE + len2(self.w2s[pk].v[j]) * dt + self.w2s[pk].turn[j]) * Real(1.001) + Real(1e-5)
        return _slab(pl, b[0] - m, b[1] + m, SPECULATIVE)

    def _moving_near(mut self, pk: Int, box: AABB[2], wide: Real, mut out: List[Int]):
        """Appends the 2D bodies of plane pk that this step computes and whose
        bounds, at most `wide` along the first axis, meet `box`."""
        # the first position in the sweep's order that begins after the box
        var a = 0
        var b = len(self.w2s[pk].order)
        while a < b:
            var mid = (a + b) // 2
            if self.w2s[pk].lo[self.w2s[pk].order[mid]][0] > box.max[0]:
                b = mid
            else:
                a = mid + 1
        var k = a - 1
        while k >= 0:
            var j = self.w2s[pk].order[k]
            if self.w2s[pk].lo[j][0] < box.min[0] - wide:
                break
            self.pair_tests += 1
            if box.overlaps(self.w2s[pk]._box(j)):
                out.append(j)
            k -= 1

    def _meet(self, s: _Slice, j: Int, met: Int, dt: Real, mut m: Manifold2, mut pts: List[OverPoint], mut side: Int) -> Meets:
        """How the 3D body of `s` meets 2D body j in this tick: beside it in
        the plane, with its cross-section (`m`), or lying on it or coming down
        on it, from `side` of the plane (`pts`). `met`: how they met in the
        last tick (`_met`), 0 when they did not.

        Which of the two holds for the pair, not for the body: a plank with
        its middle on a plate can reach far past the plane beside it. A body
        that goes through the plane where its surface touches the 2D body lies
        on it when gravity presses it on the plane, and the surface rises from
        there at less than 75 degrees. On a plane seen from the side, and
        without gravity, it stands on the 2D body with its cross-section,
        however it leans, unless it did not before and comes along the normal,
        faster than in the plane, or swings down on it (`_tips_on`)."""
        var pk = s.plane
        ref ws = self.w2s[pk].world_shape[j]
        var ob = ws.bounds()
        pts.clear()
        m = Manifold2.empty()
        var over = s.sides | s.tips != 0 and not (
            s.centre[0] + s.half[0] < ob[0][0]
            or s.centre[0] - s.half[0] > ob[1][0]
            or s.centre[1] + s.half[1] < ob[0][1]
            or s.centre[1] - s.half[1] > ob[1][1]
        )
        if s.across:
            var spec = SPECULATIVE + len2(self.w2s[pk].v[j] - s.v) * dt + self.w3.turn[s.a] + self.w2s[pk].turn[j]
            var sb = s.placed.bounds()
            if not (ob[0][0] > sb[1][0] + spec or ob[1][0] < sb[0][0] - spec or ob[0][1] > sb[1][1] + spec or ob[1][1] < sb[0][1] - spec):
                m = collide(ws, s.placed, spec).flipped()
        if self.w2s[pk].one_way[j] or self.w3.one_way[s.a]:
            if m.count > 0 and not self._one_way_ok(s, j, m):
                m = Manifold2.empty()
            over = over and not self._lets_along(pk, s.a, j)
        if over:
            side = self._lies_on(s, j, Plate(ws), met, dt, m, pts)
            if side != 0:
                if len(pts) > _HOLD and self.w3.shape[s.a].kind == ShapeKind.hull:
                    var kept = List[OverPoint](capacity=_HOLD)
                    for k in fewest_low(pts, self._above(s, j, side, dt), _HOLD):
                        kept.append(pts[k])
                    pts = kept^
                return Meets.face
        return Meets.across if m.count > 0 else Meets.apart

    def _one_way_ok(self, s: _Slice, j: Int, m: Manifold2) -> Bool:
        """`World._one_way_ok` for the cross-section of `s` against 2D body j,
        one of them one-way. Up is y: of the plane for a 2D platform, of the
        world for a 3D one."""
        var pk = s.plane
        var pl = self.planes[pk]
        var up = pl.dir_from_plane(m.normal[0], m.normal[1], 0)[1] if self.w3.one_way[s.a] else -m.normal[1]
        if up < Real(0.7) or self._drops(pk, s.a, j):
            return False
        for k in range(m.count):
            if m.point(k).separation < -ONE_WAY_TOLERANCE:
                # it was above and turned in
                var was = self.prev_cross_index.get(_cross_key(pk, s.a, j), -1)
                if was < 0 or was >= len(self.prev_cross):
                    return False
                ref c = self.prev_cross[was]
                return c.gen_a == self.w3.gen[s.a] and c.gen_b == self._gen2(pk, j)
        return True

    @always_inline
    def _drops(self, pk: Int, i: Int, j: Int) -> Bool:
        """Of 3D body i and 2D body j, one of them one-way: was the other asked
        to drop through?"""
        return (self.w2s[pk].drop_ticks[j] if self.w3.one_way[i] else self.w3.drop_ticks[i]) > 0

    def _lets_along(self, pk: Int, i: Int, j: Int) -> Bool:
        """Do 3D body i and 2D body j, one of them one-way, pass each other
        along the normal? So they do where gravity does not press them
        together, as with one-way tiles."""
        return not self._pressed(pk) or self._drops(pk, i, j)

    def _lies_on(self, s: _Slice, j: Int, plate: Plate, met: Int, dt: Real, m: Manifold2, mut pts: List[OverPoint]) -> Int:
        """The side of the plane from which the 3D body of `s` lies on the
        `plate` of 2D body j, or of one cell of the tile map (-1), and the
        points there; 0 when it does not. `m`: how its cross-section touches
        that. `met` as in `_meet`."""
        if met > 0 and s.sides & met != 0:
            # it lies on it for as long as that is the shorter way out, or the only one
            var deep = FACE_DEPTH
            for k in range(m.count):
                deep = max(deep, -m.point(k).separation)
            if self._came_down(s, j):
                # the sweep stops the core on the plate: that far in is not a way in from beside it
                deep = max(deep, _CORE_DEEP * SWEEP_INSET * shape_inner_radius[3](self.w3.shape[s.a], self.w3.local_center[s.a]))
            if points_over(self.w3.world_shape[s.a], self._above(s, j, met, dt), plate, pts, deep):
                return met
            if deep > FACE_DEPTH and self._stays(s.plane, j) and not self._has_room(s, m.normal * -deep):
                if points_over(self.w3.world_shape[s.a], self._above(s, j, met, dt), plate, pts, Real.max):
                    return met
        var sides = self._new_sides(s, j, met)
        if sides == 0 and met == 0 and self._parts(s, j, m):
            sides = ABOVE if s.comes < 0 else BELOW
        if sides != 0 and m.count > 0:
            sides &= self._shallow_at(s, m)
        # thin or standing on a corner there: the side of its centre first
        for turn in range(2):
            var side = s.side if turn == 0 else (ABOVE + BELOW) - s.side
            if sides & side != 0 and points_over(self.w3.world_shape[s.a], self._arriving(s, j, side, dt), plate, pts):
                return side
            if s.tips & ~sides & side != 0 and (j >= 0 or s.comes != 0 or abs(s.centre[2]) > LINEAR_SLOP) and (met == 0 or met == STOOD) and self._tips_on(s, j, side, plate, m, dt, pts):
                return side
        pts.clear()
        return 0

    def _tips_on(self, s: _Slice, j: Int, side: Int, plate: Plate, m: Manifold2, dt: Real, mut pts: List[OverPoint]) -> Bool:
        """Does the 3D body of `s`, on a plane that is seen from the side, swing
        down on the `plate` from this side? What counts is how it moves where
        the two come together, not at its centre: a plank that stands in the
        plane and falls over comes to a wall above it along the normal, and
        its middle may go the other way."""
        var look = self._above(s, j, side, dt)
        if dot(look.spin, look.spin) * dt * dt > _TURNS * _TURNS:
            return False  # where it is within the tick says nothing about where it will be
        if not points_over(self.w3.world_shape[s.a], look, plate, pts):
            return False
        if m.count > 0:
            var g = self.w3.gravity
            var down = dot(g, look.u) * m.normal[0] + dot(g, look.v) * m.normal[1]
            if down > 0 and Real(2) * down * down > dot(g, g):
                return False  # gravity presses it on that edge: it stands there, however it leans
        elif self._falls_to(s, plate, look):
            return False  # what is in front of the floor below its cross-section hangs there
        # when its cross-section comes to touch that, as it moves now
        var near = Real.max
        var beside = Real.max
        for k in range(m.count):
            var mp = m.point(k)
            var r = mp.point - look.at
            var v = look.vel + cross(look.spin, look.u * r[0] + look.v * r[1] - look.toward * look.height)
            var by = look.vel2 + cross_sv(look.spin2, mp.point - look.at2) - Vec2(dot(v, look.u), dot(v, look.v))
            var closing = -dot2(by, m.normal)
            near = min(near, mp.separation)
            if closing > 0:
                beside = min(beside, max(mp.separation, Real(0)) / closing)
        # below the top of the floor that it stands on it hangs in front of that
        # floor, and does not come down on the next piece of it; and where
        # gravity presses it on an edge of the plate its cross-section comes to
        # stand on that
        var g = self.w3.gravity
        var down = Vec2(dot(g, look.u), dot(g, look.v))
        var kept = List[OverPoint](capacity=len(pts))
        for p in pts:
            var press = -dot2(p.n2, down)
            if not p.level and press > 0 and Real(2) * press * press > dot2(p.n2, p.n2) * dot(g, g):
                continue
            if s.foot < Real.max:
                var at = look.at + Vec2(dot(p.r, look.u), dot(p.r, look.v))
                if not plate.holds(at):
                    at = nearest_on(plate.s[], at)
                if dot2(at - look.at, down) >= s.foot:
                    continue
            kept.append(p)
        pts = kept^
        if len(pts) == 0:
            return False
        if near <= LINEAR_SLOP:
            # it touches that. One that the plane cuts through its middle lies
            # on neither side of it: a thin plate in the joint between two
            # blocks is held by their sides, and gravity presses it on neither.
            # Without gravity nothing holds it in the plane.
            if dot(g, g) > 0 and outside(s.placed, Vec2(s.centre[0], s.centre[1])) <= 0:
                return False
            # only a surface that is almost in the plane lies on it
            for p in pts:
                if dot(p.normal, look.toward) < _FLAT:
                    return False
        for p in pts:
            var falls = -dot(look.vel + cross(look.spin, p.r), look.toward)
            if falls > _COMES and (near <= LINEAR_SLOP or max(p.sep, Real(0)) < beside * falls):
                if m.count == 0:
                    return True
                var past = self._overhang(s, plate, look, m.normal)
                return past > LINEAR_SLOP and p.sep < _STEEP * past
        return False

    def _falls_to(self, s: _Slice, plate: Plate, look: Above) -> Bool:
        """Is the `plate` the floor that the cross-section of `s` falls to? The
        plane cuts the 3D body through its middle, and gravity takes the
        lowest point of the cross-section to the plate."""
        var g = self.w3.gravity
        var down = Vec2(dot(g, look.u), dot(g, look.v))
        if dot2(down, down) == 0 or outside(s.placed, Vec2(s.centre[0], s.centre[1])) > 0:
            return False
        var low = farthest_on(s.placed, down * (1 / sqrt(dot2(down, down))))
        var way = nearest_on(plate.s[], low) - low
        var along = dot2(way, down)
        return along > 0 and Real(2) * along * along > dot2(way, way) * dot2(down, down)

    def _overhang(self, s: _Slice, plate: Plate, look: Above, n: Vec2) -> Real:
        """How far the 3D body of `s`, whose cross-section is beside the `plate`
        with the normal `n` to that, reaches past the edge."""
        var edge = plate.farthest(-n)
        return dot2(look.at - edge, n) + _extent(self.w3.world_shape[s.a], look.u * n[0] + look.v * n[1])

    def _parts(self, s: _Slice, j: Int, m: Manifold2) -> Bool:
        """Does a ball come to the plane of `s` while its cross-section moves
        away from 2D body j or a tile (-1)? Then nothing in the plane holds
        it, and it meets the rim along the normal or not at all."""
        if self.w3.shape[s.a].kind != ShapeKind.sphere or m.count != 1 or s.comes * s.centre[2] >= 0:
            return False
        var by = self._velocity(s.plane, j)
        if j >= 0:
            by = by + cross_sv(self.w2s[s.plane].w[j], m.point(0).point - self.w2s[s.plane].c[j])
        return dot2(s.v - by, m.normal) < 0

    def _has_room(self, s: _Slice, way: Vec2) -> Bool:
        """Can the cross-section of `s` move `way` in the plane, or does it get
        into a 2D body there that does not move, or into a tile?"""
        var pk = s.plane
        var there = shape_place[2](s.placed, way, Rot2.identity())
        var b = there.bounds()
        var near = List[Int]()
        _ = _resting_near(self.w2s[pk], True, Place.static, AABB[2](b[0], b[1]), near)
        for k in range(len(near)):
            if self.w2s[pk].sensor[near[k]] or not self._filter_ok(pk, s.a, near[k]):
                continue
            if self.w2s[pk].one_way[near[k]] and not self._pressed(pk):
                continue
            if _is_in(there, self.w2s[pk].world_shape[near[k]]):
                return False
        if not self._has_tiles(pk):
            return True
        ref g = self.w2s[pk].tiles
        var cells = self._cells_in(pk, b[0], b[1])
        for y in range(cells[1], cells[3] + 1):
            for x in range(cells[0], cells[2] + 1):
                var kind = g.get(x, y)
                if kind != Tile.empty and (kind != Tile.one_way or self._pressed(pk)) and _is_in(there, g.cell_shape(x, y)):
                    return False
        return True

    def _new_sides(self, s: _Slice, j: Int, met: Int) -> Int:
        """From which sides can the 3D body of `s` come to lie on 2D body j
        (-1: the tile map), apart from the one on which it lay?"""
        var sides = s.sides & ~max(met, 0)
        if s.aside:
            var comes = met != STOOD and abs(s.comes) > len2(self._velocity(s.plane, j) - s.v)
            sides &= (ABOVE if s.comes < 0 else BELOW) if comes else 0
        return sides

    @always_inline
    def _velocity(self, pk: Int, j: Int) -> Vec2:
        """Of 2D body j; the tile map (-1) does not move."""
        return self.w2s[pk].v[j] if j >= 0 else Vec2(0, 0)

    @always_inline
    def _stays(self, pk: Int, j: Int) -> Bool:
        """Nothing moves 2D body j, or it is the tile map (-1)."""
        return j < 0 or not self.w2s[pk]._moves(j)

    @always_inline
    def _gen2(self, pk: Int, j: Int) -> UInt32:
        return self.w2s[pk].gen[j] if j >= 0 else 0

    @always_inline
    def _scale2(self, pk: Int, j: Int) -> Real:
        """`World._cs` of 2D body j or the tile map (-1)."""
        return self.w2s[pk]._cs(j) if j >= 0 else Real(1)

    def _above(self, s: _Slice, j: Int, side: Int, dt: Real) -> Above:
        var pl = self.planes[s.plane]
        var up: Real = 1 if side == ABOVE else -1
        var at = Vec2(s.centre[0], s.centre[1])
        var v = self.w3.v[s.a]
        var w = self.w3.w[s.a]
        var at2 = self.w2s[s.plane].c[j] if j >= 0 else at
        var v2 = self._velocity(s.plane, j)
        var w2 = self.w2s[s.plane].w[j] if j >= 0 else Real(0)
        var r = _reach(self.w3.shape[s.a])
        var fast = sqrt(dot(v, v)) + sqrt(dot(w, w)) * r + len2(v2) + abs(w2) * (len2(at - at2) + r)
        return Above(pl.u, pl.v, pl.n * up, at, up * s.centre[2], v, w, at2, v2, w2, dt, fast * dt, Vec2(0, 0), 0)

    def _arriving(self, s: _Slice, j: Int, side: Int, dt: Real) -> Above:
        """`_above` where a box or a hull comes down."""
        var look = self._above(s, j, side, dt)
        ref ws = self.w3.world_shape[s.a]
        if ws.kind != ShapeKind.box and ws.kind != ShapeKind.hull:
            return look
        return look.arriving(_extent(ws, look.toward * -1))

    def _met(self, s: _Slice, j: Int) -> Int:
        """How the 3D body of `s` and 2D body j met in the last tick, or when
        the two fell asleep: the side of the plane on which it lay on it,
        `STOOD` when it was held beside it, 0 for neither."""
        if s.sides | s.tips == 0:
            return 0
        var lay = self._lay_on(s.plane, s.a, j)
        if lay != 0:
            return lay
        if s.aside and (s.comes != 0 or s.tips != 0):
            var was = self.prev_cross_index.get(_cross_key(s.plane, s.a, j), -1)
            # one row for a body, one for each cell of the map
            while 0 <= was < len(self.prev_cross):
                var c = self.prev_cross[was]
                if c.plane != s.plane or c.a != s.a or c.b != j or c.gen_a != self.w3.gen[s.a] or c.gen_b != self._gen2(s.plane, j):
                    break
                for k in range(c.first, c.first + c.count):
                    if self.prev_cross_points[k].normal_impulse > 0:
                        return STOOD
                was += 1
        return 0

    def _lay_on(self, pk: Int, i: Int, j: Int) -> Int:
        """`_met` for a pair that lay in the last tick, that the sweep put on
        the plate in it, or that slept: 0 for any other."""
        var was = self.prev_face_index.get(_cross_key(pk, i, j), -1)
        if was < -1:
            return -2 - was if was < -2 else STOOD
        if was >= 0:
            ref f = self.prev_faces[was]
            if f.gen_a == self.w3.gen[i] and f.gen_b == self._gen2(pk, j):
                return f.side
        return 0

    def _came_down(self, s: _Slice, j: Int) -> Bool:
        """Did the sweep put the 3D body of `s` on 2D body j, or on the tile
        map (-1), in the last tick?"""
        var k = self.prev_face_index.get(_cross_key(s.plane, s.a, j), -1)
        return k < -2 or (k >= 0 and self.prev_faces[k].swept)

    def _shallow_at(self, s: _Slice, m: Manifold2) -> Int:
        """On which sides the 3D body's surface leaves the plane at less than
        75 degrees where its cross-section touches: `FACE_DEPTH` farther in, it
        is less than `_RISE` away from the plane. (`points_over` finds out for
        a ball and a capsule.)"""
        if self.w3.world_shape[s.a].kind == ShapeKind.sphere or self.w3.world_shape[s.a].kind == ShapeKind.capsule:
            return ABOVE | BELOW
        var mid = Vec2(0, 0)
        for k in range(s.placed.count):
            mid = mid + s.placed.vert(k) * (Real(1) / Real(s.placed.count))
        var at = Vec2(0, 0)
        for k in range(m.count):
            var cp = m.point(k)
            at = at + (cp.point - m.normal * (cp.separation * Real(0.5))) * (Real(1) / Real(m.count))
        var deep = dot2(at - mid, m.normal)
        at = at + (mid - at) * (min(FACE_DEPTH / deep, Real(1)) if deep > 0 else Real(1))
        var pl = self.planes[s.plane]
        var ch = _chord(self.w3.world_shape[s.a], pl.from_plane(at[0], at[1], 0), pl.n)
        return (ABOVE if ch[0] > -_RISE else 0) | (BELOW if ch[1] < _RISE else 0)

    def _reaches(self, s: _Slice, j: Int, dt: Real, within: Real) -> Bool:
        """Is the 3D body of `s` closer than `within` to 2D body j, now or
        within this tick? (`World._reaches` between the dimensions.)"""
        if self.w3.shape[s.a].is_ground():
            for g in self._ground_touches(s, j, dt):
                var closing = min(dot2(g.normal, self.w2s[s.plane].v[j] - s.v), Real(0)) * dt
                for k in range(g.count):
                    if g.point(k).separation + closing < within:
                        return True
            return False
        var m = Manifold2.empty()
        var pts = List[OverPoint]()
        var side = 0
        var how = self._meet(s, j, 0, dt, m, pts, side)
        if how == Meets.across:
            var closing = min(dot2(m.normal, self.w2s[s.plane].v[j] - s.v), Real(0)) * dt
            for k in range(m.count):
                if m.point(k).separation + closing < within:
                    return True
        for k in range(len(pts)):
            if pts[k].soon < within:
                return True
        return False

    # -- bodies at rest: who wakes whom across the dimensions

    def _begin_rouse(mut self):
        """Before the worlds part their bodies: each is told whether a body
        that sleeps in another one may rest on one of its own."""
        var flat = False
        for pk in range(len(self.w2s)):
            flat = flat or len(self.w2s[pk]._sleepers) > 0
            self.w2s[pk]._outside = len(self.w3._sleepers) > 0
        self.w3._outside = flat

    def _rouse(mut self, dt: Real):
        """`World._rouse` for all worlds at once: wakes what was written to,
        what lost or got a support, and what an active body touches or reaches
        within this tick, in either dimension, until no more wakes. Contacts
        are looked for only then: a 2D plate that woke later had none with its
        floor in that tick and was pushed 2 cm into it."""
        var np = len(self.planes)
        var asleep = len(self.w3._sleepers) + len(self.w3._nudged)
        for pk in range(np):
            asleep += len(self.w2s[pk]._sleepers) + len(self.w2s[pk]._nudged)
        self._woken.clear()
        if asleep == 0:
            for k in range(len(self.ties)):
                self._note_woken(k)
            self.ties.clear()
            self._tied = False
            return
        var near = List[Int]()
        var were3 = len(self.w3._active)
        var were2 = List[Int](capacity=np)
        for pk in range(np):
            were2.append(len(self.w2s[pk]._active))
        self.w3._rouse_noted(dt, near)
        for pk in range(np):
            self.w2s[pk]._rouse_noted(dt, near)
        var changed = self._break_ties(dt)
        self._rouse_beside(dt)
        var k3 = 0
        var k2 = List[Int](length=np, fill=0)
        var again = True
        while again:
            again = False
            while k3 < len(self.w3._active):
                var i = self.w3._active[k3]
                if k3 >= were3:
                    self._pull(-1, i, dt)
                if len(self.w3._sleepers) > 0:
                    self.w3._look_around(i, dt, near)
                for pk in range(np):
                    self._wake_under(pk, i, dt, LINEAR_SLOP)
                k3 += 1
                again = True
            for pk in range(np):
                while k2[pk] < len(self.w2s[pk]._active):
                    var j = self.w2s[pk]._active[k2[pk]]
                    if k2[pk] >= were2[pk]:
                        self._pull(pk, j, dt)
                    if len(self.w2s[pk]._sleepers) > 0:
                        self.w2s[pk]._look_around(j, dt, near)
                    self._wake_over(pk, j, dt, LINEAR_SLOP)
                    k2[pk] += 1
                    again = True
        if len(self.w3._active) > were3:
            changed = True
            sort(self.w3._active)
        for pk in range(np):
            if len(self.w2s[pk]._active) > were2[pk]:
                changed = True
                sort(self.w2s[pk]._active)
        if changed:
            var kept = 0
            for k in range(len(self.ties)):
                if self._at_rest(self.ties[k]):
                    self.ties[kept] = self.ties[k]
                    kept += 1
                else:
                    self._note_woken(k)
            self.ties.shrink(kept)
            self._tied = False

    def _at_rest(self, t: _Tie) -> Bool:
        """Are both bodies still there, and not moving?"""
        if not self.w3.alive[t.a] or self.w3.gen[t.a] != t.gen_a or self.w3._moves(t.a):
            return False
        if t.b < 0:
            return True
        return self.w2s[t.plane].alive[t.b] and self.w2s[t.plane].gen[t.b] == t.gen_b and not self.w2s[t.plane]._moves(t.b)

    def _note_woken(mut self, k: Int):
        """How the pair of tie k, which goes, met: it has no rows of the last
        tick (`_met`)."""
        var t = self.ties[k]
        if not self.w3.alive[t.a] or self.w3.gen[t.a] != t.gen_a:
            return
        if t.b < 0 or (self.w2s[t.plane].alive[t.b] and self.w2s[t.plane].gen[t.b] == t.gen_b):
            self._woken.append((_cross_key(t.plane, t.a, t.b), t.lies))

    def _break_ties(mut self, dt: Real) -> Bool:
        """Wakes both sides of the ties of which one side is gone, moves, was
        put elsewhere or holds differently now. Were there any?"""
        if len(self.ties) == 0:
            return False
        # a dynamic body that was changed is awake; the others are listed
        var new3 = _changed(self.w3)
        var new2 = List[List[Bool]](capacity=len(self.w2s))
        for pk in range(len(self.w2s)):
            new2.append(_changed(self.w2s[pk]))
        var broken = False
        for k in range(len(self.ties)):
            var t = self.ties[k]
            var other = self.w2s[t.plane]._new_map if t.b < 0 else len(new2[t.plane]) > 0 and new2[t.plane][t.b]
            if self._at_rest(t) and not (len(new3) > 0 and new3[t.a]) and not other:
                continue
            broken = True
            self._rise_3d(t, dt)
            self._rise_2d(t, dt)
        return broken

    def _rise_3d(mut self, t: _Tie, dt: Real):
        if self.w3.alive[t.a] and self.w3.gen[t.a] == t.gen_a and self.w3._asleep(t.a):
            self.w3._rise(t.a, dt)

    def _rise_2d(mut self, t: _Tie, dt: Real):
        if t.b >= 0 and self.w2s[t.plane].alive[t.b] and self.w2s[t.plane].gen[t.b] == t.gen_b and self.w2s[t.plane]._asleep(t.b):
            self.w2s[t.plane]._rise(t.b, dt)

    def _index_ties(mut self):
        """Lists each body's ties: entry 2 k is tie k in the list of its 3D
        body, 2 k + 1 in that of its 2D body."""
        self._tied = True
        self._tie_first3 = List[Int](length=len(self.w3.alive), fill=-1)
        self._tie_first2.clear()
        for pk in range(len(self.w2s)):
            self._tie_first2.append(List[Int](length=len(self.w2s[pk].alive), fill=-1))
        self._tie_next = List[Int](length=2 * len(self.ties), fill=-1)
        for k in range(len(self.ties)):
            var t = self.ties[k]
            self._tie_next[2 * k] = self._tie_first3[t.a]
            self._tie_first3[t.a] = 2 * k
            if t.b >= 0:
                self._tie_next[2 * k + 1] = self._tie_first2[t.plane][t.b]
                self._tie_first2[t.plane][t.b] = 2 * k + 1

    def _first_tie(mut self, world: Int, i: Int) -> Int:
        """The first entry of body i of the 3D world (`world` -1) or of a
        plane in the lists of `_index_ties`; -1 when it has no ties."""
        if len(self.ties) == 0:
            return -1
        if not self._tied:
            self._index_ties()
        if world < 0:
            return self._tie_first3[i] if i < len(self._tie_first3) else -1
        return self._tie_first2[world][i] if world < len(self._tie_first2) and i < len(self._tie_first2[world]) else -1

    def _pull(mut self, world: Int, i: Int, dt: Real):
        """Body i woke in this step: so does what it rests with in the other
        dimension."""
        var e = self._first_tie(world, i)
        while e >= 0:
            var t = self.ties[e // 2]
            if world < 0:
                self._rise_2d(t, dt)
            else:
                self._rise_3d(t, dt)
            e = self._tie_next[e]

    def _rouse_beside(mut self, dt: Real):
        """Wakes what touches the place that a static body of the other
        dimension came to, or one that holds differently now. What touched the
        place it left has a tie."""
        for k in range(len(self.w3._places) + len(self.w3._stirred)):
            var c = k - len(self.w3._places)
            var i = self.w3._stirred[c] if c >= 0 else self.w3._places[k].body
            if not self.w3.alive[i] or self.w3.motion[i] == Motion.dynamic:
                continue
            for pk in range(len(self.w2s)):
                self._wake_under(pk, i, dt, SPECULATIVE)
        for pk in range(len(self.w2s)):
            for k in range(len(self.w2s[pk]._places) + len(self.w2s[pk]._stirred)):
                var c = k - len(self.w2s[pk]._places)
                var j = self.w2s[pk]._stirred[c] if c >= 0 else self.w2s[pk]._places[k].body
                if self.w2s[pk].alive[j] and self.w2s[pk].motion[j] != Motion.dynamic:
                    self._wake_over(pk, j, dt, SPECULATIVE)
            self._wake_on_tiles(pk, dt)

    def _wake_on_tiles(mut self, pk: Int, dt: Real):
        """Wakes the 3D bodies that are where the tile map of plane pk is
        another than in the last step."""
        if len(self.w3._sleepers) == 0:
            return
        var near = List[Int]()
        if self.w2s[pk]._new_map:
            for i in range(len(self.w3.alive)):
                if self.w3.alive[i] and self.w3._asleep(i) and not self._slice(pk, i, dt).misses():
                    near.append(i)
        for k in range(len(self.w2s[pk]._new_squares)):
            var square = self.w2s[pk]._new_squares[k]
            var m = Vec2(SPECULATIVE, SPECULATIVE)
            var first = len(near)
            self.pair_tests += _resting_near(
                self.w3, self.broadphase, Place.sleep, _slab(self.planes[pk], square.min - m, square.max + m, SPECULATIVE), near
            )
            for q in range(first, len(near)):
                var s = self._slice(pk, near[q], dt)
                if s.misses() or not square.overlaps(self._footprint(s, 0, dt)):
                    near[q] = -1
        for k in range(len(near)):
            if near[k] >= 0 and not self.w3.awake[near[k]]:
                self.w3._rise(near[k], dt)

    def _wake_under(mut self, pk: Int, i: Int, dt: Real, within: Real):
        """Wakes the 2D bodies of plane pk that 3D body i is `within` reach of."""
        if len(self.w2s[pk]._sleepers) == 0 or self.w3.sensor[i] or self.w3.lo[i][0] > self.w3.hi[i][0]:
            return
        var s = self._slice(pk, i, dt)
        if s.misses():
            return
        var near = List[Int]()
        self.pair_tests += _resting_near(self.w2s[pk], self.broadphase, Place.sleep, self._footprint(s, 0, dt), near)
        for k in range(len(near)):
            var j = near[k]
            if self.w2s[pk].awake[j] or self.w2s[pk].sensor[j] or not self._filter_ok(pk, i, j):
                continue
            if self._reaches(s, j, dt, within):
                self.w2s[pk]._rise(j, dt)

    def _wake_over(mut self, pk: Int, j: Int, dt: Real, within: Real):
        """Wakes the 3D bodies that 2D body j of plane pk is `within` reach of."""
        if len(self.w3._sleepers) == 0 or self.w2s[pk].sensor[j] or self.w2s[pk].lo[j][0] > self.w2s[pk].hi[j][0]:
            return
        var near = List[Int]()
        self.pair_tests += _resting_near(self.w3, self.broadphase, Place.sleep, self._around(pk, j, dt), near)
        for k in range(len(near)):
            var i = near[k]
            if self.w3.awake[i] or self.w3.sensor[i] or not self._filter_ok(pk, i, j):
                continue
            var s = self._slice(pk, i, dt)
            if not s.misses() and self._reaches(s, j, dt, within):
                self.w3._rise(i, dt)

    def _fall_asleep(mut self):
        """Every world's islands fall asleep, or not: those that touch across
        the dimensions as one, when the last of them has been quiet long
        enough. What rests together from now on gets a tie."""
        var np = len(self.planes)
        var met = List[_Tie]()
        for k in range(len(self.cross)):
            var ct = self.cross[k]
            var touching = False
            for p in range(ct.first, ct.first + ct.count):
                ref sp = self.cross_points[p]
                if sp.normal_impulse > 0 or sp.adjusted_sep + dot2(sp.rb - sp.ra, ct.normal) < ISLAND_GAP:
                    touching = True
                    break
            var n = len(met)
            if touching and (n == 0 or met[n - 1].plane != ct.plane or met[n - 1].a != ct.a or met[n - 1].b != ct.b):
                met.append(_Tie(ct.plane, ct.a, ct.b, ct.gen_a, ct.gen_b, 0))
        for k in range(len(self.faces)):
            ref f = self.faces[k]
            if not (f.normal_impulse > 0 or f.sep < ISLAND_GAP):
                continue
            var n = len(met)
            if n == 0 or met[n - 1].plane != f.plane or met[n - 1].a != f.a or met[n - 1].b != f.b:
                met.append(_Tie(f.plane, f.a, f.b, f.gen_a, f.gen_b, f.side))
        # what a moving platform carries is not quiet
        for k in range(len(met)):
            var t = met[k]
            if t.b < 0:
                continue
            if self.w2s[t.plane].motion[t.b] != Motion.dynamic:
                if self.w2s[t.plane]._moves(t.b):
                    self.w3.sleep_time[t.a] = 0
            elif self.w3.motion[t.a] != Motion.dynamic and self.w3._moves(t.a):
                self.w2s[t.plane].sleep_time[t.b] = 0
        var quiet3 = self.w3._quiet_times()
        var quiet2 = List[List[Real]](capacity=np)
        for pk in range(np):
            quiet2.append(self.w2s[pk]._quiet_times())
        if len(met) > 0:
            self._share_quiet(met, quiet3, quiet2)
        self.w3._fall_asleep(quiet3)
        for pk in range(np):
            self.w2s[pk]._fall_asleep(quiet2[pk])
        for k in range(len(met)):
            if self._at_rest(met[k]):
                self.ties.append(met[k])
                self._tied = False

    def _share_quiet(mut self, met: List[_Tie], mut quiet3: List[Real], mut quiet2: List[List[Real]]):
        """Joins the islands that touch across the dimensions; where one of
        them has not been quiet long enough, by its own world's time, none has."""
        var np = len(self.planes)
        var base = List[Int](capacity=np)
        var total = len(self.w3.alive)
        for pk in range(np):
            base.append(total)
            total += len(self.w2s[pk].alive)
        var group = List[Int](capacity=total)
        for k in range(total):
            group.append(k)
        for k in range(len(met)):
            var t = met[k]
            if t.b >= 0 and self.w3.motion[t.a] == Motion.dynamic and self.w2s[t.plane].motion[t.b] == Motion.dynamic:
                var x = _find_root(group, self.w3._find(t.a))
                var y = _find_root(group, base[t.plane] + self.w2s[t.plane]._find(t.b))
                group[max(x, y)] = min(x, y)
        var restless = List[Bool](length=total, fill=False)
        for turn in range(2):
            for k in range(len(self.w3._active)):
                var i = self.w3._active[k]
                if self.w3.motion[i] != Motion.dynamic or self.w3._find(i) != i:
                    continue
                var g = _find_root(group, i)
                if turn == 0:
                    restless[g] = restless[g] or not (quiet3[i] >= self.w3.time_to_sleep)
                elif restless[g]:
                    quiet3[i] = -1
            for pk in range(np):
                for k in range(len(self.w2s[pk]._active)):
                    var j = self.w2s[pk]._active[k]
                    if self.w2s[pk].motion[j] != Motion.dynamic or self.w2s[pk]._find(j) != j:
                        continue
                    var g = _find_root(group, base[pk] + j)
                    if turn == 0:
                        restless[g] = restless[g] or not (quiet2[pk][j] >= self.w2s[pk].time_to_sleep)
                    elif restless[g]:
                        quiet2[pk][j] = -1

    def _wake_group(mut self, world: Int, i: Int):
        """Wakes body i of the 3D world (`world` -1) or of a plane, with all
        that rests with it in any dimension."""
        if (self.w3.motion[i] if world < 0 else self.w2s[world].motion[i]) != Motion.dynamic:
            return
        var worlds = List[Int]()
        var slots = List[Int]()
        worlds.append(world)
        slots.append(i)
        var k = 0
        while k < len(slots):
            var wk = worlds[k]
            var first = slots[k]
            k += 1
            if k > 1 and not (self.w3._asleep(first) if wk < 0 else self.w2s[wk]._asleep(first)):
                continue
            # its island sleeps as a ring
            var m = first
            while True:
                var e = self._first_tie(wk, m)
                while e >= 0:
                    var t = self.ties[e // 2]
                    if wk < 0 and t.b >= 0 and self.w2s[t.plane].alive[t.b] and self.w2s[t.plane].gen[t.b] == t.gen_b:
                        worlds.append(t.plane)
                        slots.append(t.b)
                    elif wk >= 0 and self.w3.alive[t.a] and self.w3.gen[t.a] == t.gen_a:
                        worlds.append(-1)
                        slots.append(t.a)
                    e = self._tie_next[e]
                m = self.w3._next[m] if wk < 0 else self.w2s[wk]._next[m]
                if m == first:
                    break
            if wk < 0:
                self.w3._wake(first)
            else:
                self.w2s[wk]._wake(first)

    def _home(self, id: EntityId, what: String) raises -> Int:
        """The world of the entity's body: -1 for `w3`, else its plane."""
        if id.index < 0 or id.index >= len(self.entities):
            raise Error("MixedWorld." + what + ": no such entity")
        var e = self.entities[id.index]
        if not (self.w3.is_valid(e.body) if e.dim == 3 else self.w2s[e.plane].is_valid(e.body)):
            raise Error("MixedWorld." + what + ": the entity's body was removed")
        return -1 if e.dim == 3 else e.plane

    def wake(mut self, id: EntityId) raises:
        """Wakes the entity with all that rests with it, of either dimension;
        an awake one starts its `time_to_sleep` anew."""
        self._wake_group(self._home(id, "wake"), self.entities[id.index].body.slot)

    def is_sleeping(self, id: EntityId) raises -> Bool:
        """Only a dynamic entity sleeps."""
        var at = self._home(id, "is_sleeping")
        var i = self.entities[id.index].body.slot
        return self.w3._asleep(i) if at < 0 else self.w2s[at]._asleep(i)

    def set_can_sleep(mut self, id: EntityId, on: Bool) raises:
        """Off: neither the entity nor what it touches falls asleep, whatever
        its dimension is from now on."""
        var at = self._home(id, "set_can_sleep")
        var i = self.entities[id.index].body.slot
        if at < 0:
            self.w3.can_sleep[i] = on
        else:
            self.w2s[at].can_sleep[i] = on
        if not on:
            self._wake_group(at, i)

    def set_sleep_thresholds(mut self, id: EntityId, lin: Real, ang: Real) raises:
        """`World.set_sleep_thresholds`, kept when the dimension changes."""
        var at = self._home(id, "set_sleep_thresholds")
        if at < 0:
            self.w3.set_sleep_thresholds(self.entities[id.index].body, lin, ang)
        else:
            self.w2s[at].set_sleep_thresholds(self.entities[id.index].body, lin, ang)

    # -- contacts

    def _collide_across(mut self, dt: Real):
        """This tick's contacts between the 3D world and every plane, in the
        order plane, 3D slot, 2D slot, and the sensor overlaps between them.
        Only pairs of which one side moves are looked at: those of the moving
        3D bodies with all of the plane, and those of its moving 2D bodies with
        the 3D bodies at rest."""
        swap(self.prev_cross, self.cross)
        swap(self.prev_cross_points, self.cross_points)
        swap(self.prev_faces, self.faces)
        self.cross.clear()
        self.cross_points.clear()
        self.faces.clear()
        self._sensed.clear()
        self._laid.clear()
        self._on_tiles.clear()
        self._deep3.clear()
        self._deep2.resize(len(self.planes), List[Int]())
        for pk in range(len(self.planes)):
            self._deep2[pk].clear()
        self.prev_cross_index.clear()
        for k in range(len(self.prev_cross) - 1, -1, -1):  # of several rows of a pair, the first
            var pc = self.prev_cross[k]
            self.prev_cross_index[_cross_key(pc.plane, pc.a, pc.b)] = k
        self.prev_face_index.clear()
        self._lay3.clear()
        if len(self.prev_faces) + len(self._woken) + len(self._landed) > 0:
            self._lay3.resize(len(self.w3.alive), False)
        for k in range(len(self._landed)):
            var on = self._landed[k]
            if self.w3.gen[on.a] == on.gen_a and self._gen2(on.plane, on.b) == on.gen_b:
                self.prev_face_index[_cross_key(on.plane, on.a, on.b)] = -2 - on.side
                self._lay3[on.a] = True
        for k in range(len(self._woken)):
            var key = self._woken[k][0]
            self.prev_face_index[key] = -2 - self._woken[k][1]
            if self._woken[k][1] != 0:
                self._lay3[(key >> 24) & 0xFFFFFF] = True
        for k in range(len(self.prev_faces) - 1, -1, -1):
            ref of = self.prev_faces[k]
            self.prev_face_index[_cross_key(of.plane, of.a, of.b)] = k
            self._lay3[of.a] = True
        for on in self._landed:
            var k = self.prev_face_index.get(_cross_key(on.plane, on.a, on.b), -1)
            if k >= 0:
                self.prev_faces[k].swept = True
        # the 3D bodies that have to see all of a plane: also the sensors at
        # rest, whose overlaps with bodies at rest go on
        var seers = self.w3._active.copy()
        if self.events_on:
            for k in range(len(self.w3._zones)):
                if not self.w3._moves(self.w3._zones[k]):
                    seers.append(self.w3._zones[k])
            sort(seers)
        for pk in range(len(self.planes)):
            if self.broadphase:
                self._collide_plane(pk, seers, dt)
                continue
            var all = List[Int]()
            for j in range(len(self.w2s[pk].alive)):
                if self.w2s[pk].alive[j]:
                    all.append(j)
            for i in range(len(self.w3.alive)):
                if self.w3.alive[i]:
                    self.pair_tests += len(all)
                    var s = self._slice(pk, i, dt)
                    if s.across and s.tips != 0:
                        s.foot = self._foot(s, all, dt)
                    self._meet_plane(s, all, dt)
                    if self._has_tiles(pk):
                        self._meet_map(s, dt)

    def _collide_plane(mut self, pk: Int, seers: List[Int], dt: Real):
        var sensing = self.events_on and (self.w3._sensors or self.w2s[pk]._sensors)
        var moving = len(self.w2s[pk].order)
        var tiles = self._has_tiles(pk)
        if moving + len(self.w2s[pk]._statics) == 0 and not tiles and not (sensing and len(self.w2s[pk]._sleepers) > 0):
            return
        var wide: Real = 0
        var fast: Real = 0
        var near = List[Int]()
        # (3D body at rest, moving 2D body or 2D sensor)
        var pairs = List[Int]()
        for k in range(moving + (len(self.w2s[pk]._zones) if sensing else 0)):
            var j = self.w2s[pk].order[k] if k < moving else self.w2s[pk]._zones[k - moving]
            var span = self.w2s[pk].hi[j][0] - self.w2s[pk].lo[j][0]
            if span < 0 or (k >= moving and self.w2s[pk]._moves(j)):
                continue
            if k < moving:
                wide = max(wide, span)
                fast = max(fast, len2(self.w2s[pk].v[j]))
            var box = self._around(pk, j, dt)
            near.clear()
            self.pair_tests += _resting_near(self.w3, True, Place.static, box, near)
            if sensing and (self.w2s[pk].sensor[j] or self.w3._sensors):
                self.pair_tests += _resting_near(self.w3, True, Place.sleep, box, near)
            for q in range(len(near)):
                pairs.append((near[q] << 32) | j)
        sort(pairs)
        var p = 0
        var c = 0
        while p < len(pairs) or c < len(seers):
            var i = pairs[p] >> 32 if p < len(pairs) else Int.max
            var sees = c < len(seers) and seers[c] <= i
            if sees:
                i = seers[c]
                c += 1
            near.clear()
            while p < len(pairs) and pairs[p] >> 32 == i:
                near.append(pairs[p] & 0xFFFFFFFF)
                p += 1
            if self.w3.lo[i][0] > self.w3.hi[i][0]:
                continue
            var s = self._slice(pk, i, dt)
            if s.misses():
                continue
            if sees:
                var box = self._footprint(s, fast, dt)
                near.clear()
                self._moving_near(pk, box, wide, near)
                self.pair_tests += _resting_near(self.w2s[pk], True, Place.static, box, near)
                if sensing and (self.w3.sensor[i] or self.w2s[pk]._sensors):
                    self.pair_tests += _resting_near(self.w2s[pk], True, Place.sleep, box, near)
                sort(near)
            if s.across and s.tips != 0:
                s.foot = self._foot(s, near, dt)
            self._meet_plane(s, near, dt)
            if tiles and sees:
                self._meet_map(s, dt)

    @always_inline
    def _has_tiles(self, pk: Int) -> Bool:
        return self.w2s[pk].tiles.width > 0 and self.w2s[pk].tiles.height > 0

    def _pressed(self, pk: Int) -> Bool:
        """Does gravity press 3D bodies on the plane: is it less than 45
        degrees from the normal? Else the plane is seen from the side."""
        var g = self.w3.gravity
        var down = dot(g, self.planes[pk].n)
        return Real(2) * down * down > dot(g, g)

    def _meet_map(mut self, s: _Slice, dt: Real):
        """The contacts of a moving 3D body with the tile map of its plane.

        Beside the tiles it stands on every cell that its cross-section
        touches, as a 2D body does. Whether it lies on one of them instead is
        decided as for a 2D body. All that it lies on, and comes down on, is
        one sheet (`TileSheet`)."""
        var pk = s.plane
        var i = s.a
        if s.misses() or self.w3.motion[i] != Motion.dynamic or self.w3.sensor[i] or not self.w3._moves(i):
            return
        var met = self._met(s, -1)
        var lay = met if met > 0 and s.sides & met != 0 else 0
        var sides = lay | self._new_sides(s, -1, max(met, 0))
        var me = s
        var cells = List[CellMark]()
        var sunk = 0  # `_sunk_side`
        if s.across:
            var pl = self.planes[pk]
            ref ws = self.w3.world_shape[i]
            me.half = Vec2(_either(ws, pl.u), _either(ws, pl.v)) + LINEAR_SLOP
            var touched = self._touched_cells(s, sides != 0 and self._pressed(pk), dt)
            sunk = self._sunk_side(s, met, touched)
            if _squeezed(touched) > 0:
                me.tips = 0  # the cells on both sides of it hold it in the plane
            me.sides |= sunk
            var all_of_them = True
            var bare = self._hits_bare(s, touched, dt)
            for k in range(len(touched)):
                ref t = touched[k]
                ref g = self.w2s[pk].tiles
                var side = 0
                # nothing lies on a one-way cell that gravity does not press it on
                if g.kinds[t.cell] != Tile.one_way or self._pressed(pk):
                    var plate = Plate(g.cell_shape(t.cell % g.width, t.cell // g.width))
                    var over = List[OverPoint]()
                    side = self._lies_on(me, -1, plate, met if met != 0 else sunk, dt, t.m, over)
                if side == 0:
                    self._cross_add(s, -1, t.m, dt, t.cell, bare)
                all_of_them = all_of_them and (side == sunk or t.gap() >= 0)
                sides |= side
                cells.append(CellMark(t.cell, side))
                self._laid.append((_cross_key(pk, i, -1), CellMark(t.cell, side)))
            sides |= sunk
            if sunk != 0:
                lay = sunk
            if not all_of_them:
                sunk = 0  # a plank through a hole that lies on some rims and stands beside others
        var pts = List[OverPoint]()
        var on = List[CellMark]()
        if sides != 0:
            var comes = lay == 0
            if comes:
                lay = s.side if sides & s.side != 0 else (ABOVE + BELOW) - s.side
            self._over_tiles(me, self.w3.world_shape[i], sides, lay, sunk != 0, comes, cells, dt, pts, on)
        var in_plane = s.aside and abs(s.centre[2]) <= FACE_DEPTH
        if len(pts) == 0 and s.across and not in_plane and self._in_tiles(s):
            # it came into the tiles where no rule let it land, and has no way out in the plane: a box that turned under
            # the rim of a hole went on through the floor beside it. One that starts in a wall and moves in the plane
            # stays there, as a 2D body does
            sides = s.side
            lay = s.side
            sunk = s.side
            cells.clear()
            self._over_tiles(me, self.w3.world_shape[i], sides, lay, True, False, cells, dt, pts, on)
        if len(pts) > 0 and self._turns_on(i):
            self._on_tiles.append(_LaysOn(me, sides, lay, sunk != 0, cells))
        var at = self.w3.world_shape[i]
        self._tiles_add(s, at, pts, on, dt)

    def _tiles_add(mut self, s: _Slice, ws: Shape3, pts: List[OverPoint], on: List[CellMark], dt: Real):
        if len(pts) <= OVER_MAX:
            for k in range(len(pts)):
                self._face_add(s, ws, -1, on[k].side, pts[k], on[k].cell)
            return
        var look = self._above(s, -1, ABOVE, dt)
        var kept = fewest_low(pts, look, OVER_MAX) if ws.kind == ShapeKind.hull else fewest(pts, look, OVER_MAX)
        for k in range(len(kept)):
            self._face_add(s, ws, -1, on[kept[k]].side, pts[kept[k]], on[kept[k]].cell)

    def _touched_cells(self, s: _Slice, lies: Bool, dt: Real, more: Real = 0) -> List[_Touched]:
        """The cells of the tile map that the cross-section of `s` touches, or
        can reach within this tick. A body that `lies` on the map or comes
        down on it, pressed on it, is on the one-way cells too, however deep it came down.
        `more`: how much farther to look."""
        ref g = self.w2s[s.plane].tiles
        var spec = SPECULATIVE + len2(s.v) * dt + self.w3.turn[s.a] + more
        var b = s.placed.bounds()
        var by = s.v * dt
        var near = self._cells_in(s.plane, min(b[0], b[0] + by) - SPECULATIVE - self.w3.turn[s.a] - more, max(b[1], b[1] + by) + SPECULATIVE + self.w3.turn[s.a] + more)
        var one_way = self.w3.drop_ticks[s.a] == 0
        # the body's centre where its cross-section has it, whose own middle jumps when the body turns
        var mid = Vec2(s.centre[0], s.centre[1])
        var at = g.cell_of(mid)
        # its own centre is in a tile when it came through a hole on a slant: no face has that outside
        var clear = g.get(at[0], at[1]) == Tile.empty
        var middle = Optional(mid) if clear and outside(s.placed, mid) <= 0 else None
        var out = List[_Touched]()
        for y in range(near[1], near[3] + 1):
            var depth = Real.max if self._stood_on_row(s, y) else ONE_WAY_TOLERANCE
            for x in range(near[0], near[2] + 1):
                if g.get(x, y) == Tile.empty:
                    continue
                var m = collide_tile(g, x, y, s.placed, spec, one_way, depth, middle, ALL_AROUND if lies else 0).flipped()
                if m.count > 0:
                    out.append(_Touched(y * g.width + x, m))
        return out^

    def _sunk_side(self, s: _Slice, met: Int, touched: List[_Touched]) -> Int:
        """The side of the plane on which the tiles hold the 3D body of `s`
        however deep it is in them, or 0.

        Over solid tiles with the middle of its cross-section it goes on as it
        lay. Over a hole that this does not fit in it gets on the rims when it
        comes along the normal, or is out along it sooner; a box that slides in
        the plane into a corridor narrower than itself stays in it."""
        if met > 0 and self._in_tiles(s):
            return s.side
        var tight = _squeezed(touched)
        if tight <= 0:
            return 0
        var sunk_in = _extent(self.w3.world_shape[s.a], _toward(self.planes[s.plane].n, s.centre[2])) - abs(s.centre[2])
        if not s.aside or abs(s.comes) > len2(s.v) or (abs(s.centre[2]) > FACE_DEPTH and sunk_in < tight):
            return s.side
        return 0

    def _stood_on_row(self, s: _Slice, y: Int) -> Bool:
        """Did the 3D body of `s` stand on a cell of this row in the last tick?
        Then it is still above the one-way ones, however deep its cross-section
        is: a box that turns on the row's edge sinks more than the 2 cm that a
        2D body never does."""
        ref g = self.w2s[s.plane].tiles
        var was = self.prev_cross_index.get(_cross_key(s.plane, s.a, -1), -1)
        while 0 <= was < len(self.prev_cross):
            ref c = self.prev_cross[was]
            if c.plane != s.plane or c.a != s.a or c.b != -1 or c.gen_a != self.w3.gen[s.a]:
                break
            if c.cell // g.width == y and (g.kinds[c.cell] == Tile.one_way or (g.kinds[c.cell] == Tile.solid and c.normal[1] < Real(-0.7))):
                return True
            was += 1
        return False

    def _cells_in(self, pk: Int, lo: Vec2, hi: Vec2) -> Tuple[Int, Int, Int, Int]:
        """The cells (first x and y, last x and y) of a plane's tile map in a
        rectangle of the plane."""
        ref g = self.w2s[pk].tiles
        var a = g.cell_of(lo)
        var b = g.cell_of(hi)
        return (max(a[0], 0), max(a[1], 0), min(b[0], g.width - 1), min(b[1], g.height - 1))

    def _in_tiles(self, s: _Slice) -> Bool:
        """Is the middle of the cross-section of `s` in a solid tile?"""
        var mid = Vec2(0, 0)
        for k in range(s.placed.count):
            mid = mid + s.placed.vert(k) * (Real(1) / Real(s.placed.count))
        ref g = self.w2s[s.plane].tiles
        var c = g.cell_of(mid)
        var kind = g.get(c[0], c[1])
        if kind == Tile.empty or (kind == Tile.one_way and not self._pressed(s.plane)):
            return False
        return outside(g.cell_shape(c[0], c[1]), mid) <= 0

    def _over_tiles(
        self,
        s: _Slice,
        ws: Shape3,
        sides: Int,
        rest: Int,
        sunk: Bool,
        comes: Bool,
        cells: List[CellMark],
        dt: Real,
        mut pts: List[OverPoint],
        mut on: List[CellMark],
    ):
        """The points at which the tiles hold the 3D body of `s`, placed `ws`,
        along the normal, and for each the cell and the side of the plane. `sides` are
        those on which it may lie, `rest` the one on cells that are deep in
        it and not one of `cells`. `sunk`: its cross-section is in the
        tiles. `comes`: it did not lie on them in the last tick."""
        var pk = s.plane
        ref g = self.w2s[pk].tiles
        var at = Vec2(s.centre[0], s.centre[1])
        if comes:
            at = at + self._arriving(s, -1, rest, dt).go
        var sheet = TileSheet(g, at, s.half, self._pressed(pk), cells.copy(), rest, s.across, sunk)
        var found = List[OverPoint]()
        for turn in range(2 if s.across else 1):
            sheet.side = rest if turn == 0 else (ABOVE + BELOW) - rest
            if sides & sheet.side == 0:
                continue
            var look = self._arriving(s, -1, sheet.side, dt) if comes else self._above(s, -1, sheet.side, dt)
            look.at = Vec2(0, 0)
            look.at2 = Vec2(0, 0)
            # through the plane: `keeps` says of each point whether it holds, however deep it is
            if not points_over(ws, look, sheet, found, Real.max if s.across else FACE_DEPTH):
                continue
            for k in range(len(found)):
                var p = found[k]
                pts.append(p)
                on.append(CellMark(max(sheet.cell_at(look.down(p.r) - p.n2 * p.sep, g.cell), 0), sheet.side))

    def _foot(self, s: _Slice, near: List[Int], dt: Real) -> Real:
        """`_Slice.foot`, of the highest of the 2D bodies `near` and tiles that
        it stands on, can come to stand on in this tick, or is less than
        `_UNDERFOOT` above."""
        var pk = s.plane
        var foot = Real.max
        for k in range(len(near)):
            var j = near[k]
            if self.w2s[pk].sensor[j] or not self._filter_ok(pk, s.a, j):
                continue
            var spec = SPECULATIVE + len2(self.w2s[pk].v[j] - s.v) * dt + self.w3.turn[s.a] + self.w2s[pk].turn[j] + _UNDERFOOT
            foot = min(foot, self._level(s, collide(self.w2s[pk].world_shape[j], s.placed, spec).flipped()))
            foot = min(foot, self._stood_on(s, j))
        if self._has_tiles(pk):
            for t in self._touched_cells(s, False, dt, _UNDERFOOT):
                foot = min(foot, self._level(s, t.m))
        return foot

    def _stood_on(self, s: _Slice, j: Int) -> Real:
        """`_Slice.foot` for 2D body j when gravity pressed the body of `s` on
        an edge of it in the last tick; `Real.max` otherwise. The section of a
        thin body that turns until it is parallel to the plane grows by tens
        of centimetres in a tick. The shortest way out of the floor is then to
        the side, and the contact of this tick does not show the floor."""
        var was = self.prev_cross_index.get(_cross_key(s.plane, s.a, j), -1)
        if was < 0 or was >= len(self.prev_cross):
            return Real.max
        ref c = self.prev_cross[was]
        if c.plane != s.plane or c.a != s.a or c.b != j or c.gen_a != self.w3.gen[s.a] or c.gen_b != self._gen2(s.plane, j):
            return Real.max
        var pl = self.planes[s.plane]
        var g = self.w3.gravity
        var on = dot(g, pl.u) * c.normal[0] + dot(g, pl.v) * c.normal[1]
        if on <= 0 or Real(2) * on * on <= dot(g, g):
            return Real.max
        # straight down from its centre to that edge
        ref ws = self.w2s[s.plane].world_shape[j]
        var top = -Real.max
        for k in range(ws.count):
            top = max(top, -dot2(ws.vert(k), c.normal))
        var high = -dot2(Vec2(s.centre[0], s.centre[1]), c.normal) - top - ws.radius
        return high * dot(g, g) / on - LINEAR_SLOP * sqrt(dot(g, g))

    def _level(self, s: _Slice, m: Manifold2) -> Real:
        """`_Slice.foot` for what the cross-section of `s` touches with `m`;
        `Real.max` when gravity does not press it on that."""
        var pl = self.planes[s.plane]
        var g = self.w3.gravity
        var down = Vec2(dot(g, pl.u), dot(g, pl.v))
        var on = dot2(down, m.normal)
        var out = Real.max
        if m.count == 0 or on <= 0 or Real(2) * on * on <= dot(g, g):
            return out
        for q in range(m.count):
            var p = m.point(q)
            # at the surface of the floor, not where the body has sunk in to
            var at = dot2(p.point - Vec2(s.centre[0], s.centre[1]), down) - max(-p.separation, Real(0)) * on
            out = min(out, at - LINEAR_SLOP * sqrt(dot(g, g)))
        return out

    def _meet_plane(mut self, s: _Slice, near: List[Int], dt: Real):
        """The contacts of a 3D body with those of the 2D bodies `near` that it
        touches or can reach within this tick."""
        if s.misses():
            return
        var pk = s.plane
        var i = s.a
        var a_dyn = self.w3.motion[i] == Motion.dynamic
        var m = Manifold2.empty()
        var pts = List[OverPoint]()
        var side = 0
        for nk in range(len(near)):
            var j = near[nk]
            if not self._filter_ok(pk, i, j):
                continue
            if self.w3.sensor[i] or self.w2s[pk].sensor[j]:
                var still = self.w3.motion[i] == Motion.static and self.w2s[pk].motion[j] == Motion.static
                if self.events_on and not still and self._senses(s, j, dt):
                    self._sensed.append(Touch(i, j, pk, sensor=True))
                continue
            if not (a_dyn or self.w2s[pk].motion[j] == Motion.dynamic) or self._sleeps_through(s, j):
                continue
            if self.w3.shape[i].is_ground():
                for g in self._ground_touches(s, j, dt):
                    if (self.w2s[pk].one_way[j] or self.w3.one_way[i]) and not self._one_way_ok(s, j, g):
                        continue
                    self._ground_add(s, j, g)
                continue
            var how = self._meet(s, j, self._met(s, j), dt, m, pts, side)
            if how == Meets.across:
                self._cross_add(s, j, m, dt)
            elif how == Meets.face:
                var at = self.w3.world_shape[i]
                for k in range(len(pts)):
                    self._face_add(s, at, j, side, pts[k])

    def _senses(self, s: _Slice, j: Int, dt: Real) -> Bool:
        """Of the 3D body of `s` and 2D body j, one is a sensor: does the
        cross-section overlap the 2D shape, or does the 3D body stand on it?"""
        if self.w3.shape[s.a].is_ground():
            for g in self._ground_touches(s, j, 0):
                for k in range(g.count):
                    if g.point(k).separation <= 0:
                        return True
            return False
        if s.across and collide(s.placed, self.w2s[s.plane].world_shape[j], Real(0)).count > 0:
            return True
        var m = Manifold2.empty()
        var pts = List[OverPoint]()
        var side = 0
        if s.sides | s.tips != 0 and self._meet(s, j, 0, dt, m, pts, side) == Meets.face:
            for k in range(len(pts)):
                if pts[k].sep <= SPECULATIVE:
                    return True
        return False

    def _sleeps_through(self, s: _Slice, j: Int) -> Bool:
        """One of the two sleeps: the other is near, but `_rouse` saw that it
        does not touch it in this tick. Or both rest."""
        var pk = s.plane
        if self.w3._asleep(s.a) or self.w2s[pk]._asleep(j):
            return True
        return not self.w3._moves(s.a) and not self.w2s[pk]._moves(j)

    def _belt(self, pk: Int, i: Int, j: Int) -> Vec2:
        """Surface velocity of 2D body j relative to 3D body i's, in plane pk."""
        if not self.w3._rich and not self.w2s[pk]._rich:
            return Vec2(0, 0)
        var a = self.planes[pk].dir_to_plane(self.w3._belt_velocity(i))
        return self.w2s[pk]._belt_velocity(j) - Vec2(a[0], a[1])

    def _turn_rows(
        mut self, pk: Int, a: Int, b: Int, held: Bool, sa: Real, sb: Real, n: Vec3, mat: PairMaterial, load: Real, had: Vec3
    ) -> Vec3:
        """`World._solve_turn` between 3D body a and 2D body b (which only
        turns about the plane's normal; `held`: not at all). Returns the
        accumulated impulse, + on b."""
        var pn = self.planes[pk].n
        var ib = Real(0) if held else self.w2s[pk].inv_i[b] * sb
        var rel = pn * (self.w2s[pk].w[b] if b >= 0 else Real(0)) - self.w3.w[a]
        var tb = tangent_basis(n)
        var roll = Vec3(0, 0, 0, 0)
        var spin: Real = 0
        for ax in range(3):
            var t = n if ax == 0 else (tb[0] if ax == 1 else tb[1])
            var along = dot(t, pn)
            var kk = dot(t, self.w3.inv_i[a].matvec(t)) * sa + ib * along * along
            var now = dot(had, t)
            if kk > 0:
                now -= dot(rel, t) / kk
            if ax == 0:
                spin = min(max(now, -mat.spinning * load), mat.spinning * load)
            else:
                roll = roll + t * now
        var cap = mat.rolling * load
        var m2 = dot(roll, roll)
        if m2 > cap * cap:
            roll = roll * (cap / sqrt(m2))
        var now = roll + n * spin
        self._push_turn(pk, a, b, held, sa, sb, now - had)
        return now

    @always_inline
    def _push_turn(mut self, pk: Int, a: Int, b: Int, held: Bool, sa: Real, sb: Real, j: Vec3):
        """Angular impulse -j on 3D body a, +j on 2D body b (`held`: none)."""
        # an infinite limit times no inverse mass is NaN (`World._apply`)
        if self.w3.inv_m[a] > 0:
            self.w3.w[a] = self.w3.w[a] - self.w3.inv_i[a].matvec(j) * sa
        if not held and b >= 0 and self.w2s[pk].inv_m[b] > 0:
            self.w2s[pk].w[b] = self.w2s[pk].w[b] + self.w2s[pk].inv_i[b] * sb * dot(j, self.planes[pk].n)

    @always_inline
    def _ground_touches(self, s: _Slice, j: Int, dt: Real) -> List[Manifold2]:
        """The contacts of 2D body j with the section of the mesh or field of
        `s`, one for each normal, from the ground to the body."""
        var pk = s.plane
        var pl = self.planes[pk]
        ref ws = self.w2s[pk].world_shape[j]
        var b = ws.bounds()
        var spec = SPECULATIVE + len2(self.w2s[pk].v[j] - s.v) * dt + self.w2s[pk].turn[j]
        if self.w3._moves(s.a):  # it turns about its origin, however far that is
            var w = self.w3.w[s.a]
            var o = pl.from_plane(self.w2s[pk].c[j][0], self.w2s[pk].c[j][1], 0) - self.w3.c[s.a]
            var by = cross(w, o)
            spec += (sqrt(dot(by, by)) + sqrt(dot(w, w)) * len2(b[1] - b[0])) * dt
        var out = List[Manifold2]()
        var taken = self._taken_by(pk, s.a, j)
        if taken >= 0:
            var past = self._section_about(self.w3.world_shape[s.a], pk, b[0] - spec, b[1] + spec)
            past.let_out(ws, self.w2s[pk].c[j], self._taken[taken].front, spec, out)
            return out^
        var cut = GroundSection()
        cut.cut(self.w3.world_shape[s.a], CutPlane(pl.origin, pl.u, pl.v, pl.n), b[0] - spec, b[1] + spec)
        cut.touch(ws, self.w2s[pk].c[j], spec, out)
        return out^

    def _taken_by(self, pk: Int, i: Int, j: Int) -> Int:
        """The place in `_taken` of 2D body j and the mesh of 3D body i, -1 for none."""
        for k in range(len(self._taken)):
            var t = self._taken[k]
            if t.plane == pk and t.a == i and t.b == j and t.gen_a == self.w3.gen[i] and t.gen_b == self.w2s[pk].gen[j]:
                return k
        return -1

    def _section_about(self, ground: Shape3, pk: Int, lo: Vec2, hi: Vec2) -> GroundSection:
        """What plane pk cuts from `ground` in the rectangle, or in the first
        larger one that has some of it."""
        var pl = self.planes[pk]
        var cut = GroundSection()
        var more: Real = 0
        var step = len2(hi - lo)
        var bounds = shape_bounds[3](ground)
        var across = bounds[1] - bounds[0]
        var far = 2 * sqrt(dot(across, across)) + step
        while True:
            cut.cut(ground, CutPlane(pl.origin, pl.u, pl.v, pl.n), lo - more, hi + more)
            if len(cut.segs) > 0 or more > far:
                return cut^
            more = 2 * more + step

    def _ground_add(mut self, s: _Slice, j: Int, m: Manifold2):
        """The row of 2D body j against a piece of the section of a mesh or
        field: it does not give way, so one point on the plane is enough."""
        var pk = s.plane
        var i = s.a
        var centre = Vec2(s.centre[0], s.centre[1])
        var first = len(self.cross_points)
        var deepest: Real = 0
        for k in range(m.count):
            var cp = m.point(k)
            var ra = cp.point - centre
            var rb = cp.point - self.w2s[pk].c[j]
            deepest = max(deepest, -cp.separation)
            self.cross_points.append(
                _CrossPoint(ra, rb, cp.separation - dot2(rb - ra, m.normal), 0, 0, 0, 0, 0, Vec3(0, 0, 0, 0), -s.centre[2], False, 0, 0, 0, SolverAim(0, 1, 0), False, 0, 0, 0, False)
            )
        if self.w3.motion[i] == Motion.static and deepest > SWEEP_INSET * shape_inner_radius[2](self.w2s[pk].shape[j], self.w2s[pk].local_center[j]):
            self._deep2[pk].append(j)
        self.cross.append(
            _Cross(
                pk, i, j, -1, m.normal, first, m.count,
                PairMaterial(self.w3._material(i), self.w2s[pk]._material(j)),
                self._belt(pk, i, j), Vec3(0, 0, 0, 0), True, self.w3.gen[i], self._gen2(pk, j), 1, 1, False,
                False,
            )
        )

    def _one_way_pair(self, s: _Slice, j: Int) -> Bool:
        """One-way bodies keep their contacts: of a row of them the next one
        does not hold what comes to its corner."""
        return j >= 0 and (self.w2s[s.plane].one_way[j] or self.w3.one_way[s.a])

    def _flies_past(self, s: _Slice, j: Int, m: Manifold2, dt: Real, cell: Int) -> Bool:
        """Does a ball pass 2D body j or a tile (-1) without its cross-section
        coming to it in this tick? The contact in the plane takes the
        cross-section and the normal as fixed, and pushed the ball aside in
        the air. The contact along the normal goes by the same condition
        (`Sheet.passed_by`): where only that one was left out, this one
        stopped balls that were sunk in the tiles."""
        if m.count != 1 or self.w3.shape[s.a].kind != ShapeKind.sphere or m.point(0).separation <= 0:
            return False
        var at = Vec2(s.centre[0], s.centre[1])
        var within = self.w3.shape[s.a].r + SPECULATIVE
        if j < 0:
            ref g = self.w2s[s.plane].tiles
            return flies_past(g.cell_shape(cell % g.width, cell // g.width), at, Vec2(0, 0), 0, at, s.centre[2], s.v, s.comes, within, dt)
        ref w = self.w2s[s.plane]
        return flies_past(w.world_shape[j], w.c[j], w.v[j], w.w[j], at, s.centre[2], s.v, s.comes, within, dt)

    def _hits_bare(self, s: _Slice, touched: List[_Touched], dt: Real) -> Bool:
        """Does a ball come to a one-way cell in this tick, and to none of the
        cells it has `touched`? The next cell of a row has no contact yet, so
        the contact with the one before has to stop the ball: without it a
        ball that came slanting down got more than 2 cm in, and through.
        Solid cells do not let go, and there the contact slowed balls that
        were sunk in the tiles."""
        if self.w3.shape[s.a].kind != ShapeKind.sphere or len(touched) == 0:
            return False
        ref g = self.w2s[s.plane].tiles
        var at = Vec2(s.centre[0], s.centre[1])
        var by = s.v * dt
        var within = self.w3.shape[s.a].r + SPECULATIVE
        var near = self._cells_in(
            s.plane,
            Vec2(min(at[0], at[0] + by[0]), min(at[1], at[1] + by[1])) - within,
            Vec2(max(at[0], at[0] + by[0]), max(at[1], at[1] + by[1])) + within,
        )
        var low = s.placed.bounds()[0][1]
        var bare = False
        for y in range(near[1], near[3] + 1):
            for x in range(near[0], near[2] + 1):
                var kind = g.get(x, y)
                if kind == Tile.empty:
                    continue
                if kind == Tile.one_way and (self.w3.drop_ticks[s.a] > 0 or low < g.top(y) - ONE_WAY_TOLERANCE):
                    continue
                if flies_past(g.cell_shape(x, y), at, Vec2(0, 0), 0, at, s.centre[2], s.v, s.comes, within, dt):
                    continue
                for k in range(len(touched)):
                    if touched[k].cell == y * g.width + x:
                        return False
                bare = bare or kind == Tile.one_way
        return bare

    def _cross_add(mut self, s: _Slice, j: Int, m: Manifold2, dt: Real, cell: Int = -1, stays: Bool = False):
        """The rows of the 3D body's cross-section against 2D body j, or
        against a cell of the tile map (-1). One that `stays` is made for a
        ball that flies past too."""
        var pk = s.plane
        var i = s.a
        var pl = self.planes[pk]
        var centre = Vec2(s.centre[0], s.centre[1])
        var a_dyn = self.w3.motion[i] == Motion.dynamic
        var b_dyn = j >= 0 and self.w2s[pk].motion[j] == Motion.dynamic
        if not stays and not self._one_way_pair(s, j) and self._flies_past(s, j, m, dt, cell):
            return
        var none = Vec3(0, 0, 0, 0)
        var mid2 = Vec2(0, 0)  # a point well inside the cross-section
        for k in range(s.placed.count):
            mid2 = mid2 + s.placed.vert(k) * (Real(1) / Real(s.placed.count))
        var first = len(self.cross_points)
        var npts = 0
        var lifts = False
        for k in range(m.count):
            var cp = m.point(k)
            var ra = cp.point - centre
            var rb = cp.point - self.w2s[pk].c[j] if j >= 0 else Vec2(0, 0)
            var adj = cp.separation - dot2(rb - ra, m.normal)
            # The 2D body holds the 3D body over the 3D body's whole
            # width along the normal, as a slab would: the point becomes
            # two, at the ends of the line through it along the normal
            # that is inside the 3D body. The line is taken a tenth of the
            # way to the middle of the section: a corner of the section
            # lies on the box's side face, where a yaw of 0.001 cut the
            # line in half or missed the box, and the ends jumped every
            # tick. A sphere, or a line shorter than 2 LINEAR_SLOP, keeps
            # one point at the centre's height (in-plane force and torque
            # about the normal only).
            var on_a = cp.point - m.normal * (cp.separation * Real(0.5))
            var inside = on_a + (mid2 - on_a) * Real(0.1)
            var ch = _chord(self.w3.world_shape[i], pl.from_plane(inside[0], inside[1], 0), pl.n)
            var single: Real = 0
            if self.w3.shape[i].kind == ShapeKind.capsule:
                ch = _straight(self.w3.world_shape[i], s.centre[2], on_a, pl, m.normal, ch)
                single = Real(0.5) * (ch[0] + ch[1]) - s.centre[2]
            if ch[1] - ch[0] > Real(2) * LINEAR_SLOP:
                # The separation was measured in the plane. Where the 3D
                # body leans, its surface is nearer to the slab at one end
                # than at the other: without that nothing pushed a lean
                # back, and stacks slid apart along the normal (up to
                # 16 mm in 10 s).
                var out = pl.u * m.normal[0] + pl.v * m.normal[1]
                var at = pl.from_plane(inside[0], inside[1], 0)
                var mid = _chord(self.w3.world_shape[i], at, out)[1]
                # An edge that hangs below the section carries it, not the
                # nearer end, which is only where a side passes the line: held
                # at both sides of the edge it stayed balanced on that (#319).
                # The edge is not lifted to the slab's face, which threw the
                # section off the 2D body. A body that comes fast keeps both ends.
                var edge = -1
                var rides = dot2(self._cross_dv(pk, i, j, ra, rb, 0), m.normal)
                if abs(rides) * dt < LINEAR_SLOP:
                    var low = _lowest_edge(self.w3.world_shape[i], at, pl.n, out, ch)
                    if low:
                        edge = Int(low.value() - ch[0] > ch[1] - low.value())
                        lifts = dot(self.w3.gravity, out) * self.w3.gravity_scale[i] > 0
                        ch[edge] = low.value()
                for end in range(2):
                    var h = ch[end] + (LINEAR_SLOP if end == 0 else -LINEAR_SLOP)
                    var there = _chord(self.w3.world_shape[i], at + pl.n * h, out)[1]
                    var nearer = there - mid
                    if end == edge:
                        nearer = min(nearer, LINEAR_SLOP)
                    if cp.separation > SPECULATIVE:
                        # not in the 2D body yet: an end that is already beyond its
                        # face stops, and is pushed back once the section touches
                        nearer = min(nearer, cp.separation)
                    self.cross_points.append(_CrossPoint(ra, rb, adj - nearer, 0, 0, 0, 0, 0, none, ch[end] - s.centre[2], False, 0, 0, 0, SolverAim(0, 1, 0), end == 0, 0, 0, 0, False))
                npts += 2
            else:
                self.cross_points.append(_CrossPoint(ra, rb, adj, 0, 0, 0, 0, 0, none, single, False, 0, 0, 0, SolverAim(0, 1, 0), False, 0, 0, 0, False))
                npts += 1
        if a_dyn != b_dyn and (j < 0 or self.w3.motion[i] == Motion.static or self.w2s[pk].motion[j] == Motion.static):
            var deepest: Real = 0
            for k in range(m.count):
                deepest = max(deepest, -m.point(k).separation)
            if a_dyn and deepest > SWEEP_INSET * shape_inner_radius[2](s.placed, mid2):
                self._deep3.append(i)
            elif b_dyn and deepest > SWEEP_INSET * shape_inner_radius[2](self.w2s[pk].shape[j], self.w2s[pk].local_center[j]):
                self._deep2[pk].append(j)
        self.cross.append(
            _Cross(
                pk,
                i,
                j,
                cell,
                m.normal,
                first,
                npts,
                PairMaterial(self.w3._material(i), self.w2s[pk]._material(j)),
                self._belt(pk, i, j),
                Vec3(0, 0, 0, 0),
                not (a_dyn and b_dyn),
                self.w3.gen[i],
                self._gen2(pk, j),
                1,
                1,
                lifts,
                False,
            )
        )

    def _face_add(mut self, s: _Slice, ws: Shape3, j: Int, side: Int, p: OverPoint, cell: Int = -1):
        """Records the 3D body of `s`, placed `ws`, held by 2D body j, or by a
        cell of the tile map (-1), at point `p`."""
        var pk = s.plane
        var i = s.a
        var pl = self.planes[pk]
        var up: Real = 1 if side == ABOVE else -1
        var q3 = pl.to_plane(self.w3.c[i] + p.r)
        var rb = Vec2(q3[0], q3[1]) + p.go - self.w2s[pk].c[j] if j >= 0 else Vec2(0, 0)
        if p.sep < -SWEEP_INSET * shape_inner_radius[3](self.w3.shape[i], self.w3.local_center[i]):
            self._deep3.append(i)
        var approach = -dot(self.w3.v[i] + cross(self.w3.w[i], p.r), p.normal)
        var t1 = pl.u
        var t2 = pl.v
        if not p.level:
            approach += dot2(self._velocity_at(pk, j, rb), p.n2)
            # turned with the normal the shortest way
            var w = cross(pl.n * up, p.normal)
            var f = Real(1) / (Real(1) + dot(pl.n * up, p.normal))
            t1 = t1 + cross(w, t1) + cross(w, cross(w, t1)) * f
            t2 = t2 + cross(w, t2) + cross(w, cross(w, t2)) * f
        self.faces.append(
            _Face(
                plane=pk,
                a=i,
                b=j,
                cell=cell,
                side=side,
                r=p.r,
                normal=p.normal,
                level=p.level,
                n2=p.n2,
                t1=t1,
                t2=t2,
                s1=Vec2(1, 0) if p.level else Vec2(dot(t1, pl.u), dot(t1, pl.v)),
                s2=Vec2(0, 1) if p.level else Vec2(dot(t2, pl.u), dot(t2, pl.v)),
                sep=up * q3[2] if p.level else p.sep,
                normal_impulse=0,
                normal_mass=0,
                rb=rb,
                mat=PairMaterial(self.w3._material(i), self.w2s[pk]._material(j)),
                belt=self._belt(pk, i, j),
                stick=False,
                turn=Vec3(0, 0, 0, 0),
                held_still=self._stays(pk, j),
                scale_a=1,
                scale_b=1,
                tangent_impulse=Vec2(0, 0),
                tangent_mass=Vec2(0, 0),
                on_a=self.w3.q[i].conjugate().rotate(p.r),
                gen_a=self.w3.gen[i],
                gen_b=self._gen2(pk, j),
                arm=shape_core_arm[3](ws, p.r, -p.normal),
                ca=self.w3.c[i],
                qa=self.w3.q[i],
                cb=self.w2s[pk].c[j] if j >= 0 else Vec2(0, 0),
                qb=self.w2s[pk].q[j] if j >= 0 else Rot2.identity(),
                given=0,
                push=Vec3(0, 0, 0, 0),
                again=False,
                approach=max(approach, Real(0)),
                total=0,
                total_t=Vec2(0, 0),
                struck=False,
                swept=False,
            )
        )

    @always_inline
    def _velocity_at(self, pk: Int, j: Int, rb: Vec2) -> Vec2:
        """Of 2D body j at `rb` from its centre; the tile map (-1) does not
        move."""
        return self.w2s[pk].v[j] + cross_sv(self.w2s[pk].w[j], rb) if j >= 0 else Vec2(0, 0)

    @always_inline
    def _moving(self, pk: Int, a: Int, b: Int) -> _Moving:
        if b >= 0:
            return _Moving(self.w3.v[a], self.w3.w[a], self.w2s[pk].v[b], self.w2s[pk].w[b])
        return _Moving(self.w3.v[a], self.w3.w[a], Vec2(0, 0), 0)

    @always_inline
    def _moved(mut self, pk: Int, a: Int, b: Int, m: _Moving):
        self.w3.v[a] = m.va
        self.w3.w[a] = m.wa
        if b >= 0:
            self.w2s[pk].v[b] = m.vb
            self.w2s[pk].w[b] = m.wb

    def _face_prepare(mut self):
        for k in range(len(self.faces)):
            var f = self.faces[k]
            f.scale_a = self.w3._cs(f.a)
            f.scale_b = self._scale2(f.plane, f.b)
            self._face_weigh(f)
            if f.mat.static_friction != f.mat.friction:
                var va = self.w3.v[f.a] + cross(self.w3.w[f.a], f.r)
                var vb = self._velocity_at(f.plane, f.b, f.rb) + f.belt
                var slide = Vec2(dot2(vb, f.s1) - dot(va, f.t1), dot2(vb, f.s2) - dot(va, f.t2))
                f.stick = dot2(slide, slide) < STICK_SPEED * STICK_SPEED
            if self._face_bounces(f):
                self._bounces = True
            self.faces[k] = f
        # warm start: last tick's impulses of the pair, by position, less when
        # a body's scale grew (`_cross_prepare`)
        var first = 0
        while first < len(self.faces):
            var f = self.faces[first]
            var count = 1
            while first + count < len(self.faces) and self.faces[first + count].same_pair(f):
                count += 1
            var was = self.prev_face_index.get(_cross_key(f.plane, f.a, f.b), -1)
            if was >= 0 and self.prev_faces[was].gen_a == f.gen_a and self.prev_faces[was].gen_b == f.gen_b:
                var had = 1
                while was + had < len(self.prev_faces) and self.prev_faces[was + had].same_pair(f):
                    had += 1
                var of = match_points[cap=OVER_MAX](self.faces, first, count, self.prev_faces, was, had)
                for k in range(count):
                    if of[k] >= 0 and not self._face_bounces(self.faces[first + k]):
                        ref old = self.prev_faces[Int(of[k])]
                        ref new = self.faces[first + k]
                        var keep = min(min(old.scale_a / new.scale_a, old.scale_b / new.scale_b), Real(1))
                        new.normal_impulse = old.normal_impulse * keep
                        new.tangent_impulse = old.tangent_impulse * keep
                        new.turn = old.turn * keep
                        if f.b < 0 and old.cell != new.cell:
                            # on a seam it stays with the cell that it had: its touch goes on
                            var p = self.planes[f.plane].to_plane(self.w3.c[f.a] + new.r)
                            if near_cell(self.w2s[f.plane].tiles, old.cell, Vec2(p[0], p[1]) - new.n2 * new.sep):
                                new.cell = old.cell
            first += count

    def _face_weigh(self, mut f: _Face):
        """The masses that the row acts on, from where its point is."""
        var ma = self.w3.inv_m[f.a] * f.scale_a
        var mb: Real = 0
        var ib: Real = 0
        if not f.held_still:
            mb = self.w2s[f.plane].inv_m[f.b] * f.scale_b
            ib = self.w2s[f.plane].inv_i[f.b] * f.scale_b
        var rn = cross(f.r, f.normal)
        var kn = self.w3._im_along(f.a, ma, f.normal) + dot(rn, self.w3.inv_i[f.a].matvec(rn)) * f.scale_a
        if not f.level:
            kn += self._im_part(f.plane, f.b, mb, f.n2) + ib * cross2(f.rb, f.n2) * cross2(f.rb, f.n2)
        f.normal_mass = Real(1) / kn if kn > 0 else Real(0)
        for ti in range(2):
            var t3 = f.t1 if ti == 0 else f.t2
            var t2 = f.s1 if ti == 0 else f.s2
            var rt = cross(f.r, t3)
            var rbt = cross2(f.rb, t2)
            var kt = self.w3._im_along(f.a, ma, t3) + dot(rt, self.w3.inv_i[f.a].matvec(rt)) * f.scale_a + self._im_part(f.plane, f.b, mb, t2) + ib * rbt * rbt
            f.tangent_mass[ti] = Real(1) / kt if kt > 0 else Real(0)

    def _turns_on(self, a: Int) -> Bool:
        """Can the turn of 3D body a bring its side nearer to a plate below it
        in this tick by more than half its thickness? The points and normals
        that it has where the tick begins are then wrong before it ends: a
        board that leaned on a rim and turned flat went into the plate
        (#419)."""
        return self.w3.continuous and self.w3._turn_change(a, shape_inner_radius[3](self.w3.shape[a], self.w3.local_center[a]))

    def _find_faces_again(mut self, h: Real):
        """Before every substep but the first: the points of the 3D bodies that
        turn fast (`_turns_on`) on a 2D body or the tiles, where the bodies
        are now. A point keeps the impulses of the one it was. A pair that
        took an impact it has to give back keeps its points, for
        `_face_rebound`, and so does one that has none now."""
        var any = len(self._on_tiles) > 0
        for k in range(len(self.faces)):
            any = any or (self.faces[k].b >= 0 and self._turns_on(self.faces[k].a))
        if not any:
            return
        var was = List[_Face]()
        var pushed = List[Bool]()
        swap(was, self.faces)
        swap(pushed, self._face_pushed)
        var first = 0
        while first < len(was):
            var count = 1
            var bounces = self._face_bounces(was[first])
            while first + count < len(was) and was[first + count].same_pair(was[first]):
                bounces = bounces or self._face_bounces(was[first + count])
                count += 1
            var at = len(self.faces)
            if not bounces:
                self._face_points(was[first], h)
            var n = len(self.faces) - at
            if n == 0:
                for q in range(first, first + count):
                    was[q].again = False
                    self.faces.append(was[q])
                    self._face_pushed.append(pushed[q])
            else:
                self._face_take(at, n, was, first, count)
                var push = False
                for q in range(first, first + count):
                    push = push or pushed[q]
                for _ in range(n):
                    self._face_pushed.append(push)
            first += count

    def _face_points(mut self, f: _Face, h: Real):
        """Adds the points of the pair of `f` where its bodies are now, if it
        is one that `_find_faces_again` looks at."""
        var pc = self.planes[f.plane].to_plane(self.w3.c[f.a])
        var deep = len(self._deep3)
        var pts = List[OverPoint]()
        if f.b >= 0:
            if not self._turns_on(f.a):
                return
            var s = _Slice(f.plane, f.a, False, False, 0, 0, 0, pc, f.side, Poly2(), Vec2(0, 0), Vec2(0, 0), Real.max)
            var ws = shape_place[3](self.w3.shape[f.a], self.w3._origin(f.a), self.w3.q[f.a])
            var plate = shape_place[2](self.w2s[f.plane].shape[f.b], self.w2s[f.plane]._origin(f.b), self.w2s[f.plane].q[f.b])
            if points_over(ws, self._above(s, f.b, f.side, h), Plate(plate), pts, Real.max):
                for p in pts:
                    self._face_add(s, ws, f.b, f.side, p)
        else:
            for k in range(len(self._on_tiles)):
                if self._on_tiles[k].s.a != f.a or self._on_tiles[k].s.plane != f.plane:
                    continue
                var ws = shape_place[3](self.w3.shape[f.a], self.w3._origin(f.a), self.w3.q[f.a])
                var pl = self.planes[f.plane]
                ref l = self._on_tiles[k]
                l.s.centre = pc
                l.s.half = Vec2(_either(ws, pl.u), _either(ws, pl.v)) + LINEAR_SLOP
                var s = l.s
                var on = List[CellMark]()
                self._over_tiles(s, ws, l.sides, l.rest, l.sunk, False, l.cells, h, pts, on)
                self._tiles_add(s, ws, pts, on, h)
        self._deep3.shrink(deep)  # only what was so when the tick began counts

    def _face_take(mut self, at: Int, n: Int, was: List[_Face], first: Int, count: Int):
        """The rows `faces[at : at + n]` go on from those that the pair had."""
        var of = match_points[cap=OVER_MAX](self.faces, at, n, was, first, count)
        var pl = self.planes[was[first].plane]
        var given: Real = 0
        var push = Vec3(0, 0, 0, 0)
        var struck = False
        for q in range(first, first + count):
            ref o = was[q]
            given += o.given + o.total
            push = push + o.push + o.pushes(pl)
            struck = struck or o.struck
        for k in range(n):
            var f = self.faces[at + k]
            f.scale_a = was[first].scale_a
            f.scale_b = was[first].scale_b
            f.approach = was[first].approach
            f.struck = struck
            f.again = True
            if k == 0:
                f.swept = was[first].swept
                f.given = given
                f.push = push
            self._face_weigh(f)
            if of[k] >= 0:
                ref o = was[Int(of[k])]
                f.normal_impulse = o.normal_impulse
                f.tangent_impulse = o.tangent_impulse
                f.turn = o.turn
                f.stick = o.stick
                f.approach = o.approach
            self.faces[at + k] = f

    @always_inline
    def _face_bounces(self, f: _Face) -> Bool:
        return f.mat.restitution != 0 and f.approach >= self.w2s[f.plane].restitution_threshold

    def _im_part(self, pk: Int, b: Int, im: Real, d: Vec2) -> Real:
        """`World._im_along` of 2D body b for the part `d`, in the plane, of a
        unit vector."""
        return self.w2s[pk]._im_along(b, im, d) if self.w2s[pk]._locks else im * dot2(d, d)

    @always_inline
    def _face_push(self, f: _Face, j3: Vec3, j2: Vec2, mut m: _Moving):
        """Impulse j3 on the 3D body and j2 on the 2D body, at the point."""
        m.va = m.va + self.w3._free_part(f.a, j3) * (self.w3.inv_m[f.a] * f.scale_a)
        m.wa = m.wa + self.w3.inv_i[f.a].matvec(cross(f.r, j3)) * f.scale_a
        if not f.held_still:
            m.vb = m.vb + self.w2s[f.plane]._free_part(f.b, j2) * (self.w2s[f.plane].inv_m[f.b] * f.scale_b)
            m.wb = m.wb + self.w2s[f.plane].inv_i[f.b] * f.scale_b * cross2(f.rb, j2)

    def _face_warm_start(mut self):
        var k = 0
        while k < len(self.faces):
            var pk = self.faces[k].plane
            var a = self.faces[k].a
            var b = self.faces[k].b
            var m = self._moving(pk, a, b)
            var first = k
            while k < len(self.faces) and self.faces[k].of_pair(pk, a, b):
                ref f = self.faces[k]
                # the 3D body takes the normal impulse and -tangent; the 2D body the reverse
                var j3 = f.normal * f.normal_impulse - f.t1 * f.tangent_impulse[0] - f.t2 * f.tangent_impulse[1]
                var j2 = f.tangent_impulse
                if not f.level:
                    j2 = f.s1 * f.tangent_impulse[0] + f.s2 * f.tangent_impulse[1] - f.n2 * f.normal_impulse
                self._face_push(f, j3, j2, m)
                k += 1
            self._moved(pk, a, b, m)
            for i in range(first, k):
                var f = self.faces[i]
                if f.mat.rolling > 0 or f.mat.spinning > 0:
                    self._push_turn(pk, a, b, f.held_still, f.scale_a, f.scale_b, f.turn)

    def _face_solve(mut self, inv_h: Real, s: Soft, use_bias: Bool):
        """The rows of a pair follow each other: where its bodies are, and
        their velocities, are read once for all of them."""
        var max_push = self.w3.max_push
        var k = 0
        while k < len(self.faces):
            var pk = self.faces[k].plane
            var a = self.faces[k].a
            var b = self.faces[k].b
            var m = self._moving(pk, a, b)
            var dqa = rot_delta[3](self.w3.q[a], self.faces[k].qa)
            var dca = self.w3.c[a] - self.faces[k].ca
            var dqb = rot_delta[2](self.w2s[pk].q[b], self.faces[k].qb) if b >= 0 else Rot2.identity()
            var dcb = self.w2s[pk].c[b] - self.faces[k].cb if b >= 0 else Vec2(0, 0)
            var first = k
            var hit = False
            while k < len(self.faces) and self.faces[k].of_pair(pk, a, b):
                var had = self.faces[k].normal_impulse
                self._face_normal(k, m, dqa, dca, dqb, dcb, inv_h, s, use_bias, max_push)
                hit = hit or abs(self.faces[k].normal_impulse - had) > PAIR_IMPACT * self.faces[k].normal_mass
                k += 1
            # `World._even_out`, for a body that lies on a plate or on tiles
            for _ in range(PAIR_ROUNDS if hit and k - first > 1 else 0):
                var load: Real = 0
                var most: Real = 0
                for i in range(first, k):
                    var had = self.faces[i].normal_impulse
                    self._face_normal(i, m, dqa, dca, dqb, dcb, inv_h, s, use_bias, max_push)
                    load += self.faces[i].normal_impulse
                    most = max(most, abs(self.faces[i].normal_impulse - had))
                if not (most > PAIR_EVEN * load):
                    break
            # friction after all normal rows: held by an impulse that the
            # rounds take back, it turned the body
            for i in range(first, k):
                if self.faces[i].mat.rolling > 0 or self.faces[i].mat.spinning > 0:
                    var f = self.faces[i]
                    self._moved(pk, a, b, m)
                    var turn = self._turn_rows(
                        pk, a, b, f.held_still, f.scale_a, f.scale_b, f.normal, f.mat, f.normal_impulse, f.turn
                    )
                    self.faces[i].turn = turn
                    m = self._moving(pk, a, b)
                self._face_friction(i, m)
            self._moved(pk, a, b, m)

    @always_inline
    def _face_normal(
        mut self, k: Int, mut m: _Moving, dqa: Quat, dca: Vec3, dqb: Rot2, dcb: Vec2, inv_h: Real, s: Soft, use_bias: Bool,
        max_push: Real,
    ):
        ref f = self.faces[k]
        var sep = f.sep + dot(dca + (dqa.rotate(f.arm) - f.arm), f.normal)
        var vn = dot(m.va + cross(m.wa, f.r), f.normal)
        if not f.level:
            sep -= dot2(dcb + (dqb.rotate(f.rb) - f.rb), f.n2)
            vn -= dot2(m.vb + cross_sv(m.wb, f.rb), f.n2)
        var bias: Real = 0
        var mass_scale: Real = 1
        var impulse_scale: Real = 0
        if sep > 0:
            bias = sep * inv_h
        elif use_bias:
            bias = max(s.bias_rate * sep, -max_push)
            mass_scale = s.mass_scale
            impulse_scale = s.impulse_scale
        var imp = -f.normal_mass * mass_scale * (vn + bias) - impulse_scale * f.normal_impulse
        var new_imp = max(f.normal_impulse + imp, Real(0))
        imp = new_imp - f.normal_impulse
        f.normal_impulse = new_imp
        f.struck = f.struck or new_imp > 0
        if f.level:
            m.va = m.va + self.w3._free_part(f.a, f.normal) * (imp * self.w3.inv_m[f.a] * f.scale_a)
            m.wa = m.wa + self.w3.inv_i[f.a].matvec(cross(f.r, f.normal * imp)) * f.scale_a
        else:
            self._face_push(f, f.normal * imp, f.n2 * -imp, m)

    @always_inline
    def _face_friction(mut self, k: Int, mut m: _Moving):
        """Between the 3D body's point and the 2D body."""
        ref f = self.faces[k]
        var ma = self.w3.inv_m[f.a]
        for ti in range(2):
            var t3 = f.t1 if ti == 0 else f.t2
            var t2 = f.s1 if ti == 0 else f.s2
            var vb = m.vb + cross_sv(m.wb, f.rb)
            var vt = dot2(vb, t2) - dot(m.va + cross(m.wa, f.r), t3) + dot2(f.belt, t2)
            var jt = -f.tangent_mass[ti] * vt
            var max_f = (f.mat.static_friction if f.stick else f.mat.friction) * f.normal_impulse
            var new_jt = min(max(f.tangent_impulse[ti] + jt, -max_f), max_f)
            jt = new_jt - f.tangent_impulse[ti]
            f.tangent_impulse[ti] = new_jt
            # +jt on the 2D body, -jt on the 3D body
            m.va = m.va - self.w3._free_part(f.a, t3) * (jt * ma * f.scale_a)
            m.wa = m.wa - self.w3.inv_i[f.a].matvec(cross(f.r, t3 * jt)) * f.scale_a
            if not f.held_still:
                ref w2 = self.w2s[f.plane]
                m.vb = m.vb + w2._free_part(f.b, t2) * (jt * w2.inv_m[f.b] * f.scale_b)
                m.wb = m.wb + w2.inv_i[f.b] * f.scale_b * cross2(f.rb, t2 * jt)

    def _cross_mass(mut self):
        """Tells each world about the heavier bodies of the other dimension
        that its bodies touch through a 3D-2D contact (`World.ext_mass`), so
        `max_mass_ratio` holds across dimensions: a 2D plate under a heavy 3D
        box acts, in every contact row it is in, with at least the box's
        mass / `max_mass_ratio`, and so do the 2D bodies stacked with it.
        A group that something holds in any of the worlds is held in all
        (`World.ext_held`). A 3D and a 2D body that meet in flight are not:
        scaled, they made up to 13 % of their momentum in one tick. A plane
        gives no way along its normal, but nothing holds a loose 2D body in the
        plane: with one that lies under a 3D body taken for held, the momentum
        in the plane changed by up to 16 %. The 3D bodies that gravity presses
        on it are held, for what is stacked on them: a box 100 times as heavy
        as the two below it sank by 98 mm else, not by 10.
        Called before the worlds' `_prepare`, which reads it.

        A 3D body on the rim of a plate wedges it aside, and counts as well.
        One that lies flat does not push the plate along, and a plate never
        weighs on what lies on it.

        One hop only: the partner's own mass counts, not that of the group
        it is stacked in. An impact (closing faster than
        `restitution_threshold`) counts only when the lighter body is itself
        slower than that along the normal or was scaled last step, the rule
        of `World._mass_scales` (a light body in flight is not made heavier)."""
        self.w3.ext_mass = List[Real](length=len(self.w3.alive), fill=0)
        self.w3.ext_held = List[Bool](length=len(self.w3.alive), fill=False)
        for pk in range(len(self.w2s)):
            self.w2s[pk].ext_mass = List[Real](length=len(self.w2s[pk].alive), fill=0)
            self.w2s[pk].ext_held = List[Bool](length=len(self.w2s[pk].alive), fill=False)
        if len(self.cross) + len(self.faces) == 0:
            return
        var at = self._offsets()
        var n = at[len(self.w2s)]
        var parent = List[Int](capacity=n)
        for i in range(n):
            parent.append(i)
        var held = List[Bool](length=n, fill=False)
        self.w3._join_held(parent, held, 0)
        for pk in range(len(self.w2s)):
            self.w2s[pk]._join_held(parent, held, at[pk])
        for k in range(len(self.cross)):
            var a = self.cross[k].a
            var pk = self.cross[k].plane
            var b = self.cross[k].b
            var gives = b >= 0 and self.w2s[pk].motion[b] == Motion.dynamic  # b < 0: the tile map
            if self.w3.motion[a] == Motion.dynamic and gives:
                join(parent, a, at[pk] + b)
                continue
            held[a] = True
            if b >= 0:
                held[at[pk] + b] = True
        for k in range(len(self.faces)):
            var a = self.faces[k].a
            var b = self.faces[k].b
            var pk = self.faces[k].plane
            if b >= 0 and self.w3.motion[a] == Motion.dynamic and self.w2s[pk].motion[b] == Motion.dynamic:
                join(parent, a, at[pk] + b)
                continue
            held[a] = True
            if b >= 0:
                held[at[pk] + b] = True
        for i in range(n):
            if held[i]:
                held[root(parent, i)] = True
        for k in range(len(self.cross)):
            var a = self.cross[k].a
            var pk = self.cross[k].plane
            self.w3.ext_held[a] = held[root(parent, a)]
            if self.cross[k].b >= 0:
                self.w2s[pk].ext_held[self.cross[k].b] = held[root(parent, at[pk] + self.cross[k].b)]
        for k in range(len(self.faces)):
            var a = self.faces[k].a
            self.w3.ext_held[a] = self.w3.ext_held[a] or held[root(parent, a)] or self._pressed(self.faces[k].plane)
            if self.faces[k].b >= 0:
                var b = at[self.faces[k].plane] + self.faces[k].b
                self.w2s[self.faces[k].plane].ext_held[self.faces[k].b] = held[root(parent, b)]
        for k in range(len(self.cross)):
            var ct = self.cross[k]
            var pk = ct.plane
            var a = ct.a
            var b = ct.b
            if b < 0 or self.w3.motion[a] != Motion.dynamic or self.w2s[pk].motion[b] != Motion.dynamic:
                continue
            var m3 = self.w3.mass[a]
            var m2 = self.w2s[pk].mass[b]
            var light_is_3d = m3 < m2
            var thr = self.w2s[pk].restitution_threshold
            var pl = self.planes[pk]
            var v3 = self.w3.v[a]
            var own3 = dot2(Vec2(dot(v3, pl.u), dot(v3, pl.v)), ct.normal)
            var own2 = dot2(self.w2s[pk].v[b], ct.normal)
            var was_scaled = self._was_scaled(pk, a, b)
            var thrown = False
            for p in range(ct.first, ct.first + ct.count):
                var sp = self.cross_points[p]
                if dot2(self._cross_dv(pk, a, b, sp.ra, sp.rb, sp.ha), ct.normal) < -thr:
                    var own = own3 if light_is_3d else own2
                    if abs(own) > thr and not was_scaled:
                        thrown = True
            if not thrown:
                self._heavier(pk, a, b)
        for k in range(len(self.faces)):
            ref f = self.faces[k]
            if f.level or f.held_still or self.w2s[f.plane].motion[f.b] != Motion.dynamic or self.w3.mass[f.a] <= self.w2s[f.plane].mass[f.b]:
                continue
            var thr = self.w2s[f.plane].restitution_threshold
            if f.approach > thr and abs(dot2(self.w2s[f.plane].v[f.b], f.n2)) > thr and not self._was_scaled(f.plane, f.a, f.b):
                continue
            var pk = f.plane
            var a = f.a
            var b = f.b
            self._heavier(pk, a, b)

    def _was_scaled(self, pk: Int, a: Int, b: Int) -> Bool:
        """Did the lighter of 3D body a and 2D body b act as a heavier one in
        the last tick?"""
        if self.w3.mass[a] < self.w2s[pk].mass[b]:
            return a < len(self.w3.cscale) and self.w3.cscale[a] < 1
        return b < len(self.w2s[pk].cscale) and self.w2s[pk].cscale[b] < 1

    def _heavier(mut self, pk: Int, a: Int, b: Int):
        """The lighter of 3D body a and 2D body b carries the other."""
        var m3 = self.w3.mass[a]
        var m2 = self.w2s[pk].mass[b]
        if m3 < m2:
            self.w3.ext_mass[a] = max(self.w3.ext_mass[a], m2)
        else:
            self.w2s[pk].ext_mass[b] = max(self.w2s[pk].ext_mass[b], m3)

    def _cross_prepare(mut self, dt: Real):
        for k in range(len(self.cross)):
            var ct = self.cross[k]
            var pn = self.planes[ct.plane].n
            var sa = self.w3._cs(ct.a)
            var sb = self._scale2(ct.plane, ct.b)
            var ma = self.w3.inv_m[ct.a] * sa
            var pl = self.planes[ct.plane]
            var mb = self.w2s[ct.plane].inv_m[ct.b] * sb if ct.b >= 0 else Real(0)
            var ib = self.w2s[ct.plane].inv_i[ct.b] * sb if ct.b >= 0 else Real(0)
            var n = ct.normal
            var t = right_perp(n)
            var n3 = pl.u * n[0] + pl.v * n[1]
            var t3 = pl.u * t[0] + pl.v * t[1]
            ct.scale_a = sa
            ct.scale_b = sb
            self.cross[k] = ct
            # last tick's impulses of the same pair, point by point. They were
            # sized for last tick's mass scales: when a body's scale grew they
            # shrink by old / new, as in `World._prepare`. The points are
            # matched by position: feature ids follow the corners of the
            # cross-section, whose numbers change when it leans the other way
            # by a bit. A column lost its whole load at every such change and
            # its top moved at 0.09 m/s for good.
            var old = self.prev_cross_index.get(_cross_key(ct.plane, ct.a, ct.b), -1)
            if ct.b < 0:
                old = self._row_of_cell(self.prev_cross, old, ct)
            elif self.w3.shape[ct.a].is_ground():
                old = self._row_of_normal(self.prev_cross, old, ct)
            var keep: Real = 1
            if old >= 0:
                var oc = self.prev_cross[old]
                if oc.gen_a != ct.gen_a or oc.gen_b != ct.gen_b:
                    old = -1
                else:
                    if sa > oc.scale_a:
                        keep = min(keep, oc.scale_a / sa)
                    if sb > oc.scale_b:
                        keep = min(keep, oc.scale_b / sb)
            var to_body = self.w3.q[ct.a].conjugate()
            for p in range(ct.first, ct.first + ct.count):
                ref sp = self.cross_points[p]
                sp.on_a = to_body.rotate(pl.u * sp.ra[0] + pl.v * sp.ra[1] + pn * sp.ha)
            var from_points = SIMD[DType.int32, MANIFOLD_MAX](-1)
            if old >= 0:
                var oc = self.prev_cross[old]
                from_points = match_points(self.cross_points, ct.first, ct.count, self.prev_cross_points, oc.first, oc.count)
                self.cross[k].turn = oc.turn * keep
            if self.w3.motion[ct.a] == Motion.kinematic and ct.b >= 0:
                self._edge_speeds(ct, dt)
            for p in range(ct.first, ct.first + ct.count):
                var sp = self.cross_points[p]
                var q = Int(from_points[p - ct.first])
                if ct.mat.restitution != 0:
                    sp.rel_vel = dot2(self._cross_dv(ct.plane, ct.a, ct.b, sp.ra, sp.rb, sp.ha), n)
                    if sp.rel_vel <= -self.w2s[ct.plane].restitution_threshold:
                        # as in `World._prepare`: this load does not go on
                        self._bounces = True
                        self.cross[k].turn = Vec3(0, 0, 0, 0)
                        q = -1
                if q >= 0:
                    sp.normal_impulse = self.prev_cross_points[q].normal_impulse * keep
                    sp.tangent_impulse = self.prev_cross_points[q].tangent_impulse * keep
                var r3 = pl.u * sp.ra[0] + pl.v * sp.ra[1] + pn * sp.ha
                var cn = cross(r3, pl.u * n[0] + pl.v * n[1])
                var rnb = cross2(sp.rb, n)
                var kn = self.w3._im_along(ct.a, ma, n3) + self.w2s[ct.plane]._im_along(ct.b, mb, n) + dot(cn, self.w3.inv_i[ct.a].matvec(cn)) * sa + ib * rnb * rnb
                sp.normal_mass = Real(1) / kn if kn > 0 else Real(0)
                var ctn = cross(r3, pl.u * t[0] + pl.v * t[1])
                var rtb = cross2(sp.rb, t)
                var kt = self.w3._im_along(ct.a, ma, t3) + self.w2s[ct.plane]._im_along(ct.b, mb, t) + dot(ctn, self.w3.inv_i[ct.a].matvec(ctn)) * sa + ib * rtb * rtb
                sp.tangent_mass = Real(1) / kt if kt > 0 else Real(0)
                if sp.ends:
                    var far = pl.u * sp.ra[0] + pl.v * sp.ra[1] + pn * self.cross_points[p + 1].ha
                    var turned = self.w3.inv_i[ct.a].matvec(cn) * sa
                    var turned_t = self.w3.inv_i[ct.a].matvec(ctn) * sa
                    sp.with_end = self.w3._im_along(ct.a, ma, n3) + self.w2s[ct.plane]._im_along(ct.b, mb, n) + dot(cross(far, n3), turned) + ib * rnb * rnb
                    sp.with_end_t = self.w3._im_along(ct.a, ma, t3) + self.w2s[ct.plane]._im_along(ct.b, mb, t) + dot(cross(far, t3), turned_t) + ib * rtb * rtb
                if self.events_on:
                    sp.approach = max(-dot2(self._cross_dv(ct.plane, ct.a, ct.b, sp.ra, sp.rb, sp.ha), n), Real(0))
                if ct.mat.static_friction != ct.mat.friction:
                    var slide = dot2(self._cross_dv(ct.plane, ct.a, ct.b, sp.ra, sp.rb, sp.ha) + ct.belt, t)
                    sp.stick = abs(slide) < STICK_SPEED
                self.cross_points[p] = sp

    @staticmethod
    def _row_of_cell(rows: List[_Cross], first: Int, ct: _Cross) -> Int:
        """Of the rows of a 3D body and the tile map, which begin at `first`,
        the one of the same cell as `ct`; -1 for none."""
        var k = first
        while 0 <= k < len(rows) and rows[k].b < 0 and rows[k].a == ct.a and rows[k].plane == ct.plane:
            if rows[k].cell == ct.cell:
                return k
            k += 1
        return -1

    @staticmethod
    def _row_of_normal(rows: List[_Cross], first: Int, ct: _Cross) -> Int:
        """Of the rows of a mesh or field and a 2D body, which begin at
        `first`, the one whose normal is nearest to that of `ct`; -1 when all
        are more than 25 degrees from it."""
        var k = first
        var best = -1
        var most: Real = 0.9
        while 0 <= k < len(rows) and rows[k].b == ct.b and rows[k].a == ct.a and rows[k].plane == ct.plane:
            var by = dot2(rows[k].normal, ct.normal)
            if by > most:
                most = by
                best = k
            k += 1
        return best

    @always_inline
    def _cross_dv(self, pk: Int, a: Int, b: Int, ra: Vec2, rb: Vec2, ha: Real) -> Vec2:
        var pl = self.planes[pk]
        var v3 = self.w3.v[a] + cross(self.w3.w[a], pl.u * ra[0] + pl.v * ra[1] + pl.n * ha)
        var va = Vec2(dot(v3, pl.u), dot(v3, pl.v))
        return self._velocity_at(pk, b, rb) - va

    @always_inline
    def _cross_push(self, pk: Int, a: Int, b: Int, r3: Vec3, rb: Vec2, j: Vec2, mut m: _Moving):
        """Impulse -j on the 3D body at `r3` from its centre, +j on the 2D
        body, both in the plane; none on a body without an inverse mass
        (`World._apply`)."""
        if self.w3.inv_m[a] > 0:
            var sa = self.w3._cs(a)
            var j3 = self.planes[pk].u * j[0] + self.planes[pk].v * j[1]
            m.va = m.va - self.w3._free_part(a, j3) * (self.w3.inv_m[a] * sa)
            m.wa = m.wa - self.w3.inv_i[a].matvec(cross(r3, j3) * sa)
        if b >= 0 and self.w2s[pk].inv_m[b] > 0:
            var sb = self.w2s[pk]._cs(b)
            m.vb = m.vb + self.w2s[pk]._free_part(b, j) * (self.w2s[pk].inv_m[b] * sb)
            m.wb = m.wb + self.w2s[pk].inv_i[b] * sb * cross2(rb, j)

    def _offsets(self) -> List[Int]:
        """Where the bodies of each plane begin in a list of the bodies of all
        worlds, the 3D ones first; last the length of that list."""
        var at = List[Int](capacity=len(self.w2s) + 1)
        var n = len(self.w3.alive)
        for pk in range(len(self.w2s)):
            at.append(n)
            n += len(self.w2s[pk].alive)
        at.append(n)
        return at^

    def _limit_across(mut self):
        """`physics2d.gain` for the groups that touch across the dimensions,
        which `World._limit_gain` leaves alone: a slab of 3D that a 2D box slid
        along got 2.2 % more energy than it had.

        What such a group has too much is taken from the velocities relative
        to its centre of mass, along the directions in which its momentum is
        its own: those in the planes of all its 2D bodies. Along the normals
        the planes hold it, as a static body does (`_Group`).

        A group in which an edge carries a leaning body is left alone
        (`_Cross.lifts`): the contact does work as it sets the body upright.
        Without that, twice as many boxes stayed on an edge."""
        var at = self._offsets()
        var n = at[len(self.w2s)]
        var parent = List[Int](capacity=n)
        for i in range(n):
            parent.append(i)
        var touched = List[Bool](length=n, fill=False)
        var fixed = List[Bool](length=n, fill=False)
        var driven = List[Bool](length=n, fill=False)
        var across = List[Bool](length=n, fill=False)
        self.w3._join_gain(parent, touched, fixed, driven, 0)
        for pk in range(len(self.w2s)):
            self.w2s[pk]._join_gain(parent, touched, fixed, driven, at[pk])
        for k in range(len(self.cross)):
            ref ct = self.cross[k]
            var hit = self._cross_pushed[k]
            for p in range(ct.first, ct.first + ct.count):
                hit = hit or self.cross_points[p].struck
            self._join_gain_across(parent, fixed, driven, across, at[ct.plane], ct.plane, ct.a, ct.b, hit, ct.lifts or dot2(ct.belt, ct.belt) > 0)
        for k in range(len(self.faces)):
            ref f = self.faces[k]
            var hit = self._face_pushed[k] or f.struck
            self._join_gain_across(parent, fixed, driven, across, at[f.plane], f.plane, f.a, f.b, hit, dot2(f.belt, f.belt) > 0)
        var g = List[_Group](length=n, fill=_Group())
        for i in range(n):
            var r = root(parent, i)
            g[r].across = g[r].across or across[i]
            g[r].fixed = g[r].fixed or fixed[i]
            g[r].driven = g[r].driven or driven[i]
        for k in range(len(self.cross)):
            var a = self.cross[k].a
            var r = root(parent, a if self.w3.motion[a] == Motion.dynamic else at[self.cross[k].plane] + max(self.cross[k].b, 0))
            g[r].hold(self.planes[self.cross[k].plane].n)
        for k in range(len(self.faces)):
            var a = self.faces[k].a
            var r = root(parent, a if self.w3.motion[a] == Motion.dynamic else at[self.faces[k].plane] + max(self.faces[k].b, 0))
            g[r].hold(self.planes[self.faces[k].plane].n)
            g[r].over = True
        for k in range(len(self.w3._active)):
            var i = self.w3._active[k]
            var r = root(parent, i)
            if g[r].across and self.w3.motion[i] == Motion.dynamic:
                g[r].add(self.w3.mass[i], self.w3.v[i], self.w3._given[i], self.w3._kinetic(i))
        for pk in range(len(self.w2s)):
            ref w = self.w2s[pk]
            var pl = self.planes[pk]
            for k in range(len(w._active)):
                var i = w._active[k]
                var r = root(parent, at[pk] + i)
                if g[r].across and w.motion[i] == Motion.dynamic:
                    g[r].add(w.mass[i], pl.u * w.v[i][0] + pl.v * w.v[i][1], w._given[i], w._kinetic(i))
        for r in range(n):
            if g[r].across:
                g[r].settle()
        # a group of which no body is faster than the speed of rest is left alone
        var tol3 = Float64(self.w3.lin_sleep_tol) * Float64(self.w3.lin_sleep_tol)
        for k in range(len(self.w3._active)):
            var i = self.w3._active[k]
            var r = root(parent, i)
            if g[r].scale < 1 and self.w3.motion[i] == Motion.dynamic:
                var e = kinetic[3](self.w3.mass[i], self.w3.inertia[i], self.w3.q0[i], self.w3.v[i] - g[r].base, self.w3.w[i])
                g[r].quick = g[r].quick or e > 0.5 * Float64(self.w3.mass[i]) * tol3
        for pk in range(len(self.w2s)):
            ref w = self.w2s[pk]
            var pl = self.planes[pk]
            var tol2 = Float64(w.lin_sleep_tol) * Float64(w.lin_sleep_tol)
            for k in range(len(w._active)):
                var i = w._active[k]
                var r = root(parent, at[pk] + i)
                if g[r].scale < 1 and w.motion[i] == Motion.dynamic:
                    var base = Vec2(dot(g[r].base, pl.u), dot(g[r].base, pl.v))
                    var e = kinetic[2](w.mass[i], w.inertia[i], w.q0[i], w.v[i] - base, w.w[i])
                    g[r].quick = g[r].quick or e > 0.5 * Float64(w.mass[i]) * tol2
        for k in range(len(self.w3._active)):
            var i = self.w3._active[k]
            var r = root(parent, i)
            if g[r].quick and self.w3.motion[i] == Motion.dynamic:
                self.w3.v[i] = g[r].shrink(self.w3.v[i])
                self.w3.w[i] = self.w3.w[i] * g[r].scale
        for pk in range(len(self.w2s)):
            ref w = self.w2s[pk]
            var pl = self.planes[pk]
            for k in range(len(w._active)):
                var i = w._active[k]
                var r = root(parent, at[pk] + i)
                if g[r].quick and w.motion[i] == Motion.dynamic:
                    var base = Vec2(dot(g[r].base, pl.u), dot(g[r].base, pl.v))
                    w.v[i] = base + (w.v[i] - base) * g[r].scale
                    w.w[i] = w.w[i] * g[r].scale

    def _join_gain_across(
        self,
        mut parent: List[Int],
        mut fixed: List[Bool],
        mut driven: List[Bool],
        mut across: List[Bool],
        at: Int,
        pk: Int,
        a: Int,
        b: Int,
        hit: Bool,
        belt: Bool,
    ):
        """One contact of 3D body a and 2D body b (-1: the tile map) of plane
        pk, whose bodies begin at `at`."""
        var da = self.w3.motion[a] == Motion.dynamic
        var db = b >= 0 and self.w2s[pk].motion[b] == Motion.dynamic
        if not da and not db:
            return
        var i = a if da else at + b
        across[i] = True  # also if it took no impulse: `World._limit_gain` left it out
        if da and db:
            across[at + b] = True
        if not hit:
            return
        driven[i] = driven[i] or belt
        if da and db:
            join(parent, a, at + b)
            return
        fixed[i] = True
        if (b >= 0 and self.w2s[pk]._moves(b)) if da else self.w3._moves(a):
            driven[i] = True

    def _mark_across(mut self):
        """Energy goes from one world to the other through these contacts:
        `World._limit_gain` leaves the bodies' groups alone, and
        `_limit_across` takes them."""
        self._cross_pushed.clear()
        for k in range(len(self.cross)):
            var push = False
            for p in range(self.cross[k].first, self.cross[k].first + self.cross[k].count):
                push = push or self.cross_points[p].normal_impulse > 0
            self._cross_pushed.append(push)
        self._face_pushed.clear()
        for k in range(len(self.faces)):
            self._face_pushed.append(self.faces[k].normal_impulse > 0)
        for k in range(len(self.cross)):
            self.w3._worked_on[self.cross[k].a] = True
            if self.cross[k].b >= 0:
                self.w2s[self.cross[k].plane]._worked_on[self.cross[k].b] = True
        for k in range(len(self.faces)):
            self.w3._worked_on[self.faces[k].a] = True
            if self.faces[k].b >= 0:
                self.w2s[self.faces[k].plane]._worked_on[self.faces[k].b] = True

    def _cross_warm_start(mut self):
        for k in range(len(self.cross)):
            var ct = self.cross[k]
            if ct.mat.rolling > 0 or ct.mat.spinning > 0:
                self._push_turn(ct.plane, ct.a, ct.b, ct.b < 0, self.w3._cs(ct.a), self._scale2(ct.plane, ct.b), ct.turn)
            var pl = self.planes[ct.plane]
            var t = right_perp(ct.normal)
            var m = self._moving(ct.plane, ct.a, ct.b)
            for p in range(ct.first, ct.first + ct.count):
                var sp = self.cross_points[p]
                var r3 = pl.u * sp.ra[0] + pl.v * sp.ra[1] + pl.n * sp.ha
                self._cross_push(ct.plane, ct.a, ct.b, r3, sp.rb, ct.normal * sp.normal_impulse + t * sp.tangent_impulse, m)
            self._moved(ct.plane, ct.a, ct.b, m)

    def _edge_speeds(mut self, ct: _Cross, dt: Real):
        """The points of a 2D body on a kinematic 3D body whose surface goes
        through the plane there. The edge of the section then moves over the
        plane as the edge of a wedge does that is pushed through it: at the
        speed along the plane's normal, times the slope of the face. The
        contact has the speed of the surface only, and the edge went past the
        body. The rest moves the body, as the push out of an overlap does,
        and gives it no speed: the edge has any speed as the face becomes
        parallel to the plane."""
        var i = ct.a
        var pl = self.planes[ct.plane]
        var v = self.w3.v[i]
        var w = self.w3.w[i]
        var across = cross(pl.n, w)
        if abs(dot(v, pl.n)) + sqrt(dot(across, across)) * _reach_of(self.w3.world_shape[i]) <= LINEAR_SLOP:
            return
        var n3 = pl.u * ct.normal[0] + pl.v * ct.normal[1]
        var c = self.w3.c[i]
        var ground = self.w3.shape[i].is_ground()
        var now = self.w3.world_shape[i]
        var q = rot_integrate[3](self.w3.q[i], w, dt)
        var then = now if ground else shape_place[3](self.w3.shape[i], c + v * dt - q.rotate(self.w3.local_center[i]), q)
        for p in range(ct.first, ct.first + ct.count):
            ref sp = self.cross_points[p]
            var r = pl.u * sp.ra[0] + pl.v * sp.ra[1] + pl.n * sp.ha
            var vp = v + cross(w, r)
            if ground:
                var at = pl.to_plane(c + r)
                var here = Vec2(at[0], at[1])
                var cut = self._section_about(now, ct.plane, here - LINEAR_SLOP, here + LINEAR_SLOP)
                var k = cut.nearest(here)
                if k >= 0 and abs(dot2(cut.segs[k].n, ct.normal)) > Real(0.99):
                    var slope = cut.segs[k].slope if dot2(cut.segs[k].n, ct.normal) > 0 else -cut.segs[k].slope
                    sp.sweeps = min(max(slope * dot(vp, pl.n), Real(0)), EDGE_SPEED)
                continue
            var inside = c + r - n3 * LINEAR_SLOP
            var a = _chord(now, inside, n3)
            var b = _chord(then, inside, n3)
            if a[0] < a[1] and b[0] < b[1]:
                sp.sweeps = min(max((b[1] - a[1]) / dt - dot(vp, n3), Real(0)), EDGE_SPEED)

    def _cross_solve(mut self, inv_h: Real, use_bias: Bool):
        """A body that stands on several cells of a tile map has a row for
        each: they are solved together, as the points of one pair."""
        var k = 0
        while k < len(self.cross):
            var ct = self.cross[k]
            var pk = ct.plane
            var a = ct.a
            var b = ct.b
            var s = self.softs[pk * 2 + 1] if ct.static_pair else self.softs[pk * 2]
            var pl = self.planes[pk]
            var d3 = pl.dir_to_plane(self.w3.c[a] - self.w3.c0[a])
            var dca = Vec2(d3[0], d3[1])
            var dcb = self.w2s[pk].c[b] - self.w2s[pk].c0[b] if b >= 0 else Vec2(0, 0)
            var dqb = rot_delta[2](self.w2s[pk].q[b], self.w2s[pk].q0[b]) if b >= 0 else Rot2.identity()
            var dqa = rot_delta[3](self.w3.q[a], self.w3.q0[a])
            var max_push = self.w2s[pk].max_push
            var m = self._moving(pk, a, b)
            var from_row = k
            var points = 0
            var hit = False
            while k < len(self.cross) and self.cross[k].of_pair(pk, a, b):
                var n = self.cross[k].normal
                points += self.cross[k].count
                for p in range(self.cross[k].first, self.cross[k].first + self.cross[k].count):
                    var sp = self.cross_points[p]
                    var tb = shape_core_arm[2](self.w2s[pk].world_shape[b], sp.rb, -n) if b >= 0 else sp.rb
                    var prb = dqb.rotate(tb)
                    var r3 = pl.u * sp.ra[0] + pl.v * sp.ra[1] + pl.n * sp.ha
                    var t3 = shape_core_arm[3](self.w3.world_shape[a], r3, pl.u * n[0] + pl.v * n[1])
                    var m3 = dqa.rotate(t3) - t3  # how the 3D body's turn moved its anchor
                    var d = (dcb - dca) + (prb - tb) - Vec2(dot(m3, pl.u), dot(m3, pl.v))
                    var sep = dot2(d, n) + sp.adjusted_sep + dot2(sp.rb - sp.ra, n)
                    sp.aim = SolverAim(0, 1, 0)
                    if sep > 0:
                        sp.aim.bias = sep * inv_h
                    elif use_bias:
                        sp.aim = SolverAim(max(s.bias_rate * sep, -max_push), s.mass_scale, s.impulse_scale)
                    if use_bias and sp.sweeps > 0:
                        sp.aim.bias -= sp.sweeps
                        self.cross_points[p].adjusted_sep -= sp.sweeps / inv_h
                    self.cross_points[p].aim = sp.aim
                    if sp.ends:
                        continue  # with the next point
                    var imp = self._cross_normal(p, pk, a, b, n, m)
                    # an impact on two ends changes the speed at each by both impulses
                    var with_end = self.cross_points[p - 1].with_end if p > 0 and self.cross_points[p - 1].ends else Real(0)
                    hit = hit or abs(imp) * (1 + with_end * sp.normal_mass) > PAIR_IMPACT * sp.normal_mass
                k += 1
            # `World._even_out`, for a body beside a 2D body or tiles
            for _ in range(PAIR_ROUNDS if hit and points > 1 else 0):
                var load: Real = 0
                var most: Real = 0
                for i in range(from_row, k):
                    var n = self.cross[i].normal
                    for p in range(self.cross[i].first, self.cross[i].first + self.cross[i].count):
                        load += self.cross_points[p].normal_impulse
                        if not self.cross_points[p].ends:
                            most = max(most, abs(self._cross_normal(p, pk, a, b, n, m)))
                if not (most > PAIR_EVEN * load):
                    break
            for i in range(from_row, k):
                self._cross_friction(i, m)
            self._moved(pk, a, b, m)

    @always_inline
    def _cross_normal(mut self, p: Int, pk: Int, a: Int, b: Int, n: Vec2, mut m: _Moving) -> Real:
        """Solves the normal row of point p for its `aim`, together with that
        of the point before when they are the two ends of a line, and returns
        how much its impulse changed."""
        if p > 0 and self.cross_points[p - 1].ends:
            return self._cross_normals(p - 1, pk, a, b, n, m)
        ref sp = self.cross_points[p]
        var pl = self.planes[pk]
        var r3 = pl.u * sp.ra[0] + pl.v * sp.ra[1] + pl.n * sp.ha
        var rb = sp.rb
        var imp = -sp.normal_mass * sp.aim.mass_scale * (dot2(m.apart(pl, r3, rb), n) + sp.aim.bias) - sp.aim.impulse_scale * sp.normal_impulse
        var new_imp = max(sp.normal_impulse + imp, Real(0))
        imp = new_imp - sp.normal_impulse
        sp.normal_impulse = new_imp
        sp.struck = sp.struck or new_imp > 0
        self._cross_push(pk, a, b, r3, rb, n * imp, m)
        return imp

    def _cross_normals(mut self, p: Int, pk: Int, a: Int, b: Int, n: Vec2, mut m: _Moving) -> Real:
        """`_cross_normal` for the two ends p and p + 1 of a line along the
        plane's normal, both at once (`push_both`). One after the other, the
        first took more of an impact than the second, and a body that moved
        only in the plane got a turn out of it."""
        var s0 = self.cross_points[p]
        var s1 = self.cross_points[p + 1]
        if s0.normal_mass <= 0 or s1.normal_mass <= 0:
            return 0
        var pl = self.planes[pk]
        var line = pl.u * s0.ra[0] + pl.v * s0.ra[1]
        var r0 = line + pl.n * s0.ha
        var r1 = line + pl.n * s1.ha
        var k = Vec3(Real(1) / s0.normal_mass, s0.with_end, Real(1) / s1.normal_mass, 0)
        var was = Vec2(s0.normal_impulse, s1.normal_impulse)
        # soft rows: k_ii / mass_scale on the diagonal, for the whole impulse
        var free = Vec2(
            dot2(m.apart(pl, r0, s0.rb), n) + s0.aim.bias - k[0] * was[0] - k[1] * was[1],
            dot2(m.apart(pl, r1, s1.rb), n) + s1.aim.bias - k[1] * was[0] - k[2] * was[1],
        )
        var now = push_both(Vec3(k[0] / s0.aim.mass_scale, k[1], k[2] / s1.aim.mass_scale, 0), free)
        self.cross_points[p].normal_impulse = now[0]
        self.cross_points[p + 1].normal_impulse = now[1]
        self.cross_points[p].struck = s0.struck or now[0] > 0
        self.cross_points[p + 1].struck = s1.struck or now[1] > 0
        self._cross_push(pk, a, b, r0, s0.rb, n * (now[0] - was[0]), m)
        self._cross_push(pk, a, b, r1, s1.rb, n * (now[1] - was[1]), m)
        return max(abs(now[0] - was[0]), abs(now[1] - was[1]))

    @always_inline
    def _cross_friction(mut self, k: Int, mut m: _Moving):
        """The rolling, spin and friction rows of contact k."""
        var ct = self.cross[k]
        var pk = ct.plane
        var a = ct.a
        var b = ct.b
        var n = ct.normal
        var pl = self.planes[pk]
        if ct.mat.rolling > 0 or ct.mat.spinning > 0:
            var load: Real = 0
            for p in range(ct.first, ct.first + ct.count):
                load += self.cross_points[p].normal_impulse
            self._moved(pk, a, b, m)
            var turn = self._turn_rows(
                pk, a, b, b < 0, self.w3._cs(a), self._scale2(pk, b), pl.u * n[0] + pl.v * n[1], ct.mat, load, ct.turn
            )
            self.cross[k].turn = turn
            m = self._moving(pk, a, b)
        var t = right_perp(n)
        for p in range(ct.first, ct.first + ct.count):
            var sp = self.cross_points[p]
            var r3 = pl.u * sp.ra[0] + pl.v * sp.ra[1] + pl.n * sp.ha
            var vt = dot2(m.apart(pl, r3, sp.rb) + ct.belt, t)
            if sp.ends and sp.tangent_mass > 0 and self.cross_points[p + 1].tangent_mass > 0:
                # both ends at once, as `_cross_normals`
                var sq = self.cross_points[p + 1]
                var r4 = pl.u * sq.ra[0] + pl.v * sq.ra[1] + pl.n * sq.ha
                var vq = dot2(m.apart(pl, r4, sq.rb) + ct.belt, t)
                var most = Vec2(
                    (ct.mat.static_friction if sp.stick else ct.mat.friction) * sp.normal_impulse,
                    (ct.mat.static_friction if sq.stick else ct.mat.friction) * sq.normal_impulse,
                )
                var was = Vec2(sp.tangent_impulse, sq.tangent_impulse)
                var now = rub_both(Vec3(Real(1) / sp.tangent_mass, sp.with_end_t, Real(1) / sq.tangent_mass, 0), Vec2(vt, vq), was, most)
                self.cross_points[p].tangent_impulse = now[0]
                self.cross_points[p + 1].tangent_impulse = now[1]
                self._cross_push(pk, a, b, r3, sp.rb, t * (now[0] - was[0]), m)
                self._cross_push(pk, a, b, r4, sq.rb, t * (now[1] - was[1]), m)
                continue
            if p > ct.first and self.cross_points[p - 1].ends and sp.tangent_mass > 0 and self.cross_points[p - 1].tangent_mass > 0:
                continue
            var imp = -sp.tangent_mass * vt
            var max_f = (ct.mat.static_friction if sp.stick else ct.mat.friction) * sp.normal_impulse
            var new_imp = min(max(sp.tangent_impulse + imp, -max_f), max_f)
            imp = new_imp - sp.tangent_impulse
            sp.tangent_impulse = new_imp
            self._cross_push(pk, a, b, r3, sp.rb, t * imp, m)
            self.cross_points[p] = sp

    def _begin_losses(mut self):
        """A pair of a 3D and a 2D body will rebound: every world books what
        its bodies lose, as `World._prepare` does for its own impacts."""
        if not self.w3._impact:
            self.w3._impact = True
            self.w3._begin_loss()
        for pk in range(len(self.w2s)):
            if not self.w2s[pk]._impact:
                self.w2s[pk]._impact = True
                self.w2s[pk]._begin_loss()

    def _rebound_across(mut self):
        """`World._restitution` of all worlds and between them: a group of
        bodies that touch gets back no more than its restitution squared of
        what it lost, whichever worlds its bodies are in."""
        var np = len(self.w2s)
        var at = List[Int]()  # where the bodies of each plane begin in `g`
        var n = len(self.w3.alive)
        for pk in range(np):
            at.append(n)
            n += len(self.w2s[pk].alive)
        self.w3._book_loss()
        var v3 = self.w3.v.copy()
        var o3 = self.w3.w.copy()
        var v2 = List[List[Vec2]]()
        var o2 = List[List[Real]]()
        for pk in range(np):
            self.w2s[pk]._book_loss()
            v2.append(self.w2s[pk].v.copy())
            o2.append(self.w2s[pk].w.copy())
        # in the order in which `step` solves them
        self._cross_rebound()
        self.w3._rebound()
        self._face_rebound()
        for pk in range(np):
            self.w2s[pk]._rebound()
        var g = Rebounds(n)
        self.w3._join_rebounds(g, 0)
        for pk in range(np):
            self.w2s[pk]._join_rebounds(g, at[pk])
        for k in range(len(self.cross)):
            ref ct = self.cross[k]
            var hit = False
            for p in range(ct.first, ct.first + ct.count):
                hit = hit or self.cross_points[p].struck
            if hit:
                self._join_across(g, at[ct.plane], ct.plane, ct.a, ct.b, ct.mat.restitution)
        for k in range(len(self.faces)):
            ref f = self.faces[k]
            if f.struck:
                self._join_across(g, at[f.plane], f.plane, f.a, f.b, f.mat.restitution)
        self.w3._sum_rebounds(g, 0, v3, o3)
        for pk in range(np):
            self.w2s[pk]._sum_rebounds(g, at[pk], v2[pk], o2[pk])
        self.w3._scale_rebounds(g, 0, v3, o3)
        for pk in range(np):
            self.w2s[pk]._scale_rebounds(g, at[pk], v2[pk], o2[pk])

    def _join_across(self, mut g: Rebounds, at: Int, pk: Int, a: Int, b: Int, restitution: Real):
        var da = self.w3.motion[a] == Motion.dynamic
        var db = b >= 0 and self.w2s[pk].motion[b] == Motion.dynamic
        if da and db:
            g.join(a, at + b)
        if da:
            g.bounce(a, restitution)
            if b >= 0 and not db and self.w2s[pk]._moves(b):
                g.driven[a] = True
        elif db:
            g.bounce(at + b, restitution)
            if self.w3._moves(a):
                g.driven[at + b] = True

    def _cross_rebound(mut self):
        for k in range(len(self.cross)):
            var ct = self.cross[k]
            if ct.mat.restitution == 0:
                continue
            var thr = self.w2s[ct.plane].restitution_threshold
            var m = self._moving(ct.plane, ct.a, ct.b)
            for _ in range(rebound_passes(ct.count)):
                for p in range(ct.first, ct.first + ct.count):
                    var sp = self.cross_points[p]
                    var hits = sp.rel_vel <= -thr and sp.struck
                    sp.aim = SolverAim(ct.mat.restitution * sp.rel_vel if hits else Real(0), 1, 0)
                    self.cross_points[p].aim = sp.aim
                    if sp.ends:
                        continue  # with the next point
                    var with_last = p > ct.first and self.cross_points[p - 1].ends
                    if not hits and not (with_last and self.cross_points[p - 1].aim.bias != 0):
                        continue
                    var had = sp.normal_impulse
                    var had_last = self.cross_points[p - 1].normal_impulse if with_last else Real(0)
                    _ = self._cross_normal(p, ct.plane, ct.a, ct.b, ct.normal, m)
                    self.cross_points[p].total += self.cross_points[p].normal_impulse - had
                    if with_last:
                        self.cross_points[p - 1].total += self.cross_points[p - 1].normal_impulse - had_last
            self._moved(ct.plane, ct.a, ct.b, m)

    def _face_rebound(mut self):
        var first = 0
        while first < len(self.faces):
            var count = 1
            while first + count < len(self.faces) and self.faces[first + count].same_pair(self.faces[first]):
                count += 1
            for _ in range(rebound_passes(count)):
                for k in range(first, first + count):
                    self._bounce_face(k)
            first += count

    def _bounce_face(mut self, k: Int):
        ref f = self.faces[k]
        if not f.struck or not self._face_bounces(f):
            return
        var m = self._moving(f.plane, f.a, f.b)
        var vn = dot(m.va + cross(m.wa, f.r), f.normal)
        if not f.level:
            vn -= dot2(m.vb + cross_sv(m.wb, f.rb), f.n2)
        var imp = -f.normal_mass * (vn - f.mat.restitution * f.approach)
        imp = max(f.normal_impulse + imp, Real(0)) - f.normal_impulse
        f.normal_impulse += imp
        f.total += imp
        if f.level:
            m.va = m.va + self.w3._free_part(f.a, f.normal) * (imp * self.w3.inv_m[f.a] * f.scale_a)
            m.wa = m.wa + self.w3.inv_i[f.a].matvec(cross(f.r, f.normal * imp)) * f.scale_a
        else:
            self._face_push(f, f.normal * imp, f.n2 * -imp, m)
        self._moved(f.plane, f.a, f.b, m)

    def step(mut self, dt: Real):
        """One tick of the 3D world and every plane's 2D world, their phases
        side by side so the 3D-2D contacts are solved in the same substeps.
        Each world does exactly what its own `step` does, so without 3D-2D
        contacts the result is that of stepping the worlds separately."""
        if not (dt > 0):
            return
        self._apply_pending()
        self.w3._tally = self.events_on
        for pk in range(len(self.planes)):
            self.w2s[pk]._tally = self.events_on
        var np = len(self.planes)
        # one substep count for every world: plane 0's
        var substeps = self.w2s[0].substeps
        self.w3.substeps = substeps
        for pk in range(np):
            self.w2s[pk].substeps = substeps
        # `World._collide` of all worlds, and between them. No contact is
        # looked for before all worlds agree on who is awake
        self.pair_tests = 0
        self._begin_rouse()
        self.w3._begin_joints()
        self.w3._begin_collide(dt)
        for pk in range(np):
            self.w2s[pk]._begin_joints()
            self.w2s[pk]._begin_collide(dt)
        self._rouse(dt)
        self.w3._sort_order()
        for pk in range(np):
            self.w2s[pk]._sort_order()
        self._collide_across(dt)
        self.w3._find_pairs(dt)
        for pk in range(np):
            self.w2s[pk]._find_pairs(dt)
        var h = dt / Real(substeps)
        var inv_h = Real(1) / h
        var hz3 = min(self.w3.contact_hertz, Real(0.25) * Real(substeps) / dt)
        var soft3 = Soft.make(hz3, self.w3.contact_zeta, h)
        var static3 = Soft.make(Real(2) * hz3, self.w3.contact_zeta, h)
        self.softs.clear()
        for pk in range(np):
            var hz = min(self.w2s[pk].contact_hertz, Real(0.25) * Real(substeps) / dt)
            self.softs.append(Soft.make(hz, self.w2s[pk].contact_zeta, h))
            self.softs.append(Soft.make(Real(2) * hz, self.w2s[pk].contact_zeta, h))
        self._cross_mass()
        self.w3._prepare()
        self.w3._prepare_joints(dt, h)
        for pk in range(np):
            self.w2s[pk]._prepare()
            self.w2s[pk]._prepare_joints(dt, h)
        self._bounces = False
        self._cross_prepare(dt)
        self._face_prepare()
        if self._bounces:
            self._begin_losses()
        self._mark_across()
        for sub in range(substeps):
            var push = dt if sub == 0 else Real(0)  # forces act at the start of the tick
            if sub > 0:
                self.w3._find_again(h)
                for pk in range(np):
                    self.w2s[pk]._find_again(h)
                self._find_faces_again(h)
            self.w3._integrate_velocities(h, push)
            self.w3._warm_start()
            self.w3._warm_start_joints()
            for pk in range(np):
                self.w2s[pk]._integrate_velocities(h, push)
                self.w2s[pk]._warm_start()
                self.w2s[pk]._warm_start_joints()
            self._cross_warm_start()
            self._face_warm_start()
            # What is solved last is kept best. So the contacts beside a 2D
            # body come first, each world's own after them: those include the
            # floors. A 2D body is a floor to what lies on it, and comes after
            # the 3D world's contacts: before them, 100 kg on a board of 1 kg on
            # a light plate rocked for 13 s. Joints before all contacts, as in
            # `World.step`
            self._solve_joints(h, True)
            self._cross_solve(inv_h, True)
            self.w3._solve(inv_h, soft3, static3, True)
            self._face_solve(inv_h, static3, True)
            for pk in range(np):
                self.w2s[pk]._solve(inv_h, self.softs[pk * 2], self.softs[pk * 2 + 1], True)
            self.w3._integrate_positions(h)
            for pk in range(np):
                self.w2s[pk]._integrate_positions(h)
            self._solve_joints(h, False)
            self._cross_solve(inv_h, False)
            self.w3._solve(inv_h, soft3, static3, False)
            self._face_solve(inv_h, static3, False)
            for pk in range(np):
                self.w2s[pk]._solve(inv_h, self.softs[pk * 2], self.softs[pk * 2 + 1], False)
            self._book_rims()
            if self.events_on:
                self._book_impulses()
        if self._bounces:
            self._rebound_across()
        else:
            self.w3._restitution()
        var gained = self.w3._limit_gain()
        for pk in range(np):
            if not self._bounces:
                self.w2s[pk]._restitution()
            gained = self.w2s[pk]._limit_gain() or gained
        if gained and len(self.cross) + len(self.faces) > 0:
            self._limit_across()
        self.w3._finish_joints(dt)
        self.w3._end_motion(dt)
        for pk in range(np):
            self.w2s[pk]._finish_joints(dt)
            self.w2s[pk]._end_motion(dt)
        self._sweep_across(dt)
        self._fall_asleep()
        if self.events_on:
            self._last = self._log.advance(self._touches(dt), dt, self.events)
            self._last_dt = dt
        else:
            self.events.clear()
            self._drop_moved()
            self.w3._drop_moved()
            for pk in range(np):
                self.w2s[pk]._drop_moved()
        self.w3.step_count += 1
        for pk in range(np):
            self.w2s[pk].step_count += 1

    # -- fast bodies

    def _sweep_across(mut self, dt: Real):
        """`World._sweep` between the dimensions, after that of every world: a
        fast body is put at the first place where its core touches a body of
        the other dimension.

        A 2D body meets the cross-sections of static 3D bodies, as it does
        static bodies of its own plane. A 3D body meets a 2D body in two ways,
        as in `_meet`: along the normal as a plate that nothing moves, and at
        the rim. A body that goes through the plane all the time meets the
        static ones with its cross-section too, which stops it in the plane
        only: it goes on falling (`_sweep_sections`).

        A body that came down on a plate inside the tick can end it with the
        plate deeper inside than `FACE_DEPTH`: up to `SWEEP_INSET` of its inner
        radius, and farther at a corner. The next tick would take the two for
        bodies beside each other, so the pair is remembered (`_Landed`).

        A body that touches the plate already is not put back to where it
        began: a leaning board that falls past a rim had no contact that took
        its speed, and stood still in the air for as long as it had one. It
        goes on along all the surfaces that it touches (`way_along`): with only
        the last two of them, a box between three plates went to and fro and
        stood still for 10 ticks. That is another way than the one that its
        own world was asked about, so it is asked again: in the corner of a 3D
        wall and a plate, 121 of 2000 bodies slid out through the wall."""
        self._landed.clear()
        for pk in range(len(self.planes)):
            if self.w2s[pk].continuous and len(self.w2s[pk]._active) > 0:
                self._sweep_moving_grounds(pk)
                self._sweep_moving_solids(pk)
                if len(self.w3._statics) > 0:
                    self._sweep_flat(pk)
        if not self.w3.continuous or len(self.w3._active) == 0:
            return
        var deep = _marked(self._deep3, len(self.w3.alive))
        # per plane: the widest bounds of a moving body along the first axis, and the farthest that one went
        var spread = List[Vec2]()
        for pk in range(len(self.planes)):
            var wide: Real = 0
            var most: Real = 0
            for k in range(len(self.w2s[pk].order)):
                var j = self.w2s[pk].order[k]
                wide = max(wide, self.w2s[pk].hi[j][0] - self.w2s[pk].lo[j][0])
                most = max(most, len2(self.w2s[pk].c[j] - self.w2s[pk].c0[j]))
            spread.append(Vec2(wide, most))
        for k in range(len(self.w3._active)):
            var i = self.w3._active[k]
            if self.w3.motion[i] != Motion.dynamic or self.w3.sensor[i]:
                continue
            self._limit_turn(i, spread)
            var came = self.w3.c[i] - self.w3.c0[i]
            var is_deep = len(deep) > 0 and deep[i]
            if not is_deep and not (dot(came, came) > LINEAR_SLOP * LINEAR_SLOP):
                continue
            # the surfaces that it touches, and goes on along
            var touched = List[Vec3]()
            var d = came
            var h = PlateHit.miss()
            var rims = True
            var still = True
            for turn in range(2):
                rims = turn == 0
                still = True
                touched.clear()
                var out = Vec3(0, 0, 0, 0)
                d = self._sweep_sections(i, came, is_deep, touched)
                h = self._sweep_planes(i, d, came, is_deep, rims, spread, dt)
                for _ in range(3):
                    if not h.hit or h.t > 0:
                        break
                    touched.append(h.normal)
                    still = still and not h.moves
                    if dot(h.out, h.out) > 0 and not self._meets_3d(i):
                        out = out + h.out
                    d = self._sweep_sections(i, way_along[3](came, touched) + out, is_deep, touched)
                    h = self._sweep_planes(i, d, came, is_deep, rims, spread, dt)
                # a slope beside a rim takes 7 % of its way at most. One that loses more is held by several bodies, and
                # stood still between them: only its contacts hold it there
                if not (h.hit and h.t <= 0) and dot(d, came) >= Real(0.8) * dot(came, came):
                    break
            # the rim stops it on its way: the rest of the way goes along the surface that it touches. Cut short
            # altogether, a leaning board that falls past a rim hung there, went aside less than it had to, and then sank
            # in
            for _ in range(2):
                if not h.hit or h.t <= 0 or not h.rim:
                    break
                var on = touched.copy()
                on.append(h.normal)
                var d2 = self._sweep_sections(i, d * h.t + way_along[3](d * (1 - h.t), on), is_deep, touched)
                var h2 = self._sweep_planes(i, d2, came, is_deep, rims, spread, dt)
                if not (dot(d2, d) * h2.t > dot(d, d) * h.t):
                    break
                d = d2
                h = h2
            var left = d - came
            var turned = dot(left, left) > 0
            if turned:
                # its own world was asked about the way that it came, not about this one
                h.t = min(h.t, self.w3._sweep_fraction(i, d, shape_inner_radius[3](self.w3.shape[i], self.w3.local_center[i])))
            if h.hit or turned:
                self.w3.c[i] = self.w3.c0[i] + d * h.t
                self.sweep_hits += 1
                if still and dot(d, d) * h.t * h.t <= Real(1e-4) * dot(came, came):
                    self._stop_at(i, touched)

    def _stop_at(mut self, i: Int, touched: List[Vec3]):
        """Takes from 3D body i the speed into the surfaces at rest that it
        touched when the tick began, and that left it no way at all. Its
        contacts had the tick for that, and did not: the far half of a board
        in the corner of three plates was behind two of them, the rims held
        it there, and it kept 17 m/s into the corner for 15 ticks."""
        for _ in range(3):
            for k in range(len(touched)):
                var into = dot(self.w3.v[i], touched[k])
                if into < 0:
                    self.w3.v[i] = self.w3.v[i] - touched[k] * into

    def _limit_turn(mut self, i: Int, spread: List[Vec2]):
        """`World._limit_turn` for 3D body i and the planes that gravity presses
        it on: cuts its turn in this tick where it takes the core through a 2D
        body that nothing pushes, or a solid tile. A board that a rim had set
        turning by 0.7 radians a tick turned through the plate, and stayed in
        it. Not on a plane seen from the side: there more planks went past the
        wall that they swung to (16 of 12000 for 4), and the sections are swept.
        `spread` as in `_sweep_across`."""
        var began = self.w3.q0[i]
        var end = self.w3.q[i]
        if ang_speed[3](rot_log[3](rot_delta[3](end, began))) < SWEEP_MIN_TURN:
            return
        var inner = shape_inner_radius[3](self.w3.shape[i], self.w3.local_center[i])
        if not self._turned_flat(i, end, inner, spread) or self._turned_flat(i, began, inner, spread):
            return
        # a board that rolls off a plate leaves it by as much as its end turns into it, and was held for 13 ticks
        if not self._turned_flat(i, end, inner, spread, True):
            return
        var free: Real = 0
        var held: Real = 1
        for _ in range(6):
            var mid = (free + held) / 2
            if self._turned_flat(i, rot_between[3](began, end, mid), inner, spread):
                held = mid
            else:
                free = mid
        self.w3.q[i] = rot_between[3](began, end, free)
        if self.w3._turns_freely(i):
            self.w3.w[i] = rot_rotate[3](rot_delta[3](self.w3.q[i], end), self.w3.w[i])
        self.w3._place_inertia(i)
        self.sweep_hits += 1

    def _turned_flat(mut self, i: Int, q: Quat, inner: Real, spread: List[Vec2], after: Bool = False) -> Bool:
        """Does the core of 3D body i, turned to `q` where the tick began, go
        through a 2D body that nothing pushes, or a solid tile, that its
        centre is outside of? With `after`, where the tick ends, unless its
        centre went through the plane in it."""
        var small = SWEEP_INSET * inner
        for pk in range(len(self.planes)):
            var tiles = self._has_tiles(pk)
            if not self._pressed(pk) or (len(self.w2s[pk]._statics) + len(self.w2s[pk].order) == 0 and not tiles):
                continue
            var pl = self.planes[pk]
            var at = pl.to_plane(self.w3.c0[i])
            var to = pl.to_plane(self.w3.c[i])
            var ends = after and at[2] * to[2] > 0
            if ends:
                at = to
            var turned = pl.rel(q)
            var off = at - turned.rotate(self.w3.local_center[i])
            if abs(off[2]) >= _reach(self.w3.shape[i]):
                continue
            var core: Poly2
            try:
                core = section_of(shape_inset[3](self.w3.shape[i], small), turned, off[2])
            except:
                continue
            if core.count == 0:
                continue
            core = shape_place[2](core, Vec2(off[0], off[1]), Rot2.identity())
            var over = abs(at[2]) > small
            var ball = shape_ball[2](Vec2(at[0], at[1]), small)
            var b = core.bounds()
            var near = List[Int]()
            _ = _resting_near(self.w2s[pk], True, Place.static, AABB[2](b[0], b[1]), near)
            var far = spread[pk][1] if ends else Real(0)
            self._moving_near(pk, AABB[2](b[0] - Vec2(far, far), b[1] + Vec2(far, far)), spread[pk][0], near)
            for k in range(len(near)):
                var j = near[k]
                if self.w2s[pk].motion[j] == Motion.dynamic or self.w2s[pk].sensor[j] or self.w2s[pk].one_way[j] or self.w3.one_way[i]:
                    continue
                if not self._filter_ok(pk, i, j):
                    continue
                var plate = self.w2s[pk].world_shape[j]
                if ends:
                    var qj = self.w2s[pk].q[j]
                    plate = shape_place[2](self.w2s[pk].shape[j], self.w2s[pk].c[j] - qj.rotate(self.w2s[pk].local_center[j]), qj)
                if _core_through(core, ball, over, plate):
                    return True
            if tiles:
                ref g = self.w2s[pk].tiles
                var c0 = g.cell_of(b[0])
                var c1 = g.cell_of(b[1])
                for y in range(max(c0[1], 0), min(c1[1], g.height - 1) + 1):
                    for x in range(max(c0[0], 0), min(c1[0], g.width - 1) + 1):
                        if g.get(x, y) == Tile.empty or g.get(x, y) == Tile.one_way:
                            continue
                        if _core_through(core, ball, over, g.cell_shape(x, y)):
                            return True
        return False

    def _meets_3d(self, i: Int) -> Bool:
        """Does 3D body i have a contact with another 3D body in this tick?"""
        for k in range(len(self.w3.contacts)):
            if self.w3.contacts[k].a == i or self.w3.contacts[k].b == i:
                return True
        return False

    def _sweep_planes(mut self, i: Int, d: Vec3, came: Vec3, deep: Bool, rims: Bool, spread: List[Vec2], dt: Real) -> PlateHit:
        """How far 3D body i, which moved by `came` in this tick, gets on its
        way `d` before a 2D body stops it, as a part of `d`, and the normal
        there in world axes. In its final orientation, like `World._sweep`.
        `spread` as in `_sweep_across`."""
        var best = PlateHit.miss()
        for pk in range(len(self.planes)):
            var m = self._move(pk, i, d, deep)
            if m:
                var pl = self.planes[pk]
                var h = self._sweep_plates(m.value(), pl.dir_to_plane(came), rims, spread[pk], dt)
                if h.t < best.t:
                    best = h
                    best.rim = _falls_in(m.value().go, h.normal)
                    if best.rim and h.t > 0:
                        # a little before it: a core that overlaps the plate when the next tick begins has no normal
                        var into = -dot(m.value().go, h.normal)
                        best.t = max(h.t - RIM_GAP / max(into, Real(1e-6)), Real(1e-6))
                    best.normal = pl.dir_from_plane(h.normal[0], h.normal[1], h.normal[2])
                    best.out = pl.dir_from_plane(h.out[0], h.out[1], h.out[2])
        return best

    def _sweep_sections(self, i: Int, d: Vec3, deep: Bool, mut touched: List[Vec3]) -> Vec3:
        """The way `d` of 3D body i, cut where it goes through a plane and its
        cross-section meets a static 2D body before the body has left the plane:
        the part in that plane only. A board that fell at 47 m/s through the
        plane of a plate beside it was held for as long as the two touched, when
        the whole way was cut. And a box that a block pushes at a wall got
        behind the face in the tick in which it left the plane, when only bodies
        that stay in it were swept. What its cross-section touches already it
        goes on along, and that is added to `touched`: a ball between two cells
        stood still while it had speed."""
        var go = d
        for pk in range(len(self.planes)):
            if len(self.w2s[pk]._statics) == 0 and not self._has_tiles(pk):
                continue
            var pl = self.planes[pk]
            for turn in range(4):
                var m = self._move(pk, i, go, deep)
                if not m or abs(m.value().at[2]) > m.value().past:
                    break
                var till: Real = 1
                if abs(m.value().z) > m.value().past:
                    till = _leaves(m.value().at[2], m.value().go[2], m.value().past)
                var h = self._sweep_section(m.value())
                if h.t >= till:
                    break
                var up = pl.n * dot(go, pl.n)
                if h.t > 0 or turn == 3:
                    go = up + (go - up) * max(h.t, Real(0))
                    break
                touched.append(pl.u * h.normal[0] + pl.v * h.normal[1])
                go = way_along[3](d, touched)
        return go

    def _sweep_flat(mut self, pk: Int):
        """The fast 2D bodies of a plane against the static 3D bodies that it
        cuts."""
        var pl = self.planes[pk]
        var deep = _marked(self._deep2[pk], len(self.w2s[pk].alive))
        var near = List[Int]()
        for k in range(len(self.w2s[pk]._active)):
            var j = self.w2s[pk]._active[k]
            if self.w2s[pk].motion[j] != Motion.dynamic or self.w2s[pk].sensor[j]:
                continue
            var c0 = self.w2s[pk].c0[j]
            var d = self.w2s[pk].c[j] - c0
            var d2 = dot2(d, d)
            var is_deep = len(deep) > 0 and deep[j]
            if not is_deep and not (d2 > LINEAR_SLOP * LINEAR_SLOP):
                continue
            var inner = shape_inner_radius[2](self.w2s[pk].shape[j], self.w2s[pk].local_center[j])
            if not is_deep and d2 <= (SWEEP_MIN_MOVE * inner) * (SWEEP_MIN_MOVE * inner):
                continue
            var q = self.w2s[pk].q[j]
            var start = shape_place[2](self.w2s[pk].shape[j], c0 - q.rotate(self.w2s[pk].local_center[j]), q)
            var core = shape_inset[2](start, SWEEP_INSET * inner)
            var ball = shape_ball[2](c0, SWEEP_INSET * inner)
            var b = start.bounds()
            near.clear()
            _ = _resting_near(self.w3, True, Place.static, _slab(pl, min(b[0], b[0] + d), max(b[1], b[1] + d), 0), near)
            var t: Real = 1
            for m in range(len(near)):
                var i = near[m]
                if self.w3.sensor[i] or not self._filter_ok(pk, i, j):
                    continue
                var s = self._slice(pk, i, 0)
                if self.w3.shape[i].is_ground():
                    t = min(t, self._sweep_ground(self.w3.world_shape[i], pk, i, j, core, ball, start, d))
                elif s.across:
                    var h = self.w2s[pk]._cast_core(core, ball, d, s.placed)
                    if h.hit and self.w3.one_way[i]:
                        var up = pl.dir_from_plane(h.normal[0], h.normal[1], 0)[1]
                        if up < Real(0.7) or self.w2s[pk].drop_ticks[j] > 0 or _is_past(start, s.placed):
                            continue
                    if h.hit:
                        t = min(t, h.t)
            if t < 1:
                self.w2s[pk].c[j] = c0 + d * t
                self.sweep_hits += 1

    def _sweep_moving_grounds(mut self, pk: Int):
        """The fast 2D bodies of a plane against the sections of the meshes
        and fields that move, seen from them. A push parts a body from a
        solid; from a line it parts it to the side that its centre is on: of
        3000 shots at a closed mesh that moves 49 ended inside, and none
        where it stands still.

        A mesh that turns out of the plane can take the place at which the body
        began into itself: where a face is nearly parallel to the plane, the
        edge of its section goes over the plane faster than anything moves. A
        sweep from there holds the body inside. So the side that it was on is
        kept (`_taken`) and its contact lets it out there."""
        var pl = self.planes[pk]
        for g in range(len(self._grounds)):
            var i = self._grounds[g]
            if not self.w3.alive[i] or not self.w3.shape[i].is_ground():
                continue
            if self.w3.motion[i] == Motion.static or self.w3.sensor[i]:
                continue
            var ground = shape_place[3](self.w3.shape[i], self.w3._origin(i), self.w3.q[i])
            var bounds = shape_bounds[3](ground)
            var box = AABB[3](bounds[0], bounds[1])
            for k in range(len(self.w2s[pk]._active)):
                var j = self.w2s[pk]._active[k]
                if self.w2s[pk].motion[j] != Motion.dynamic or self.w2s[pk].sensor[j] or not self._filter_ok(pk, i, j):
                    continue
                var c0 = self.w2s[pk].c0[j]
                # where the ground carries the place at which the body began
                var p0 = pl.from_plane(c0[0], c0[1], 0)
                var p1 = self.w3.c[i] + self.w3.q[i].rotate(self.w3.q0[i].conjugate().rotate(p0 - self.w3.c0[i]))
                var by3 = pl.dir_to_plane(p1 - p0)
                var by = Vec2(by3[0], by3[1])
                if self._taken_by(pk, i, j) >= 0:
                    continue
                var comes = abs(by3[2]) > LINEAR_SLOP * Real(0.01) and not self.w3.shape[i].ground().is_field
                if comes:
                    var at = pl.to_plane(p1)
                    var side = side_left(ground, CutPlane(pl.origin, pl.u, pl.v, pl.n), at)
                    if side != 0:
                        self._taken.append(_Taken(pk, i, j, side > 0, self.w3.gen[i], self.w2s[pk].gen[j]))
                        continue
                var d = self.w2s[pk].c[j] - c0 - by
                var inner = shape_inner_radius[2](self.w2s[pk].shape[j], self.w2s[pk].local_center[j])
                if not comes and dot2(d, d) <= (SWEEP_MIN_MOVE * inner) * (SWEEP_MIN_MOVE * inner):
                    continue
                var q = self.w2s[pk].q[j]
                var start = shape_place[2](self.w2s[pk].shape[j], c0 + by - q.rotate(self.w2s[pk].local_center[j]), q)
                var b = start.bounds()
                if not box.overlaps(_slab(pl, min(b[0], b[0] + d), max(b[1], b[1] + d), 0)):
                    continue
                var core = shape_inset[2](start, SWEEP_INSET * inner)
                var ball = shape_ball[2](c0 + by, SWEEP_INSET * inner)
                var t = self._sweep_ground(ground, pk, i, j, core, ball, start, d)
                if t < 1:
                    self.w2s[pk].c[j] = c0 + by + d * t
                    self.sweep_hits += 1
        self._keep_taken(pk)  # last: one that came out in this tick began it inside

    def _sweep_moving_solids(mut self, pk: Int):
        """The fast 2D bodies of a plane against the cross-sections of the
        solid 3D bodies that move, seen from them, as `World._sweep_moving`
        does within one dimension. The push of the contact ends a tick with a
        body that comes at 100 m/s up to 9 cm inside, and a solid that turns
        follows it there. Every pair that can meet in the tick has a row."""
        var pl = self.planes[pk]
        for k in range(len(self.cross)):
            var i = self.cross[k].a
            var j = self.cross[k].b
            if self.cross[k].plane != pk or j < 0 or (k > 0 and self.cross[k - 1].a == i and self.cross[k - 1].b == j):
                continue
            if self.w3.shape[i].is_ground() or not self.w3._moves(i) or self.w3.one_way[i] or self.w2s[pk].one_way[j]:
                continue
            if self.w2s[pk].motion[j] != Motion.dynamic:
                continue
            var c0 = self.w2s[pk].c0[j]
            # A body that turns by more than half a radian is taken in several steps. Its whole turn would take a rigid
            # turn for the way of what it only touches, and without the turn its surface went over the centre of a small
            # body, which the cast then left to the contact: 22 of 24000 shots ended up to 36 cm inside a light solid
            var c3 = self.w3.c0[i]
            var q3 = self.w3.q0[i]
            var part = self.w3.q[i] * q3.conjugate()
            var steps = 1
            if abs(part.w) < COS_QUARTER:
                # the angle is at most pi times the sine of its half
                steps = 1 + Int(Real(6.2831855) * sqrt(part.x * part.x + part.y * part.y + part.z * part.z))
            var all = self.w2s[pk].c[j] - c0
            var inner = shape_inner_radius[2](self.w2s[pk].shape[j], self.w2s[pk].local_center[j])
            var q = self.w2s[pk].q[j]
            var on = Vec2(0, 0)
            var stopped = False
            for step in range(1, steps + 1):
                var last = step == steps
                var f = Real(step) / Real(steps)
                var c1 = self.w3.c[i] if last else self.w3.c0[i] + (self.w3.c[i] - self.w3.c0[i]) * f
                var q1 = self.w3.q[i] if last else slerp(self.w3.q0[i], self.w3.q[i], f)
                # where the 3D body carries the place at which this one is
                var p0 = pl.from_plane(c0[0] + on[0], c0[1] + on[1], 0)
                var by3 = pl.dir_to_plane(c1 + q1.rotate(q3.conjugate().rotate(p0 - c3)) - p0)
                var by = on + Vec2(by3[0], by3[1])
                c3 = c1
                q3 = q1
                var d = (all if last else all * f) - by
                on = by + d
                if steps == 1 and dot2(d, d) <= (SWEEP_MIN_MOVE * inner) * (SWEEP_MIN_MOVE * inner):
                    self.cross[k].faced = True
                    break  # side by side: neither comes far into the other
                var solid = self._section_at(pk, i, c1, q1, last)
                if solid.count == 0:
                    continue
                var start = shape_place[2](self.w2s[pk].shape[j], c0 + by - q.rotate(self.w2s[pk].local_center[j]), q)
                var core = shape_inset[2](start, SWEEP_INSET * inner)
                var ball = shape_ball[2](c0 + by, SWEEP_INSET * inner)
                var go = d
                var touched = List[Vec2]()
                for turn in range(4):
                    var h = self.w2s[pk]._cast_core(core, ball, go, solid)
                    if not h.hit or h.t >= 1:
                        break
                    if h.t > 0 or turn == 3 or dot2(h.normal, h.normal) == 0:
                        go = go * max(h.t, Real(0))
                        break
                    # it touches the solid already: it goes on along it
                    touched.append(h.normal)
                    go = way_along[2](d, touched)
                self.cross[k].faced = True
                if go != d:
                    on = by + go
                    stopped = True
            if stopped:
                # it may not be put into a wall of its own plane for that
                var free = self.w2s[pk]._sweep_along(j, on, inner)
                self.cross[k].faced = free == on
                self.w2s[pk].c[j] = c0 + free
                self.sweep_hits += 1

    def _section_at(self, pk: Int, i: Int, c: Vec3, q: Quat, now: Bool) -> Poly2:
        """The cross-section of 3D body i in plane pk with its centre at `c`,
        turned by `q`, which is where it is `now` or was on its way there. No
        vertices when it does not go through the plane."""
        if now:
            var s = self._slice(pk, i, 0)
            return s.placed if s.across else Poly2()
        var pl = self.planes[pk]
        var pc = pl.to_plane(c)
        if abs(pc[2]) >= _reach(self.w3.shape[i]):
            return Poly2()
        try:
            var s = section_of(self.w3.shape[i], pl.rel(q), pc[2])
            return s if s.count == 0 else shape_place[2](s, Vec2(pc[0], pc[1]), Rot2.identity())
        except:
            return Poly2()

    def _keep_taken(mut self, pk: Int):
        """Forgets the bodies of plane pk that are back on their side."""
        var k = 0
        while k < len(self._taken):
            var t = self._taken[k]
            var keep = t.plane != pk
            if t.plane == pk and self.w3.alive[t.a] and self.w2s[pk].alive[t.b] and self._taken_by(pk, t.a, t.b) == k:
                var c = self.w2s[pk].c[t.b]
                var ground = shape_place[3](self.w3.shape[t.a], self.w3._origin(t.a), self.w3.q[t.a])
                keep = self._section_about(ground, pk, c - LINEAR_SLOP, c + LINEAR_SLOP).is_past(c, t.front)
            if keep:
                k += 1
            else:
                _ = self._taken.pop(k)

    def _sweep_ground(
        self, ground: Shape3, pk: Int, i: Int, j: Int, core: Poly2, ball: Poly2, start: Poly2, d: Vec2
    ) -> Real:
        """The part of `d` that 2D body j goes before the section of the mesh
        or field `ground` of 3D body i stops it."""
        var pl = self.planes[pk]
        var b = start.bounds()
        var cut = GroundSection()
        cut.cut(ground, CutPlane(pl.origin, pl.u, pl.v, pl.n), min(b[0], b[0] + d), max(b[1], b[1] + d))
        var t: Real = 1
        for k in range(len(cut.segs)):
            var g = cut.segs[k]
            var by = dot2(d, g.n)
            var off = dot2(ball.vert(0) - g.a, g.n)
            if by >= 0 if cut.is_field else off * by >= 0:
                continue  # it leaves this one, and a field lets it out
            var h = self.w2s[pk]._cast_core(core, ball, d, Poly2.capsule(g.a, g.b, 0))
            if not h.hit:
                continue
            if self.w3.one_way[i]:
                var up = pl.dir_from_plane(h.normal[0], h.normal[1], 0)[1]
                if up < Real(0.7) or self.w2s[pk].drop_ticks[j] > 0:
                    continue
            t = min(t, h.t)
        return t

    def _move(self, pk: Int, i: Int, d: Vec3, deep: Bool) -> Optional[_Move]:
        """3D body i on its way `d`, seen from plane pk: none when it stays
        clear of the plane."""
        var pl = self.planes[pk]
        var shape = self.w3.shape[i]
        var at = pl.to_plane(self.w3.c0[i])
        var go = pl.dir_to_plane(d)
        var z = at[2] + go[2]
        var reach = _reach(shape) + CAST_TOLERANCE
        if min(at[2], z) > reach or max(at[2], z) < -reach:
            return None
        var q = pl.rel(self.w3.q[i])
        var body = shape.placed(at - q.rotate(self.w3.local_center[i]), q)
        var inner = shape_inner_radius[3](shape, self.w3.local_center[i])
        var past = _extent(body, _toward(Vec3(0, 0, 1, 0), at[2])) - FACE_DEPTH
        return _Move(pk, i, at, go, z, q, body, inner, past, deep)

    def _sweep_plates(mut self, m: _Move, came: Vec3, rims: Bool, spread: Vec2, dt: Real) -> PlateHit:
        """The first plate of a plane that the body comes down on, or whose rim
        holds it, in the plane's axes. Notes the ones that it lands on
        (`_Landed`)."""
        var best = PlateHit.miss()
        var pk = m.plane
        var i = m.a
        var up = Vec3(0, 0, 1, 0)
        # above the plane when the tick began, it comes down on what it meets; also when it is above it as it is turned
        # now, which is how it is swept: a block had set a leaning box upright, and it slid on over the rim
        var above = abs(m.at[2]) > min(_extent(self.w3.world_shape[i], _toward(self.planes[pk].n, m.at[2])) - FACE_DEPTH, m.past)
        var enters = above and (abs(m.z) < m.past or m.at[2] * m.z < 0)
        var core = shape_inset[3](m.body, SWEEP_INSET * m.inner)
        var ext = _either(core, up) + CAST_TOLERANCE
        var crosses = min(m.at[2], m.z) <= ext and max(m.at[2], m.z) >= -ext
        crosses = crosses and (m.deep or dot(came, came) > (SWEEP_MIN_MOVE * m.inner) * (SWEEP_MIN_MOVE * m.inner))
        if not enters and not crosses:
            return best
        var ball = shape_ball[3](m.at, SWEEP_INSET * m.inner)
        var b = m.body.bounds()
        var lo = min(b[0], b[0] + m.go)
        var hi = max(b[1], b[1] + m.go)
        var box = AABB[2](Vec2(lo[0], lo[1]), Vec2(hi[0], hi[1]))
        var near = List[Int]()
        _ = _resting_near(self.w2s[pk], True, Place.static, box, near)
        _ = _resting_near(self.w2s[pk], True, Place.sleep, box, near)
        self._moving_near(pk, AABB[2](box.min - spread[1], box.max + spread[1]), spread[0], near)
        var side = ABOVE if m.at[2] > 0 else BELOW
        # rims that hold it from opposite sides push it to and fro: its velocity says where it goes, not its way
        var v = self.planes[pk].dir_to_plane(self.w3.v[i])
        var wedged = crosses and v[2] * v[2] > v[0] * v[0] + v[1] * v[1] and self._wedged(pk, i)
        var way = _Way(came, rims, core, ball, ext, above, enters, crosses, self._pressed(pk), wedged, side, -_ALONG * sqrt(dot(came, came)))
        for k in range(len(near)):
            var j = near[k]
            if self.w2s[pk].sensor[j] or not self._filter_ok(pk, i, j):
                continue
            if (self.w2s[pk].one_way[j] or self.w3.one_way[i]) and self._lets_along(pk, i, j):
                continue
            # seen from the 2D body, which moves under it; it turns too, and is taken as it stands when the 3D body
            # arrives at the plane
            var by = Vec3(0, 0, 0, 0)
            var turn: Real = 0
            if self.w2s[pk]._moves(j):
                var c = self.w2s[pk].c[j] - self.w2s[pk].c0[j]
                by = Vec3(c[0], c[1], 0, 0)
                turn = self._turned(pk, j, dt)
            if self._sweep_plate(m, way, j, -1, by, turn, best):
                if abs(came[2] - by[2]) <= _COMES * dt and (self._beside_now(_cross_key(pk, i, j)) or self._stays_in(pk, i, m.at[2])):
                    continue  # it only turned, beside the plate or over it
                self._landed.append(_Landed(pk, i, j, side, self.w3.gen[i], self.w2s[pk].gen[j]))
        if self._has_tiles(pk):
            self._sweep_cells(m, way, best)
        return best

    def _sweep_plate(self, m: _Move, way: _Way, j: Int, cell: Int, by: Vec3, turn: Real, mut best: PlateHit) -> Bool:
        """Does the body come down on 2D body j, or on a cell of the tile map
        (-1), where no contact has held it yet? Where that, or its rim, stops
        the body before `best`, that is the new `best`. The plate moves `by` in the tick
        and turns by `turn`."""
        var lies = self._lies(_cross_key(m.plane, m.a, j)) if j >= 0 else self._lies_on_cell(m.plane, m.a, cell)
        if lies == ABOVE + BELOW - way.side and outside(self._plate(m.plane, j, cell, 0), Vec2(m.at[0], m.at[1])) <= 0:
            # its centre is behind a plate that ran in from beside it, and the contact brings it back. A board that turns
            # over the rim has its centre past the plane too, but beside the plate
            return False
        var lands = False
        if way.enters and lies == 0:
            var h = plate_cast(m.body, m.go - by, self._plate(m.plane, j, cell, turn * _arrives(m.at[2], m.go[2], m.past + FACE_DEPTH)))
            var n = h.normal
            if h.hit and dot(n, n) == 0:
                # it turned into the plate: the side on which it was before that
                var q0 = self.planes[m.plane].rel(self.w3.q0[m.a])
                var was = self.w3.shape[m.a].placed(m.at - q0.rotate(self.w3.local_center[m.a]), q0)
                n = plate_gap(was, was.c, self._plate(m.plane, j, cell, 0))[1]
            lands = h.hit and abs(n[2]) >= STEEPEST
        if not way.crosses or self._stayed_on(m, way, j, cell, by, turn):
            return lands
        var goes = way.came - by
        # a body that the rim held in this tick did not come down on the plate, however steep its way is: taken for a
        # landing, it lay in the next tick, its cross-section was not swept, and nothing held it in the plane. Where
        # gravity presses it on the plate it does come down after all when its centre is over the plate at the end of the
        # tick, but not with its middle: a box that a block pushed at the rim, its centre beside it, lay in the wall in
        # the next tick
        var held = self._held_beside(_cross_key(m.plane, m.a, j), cell)
        var comes = way.above or ((way.pressed or goes[2] * goes[2] > goes[0] * goes[0] + goes[1] * goes[1]) and not held)
        var ends = m.at + m.go - by
        # its contact there may have pushed nothing in this tick: a board 15 to 17 degrees off, falling at 47 m/s, went on
        # with its whole way then, and the rim ended 16 cm inside it. Not of a tile map: a ball in a row that is
        # narrower than it touches cells on all sides
        var met = lies != 0 or held or (j >= 0 and self._beside_now(_cross_key(m.plane, m.a, j)))
        var beside = met and outside(self._plate(m.plane, j, cell, 0), Vec2(m.at[0], m.at[1])) > 0
        # its core, and then its middle: when the core is in the plate already, or meets it from beside while the
        # centre goes through the plane
        for part in range(2):
            var ps = self._plate(m.plane, j, cell, turn * _arrives(m.at[2], m.go[2], SWEEP_INSET * m.inner if part == 1 else way.ext))
            var h = plate_cast(way.ball if part == 1 else way.core, m.go - by, ps)
            # a rim that the core touches, or that a turn put into it: the way goes on along the surface
            var along_rim = False
            if way.rims and part == 0 and h.hit and h.t <= 0:
                if dot(h.normal, h.normal) == 0:
                    var by_turn = self._turned_in(m, way.core, ps, self._plate(m.plane, j, cell, 0))
                    h.normal = by_turn[1]
                    var clear = dot(m.go, h.normal)  # what its way takes it out by
                    if by_turn[0] > clear + CAST_TOLERANCE:
                        # in the plane only: a body that moves in the plane stays in it. All of it, however far aside a
                        # flat surface goes for that: with half of it each time a board within 30 degrees of the plane
                        # was not out after three times, and then nothing of it was done
                        var flat = Vec3(h.normal[0], h.normal[1], 0, 0)
                        h.out = flat * ((by_turn[0] - max(clear, Real(0))) / max(dot(flat, flat), STEEPEST * STEEPEST))
                along_rim = dot(h.normal, h.normal) > 0 and (beside or _falls_in(m.go, h.normal)) and (dot(h.out, h.out) > 0 or dot(m.go, h.normal) < way.least)
            # a centre in the plane, over the 2D body, is on neither side
            if not h.hit or h.t >= best.t or dot(h.normal, h.normal) == 0:
                continue
            if j >= 0 and self.w2s[m.plane].one_way[j] and abs(h.normal[2]) < STEEPEST and h.normal[1] < Real(0.7):
                continue  # the rim of a one-way body holds only what comes from above it
            if j < 0 and self._on_seam(m.plane, cell, Vec2(h.normal[0], h.normal[1]), way.pressed):
                # where the next cell goes on there is only the face to come down on: a ball that slid over the floor
                # stopped at every line
                if abs(h.normal[2]) < STEEPEST or m.go[2] * h.normal[2] >= 0:
                    continue
                h.normal = Vec3(0, 0, Real(1) if h.normal[2] > 0 else Real(-1), 0)
            if h.t <= 0 and not along_rim and (part == 0 or dot(m.go, h.normal) >= way.least):
                continue
            # the 2D body was put beside where this one ends the tick. Put back on its way after that, a light solid took
            # it in: the 2D body does not wait where the two met. Only in the plane: a box still comes down on the plate
            if abs(h.normal[2]) < STEEPEST and j >= 0 and self._faced(_cross_key(m.plane, m.a, j)):
                break
            # in a gap that is too narrow for it, rims hold it from opposite sides, and it comes down on them
            var over = held and (way.pressed or self._stays(m.plane, j) or goes[2] * goes[2] > goes[0] * goes[0] + goes[1] * goes[1]) and outside(ps, Vec2(ends[0], ends[1])) <= 0
            var on_it = way.wedged or ((comes or over) and abs(h.normal[2]) >= STEEPEST and not (held and part == 1))
            # beside it, only a body that goes through the plane there is held
            if on_it or abs(m.at[2] + m.go[2] * h.t) <= m.past:
                best = h
                best.moves = dot(by, by) > 0 or turn != 0
                return lands or on_it
            if m.at[2] * m.z >= 0:
                break
        return lands

    def _stayed_on(self, m: _Move, way: _Way, j: Int, cell: Int, by: Vec3, turn: Real) -> Bool:
        """Were the points of the body on 2D body j, or on the tiles, found
        again in the last substep, and is its core outside of it where the
        tick ends, on the side where it began? Then it did not go through, and the
        sweep has nothing to stop (`World._stayed_out`): it sweeps a body as it
        is turned at the end from where it was at the start, and a board that
        came off the tiles while it turned stood still over them until its end
        was in them."""
        var end = m.at + m.go - by
        if m.at[2] * end[2] <= 0:
            return False
        var k = self._first_face(_cross_key(m.plane, m.a, j))
        if k < 0 or not self.faces[k].again:
            return False
        return plate_gap(way.core, way.core.c + m.go - by, self._plate(m.plane, j, cell, turn))[0] > 0

    def _first_face(self, key: Int) -> Int:
        """The first row in `faces` of the pair with this `_cross_key`, -1
        for none. The rows are in the order of their keys."""
        var a = 0
        var b = len(self.faces)
        while a < b:
            var mid = (a + b) // 2
            if _cross_key(self.faces[mid].plane, self.faces[mid].a, self.faces[mid].b) < key:
                a = mid + 1
            else:
                b = mid
        if a < len(self.faces) and _cross_key(self.faces[a].plane, self.faces[a].a, self.faces[a].b) == key:
            return a
        return -1

    def _normal_before(self, m: _Move, ps: Poly2) -> Vec3:
        """From the plate `ps` to the body as it was turned when the tick began,
        0 when that is unknown. A body is swept as it is turned at the end of
        the tick, and the turn can put its core in a rim beside it: 0.7 degrees
        do for a 3 m board. Then there is no direction between the two. Looks
        with a smaller core each time, since a body that turns gets a few
        millimetres farther in with every tick."""
        var q0 = self.planes[m.plane].rel(self.w3.q0[m.a])
        var was = self.w3.shape[m.a].placed(m.at - q0.rotate(self.w3.local_center[m.a]), q0)
        for k in range(1, 4):
            var n = plate_gap(shape_inset[3](was, SWEEP_INSET * Real(k) * m.inner), was.c, ps)[1]
            if dot(n, n) > 0:
                return n
        return Vec3(0, 0, 0, 0)

    def _turned_in(self, m: _Move, core: Shape3, ps: Poly2, was: Poly2) -> Tuple[Real, Vec3]:
        """How deep the turn of this tick put the core of a body into the plate
        `ps`, which stood as `was` when the tick began, and the direction out:
        that of the start (`_normal_before`), or as it turned with the body,
        whichever is shorter. No direction when it is unknown."""
        var n = self._normal_before(m, was)
        if dot(n, n) == 0:
            return (Real(0), n)
        var q0 = self.planes[m.plane].rel(self.w3.q0[m.a])
        var n1 = m.q.rotate(q0.conjugate().rotate(n))
        var before = shape_inset[3](self.w3.shape[m.a].placed(m.at - q0.rotate(self.w3.local_center[m.a]), q0), SWEEP_INSET * m.inner)
        var deep = max(_overlap(before, m.at, was, n), Real(0))
        var less = _overlap(core, m.at, ps, n)
        var with_body = _overlap(core, m.at, ps, n1)
        if with_body < less:
            less = with_body
            n = n1
        return (max(less - deep, Real(0)), n)

    def _on_seam(self, pk: Int, cell: Int, n: Vec2, pressed: Bool) -> Bool:
        """Does a body that touches this cell of the tile map with the normal
        `n` (its part in the plane) touch it where another cell goes on? Of
        the one-way cells, those that hold it, when it is `pressed` on them."""
        ref g = self.w2s[pk].tiles
        var l = len2(n)
        var x = cell % g.width
        var y = cell // g.width
        if l == 0:
            return False
        var under = ALL_AROUND if pressed else 0
        # a board that leans a few degrees in the plane touches a wall at the corner that two cells share: each left it
        # to the other, and nothing kept the turn of the board out of the wall
        return not holds(g, x, y, g.cell_shape(x, y), n / l, under) and flat_way(g, x, y, g.cell_shape(x, y), n / l, under) < 0

    def _sweep_cells(mut self, m: _Move, way: _Way, mut best: PlateHit):
        """`_sweep_plate` for the cells of the plane's tile map. The first
        contact with the map is the first one with any cell. Notes the cells
        that the body comes down on (`_Landed`)."""
        var pk = m.plane
        ref g = self.w2s[pk].tiles
        # from when it reaches the plane until it has passed it
        var reach = m.past + FACE_DEPTH + CAST_TOLERANCE
        var t0: Real = 0
        var t1: Real = 1
        if abs(m.go[2]) > 0:
            var a = (-reach - m.at[2]) / m.go[2]
            var b = (reach - m.at[2]) / m.go[2]
            t0 = min(max(min(a, b), Real(0)), Real(1))
            t1 = min(max(max(a, b), Real(0)), Real(1))
        var go = Vec2(m.go[0], m.go[1])
        var start = Vec2(m.at[0], m.at[1]) + go * t0
        var way2 = go * (t1 - t0)
        var ball = _reach(m.body) + CAST_TOLERANCE
        var cells = _CellsNear(g, start, way2, ball)
        for y in range(cells.y0, cells.y1 + 1):
            for x in range(cells.x0, cells.x1 + 1):
                var k = g.kinds[y * g.width + x]
                if k == Tile.empty or (k == Tile.one_way and not way.pressed) or not cells.has(x, y):
                    continue
                var cell = y * g.width + x
                if self._sweep_plate(m, way, -1, cell, Vec3(0, 0, 0, 0), 0, best) and not self._stays_in(pk, m.a, m.at[2]):
                    self._landed.append(_Landed(pk, m.a, -1, way.side, self.w3.gen[m.a], 0))

    def _sweep_section(self, m: _Move) -> _SweepHit:
        """For a body that goes through the plane all the time: how far its
        cross-section gets before a static 2D body, or a cell of the tile map,
        that it does not lie on, as a part of the way in the plane."""
        var best = _SweepHit.miss()
        var pk = m.plane
        var by = Vec2(m.go[0], m.go[1])
        var far2 = dot2(by, by)
        # the section at height z has a circle of this radius in it
        var least = SWEEP_MIN_MOVE * sqrt(max(m.inner * m.inner - m.at[2] * m.at[2], Real(0)))
        if not m.deep and not (far2 > max(least * least, LINEAR_SLOP * LINEAR_SLOP)):
            return best
        var b = m.body.bounds()
        var lo = min(b[0], b[0] + m.go)
        var hi = max(b[1], b[1] + m.go)
        var near = List[Int]()
        _ = _resting_near(self.w2s[pk], True, Place.static, AABB[2](Vec2(lo[0], lo[1]), Vec2(hi[0], hi[1])), near)
        var tiles = self._has_tiles(pk)
        if len(near) == 0 and not tiles:
            return best
        var section: Poly2
        try:
            section = section_of(self.w3.shape[m.a], m.q, m.at[2])
        except:
            return best
        if section.count == 0:
            return best
        section = shape_place[2](section, Vec2(m.at[0], m.at[1]), Rot2.identity())
        var mid = Vec2(0, 0)
        for k in range(section.count):
            mid = mid + section.vert(k) * (Real(1) / Real(section.count))
        var inner = shape_inner_radius[2](section, mid)
        if not m.deep and far2 <= (SWEEP_MIN_MOVE * inner) * (SWEEP_MIN_MOVE * inner):
            return best
        var core = shape_inset[2](section, SWEEP_INSET * inner)
        # what is kept outside is the body's centre, where the section has it: the middle of the section jumps when the
        # body turns, and was inside the wall in the next tick
        var ball = shape_ball[2](Vec2(m.at[0], m.at[1]), SWEEP_INSET * inner)
        if ball_center_outside[2](ball, core):
            ball = shape_ball[2](mid, SWEEP_INSET * inner)
        # along a surface that it touches already nothing stops it
        var least_in = -_ALONG * sqrt(far2)
        # a ball that leaves the plane on its way does not come to all that its cross-section would
        var leaves = self.w3.shape[m.a].kind == ShapeKind.sphere and m.go[2] != 0
        var from_ = Vec2(m.at[0], m.at[1])
        var r = self.w3.shape[m.a].r
        for k in range(len(near)):
            var j = near[k]
            if self.w2s[pk].sensor[j] or not self._filter_ok(pk, m.a, j):
                continue
            if self._lies(_cross_key(pk, m.a, j)) != 0:
                # it may slide on over the rim, but its centre does not go behind the rim: a body that lies on the plate
                # is farther from the plane than its inner radius when its centre comes over it
                ref ws = self.w2s[pk].world_shape[j]
                if outside(ws, from_) <= 0:
                    continue
                var small = SWEEP_INSET * m.inner
                var h = self.w2s[pk]._cast_core(shape_ball[2](from_, small), shape_ball[2](from_, small), by, ws)
                if h.hit and h.t < best.t and (h.t > 0 or dot2(by, h.normal) < least_in) and abs(m.at[2] + m.go[2] * h.t) < m.inner - FACE_DEPTH:
                    best = h
                continue
            if leaves and flies_past(self.w2s[pk].world_shape[j], from_, Vec2(0, 0), 0, from_, m.at[2], by, m.go[2], r, 1):
                continue
            var h = self.w2s[pk]._cast_core(core, ball, by, self.w2s[pk].world_shape[j])
            if h.hit and h.t < best.t and (h.t > 0 or dot2(by, h.normal) < least_in):
                if self.w2s[pk].one_way[j]:
                    if h.normal[1] < Real(0.7) or self.w3.drop_ticks[m.a] > 0 or _is_past(section, self.w2s[pk].world_shape[j]):
                        continue
                best = h
        if tiles:
            ref g = self.w2s[pk].tiles
            var low = section.bounds()[0][1]
            var out: Real = 0
            for k in range(section.count):
                out = max(out, len2(section.vert(k) - mid))
            var cells = _CellsNear(g, mid, by, out + section.radius)
            # a body that gravity presses on the plane is above the one-way cells also in a tick without a contact: one that
            # had just come off them was stopped at the side of the solid cell beside one
            var under = ALL_AROUND if self._pressed(pk) else 0
            for y in range(cells.y0, cells.y1 + 1):
                for x in range(cells.x0, cells.x1 + 1):
                    if not solid_for_cast(g, x, y, low, by[1]) or not cells.has(x, y):
                        continue
                    if g.get(x, y) == Tile.one_way and self.w3.drop_ticks[m.a] > 0:
                        continue
                    if self._lies_on_cell(pk, m.a, y * g.width + x) != 0:
                        continue
                    var tile = g.cell_shape(x, y)
                    if leaves and flies_past(tile, from_, Vec2(0, 0), 0, from_, m.at[2], by, m.go[2], r, 1):
                        continue
                    var h = self.w2s[pk]._cast_core(core, ball, by, tile)
                    if not h.hit or h.t >= best.t or (h.t <= 0 and dot2(by, h.normal) >= least_in):
                        continue
                    # not where the next cell goes on: a ball that rolled over the floor stopped there
                    if holds(g, x, y, tile, h.normal, under):
                        best = h
        return best

    def _lies_on_cell(self, pk: Int, i: Int, cell: Int) -> Int:
        """The side on which the 3D body lies on this cell of the plane's tile
        map, 0 when it does not: as was decided for a cell that its
        cross-section touches, else by its contacts with it. A body that is
        deep in the tiles touches none."""
        var key = _cross_key(pk, i, -1)
        # in the order of their keys
        var a = 0
        var b = len(self._laid)
        while a < b:
            var mid = (a + b) // 2
            if self._laid[mid][0] < key:
                a = mid + 1
            else:
                b = mid
        while a < len(self._laid) and self._laid[a][0] == key:
            if self._laid[a][1].cell == cell:
                return self._laid[a][1].side
            a += 1
        return self._lies(key, cell)

    def _turned(self, pk: Int, j: Int, dt: Real) -> Real:
        """The angle by which 2D body j of plane pk turned in the last tick,
        whole turns with it: a light plate that is hit makes more than one."""
        var by = rot_log[2](rot_delta[2](self.w2s[pk].q[j], self.w2s[pk].q0[j]))
        var n = Real(self.w2s[pk].substeps)
        # `Rot2.integrate` turns by the arc tangent in every substep
        return by + _TURN * round((n * atan(self.w2s[pk].w[j] * dt / n) - by) * (Real(1) / _TURN))

    def _plate(self, pk: Int, j: Int, cell: Int, turn: Real) -> Poly2:
        """2D body j where the last tick began, turned on by `turn`; or this
        cell of the tile map (-1)."""
        if j < 0:
            var width = self.w2s[pk].tiles.width
            return self.w2s[pk].tiles.cell_shape(cell % width, cell // width)
        if turn == 0:
            return self.w2s[pk].world_shape[j]
        var q = self.w2s[pk].q0[j].mul(Rot2.from_angle(turn))
        return shape_place[2](self.w2s[pk].shape[j], self.w2s[pk].c0[j] - q.rotate(self.w2s[pk].local_center[j]), q)

    def _lies(self, key: Int, cell: Int = -1) -> Int:
        """The side on which the pair with this `_cross_key` has a contact along
        the normal in this tick, or 0. Of a tile map, one with this
        cell: a ball that flew over one cell and came down on another
        behind a gap had one with the first."""
        var a = self._first_face(key)
        while 0 <= a < len(self.faces) and _cross_key(self.faces[a].plane, self.faces[a].a, self.faces[a].b) == key:
            if self.faces[a].cell == cell:
                return self.faces[a].side
            a += 1
        return 0

    def _beside_now(self, key: Int) -> Bool:
        """Does the pair have a contact in the plane in this tick, pressed or not?"""
        var a = self._first_cross(key)
        return a < len(self.cross) and _cross_key(self.cross[a].plane, self.cross[a].a, self.cross[a].b) == key

    def _faced(self, key: Int) -> Bool:
        """Has `_sweep_moving_solids` put this pair apart in this tick?"""
        var a = self._first_cross(key)
        return a < len(self.cross) and self.cross[a].faced and _cross_key(self.cross[a].plane, self.cross[a].a, self.cross[a].b) == key

    def _held_beside(self, key: Int, cell: Int = -1) -> Bool:
        """Did the rim push the pair with this `_cross_key` apart in this tick,
        in any of the substeps? In the last one it may have come to rest. Of a
        tile map, the rim of this cell."""
        for a in range(self._first_cross(key), len(self.cross)):
            ref c = self.cross[a]
            if _cross_key(c.plane, c.a, c.b) != key:
                break
            if c.cell == cell and self._pushed(c):
                return True
        return False

    def _wedged(self, pk: Int, i: Int) -> Bool:
        """Did rims that do not move push the 3D body in the plane from
        opposite sides in this tick?"""
        var first = self._first_cross(_cross_key(pk, i, 0))
        for a in range(first, len(self.cross)):
            ref c = self.cross[a]
            if c.plane != pk or c.a != i:
                break
            if not self._holds_still(c):
                continue
            for b in range(first, a):
                if dot2(c.normal, self.cross[b].normal) < _APART and self._holds_still(self.cross[b]):
                    return True
        return False

    def _holds_still(self, c: _Cross) -> Bool:
        return self._stays(c.plane, c.b) and self._pushed(c)

    def _pushed(self, c: _Cross) -> Bool:
        for k in range(c.first, c.first + c.count):
            if self.cross_points[k].total > 0:
                return True
        return False

    def _first_cross(self, key: Int) -> Int:
        """The first row that is not before `key`. They are in the order of
        their keys."""
        var a = 0
        var b = len(self.cross)
        while a < b:
            var mid = (a + b) // 2
            if _cross_key(self.cross[mid].plane, self.cross[mid].a, self.cross[mid].b) < key:
                a = mid + 1
            else:
                b = mid
        return a

    def _solve_joints(mut self, h: Real, use_bias: Bool):
        self.w3._solve_joints(h, use_bias)
        for pk in range(len(self.w2s)):
            self.w2s[pk]._solve_joints(h, use_bias)

    def _book_rims(mut self):
        """For the events, and for the sweep (`_held_beside`)."""
        for p in range(len(self.cross_points)):
            self.cross_points[p].total += self.cross_points[p].normal_impulse
            self.cross_points[p].total_t += self.cross_points[p].tangent_impulse

    def _book_impulses(mut self):
        self.w3._book_impulses()
        for pk in range(len(self.w2s)):
            self.w2s[pk]._book_impulses()
        for k in range(len(self.faces)):
            self.faces[k].total += self.faces[k].normal_impulse
            self.faces[k].total_t += self.faces[k].tangent_impulse

    def _touches(mut self, dt: Real) -> List[Touch]:
        """The touches of every world and between them, by entity and in
        world coordinates. Two entities are one pair whichever world holds
        them, so their contact goes on when their dimension changes. Bodies
        added to `w3` or `w2s` directly are no entities and not reported."""
        var of3 = List[Int](length=len(self.w3.alive), fill=-1)
        var of2 = List[List[Int]]()
        for pk in range(len(self.w2s)):
            of2.append(List[Int](length=len(self.w2s[pk].alive), fill=-1))
        for ei in range(len(self.entities)):
            var e = self.entities[ei]
            if e.dim == 3:
                of3[e.body.slot] = ei
            elif self.plane_alive[e.plane]:
                of2[e.plane][e.body.slot] = ei
        var out = List[Touch]()
        self.w3._last = self.w3._touches(dt)
        self.w3._last_dt = dt
        for k in range(len(self.w3._last)):
            var t = self.w3._last[k]
            _put_touch(out, t, of3[t.a], of3[t.b])
        for pk in range(len(self.w2s)):
            var pl = self.planes[pk]
            self.w2s[pk]._last = self.w2s[pk]._touches(dt)
            self.w2s[pk]._last_dt = dt
            for k in range(len(self.w2s[pk]._last)):
                var t = self.w2s[pk]._last[k]
                var grid = t.a < 0
                t.point = pl.from_plane(t.point[0], t.point[1], 0)
                t.normal = pl.dir_from_plane(t.normal[0], t.normal[1], 0)
                t.tvel = pl.dir_from_plane(t.tvel[0], t.tvel[1], 0)
                t.push = pl.dir_from_plane(t.push[0], t.push[1], 0)
                var eb = of2[pk][t.b]
                if grid and eb >= 0:
                    t.a = -1 - pk
                    t.b = eb
                    out.append(t)
                elif not grid:
                    _put_touch(out, t, of2[pk][t.a], eb)
        for k in range(len(self._sensed)):
            var t = self._sensed[k]
            var pk = t.feat
            t.feat = 0
            _put_touch(out, t, of3[t.a], of2[pk][t.b])
        for k in range(len(self.cross)):
            var ct = self.cross[k]
            var pl = self.planes[ct.plane]
            var t = Touch(ct.a, ct.b, 0, sensor=False, sure=False)
            var n = ct.normal
            var tn = right_perp(n)
            var best = ct.first
            var gap = Real.max
            var push = Vec2(0, 0)
            for p in range(ct.first, ct.first + ct.count):
                var sp = self.cross_points[p]
                t.impulse += sp.total
                t.approach = max(t.approach, sp.approach)
                gap = min(gap, sp.adjusted_sep + dot2(sp.rb - sp.ra, n))
                push = push + n * sp.total + tn * sp.total_t
                if sp.total > self.cross_points[best].total:
                    best = p
            t.sure = t.impulse > 0 or gap <= 0
            if not t.sure and gap > SPECULATIVE:
                continue
            var sp = self.cross_points[best]
            var slide = dot2(self._cross_dv(ct.plane, ct.a, ct.b, sp.ra, sp.rb, sp.ha), tn)
            t.point = self.w3.c0[ct.a] + pl.dir_from_plane(sp.ra[0], sp.ra[1], sp.ha)
            t.normal = pl.dir_from_plane(n[0], n[1], 0)
            t.tvel = pl.dir_from_plane(tn[0] * slide, tn[1] * slide, 0)
            t.push = pl.dir_from_plane(push[0], push[1], 0)
            if ct.b < 0:
                _put_grid_touch(out, t, ct.plane, ct.cell, of3[ct.a])
            else:
                _put_touch(out, t, of3[ct.a], of2[ct.plane][ct.b])
        for k in range(len(self.faces)):
            var f = self.faces[k]
            var pl = self.planes[f.plane]
            var t = Touch(f.a, f.b, 0, sensor=False, sure=f.total + f.given > 0 or f.sep <= 0)
            var va = pl.dir_to_plane(self.w3.v[f.a] + cross(self.w3.w[f.a], f.r))
            var vb = self._velocity_at(f.plane, f.b, f.rb)
            t.impulse = f.total + f.given
            t.approach = f.approach
            t.point = f.ca + f.r
            t.normal = -f.normal  # from the 3D body to the 2D one
            t.tvel = pl.dir_from_plane(vb[0] - va[0], vb[1] - va[1], 0)
            t.push = f.pushes(pl) + f.push
            if not f.level:
                var slide = pl.dir_from_plane(vb[0] - va[0], vb[1] - va[1], -va[2])
                t.tvel = slide - f.normal * dot(slide, f.normal)
            if f.b < 0:
                _put_grid_touch(out, t, f.plane, f.cell, of3[f.a])
            else:
                _put_touch(out, t, of3[f.a], of2[f.plane][f.b])
        # between two worlds: at rest, as in `World._touches`; a 2D entity's touches of a tile map come from its own
        var longer = dt / self._last_dt
        for k in range(len(self._last)):
            var t = self._last[k]
            if t.sensor or (self.entities[t.b].dim == 2 if t.a < 0 else self.entities[t.a].dim == self.entities[t.b].dim):
                continue
            if not self._rests(t.b) or self._slept_now(t.b):
                continue
            if t.a >= 0 and (not self._rests(t.a) or self._slept_now(t.a)):
                continue
            t.put_back()
            t.impulse *= longer
            t.push = t.push * longer
            t.approach = 0
            t.tvel = Vec3(0, 0, 0, 0)
            out.append(t)
        var n = len(self.entities)
        var over = List[Vec3](length=n, fill=Vec3(0, 0, 0, 0))
        var gives = List[Bool](length=n, fill=False)
        for i in range(len(of3)):
            if of3[i] >= 0:
                gives[of3[i]] = self.w3.motion[i] == Motion.dynamic
                over[of3[i]] = self.w3.over[i] * dt
        for pk in range(len(of2)):
            for i in range(len(of2[pk])):
                if of2[pk][i] >= 0:
                    var o = self.w2s[pk].over[i] * dt
                    gives[of2[pk][i]] = self.w2s[pk].motion[i] == Motion.dynamic
                    over[of2[pk][i]] = self.planes[pk].dir_from_plane(o[0], o[1], 0)
        take_out(out, over, gives, self.gravity)
        return out^

    def _rests(self, entity: Int) -> Bool:
        """Is the entity still there, and no step computes it?"""
        var e = self.entities[entity]
        if e.dim == 3:
            return self.w3.is_valid(e.body) and not self.w3._moves(e.body.slot)
        return self.w2s[e.plane].is_valid(e.body) and not self.w2s[e.plane]._moves(e.body.slot)

    def _slept_now(self, entity: Int) -> Bool:
        """The entity fell asleep in this very step: it still has its rows."""
        var e = self.entities[entity]
        if e.motion != Motion.dynamic:
            return False
        return self.w3._slept_now(e.body.slot) if e.dim == 3 else self.w2s[e.plane]._slept_now(e.body.slot)

    def _drop_moved(mut self):
        """`World._drop_moved` for the pairs of entities."""
        if len(self._last) == 0:
            return
        var kept = List[Touch](capacity=len(self._last))
        for k in range(len(self._last)):
            var t = self._last[k]
            if (t.a < 0 or self._rests(t.a)) and self._rests(t.b):
                kept.append(t)
        self._last = kept^

    def contacts_of(self, id: EntityId) -> List[Touch]:
        """What the entity touched in the last step (`events_on`), seen from it."""
        return touches_of(self._last, id.index)

    def net_contact_force(self, id: EntityId) -> Vec3:
        """The force of all its contacts on the entity over the last step,
        world axes, friction included (`events_on`)."""
        return net_push(self._last, id.index) * (Real(1) / self._last_dt)

    def hash(self) -> UInt64:
        """Every world and what is stored for the lowered entities."""
        var h = self.w3.hash()
        for pk in range(len(self.planes)):
            h = fold(h, self.w2s[pk].hash())
        for k in range(len(self.entities)):
            var e = self.entities[k]
            if e.dim == 2:
                h = fold(h, UInt64(e.plane))
            if e.dim == 2 and e.native == 3:
                for x in [e.z, e.q.x, e.q.y, e.q.z, e.q.w, e.vz, e.wx, e.wy]:
                    h = _mix(h, x)
        for k in range(len(self.pending)):
            var r = self.pending[k]
            h = fold(h, UInt64(r.index * 4 + r.dim + r.plane * 1048576))
        return h


def _put_touch(mut out: List[Touch], t: Touch, a: Int, b: Int):
    """Appends `t` between entities a and b, the lower index first."""
    if a < 0 or b < 0:
        return
    var u = t
    u.a = a
    u.b = b
    out.append(u if a < b else u.flipped())


def _put_grid_touch(mut out: List[Touch], t: Touch, plane: Int, cell: Int, entity: Int):
    """Appends `t` from a 3D entity to a cell of the plane's tile map, the map
    first, as `World` does."""
    if entity < 0:
        return
    var u = t.flipped()
    u.a = -1 - plane
    u.b = entity
    u.feat = cell
    out.append(u)


def _squeezed(touched: List[_Touched]) -> Real:
    """How much wider is a cross-section than the hole in the tiles that it is
    in? 0 when it is not in cells on opposite sides of it."""
    var most: Real = 0
    for a in range(len(touched)):
        for b in range(a):
            if max(touched[a].gap(), touched[b].gap()) < 0 and dot2(touched[a].m.normal, touched[b].m.normal) < _APART:
                most = max(most, -touched[a].gap() - touched[b].gap())
    return most


def _shallow_sides(s: Shape3, n: Vec3, z: Real, lay: Bool) -> Int:
    """On which sides of a plane that it passes through can a placed 3D shape
    lie on something, its centre at height z? A box lies on a face that is not
    steeper than `STEEPEST`, and not where all of the face is `FACE_DEPTH`
    past the plane, unless it lay on something there already (`lay`). So does
    a capsule on the lowest line of its side."""
    if s.kind == ShapeKind.sphere:  # how steep it is at a rim, `points_over` sees
        return ABOVE if z > 0 else (BELOW if z < 0 else 0)
    if s.kind == ShapeKind.capsule:
        var up = abs(dot(s.a1, n))
        var side = sqrt(max(1 - up * up, Real(0)))
        up *= s.h[1]
        var found = (ABOVE if z - up > 0 else 0) | (BELOW if z + up < 0 else 0)  # the ball at its lower end
        if side >= STEEPEST:
            found |= ABOVE if lay or z + up - side * s.r > -FACE_DEPTH else 0
            found |= BELOW if lay or z - up + side * s.r < FACE_DEPTH else 0
        return found
    if s.kind == ShapeKind.hull:
        ref h = s.poly()
        var u = Vec3(dot(n, s.a0), dot(n, s.a1), dot(n, s.a2), 0)
        var found = 0
        for f in range(len(h.normal)):
            var c = dot(h.normal[f], u)
            if abs(c) < STEEPEST:
                continue
            var far = -Real.max  # the face's corner farthest from what it looks at
            for k in range(h.start[f], h.start[f + 1]):
                far = max(far, dot(h.v[h.loop[k]], u) * (Real(-1) if c > 0 else Real(1)))
            if lay or (z if c < 0 else -z) + far > -FACE_DEPTH:
                found |= ABOVE if c < 0 else BELOW
        return found
    var f = Vec3(abs(dot(s.a0, n)), abs(dot(s.a1, n)), abs(dot(s.a2, n)), 0)
    var hf = f * s.h
    var out = 0
    for k in range(3):
        if f[k] >= STEEPEST:
            var up = hf[0] + hf[1] + hf[2] - Real(2) * hf[k]  # the face's highest corner above the centre
            out |= (ABOVE if lay or z + up > -FACE_DEPTH else 0) | (BELOW if lay or z - up < FACE_DEPTH else 0)
    return out


def _reach_of(s: Shape3) -> Real:
    """`_reach`, of a placed mesh or height field too: about its origin."""
    if not s.is_ground():
        return _reach(s)
    var b = shape_bounds[3](s)
    var far = Vec3(0, 0, 0, 0)
    for k in range(3):
        far[k] = max(abs(b[0][k] - s.c[k]), abs(b[1][k] - s.c[k]))
    return sqrt(dot(far, far))


def _reach(s: Shape3) -> Real:
    """Radius of a sphere about the centre that contains the shape."""
    if s.kind == ShapeKind.sphere:
        return s.r
    if s.kind == ShapeKind.hull:
        return s.poly().outer
    return sqrt(s.h[0] * s.h[0] + s.h[1] * s.h[1] + s.h[2] * s.h[2]) + s.round()


def _overlap(s: Shape3, at: Vec3, ws: Poly2, n: Vec3) -> Real:
    """How far the placed 3D shape `s`, moved to `at`, has to go along `n` until
    it is past the plate `ws`; below 0 when it is that far past it."""
    var far = Real.min
    for k in range(ws.count):
        far = max(far, dot2(ws.vert(k), Vec2(n[0], n[1])))
    return far + ws.radius * sqrt(n[0] * n[0] + n[1] * n[1]) + _extent(s, -n) - dot(at, n)


def _falls_in(go: Vec3, n: Vec3) -> Bool:
    """Does a body that moves by `go` get into a rim with the normal `n`, in
    the plane's axes, mostly since it goes through the plane? Its slope brings
    the rim nearer then, which its contact in the plane does not see."""
    var falls = go[2] * n[2]
    return abs(n[2]) < STEEPEST and falls < 0 and go[0] * n[0] + go[1] * n[1] > falls
