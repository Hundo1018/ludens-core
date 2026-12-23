"""Active ragdoll: an animation pose as the drive target of a physical body
(ROADMAP 17.2).

One box per bone in a `ContactScene6`, a ball joint where each bone meets
its parent, and a soft angular drive (`physics.joints6.AngularDrive`) per
joint pulling the child's orientation relative to its parent toward what
the animation says. Per bone, the caller picks at construction whether the
bone is SIMULATED (dynamic, driven) or ANIMATED (kinematic, carried exactly
along the animation by `move_to`) -- a partial ragdoll such as "legs
animated, arms physical" is just a mask. At run time:

  `follow(anim_world, dt)`  animated bones move to their animated pose,
                            simulated bones get new drive targets
  `follow_with(anim_world, dt, gravity, feed)`  the same, helped by a
                            `JointFeed` that works out what the motion needs
                            (`InverseDynamicsFeed`), so the drives only
                            correct what is left over
  `set_strength(s)`         scales every drive's torque cap: 1 = tracks the
                            animation, 0 = limp (a hit, a fall)
  `hit(bone, impulse, at)`  an impulse on one bone (it reacts, the drives
                            pull it back unless strength is low)
  `physics_pose()`          the bodies as bone world transforms
  `blend_world(anim, phys, w)` per-bone blend for the fall -> get-up
                            transition: w goes from 1 (ragdoll) to 0
                            (animation) and at 0 the result IS the animation

Poses here are WORLD transforms (`procedural.anim_graph.to_world` turns a
local pose into one). A body sits at its bone's origin plus `offset` (the
middle of the segment, in the bone's frame).
"""

from geometry.vec import Real, Vec3, cross, length
from geometry.quat import Quat
from physics.rigid6 import QuatBody6, Inertia3, Pose6
from physics.solver6 import ContactScene6
from physics.joints6 import Joint6, AngularDrive, drive_error, JOINT_HINGE, JOINT_CONE_TWIST
from physics.body_set import BodyId
from procedural.anim_graph import Pose, blend


struct FeedOut(Copyable, Movable):
    """What a `JointFeed` asks for, per bone and in world axes. Empty lists: nothing."""

    var torque: List[Vec3]  # at the bone's joint, on the bone (the parent gets the opposite), N m
    var spin: List[Vec3]  # angular velocity of the bone relative to its parent in the animation, rad/s

    def __init__(out self):
        self.torque = List[Vec3]()
        self.spin = List[Vec3]()


trait JointFeed(Movable, Deinitable):
    """Seam (17.2): what is added to a ragdoll's drives, whose only knowledge is how far each joint is from its target."""

    def next(
        mut self, parent: List[Int], simulated: List[Bool], offset: List[Vec3], inertia: List[Inertia3],
        anim_world: Pose, now: Pose, dt: Real, gravity: List[Vec3],
    ) raises -> FeedOut:
        """Called once per step: `anim_world` is the pose to reach at the end of it, `now` the pose the bodies are in."""
        ...


struct NoFeed(JointFeed):
    """Drives only: `follow_with` is then `follow`, bit for bit."""

    def __init__(out self):
        pass

    def next(
        mut self, parent: List[Int], simulated: List[Bool], offset: List[Vec3], inertia: List[Inertia3],
        anim_world: Pose, now: Pose, dt: Real, gravity: List[Vec3],
    ) raises -> FeedOut:
        return FeedOut()


struct InverseDynamicsFeed(Copyable, JointFeed):
    """The joint torques that would give the bones, from where they are now, the animation's accelerations (recursive
    Newton-Euler, as `physics.chain.inverse_dynamics`, over free bodies in world axes), and the animation's joint
    velocities. It uses the bones' own pose, not the animation's: with soft drives the two differ by tens of degrees,
    and torques worked out for the animation's pose then push the wrong way.

    It cannot make up for a torque cap below what the motion needs (the drives then do not follow it either), nor for
    neighbouring bones that push each other apart: build the ragdoll with `collide_connected=False`.

    Velocities and accelerations are differences of the poses given in the last three calls; call `reset` after a
    teleport or a cut to another animation, and the next steps start from rest. Only bones that hang from an ANIMATED
    bone are helped: that bone takes the reaction. Under a simulated root nothing outside carries the weight except
    contacts, which are not known here, so those joints get their velocity but no torque."""

    var pos: List[Vec3]  # the animation at the last call
    var rot: List[Quat]
    var vel: List[Vec3]
    var omega: List[Vec3]

    def __init__(out self):
        self.pos = List[Vec3]()
        self.rot = List[Quat]()
        self.vel = List[Vec3]()
        self.omega = List[Vec3]()

    def reset(mut self):
        self.pos.clear()

    def next(
        mut self, parent: List[Int], simulated: List[Bool], offset: List[Vec3], inertia: List[Inertia3],
        anim_world: Pose, now: Pose, dt: Real, gravity: List[Vec3],
    ) raises -> FeedOut:
        var n = len(parent)
        if not (dt > 0):
            raise Error("InverseDynamicsFeed: dt must be > 0")
        var known = len(self.pos) == n
        var moving = known and len(self.vel) == n
        var still = Vec3(0, 0, 0, 0)
        var pos = List[Vec3](capacity=n)
        var rot = List[Quat](capacity=n)
        var v = List[Vec3](capacity=n)
        var w = List[Vec3](capacity=n)
        var acc = List[Vec3](capacity=n)  # of the bone's joint
        var spin = List[Vec3](capacity=n)  # w and alpha turned with the bone from the animation's pose to where it is
        var spin_acc = List[Vec3](capacity=n)
        var force = List[Vec3](capacity=n)  # on the bone and everything it carries
        var moment = List[Vec3](capacity=n)  # the same about the bone's joint
        var held = List[Bool](capacity=n)
        for b in range(n):
            var p = parent[b]
            if p >= b:
                raise Error("InverseDynamicsFeed: a bone must come after its parent")
            held.append(not simulated[b] or (p >= 0 and held[p]))
            pos.append(anim_world.p(b))
            rot.append(anim_world.q(b))
            v.append((pos[b] - self.pos[b]) / dt if known else still)
            w.append(drive_error(Quat.identity(), self.rot[b], rot[b]) / dt if known else still)
            var q = now.q(b)
            var turn = q * rot[b].conjugate()
            spin.append(turn.rotate(w[b]))
            spin_acc.append(turn.rotate((w[b] - self.omega[b]) / dt) if moving else still)
            if simulated[b] and p >= 0:
                var arm = now.p(b) - now.p(p)
                acc.append(acc[p] + cross(spin_acc[p], arm) + cross(spin[p], cross(spin[p], arm)))
            else:
                acc.append((v[b] - self.vel[b]) / dt if moving else still)
            var lever = q.rotate(offset[b])
            var a = acc[b] + cross(spin_acc[b], lever) + cross(spin[b], cross(spin[b], lever))
            var iq = q.conjugate()
            var l = q.rotate(inertia[b].apply(iq.rotate(spin[b])))
            var f = (a - gravity[b]) * inertia[b].mass
            force.append(f)
            moment.append(q.rotate(inertia[b].apply(iq.rotate(spin_acc[b]))) + cross(spin[b], l) + cross(lever, f))
        var out = FeedOut()
        for b in range(n):
            out.torque.append(Vec3(0, 0, 0, 0))
            out.spin.append(w[b] - w[parent[b]] if parent[b] >= 0 else Vec3(0, 0, 0, 0))
        for b in range(n - 1, -1, -1):
            if not simulated[b] or not held[b]:
                continue
            out.torque[b] = moment[b]
            var p = parent[b]
            force[p] = force[p] + force[b]
            moment[p] = moment[p] + moment[b] + cross(now.p(b) - now.p(p), force[b])
        if known:
            self.vel = v^
            self.omega = w^
        else:
            self.vel.clear()
            self.omega.clear()
        self.pos = pos^
        self.rot = rot^
        return out^


struct Ragdoll(Movable):
    var parent: List[Int]
    var ids: List[BodyId]
    var drive: List[Int]  # drive index per bone (-1: root or animated)
    var joint: List[Int]  # joint index per bone (-1: root)
    var simulated: List[Bool]
    var offset: List[Vec3]
    var max_torque: Real
    var strength: Real  # `set_strength`

    def __init__(
        out self,
        mut sc: ContactScene6[QuatBody6],
        pose_world: Pose,
        var parent: List[Int],
        half: List[Vec3],
        var offset: List[Vec3],
        simulated: List[Bool],
        mass: Real = 5,
        hertz: Real = 8,
        zeta: Real = 1,
        max_torque: Real = 400,
        collide_connected: Bool = True,
        masses: List[Real] = List[Real](),
    ) raises:
        self.parent = parent^
        self.offset = offset^
        self.simulated = simulated.copy()
        self.ids = List[BodyId]()
        self.drive = List[Int]()
        self.joint = List[Int]()
        self.max_torque = max_torque
        self.strength = 1
        var n = pose_world.bones
        for b in range(n):
            var q = pose_world.q(b)
            var c = pose_world.p(b) + q.rotate(self.offset[b])
            var mb = masses[b] if len(masses) == n else mass
            var body = QuatBody6.at_rest(c, Inertia3.box(mb, half[b][0], half[b][1], half[b][2]))
            body.q = q
            var id = sc.add(body^, half[b], False)
            sc.set_can_sleep(id, False)
            if not simulated[b]:
                sc.set_kinematic(id)
            self.ids.append(id)
        for b in range(n):
            var p = self.parent[b]
            if p < 0:
                self.drive.append(-1)
                self.joint.append(-1)
                continue
            var ia = self.ids[p].index()
            var ib = self.ids[b].index()
            var pivot = pose_world.p(b)
            var j = sc.add_joint(
                Joint6.ball(
                    ia, ib,
                    sc.bset.bodies[ia].to_local(pivot),
                    sc.bset.bodies[ib].to_local(pivot),
                )
            )
            # ROADMAP 17.47: neighbouring bones overlap at the joint; with
            # collide_connected = False they stop pushing on each other
            sc.set_collide_connected(j, collide_connected)
            self.joint.append(j)
            if simulated[b]:
                var target = pose_world.q(p).conjugate() * pose_world.q(b)
                self.drive.append(
                    sc.add_drive(AngularDrive.make(ia, ib, target, hertz, zeta, max_torque))
                )
            else:
                self.drive.append(-1)

    def follow(mut self, mut sc: ContactScene6[QuatBody6], anim_world: Pose, dt: Real) raises:
        for b in range(len(self.ids)):
            var q = anim_world.q(b)
            if not self.simulated[b]:
                var c = anim_world.p(b) + q.rotate(self.offset[b])
                sc.move_to(self.ids[b], Pose6(c, q), dt)
            elif self.drive[b] >= 0:
                var p = self.parent[b]
                sc.drives[self.drive[b]].target = anim_world.q(p).conjugate() * q

    def follow_with[F: JointFeed](
        mut self, mut sc: ContactScene6[QuatBody6], anim_world: Pose, dt: Real, gravity: Vec3, mut feed: F, substeps: Int = 4
    ) raises:
        """`follow`, plus what `feed` asks for: its torque goes on the two bodies of each joint, and the drive aims ahead
        of the animation by the lag its damping causes at the animation's joint velocity. Torque and drive together
        stay within the joint's cap (`max_torque * strength`). `gravity` and `substeps` are those of the step to come.
        Call it every step: the torque lasts one step, and the drive's share of the cap stays until the next call."""
        self.follow(sc, anim_world, dt)
        var inertia = List[Inertia3](capacity=len(self.ids))
        var g = List[Vec3](capacity=len(self.ids))
        for b in range(len(self.ids)):
            var i = self.ids[b].index()
            inertia.append(sc.bset.bodies[i].get_inertia())
            g.append(gravity * sc.bset.gravity_scale[i])
        var ask = feed.next(self.parent, self.simulated, self.offset, inertia, anim_world, self.physics_pose(sc), dt, g)
        if len(ask.torque) == 0:
            return
        var cap = self.max_torque * self.strength
        for b in range(len(self.ids)):
            if self.drive[b] < 0:
                continue
            var p = self.parent[b]
            var t = ask.torque[b]
            var size = length(t)
            if size > cap:
                t = t * (cap / size)
                size = cap
            elif not (size <= cap):  # NaN: no help this step
                t = Vec3(0, 0, 0, 0)
                size = 0
            ref d = sc.drives[self.drive[b]]
            d.max_torque = cap - size
            # The drive's velocity goal is bias * error, bias = w / (2 z + h w): an error of spin / bias asks for the
            # animation's own velocity. The target is the pose at the END of the step, on average (dt - h) / 2 ahead.
            var h = dt / Real(substeps)
            var ahead = 2 * d.zeta / (Real(6.283185307179586) * d.hertz) - (dt - h) * 0.5
            var turn = ask.spin[b] * ahead
            var ang = length(turn)
            if ang > 1e-9 and ang < 1:
                d.target = anim_world.q(p).conjugate() * (Quat.from_axis_angle(turn / ang, ang) * anim_world.q(b))
            if size > 0:
                sc.add_torque(self.ids[b], t)
                sc.add_torque(self.ids[p], -t)

    def limit_hinge(
        mut self, mut sc: ContactScene6[QuatBody6], bone: Int, axis_world: Vec3, lo: Real, hi: Real
    ) raises:
        """Make bone `bone`'s joint a hinge about `axis_world` whose angle
        (0 = the current pose) stays in [lo, hi] -- a knee or an elbow
        (ROADMAP 17.47 / 17.2)."""
        var j = self._joint_of(bone)
        var ia = sc.joints[j].a
        var ib = sc.joints[j].b
        var jt = sc.joints[j]
        jt.kind = JOINT_HINGE
        jt.axis_a = _local_dir(sc, ia, axis_world)
        jt.axis_b = _local_dir(sc, ib, axis_world)
        sc.joints[j] = jt
        sc.reset_joint_ext(j)
        sc.set_joint_limits(j, lo, hi)

    def limit_cone(
        mut self, mut sc: ContactScene6[QuatBody6], bone: Int, twist_axis_world: Vec3,
        cone: Real, twist_lo: Real, twist_hi: Real,
    ) raises:
        """Make bone `bone`'s joint a cone-twist: the bone's twist axis stays
        within `cone` of where it points now, twist in [twist_lo, twist_hi]
        -- a shoulder or a hip (ROADMAP 17.47 / 17.2)."""
        var j = self._joint_of(bone)
        var ia = sc.joints[j].a
        var ib = sc.joints[j].b
        var jt = sc.joints[j]
        jt.kind = JOINT_CONE_TWIST
        jt.axis_a = _local_dir(sc, ia, twist_axis_world)
        jt.axis_b = _local_dir(sc, ib, twist_axis_world)
        sc.joints[j] = jt
        sc.reset_joint_ext(j)
        sc.set_cone_limit(j, cone)
        sc.set_joint_limits(j, twist_lo, twist_hi)

    def _joint_of(self, bone: Int) raises -> Int:
        if bone < 0 or bone >= len(self.joint) or self.joint[bone] < 0:
            raise Error("Ragdoll: bone has no joint (out of range or the root)")
        return self.joint[bone]

    def set_strength(mut self, mut sc: ContactScene6[QuatBody6], s: Real):
        self.strength = s
        for b in range(len(self.drive)):
            if self.drive[b] >= 0:
                sc.drives[self.drive[b]].max_torque = self.max_torque * s

    def hit(mut self, mut sc: ContactScene6[QuatBody6], bone: Int, impulse: Vec3, at: Vec3) raises:
        sc.apply_impulse(self.ids[bone], impulse, at)

    def physics_pose(self, sc: ContactScene6[QuatBody6]) -> Pose:
        var out = Pose(len(self.ids))
        for b in range(len(self.ids)):
            ref body = sc.bset.bodies[self.ids[b].index()]
            var q = body.rotation()
            out.set(b, body.position() - q.rotate(self.offset[b]), q)
        return out^


def blend_world(anim_world: Pose, phys_world: Pose, w: Real) -> Pose:
    """Per-bone blend of two world poses, `w` = weight of the ragdoll. At
    w = 0 the result is the animation exactly (the end of a get-up)."""
    return blend(anim_world, phys_world, w)


def _local_dir(sc: ContactScene6[QuatBody6], i: Int, w: Vec3) -> Vec3:
    var p = sc.bset.bodies[i].position()
    return sc.bset.bodies[i].to_local(p + w) - sc.bset.bodies[i].to_local(p)
