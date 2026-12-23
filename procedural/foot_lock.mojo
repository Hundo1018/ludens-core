"""Foot locking (ROADMAP 17.3): a foot the animation has on the ground stays where it came down.

A walk cycle's feet stand still only at the speed and heading it was made for; at any other the stance foot slides.
`FootLock` keeps one ankle: `update` takes where the animation puts it and whether the foot is in contact (from the
clip's events), and returns the target for the leg's IK. In contact that is the place it came down; afterwards the
difference to the animation dies out, so the foot does not jump. A lock lets go by itself when the animation has moved
more than `max_stretch` away (the leg could not follow), and stays off until the next contact.
"""

from std.math import isfinite
from geometry.vec import Real, Vec3, length


struct FootLock(Copyable, Movable):
    var locked: Bool
    var anchor: Vec3  # where the ankle is held, world space
    var offset: Vec3  # returned ankle minus the animation's
    var max_stretch: Real
    var release_rate: Real  # 1/s at which the offset dies out
    var spent: Bool  # this contact's lock was given up

    def __init__(out self, max_stretch: Real = 0.35, release_rate: Real = 12):
        self.locked = False
        self.anchor = Vec3(0, 0, 0, 0)
        self.offset = Vec3(0, 0, 0, 0)
        self.max_stretch = max_stretch
        self.release_rate = release_rate
        self.spent = False

    def update(mut self, ankle: Vec3, contact: Bool, dt: Real) -> Vec3:
        """The ankle to aim the leg at this frame. A position that is not finite comes back as it is and changes
        nothing."""
        if not (isfinite(ankle[0]) and isfinite(ankle[1]) and isfinite(ankle[2])):
            return ankle
        if not contact:
            self.spent = False
        if self.locked and (not contact or length(self.anchor - ankle) > self.max_stretch):
            self.locked = False
            self.spent = contact
        if contact and not self.locked and not self.spent:
            self.locked = True
            self.anchor = ankle + self.offset  # where the foot is shown, which a release may not have finished moving
        if self.locked:
            self.offset = self.anchor - ankle
            return self.anchor
        self.offset = self.offset * (1 / (1 + self.release_rate * dt))
        return ankle + self.offset

    def carry(mut self, d: Vec3):
        """The ground under the foot moved by `d` (a platform): a held foot goes with it."""
        if self.locked:
            self.anchor = self.anchor + d

    def reset(mut self):
        """Forget the foot's place (teleport)."""
        self.locked = False
        self.spent = False
        self.offset = Vec3(0, 0, 0, 0)
