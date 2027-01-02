"""Dimension-parametric axis-aligned bounding box.

`AABB[2]` (alias `AABB2`) is used by the quadtree and 2D collision; `AABB[3]`
(`AABB3`) by the octree and 3D collision. The overlap / containment tests
compare all lanes at once (`gt` / `lt` give a lane mask) and leave the pad lane out.
"""

from .vec import WorldType, Real, lane_min, lane_max, PadW


def _any[dim: Int](var lanes: SIMD[DType.bool, PadW[dim]]) -> Bool:
    """Whether one of the `dim` real lanes is set. A splat like `Vec3(2)` fills the pad lane, so it must not decide."""
    comptime for i in range(dim, PadW[dim]):
        lanes[i] = False
    return lanes.reduce_or()


@fieldwise_init
struct AABB[dim: Int](Copyable, ImplicitlyCopyable, Movable, Deinitable):
    var min: SIMD[WorldType, PadW[Self.dim]]
    var max: SIMD[WorldType, PadW[Self.dim]]

    @staticmethod
    def from_center(
        center: SIMD[WorldType, PadW[Self.dim]], half: SIMD[WorldType, PadW[Self.dim]]
    ) -> Self:
        return Self(center - half, center + half)

    def overlaps(self, o: Self) -> Bool:
        return not _any[Self.dim](self.min.gt(o.max) | o.min.gt(self.max))

    def contains_point(self, p: SIMD[WorldType, PadW[Self.dim]]) -> Bool:
        return not _any[Self.dim](p.lt(self.min) | p.gt(self.max))

    def contains(self, o: Self) -> Bool:
        """True if `o` is fully inside `self`."""
        return not _any[Self.dim](o.min.lt(self.min) | o.max.gt(self.max))

    def merge(self, o: Self) -> Self:
        return Self(lane_min(self.min, o.min), lane_max(self.max, o.max))

    def center(self) -> SIMD[WorldType, PadW[Self.dim]]:
        return (self.min + self.max) / 2

    def half_extents(self) -> SIMD[WorldType, PadW[Self.dim]]:
        return (self.max - self.min) / 2

    @staticmethod
    def symmetric(extent: Real) -> Self:
        """The box [-extent, +extent] over the REAL dimensions, with the pad
        lane left at exactly zero.

        Splatting a scalar into a `PadW`-sized vector fills the pad lane too,
        which breaks the lane-3-is-zero invariant. Today that is inert -- every
        such box happens to straddle zero in the pad lane, so the lane-wise
        overlap test always succeeds there, and `surface_area` indexes 0..dim-1
        explicitly. It is a trap rather than a bug: an AABB whose pad range
        excluded zero would silently fail to overlap anything, culling real
        pairs in the broadphase with nothing to show for it."""
        var lo = SIMD[WorldType, PadW[Self.dim]](0)
        var hi = SIMD[WorldType, PadW[Self.dim]](0)
        comptime for k in range(Self.dim):
            lo[k] = -extent
            hi[k] = extent
        return Self(lo, hi)

    def surface_area(self) -> Real:
        """Perimeter in 2D, surface area in 3D — the SAH cost metric for BVH."""
        var d = self.max - self.min
        comptime if Self.dim == 2:
            return 2 * (d[0] + d[1])
        else:
            return 2 * (d[0] * d[1] + d[1] * d[2] + d[0] * d[2])


comptime AABB2 = AABB[2]
comptime AABB3 = AABB[3]
