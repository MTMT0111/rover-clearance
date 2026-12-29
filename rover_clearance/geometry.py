"""Signed distance between two planar rectangles, in metres and radians."""

from dataclasses import dataclass
from math import cos, hypot, isfinite, sin


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float

    def __post_init__(self):
        if not all(isfinite(v) for v in (self.x, self.y, self.yaw)):
            raise ValueError('pose must contain finite numbers')


@dataclass(frozen=True)
class Size:
    length: float = 0.45
    width: float = 0.32

    def __post_init__(self):
        if not all(isfinite(v) and v > 0 for v in (self.length, self.width)):
            raise ValueError('chassis dimensions must be positive and finite')


def _point_distance(x, y, hx, hy):
    """Distance to an axis-aligned rectangle centered on the origin."""
    return hypot(max(0.0, abs(x) - hx), max(0.0, abs(y) - hy))


def signed_gap(a: Pose, b: Pose, size_a: Size = Size(), size_b: Size = Size()) -> float:
    """Euclidean distance if separated, negative minimum translation if overlapping."""
    ax, ay = size_a.length / 2, size_a.width / 2
    bx, by = size_b.length / 2, size_b.width / 2
    # B relative to A, in A's body frame. Rotate that vector into B's frame too.
    dx, dy = b.x - a.x, b.y - a.y
    ca, sa = cos(a.yaw), sin(a.yaw)
    x, y = ca * dx + sa * dy, ca * dy - sa * dx
    c, s = cos(b.yaw - a.yaw), sin(b.yaw - a.yaw)
    u, v = c * x + s * y, c * y - s * x
    # Four separating axes. Half-extents account for containment as well as partial overlap.
    separation = max(
        abs(x) - ax - abs(c) * bx - abs(s) * by,
        abs(y) - ay - abs(s) * bx - abs(c) * by,
        abs(u) - bx - abs(c) * ax - abs(s) * ay,
        abs(v) - by - abs(s) * ax - abs(c) * ay,
    )
    if separation <= 0:
        return separation

    # A projection alone underestimates diagonal clearance. For disjoint rectangles,
    # a nearest pair always exists with at least one member at a vertex.
    distance = float('inf')
    for i, j in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
        distance = min(
            distance,
            _point_distance(x + c*i*bx - s*j*by, y + s*i*bx + c*j*by, ax, ay),
            _point_distance(c*i*ax + s*j*ay - u, c*j*ay - s*i*ax - v, bx, by),
        )
    return distance
