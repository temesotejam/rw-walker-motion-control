"""Causal forward speed of the hip from onboard attitude and passive foot angles.

Distances are mm, angles radians and times seconds. A stationary material point
on the supporting sole provides the floor reference during each camera interval.
"""
from collections import deque
from dataclasses import dataclass
import math

from roll_stride_physics import support_share


MAX_FRAME_GAP_S = .075
MAX_POSE_AGE_S = .110
WINDOW_S = .600


@dataclass(frozen=True)
class Pose:
    time: float       # Exposure time of this camera pair
    roll: float       # Right lean positive
    pitch: float      # Forward lean positive, relative to standing
    yaw_left: float
    left: float       # Forward leg swing positive on each side
    right: float
    roll_rate: float


def sole_point(side, pose, foot):
    centre, inner, outer = (-1., -46., -6.) if side == 0 else (1., 6., 46.)
    relative = pose.pitch - foot
    sr, cr = math.sin(pose.roll), math.cos(pose.roll)
    x = centre + 150. * sr / math.hypot(sr, cr * math.cos(relative))
    x = max(inner, min(outer, x))
    y = -28. if math.sin(relative) >= 0. else 27.
    z = 67.09089 - math.sqrt(150.**2 - (x-centre)**2)
    return x, y, z


def floor_vector(point, pose, foot):
    x, y, z = point
    sa, ca = math.sin(pose.pitch-foot), math.cos(pose.pitch-foot)
    return math.cos(pose.roll)*x + math.sin(pose.roll)*(sa*y+ca*z), ca*y-sa*z


def forward_increment(before, after):
    """Return hip travel, the two individual support hypotheses and right load share."""
    dt = after.time - before.time
    if not 0. < dt <= MAX_FRAME_GAP_S:
        return None
    if not all(math.isfinite(value) for pose in (before, after) for value in vars(pose).values()):
        return None
    half_yaw = .5 * math.remainder(after.yaw_left-before.yaw_left, math.tau)
    distances = []
    for side, old, new in ((0, before.left, after.left), (1, before.right, after.right)):
        # Compare the SAME material point; the lowest point itself can change
        # from the front to the back edge between exposures.
        point = sole_point(side, before, old)
        x0, y0 = floor_vector(point, before, old)
        x1, y1 = floor_vector(point, after, new)
        distances.append(math.cos(half_yaw)*(y1-y0) - math.sin(half_yaw)*(x1+x0))
    share = support_share(after.roll, after.roll_rate, before.roll_rate,
                          (after.left, after.right), after.pitch, dt)
    return (1.-share)*distances[0] + share*distances[1], distances[0], distances[1], share


class ForwardSpeed:
    def __init__(self, *, minimum_coverage=1.):
        if not 0. < minimum_coverage <= 1.:
            raise ValueError('Speed window coverage must be in (0, 1]')
        self.previous = None
        self.intervals = deque()
        self.minimum_coverage = minimum_coverage

    def observe(self, pose):
        if not math.isfinite(pose.time) or (self.previous is not None and pose.time <= self.previous.time):
            return None
        if not all(map(math.isfinite, vars(pose).values())):
            self.previous = None
            self.intervals.clear()
            return None
        increment = forward_increment(self.previous, pose) if self.previous is not None else None
        if increment is None and self.minimum_coverage == 1.:
            self.intervals.clear()
        elif increment is not None:
            self.intervals.append((self.previous.time, pose.time, increment[0]))
        self.previous = pose
        while self.intervals and self.intervals[0][1] <= pose.time-WINDOW_S:
            self.intervals.popleft()
        return increment

    def speed(self, now, width=WINDOW_S):
        """Average over observed time in the trailing window, subject to coverage and freshness."""
        if not self.intervals or not 0. < width <= WINDOW_S:
            return None
        end = self.previous.time
        if not 0. <= now-end <= MAX_POSE_AGE_S or self.intervals[-1][1] != end:
            return None
        coverage = 0.
        distance = 0.
        for a, b, dx in self.intervals:
            observed = max(0., b-max(a, end-width))
            coverage += observed
            distance += dx*observed/(b-a)
        if coverage+1.e-8 < self.minimum_coverage*width:
            return None
        # With full coverage, preserve the fixed-width definition used by the firmware.
        return distance / (width if self.minimum_coverage == 1. else coverage)
