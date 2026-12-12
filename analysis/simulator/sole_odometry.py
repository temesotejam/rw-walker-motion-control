"""Estimate the floor displacement of a sole marker if its contact rolls without slip."""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Sole:
    center_x_mm: float
    center_z_mm: float
    radius_mm: float
    min_x_mm: float
    max_x_mm: float
    front_mm: float
    rear_mm: float

    @classmethod
    def from_arc(cls, arc):
        return cls(arc['center_x_mm'], arc['center_z_mm'], arc['radius_mm'],
                   arc['profile_points_mm'][0][0], arc['profile_points_mm'][-1][0],
                   *arc['y_extrema_mm'])

    def height(self, x):
        return self.center_z_mm - np.sqrt(np.maximum(0., self.radius_mm ** 2 - (x - self.center_x_mm) ** 2))

    @property
    def marker(self):
        midpoint = .5 * (self.min_x_mm + self.max_x_mm)
        return np.array([midpoint, .5 * (self.front_mm + self.rear_mm), self.height(midpoint)])

    def contact_point(self, up_vector, blend_mm=.5):
        """Lowest point on the cylindrical arc, in the sole frame, on a flat floor."""
        lateral, forward, up = np.moveaxis(up_vector, -1, 0)
        roll_norm = np.hypot(lateral, up)
        x = np.clip(self.center_x_mm - self.radius_mm * lateral / roll_norm, self.min_x_mm, self.max_x_mm)
        height_difference = (self.rear_mm - self.front_mm) * forward
        front_weight = np.clip(.5 + height_difference / (2. * blend_mm), 0., 1.)
        y = self.rear_mm + front_weight * (self.front_mm - self.rear_mm)
        contact = np.stack((x, y, self.height(x)), axis=-1)
        return contact


def foot_rotation(roll, pitch, yaw, foot):
    """CAD convention: yaw about Z, roll about Y, then pitch minus foot angle about X."""
    def rotation(angle, axis):
        angle = np.asarray(angle, dtype=float)
        result = np.broadcast_to(np.eye(3), angle.shape + (3, 3)).copy()
        a, b = (axis + 1) % 3, (axis + 2) % 3
        cosine, sine = np.cos(angle), np.sin(angle)
        result[..., a, a] = result[..., b, b] = cosine
        result[..., a, b], result[..., b, a] = -sine, sine
        return result

    return rotation(yaw, 2) @ rotation(roll, 1) @ rotation(pitch - foot, 0)


def estimate(sole, roll, pitch, yaw, foot):
    """Return pure-rolling XY increments, rotated sole marker, and contact height at each sample."""
    rotation = foot_rotation(roll, pitch, yaw, foot)
    # On each interval hold the mid-interval material contact point fixed in the world.
    midpoint = foot_rotation(*(.5 * (a[:-1] + a[1:]) for a in (roll, pitch, yaw, foot)))
    contact = sole.contact_point(midpoint[:, 2, :])
    change = rotation[1:] - rotation[:-1]
    increment = -np.einsum('nij,nj->ni', change, contact - sole.marker)[:, :2]
    marker = rotation @ sole.marker
    normals = rotation[:, 2, :]
    bottom = np.einsum('ni,ni->n', normals, sole.contact_point(normals, blend_mm=1.e-6))
    return increment, marker[:, :2], bottom


def cumulative_xy(displacements):
    """Prefix sum along the trace. Select an interval separately for each old support."""
    return np.vstack((np.zeros((1, 2)), np.cumsum(displacements, axis=0)))


def forward(vector, yaw):
    """Project the world XY vector onto CAD forward (-Y at zero heading)."""
    return vector[..., 0] * np.sin(yaw) - vector[..., 1] * np.cos(yaw)


def forward_walk_increments(soles, exposure_s, roll, pitch, yaw, roll_rate, feet, *, max_gap_s=.075):
    """Estimate hip and both sole-centre XY increments in mm during forward walking.

    Inputs are synchronized at camera exposure, in radians and seconds. Angles
    increase for right lean, forward pitch, right turn and forward foot swing.
    Feet and soles are ordered left, right. Each result uses just two exposures
    and is available only once the second image has been processed. NaNs mark
    unusable intervals. Do not interpret the selected side as a force reading.
    """
    t, roll, pitch, yaw, rate, feet = (
        np.asarray(x, dtype=float) for x in (exposure_s, roll, pitch, yaw, roll_rate, feet))
    if (len(soles) != 2 or t.ndim != 1 or feet.shape != (t.size, 2)
            or any(a.shape != t.shape for a in (roll, pitch, yaw, rate))):
        raise ValueError('Expected two soles, matching time series and an N by 2 foot array')
    if not np.isfinite(max_gap_s) or max_gap_s <= 0:
        raise ValueError('Maximum frame gap must be positive and finite')
    ok = np.isfinite(np.column_stack((t, roll, pitch, yaw, rate, feet))).all(axis=1)
    dt = np.diff(t)
    valid = ok[1:] & ok[:-1] & (dt > 0.) & (dt <= max_gap_s + 1.e-12)
    # Unwrap each interval locally so a missing frame cannot poison later poses.
    yaw = np.where(ok, yaw, 0.)
    yaw = np.unwrap(yaw)
    roll, pitch, rate = (np.where(ok, a, 0.) for a in (roll, pitch, rate))
    feet = np.where(ok[:, None], feet, 0.)
    motion = [estimate(sole, roll, pitch, yaw, leg) for sole, leg in zip(soles, feet.T)]
    relative = np.stack([np.diff(marker, axis=0) for _, marker, _ in motion], axis=1)
    hip = np.stack([shift for shift, _, _ in motion], axis=1) - relative
    # A foot swinging ahead would predict less hip advance if treated as fixed.
    # Use the larger advance in steady motion. Fade to the mean near rest to
    # avoid accumulating a positive distance from stationary camera jitter.
    mid_yaw = .5 * (yaw[1:] + yaw[:-1])
    delta = hip[:, 1] - hip[:, 0]
    speed = np.abs(.5 * (rate[1:] + rate[:-1]))
    confidence = np.clip((np.degrees(speed) - 4.) / 12., 0., 1.)
    choice = confidence * np.sign(forward(delta, mid_yaw))
    body = hip.mean(axis=1) + .5 * choice[:, None] * delta
    body[~valid] = np.nan
    return body, body[:, None, :] + relative
