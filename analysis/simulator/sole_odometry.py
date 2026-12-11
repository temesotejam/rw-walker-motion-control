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
