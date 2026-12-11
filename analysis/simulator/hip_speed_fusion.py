"""Causally bridge short gaps in camera-based hip speed using the logged IMU."""
import numpy as np


GRAVITY_MM_S2 = 9806.65


def forward_acceleration(raw_ay_g, raw_az_g, mekf_roll_rad):
    """Horizontal CAD forward acceleration after the sensor-to-body Ry(pi) transform."""
    # In the yaw-aligned frame, the forward direction is -Y. The MEKF's
    # fore-aft lean rotates about X; its lateral lean (about Y) leaves Y unchanged.
    return -GRAVITY_MM_S2 * (np.cos(mekf_roll_rad)*raw_ay_g + np.sin(mekf_roll_rad)*raw_az_g)


def remove_slow_bias(time, acceleration, *, tau_s=.250, max_interval_s=.025):
    """Causally reject slow accelerometer offsets without interpolating gaps."""
    result = np.full(len(time), np.nan, dtype=float)
    bias = np.nan
    for i, value in enumerate(acceleration):
        if not np.isfinite(value):
            bias = np.nan
            continue
        elapsed = time[i]-time[i-1] if i else np.inf
        if not np.isfinite(bias) or not 0. < elapsed <= max_interval_s:
            bias = value
        else:
            bias += -np.expm1(-elapsed/tau_s) * (value-bias)
        result[i] = value-bias
    return result


def bridge_speed(time, measured, acceleration=None, *, max_age_s=.120,
                 max_interval_s=.025, max_correction_mm_s=30.):
    """Return the best causal speed and a mask identifying imputed values.

    Each valid measured value reanchors the estimate. With acceleration, reject
    a gap containing a stale or missing IMU sample. Without it, hold the anchor.
    """
    velocity = np.asarray(measured, dtype=float).copy()
    imputed = np.zeros(len(time), dtype=bool)
    anchor = None
    change = 0.
    for i, now in enumerate(time):
        if np.isfinite(measured[i]):
            anchor = i
            change = 0.
            continue
        if anchor is None or not 0. < now-time[anchor] <= max_age_s:
            continue
        if acceleration is not None:
            elapsed = now-time[i-1]
            if not 0. < elapsed <= max_interval_s or not np.isfinite(acceleration[i-1:i+1]).all():
                anchor = None
                continue
            change += .5*(acceleration[i-1]+acceleration[i])*elapsed
        velocity[i] = measured[anchor] + np.clip(change,-max_correction_mm_s,max_correction_mm_s)
        imputed[i] = True
    return velocity, imputed
