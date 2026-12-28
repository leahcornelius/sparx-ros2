"""Offline heading candidates for timestamped planar RF2O and mounted IMU data."""
import numpy as np

from bias import calibrate, IMU_GAP


def track(pose, h):
    """Preserve RF2O SE(2) body increments. Only the accumulated heading changes."""
    if not np.all(np.isfinite(h)):
        raise ValueError("Unobservable yaw. Do not export as a complete trajectory.")
    xy = pose[:, 0] + 1j * pose[:, 1]
    delta = np.diff(xy) * np.exp(1j * (h[:-1] - pose[:-1, 2]))
    z = xy[0] + np.r_[0, delta.cumsum()]
    return np.c_[z.real, z.imag, h]


def integrated_intervals(t, z, bias, stamps):
    """Causal left-hold integration. Report unusable intervals instead of bridging."""
    if (len(t) < 2 or len(stamps) < 2 or len(z) != len(t) or len(t) != len(bias)
            or np.any(np.diff(t) <= 0) or np.any(np.diff(stamps) <= 0)
            or not all(np.isfinite(a).all() for a in (t, stamps, z))):
        raise ValueError("Invalid IMU or scan series")
    # The first usable interval must start after bias lock. Reject any piece of
    # an interval that would require extrapolating a sample beyond IMU_GAP.
    j = np.searchsorted(t, stamps, side="right") - 1
    k = np.clip(j, 0, len(t) - 1)
    age = stamps - t[k]
    gaps = np.r_[0, (np.diff(t) > IMU_GAP).cumsum()]
    valid = ((j[:-1] >= 0) & (age[1:] <= IMU_GAP) & np.isfinite(bias[k[:-1]])
             & (np.diff(gaps[k]) == 0))
    rate = np.where(np.isfinite(bias), z - bias, 0.)
    integral = np.r_[0., (np.diff(t) * rate[:-1]).cumsum()]
    inc = np.diff(integral[k] + rate[k] * age)
    return inc, valid, k


def combine(dt, lidar, gyro, valid, stationary):
    """Fuse relative increments only. Inputs have length number of intervals."""
    if np.any(dt <= 0) or not all(np.isfinite(x).all() for x in (dt, lidar, gyro)):
        raise ValueError("Invalid increments")
    # RF2O can bridge IMU loss only if scans continue at a credible cadence.
    laser_ok = dt <= 0.25
    if np.any(~valid & ~laser_ok):
        raise ValueError("Concurrent loss or no bias and no reliable RF2O interval")
    # A capped RF2O correction reduces sensitivity to one mismatched scan.
    # Only apply while motion is evident. Do not pin yaw to zero at rest.
    activity = np.clip((np.abs(gyro) / dt - np.deg2rad(.2)) / np.deg2rad(1.8), 0, 1)
    correction = 0.10 * activity * np.clip(lidar - gyro, -np.deg2rad(.5), np.deg2rad(.5))
    free = np.where(valid, gyro, lidar)
    candidate = free + np.where(valid & laser_ok, correction, 0)
    return {
        "auto_gyro": free,
        "increment": np.where(valid & laser_ok, 0.90 * gyro + 0.10 * lidar, free),
        "candidate": candidate,
        "hold": np.where(stationary & valid, 0., candidate),
    }


def estimate(u, gyro, accel, t, pose):
    """Forward-only changes, using data available by each scan's header time."""
    cal = calibrate(u, gyro, accel, t, pose)
    g, valid, k = integrated_intervals(u, gyro[:, 2], cal["bias"], t)
    stationary = cal["stationary"][k[1:]] & cal["stationary"][k[:-1]]
    change = combine(np.diff(t), np.diff(pose[:, 2]), g, valid, stationary)
    paths = {key: pose[0, 2] + np.r_[0., np.cumsum(d)] for key, d in change.items()}
    cal["valid_interval"] = valid
    cal["stationary_interval"] = stationary
    return paths, cal
