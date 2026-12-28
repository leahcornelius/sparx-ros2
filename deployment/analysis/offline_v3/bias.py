"""Offline, causal base-frame gyro-z calibration for SparX Gemini + RF2O.

Time is in seconds on one header clock. Measurements are in SI units.
The motion gates are experimental. See BIAS.md for their scope.
"""

import numpy as np


WINDOW = 5.0
IMU_GAP = 0.025
LIDAR_GAP = 0.225  # tolerate one omitted scan at 10 Hz
MAX_UPDATE = 8e-5  # rad/s per non-overlapping block
MAX_INNOVATION = 6e-4  # rad/s
MAX_SPIN = 3  # raw vibration may exceed its limits by this much, only if the laser's spin explains it


def _without_spin(ts, x, scans):
    """Subtract the best-fitting sine at the laser's own scan rate from each column."""
    turns = np.round((scans - scans[0]) / np.median(np.diff(scans)))
    phase = 2 * np.pi * (ts - ts[0]) / np.polyfit(turns, scans, 1)[0]
    wave = np.column_stack([np.ones(len(ts)), np.cos(phase), np.sin(phase)])
    fit = np.linalg.lstsq(wave, x, rcond=None)[0]
    return x - wave[:, 1:] @ fit[1:]


def _candidate(ts, gyro, accel, scans, pose, bias):
    """Return (veto or None, diagnostics) for a trailing window ending now."""
    if len(ts) < 600 or ts[-1] - ts[0] < WINDOW - IMU_GAP or np.diff(ts).max() > IMU_GAP:
        return "imu_coverage", {}
    if (len(scans) < 37 or scans[0] > ts[-1] - WINDOW + LIDAR_GAP
            or np.diff(scans).max() > LIDAR_GAP):
        return "lidar_coverage", {}

    # Quiet gyro alone cannot distinguish constant angular velocity from bias.
    xy_span = np.linalg.norm(np.ptp(pose[:, :2], axis=0))
    yaw = pose[:, 2]
    dt = scans - scans.mean()
    slope = dt @ (yaw - yaw.mean()) / (dt @ dt)
    info = dict(xy_span_m=float(xy_span), yaw_span_deg=float(np.degrees(np.ptp(yaw))),
                yaw_slope_deg_s=float(np.degrees(slope)))
    if xy_span > 0.010 or np.ptp(yaw) > np.radians(0.60) or abs(slope) > np.radians(0.09):
        return "lidar_motion", info

    g_std = gyro.std(axis=0)
    a_std = np.linalg.norm(accel.std(axis=0))
    if g_std[2] < 1e-6 or a_std < 1e-5:
        return "frozen_imu", info
    def shaking(g, a, scale=1):
        return g.max() > scale * 0.003 or g[2] > scale * 0.0012 or a > scale * 0.09
    if shaking(g_std, a_std):
        # The spinning laser shakes a robot that is standing still. Nothing else is excused.
        if shaking(g_std, a_std, MAX_SPIN) or shaking(
                _without_spin(ts, gyro, scans).std(axis=0),
                np.linalg.norm(_without_spin(ts, accel, scans).std(axis=0))):
            return "vibration", info
    if (np.linalg.norm(gyro.mean(axis=0)) > 0.020
            or np.linalg.norm(accel.mean(axis=0)[:2]) > 1.2):
        return "rate_or_tilt", info

    # Limit the impact of isolated glitches and give each second equal weight.
    z = gyro[:, 2]
    center = np.median(z)
    sigma = 1.4826 * np.median(np.abs(z - center))
    limit = max(4 * sigma, 0.001)
    clipped = np.clip(z, center - limit, center + limit)
    edges = np.searchsorted(ts, ts[-1] - np.arange(4, 0, -1))
    means = np.array([b.mean() for b in np.split(clipped, edges)])
    estimate = float(np.median(means))
    info.update(candidate_rad_s=estimate, robust_sigma_rad_s=float(sigma),
                block_span_rad_s=float(np.ptp(means)), n_imu=len(ts), n_lidar=len(scans))
    if np.ptp(means) > 0.00075:
        return "unstable_rate", info
    if np.isfinite(bias) and abs(estimate - bias) > MAX_INNOVATION:
        return "bias_jump", info
    return None, info


def calibrate(t, gyro, accel, lidar_t, lidar_pose, *, prior_rad_s=None):
    """Estimate bias strictly forward in time. Never fill the pre-lock prefix.

    t, lidar_t are strictly increasing vectors in seconds. gyro and accel are
    N x 3 in base_footprint (rad/s and m/s², gravity included). lidar_pose
    is M x 3 (odom x, y in m and unwrapped yaw in rad). Empty lidar is valid.
    Return per-IMU bias (rad/s), confirmed rest mask and JSON-ready events.
    A held estimate does not certify rest or authorize integration over gaps.
    Optional prior_rad_s is an independently qualified startup bias veto.
    It can reject an initial lock and is never used to fill missing estimates.
    """
    if prior_rad_s is not None:
        prior_rad_s = float(prior_rad_s)
        if not np.isfinite(prior_rad_s):
            raise ValueError("Expected a finite prior or None")
    t, gyro, accel, lidar_t, lidar_pose = (
        np.asarray(a, dtype=float) for a in (t, gyro, accel, lidar_t, lidar_pose)
    )
    if t.ndim != 1 or lidar_t.ndim != 1:
        raise ValueError("Expected timestamp vectors")
    if (gyro.shape != (len(t), 3) or accel.shape != gyro.shape
            or lidar_pose.shape != (len(lidar_t), 3)):
        raise ValueError("Expected aligned Nx3 IMU and Mx3 RF2O inputs")
    if any(not np.isfinite(x).all() for x in (t, gyro, accel, lidar_t, lidar_pose)):
        raise ValueError("Nonfinite input")
    if np.any(np.diff(t) <= 0) or np.any(np.diff(lidar_t) <= 0):
        raise ValueError("Expected strictly increasing timestamps")

    result = np.full(len(t), np.nan)
    stationary = np.zeros(len(t), dtype=bool)
    events = []
    bias = np.nan
    last_update = last_bad = -np.inf
    last_scan = -1
    reason = None
    # Immediate, sample-local motion/gap veto even between scan checks.
    unsafe = ((np.linalg.norm(gyro, axis=1) > 0.035) |
              (np.abs(np.linalg.norm(accel, axis=1) - 9.80665) > 0.35) |
              (accel[:, 2] < 9.0))
    scan_count = np.searchsorted(lidar_t, t, side="right")
    for i, (now, end) in enumerate(zip(t, scan_count)):
        details = {}
        if i and now - t[i - 1] > IMU_GAP:
            last_bad = now
        if unsafe[i] or abs(gyro[i, 2] - bias) > 0.004:
            last_bad = now
        if not end or now - lidar_t[end - 1] > LIDAR_GAP:
            veto = "lidar_stale"
        elif now - t[0] < WINDOW:
            veto = "warmup"
        elif now - last_bad <= WINDOW:
            veto = "recent_motion_or_gap"
        elif end != last_scan:
            left = now - WINDOW
            imu = slice(t.searchsorted(left), i + 1)
            lidar = slice(lidar_t.searchsorted(left), end)
            veto, details = _candidate(t[imu], gyro[imu], accel[imu], lidar_t[lidar],
                                       lidar_pose[lidar], bias)
            if veto is None and prior_rad_s is not None and not np.isfinite(bias):
                if abs(details["candidate_rad_s"] - prior_rad_s) > MAX_INNOVATION:
                    veto = "prior_disagreement"
                    details["prior_rad_s"] = prior_rad_s
            if veto is None:
                event = None
                if now - last_update >= WINDOW:
                    target = details["candidate_rad_s"]
                    if not np.isfinite(bias):
                        bias, event = target, "lock"
                    else:
                        bias += np.clip(0.35 * (target - bias), -MAX_UPDATE, MAX_UPDATE)
                        event = "update"
                    last_update = now
                elif reason is not None:
                    event = "resume"
                if event:
                    events.append(dict(type=event, t=float(now), bias_rad_s=float(bias),
                                       **details))
        else:
            veto = reason
        if veto is not None and veto != reason:
            events.append(dict(type="reject", t=float(now), reason=veto, **details))
        last_scan, reason = end, veto
        stationary[i] = veto is None
        result[i] = bias

    return dict(bias=result, stationary=stationary, events=events)

