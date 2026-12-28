# Automatic Gemini bias calibration

The offline estimator in [bias.py](bias.py) estimates the mounted gyro's vertical offset in rad/s. It checks for rest before locking and holds the last accepted estimate through movement. **Slow rotation can be mistaken for bias.** A known stationary startup and an independent reference remain important. All thresholds below are provisional for these recordings.

## Inputs and behavior

Rotate both vectors into `base_footprint` with the recorded static transform. Leave gravity in the accelerometer signal. Use strictly increasing header timestamps in seconds on a shared epoch, preferably relative to the first IMU stamp. RF2O positions must describe the base in metres, with continuous unwrapped yaw in radians. The module uses only NumPy and has no ROS graph or file operations.

```python
import numpy as np
from bias import calibrate

out = calibrate(t, gyro, accel, lidar_t, lidar_pose)
bias = out["bias"]                 # one value per IMU sample
corrected_z = gyro[:, 2] - bias    # NaN until lock
rest = out["stationary"]           # current qualification for calibration
events = out["events"]             # t, type, reasons and accepted-window diagnostics
```

Each decision uses only timestamps through the current IMU sample, including RF2O stamps at or before that sample. This is causality in recorded header time. Sensor delivery latency, scan duration and out-of-order arrivals require separate checks before any live implementation. There is no backward fill. With missing lidar, pass empty arrays of shape (0,) and (0, 3). A missing transform must block evaluation.

* Before lock, defer gyro integration or use an explicitly reported fallback such as RF2O. During dropouts, the estimate holds and `stationary` goes false after the corresponding veto. Do not integrate a held measurement across a gyro gap. A held bias can become stale. The last lock or update time in `events` makes its age observable.
* Check a trailing 5 s interval on fresh RF2O samples. Require ≥600 IMU and ≥37 lidar observations, with ≤25 ms IMU and ≤225 ms lidar gaps, including coverage at the ends. This allows a withheld scan in each group of five at 10 Hz. The first qualifying window supplies the initial estimate.
* Reject if the diagonal of the RF2O x/y bounding box exceeds 10 mm, yaw spans over 0.60°, or absolute fitted yaw slope exceeds 0.09°/s. These gates assume the laser has useful geometry. An uninformative scene or a frozen RF2O solution can hide motion.
* An IMU gap or a severe motion sample vetoes the next 5 s. Immediate checks include gyro magnitude above 0.035 rad/s, corrected vertical rate above 0.004 rad/s in magnitude once locked, gravity magnitude error above 0.35 m/s² or vertical acceleration below 9 m/s². Window checks reject frozen IMU signals, excess vibration, large mean rate and tilt. The numerical limits are in `_candidate`. These gates favor abstaining on rough surfaces and slopes.
* Clip gyro-z values to the median ± max(4 × 1.4826 × MAD, 0.001 rad/s). Take the median of five one-second means. Reject a block-mean spread above 0.00075 rad/s. After lock, reject innovations over 0.0006 rad/s. At least 5 s apart, move 35% toward a qualified estimate, limited to 0.00008 rad/s per update. A persistent larger step needs review and a new initialization.
* If a prior estimate from the same sensor, orientation and thermal conditions has been independently qualified, `prior_rad_s` can veto a first estimate more than 0.0006 rad/s from that prior. A stale or incorrect prior can prevent lock. It never supplies a missing estimate. The measured trials used no prior.

A calibration veto can also occur when the robot is stationary and RF2O wanders. A positive flag means these checks passed. It does not establish true zero yaw rate or authorize a heading hold.

## Measured on the local bags

Using all scans, freshly replayed RF2O and the recorded base transform gave the following results. The bag suffix is the recording start time. Accepted blocks count the lock and subsequent updates, excluding requalification without an update. The percentage is the share of IMU samples passing the current rest criteria.

| Bag suffix | First lock (s) | Initial (rad/s) | Final (rad/s) | Blocks | Qualified |
|---|---:|---:|---:|---:|---:|
| 130525 | 5.096 | 0.0082199 | 0.0080692 | 5 | 40.8% |
| 134753 | Too short | — | — | 0 | 0% |
| 135046 | 5.041 | 0.0080135 | 0.0080431 | 2 | 42.7% |
| 135300 | Base transform absent | — | — | — | — |
| 135332 | 5.036 | 0.0081564 | 0.0081835 | 23 | 53.4% |
| 101259 smoke | 5.035 | 0.0081503 | 0.0081742 | 6 | 73.6% |

For a forward check, freeze the adaptive estimate immediately before each later dwell. Compare the mean raw gyro-z in that window against both the frozen estimate and the original first-five-second mean. Average absolute residuals over windows. The units are °/min extrapolated from the short windows, assuming zero true rate. They differ from measured integrated heading changes.

| Recording | Dwell times (s) | Fixed first 5 s | Adaptive before dwell |
|---|---|---:|---:|
| 135332 | 10–16, 33–39, 53–60, 76–83, 96–108, 155–165 | 0.085 | 0.110 |
| 101259 smoke | 10–15, 20–25, 30–35 | 0.134 | 0.094 |

The adaptive approach protects against inappropriate initialization and missing data. These windows give mixed evidence for improved bias accuracy. The data informed the gates, and externally verified dwell rates are unavailable.

```python
def forward_residuals(t, gyro, bias, windows):
    fixed = gyro[t <= 5, 2].mean()
    residuals = []
    for a, b in windows:
        estimate = bias[np.searchsorted(t, a) - 1]
        z = gyro[(t >= a) & (t < b), 2].mean()
        residuals.append([z - fixed, z - estimate])
    return np.mean(np.abs(np.degrees(residuals)) * 60, axis=0)
```

## Synthetic checks and remaining uncertainty

From this directory run

```bash
python3 -B -m unittest -v test_bias
python3 -B -c 'from test_bias import slow_start_sweep as sweep; print(sweep()); print(sweep(True))'
```

Ten tests cover causality, outliers, negative bias, startup motion, translation, tilt, vibration, frozen signals, dropout, recovery, five holdout phases, timestamp and shape errors, jump rejection, optional prior and bounded drift tracking. The separate stress sweep uses 40 seeds per rate and 6 s of constant rotation. It models a 200 Hz noisy IMU with true offset 0.0082 rad/s, 10 Hz lidar with 0.025° independent yaw noise and a per-trial constant RF2O drift uniform within ±0.04°/s. The optional prior error is uniform within ±0.0002 rad/s. Those distributions are illustrative.

| True startup rate (°/s) | Blind locks / 40 | With prior / 40 |
|---:|---:|---:|
| 0 | 40 | 40 |
| 0.02 | 40 | 40 |
| 0.04 | 40 | 12 |
| 0.08 | 30 | 0 |
| 0.10 | 25 | 0 |
| 0.12 | 8 | 0 |
| 0.15 | 0 | 0 |
| 0.20 | 0 | 0 |

Every nonzero-rate lock in this sweep is a false lock. At 0.02°/s the median absolute resulting offset error across locks was about 1.20°/min in both modes. Independent zero-motion evidence is needed below sensor resolution. Validate with cold and warm repeated starts, an externally fixed base, slow continuous turns in both directions with independent angular reference, moving starts followed by stops, long stationary holds, vibration, disturbed scans and time-aligned temperatures where available. Log false locks, missed rest intervals, first-lock latency, forecast residuals and bias age. The sweep does not establish a safe operating threshold.

## Laser spin allowance, 28 December 2026

The spinning laser shakes a robot that is standing still. In Control02 this 10.009 Hz shake reached 0.175 deg/s, over the 0.172 deg/s limit, so the gyro never calibrated.

When the vibration limits are exceeded, the check now fits one sine wave at the measured laser scan rate over the 5 s window, subtracts it and applies the **same limits** to the rest. Raw vibration over three times a limit is always refused. Windows that passed before still pass.

Tests cover three laser rates, refusal of the same shake at 2, 7, 9, 11, 13, 20 and 60 Hz, refusal of a strong shake at the laser rate, and refusal while turning. In 23 saved data sets, only the two from Control02 gained calibrations, and none came from a turn. Only two recordings contain turns, so check the hand turns too.
