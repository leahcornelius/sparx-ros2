# Shadow fused odometry

`shadow_odom.py` works out SparX's heading live from the laser and the gyro. "Shadow" means nothing uses its output. It has only been run offline, against recordings on this PC. It has never seen live sensors.

## What it does

- Starts its own copy of RF2O (the laser odometry program) with transforms switched off, and passes it the laser scans one at a time.
- Matches each RF2O pose to its scan by timestamp, waits up to 20 ms for the gyro data, then publishes a fused pose.
- Uses the middle of each laser sweep as the time of the pose, and the adaptive gyro bias from the offline tests.

| Topic, under `/sparx/fusion/` | Contents |
|---|---|
| `odom_shadow` | Fused pose, with uncertainty |
| `status` | Source of each heading, same timestamp as the pose |
| `scan_input`, `odom_input` | Private link to its RF2O |

It never publishes `/odom`, a transform or a velocity. Speeds are marked unknown.

## Reading the status

| Source | Meaning |
|---|---|
| `gyro` | Normal. Heading from the gyro, position from the laser |
| `laser` | Laser heading only: starting up, or gyro data missing or late |
| `restart` | Neither sensor covered an interval. The epoch number goes up, and heading from before it can't be trusted |
| `invalid` | No fused pose for over 0.5 s |

After a restart it keeps any gyro calibration it had and carries on. The offline tool stops for good at that point.

A sweep over 120 ms is skipped. If RF2O can't find the laser mounting, stops, or a second copy is running, the node stops with an error.

## Uncertainty

The figures are the worst growth seen in the parked recordings, rounded up. They are **provisional**: there is no measured moving reference, so do not use them to tune navigation. They start again from zero at each restart.

## Offline test, 28 December 2026

Each recording was replayed in real time, with its recorded arrival times, on the isolated network (domain 71). The real RF2O program ran, not saved laser poses.

| Recording | What it tests | Result |
|---|---|---|
| Chair01, first 20 s | 0.30 s laser gap before the gyro calibrates | One clean restart, then normal. The offline tool loses every pose after the gap |
| Chair02, 28 to 58 s | Real half-second gyro stall, 122 samples too late to use | Fell back to the laser, then returned to the gyro. No restart |
| Reliable02, 12 to 36 s | One laser sweep of about 200 ms | Sweep skipped, no restart |
| Bench turns 130525, all 46 s | Turning through 216° | No restart |

In all four:

- Every gyro sample sent arrived, and every scan from the node's first one on. RF2O answered every scan passed to it, except the first, which only sets it up.
- The live path equals a rerun of the offline estimator on the same data, to within rounding.
- Nothing was published on `/odom`, `/tf`, `/tf_static` or `/cmd_vel`.
- A pose came out about 14 ms after its scan arrived. The slowest took 77 ms.

**Difference from the normal offline replay.** Heading ended 0.24° away in Chair02 and 0.18° away in the turns:

- Chair02: nearly all of it builds up during the stall, because the late samples can't be used live.
- Turns: the node ignores the first 2 seconds while RF2O starts, so the gyro calibrates on slightly different data. That leaves about 0.004° per second of drift. Rerunning offline from the same start gives the same 0.18°.

Neither figure is accuracy. There is no measured reference.

## Fault found and fixed

RF2O kept only the newest scan. When two arrived within a few milliseconds of each other, it lost the first. In the first turns run it lost 14 of 443, sometimes two in a row. The node now passes scans to RF2O one at a time, and the rerun lost none.

The normal laser odometry had the same fault and a second one. RF2O itself has since been fixed. See [RF2O_SCAN_LOSS.md](RF2O_SCAN_LOSS.md). The shadow node still passes with the fixed version.

## Not tested

- Live sensors, the robot's network or Wi-Fi.
- Long runs. The longest was 46 seconds.
- Any use of the output.

## Reproduce

Evidence: `~/sparx-data/analysis/v3-shadow-20261228T142003Z` in WSL, reports copied to [evidence/shadow-20261228](evidence/shadow-20261228). The run before the fix is `v3-shadow-20261228T141533Z`. In WSL, using a new output folder each time:

```bash
cd ~/sparx-ab/deployment/analysis/offline_v3
source offline_env.bash
python3 -B -m pytest -q -p no:cacheprovider
python3 -B shadow_lab.py run ~/sparx-data/bags/gemini-imu-20261220-130525 ~/sparx-data/analysis/NEW_FOLDER
```
