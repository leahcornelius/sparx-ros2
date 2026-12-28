# Reproducing the buffered comparison

Use the WSL Ubuntu 24.04 checkout at ~/sparx-ab/deployment/analysis/offline_v3, detached at b234d197c8cbadbba5255bbb7343a29c741ded28. The implementation is untracked. Preserve both the original files and additions. The local evidence directory is ~/sparx-data/analysis/v3-buffer. The source snapshot includes the parent replay code. Installed ROS Jazzy, RF2O, the six original bags and baseline analysis/v3 and v3-slam remain external dependencies.

Use a fresh shell and an empty domain 71. Run sequentially. The helper linked to RF2O also creates a ROS node. Do not start another ROS job during SLAM. Existing files and result directories should be kept. The following commands target a fresh directory.

```bash
cd ~/sparx-ab/deployment/analysis/offline_v3
set -e
source offline_env.bash
r=$(mktemp -d "$HOME/sparx-data/analysis/buffer-XXXXXXXX")
python3 -B -m pytest -q -p no:cacheprovider
python3 paired.py "$r"
python3 timing_control.py "$r/control2"
python3 stress.py "$r"
python3 gap_control.py "$r/gap.json"
bash paired_slam.bash "$r"
python3 lab_node.py "$r/ros1" 101259
python3 lab_node.py "$r/ros2" 130525
python3 lab_node.py "$r/ros3" 135332
python3 phase_sweep.py "$r/phases"
python3 verify_buffer.py "$r"
```

The recorded run used individual stages. The successful mid_lock SLAM retry is called mid_lock-retry in this evidence. The standard runner uses mid_lock. A 194.7 ms scan in a short diagnostic bag caused the initial control run to stop. control2 contains the rerun with explicit diagnostics. The acquisition tests and reconstruction never call field.capture.

## Signal conventions

buffered.py accepts base-frame vectors in SI units and unwrapped RF2O poses. Times are relative to the first IMU header. At each retained scan, use the original time or add half of (range count minus one) times time_increment. Reject nonpositive or over 120 ms durations. Consume IMU only through the selected time, integrate using the preceding rate, apply the previously locked bias, then consider a new lock. The RF2O pose is already available when processing a scan. Its body displacement is rotated using the previous fused heading. The original scan stamp remains the row key, including for SLAM. There is no per-beam deskew.

The fixed control uses the first five seconds' mean after collection. All policies use RF yaw until lock. lock and adapt share the five-second robust bias candidate in bias.py. strict_lock and strict tighten its absolute fitted RF yaw slope limit from 0.09 to 0.03 degrees per second. The two lock-only policies freeze. The others update at intervals of at least five seconds with gain 0.35 and a maximum change of 0.00008 rad/s. No zero-rate hold is applied. The historical fixed baseline in README integrates back to the first sample. Its net changes are not interchangeable with these forward-only comparisons.

Intervals with IMU gaps over 25 ms fall back to RF increments. Over 250 ms between scan queries disables this fallback. A continuous IMU can carry heading through a short laser outage, although translation is suspect. Six seconds of IMU history are retained. Loss beyond available coverage or both inputs missing invalidates the path until independent reinitialization. No absolute angle recovery is claimed. The ROS lab stops on excess queued IMU data. On a compromised run discard the trajectory from evaluation and retain the diagnostics.

paired.py compares 10 paths and reuses the original independent withheld RF fits. timing_control.py freezes the header-time calibration events for both integrations. Moving intervals have absolute RF rate above 5 degrees per second with usable gyro for every policy. phase_sweep.py rebuilds the RF fits from scratch for five removal offsets. It uses original timestamps to match observations and brackets withheld poses within 300 ms. The balanced hit/free occupancy error uses first-half retained scans to predict second-half withheld scans. Earlier RF2O, EKF and gyro controls are in each held.json. Interpolation uses future retained poses for scoring only.

## ROS lab

lab_node.py runs three finite local roles in one process. Publishers replay three sensor streams at recorded receipt cadence within a random namespace. A raw subscriber checks serialized payloads against the originals and writes a separate MCAP with original receipt times. The static publisher starts before the subscriber. Static uses reliable transient local, sensors use volatile best effort. The lab node consumes raw IMU and scan callbacks with an exact header lookup into the local RF2O cache and a prevalidated recorded mount. It publishes only a namespaced PoseStamped estimate and keeps per-scan status in transport.json. It never sends TF, live odometry or actuator messages. The standalone SLAM harness has its own local TF graph.

The lab requests a 20 ms reorder wait after scan arrival with a 5 ms timer. Executor scheduling can add latency. There is no real-time deadline guarantee. IMU samples are sorted before consumption. Duplicate and already closed timestamps are discarded, as are regressing scan queries. Stale and resumed receipt alerts are separate from header gaps. The final drain can trigger an end-of-stream stale alert. The lab checks discovery and message handling in a local process only. It does not test remote publishers, runtime scan matching latency or actual field QoS.

## Batch physical analysis

Use completed field analysis directories as inputs. Each must contain result.json, quality.json and both sets of tracks. Create a JSON list with one entry per attempt. For example, this is a schema illustration with invented values.

```json
[
  {
    "analysis": "~/sparx-data/analysis/field-EXAMPLE",
    "thermal": "cold",
    "power": "battery",
    "surface": "floor-A",
    "speed": "slow",
    "pair": "session-A-repeat-1",
    "motion": [[0, 15, "still"], [15, 68, "moving"], [68, 88, "still"]],
    "reference": {
      "source": "overhead-example",
      "change_deg": -359.6,
      "uncertainty_deg": 0.3,
      "forward_m": 0.01,
      "lateral_m": -0.02,
      "uncertainty_m": 0.005
    },
    "trajectory": "~/sparx-data/references/example.csv"
  }
]
```

Run `python3 cohort.py manifest.json "$r/cohort"` under the same isolated environment. Allow a fresh output directory. The trial comes from field analysis. Omit optional pair, motion, reference and trajectory fields when unavailable. Times start at the first IMU header. Motion spans must be ordered and nonoverlapping. A calibration window overlapping labelled movement is flagged. Unlabelled time is unknown. Compare independently measured signed unwrapped endpoint changes and initial-body-frame offsets for the same settled windows as FIELD.md. Uncertainties remain alongside results for interpretation. No deployment threshold or significance test is inferred.

Trajectory CSV columns are t_s,x_m,y_m,yaw_unwrapped_deg. Provide independent base poses with clock synchronization and mounting already resolved. The analyzer interpolates within 250 ms reference brackets and reports support, errors relative to the first shared pose and 0.95–1.05 s relative errors under both time hypotheses. It never optimizes a clock shift, path scale or yaw alignment using the route. Missing reference intervals are excluded. A full turn stays a full turn.

sessions.json keeps failed attempts, raw metrics, fallback counts, lock labels and reference errors. summary.json reports absolute error median and worst by power, surface, speed, method, metric, trial and temperature. Pair IDs match cold to warm or ccw to cw within strata. Positive paired changes indicate larger absolute error for warm or cw. Duplicates within a pair are invalid. Unknown rest, fallback and reference uncertainty still need review. Warnings, moving starts, known contaminated auto calibration and missing or late locks prevent relevant comparisons. A missing reference creates no endpoint score. The parked rehearsal and synthetic reference exercise are kept separate.
