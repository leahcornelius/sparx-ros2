# SparX V3 offline timing and calibration checkpoint

**Keep the live estimator unchanged.** Carry header time and scan midpoint into independently timed trials. Keep fixed calibration for verified stationary starts and robust lock-once as the automatic comparison. Keep bounded adaptation and the tighter motion gate experimental. See the [runbook](BUFFER_RUNBOOK.md), [audit](evidence/buffer/audit.json) and [injections](evidence/buffer/injected.json).

## Measured from existing recordings

Under a matched calibration schedule, scan midpoint integration reduced RMS disagreement with RF2O on common moving intervals. The strict policy supplied the same bias history for each pair in this control. Signed angles use continuous yaw.

| Recording | Moving intervals | Header RMS ° | Midpoint RMS ° | Largest midpoint offset ms |
|---|---:|---:|---:|---:|
| Bench 135332 | 171 | 0.426 | 0.109 | 51.12 |
| Unlabelled 130525 | 119 | 0.456 | 0.146 | 51.00 |
| Parked 101259 | 0 | — | — | 50.32 |

The full pipeline also moved calibration queries to midpoint time. On the bench, strict adaptation gave 1.920° header vs 1.921° midpoint mean absolute deviation from four nominal quarter turns. Signed midpoint errors were −2.401°, +1.613°, −2.710° and +0.960°. Floor marks do not establish actual angle or clock accuracy.

| Full pipeline | Bench turn MAE ° | Bench late shift ° | Parked settled drift °/min | First unlabelled lock s |
|---|---:|---:|---:|---:|
| Header fixed | 1.909 | +0.075 | +0.108 | 5.09 |
| Header lock once | 1.909 | +0.066 | +0.032 | 5.09 |
| Header adaptive | 1.920 | +0.028 | +0.033 | 5.09 |
| Header strict adaptive | 1.920 | +0.037 | +0.025 | 9.69 |
| Midpoint fixed | 1.909 | +0.075 | +0.260 | 5.04 |
| Midpoint lock once | 1.910 | +0.022 | +0.193 | 5.04 |
| Midpoint adaptive | 1.922 | +0.023 | +0.184 | 5.04 |
| Midpoint strict adaptive | 1.921 | +0.039 | +0.185 | 9.74 |

Bench shift uses the 96–108 and 155–165 s windows. Parked drift uses the FIELD.md settled windows. Midpoint strict final bias ages were 3.60 s bench, 6.80 s parked and 4.89 s unlabelled. The parked run needed three RF fallback intervals around 18.4 s under both time choices. Moving the query changed which RF increments filled the gaps. Receipt-time simulation discarded zero needed IMU samples on these three bags with either zero or 20 ms extra allowance after scan receipt.

## Five withheld scan selections

Each selection removes one residue class of zero-based scan indices modulo five before fitting RF2O, calibrating and constructing the map. Held-out comparisons use the same observations for each method within a selection. The five results reuse the same route. Lower mean forward prediction error is better.

| Recording | RF2O | Header strict | Midpoint strict | Selections favoring midpoint |
|---|---:|---:|---:|---:|
| Bench | 0.10219 | 0.07823 | 0.08269 | 0/5 |
| Parked | 0.01969 | 0.01107 | 0.01181 | 1/5 |
| Unlabelled | 0.25701 | 0.16634 | 0.15029 | 5/5 |

The same bench and unlabelled directions held for fixed, lock-once and standard adaptive policies in every selection. Timing alone cannot explain which route will benefit. The original withheld selection was reproduced for all nine tracks in the sweep.

## Isolated SLAM and ROS transport

With the same precise distance and heading configuration at 8× speed, all four scored bench replays transformed 1,695 scans. Header strict produced 46 SLAM poses and 0.782 occupied IoU against the earlier matched RF2O map. Midpoint strict gave 43 and 0.586. Midpoint lock-once gave 43 and 0.632. The repeated midpoint strict map had 1.000 occupied IoU and zero symmetric occupied distance against its first run. Map agreement assesses similarity and repeatability. An earlier lock-once attempt stopped on detecting the local RF2O injection process. Its partial output is excluded.

Three single-process Jazzy replays used domain 71, LOCALHOST and loopback Cyclone. Sensor payloads matched for 51,237 IMU, 2,547 laser and six static TF messages. All 2,543 published PoseStamped samples retained their original timestamps and matched batch poses to within 1e-9 m and rad. Receipt watchdogs observed stalls and resumptions even when headers remained continuous. Rehearsals used cached RF2O, local publishers and recorded mounts. Actual sensor QoS, latency and online RF2O processing remain unverified.

## Recorded and injected losses

The real 135046 capture contains a 194.7 ms scan outside the duration guard. Header-only diagnostics detected a 541 ms IMU gap and 600 ms scan gap and invalidated the last 23 poses. The 4.47 s trial did not lock. The missing-mount trial remains excluded.

On 135332, deleting IMU samples between 65 and 70 s left −2.70° header and −1.09° midpoint relative to each intact strict trace. Both used 51 RF intervals. Midpoint gyro use resumed at scan header 70.079 s. A simulated 320 ms delivery delay with a 20 ms grace period discarded 1,007 affected samples and gave the same residual. Across ten 10 ms shifts of the deletion window, median absolute residuals were 2.70° and 1.15°. Splitting incomplete intervals in proportion to missing gyro time changed those medians to 2.86° and 1.13°. The uniform RF rotation assumption remains unverified and the split rule stays outside the node.

Removing laser scans over the same five seconds and rerunning RF2O preserved gyro heading but shifted the final position by about 0.12 m relative to intact replay. No pose was scored inside the gap. Simultaneous loss suppressed all 994 poses from the first unobservable interval onward. Resuming messages cannot restore an unknown global heading.

## Synthetic truth only

Twenty seeds per case used a 200 Hz IMU, 10 Hz RF, 0.0082 rad/s initial bias, 0.00035 rad/s gyro noise, 0.025° RF yaw noise and constant RF drift uniform within ±0.04°/s. These are illustrative distributions.

* Over seven seconds, the 0.03°/s slope gate reduced false locks from 25/40 to 0/40 at ±0.08°/s and from 20/20 to 10/20 at +0.02°/s. It missed 3/20 stationary starts versus zero with the original gate.
* After an initially still period, 0.03°/s creep contaminated 100 standard adaptive updates and 44 strict updates across 20 trials. Mean absolute endpoint errors were 0.100° lock-once, 0.158° adaptive and 0.274° strict adaptive.
* During a simulated bias ramp of 0.0005 rad/s over 32 s, adaptation reduced mean absolute error from 0.422° lock-once to 0.269°. A 1% gyro scale error during 90° of motion left roughly 0.94° with all methods. The ramp is a thermal hypothesis without temperature measurements.
* A 3°/s moving start lasting nine seconds caused all 20 fixed calibrations to learn motion. Standard automatic locking avoided all false locks and locked after settling. This does not resolve motion below the noise floor.

## What still needs independent evidence

The midpoint fit may reflect the laser's effective measurement time, scan distortion, RF2O filtering or a combination. The recordings cannot distinguish them. Independent clocked heading, known stillness and signed slow starts, cold and warm replicates, actual motion through sensor loss and surveyed translations or loops are required to evaluate accuracy. No mounting correction, clock adjustment, deployment or motion decision follows from this work.

The parked analysis rehearsal produced no absolute reference rankings. A separate invented zero-motion reference exercised trajectory and endpoint handling. Synthetic tests also checked cold/warm and directional pairing, unwrapped turns, reference gaps, out-of-order delivery and causality. See the runbook for the manifest and exclusions.
