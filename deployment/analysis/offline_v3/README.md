# SparX V3 offline sensor fusion

**Keep the live estimator unchanged.** For the next physical comparison, take the fixed calibrated gyro and the automatically calibrated gyro with RF2O translation as the two simplest candidates. Keep RF2O and the original EKF as controls. Gated incremental fusion substantially reduces stationary drift but has no consistent advantage over gyro alone here. None of the recordings provides independent heading or route ground truth.

![Stationary heading](heading.png)

The bench panel subtracts the 96–108 s mean. Shaded intervals show the averaging windows. The parked panel subtracts the first heading after 5 s. Offsets accumulated before calibration therefore appear in the full-run column below but disappear in that panel.

## Reproduction and inputs

Local Ubuntu 24.04, Jazzy, detached leahcornelius/sparx-ros2 commit b234d197c8cbadbba5255bbb7343a29c741ded28. RF2O source b38c68e46387b98845ecbfeb6660292f967a00d3, static library SHA256 9b7a21fb3baba8c0c95bb70e94f9ea6c73e3a8427f10b4902bf75fe558090d04. The pinned comparison and EKF summaries matched byte for byte. The local sparx_ab.py smoke run also matched all four saved CSVs byte for byte. The supplied Downloads script ran unmodified from a clean local checkout in demo, bench and parked modes. There is no qualifying single marked full spin.

| Bag suffix | Duration s | IMU | Scans | Use |
|---|---:|---:|---:|---|
| gemini-imu 130525 |46.25|9322|464|Unlabelled turns across ±180°. First RF pose precedes IMU. 462 retained.|
| known-angle 134753 |4.47|903|45|Too short for calibration|
| known-angle 135046 |14.82|2880|142|540.8 ms IMU and 600.0 ms laser gaps. Calibration diagnostics only.|
| known-angle 135300 |0.59|122|6|Base transform missing. Original comparison failed here. No borrowed mount.|
| known-angle 135332 |169.45|34151|1696|Four marked quarter turns and long final pause|
| smoke 101259 |38.69|7764|387|Parked. Largest IMU gap 49.61 ms.|

December 20 bags except December 21 smoke. All contain IMU, scan and static TF. Neither recorded /tf entry has messages. The old bedroom map and live launcher scripts are unrelated to these replays. No wheel reference or temperature track. See inventory.json for hashes, header timing, receipt offsets and mount quaternions. Rotations use recorded base_footprint transforms, with no physical mount verification. Header order is distinct from arrival order.

## Measured heading

| Method | Bench late shift ° | Bench span ° | Turn MAE ° | Smoke net ° | Smoke after 5 s ° |
|---|---:|---:|---:|---:|---:|
| RF2O |−1.557|1.890|1.998|−0.654|−0.767|
| Original EKF |−1.505|1.822|1.932|−0.573|−0.580|
| Gyro, fixed first five seconds |+0.075|0.085|1.909|+0.063|+0.063|
| Auto gyro |+0.032|0.067|1.920|+0.118|+0.005|
| 90% gyro + 10% RF increments |−0.127|0.165|1.927|+0.041|−0.072|
| Gated increments (candidate) |+0.032|0.067|1.972|+0.118|+0.005|
| Candidate with rest hold |+0.002|0.011|1.974|+0.111|−0.002|

Bench shift compares 96–108 and 155–165 seconds. Span covers 100–165 seconds. Turn MAE uses the original settled windows and nominal −90°, +90°, +90°, −90°. The fixed gyro reduced absolute shift by 95.2% on the bench and 90.3% on the full smoke trial (91.8% after 5 s). This is a comparison of two specific windows, not a population estimate. Net cancellation can mask excursions. Bench first-to-last pause changes remained −2.92° RF2O, −2.72° EKF, −2.34° fixed gyro and −2.24° candidate. The unlabelled turn recording ended +21.29° RF2O vs +15.62° gyro and +16.22° candidate. No winner can be inferred from that difference.

The new paths rotate each RF2O body displacement into its updated heading. They inherit translation errors. They use RF yaw before lock and during unusable gyro intervals (three after lock on smoke). Gyro integration holds only past rates over valid intervals. The candidate applies 10% of an RF-minus-gyro increment residual clipped to ±0.5°, ramping from zero weight at 0.2°/s to full at 2°/s. These are provisional choices. The hold variant forces zero during detected rest and can hide slow turns. See [automatic bias checks](BIAS.md) for calibration, prefix causality and false locks. The automatic method had mixed forward bias residuals.

## Why the original EKF follows drift

The two states are yaw and rate. Between measurements yaw advances by rate times elapsed time. Gyro updates rate and RF2O repeatedly supplies accumulated yaw as though it were an independent absolute observation. There is no RF drift or gyro bias state. Shared scan history correlates the RF errors. Each yaw innovation feeds that persistent error back into the estimate. A rate measurement alone cannot recover a lost global angle. Adding unconstrained drift and bias states would still require an independent reference or justified rest constraints.

With the original process density (π/2)², a 5 ms prediction adds 0.01234 (rad/s)² to rate variance, about 493 times the assumed measurement variance. The idealized steady rate gain is already 0.998. The 10 Hz yaw gain is 0.0206 per update, roughly a 4.81 s decay time for heading discrepancies. Gyro variance at ¼× and 4× changed smoke net from −0.572° to −0.577° and late bench shift from −1.503° to −1.510°. Raising assumed RF yaw SD to 6° and 20° changed late shift to −1.265° and −0.723°. Initialization variance also scales with SD. These are sensitivities, not calibrated covariances. This is a NumPy filter, not robot_localization.

**Timing hypothesis.** The original EKF crossed the four ±45° thresholds 21, 22, 45 and 22 ms after RF2O. Comparing RF increments with integrated gyro in moving intervals gave best query shifts +48 ms bench and +45 ms unlabelled. Using half the reported beam duration (~98 ms total) instead of zero reduced RMS disagreement per interval from 0.433° to 0.114° and 0.429° to 0.141°. End-of-scan alignment gave 0.440° and 0.476°. These are relative fits affected by scan distortion and filtering. No clock or calibration change was applied.

## Held-out checks

Every fifth scan starting at zero-based index 4 was removed **before** a new RF2O run and bias estimation. Only bracketing poses within 300 ms support interpolation. 339 bench, 77 smoke and 92 unlabelled withheld scans were usable. Occupancy scores average four 5 cm grid offsets, equally weighting hit and free-space mean squared prediction errors with Laplace smoothing. Lower is better. The forward map uses first-half retained scans and second-half withheld observations. Pose estimates still use adjacent retained scans, so this measures local consistency on the same routes.

| Forward error | RF2O | EKF | Fixed gyro | Auto gyro | 90/10 | Gated |
|---|---:|---:|---:|---:|---:|---:|
| Bench |.0980|.0939|.0769|.0742|.0733|.0800|
| Parked |.0426|.0381|.0112|.0103|.0120|.0103|
| Unlabelled |.2509|.2347|.1525|.1535|.1599|.1563|

Frozen laser comparisons also support lower stationary movement. Across five anchor choices the median of median endpoint distances went from 11.0 to 4.5 mm on the late bench pause and 10.4 to 3.0 mm on smoke for RF2O versus gated increments. Moving bench interval error against an early scan went from 34.2 to 31.1 mm. Occlusions and scene changes produce large tails. These reconstructed occupancy checks are separate from SLAM outputs.

## Synthetic and injected faults

The supplied perfect-gyro demo fed a −0.654° RF ramp. EKF net was −0.573° (−0.572° to −0.576° across rate variances). In ten generated trials per case, a 5° RF step during a turn left mean absolute endpoint errors of 0.10° gated vs 3.47° EKF. A +0.0009 rad/s bias step produced 2.16° gated vs 1.28° EKF. At 0.03°/s creep the hold lost nearly all 1.5° of late motion. See diagnostics.json for all six simulated cases and BIAS.md for slow-start failures.

Deleting IMU updates from 65–70 s on recorded data changed the gated path by up to 3.10° through 71 s and left −2.51° at the end. The EKF changed by 2.04° and recovered to its own baseline. Deleting RF updates alone changed the gated path by 0.18° at recovery. No poses were scored inside the RF gap. Concurrent loss stopped estimation. This tests missing filter inputs, without rerunning RF scan matching through a physical outage.

## Isolated SLAM

All 13 map comparisons and one additional matched-speed replay passed their checks. Domain 71, LOCALHOST, Cyclone DDS loopback only, no remote peers. The runner checks for other nodes and uses a fresh namespace, simulated clock, recorded scan and static base-to-laser TF, and one odom-to-base writer. Only its own synchronous slam_toolbox child owns map-to-odom. This differs from the live asynchronous launcher. Initial transport trials dropped large laser messages until the local Cyclone message and fragment limits were set to 1400 and 1152 bytes. Unscored trials are retained separately. Successful runs verified complete TF processing with zero drops, first pose anchoring, nonempty grids covering the final timestamp and clean exit.

With the original mapping thresholds at 5× replay, both RF2O and gated inputs transformed 1,695 bench, 386 smoke and 462 unlabelled scans. Only 3, 1 and 1 SLAM poses were published respectively. A separate offline copy enabled check_min_dist_and_heading_precisely at 8× replay. The bench yielded 45 RF2O, 46 gated, 46 fixed gyro, 46 auto gyro and 48 EKF poses. A matched 8× RF2O control with the original thresholds again yielded three poses. The gate change explains the observed increase on this recording. See control8-rf2o/diagnostics.json. A transformed scan need not become a keyframe.

Maps were aligned at the shared initial SLAM pose. Occupied intersection over union against RF2O was 0.884 for gated with original thresholds, then 0.567 gated, 0.628 fixed gyro, 0.795 auto gyro and 0.662 EKF under the second configuration. Repeat runs of RF2O and gated each yielded 1.000 overlap and 0 mm symmetric occupied-cell distance against their own first run. Similarity measures reproducibility, not physical correctness. The single-pose maps cannot distinguish odometry quality.

## Reproduce locally

The working source is in ~/sparx-ab/deployment/analysis/offline_v3. Results are in ~/sparx-data/analysis/{v3,v3-metrics,v3-slam}. The Windows copy contains the report, scripts and selected evidence. Execute from the WSL checkout so parent imports resolve. Dependencies include the installed RF2O library, ROS Jazzy MCAP and slam_toolbox, NumPy, SciPy, OpenCV, matplotlib, PyYAML and pytest. Use a fresh shell and empty domain 71. The wrapper checks the supplied script hash and creates a new result tree. Its stages were run individually and the wrapper was syntax checked.

```bash
cd ~/sparx-ab/deployment/analysis/offline_v3
bash repeat.bash "$HOME/sparx-data/analysis/repeat-$(date +%s)" "$HOME/sparx-data/analysis/v3/sparx_yaw_check.py"
```

The original local evidence uses *-grids.json for held-maps and *-held_tracks.json for withheld scans. The wrapper names those files after their subcommands. See verified/maps.json for comparisons, each SLAM directory for transforms, occupancy arrays and logs, and each bag suffix directory for raw RF2O, calibration events and trajectory CSVs. All 18 tests passed. Original source files, saved smoke data and live configuration remain untouched.

## Physical tests still needed

1. With repairs complete and the base independently verified still, record repeated cold and warm starts, long parked holds and vibration trials. Include temperature and an independent motion indicator. Score lock delay, missed rest, false locks, bias age and held-out drift per minute.
2. Verify mounting and beam timestamp convention against synchronized reference motion. Include very slow starts, deliberate stops, both signed full turns with ten-second stationary ends and repeated quarter turns with measured angles. Separate training from evaluation by session. Compare scale, sign, timing, endpoint error and recovery after gaps.
3. Record translated routes, loops and feature-poor segments with surveyed landmarks or independent poses. Compare anchored absolute and relative pose errors, loop residuals, wall straightness and thickness, occupied/free conflicts and held-out scan scores. Use identical replay speeds and mapping settings for each paired comparison. Check repeatability across sessions before choosing weights or changing a live estimator.
