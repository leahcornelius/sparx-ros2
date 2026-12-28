# SparX V3 physical validation

**Current decision — no battery motion tests.** Studio intermittently loses guard status and the software stop becomes unavailable. Keep drive power physically isolated for desk work. A desk supply alone does not establish isolation. Do not rely on the banner, a disabled button, or a reconnect as proof of a stop. Follow the hardware isolation procedure before handling wiring. [General guidance on unexpected energization](https://www.osha.gov/etools/lockout-tagout/hot-topics/relationship-subpart-o/hazard-unexpected-energization).

## Check the link first

In a fresh Ubuntu 24.04 WSL terminal, with the existing Studio window visible and no control claim, run

```bash
cd ~/sparx-ab/deployment/analysis/offline_v3
bash field.bash link --seconds 120
```

This reads local TCP metadata without opening a socket. The UTC CSV is under ~/sparx-data/analysis. The default Studio port is 18873. The guard connection uses 9443. The observer cannot authenticate the peer or verify arming. If other applications use port 9443, inspect the local socket list before interpreting counts.

On 21 December, a 65 s passive sample showed nine interruptions, near elapsed 5.5, 12.5, 19.5, 26.4, 33.5, 40.6, 47.4, 54.4 and 61.5 seconds. Two local Studio connections persisted. Several guard connections showed retransmissions and 400–492 ms since last receipt. A second 6 s sample lost and regained the socket. The PC used wired Ethernet. The local Studio log also contains 8 s DDS multicast send errors. Those have a different cadence and transport. No causal relationship has been established.

In the local Studio source, web/src/Drive.tsx clears status on socket close, disables Software stop without status and retries after 1 s. Its receive watchdog is 450 ms. pi_guard/transport.py has a 400 ms guard read deadline, 300 ms browser response deadline and 350 ms guard reply wait. The 50 ms challenge loop is separate from ROS. These observations support a real interruption. They do not show whether the cause is host scheduling, networking, Pi load or power. Do not extend deadlines to hide it.

1. Record the link CSV at idle and note whether the main Connected indicator also changes. Capture exact UTC times, PSU readings or current-limit indications and existing voltage warnings. Repeat with camera views closed under otherwise identical conditions.
2. Next diagnostic work needs a time-correlated check of the guard host's existing logs, network loss and power indicators. No remote diagnostics or service changes were performed. A known-good wired path can isolate the radio/network contribution if available. Change one condition at a time.
3. Before powered motion, resolve the cause and recheck idle and normal sensor load for at least five minutes each. Any unknown state, stop loss, disconnect or unexplained restart fails the proposed screen. Zero drops alone does not certify safety. Separately verify the independent hardware stop, neutral feedback, software stop acknowledgement and link-loss behavior with propulsion isolated under the established commissioning procedure. Stop on any uncertainty.

## Desk capture

Only when drive power is independently isolated and the sensor streams are already available, use a fresh WSL shell configured for live sensor reception. The recorder never launches drivers. It subscribes only to /camera/gyro_accel/sample, /scan and /tf_static with transient-local reception for static transforms. It sends no drive requests or TF. Studio review files are not ROS bags.

```bash
cd ~/sparx-ab/deployment/analysis/offline_v3
bash field.bash record --live42 psu parked 60 --note "desk baseline, cold, drive isolated"
```

The recorder requires the existing 42/SUBNET Cyclone environment. Do not source the offline environment in the live shell. If the check refuses, open a fresh WSL terminal. Allow 15 s for discovery. The timer starts when all three topics are present. Keep still throughout. The recorder prints the unique session path under ~/sparx-data/field. Retain partial sessions as diagnostics only. When complete, **run the exact analyze command printed by the recorder**. It creates a separate process on 71/LOCALHOST with loopback-only Cyclone. Never play a bag on 42. Run one analysis at a time.

Repeat parked for 300 s cold and warm, ideally three independent sessions per condition. Log start time, warm-up duration, supply, payload, sensor mount, environment and any disturbance. An interval that already warmed up during the 60 s check is not a cold start. Keep moving people out of the laser field. Repeat stationary on battery only after the power change is appropriate and isolated. Use the same location and sensor configuration.

## Later battery validation

These are proposed trials after the link and physical safety checks. No script drives SparX. Use an independent observer and a clear test area. Stop the trial on loss of status, unexpected motion, poor clearance or power warning. Do not keep driving to finish a bag.

For each trial, record a separate bag with 15 s still at each end. Keep the timer visible. Choose a duration long enough to avoid rushing. Mark the base centre and heading, use an independent overhead recording with a fixed scale and heading reference if available, and record measured endpoint offsets and reference uncertainty. Floor marks alone are nominal. Mark run numbers and reference filenames in --note. Alternate directions and retain unsuccessful attempts.

| Trial | Proposed repeats | Measurement |
|---|---|---|
| parked | 3 per thermal condition | Compare desk and battery drift and bias lock |
| ccw / cw | 3 each direction at each of two controlled speeds | Single +360° / −360° viewed from above. Record actual angle and centre displacement |
| straight | 3 per direction of travel along a measured line | Drive forward along a surveyed line, then face the opposite way for the next run. Measure along-track and lateral error |
| loop | 3 each direction | Return to a marked pose via a translated route. Include a separate held-out route, stationary walls and re-observation of the start |
| creep | 3 each direction | Independently measured slow rotation after initialization to expose false rest. Prefer an externally moved fixture with propulsion isolated |
| startup | 3 per condition | Only on a suitable fixture with propulsion isolated, begin recording during known slow rotation then settle. Record actual stop time for false-lock review |

Examples for later use

```bash
bash field.bash record --live42 battery ccw 90 --note "CCW slow 01, overhead run A"
bash field.bash record --live42 battery straight 90 --note "forward 01, measured 2 m"
bash field.bash record --live42 battery loop 180 --note "route B clockwise 01"
```

Append --distance 2.0 to the printed straight-run analysis command only when the independently measured reference distance is 2.0 m. Keep the same trial label as the capture. For moving starts ignore fixed first-five-second calibration, nominal endpoints and any lock before verified rest. Use tracks/calibration.json to compare lock and update times against video. The script does not infer reference motion from a filename.

## Acceptance and analysis

Provisional acquisition checks require at least 30 s of IMU data, ≥175 Hz IMU, ≥8 Hz scans, ≥95% scan overlap, gaps ≤50 ms IMU and ≤250 ms scans, monotonically increasing headers, consistent frames and complete base transforms. Confirm mounts physically. Inspect quality.json, warnings and fallback counts. A recording can pass the acquisition screen while having short IMU outages. Review any fallback during turns. Repeat disturbed or missing-reference trials and retain failure counts.

Each analysis stores result.json, quality.json, raw RF2O logs, seven tracks, calibration events and held_maps.json. Initial and final poses average 5–9 s and the interval from 7 to 2 s before the last pose. Parked shift per minute uses those window centres. Spin error is unwrapped and signed. Loop displacement and yaw are estimates to compare with the independently measured endpoint. Candidate tracks all reuse RF2O translation. The held-out run removes every fifth laser scan before RF2O and scores second-half withheld cells against a first-half grid. Lower balanced prediction error indicates better internal consistency.

For a later full SLAM check, define BAG as the recorded bag directory and OUT as that run's analysis directory. In a separate shell in the same script directory run

```bash
source offline_env.bash
for method in rf2o gyro auto_gyro candidate ekf; do
  python3 replay_slam.py "$BAG" "$OUT/tracks/$method.csv" "$OUT/slam-$method" --speed 5 || break
done
python3 metrics.py maps "$OUT/slam-rf2o" "$OUT/slam-auto_gyro" --output "$OUT/map-comparison.json"
```

Use only successful diagnostics with enough poses. The replay requires exact scan timestamps through the final scan. If final IMU coverage ends early, preserve the rejection and recapture. Compare wall dimensions and loop closure to measured landmarks. Map overlap with RF2O alone is not accuracy.

Compare per-run paired errors, median and worst case by direction, speed, surface and thermal state. Report false locks, lock delay and dropouts alongside heading, displacement and map results. Freeze thresholds before held-out routes. No tolerance for deployment has been established. Reject candidates that hide real slow turns, lose calibration or regress moving performance beyond measured reference uncertainty. Do not deploy from stationary performance alone.

## Offline rehearsal

```bash
bash field.bash rehearse ~/sparx-data/bags/smoke-20261221-101259
bash field.bash analyze ~/sparx-data/bags/smoke-20261221-101259 parked
```

The first command copies only the three approved topic types into a new MCAP and checks it. The second rebuilds RF2O from recorded data. These exercise file handling and analysis. Live discovery and subscription QoS still need the first bench recording.
