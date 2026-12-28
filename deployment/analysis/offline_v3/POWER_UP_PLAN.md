# SparX V3 physical test card

**First session goal — one five-minute recording of a genuinely stationary, cold SparX, followed by one comparable warm recording.** Leave propulsion isolated. A new installation or unfamiliar recorder warrants a separate 60-second practice run first. That warm-up uses up the cold start.

## 1. Before powering up

- [ ] Use the established SparX procedure to physically isolate propulsion and verify it before desk work. A PSU or software stop alone does not establish isolation. If unsure, stop here. See [general hazardous energy guidance](https://www.osha.gov/control-hazardous-energy).
- [ ] Set the base on a stable, level surface. Mark its position and heading relative to the surface. Check that the IMU and laser are secure. Photograph the setup. Keep the laser view clear and the scene still.
- [ ] Prepare a fixed camera, scale, heading marks, clock and a run ID such as P01-cold. Record room temperature, time powered off, power source, mount, payload, surface and any disturbances. Save the original video, notes and measurement files under the same ID, outside the bag.
- [ ] In a fresh Ubuntu 24.04 WSL **live sensor terminal**, run the checks below. Do not source offline_env.bash here.

```bash
cd ~/sparx-ab/deployment/analysis/offline_v3
printf '%s %s %s\n' "$ROS_DOMAIN_ID" "$ROS_AUTOMATIC_DISCOVERY_RANGE" "$RMW_IMPLEMENTATION"
df -h ~/sparx-data
```

Expect `42 SUBNET rmw_cyclonedds_cpp` and at least 2 GiB free. If the wrapper refuses the environment, use the normal configured live sensor terminal. Do not bypass its checks. The recorder starts no services or drivers.

## 2. Establish an independent reference

**Stationary.** Restrain the base using the established safe setup. Film two separated marks on the base against fixed marks on the surface throughout the trial. Inspect for slips or vibration. If you can verify it stayed still, the expected change is zero. Record the smallest displacement and rotation you could reliably see. Leave the reference blank if you cannot bound the measurement.

**Endpoint measurements.** Mark the projection of the base_footprint origin and a forward arrow. A point on the front of the chassis swings during turns and gives a misleading translation. If the origin is inaccessible, measure the rigid offset to your visible marks and account for it at both ends. Use a long heading line and a measured grid or protractor. Measure the actual start and end orientations. Video the whole turn so you can count revolutions. Viewed from above, counterclockwise is positive. A clockwise revolution ending 2° short is −358°, even though the final direction is only 2° from the start. Project displacement along the initial forward axis and left axis in metres. Right is negative. A target painted at 2 m is not evidence the base travelled 2 m.

**Continuous reference for timing.** Use a fixed overhead camera, preferably 60–120 fps, and two distinguishable rigid points with a measured separation. Include a measured rectangle with four or more known points at marker height. Correct lens distortion and perspective, then verify the conversion using a separate known length and angle. Track the base origin and heading in each frame. Unwrap heading continuously through ±180°. Keep original frame times and flag occlusions. If you have a calibrated rotary encoder or indexed turntable with an independent time log, use it for heading and slow rotation.

**Synchronize before comparing clocks.** Capture at least two common timing events near the start and end in the video and in an independent time log on the sensor-header clock. A timecoded light in view with logged actual flash times is one option. Verify the clock relationship separately, including camera latency. A PC clock display alone has refresh and display delay. With event frame times v1,v2 and corresponding sensor-clock seconds s1,s2, convert video time v to s1 + (v−v1) × (s2−s1)/(v2−v1), then subtract first_imu_ns / 1e9. Verify with a third event and record residuals, frame interval and clock uncertainty. The recorder does not generate sync events. Its timer starts after acquisition begins. Never align the reference by choosing the offset that best fits the estimator. If timing uncertainty approaches 50 ms, use the video for settled endpoints only. Aim for independently verified uncertainty below 10 ms for a timing comparison.

**Bound measurement error.** Repeat marking and reading a fixed pose several times, check a known displacement and angle, and include scale, alignment and timing uncertainty. For example, 1 mm transverse uncertainty over a 500 mm baseline corresponds to roughly 0.11° for one angle. Both markers and both endpoint readings can contribute. If a claimed improvement is smaller than your uncertainty, report it as unresolved. At 0.02°/s the base moves only 0.1° in the first five seconds. Use an encoder or a suitably verified fixture for that test.

## 3. Record stationary trials first

Start video before power-up. Record actual power-on time and elapsed time to first sensor sample. Use the usual sensor-only startup with drive isolated. Once all streams are available, use **one** of the following commands per session. Examples assume a PSU. Use the actual supply label.

```bash
bash field.bash record --live42 psu parked 60 --note "P00 practice, drive isolated, video P00"
```

For a genuine cold run, allow the unit to return to ambient before powering up. Start the capture as soon as possible. Record the startup delay. For a paired warm run keep the same setup, use a consistent warm-up period such as 20 minutes from power-on and log the actual elapsed time. Describe this as elapsed warm-up if no sensor temperature is available.

```bash
bash field.bash record --live42 psu parked 300 --note "P01-cold, drive isolated, video P01-cold"
```

```bash
bash field.bash record --live42 psu parked 300 --note "P01-warm, drive isolated, video P01-warm"
```

- Wait for the streams-present message. The timer starts when the recorder has at least 150 IMU messages, eight scans and static TF. Allow 15 seconds for discovery. Stay still throughout. Keep video going until the recorder finishes.
- The MCAP contains only `/camera/gyro_accel/sample`, `/scan` and `/tf_static`. The session folder under `~/sparx-data/field` also contains trial.json, counts.json and, after inspection, quality.json. It contains no automatic external reference or temperature measurement.
- Keep the session path, the printed analysis command and any errors. A silence over one second stops capture. Preserve partial sessions and count failed attempts. Repeat under a fresh ID. Never edit the original bag.
- Aim for three independent cold/warm pairs P01–P03. A single pair is useful for checking the workflow. Do not call consecutive already-warm runs independent cold starts.

## 4. Later motion trials

Only proceed after the established commissioning checks have independently verified hardware stop, neutral feedback, software stop acknowledgement and loss-of-link behavior with propulsion isolated. Any uncertainty or unexpected movement ends testing. Use a clear area, an observer and the established operating procedure. No command here drives SparX. Do not deliberately disconnect a moving robot or interrupt its sensors.

For slow rotation, use a suitable externally rotated fixture with propulsion physically isolated. The current recorder accepts only parked trials on PSU. Use battery labels only when actually on battery and independently cleared for that setup. Otherwise defer these trials.

Start a separate bag and video for every attempt. Hold still for at least 15 seconds at both ends, except the deliberate moving-start fixture trial. Allow extra time if needed, up to 600 seconds per bag. Use the actual direction and speed in the notes.

| Order | Trial and duration | Action and evidence |
|---|---|---|
| 1 | battery parked, 300 s | Repeat the stationary baseline after a supply change. |
| 2 | creep, 120 s | After 15 s still, rotate slowly for 60 s, then settle. Try ±0.08°/s and ±0.02°/s where independently measurable. Record encoder position and times. |
| 3 | startup, 90 s | Fixture only. Begin verified gentle rotation before the recorder starts, continue through the first 15 s, then stop and stay still. Label actual stop time. This is the sole exception to the recorder's initial stillness prompt. Use calibration diagnostics only. |
| 4 | ccw and cw, 90 s each | One complete revolution each. Alternate direction, use two repeatable speeds and measure actual angle and centre shift. Include acceleration and deceleration for timing tests. |
| 5 | straight, 90 s | Follow a measured line, then repeat facing the opposite way in a separate bag. Measure signed forward, lateral and heading changes. |
| 6 | loop, 180 s | Follow a marked translated route, return to the start and measure residual position and heading. Repeat both directions and reserve a separate route for final evaluation. |

Aim for three repeats per condition, speed and direction. Start with one instrumented trial and check it before collecting repeats. Example capture commands for later use follow.

```bash
bash field.bash record --live42 battery parked 300 --note "B01 stationary, video B01"
bash field.bash record --live42 battery creep 120 --note "C01 fixture CCW 0.08 deg/s, encoder C01"
bash field.bash record --live42 battery startup 90 --note "S01 moving start fixture, encoder S01"
bash field.bash record --live42 battery ccw 90 --note "T01-ccw slow, video T01-ccw"
bash field.bash record --live42 battery cw 90 --note "T01-cw slow, video T01-cw"
bash field.bash record --live42 battery straight 90 --note "D01 measured line, video D01"
bash field.bash record --live42 battery loop 180 --note "L01 route A clockwise, video L01"
```

## 5. Analyze each bag offline

Use a **second WSL terminal**. Run one job at a time. Replay stays on domain 71 with LOCALHOST discovery and loopback Cyclone. Never replay on 42.

```bash
cd ~/sparx-ab/deployment/analysis/offline_v3
source offline_env.bash
printf '%s %s\n' "$ROS_DOMAIN_ID" "$ROS_AUTOMATIC_DISCOVERY_RANGE"
mkdir -p ~/sparx-data/sheets
```

Expect `71 LOCALHOST`. Paste the command printed after capture, omitting the word Next. It will look like the following example with a real session path.

```bash
bash field.bash analyze ~/sparx-data/field/SESSION-ID/bag parked
```

For a straight run only, optionally append `--distance 1.98` if 1.98 m is the actual independently measured forward distance. Preserve the trial label. Copy the **Analysis** directory printed by the script. Use it in place of FIELD-OUTPUT below.

```bash
OUT=~/sparx-data/analysis/FIELD-OUTPUT
cat "$OUT/quality.json" "$OUT/result.json"
python3 trial_sheet.py --out ~/sparx-data/sheets/P01-cold.json new "$OUT"
nano ~/sparx-data/sheets/P01-cold.json
```

Use a unique filename for every trial. Edit the generated JSON, save with Ctrl+O and Enter, then exit with Ctrl+X. Keep the generated paths, timestamps and settled windows unchanged.

- Fill thermal, surface and speed consistently. Use `unknown` for unknown conditions. Use the same pair ID, such as P01, for matched cold and warm trials or T01 for matched cw and ccw trials. Leave pair empty for unmatched runs. Avoid reusing a pair ID within one condition.
- Use motion intervals measured in seconds from the **first IMU header**. For a fully verified stationary session, use `[[0, 300, "still"]]` only if that span is covered. Substitute the actual duration_s if justified. Leave ambiguous intervals out. For a moving trial use measured intervals, for example `[[0, 17, "still"], [18, 65, "moving"], [66, 89, "still"]]`. Do not copy these illustrative times as observations.
- The two settled_windows_s entries specify where endpoint poses are averaged. Measure the same windows, or verify the base was still throughout each. Enter actual signed changes in the reference object. Example values below are invented. Omit unmeasured quantities. Leave reference as `{}` if unverified.

```json
{
  "source": "T01-cw.mp4 and marked grid, example only",
  "change_deg": -358.4,
  "uncertainty_deg": 0.4,
  "forward_m": 0.012,
  "lateral_m": -0.005,
  "uncertainty_m": 0.004
}
```

For a stationary trial use zero only for quantities independently verified unchanged, with real uncertainty. The analysis preserves uncertainty for review. It does not use it as a pass threshold.

- Leave trajectory empty for endpoint-only work. Otherwise provide an absolute WSL CSV path with header `t_s,x_m,y_m,yaw_unwrapped_deg`. Each row is the independently synchronized base pose in metres and degrees, time strictly increasing. Use continuous signed heading. Never fill missing observations with estimator output. The analyzer does not extract poses from video. An encoder alone supplies heading, not x/y. Use endpoint angle and motion labels if position is unknown.

## 6. Compare multiple runs

In the offline terminal, explicitly list only the completed sheet files to include. For a single run omit the second file. The commands create a fresh output directory every time.

```bash
cd ~/sparx-ab/deployment/analysis/offline_v3
source offline_env.bash
D=$(mktemp -d "$HOME/sparx-data/analysis/comparison-XXXXXXXX")
python3 trial_sheet.py --out "$D/manifest.json" collect \
  ~/sparx-data/sheets/P01-cold.json ~/sparx-data/sheets/P01-warm.json
python3 cohort.py "$D/manifest.json" "$D/results"
echo "$D/results"
cat "$D/results/summary.json"
less "$D/results/sessions.json"
```

Press q to exit less. Review sessions.json even if the command succeeded. An excluded session has a reason. Empty groups mean no eligible endpoint comparisons. Missing references, warnings and the deliberate moving-start trial can all limit ranking. Repeat with a fresh D after fixes. Preserve failed runs separately.

## 7. Decide what the results mean

- **Acquisition** — Require quality pass, at least 30 s, IMU ≥175 Hz, scans ≥8 Hz, overlap ≥95%, gaps ≤50 ms IMU and ≤250 ms laser, monotonic headers, stable frames and valid mounts. A pass can still contain gyro fallback above 25 ms.
- **Stationary** — Check time to lock, bias age, parked drift in degrees per minute and maximum excursion. Compare cold with warm. A lock while moving or an update contaminated by creep is a warning even if the final heading looks good. Unknown motion is not verified rest.
- **Turns and translation** — Look at signed measured errors, absolute median and worst case. Compare both directions. Positive paired values mean larger absolute error for the warm or clockwise member. Check fallback during movement before interpreting a result.
- **Timing** — Compare header_lock with mid_lock and header_strict with mid_strict. For synchronized trajectories compare each estimate at its corresponding time and inspect common support. Check anchored and one-second relative errors, especially during changes in speed. Look for agreement across repeated runs beyond measurement uncertainty.
- **Mapping** — Lower forward error means better prediction of withheld laser scans. It cannot establish physical accuracy. See [FIELD.md](FIELD.md) for optional isolated SLAM replay after validating a route.
- **Decision** — Keep settings unchanged if results disagree across conditions, reference resolution is inadequate or calibration absorbs actual motion. No deployment threshold has been established.

Keep the raw session, video, timing log, independent measurements, edited trial sheet, analysis folder and comparison folder together by run ID. The [offline results](BUFFER_RESULTS.md) and [technical runbook](BUFFER_RUNBOOK.md) describe the comparison methods.
