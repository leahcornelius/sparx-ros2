# SparX IMU fusion test plan

Written 28 December 2026, for use once the Pi 4 is running from its microSD card. Evidence is in [FUSION_RESULTS.md](FUSION_RESULTS.md). Do the steps in order and stop at the first failure. Claude runs the commands and gives the owner one physical step at a time.

| Step | What | Owner approval | Changes a Pi | Motors move |
|---|---|---|---|---|
| 0 | Card copy, first boot, camera check | Yes, in the other session | **Yes** | No |
| 1 | Health check, 45 min | Yes, to start a live recording | No | No |
| 2 | Stationary control, 2 min | Yes, each recording | No | No |
| 3 | Chair tests, 3 × 2 min | Yes, each recording | No | No |
| 4 | SparX turned by hand | Yes, each recording | No | No, but SparX moves |
| 5 | Live fused odometry in shadow | **Yes, first time we publish on the robot's network** | No | No |
| 6 | Fused odometry takes over from laser-only | **Yes, separate decision** | No | No |
| 7 | Anything driven or autonomous | **Yes, after safety commissioning** | **Yes** | **Yes** |

Before steps 1 to 4 the owner confirms, every time: propulsion physically isolated, SparX on its PSU, on a stable flat surface, tether slack and out of the way. No automatic run IDs, so use a new ID for every attempt.

## Quick way to run steps 2 to 4

`run_test.py` runs one planned test. It checks Pi 4 and this PC (read-only), records through `guide.py` with the same gates, speaks each prompt aloud so no stopwatch is needed, then prints the stall and heading reports. It refuses to record while a build, test or other ROS job is running on this PC. Tested offline only, using Control01 in place of a live recording.

Order: `Control02`, `Chair04`, `Control03`, `Chair05`, then `Hand01` to `Hand07`. For a retry add a letter, such as `Chair04b`. **The owner still approves every recording and confirms the setup each time.**

```powershell
wsl.exe -d Ubuntu-24.04 -- bash -ic "cd ~/sparx-ab/deployment/analysis/offline_v3 && python3 -B run_test.py record Control02 --ready isolated --surface floor"
```

After a still or chair run, use `still ID --source 'OWNER WORDS'` only if the owner confirms SparX was not touched. After a hand turn, enter the gaps in millimetres, front then back, and the distance between the two measuring points:

```powershell
wsl.exe -d Ubuntu-24.04 -- bash -ic "cd ~/sparx-ab/deployment/analysis/offline_v3 && python3 -B run_test.py angle Hand01 --before FRONT BACK --after FRONT BACK --spacing MM --source 'OWNER WORDS'"
```

The longer commands under each step do the same by hand. `show ID` prints the prompts without recording, silently unless `--aloud` is given.

## The recording gates used below

These come from `field.py`, `guide.py` and [FIELD.md](FIELD.md), and are not relaxed here.

- **Accepted recording:** at least 30 s, IMU at least 175 Hz, laser at least 8 Hz, overlap at least 95%, longest gap 50 ms for the IMU and 250 ms for the laser, no silence over 1 s.
- **Fair to compare:** no warnings in `result.json`, gyro calibrated within 9 s, no laser sweep over 120 ms.
- **There is no project limit for heading error.** Today's figures are given as "expect", which is not a pass mark. The owner needs to set one before step 6.

## Step 0. Handover from the other session

Needed before step 1: the card copy verified, the Pi 4 started from the card with the old stick unplugged, camera, laser and health services running, and the in-memory camera log setting still in place.

A cold start is only available once. If the owner wants a cold recording, make it the first one after power-up, before step 1, using the step 2 command with `P02-cold cold` in place of `Control02 control`. It takes 5 minutes.

## Step 1. Health check

**Owner:** leave SparX alone and keep the area in front of it still for 45 minutes.

```powershell
wsl.exe -d Ubuntu-24.04 -- bash -ic "cd ~/sparx-ab/deployment/analysis/offline_v3 && python3 -B soak.py --live42 --ready isolated --minutes 45 --note 'After move to microSD'"
```

**Pass:** the printed report has an empty `stalls` list, and one IMU and one laser publisher throughout. It lists gaps over 100 ms for the IMU and 250 ms for the laser.

**Fail:** any stall. Send the session to the stall investigation and do not start step 2.

Why 45 minutes: before the log fix there were 7 camera stalls in an hour. At that rate a clean 10 minutes would happen by luck about 3 times in 10, and a clean 45 minutes about once in 200.

## Step 2. Stationary control

**Owner:** nobody moves near SparX for 2 minutes. Afterwards, say whether SparX, its tether or its surface was touched, and how you know.

```powershell
wsl.exe -d Ubuntu-24.04 -- bash -ic "cd ~/sparx-ab/deployment/analysis/offline_v3 && python3 -B guide.py capture Control02 control --live42 --power psu --ready isolated --surface desk --note 'Stationary control on microSD'"
```

Then, only if the owner confirms it was still, put their actual words in the source:

```powershell
wsl.exe -d Ubuntu-24.04 -- bash -c "cd ~/sparx-ab/deployment/analysis/offline_v3 && python3 -B guide.py evidence Control02 --still --source 'OWNER WORDS HERE'"
```

**Pass:** accepted recording, fair to compare, report status `ok`, nothing in `stall_report.py`. **Expect:** fused heading stays within about 0.1° and laser-only wanders by about 0.5 to 1°.

## Step 3. Chair tests

Run these in this order so chair and control runs alternate and the chair starts moving at different times. SparX itself never moves.

| Run | Owner, by stopwatch from Claude's "go" |
|---|---|
| Chair04 | Still 0–35 s, swivel 35–55 s, roll 55–75 s, still to 90 s |
| Control03 | Still throughout. Use the step 2 command with this ID |
| Chair05 | Still 0–15 s, swivel 15–35 s, roll 35–55 s, still to 90 s |

```powershell
wsl.exe -d Ubuntu-24.04 -- bash -ic "cd ~/sparx-ab/deployment/analysis/offline_v3 && python3 -B guide.py capture Chair04 chair --live42 --power psu --ready isolated --surface desk --note 'Stationary base, chair still 0-35 swivel 35-55 roll 55-75'"
```

After each run, replace `SESSION` with the folder name the recorder printed:

```powershell
wsl.exe -d Ubuntu-24.04 -- bash -c "cd ~/sparx-ab/deployment/analysis/offline_v3 && python3 -B stall_report.py ~/sparx-data/field/SESSION"
```

```powershell
wsl.exe -d Ubuntu-24.04 -- bash -c "cd ~/sparx-ab/deployment/analysis/offline_v3 && source offline_env.bash && python3 -B compare_sessions.py compare ~/sparx-data/analysis/fusion-SESSION ~/sparx-data/field/SESSION/bag"
```

**Pass:** same as step 2 for all three, and the owner confirms SparX and its tether were not touched. **Expect:** fused heading within about 0.1°, laser-only up to about 1.5°.

**What this settles:** whether fusion holds heading while people move nearby. It says nothing about SparX turning.

## Step 4. SparX turned by hand

This is the most useful missing evidence. Every recording that contains real turns is from 20 December and has only floor marks as a reference, so we cannot yet say fused heading is *correct*, only that it is steadier.

The recorder now has two hand-turn steps, `hand` (60 s) and `hand-slow` (120 s). Both work on PSU or battery and always require isolated propulsion. They are never labelled as driven turns, which still need battery power and completed safety commissioning. Tested offline only: 67 tests, and a full analysis of recording 130525. **The owner still approves each live recording.**

**Setup:** two tape lines meeting at a right angle. Along the inside edges, mark 30 cm from the corner on the first and 40 cm on the second, and make the marks exactly 50 cm apart. The owner has done this and it reads 50 cm. SparX sits inside the L with the left side along the first strip and the front pointing away from the corner. After a left turn the same left side runs along the second strip, front towards the corner. A right turn is the reverse. Motor feed isolated, tether slack on both sides of the turn.

**Owner, by stopwatch from Claude's "go":**

| Time | `hand` | `hand-slow` |
|---|---|---|
| Before | Line one straight side of SparX up with the first tape line | Same |
| 0–15 s | Hands off | Hands off |
| From 15 s | Turn smoothly to the second line | Turn slowly to the second line |
| By 35 s / 95 s | Finish, line up, let go | Finish, line up, let go |
| To the end | Hands off | Hands off |
| After | Leave SparX in place and measure | Same |

**No measuring.** Put a straight, heavy object along each strip and push SparX flat against it before and after each turn. The turn is then 90 degrees, with about 0.46 degrees uncertainty. The earlier method of measuring gaps to the tape failed in Hand01, so do not use it. Enter it with `run_test.py angle ID --before 0 0 --after 0 0 --spacing 185 --reading 0.5`.

```powershell
wsl.exe -d Ubuntu-24.04 -- bash -ic "cd ~/sparx-ab/deployment/analysis/offline_v3 && python3 -B guide.py capture Hand01 hand --live42 --power psu --ready isolated --surface floor --note 'Hand turn left 90, tape corner'"
```

Then enter the measured angle. **Left is positive, right is negative.** Fill in the real angle, its uncertainty and the owner's words:

```powershell
wsl.exe -d Ubuntu-24.04 -- bash -c "cd ~/sparx-ab/deployment/analysis/offline_v3 && python3 -B guide.py evidence Hand01 --angle ANGLE --angle-unc UNCERTAINTY --source 'OWNER WORDS HERE'"
```

**Done 28 December 2026:** Hand01b and Hand03 left, Hand02 and Hand04 right, Hand07 slow left. Average error 0.65 degrees fused and 1.47 laser-only. Fused read high every time, so recheck the 500 mm diagonal. Results are in [the note](../agent-notes/v3-imu-stall.md).

**Pass:** accepted recording, no warnings, no gyro fallback during a turn, and the measured angle entered with its uncertainty. The heading limit is for the owner to set. A reference good to about 0.5° is needed to tell the methods apart.

## Step 5. Live fused odometry in shadow

"Shadow" means it runs beside the real system and nothing uses its output. It runs on this PC in WSL, so it needs **no Pi change**. The node, `shadow_odom.py`, is built and has only been tested offline, on the isolated network. See [SHADOW_ODOMETRY.md](SHADOW_ODOMETRY.md) for how it behaves.

**Owner approval, each time.** This is the first tool here that publishes on the robot's network, not just listens. It publishes only under `/sparx/fusion/`. The command needs the owner's own words and saves them with the run.

**Owner:** as step 2, SparX still and nobody near it, then a chair run in the step 3 pattern.

Before starting, no other laser odometry or mapping should be running for this first test. Start the shadow, then the recording in a second window.

```powershell
wsl.exe -d Ubuntu-24.04 -- bash -ic "cd ~/sparx-ab/deployment/analysis/offline_v3 && python3 -B shadow_odom.py --live42 --ready isolated --minutes 47 --owner-approved 'OWNER WORDS HERE'"
```

```powershell
wsl.exe -d Ubuntu-24.04 -- bash -ic "cd ~/sparx-ab/deployment/analysis/offline_v3 && python3 -B soak.py --live42 --ready isolated --minutes 45 --note 'Beside shadow odometry'"
```

For the chair run, use `--minutes 5` for the shadow and the step 3 chair command with a new ID. Then replay that recording with the step 3 `compare_sessions.py` command and compare the two:

```powershell
wsl.exe -d Ubuntu-24.04 -- bash -c "cd ~/sparx-ab/deployment/analysis/offline_v3 && source offline_env.bash && python3 -B shadow_lab.py compare ~/sparx-data/shadow/SHADOW ~/sparx-data/analysis/fusion-SESSION/SESSION"
```

**Pass:** the shadow runs to the end with no error, no restarts, and nothing published outside `/sparx/fusion/`. IMU and laser arrive without stalls, as in step 1. Send any difference from the offline replay to the owner with the figures. There is no agreed limit for it yet.

**Fail:** `RF2O:` in the error means the laser's mounting data was missing. Stop, do not just try again. `Another fusion node is running` means what it says.

## Step 6. Fused odometry takes over

Only after steps 1 to 5 pass and the owner sets a heading limit. Swap in a throwaway mapping session: RF2O keeps `publish_tf:=false`, and the fused node alone owns `/odom` and `odom → base_footprint`. Check for exactly one owner of each transform and that the map builds. To go back, stop the trial and start the original mapper.

## Step 7. Before any navigation test

All of these need the owner. Details and order are in the gap list below.

- Safety commissioning passed and recorded: hardware stop, neutral feedback, software stop, and stopping when the link is lost.
- Pi 3 undervoltage explained and fixed.
- A tested, guarded path for navigation speed commands.
- Driven turns, straight lines and loops recorded by hand control first, against measurements.
- An explicit go-ahead from the owner for that specific test.

## First driven mapping run, owner's exception

On 28 December 2026 the owner chose to drive after a [short list of checks](../SPARX_GUARD_INSTALL_PROMPT.md) instead of the full commissioning. This covers one slow, supervised mapping drive by hand control, with a second person at the E-stop. It does not cover navigation or any other driven step.

- **Not completed:** guard checks 1 to 6 passed. At about 16:50 UTC the owner chose to drive before check 8 (signal loss at the motor driver) and the powered E-stop test, and to run them tonight. Nothing tested so far shows the tracks stop if the motor driver loses its signal. Repeat this to the owner before the drive.
- **Record:** `run_test.py record Drive01 --ready limited --surface floor`, 300 s. It is saved as `limited`, never as commissioned. It only listens and never sends a drive command.
- **Route:** start on a floor mark and sit still. Claim and arm in Studio from 15 s, drive a slow loop from 45 s, and be back on the same mark by 265 s. Sit still to the end. Clicking away from Studio's browser releases control, so nobody touches the PC during the drive. The controller stays on its cable: batteries and range are untested.
- **Speed:** the guard's 20% throttle cap was removed at 16:51 UTC at the owner's request, so only Studio's speed cap limits the drive. Set it to 20% and check it before arming. It also slows steering. D-pad up raises it 5% a press, up to 100%. B restores the profile's default, not 20%.
- **Before recording:** SparX on battery with the tether off, Pi 4 on for at least 10 minutes, Pi 3 lead secured, and no new Pi 3 low-voltage dips.
- **Maps:** `source offline_env.bash`, then `python3 -B map_run.py BAG NEW_FOLDER`. It builds a laser-only and a fused map from the same recording, one after the other, and `maps.png` shows both. The gap between start and end is the only outside check, so the return to the mark matters.
- **Later runs:** use the [live fused map](LIVE_MAP.md), which records and maps with one command.
- **Rehearsed offline** on the 20 December recording 135332 (77 s) and on Hand03. Neither includes real travel, so mapping a driven route is untested.

# Gaps before a first navigation test, most important first

1. **Driving safely is not signed off.** Hardware stop, software stop and link-loss behaviour still need supervised checks. The guard, limits and firmware changes are in open pull requests that had not been reviewed or installed when their notes were written. Pi 3 logged 66 undervoltage events today, cause unknown.
2. **Navigation cannot drive SparX.** The motor guard only accepts Studio's commands. The adapter that would pass on navigation commands, and the rule for who is in charge, are not built.
3. **No proof that distance is right when SparX moves, or heading when the motors drive it.** Hand turns of 90 degrees were within 1.1 degrees with fusion. Fusion only improves heading. Distance still comes from the laser alone, because the drive reports commanded signals, not track movement.
4. **Fused odometry has not run on the robot.** The shadow node works against recordings on this PC. It has never seen live sensors (step 5).
5. **The sensor stream is not yet proven on the new card.** One clean 43 minutes on the old stick is good evidence, not final.
6. **Nav2 is not installed or set up.** Only its map server, messages and helper packages are on this PC. There is no navigation configuration, robot footprint or obstacle setup.
7. **Track grip under load has not been measured.** The owner says the slipping right track was fixed. No agent has seen it driven on the floor since.
8. **Everything depends on Wi-Fi and this PC.** Odometry runs here, so a dropped link leaves navigation blind. Decide whether it should move onto the robot, and what SparX does when position is lost.
9. **No map tested with fused odometry on the robot.** Only offline replays, and one old bedroom map.
