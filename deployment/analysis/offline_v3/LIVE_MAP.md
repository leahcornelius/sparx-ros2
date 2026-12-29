# Live fused map

One command records a drive and builds the fused map live, where Studio's Mission Control shows it. It never sends a drive command. SparX is still driven by hand from Studio.

## Run it

SparX parked and disarmed, sensors on for at least 10 minutes, Studio open. Then in PowerShell, with a new name each time:

```powershell
wsl.exe -d Ubuntu-24.04 -- bash -ic "~/sparx-ab/deployment/analysis/offline_v3/map.sh Corridor01 psu"
```

Use `battery` in place of `psu` when that is the supply. It runs for up to 10 minutes. Add a number after the supply for a shorter run.

1. "Starting. Hands off." Leave SparX completely still, so the gyro can calibrate.
2. "The map is live." Go to Studio's Mission Control, claim, arm and drive slowly.
3. When done, park, let go and disarm. Then press Enter in the PowerShell window, and keep hands off for eight seconds.

**No time limit:** put `0` after the supply, as in `map.sh Corridor01 psu 0`. It runs until you press Enter. Ctrl+C or closing the window also ends it and saves the map. See "Long sessions" below.

Do not press Start mapping in Studio. This command is the map builder, and Studio shows it as "External".

## Continue a saved map, or see if SparX can find himself

```powershell
wsl.exe -d Ubuntu-24.04 -- bash -ic "~/sparx-ab/deployment/analysis/offline_v3/map.sh Room03 psu --from last"
```

`--from` takes `last` or a map's name, such as `Room02`. Put SparX anywhere on that map and keep still. `locate.py` compares the laser view with every free spot and heading, prints where they are, then mapping carries on from there. If the view fits badly, or two places fit about equally, it stops instead of guessing. The result is a new map. The original is never changed.

## Long sessions

- **The recording is split into parts of 10 minutes.** The first folder has the usual name, later ones end in `-part02` and so on. Each part gets the usual checks while recording carries on, and one that fails does not affect the others or the map. If you finish just after a new part starts, it waits up to 33 seconds so that the part is long enough to pass.
- **The map is saved every 2 minutes**, less often if it is so large that saving takes over 4 seconds. If the tool is killed, use `--from` with the map's name to continue from its last save. The files in `node/` are then links to that save, so copy or move the whole folder.
- **Under 2 GiB free**, on this PC's Windows drive or in WSL, the recording stops and says so. The map carries on.
- If the command itself is killed, the map and recording programs notice, save and stop.
- Keep the PC awake. If Windows sleeps, the session stops with it.

`map.sh features` tells Studio what this version can do. `PROGRESS {...}` lines are for Studio too.

## What it saves

- Studio's Maps page gets the finished map by itself (`studio_maps.py`), under Home / Ground. If Studio is closed, a ZIP for its Import ZIP is beside the picture.

- Recording: `~/sparx-data/field/`, with the usual acceptance checks.
- Live map: `~/sparx-data/live-maps/`, as a picture, as numbers, as `map.pgm` with `map.yaml` for ROS navigation, and as `map.posegraph` with `map.data`, needed to continue it.
- The picture is also copied to `SparX-V3-offline/live-maps/`.

To rebuild both maps from the recording later: `source offline_env.bash`, then `python3 -B map_run.py BAG NEW_FOLDER`.

**Kept saves, for Studio:** when `node/keep` appears, the tool saves the map and also keeps that save in `node/keeps`, with `node/kept` pointing at the newest one. If Studio leaves `node/dropped`, the driving after that save was not wanted, and `--from` goes on from the kept save. Without a whole kept save it goes on from the whole map.

## How it works

- `shadow_odom.py` fuses laser and gyro. `live_map.py` publishes the result as the odom to base_footprint transform and runs slam_toolbox on it.
- **Sweeps taken while turning faster than 20 deg/s are left out of the map.** One sweep takes 0.1 s, so it smears when SparX turns. On Drive01 this moved the finished map by 5 degrees during fast spins. They still count for odometry and are still recorded.
- It refuses to start if another odometry or map source is running, or if this PC is busy.

| Drive01, error at the true parking spot | Position | Heading | Wall cells |
|---|---|---|---|
| All sweeps | 12.1 cm | 4.2 deg | 1043 |
| Smear corrected | 5.3 cm | -1.8 deg | 778 |
| **Turning sweeps left out** | **3.1 cm** | **-1.4 deg** | **647** |

One drive in one small room, and the 20 deg/s limit was chosen on that same drive. `map_spin.py` repeats the comparison.

Replaying the whole of Drive01 through the live version, in real time, ended 2.4 cm and 1.6 deg from the true parking spot. 2,367 sweeps were mapped and 568 left out. None were lost.

## Room02, first live drive, 28 December 2026

600 s, 31 m, about 5,700 degrees of turning, with collisions and track slips. Error against the start and end laser views: live map 2.1 cm and 0.2 deg, fused odometry 6.8 cm and 0.9 deg, laser-only 27.3 cm and 51.8 deg. The live run did not yet save its graph, so `keep_graph.py` rebuilt it from the recording (2.8 cm, 0.5 deg). That copy is `20261228T181100Z-Room02`, used by `--from` and by Studio.

Finding SparX, tested on recordings only: 36 of 36 views from Drive01 were placed correctly on the Room02 map, median 1.3 cm and 0.4 deg, worst 2.8 cm and 1.9 deg. Both drives were in the same room within the hour.

## Joining two maps

```bash
~/sparx-ab/deployment/analysis/offline_v3/join.sh Room02 Corridor01 NewName
```

Offline, no SparX needed. The first map is kept as it is and the second is added to a copy. Names are as in `--from`. The second must be a map from one drive, not one that was continued or joined. It joins by itself only when the maps share at least 3 m2 of floor and no other position fits half as well. Otherwise it saves a picture of the best three in `live-maps/`, and you run it again with `--pick 1`, `2` or `3`. It refuses a join that bends the added drive by more than 6 cm (median), 15 cm or 3 deg. Finished maps go to Studio.

Tested 28 December 2026: three other drives in the same room were placed without help, and five pairs cut so they hardly or never overlap were not accepted. Room02 and Corridor01 share only a doorway, so it asks. With choice 1 it matched the position found by hand within 1 cm and 0.2 deg, shifted the drive 3.1 cm (median) and 4.4 cm (worst), and SparX was found from 11 of 11 recorded views. Took 1 min 51 s. **For a map that joins without asking, overlap well: start the second drive inside the first area, with doors as they were.**

Earlier, by hand:

Tried once, 28 December 2026: Corridor01 onto Room02, saved as `RoomCorridor01`, which `--from` can continue. The corridor drive saw into the room through its open door. That overlap placed one map on the other, and three separate parts of the drive agreed within about 2 cm and 0.3 deg. The runner-up position put walls across open floor.

`join_maps.py` then replays the second drive onto the first map. With the map builder's normal search it bent the join by 20 deg, so the tool limits it. The corridor path ended up 3.7 cm (median) and at most 4.7 cm from where the overlap put it. SparX was found correctly on the joined map from 11 of 11 recorded views, 3 in the room and 8 in the corridor. Those views come from drives on the map or the same evening, so this is not an independent test.

The room door was closed when Room02 was made (owner confirmed), so `RoomCorridor01` has a wall across the doorway. **Use `RoomCorridor02`:** the room part was rebuilt with `keep_graph.py --hide`, ignoring laser hits on the closed door (5% of readings), then joined again. The doorway is clear and about 65 cm wide on the map, and SparX is still found from 11 of 11 views. Clear on the map does not mean drivable: SparX tips on that threshold.

## Leaning over and being picked up

The camera's IMU says how far SparX leans ([tilt.py](tilt.py)). Tracking always carries on. The map does not:

| What happens | What the map does |
|---|---|
| Leans over 4 degrees, such as on a door bump | Leaves those sweeps out, then checks that the next one still fits before carrying on |
| Over 12 degrees, or it no longer fits | Pauses and says `LOST`. Studio shows why and navigation stops |
| Stood still for 2.5 s where the map is finished | Finds SparX, moves the tracking there and says `PLACED`. The map is left as it was |

`map.json` counts the sweeps left out. If SparX cannot be found the map stays paused, and can still be saved.
Being lifted and put down perfectly level is not noticed. To make an old map again without its leaning sweeps:
`python3 live_map.py lab BAG NEW_FOLDER`. It takes as long as the drive did.

## Limits

- `--from` worked live at three parked spots on 28 December, 18:27 to 18:31 UTC, with 98 to 100% of the view matching. The first look read about 6 cm off at the start mark, and the settled position about 2 cm. Use the settled one. The Drive01 figures above had any constant offset removed, so they show repeatability, not true error. Furniture that moved, or a corridor that looks the same along its length, will make finding SparX harder.
- Studio's own "continue" button does not work on these maps. Use `--from`. Notes drawn on a map in Studio do not carry over to a continued copy.

- Tested on recordings on isolated domain 71, with a temporary Studio, then **live on 28 December 2026, 17:52 UTC, parked with motor power off**. Studio showed the map throughout, 480 of 481 sweeps were answered, and SparX's position moved by 0.2 cm and 0.3 deg. First driven live as Room02, 17:54 UTC.
- The first live try, 17:49 UTC, stopped at start-up: RF2O got a sweep before the laser's mounting arrived over Wi-Fi. `live_map.py` now passes the mountings on itself.
- The first rehearsal of the full command failed: RF2O answered none of 298 sweeps. Sending them in small packets (`PACKETS` in `live_map.py`) was followed by two clean rehearsals, 649 of 651 and 650 of 652 answered. Lost packets are the likely cause, not a proven one.
- Everything travels over Wi-Fi to this PC. If the link drops, the map can jump or stop.
- In a long plain corridor the laser may not see forward travel. The gyro does not help with distance.
- It publishes `/tf` and `/map` on the robot's network. Nothing drives from them.
