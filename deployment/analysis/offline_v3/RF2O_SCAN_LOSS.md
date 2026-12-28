# Scans lost by the normal laser odometry

**The normal laser odometry lost scans, for two separate reasons. Both are fixed and tested offline, not yet on SparX.** Measured on 28 December 2026.

`~/sparx_ws/scripts/start_odom.sh` was tested with its exact RF2O settings, apart from private topic names. Recorded scans were replayed at their recorded arrival times. Four copies ran at once, started at different moments because the loss depends on timing. A fifth copy checked for scans at 100 Hz instead of 10 Hz.

The figures below are from before the fix.

| Recording | Copies | Scans lost | Longest gap | Largest heading difference |
|---|---|---|---|---|
| Bench turns, 20 December, 46 s | Normal settings, 10 Hz | 29 to 41 of 462 (6 to 9%) | 0.60 s | 0.6 to 1.4° |
| | 100 Hz | 17 of 462 (4%) | 0.40 s | 0.2° |
| Control01, 28 December, 30 s, parked | Normal settings, 10 Hz | 0, 0, 6 and 14 of 299 (up to 5%) | 0.20 s | up to 0.15° |
| | 100 Hz | 0 | 0.10 s | 0.01° |

"Heading difference" compares each path with the same program given every scan. It is not accuracy, because there is no measured reference.

## Why

1. **It checks too slowly.** RF2O keeps only the newest scan and looks for one 10 times a second. The laser also sends about 10 a second. When the two drift out of step, a scan is replaced before it is read. Whether this happens depends on the moment it was started. Checking at 100 Hz removed this loss completely in Control01.
2. **Scans sometimes arrive bunched.** If two arrive within a few milliseconds, the first is lost however fast it checks.

Bunched scans, meaning less than 15 ms after the one before:

| Recordings | Bunched |
|---|---|
| Eight from 28 December | 0 to 1.6% |
| Four longer ones from 20 and 21 December | 5 to 8.5% |

So with today's connection the slow checking matters more. The cause of the bunching was not investigated.

## The fix, 28 December 2026

RF2O now works out the odometry as each scan arrives, and queues up to 50 bunched scans. This covers both causes. `start_odom.sh` needs no change: RF2O still accepts its `freq` setting but no longer uses it.

Old and new versions heard the same scans at the same time:

| Recording | Old, 10 Hz, four copies | New, two copies |
|---|---|---|
| Bench turns, 46 s | 29 to 38 of 462 lost, heading up to 1.7° off | 0 lost, 0.0° off |
| Chair02, 25 s | 1 to 8 of 249 lost, up to 0.2° off | 0 lost, 0.0° off |
| Control01, 25 s | 0 to 4 of 249 lost, up to 0.04° off | 0 lost, 0.007° off |

The 0.007° comes from starting partway through the recording. Old copies that lost nothing show it too.

The fix is built into `~/sparx_ws`, so **the next normal start of laser odometry will use it**. The installed program was run on the turns recording again and lost none. The real `start_odom.sh` starts with it on the isolated network, and the shadow node still passes. It has **not been run with live sensors**.

- **Less log output:** the repeated "Waiting for laser_scans" warning is gone. If the laser stops, RF2O now goes quiet instead.
- **Not changed:** if the laser's mounting transform is missing when the first scan arrives, RF2O still logs an error and carries on with a wrong mounting.
- **Not committed:** the change is an uncommitted edit in `~/sparx_ws/src/rf2o_laser_odometry`, which is a copy of someone else's public project. A `git checkout` or fresh clone there would lose it. The [patch](evidence/rf2o-fix-20261228/rf2o-every-scan.patch) is saved.

To go back, with laser odometry stopped:

```bash
cp ~/sparx-data/analysis/v3-rf2o-fix-20261228T144033Z/old-build/rf2o_laser_odometry_node ~/sparx_ws/build/rf2o_laser_odometry/rf2o_laser_odometry_node
```

That restores the program only. Undo the source edit too before building again.

## Limits

- Offline replay only. The live `/odom` was never recorded, so past live runs can't be checked.
- Arrival times are those seen by the recorder. RF2O's own could differ slightly.

## Reproduce

Evidence in WSL: `~/sparx-data/analysis/v3-rf2o-loss-20261228T143342Z` before the fix and `v3-rf2o-fix-20261228T144033Z` for the fix. Reports are copied to [evidence/rf2o-loss-20261228](evidence/rf2o-loss-20261228) and [evidence/rf2o-fix-20261228](evidence/rf2o-fix-20261228).

This compares the installed program with the old one:

```bash
cd ~/sparx-ab/deployment/analysis/offline_v3
source offline_env.bash
python3 -B rf2o_loss.py ~/sparx-data/bags/gemini-imu-20261220-130525 ~/sparx-data/analysis/NEW_FOLDER ~/sparx-data/analysis/v3-fusion-final-20261228T140357Z/gemini-imu-20261220-130525 --other ~/sparx-data/analysis/v3-rf2o-fix-20261228T144033Z/old-build/rf2o_laser_odometry_node
```
