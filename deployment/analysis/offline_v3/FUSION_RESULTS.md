# Laser-only against IMU fusion, replayed 28 December 2026

**The IMU helps heading and is worth taking to live shadow tests.** In all nine recordings meant to be stationary, fused heading strayed less than laser-only, typically about 0.1° against 0.4 to 1.8°. It does not help distance. Nothing here shows that heading is *correct* when SparX turns, because no recording has a measured reference.

"Fused" below is the laser's movement with heading from the gyro, whose zero error is re-estimated whenever SparX looks still (`header_adapt`). "Strayed" is the furthest heading moved from its average at 5 to 9 s.

| Recording | Still? | Laser strayed ° | Fused strayed ° | Laser end change ° | Fused end change ° |
|---|---|---:|---:|---:|---:|
| P00-warm-01, 60 s | Confirmed | 0.68 | 0.07 | +0.03 | +0.05 |
| P01-warm, 300 s, rejected | Confirmed | 1.79 | 0.13 | −0.14 | −0.01 |
| Reliable01, 60 s | Not recorded | 0.36 | 0.08 | +0.04 | +0.07 |
| Reliable02, 60 s | Not recorded | 0.77 | 0.09 | +0.64 | +0.05 |
| Chair01, 45 s, partial ¹ | Not confirmed | 1.02 | 0.07 | −0.51 | −0.06 |
| Chair02, 120 s, rejected ² | Not confirmed | 1.48 | 0.22 | +0.08 | +0.17 |
| **Control01**, 120 s | Not confirmed | 0.55 | 0.06 | −0.08 | +0.01 |
| **Chair03**, 120 s | Owner touched nothing | 1.43 | 0.10 | −0.62 | −0.09 |
| Smoke, 21 December, 39 s | Parked | 0.88 | 0.05 | −0.69 | +0.02 |

¹ Scored after restarting the fused path at 4.6 s, see below. ² Includes the real 501 ms IMU gap.

- **End change alone is misleading.** The laser wanders and sometimes comes back, so it finished closer to zero in three of the nine.
- **Some of this advantage is built in.** The method learns the gyro's zero from stillness, so it is at its best when parked. It can also mistake very slow turning for zero error. A gyro calibrated once at the start drifted more: −0.67° over the five minutes of P01-warm, against −0.14° for the laser.
- **The older EKF helps much less.** It strayed about half to nine-tenths as far as the laser, and ended Chair03 at −0.64° against −0.62° laser-only. The robot repository's `gemini-shadow.yaml` uses the same design.
- **Distance is unchanged.** Both use the laser's movement. While the chair moved, that showed false movement of 6 mm (Chair03), 11 mm (Chair02) and 14 mm (Chair01). Undisturbed runs showed 1 to 4 mm.
- **Laser view.** The scene check flags no change in Control01 and changes from 56 s in Chair03. That supports the chair timing. It cannot prove SparX itself was still.

## Recordings with turns

| Recording | Laser ° | Fused ° | What it tells us |
|---|---:|---:|---|
| Bench quarter turns, 135332, average error from floor marks | 2.00 | 1.92 | Too close to call with floor marks |
| Unlabelled turns, 130525, final heading | +21.3 | +15.7 | They disagree by 5.5° and we cannot say which is right |

The bench averages are from the 21 December analysis in [README.md](README.md). The rest was recalculated here.

## Gaps and stalls

- **Clean runs:** Control01 and Chair03 had no IMU gap over 25 ms and never needed the laser as a stand-in.
- **Real stall, Chair02:** fused heading used the laser for 0.7 s, then returned to the gyro. Replayed with the real arrival times, samples that came late count as lost. The stand-in then lasts 1.2 s and the furthest heading rises from 0.22° to 0.44°.
- **A stall leaves a permanent offset.** The laser's error during the stall is kept afterwards.

IMU stalls were also added to clean recordings every 3 s. This table shows how far the final heading moved from the same recording without a stall, as typical / worst.

| Stall | Control01, still | Chair03, still | Unlabelled turns, start-of-sweep timing | Unlabelled turns, mid-sweep timing |
|---|---:|---:|---:|---:|
| 0.5 s | 0.04 / 0.17° | 0.06 / 0.36° | 0.8 / 3.6° | 0.4 / 0.8° |
| 1 s | 0.06 / 0.22° | 0.09 / 0.54° | 1.9 / 3.5° | 0.5 / 1.3° |
| 5 s | 0.11 / 0.37° | 0.20 / 0.69° | 2.0 / 7.7° | 1.3 / 3.7° |
| 15 s | 0.20 / 0.54° | 0.30 / 0.91° | 6.8 / 7.5° | 4.5 / 5.5° |

Each turning figure comes from only five or six stalls in one recording. The bench quarter turns, with 11 to 27 stalls per length, agree: mid-sweep timing roughly halved the worst error, from 1.3 to 0.6° for 0.5 s, 1.8 to 0.8° for 1 s, 3.6 to 1.7° for 5 s and 4.0 to 2.1° for 15 s.

So stalls are a nuisance when parked and a real problem when turning. Fixing the camera stalls still matters.

## Faults a live version must handle

The shadow node now handles all three. See [SHADOW_ODOMETRY.md](SHADOW_ODOMETRY.md).

1. **A short laser gap can end the run.** The laser is the only heading source until the gyro calibrates, at about 5 s, and during any IMU stall. A laser gap over 0.25 s at those moments makes every later pose invalid. Chair01 had a 0.30 s gap at 4.3 s and lost 404 poses. The same gap once the gyro is running does no harm. This is deliberate offline, but a live node must flag it and restart.
2. **A stall during start-up delays calibration.** Three seconds lost at 3.5 s pushed it from 5 s to 11.5 s. The "fixed" method never calibrated at all, so do not use it live.
3. **Mid-sweep timing rejects sweeps over 120 ms.** Reliable01 and Reliable02 each had one of about 200 ms. A live node must skip such a sweep, not stop.

## What could not be checked

- Whether SparX was still in Control01 and Chair02, or whether it or its tether was touched.
- Heading or distance accuracy while moving.
- Behaviour on the robot. The replays here feed every laser sweep to RF2O, but the live RF2O program [lost some](RF2O_SCAN_LOSS.md) until it was fixed on 28 December. The fix is tested offline only.
- Two December recordings could not be scored: 134753 is too short and 135300 has no mounting transform. 135046 is usable for diagnostics only.

## Reproduce

Evidence: `~/sparx-data/analysis/v3-fusion-final-20261228T140357Z` in WSL, with checksums, copied to [evidence/fusion-20261228](evidence/fusion-20261228). Recording checksums were the same before and after. A first run gave identical figures. The full test suite passes, 53 tests.

```bash
cd ~/sparx-ab/deployment/analysis/offline_v3 && source offline_env.bash
python3 -B compare_sessions.py compare NEW_FOLDER ~/sparx-data/field/*/bag ~/sparx-data/bags/*
python3 -B compare_sessions.py stalls NEW_FOLDER NEW_FOLDER/stalls.json 20261228T114056Z-psu-parked --step 3 --midpoint
```
