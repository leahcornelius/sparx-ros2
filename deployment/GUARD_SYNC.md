# Pi 3 guard synchronization release

## Evidence and boundaries

On 21 December 2026 all four deployed Python hashes matched b234d19. The operator's journal showed at least ten out-of-sequence lines before STOP 68 completed in 131.1 ms during shutdown, then ARM 69 0 in 9.2 ms. That is evidence of queued replies. CP2102 was present during inspection. Repeated kernel undervoltage warnings spanned the restart. The filtered tail cannot exclude earlier USB resets. The Pi later went offline for wiring work. One pre-update TLS watch saw confirmed neutral with feedback restored before connectivity was lost. No hardware commands were issued by the investigator.

The original live reader accepted the first STATUS, including one left by a timed-out transaction. Each subsequent request could consume the preceding reply, even when ESP milliseconds increased. STOP and ARM 0 then consumed other transactions too. The unchanged code reproduced 600 apparently healthy polls and failed arm with disarm unconfirmed after one synthetic delayed poll. This explains persistence and why draining, reopening and resetting cleared it. The initiating delay is unknown. CPU scheduling, per-byte read cost, power and USB remain candidates. No evidence identifies Studio or a particular battery as the trigger.

Source firmware 1.0 responds synchronously with OK plus sequence, or ERR. STATUS has no sequence. TEL can interleave. ARM neutralizes and resets command age, STOP neutralizes without disarming, and the 300 ms watchdog neutralizes but can leave armed true. Startup checks BOOT/READY and configuration. Flash contents were not read back. Telemetry describes requested pulses, not measured motion or E-stop position.

b8e6472 reads available bytes in bounded chunks, preserves partial lines, requires exact ACK then STATUS, and only restores trust after acknowledged neutral disarm following lost synchronization. Failed commands revoke control. No ARM 1 or DRV retry. Existing timing, TLS challenges, watchdog, calibration, stop persistence, manual arm and deadman remain. Keep b234d19 reset logic because reset only clears a latch after fresh verified neutral with no owner or storage fault. It grants no authority. Studio 403abf4 preserves the reported error when ownership ends. Its relay forwards the challenge and response unchanged.

Look for ESP exchange JSON in the journal. Read events in order, including op, seq, elapsed_ms, result, skipped count and recent replies. Repeated background reports are limited to one per five seconds. ARM 1 and DRV incidents bypass suppression. STATUS fields after the tag are ms, armed, failsafe, throttle, steering, RC1, RC2, command age, timeout, two pulse limits and three flags. If the clock moves backwards the guard still fails closed, including ESP millis rollover at roughly 49.7 days. An actual ESP reset, persistent USB loss or wrong configuration still requires inspection. Do not infer indefinite hardware availability.

## Before touching the robot

Finish wiring with power isolated. Use a stable Pi supply. Secure the chassis with tracks clear, engage the physical E-stop and independently isolate motor driver power. Keep it isolated throughout. Close other control clients after releasing ownership. Never run a second serial client. Stop on unknown state, fresh undervoltage, USB loss, unexpected ownership, nonzero output or failed checks. Do not bypass a failed checksum or reset a latch by editing a file.

## Installing and rolling back

The script written for this release has been removed, because it was pinned to b8e6472 and its rollback restored the version with the stale-reply fault. Follow [the robot checks](ROBOT_CHECKS.md) to compare, test, install or roll back the guard. They also hold the idle and reboot commands.

## Manual session

With motor feed still isolated and all controls released, set Software stop. Confirm latched, disarmed, neutral and claim blocked. Reset stop deliberately only after verifying those conditions. Require unclaimed, disarmed and neutral. Select Keyboard. Keep hands off W/A/S/D and Space. Click Claim control. Require ownership, centered input and Ready to arm. Only then manually click Arm once. Require ownership retained, armed true, hold released and both outputs zero. Click Release control and require unowned, confirmed disarmed neutral. Repeat ten times. Test Software stop once during a supervised neutral arm, verify release and latch. Leave latched before reboot. Never attempt another arm on an unknown result. Preserve logs before restart.

## Idle and reboot acceptance

The two-hour idle, overnight and three-reboot checks are check 7 in [the robot checks](ROBOT_CHECKS.md). After each one, repeat the manual session above. Require the software stop to persist, manual arming to be required, no owner and confirmed neutral. Powered validation is a separate decision after these pass.
