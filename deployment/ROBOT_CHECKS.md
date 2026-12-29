# Robot checks before floor driving

Ten checks from the 28 December 2026 audit, in the order to run them. Checks 1 to 7 need no motor power. Only start 8 to 10 when 1 to 7 have passed. Each heading gives the audit's own number.

**Equipment:** the Windows PC with WSL, the Pi 3, the controller and its cable, a stand that keeps both tracks clear, and a stable Pi supply. For checks 8 to 10 also a second person at the physical E-stop, and a way to unplug the ESP32 signal lead and USB without reaching near the tracks.

## Always stop when

- a command prints `STOP:`, `FAIL` or `NO RESULT`, or a result differs from the one given here
- motor feedback is unknown, or output is not zero when nobody is driving
- a new undervoltage or USB disconnect line appears in the kernel log
- a track moves unexpectedly. Press the physical E-stop first, then investigate

`NO RESULT` means the check did not test anything, so set it up again and repeat it. For the others, leave motor power isolated, save the output, and do not edit a latch or skip a checksum.

While the guard is running, never open the serial port with another program. The guard cannot block one started with sudo.

Save the guard's log with `sudo journalctl -b -u sparx-guard.service --no-pager > ~/guard-$(date +%s).log`.

## Prepare

1. Raise the robot, engage the physical E-stop and disconnect the motor driver's battery feed. The E-stop alone cuts that feed, but the ESP32 and both Pis stay powered.
2. In WSL, use a checkout that contains this file. Make a release folder for the guard believed to be installed now. For a later release, change only the commit.

   ```bash
   cd /mnt/c/Users/leahc/Documents/ChatGPT/SparX/deployment-work
   git fetch origin
   C=3af9f35
   python3 -B deployment/guard_release.py release $C ../guard-release-$C
   ```

3. Copy it from PowerShell, then sign in.

   ```powershell
   scp -r C:\Users\leahc\Documents\ChatGPT\SparX\guard-release-3af9f35 sparx@192.168.0.178:
   ssh sparx@192.168.0.178
   ```

4. On the Pi 3, define a shortcut. Repeat this in each new Pi terminal.

   ```bash
   C=3af9f35
   guard() { sudo python3 -I ~/guard-release-$C/deployment/guard_release.py "$1" $C ~/guard-release-$C/SHA256SUMS "${@:2}"; }
   sudo journalctl -kb --no-pager | grep -Ei 'under.?voltage|cp210|ttyUSB|usb .*disconnect|throttl' | tail -20
   ```

   Expect no recent undervoltage or disconnect lines. Fix the supply before going on if there are any.

5. In WSL, start Studio in live mode and check that Drive shows feedback. In a second WSL terminal in `deployment-work`, have this ready. It logs every change and sends no control. To time a fault, press Enter in it just before you cause the fault, while the robot is still driving. Only a `NEUTRAL` line is a result.

   ```bash
   python3 -B -m deployment.watch_drive
   ```

## Motor power isolated

### 1. Installed files (audit 9)

```bash
guard check
sudo sha256sum /etc/sparx/base.yaml /etc/sparx-guard/base.yaml
```

**Expect** three `PASS` lines and no unexplained service drop-ins. Record both calibration hashes. Then compare the calibration with the original:

```bash
(cd ~/guard-release-$C && sudo python3 -B -m deployment.guard_preflight /etc/sparx/base.yaml \
  --staged /etc/sparx-guard/base.yaml --approved-throttle-delta --approved-steering-delta)
```

**Expect** it to print both calibrations and no error. It accepts only three differences: manual arming, the corrected throttle direction and the steering flip made on 28 December.

**Stop** if a file or any other calibration value differs. Send the output for review before replacing anything.

### 2. One motor program (audit 8)

`guard check` already tests this. To see it directly:

```bash
readlink /etc/systemd/system/sparx-base.service
TTY=$(readlink -e /dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0)
stat -c '%U:%G %a' $TTY; sudo fuser -v $TTY; systemctl show sparx-guard -p MainPID
```

**Expect** `/dev/null`, `sparx-guard:sparx-guard 600`, and one process whose PID is the guard's.

### 3. Five clean stops (audit 1)

Press **Software stop** in Studio and leave Studio open without claiming control.

```bash
sudo systemctl stop sparx-guard.service
guard test
```

**Expect** `PASS 1/5` to `PASS 5/5`, each with at least one connected client, and then `is now known good`. The guard is left running. The results are saved on the Pi, and this version becomes the one you can roll back to.

**Stop** on any failure. The script leaves the guard as it was at that moment, so save the log before touching it.

### Install the release being accepted

Only after 1 to 3 pass on the old guard. Make and copy the new release folder as in Prepare, set `C` to its commit, then:

```bash
sudo systemctl stop sparx-guard.service
sudo journalctl -b -u sparx-guard.service -n 5 --no-pager
guard install
sudo systemctl start sparx-guard.service
```

**Expect** `Shutdown: disarmed and neutral` before you install. Then repeat checks 1 to 3 on the new version.

To go back, stop the guard, then run the line below with the old commit and start the guard again. It accepts only versions that passed check 3 on this robot. `3af9f35` has no throttle cap, ramp or low-voltage stop. If you have set `/etc/sparx-guard/limits.json`, the script refuses until you add `--without-limits`. Keep Studio's speed low afterwards.

```bash
sudo python3 -I ~/guard-release-$C/deployment/guard_release.py rollback 3af9f35
```

If the old guard fails check 3 and the new one is the fix, `guard install --replace-unverified` allows it. The replaced files are copied, but there is then no known good version to return to.

### Flash the new ESP32 firmware

Only after the new guard has passed 1 to 3, so that one thing changes at a time. This applies once the release includes firmware build 1.2, which is 1.1 with voltage readings that are off by default. Follow "Flash and roll back" and then "Bench checks after flashing" in [the firmware README](../firmware/esp32-motor/README.md), with motor power still isolated.

- Save and verify the copy of the old firmware first. It is the only way back.
- The start line `INFO build=1.2` shows that the new firmware is on the board. The old firmware prints no `INFO` line.
- After flashing, run the watchdog check from the release folder, with the guard stopped. It fails on the old firmware by design.

  ```bash
  sudo systemctl stop sparx-guard.service
  (cd ~/guard-release-$C && sudo python3 -B -m deployment.check_esp_watchdog)
  ```

**Expect** every bench check there to pass. Then repeat check 3. If you roll the firmware back, repeat check 3 again.

### 4. Serial unplug (audit 5)

Start `watch_drive`. In Studio reset the stop, claim, arm and hold a low throttle. Unplug the ESP32's USB cable while it is driving. Release the controls, wait 10 s and plug it back in.

**Expect** the owner to clear and feedback to become unknown (`None`) within 1 s. After reconnecting, nothing is armed or owned and no output returns by itself. Then restart the guard:

```bash
sudo systemctl stop sparx-guard.service
sudo systemctl start sparx-guard.service
sudo journalctl -b -u sparx-guard.service -n 15 --no-pager
```

This one stop may report `disarm unconfirmed`, because the old connection is gone. The start must report `disarmed and neutral`. The log cannot show the pulses while the cable is out. Check 8 covers that.

### 5. Controller loss (audit 2)

With `watch_drive` running, claim, arm and hold LB with the stick forward. Press Enter just before you remove the controller's batteries, and keep the stick and LB held. Repeat by walking out of range, and by pulling the cable if you use one.

**Expect** `NEUTRAL` within 1 s of each mark. That time includes your own delay, so the real one is shorter. One second is a proposed limit, so record the actual times.

**Stop** if output is still not zero after 2 s. Press Software stop. This is audit finding H4 and must be fixed before any powered check.

### 6. Late stop (audit 4)

Needs a guard with the H1 fix. `3af9f35` fails this check. Reset the stop, claim, arm and hold a low throttle in Studio. In another WSL terminal, send a stop 200 ms late:

```bash
python3 -B -m deployment.late_stop 200
```

Keep holding the throttle until it finishes. It prints `NO RESULT` if the robot was not driving or the stop was already latched.

**Expect** `PASS`, and Studio showing the stop latched. A stop later than about 0.3 s is lost and depends on Studio sending it again, so use a Studio with that fix. Then reset the stop, drive from one Studio window and press **Software stop** in a second. Expect the same.

### 7. Long idle and reboots (audit 10)

Latch the software stop and close Studio. Pause automatic updates on the Pi 3. An update restarts its network, which cuts the watch:

```bash
sudo systemctl stop apt-daily.timer apt-daily-upgrade.timer
systemctl is-active apt-daily.service apt-daily-upgrade.service
```

Both lines must say `inactive`. An update that already started carries on, so wait for it. Do not stop it.

The pause lasts until the Pi restarts. If you do not reboot it, run the same command with `start` afterwards. In WSL:

```bash
sleep 7200 && python3 -B -m deployment.watch_neutral 30
python3 -B -m deployment.watch_neutral 28800 | tee "guard-idle-$(date +%s).log"; echo "exit ${PIPESTATUS[0]}"
```

The first line is two hours with nothing connected. The second watches overnight. Then, three times, run `sudo systemctl reboot` on the Pi, sign in again, define the shortcut and run:

```bash
guard check
systemctl show sparx-guard -p ActiveState -p NRestarts
sudo journalctl -kb --no-pager | grep -Ei 'under.?voltage|usb .*disconnect' | tail
```

**Expect** exit 0 overnight. After each reboot expect `PASS`, `active`, zero restarts, no power warnings and the stop still latched. After each stage run the [manual session](GUARD_SYNC.md#manual-session).

## Motor power on

Powering the motors is a separate decision, so make it deliberately. Keep the tracks raised and clear, the second person's hand on the E-stop, and throttle at the lowest setting that turns the tracks, no more than 20%. Test the E-stop once before check 8.

### 8. Signal loss at the motor driver (audit 3)

With power off, record the driver's model, revision and switch positions, and photograph them. The ESP32 drives it from GPIO18 (throttle) and GPIO19 (steering).

Power up, hold low throttle and unplug the signal lead at the ESP32. Press the E-stop, isolate power and reconnect the lead. Repeat, this time removing the ESP32's power by unplugging its USB cable and any other supply it has.

**Expect** both tracks to stop within 1 s each time and stay stopped. **If not, press the E-stop and end the session.** The driver then needs a hardware cut-off (audit H5), and checks 9 and 10 must wait. After the USB unplug, restart the guard as in check 4.

If 8 passes, repeat check 5 once here with the tracks turning.

### 9. Pi power loss (audit 6)

Hold low throttle and cut the Pi 3's power. Abrupt power loss can damage its storage, so do this once.

**Expect** the tracks to stop within 1 s. After it boots, `guard check` passes, Studio shows unowned and disarmed, and nothing moves until you claim and arm.

### 10. Low voltage (audit 7)

Fix the supply first. In two Pi terminals:

```bash
python3 /opt/sparx/sparx_power.py
sudo journalctl -kf | grep --line-buffered -Ei 'under.?voltage|usb .*disconnect'
```

```bash
sudo journalctl -fu sparx-guard.service
```

**Expect** the first command to report the voltage as normal. Raise Studio's throttle limit to 30, 50, 75 and then 100%. At each step hold forward for 5 s, release, then hold reverse for 5 s. Run the first command again after each step. If the installed guard has a lower configured maximum, finish at that. Releases with those limits describe them in `GUARD_LIMITS.md`.

**Expect** no kernel warnings and no `ESP exchange` errors. **Stop** at the first warning, record the step and fix the supply before retrying.

## Afterwards

Release control, latch the software stop and isolate motor power. Record the date, guard commit, calibration hashes, Studio commit, the times from checks 4 to 6 and any failures in `agent-notes/`. Copy the five-stop results from `/var/backups/sparx-guard-releases/COMMIT/PASSED.json` with them. Floor driving stays blocked until all ten pass and the slipping right track is repaired.
