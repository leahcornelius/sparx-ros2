# Guard limits: throttle, voltage and serial port

The motor guard applies these limits itself, whatever Studio sends. The code is in `pi_guard/guard.py`, `pi_guard/service.py` and `pi_guard/port.py`. The tests in `deployment/test_limits.py` use a simulated ESP32. Nothing here has been measured on the robot.

## Settings

Settings are optional. Without `/etc/sparx-guard/limits.json` the guard uses the defaults, and a file may contain only the keys you want to change. An unknown key, a value outside its range or a broken link stops the guard from starting. The journal shows the limits in use at every start.

| Key | Default | Range | Meaning |
|---|---|---|---|
| `max_throttle_percent` | 100 | 1 to 100 | Highest throttle, as a share of the calibrated maximum. Studio's speed cap still applies below it. |
| `throttle_rise_percent_per_s` | 200 | 10 to 5000 | How fast throttle may move away from zero. 200 reaches 100% in 0.5 s and 30% in 0.15 s. |
| `steering_rise_percent_per_s` | 200 | 10 to 5000 | The same for steering. 200 reaches the existing 60% steering limit in 0.3 s. |
| `undervoltage_stop_s` | 5 | 0.5 to 60 | How long the Pi's low-voltage alarm must last before the guard stops the robot. |

To change a setting, start from [the example](guard-limits.example.json), stop driving, and run on the Pi 3:

```bash
sudo install -o root -g sparx-guard -m 0640 limits.json /etc/sparx-guard/limits.json
sudo systemctl restart sparx-guard.service
sudo journalctl -b -u sparx-guard.service -n 20 --no-pager
```

## Throttle and steering

Only movement away from zero is limited. Releasing the hold, centring a stick, asking for less, a lost link and every kind of stop act at once, as before. Going from forward to reverse sends zero first, then ramps up in the other direction. A message that arrives late earns at most 0.1 s of ramp.

Keep the two rise settings equal. If the motor driver mixes throttle and steering into left and right tracks, steering that rises faster than throttle can briefly turn the inner track backwards when you start into a turn. The driver's model and switch settings are not recorded, so this has not been confirmed.

## Pi voltage

The guard reads the kernel's `rpi_volt` alarm four times a second. While it is active, arming is refused, but control can still be claimed. If it stays active for `undervoltage_stop_s` while armed, the guard stops, disarms and releases control. It does not latch the software stop, and it never arms itself again.

The kernel driver asks the Pi firmware every 2 s whether the voltage dipped since the last time, and holds the answer until the next check ([driver source](https://github.com/raspberrypi/linux/blob/rpi-6.8.y/drivers/hwmon/raspberrypi-hwmon.c)). So:

- One dip of a few milliseconds shows as an alarm of about 2 s. A dip that crosses a check can show for about 4 s.
- The default of 5 s is just above that. It needs a dip in three checks in a row, so a single dip does not stop the robot.
- The guard can learn of a dip up to 2 s late. With the default, a constant low voltage stops the robot within about 7 s.
- Dips with a clear check between them restart the count and never stop the robot. Values below 4 can stop it for a single dip.

If the alarm cannot be read, the state is `unknown`. This does not block driving, because the alarm is missing on some kernels. If the reading is lost during an alarm, the guard assumes that the alarm continues.

This watches the Pi's own 5 V supply. It does not measure the drive battery, and it is not a substitute for fixing the supply.

## Serial port

`sparx-guard.service` first runs `pi_guard/port.py` as root, because only root can see every process that has the port open. The guard does not start if one does, and the journal names it. After opening and locking the port, the guard checks again for programs under its own account.

**The lock does not stop root.** A serial program run with `sudo` while the guard is running can still open the port and send commands, and the guard cannot see it. Never use one until the guard is stopped.

`port.py` runs as root, so `/opt/sparx-guard` and everything in it must be owned by root and not writable by `sparx-guard`. Install and roll back the Python files and the service file together, then run `sudo systemctl daemon-reload`.

Guards before this release ignore `limits.json`. Rolling back to one removes the maximum throttle, the ramp and the voltage stop, even though the file is still there. Lower Studio's speed cap before driving after such a rollback.

## ESP32 restart

An ESP32 that restarts is neutral, but has lost its settings. The guard reports "ESP32 restarted · restart the guard" and refuses control until `sudo systemctl restart sparx-guard.service`. Stopping the guard in this state still logs `Shutdown: disarm unconfirmed`, because the unconfigured ESP32 fails the final check. The ESP32's clock wrapping after 49.7 days looks the same and needs the same restart.

## Service file

`Conflicts=sparx-base.service` stops the old motor program if it is running when the guard starts. The guard still requires it to be masked. `TimeoutStopSec=10` ends a stuck shutdown after 10 s. A normal shutdown needs less than 6 s even if every disarm attempt times out.
