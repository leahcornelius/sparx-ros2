# Sparx ESP32 Serial Drive Controller

Firmware for the ESP32 motor interface board

## Protocol

Newline-terminated serial at 115200 baud.

Commands:

```text
PING
HELP
ARM <seq> <0|1>
DRV <seq> <throttle> <steering>
STOP <seq>
CFG <seq> <key> <value>
STATUS
```

`throttle` and `steering` are integers from `-1000` to `1000`.

At start the board prints three lines:

```text
BOOT SPARX_ESP32_SERIAL_DRIVE 1.0
INFO build=1.2 reset=1 volts=0
READY
```

`1.0` is the protocol version. `pi_guard` checks it exactly, so it stays the same while the protocol works with the guard. `build` identifies the firmware, and firmware older than 1.1 prints no `INFO` line. `reset` is the `esp_reset_reason()` number: 1 power-on or reset line, 4 crash, 5 interrupt watchdog, 6 task watchdog, 9 brownout. `volts` says whether the voltage readings are on.

### Safety rules

- **Timeout.** While armed, the board must receive a new `ARM`, `DRV` or `STOP` within 300 ms. Otherwise the outputs go neutral and the board disarms, with `armed` 0 and `failsafe` 1. `DRV` then gets `ERR <seq> NOT_ARMED`. Movement needs a new `ARM <seq> 1`. `STOP`, `ARM <seq> 0` or `ARM <seq> 1` clears `failsafe`.
- **Sequence numbers.** `ARM <seq> 1` and `DRV` must have a higher number than every one of them accepted since the board started. Otherwise they get `ERR <seq> STALE_SEQ`, change nothing and do not extend the timeout.
- **Stops always work.** `STOP` and `ARM <seq> 0` are obeyed whatever their number. While armed, their number also makes older movement commands stale. While disarmed it does not, because the guard numbers its setup from 10000001 and then counts from 1.
- **Recovering the count.** Only a reset clears the highest number. If a damaged command leaves it too high, movement stays refused until the board resets. Restarting the guard resets the board.
- **Long lines.** A line over 127 characters gets one `ERR -1 LINE_TOO_LONG`, and all of it is ignored up to the next newline.
- **Watchdog.** If the main loop stops for 1 s, the board resets and starts disarmed. The last pulse can continue for that second and while the crash report prints. After the reset the pulses stop until the program starts again, so the motor driver must stop when its signal disappears. The board also loses its settings, so the guard must be restarted.

Default output mapping:

```text
RC1 = throttle
RC2 = steering
```

Pins:

```text
RC1 = GPIO18
RC2 = GPIO19
Regulator output, through a divider = GPIO34, input only
Pi 4's 5 V pin, through a divider   = GPIO35, input only
```

### Voltage readings

They are **off** until someone turns them on, and the board remembers the choice without power. When off, GPIO34 and GPIO35 are never read, so nothing has to be wired.

Each divider is 20 kΩ from the 5.1 V point to the pin, 10 kΩ from the pin to ground, and 100 nF across the 10 kΩ. The ESP32 and the regulator must share a ground. Measure about 1.7 V at the middle of each divider **before** connecting it to the board. Never connect more than 3 V.

On the Pi 3, from the release folder, with nobody driving:

```bash
sudo systemctl stop sparx-guard
sudo python3 -B -m deployment.esp_voltage on      # or off, or watch
sudo systemctl start sparx-guard
```

Or type `CFG 1 volts 1` in the serial monitor. It is refused with `ERR <seq> ARMED` while armed.

When on, the board samples each pin about 500 times a second and prints one line a second, in mV at the pins:

```text
TEL VOLT <ms> <gpio34 mean> <gpio34 lowest> <gpio35 mean> <gpio35 lowest>
```

Multiply by 3 for the real voltage. It starts with `TEL` because the guard ignores such lines, also the versions from before this was added. A guard from this version also writes the readings to its log, one a minute and every one with a dip under 4.75 V: `journalctl -u sparx-guard | grep -i voltage`. The resistors and the ADC each add a few percent, so compare one steady reading with a meter. A dip shorter than about 2 ms can be missed.

## Tests on a PC

These run the real `src/main.cpp` against simulated hardware, then the real `pi_guard` against that. They need Linux or WSL, `g++` and PyYAML, and do not contact the robot.

```bash
python3 -m unittest discover -s firmware/esp32-motor/host_tests
```

## Build

```bash
cd firmware/esp32-motor
pio run
sha256sum .pio/build/esp32dev/firmware.bin
```

Building does not flash the board. The checksum also depends on the folder path, so record the checksum of the exact file you flash, with its commit.

## Flash and roll back

Do this only with the motor driver isolated from its battery and the E-stop engaged.

1. On the Pi 3, run `sudo systemctl stop sparx-guard` and confirm that the log says `Shutdown: disarmed and neutral`. Then move the ESP32's USB cable to the PC.
2. Find the port with `pio device list`. The examples use `COM5`.
3. Save everything on the board. This is the rollback copy, and the only record of the firmware that is on it now. Keep it outside Git, because it can contain Wi-Fi passwords from older firmware.

   ```bash
   pio pkg exec -p tool-esptoolpy -- esptool.py --chip esp32 --port COM5 read_flash 0 0x400000 esp32-before.bin
   pio pkg exec -p tool-esptoolpy -- esptool.py --chip esp32 --port COM5 verify_flash 0 esp32-before.bin
   ```

   Do not continue unless the second command reports `verify OK`.
4. Flash with `pio run -t upload --upload-port COM5`.
5. Run `pio device monitor -p COM5`, press the board's reset button, and check for `INFO build=1.2`.

To roll back, repeat steps 1 and 2, then write the copy and press reset:

```bash
pio pkg exec -p tool-esptoolpy -- esptool.py --chip esp32 --port COM5 write_flash 0 esp32-before.bin
```

The older firmware prints no `INFO` line. The guard works with both versions.

## Bench checks after flashing

Keep motor power isolated for all of these. Put a meter or oscilloscope on GPIO18 and GPIO19 to see the real pulses, because telemetry shows only what was requested.

The real pulses are slightly shorter than requested. The servo library runs at 50 Hz with 10-bit resolution, so it rounds every pulse down to a step of 19.53 µs. The guard's calibration does not change the neutral value.

| Requested | Expected at the pin | Accept |
|---|---|---|
| 1500 µs, neutral | 1484.4 µs | 1480 to 1489 µs |
| 1520 µs, the bench probe's drive command | 1503.9 µs | 1499 to 1508 µs |
| 1000 µs, full negative | 996.1 µs | 992 to 1001 µs |
| 2000 µs, full positive | 1992.2 µs | 1988 to 1997 µs |

The period must be 20 ms. The steps next to neutral are 1465 and 1504 µs, so a reading near either of those is a fault, not measurement error. These values come from the pinned library source and have not been measured on the board.

1. **Start.** The three start lines appear with `build=1.2`, and both outputs are neutral, 1480 to 1489 µs. Telemetry still says 1500.
2. **Timeout.** With the cable back on the Pi 3 and the guard stopped, run `deployment/check_esp_watchdog.py` from this commit the same way as during commissioning. It must end with `PASS: ESP32 timed out to neutral, disarmed and refused a late command.`
3. **Guard.** Start the guard. Reset the stop, claim, arm, drive and release from Studio. Drive for several minutes without an unexpected stop.
4. **Re-arm.** While holding a drive command, freeze the guard with `sudo systemctl kill -s STOP sparx-guard` for 2 s, then send `-s CONT`. The outputs must go neutral and stay there. Claiming and arming again must work without a restart.
5. **Cable.** Unplug the ESP32's USB cable during a drive command, then reconnect it. The outputs must not move again.
6. **Watchdog.** In a temporary copy, add `if (millis() > 20000) while (true) {}` as the first line of `loop()` and flash it. Within about 2 s of the hang, the board must restart and print `reset=6`. Record what the outputs do during the reset. Flash the release build again afterwards.
7. **Long run.** Leave the guard connected for two hours. No `INFO` line or watchdog reset should appear.

With motor power on, the audit's check of the motor driver still applies: the tracks must stop when the ESP32's signal or power disappears. The watchdog depends on that.

## Smoke test

With the tracks off the ground. Typed commands are slower than the 300 ms timeout, so the first line raises it to 5 s. That lasts until the board resets, so press reset when you finish.

```text
PING
CFG 1 timeout_ms 5000
ARM 1 1
DRV 2 200 0
STOP 3
DRV 4 0 200
STOP 5
ARM 6 0
```

If directions/channels are wrong:

```text
CFG 10 invert_throttle 1
CFG 11 invert_steering 1
CFG 12 swap_channels 1
```

For a bit more movement once the direction is confirmed:

```text
CFG 20 max_throttle_us 300
CFG 21 max_steer_us 300
```

Absolute maximum offset is 500, which produces the full 1000-2000us pulse range.
