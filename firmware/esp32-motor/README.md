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
TEST <seq> <rc1_pos|rc1_neg|rc2_pos|rc2_neg|neutral>
STATUS
```

`throttle` and `steering` are integers from `-1000` to `1000`.

Default output mapping:

```text
RC1 = throttle
RC2 = steering
```

Pins:

```text
RC1 = GPIO18
RC2 = GPIO19
```

## Smoke test

With the tracks off the ground:

```text
PING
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
