"""Turn the ESP32's voltage readings on or off, or watch them. Needs firmware build 1.2.

Stop sparx-guard first, because only one program can use the board. This resets the board, which starts disarmed, and
never sends a drive command.

    sudo python3 -B -m deployment.esp_voltage on|off|watch
"""

import asyncio
import fcntl
import sys
import termios
import time
from pathlib import Path

import serial

from pi_guard.service import DEVICE, VOLT_LINE, SerialPeer, migrate, require_legacy_mask, volts, volts_text


async def main(what):
    require_legacy_mask()
    config = migrate(Path("/etc/sparx-guard/base.yaml"))
    port = serial.Serial(port=None, baudrate=115200, timeout=0.008, write_timeout=0.01, exclusive=True)
    port.port = DEVICE
    port.dtr = False
    port.rts = False
    with port:
        fcntl.ioctl(port.fileno(), termios.TIOCEXCL)
        await asyncio.sleep(1)
        port.reset_input_buffer()
        port.rts = True
        try:
            await asyncio.sleep(0.1)
        finally:
            port.rts = False
        peer = SerialPeer(port, config)
        if what != "watch":
            try:
                ack, _ = peer.exchange(f"CFG 20000001 volts {int(what == 'on')}", timeout=0.5)
            except OSError:
                if "ERR 20000001 UNKNOWN_KEY" in peer.trace:
                    raise SystemExit("This board has older firmware, without voltage readings") from None
                raise
            if ack != "OK 20000001":
                raise SystemExit("The board did not confirm it")
            print(f"Voltage readings are {what}. The board remembers it.", flush=True)
            return
        print("Watching. Ctrl+C ends it.", flush=True)
        heard = time.monotonic()
        while True:
            try:
                line = peer.read(time.monotonic() + 1)
            except OSError:
                line = ""
            if line.startswith(VOLT_LINE) and (found := volts(line)):
                heard = time.monotonic()
                print(time.strftime("%H:%M:%S ", time.gmtime()) + volts_text(found), flush=True)
            elif time.monotonic() - heard > 5:
                raise SystemExit("No voltage readings. Turn them on first")


if __name__ == "__main__":
    if len(sys.argv) != 2 or sys.argv[1] not in ("on", "off", "watch"):
        raise SystemExit(__doc__)
    try:
        asyncio.run(main(sys.argv[1]))
    except KeyboardInterrupt:
        pass
