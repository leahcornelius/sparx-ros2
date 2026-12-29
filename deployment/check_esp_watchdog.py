"""Run only with the motor driver physically disconnected from battery power."""

import asyncio
import fcntl
import termios
import time
from pathlib import Path

import serial

from pi_guard.guard import parse_status
from pi_guard.service import DEVICE, SerialPeer, migrate, require_legacy_mask


async def main():
    require_legacy_mask()
    config = migrate(Path("/etc/sparx-guard/base.yaml"))
    port = serial.Serial(port=None, baudrate=115200, timeout=0.008,
                         write_timeout=0.01, exclusive=True)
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

        def exchange(command, sequence):
            ack, reply = peer.exchange(command)
            if ack != f"OK {sequence}":
                raise RuntimeError("ESP32 did not acknowledge the command")
            return parse_status(reply, config)

        try:
            exchange("ARM 20000001 1", 20000001)
            driving = exchange("DRV 20000002 40 0", 20000002)
            if not driving["armed"] or driving["failsafe"] or driving["output"] != (40, 0):
                raise RuntimeError(f"Single test command not confirmed: {driving}")
            print("Single isolated test command confirmed. Listening without sending.", flush=True)
            deadline = time.monotonic() + 1.2
            while time.monotonic() < deadline:
                line = peer.read(deadline)
                if not line.startswith("TEL ") or line.startswith("TEL VOLT "):
                    continue
                _, ms, armed, failsafe, throttle, steer, rc1, rc2, age = line.split()
                if int(ms) < driving["ms"] or failsafe != "1":
                    continue
                if (throttle, steer, rc1, rc2) != ("0", "0", "1500", "1500"):
                    raise RuntimeError(f"Unexpected watchdog telemetry: {line}")
                if armed != "0":
                    raise RuntimeError("ESP32 stayed armed after its timeout. "
                                       f"This is firmware older than build 1.1: {line}")
                if not 300 < int(age) <= 600:
                    raise RuntimeError(f"Unexpected watchdog telemetry age: {line}")
                print(f"Watchdog telemetry: {line}", flush=True)
                break
            else:
                raise RuntimeError("No valid watchdog telemetry received")
            try:
                exchange("DRV 20000003 40 0", 20000003)
            except OSError:
                if "ERR 20000003 NOT_ARMED" not in peer.trace:
                    raise
                print("Late drive command refused.", flush=True)
            else:
                raise RuntimeError("ESP32 accepted a drive command after its timeout")
        finally:
            try:
                exchange("STOP 20000004", 20000004)
            finally:
                final = exchange("ARM 20000005 0", 20000005)
                if final["armed"] or final["failsafe"] or final["output"] != (0, 0):
                    raise RuntimeError(f"Final disarm unconfirmed: {final}")
                print("Final disarm and neutral feedback confirmed.", flush=True)
        print("PASS: ESP32 timed out to neutral, disarmed and refused a late command.", flush=True)


if __name__ == "__main__":
    asyncio.run(main())
