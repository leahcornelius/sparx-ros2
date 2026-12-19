"""Staged Pi 3 service. Requires a dedicated OS account and reviewed configuration."""

import asyncio
import fcntl
import json
import os
import signal
import termios
import time
from dataclasses import fields
from pathlib import Path

import yaml

from .guard import ZERO, Calibration, Guard, parse_status
from .transport import serve, watchdog

DEVICE = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"


def migrate(path):
    tree = yaml.safe_load(path.read_text())
    params = tree.get("/sparx_base_node", tree.get("sparx_base_node"))[
        "ros__parameters"
    ]
    if (
        params["serial_port"] != DEVICE
        or params["baud_rate"] != 115200
        or params["esp_timeout_ms"] != 300
        or params["command_rate_hz"] != 20
        or params["configure_esp_on_start"] is not True
    ):
        raise ValueError("Unverified base configuration")
    return Calibration(**{k.name: params[k.name] for k in fields(Calibration)})


class SerialPeer:
    def __init__(self, port, cfg):
        self.port = port
        deadline = time.monotonic() + 4
        boot = False
        while time.monotonic() < deadline:
            line = self.read()
            if line == "BOOT SPARX_ESP32_SERIAL_DRIVE 1.0":
                boot = True
            if line == "READY":
                break
        if not boot or line != "READY":
            raise OSError("No verified firmware boot")
        for n, cmd in enumerate(
            [
                "ARM {} 0",
                "CFG {} timeout_ms 300",
                "CFG {} max_throttle_us " + str(cfg.esp_max_throttle_us),
                "CFG {} max_steer_us " + str(cfg.esp_max_steer_us),
            ],
            10000001,
        ):
            ack, status = self.exchange(cmd.format(n))
            if ack != f"OK {n}":
                raise OSError("ESP setup rejected")
        state = parse_status(status, cfg)
        if state["armed"] or state["failsafe"] or state["output"] != ZERO:
            raise OSError("Neutral disarm not confirmed")

    def read(self):
        data = self.port.read_until(b"\n", 128)
        if data and not data.endswith(b"\n"):
            raise OSError("Incomplete ESP line")
        return data.decode("ascii").strip()

    def exchange(self, command):
        payload = ((command + "\n" if command else "") + "STATUS\n").encode()
        end = time.monotonic() + 0.04
        if self.port.write(payload) != len(payload):
            raise OSError("Short serial write")
        ack = None
        while time.monotonic() < end:
            line = self.read()
            if not line or line.startswith("TEL "):
                continue
            if line.startswith("OK ") and not ack:
                ack = line
            elif line.startswith("STATUS "):
                return ack, line
            else:
                raise OSError("Unexpected ESP reply")
        raise OSError("ESP timeout")


async def main():
    import serial

    folder = Path("/etc/sparx-guard")
    options = json.loads((folder / "enable.json").read_text())
    if (
        options["verified"] != "SPARX_ESP32_SERIAL_DRIVE 1.0"
        or options["legacy_masked"] is not True
    ):
        raise ValueError("Supervised commissioning required")
    cfg = migrate(folder / "base.yaml")
    if os.stat(DEVICE).st_uid != os.getuid() or os.stat(DEVICE).st_mode & 0o077:
        raise PermissionError("Dedicated serial owner mode 0600 required")
    with serial.Serial(
        DEVICE, 115200, timeout=0.008, write_timeout=0.01, exclusive=True
    ) as port:
        fcntl.ioctl(port.fileno(), termios.TIOCEXCL)
        peer = SerialPeer(port, cfg)
        guard = Guard(peer, Path("/var/lib/sparx-guard/interlock.json"), cfg=cfg)
        task = asyncio.create_task(watchdog(guard))
        loop = asyncio.get_running_loop()
        finished = asyncio.Event()
        loop.add_signal_handler(signal.SIGTERM, finished.set)
        task.add_done_callback(lambda _: finished.set())
        try:
            server = await serve(guard, folder, options["listen"], 9443)
            async with server:
                await finished.wait()
        finally:
            task.cancel()
            guard.halt("Shutting down")


if __name__ == "__main__":
    asyncio.run(main())
