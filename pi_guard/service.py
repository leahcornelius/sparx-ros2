"""Staged Pi 3 service. Requires a dedicated OS account and reviewed configuration."""

import asyncio
import fcntl
import json
import os
import signal
import stat
import subprocess
import sys
import termios
import time
from collections import deque
from dataclasses import fields
from pathlib import Path

import yaml

from .guard import ZERO, Calibration, EspRestarted, Guard, Limits, log, parse_status
from .port import DEVICE, require_free
from .transport import serve, watchdog

CONFIG = Path("/etc/sparx-guard")
INTERLOCK = Path("/var/lib/sparx-guard/interlock.json")
LEGACY_UNIT = Path("/etc/systemd/system/sparx-base.service")
VOLT_LINE = "TEL VOLT "
VOLT_DIVIDER = 3.0  # 20 kOhm above 10 kOhm. The board reports mV at its pins.
VOLT_LOW = 4.75  # V
VOLT_WIRED = 3.0  # V. Below this on average, a divider is not connected.
STOP_NOT_SAVED = 3  # Exit status. sparx-guard.service does not restart after it.


class StopNotSaved(RuntimeError):
    pass


def require_legacy_mask():
    result = subprocess.run(
        ["/usr/bin/systemctl", "--no-pager", "show",
         "--property=LoadState,ActiveState,MainPID", "sparx-base.service"],
        check=True, capture_output=True, text=True, timeout=5,
    )
    state = dict(line.split("=", 1) for line in result.stdout.splitlines())
    if state != {"LoadState": "masked", "ActiveState": "inactive", "MainPID": "0"} or not (
        LEGACY_UNIT.is_symlink() and LEGACY_UNIT.readlink() == Path("/dev/null")
    ):
        raise RuntimeError("Legacy base must be inactive and persistently masked")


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


def load_limits(path):
    """Every key is optional, and so is the file. A mistake must not pass unnoticed."""
    if not path.exists() and not path.is_symlink():  # A broken link is a mistake.
        return Limits()
    values = json.loads(path.read_text())
    known = {f.name for f in fields(Limits)}
    if type(values) is not dict or not values.keys() <= known:
        raise ValueError(f"{path.name} accepts only " + ", ".join(sorted(known)))
    return Limits(**values)


class PiVoltage:
    """The kernel's undervoltage alarm. True is low, False is normal, None is unknown.

    Reads a value the kernel has already cached, so it never waits for the firmware.
    """

    def __init__(self, root=Path("/sys/class/hwmon")):
        self.root = root
        self.alarm = None

    def __call__(self):
        try:
            if self.alarm is None:
                self.alarm = self.find()
            if self.alarm is not None:
                return {"0": False, "1": True}.get(self.alarm.read_text().strip())
        except OSError:
            self.alarm = None
        return None

    def find(self):
        for device in self.root.glob("hwmon*"):
            try:
                if (device / "name").read_text().strip() == "rpi_volt":
                    return device / "in0_lcrit_alarm"
            except OSError:
                continue  # Another sensor's fault must not hide this one.
        return None


def volts(line):
    """The voltages in a TEL VOLT line as (mean, lowest) at the regulator, then at Pi 4. None if damaged."""
    try:
        values = [int(v) * VOLT_DIVIDER / 1000 for v in line[len(VOLT_LINE):].split()[1:]]
        return (tuple(values[:2]), tuple(values[2:])) if len(values) == 4 else None
    except ValueError:
        return None


def volts_text(found):
    return ", ".join(f"{name} {mean:.2f} V, lowest {low:.2f} V" if mean >= VOLT_WIRED else f"{name} not connected"
                     for name, (mean, low) in zip(("regulator", "Pi 4"), found))


class VoltLog:
    """Notes the board's voltage readings: every one with a dip, and otherwise one a minute."""

    def __init__(self):
        self.next = 0

    def __call__(self, line):
        found, now = volts(line), time.monotonic()
        if not found:
            return
        low = any(mean >= VOLT_WIRED and lowest < VOLT_LOW for mean, lowest in found)
        if low or now >= self.next:
            self.next = now + 60
            log(("LOW VOLTAGE: " if low else "Voltage: ") + volts_text(found))


class SerialPeer:
    def __init__(self, port, cfg):
        self.port = port
        self.pending = bytearray()
        self.volt_log = VoltLog()
        print("Serial open. Waiting for ESP32 BOOT and READY.", file=sys.stderr, flush=True)
        self.wait_for_boot()
        for n, cmd in enumerate(
            [
                "ARM {} 0",
                "CFG {} timeout_ms 300",
                "CFG {} max_throttle_us " + str(cfg.esp_max_throttle_us),
                "CFG {} max_steer_us " + str(cfg.esp_max_steer_us),
            ],
            10000001,
        ):
            ack, status = self.exchange(cmd.format(n), timeout=0.5)
            if ack != f"OK {n}":
                raise OSError("ESP setup rejected")
        state = parse_status(status, cfg)
        if state["armed"] or state["failsafe"] or state["output"] != ZERO:
            raise OSError("Neutral disarm not confirmed")
        print("ESP32 startup verified: disarmed and neutral.", file=sys.stderr, flush=True)

    def wait_for_boot(self):
        deadline = time.monotonic() + 15
        pending = bytearray()
        oversized = False
        boot = False
        while time.monotonic() < deadline:
            chunk = self.port.read_until(b"\n", 128)
            if len(pending) + len(chunk) > 128:
                oversized = True
                pending.clear()
            if not oversized:
                pending.extend(chunk)
            if not chunk.endswith(b"\n"):
                continue
            if not oversized:
                line = bytes(pending).strip()
                if line.startswith(b"BOOT "):
                    boot = line == b"BOOT SPARX_ESP32_SERIAL_DRIVE 1.0"
                elif line == b"READY":
                    if boot:
                        return
                    raise OSError("READY received without verified firmware boot")
            pending.clear()
            oversized = False
        raise OSError("No verified firmware boot")

    def read(self, deadline):
        # Preserve split frames across deadlines, including partial TEL lines.
        pending = self.pending
        while time.monotonic() < deadline:
            end = pending.find(b"\n") + 1
            if end:
                line = pending[:end]
                del pending[:end]
                return line.decode("ascii").strip()
            if len(pending) == 128:
                pending.clear()
                raise OSError("ESP line exceeds size limit")
            # Drain available bytes in batches. Only block for one byte when
            # empty (pyserial read_until otherwise reads one byte per call).
            pending.extend(self.port.read(min(128 - len(pending), self.port.in_waiting or 1)))
        raise OSError("Incomplete ESP line" if pending else "ESP timeout")

    def exchange(self, command, *, timeout=0.04, target=None):
        self.trace = deque(maxlen=8)
        self.skipped = 0
        if command:
            target = "OK " + command.split()[1]
        payload = ((command + "\n" if command else "") + "STATUS\n").encode()
        end = time.monotonic() + timeout
        if self.port.write(payload) != len(payload):
            raise OSError("Short serial write")
        ack = None
        # Firmware emits OK before STATUS in FIFO order. A previous timeout
        # can leave any number of complete replies ahead of our OK.
        while time.monotonic() < end:
            line = self.read(end)
            self.trace.append(line[:100])
            if line.startswith(VOLT_LINE):
                self.volt_log(line)
                continue
            if not line or line.startswith("TEL "):
                continue
            if line.startswith("BOOT ") or line == "READY":
                raise EspRestarted("ESP32 restarted")
            if line.startswith("ERR "):
                raise OSError("ESP rejected command")
            if target and ack is None and line == target:
                ack = line
            elif target and ack is None and line.startswith(("OK ", "STATUS ")):
                self.skipped += 1
            elif line.startswith("STATUS "):
                return ack, line
            else:
                raise OSError("Unexpected ESP reply")
        raise OSError("ESP timeout")


async def main():
    import serial

    folder = CONFIG
    options = json.loads((folder / "enable.json").read_text())
    if (
        options["verified"] != "SPARX_ESP32_SERIAL_DRIVE 1.0"
        or options["legacy_masked"] is not True
    ):
        raise ValueError("Supervised commissioning required")
    require_legacy_mask()
    cfg = migrate(folder / "base.yaml")
    limits = load_limits(folder / "limits.json")
    voltage = PiVoltage()
    print(f"{limits}. Pi voltage low: {voltage()}.", file=sys.stderr, flush=True)
    device = os.stat(DEVICE)
    if not stat.S_ISCHR(device.st_mode) or device.st_uid != os.getuid() or (
        stat.S_IMODE(device.st_mode) != 0o600
    ):
        raise PermissionError("Dedicated serial owner mode 0600 required")
    port = serial.Serial(
        port=None, baudrate=115200, timeout=0.008, write_timeout=0.01, exclusive=True
    )
    port.port = DEVICE
    port.dtr = False
    port.rts = False
    with port:
        fcntl.ioctl(port.fileno(), termios.TIOCEXCL)
        # The unit's root check sees every process. This one also closes the gap
        # between that check and the lock for programs run by this account.
        require_free(os.fstat(port.fileno()).st_rdev)
        print("Resetting ESP32 via RTS.", file=sys.stderr, flush=True)
        await asyncio.sleep(1)
        port.reset_input_buffer()
        port.rts = True
        try:
            await asyncio.sleep(0.1)
        finally:
            port.rts = False
        peer = SerialPeer(port, cfg)
        guard = Guard(
            peer,
            INTERLOCK,
            cfg=cfg,
            limits=limits,
            voltage=voltage,
        )
        loop = asyncio.get_running_loop()
        finished = asyncio.Event()
        loop.add_signal_handler(signal.SIGTERM, finished.set)
        try:
            await run_guard(guard, folder, options["listen"], 9443, finished)
        finally:
            loop.remove_signal_handler(signal.SIGTERM)


async def run_guard(guard, folder, host, port, finished):
    server = None
    task = asyncio.create_task(watchdog(guard))
    task.add_done_callback(lambda _: finished.set())
    try:
        server = await serve(guard, folder, host, port, finished)
        await finished.wait()
        if task.done():
            task.result()
            raise RuntimeError("Guard watchdog exited")
    finally:
        # Fence late client replies before the final serial commands.
        finished.set()
        task.cancel()
        if server is not None:
            server.close()
        confirmed = guard.shutdown()
        problem = ("disarmed, but the software stop could not be saved"
                   if guard.failed_storage and guard.disarmed()
                   else "disarm unconfirmed")
        log("Shutdown: disarmed and neutral" if confirmed else "Shutdown: " + problem)
        await asyncio.gather(task, return_exceptions=True)
        if server is not None:
            await asyncio.wait_for(server.wait_closed(), timeout=4)
        if not confirmed:
            # Only a failed Software stop sets failed_storage.
            error = StopNotSaved if guard.failed_storage else RuntimeError
            raise error("Shutdown " + problem)


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except StopNotSaved as error:
        log(str(error))
        raise SystemExit(STOP_NOT_SAVED) from None
