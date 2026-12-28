"""Pi voltage observations. Never send raw journal text over ROS."""
import json
import os
import re
import subprocess
import time
from datetime import datetime, timezone
from pathlib import Path

LIMIT = 40
ERRORS = (OSError, subprocess.SubprocessError, ValueError, KeyError, TypeError, OverflowError)


def firmware():
    try:
        raw = subprocess.check_output(["vcgencmd", "get_throttled"], timeout=0.6,
                                      text=True, stderr=subprocess.DEVNULL)
        match = re.fullmatch(r"throttled=0x([0-9a-fA-F]{1,8})", raw.strip())
        if match:
            flags = int(match[1], 16)
            return bool(flags & 1), bool(flags & 0x10000), "firmware"
    except ERRORS:
        pass
    return None, False, "unavailable"


def read_voltage(root=Path("/sys/class/hwmon")):
    for dev in root.glob("hwmon*"):
        try:
            if (dev / "name").read_text().strip() == "rpi_volt":
                alarm = (dev / "in0_lcrit_alarm").read_text().strip()
                if alarm in ("0", "1"):
                    return alarm == "1", False, "hwmon"
        except ERRORS:
            continue
    return firmware()


def kernel_events():
    cmd = ["journalctl", "-k", "-b", "-q", "--no-pager", "-o", "json",
           "--output-fields=MESSAGE"]
    result = subprocess.run(cmd + ["-n", str(LIMIT), "--grep",
                            "(?i)under.?voltage detected|voltage normali[sz]ed"],
                            text=True, capture_output=True, timeout=4,
                            env={**os.environ, "LC_ALL": "C"})
    warnings = result.stderr.splitlines()
    if result.returncode not in (0, 1) or any(
            not (line.startswith("Journal file ") and "is truncated, ignoring file" in line)
            for line in warnings):
        raise ValueError(result.stderr.strip() or f"journalctl exit {result.returncode}")
    if not result.stdout.strip():
        # An inaccessible kernel log must never count as a clean boot.
        if not subprocess.check_output(cmd + ["-n", "1"], timeout=2,
                                       stderr=subprocess.DEVNULL).strip():
            raise ValueError("no kernel access")
    events = []
    for line in result.stdout.splitlines()[-LIMIT:]:
        row = json.loads(line)
        when = int(row["__REALTIME_TIMESTAMP"]) // 1000
        kind = "low" if "detected" in row["MESSAGE"].lower() else "normal"
        events.append([when, kind, "kernel"])
    return events, not warnings


class Power:
    def __init__(self):
        self.next_scan = 0
        self.kernel = []
        self.samples = []
        self.last = None
        self.seen = False
        self.readable = False
        self.partial = False
        self.error = ""

    def sample(self):
        low, sticky, sensor = read_voltage()
        if low is not None:
            if low != self.last and (low or self.last is True):
                self.samples.append([time.time_ns() // 1000000,
                                     "low" if low else "normal", "sample"])
                self.samples = self.samples[-LIMIT:]
                self.next_scan = 0
            self.last = low
        if time.monotonic() >= self.next_scan:
            try:
                self.kernel, complete = kernel_events()
                self.readable = True
                self.partial = not complete
                self.error = ""
            except ERRORS as exc:
                self.readable = False
                self.error = str(exc)
            self.next_scan = time.monotonic() + 20
        self.seen |= bool(low or sticky or self.kernel)
        return dict(now="unknown" if low is None else "low" if low else "normal",
                    sensor=sensor, seen="yes" if self.seen else
                    "none recorded" if self.readable else "unknown",
                    journal="unavailable" if not self.readable else
                    "partial" if self.partial else "available",
                    events=json.dumps(self.kernel, separators=(",", ":")),
                    samples=json.dumps(self.samples, separators=(",", ":")))

    def diagnostic(self, status):
        data = self.sample()
        if data["now"] == "low":
            level, message = status.ERROR, "Undervoltage detected"
        elif data["now"] == "unknown":
            level, message = status.WARN, "Voltage unavailable"
        elif data["seen"] == "yes":
            level, message = status.WARN, "Undervoltage this boot"
        elif not self.readable:
            level, message = status.WARN, "Voltage history unavailable"
        elif self.partial:
            level, message = status.WARN, "Voltage history partial"
        else:
            level, message = status.OK, "No undervoltage recorded"
        return "power", level, message, data


if __name__ == "__main__":
    power = Power()
    data = power.sample()
    if power.error:
        print("Journal scan failed:", power.error)
    for key in ("events", "samples"):
        for event in json.loads(data.pop(key)):
            print(datetime.fromtimestamp(event[0] / 1000, timezone.utc), *event[1:])
    print(data)
