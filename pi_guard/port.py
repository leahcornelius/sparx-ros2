"""Refuse to share the ESP32 serial port.

The guard's exclusive lock stops other accounts from opening the port later, but never
root. This finds the programs that already have it open. Only root can see every process, so the service runs this file
as root before it starts. It is standalone so that nothing else runs with those rights.
"""

import os
import stat
import sys
from pathlib import Path

DEVICE = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"


def holders(rdev, proc=Path("/proc")):
    """Return the other processes with this device open, and how many were unreadable."""
    found, hidden = [], 0
    for entry in proc.glob("[0-9]*"):
        if int(entry.name) == os.getpid():
            continue
        try:
            for fd in (entry / "fd").iterdir():
                try:
                    info = fd.stat()
                except OSError:
                    continue  # Closed while looking.
                if stat.S_ISCHR(info.st_mode) and info.st_rdev == rdev:
                    name = (entry / "comm").read_text().strip()
                    found.append(f"{name} (PID {entry.name})")
                    break
        except PermissionError:
            hidden += 1
        except (FileNotFoundError, ProcessLookupError):
            continue  # Exited while looking.
    return found, hidden


def require_free(rdev, *, complete=False):
    found, hidden = holders(rdev)
    if found:
        raise RuntimeError("Serial port already in use by " + ", ".join(found))
    if complete and hidden:
        raise RuntimeError(f"Could not check {hidden} processes for the serial port")


if __name__ == "__main__":
    try:
        require_free(os.stat(DEVICE).st_rdev, complete=True)
    except (OSError, RuntimeError) as exc:
        sys.exit(f"Guard not started: {exc}")
