#!/usr/bin/python3 -I
"""Forced SSH command for the independent, unprivileged diagnostics account."""

import os
import socket
import subprocess
from pathlib import Path


ROLES = {
    "sparxpi": ("base", "description", "guard", "health"),
    "sparxpi4": ("lidar", "camera", "health"),
}
PROPERTIES = "Id,LoadState,ActiveState,SubState,UnitFileState,MainPID,NRestarts"
ENV = {"PATH": "/usr/bin:/bin", "LC_ALL": "C", "SYSTEMD_COLORS": "0"}


def command_for(host, request):
    roles = ROLES.get(host, ())
    if not roles:
        return None
    units = [f"sparx-{role}.service" for role in roles]
    if request == "status":
        return ["/usr/bin/systemctl", "--no-pager", "show", f"--property={PROPERTIES}", *units]
    if request == "voltage":
        return ["/usr/bin/journalctl", "--no-pager", "--boot", "--dmesg",
                "--utc", "--output=short-iso-precise", "--lines=80",
                "--grep=(?i)under.?voltage detected|voltage normali[sz]ed"]
    if request == "usb":
        return ["/usr/bin/lsusb"]
    if request == "serial":
        return ["/usr/bin/ls", "-l", "--", "/dev/serial/by-id"]
    for role, unit in zip(roles, units):
        if request == f"journal {role}":
            return ["/usr/bin/journalctl", "--no-pager", "--quiet", "--boot",
                    "--lines=40", "--output=short-iso", "--unit", unit]
    return None


def main():
    request = os.environ.get("SSH_ORIGINAL_COMMAND", "")
    host = socket.gethostname()
    if request == "revision" and host in ROLES:
        # An administrator may publish a reviewed release identifier here.
        # Never traverse an operator's checkout from the SSH account.
        try:
            with Path("/etc/sparx-diagnostics/revision").open(encoding="ascii") as stream:
                revision = stream.read(42).strip()
        except (OSError, UnicodeError):
            revision = ""
        if len(revision) != 40 or any(char not in "0123456789abcdef" for char in revision):
            print("Deployed revision unavailable")
            return 1
        print(revision)
        return 0
    command = command_for(host, request)
    if command is None:
        print("Diagnostic command denied")
        return 2
    try:
        return subprocess.run(command, stdin=subprocess.DEVNULL, env=ENV, timeout=6).returncode
    except (OSError, subprocess.TimeoutExpired):
        print("Diagnostic command unavailable")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
