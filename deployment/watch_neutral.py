"""Read-only commissioning observer. Never claims, resets or sends control."""
import json
from pathlib import Path
import socket
import sys
import time

from pi_guard.transport import context


def connect(folder, host, port=9443):
    sock = socket.create_connection((host, port), timeout=3)
    try:
        tls = context(folder).wrap_socket(sock, server_hostname=host)
    except BaseException:
        sock.close()
        raise
    tls.settimeout(.5)
    return tls


def pi3():
    folder = Path.home() / ".config/sparx-guard"
    host = (folder / "host").read_text().strip()
    if host != "192.168.0.178":
        raise ValueError("Check Pi 3 destination")
    return folder, host


def frames(tls):
    """Yield each guard state, then answer it with a watch that asks for nothing."""
    with tls.makefile("rb") as stream:
        while True:
            state = json.loads(stream.readline(2048))
            yield state
            reply = dict(action="watch", seq=state["seq"], nonce=state["nonce"])
            tls.sendall(json.dumps(reply).encode() + b"\n")


def watch(duration):
    if not 1 <= duration <= 86400:
        raise ValueError("Duration must be 1..86400 seconds")
    count = worst = 0
    with connect(*pi3()) as tls:
        start = report = time.monotonic()
        states = frames(tls)
        while True:
            try:
                state = next(states)
            except (ValueError, OSError) as exc:
                raise SystemExit(f"Watch interrupted after {count} frames: {exc}") from exc
            now = time.monotonic()
            view = {key: state[key] for key in (
                "owner", "armed", "confirmed", "feedback", "output", "stop",
                "storageFault", "age", "failsafe", "reason", "error", "manual")}
            if not (state["owner"] is None and state["armed"] is False
                    and state["confirmed"] is True and state["failsafe"] is False
                    and state["feedback"] == state["output"] == [0, 0]
                    and state["storageFault"] is False and not state["error"]
                    and 0 <= state["age"] < 150):
                raise SystemExit(f"STOP verification: {view}")
            count += 1
            worst = max(worst, state["age"])
            finished = now - start >= duration
            if now >= report or finished:
                print(tls.version(), round(now-start, 1), count, "max_age_ms", worst, view, flush=True)
                report = now + 60
            if finished:
                return


if __name__ == "__main__":
    try:
        watch(int(sys.argv[1]))
    except OSError as exc:
        raise SystemExit(f"Watch connection failed: {exc}") from exc
