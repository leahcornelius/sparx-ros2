"""Log what the guard does while someone else drives. Never sends control.

Prints a line each time the state changes. Press Enter at the moment you cause a
fault, and it reports how long the ESP32 took to report neutral. Allow about
0.3 s for your own reaction. Ctrl-C ends it.
"""
import select
import sys
import time

from deployment.watch_neutral import connect, frames, pi3

SHOWN = ("owner", "armed", "stop", "output", "feedback", "failsafe", "reason", "error")


def log(states, pressed, clock=time.monotonic):
    start, last, mark = clock(), None, None
    for state in states:
        now = clock()
        view = {key: state[key] for key in SHOWN}
        if pressed():
            mark = now
            print(f"{now - start:8.2f}  MARK, output {state['feedback']}", flush=True)
        if view != last:
            print(f"{now - start:8.2f}  {view}", flush=True)
            last = view
        if mark is not None and state["feedback"] == [0, 0]:
            print(f"{now - start:8.2f}  NEUTRAL {now - mark:.2f} s after the mark", flush=True)
            mark = None


def enter_pressed():
    if select.select([sys.stdin], [], [], 0)[0]:
        return bool(sys.stdin.readline())
    return False


if __name__ == "__main__":
    begin = time.monotonic()
    try:
        with connect(*pi3()) as tls:
            begin = time.monotonic()
            log(frames(tls), enter_pressed)
    except KeyboardInterrupt:
        pass
    except (OSError, ValueError) as exc:
        raise SystemExit(f"{time.monotonic() - begin:8.2f}  LINK LOST: {exc}") from exc
