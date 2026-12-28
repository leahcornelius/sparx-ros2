"""Log what the guard does while someone else drives. Never sends control.

Prints a line each time the state changes. While the robot is driving, press
Enter just before you cause a fault. It then reports how long the ESP32 took to
report neutral, including your own delay. NEUTRAL is the only passing result.
Ctrl-C ends it.
"""
import select
import sys
import time

from deployment.watch_neutral import connect, frames, pi3

SHOWN = ("owner", "armed", "stop", "output", "feedback", "failsafe", "reason", "error")


def log(states, pressed, clock=time.monotonic):
    start, last, mark, moved = clock(), None, None, None
    try:
        for state in states:
            now = clock()
            view = {key: state[key] for key in SHOWN}
            output = state["feedback"]
            driving = output is not None and output != [0, 0]
            if pressed():
                if driving:
                    mark = now
                    print(f"{now - start:8.2f}  MARK, output {output}", flush=True)
                else:
                    mark = None
                    when = ("it has not driven yet" if moved is None else
                            f"its last output was {now - moved:.2f} s earlier")
                    print(f"{now - start:8.2f}  NO RESULT: the robot was not driving when "
                          f"you pressed Enter, {when}. Repeat the check", flush=True)
            if driving:
                moved = now
            if view != last:
                print(f"{now - start:8.2f}  {view}", flush=True)
                last = view
            if mark is not None and output == [0, 0]:
                print(f"{now - start:8.2f}  NEUTRAL {now - mark:.2f} s after the mark",
                      flush=True)
                mark = None
    finally:
        if mark is not None:
            print("NO RESULT: neutral was never reported after the last mark", flush=True)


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
