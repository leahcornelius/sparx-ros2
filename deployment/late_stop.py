"""Send one software stop that arrives late, as if the network were slow.

This can only stop the robot. It never claims, arms, drives or resets.
"""
import json
import sys
import time

from deployment.watch_neutral import connect, pi3


def late_stop(tls, delay_ms):
    """Answer one challenge late, then return the guard's next state.

    Refuses unless the robot is driving, because otherwise the stop proves nothing.
    """
    with tls.makefile("rb") as stream:
        state = json.loads(stream.readline(2048))
        if state["stop"] or not state["armed"] or state["feedback"] in (None, [0, 0]):
            raise SystemExit("NO RESULT: hold a drive command in Studio, with the software "
                             "stop reset, then run this again. Nothing was sent")
        time.sleep(delay_ms / 1000)
        reply = dict(action="stop", seq=state["seq"], nonce=state["nonce"])
        tls.sendall(json.dumps(reply).encode() + b"\n")
        return json.loads(stream.readline(2048))


def main():
    delay = int(sys.argv[1])
    # The guard drops a connection that stays silent for 350 ms.
    if not 0 <= delay <= 300:
        raise SystemExit("Delay must be 0..300 ms")
    with connect(*pi3()) as tls:
        state = late_stop(tls, delay)
    print({key: state[key] for key in ("stop", "owner", "armed", "feedback", "reason", "error")})
    if not (state["stop"] is True and state["owner"] is None and state["armed"] is False
            and state["feedback"] == [0, 0]):
        raise SystemExit("FAIL: the late stop did not stop the robot. Use the E-stop")
    print(f"PASS: a stop {delay} ms late still disarmed and latched")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError) as exc:
        raise SystemExit(f"FAIL: {exc}") from exc
