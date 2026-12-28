"""The only authority allowed to issue DRV. All timeouts use the writer clock."""

import json
import math
import os
import secrets
import sys
import tempfile
import time
from dataclasses import dataclass
from pathlib import Path

FRESH = 0.150
LEASE = 0.210
TICK = 0.020
ZERO = (0, 0)
DISARM_UNKNOWN = "Disarm unconfirmed · check ESP link"
CONFIRM = "ALLOW VERIFIED BOOT"


@dataclass(frozen=True)
class Calibration:
    invert_throttle: bool = False
    invert_steering: bool = False
    max_linear_x: float = 0.5
    max_angular_z: float = 1.5
    max_throttle_cmd: int = 1000
    max_steering_cmd: int = 1000
    linear_deadzone: float = 0.01
    angular_deadzone: float = 0.01
    esp_max_throttle_us: int = 500
    esp_max_steer_us: int = 500

    def __post_init__(self):
        for k, v in vars(self).items():
            if k.startswith("invert"):
                valid = type(v) is bool
            elif k.endswith("_us"):
                valid = type(v) is int and 20 <= v <= 500
            elif k.endswith("_cmd"):
                valid = type(v) is int and 1 <= v <= 1000
            else:
                valid = (
                    type(v) in (int, float)
                    and 0 <= v <= 10
                    and (k.endswith("deadzone") or v > 0)
                )
            if not valid:
                raise ValueError("Invalid calibration: " + k)

    def convert(self, x, z):
        def axis(val, dead, scale, maximum, invert, limit):
            if abs(val) < dead:
                return 0
            return round(
                max(-limit, min(limit, val / scale)) * maximum * (-1 if invert else 1)
            )

        return (
            axis(
                x,
                self.linear_deadzone,
                self.max_linear_x,
                self.max_throttle_cmd,
                self.invert_throttle,
                1.0,
            ),
            axis(
                z,
                self.angular_deadzone,
                self.max_angular_z,
                self.max_steering_cmd,
                self.invert_steering,
                0.6,
            ),
        )


def parse_status(line, cfg):
    fields = line.split()
    if len(fields) != 15 or fields[0] != "STATUS":
        raise OSError("Missing STATUS")
    ms, armed, fail, t, s, rc1, rc2, age, *settings = map(int, fields[1:])
    if settings != [300, cfg.esp_max_throttle_us, cfg.esp_max_steer_us, 0, 0, 0]:
        raise OSError("ESP configuration mismatch")
    if (
        armed not in (0, 1)
        or fail not in (0, 1)
        or not (0 <= ms <= 4294967295 and 0 <= age <= 4294967295)
    ):
        raise OSError("Invalid STATUS")
    if any(abs(v) > 1000 for v in (t, s)) or (rc1, rc2) != (
        1500 + int(t * settings[1] / 1000),
        1500 + int(s * settings[2] / 1000),
    ):
        raise OSError("Pulse mismatch")
    return dict(ms=ms, armed=bool(armed), failsafe=bool(fail), output=(t, s), age=age)


class Guard:
    def __init__(
        self,
        peer,
        path: Path,
        clock=time.monotonic,
        cfg=Calibration(),
        *,
        simulation=False,
    ):
        self.cfg, self.peer, self.clock, self.path = cfg, peer, clock, path
        self.owner = None
        self.until = 0
        self.held = self.neutral = self.armed = False
        self.output = ZERO
        self.feedback = None
        self.at = -math.inf
        self.reason = "Manual arming required"
        self.seq = 0
        self.last_ms = None
        self.last_status = -math.inf
        self.events = []
        self.log_after = -math.inf
        self.failed_storage = False
        self.simulation = simulation
        self.policy = dict(stop=not simulation, require_arming_after_boot=True, boot="")
        if path.exists():
            policy = json.loads(path.read_text())
            if set(policy) != set(self.policy) or any(
                type(policy[k]) != type(v) for k, v in self.policy.items()
            ):
                raise ValueError("Invalid persistent interlock")
            self.policy = policy
        self.halt("Manual arming required")
        if not self.policy["require_arming_after_boot"]:
            self.reason = "Boot eligibility unverified · manual arm required"

    def persist(self, **changes):
        updated = {**self.policy, **changes}
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(
            dir=self.path.parent, mode="w", delete=False
        ) as f:
            json.dump(updated, f)
            f.flush()
            os.fsync(f.fileno())
        os.replace(f.name, self.path)
        fd = os.open(self.path.parent, os.O_DIRECTORY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)
        self.policy = updated

    def exchange(self, command="", args="", expected=None, *, shutdown=False):
        start = self.clock()
        try:
            self._exchange(start, command, args, expected, shutdown)
        except (OSError, ValueError) as exc:
            self.record(start, command, args, str(exc))
            raise
        if getattr(self.peer, "skipped", 0) or self.events:
            self.record(start, command, args, "verified")
            if command in ("ARM", "DRV") and args != "0":
                self.report()

    def record(self, start, command, args, result):
        self.events.append(dict(
            op=("ARM " + args if command == "ARM" else command or "STATUS"),
            seq=self.seq if command else None, result=result[:120],
            elapsed_ms=round(1000 * (self.clock() - start), 2),
            skipped=getattr(self.peer, "skipped", 0),
            replies=list(getattr(self.peer, "trace", ())),
        ))
        self.events = self.events[-6:]

    def report(self):
        # Never put journal I/O between a failed command and emergency disarm.
        events, self.events = self.events, []
        if events and (self.clock() >= self.log_after or any(
            e["op"] in ("ARM 1", "DRV") for e in events
        )):
            self.log_after = self.clock() + 5
            try:
                print("ESP exchange " + json.dumps(events), file=sys.stderr, flush=True)
            except OSError:
                pass

    def _exchange(self, start, command, args, expected, shutdown):
        line = None
        if command:
            self.seq += 1
            line = f"{command} {self.seq} {args}".strip()
        if shutdown:
            if (command, args) not in (("STOP", ""), ("ARM", "0")):
                raise ValueError("Only stop and disarm may use shutdown timing")
            ack, status = self.peer.exchange(line, timeout=0.15, target=f"OK {self.seq}")
        else:
            ack, status = self.peer.exchange(line)
        if line and ack != f"OK {self.seq}":
            raise OSError("Missing ESP acknowledgement")
        fb = parse_status(status, self.cfg)
        if self.clock() - start > (0.16 if shutdown else 0.05):
            raise OSError("Stale response")
        if self.last_ms is not None and fb["ms"] < self.last_ms:
            raise OSError("ESP clock moved backwards")
        if fb["ms"] == self.last_ms and start - self.last_status > 0.025:
            raise OSError("Frozen STATUS clock")
        self.last_status = start
        self.last_ms = fb["ms"]
        if expected is not None and (fb["armed"], fb["output"]) != expected:
            raise OSError(f"Unexpected motor state: armed={fb['armed']} output={fb['output']}")
        if fb["failsafe"] or (fb["armed"] and fb["age"] > 210):
            raise OSError("Failsafe or expired motor command")
        self.feedback, self.at = fb, start

    def revoke(self, reason):
        self.owner = None
        self.held = self.armed = self.neutral = False
        self.output = ZERO
        self.reason = reason
        self.feedback = None

    def shutdown(self):
        """Called only after the listener and client commands have been fenced."""
        self.revoke("Shutting down")
        for attempt in range(1, 4):
            complete = True
            for cmd, arg, expected in (("STOP", "", None), ("ARM", "0", (False, ZERO))):
                start = self.clock()
                try:
                    self.exchange(cmd, arg, expected, shutdown=True)
                    fb = self.feedback
                    if fb["output"] != ZERO:
                        raise OSError(f"Non-neutral output {fb['output']}")
                    result = f"OK armed={fb['armed']} output={fb['output']} ms={fb['ms']}"
                except (OSError, ValueError) as exc:
                    complete = False
                    self.feedback = None
                    result = f"{type(exc).__name__}: {exc}"
                elapsed = (self.clock() - start) * 1000
                print(f"Shutdown {attempt}/3 {cmd} {self.seq} {arg}: {result} ({elapsed:.1f} ms)",
                      file=sys.stderr, flush=True)
            self.report()
            if self.failed_storage:
                print("Shutdown: interlock storage fault", file=sys.stderr, flush=True)
                return False
            if complete and self.info(None)["confirmed"]:
                return True
        return False

    def halt(self, reason):
        self.revoke(reason)
        try:
            self.exchange("STOP")
        except (OSError, ValueError):
            pass  # Recorded above. Always attempt disarm.
        try:
            self.exchange("ARM", "0", (False, ZERO))
        except (OSError, ValueError):
            self.feedback = None
            self.reason = DISARM_UNKNOWN
            self.at = self.clock()
        self.report()

    def tick(self):
        now = self.clock()
        if (self.owner or self.armed) and now >= self.until:
            self.halt("Lease expired · select and claim again")
        elif now - self.at >= 0.10:
            # STATUS carries no sequence. After failed disarm require a new
            # sequenced neutral disarm before trusting untagged polls again.
            if self.feedback is None:
                self.halt(DISARM_UNKNOWN)
                return
            if self.owner and now - self.at > LEASE:
                self.halt("Stale feedback")
                return
            try:
                self.exchange(expected=(self.armed, self.output))
            except (OSError, ValueError):
                self.at = now
                self.halt("Feedback lost or unexpected · authority revoked")

    def verified_boot(self, boot_id):
        # Only the isolated simulator has evidence of an intentional fresh boot.
        if (
            not self.simulation
            or not boot_id
            or self.policy["boot"] == boot_id
            or self.owner
        ):
            return
        self.persist(boot=boot_id)
        if (
            not self.policy["require_arming_after_boot"]
            and not self.policy["stop"]
            and self.feedback
            and not self.armed
            and self.output == ZERO
            and self.clock() - self.at < FRESH
        ):
            self.exchange("ARM", "1", (True, ZERO))
            self.armed = True
            self.until = self.clock() + LEASE
            self.reason = "Verified simulated boot · neutral only"

    def info(self, client):
        age = self.clock() - self.at
        fb = self.feedback if age < LEASE else None
        confirmed = bool(
            not self.failed_storage and fb and not fb["armed"] and fb["output"] == ZERO
        )
        reason = self.reason
        if reason == DISARM_UNKNOWN and confirmed:
            reason = "ESP feedback restored · disarmed and neutral"
        return dict(
            owner=self.owner[:6] if self.owner else None,
            mine=self.owner == client,
            armed=fb["armed"] if fb else None,
            failsafe=fb["failsafe"] if fb else None,
            age=round(age * 1000) if fb else None,
            output=self.output if fb else None,
            feedback=fb["output"] if fb else None,
            neutral=self.neutral,
            held=self.held,
            stop=self.policy["stop"],
            storageFault=self.failed_storage,
            confirmed=confirmed,
            manual=self.policy["require_arming_after_boot"],
            reason=reason,
        )

    def handle(self, client, msg):
        self.tick()
        action = msg.get("action")
        if action == "stop":
            self.policy["stop"] = True
            self.halt("Software stop requested")
            try:
                self.persist(stop=True)
                self.failed_storage = False
            except OSError:
                self.failed_storage = True
                self.reason = (
                    "Stop persistence failed · isolate power and inspect storage"
                )
                raise ValueError(self.reason) from None
            return
        if action == "release":
            if client == self.owner:
                self.halt("Control released")
            return
        if action == "watch":
            return
        if (
            action == "reset"
            and self.policy["stop"]
            and msg.get("confirm") == "RESET STOP"
        ):
            if (
                self.failed_storage
                or self.owner is not None
                or self.armed
                or self.output != ZERO
                or self.clock() - self.at >= FRESH
                or not self.info(client)["confirmed"]
            ):
                raise ValueError("Verify disarm first")
            self.persist(stop=False)
            self.reason = "Reset · claim and arm separately"
            return
        if self.policy["stop"]:
            raise ValueError("Software stop latched")
        if not self.feedback:
            raise ValueError("No verified feedback")
        if action == "policy" and not self.owner and not self.armed:
            manual = msg.get("manual")
            if type(manual) != bool or (not manual and msg.get("confirm") != CONFIRM):
                raise ValueError("Confirm boot policy")
            self.persist(require_arming_after_boot=manual)
            self.reason = (
                "Manual arm required" if manual else "Manual until verified fresh boot"
            )
            return
        if action == "boot" and self.simulation and not self.owner:
            self.halt("Simulated boot · manual arm required")
            self.verified_boot(secrets.token_hex(12))
            return
        if action == "claim" and not self.owner and not self.armed:
            self.owner = client
            self.neutral = False
            self.until = self.clock() + LEASE
            self.reason = "Centre sticks and release hold"
            return
        if self.owner != client:
            raise ValueError(
                "Another operator owns control" if self.owner else "Claim control first"
            )
        if action not in ("input", "arm"):
            raise ValueError("Release before changing settings")
        x, z, hold = msg.get("x"), msg.get("z"), msg.get("hold")
        if type(hold) != bool or any(
            type(v) not in (int, float) or not -limit <= v <= limit
            for v, limit in ((x, 0.5), (z, 0.9))
        ):
            self.halt("Invalid input")
            raise ValueError("Invalid twist")
        prior_neutral = self.neutral
        centered = x == z == 0
        if not hold:
            self.neutral = centered
            self.held = False
        self.until = self.clock() + LEASE
        if action == "arm" and (
            self.armed or hold or not centered or not prior_neutral
        ):
            self.halt("Rejected arm · claim at neutral")
            raise ValueError("Release hold and centre sticks to arm")
        try:
            if action == "arm":
                self.exchange("ARM", "1", (True, ZERO))
                self.armed = True
                self.neutral = False
                self.reason = "Centre sticks and release hold"
                return
            if not self.armed:
                self.reason = (
                    "Ready to arm"
                    if self.neutral and not hold
                    else "Release hold and centre sticks"
                )
                if hold:
                    self.neutral = False
                return
            if hold and self.neutral:
                self.held = True
                self.neutral = False
            output = self.cfg.convert(x, z) if hold and self.held else ZERO
            self.exchange("DRV", f"{output[0]} {output[1]}", (True, output))
            self.output = output
            self.reason = (
                "Hold active"
                if self.held
                else "Hold to drive"
                if self.neutral
                else "Release hold and centre sticks"
            )
        except (OSError, ValueError):
            self.halt("ESP command unconfirmed")
            raise ValueError(self.reason) from None


class Channel:
    """One authenticated connection. One random challenge in flight, never a command queue."""

    def __init__(self, guard):
        self.guard = guard
        self.client = secrets.token_hex(16)
        self.seq = 0
        self.nonce = None

    def challenge(self, error=""):
        self.guard.tick()
        self.at = self.guard.clock()
        self.nonce = secrets.token_hex(16)
        return dict(
            **self.guard.info(self.client),
            nonce=self.nonce,
            seq=self.seq + 1,
            error=error,
        )

    def accept(self, msg):
        valid = (
            self.nonce
            and msg.get("nonce") == self.nonce
            and type(msg.get("seq")) == int
            and msg["seq"] == self.seq + 1
            and self.guard.clock() - self.at < FRESH
        )
        self.nonce = None
        # A late stop still counts, whoever owns control. It can only remove motion.
        if not valid and msg.get("action") != "stop":
            self.close()
            raise ValueError("Expired or repeated input")
        if valid:
            self.seq += 1
        self.guard.handle(self.client, msg)

    def close(self):
        if self.guard.owner == self.client:
            self.guard.halt("Controller disconnected")
