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
RAMP_GAP = 0.100  # A late message earns no more ramp than this many seconds.
VOLTAGE_POLL = 0.250
CLOCK_SLACK = 250  # ms. More than the longest exchange, 160 ms.
ZERO = (0, 0)
DISARM_UNKNOWN = "Disarm unconfirmed · check ESP link"
ESP_RESTARTED = "ESP32 restarted · restart the guard"
VOLTAGE_LOW = "Pi voltage low · arming blocked"
CONFIRM = "ALLOW VERIFIED BOOT"


class EspRestarted(OSError):
    pass


def log(text):
    """A broken log must never stop the guard from disarming."""
    try:
        print(text, file=sys.stderr, flush=True)
    except (OSError, ValueError):
        pass


@dataclass(frozen=True)
class Limits:
    """Operator limits. Percentages are of the full ESP32 command range.

    The kernel refreshes the Pi's alarm every 2 s and reports any dip since the last
    refresh. One short dip therefore shows as an alarm of up to 4 s, so the default
    stop time of 5 s needs low voltage in three refreshes in a row.

    Throttle and steering rise equally fast by default. A motor driver that mixes them
    then never turns the inner track backwards at the start of a gentle turn.
    """

    max_throttle_percent: float = 100
    throttle_rise_percent_per_s: float = 200
    steering_rise_percent_per_s: float = 200
    undervoltage_stop_s: float = 5

    def __post_init__(self):
        bounds = dict(
            max_throttle_percent=(1, 100),
            throttle_rise_percent_per_s=(10, 5000),
            steering_rise_percent_per_s=(10, 5000),
            undervoltage_stop_s=(0.5, 60),
        )
        for k, v in vars(self).items():
            low, high = bounds[k]
            if type(v) not in (int, float) or not low <= v <= high:
                raise ValueError(f"Invalid limit: {k} must be {low} to {high}")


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
        limits=Limits(),
        voltage=None,
    ):
        self.cfg, self.peer, self.clock, self.path = cfg, peer, clock, path
        self.limits = limits
        self.voltage = voltage  # Returns True for low, False for normal, None if unknown.
        self.voltage_due = -math.inf
        self.voltage_known = False
        self.low_since = None
        self.owner = self.last_owner = None
        self.until = 0
        self.held = self.neutral = self.armed = False
        self.output = ZERO
        self.driven_at = -math.inf
        self.ramping = False
        self.esp_restarted = False
        self.restart_signs = 0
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
            self.esp_restarted |= isinstance(exc, EspRestarted)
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
            log("ESP exchange " + json.dumps(events))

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
        self.check_restart(status, start)
        fb = parse_status(status, self.cfg)
        if self.clock() - start > (0.16 if shutdown else 0.05):
            raise OSError("Stale response")
        if fb["ms"] == self.last_ms and start - self.last_status > 0.025:
            raise OSError("Frozen STATUS clock")
        self.last_status = start
        self.last_ms = fb["ms"]
        if expected is not None and (fb["armed"], fb["output"]) != expected:
            raise OSError(f"Unexpected motor state: armed={fb['armed']} output={fb['output']}")
        if fb["failsafe"] or (fb["armed"] and fb["age"] > 210):
            raise OSError("Failsafe or expired motor command")
        self.feedback, self.at = fb, start

    def check_restart(self, status, start):
        """A restarted ESP32 is neutral but has lost its settings, so never trust it again."""
        fields = status.split()
        if self.last_ms is not None and len(fields) == 15 and fields[0] == "STATUS":
            step = int(fields[1]) - self.last_ms
            elapsed = 1000 * (start - self.last_status)
            # A damaged number must not become the clock that good replies are judged by.
            if step > 1.001 * elapsed + CLOCK_SLACK:
                raise OSError("ESP clock jumped forwards")
            if -CLOCK_SLACK <= step < 0:
                raise OSError("ESP clock moved backwards")
            backwards = step < 0
            if backwards or fields[9:12] != [
                "300", str(self.cfg.esp_max_throttle_us), str(self.cfg.esp_max_steer_us)
            ]:
                # One damaged line can look like this, so wait for a second.
                self.restart_signs += 1
                if self.restart_signs > 1:
                    raise EspRestarted("ESP clock or settings were reset")
                if backwards:
                    raise OSError("ESP clock moved backwards")
            else:
                self.restart_signs = 0
        if self.esp_restarted:
            raise EspRestarted("ESP32 restarted earlier")

    def revoke(self, reason):
        if self.owner:
            self.last_owner = self.owner
        self.owner = None
        self.held = self.armed = self.neutral = self.ramping = False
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
                log(f"Shutdown {attempt}/3 {cmd} {self.seq} {arg}: {result} ({elapsed:.1f} ms)")
            self.report()
            if complete and self.disarmed():
                break
        if self.failed_storage:
            log("Shutdown: interlock storage fault")
            return False
        return complete and self.disarmed()

    def disarmed(self):
        fb = self.feedback if self.clock() - self.at < LEASE else None
        return bool(fb and not fb["armed"] and fb["output"] == ZERO)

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
            self.reason = ESP_RESTARTED if self.esp_restarted else DISARM_UNKNOWN
            self.at = self.clock()
        self.report()

    def check_voltage(self, now):
        if self.voltage is None or now < self.voltage_due:
            return
        self.voltage_due = now + VOLTAGE_POLL
        low = self.voltage()
        self.voltage_known = low is not None
        # If the reading is lost during an alarm, assume that the alarm continues.
        if low is False:
            self.low_since = None
        elif low and self.low_since is None:
            self.low_since = now

    def tick(self):
        now = self.clock()
        self.check_voltage(now)
        if (self.owner or self.armed) and now >= self.until:
            self.halt("Lease expired · select and claim again")
        elif (
            self.armed
            and self.low_since is not None
            and now - self.low_since >= self.limits.undervoltage_stop_s
        ):
            self.halt(
                f"Stopped · Pi voltage low for {self.limits.undervoltage_stop_s:g} s"
                " · check the supply"
            )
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
            and self.low_since is None
        ):
            self.exchange("ARM", "1", (True, ZERO))
            self.armed = True
            self.until = self.clock() + LEASE
            self.reason = "Verified simulated boot · neutral only"

    def info(self, client):
        age = self.clock() - self.at
        fb = self.feedback if age < LEASE else None
        confirmed = not self.failed_storage and self.disarmed()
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
            ramping=self.ramping,
            maxThrottle=self.limits.max_throttle_percent,
            voltage=(
                "low"
                if self.low_since is not None
                else "normal"
                if self.voltage_known
                else "unknown"
            ),
            espRestarted=self.esp_restarted,
        )

    def limit(self, target):
        """Cap throttle and ramp each axis away from zero. Never slow a move towards zero."""
        elapsed = max(0, min(RAMP_GAP, self.clock() - self.driven_at))
        cap = round(self.cfg.max_throttle_cmd * self.limits.max_throttle_percent / 100)
        target = (max(-cap, min(cap, target[0])), target[1])

        def ramp(value, current, rise):
            if value * current < 0:
                return 0  # Reversing passes through zero, then ramps up again.
            step = round(rise * 10 * elapsed)
            return max(-abs(current) - step, min(abs(current) + step, value))

        output = (
            ramp(target[0], self.output[0], self.limits.throttle_rise_percent_per_s),
            ramp(target[1], self.output[1], self.limits.steering_rise_percent_per_s),
        )
        return output, output != target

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
        if self.esp_restarted:
            raise ValueError(ESP_RESTARTED)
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
            self.last_owner = None
            self.neutral = False
            self.until = self.clock() + LEASE
            self.reason = "Centre sticks and release hold"
            return
        if self.owner != client:
            if self.owner:
                raise ValueError("Another operator owns control")
            # Tell the operator who just lost control why, not only that it is gone.
            raise ValueError(
                self.reason if client == self.last_owner else "Claim control first"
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
        if action == "arm" and self.low_since is not None:
            raise ValueError(VOLTAGE_LOW)
        try:
            if action == "arm":
                self.exchange("ARM", "1", (True, ZERO))
                self.armed = True
                self.driven_at = self.clock()
                self.neutral = False
                self.reason = "Centre sticks and release hold"
                return
            if not self.armed:
                self.reason = (
                    VOLTAGE_LOW
                    if self.low_since is not None
                    else "Ready to arm"
                    if self.neutral and not hold
                    else "Release hold and centre sticks"
                )
                if hold:
                    self.neutral = False
                return
            if hold and self.neutral:
                self.held = True
                self.neutral = False
            now = self.clock()
            output, ramping = ZERO, False
            if hold and self.held:
                output, ramping = self.limit(self.cfg.convert(x, z))
            self.exchange("DRV", f"{output[0]} {output[1]}", (True, output))
            self.output, self.ramping, self.driven_at = output, ramping, now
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
