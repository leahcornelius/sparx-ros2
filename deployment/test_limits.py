"""Throttle, voltage, serial port and restart protection. No device or robot is used."""
import asyncio
import contextlib
import io
import json
import os
import pty
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from pi_guard import port, service
from pi_guard.guard import ESP_RESTARTED, VOLTAGE_LOW, ZERO, Calibration, Guard, Limits

ROOT = Path(__file__).resolve().parents[1]
MESSAGE = 0.05  # Studio sends a command about every 50 ms.


class ESP:
    """Protocol 1.0 behind SerialPeer's interface, with the current firmware's defaults."""

    def __init__(self, now):
        self.now = now
        self.sent = []
        self.late = 0
        self.limits = (500, 500)
        self.boot()
        self.lines = []

    def boot(self):
        self.started = self.now()
        self.armed = False
        self.output = ZERO

    def restart(self, announce=True):
        self.boot()
        self.limits = (200, 200)
        self.lines = ["BOOT"] if announce else []

    def exchange(self, line, *, timeout=0.04, target=None):
        ack = None
        if line:
            self.sent.append(line)
            op, seq, *values = line.split()
            if op == "ARM":
                self.armed = values == ["1"]
            self.output = tuple(map(int, values)) if op == "DRV" and self.armed else ZERO
            ack = "OK " + seq
        if self.late:
            self.late -= 1
            raise OSError("ESP timeout")
        if self.lines:
            self.lines.clear()
            raise service.EspRestarted("ESP32 restarted")
        (t, s), (a, b) = self.output, self.limits
        ms = round((self.now() - self.started) * 1000)
        return ack, (f"STATUS {ms} {int(self.armed)} 0 {t} {s} {1500 + int(t * a / 1000)} "
                     f"{1500 + int(s * b / 1000)} 0 300 {a} {b} 0 0 0")


class Rig(unittest.TestCase):
    limits = Limits()

    def setUp(self):
        self.enterContext(contextlib.redirect_stderr(io.StringIO()))
        self.now = 1.0
        self.low = False
        self.path = Path(self.enterContext(tempfile.TemporaryDirectory())) / "state"
        self.build(self.limits)

    def build(self, limits, cfg=Calibration()):
        self.esp = ESP(lambda: self.now)
        self.now += 0.5
        self.g = Guard(self.esp, self.path, lambda: self.now, cfg, simulation=True,
                       limits=limits, voltage=lambda: self.low)

    def send(self, action="input", x=0, z=0, hold=False, after=MESSAGE):
        self.wait(after)
        self.g.handle("me", dict(action=action, x=x, z=z, hold=hold))
        return self.esp.output

    def wait(self, seconds):
        end = self.now + seconds
        while self.now < end - 1e-9:
            self.now = min(end, self.now + 0.02)
            self.g.tick()

    def arm(self):
        for action in ("claim", "input", "arm", "input"):
            self.send(action)
        self.assertTrue(self.esp.armed)

    def drive(self, seconds, **kw):
        kw = dict(x=0.5, hold=True) | kw
        outputs = [self.send(**kw) for _ in range(round(seconds / MESSAGE))]
        return outputs


class Ramp(Rig):
    def test_full_throttle_takes_half_a_second(self):
        self.arm()
        throttle = [t for t, _ in self.drive(0.6)]
        self.assertEqual(throttle[:3], [100, 200, 300])
        self.assertAlmostEqual((throttle.index(1000) + 1) * MESSAGE, 0.5, delta=MESSAGE)
        self.assertEqual(throttle, sorted(throttle))
        self.assertFalse(self.g.info("me")["ramping"])

    def test_release_and_smaller_commands_are_immediate(self):
        self.arm()
        self.drive(0.6, z=0.9)
        self.assertEqual(self.send(x=0.05, z=0.15, hold=True), (100, 100))
        self.drive(0.6)
        self.assertEqual(self.send(x=0.5, hold=False), ZERO)

    def test_reversing_stops_first_then_ramps(self):
        self.arm()
        self.drive(0.6)
        self.assertEqual(self.send(x=-0.5, hold=True), ZERO)
        self.assertTrue(self.g.info("me")["ramping"])
        self.assertEqual(self.send(x=-0.5, hold=True), (-100, 0))
        self.assertEqual(self.drive(0.6, x=-0.5)[-1], (-1000, 0))

    def test_steering_ramps_and_keeps_its_limit(self):
        self.arm()
        steering = [s for _, s in self.drive(0.4, x=0, z=0.9)]
        self.assertEqual(steering[:7], [100, 200, 300, 400, 500, 600, 600])
        self.assertEqual(self.send(z=-0.9, hold=True), ZERO)

    def test_starting_into_a_turn_does_not_reverse_the_inner_track(self):
        self.arm()
        for t, s in self.drive(0.6, x=0.25, z=0.45):
            self.assertGreaterEqual(t, s)
        self.assertEqual(self.esp.output, (500, 300))

    def test_each_axis_uses_its_own_setting(self):
        self.build(Limits(throttle_rise_percent_per_s=100, steering_rise_percent_per_s=400))
        self.arm()
        self.assertEqual(self.send(x=0.5, z=0.9, hold=True), (50, 200))

    def test_steering_stop_does_not_wait_for_a_throttle_rise(self):
        self.arm()
        self.drive(0.4, x=0, z=0.9)
        self.assertEqual(self.send(x=0.5, z=0, hold=True), (100, 0))

    def test_late_message_earns_no_extra_ramp(self):
        self.arm()
        self.drive(0.1)
        self.assertEqual(self.send(x=0.5, hold=True, after=0.2), (400, 0))
        with patch.object(self.g, "clock", lambda: self.g.driven_at - 1):
            self.assertEqual(self.g.limit((1000, 0)), ((400, 0), True))

    def test_time_spent_armed_and_centred_is_not_saved_up(self):
        self.arm()
        for _ in range(40):
            self.send()
        self.assertEqual(self.send(x=0.5, hold=True), (100, 0))

    def test_default_keeps_full_throttle(self):
        self.assertEqual(Limits().max_throttle_percent, 100)
        self.arm()
        self.assertEqual(self.drive(1)[-1], (1000, 0))
        self.assertEqual(self.g.info("me")["maxThrottle"], 100)

    def test_maximum_throttle_cuts_both_directions_but_not_steering(self):
        self.build(Limits(max_throttle_percent=40))
        self.arm()
        self.assertEqual(self.drive(1, z=0.9)[-1], (400, 600))
        self.assertFalse(self.g.info("me")["ramping"])
        self.assertEqual(self.drive(1, x=-0.5)[-1], (-400, 0))
        # The cap is a ceiling. Commands below it are unchanged.
        self.assertEqual(self.drive(1, x=0.1)[-1], (200, 0))

    def test_maximum_throttle_is_a_share_of_the_calibrated_maximum(self):
        self.build(Limits(max_throttle_percent=50), Calibration(max_throttle_cmd=600))
        self.arm()
        self.assertEqual(self.drive(1)[-1], (300, 0))


class Configuration(unittest.TestCase):
    def load(self, text=None):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "limits.json"
            if text is not None:
                path.write_text(text)
            return service.load_limits(path)

    def test_file_and_keys_are_optional(self):
        self.assertEqual(self.load(), Limits())
        self.assertEqual(self.load("{}"), Limits())
        self.assertEqual(self.load('{"undervoltage_stop_s": 8}'), Limits(undervoltage_stop_s=8))

    def test_mistakes_stop_the_guard_from_starting(self):
        for bad in ("[]", "null", "{", '{"max_throttle": 40}', '{"max_throttle_percent": 0}',
                    '{"max_throttle_percent": 101}', '{"max_throttle_percent": "40"}',
                    '{"max_throttle_percent": true}', '{"undervoltage_stop_s": NaN}',
                    '{"undervoltage_stop_s": Infinity}', '{"throttle_rise_percent_per_s": 0}'):
            with self.subTest(bad), self.assertRaises(ValueError):
                self.load(bad)

    def test_broken_link_is_a_mistake(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "limits.json"
            path.symlink_to("missing.json")
            with self.assertRaises(FileNotFoundError):
                service.load_limits(path)

    def test_example_matches_the_defaults(self):
        example = ROOT / "deployment/guard-limits.example.json"
        self.assertEqual(json.loads(example.read_text()), vars(Limits()))
        self.assertEqual(service.load_limits(example), Limits())


class Voltage(Rig):
    def test_brief_dip_does_not_stop(self):
        """One dip can hold the kernel's alarm for two of its 2 s refreshes."""
        self.arm()
        self.drive(0.6)
        self.low = True
        self.assertEqual(self.drive(4.2)[-1], (1000, 0))
        self.assertEqual(self.g.info("me")["voltage"], "low")
        self.low = False
        self.assertEqual(self.drive(1)[-1], (1000, 0))
        # A later dip starts the count again.
        self.low = True
        self.assertEqual(self.drive(4.2)[-1], (1000, 0))

    def test_persistent_alarm_stops_and_says_why(self):
        self.arm()
        self.low = True
        began = self.now
        with self.assertRaisesRegex(ValueError, "Pi voltage low for 5 s"):
            self.drive(7)
        self.assertAlmostEqual(self.now - began, 5, delta=0.35)
        self.assertEqual((self.esp.output, self.esp.armed), (ZERO, False))
        state = self.g.info("me")
        self.assertIsNone(state["owner"])
        self.assertTrue(state["confirmed"])
        self.assertIn("Pi voltage low for 5 s", state["reason"])
        self.assertFalse(state["stop"])  # This is a stop, not the latched software stop.
        # Nothing restarts by itself once the voltage recovers.
        self.low = False
        self.wait(2)
        self.assertFalse(self.esp.armed)
        self.arm()

    def test_stop_time_is_configurable(self):
        self.build(Limits(undervoltage_stop_s=1))
        self.arm()
        self.low = True
        with self.assertRaisesRegex(ValueError, "low for 1 s"):
            self.drive(2)

    def test_arming_waits_for_normal_voltage(self):
        self.low = True
        self.send("claim", after=0.3)
        self.send()
        self.assertEqual(self.g.reason, VOLTAGE_LOW)
        with self.assertRaisesRegex(ValueError, "arming blocked"):
            self.send("arm")
        self.assertFalse(self.esp.armed)
        self.assertFalse([c for c in self.esp.sent if c.startswith("ARM") and c.endswith(" 1")])
        self.assertEqual(self.g.owner, "me")  # Control is kept, so only Arm is repeated.
        self.low = False
        for _ in range(6):
            self.send()
        self.assertEqual(self.g.reason, "Ready to arm")
        self.send("arm")
        self.assertTrue(self.esp.armed)

    def test_simulated_boot_does_not_arm_on_low_voltage(self):
        self.g.persist(require_arming_after_boot=False)
        self.low = True
        self.wait(0.3)
        self.g.verified_boot("1")
        self.assertFalse(self.esp.armed)
        self.low = False
        self.wait(0.3)
        self.g.verified_boot("2")
        self.assertTrue(self.esp.armed)

    def test_lost_reading_during_an_alarm_still_counts(self):
        self.arm()
        self.low = True
        self.drive(1)
        self.low = None
        with self.assertRaisesRegex(ValueError, "Pi voltage low"):
            self.drive(6)
        self.assertEqual(self.g.info("me")["voltage"], "low")

    def test_missing_sensor_is_reported_and_does_not_block(self):
        self.low = None
        self.wait(0.3)
        self.assertEqual(self.g.info("me")["voltage"], "unknown")
        self.arm()
        self.assertEqual(self.drive(7)[-1], (1000, 0))

    def test_kernel_alarm_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            sensor = service.PiVoltage(root)
            self.assertIsNone(sensor())
            for n, name in enumerate(("cpu_thermal", "rpi_volt")):
                (root / f"hwmon{n}").mkdir()
                (root / f"hwmon{n}/name").write_text(name + "\n")
            self.assertIsNone(sensor())
            alarm = root / "hwmon1/in0_lcrit_alarm"
            for text, expected in (("0\n", False), ("1\n", True), ("?\n", None)):
                alarm.write_text(text)
                self.assertIs(sensor(), expected)
            alarm.unlink()
            self.assertIsNone(sensor())
            alarm.write_text("0\n")
            self.assertIs(sensor(), False)


    def test_unreadable_sensor_does_not_hide_the_alarm(self):
        with tempfile.TemporaryDirectory() as tmp:
            for n in range(3):  # Only the middle one is readable, whatever the order.
                (Path(tmp) / f"hwmon{n}").mkdir()
            (Path(tmp) / "hwmon1/name").write_text("rpi_volt\n")
            (Path(tmp) / "hwmon1/in0_lcrit_alarm").write_text("1\n")
            self.assertIs(service.PiVoltage(Path(tmp))(), True)


class Restart(Rig):
    def blocked(self):
        state = self.g.info("me")
        self.assertTrue(state["espRestarted"])
        self.assertEqual(state["reason"], ESP_RESTARTED)
        self.assertFalse(state["confirmed"])
        self.assertIsNone(state["owner"])
        with self.assertRaisesRegex(ValueError, "restart the guard"):
            self.send("claim")

    def test_boot_message_while_driving(self):
        self.arm()
        self.drive(0.6)
        self.esp.restart()
        with self.assertRaisesRegex(ValueError, "ESP32 restarted"):
            self.send(x=0.5, hold=True)
        self.blocked()
        self.wait(5)
        self.blocked()
        self.assertEqual((self.esp.armed, self.esp.output), (False, ZERO))

    def test_silent_restart_is_found_from_clock_or_settings(self):
        for settings in ((200, 200), (500, 500)):
            with self.subTest(settings):
                self.build(Limits())
                self.wait(10)
                self.esp.restart(announce=False)
                self.esp.limits = settings
                self.wait(0.3)
                self.blocked()
                # The new clock passing the old value must not restore trust.
                self.wait(15)
                self.blocked()

    def test_one_damaged_line_is_not_a_restart(self):
        self.wait(1)
        exchange = self.esp.exchange
        damaged = [True]

        def garble(line, **kw):
            ack, status = exchange(line, **kw)
            if damaged:
                damaged.pop()
                fields = status.split()
                fields[1] = fields[1][:-1]
                status = " ".join(fields)
            return ack, status

        self.esp.exchange = garble
        self.wait(0.3)
        self.assertFalse(self.g.esp_restarted)
        self.assertTrue(self.g.info("me")["confirmed"])
        self.arm()

    def test_damaged_clock_is_not_a_restart(self):
        """The bad value must not become the clock that later replies are judged by."""
        exchange = self.esp.exchange
        for change in (60_000_000, 1000, 200, -200, -1000):
            with self.subTest(change):
                self.wait(3)
                damage = [change]

                def garble(line, **kw):
                    ack, status = exchange(line, **kw)
                    fields = status.split()
                    fields[1] = str(int(fields[1]) + (damage.pop() if damage else 0))
                    return ack, " ".join(fields)

                self.esp.exchange = garble
                self.wait(1)
                self.assertFalse(damage)
                self.assertFalse(self.g.esp_restarted)
                self.assertTrue(self.g.info("me")["confirmed"])
        self.arm()

    def test_long_serial_loss_is_not_a_clock_jump(self):
        self.wait(1)
        self.esp.late = 10**6
        self.wait(30)
        self.esp.late = 0
        self.wait(0.3)
        self.assertTrue(self.g.info("me")["confirmed"])

    def test_software_stop_still_latches(self):
        self.esp.restart()
        self.wait(0.3)
        self.g.handle("me", dict(action="stop"))
        self.assertTrue(self.g.policy["stop"])

    def test_serial_reader_recognises_the_boot_message(self):
        class Port:
            data = b"OK 6\nBOOT SPARX_ESP32_SERIAL_DRIVE 1.0\nREADY\n"
            in_waiting = 128

            def write(self, payload):
                return len(payload)

            def read(self, size):
                chunk, self.data = self.data[:size], self.data[size:]
                return chunk

        peer = service.SerialPeer.__new__(service.SerialPeer)
        peer.port, peer.pending = Port(), bytearray()
        for command in ("DRV 7 0 0", ""):  # BOOT, then the READY left behind it.
            with self.assertRaises(service.EspRestarted):
                peer.exchange(command)


class Shutdown(Rig):
    def test_storage_fault_does_not_cut_the_retries_short(self):
        self.g.failed_storage = True
        self.esp.sent.clear()
        self.esp.late = 4  # Both commands of the first two attempts go unanswered.
        self.assertFalse(self.g.shutdown())
        self.assertEqual([c.split()[0] for c in self.esp.sent], ["STOP", "ARM"] * 3)
        self.assertTrue(self.g.disarmed())
        self.assertIn("interlock storage fault", sys.stderr.getvalue())

    def test_all_three_attempts_are_used(self):
        self.g.failed_storage = True
        self.esp.sent.clear()
        self.esp.late = 99
        self.assertFalse(self.g.shutdown())
        self.assertEqual(len(self.esp.sent), 6)
        self.assertFalse(self.g.disarmed())


    def test_broken_log_does_not_prevent_disarm(self):
        class Broken(io.StringIO):
            def write(self, text):
                raise BrokenPipeError

        self.arm()
        self.esp.sent.clear()
        with contextlib.redirect_stderr(Broken()):
            self.assertTrue(self.g.shutdown())
        self.assertEqual([c.split()[0] for c in self.esp.sent], ["STOP", "ARM"])
        self.assertFalse(self.esp.armed)


class SerialPort(unittest.TestCase):
    def setUp(self):
        self.master, self.slave = pty.openpty()
        self.addCleanup(os.close, self.master)
        self.name = os.ttyname(self.slave)
        self.rdev = os.fstat(self.slave).st_rdev

    def hold(self):
        child = subprocess.Popen(
            [sys.executable, "-c",
             "import os,sys; os.open(sys.argv[1], os.O_RDWR | os.O_NOCTTY); "
             "print('open', flush=True); sys.stdin.read()", self.name],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.addCleanup(child.stdout.close)
        self.addCleanup(child.wait)
        self.addCleanup(child.stdin.close)
        self.assertEqual(child.stdout.readline(), b"open\n")
        return child

    def test_an_existing_holder_is_named(self):
        port.require_free(self.rdev)  # This process does not count against itself.
        child = self.hold()
        with self.assertRaisesRegex(RuntimeError, rf"already in use by .*PID {child.pid}\)"):
            port.require_free(self.rdev)
        child.stdin.close()
        child.wait()
        port.require_free(self.rdev)

    def test_the_root_check_exits_with_a_reason(self):
        child = self.hold()
        os.close(self.slave)  # Leave the child as the only holder.
        code = (ROOT / "pi_guard/port.py").read_text().replace(port.DEVICE, self.name)
        def check():
            return subprocess.run([sys.executable, "-I", "-B", "-c", code],
                                  capture_output=True, text=True)
        result = check()
        self.assertEqual(result.returncode, 1)
        self.assertIn("Guard not started: Serial port already in use by", result.stderr)
        self.assertIn(f"PID {child.pid}", result.stderr)

    def test_unreadable_processes_fail_only_the_root_check(self):
        with patch.object(port, "holders", return_value=([], 3)):
            port.require_free(self.rdev)
            with self.assertRaisesRegex(RuntimeError, "Could not check 3"):
                port.require_free(self.rdev, complete=True)


class Startup(unittest.TestCase):
    """Run the real service.main() with files, port and ESP32 replaced."""

    def setUp(self):
        self.enterContext(contextlib.redirect_stderr(io.StringIO()))
        self.folder = Path(self.enterContext(tempfile.TemporaryDirectory()))
        (self.folder / "enable.json").write_text(json.dumps(
            dict(verified="SPARX_ESP32_SERIAL_DRIVE 1.0", legacy_masked=True, listen="")))
        self.alarm = self.folder / "hwmon0/in0_lcrit_alarm"
        self.alarm.parent.mkdir()
        (self.alarm.parent / "name").write_text("rpi_volt\n")
        self.alarm.write_text("0\n")
        master, slave = pty.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        self.device = os.ttyname(slave)
        os.chmod(self.device, 0o600)
        self.resets = resets = []

        class Serial(contextlib.nullcontext):
            """Enough of pyserial for main(). It records the ESP32 reset line."""

            def __init__(self, **options):
                super().__init__(self)

            def __setattr__(self, name, value):
                if name == "rts" and value:
                    resets.append(value)
                super().__setattr__(name, value)

            def fileno(self):
                return slave

            def reset_input_buffer(self):
                pass

        real = service.PiVoltage
        async def no_wait(seconds):
            pass

        for change in (
            patch.dict(sys.modules, serial=SimpleNamespace(Serial=Serial)),
            patch.object(service, "CONFIG", self.folder),
            patch.object(service, "INTERLOCK", self.folder / "interlock.json"),
            patch.object(service, "DEVICE", self.device),
            patch.object(service, "require_legacy_mask"),
            patch.object(service, "migrate", lambda path: Calibration()),
            patch.object(service, "SerialPeer", lambda *_: ESP(time.monotonic)),
            patch.object(service, "PiVoltage", lambda: real(self.folder)),
            patch.object(service.asyncio, "sleep", no_wait),
        ):
            self.enterContext(change)

    def start(self):
        started = []

        async def run_guard(guard, *_):
            started.append(guard)

        with patch.object(service, "run_guard", run_guard):
            asyncio.run(service.main())
        return started[0]

    def send(self, guard, action, x=0, hold=False):
        time.sleep(0.03)
        guard.handle("me", dict(action=action, x=x, z=0, hold=hold))

    def test_limits_file_caps_the_running_guard(self):
        (self.folder / "limits.json").write_text(json.dumps(
            dict(max_throttle_percent=40, throttle_rise_percent_per_s=5000)))
        guard = self.start()
        guard.policy["stop"] = False  # A new guard starts with the software stop latched.
        for action in ("claim", "input", "arm", "input"):
            self.send(guard, action)
        for x, expected in ((0.5, 400), (-0.5, 0), (-0.5, -400)):
            self.send(guard, "input", x=x, hold=True)
            self.assertEqual(guard.peer.output, (expected, 0))

    def test_voltage_alarm_blocks_arming_in_the_running_guard(self):
        self.alarm.write_text("1\n")
        guard = self.start()
        guard.policy["stop"] = False
        for action in ("claim", "input"):
            self.send(guard, action)
        with self.assertRaisesRegex(ValueError, "arming blocked"):
            self.send(guard, "arm")
        self.assertEqual(guard.info("me")["voltage"], "low")

    def test_wrong_limits_prevent_the_start(self):
        (self.folder / "limits.json").write_text('{"max_throttle": 40}')
        with self.assertRaisesRegex(ValueError, "accepts only"):
            self.start()
        self.assertFalse(self.resets)

    def test_shared_port_prevents_the_start_before_the_esp_is_reset(self):
        with patch.object(port, "holders", return_value=(["python3 (PID 7)"], 0)) as holders:
            with self.assertRaisesRegex(RuntimeError, r"already in use by python3 \(PID 7\)"):
                self.start()
        holders.assert_called_once_with(os.stat(self.device).st_rdev)
        self.assertFalse(self.resets)
        self.start()
        self.assertTrue(self.resets)


class Unit(unittest.TestCase):
    def test_service_file(self):
        lines = (ROOT / "deployment/sparx-guard.service").read_text().splitlines()
        self.assertIn("Conflicts=sparx-base.service", lines)
        self.assertIn("TimeoutStopSec=10", lines)
        # It keeps retrying, unless a restart would forget the software stop.
        for line in ("Restart=always", "RestartSec=5",
                     f"RestartPreventExitStatus={service.STOP_NOT_SAVED}"):
            self.assertIn(line, lines)
        self.assertLess(lines.index("StartLimitIntervalSec=0"), lines.index("[Service]"))
        # With an ordering, systemd finishes stopping the old service first.
        after = next(line for line in lines if line.startswith("After="))
        self.assertIn("sparx-base.service", after)
        check = next(line for line in lines if line.startswith("ExecStartPre="))
        self.assertEqual(check.split()[-1], "/opt/sparx-guard/pi_guard/port.py")
        self.assertTrue(check.startswith("ExecStartPre=+/usr/bin/python3 -I "))


if __name__ == "__main__":
    unittest.main()
