"""The real pi_guard driving the real firmware source, over simulated serial.

Set PI_GUARD_ROOT to test the pi_guard/ of another checkout.
"""

import importlib.util
import json
import os
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest.mock import patch

from firmware import Board

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, os.environ.get("PI_GUARD_ROOT", str(ROOT)))
from pi_guard import service  # noqa: E402
from pi_guard.guard import ZERO, Calibration  # noqa: E402

NEUTRAL = (1500, 1500)
ME = "test-client"


class Port:
    """The parts of serial.Serial that the guard uses. Reading moves the board's clock."""

    in_reset = False
    dtr = False

    def __init__(self, board, timeout=0.008):
        self.board, self.timeout = board, timeout
        self.stalled = None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        pass

    def fileno(self):
        return -1

    @property
    def rts(self):
        return self.in_reset

    @rts.setter
    def rts(self, value):
        if self.in_reset and not value:
            self.board.boot()
        self.in_reset = value

    def reset_input_buffer(self):
        self.board.receive()

    @property
    def in_waiting(self):
        return self.board.waiting()

    def write(self, payload):
        if self.stalled is None:
            self.board.send(payload)
        else:
            self.stalled += payload
        return len(payload)

    def stall(self):
        """Hold back everything written, like a stuck USB adapter."""
        self.stalled = b""

    def release(self):
        held, self.stalled = self.stalled, None
        self.board.send(held)

    def read(self, size=1):
        end = self.board.now + self.timeout
        while not self.board.waiting() and self.board.now < end:
            self.board.run(0.0002)
        return self.board.receive(size)

    def read_until(self, end, size):
        data = b""
        while len(data) < size and not data.endswith(end):
            byte = self.read(1)
            if not byte:
                break
            data += byte
        return data


class GuardTests(unittest.TestCase):
    def setUp(self):
        self.board = Board()
        self.port = Port(self.board)
        self.cfg = Calibration()
        clock = patch.object(service.time, "monotonic", lambda: self.board.now)
        clock.start()
        self.addCleanup(clock.stop)
        quiet = patch("sys.stderr")
        quiet.start()
        self.addCleanup(quiet.stop)
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name) / "interlock.json"
        self.start_guard()

    def start_guard(self):
        """What service.main does after it opens the port: reset, set up, disarm."""
        self.port.rts = True
        self.port.rts = False
        peer = service.SerialPeer(self.port, self.cfg)
        self.guard = service.Guard(peer, self.path, clock=lambda: self.board.now, cfg=self.cfg)
        self.assertTrue(self.guard.info(ME)["confirmed"])
        self.assertTrue(self.guard.policy["stop"])
        self.act("reset", confirm="RESET STOP")

    def act(self, action, x=0, z=0, hold=False, **extra):
        self.guard.handle(ME, dict(action=action, x=x, z=z, hold=hold, **extra))

    def idle(self, seconds):
        """The guard's own 20 ms timer, with no operator input."""
        end = self.board.now + seconds
        while self.board.now < end:
            self.board.run(0.02)
            self.guard.tick()

    def arm(self):
        self.act("claim")
        self.act("input")
        self.act("arm")
        self.act("input")

    def drive(self, seconds=0.5):
        """Hold half speed. A guard may raise the throttle gradually."""
        end = self.board.now + seconds
        while self.board.now < end:
            self.act("input", x=0.25, hold=True)
            rc1, rc2 = self.board.pulses
            self.assertTrue(1500 < rc1 <= 1750 and rc2 == 1500, (rc1, rc2))
            self.board.run(0.05)

    def assert_recovered(self):
        """Disarmed and confirmed, then able to arm and drive again without a restart."""
        info = self.guard.info(ME)
        self.assertTrue(info["confirmed"], info)
        self.assertEqual(self.board.pulses, NEUTRAL)
        self.arm()
        self.drive()

    def test_start_arm_and_drive(self):
        # The guard sets up with numbers from 10000001, then counts from 1.
        self.assertLess(self.guard.seq, 10)
        self.arm()
        self.drive(seconds=60)
        self.act("release")
        self.assert_recovered()

    def test_guard_freeze_then_rearm(self):
        self.arm()
        self.drive()
        self.board.run(0.4)
        self.assertEqual(self.board.pulses, NEUTRAL)
        writes = self.board.moving_writes
        with self.assertRaises(ValueError):
            self.act("input", x=0.25, hold=True)
        self.assertEqual(self.board.moving_writes, writes)
        self.assert_recovered()

    def test_board_timeout_that_the_guard_first_sees_in_status(self):
        self.arm()
        self.drive()
        self.board.run(0.4)
        self.guard.until = self.board.now + 1  # so that the lease is not what stops it
        self.guard.at = self.board.now - 0.11
        self.guard.tick()
        self.assertIsNone(self.guard.owner)
        self.assertIn("Feedback lost", self.guard.reason)
        self.assert_recovered()

    def test_late_commands_after_a_serial_stall_do_not_move(self):
        for stall in (0.02, 0.35, 0.6, 1.5):
            with self.subTest(stall):
                self.arm()
                self.drive()
                self.port.stall()
                with self.assertRaises(ValueError):
                    self.act("input", x=0.5, hold=True)
                self.idle(stall)
                self.assertIsNone(self.guard.owner)
                timed_out = self.board.pulses == NEUTRAL
                self.assertEqual(timed_out, stall > 0.1)
                writes = self.board.moving_writes
                self.port.release()
                self.idle(1)
                if timed_out:
                    self.assertEqual(self.board.moving_writes, writes)
                self.assert_recovered()
                self.act("release")

    def test_watchdog_reset_needs_a_guard_restart(self):
        self.arm()
        self.drive()
        self.board.hang()
        self.idle(5)
        self.assertEqual(self.board.pulses, NEUTRAL)
        self.assertEqual(self.board.moving_writes, 0)  # counted from the reset
        self.assertFalse(self.guard.info(ME)["confirmed"])
        with self.assertRaises(ValueError):
            self.act("claim")
        self.guard.policy["stop"] = True
        self.guard.persist(stop=True)
        self.start_guard()
        self.assert_recovered()

    def test_voltage_readings_are_noted_and_never_disturb_driving(self):
        said = []
        with patch.object(service, "log", said.append):
            self.guard.shutdown()
            self.guard.persist(stop=True)
            self.board.volts(1700, 1700)
            self.board.boot()
            self.board.run(0.02)
            self.board.ask("CFG 1 volts 1", wait=0.1)
            self.start_guard()
            self.arm()
            self.drive(seconds=30)
            self.assertTrue(said)
            self.assertFalse([s for s in said if "LOW" in s])
            self.board.volts(1700, 1500)  # 4.5 V at Pi 4 only
            self.drive(seconds=3)
        low = [s for s in said if "LOW" in s]
        self.assertTrue(2 <= len(low) <= 4, said)
        self.assertIn("regulator 5.10 V, lowest 5.10 V", low[-1])
        self.assertIn("Pi 4 4.50 V, lowest 4.50 V", low[-1])
        self.act("release")
        self.assert_recovered()

    def test_damaged_and_unconnected_voltage_lines(self):
        for line in ("TEL VOLT ", "TEL VOLT 1 2 3", "TEL VOLT 1 x 2 3 4", "TEL VOLT 1 2 3 4 5 6"):
            self.assertIsNone(service.volts(line))
        self.assertIn("Pi 4 not connected", service.volts_text(service.volts("TEL VOLT 1 1700 1690 140 0")))

    def test_shutdown_while_driving(self):
        self.arm()
        self.drive()
        self.assertTrue(self.guard.shutdown())
        self.assertEqual(self.board.pulses, NEUTRAL)
        self.assertEqual(self.guard.feedback["output"], ZERO)
        self.assertTrue(json.loads(self.path.read_text())["stop"] is False)


class ScriptTests(unittest.IsolatedAsyncioTestCase):
    """The scripts for the Pi 3, run from start to finish."""

    def setUp(self):
        self.board = Board()
        self.said = []

    async def script(self, name, *args):
        port = Port(self.board)
        serial = types.ModuleType("serial")
        serial.Serial = lambda **_: port

        async def sleep(seconds):
            self.board.run(seconds)

        spec = importlib.util.spec_from_file_location(name, ROOT / f"deployment/{name}.py")
        script = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, serial=serial), \
                patch.object(service.time, "monotonic", lambda: self.board.now), \
                patch("sys.stderr"), \
                patch("builtins.print", lambda *text, **_: self.said.append(" ".join(map(str, text)))):
            spec.loader.exec_module(script)
            with patch.object(script, "require_legacy_mask"), \
                    patch.object(script, "migrate", lambda _: Calibration()), \
                    patch.object(script, "fcntl"), patch.object(script.asyncio, "sleep", sleep):
                await script.main(*args)
        self.assertEqual(self.board.pulses, NEUTRAL)

    async def test_bench_probe(self):
        await self.script("check_esp_watchdog")
        self.assertIn("PASS", self.said[-1])

    async def test_bench_probe_with_voltage_readings_on(self):
        await self.script("esp_voltage", "on")
        self.assertIn("readings are on", self.said[-1])
        await self.script("check_esp_watchdog")
        self.assertIn("PASS", self.said[-1])

    async def test_voltage_script(self):
        with self.assertRaisesRegex(SystemExit, "Turn them on first"):
            await self.script("esp_voltage", "watch")
        await self.script("esp_voltage", "on")
        self.assertEqual(self.board.lib.board_saved(), 1)
        await self.script("esp_voltage", "off")
        self.assertEqual(self.board.lib.board_saved(), 0)
        self.assertEqual(self.board.moving_writes, 0)


if __name__ == "__main__":
    unittest.main()
