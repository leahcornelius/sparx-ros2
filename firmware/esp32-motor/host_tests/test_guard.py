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

    def test_shutdown_while_driving(self):
        self.arm()
        self.drive()
        self.assertTrue(self.guard.shutdown())
        self.assertEqual(self.board.pulses, NEUTRAL)
        self.assertEqual(self.guard.feedback["output"], ZERO)
        self.assertTrue(json.loads(self.path.read_text())["stop"] is False)


class ProbeTests(unittest.IsolatedAsyncioTestCase):
    async def test_bench_probe(self):
        """deployment/check_esp_watchdog.py, run from start to finish."""
        board = Board()
        port = Port(board)
        serial = types.ModuleType("serial")
        serial.Serial = lambda **_: port

        async def sleep(seconds):
            board.run(seconds)

        spec = importlib.util.spec_from_file_location(
            "check_esp_watchdog", ROOT / "deployment/check_esp_watchdog.py")
        probe = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, serial=serial), \
                patch.object(service.time, "monotonic", lambda: board.now), \
                patch("builtins.print"):
            spec.loader.exec_module(probe)
            with patch.object(probe, "require_legacy_mask"), \
                    patch.object(probe, "migrate", lambda _: Calibration()), \
                    patch.object(probe, "fcntl"), patch.object(probe.asyncio, "sleep", sleep):
                await probe.main()
        self.assertEqual(board.pulses, NEUTRAL)


if __name__ == "__main__":
    unittest.main()
