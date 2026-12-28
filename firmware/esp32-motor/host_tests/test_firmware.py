"""Behaviour of the real motor firmware source, run on a PC."""

import subprocess
import unittest
from concurrent.futures import ThreadPoolExecutor

from firmware import SOURCE, Board, build

NEUTRAL = (1500, 1500)


def started(**kwargs):
    """A board that has finished printing its boot lines."""
    board = Board(**kwargs)
    board.run(0.02)
    return board


class FirmwareTests(unittest.TestCase):
    def setUp(self):
        self.board = started()

    def drive(self, seq=1):
        self.assertEqual(self.board.ask(f"ARM {seq} 1", f"DRV {seq + 1} 500 -500"),
                         [f"OK {seq}", f"OK {seq + 1}"])
        self.assertEqual(self.board.pulses, (1600, 1400))

    def assert_stopped(self, *, failsafe):
        self.assertEqual(self.board.pulses, NEUTRAL)
        status = self.board.status()
        self.assertEqual((status["armed"], status["failsafe"], status["output"]),
                         (False, failsafe, (0, 0)))

    def test_boot_lines(self):
        self.assertEqual(self.board.lines(),
                         ["BOOT SPARX_ESP32_SERIAL_DRIVE 1.0", "INFO build=1.1 reset=1", "READY"])
        self.assert_stopped(failsafe=False)

    # M3: timeout and sequence numbers

    def test_timeout_disarms_and_late_drive_is_refused(self):
        self.drive()
        self.board.run(0.2)
        self.assertEqual(self.board.pulses, (1600, 1400))
        self.board.run(0.1)
        self.assertEqual(self.board.pulses, NEUTRAL)
        writes = self.board.moving_writes
        self.assertEqual(self.board.ask("DRV 3 500 0"), ["ERR 3 NOT_ARMED"])
        self.assertEqual(self.board.moving_writes, writes)
        self.assert_stopped(failsafe=True)

    def test_drive_that_waited_past_the_timeout_is_refused(self):
        # 10 HELP replies take about 400 ms to print, so DRV 3 waits that long.
        self.drive()
        writes = self.board.moving_writes
        replies = self.board.ask(*["HELP"] * 10, "DRV 3 500 0", wait=1)
        self.assertEqual(replies[-1], "ERR 3 NOT_ARMED")
        self.assertEqual(self.board.moving_writes, writes)

    def test_rearm_after_timeout_needs_a_newer_arm(self):
        self.drive()
        self.board.run(0.4)
        self.assertEqual(self.board.ask("ARM 1 1", "ARM 2 1"),
                         ["ERR 1 STALE_SEQ", "ERR 2 STALE_SEQ"])
        self.assert_stopped(failsafe=True)
        self.drive(seq=3)

    def test_stop_and_disarm_clear_failsafe(self):
        for command in ("STOP 3", "ARM 3 0"):
            with self.subTest(command):
                self.board = started()
                self.drive()
                self.board.run(0.4)
                self.assertEqual(self.board.ask(command), ["OK 3"])
                self.assert_stopped(failsafe=False)

    def test_old_or_repeated_drive_is_refused_and_does_not_extend_the_timeout(self):
        self.drive(seq=10)
        for _ in range(10):
            self.assertEqual(self.board.ask("DRV 11 1000 1000", "DRV 5 1000 0", wait=0.02),
                             ["ERR 11 STALE_SEQ", "ERR 5 STALE_SEQ"])
            self.assertEqual(self.board.pulses, (1600, 1400))
        self.board.run(0.1)
        self.assert_stopped(failsafe=True)

    def test_stop_and_disarm_are_obeyed_with_any_number(self):
        for command in ("STOP 1", "STOP -5", "ARM 1 0"):
            with self.subTest(command):
                self.board = started()
                self.drive(seq=100)
                self.assertTrue(self.board.ask(command)[0].startswith("OK "))
                self.assertEqual(self.board.pulses, NEUTRAL)

    def test_drive_older_than_a_stop_is_refused(self):
        self.drive()
        self.assertEqual(self.board.ask("STOP 9", "DRV 8 500 0"), ["OK 9", "ERR 8 STALE_SEQ"])
        self.assertEqual(self.board.pulses, NEUTRAL)
        self.assertEqual(self.board.ask("ARM 12 0", "ARM 11 1"), ["OK 12", "ERR 11 STALE_SEQ"])
        self.assert_stopped(failsafe=False)

    def test_sequence_limits(self):
        self.assertEqual(self.board.ask("ARM 2147483648 1", "ARM -1 1"),
                         ["ERR -1 BAD_ARM_ARGS", "ERR -1 STALE_SEQ"])
        self.assertEqual(self.board.ask("ARM 2147483646 1", "DRV 2147483647 100 0"),
                         ["OK 2147483646", "OK 2147483647"])

    def test_timeout_across_the_clock_wrap(self):
        self.board = started(start_ms=2**32 - 400)
        self.drive()
        self.board.run(0.2)
        self.assertEqual(self.board.pulses, (1600, 1400))
        self.board.run(0.2)
        self.assert_stopped(failsafe=True)

    # M7: watchdog

    def test_hang_resets_the_board(self):
        self.drive()
        self.board.hang()
        start = self.board.now
        self.assertFalse(self.board.run(3))
        self.assertLess(self.board.now - start, 1.3)
        self.board.run(0.1)
        self.assertIn("INFO build=1.1 reset=6", self.board.lines())
        self.assertEqual(self.board.ask("DRV 3 500 0"), ["ERR 3 NOT_ARMED"])
        self.assertEqual(self.board.pulses, NEUTRAL)

    def test_normal_use_never_trips_the_watchdog(self):
        for line in (b"", b"HELP\n" * 60, b"x" * 1000):
            for _ in range(10):
                self.board.send(line)
                self.assertTrue(self.board.run(0.5))

    # L2, L3 and L4: serial input

    def test_test_command_is_gone(self):
        self.drive()
        writes = self.board.moving_writes
        self.assertEqual(self.board.ask("TEST 3 rc1_pos", "STOP 4"),
                         ["ERR -1 UNKNOWN_CMD", "OK 4"])
        self.assertEqual(self.board.pulses, NEUTRAL)
        self.assertEqual(self.board.moving_writes, writes)

    def test_long_line_is_discarded_to_the_newline(self):
        self.drive()
        for filler in (127, 128, 300, 1000):
            with self.subTest(filler):
                self.assertEqual(self.board.ask("x" * filler + " DRV 9 1000 0", wait=0.15),
                                 ["ERR -1 LINE_TOO_LONG"])
                self.assertEqual(self.board.ask("STOP 3"), ["OK 3"])

    def test_longest_accepted_line(self):
        self.assertEqual(self.board.ask("PING".ljust(127)), ["PONG"])
        self.assertEqual(self.board.ask("PING".ljust(128)), ["ERR -1 LINE_TOO_LONG"])

    def test_flood_does_not_delay_the_timeout(self):
        self.drive()
        # About 70 of these fit in the receive buffer. Answering them takes 3 s.
        self.board.send(b"HELP\n" * 200)
        start = self.board.now
        while self.board.pulses != NEUTRAL:
            self.board.run(0.001)
        self.assertLess(self.board.now - start, 0.36)

    def test_malformed_commands_never_move(self):
        self.board.ask("ARM 1 1")
        for line in ("DRV", "DRV 2", "DRV 2 500", "DRV x 500 0", "DRV 2 5e2 0", "DRV 2 500 0x",
                     "DRV 99999999999 500 0", "DRV 2 99999999999 0", "DRV 2 500 DRV 3 500 0",
                     "DRIVE 2 500 0", "\x00DRV 2 500 0", "DRV\x002 500 0", "\xff\xfe"):
            with self.subTest(line):
                self.board.ask(line)
                self.assertEqual(self.board.moving_writes, 0)

    def test_random_input(self):
        fuzz = build("fuzz.cpp", "-O1", "-g", "-fsanitize=address,undefined",
                     "-fno-sanitize-recover=all")

        def run(seed):
            return subprocess.run([str(fuzz), str(seed), "10000"], capture_output=True, text=True)

        with ThreadPoolExecutor() as pool:
            for seed, result in enumerate(pool.map(run, range(1, 9)), 1):
                with self.subTest(seed=seed):
                    self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


if __name__ == "__main__":
    print("Testing", SOURCE)
    unittest.main()
