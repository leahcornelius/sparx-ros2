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
                         ["BOOT SPARX_ESP32_SERIAL_DRIVE 1.0", "INFO build=1.2 reset=1 volts=0", "READY"])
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

    def test_only_movement_commands_extend_the_timeout(self):
        # The guard polls STATUS all the time, so this is the case that matters most.
        for line in ("STATUS", "PING", "HELP", "CFG 3 max_steer_us 200", "ARM 1 1", "ARM x 1",
                     "DRV 3 500", "STOP", "nonsense"):
            with self.subTest(line):
                self.board = started()
                self.drive()
                for _ in range(8):
                    self.board.ask(line)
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

    def test_arming_again_while_driving_goes_neutral(self):
        self.drive()
        self.assertEqual(self.board.ask("ARM 3 1"), ["OK 3"])
        self.assertEqual(self.board.pulses, NEUTRAL)
        self.assertEqual(self.board.status()["output"], (0, 0))

    def test_repeated_stop_keeps_the_board_armed_and_neutral(self):
        self.drive()
        for seq in range(3, 13):
            self.assertEqual(self.board.ask(f"STOP {seq}"), [f"OK {seq}"])
        status = self.board.status()
        self.assertEqual((status["armed"], status["output"]), (True, (0, 0)))
        self.assertEqual(self.board.pulses, NEUTRAL)

    # Limits and settings

    def test_drive_values_are_limited(self):
        self.board.ask("ARM 1 1", "DRV 2 5000 -5000")
        self.assertEqual(self.board.status()["output"], (1000, -1000))
        self.assertEqual(self.board.pulses, (1700, 1300))

    def test_settings_are_limited(self):
        for value, limits in ((99999, ["5000", "500", "500"]), (-5, ["100", "20", "20"])):
            with self.subTest(value):
                reply = self.board.ask(f"CFG 1 timeout_ms {value}", f"CFG 2 max_throttle_us {value}",
                                       f"CFG 3 max_steer_us {value}", "STATUS")[-1]
                self.assertEqual(reply.split()[9:12], limits)

    def test_inversion_and_channel_swap(self):
        for setting, pulses in (("invert_throttle", (1400, 1550)), ("invert_steering", (1600, 1450)),
                                ("swap_channels", (1550, 1600))):
            with self.subTest(setting):
                self.board = started()
                self.board.ask(f"CFG 1 {setting} 1", "ARM 2 1", "DRV 3 500 250")
                self.assertEqual(self.board.pulses, pulses)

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
        self.assertIn("INFO build=1.2 reset=6 volts=0", self.board.lines())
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

    # Voltage readings

    def readings(self, seconds):
        self.board.lines()
        self.board.run(seconds)
        return [[int(n) for n in line.split()[2:]] for line in self.board.lines()
                if line.startswith("TEL VOLT ")]

    def test_voltage_is_off_and_the_pins_untouched_until_asked(self):
        self.assertEqual(self.readings(5), [])
        self.assertEqual(self.board.lib.board_analog_reads(), 0)

    def test_voltage_reports_the_mean_and_a_short_dip(self):
        self.board.volts(1700, 1650)
        self.assertEqual(self.board.ask("CFG 1 volts 1", wait=0.1), ["OK 1"])
        self.board.run(1.2)
        self.board.volts(1700, 1400)
        self.board.run(0.005)
        self.board.volts(1700, 1650)
        found = self.readings(3)
        self.assertEqual(len(found), 3)
        self.assertEqual(found[0][1:3], [1700, 1700])
        self.assertEqual(found[0][4], 1400)
        self.assertTrue(1640 < found[0][3] <= 1650)
        self.assertEqual(found[1][1:], [1700, 1700, 1650, 1650])  # the dip is reported once

    def test_voltage_setting_survives_a_reset_and_can_be_turned_off(self):
        self.board.ask("CFG 1 volts 1", wait=0.1)
        self.board.boot()
        self.board.run(0.02)
        self.assertIn("INFO build=1.2 reset=1 volts=1", self.board.lines())
        self.assertTrue(self.readings(2))
        self.assertEqual(self.board.ask("CFG 1 volts 0", wait=0.1), ["OK 1"])
        reads = self.board.lib.board_analog_reads()
        self.assertEqual(self.readings(3), [])
        self.assertEqual(self.board.lib.board_analog_reads(), reads)
        self.board.boot()
        self.assertEqual(self.readings(3), [])

    def test_voltage_setting_is_refused_while_armed_or_wrong_or_unsaved(self):
        self.assertEqual(self.board.ask("CFG 1 volts 2"), ["ERR 1 BAD_VALUE"])
        self.board.lib.board_save(-1, 1)
        self.assertEqual(self.board.ask("CFG 2 volts 1", wait=0.1), ["ERR 2 NOT_SAVED"])
        self.board.lib.board_save(-1, 0)
        self.drive(seq=3)
        self.assertEqual(self.board.ask("CFG 5 volts 1"), ["ERR 5 ARMED"])
        self.assertEqual(self.board.pulses, (1600, 1400))
        self.assertEqual(self.readings(2), [])

    def test_timeout_is_as_fast_with_voltage_on(self):
        self.board.ask("CFG 1 volts 1", wait=0.1)
        self.drive(seq=2)
        self.board.run(0.24)
        self.assertEqual(self.board.pulses, (1600, 1400))
        self.board.run(0.06)
        self.assertEqual(self.board.pulses, NEUTRAL)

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
