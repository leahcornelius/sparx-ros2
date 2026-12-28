import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import sparx_power as power
from update_power import patch_monitor
from sparx_diagnostics import command_for


class PowerTest(unittest.TestCase):
    def test_health_only(self):
        current = Path(__file__).with_name("monitor.py").read_text()
        original = current.replace("        from sparx_power import Power\n        power = Power()\n", "")
        original = original.replace("            items.append(power.diagnostic(DiagnosticStatus))\n", "")
        self.assertEqual(patch_monitor(original), current)
        with self.assertRaises(ValueError):
            patch_monitor(current)

    @patch("sparx_power.subprocess.check_output")
    def test_flags_and_fallback(self, read):
        for flags, expected in [("50000", (False, True)), ("4", (False, False)),
                                ("1", (True, False)), ("0", (False, False))]:
            read.return_value = "throttled=0x" + flags
            self.assertEqual(power.firmware()[:2], expected)
        read.side_effect = subprocess.TimeoutExpired("vcgencmd", 1)
        with tempfile.TemporaryDirectory() as root:
            dev = Path(root) / "hwmon3"
            dev.mkdir()
            (dev / "name").write_text("rpi_volt\n")
            self.assertIsNone(power.read_voltage(Path(root))[0])
            (dev / "in0_lcrit_alarm").write_text("1\n")
            self.assertEqual(power.read_voltage(Path(root)), (True, False, "hwmon"))

    @patch("sparx_power.subprocess.run")
    def test_partial(self, run):
        run.return_value = subprocess.CompletedProcess([], 0,
            '{"__REALTIME_TIMESTAMP":"1800000000000000","MESSAGE":"Under-voltage detected!"}',
            "Journal file /var/log/journal/system.journal~ is truncated, ignoring file.")
        self.assertEqual(power.kernel_events(), ([[1800000000000, "low", "kernel"]], False))

    @patch("sparx_power.read_voltage", return_value=(False, False, "hwmon"))
    @patch("sparx_power.subprocess.check_output")
    @patch("sparx_power.subprocess.run")
    def test_both_pi_journals(self, run, check, sensor):
        for size, warning, expected in [
            (570, "", "available"),
            (444, "Journal file /var/log/journal/system.journal~ is truncated, ignoring file.\n", "partial"),
        ]:
            run.return_value = subprocess.CompletedProcess([], 1, "", warning)
            check.return_value = b"x" * size
            data = power.Power().sample()
            self.assertEqual(data["journal"], expected)
            self.assertEqual(data["seen"], "none recorded")
        check.return_value = b""
        self.assertEqual(power.Power().sample()["seen"], "unknown")
        run.return_value = subprocess.CompletedProcess([], 1, "", "Permission denied")
        self.assertEqual(power.Power().sample()["journal"], "unavailable")

    @patch("sparx_power.kernel_events", side_effect=OSError)
    @patch("sparx_power.read_voltage")
    def test_transitions(self, read, journal):
        p = power.Power()
        read.return_value = None, False, "unavailable"
        self.assertEqual(p.sample()["seen"], "unknown")
        for low in (False, True, True, False):
            read.return_value = low, False, "hwmon"
            result = p.sample()
        self.assertEqual(result["seen"], "yes")
        self.assertEqual(result["now"], "normal")
        self.assertEqual([s[1] for s in p.samples], ["low", "normal"])

    def test_allowlist(self):
        self.assertIn("--dmesg", command_for("sparxpi4", "voltage"))
        self.assertIsNone(command_for("sparxpi", "voltage --all"))
