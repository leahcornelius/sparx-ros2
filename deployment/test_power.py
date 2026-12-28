import contextlib
import io
import subprocess
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import sparx_power as power
import update_power
from update_power import patch_monitor
from sparx_diagnostics import command_for


def monitor_without_power():
    current = Path(__file__).with_name("monitor.py").read_text()
    original = current.replace("        from sparx_power import Power\n        power = Power()\n", "")
    return original.replace("            items.append(power.diagnostic(DiagnosticStatus))\n", "")


class UpdateTest(unittest.TestCase):
    """Run the updater on a temporary folder with fake sudo and systemctl."""

    def setUp(self):
        self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.monitor = self.root / "monitor.py"
        self.monitor.write_text(monitor_without_power())
        self.module = self.root / "sparx_power.py"
        self.failing, self.calls = "", []
        self.real_run = subprocess.run
        for patcher in (
                patch.object(update_power, "MONITOR", self.monitor),
                patch.object(update_power, "MODULE", self.module),
                patch("update_power.os.uname", return_value=SimpleNamespace(nodename="sparxpi")),
                patch("update_power.os.getuid", return_value=1000),
                patch("update_power.pwd.getpwnam", return_value=SimpleNamespace(pw_uid=1000)),
                patch("builtins.input", return_value="yes"),
                patch("update_power.subprocess.run", self.run_fake),
                patch("update_power.subprocess.check_output", self.make_backup)):
            self.enterContext(patcher)

    def run_fake(self, args, **kwargs):
        args = [str(arg) for arg in args]
        line = " ".join(args)
        self.calls.append(line)
        if self.failing and self.failing in line:
            self.failing = ""
            raise subprocess.CalledProcessError(1, args)
        if args[0] == "sudo":
            args = args[1:]
        if args[0] in ("install", "cp", "rm"):
            self.real_run(args, check=True)

    def make_backup(self, args, **kwargs):
        folder = self.root / "backup"
        folder.mkdir(exist_ok=True)
        return str(folder)

    def update(self):
        with contextlib.redirect_stdout(io.StringIO()):
            update_power.main()

    def test_every_failure_is_undone_and_can_be_retried(self):
        original = self.monitor.read_text()
        for step in (f"{self.module.name} {self.module}", f"monitor.py {self.monitor}",
                     "systemctl restart", "sleep"):
            self.failing, self.calls = step, []
            with self.subTest(step), self.assertRaises(subprocess.CalledProcessError):
                self.update()
            self.assertEqual(self.failing, "")
            self.assertEqual(self.monitor.read_text(), original)
            self.assertFalse(self.module.exists())
            self.assertEqual(self.calls[-1], "sudo systemctl restart sparx-health.service")
        self.update()
        self.assertTrue(self.module.exists())
        self.assertIn("sparx_power", self.monitor.read_text())


class PowerTest(unittest.TestCase):
    def test_health_only(self):
        current = Path(__file__).with_name("monitor.py").read_text()
        self.assertEqual(patch_monitor(monitor_without_power()), current)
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
