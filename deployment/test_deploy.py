import unittest
import tempfile
from pathlib import Path
from unittest.mock import patch
import monitor
import install


class Tests(unittest.TestCase):
    def test_serial(self):
        for role in ("base", "lidar"):
            self.assertIn(monitor.port(role), " ".join(monitor.command(role)))
            self.assertTrue(monitor.port(role).startswith("/dev/serial/by-id/"))
            with patch("monitor.Path.exists", return_value=False):
                self.assertIn("Missing", monitor.problem(role))

    def test_usb(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for name in ("1-1", "2-5"):
                dev = root / name
                dev.mkdir()
                (dev / "idVendor").write_text("2bc5")
                (dev / "idProduct").write_text("0800")
            self.assertEqual(len(monitor.cameras(root)), 2)
        for count in (0, 1, 2):
            with patch("monitor.cameras", return_value=list(range(count))):
                self.assertEqual(bool(monitor.problem("camera")), count != 1)

    def test_camera(self):
        # Sensor fusion and mapping need the IMU, so the service must keep it on.
        with patch.dict("os.environ", {"CAMERA_SERIAL": "EXAMPLE"}):
            args = monitor.command("camera")
        for expected in ("enable_depth:=true", "enable_accel:=true", "enable_gyro:=true",
                         "enable_sync_output_accel_gyro:=true", "serial_number:=EXAMPLE"):
            self.assertIn(expected, args)

    def test_stale(self):
        self.assertFalse(monitor.stale(0, None, 59))
        self.assertTrue(monitor.stale(0, None, 61))
        self.assertFalse(monitor.stale(0, 60, 74))
        self.assertTrue(monitor.stale(0, 60, 76))

    def test_health_survives_systemd_not_answering(self):
        for error in (OSError(), monitor.subprocess.CalledProcessError(1, "systemctl"),
                      monitor.subprocess.TimeoutExpired("systemctl", 4)):
            with patch("monitor.subprocess.run", side_effect=error):
                self.assertEqual(monitor.service_state("guard"), {})
        with patch("monitor.subprocess.run") as run:
            run.return_value.stdout = "SubState=running\nNRestarts=2\n"
            self.assertEqual(monitor.service_state("guard"),
                             dict(SubState="running", NRestarts="2"))

    def test_services(self):
        for host in install.HOSTS.values():
            for role in (*host.services, "health"):
                text = install.unit(host.user, host.watched, role)
                for expected in ("Restart=always", "StartLimitIntervalSec=0",
                                 "run.sh " + role, "User=" + host.user):
                    self.assertIn(expected, text)


if __name__ == "__main__":
    unittest.main()
