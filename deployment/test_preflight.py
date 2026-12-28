import contextlib
import io
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import yaml

from deployment import guard_preflight, sparx_diagnostics
from pi_guard import service


class PreflightTests(unittest.TestCase):
    def test_recovery_message_requires_fresh_verified_neutral(self):
        class Peer:
            def exchange(self, command):
                if now < .2:
                    raise OSError("lost acknowledgement")
                return "OK " + command.split()[1], "STATUS 42 0 0 0 0 1500 1500 0 300 500 500 0 0 0"

        with tempfile.TemporaryDirectory() as tmp:
            now = 0
            guard = service.Guard(Peer(), Path(tmp) / "stop.json", lambda: now)
            self.assertIn("unconfirmed", guard.info("watch")["reason"])
            now = 0.12
            guard.tick()
            self.assertFalse(guard.info("watch")["confirmed"])
            now = 0.24
            guard.tick()
            state = guard.info("watch")
            self.assertIn("restored", state["reason"])
            self.assertTrue(state["confirmed"] and state["stop"])
            self.assertIsNone(state["owner"])
            now = 0.5
            self.assertFalse(guard.info("watch")["confirmed"])
            self.assertIn("unconfirmed", guard.info("watch")["reason"])

    def test_fragmented_setup_can_take_longer_than_live_exchange(self):
        class Port:
            now = 0.0
            chunks = [b"BOOT SPARX_ESP32_SERIAL_DRIVE 1.0\n", b"READY\n"]

            def write(self, payload):
                seq = payload.split()[1]
                self.chunks.extend([b"OK " + seq + b"\n", b"STAT",
                                    b"US 20 0 0 0 0 1500 1500 0 300 500 500 0 0 0\n"])
                return len(payload)

            def read_until(self, delimiter, size):
                return self.read(size)

            in_waiting = 128

            def read(self, size):
                self.now += 0.025
                return self.chunks.pop(0)

        port = Port()
        with patch.object(service.time, "monotonic", lambda: port.now):
            peer = service.SerialPeer(port, service.Calibration())
            with self.assertRaisesRegex(OSError, "Incomplete ESP line"):
                peer.exchange("STOP 42")

    def test_legacy_requires_permanent_mask_and_inactive_service(self):
        masked = "LoadState=masked\nActiveState=inactive\nMainPID=0\n"
        with tempfile.TemporaryDirectory() as tmp:
            mask = Path(tmp) / "sparx-base.service"
            mask.symlink_to("/dev/null")
            with patch.object(service, "LEGACY_UNIT", mask), patch.object(
                service.subprocess, "run", return_value=subprocess.CompletedProcess([], 0)
            ) as run:
                run.return_value.stdout = masked
                service.require_legacy_mask()
                for replaced in (masked.replace("masked", "loaded"),
                                 masked.replace("inactive", "active"),
                                 masked.replace("MainPID=0", "MainPID=33")):
                    run.return_value.stdout = replaced
                    with self.assertRaises(RuntimeError):
                        service.require_legacy_mask()
                run.return_value.stdout = masked
                mask.unlink()
                with self.assertRaises(RuntimeError):
                    service.require_legacy_mask()

    def test_calibration_preflight_requires_matching_values_and_manual_arming(self):
        example = Path("ros2_ws/src/sparx_base/config/base.yaml")
        data = yaml.safe_load(example.read_text())
        params = data["sparx_base_node"]["ros__parameters"]
        params.update(serial_port=service.DEVICE, invert_throttle=True)
        with tempfile.TemporaryDirectory() as tmp:
            old, new = (Path(tmp) / name for name in ("old.yaml", "new.yaml"))
            old.write_text(yaml.safe_dump(data))
            args = ["guard_preflight", str(old), "--staged", str(new)]
            with patch("sys.argv", args), contextlib.redirect_stdout(io.StringIO()), (
                contextlib.redirect_stderr(io.StringIO())
            ):
                new.write_text(yaml.safe_dump(data))
                with self.assertRaises(SystemExit):
                    guard_preflight.main()
                params["arm_on_start"] = False
                new.write_text(yaml.safe_dump(data))
                self.assertEqual(guard_preflight.main(), 0)
                params["invert_throttle"] = False
                new.write_text(yaml.safe_dump(data))
                with self.assertRaises(SystemExit):
                    guard_preflight.main()
                throttle, steering = "--approved-throttle-delta", "--approved-steering-delta"

                def accepts(*flags):
                    with patch("sys.argv", [*args, *flags]):
                        try:
                            return guard_preflight.main() == 0
                        except SystemExit:
                            return False
                self.assertTrue(accepts(throttle))
                self.assertFalse(accepts(throttle, steering))
                # The steering flip made on the robot on 28 December.
                params["invert_steering"] = not params["invert_steering"]
                new.write_text(yaml.safe_dump(data))
                self.assertTrue(accepts(throttle, steering))
                self.assertFalse(accepts(throttle))
                self.assertFalse(accepts(steering))
                params["max_throttle_cmd"] = 900
                new.write_text(yaml.safe_dump(data))
                self.assertFalse(accepts(throttle, steering))

    def test_diagnostics_exact_requests_and_role_scope(self):
        command = sparx_diagnostics.command_for
        self.assertIn("sparx-guard.service", command("sparxpi", "status"))
        self.assertIn("sparx-camera.service", command("sparxpi4", "journal camera"))
        self.assertIsNone(command("sparxpi", "journal camera"))
        self.assertIsNone(command("unknown", "status"))
        for request in ("", "id", "sftp", "status; id", "status ", "journal base --follow"):
            self.assertIsNone(command("sparxpi", request))


if __name__ == "__main__":
    unittest.main()
