"""Run the robot check tools against the real guard with a simulated ESP32."""
import asyncio
import contextlib
import io
from pathlib import Path
import subprocess
import tempfile
import threading
import unittest

from deployment import late_stop, watch_drive, watch_neutral
from deployment.test_shutdown import Peer
from pi_guard import service, transport


class LiveGuard(unittest.TestCase):
    def setUp(self):
        self.folder = Path(self.enterContext(tempfile.TemporaryDirectory()))
        subprocess.run(
            ("openssl req -x509 -newkey ec -pkeyopt ec_paramgen_curve:P-256 "
             "-nodes -keyout identity.key -out identity.pem -subj /CN=localhost "
             "-days 1 -addext subjectAltName=DNS:localhost").split(),
            cwd=self.folder, capture_output=True, check=True)
        (self.folder / "ca.pem").write_bytes((self.folder / "identity.pem").read_bytes())
        self.peer = Peer()
        self.guard = service.Guard(self.peer, self.folder / "state", simulation=True)
        ready = threading.Event()

        async def run():
            server = await transport.serve(self.guard, self.folder, "localhost", 0)
            self.port = server.sockets[0].getsockname()[1]
            self.loop, self.done = asyncio.get_running_loop(), asyncio.Event()
            ready.set()
            await self.done.wait()
            server.close()

        worker = threading.Thread(target=asyncio.run, args=(run(),))
        worker.start()
        self.addCleanup(worker.join)
        self.assertTrue(ready.wait(5))
        self.addCleanup(lambda: self.loop.call_soon_threadsafe(self.done.set))

    def connect(self):
        return watch_neutral.connect(self.folder, "localhost", self.port)

    def test_stop_latches_and_disarms(self):
        with self.connect() as tls:
            state = late_stop.late_stop(tls, 0)
        self.assertEqual((state["stop"], state["owner"], state["armed"], state["feedback"]),
                         (True, None, False, [0, 0]))
        self.assertEqual(self.peer.commands[-2:], ["STOP 3", "ARM 4 0"])

    def test_watching_sends_nothing_to_the_motors(self):
        with self.connect() as tls:
            states = watch_neutral.frames(tls)
            for _ in range(5):
                state = next(states)
                self.assertFalse(state["error"])
            states.close()
        self.assertFalse(state["stop"])
        self.assertEqual(self.peer.commands, ["STOP 1", "ARM 2 0"])


class Log(unittest.TestCase):
    def test_reports_changes_and_time_to_neutral(self):
        base = dict.fromkeys(watch_drive.SHOWN)
        outputs = [[0, 0], [300, 0], [300, 0], [300, 0], None, [0, 0], [0, 0]]
        times = iter([0, 0, 1, 2, 3, 4, 5, 6])
        marks = iter([False, False, True, False, False, False, False])
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            watch_drive.log([{**base, "feedback": output} for output in outputs],
                            lambda: next(marks), lambda: next(times))
        lines = out.getvalue().splitlines()
        self.assertEqual(len(lines), 6)
        self.assertIn("MARK, output [300, 0]", lines[2])
        # Unknown feedback must not count as neutral.
        self.assertIn("NEUTRAL 3.00 s after the mark", lines[5])


if __name__ == "__main__":
    unittest.main()
