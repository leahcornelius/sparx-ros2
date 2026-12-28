"""Run the robot check tools against the real guard with a simulated ESP32."""
import asyncio
import contextlib
import io
import json
from pathlib import Path
import subprocess
import tempfile
import threading
import unittest
from unittest.mock import patch

from deployment import late_stop, watch_drive, watch_neutral
from pi_guard import service, transport


class Peer:
    """An ESP32 that obeys, so the guard can really arm and drive."""

    def __init__(self):
        self.commands, self.ms, self.armed, self.output = [], 0, 0, (0, 0)

    def exchange(self, command, *, timeout=0.04, target=None):
        self.ms += 1
        ack = None
        if command:
            self.commands.append(command)
            name, seq, *args = command.split()
            ack = "OK " + seq
            self.output = tuple(map(int, args)) if name == "DRV" else (0, 0)
            if name == "ARM":
                self.armed = int(args[0])
        t, s = self.output
        return ack, (f"STATUS {self.ms} {self.armed} 0 {t} {s} {1500 + int(t / 2)} "
                     f"{1500 + int(s / 2)} 0 300 500 500 0 0 0")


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

    def drive(self):
        """Hold a drive command from a second connection until the test ends."""
        ended, moving = threading.Event(), threading.Event()

        def run():
            with self.connect() as tls, tls.makefile("rb") as stream:
                step = 0
                actions = (dict(action="claim"), dict(action="input"), dict(action="arm"),
                           dict(action="input"))
                while not ended.is_set():
                    state = json.loads(stream.readline(2048))
                    if state["feedback"] not in (None, [0, 0]):
                        moving.set()
                    act = (actions[step] if step < len(actions)
                           else dict(action="input", hold=True, x=.5))
                    step += 1
                    tls.sendall(json.dumps({"hold": False, "x": 0, "z": 0, **act,
                                            "seq": state["seq"], "nonce": state["nonce"]}
                                           ).encode() + b"\n")

        worker = threading.Thread(target=run)
        worker.start()
        self.addCleanup(worker.join)
        self.addCleanup(ended.set)
        self.assertTrue(moving.wait(5))

    def stop(self, delay=0):
        """Run the late_stop command line. Return what it printed and its failure."""
        out, failure = io.StringIO(), None
        with patch.object(late_stop, "pi3", lambda: (self.folder, "localhost", self.port)), \
                patch("sys.argv", ["late_stop", str(delay)]), contextlib.redirect_stdout(out):
            try:
                late_stop.main()
            except SystemExit as exc:
                failure = str(exc)
        return out.getvalue(), failure

    def test_stop_passes_only_when_it_ends_a_drive(self):
        self.drive()
        out, failure = self.stop()
        self.assertIsNone(failure)
        self.assertIn("PASS", out)
        self.assertTrue(self.guard.policy["stop"])
        self.assertTrue(any(line.startswith("DRV") for line in self.peer.commands))
        self.assertEqual([line.split()[0] for line in self.peer.commands[-2:]], ["STOP", "ARM"])
        # The stop is latched now, so a second run would prove nothing.
        out, failure = self.stop()
        self.assertNotIn("PASS", out)
        self.assertIn("NO RESULT", failure)

    def test_stop_needs_a_moving_robot(self):
        out, failure = self.stop()
        self.assertNotIn("PASS", out)
        self.assertIn("NO RESULT", failure)
        self.assertFalse(self.guard.policy["stop"])

    def test_ignored_stop_fails(self):
        handle = self.guard.handle
        with patch.object(self.guard, "handle", lambda client, msg: (
                None if msg["action"] == "stop" else handle(client, msg))):
            self.drive()
            out, failure = self.stop()
        self.assertNotIn("PASS", out)
        self.assertIn("FAIL", failure)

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
    def log(self, outputs, marks):
        base = dict.fromkeys(watch_drive.SHOWN)
        times = iter(range(-1, len(outputs)))
        presses = iter(range(len(outputs)))
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            watch_drive.log([{**base, "feedback": output} for output in outputs],
                            lambda: next(presses) in marks, lambda: next(times))
        return out.getvalue()

    def test_times_a_real_stop(self):
        moving = [300, 0]
        text = self.log([[0, 0], moving, moving, moving, None, [0, 0], [0, 0]], {2})
        self.assertIn("MARK, output [300, 0]", text)
        # Unknown feedback must not count as neutral.
        self.assertEqual(text.count("NEUTRAL"), 1)
        self.assertIn("NEUTRAL 3.00 s after the mark", text)
        self.assertNotIn("NO RESULT", text)

    def test_never_reports_neutral_without_a_drive_to_stop(self):
        moving = [300, 0]
        for outputs, marks, expected in (
                ([[0, 0], [0, 0], [0, 0]], {1}, "has not driven yet"),
                ([moving, [0, 0], [0, 0], [0, 0]], {2}, "last output was 2.00 s earlier"),
                ([moving, None, [0, 0]], {1}, "last output was 1.00 s earlier"),
                ([moving, moving, moving], {1}, "neutral was never reported"),
                ([moving, None], {0}, "neutral was never reported")):
            with self.subTest(expected):
                text = self.log(outputs, marks)
                self.assertNotIn("NEUTRAL", text)
                self.assertIn("NO RESULT", text)
                self.assertIn(expected, text)


if __name__ == "__main__":
    unittest.main()
