"""Offline FIFO model. No device, socket or real sleeps."""
import tempfile
import os
import pty
import threading
import unittest
from pathlib import Path
from unittest.mock import patch

from pi_guard import service
from pi_guard.guard import Channel


class SerialIntegration(unittest.TestCase):
    def test_real_pyserial_backlog(self):
        import serial

        master, slave = pty.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        port = self.enterContext(serial.Serial(os.ttyname(slave), 115200, timeout=.008))
        peer = service.SerialPeer.__new__(service.SerialPeer)
        peer.port, peer.pending = port, bytearray()
        old = b"STATUS 10 0 0 0 0 1500 1500 0 300 500 500 0 0 0\n"
        os.write(master, (b"OK 41\n" + old) * 32)
        request = bytearray()

        def device():
            import select
            while not request.endswith(b"STATUS\n"):
                if not select.select([master], [], [], 1)[0]:
                    return
                request.extend(os.read(master, 128))
            os.write(master, b"OK 42\nTEL sample\n" + old.replace(b"10 ", b"20 "))

        worker = threading.Thread(target=device)
        worker.start()
        try:
            ack, status = peer.exchange("ARM 42 0")
        finally:
            worker.join()
        self.assertEqual(request, b"ARM 42 0\nSTATUS\n")
        self.assertEqual(ack, "OK 42")
        self.assertTrue(status.startswith("STATUS 20 "))
        self.assertEqual(peer.skipped, 64)


class Wire:
    def __init__(self):
        self.now = 1.
        self.pending = []
        self.sent = []
        self.armed = self.late = False
        self.output = (0, 0)

    def write(self, data):
        cmd = data.decode().splitlines()[0]
        self.sent.append(cmd)
        if cmd != "STATUS":
            if cmd.startswith("ARM "):
                self.armed = cmd.endswith(" 1")
            words = cmd.split()
            self.output = tuple(map(int, words[2:])) if words[0] == "DRV" else (0, 0)
            self.pending.append(f"OK {cmd.split()[1]}\n".encode())
        ms = round(self.now * 1000)
        t, s = self.output
        self.pending.append(
            f"STATUS {ms} {int(self.armed)} 0 {t} {s} {1500 + int(t / 2)} {1500 + int(s / 2)} "
            "0 300 500 500 0 0 0\n".encode())
        return len(data)

    @property
    def in_waiting(self):
        return len(self.pending[0]) if self.pending else 0

    def read(self, size):
        if self.late or not self.pending:
            self.late = False
            self.now += .041
            return b""
        self.now += .001
        data = self.pending.pop(0)
        if len(data) > size:
            self.pending.insert(0, data[size:])
        return data[:size]


class Sync(unittest.TestCase):
    def setUp(self):
        self.w = Wire()
        self.enterContext(patch.object(service.time, "monotonic", lambda: self.w.now))
        peer = service.SerialPeer.__new__(service.SerialPeer)
        peer.port = self.w
        peer.pending = bytearray()
        path = Path(self.enterContext(tempfile.TemporaryDirectory())) / "state"
        self.g = service.Guard(peer, path, clock=lambda: self.w.now, simulation=True)

    def session(self):
        for action in ("claim", "input", "arm"):
            self.g.handle("test", dict(action=action, hold=False, x=0, z=0))
        self.assertTrue(self.g.armed)
        self.g.handle("test", dict(action="release"))
        self.assertTrue(self.g.info("test")["confirmed"])

    def test_single_late_poll(self):
        self.w.late = True
        self.w.now += .12
        self.g.tick()
        for _ in range(600):
            self.w.now += .12
            self.g.tick()
            self.assertTrue(self.g.info("test")["confirmed"])
        for _ in range(30):
            self.session()
        self.assertFalse(self.w.pending)

    def test_backlog_fragmented_and_interleaved(self):
        self.w.pending.extend([b"OK 1\nSTAT", b"US old\nTEL x\n"] +
                              [b"STATUS old\n"] * 15)
        self.session()
        self.assertFalse(self.w.pending)

    def test_fragment_across_timeout(self):
        self.w.pending.append(b"TEL frag")
        with self.assertRaisesRegex(OSError, "Incomplete"):
            self.g.peer.read(self.w.now + .04)
        self.w.pending.append(b"ment\n")
        self.session()

    def test_wrong_or_missing_ack_never_confirms(self):
        write = self.w.write
        def broken(data):
            n = write(data)
            if data.startswith(b"ARM"):
                self.w.pending[0] = b"OK 1\n"
            return n

        with patch.object(self.w, "write", broken):
            with self.assertRaisesRegex(ValueError, "Disarm unconfirmed"):
                self.session()
            self.assertIsNone(self.g.owner)
            self.assertFalse(self.g.info("test")["confirmed"])
            self.g.policy["stop"] = True
            with self.assertRaisesRegex(ValueError, "Verify disarm"):
                self.g.handle("test", dict(action="reset", confirm="RESET STOP"))
            self.assertTrue(self.g.policy["stop"])
        self.w.now += .12
        self.g.tick()
        self.assertTrue(self.g.info("test")["confirmed"])
        self.assertEqual(self.w.sent.count("ARM 3 1"), 1)
        self.assertEqual(self.w.sent[-1], "ARM 7 0")
        self.assertIsNone(self.g.owner)
        self.assertTrue(self.g.policy["stop"])

    def test_original_error_and_both_cleanup_failures(self):
        with patch.object(self.w, "read", return_value=b"ERR 3 BAD_ARM_ARGS\n"), \
                patch("sys.stderr") as err:
            with self.assertRaisesRegex(ValueError, "Disarm unconfirmed"):
                self.session()
            log = str(err.write.call_args_list)
            for item in ("BAD_ARM_ARGS", "ARM 1", "STOP", "ARM 0"):
                self.assertIn(item, log)
        self.assertEqual(self.w.sent[2:], ["ARM 3 1", "STOP 4", "ARM 5 0"])

    def test_lost_drive_ack_no_replay(self):
        for action in ("claim", "input", "arm"):
            self.g.handle("test", dict(action=action, hold=False, x=0, z=0))
        self.w.late = True
        with self.assertRaisesRegex(ValueError, "unconfirmed"):
            self.g.handle("test", dict(action="input", hold=False, x=0, z=0))
        self.assertEqual(self.w.sent[3:], ["DRV 4 0 0", "STOP 5", "ARM 6 0"])
        self.assertIsNone(self.g.owner)
        self.assertTrue(self.g.info("test")["confirmed"])

    def test_frozen_clock(self):
        self.w.now += .12
        with patch.object(self.g.peer, "exchange", return_value=(
                None, f"STATUS {self.g.last_ms} 0 0 0 0 1500 1500 0 300 500 500 0 0 0")):
            with self.assertRaisesRegex(OSError, "Frozen"):
                self.g.exchange()

    def test_full_throttle_preserves_steering_limit_and_deadman(self):
        for action in ("claim", "input", "arm", "input"):
            self.g.handle("test", dict(action=action, hold=False, x=0, z=0))
        with patch.object(self.g, "exchange") as exchange:
            for _ in range(20):
                self.w.now += .05
                self.g.at = self.w.now  # The patched exchange cannot refresh feedback.
                self.g.handle("test", dict(action="input", hold=True, x=.5, z=.9))
            exchange.assert_called_with("DRV", "1000 600", (True, (1000, 600)))
            exchange.reset_mock()
            self.g.handle("test", dict(action="input", hold=False, x=.5, z=.9))
            exchange.assert_called_once_with("DRV", "0 0", (True, (0, 0)))
        inverted = service.Calibration(invert_steering=True)
        self.assertEqual(inverted.convert(-.5, .9), (-1000, -600))

    def reply(self, channel, action, delay=0.0, **changes):
        state = channel.challenge()
        self.w.now += delay
        channel.accept(dict(action=action, seq=state["seq"], nonce=state["nonce"],
                            x=0, z=0, hold=False) | changes)

    def drive(self):
        owner = Channel(self.g)
        for action in ("claim", "input", "arm", "input"):
            self.reply(owner, action)
        for _ in range(20):
            self.reply(owner, "input", delay=.03, x=.5, hold=True)
        self.assertEqual(self.g.output, (1000, 0))
        return owner

    def test_late_stop_from_another_client_is_honoured(self):
        owner, observer = self.drive(), Channel(self.g)
        state = observer.challenge()
        for _ in range(4):
            self.w.now += .04
            self.reply(owner, "input", x=.5, hold=True)
        self.assertEqual(self.g.owner, owner.client)
        observer.accept(dict(action="stop", seq=state["seq"], nonce=state["nonce"]))
        self.assertTrue(self.g.policy["stop"])
        self.assertIsNone(self.g.owner)
        self.assertEqual([c.split()[0] for c in self.w.sent[-2:]], ["STOP", "ARM"])
        self.assertTrue(self.g.info("test")["confirmed"])
        with self.assertRaisesRegex(ValueError, "latched"):
            self.reply(owner, "input", x=.5, hold=True)
        self.reply(observer, "watch")  # The channel stays usable after a late stop.

    def test_stop_with_a_wrong_challenge_is_honoured(self):
        for changes in (dict(nonce="old"), dict(seq=99)):
            with self.subTest(changes):
                self.drive()
                self.reply(Channel(self.g), "stop", **changes)
                self.assertTrue(self.g.policy["stop"])
                self.assertIsNone(self.g.owner)
                self.g.handle("test", dict(action="reset", confirm="RESET STOP"))

    def test_other_late_messages_stay_rejected(self):
        for action in ("input", "arm", "claim", "reset", "release", "watch"):
            with self.subTest(action):
                owner = self.drive()
                with self.assertRaisesRegex(ValueError, "Expired"):
                    self.reply(owner, action, delay=.16, x=.5, hold=True)
                self.assertIsNone(self.g.owner)
                self.assertFalse(self.g.armed)
