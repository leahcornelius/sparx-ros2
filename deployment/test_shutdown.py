import asyncio
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from pi_guard import service, transport
from pi_guard.guard import Channel


class Peer:
    def __init__(self):
        self.commands = []
        self.ms = 0

    def exchange(self, command, *, timeout=0.04, target=None):
        self.ms += 1
        ack = None
        if command:
            self.commands.append(command)
            ack = "OK " + command.split()[1]
        return ack, f"STATUS {self.ms} 0 0 0 0 1500 1500 0 300 500 500 0 0 0"


class ShutdownTests(unittest.IsolatedAsyncioTestCase):
    def test_reset_uses_fresh_verified_neutral_without_second_serial_disarm(self):
        with tempfile.TemporaryDirectory() as tmp:
            peer = Peer()
            guard = service.Guard(peer, Path(tmp) / "state")
            channel = Channel(guard)
            challenge = channel.challenge()
            self.assertTrue(challenge["stop"])
            self.assertTrue(challenge["confirmed"])
            commands = list(peer.commands)
            channel.accept(dict(nonce=challenge["nonce"], seq=challenge["seq"],
                                action="reset", confirm="RESET STOP"))
            self.assertFalse(guard.policy["stop"])
            self.assertFalse(guard.armed)
            self.assertIsNone(guard.owner)
            self.assertEqual(peer.commands, commands)

    def test_delayed_fragment_and_late_reply_after_timeout(self):
        class Port:
            now = 0.0
            lines = []
            sent = []

            def write(self, payload):
                cmd = payload.decode().splitlines()[0]
                self.sent.append(cmd)
                seq = int(cmd.split()[1])
                self.lines.extend([(0.17 if seq == 4 else 0.03, f"OK {seq}\n".encode()),
                                   (0.03, b"STAT"),
                                   (0.02, f"US {seq} 0 0 0 0 1500 1500 0 300 500 500 0 0 0\n".encode())])
                return len(payload)

            in_waiting = 128

            def read(self, size):
                delay, data = self.lines.pop(0)
                self.now += delay
                return data

        port = Port()
        with tempfile.TemporaryDirectory() as tmp, patch.object(service.time, "monotonic", lambda: port.now):
            guard = service.Guard(Peer(), Path(tmp) / "state", clock=lambda: port.now)
            guard.peer = service.SerialPeer.__new__(service.SerialPeer)
            guard.peer.port = port
            guard.peer.pending = bytearray()
            self.assertTrue(guard.shutdown())
            self.assertEqual(port.sent, ["STOP 3", "ARM 4 0", "STOP 5", "ARM 6 0"])
            self.assertTrue(guard.policy["stop"])

    def test_repeated_armed_status_never_passes(self):
        with tempfile.TemporaryDirectory() as tmp:
            peer = Peer()
            guard = service.Guard(peer, Path(tmp) / "state")
            original = peer.exchange
            def armed(command, **kwargs):
                ack, status = original(command, **kwargs)
                return ack, status.replace(" 0 0 0 0 1500", " 1 0 0 0 1500")
            peer.exchange = armed
            self.assertFalse(guard.shutdown())
            self.assertEqual(peer.commands[2:], ["STOP 3", "ARM 4 0", "STOP 5", "ARM 6 0",
                                                 "STOP 7", "ARM 8 0"])
            self.assertIsNone(guard.owner)

    def test_storage_fault_remains_a_failure_after_disarm(self):
        with tempfile.TemporaryDirectory() as tmp:
            peer = Peer()
            guard = service.Guard(peer, Path(tmp) / "state")
            guard.failed_storage = True
            self.assertFalse(guard.shutdown())
            self.assertEqual(peer.commands[-1], "ARM 4 0")

    async def test_connected_observer_and_late_claim(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            subprocess.run(
                ("openssl req -x509 -newkey ec -pkeyopt ec_paramgen_curve:P-256 "
                 "-nodes -keyout identity.key -out identity.pem -subj /CN=localhost "
                 "-days 1 -addext subjectAltName=DNS:localhost").split(),
                cwd=tmp, capture_output=True, check=True)
            (folder / "ca.pem").write_bytes((folder / "identity.pem").read_bytes())
            peer = Peer()
            guard = service.Guard(peer, folder / "state", simulation=True)
            stop = asyncio.Event()
            ready = asyncio.get_running_loop().create_future()

            async def listen(*args):
                server = await transport.serve(*args)
                ready.set_result(server.sockets[0].getsockname()[1])
                return server

            with patch.object(service, "serve", listen):
                run = asyncio.create_task(service.run_guard(guard, folder, "127.0.0.1", 0, stop))
                port = await asyncio.wait_for(ready, 2)
                reader, writer = await asyncio.open_connection(
                    "127.0.0.1", port, ssl=transport.context(folder), server_hostname="localhost")
                try:
                    for action in ("watch", "claim"):
                        msg = json.loads(await asyncio.wait_for(reader.readline(), 1))
                        if action == "claim":
                            stop.set()
                        reply = dict(action=action, seq=msg["seq"], nonce=msg["nonce"])
                        writer.write((json.dumps(reply) + "\n").encode())
                    await asyncio.wait_for(run, 2)
                    self.assertEqual(await reader.read(), b"")
                    self.assertIsNone(guard.owner)
                    self.assertEqual(peer.commands[-2:], ["STOP 3", "ARM 4 0"])
                finally:
                    writer.close()

    async def test_unsaved_stop_has_its_own_failure(self):
        with tempfile.TemporaryDirectory() as tmp:
            guard = service.Guard(Peer(), Path(tmp) / "state")
            guard.failed_storage = True
            stop = asyncio.Event()
            stop.set()
            with patch.object(service, "serve", return_value=None), self.assertRaisesRegex(
                service.StopNotSaved, "could not be saved"
            ):
                await service.run_guard(guard, Path(tmp), "127.0.0.1", 0, stop)

    async def test_unconfirmed_shutdown_fails(self):
        with tempfile.TemporaryDirectory() as tmp:
            peer = Peer()
            guard = service.Guard(peer, Path(tmp) / "state")
            stop = asyncio.Event()
            stop.set()
            with patch.object(service, "serve", return_value=None), patch.object(
                peer, "exchange", side_effect=OSError("serial unavailable")
            ), self.assertRaisesRegex(RuntimeError, "disarm unconfirmed"):
                await service.run_guard(guard, Path(tmp), "127.0.0.1", 0, stop)
