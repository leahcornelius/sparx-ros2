import asyncio
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from pi_guard import service, transport


class Peer:
    def __init__(self):
        self.commands = []
        self.ms = 0

    def exchange(self, command):
        self.ms += 1
        ack = None
        if command:
            self.commands.append(command)
            ack = "OK " + command.split()[1]
        return ack, f"STATUS {self.ms} 0 0 0 0 1500 1500 0 300 500 500 0 0 0"


class ShutdownTests(unittest.IsolatedAsyncioTestCase):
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
