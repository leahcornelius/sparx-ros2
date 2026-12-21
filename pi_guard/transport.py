"""Dedicated mutually authenticated TLS stream. No remote command execution."""

import asyncio
import json
import ssl

from .guard import TICK, Channel


def context(folder, server=False):
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER if server else ssl.PROTOCOL_TLS_CLIENT)
    ctx.minimum_version = ssl.TLSVersion.TLSv1_3
    ctx.load_verify_locations(cafile=str(folder / "ca.pem"))
    ctx.load_cert_chain(folder / "identity.pem", folder / "identity.key")
    ctx.verify_mode = ssl.CERT_REQUIRED
    return ctx


async def watchdog(guard):
    while True:
        await asyncio.sleep(TICK)
        guard.tick()


async def dialog(guard, send, receive, stopping=None):
    channel = Channel(guard)
    error = ""
    try:
        while stopping is None or not stopping.is_set():
            start = guard.clock()
            await asyncio.wait_for(send(json.dumps(channel.challenge(error))), 0.1)
            payload = await asyncio.wait_for(receive(), 0.35)
            if (stopping is not None and stopping.is_set()) or not payload or len(payload) > 1024:
                break
            data = json.loads(payload)
            if type(data) != dict:
                break
            try:
                channel.accept(data)
                error = ""
            except ValueError as exc:
                error = str(exc)
            await asyncio.sleep(max(0, 0.05 - (guard.clock() - start)))
    finally:
        channel.close()


async def serve(guard, folder, host, port, stopping=None):
    async def connected(reader, writer):
        async def send(data):
            writer.write(data.encode() + b"\n")
            await writer.drain()

        try:
            await dialog(guard, send, reader.readline, stopping)
        except (OSError, ValueError, TimeoutError):
            pass
        finally:
            writer.close()

    return await asyncio.start_server(
        connected,
        host,
        port,
        ssl=context(folder, True),
        limit=1024,
        ssl_handshake_timeout=2,
        ssl_shutdown_timeout=1,
    )


async def relay(folder, ws):
    # No destination, client identity or credentials are accepted from browser input.
    host = (folder / "host").read_text().strip()
    reader, writer = await asyncio.wait_for(
        asyncio.open_connection(
            host, 9443, ssl=context(folder), server_hostname=host, limit=2048
        ),
        2,
    )
    try:
        while True:
            line = await asyncio.wait_for(reader.readline(), 0.4)
            if not line:
                break
            await asyncio.wait_for(ws.send_text(line.decode()), 0.1)
            payload = await asyncio.wait_for(ws.receive_text(), 0.3)
            if "\n" in payload or len(payload) > 1024:
                break
            writer.write(payload.encode() + b"\n")
            await asyncio.wait_for(writer.drain(), 0.1)
    finally:
        writer.close()
