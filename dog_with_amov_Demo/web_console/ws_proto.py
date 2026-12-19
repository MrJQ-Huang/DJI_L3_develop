"""Small, bounded RFC 6455 server and AGW1 codec."""

import asyncio
import base64
import hashlib
import json
from pathlib import Path
import struct
from urllib.parse import parse_qs, urlsplit
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
HEADER = struct.Struct("<4sIII")
LIMIT = 65536


def pack_frame(dog, uav, meta):
    dog_a = np.asarray(dog)[:, :3] if len(dog) else np.empty((0, 3), dtype=np.float32)
    uav_a = np.asarray(uav)[:, :3] if len(uav) else np.empty((0, 3), dtype=np.float32)
    inv_scale = 500.0
    if "mode" in meta:
        max_abs = max(
            float(np.abs(dog_a).max()) if len(dog_a) else 0.0,
            float(np.abs(uav_a).max()) if len(uav_a) else 0.0,
        )
        if max_abs > 64.0:
            coord_scale = round(max(0.002, min(0.02, max_abs / 32000.0)), 5)
            inv_scale = 1.0 / coord_scale
            meta = dict(meta, coord_scale=coord_scale)

    def xyz(a):
        return np.clip(np.rint(a * inv_scale), -32768, 32767).astype("<i2").tobytes()

    data = json.dumps(meta, separators=(",", ":"), allow_nan=False).encode()
    return HEADER.pack(b"AGW1", len(data), len(dog_a), len(uav_a)) + data + xyz(dog_a) + xyz(uav_a)


def accept_key(key):
    if len(base64.b64decode(key, validate=True)) != 16:
        raise ValueError()
    return base64.b64encode(
        hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest()
    ).decode()


def frame(op, data):
    n = len(data)
    size = bytes([n]) if n < 126 else struct.pack("!BH", 126, n) if n < 65536 else struct.pack("!BQ", 127, n)
    return bytes([128 | op]) + size + data


async def read_frame(reader):
    read = reader.readexactly
    a, b = await read(2)
    fin, op, n = a & 128, a & 15, b & 127
    if a & 112 or not b & 128 or op not in (0, 1, 2, 8, 9, 10) or (op >= 8 and (not fin or n > 125)):
        raise ValueError()
    if n > 125:
        k = n
        n = int.from_bytes(await read(2 if k == 126 else 8), "big")
        if n < (126 if k == 126 else 65536):
            raise ValueError()
    if n > LIMIT:
        raise ValueError()
    mask = await read(4)
    return fin, op, bytes(x ^ mask[i % 4] for i, x in enumerate(await read(n)))


async def websocket(r, w, app, local):
    queue = asyncio.Queue(2)
    app.clients.add(queue)

    async def send(op, data):
        w.write(frame(op, data))
        await asyncio.wait_for(w.drain(), 4)

    async def pump():
        try:
            while True:
                await send(2, await queue.get())
        finally:
            w.close()

    async def heartbeat():
        try:
            while True:
                await asyncio.sleep(15)
                await send(9, b"ag")
        finally:
            w.close()

    tasks = [asyncio.create_task(c()) for c in (pump, heartbeat)]
    partial = None
    try:
        while True:
            fin, op, data = await asyncio.wait_for(read_frame(r), 45)
            if op == 8:
                if len(data) == 1:
                    raise ValueError()
                if data:
                    code = int.from_bytes(data[:2], "big")
                    if not (1000 <= code <= 1014 and code not in (1004, 1005, 1006) or 3000 <= code < 5000):
                        raise ValueError()
                    data[2:].decode()
                await send(8, data)
                return
            if op == 9:
                await send(10, data)
                continue
            if op == 10:
                continue
            if op == 2 or (op == 0) != (partial is not None):
                raise ValueError()
            if op:
                partial = bytearray()
            partial.extend(data)
            if len(partial) > LIMIT:
                raise ValueError()
            if not fin:
                continue
            msg = partial.decode()
            partial = None
            try:
                obj = json.loads(msg)
                if not isinstance(obj, dict):
                    raise ValueError()
                if obj.get("cmd") == "web_ping":
                    reply = dict(type="web_pong", client_ts=obj.get("client_ts"))
                elif local:
                    reply = await app.control(obj)
                else:
                    reply = dict(type="error", message="远程访问仅允许观察")
                out = json.dumps(reply, allow_nan=False).encode()
            except (ValueError, TypeError, RecursionError):
                out = b'{"type":"error","message":"Invalid command"}'
            await send(1, out)
    except (UnicodeError, ValueError):
        await send(8, struct.pack("!H", 1002))
    finally:
        app.clients.discard(queue)
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)


def asset(path):
    if path == "/":
        path = "/static/index.html"
    if path == "/robot_model/X30.urdf":
        return ROOT / "robot_model/X30.urdf"
    for prefix, base in (
        ("/static/", ROOT / "web_console/static"),
        ("/meshes/", ROOT / "robot_model/meshes"),
    ):
        if path.startswith(prefix):
            name = path[len(prefix) :]
            if "\\" in name or ":" in name or ".." in name or not name.isascii():
                return
            f = (base / name).resolve()
            if base in f.parents and f.is_file() and (prefix == "/static/" or f.suffix == ".STL"):
                return f


async def handle(r, w, app):
    try:
        head = await asyncio.wait_for(r.readuntil(b"\r\n\r\n"), 5)
        first, *lines = head.decode("latin1").split("\r\n")
        method, raw_target, _ = first.split()
        headers = {k.lower(): v.strip() for k, _, v in (l.partition(":") for l in lines)}
        parsed_url = urlsplit(raw_target)
        path, query = parsed_url.path, parsed_url.query
        host = headers.get("host", "")
        local = w.get_extra_info("peername")[0] in ("127.0.0.1", "::1") and urlsplit(
            "//" + host
        ).hostname in ("localhost", "127.0.0.1", "::1")
        if (
            method == "GET"
            and path == "/ws"
            and headers.get("upgrade", "").lower() == "websocket"
            and "upgrade" in headers.get("connection", "").lower()
            and headers.get("sec-websocket-version") == "13"
            and headers.get("origin", "http://" + host) == "http://" + host
        ):
            key = accept_key(headers.get("sec-websocket-key", ""))
            w.write(
                f"HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: {key}\r\n\r\n".encode()
            )
            await websocket(r, w, app, local)
            return
        code, mime, cache, body = "404 Not Found", "text/plain", "no-store", b"Not found"
        if method == "GET":
            f = asset(path)
            if path == "/api/status":
                code, mime, body = "200 OK", "application/json", json.dumps(app.status()).encode()
            elif path == "/api/replay_image" and getattr(app, "player", None) is not None:
                qs = parse_qs(query)
                idx = int(qs.get("idx", ["-1"])[0])
                jpg = app.player.get_rgb_jpeg(idx)
                if jpg is not None:
                    code, mime, cache, body = "200 OK", "image/jpeg", "public, max-age=300", jpg
            elif f:
                code, body = "200 OK", f.read_bytes()
                mime = {
                    ".js": "text/javascript",
                    ".css": "text/css",
                    ".html": "text/html",
                    ".urdf": "application/xml",
                }.get(f.suffix, "application/octet-stream")
                if f.suffix == ".STL":
                    cache = "public, max-age=3600"
        w.write(
            f"HTTP/1.1 {code}\r\nContent-Length: {len(body)}\r\nContent-Type: {mime}\r\nCache-Control: {cache}\r\nConnection: close\r\nX-Frame-Options: DENY\r\n\r\n".encode()
            + body
        )
        await w.drain()
    except (
        ValueError,
        OSError,
        asyncio.IncompleteReadError,
        asyncio.LimitOverrunError,
        asyncio.TimeoutError,
    ):
        pass
    finally:
        w.close()
