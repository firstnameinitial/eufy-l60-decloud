#!/usr/bin/env python3
"""
ws_server.py — minimal dependency-free WebSocket (RFC 6455) broadcast server
for the l60-bridge live wire.

Map cards connect with the browser WebSocket API and consume
one JSON object per text frame (JSON live-wire format). Browsers mask
client->server frames; server->client frames are unmasked. Supports text,
ping/pong (both protocol-level and the cards' JSON {"ping":t0} convention),
and close. Each client gets a bounded send queue; a slow client drops frames
instead of stalling the telemetry pump.
"""
import base64
import hashlib
import json
import socket
import struct
import threading

_GUID = b"258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

OP_TEXT = 0x1
OP_CLOSE = 0x8
OP_PING = 0x9
OP_PONG = 0xA

QUEUE_MAX = 200  # frames; at ~10 Hz lidar this is ~20 s of slack


def _accept_key(key):
    return base64.b64encode(hashlib.sha1(key.encode() + _GUID).digest()).decode()


def _frame(opcode, payload=b""):
    n = len(payload)
    if n < 126:
        hdr = bytes([0x80 | opcode, n])
    elif n < 65536:
        hdr = bytes([0x80 | opcode, 126]) + struct.pack(">H", n)
    else:
        hdr = bytes([0x80 | opcode, 127]) + struct.pack(">Q", n)
    return hdr + payload


class Client:
    def __init__(self, server, sock, addr):
        self.server, self.sock, self.addr = server, sock, addr
        self.queue = []
        self.cond = threading.Condition()
        self.alive = True
        threading.Thread(target=self._writer, daemon=True,
                         name="ws-writer-%s" % (addr,)).start()
        threading.Thread(target=self._reader, daemon=True,
                         name="ws-reader-%s" % (addr,)).start()

    def send(self, data):
        """data: str (text) — queued; oldest dropped when the queue is full."""
        with self.cond:
            if len(self.queue) >= QUEUE_MAX:
                self.queue.pop(0)
            self.queue.append(data)
            self.cond.notify()

    def close(self):
        self.alive = False
        with self.cond:
            self.cond.notify()
        try:
            self.sock.close()
        except OSError:
            pass

    def _writer(self):
        while self.alive:
            with self.cond:
                while self.alive and not self.queue:
                    self.cond.wait(timeout=5)
                if not self.alive:
                    break
                data, self.queue = self.queue, []
            try:
                for msg in data:
                    self.sock.sendall(_frame(OP_TEXT, msg.encode("utf-8")))
            except OSError:
                break
        self.close()
        self.server._drop(self)

    def _reader(self):
        try:
            while self.alive:
                op, payload = _recv_frame(self.sock)
                if op is None or op == OP_CLOSE:
                    break
                if op == OP_PING:
                    self.sock.sendall(_frame(OP_PONG, payload))
                elif op == OP_TEXT:
                    self.server._on_text(self, payload)
        except OSError:
            pass
        self.close()
        self.server._drop(self)


def _recv_exact(sock, n):
    buf = b""
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise OSError("closed")
        buf += chunk
    return buf


def _recv_frame(sock):
    hdr = _recv_exact(sock, 2)
    opcode = hdr[0] & 0x0F
    masked = hdr[1] & 0x80
    n = hdr[1] & 0x7F
    if n == 126:
        n = struct.unpack(">H", _recv_exact(sock, 2))[0]
    elif n == 127:
        n = struct.unpack(">Q", _recv_exact(sock, 8))[0]
    if n > 1 << 20:
        raise OSError("frame too large")
    mask = _recv_exact(sock, 4) if masked else None
    payload = _recv_exact(sock, n) if n else b""
    if mask:
        payload = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
    return opcode, payload


class WSServer(threading.Thread):
    """Broadcast JSON server. broadcast(obj) -> every connected client."""

    def __init__(self, port, token=None, on_text=None, on_connect=None):
        super().__init__(daemon=True, name="ws-server")
        self.port = port
        self.token = token  # if set, require ?token=<token> in the GET path
        self.on_text = on_text  # callback(client, text)
        self.on_connect = on_connect  # callback(client) after handshake
        self._clients = []
        self._lock = threading.Lock()
        self._sock = None
        self._stop = threading.Event()

    def run(self):
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind(("", self.port))
        self._sock.listen(8)
        self._sock.settimeout(1.0)
        while not self._stop.is_set():
            try:
                csock, addr = self._sock.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                client = self._handshake(csock, addr)
            except OSError:
                try:
                    csock.close()
                except OSError:
                    pass
                continue
            if client:
                with self._lock:
                    self._clients.append(client)
                if self.on_connect:
                    try:
                        self.on_connect(client)
                    except Exception:
                        pass

    def stop(self):
        self._stop.set()
        if self._sock:
            try:
                self._sock.close()
            except OSError:
                pass

    def client_count(self):
        with self._lock:
            return len(self._clients)

    def broadcast(self, obj):
        msg = obj if isinstance(obj, str) else json.dumps(obj, separators=(",", ":"))
        with self._lock:
            clients = list(self._clients)
        for c in clients:
            c.send(msg)

    def _drop(self, client):
        with self._lock:
            if client in self._clients:
                self._clients.remove(client)

    def _on_text(self, client, payload):
        text = payload.decode("utf-8", "replace")
        if self.on_text:
            self.on_text(client, text)

    def _handshake(self, csock, addr):
        csock.settimeout(5.0)
        req = b""
        while b"\r\n\r\n" not in req:
            chunk = csock.recv(4096)
            if not chunk:
                raise OSError("closed during handshake")
            req += chunk
            if len(req) > 16384:
                raise OSError("oversized handshake")
        head = req.split(b"\r\n\r\n", 1)[0].decode("latin1")
        lines = head.split("\r\n")
        path = lines[0].split(" ")[1] if lines and " " in lines[0] else "/"
        headers = {}
        for line in lines[1:]:
            if ":" in line:
                k, v = line.split(":", 1)
                headers[k.strip().lower()] = v.strip()
        if "upgrade" not in headers.get("connection", "").lower() \
                or "sec-websocket-key" not in headers:
            csock.sendall(b"HTTP/1.1 426 Upgrade Required\r\nContent-Length: 0\r\n\r\n")
            raise OSError("not a websocket request")
        if self.token is not None:
            want = "token=" + self.token
            if want not in path:
                csock.sendall(b"HTTP/1.1 403 Forbidden\r\nContent-Length: 0\r\n\r\n")
                raise OSError("bad token")
        csock.sendall((
            "HTTP/1.1 101 Switching Protocols\r\n"
            "Upgrade: websocket\r\n"
            "Connection: Upgrade\r\n"
            "Sec-WebSocket-Accept: %s\r\n\r\n" % _accept_key(headers["sec-websocket-key"])
        ).encode())
        csock.settimeout(None)
        return Client(self, csock, addr)
