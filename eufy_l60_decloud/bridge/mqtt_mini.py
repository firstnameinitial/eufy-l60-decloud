#!/usr/bin/env python3
"""
mqtt_mini.py — minimal dependency-free MQTT 3.1.1 client for the l60-bridge.

The HA box's plain python3 (SSH add-on) has no paho, so this implements just
what the bridge needs: CONNECT (user/pass), PUBLISH QoS0 (+retain), SUBSCRIBE
QoS0, PINGREQ keepalive, and a reader loop with reconnect handled by the
caller (MqttMini raises on any socket error; the bridge's mqtt thread wraps
it in a backoff loop).
"""
import socket
import struct
import threading

CONNACK = 0x20
PUBLISH = 0x30
PUBACK = 0x40
SUBSCRIBE = 0x82
SUBACK = 0x90
PINGREQ = 0xC0
PINGRESP = 0xD0
DISCONNECT = 0xE0


class MqttError(Exception):
    pass


def _enc_len(n):
    out = bytearray()
    while True:
        b = n % 128
        n //= 128
        if n:
            out.append(b | 0x80)
        else:
            out.append(b)
            return bytes(out)


def _enc_str(s):
    b = s.encode("utf-8") if isinstance(s, str) else s
    return struct.pack(">H", len(b)) + b


class MqttMini:
    def __init__(self, host, port=1883, user=None, password=None,
                 client_id="l60-bridge", keepalive=60,
                 lwt_topic=None, lwt_payload=b"offline", timeout=10.0):
        self.host, self.port = host, port
        self.user, self.password = user, password
        self.client_id = client_id
        self.keepalive = keepalive
        self.lwt_topic, self.lwt_payload = lwt_topic, lwt_payload
        self.timeout = timeout
        self._sock = None
        self._send_lock = threading.Lock()
        self._pkt_id = 0

    # -- connection ----------------------------------------------------------
    def connect(self):
        s = socket.create_connection((self.host, self.port), timeout=self.timeout)
        s.settimeout(self.timeout)
        self._sock = s
        flags = 0x02  # clean session
        payload = _enc_str(self.client_id)
        if self.lwt_topic:
            flags |= 0x04
            payload += _enc_str(self.lwt_topic) + _enc_str(self.lwt_payload)
        if self.user is not None:
            flags |= 0x80
            payload += _enc_str(self.user)
        if self.password is not None:
            flags |= 0x40
            payload += _enc_str(self.password)
        vh = _enc_str("MQTT") + bytes([4, flags]) + struct.pack(">H", self.keepalive)
        self._send_raw(bytes([0x10]) + _enc_len(len(vh) + len(payload)) + vh + payload)
        ptype, body = self._read_packet()
        if ptype != CONNACK >> 4 or len(body) < 2 or body[1] != 0:
            rc = body[1] if ptype == CONNACK >> 4 and len(body) >= 2 else -1
            raise MqttError("CONNACK refused, rc=%d" % rc)

    def close(self):
        if self._sock is not None:
            try:
                self._send_raw(bytes([DISCONNECT, 0]))
            except OSError:
                pass
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None

    # -- low level -----------------------------------------------------------
    def _send_raw(self, data):
        with self._send_lock:
            if self._sock is None:
                raise MqttError("not connected")
            self._sock.sendall(data)

    def _recv_exact(self, n):
        buf = b""
        while len(buf) < n:
            chunk = self._sock.recv(n - len(buf))
            if not chunk:
                raise MqttError("broker closed connection")
            buf += chunk
        return buf

    def _read_packet(self):
        """-> (packet_type_high_nibble, body)"""
        hdr = self._recv_exact(1)
        mult, rem = 1, 0
        while True:
            b = self._recv_exact(1)[0]
            rem += (b & 0x7F) * mult
            if not (b & 0x80):
                break
            mult *= 128
            if mult > 128 ** 3:
                raise MqttError("bad remaining-length")
        return hdr[0] >> 4, self._recv_exact(rem) if rem else b""

    # -- public API ----------------------------------------------------------
    def publish(self, topic, payload, retain=False):
        if isinstance(payload, str):
            payload = payload.encode("utf-8")
        body = _enc_str(topic) + payload
        self._send_raw(bytes([PUBLISH | (0x01 if retain else 0)]) + _enc_len(len(body)) + body)

    def subscribe(self, topics):
        """topics: list of topic strings (QoS0). Blocks until SUBACK."""
        self._pkt_id = (self._pkt_id + 1) & 0xFFFF or 1
        pid = self._pkt_id
        body = struct.pack(">H", pid) + b"".join(_enc_str(t) + b"\x00" for t in topics)
        self._send_raw(bytes([SUBSCRIBE]) + _enc_len(len(body)) + body)
        # the reader loop dispatches the SUBACK; wait for it here
        deadline = self.keepalive
        pkt = self._read_packet()
        while pkt[0] != SUBACK >> 4:
            if pkt[0] == PUBLISH >> 4 and self.on_message:
                self._dispatch(pkt[1])
            pkt = self._read_packet()
        if struct.unpack(">H", pkt[1][:2])[0] != pid:
            raise MqttError("SUBACK packet-id mismatch")

    def ping(self):
        self._send_raw(bytes([PINGREQ, 0]))

    # -- reader loop ---------------------------------------------------------
    on_message = None  # callback(topic:str, payload:bytes)

    def _dispatch(self, body):
        tlen = struct.unpack(">H", body[:2])[0]
        topic = body[2:2 + tlen].decode("utf-8", "replace")
        self.on_message(topic, body[2 + tlen:])

    def loop_forever(self):
        """Blocking read loop; dispatches PUBLISH to on_message, answers broker
        pings implicitly via keepalive traffic. Raises on any failure."""
        while True:
            ptype, body = self._read_packet()
            if ptype == PUBLISH >> 4 and self.on_message:
                try:
                    self._dispatch(body)
                except Exception:
                    pass  # a bad command message must not kill the loop
            elif ptype == PINGRESP >> 4:
                pass
            elif ptype == DISCONNECT >> 4:
                raise MqttError("broker sent DISCONNECT")
