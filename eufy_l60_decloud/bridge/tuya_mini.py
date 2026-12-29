#!/usr/bin/env python3
"""
tuya_mini.py — minimal self-contained Tuya LAN protocol 3.3 client.

Vendored for the l60-bridge daemon so it can run on the HA box's plain
python3 (SSH add-on) where pycryptodome / cryptography may be missing.

Scope: 0x55aa framing, AES-128-ECB with the device localKey, DP_QUERY (0x0a),
CONTROL (0x0d), HEART_BEAT (0x09). Framing details mirror tinytuya
(core/message_helper.py, core/header.py) which is verified working against
this device (Tuya LAN 3.3 specification).

AES backend order: pycryptodome (Crypto.Cipher) -> cryptography -> bundled
pure-python AES (always available, ~100x slower but fine for 1 msg/15s).

Protocol 3.3 recap (from tinytuya source):
  send:    payload = AES_ECB(json)                       for DP_QUERY/HEART_BEAT
           payload = b"3.3" + 12*"\0" + AES_ECB(json)    for CONTROL
           frame   = u32BE 0x000055aa, u32BE seq, u32BE cmd,
                     u32BE (len(payload)+8), payload, u32BE crc32(all so far),
                     u32BE 0x0000aa55
  receive: frame as above; a 4-byte retcode follows the header (stripped);
           if payload starts with b"3.3", strip 15-byte version header, then
           AES-ECB decrypt + PKCS7 unpad -> JSON.
"""
import binascii
import json
import socket
import struct
import threading
import time

# ----------------------------------------------------------------------------
# AES backends
# ---------------------------------------------------------------------------

_BACKEND = None
try:  # pycryptodome
    from Crypto.Cipher import AES as _PCD_AES

    def _aes_enc(key, data):
        return _PCD_AES.new(key, _PCD_AES.MODE_ECB).encrypt(data)

    def _aes_dec(key, data):
        return _PCD_AES.new(key, _PCD_AES.MODE_ECB).decrypt(data)

    _BACKEND = "pycryptodome"
except ImportError:
    try:  # cryptography
        from cryptography.hazmat.primitives.ciphers import (
            Cipher as _Cipher, algorithms as _algs, modes as _modes)

        def _aes_enc(key, data):
            e = _Cipher(_algs.AES(key), _modes.ECB()).encryptor()
            return e.update(data) + e.finalize()

        def _aes_dec(key, data):
            d = _Cipher(_algs.AES(key), _modes.ECB()).decryptor()
            return d.update(data) + d.finalize()

        _BACKEND = "cryptography"
    except ImportError:
        pass

if _BACKEND is None:
    # --- pure-python AES-128 (ECB), fallback only ---------------------------
    _SBOX = (
        0x63,0x7c,0x77,0x7b,0xf2,0x6b,0x6f,0xc5,0x30,0x01,0x67,0x2b,0xfe,0xd7,0xab,0x76,
        0xca,0x82,0xc9,0x7d,0xfa,0x59,0x47,0xf0,0xad,0xd4,0xa2,0xaf,0x9c,0xa4,0x72,0xc0,
        0xb7,0xfd,0x93,0x26,0x36,0x3f,0xf7,0xcc,0x34,0xa5,0xe5,0xf1,0x71,0xd8,0x31,0x15,
        0x04,0xc7,0x23,0xc3,0x18,0x96,0x05,0x9a,0x07,0x12,0x80,0xe2,0xeb,0x27,0xb2,0x75,
        0x09,0x83,0x2c,0x1a,0x1b,0x6e,0x5a,0xa0,0x52,0x3b,0xd6,0xb3,0x29,0xe3,0x2f,0x84,
        0x53,0xd1,0x00,0xed,0x20,0xfc,0xb1,0x5b,0x6a,0xcb,0xbe,0x39,0x4a,0x4c,0x58,0xcf,
        0xd0,0xef,0xaa,0xfb,0x43,0x4d,0x33,0x85,0x45,0xf9,0x02,0x7f,0x50,0x3c,0x9f,0xa8,
        0x51,0xa3,0x40,0x8f,0x92,0x9d,0x38,0xf5,0xbc,0xb6,0xda,0x21,0x10,0xff,0xf3,0xd2,
        0xcd,0x0c,0x13,0xec,0x5f,0x97,0x44,0x17,0xc4,0xa7,0x7e,0x3d,0x64,0x5d,0x19,0x73,
        0x60,0x81,0x4f,0xdc,0x22,0x2a,0x90,0x88,0x46,0xee,0xb8,0x14,0xde,0x5e,0x0b,0xdb,
        0xe0,0x32,0x3a,0x0a,0x49,0x06,0x24,0x5c,0xc2,0xd3,0xac,0x62,0x91,0x95,0xe4,0x79,
        0xe7,0xc8,0x37,0x6d,0x8d,0xd5,0x4e,0xa9,0x6c,0x56,0xf4,0xea,0x65,0x7a,0xae,0x08,
        0xba,0x78,0x25,0x2e,0x1c,0xa6,0xb4,0xc6,0xe8,0xdd,0x74,0x1f,0x4b,0xbd,0x8b,0x8a,
        0x70,0x3e,0xb5,0x66,0x48,0x03,0xf6,0x0e,0x61,0x35,0x57,0xb9,0x86,0xc1,0x1d,0x9e,
        0xe1,0xf8,0x98,0x11,0x69,0xd9,0x8e,0x94,0x9b,0x1e,0x87,0xe9,0xce,0x55,0x28,0xdf,
        0x8c,0xa1,0x89,0x0d,0xbf,0xe6,0x42,0x68,0x41,0x99,0x2d,0x0f,0xb0,0x54,0xbb,0x16)
    _INV_SBOX = (
        0x52,0x09,0x6a,0xd5,0x30,0x36,0xa5,0x38,0xbf,0x40,0xa3,0x9e,0x81,0xf3,0xd7,0xfb,
        0x7c,0xe3,0x39,0x82,0x9b,0x2f,0xff,0x87,0x34,0x8e,0x43,0x44,0xc4,0xde,0xe9,0xcb,
        0x54,0x7b,0x94,0x32,0xa6,0xc2,0x23,0x3d,0xee,0x4c,0x95,0x0b,0x42,0xfa,0xc3,0x4e,
        0x08,0x2e,0xa1,0x66,0x28,0xd9,0x24,0xb2,0x76,0x5b,0xa2,0x49,0x6d,0x8b,0xd1,0x25,
        0x72,0xf8,0xf6,0x64,0x86,0x68,0x98,0x16,0xd4,0xa4,0x5c,0xcc,0x5d,0x65,0xb6,0x92,
        0x6c,0x70,0x48,0x50,0xfd,0xed,0xb9,0xda,0x5e,0x15,0x46,0x57,0xa7,0x8d,0x9d,0x84,
        0x90,0xd8,0xab,0x00,0x8c,0xbc,0xd3,0x0a,0xf7,0xe4,0x58,0x05,0xb8,0xb3,0x45,0x06,
        0xd0,0x2c,0x1e,0x8f,0xca,0x3f,0x0f,0x02,0xc1,0xaf,0xbd,0x03,0x01,0x13,0x8a,0x6b,
        0x3a,0x91,0x11,0x41,0x4f,0x67,0xdc,0xea,0x97,0xf2,0xcf,0xce,0xf0,0xb4,0xe6,0x73,
        0x96,0xac,0x74,0x22,0xe7,0xad,0x35,0x85,0xe2,0xf9,0x37,0xe8,0x1c,0x75,0xdf,0x6e,
        0x47,0xf1,0x1a,0x71,0x1d,0x29,0xc5,0x89,0x6f,0xb7,0x62,0x0e,0xaa,0x18,0xbe,0x1b,
        0xfc,0x56,0x3e,0x4b,0xc6,0xd2,0x79,0x20,0x9a,0xdb,0xc0,0xfe,0x78,0xcd,0x5a,0xf4,
        0x1f,0xdd,0xa8,0x33,0x88,0x07,0xc7,0x31,0xb1,0x12,0x10,0x59,0x27,0x80,0xec,0x5f,
        0x60,0x51,0x7f,0xa9,0x19,0xb5,0x4a,0x0d,0x2d,0xe5,0x7a,0x9f,0x93,0xc9,0x9c,0xef,
        0xa0,0xe0,0x3b,0x4d,0xae,0x2a,0xf5,0xb0,0xc8,0xeb,0xbb,0x3c,0x83,0x53,0x99,0x61,
        0x17,0x2b,0x04,0x7e,0xba,0x77,0xd6,0x26,0xe1,0x69,0x14,0x63,0x55,0x21,0x0c,0x7d)
    _RCON = (0x01,0x02,0x04,0x08,0x10,0x20,0x40,0x80,0x1b,0x36)

    def _xtime(a):
        a <<= 1
        if a & 0x100:
            a ^= 0x11b
        return a & 0xff

    def _mul(a, b):
        r = 0
        while b:
            if b & 1:
                r ^= a
            a = _xtime(a)
            b >>= 1
        return r

    def _expand_key(key):
        """AES-128 key expansion -> 176-byte round key schedule."""
        kc = list(key)
        assert len(kc) == 16
        i = 16
        r = 0
        while len(kc) < 176:
            t = kc[-4:]
            if i % 16 == 0:
                t = [_SBOX[t[1]] ^ _RCON[r], _SBOX[t[2]], _SBOX[t[3]], _SBOX[t[0]]]
                r += 1
            for b in t:
                kc.append(kc[-16] ^ b)
            i += 4
        return kc

    def _add_round_key(s, kc, rnd):
        for c in range(4):
            for r_ in range(4):
                s[r_][c] ^= kc[rnd * 16 + c * 4 + r_]

    def _sub_bytes(s):
        for r_ in range(4):
            for c in range(4):
                s[r_][c] = _SBOX[s[r_][c]]

    def _inv_sub_bytes(s):
        for r_ in range(4):
            for c in range(4):
                s[r_][c] = _INV_SBOX[s[r_][c]]

    def _shift_rows(s):
        for r_ in range(1, 4):
            s[r_] = s[r_][r_:] + s[r_][:r_]

    def _inv_shift_rows(s):
        for r_ in range(1, 4):
            s[r_] = s[r_][-r_:] + s[r_][:-r_]

    def _mix_columns(s):
        for c in range(4):
            a = [s[r_][c] for r_ in range(4)]
            s[0][c] = _xtime(a[0]) ^ (_xtime(a[1]) ^ a[1]) ^ a[2] ^ a[3]
            s[1][c] = a[0] ^ _xtime(a[1]) ^ (_xtime(a[2]) ^ a[2]) ^ a[3]
            s[2][c] = a[0] ^ a[1] ^ _xtime(a[2]) ^ (_xtime(a[3]) ^ a[3])
            s[3][c] = (_xtime(a[0]) ^ a[0]) ^ a[1] ^ a[2] ^ _xtime(a[3])

    def _inv_mix_columns(s):
        for c in range(4):
            a = [s[r_][c] for r_ in range(4)]
            s[0][c] = _mul(a[0],14) ^ _mul(a[1],11) ^ _mul(a[2],13) ^ _mul(a[3],9)
            s[1][c] = _mul(a[0],9)  ^ _mul(a[1],14) ^ _mul(a[2],11) ^ _mul(a[3],13)
            s[2][c] = _mul(a[0],13) ^ _mul(a[1],9)  ^ _mul(a[2],14) ^ _mul(a[3],11)
            s[3][c] = _mul(a[0],11) ^ _mul(a[1],13) ^ _mul(a[2],9)  ^ _mul(a[3],14)

    def _to_state(blk):
        return [[blk[r_ + 4 * c] for c in range(4)] for r_ in range(4)]

    def _from_state(s):
        return bytes(s[r_][c] for c in range(4) for r_ in range(4))

    def _encrypt_block(kc, blk):
        s = _to_state(blk)
        _add_round_key(s, kc, 0)
        for rnd in range(1, 10):
            _sub_bytes(s); _shift_rows(s); _mix_columns(s); _add_round_key(s, kc, rnd)
        _sub_bytes(s); _shift_rows(s); _add_round_key(s, kc, 10)
        return _from_state(s)

    def _decrypt_block(kc, blk):
        s = _to_state(blk)
        _add_round_key(s, kc, 10)
        for rnd in range(9, 0, -1):
            _inv_shift_rows(s); _inv_sub_bytes(s); _add_round_key(s, kc, rnd); _inv_mix_columns(s)
        _inv_shift_rows(s); _inv_sub_bytes(s); _add_round_key(s, kc, 0)
        return _from_state(s)

    def _aes_enc(key, data):
        kc = _expand_key(key)
        return b"".join(_encrypt_block(kc, data[i:i + 16]) for i in range(0, len(data), 16))

    def _aes_dec(key, data):
        kc = _expand_key(key)
        return b"".join(_decrypt_block(kc, data[i:i + 16]) for i in range(0, len(data), 16))

    _BACKEND = "pure-python"


def backend():
    return _BACKEND


def _pad(data):
    n = 16 - (len(data) % 16)
    return data + bytes([n]) * n


def _unpad(data):
    if not data:
        raise TuyaError("empty payload after decrypt")
    n = data[-1]
    if n < 1 or n > 16 or len(data) < n:
        raise TuyaError("bad PKCS7 padding (wrong localKey?)")
    return data[:-n]


class TuyaError(Exception):
    pass


class TuyaAuthError(TuyaError):
    """Decrypt/padding/CRC failure — almost always a stale localKey."""


# ----------------------------------------------------------------------------
# 0x55aa framing (protocol 3.3, CRC32 trailer)
# ----------------------------------------------------------------------------

PREFIX = 0x000055AA
SUFFIX = 0x0000AA55
VERSION_HEADER = b"3.3" + 12 * b"\x00"

HEART_BEAT = 0x09
DP_QUERY = 0x0A
CONTROL = 0x0D
# commands whose payload does NOT get the "3.3"+12*0 header (tinytuya header.py)
_NO_VER_HEADER = (DP_QUERY, 0x10, 0x12, HEART_BEAT, 0x2b, 0x2c, 0x2d, 0x0f)

MAX_PAYLOAD = 1 << 20


def _pack(seq, cmd, payload):
    body = struct.pack(">II", seq, cmd) + struct.pack(">I", len(payload) + 8) + payload
    crc = binascii.crc32(body) & 0xFFFFFFFF
    return struct.pack(">I", PREFIX) + body + struct.pack(">II", crc, SUFFIX)


class TuyaMini:
    """One persistent TCP connection to a Tuya 3.3 device (port 6668)."""

    def __init__(self, dev_id, host, local_key, port=6668, timeout=6.0):
        self.dev_id = dev_id
        self.host = host
        self.port = port
        self.key = local_key.encode("utf-8") if isinstance(local_key, str) else local_key
        if len(self.key) != 16:
            raise TuyaError("localKey must be 16 bytes, got %d" % len(self.key))
        self.timeout = timeout
        self._seq = 0
        self._sock = None
        self._lock = threading.Lock()

    # -- connection ----------------------------------------------------------
    def connect(self):
        self.close()
        s = socket.create_connection((self.host, self.port), timeout=self.timeout)
        s.settimeout(self.timeout)
        self._sock = s

    def close(self):
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None

    @property
    def connected(self):
        return self._sock is not None

    # -- low level -----------------------------------------------------------
    def _recv_exact(self, n):
        buf = b""
        while len(buf) < n:
            chunk = self._sock.recv(n - len(buf))
            if not chunk:
                raise TuyaError("connection closed by device")
            buf += chunk
        return buf

    def _recv_frame(self):
        hdr = self._recv_exact(16)
        prefix, seq, cmd, length = struct.unpack(">4I", hdr)
        if prefix != PREFIX:
            raise TuyaError("bad frame prefix 0x%08x" % prefix)
        if length > MAX_PAYLOAD or length < 8:
            raise TuyaError("implausible frame length %d" % length)
        rest = self._recv_exact(length)
        crc, suffix = struct.unpack(">II", rest[-8:])
        if suffix != SUFFIX:
            raise TuyaError("bad frame suffix")
        have = binascii.crc32(hdr + rest[:-8]) & 0xFFFFFFFF
        if crc != have:
            raise TuyaAuthError("frame CRC mismatch")
        payload = rest[:-8]
        retcode = 0
        if len(payload) >= 4:
            retcode = struct.unpack(">I", payload[:4])[0]
            payload = payload[4:]
        return seq, cmd, retcode, payload

    def _roundtrip(self, cmd, obj):
        with self._lock:
            if self._sock is None:
                self.connect()
            raw = json.dumps(obj, separators=(",", ":")).encode("utf-8")
            enc = _aes_enc(self.key, _pad(raw))
            if cmd not in _NO_VER_HEADER:
                enc = VERSION_HEADER + enc
            self._seq += 1
            self._sock.sendall(_pack(self._seq, cmd, enc))
            # read frames until one matches our command class (skip async pushes)
            deadline = time.monotonic() + self.timeout
            while time.monotonic() < deadline:
                seq, rcmd, retcode, payload = self._recv_frame()
                if rcmd in (cmd, cmd | 0x10, 0x08, 0x09):
                    return self._decode(rcmd, retcode, payload)
            raise TuyaError("no reply to cmd 0x%02x" % cmd)

    def _decode(self, cmd, retcode, payload):
        if not payload:
            return {"retcode": retcode}
        data = payload
        if data.startswith(b"3.3"):
            data = data[len(VERSION_HEADER):]
        if data and not data.startswith(b"{"):
            try:
                data = _unpad(_aes_dec(self.key, data))
            except TuyaError as e:
                raise TuyaAuthError(str(e))
        try:
            out = json.loads(data.decode("utf-8"))
        except (ValueError, UnicodeDecodeError) as e:
            raise TuyaError("undecodable payload: %r (%s)" % (data[:64], e))
        if isinstance(out, dict):
            out.setdefault("retcode", retcode)
        return out

    # -- public API ----------------------------------------------------------
    def status(self):
        """DP_QUERY -> dict with 'dps'."""
        t = str(int(time.time()))
        return self._roundtrip(DP_QUERY,
                               {"gwId": self.dev_id, "devId": self.dev_id,
                                "uid": self.dev_id, "t": t})

    def set_dps(self, dps):
        """CONTROL -> device reply (or {} on ack). dps: {"152": "AggN", ...}"""
        t = str(int(time.time()))
        return self._roundtrip(CONTROL,
                               {"devId": self.dev_id, "uid": self.dev_id,
                                "t": t, "dps": dps})

    def heartbeat(self):
        t = str(int(time.time()))
        return self._roundtrip(HEART_BEAT, {"gwId": self.dev_id, "devId": self.dev_id, "t": t})


# ----------------------------------------------------------------------------
# self-test (AES known-answer vector + roundtrip)
# ----------------------------------------------------------------------------

def _selftest():
    key = bytes.fromhex("000102030405060708090a0b0c0d0e0f")
    pt = bytes.fromhex("00112233445566778899aabbccddeeff")
    ct = _aes_enc(key, pt)
    want = "69c4e0d86a7b0430d8cdb78070b4c55a"
    assert ct.hex() == want, "AES KAT failed: %s != %s" % (ct.hex(), want)
    assert _aes_dec(key, ct) == pt, "AES decrypt roundtrip failed"
    # multi-block + padding roundtrip
    blob = _unpad(_aes_dec(key, _aes_enc(key, _pad(b'{"dps":{"160":true}}'))))
    assert blob == b'{"dps":{"160":true}}'
    print("tuya_mini selftest OK (backend=%s)" % _BACKEND)


if __name__ == "__main__":
    _selftest()
