#!/usr/bin/env python3
"""
mrpt_lib.py — streaming parser for the Eufy RoboVac L60 telemetry stream
(TCP 6000, unauthenticated; device starts streaming on connect — see
MRPT :6000 binary stream).

Standalone MRPT binary stream parser into a library: feed() bytes,
get decoded frame dicts back. Wire format (little-endian):

    [11-byte ASCII "MRPTMessage"][u32LE msg_type][u32LE payload_len][payload]

Types: 101=COccupancyGridMap2D (CArchive envelope), 303/304=CStringList
(exception/mode, CArchive envelope), 306=RobotState (232 B raw struct),
307=LidarScan360 (1928 B raw struct).
"""
import struct

MAGIC = b"MRPTMessage"
HEADER_LEN = 19
MAX_PAYLOAD = 4 << 20

MT_MAP = 101
MT_EXCEPTION = 303
MT_MODE = 304
MT_STATE = 306
MT_LIDAR = 307

MSG_NAMES = {101: "OccupancyGridMap", 303: "CStringList(exception)",
             304: "CStringList(mode)", 306: "RobotState", 307: "LidarScan360"}


def _read_object_header(p):
    """MRPT CArchive::WriteObject envelope: class-name flag/len, name, version."""
    if not p or not (p[0] & 0x80):
        return None
    n = p[0] & 0x7F
    if 1 + n + 1 > len(p):
        return None
    return p[1:1 + n].decode("ascii", "replace"), p[1 + n], 2 + n


def _parse_stringlist(p):
    hdr = _read_object_header(p)
    if not hdr or hdr[0] != "CStringList":
        return None
    _, _, o = hdr
    if o + 4 > len(p):
        return None
    (count,) = struct.unpack_from("<I", p, o)
    o += 4
    strs = []
    for _ in range(min(count, 256)):
        if o + 4 > len(p):
            break
        (n,) = struct.unpack_from("<I", p, o)
        o += 4
        strs.append(p[o:o + n].decode("ascii", "replace"))
        o += n
    return strs


def _parse_map(p):
    hdr = _read_object_header(p)
    if not hdr or hdr[0] != "COccupancyGridMap2D":
        return None
    _, _, o = hdr
    o += 1  # bits/cell
    size_x, size_y = struct.unpack_from("<II", p, o)
    o += 8
    x_min, x_max, y_min, y_max, res = struct.unpack_from("<5f", p, o)
    o += 20
    n = size_x * size_y
    cells = bytes(p[o:o + n]) if o + n <= len(p) else None   # raw occupancy cells (1 byte each)
    return {"size_x": size_x, "size_y": size_y,
            "x_min": x_min, "x_max": x_max, "y_min": y_min, "y_max": y_max,
            "resolution": res, "cells_off": o, "cells": cells}


def _parse_state(p):
    if len(p) < 0xE8:
        return None
    tick = struct.unpack_from("<I", p, 4)[0]
    # Pose = (x, y, yaw) doubles at 0x70 (duplicated at 0x88), map-frame metres/rad, dock ~ origin.
    # RE'd 0x18 is always 0 and the old
    # "roll, pitch, yaw @0x70" read the real x as yaw — the live vac marker never moved.
    x, y, yaw = struct.unpack_from("<3d", p, 0x70)
    roll = pitch = 0.0
    volt, level, temp = struct.unpack_from("<3d", p, 0xB0)
    flags = struct.unpack_from("<I", p, 0xCC)[0]
    ts = struct.unpack_from("<Q", p, 0xE0)[0]
    return {"tick": tick, "x": x, "y": y, "yaw": yaw, "roll": roll, "pitch": pitch,
            "batt_v": volt, "batt_level": level, "batt_temp": temp,
            "flags": flags, "mrpt_ts": ts, "raw": bytes(p)}


def _parse_lidar(p):
    if len(p) < 0x14:
        return None
    n_scan, n_valid = struct.unpack_from("<II", p, 0)
    if n_scan == 0 or n_scan > 4096:
        return None
    aperture = struct.unpack_from("<f", p, 8)[0]
    right_to_left = struct.unpack_from("<I", p, 0x0C)[0]
    max_range = struct.unpack_from("<f", p, 0x10)[0]
    off = 0x80
    if off + 4 * n_scan + n_valid > len(p):
        return None
    ranges = struct.unpack_from("<%df" % n_scan, p, off)
    valid = p[off + 4 * n_scan: off + 4 * n_scan + n_valid]
    return {"n": n_scan, "n_valid": n_valid, "aperture": aperture,
            "right_to_left": bool(right_to_left), "max_range": max_range,
            "ranges": ranges, "valid": valid}


def decode_frame(mtype, payload):
    """Decode one frame payload -> {'type': ..., ...} or None if undecodable."""
    if mtype == MT_STATE:
        d = _parse_state(payload)
        return dict(d, kind="state") if d else None
    if mtype == MT_LIDAR:
        d = _parse_lidar(payload)
        return dict(d, kind="lidar") if d else None
    if mtype == MT_MODE:
        s = _parse_stringlist(payload)
        return {"kind": "mode", "strings": s} if s is not None else None
    if mtype == MT_EXCEPTION:
        s = _parse_stringlist(payload)
        return {"kind": "exception", "strings": s} if s is not None else None
    if mtype == MT_MAP:
        d = _parse_map(payload)
        return dict(d, kind="map") if d else None
    return {"kind": "unknown", "mtype": mtype, "len": len(payload)}


class StreamParser:
    """Incremental MRPT frame parser. feed() -> list of (mtype, decoded)."""

    def __init__(self):
        self._buf = bytearray()

    def feed(self, data):
        self._buf += data
        out = []
        while True:
            off = self._buf.find(MAGIC)
            if off < 0:
                # keep the tail in case the magic is split across chunks
                keep = len(MAGIC) - 1
                if len(self._buf) > keep:
                    del self._buf[:-keep]
                break
            if off > 0:
                del self._buf[:off]  # resync: drop garbage before magic
            if len(self._buf) < HEADER_LEN:
                break
            mtype, plen = struct.unpack_from("<II", self._buf, 11)
            if plen > MAX_PAYLOAD:
                del self._buf[:1]  # bogus length — slide one byte and resync
                continue
            if len(self._buf) < HEADER_LEN + plen:
                break
            payload = bytes(self._buf[HEADER_LEN:HEADER_LEN + plen])
            del self._buf[:HEADER_LEN + plen]
            out.append((mtype, decode_frame(mtype, payload)))
        return out
