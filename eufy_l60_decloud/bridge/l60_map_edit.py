#!/usr/bin/env python3
"""l60_map_edit.py — build (and optionally send) Eufy L60 MapEditRequest commands.

The L60/3irobotix firmware tunnels its cloud protobuf command set over Tuya "raw" DPs, one
message type per DP. Map editing is **DP170 = map_edit**, carrying a
`proto.cloud.MapEditRequest` as `varint(len) + protobuf-body`, base64 for the Tuya value — the
same envelope the l60-bridge already uses for DP152 mode_ctrl.

Schema recovered from the embedded FileDescriptorProto in /oem/bin/systemApp
(proto/cloud/map_edit.proto + common.proto + stream.proto), field numbers EXACT:

  MapEditRequest {
    Method method = 1;          // MERGE_ROOMS=0 DIVIDE_ROOM=1 RESET_ROOMS=2 RENAME_ROOM=3
    uint32 seq   = 2;           // SET_RESTRICTED_ZONES=4 SET_ROOMS_CUSTOM=5 SET_CRUISE_POINTS=6 ROTATION=7
    uint32 map_id = 3;
    oneof Param {
      MergeRooms      merge_rooms     = 6;   // { repeated uint32 room_ids = 1; }
      DivideRoom      divide_room     = 7;   // { uint32 room_id = 1; repeated Point points = 2; }
      RestrictedZone  restricted_zone = 8;   // (from stream.proto, see below)
      RoomDesc        room_desc       = 9;   // { uint32 id=1; string name=2; Floor floor=3; RoomScene scene=4; }
      RoomsCustom     rooms_custom    = 10;
      CruisePoints    cruise_points   = 11;  // { repeated Point points = 1; }
      Rotation        rotation        = 12;  // { uint32 angle = 1; }
    }
  }
  RestrictedZone {                       // SET_* is a FULL REPLACE of the whole set
    repeated Line       virtual_walls   = 1;   // Line{ Point p0=1; Point p1=2; }
    repeated Quadrangle forbidden_zones = 2;   // Quadrangle{ Point p0=1..p3=4 }
    repeated Quadrangle ban_mop_zones   = 3;
    uint32 map_id   = 4;
    uint32 releases = 5;
  }
  Point { sint32 x = 1; sint32 y = 2; }  // ZIGZAG. Units = CENTIMETRES, map frame (LIVE-confirmed: raw 500 -> handler 6.1 m).

LIVE facts ..:
  1. DP170 LAN writes work (rename/merge/divide/no-go all logged + observed in the device plan).
  2. ROOM IDS: the DP layer uses 1..N = the device plan/scheme id minus 9 (plan 10..15 -> 1..6).
     vacuum_map.json rooms[].id is ALREADY in that DP space, so callers pass ids as-is
     (room_base "dp" — the default; "device"/"as_is" are accepted aliases). Pass room_base="plan"
     only if you hold raw plan ids (10..) and want them translated. The device RENUMBERS rooms
     compactly after a merge/divide (e.g. multiple rooms 10..15 -> merged rooms 10..13), so ids are only
     valid against the CURRENT map JSON — always re-read it after an edit.
  3. Point units = CENTIMETRES in the map frame (raw 500 -> handler 6.1 m).
  4. Room edits need MAP_SAVE (DP172) afterwards or the algo engine's re-parse reverts them.

This module is DEPENDENCY-FREE (hand-rolled wire codec, same style as l60_bridge) so it runs on
the HA box's plain python3. build_*() return the base64 DP170 value; nothing is sent unless you
pass a live Tuya client to send_dp170().
"""
import base64
import json

# ---- Method enum ---------------------------------------------------------------------------
MERGE_ROOMS, DIVIDE_ROOM, RESET_ROOMS, RENAME_ROOM = 0, 1, 2, 3
SET_RESTRICTED_ZONES, SET_ROOMS_CUSTOM, SET_CRUISE_POINTS, ROTATION = 4, 5, 6, 7

# oneof Param field numbers
F_MERGE, F_DIVIDE, F_RESTRICT, F_ROOMDESC, F_CUSTOM, F_CRUISE, F_ROT = 6, 7, 8, 9, 10, 11, 12

# RoomScene enum (common.proto)
SCENE = {"none": 0, "study": 1, "bedroom": 2, "restroom": 3, "livingroom": 5, "diningroom": 6}
# Floor.Type enum (common.proto)
FLOOR = {"unknown": 0, "blanket": 1, "wood": 2, "ceramic": 3}


# ---- wire codec ----------------------------------------------------------------------------
def _varint(n):
    if n < 0:
        raise ValueError("varint is unsigned; got %d" % n)
    out = bytearray()
    while True:
        b = n & 0x7F
        n >>= 7
        out.append(b | 0x80 if n else b)
        if not n:
            return bytes(out)


def _zigzag(n):
    return (n << 1) ^ (n >> 31) if n >= 0 else ((n << 1) ^ (-1)) & 0xFFFFFFFF  # sint32 zigzag


def _tag(field, wire):
    return _varint((field << 3) | wire)


def _fv(field, val):                    # varint field
    return _tag(field, 0) + _varint(int(val))


def _fs(field, val):                    # sint32 (zigzag) field
    return _tag(field, 0) + _varint(_zigzag(int(val)))


def _fb(field, data):                   # length-delimited (message/bytes/string)
    return _tag(field, 2) + _varint(len(data)) + bytes(data)


def _point(x_mm, y_mm):                 # common.Point { sint32 x=1; sint32 y=2; }
    return _fs(1, x_mm) + _fs(2, y_mm)


def _line(p0, p1):                      # common.Line { Point p0=1; Point p1=2; }
    return _fb(1, _point(*p0)) + _fb(2, _point(*p1))


def _quad(pts):                         # common.Quadrangle { Point p0=1..p3=4 }
    if len(pts) != 4:
        raise ValueError("quadrangle needs exactly 4 points")
    return b"".join(_fb(i + 1, _point(*p)) for i, p in enumerate(pts))


def _envelope(body):                    # DP170 value = base64( varint(len) + body )
    return base64.b64encode(_varint(len(body)) + body).decode()


def _room_id(rid, room_base):
    # see LIVE facts #2: DP ids (1..N) go on the wire as-is; only raw plan ids (10..) are translated
    if room_base == "plan":
        return rid - 9              # plan 10..15 -> DP 1..6
    return rid                      # "dp" / "device" / "as_is": already DP ids


# ---- builders (each returns the base64 DP170 value) ----------------------------------------
def build_rename(room_id, name, map_id=1, seq=1, room_base="dp", floor=None, scene=None):
    rd = _fv(1, _room_id(room_id, room_base)) + _fb(2, name.encode("utf-8"))
    if floor is not None:
        rd += _fb(3, _fv(1, FLOOR[floor]))          # Floor{ Type type=1 }
    if scene is not None:
        rd += _fb(4, _fv(1, SCENE[scene]))          # RoomScene{ uint32 value=1 }
    body = _fv(1, RENAME_ROOM) + _fv(2, seq) + _fv(3, map_id) + _fb(F_ROOMDESC, rd)
    return _envelope(body)


def build_merge(room_ids, map_id=1, seq=1, room_base="dp"):
    ids = b"".join(_fv(1, _room_id(r, room_base)) for r in room_ids)   # repeated uint32 room_ids=1
    body = _fv(1, MERGE_ROOMS) + _fv(2, seq) + _fv(3, map_id) + _fb(F_MERGE, ids)
    return _envelope(body)


def build_divide(room_id, points_mm, map_id=1, seq=1, room_base="dp"):
    # DivideRoom{ uint32 room_id=1; repeated Point points=2 } — points = the split polyline
    dv = _fv(1, _room_id(room_id, room_base)) + b"".join(_fb(2, _point(x, y)) for x, y in points_mm)
    body = _fv(1, DIVIDE_ROOM) + _fv(2, seq) + _fv(3, map_id) + _fb(F_DIVIDE, dv)
    return _envelope(body)


def build_reset_rooms(map_id=1, seq=1):
    # RESET_ROOMS carries no Param (re-runs auto-segmentation)
    body = _fv(1, RESET_ROOMS) + _fv(2, seq) + _fv(3, map_id)
    return _envelope(body)


# ---- DP172 MultiMapsManageRequest: MAP_SAVE persists an edit ------------------------------
# Room edits (rename/merge/divide/reset) apply to the in-memory room table but the algorithm
# engine's periodic map re-parse reverts them UNLESS a save is committed. MAP_SAVE (DP172 method 5)
# is that commit — LIVE-CONFIRMED
# after MAP_SAVE. A no-go (SET_RESTRICTED_ZONES) self-saves; the others need this.
MAP_SAVE = 5


def build_map_save(seq=1):
    # MultiMapsManageRequest{ method=MAP_SAVE(5), seq } — minimal, no param
    return _envelope(_fv(1, MAP_SAVE) + _fv(2, seq))


def build_restricted(virtual_walls=None, forbidden_zones=None, ban_mop_zones=None,
                     map_id=1, seq=1, releases=0):
    """FULL-REPLACE set. virtual_walls: [(p0,p1),...]; *_zones: [[p0,p1,p2,p3],...]; pts=(x_mm,y_mm)."""
    rz = b""
    for p0, p1 in (virtual_walls or []):
        rz += _fb(1, _line(p0, p1))
    for q in (forbidden_zones or []):
        rz += _fb(2, _quad(q))
    for q in (ban_mop_zones or []):
        rz += _fb(3, _quad(q))
    rz += _fv(4, map_id) + _fv(5, releases)
    body = _fv(1, SET_RESTRICTED_ZONES) + _fv(2, seq) + _fv(3, map_id) + _fb(F_RESTRICT, rz)
    return _envelope(body)


def rect_zone(cx_mm, cy_mm, w_mm, h_mm):
    """Axis-aligned forbidden-zone quadrangle (4 corners) centred at (cx,cy)."""
    hw, hh = w_mm // 2, h_mm // 2
    return [(cx_mm - hw, cy_mm - hh), (cx_mm + hw, cy_mm - hh),
            (cx_mm + hw, cy_mm + hh), (cx_mm - hw, cy_mm + hh)]


# ---- send (only when a live client is supplied) --------------------------------------------
def send_dp170(cli, b64value):
    """cli = an l60_bridge tuya client with set_dps(). NOTHING here is called unless invoked."""
    return cli.set_dps({"170": b64value})


# ---- CLI (dry-run by default) --------------------------------------------------------------
def _main():
    import argparse
    ap = argparse.ArgumentParser(description="Build (dry-run) or send an L60 MapEditRequest DP170.")
    ap.add_argument("op", choices=["rename", "merge", "divide", "reset", "nogo", "clearnogo"])
    ap.add_argument("--room", type=int)
    ap.add_argument("--rooms", help="comma ids, e.g. 10,11")
    ap.add_argument("--name")
    ap.add_argument("--map-id", type=int, default=1)
    ap.add_argument("--seq", type=int, default=1)
    ap.add_argument("--room-base", choices=["dp", "device", "as_is", "plan"], default="dp",
                    help="dp (default) = ids as in vacuum_map.json; plan = raw plan ids 10.. (minus 9)")
    ap.add_argument("--rect", help="no-go rect: cx,cy,w,h in metres")
    ap.add_argument("--points", help="divide polyline: x,y;x,y;... in metres")
    ap.add_argument("--execute", action="store_true", help="actually send via the l60-bridge tuya client")
    a = ap.parse_args()
    cm = lambda v: int(round(float(v) * 100))

    if a.op == "rename":
        val = build_rename(a.room, a.name or "Room", a.map_id, a.seq, a.room_base)
    elif a.op == "merge":
        val = build_merge([int(x) for x in a.rooms.split(",")], a.map_id, a.seq, a.room_base)
    elif a.op == "divide":
        pts = [tuple(cm(c) for c in p.split(",")) for p in a.points.split(";")]
        val = build_divide(a.room, pts, a.map_id, a.seq, a.room_base)
    elif a.op == "reset":
        val = build_reset_rooms(a.map_id, a.seq)
    elif a.op == "nogo":
        cx, cy, w, h = [float(x) for x in a.rect.split(",")]
        val = build_restricted(forbidden_zones=[rect_zone(cm(cx), cm(cy), cm(w), cm(h))],
                               map_id=a.map_id, seq=a.seq)
    elif a.op == "clearnogo":
        val = build_restricted(map_id=a.map_id, seq=a.seq)     # empty set = clear all

    print(json.dumps({"dp": "170", "value": val, "op": a.op, "execute": a.execute}))
    if a.execute:
        import sys
        sys.path.insert(0, "/config/l60")
        import l60_bridge  # noqa
        cfg = l60_bridge.load_config()
        cli = l60_bridge.TuyaSide(cfg, None)._client()
        print("SENT:", send_dp170(cli, val))


if __name__ == "__main__":
    _main()
