#!/usr/bin/env python3
"""everest_proto.py — Direct /tmp/everest_sock (via everest_relay :6669) codec & client
for the rooted Eufy RoboVac L60 (T2267).

Replaces Tuya :6668 + cloud_cli + systemApp with everest-server's native IPC
protocol (32-byte CMsgHead + DevAppMessages protobuf payloads, verified directly
from /oem/bin/everest-server). Dependency-free, stdlib only.
"""
import struct
import time

MSG_MAGIC = 0x5867A9B0
HEAD_FMT = "<IiiiQII"
HEAD_LEN = struct.calcsize(HEAD_FMT)  # 32 bytes

# Command IDs verified from CManagerSocket::handleSocketMessage & CManagerSocketResponse
CMD_RELAY_STATUS       = 0     # relay-local: req len=0 -> rsp <I everest_connected
CMD_NORMAL_CLEAN_REQ   = 1     # DeviceCleanCtrl (type: 0=idle,1=auto,2=edge,3=spot,4=dock)
CMD_NORMAL_CLEAN_RSP   = 2
CMD_REMOTE_CLEAN_REQ   = 3     # DeviceCleanCtrl (joystick)
CMD_REMOTE_CLEAN_RSP   = 4
CMD_RICH_CLEAN_REQ     = 5     # DeviceCleanCtrl (type: 0=idle,6=area/zone,7=drive to a point, NOT rooms)
CMD_RICH_CLEAN_RSP     = 6
CMD_START_ROOM_REQ     = 11    # DeviceChooseRoomClean
CMD_START_ROOM_RSP     = 12
CMD_GET_MAP_REQ        = 52
CMD_GET_MAP_RSP        = 53
CMD_MODIFY_ROOM_NAME_REQ = 62
CMD_MODIFY_ROOM_NAME_RSP = 63
CMD_SET_VIRWALL_REQ    = 72    # DeviceSetAreas (virtual walls + forbidden zones)
CMD_SET_VIRWALL_RSP    = 73
CMD_SET_AREA_REQ       = 74    # DeviceSetAreas (zone clean boxes)
CMD_SET_AREA_RSP       = 75
CMD_MAP_GLOBAL_NOTIFY  = 78    # compressed global map + rooms push
CMD_MAP_MEMORY_NOTIFY  = 79    # compressed memory map push
CMD_POSE_NOTIFY        = 80    # DeviceCurrentPoseInfo (map-frame x, y, phi)
CMD_CLEAR_POSE_NOTIFY  = 81
CMD_CLEAN_RESULT_IND   = 82
CMD_SET_USER_CFG_REQ   = 200   # DeviceCleanConfig (fan, boostiq, volume, repeat)
CMD_SET_USER_CFG_RSP   = 201
CMD_SEEK_LOC_REQ       = 214   # locate beep
CMD_SEEK_LOC_RSP       = 215
CMD_WORK_STATUS_NOTIFY = 400   # DeviceMapIDWorkStatusInfo (every 5s!)
CMD_NOTICE_NOTIFY      = 408
CMD_GET_CONSUM_REQ     = 504   # request consumables
CMD_GET_CONSUM_RSP     = 505   # DeviceConsumablesParam

# everest-server WorkingMode (DeviceMapIDWorkStatusInfo.WorkingMode, field 3)
# Verified against systemApp APP_MODE_* table and live logs (0=idle, 30=area clean)
WORK_MODES = {
    0:  "idle",
    1:  "cleaning",          # APP_MODE_AUTO
    2:  "manual",            # APP_MODE_MANUAL
    3:  "cleaning",          # APP_MODE_AREA_CLEAN
    4:  "paused",            # APP_MODE_AUTO_PAUSE
    5:  "returning",         # APP_MODE_GO_HOME
    6:  "spot",              # APP_MODE_FIX_POINT
    7:  "cleaning",          # APP_MODE_NAVIGATE
    8:  "paused",            # APP_MODE_AREA_PAUSE
    9:  "paused",            # APP_MODE_NAVIGATE_PAUSE
    10: "returning",         # APP_MODE_GLOBAL_GO_HOME
    11: "returning",         # APP_MODE_GLOBAL_BROKEN
    20: "cleaning",          # global mopping/sweeping variant
    21: "paused",
    25: "cleaning",          # room clean active
    26: "paused",
    30: "cleaning",          # local/zone clean
    31: "paused",
    33: "returning",
    35: "paused",
    36: "cleaning",          # CAppMoppingState (global auto clean)
    37: "paused",            # global auto clean paused
    49: "paused",
}

# Non-error status codes carried in FaultCode (field 7)
STATUS_FAULT_CODES = {
    0,      # normal
    2100, 2101, 2102, 2103, 2104,
    2105,   # charging done / docked
    2106, 2107,
    2108,   # relocating
    2109,
    2110,   # starting clean
    2111, 2112, 2113, 2114, 2115,
}

# Exact everest-server FaultCode -> Eufy proto.cloud ErrorCode/PromptCode table
# Mapped from everest-server FaultCode to standard Eufy error/prompt codes.
EVEREST_FAULT_TO_EUFY = {
    500:  (4010, "LIDAR_NO_SIGNAL", False),
    501:  (7002, "PICKED_UP_WHEEL_SUSPENDED", False),
    502:  (78,   "LOW_BATTERY_CANNOT_START", True),
    503:  (2310, "DUSTBIN_NOT_INSTALLED", False),
    507:  (7020, "POSITIONING_FAILED_GLOBAL", True),
    509:  (7001, "PARTLY_SUSPENDED", False),
    510:  (4111, "LEFT_BUMPER_STUCK", False),
    511:  (7033, "BASE_NOT_FOUND", False),
    513:  (7052, "PATH_PLANNING_FAILURE", True),
    514:  (7000, "SMALL_SPACE_TIMEOUT", False),
    523:  (2311, "DUSTBIN_10H", False),
    534:  (5014, "LOW_BATTERY_SHUTDOWN", False),
    567:  (2112, "BRUSH_OVERCURRENT", False),
    568:  (1013, "LEFT_WHEEL_OVERCURRENT", False),
    569:  (1023, "RIGHT_WHEEL_OVERCURRENT", False),
    572:  (7010, "ENTERED_FORBIDDEN_AREA", False),
    589:  (7021, "POSITIONING_FAILED", True),
    650:  (2210, "SIDE_BRUSH_OPEN_CIRCUIT", False),
    651:  (2211, "SIDE_BRUSH_SHORT_CIRCUIT", False),
    653:  (2110, "BRUSH_OPEN_CIRCUIT", False),
    655:  (1010, "LEFT_WHEEL_OPEN_CIRCUIT", False),
    656:  (1020, "RIGHT_WHEEL_OPEN_CIRCUIT", False),
    657:  (4130, "LASER_SHIELD_STUCK", False),
    658:  (7031, "DOCKING_FAILURE", False),
    660:  (7034, "START_POINT_NOT_FOUND", False),
    662:  (4011, "LIDAR_BLOCKED", False),
    664:  (4112, "RIGHT_BUMPER_STUCK", False),
    666:  (2010, "FAN_OPEN_CIRCUIT", False),
    700:  (5112, "IR_ABNORMAL", False),
    2003: (5015, "LOW_BATTERY_NO_SCHEDULE", False),
    2012: (7050, "CANNOT_REACH", True),
    3000: (5110, "WIFI_ABNORMAL", False),
}


def fault_to_eufy(fault_code):
    """Map everest-server FaultCode -> (eufy_code, name, is_prompt) or (fault_code, 'FAULT_<n>', False)."""
    if not fault_code:
        return 0, "EXCEPTION_NONE", False
    hit = EVEREST_FAULT_TO_EUFY.get(int(fault_code))
    if hit:
        return hit
    return int(fault_code), "FAULT_%d" % int(fault_code), False

# BlowerLevel (field 8 in WorkStatus, field 25 in CleanConfig) <-> HA fan names
# Verified live in systemApp.temp: blower_level:3 = Turbo (or Standard); refined live on first read
BLOWER_TO_FAN = {
    0: "Quiet",
    1: "Standard",
    2: "Turbo",
    3: "Max",
    4: "Max",
}
FAN_TO_BLOWER = {
    "Quiet": 0,
    "Standard": 1,
    "Turbo": 2,
    "Max": 3,
}

# CleanType for cmd=1: clean only the rooms in RoomIds (handleStartSelectRoomCleanReq).
# It runs in the same state as an auto clean (WorkingMode 36/37).
CLEAN_TYPE_ROOMS = 9

# Map/UI room IDs (1..N) -> everest-server internal room IDs (10..N+9)
ROOM_ID_OFFSET = 9


# ---------------------------------------------------------------------------
# Minimal protobuf wire codec (stdlib only)
# ---------------------------------------------------------------------------

def _pb_varint(n):
    n = int(n)
    if n < 0:
        n &= (1 << 64) - 1
    out = bytearray()
    while True:
        b = n & 0x7F
        n >>= 7
        out.append(b | 0x80 if n else b)
        if not n:
            return bytes(out)


def _pb_tag(field, wire):
    return _pb_varint((field << 3) | wire)


def pb_u32(field, val):
    return _pb_tag(field, 0) + _pb_varint(int(val))


def pb_f32(field, val):
    return _pb_tag(field, 5) + struct.pack("<f", float(val))


def pb_bytes(field, data):
    if isinstance(data, str):
        data = data.encode("utf-8")
    return _pb_tag(field, 2) + _pb_varint(len(data)) + data


def _read_varint(buf, i):
    shift = res = 0
    ln = len(buf)
    while i < ln:
        b = buf[i]
        i += 1
        res |= (b & 0x7F) << shift
        if not (b & 0x80):
            return res, i
        shift += 7
        if shift > 70:
            break
    return res, i


def pb_decode(buf):
    """Decode protobuf wire bytes -> list of (field_num, wire_type, value)."""
    out = []
    i = 0
    ln = len(buf)
    while i < ln:
        tag, i = _read_varint(buf, i)
        if tag == 0:
            break
        field, wire = tag >> 3, tag & 7
        if wire == 0:
            v, i = _read_varint(buf, i)
            out.append((field, 0, v))
        elif wire == 1:
            if i + 8 > ln:
                break
            out.append((field, 1, buf[i:i + 8]))
            i += 8
        elif wire == 2:
            sz, i = _read_varint(buf, i)
            if i + sz > ln:
                break
            out.append((field, 2, buf[i:i + sz]))
            i += sz
        elif wire == 5:
            if i + 4 > ln:
                break
            out.append((field, 5, buf[i:i + 4]))
            i += 4
        else:
            break
    return out


# ---------------------------------------------------------------------------
# Framing: CMsgHead (32 bytes) + payload
# ---------------------------------------------------------------------------

def pack_frame(cmd, payload=b"", serialno=0, ts=None):
    if ts is None:
        ts = int(time.time() * 1000)
    hdr = struct.pack(HEAD_FMT, MSG_MAGIC, int(cmd), len(payload), int(serialno), int(ts), 0, 0)
    return hdr + payload


class FrameParser:
    def __init__(self):
        self._buf = bytearray()

    def feed(self, chunk):
        self._buf += chunk
        frames = []
        magic_bytes = struct.pack("<I", MSG_MAGIC)
        while len(self._buf) >= HEAD_LEN:
            magic, cmd, plen, serialno, ts, _ptr, _pad = struct.unpack_from(HEAD_FMT, self._buf, 0)
            if magic != MSG_MAGIC or plen < 0 or plen > 2 * 1024 * 1024:
                pos = self._buf.find(magic_bytes, 1)
                if pos < 0:
                    del self._buf[:-3]
                    break
                del self._buf[:pos]
                continue
            total = HEAD_LEN + plen
            if len(self._buf) < total:
                break
            payload = bytes(self._buf[HEAD_LEN:total])
            del self._buf[:total]
            frames.append((cmd, serialno, ts, payload))
        return frames


# ---------------------------------------------------------------------------
# Decoders (everest-server -> bridge)
# ---------------------------------------------------------------------------

def decode_work_status(payload):
    """Decode cmd 400 (DeviceMapIDWorkStatusInfo) -> dict."""
    f = {}
    for num, wt, val in pb_decode(payload):
        if wt == 0:
            f[num] = val
    wmode = f.get(3, 0)
    charge = f.get(5, 0)
    raw_batt = f.get(4)
    # everest-server encodes charging battery as 100 + pct (e.g. 200 = 100%)
    batt = (raw_batt - 100) if (raw_batt is not None and raw_batt > 100) else raw_batt
    if batt is not None:
        batt = max(0, min(100, int(batt)))
    raw_v = f.get(54)
    raw_t = f.get(55)
    # Voltage in mV (16500 -> 16.50 V), temperature in mC (25000 -> 25.0 C)
    volt = round(raw_v / 1000.0, 2) if (raw_v is not None and raw_v > 0) else None
    temp = round(raw_t / 1000.0, 1) if (raw_t is not None and raw_t > 0) else None

    fault_code = f.get(7, 0)
    fault_type = f.get(6, 0)
    # 21xx codes are operational status (2103=charging, 2104=returning, 2105=full, 2108=relocating, 2110=starting)
    real_fault = fault_code if (fault_code and not (2100 <= fault_code <= 2199)) else 0
    eufy_code, fault_name, fault_is_prompt = fault_to_eufy(real_fault) if real_fault else (0, "EXCEPTION_NONE", False)

    blower = f.get(8)
    state = WORK_MODES.get(wmode, "cleaning" if (wmode and wmode != 0) else "idle")
    if state == "idle" and charge == 1:
        state = "charging" if (batt is not None and batt < 100) else "docked"

    return {
        "map_id": f.get(1, 1),
        "working_mode": wmode,
        "state": state,
        "battery": batt,
        "charge_state": charge,
        "docked": charge == 1,
        "fault_type": fault_type,
        "fault_code": fault_code,
        "real_fault": real_fault,
        "eufy_fault_code": eufy_code,
        "fault_name": fault_name,
        "fault_is_prompt": fault_is_prompt,
        "blower_level": blower,
        "fan": BLOWER_TO_FAN.get(blower) if blower is not None else None,
        "repeat_clean": f.get(9, 0),
        "clean_time": f.get(10, 0),
        "clean_size": round(f.get(11, 0) / 100.0, 2),
        "carpet_turbo": bool(f.get(21, 0)),
        "volume_status": f.get(29, 0),
        "volume": f.get(30, 0),
        "sleep_mode": f.get(35, 0),
        "child_lock": bool(f.get(42, 0)),
        "full_state": f.get(44, 0),
        "voltage": volt,
        "raw_voltage": raw_v,
        "temp": temp,
        "raw_temp": raw_t,
        "total_duration": f.get(56, 0),
        "total_area": f.get(57, 0),
        "total_count": f.get(58, 0),
        "user_duration": f.get(59, 0),
        "user_area": f.get(60, 0),
        "user_count": f.get(61, 0),
    }


def decode_poses(payload):
    """Decode cmd 80 (handleMapidPushPosttionNotify) -> list of {x,y,phi} (map m/rad).

    Live everest-server sends a packed 21-byte binary struct (or concatenated 21-byte
    structs): <IIBfff = (map_id:u32, pose_id:u32, kind:u8, x:f32, y:f32, phi:f32).
    Falls back to protobuf DeviceHistoryPoseInfo / DeviceCurrentPoseInfo if payload
    does not match the 21-byte binary layout.
    """
    pts = []
    if len(payload) >= 21 and len(payload) % 21 == 0:
        bin_pts = []
        valid = True
        for off in range(0, len(payload), 21):
            map_id, pose_id, kind, px, py, phi = struct.unpack_from("<IIBfff", payload, off)
            if not (px == px and py == py and phi == phi and abs(px) < 200.0 and abs(py) < 200.0 and abs(phi) < 100.0):
                valid = False
                break
            bin_pts.append({"x": px, "y": py, "phi": phi, "pose_id": pose_id, "kind": kind, "map_id": map_id})
        if valid and bin_pts:
            return bin_pts

    cur = {}
    for num, wt, val in pb_decode(payload):
        if num == 2 and wt == 2:
            px = py = phi = None
            for sn, sw, sv in pb_decode(val):
                if sw == 5:
                    fval = struct.unpack("<f", sv)[0]
                    if sn == 1:
                        px = fval
                    elif sn == 2:
                        py = fval
                    elif sn == 3:
                        phi = fval
            if px is not None and py is not None:
                pts.append({"x": px, "y": py, "phi": phi or 0.0})
        elif wt == 5:
            fval = struct.unpack("<f", val)[0]
            if num == 3:
                cur["x"] = fval
            elif num == 4:
                cur["y"] = fval
            elif num == 5:
                cur["phi"] = fval
    if not pts and "x" in cur and "y" in cur:
        pts.append({"x": cur["x"], "y": cur["y"], "phi": cur.get("phi", 0.0)})
    return pts


def decode_pose(payload):
    """Return latest pose dict from cmd 80, or None."""
    pts = decode_poses(payload)
    return pts[-1] if pts else None


def decode_consumables(payload):
    """Decode cmd 505 (DeviceConsumablesParam) -> dict (minutes runtime)."""
    names = {
        1: "rolling_brush",
        2: "side_brush",
        3: "filter_mesh",
        4: "mop",
        5: "water_tank",
        6: "sensor",
        7: "dustbag",
    }
    items = {}
    rsp_result = 0
    for num, wt, val in pb_decode(payload):
        if wt == 0:
            if num in names:
                items[names[num]] = {"runtime": val}
            elif num == 8:
                rsp_result = val
    return {"items": items, "result": rsp_result}


# ---------------------------------------------------------------------------
# Encoders (bridge -> everest-server)
# ---------------------------------------------------------------------------

def encode_point(x_m, y_m):
    """DevicePointInfo { float x = 1; float y = 2; } in map metres."""
    return pb_f32(1, x_m) + pb_f32(2, y_m)


def encode_clean_ctrl(clean_type, ctrl_value, room_ids=None, angle=None, target=None):
    """DeviceCleanCtrl { uint32 CleanType=1; uint32 CtrlValue=2; float Angle=3;
                         DevicePoint Target=4; repeated uint32 RoomIds=5; }"""
    b = pb_u32(1, clean_type) + pb_u32(2, ctrl_value)
    if angle is not None:
        b += pb_f32(3, angle)
    if target is not None:
        b += pb_bytes(4, encode_point(target[0], target[1]))
    for rid in (room_ids or []):
        b += pb_u32(5, int(rid))
    return b


def encode_user_config(repeat_clean=None, carpet_turbo=None, blower_level=None, volume=None):
    """DeviceCleanConfig (cmd 200) — only populated fields are modified on device."""
    b = b""
    if repeat_clean is not None:
        b += pb_u32(1, int(repeat_clean))
    if carpet_turbo is not None:
        b += pb_u32(3, 1 if carpet_turbo else 0)
    if blower_level is not None:
        b += pb_u32(25, int(blower_level))
    if volume is not None:
        b += pb_u32(29, max(0, min(100, int(volume))))
    return b


def encode_set_areas(quads, map_id=0, req_type=0, status=1, item_type=0, area_type=0):
    """DeviceSetAreas (cmd 74 zone clean, or cmd 72 virwalls/no-go zones).
    Each entry in quads is a list of (x_m, y_m) tuples (4 corners for zone/no-go, 2 for line wall).
    """
    b = pb_u32(1, map_id) + pb_u32(2, req_type)
    for idx, pts in enumerate(quads):
        area = pb_u32(1, status) + pb_u32(2, item_type) + pb_u32(3, idx)
        for px, py in pts:
            area += pb_bytes(4, encode_point(px, py))
        area += pb_u32(6, area_type)
        b += pb_bytes(3, area)
    return b


def encode_virwalls(forbidden_zones=(), virtual_walls=(), map_id=1):
    """DeviceSetAreas for cmd 72 (SetVirwallInfoReq).
    type=1: virtual wall line (2 pts); type=2: forbidden no-go box (4 pts).
    Empty lists clear all walls/zones (status=0 / areas=[]).
    """
    b = pb_u32(1, map_id) + pb_u32(2, 0)
    idx = 1
    for wall in virtual_walls:
        area = pb_u32(1, 1) + pb_u32(2, 1) + pb_u32(3, idx)
        for px, py in wall:
            area += pb_bytes(4, encode_point(px, py))
        area += pb_u32(6, 1)
        b += pb_bytes(3, area)
        idx += 1
    for quad in forbidden_zones:
        area = pb_u32(1, 1) + pb_u32(2, 2) + pb_u32(3, idx)
        for px, py in quad:
            area += pb_bytes(4, encode_point(px, py))
        area += pb_u32(6, 2)
        b += pb_bytes(3, area)
        idx += 1
    return b


def encode_room_clean(dp_rooms):
    """cmd=1 payload that starts a clean of the given dashboard rooms only."""
    return encode_clean_ctrl(CLEAN_TYPE_ROOMS, 1, room_ids=dp_rooms_to_everest(dp_rooms))


def dp_rooms_to_everest(dp_rooms):
    """Convert dashboard DP room IDs (1..6) to everest internal room IDs (10..15)."""
    out = []
    for r in dp_rooms:
        ri = int(r)
        out.append(ri + ROOM_ID_OFFSET if ri < 10 else ri)
    return out


def _selftest():
    # 1. Framing round-trip + resync
    p = FrameParser()
    f1 = pack_frame(CMD_WORK_STATUS_NOTIFY,
                    pb_u32(1, 1) + pb_u32(3, 0) + pb_u32(4, 200) + pb_u32(5, 1) +
                    pb_u32(7, 2105) + pb_u32(8, 3) + pb_u32(54, 16500) + pb_u32(55, 25000),
                    serialno=42, ts=12345)
    f2 = pack_frame(CMD_POSE_NOTIFY, pb_u32(1, 1) + pb_f32(3, 1.25) + pb_f32(4, 0.5) + pb_f32(5, 1.57), serialno=43)
    f3 = pack_frame(CMD_POSE_NOTIFY,
                    pb_u32(1, 7) + pb_bytes(2, pb_f32(1, -2.5) + pb_f32(2, -3.25) + pb_f32(3, 0.8)),
                    serialno=44)
    got = p.feed(b"JUNK" + f1[:10]) + p.feed(f1[10:] + f2 + f3)
    assert len(got) == 3, got
    assert got[0][0] == 400 and got[0][1] == 42
    ws = decode_work_status(got[0][3])
    assert ws["battery"] == 100 and ws["docked"] is True and ws["fault_code"] == 2105 and ws["real_fault"] == 0, ws
    assert ws["voltage"] == 16.5 and ws["temp"] == 25.0, ws
    pose = decode_pose(got[1][3])
    assert abs(pose["x"] - 1.25) < 1e-4 and abs(pose["y"] - 0.5) < 1e-4, pose
    poses = decode_poses(got[2][3])
    assert len(poses) == 1 and abs(poses[0]["x"] - (-2.5)) < 1e-4 and abs(poses[0]["y"] - (-3.25)) < 1e-4, poses
    # Real 21-byte binary cmd=80 pose frame from everest-server
    bin_pose = decode_poses(bytes.fromhex("000000005d0000000006dd12be3e486c3cf2f79cba"))
    assert len(bin_pose) == 1 and bin_pose[0]["pose_id"] == 93 and abs(bin_pose[0]["x"] - (-0.14342)) < 1e-3 and abs(bin_pose[0]["y"] - 0.01442) < 1e-3, bin_pose
    # Mode 36 is global auto clean (not returning); fault 2103 is charging status (not error)
    ws_chg = decode_work_status(pb_u32(3, 0) + pb_u32(4, 199) + pb_u32(5, 1) + pb_u32(7, 2103))
    assert ws_chg["state"] == "charging" and ws_chg["real_fault"] == 0, ws_chg
    ws_auto = decode_work_status(pb_u32(3, 36) + pb_u32(4, 200) + pb_u32(5, 0) + pb_u32(7, 0))
    assert ws_auto["state"] == "cleaning", ws_auto
    # 2. Encoders
    zc = encode_set_areas([[(1.0, 1.0), (3.0, 1.0), (3.0, 3.0), (1.0, 3.0)]], map_id=0)
    assert len(zc) > 40
    rc = encode_clean_ctrl(6, 1)
    assert rc == b"\x08\x06\x10\x01", rc.hex()
    assert dp_rooms_to_everest([1, 2, 6]) == [10, 11, 15]
    assert encode_room_clean([3]) == b"\x08\x09\x10\x01\x28\x0c", encode_room_clean([3]).hex()
    print("everest_proto selftest OK")


if __name__ == "__main__":
    _selftest()
