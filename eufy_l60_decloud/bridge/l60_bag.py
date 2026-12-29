#!/usr/bin/env python3
"""l60_bag.py — decode the L60's per-session recordings (.ebag, "eros.bag" v1) into compact JSON,
and (with --pipeline) keep clean history and struggle hotspots up to date.

Format (full write-up: docs/EBAG_FORMAT.md):
  file   = "eros.bag" | u32 version (1) | u32 hdr_len | BagHeader protobuf | zero pad to 0x400
  record = u8 kind | u8 sub | u16 chan | u32 len | u64 ts_ns | payload[len]      (little endian)
           kind 1 = channel definition (chan -> protobuf type name)
           kind 2 = log line (process log: ts, pid, tid, level, module, text)
           kind 3 = eros IPC message on chan (os.proto.msg.*: {1: header, 2..: body})
           kind 4 = shared-memory stream blob, sub = stream id (0 map, 2 path points,
                    3 cur_pose, 4 room_params, 5 room_outline, 6/7 zones/temp (empty here),
                    8 first path point after a path reset, 9 CleanRecordWrap at the end of a clean)
           kind 5 = eros data snapshot on chan (eros.proto.data.*)
  ts_ns  = local wall clock written as if it were UTC (offset derived automatically). The
           decoder derives the offset from payloads that carry true unix times (MapUpdateNotify,
           analysis ctrl events) and falls back to the header's zone name.
  Frame  = the device's own map frame in centimetres (proto.cloud.Pose / Point, sint32) — the
           SAME frame as vacuum_map.json (the scheme/MRPT grid), DP170 no-go points and the
           map's dock. Output is metres. NOTE: the bridge's live MRPT-306 pose is NOT this frame
           (it drifts like odometry; see the doc).

Pure stdlib (zlib only), python3 on the HA box. Never raises on a surprise: unknown data is
counted and skipped. Usage:
  l60_bag.py BAG.ebag [-o OUT.json] [--pretty]
  l60_bag.py --pipeline [--bags DIR] [--www DIR] [--l60 DIR] [--force]
"""
import argparse
import glob
import json
import math
import os
import struct
import sys
import time
import zlib

VERSION = 2
MAGIC = b"eros.bag"

# ---- enums (from the on-device descriptors in /oem/bin/cloud_cli) -------------------------
STATE = {0: "standby", 1: "sleep", 2: "fault", 3: "charging", 4: "fast_mapping", 5: "cleaning",
         6: "remote_ctrl", 7: "go_home", 8: "cruising"}
MODE = {0: "auto", 1: "rooms", 2: "zones", 3: "spot", 4: "fast_mapping", 5: "global_cruise",
        6: "zones_cruise", 7: "point_cruise"}
SUBSTATE = {4: "charging", 5: "mapping", 6: "cleaning", 7: "go_wash", 8: "go_home", 9: "cruising",
            10: "relocating", 11: "breakpoint", 12: "roller_brush_cleaning"}
FINISH = {0: "completed", 1: "manual", 2: "low_power", 3: "exception"}
REC_MODE = {0: "auto", 1: "rooms", 2: "zones", 3: "spot", 4: "schedule_auto", 5: "schedule_rooms"}
AN_FAIL = {0: "unknown", 1: "robot_fault", 2: "robot_alert", 3: "manual_break", 4: "relocation_failed",
           5: "low_battery", 6: "pause_low_battery"}
GOHOME_FAIL = {0: "unknown", 1: "manual_break", 2: "navigate_fail", 3: "enter_home_fail"}
CTRL_TYPE = {0: "auto_clean", 1: "spot_clean", 2: "go_home", 3: "pause", 4: "resume"}
CTRL_SRC = {0: "key", 1: "app", 2: "timer"}
METHOD = {0: "start_auto", 1: "start_rooms", 2: "start_zones", 3: "start_spot", 4: "start_goto",
          5: "start_rc", 6: "go_home", 7: "start_schedule_auto", 8: "start_schedule_rooms",
          9: "start_fast_mapping", 12: "stop", 13: "pause", 14: "resume", 15: "stop_go_home", 16: "stop_rc"}
TRIGGER = {0: "unknown", 1: "app", 2: "key", 3: "timer", 4: "robot", 5: "remote"}
PERIPH = {0: "dust_box", 1: "water_tank", 2: "right_mop", 3: "left_mop", 4: "roll_mop",
          5: "right_side_brush", 6: "left_side_brush", 7: "roll_brush"}

# proto.cloud.std ErrorCodeList / PromptCodeList (eufy app descriptors, T2267 = the "standard" list)
ERRORS = {
    1010: "LEFT_WHEEL_OPEN_CIRCUIT", 1011: "LEFT_WHEEL_SHORT_CIRCUIT", 1012: "LEFT_WHEEL_ABNORMAL",
    1013: "LEFT_WHEEL_OVERCURRENT", 1020: "RIGHT_WHEEL_OPEN_CIRCUIT", 1021: "RIGHT_WHEEL_SHORT_CIRCUIT",
    1022: "RIGHT_WHEEL_ABNORMAL", 1023: "RIGHT_WHEEL_OVERCURRENT", 1030: "WHEELS_OPEN_CIRCUIT",
    1031: "WHEELS_SHORT_CIRCUIT", 1032: "WHEELS_ABNORMAL", 1033: "WHEELS_OVERCURRENT",
    2010: "FAN_OPEN_CIRCUIT", 2011: "FAN_SHORT_CIRCUIT", 2012: "FAN_ABNORMAL", 2013: "FAN_ROTATION_ABNORMAL",
    2110: "BRUSH_OPEN_CIRCUIT", 2111: "BRUSH_SHORT_CIRCUIT", 2112: "BRUSH_OVERCURRENT", 2113: "BRUSH_ABNORMAL",
    2210: "SIDE_BRUSH_OPEN_CIRCUIT", 2211: "SIDE_BRUSH_SHORT_CIRCUIT", 2212: "SIDE_BRUSH_ABNORMAL",
    2213: "SIDE_BRUSH_OVERCURRENT", 2310: "DUSTBIN_NOT_INSTALLED", 2311: "DUSTBIN_10H",
    4010: "LIDAR_NO_SIGNAL", 4011: "LIDAR_BLOCKED", 4012: "LIDAR_ROTATION_ABNORMAL", 4020: "GYRO_ABNORMAL",
    4030: "TOF_NO_SIGNAL", 4031: "TOF_BLOCKED", 4090: "WALL_SENSOR_NO_SIGNAL", 4091: "WALL_SENSOR_BLOCKED",
    4111: "LEFT_BUMPER_STUCK", 4112: "RIGHT_BUMPER_STUCK", 4130: "LASER_SHIELD_STUCK",
    5010: "BATTERY_OPEN_CIRCUIT", 5011: "BATTERY_SHORT_CIRCUIT", 5012: "CHARGE_CURRENT_LOW",
    5013: "DISCHARGE_CURRENT_HIGH", 5014: "LOW_BATTERY_SHUTDOWN", 5015: "LOW_BATTERY_NO_SCHEDULE",
    5016: "CHARGE_CURRENT_HIGH", 5017: "CHARGE_VOLTAGE_ABNORMAL", 5018: "BATTERY_TEMP_ABNORMAL",
    5021: "DISCHARGE_HOT", 5022: "DISCHARGE_COLD", 5023: "CHARGE_HOT", 5024: "CHARGE_COLD",
    5110: "WIFI_ABNORMAL", 5111: "BT_ABNORMAL", 5112: "IR_ABNORMAL",
    7000: "SMALL_SPACE_TIMEOUT", 7001: "PARTLY_SUSPENDED", 7002: "PICKED_UP_WHEEL_SUSPENDED",
    7003: "STARTUP_SUSPENDED", 7004: "MACHINE_STUCK", 7010: "ENTERED_FORBIDDEN_AREA", 7011: "ENTERED_CARPET",
    7031: "DOCKING_FAILURE", 7033: "BASE_NOT_FOUND", 7034: "START_POINT_NOT_FOUND",
    7035: "DOCK_NOT_POWERED", 7036: "DOCKING_OMNIWHEEL_JAMMED", 7037: "DOCKING_IR_REFLECTION",
    7040: "UNDOCK_FAILURE", 7053: "MACHINE_TILTED"}
PROMPTS = {
    24: "NETWORK_PASSWORD_ERROR", 25: "ROUTER_OFFLINE", 31: "LOCATION_SUCCESS", 40: "RETURN_AFTER_TASK",
    45: "TASK_COMPLETED", 76: "CANNOT_RECHARGE_IN_BASE", 78: "LOW_BATTERY_CANNOT_START",
    79: "LOW_BATTERY_RECHARGE", 83: "CHILD_LOCK_POSITIONING", 85: "SCHEDULE_CLEAN_START",
    87: "MAP_UPDATING", 88: "CHILD_LOCK_RECHARGE", 7020: "POSITIONING_FAILED_GLOBAL",
    7021: "POSITIONING_FAILED", 7050: "CANNOT_REACH", 7051: "SCHEDULE_FAILURE", 7052: "PATH_PLANNING_FAILURE"}
# which device codes mean "it struggled HERE" (hotspot material); the rest are journal-only
STRUGGLE_CODES = {1013: "wheel", 1023: "wheel", 1033: "wheel", 1012: "wheel", 1022: "wheel", 1032: "wheel",
                  2112: "brush", 2113: "brush", 2213: "brush", 4111: "bump", 4112: "bump", 4130: "bump",
                  7000: "trapped", 7001: "suspended", 7002: "suspended", 7003: "suspended",
                  7004: "stuck", 7053: "tilted", 7050: "unreachable", 7052: "unreachable",
                  7020: "lost", 7021: "lost"}
FAULT_PROMPTS = {7020, 7021, 7050, 7051, 7052, 78}   # prompts worth a journal entry

DOCK_DEFAULT = [0.0, 0.0, 0.0]   # Default map-frame dock fallback (m)
DOCK_R = 0.6            # m — ignore motion "struggle" this close to the dock (docking manoeuvres)
ROBOT_W = 0.33


def code_name(code, prompt=False):
    if prompt:
        return "P%04d_%s" % (code, PROMPTS.get(code, "UNKNOWN"))
    return "E%04d_%s" % (code, ERRORS.get(code, "UNKNOWN"))


# ---- minimal protobuf reader ------------------------------------------------------------
def _varint(b, i):
    r = s = 0
    while True:
        x = b[i]
        i += 1
        r |= (x & 0x7F) << s
        s += 7
        if x < 0x80:
            return r, i


def _ints(vals):
    """Repeated varint fields arrive either one per tag or packed (one bytes value holding
    several varints, seen in prompt lists from Dec 2026). Return plain ints either way."""
    out = []
    for v in vals or []:
        if isinstance(v, (bytes, bytearray)):
            i = 0
            while i < len(v):
                n, i = _varint(v, i)
                out.append(n)
        else:
            out.append(v)
    return out


def pb(b):
    """-> {field: [values]} (varints as int, length-delimited as bytes). Stops on garbage."""
    out = {}
    i, n = 0, len(b or b"")
    try:
        while i < n:
            k, i = _varint(b, i)
            f, w = k >> 3, k & 7
            if w == 0:
                v, i = _varint(b, i)
            elif w == 2:
                ln, i = _varint(b, i)
                v = bytes(b[i:i + ln])
                if i + ln > n:
                    break
                i += ln
            elif w == 1:
                v = struct.unpack_from("<Q", b, i)[0]
                i += 8
            elif w == 5:
                v = struct.unpack_from("<I", b, i)[0]
                i += 4
            else:
                break
            out.setdefault(f, []).append(v)
    except (IndexError, struct.error):
        pass
    return out


def g1(d, f, default=None):
    v = d.get(f)
    return v[0] if v else default


def sub(d, f):
    v = g1(d, f)
    return pb(v) if isinstance(v, (bytes, bytearray)) else {}


def zz(n):
    return (n >> 1) ^ -(n & 1)


def pose_cm(m):
    """proto.cloud.Pose/Point dict -> (x_m, y_m, theta_rad|None)."""
    x, y = zz(g1(m, 1, 0)) / 100.0, zz(g1(m, 2, 0)) / 100.0
    th = g1(m, 3)
    return x, y, (zz(th) / 100.0 if th is not None else None)


# ---- container ---------------------------------------------------------------------------
class Bag:
    def __init__(self, path):
        self.path = path
        self.name = os.path.basename(path)
        with open(path, "rb") as f:
            self.d = f.read()
        if self.d[:8] != MAGIC:
            raise ValueError("not an eros.bag (magic %r)" % self.d[:8])
        self.version, hl = struct.unpack_from("<II", self.d, 8)
        self.header = pb(self.d[16:16 + hl])
        self.channels = {}
        self.truncated = False

    def records(self):
        d, o, n = self.d, 0x400, len(self.d)
        while o + 16 <= n:
            kind, sb, chan, ln, ts = struct.unpack_from("<BBHIQ", d, o)
            if kind == 0 and ln == 0 and ts == 0:
                break                              # zero tail (preallocated / still being written)
            if o + 16 + ln > n:
                self.truncated = True
                break
            p = d[o + 16:o + 16 + ln]
            o += 16 + ln
            if kind == 1:
                self.channels[chan] = pb(p).get(2, [b"?"])[0].decode("utf-8", "replace")
                continue
            yield kind, sb, chan, ts, p


def path_points(p):
    """Raw path stream (5 bytes/point): x,y = big-endian 15-bit magnitude + sign bit (cm), flags."""
    out = []
    for i in range(0, len(p) - 4, 5):
        xr, yr, fl = struct.unpack_from(">HHB", p, i)
        x = -(xr & 0x7FFF) if xr & 0x8000 else xr
        y = -(yr & 0x7FFF) if yr & 0x8000 else yr
        out.append((x / 100.0, y / 100.0, fl))
    return out


def path_kind(fl):
    """flags: bit4 = first point of a new segment (pen up); bits2-3 = segment type
    (0 = cleaning, 3 = travel/navigation incl. going home; 2 = seen once at clean->travel)."""
    t = (fl >> 2) & 3
    return {0: "c", 3: "t"}.get(t, "o")


# ---- decode ------------------------------------------------------------------------------
def _tz_offset(bag, pairs):
    if pairs:
        diffs = sorted(round((b - r) / 900.0) * 900 for b, r in pairs if abs(b - r) < 15 * 3600)
        if diffs:
            return int(diffs[len(diffs) // 2]), "payload"
    tzname = (g1(bag.header, 19) or b"").decode("utf-8", "replace")
    start = g1(bag.header, 6)
    if tzname and start:
        try:
            import datetime
            import zoneinfo
            z = zoneinfo.ZoneInfo(tzname)
            naive = datetime.datetime(1970, 1, 1) + datetime.timedelta(seconds=start)
            return int(naive.replace(tzinfo=z).utcoffset().total_seconds()), "zone"
        except Exception:   # noqa: BLE001
            pass
    return 0, "none"


def _iso(t):
    return time.strftime("%Y-%m-%dT%H:%M:%S%z", time.localtime(t)) if t else None


def decode(path):
    bag = Bag(path)
    hdr = bag.header
    counts = {}
    raw_status, raw_pose, raw_path, notes, analysis, battery, station, ctrl = [], [], [], [], [], [], [], []
    records, map_info, pairs = [], {}, []
    unsynced = 0
    for kind, sb, chan, ts, p in bag.records():
        key = "%d/%d" % (kind, sb) if kind == 4 else "%d:%s" % (kind, bag.channels.get(chan, chan))
        counts[key] = counts.get(key, 0) + 1
        t = ts / 1e9
        if t < 1e9:                    # boot-relative stamp before NTP sync — no wall time
            unsynced += 1
            continue
        name = bag.channels.get(chan, "")
        short = name.rsplit(".", 1)[-1]
        if kind == 4:
            if sb in (2, 8):
                if not p:
                    raw_path.append((t, None))         # path reset
                for x, y, fl in path_points(p):
                    raw_path.append((t, (x, y, fl)))
            elif sb == 3:
                ln, i = _varint(p, 0) if p else (0, 0)
                m = sub(pb(p[i:i + ln]), 1)
                if m:
                    raw_pose.append((t,) + pose_cm(m))
            elif sb == 0 and p:
                ln, i = _varint(p, 0)
                mp = pb(p[i:i + ln])
                info = sub(mp, 6)
                if info:
                    o = sub(info, 5)
                    docks = [pose_cm(pb(x)) for x in info.get(6, [])]
                    map_info = {"map_name": (g1(mp, 7) or b"").decode("utf-8", "replace"),
                                "width": g1(info, 2), "height": g1(info, 3),
                                "res_m": (g1(info, 4) or 5) / 100.0,
                                "origin": [zz(g1(o, 1, 0)) / 100.0, zz(g1(o, 2, 0)) / 100.0] if o else None,
                                "docks": [[dx, dy, dth] for dx, dy, dth in docks]}
            elif sb == 9 and p:
                ln, i = _varint(p, 0)
                w = pb(p[i:i + ln])
                desc = sub(w, 2)
                data = sub(w, 3)
                pts = path_points(g1(data, 6) or b"")
                records.append({"t": t, "id": g1(w, 1), "desc": desc, "path": pts})
            continue
        if kind == 5:
            if short == "Status":
                raw_status.append((t, pb(p)))
            elif short == "DeviceStatus" and "chassis" in name:
                m = pb(p)
                battery.append((t, g1(m, 1), g1(m, 2), g1(m, 3)))
            continue
        if kind != 3:
            continue
        m = pb(p)
        if short == "MapUpdateNotify" and g1(m, 2):
            pairs.append((t, g1(m, 2)))
        elif short == "AnalysisUpdateNotify":
            analysis.append((t, sub(m, 3)))
        elif short == "CleanRecordNotify":
            records.append({"t": t, "id": None, "desc": sub(m, 2), "path": []})
        elif short == "ModeCtrlRequest":
            r = sub(m, 2)
            arg = (sub(sub(r, 4), 1) and [g1(pb(x), 1) for x in sub(r, 4).get(1, [])]) or None
            if sub(r, 5):                      # select_zones_clean: zones[]{quadrangle{p0..p3}, times}
                arg = [[list(pose_cm(sub(sub(pb(z), 1), k))[:2]) for k in (1, 2, 3, 4)]
                       for z in sub(r, 5).get(1, [])]
            elif sub(r, 7):                    # go_to{destination, type, clean_times, map_id}
                g = sub(r, 7)
                arg = {"to": list(pose_cm(sub(g, 1))[:2]), "type": g1(g, 2, 0)}
            ctrl.append((t, METHOD.get(g1(r, 1, 0), "method_%s" % g1(r, 1, 0)), arg))
        elif short == "DeviceStatus" and "station" in name:
            s = sub(m, 3)
            station.append((t, 1 if g1(s, 1) else 0))
    for t, a in analysis:                       # ctrl events carry true unix seconds
        ce = sub(a, 5)
        if g1(ce, 4):
            pairs.append((t, g1(ce, 4)))
    off, off_src = _tz_offset(bag, pairs)
    R = lambda t: round(t - off, 2)            # noqa: E731 — bag stamp -> unix

    poses = [(R(t), x, y, th) for t, x, y, th in raw_pose]
    ptimes = [q[0] for q in poses]

    def where(t, tol=30.0):
        """Position at unix time t from the pose track (linear interp; nearest within tol)."""
        if not poses:
            return None
        import bisect
        j = bisect.bisect_left(ptimes, t)
        if 0 < j < len(poses):
            a, b = poses[j - 1], poses[j]
            if b[0] - a[0] <= 20:
                u = (t - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 0
                return [round(a[1] + u * (b[1] - a[1]), 3), round(a[2] + u * (b[2] - a[2]), 3)]
        near = min(poses, key=lambda q: abs(q[0] - t))
        return [round(near[1], 3), round(near[2], 3)] if abs(near[0] - t) <= tol else None

    # ---- state timeline -------------------------------------------------------------------
    states, events = [], []
    last_key, last_err, last_prompt = None, (), ()
    for t, s in raw_status:
        ws = sub(s, 1)
        st = g1(ws, 2, 0)
        mode = g1(sub(ws, 1), 1, 0)
        subs = sorted(k for k in ws if k in SUBSTATE)
        key = (st, mode, tuple(subs))
        if key != last_key:
            states.append([R(t), STATE.get(st, str(st)), MODE.get(mode, str(mode)),
                           SUBSTATE.get(subs[0]) if subs else None])
            last_key = key
        ec = sub(s, 3)
        errs = tuple(sorted(set(_ints(ec.get(2, [])) + _ints(sub(ec, 10).get(1, [])))))
        warns = tuple(sorted(set(_ints(ec.get(3, [])) + _ints(sub(ec, 10).get(2, [])))))
        cur = tuple(("error", c) for c in errs) + tuple(("warn", c) for c in warns)
        for kd, c in cur:
            if (kd, c) not in last_err:
                events.append({"t": R(t), "kind": kd, "code": c, "name": code_name(c)})
        last_err = cur
        pr = tuple(sorted(set(_ints(sub(s, 4).get(2, [])))))
        for c in pr:
            if c and c not in last_prompt:
                events.append({"t": R(t), "kind": "prompt", "code": c, "name": code_name(c, True)})
        last_prompt = pr
    for t, a in analysis:
        cr, gh, rl, ce = sub(a, 1), sub(a, 2), sub(a, 3), sub(a, 5)
        if ce and (g1(ce, 2, 0) != 0 or g1(ce, 3, 0) != 1):     # app auto-clean = the command itself
            events.append({"t": R(t), "kind": "control", "name": "%s via %s" % (
                CTRL_TYPE.get(g1(ce, 2, 0), "?"), CTRL_SRC.get(g1(ce, 3, 0), "?"))})
        if gh and (g1(gh, 5) or g1(gh, 6)):
            ok = bool(g1(gh, 2, 0))
            events.append({"t": R(t), "kind": "go_home" if ok else "go_home_failed",
                           "name": "home ok" if ok else "home failed: " + GOHOME_FAIL.get(g1(gh, 3, 0), "?"),
                           "batt": g1(gh, 4)})
        if rl and (g1(rl, 4) or g1(rl, 5)):
            ok = bool(g1(rl, 2, 0))
            events.append({"t": R(t), "kind": "relocated" if ok else "relocate_failed",
                           "name": "relocated" if ok else "relocation failed"})
        if cr and g1(cr, 6):
            for e in cr.get(23, []):
                ei = pb(e)
                c = g1(ei, 2, 0)
                if c and c not in PROMPTS and c not in ERRORS and c < 1000:
                    continue
                if c in PROMPTS:
                    if c not in FAULT_PROMPTS:
                        continue
                    events.append({"t": g1(ei, 1), "kind": "prompt", "code": c, "name": code_name(c, True),
                                   "via": "clean_record"})
                else:
                    events.append({"t": g1(ei, 1), "kind": "error", "code": c, "name": code_name(c),
                                   "via": "clean_record"})
            rb = sub(cr, 13)
            if g1(rb, 2):
                events.append({"t": R(t), "kind": "brush_stall", "name": "roll brush stalled x%d" % g1(rb, 2)})
        bi = sub(a, 7)
        for fld in (7, 8):
            ex = sub(bi, fld)
            flags = sorted(k for k, v in ex.items() if k < 13 and v and v[0])
            if flags:
                events.append({"t": R(t), "kind": "battery_exception", "name": "battery exception %s" % flags})
        pe = sub(sub(a, 8), 2)
        if pe:
            events.append({"t": R(t), "kind": "peripheral", "name": "%s %s" % (
                PERIPH.get(g1(pe, 1, 0), "?"), "in" if g1(pe, 2) else "OUT")})
    for t, meth, rooms in ctrl:
        events.append({"t": R(t), "kind": "command", "name": meth + (" %s" % rooms if rooms else "")})
    # dock / undock from the station contact flag
    prev = None
    for t, on in station:
        if prev is not None and on != prev:
            events.append({"t": R(t), "kind": "docked" if on else "undocked", "name": "on dock" if on else "left dock"})
        prev = on
    # de-duplicate (the error_list echoes live codes)
    seen, ev2 = set(), []
    for e in sorted(events, key=lambda e: e["t"] or 0):
        k = (e["kind"], e.get("code"), e.get("name"), round((e["t"] or 0) / 5))
        if k in seen:
            continue
        seen.add(k)
        ev2.append(e)
    events = ev2

    # ---- path -----------------------------------------------------------------------------
    path = []          # [t, x, y, kind, new_segment]
    for t, pt in raw_path:
        if pt is None:
            continue
        x, y, fl = pt
        path.append([R(t), x, y, path_kind(fl), 1 if fl & 0x10 else 0])

    # ---- cleans: from the state timeline (a clean = cleaning .. until charging/standby/sleep)
    cleans = []
    cur = None
    for t, st, mode, sb in states + [[None, "end", None, None]]:
        if st in ("cleaning", "fast_mapping") and cur is None:
            cur = {"start": t, "mode": mode, "end": None, "home_at": None, "fault_state": False}
        elif cur is not None:
            if st == "go_home" and cur["home_at"] is None:
                cur["home_at"] = t
            elif st == "fault":
                cur["fault_state"] = True
            elif st in ("charging", "standby", "sleep", "end"):
                cur["end"] = t
                cur["ended_by"] = st
                cleans.append(cur)
                cur = None
    first_t = R(min((r[0] for r in raw_status), default=g1(hdr, 6) or 0)) if raw_status else None
    last_t = R(max((r[0] for r in raw_status), default=0)) if raw_status else None
    bag_start = (g1(hdr, 6) or 0) - off
    bag_end = (g1(hdr, 7) or 0) - off
    for c in cleans:
        if c["end"] is None:
            c["end"] = bag_end
    # attach the device's own clean record (duration / area / finish reason)
    recs = []
    for r in records:
        d = r["desc"]
        if not g1(d, 1):
            continue
        ex = sub(d, 7)
        recs.append({"start": g1(d, 1), "end": g1(d, 2), "duration_s": g1(d, 3), "area_m2": g1(d, 4),
                     "finish": FINISH.get(g1(d, 6, 0), str(g1(d, 6))), "rec_mode": REC_MODE.get(g1(ex, 1, 0)),
                     "error_code": g1(ex, 3), "prompt_code": g1(ex, 4), "path": r["path"]})
    out_cleans = []
    for n, c in enumerate(cleans):
        s0, e0 = c["start"], c["end"]
        rec = next((r for r in recs if abs(r["start"] - s0) < 30), None)
        seg = [p for p in path if s0 - 2 <= p[0] <= e0 + 2]
        if not seg and rec and rec["path"]:          # fall back to the record's own path copy
            seg = [[None, x, y, path_kind(fl), 1 if fl & 0x10 else 0] for x, y, fl in rec["path"]]
        dist = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(seg, seg[1:]))
        dock = (map_info.get("docks") or [DOCK_DEFAULT])[0]
        far = max((math.hypot(p[1] - dock[0], p[2] - dock[1]) for p in seg), default=0.0)
        cev = [e for e in events if e["t"] and s0 - 5 <= e["t"] <= e0 + 5]
        bat = [b for b in battery if s0 <= R(b[0]) <= e0 and b[1] is not None]
        oc = {"id": "%s#%d" % (bag.name.split("_")[0], n + 1),
              "start": s0, "end": e0, "at": _iso(s0), "duration_s": round(e0 - s0),
              "mode": c["mode"], "home_at": c["home_at"], "ended_by": c["ended_by"],
              "fault_state": c["fault_state"],
              "clean_s": rec["duration_s"] if rec else None, "area_m2": rec["area_m2"] if rec else None,
              "finish": rec["finish"] if rec else None, "rec_mode": rec["rec_mode"] if rec else None,
              "batt_start": bat[0][1] if bat else None, "batt_end": bat[-1][1] if bat else None,
              "dist_m": round(dist, 2), "max_from_dock_m": round(far, 2), "n_points": len(seg),
              "n_events": len([e for e in cev if e["kind"] in ("error", "warn", "prompt", "go_home_failed",
                                                                "relocate_failed", "struggle")]),
              "path": [[round(p[0] - s0, 1) if p[0] is not None else None, round(p[1], 2), round(p[2], 2), p[3], p[4]]
                       for p in seg]}
        out_cleans.append(oc)

    # ---- struggle detection (motion heuristics on the pose track) -------------------------
    dock = (map_info.get("docks") or [DOCK_DEFAULT])[0]
    struggles = []
    for c in out_cleans:
        struggles += detect_struggle(poses, c, dock)
    events += struggles
    events.sort(key=lambda e: e["t"] or 0)
    for e in events:
        if e.get("t"):
            e["at"] = _iso(e["t"])
            if "x" not in e:
                xy = where(e["t"])
                e["x"], e["y"] = (xy[0], xy[1]) if xy else (None, None)
            e["clean"] = next((c["id"] for c in out_cleans if c["start"] - 5 <= e["t"] <= c["end"] + 5), None)
    for c in out_cleans:
        c["n_events"] = len([e for e in events if e.get("clean") == c["id"] and e["kind"] in (
            "error", "warn", "prompt", "go_home_failed", "relocate_failed", "struggle")])
        c["kinds"] = sorted({e.get("struggle") or e["kind"] for e in events if e.get("clean") == c["id"] and e["kind"] in (
            "error", "warn", "go_home_failed", "relocate_failed", "struggle")})
    return {
        "v": VERSION, "bag": bag.name, "decoded_at": round(time.time()),
        "product": (g1(hdr, 2) or b"").decode(),
        "firmware": (g1(hdr, 13) or b"").decode().strip(), "tz": (g1(hdr, 19) or b"").decode(),
        "tz_offset_s": off, "tz_offset_src": off_src,
        "start": bag_start, "end": bag_end, "start_at": _iso(bag_start), "end_at": _iso(bag_end),
        "truncated": bag.truncated, "unsynced_records": unsynced,
        "frame": "device map frame, metres (x right, y up) = vacuum_map.json = DP170 points",
        "map": map_info, "dock": [dock[0], dock[1]] if map_info.get("docks") else None,
        "channels": {str(k): v for k, v in sorted(bag.channels.items())}, "counts": counts,
        "states": states, "cleans": out_cleans, "events": events,
        "battery": [[R(t), b] for t, b, _v, _c in battery[::6] if b is not None],
        "first_status": first_t, "last_status": last_t,
    }


def detect_struggle(poses, clean, dock):
    """Motion heuristics inside one clean (device codes cover the rest):
      dwell  — >= 25 s within a 0.30 m circle while the clean was running and not near the dock
               (stuck / wedged / fighting an obstacle; pauses are rare on this robot)
      shuffle — >= 5 direction reversals within 1 m and 60 s (back-and-forth escape manoeuvres)
    Each returns an event with the centre position. Tuned to avoid false triggers on normal cleans."""
    s0, e0 = clean["start"] + 10, (clean["home_at"] or clean["end"]) - 2
    pts = [q for q in poses if s0 <= q[0] <= e0]
    out = []
    if len(pts) < 4:
        return out

    def near_dock(x, y):
        return math.hypot(x - dock[0], y - dock[1]) < DOCK_R

    # dwell: pose samples are emitted on movement, so a long gap between two close samples is a
    # stall too — treat the window by time, not by sample count
    i = 0
    while i < len(pts):
        j = i
        cx, cy = pts[i][1], pts[i][2]
        while j + 1 < len(pts) and math.hypot(pts[j + 1][1] - cx, pts[j + 1][2] - cy) <= 0.30:
            j += 1
        dt = pts[j][0] - pts[i][0]
        if dt >= 25 and not near_dock(cx, cy):
            mx = sum(q[1] for q in pts[i:j + 1]) / (j - i + 1)
            my = sum(q[2] for q in pts[i:j + 1]) / (j - i + 1)
            out.append({"t": pts[i][0], "kind": "struggle", "struggle": "dwell",
                        "name": "no progress %ds" % dt, "x": round(mx, 3), "y": round(my, 3),
                        "dur_s": round(dt)})
            i = j + 1
        else:
            i += 1
    # shuffle: direction reversals
    hd = []
    for a, b in zip(pts, pts[1:]):
        dx, dy = b[1] - a[1], b[2] - a[2]
        if math.hypot(dx, dy) >= 0.04:
            hd.append((b[0], b[1], b[2], math.atan2(dy, dx)))
    rev = []
    for a, b in zip(hd, hd[1:]):
        d = abs((b[3] - a[3] + math.pi) % (2 * math.pi) - math.pi)
        if d > math.radians(140):
            rev.append(b)
    dw = [(e["t"], e["t"] + e["dur_s"]) for e in out]
    rev = [r for r in rev if not any(a - 5 <= r[0] <= b + 5 for a, b in dw)]   # same incident
    k = 0
    while k < len(rev):
        grp = [r for r in rev[k:] if r[0] - rev[k][0] <= 60 and math.hypot(r[1] - rev[k][1], r[2] - rev[k][2]) <= 1.0]
        if len(grp) >= 5 and not near_dock(rev[k][1], rev[k][2]):
            mx = sum(r[1] for r in grp) / len(grp)
            my = sum(r[2] for r in grp) / len(grp)
            out.append({"t": grp[0][0], "kind": "struggle", "struggle": "shuffle",
                        "name": "%d reversals" % len(grp), "x": round(mx, 3), "y": round(my, 3),
                        "dur_s": round(grp[-1][0] - grp[0][0])})
            k += len(grp)
        else:
            k += 1
    return out


# ---- pipeline ----------------------------------------------------------------------------
def rdp(pts, eps):
    if len(pts) < 3:
        return pts
    a, b = pts[0], pts[-1]
    dx, dy = b[1] - a[1], b[2] - a[2]
    L = math.hypot(dx, dy) or 1e-9
    best, bi = -1, 0
    for i in range(1, len(pts) - 1):
        p = pts[i]
        dd = abs(dy * (p[1] - a[1]) - dx * (p[2] - a[2])) / L if math.hypot(dx, dy) > 1e-9 else math.hypot(p[1] - a[1], p[2] - a[2])
        if p[3] != pts[i - 1][3] or p[4]:
            dd = eps * 10                     # keep kind changes / segment starts
        if dd > best:
            best, bi = dd, i
    if best > eps:
        return rdp(pts[:bi + 1], eps)[:-1] + rdp(pts[bi:], eps)
    return [a, b]


def slim_path(path, max_pts=600):
    eps = 0.02
    out = rdp(path, eps) if len(path) > 2 else path
    while len(out) > max_pts and eps < 0.5:
        eps *= 1.6
        out = rdp(path, eps)
    return out


def _room_at(rooms, x, y):
    for r in rooms:
        poly = r.get("polygon") or []
        inside = False
        for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
            if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / ((y2 - y1) or 1e-12) + x1:
                inside = not inside
        if inside:
            return r.get("name")
    return None


def cluster_hotspots(events, prev, rooms, radius=0.6):
    """Greedy distance clustering of positioned struggle events -> hotspots.
    Ids are inherited from the previous run (nearest centre within 0.6 m) so user toggles stick."""
    pts = [e for e in events if e.get("x") is not None]
    pts.sort(key=lambda e: e["t"])
    clusters = []
    for e in pts:
        best, bd = None, 1e9
        for c in clusters:
            d = math.hypot(c["cx"] - e["x"], c["cy"] - e["y"])
            if d < bd:
                best, bd = c, d
        if best is not None and bd <= radius:
            best["ev"].append(e)
            n = len(best["ev"])
            best["cx"] += (e["x"] - best["cx"]) / n
            best["cy"] += (e["y"] - best["cy"]) / n
        else:
            clusters.append({"cx": e["x"], "cy": e["y"], "ev": [e]})
    used, out = set(), []
    for c in clusters:
        ev = c["ev"]
        r = max([math.hypot(e["x"] - c["cx"], e["y"] - c["cy"]) for e in ev] + [0.0])
        hid = None
        for p in prev or []:
            if p["id"] not in used and math.hypot(p["x"] - c["cx"], p["y"] - c["cy"]) <= 0.6:
                hid = p["id"]
                break
        if not hid:
            hid = "hs%d" % int(ev[0]["t"])
            while hid in used:
                hid += "b"
        used.add(hid)
        kinds = {}
        for e in ev:
            k = e.get("struggle") or STRUGGLE_CODES.get(e.get("code"), e["kind"])
            kinds[k] = kinds.get(k, 0) + 1
        half = max(0.5, min(1.5, r + 0.35))          # avoid square half-size: cluster + robot margin
        out.append({"id": hid, "x": round(c["cx"], 3), "y": round(c["cy"], 3), "radius": round(r, 2),
                    "count": len(ev), "cleans": len({e.get("clean") for e in ev}),
                    "first": ev[0]["t"], "last": ev[-1]["t"], "last_at": _iso(ev[-1]["t"]),
                    "kinds": kinds, "room": _room_at(rooms, c["cx"], c["cy"]),
                    "default_avoid": len(ev) >= 2,
                    "quad": [[round(c["cx"] - half, 3), round(c["cy"] - half, 3)],
                             [round(c["cx"] + half, 3), round(c["cy"] - half, 3)],
                             [round(c["cx"] + half, 3), round(c["cy"] + half, 3)],
                             [round(c["cx"] - half, 3), round(c["cy"] + half, 3)]]})
    out.sort(key=lambda h: (-h["count"], -h["last"]))
    return out


def _write_json(path, obj):
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(obj, f, separators=(",", ":"))
    os.replace(tmp, path)


def _load(path, default):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return default


def is_hotspot_event(e):
    if e.get("x") is None:
        return False
    if e["kind"] == "struggle":
        return True
    if e["kind"] in ("error", "warn", "prompt") and e.get("code") in STRUGGLE_CODES:
        return True
    return e["kind"] in ("go_home_failed", "relocate_failed")


def pipeline(bags_dir, www_dir, l60_dir, force=False, log=print):
    files = sorted(glob.glob(os.path.join(bags_dir, "*.ebag")))
    done = 0
    for f in files:
        out = f[:-5] + ".json"
        try:
            if not force and os.path.exists(out) and os.path.getmtime(out) >= os.path.getmtime(f):
                old = _load(out, {})
                if old.get("v") == VERSION:
                    continue
            res = decode(f)
            _write_json(out, res)
            done += 1
            log("ebag: %s -> %d clean(s), %d event(s), %d path pts" % (
                os.path.basename(f), len(res["cleans"]), len(res["events"]),
                sum(c["n_points"] for c in res["cleans"])))
        except Exception as e:   # noqa: BLE001 — one bad bag must not stop the rest
            log("ebag: %s FAILED: %s" % (os.path.basename(f), e))
    for f in sorted(glob.glob(os.path.join(bags_dir, "*.ebag.zst"))):
        if not os.path.exists(f[:-9] + ".json"):
            log("ebag: %s is zstd-compressed — no zstd on this box, skipped" % os.path.basename(f))
    # aggregate
    decoded = [_load(f, None) for f in sorted(glob.glob(os.path.join(bags_dir, "*.json")))]
    decoded = [d for d in decoded if d and d.get("v") == VERSION]
    cleans, events = [], []
    for d in decoded:
        for c in d["cleans"]:
            c2 = dict(c)
            c2["bag"] = d["bag"]
            c2["path"] = slim_path(c["path"]) if c["path"] and c["path"][0][0] is not None else c["path"][:600]
            c2["events"] = [{k: e.get(k) for k in ("t", "kind", "name", "code", "x", "y", "struggle")}
                            for e in d["events"] if e.get("clean") == c["id"] and e["kind"] not in ("command", "control")]
            cleans.append(c2)
        events += d["events"]
    cleans.sort(key=lambda c: c["start"])
    cleans = cleans[-30:]
    rooms = _load(os.path.join(www_dir, "vacuum_map.json"), {}).get("rooms", [])
    for c in cleans:
        c["rooms"] = sorted({r for r in (_room_at(rooms, p[1], p[2]) for p in c["path"][::5]) if r})
    dock = next((d["dock"] for d in reversed(decoded) if d.get("dock")), list(DOCK_DEFAULT[:2]))
    _write_json(os.path.join(www_dir, "vac_cleans.json"), {
        "v": VERSION, "generated": round(time.time()), "robot_w": ROBOT_W, "dock": dock,
        "frame": "vacuum_map.json metres", "cleans": cleans})
    hs_path = os.path.join(www_dir, "vac_hotspots.json")
    prev = [h for h in _load(hs_path, {}).get("hotspots", []) if not h.get("manual")]
    hev = [e for e in events if is_hotspot_event(e)]
    hs = cluster_hotspots(hev, prev, rooms)
    # one-off spots (a single event) fade after 30 days without a repeat; repeat spots stay until
    # the user deletes them (an avoided spot cannot collect new evidence, so no age-out there)
    hs = [h for h in hs if h["count"] >= 2 or time.time() - h["last"] < 30 * 86400]
    # user-marked spots (<l60>/manual_hotspots.json, no device error there) ride along so a
    # regeneration never drops them; the bridge's store re-merges them from the same file.
    try:
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        import l60_store
        man = _load(os.path.join(l60_dir, "manual_hotspots.json"), [])
        hs += [l60_store.manual_to_hotspot(h) for h in (man if isinstance(man, list) else [])
               if isinstance(h, dict) and h.get("id")]
    except Exception as e:   # noqa: BLE001
        log("ebag: manual hotspots skipped: %s" % e)
    _write_json(hs_path, {"v": VERSION, "generated": round(time.time()), "bags": len(decoded),
                          "cleans": sum(len(d["cleans"]) for d in decoded),
                          "events": len(hev), "hotspots": hs})
    # fault journal: device-reported codes with a position (src ebag); struggle heuristics stay
    # hotspot-only so the FAULTS list keeps meaning "the robot said so"
    added = 0
    try:
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        import l60_store
        st = l60_store.Store(l60_dir, www_dir, log=log, mirror=False)
        ent = []
        for e in events:
            if e["kind"] in ("error", "warn") or (e["kind"] == "prompt" and e.get("code") in FAULT_PROMPTS) \
                    or e["kind"] in ("go_home_failed", "relocate_failed"):
                ent.append({"t": e["t"], "codes": [e["name"] if e.get("code") is None else e["name"]],
                            "x": e.get("x"), "y": e.get("y"), "yaw": None, "batt": None,
                            "mode": e.get("clean") or "", "src": "ebag"})
        added = st.import_faults(ent) if ent else 0
    except Exception as e:   # noqa: BLE001
        log("ebag: fault import failed: %s" % e)
    log("ebag: %d decoded now, %d bag(s), %d clean(s) listed, %d hotspot(s) from %d event(s), %d fault(s) imported" % (
        done, len(decoded), len(cleans), len(hs), len(hev), added))
    return done


def main():
    ap = argparse.ArgumentParser(description="Decode L60 .ebag recordings.")
    ap.add_argument("bag", nargs="?")
    ap.add_argument("-o", "--out")
    ap.add_argument("--pretty", action="store_true")
    ap.add_argument("--pipeline", action="store_true")
    ap.add_argument("--bags", default="/share/l60/vac_bags")
    ap.add_argument("--www", default="/config/www/l60")
    ap.add_argument("--l60", default=os.environ.get("L60_DIR", "/config/l60"))
    ap.add_argument("--force", action="store_true")
    a = ap.parse_args()
    if a.pipeline:
        pipeline(a.bags, a.www, a.l60, a.force)
        return
    if not a.bag:
        ap.error("bag path or --pipeline required")
    res = decode(a.bag)
    s = json.dumps(res, indent=1 if a.pretty else None, separators=None if a.pretty else (",", ":"))
    if a.out:
        with open(a.out, "w") as f:
            f.write(s)
    else:
        print(s)


if __name__ == "__main__":
    main()
